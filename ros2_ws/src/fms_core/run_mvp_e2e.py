"""Stage 1 MVP 10-consecutive-order E2E runner + 20Hz MCAP -> LeRobot Sanity Check verifier.

Verifies Stage 1 Exit Criteria (`docs/PLAN.md` §6.1):
1. 10 consecutive single-loop orders (RED/BLUE/GREEN) all reach `OrderState.COMPLETED`.
2. Collisions == 0, deadlocks == 0, illegal state transitions == 0.
3. All ArUco docking errors <= 1.5 cm lateral & <= 3.0 deg (0.0524 rad) yaw.
4. Recorded 20Hz binary MCAP passes `tools.mcap_to_lerobot.convert()` and `tools.sanity_check`
   with 10/10 (100%) episode promotion (max_skew <= 25ms, drop_rate <= 1%, non-zero effort,
   1:1 `order_id <-> episode_id`).
5. Saves quantitative report `ros2_ws/src/fms_core/stage1_e2e_report.json`.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import shutil
import sys
import tempfile
from typing import Any, Optional

_THIS_DIR = Path(__file__).resolve().parent
_ROS2_SRC = _THIS_DIR.parent
_REPO_ROOT = _ROS2_SRC.parent.parent
for _p in (str(_REPO_ROOT), str(_ROS2_SRC), str(_ROS2_SRC / "prj_ros2_interfaces")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from fms_core.fms_simulator import FMSSimulator  # noqa: E402
from prj_ros2_interfaces_py import OrderState  # noqa: E402
from tools import mcap_to_lerobot, sanity_check  # noqa: E402


def run_consecutive_orders(
    num_orders: int = 10,
    output_dir: Optional[Path] = None,
) -> dict[str, Any]:
    """Executes `num_orders` consecutive E2E orders and verifies MCAP -> LeRobot Sanity Check."""
    cleanup_temp = False
    if output_dir is None:
        work_dir = Path(tempfile.mkdtemp(prefix="prj_ros2_stage1_e2e_"))
        cleanup_temp = True
    else:
        work_dir = Path(output_dir)
        work_dir.mkdir(parents=True, exist_ok=True)

    mcap_path = work_dir / "stage1_pack_20hz.mcap"
    lerobot_dir = work_dir / "lerobot_dataset"
    if lerobot_dir.exists():
        shutil.rmtree(lerobot_dir)

    sim = FMSSimulator(mcap_path=mcap_path, active_robots=("tb3_1",), sim_speed_scale=1.5)
    colors = ("RED", "BLUE", "GREEN")
    created_ids = [sim.create_order(colors[i % 3], pack_mode="RULE") for i in range(num_orders)]

    max_ticks = num_orders * 2000  # generous upper bound (100s sim per order max)
    ticks = 0
    try:
        while ticks < max_ticks:
            sim.step(0.05)
            ticks += 1
            if sim.orders_completed + sim.orders_failed >= num_orders:
                # Step a few extra ticks so tb3_1 finishes undocking cleanly
                for _ in range(20):
                    sim.step(0.05)
                    ticks += 1
                break
    finally:
        sim.close()

    # Verify MCAP via official tools.mcap_to_lerobot + tools.sanity_check
    raw_msgs = mcap_to_lerobot.read_mcap(mcap_path)
    episodes, split_warnings = mcap_to_lerobot.split_episodes(raw_msgs)
    sanity_reports = sanity_check.check_episodes(episodes)
    convert_summary = mcap_to_lerobot.convert(mcap_path, lerobot_dir)

    max_skew_ms = max((r.metrics.get("max_skew_ms", 0.0) for r in sanity_reports), default=0.0)
    max_drop_rate = max((r.metrics.get("drop_rate", 0.0) for r in sanity_reports), default=0.0)
    sanity_passed = sum(1 for r in sanity_reports if r.passed)

    # Check 1:1 order_id <-> episode_id traceability
    ep_order_ids = [ep.start.get("order_id") for ep in episodes]
    ep_ids = [ep.episode_id for ep in episodes]
    trace_1to1_ok = (
        len(ep_order_ids) == num_orders
        and set(ep_order_ids) == set(created_ids)
        and len(set(ep_ids)) == num_orders
    )

    completed_orders = sum(1 for oid in created_ids if sim.orders[oid].state == OrderState.COMPLETED)
    dock_lat_ok = sim.max_dock_lateral_err_m <= 0.015
    dock_yaw_ok = sim.max_dock_yaw_err_rad <= math.radians(3.0)

    all_pass = (
        completed_orders == num_orders
        and sim.orders_failed == 0
        and sim.collisions == 0
        and sim.deadlocks == 0
        and sim.illegal_transitions == 0
        and dock_lat_ok
        and dock_yaw_ok
        and sanity_passed == num_orders
        and convert_summary["promoted"] == num_orders
        and convert_summary["rejected"] == 0
        and max_skew_ms <= 25.0
        and max_drop_rate <= 0.01
        and trace_1to1_ok
    )

    report: dict[str, Any] = {
        "status": "PASS" if all_pass else "FAIL",
        "num_orders": num_orders,
        "orders_completed": completed_orders,
        "orders_failed": sim.orders_failed,
        "e2e_success_rate": round(completed_orders / max(num_orders, 1), 4),
        "sim_time_sec": round(sim.sim_time, 2),
        "ticks": ticks,
        "collisions": sim.collisions,
        "deadlocks": sim.deadlocks,
        "illegal_transitions": sim.illegal_transitions,
        "max_dock_lateral_err_m": round(sim.max_dock_lateral_err_m, 5),
        "max_dock_yaw_err_deg": round(math.degrees(sim.max_dock_yaw_err_rad), 3),
        "dock_tolerance_pass": dock_lat_ok and dock_yaw_ok,
        "mcap_bytes": mcap_path.stat().st_size if mcap_path.exists() else 0,
        "mcap_sanity": {
            "total_episodes": len(sanity_reports),
            "sanity_passed": sanity_passed,
            "promoted": convert_summary["promoted"],
            "rejected": convert_summary["rejected"],
            "total_frames": convert_summary["total_frames"],
            "max_skew_ms": round(max_skew_ms, 4),
            "max_drop_rate": round(max_drop_rate, 6),
            "trace_1to1_order_episode_ok": trace_1to1_ok,
            "split_warnings": split_warnings,
            "errors": [
                {"episode_id": r.episode_id, "errors": r.errors}
                for r in sanity_reports
                if not r.passed
            ],
        },
    }

    # Isolate report output when caller passes custom output_dir (do not clobber repo artifact during tests)
    report_path = (work_dir / "stage1_e2e_report.json") if output_dir is not None else (_THIS_DIR / "stage1_e2e_report.json")
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    report["report_path"] = str(report_path)

    if cleanup_temp:
        shutil.rmtree(work_dir, ignore_errors=True)

    return report


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="PRJ-ROS2 Stage 1 MVP 10-order E2E & MCAP verifier")
    parser.add_argument("--num-orders", type=int, default=10)
    parser.add_argument("--output-dir", type=Path, default=None)
    args = parser.parse_args(argv)

    rep = run_consecutive_orders(num_orders=args.num_orders, output_dir=args.output_dir)
    s = rep["mcap_sanity"]
    print(f"[{rep['status']}] Stage 1 MVP Consecutive E2E ({rep['orders_completed']}/{rep['num_orders']} COMPLETED)")
    print(
        f"  - E2E: sim_time={rep['sim_time_sec']}s, collisions={rep['collisions']}, "
        f"deadlocks={rep['deadlocks']}, illegal_transitions={rep['illegal_transitions']}, "
        f"max_dock_err=({rep['max_dock_lateral_err_m']*100:.2f} cm, {rep['max_dock_yaw_err_deg']:.2f} deg)"
    )
    print(
        f"  - 20Hz MCAP -> LeRobot Sanity: promoted={s['promoted']}/{s['total_episodes']} "
        f"(rejected={s['rejected']}), total_frames={s['total_frames']}, "
        f"max_skew={s['max_skew_ms']} ms (<=25ms), max_drop={s['max_drop_rate']*100:.2f}% (<=1%), "
        f"1:1_trace={s['trace_1to1_order_episode_ok']}"
    )
    if s["errors"]:
        print("  - Sanity errors:", s["errors"])
    print(f"  - Report saved: {_THIS_DIR / 'stage1_e2e_report.json'}")
    return 0 if rep["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
