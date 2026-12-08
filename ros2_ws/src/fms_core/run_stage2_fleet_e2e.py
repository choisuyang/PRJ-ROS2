"""Stage 2 multi-fleet (tb3_1~3) WHCA* 20-order KPI & 18-fault closed-loop verification runner.

Verifies Stage 2 Exit Criteria (`docs/PLAN.md` §6.1 & §6.3):
1. `run_multifleet_orders(num_orders=20)`:
   - 3 robots (`tb3_1`, `tb3_2`, `tb3_3`) simultaneously active with WHCA* + ADG cell locking.
   - E2E completion >= 90% (nominal 20/20 = 100%).
   - 2D OBB/SAT collisions == 0 (`min_inter_robot_clearance_m > 0.0`).
   - 30s stall deadlocks == 0, illegal transitions == 0.
   - Max Euclidean docking error <= 0.015 m & max yaw error <= 3.0 deg.
   - Continuous yaw rotation (no 1-tick teleport snaps).
   - 20/20 20Hz MCAP -> LeRobot Sanity Check promotion.
2. `run_all_18_fault_verifications()`:
   - Closed-loop injection, safety/behavioral assertion, recovery, and MTTR metering for
     all 18 canonical FaultCodes (`M1~M6` + `E1~E12`).
3. Saves `ros2_ws/src/fms_core/stage2_fleet_report.json` on default CLI run (or isolated into
   `output_dir` when caller passes `output_dir`).
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import shutil
import sys
import tempfile
import time
from typing import Any, Optional

_THIS_DIR = Path(__file__).resolve().parent
_ROS2_SRC = _THIS_DIR.parent
_REPO_ROOT = _ROS2_SRC.parent.parent
for _p in (str(_REPO_ROOT), str(_ROS2_SRC), str(_ROS2_SRC / "prj_ros2_interfaces")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from fms_core.fms_simulator import FMSSimulator, MAX_ROBOT_ANG_VEL_RAD_S  # noqa: E402
from prj_ros2_interfaces_py import (  # noqa: E402
    ConveyorBeltState,
    FaultCode,
    OrderState,
    RobotState,
)
from tools import mcap_to_lerobot, sanity_check  # noqa: E402


def _ts_ms() -> int:
    return int(time.time() * 1000)


def run_multifleet_orders(
    num_orders: int = 20,
    output_dir: Optional[Path] = None,
) -> dict[str, Any]:
    """Executes `num_orders` mixed burst + continuous orders on 3 active robots (tb3_1~3)."""
    cleanup_temp = False
    if output_dir is None:
        work_dir = Path(tempfile.mkdtemp(prefix="prj_ros2_stage2_fleet_"))
        cleanup_temp = True
    else:
        work_dir = Path(output_dir)
        work_dir.mkdir(parents=True, exist_ok=True)

    mcap_path = work_dir / "stage2_fleet_20hz.mcap"
    lerobot_dir = work_dir / "lerobot_dataset"
    if lerobot_dir.exists():
        shutil.rmtree(lerobot_dir)

    sim = FMSSimulator(mcap_path=mcap_path, enable_multifleet=True, sim_speed_scale=1.5)
    colors = ("RED", "BLUE", "GREEN")
    # Initial burst of 8 simultaneous orders to trigger PICK_A/B double-buffering + WAIT_PACK + 3-robot WHCA*
    initial_burst = min(8, num_orders)
    created_ids: list[str] = [sim.create_order(colors[i % 3], pack_mode="RULE") for i in range(initial_burst)]
    remaining = num_orders - initial_burst

    robots_used: set[str] = set()
    wait_pack_visits = 0
    pick_double_buffer_ticks = 0
    max_ticks = num_orders * 2200
    ticks = 0

    try:
        while ticks < max_ticks:
            sim.step(0.05)
            ticks += 1

            # Feed remaining orders continuously whenever queue dips below 4
            if remaining > 0 and sum(1 for o in sim.order_list if o.state == OrderState.CREATED) < 4:
                idx = len(created_ids)
                created_ids.append(sim.create_order(colors[idx % 3], pack_mode="RULE"))
                remaining -= 1

            for r in sim.robots.values():
                if r.sm.carrying_order_id:
                    robots_used.add(r.robot_id)
                if r.current_cell == "WAIT_PACK":
                    wait_pack_visits += 1
            pick_active = {
                r.current_cell
                for r in sim.robots.values()
                if r.current_cell in ("PICK_A", "PICK_B")
            }
            if "PICK_A" in pick_active and "PICK_B" in pick_active:
                pick_double_buffer_ticks += 1

            if len(created_ids) == num_orders and (sim.orders_completed + sim.orders_failed) >= num_orders:
                for _ in range(30):
                    sim.step(0.05)
                    ticks += 1
                break
    finally:
        sim.close()

    # Verify 20Hz MCAP -> LeRobot Sanity Check
    raw_msgs = mcap_to_lerobot.read_mcap(mcap_path)
    episodes, split_warnings = mcap_to_lerobot.split_episodes(raw_msgs)
    sanity_reports = sanity_check.check_episodes(episodes)
    convert_summary = mcap_to_lerobot.convert(mcap_path, lerobot_dir)

    max_skew_ms = max((r.metrics.get("max_skew_ms", 0.0) for r in sanity_reports), default=0.0)
    max_drop_rate = max((r.metrics.get("drop_rate", 0.0) for r in sanity_reports), default=0.0)
    sanity_passed = sum(1 for r in sanity_reports if r.passed)

    completed_orders = sum(1 for oid in created_ids if sim.orders[oid].state == OrderState.COMPLETED)
    success_rate = completed_orders / max(num_orders, 1)
    orders_per_min = round(completed_orders / (sim.sim_time / 60.0), 3) if sim.sim_time > 0 else 0.0
    max_allowed_yaw_step = MAX_ROBOT_ANG_VEL_RAD_S * 0.05 + 0.02

    min_clr = round(sim.min_inter_robot_clearance_m, 5) if math.isfinite(sim.min_inter_robot_clearance_m) else 0.0
    dock_euclid_ok = sim.max_dock_euclidean_m <= 0.015
    dock_yaw_ok = sim.max_dock_yaw_err_rad <= math.radians(3.0)
    yaw_continuous_ok = sim.max_yaw_delta_per_tick_rad <= max_allowed_yaw_step

    all_pass = (
        completed_orders == num_orders
        and success_rate >= 0.90
        and sim.obb_collisions == 0
        and min_clr > 0.0
        and sim.deadlocks_30s == 0
        and sim.illegal_transitions == 0
        and dock_euclid_ok
        and dock_yaw_ok
        and yaw_continuous_ok
        and len(robots_used) == 3
        and sanity_passed == num_orders
        and convert_summary["promoted"] == num_orders
        and convert_summary["rejected"] == 0
        and max_skew_ms <= 25.0
        and max_drop_rate <= 0.01
    )

    result = {
        "status": "PASS" if all_pass else "FAIL",
        "num_orders": num_orders,
        "completed_orders": completed_orders,
        "failed_orders": sim.orders_failed,
        "e2e_success_rate": round(success_rate, 4),
        "sim_time_sec": round(sim.sim_time, 2),
        "orders_per_min": orders_per_min,
        "active_robots": len(sim.active_robot_ids),
        "robots_used": sorted(robots_used),
        "chain_dispatches": sim.chain_dispatches,
        "wait_pack_ticks": wait_pack_visits,
        "pick_double_buffer_ticks": pick_double_buffer_ticks,
        "obb_collisions": sim.obb_collisions,
        "min_inter_robot_clearance_m": min_clr,
        "deadlocks_30s": sim.deadlocks_30s,
        "illegal_transitions": sim.illegal_transitions,
        "max_dock_euclidean_m": round(sim.max_dock_euclidean_m, 5),
        "max_dock_lateral_err_m": round(sim.max_dock_lateral_err_m, 5),
        "max_dock_yaw_deg": round(math.degrees(sim.max_dock_yaw_err_rad), 3),
        "max_yaw_delta_per_tick_rad": round(sim.max_yaw_delta_per_tick_rad, 5),
        "yaw_continuous_pass": yaw_continuous_ok,
        "mcap_sanity": {
            "total_episodes": len(sanity_reports),
            "sanity_passed": sanity_passed,
            "promoted": convert_summary["promoted"],
            "rejected": convert_summary["rejected"],
            "total_frames": convert_summary["total_frames"],
            "max_skew_ms": round(max_skew_ms, 4),
            "max_drop_rate": round(max_drop_rate, 6),
            "split_warnings": split_warnings,
        },
    }

    if cleanup_temp:
        shutil.rmtree(work_dir, ignore_errors=True)
    return result


def _run_until(sim: FMSSimulator, pred, max_steps: int = 2500) -> bool:
    for _ in range(max_steps):
        sim.step(0.05)
        if pred(sim):
            return True
    return False


def _inject(sim: FMSSimulator, fc: FaultCode, *, clear: bool = False, params: Optional[dict] = None) -> dict:
    return sim.handle_ws_command(
        {
            "schema_version": "1.1",
            "type": "inject_fault",
            "request_id": f"f-{fc.value}-{'clr' if clear else 'inj'}",
            "timestamp_ms": _ts_ms(),
            "fault_code": fc.value,
            "target_id": "system",
            "params": params or {},
            "clear": clear,
        }
    )


def _reset_and_resume(sim: FMSSimulator) -> tuple[dict, dict]:
    r1 = sim.handle_ws_command(
        {
            "schema_version": "1.1",
            "type": "reset_estop",
            "request_id": "rst",
            "timestamp_ms": _ts_ms(),
            "operator_id": "op_stage2",
            "confirm_clear": True,
            "reason": "Verified fault cleared",
        }
    )
    r2 = sim.handle_ws_command(
        {
            "schema_version": "1.1",
            "type": "resume_operation",
            "request_id": "res",
            "timestamp_ms": _ts_ms(),
            "operator_id": "op_stage2",
        }
    )
    return r1, r2


def run_all_18_fault_verifications(output_dir: Optional[Path] = None) -> dict[str, Any]:
    """Runs closed-loop verification & MTTR metering for all 18 canonical FaultCodes (M1~M6 + E1~E12)."""
    cases: dict[str, dict[str, Any]] = {}

    # M1_ESTOP_TRIGGER: persistent HW E-Stop -> reset denied while active -> clear -> still latched -> reset(Hold) -> resume -> complete
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    oid = s.create_order("RED")
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.NAV_TO_BAY)
    t_inj = s.sim_time
    assert _inject(s, FaultCode.M1_ESTOP_TRIGGER)["accepted"]
    assert s.safety.estop_latched and FaultCode.M1_ESTOP_TRIGGER.value in s.build_safety_state()["active_faults"]
    # Reset denied while fault still active (no clear_faults bypass!)
    denied = s.handle_ws_command({"type": "reset_estop", "operator_id": "op", "confirm_clear": True, "clear_faults": True})
    assert not denied["accepted"] and s.safety.estop_latched
    assert _inject(s, FaultCode.M1_ESTOP_TRIGGER, clear=True)["accepted"]
    s.step(0.05)
    assert s.safety.estop_latched  # No auto-resume!
    r1, r2 = _reset_and_resume(s)
    assert r1["accepted"] and r2["accepted"]
    mttr = round(s.sim_time - t_inj, 3)
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED)
    cases[FaultCode.M1_ESTOP_TRIGGER.value] = {"passed": True, "mttr_sec": mttr, "illegal_transitions": s.illegal_transitions}

    # M2_HEARTBEAT_TIMEOUT: >500ms HB drop -> Watchdog latches E-Stop -> HB restored -> reset & resume -> complete
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    oid = s.create_order("BLUE")
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.NAV_TO_BAY)
    t_inj = s.sim_time
    assert _inject(s, FaultCode.M2_HEARTBEAT_TIMEOUT, params={"duration_sec": 0.9})["accepted"]
    assert _run_until(s, lambda x: x.safety.estop_latched, max_steps=40)
    assert _run_until(s, lambda x: x.safety.all_heartbeats_fresh(x.sim_time), max_steps=40)
    assert s.safety.estop_latched  # Still latched after HB restored
    r1, r2 = _reset_and_resume(s)
    assert r1["accepted"] and r2["accepted"]
    mttr = round(s.sim_time - t_inj, 3)
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED)
    cases[FaultCode.M2_HEARTBEAT_TIMEOUT.value] = {"passed": True, "mttr_sec": mttr, "illegal_transitions": s.illegal_transitions}

    # M3_ARUCO_OCCLUSION: occlusion during DOCKING -> 15s timeout -> RECOVERING -> retry -> COMPLETED
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    oid = s.create_order("GREEN")
    assert _inject(s, FaultCode.M3_ARUCO_OCCLUSION)["accepted"]
    assert _run_until(s, lambda x: x.robots["tb3_1"].occluded, max_steps=600)
    t_inj = s.sim_time
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.RECOVERING, max_steps=400)
    mttr = round(s.sim_time - t_inj, 3)
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED)
    cases[FaultCode.M3_ARUCO_OCCLUSION.value] = {"passed": True, "mttr_sec": mttr, "illegal_transitions": s.illegal_transitions}

    # M4_CONVEYOR_JAM: jam -> 6s timeout -> FAULT + ESTOP -> single clear -> reset + resume -> STOPPED
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    s.step(0.05)
    t_inj = s.sim_time
    assert _inject(s, FaultCode.M4_CONVEYOR_JAM)["accepted"]
    assert FaultCode.M4_CONVEYOR_JAM.value in s.build_safety_state()["active_faults"]
    assert _run_until(s, lambda x: x.safety.conveyor_state == ConveyorBeltState.FAULT and x.safety.estop_latched, max_steps=200)
    assert _inject(s, FaultCode.M4_CONVEYOR_JAM, clear=True)["accepted"]
    assert FaultCode.M4_CONVEYOR_JAM.value not in s.build_safety_state()["active_faults"]
    r1, r2 = _reset_and_resume(s)
    assert r1["accepted"] and r2["accepted"] and s.safety.conveyor_state == ConveyorBeltState.STOPPED
    mttr = round(s.sim_time - t_inj, 3)
    cases[FaultCode.M4_CONVEYOR_JAM.value] = {"passed": True, "mttr_sec": mttr, "illegal_transitions": s.illegal_transitions}

    # M5_PACK_CONSECUTIVE_FAIL: 2 pack fails -> FAILED + SAFE_POSE + EVICTING -> undocks cleanly
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    oid = s.create_order("RED")
    assert _inject(s, FaultCode.M5_PACK_CONSECUTIVE_FAIL)["accepted"]
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.EVICTING, max_steps=1600)
    t_evict = s.sim_time
    assert s.orders[oid].state == OrderState.FAILED and s.arms["omx_pack"].is_at_safe_pose()
    assert _run_until(s, lambda x: x.robots["tb3_1"].current_cell != "PACK_A", max_steps=400)
    mttr = round(s.sim_time - t_evict, 3)
    cases[FaultCode.M5_PACK_CONSECUTIVE_FAIL.value] = {"passed": True, "mttr_sec": mttr, "illegal_transitions": s.illegal_transitions}

    # M6_WAIT_CLEAR_OCCUPIED: staging blocked -> holds WAIT_CLEAR -> unblocks -> UNDOCKING -> COMPLETED
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    oid = s.create_order("BLUE")
    assert _inject(s, FaultCode.M6_WAIT_CLEAR_OCCUPIED, params={"duration_sec": 3.0})["accepted"]
    assert _run_until(s, lambda x: len(x.wait_clear_blocks) > 0, max_steps=100)
    t_inj = s.sim_time
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.UNDOCKING, max_steps=150)
    mttr = round(s.sim_time - t_inj, 3)
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED)
    cases[FaultCode.M6_WAIT_CLEAR_OCCUPIED.value] = {"passed": True, "mttr_sec": mttr, "illegal_transitions": s.illegal_transitions}

    # E1_BAY_CONTENTION: 6-order burst across 3 robots -> 6/6 COMPLETED, 0 OBB collisions, 0 deadlocks
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    s.step(0.05)
    assert _inject(s, FaultCode.E1_BAY_CONTENTION, params={"burst_count": 6})["accepted"]
    assert _run_until(s, lambda x: x.orders_completed >= 6, max_steps=6000)
    assert s.obb_collisions == 0 and s.deadlocks_30s == 0
    cases[FaultCode.E1_BAY_CONTENTION.value] = {"passed": True, "mttr_sec": 0.0, "obb_collisions": s.obb_collisions}

    # E2_TRANSIT_CARGO_DROP: drop in corridor -> RECOVERING -> retry pickup -> COMPLETED
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    oid = s.create_order("GREEN")
    assert _inject(s, FaultCode.E2_TRANSIT_CARGO_DROP)["accepted"]
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.RECOVERING, max_steps=1200)
    t_inj = s.sim_time
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED, max_steps=2500)
    cases[FaultCode.E2_TRANSIT_CARGO_DROP.value] = {"passed": True, "mttr_sec": round(s.sim_time - t_inj, 3), "illegal_transitions": s.illegal_transitions}

    # E3_PICK_EMPTY_TRAY: 2 pick failures -> SAFE_POSE + EVICTING + OrderState.FAILED
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    oid = s.create_order("RED")
    assert _inject(s, FaultCode.E3_PICK_EMPTY_TRAY)["accepted"]
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.EVICTING, max_steps=1200)
    t_evict = s.sim_time
    assert s.orders[oid].state == OrderState.FAILED and s.arms["omx_pick"].is_at_safe_pose()
    assert _run_until(s, lambda x: x.robots["tb3_1"].current_cell not in ("PICK_A", "PICK_B"), max_steps=400)
    mttr = round(s.sim_time - t_evict, 3)
    cases[FaultCode.E3_PICK_EMPTY_TRAY.value] = {"passed": True, "mttr_sec": mttr, "illegal_transitions": s.illegal_transitions}

    # E4_FMS_RESTART_RESYNC: FMS drop -> E-Stop -> HB restore -> reset + resume -> COMPLETED
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    oid = s.create_order("BLUE")
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.NAV_TO_BAY)
    t_inj = s.sim_time
    assert _inject(s, FaultCode.E4_FMS_RESTART_RESYNC, params={"duration_sec": 0.9})["accepted"]
    assert _run_until(s, lambda x: x.safety.estop_latched, max_steps=40)
    assert _run_until(s, lambda x: x.safety.all_heartbeats_fresh(x.sim_time), max_steps=40)
    r1, r2 = _reset_and_resume(s)
    assert r1["accepted"] and r2["accepted"]
    mttr = round(s.sim_time - t_inj, 3)
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED)
    cases[FaultCode.E4_FMS_RESTART_RESYNC.value] = {"passed": True, "mttr_sec": mttr, "illegal_transitions": s.illegal_transitions}

    # E5_LOW_SOC_CHAIN_BLOCK: low SOC (20%) blocks chain dispatch -> routes robot to NAV_TO_CHARGE
    s = FMSSimulator(active_robots=("tb3_1",), sim_speed_scale=1.5)
    oid1 = s.create_order("RED")
    s.create_order("BLUE")
    assert _run_until(s, lambda x: x.orders[oid1].state == OrderState.PACKING, max_steps=1500)
    assert _inject(s, FaultCode.E5_LOW_SOC_CHAIN_BLOCK, params={"robot_id": "tb3_1"})["accepted"]
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.NAV_TO_CHARGE, max_steps=500)
    assert s.chain_dispatches == 0
    cases[FaultCode.E5_LOW_SOC_CHAIN_BLOCK.value] = {"passed": True, "mttr_sec": 0.0, "chain_dispatches": s.chain_dispatches}

    # E6_CONVEYOR_ENTRY_FLICKER: entry flickers ON/OFF -> belt stays latched RUNNING until exit -> STOPPED
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    s.step(0.05)
    assert _inject(s, FaultCode.E6_CONVEYOR_ENTRY_FLICKER)["accepted"]
    assert _run_until(s, lambda x: x.safety.conveyor_state == ConveyorBeltState.RUNNING, max_steps=20)
    assert _run_until(s, lambda x: x.safety.conveyor_state == ConveyorBeltState.STOPPED and x.conveyor_exit_detected, max_steps=120)
    assert not s.safety.estop_latched
    cases[FaultCode.E6_CONVEYOR_ENTRY_FLICKER.value] = {"passed": True, "mttr_sec": 0.0}

    # E7_WAIT_CLEAR_AGING_DEADLOCK: 35s staging block -> >15s aging -> >30s RECOVERING unblocks -> COMPLETED
    s = FMSSimulator(active_robots=("tb3_1",), sim_speed_scale=1.5)
    oid = s.create_order("RED")
    assert _inject(s, FaultCode.E7_WAIT_CLEAR_AGING_DEADLOCK, params={"duration_sec": 35.0})["accepted"]
    assert _run_until(s, lambda x: x.robots["tb3_1"].wait_clear_aged, max_steps=450)
    t_inj = s.sim_time
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.RECOVERING, max_steps=450)
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.UNDOCKING, max_steps=100)
    mttr = round(s.sim_time - t_inj, 3)
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED, max_steps=2000)
    cases[FaultCode.E7_WAIT_CLEAR_AGING_DEADLOCK.value] = {"passed": True, "mttr_sec": mttr, "illegal_transitions": s.illegal_transitions}

    # E8_CAMERA_POSE_DRIFT: drift blocks omx_pack -> single clear restores camera_drift_ok=True -> COMPLETED
    s = FMSSimulator(active_robots=("tb3_1",), sim_speed_scale=1.5)
    oid = s.create_order("GREEN")
    assert _inject(s, FaultCode.E8_CAMERA_POSE_DRIFT)["accepted"]
    assert FaultCode.E8_CAMERA_POSE_DRIFT.value in s.build_safety_state()["active_faults"]
    assert not s.build_telemetry_tick()["learning_state"]["camera_drift_ok"]
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.DOCKED_PACK, max_steps=1500)
    t_inj = s.sim_time
    for _ in range(20):
        s.step(0.05)
    assert not s.arms["omx_pack"].busy  # Blocked while drifted!
    assert _inject(s, FaultCode.E8_CAMERA_POSE_DRIFT, clear=True)["accepted"]
    assert s.build_telemetry_tick()["learning_state"]["camera_drift_ok"]
    assert FaultCode.E8_CAMERA_POSE_DRIFT.value not in s.build_safety_state()["active_faults"]
    mttr = round(s.sim_time - t_inj, 3)
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED, max_steps=1000)
    cases[FaultCode.E8_CAMERA_POSE_DRIFT.value] = {"passed": True, "mttr_sec": mttr}

    # E9_HIL_INTERVENTION_MASK: HIL frames recorded in MCAP as TELEOP + is_human_intervention=True & pass sanity_check
    tmp_e9 = Path(tempfile.mkdtemp(prefix="stage2_e9_"))
    try:
        e9_mcap = tmp_e9 / "e9.mcap"
        s = FMSSimulator(mcap_path=e9_mcap, active_robots=("tb3_1",), sim_speed_scale=1.5)
        oid = s.create_order("RED")
        assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.DOCKED_PACK, max_steps=1500)
        assert _inject(s, FaultCode.E9_HIL_INTERVENTION_MASK, params={"frames": 8})["accepted"]
        assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED, max_steps=1000)
        s.close()
        eps, _ = mcap_to_lerobot.split_episodes(mcap_to_lerobot.read_mcap(e9_mcap))
        reps = sanity_check.check_episodes(eps)
        assert len(reps) == 1 and reps[0].passed and reps[0].metrics["intervention_frames"] >= 8
        cases[FaultCode.E9_HIL_INTERVENTION_MASK.value] = {
            "passed": True,
            "mttr_sec": 0.0,
            "intervention_frames": reps[0].metrics["intervention_frames"],
        }
    finally:
        shutil.rmtree(tmp_e9, ignore_errors=True)

    # E10_ARUCO_BLIND_LOW_LIGHT: low-light pause -> reacquire -> ODOM_FINAL -> docks within 1.5cm/3deg
    s = FMSSimulator(active_robots=("tb3_1",), sim_speed_scale=1.5)
    oid = s.create_order("BLUE")
    assert _inject(s, FaultCode.E10_ARUCO_BLIND_LOW_LIGHT)["accepted"]
    assert _run_until(s, lambda x: x.robots["tb3_1"].dock_phase == "LOW_LIGHT_REACQUIRE", max_steps=600)
    t_inj = s.sim_time
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.DOCKED_PICK, max_steps=600)
    mttr = round(s.sim_time - t_inj, 3)
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED, max_steps=2000)
    assert s.max_dock_euclidean_m <= 0.015 and s.max_dock_yaw_err_rad <= math.radians(3.0)
    cases[FaultCode.E10_ARUCO_BLIND_LOW_LIGHT.value] = {
        "passed": True,
        "mttr_sec": mttr,
        "max_dock_euclidean_m": round(s.max_dock_euclidean_m, 5),
    }

    # E11_WIFI_JITTER_DELAY: telemetry jitter without false E-Stop (plane separation!) + opt-in HB drop fail-safe
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    oid = s.create_order("GREEN")
    assert _run_until(s, lambda x: x.robots["tb3_1"].sm.state == RobotState.NAV_TO_BAY)
    assert _inject(s, FaultCode.E11_WIFI_JITTER_DELAY, params={"duration_sec": 2.0})["accepted"]
    for _ in range(30):
        s.step(0.05)
        s.build_telemetry_tick()
    assert s.telemetry_jitter_ms > 0.0 and not s.safety.estop_latched  # Safety plane isolated!
    assert _run_until(s, lambda x: x.orders[oid].state == OrderState.COMPLETED, max_steps=2000)
    # Opt-in affect_safety_hb=True verifies Watchdog latches E-Stop when safety HB drops >500ms
    assert _inject(s, FaultCode.E11_WIFI_JITTER_DELAY, params={"duration_sec": 1.0, "affect_safety_hb": True})["accepted"]
    assert _run_until(s, lambda x: x.safety.estop_latched, max_steps=30)
    cases[FaultCode.E11_WIFI_JITTER_DELAY.value] = {"passed": True, "mttr_sec": 0.0, "plane_isolation_ok": True}

    # E12_ADJACENT_BAY_ARM_MOTION: omx_pick active on PICK_A blocks second robot entering PICK_B -> enters after SAFE_POSE
    s = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5)
    o1 = s.create_order("RED")
    assert _inject(s, FaultCode.E12_ADJACENT_BAY_ARM_MOTION, params={"duration_sec": 12.0})["accepted"]
    # Dispatch second order once tb3_1 is actively being loaded by omx_pick on PICK_A
    assert _run_until(s, lambda x: x.arms["omx_pick"].busy, max_steps=600)
    o2 = s.create_order("BLUE")
    blocked_seen = _run_until(
        s,
        lambda x: any(r.workspace_waiting for r in x.robots.values()) and x.arms["omx_pick"].busy,
        max_steps=800,
    )
    assert blocked_seen, "Workspace Lock did not hold second robot at staging during omx_pick motion"
    assert _run_until(s, lambda x: x.orders[o1].state == OrderState.COMPLETED and x.orders[o2].state == OrderState.COMPLETED, max_steps=3000)
    assert s.obb_collisions == 0
    cases[FaultCode.E12_ADJACENT_BAY_ARM_MOTION.value] = {"passed": True, "mttr_sec": 0.0, "workspace_lock_held": blocked_seen}

    passed_count = sum(1 for v in cases.values() if v.get("passed"))
    return {
        "status": "PASS" if passed_count == 18 else "FAIL",
        "passed": passed_count,
        "total": len(cases),
        "cases": cases,
    }


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="PRJ-ROS2 Stage 2 3-Robot Multi-Fleet 20-Order & 18-Fault Verifier")
    parser.add_argument("--num-orders", type=int, default=20)
    parser.add_argument("--output-dir", type=Path, default=None)
    args = parser.parse_args(argv)

    fleet_rep = run_multifleet_orders(num_orders=args.num_orders, output_dir=args.output_dir)
    faults_rep = run_all_18_fault_verifications(output_dir=args.output_dir)

    all_pass = fleet_rep["status"] == "PASS" and faults_rep["status"] == "PASS"
    report = {
        "status": "PASS" if all_pass else "FAIL",
        "fleet_e2e": fleet_rep,
        "fault_matrix_18": faults_rep,
    }

    report_path = (
        (Path(args.output_dir) / "stage2_fleet_report.json")
        if args.output_dir is not None
        else (_THIS_DIR / "stage2_fleet_report.json")
    )
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    s = fleet_rep["mcap_sanity"]
    print(
        f"[{report['status']}] Stage 2 Multi-Fleet (3 robots) E2E: "
        f"{fleet_rep['completed_orders']}/{fleet_rep['num_orders']} ({fleet_rep['e2e_success_rate']*100:.1f}%), "
        f"{fleet_rep['orders_per_min']:.2f} orders/min"
    )
    print(
        f"  - Safety & Kinematics: obb_collisions={fleet_rep['obb_collisions']}, "
        f"min_clearance={fleet_rep['min_inter_robot_clearance_m']*100:.2f} cm, "
        f"deadlocks_30s={fleet_rep['deadlocks_30s']}, illegal_transitions={fleet_rep['illegal_transitions']}, "
        f"max_dock=({fleet_rep['max_dock_euclidean_m']*100:.2f} cm, {fleet_rep['max_dock_yaw_deg']:.2f} deg), "
        f"max_yaw_step={fleet_rep['max_yaw_delta_per_tick_rad']:.4f} rad"
    )
    print(
        f"  - Fleet Coordination: robots_used={fleet_rep['robots_used']}, "
        f"chain_dispatches={fleet_rep['chain_dispatches']}, "
        f"wait_pack_ticks={fleet_rep['wait_pack_ticks']}, "
        f"pick_double_buffer_ticks={fleet_rep['pick_double_buffer_ticks']}"
    )
    print(
        f"  - 20Hz MCAP -> LeRobot Sanity: promoted={s['promoted']}/{s['total_episodes']} "
        f"(rejected={s['rejected']}), total_frames={s['total_frames']}, "
        f"max_skew={s['max_skew_ms']} ms, max_drop={s['max_drop_rate']*100:.2f}%"
    )
    print(f"  - 18-Fault Closed-Loop Matrix: {faults_rep['passed']}/{faults_rep['total']} PASS")
    print(f"  - Report saved: {report_path}")
    return 0 if all_pass else 1


if __name__ == "__main__":
    raise SystemExit(main())
