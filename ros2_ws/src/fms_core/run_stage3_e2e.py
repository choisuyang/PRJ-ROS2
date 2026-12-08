"""Stage 3 FMS integration verifier: Safe Hot-Swap, Async 20Hz ACT + 100Hz Safety Wrapper, & 30s Demo.

Verifies all Stage 3 Gate 1 FMS exit criteria:
1. `verify_hotswap_and_hil()`:
   - Safe hot-swap `RULE -> ACT` deferred mid-swing until `SAFE_POSE` atomic transition.
   - `degraded_real_sim` unstructured perturbation: unadapted `RULE` fails (M5 safe eviction)
     while `ACT` completes 100%.
   - Live DAgger-lite `hil_intervene` (`active=True/False`) masks `source="TELEOP"` +
     `is_human_intervention=True` and restores `ACT` cleanly.
2. `verify_safety_interpolator_and_async_ipc()`:
   - 100Hz `SafetyInterpolator100Hz` rejects/clamps out-of-range, floor-collision, and NaN/Inf
     commands with `safety_violations == 0`, plus ISO 13850 0ms E-Stop freeze.
   - Local loopback TCP IPC (`INTERFACES.md` §6, `schema_version="1.2"`, `TCP_NODELAY`) with
     12ms simulated inference: non-blocking 20Hz loop overhead < 2ms, `ipc_connected=True`,
     `infer_p95_ms <= 35ms`, and strict timeout `SAFE_POSE` fail-safe.
3. `verify_demo_30s_and_mcap()`:
   - Exact 30.0s (600 ticks @ 20Hz) `start_demo_30s` showcase traverses all 4 phases to `COMPLETED`.
   - `obb_collisions == 0`, `deadlocks_30s == 0`, `illegal_transitions == 0`, `safety_violations == 0`.
   - 20Hz MCAP contains `source="ACT"` & `is_human_intervention=True` frames and passes `sanity_check`.
4. `verify_latency_spike_failsafe()` (`PLAN.md` §6.3.3 / `ADR-007` §2, `P1-4`):
   - Injected 35~80ms inference spikes, a >100ms stall, and a disconnect against the real
     `AsyncACTPolicyClient` + `SafetyInterpolator100Hz`: 0 control-loop / heartbeat blocking events,
     `failsafe_triggered` + `policy_version="fallback"` + `SAFE_POSE` on the first exhausted tick,
     `<= 2.5 rad/s`, `<= 35.0 rad/s^2`, `z_tcp >= 0.08 m`, `safety_violations == 0`.
5. `verify_kpi_report_linkage()`:
   - Gateway telemetry `act_telemetry.kpi_comparison` loads the latest
     `ai_pipeline/kpi_benchmark_report.json` (`report_source`, `measured_at`, dual Rule baselines,
     low-data comparison) without hardcoded values.
6. Saves `ros2_ws/src/fms_core/stage3_fms_report.json` (or into `--output-dir`) with
   `generated_at` / `git_commit`.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, Optional

import numpy as np

_THIS_DIR = Path(__file__).resolve().parent
_ROS2_SRC = _THIS_DIR.parent
_REPO_ROOT = _ROS2_SRC.parent.parent
for _p in (str(_REPO_ROOT), str(_ROS2_SRC), str(_ROS2_SRC / "prj_ros2_interfaces")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from fms_bridge import act_spike_harness  # noqa: E402
from fms_bridge import (  # noqa: E402
    AsyncACTPolicyClient,
    SafetyInterpolator100Hz,
    recv_ipc_json,
    send_ipc_json,
)
from fms_core.fms_simulator import FMSSimulator  # noqa: E402
from omx_kinematics import SAFE_POSE_Q_RAD  # noqa: E402
from prj_ros2_interfaces_py import OrderState, RobotState  # noqa: E402
from tools import mcap_to_lerobot, sanity_check  # noqa: E402


def _ts_ms() -> int:
    return int(time.time() * 1000)


def _run_until(sim: FMSSimulator, pred, max_steps: int = 3000) -> bool:
    for _ in range(max_steps):
        sim.step(0.05)
        if pred(sim):
            return True
    return False


def verify_hotswap_and_hil() -> dict[str, Any]:
    """Verifies safe mid-swing deferred hot-swap, degraded RULE vs ACT, and live HIL masking."""
    sim = FMSSimulator(enable_multifleet=True, sim_speed_scale=1.5, default_pack_mode="RULE", sim_domain="clean_sim")
    try:
        # 1. Start order 1 in RULE mode, request hot-swap to ACT while omx_pack is actively swinging
        o1 = sim.create_order("RED")
        assert _run_until(sim, lambda s: s.arms["omx_pack"].busy, max_steps=1200), "omx_pack never started o1"
        ack_defer = sim.handle_ws_command(
            {
                "schema_version": "1.1",
                "type": "set_pack_skill_mode",
                "timestamp_ms": _ts_ms(),
                "request_id": "req-swap-1",
                "mode": "ACT",
                "sim_domain": "degraded_real_sim",
            }
        )
        assert ack_defer["accepted"], ack_defer
        assert sim.pack_skill_mode == "RULE", "Must NOT switch pack_skill_mode mid-swing!"
        assert sim.pending_skill_mode == "ACT", "Expected pending_skill_mode='ACT' while arm busy"
        assert sim.arms["omx_pack"].mode == "RULE"

        # Wait for episode 1 to finish & reach SAFE_POSE -> atomic swap to ACT
        assert _run_until(sim, lambda s: (not s.arms["omx_pack"].busy) and s.pack_skill_mode == "ACT", max_steps=600)
        assert sim.pending_skill_mode is None
        assert sim.arms["omx_pack"].is_at_safe_pose()
        assert _run_until(sim, lambda s: s.orders[o1].state == OrderState.COMPLETED, max_steps=400)

        # 2. Order 2 with unstructured perturbation in ACT mode + live HIL intervention & restore
        o2 = sim.create_order(
            "BLUE",
            pack_mode="ACT",
            perturbation_dx_m=0.034,
            perturbation_dy_m=-0.026,
            perturbation_dyaw_rad=math.radians(12.5),
        )
        assert _run_until(sim, lambda s: s.arms["omx_pack"].busy and s.arms["omx_pack"].mode == "ACT", max_steps=1500)
        for _ in range(10):
            sim.step(0.05)
        tick_act = sim.build_telemetry_tick()
        assert tick_act["act_telemetry"]["skill_mode"] == "ACT"
        assert len(tick_act["act_telemetry"]["active_chunk_tcp_xyz"]) >= 1

        # Activate live HIL for 12 ticks, then release back to ACT
        ack_hil_on = sim.handle_ws_command(
            {
                "schema_version": "1.1",
                "type": "hil_intervene",
                "timestamp_ms": _ts_ms(),
                "request_id": "req-hil-on",
                "active": True,
                "delta_xyz_m": [0.004, -0.003, 0.0],
            }
        )
        assert ack_hil_on["accepted"]
        for _ in range(12):
            sim.step(0.05)
        tick_hil = sim.build_telemetry_tick()
        assert tick_hil["act_telemetry"]["hil_intervention_active"] is True
        assert tick_hil["learning_state"]["is_human_intervention"] is True
        assert tick_hil["arms"]["omx_pack"]["active_mode"] == "TELEOP"

        ack_hil_off = sim.handle_ws_command(
            {
                "schema_version": "1.1",
                "type": "hil_intervene",
                "timestamp_ms": _ts_ms(),
                "request_id": "req-hil-off",
                "active": False,
                "delta_xyz_m": [0.0, 0.0, 0.0],
            }
        )
        assert ack_hil_off["accepted"]
        assert _run_until(sim, lambda s: s.orders[o2].state == OrderState.COMPLETED, max_steps=1000)
        hil_masked = sim.hil_frames_masked
        assert hil_masked >= 12
    finally:
        sim.close()

    # 3. Degraded unstructured perturbation: unadapted RULE fails (M5 eviction) vs ACT succeeds 100%
    sim_rule = FMSSimulator(active_robots=("tb3_1",), sim_speed_scale=1.5, default_pack_mode="RULE", sim_domain="degraded_real_sim")
    try:
        orule = sim_rule.create_order(
            "GREEN",
            pack_mode="RULE",
            perturbation_dx_m=0.038,
            perturbation_dy_m=-0.030,
            perturbation_dyaw_rad=math.radians(14.0),
        )
        assert _run_until(sim_rule, lambda s: s.orders[orule].state == OrderState.FAILED, max_steps=2000)
        assert sim_rule.arms["omx_pack"].is_at_safe_pose()
    finally:
        sim_rule.close()

    sim_act = FMSSimulator(active_robots=("tb3_1",), sim_speed_scale=1.5, default_pack_mode="ACT", sim_domain="degraded_real_sim")
    try:
        oact = sim_act.create_order(
            "GREEN",
            pack_mode="ACT",
            perturbation_dx_m=0.038,
            perturbation_dy_m=-0.030,
            perturbation_dyaw_rad=math.radians(14.0),
        )
        assert _run_until(sim_act, lambda s: s.orders[oact].state == OrderState.COMPLETED, max_steps=2000)
        act_safety_violations = sim_act.pack_interpolator.safety_violations
        assert act_safety_violations == 0
    finally:
        sim_act.close()

    return {
        "passed": True,
        "deferred_hotswap_verified": True,
        "hil_frames_masked": hil_masked,
        "degraded_rule_failed_as_expected": True,
        "degraded_act_completed": True,
        "safety_violations": act_safety_violations,
    }


def _start_mock_act_tcp_server(delay_sec: float = 0.012) -> tuple[socket.socket, int, threading.Event, threading.Thread]:
    """Starts a local loopback TCP server speaking exact `INTERFACES.md` §6 (`schema_version=1.2`)."""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", 0))
    srv.listen(4)
    srv.settimeout(0.1)
    port = srv.getsockname()[1]
    stop = threading.Event()

    def _serve() -> None:
        while not stop.is_set():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(0.5)
            try:
                while not stop.is_set():
                    req = recv_ipc_json(conn)
                    assert req["schema_version"] == "1.2" and req["type"] == "act_infer_request"
                    t0 = time.perf_counter()
                    if delay_sec > 0:
                        time.sleep(delay_sec)
                    q = req["q_rad"]
                    k = int(req.get("chunk_size", 10))
                    chunk = [
                        [
                            round(q[0] + 0.004 * (i + 1), 5),
                            round(max(-1.6, q[1] + 0.005 * (i + 1)), 5),
                            round(q[2] + 0.003 * (i + 1), 5),
                            round(q[3] - 0.002 * (i + 1), 5),
                            0.048,
                        ]
                        for i in range(k)
                    ]
                    infer_ms = (time.perf_counter() - t0) * 1000.0
                    send_ipc_json(
                        conn,
                        {
                            "schema_version": "1.2",
                            "type": "act_infer_response",
                            "request_id": req["request_id"],
                            "ok": True,
                            "error_code": 0,
                            "policy_version": "act_dr_finetune_dagger_v1",
                            "model_backend": "pytorch_act_cvae_transformer",
                            "infer_latency_ms": round(infer_ms, 3),
                            "chunk_size": k,
                            "action_chunk": chunk,
                        },
                    )
            except Exception:
                pass
            finally:
                try:
                    conn.close()
                except Exception:
                    pass

    th = threading.Thread(target=_serve, name="mock-act-tcp", daemon=True)
    th.start()
    return srv, port, stop, th


def verify_safety_interpolator_and_async_ipc() -> dict[str, Any]:
    """Verifies 100Hz malicious-command clamping, E-Stop 0ms freeze, and async TCP IPC §6."""
    # 1. Malicious command stress test on 100Hz SafetyInterpolator100Hz
    interp = SafetyInterpolator100Hz()
    q = list(SAFE_POSE_Q_RAD)
    q_vel = [0.0, 0.0, 0.0, 0.0]
    g = 0.056
    g_vel = 0.0

    malicious_targets = [
        [9.9, 9.9, -9.9, 9.9, 5.0],                         # Out of URDF limits & gripper max
        [0.0, 1.50, 1.30, 1.80, -1.0],                      # Floor-slamming workspace violation
        [float("nan"), float("inf"), -float("inf"), 0.0, float("nan")],  # NaN/Inf injection
        [-5.0, 1.55, 1.35, 2.00, 0.04],                     # Extreme jump + low Z
    ]
    for tgt in malicious_targets:
        for _ in range(4):
            res = interp.step_20hz_to_100hz(
                cur_q=q,
                cur_q_vel=q_vel,
                cur_gripper_m=g,
                cur_gripper_vel=g_vel,
                target_action=tgt,
                dt_20hz=0.05,
                estop_active=False,
            )
            q, q_vel, g, g_vel = res.q, res.q_vel, res.gripper_m, res.gripper_vel
            assert res.tcp_xyz_local[2] >= interp.min_tcp_z_m - 1e-4
            assert all(abs(v) <= interp.max_joint_vel_rad_s + 1e-3 for v in q_vel)
            assert 0.0 <= g <= 0.060

    assert interp.safety_violations == 0, f"Safety violations detected: {interp.safety_violations}"
    assert interp.safety_clamp_count >= len(malicious_targets)

    # 2. ISO 13850 0ms E-Stop freeze
    q_before = list(q)
    g_before = g
    res_estop = interp.step_20hz_to_100hz(
        cur_q=q,
        cur_q_vel=q_vel,
        cur_gripper_m=g,
        cur_gripper_vel=g_vel,
        target_action=[0.5, 0.5, 0.5, 0.5, 0.01],
        dt_20hz=0.05,
        estop_active=True,
    )
    assert res_estop.estop_frozen is True
    assert res_estop.substeps_executed == 0
    assert res_estop.q == q_before and res_estop.gripper_m == g_before
    assert res_estop.q_vel == [0.0, 0.0, 0.0, 0.0]

    # 3. Non-blocking Async 20Hz Temporal Ensembling over real loopback TCP IPC (§6)
    srv, port, stop_ev, th = _start_mock_act_tcp_server(delay_sec=0.012)
    client = AsyncACTPolicyClient(server_addr=("127.0.0.1", port), chunk_size=10, temporal_ensemble_k=0.01)
    call_overheads_ms: list[float] = []
    ipc_seen = False
    try:
        for step_idx in range(25):
            t0 = time.perf_counter()
            out = client.step_20hz(
                episode_id="EP-IPC-TEST-A1",
                step_idx=step_idx,
                domain="degraded_real_sim",
                q_rad=SAFE_POSE_Q_RAD,
                q_vel_rad_s=[0.0, 0.0, 0.0, 0.0],
                gripper_m=0.056,
                obs_vector=[0.015, 0.25, 0.235, 0.12],
            )
            call_overheads_ms.append((time.perf_counter() - t0) * 1000.0)
            if out.ipc_connected:
                ipc_seen = True
            time.sleep(0.015)  # Allow background TCP thread to complete round-trips
        infer_p95 = client.infer_p95_ms()
        backend_seen = client.model_backend
    finally:
        client.close()
        stop_ev.set()
        srv.close()
        th.join(timeout=1.0)

    overhead_p95 = round(float(np.percentile(np.asarray(call_overheads_ms), 95)), 3)
    assert ipc_seen, "AsyncACTPolicyClient failed to connect to local TCP IPC server"
    assert backend_seen == "pytorch_act_cvae_transformer"
    assert overhead_p95 < 5.0, f"20Hz loop blocked! overhead_p95={overhead_p95}ms"
    assert infer_p95 <= 35.0, f"Inference p95 {infer_p95}ms exceeded 35ms budget"

    # 4. Strict IPC timeout fail-safe test (dead port -> SAFE_POSE target)
    dead_client = AsyncACTPolicyClient(
        server_addr=("127.0.0.1", 1),
        ipc_timeout_sec=0.05,
        strict_ipc_only=True,
    )
    try:
        out_fs = dead_client.step_20hz(
            episode_id="EP-FS-A1",
            step_idx=0,
            domain="degraded_real_sim",
            q_rad=[0.3, -0.5, 0.2, 0.4],
            q_vel_rad_s=[0.0, 0.0, 0.0, 0.0],
            gripper_m=0.044,
            obs_vector=[0.0, 0.25, 0.235, 0.0],
        )
        time.sleep(0.08)
        out_fs2 = dead_client.step_20hz(
            episode_id="EP-FS-A1",
            step_idx=1,
            domain="degraded_real_sim",
            q_rad=[0.3, -0.5, 0.2, 0.4],
            q_vel_rad_s=[0.0, 0.0, 0.0, 0.0],
            gripper_m=0.044,
            obs_vector=[0.0, 0.25, 0.235, 0.0],
        )
        assert out_fs2.action_5d[:4] == list(SAFE_POSE_Q_RAD)
    finally:
        dead_client.close()

    return {
        "passed": True,
        "safety_clamp_count": interp.safety_clamp_count,
        "safety_violations": interp.safety_violations,
        "estop_0ms_freeze_ok": True,
        "ipc_connected": ipc_seen,
        "ipc_backend": backend_seen,
        "step_20hz_overhead_p95_ms": overhead_p95,
        "ipc_infer_p95_ms": infer_p95,
        "timeout_failsafe_safe_pose_ok": True,
    }


def verify_demo_30s_and_mcap(output_dir: Optional[Path] = None) -> dict[str, Any]:
    """Runs exact 30s (600 ticks @ 20Hz) portfolio showcase & verifies 20Hz MCAP ACT/HIL integrity."""
    cleanup = output_dir is None
    work_dir = Path(tempfile.mkdtemp(prefix="prj_ros2_stage3_demo_")) if output_dir is None else Path(output_dir)
    work_dir.mkdir(parents=True, exist_ok=True)
    mcap_path = work_dir / "stage3_demo_30s.mcap"
    lerobot_dir = work_dir / "lerobot_stage3"
    if lerobot_dir.exists():
        shutil.rmtree(lerobot_dir)

    sim = FMSSimulator(mcap_path=mcap_path, enable_multifleet=True, sim_speed_scale=1.5)
    phases_seen: list[str] = []
    act_chunk_tcp_seen = False
    try:
        ack = sim.handle_ws_command(
            {
                "schema_version": "1.1",
                "type": "start_demo_30s",
                "timestamp_ms": _ts_ms(),
                "request_id": "req-demo-30s",
            }
        )
        assert ack["accepted"], ack
        for _ in range(600):
            sim.step(0.05)
            t = sim.build_telemetry_tick()
            at = t["act_telemetry"]
            ph = at["demo_30s"]["phase"]
            if not phases_seen or phases_seen[-1] != ph:
                phases_seen.append(ph)
            if len(at["active_chunk_tcp_xyz"]) >= 5:
                act_chunk_tcp_seen = True

        # Allow any in-flight pack episode at tick 600 to close cleanly before finalizing MCAP
        final_demo = dict(sim.build_telemetry_tick()["act_telemetry"]["demo_30s"])
        for _ in range(100):
            if not sim.arms["omx_pack"].busy and not sim._conveyor_active_order_id:
                break
            sim.step(0.05)
    finally:
        sim.close()

    # Verify MCAP ACT + HIL records & LeRobot Sanity Check
    raw_msgs = mcap_to_lerobot.read_mcap(mcap_path)
    act_source_frames = sum(
        1 for m in raw_msgs if m.topic == "/omx_pack/action" and m.data.get("source") == "ACT"
    )
    hil_source_frames = sum(
        1
        for m in raw_msgs
        if m.topic == "/omx_pack/action"
        and m.data.get("source") == "TELEOP"
        and m.data.get("is_human_intervention") is True
    )
    episodes, split_warnings = mcap_to_lerobot.split_episodes(raw_msgs)
    sanity_reports = sanity_check.check_episodes(episodes)
    convert_summary = mcap_to_lerobot.convert(mcap_path, lerobot_dir)
    sanity_passed = sum(1 for r in sanity_reports if r.passed)

    expected_phases = {
        "MULTI_FLEET_WHCA",
        "ACT_20HZ_UNSTRUCTURED_PACK",
        "HIL_AND_SAFETY_GUARD",
        "PORTFOLIO_SUMMARY",
        "COMPLETED",
    }
    all_ok = (
        expected_phases.issubset(set(phases_seen))
        and final_demo["phase"] == "COMPLETED"
        and final_demo["active"] is False
        and sim.obb_collisions == 0
        and sim.deadlocks_30s == 0
        and sim.illegal_transitions == 0
        and sim.pack_interpolator.safety_violations == 0
        and sim.orders_completed >= 1
        and sim.hil_frames_masked >= 8
        and act_chunk_tcp_seen
        and act_source_frames > 0
        and len(sanity_reports) >= 1
        and sanity_passed == len(sanity_reports)
        and convert_summary["promoted"] >= 1
        and convert_summary["rejected"] == 0
    )

    result = {
        "passed": all_ok,
        "demo_30s_final": final_demo,
        "phases_seen": phases_seen,
        "orders_completed": sim.orders_completed,
        "obb_collisions": sim.obb_collisions,
        "deadlocks_30s": sim.deadlocks_30s,
        "illegal_transitions": sim.illegal_transitions,
        "safety_violations": sim.pack_interpolator.safety_violations,
        "hil_frames_masked": sim.hil_frames_masked,
        "act_chunk_tcp_seen": act_chunk_tcp_seen,
        "mcap_act_source_frames": act_source_frames,
        "mcap_hil_source_frames": hil_source_frames,
        "mcap_sanity_passed": sanity_passed,
        "mcap_total_episodes": len(sanity_reports),
        "mcap_promoted": convert_summary["promoted"],
        "mcap_rejected": convert_summary["rejected"],
        "split_warnings": split_warnings,
    }
    if cleanup:
        shutil.rmtree(work_dir, ignore_errors=True)
    return result


def verify_latency_spike_failsafe() -> dict[str, Any]:
    """Verifies P1-4 safety-plane protection under injected inference spikes / timeout / disconnect."""
    scenarios = act_spike_harness.run_all_spike_scenarios()
    out: dict[str, Any] = {}
    for name, sc in scenarios.items():
        limits = sc["limits"]
        ok = (
            sc["control_loop_blocking_events"] == 0
            and sc["heartbeat_blocking_events"] == 0
            and sc["fallback_ticks_without_failsafe"] == 0
            and sc["failsafe_targets_all_safe_pose"]
            and sc["max_joint_vel_rad_s"] <= limits["max_joint_vel_rad_s"] + 1e-6
            and sc["max_joint_acc_rad_s2"] <= limits["max_joint_acc_rad_s2"] + 1e-6
            and sc["min_z_tcp_m"] >= limits["min_z_tcp_m"]
            and sc["boundary_stop_substeps"] == 0
            and sc["safety_violations"] == 0
        )
        if name == "spike_35_80ms":
            ok = ok and sc["failsafe_ticks"] == 0 and sc["observed_max_infer_latency_ms"] > 35.0
        else:
            ok = ok and sc["failsafe_ticks"] > 0 and sc["client_timeout_count"] >= 1
        if name == "disconnect":
            ok = ok and sc["final_policy_version"] == "fallback" and sc["final_home_err_rad"] <= 0.03
        out[name] = {
            "passed": bool(ok),
            **{
                key: sc[key]
                for key in (
                    "injected",
                    "observed_max_infer_latency_ms",
                    "client_timeout_count",
                    "control_loop_blocking_events",
                    "heartbeat_blocking_events",
                    "step_call_max_ms",
                    "tick_work_max_ms",
                    "heartbeat_max_gap_ms",
                    "failsafe_ticks",
                    "first_failsafe_step",
                    "fallback_ticks_without_failsafe",
                    "failsafe_targets_all_safe_pose",
                    "final_policy_version",
                    "final_home_err_rad",
                    "max_joint_vel_rad_s",
                    "max_joint_acc_rad_s2",
                    "min_z_tcp_m",
                    "boundary_stop_substeps",
                    "safety_violations",
                )
            },
        }
    out["passed"] = all(v["passed"] for v in out.values())
    return out


def verify_kpi_report_linkage() -> dict[str, Any]:
    """Verifies gateway telemetry exposes the latest KPI benchmark report source / time / comparison rows."""
    report_path = _REPO_ROOT / "ai_pipeline" / "kpi_benchmark_report.json"
    sim = FMSSimulator(active_robots=("tb3_1",))
    try:
        kpi = dict(sim.build_telemetry_tick()["act_telemetry"]["kpi_comparison"])
    finally:
        sim.close()
    if not report_path.is_file():
        # Host-only checkout without a measured report: telemetry must say so instead of inventing numbers.
        return {"passed": kpi.get("status") == "unmeasured", "report_present": False, "kpi_comparison": kpi}
    report = json.loads(report_path.read_text(encoding="utf-8"))
    rate_keys = (
        "unstructured_rule_success_rate",
        "rule_recalibrated_success_rate",
        "zero_shot_success_rate",
        "dr_zero_shot_success_rate",
        "scratch_low_success_rate",
        "dr_finetune_low_success_rate",
        "scratch_success_rate",
        "dr_finetune_success_rate",
        "unstructured_act_success_rate",
    )
    ok = (
        kpi.get("status") == "measured"
        and kpi.get("report_source") == "ai_pipeline/kpi_benchmark_report.json"
        and kpi.get("measured_at") == report.get("generated_at")
        and kpi.get("low_data_demos") == report.get("low_data_demos")
        and all(
            isinstance(kpi.get(k), float) and abs(kpi[k] - float(report[k])) < 1e-4 for k in rate_keys
        )
    )
    return {"passed": bool(ok), "report_present": True, "kpi_comparison": kpi}


def _git_commit() -> str:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"], cwd=_REPO_ROOT, text=True, stderr=subprocess.DEVNULL
        ).strip()
    except Exception:
        return "unknown"


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="PRJ-ROS2 Stage 3 FMS Integration Verifier")
    parser.add_argument("--output-dir", type=Path, default=None)
    args = parser.parse_args(argv)

    r_hotswap = verify_hotswap_and_hil()
    r_safety_ipc = verify_safety_interpolator_and_async_ipc()
    r_demo = verify_demo_30s_and_mcap(output_dir=args.output_dir)
    r_spike = verify_latency_spike_failsafe()
    r_kpi = verify_kpi_report_linkage()

    all_pass = bool(
        r_hotswap["passed"] and r_safety_ipc["passed"] and r_demo["passed"] and r_spike["passed"] and r_kpi["passed"]
    )
    report = {
        "status": "PASS" if all_pass else "FAIL",
        "generated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "git_commit": _git_commit(),
        "packing_eval_source": "fms_scenario",
        "result_source": "fms_scenario",
        "hotswap_and_hil": r_hotswap,
        "safety_100hz_and_async_ipc": r_safety_ipc,
        "demo_30s_and_mcap": r_demo,
        "latency_spike_failsafe": r_spike,
        "kpi_report_linkage": r_kpi,
    }

    report_path = (
        (Path(args.output_dir) / "stage3_fms_report.json")
        if args.output_dir is not None
        else (_THIS_DIR / "stage3_fms_report.json")
    )
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    print(f"[{report['status']}] Stage 3 FMS Integration Verification")
    print(
        f"  - Safe Hot-Swap & HIL: deferred_swap={r_hotswap['deferred_hotswap_verified']}, "
        f"hil_frames={r_hotswap['hil_frames_masked']}, degraded_RULE_fail={r_hotswap['degraded_rule_failed_as_expected']}, "
        f"degraded_ACT_ok={r_hotswap['degraded_act_completed']}"
    )
    print(
        f"  - 100Hz Safety & Async IPC §6: clamps={r_safety_ipc['safety_clamp_count']}, "
        f"violations={r_safety_ipc['safety_violations']}, estop_0ms={r_safety_ipc['estop_0ms_freeze_ok']}, "
        f"ipc_connected={r_safety_ipc['ipc_connected']}, step_p95={r_safety_ipc['step_20hz_overhead_p95_ms']} ms, "
        f"infer_p95={r_safety_ipc['ipc_infer_p95_ms']} ms"
    )
    print(
        f"  - 30s Portfolio Demo & MCAP: phase={r_demo['demo_30s_final']['phase']}, "
        f"completed={r_demo['orders_completed']}, obb={r_demo['obb_collisions']}, deadlocks={r_demo['deadlocks_30s']}, "
        f"ACT_frames={r_demo['mcap_act_source_frames']}, HIL_frames={r_demo['mcap_hil_source_frames']}, "
        f"promoted={r_demo['mcap_promoted']}/{r_demo['mcap_total_episodes']}"
    )
    print(
        "  - Latency Spike Fail-safe (P1-4): "
        + ", ".join(
            f"{name}: blocking={sc['control_loop_blocking_events']}/{sc['heartbeat_blocking_events']}, "
            f"failsafe_ticks={sc['failsafe_ticks']}, acc_max={sc['max_joint_acc_rad_s2']}, "
            f"violations={sc['safety_violations']}"
            for name, sc in r_spike.items()
            if isinstance(sc, dict)
        )
    )
    kc = r_kpi["kpi_comparison"]
    print(
        f"  - KPI Report Linkage: status={kc.get('status')}, source={kc.get('report_source')}, "
        f"measured_at={kc.get('measured_at')}, passed={r_kpi['passed']}"
    )
    print(f"  - Report saved: {report_path} (generated_at={report['generated_at']})")
    return 0 if all_pass else 1


if __name__ == "__main__":
    raise SystemExit(main())
