"""Regression tests for Stage 3 Core Fixes: P1-1, P1-2, P1-3, P2-1, P2-2.

Runs on both host Python and `.venv` Python (MuJoCo physics integration sub-test runs when `mujoco` is installed).
All TCP tests use ephemeral port 0 so they never attach to any leftover listener on port 18765.
"""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
import re
import socket
import sys
import tempfile
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
ROS2_SRC = ROOT / "ros2_ws" / "src"
IFACE_PKG = ROS2_SRC / "prj_ros2_interfaces"
for _p in (str(ROOT), str(ROS2_SRC), str(IFACE_PKG)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from fms_bridge.act_async_client import (  # noqa: E402
    AsyncACTPolicyClient,
    _InProcessACTChunkGenerator,
    recv_ipc_json,
    send_ipc_json,
)
from fms_bridge.safety_interpolator_100hz import (  # noqa: E402
    DEFAULT_MAX_JOINT_ACC_RAD_S2,
    DEFAULT_MAX_JOINT_VEL_RAD_S,
)
from fms_core.fms_simulator import (  # noqa: E402
    ACT_PACK_MAX_STEPS,
    FMSSimulator,
    PACK_EVAL_SOURCE_MUJOCO,
    PACK_EVAL_SOURCE_SCENARIO,
    PACK_TRAY_DEFAULT_LOCAL_XY,
    _ArmRuntime,
)
from prj_ros2_interfaces_py import (  # noqa: E402
    OrderState,
    RobotState,
    SAFE_POSE_Q_RAD,
    SAFE_POSE_TOL_RAD,
)

HAS_MUJOCO = importlib.util.find_spec("mujoco") is not None


def _start_constant_chunk_server(
    action_5d: list[float],
    *,
    policy_version: str = "act_dr_finetune_dagger_v1",
    delay_sec: float = 0.0,
) -> tuple[socket.socket, int, threading.Event, threading.Thread]:
    """Starts an isolated ephemeral-port TCP server returning a constant K-step chunk."""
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
                    if delay_sec > 0.0:
                        time.sleep(delay_sec)
                    k = int(req.get("chunk_size", 10))
                    send_ipc_json(
                        conn,
                        {
                            "schema_version": "1.2",
                            "type": "act_infer_response",
                            "request_id": req["request_id"],
                            "ok": True,
                            "error_code": 0,
                            "policy_version": policy_version,
                            "model_backend": "pytorch_act_cvae_transformer",
                            "infer_latency_ms": round(delay_sec * 1000.0 + 0.5, 3),
                            "chunk_size": k,
                            "action_chunk": [list(action_5d) for _ in range(k)],
                        },
                    )
            except Exception:
                pass
            finally:
                try:
                    conn.close()
                except Exception:
                    pass

    th = threading.Thread(target=_serve, name="test-const-act-srv", daemon=True)
    th.start()
    return srv, port, stop, th


class TestP1_1_ActCapHomingAndHomeErr(unittest.TestCase):
    def test_act_pack_max_steps_at_least_120_and_no_teleport_homing(self) -> None:
        self.assertGreaterEqual(ACT_PACK_MAX_STEPS, 120)

        # Target pose deliberately far from SAFE_POSE (q1=1.2 rad vs 0.0 rad)
        far_pose = [1.2, -0.35, 0.55, 0.50, 0.044]
        srv, port, stop_ev, th = _start_constant_chunk_server(far_pose, delay_sec=0.001)
        sim = FMSSimulator(
            active_robots=("tb3_1",),
            sim_speed_scale=1.5,
            default_pack_mode="ACT",
            sim_domain="clean_sim",
            act_server_addr=("127.0.0.1", port),
        )
        try:
            oid = sim.create_order("RED", pack_mode="ACT")
            # Advance until omx_pack starts ACT packing
            started = False
            for _ in range(1500):
                sim.step(0.05)
                if sim.arms["omx_pack"].busy and sim.arms["omx_pack"].mode == "ACT":
                    started = True
                    break
            self.assertTrue(started, "omx_pack never started ACT packing")

            max_act_step_seen = 0
            saw_returning_phase = False
            saw_nonzero_home_err_in_telemetry = False
            prev_q = list(sim.arms["omx_pack"].q)
            prev_v = list(sim.arms["omx_pack"].q_vel)
            dt = 0.05

            for step_i in range(400):
                sim.step(dt)
                if step_i == 0:
                    deadline = time.perf_counter() + 0.5
                    while len(sim.act_client._chunk_buffer) == 0 and time.perf_counter() < deadline:
                        time.sleep(0.005)
                elif step_i % 5 == 0 and sim.arms["omx_pack"].busy and not sim.arms["omx_pack"].returning_to_safe_pose:
                    time.sleep(0.002)
                arm = sim.arms["omx_pack"]
                max_act_step_seen = max(max_act_step_seen, arm.act_step_idx)
                # Verify no teleportation: per-tick delta must stay within max_joint_vel * dt
                max_dq = max(abs(a - b) for a, b in zip(arm.q, prev_q))
                self.assertLessEqual(
                    max_dq,
                    DEFAULT_MAX_JOINT_VEL_RAD_S * dt + 1e-3,
                    f"Teleport jump detected: dq={max_dq:.4f} rad in {dt}s",
                )
                # Verify velocity bound
                self.assertTrue(
                    all(abs(v) <= DEFAULT_MAX_JOINT_VEL_RAD_S + 1e-3 for v in arm.q_vel),
                    f"Joint vel exceeded limit: {arm.q_vel}",
                )
                if arm.returning_to_safe_pose:
                    saw_returning_phase = True
                    # While returning via 100Hz interpolator, safety_state & telemetry must reflect real home_err
                    ss = sim.build_safety_state()
                    tk = sim.build_telemetry_tick()
                    real_err = arm.max_home_err()
                    self.assertAlmostEqual(ss["heartbeats"]["omx_pack"]["max_joint_home_err_rad"], real_err, places=5)
                    self.assertAlmostEqual(tk["arms"]["omx_pack"]["max_joint_home_err_rad"], real_err, places=5)
                    if real_err > SAFE_POSE_TOL_RAD:
                        saw_nonzero_home_err_in_telemetry = True
                        self.assertFalse(ss["heartbeats"]["omx_pack"]["safe_pose_verified"])
                prev_q = list(arm.q)
                prev_v = list(arm.q_vel)
                if not arm.busy and sim.orders[oid].state in (OrderState.CONVEYOR_OUT, OrderState.COMPLETED):
                    break

            self.assertGreaterEqual(max_act_step_seen, ACT_PACK_MAX_STEPS)
            self.assertTrue(saw_returning_phase, "Expected 100Hz returning_to_safe_pose phase instead of teleport")
            self.assertTrue(saw_nonzero_home_err_in_telemetry)
            self.assertLessEqual(sim.arms["omx_pack"].max_home_err(), SAFE_POSE_TOL_RAD)
            self.assertEqual(sim.pack_interpolator.safety_violations, 0)

            # Confirm final heartbeat carries actual max_home_err() (<= SAFE_POSE_TOL_RAD)
            hb = sim.safety._heartbeats["omx_pack"]
            self.assertIsNotNone(hb)
            self.assertAlmostEqual(hb.max_joint_home_err_rad, sim.arms["omx_pack"].max_home_err(), places=6)
            self.assertTrue(hb.safe_pose_verified)
            _ = prev_v
        finally:
            sim.close()
            stop_ev.set()
            srv.close()
            th.join(timeout=1.0)

    def test_wait_clear_interlock_tracks_real_homing_convergence(self) -> None:
        sim = FMSSimulator(active_robots=("tb3_1",))
        try:
            sim.step(0.05)  # Publish initial fresh heartbeats
            r = sim.robots["tb3_1"]
            arm = sim.arms["omx_pack"]

            # Put tb3_1 in PACK_A in WAIT_CLEAR while omx_pack is displaced and homing
            sim._unlock_cell(r.current_cell, r.robot_id)
            r.current_cell = "PACK_A"
            sim._lock_cell("PACK_A", r.robot_id)
            r.sm.state = RobotState.WAIT_CLEAR
            r.wait_clear_since = sim.sim_time
            r.rear_lidar_clear = True

            arm.q = [1.1, -0.2, 0.6, 0.4]
            arm.q_vel = [0.0, 0.0, 0.0, 0.0]
            arm.needs_homing = True
            sim.safety.set_workspace_lock("omx_pack", True)
            sim.safety.set_workspace_lock("PACK_A", True)

            blocked_while_homing = False
            undocked = False
            prev_q = list(arm.q)
            for _ in range(120):
                sim.step(0.05)
                max_dq = max(abs(a - b) for a, b in zip(arm.q, prev_q))
                self.assertLessEqual(max_dq, DEFAULT_MAX_JOINT_VEL_RAD_S * 0.05 + 1e-3)
                prev_q = list(arm.q)
                if arm.max_home_err() > SAFE_POSE_TOL_RAD:
                    self.assertEqual(r.sm.state, RobotState.WAIT_CLEAR)
                    self.assertFalse(sim.safety.is_arm_safe_pose("omx_pack", sim.sim_time))
                    blocked_while_homing = True
                elif r.sm.state == RobotState.UNDOCKING:
                    undocked = True
                    break

            self.assertTrue(blocked_while_homing, "WAIT_CLEAR should remain blocked while homing error > tol")
            self.assertTrue(undocked, "WAIT_CLEAR should release to UNDOCKING once 100Hz homing converges")
            self.assertLessEqual(arm.max_home_err(), SAFE_POSE_TOL_RAD)
            self.assertEqual(sim.pack_interpolator.safety_violations, 0)
        finally:
            sim.close()


class TestP1_2_PackingEvalSource(unittest.TestCase):
    def test_default_fms_scenario_source_explicitly_labeled(self) -> None:
        sim = FMSSimulator(active_robots=("tb3_1",))
        try:
            sim.step(0.05)
            tick = sim.build_telemetry_tick()
            self.assertEqual(sim.packing_eval_source, PACK_EVAL_SOURCE_SCENARIO)
            self.assertEqual(tick["act_telemetry"]["packing_eval_source"], "fms_scenario")
            self.assertEqual(tick["act_telemetry"]["result_source"], "fms_scenario")
            self.assertEqual(tick["kpi"]["result_source"], "fms_scenario")
            self.assertEqual(tick["learning_state"]["packing_eval_source"], "fms_scenario")
        finally:
            sim.close()

    def test_dashboard_exposes_eval_source_badge_and_labels(self) -> None:
        html = (ROOT / "dashboard" / "index.html").read_text(encoding="utf-8")
        js = (ROOT / "dashboard" / "js" / "act_panel.js").read_text(encoding="utf-8")
        self.assertIn('id="act-eval-source"', html)
        self.assertIn("fms_scenario", js)
        self.assertIn("mujoco_physics", js)
        self.assertIn("kpi_eval", js)

    @unittest.skipUnless(HAS_MUJOCO, ".venv MuJoCo 환경 전용")
    def test_mujoco_physics_packing_eval_mode_integration(self) -> None:
        sim = FMSSimulator(
            active_robots=("tb3_1",),
            sim_speed_scale=1.5,
            default_pack_mode="RULE",
            sim_domain="clean_sim",
            packing_eval_mode=PACK_EVAL_SOURCE_MUJOCO,
        )
        try:
            self.assertEqual(sim.packing_eval_source, "mujoco_physics")
            self.assertIsNotNone(sim._mujoco_pack_env)
            oid = sim.create_order("RED", pack_mode="RULE")
            done = False
            for _ in range(1500):
                sim.step(0.05)
                if sim.last_pack_result["success"] is not None:
                    done = True
                    break
            self.assertTrue(done, f"Order {oid} never finished packing in mujoco_physics mode")
            tick = sim.build_telemetry_tick()
            self.assertEqual(tick["act_telemetry"]["packing_eval_source"], "mujoco_physics")
            self.assertEqual(tick["act_telemetry"]["result_source"], "mujoco_physics")
            self.assertEqual(tick["act_telemetry"]["last_pack_result"]["eval_source"], "mujoco_physics")
        finally:
            sim.close()


class TestP1_3_KpiComparisonNoHardcode(unittest.TestCase):
    def test_unmeasured_when_report_missing(self) -> None:
        with tempfile.TemporaryDirectory(prefix="prj-kpi-missing-") as td:
            missing_path = Path(td) / "does_not_exist.json"
            sim = FMSSimulator(active_robots=("tb3_1",), kpi_report_path=missing_path)
            try:
                self.assertIsNone(sim._kpi_comparison_cache)
                kpi = sim.build_telemetry_tick()["act_telemetry"]["kpi_comparison"]
                self.assertEqual(kpi["status"], "unmeasured")
                self.assertEqual(kpi["result_source"], "unmeasured")
                self.assertEqual(kpi["display_label"], "미측정")
                self.assertIsNone(kpi["report_source"])
                self.assertIsNone(kpi["measured_at"])
                for key in (
                    "unstructured_act_success_rate",
                    "unstructured_rule_success_rate",
                    "zero_shot_success_rate",
                    "scratch_success_rate",
                    "mean_infer_latency_ms",
                ):
                    self.assertIsNone(kpi[key], f"Expected None for {key} when unmeasured")
            finally:
                sim.close()

    def test_loaded_report_exposes_source_and_measured_at(self) -> None:
        with tempfile.TemporaryDirectory(prefix="prj-kpi-valid-") as td:
            report_path = Path(td) / "sample_kpi_report.json"
            report_path.write_text(
                json.dumps(
                    {
                        "generated_at": "2026-12-08T16:30:00+09:00",
                        "unstructured_act_success_rate": 0.94,
                        "unstructured_rule_success_rate": 0.35,
                        "zero_shot_success_rate": 0.12,
                        "scratch_success_rate": 0.88,
                        "mean_infer_latency_ms": 11.5,
                    }
                ),
                encoding="utf-8",
            )
            sim = FMSSimulator(active_robots=("tb3_1",), kpi_report_path=report_path)
            try:
                kpi = sim.build_telemetry_tick()["act_telemetry"]["kpi_comparison"]
                self.assertEqual(kpi["status"], "measured")
                self.assertEqual(kpi["result_source"], "kpi_eval")
                self.assertEqual(kpi["report_source"], "sample_kpi_report.json")
                self.assertEqual(kpi["measured_at"], "2026-12-08T16:30:00+09:00")
                self.assertAlmostEqual(kpi["unstructured_act_success_rate"], 0.94, places=4)
                self.assertAlmostEqual(kpi["unstructured_rule_success_rate"], 0.35, places=4)
                self.assertAlmostEqual(kpi["mean_infer_latency_ms"], 11.5, places=4)
            finally:
                sim.close()


class TestP2_1_FallbackBufferIsolation(unittest.TestCase):
    def test_fallback_does_not_pollute_act_ensemble_buffer_and_sets_policy_version(self) -> None:
        # 1. Start with a dead/unreachable port -> fallback occurs
        dead_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        dead_srv.bind(("127.0.0.1", 0))
        dead_port = dead_srv.getsockname()[1]
        dead_srv.close()

        client = AsyncACTPolicyClient(
            server_addr=("127.0.0.1", dead_port),
            chunk_size=10,
            ipc_timeout_sec=0.05,
            strict_ipc_only=False,
        )
        try:
            for s in range(5):
                out = client.step_20hz(
                    episode_id="EP-ISO-1",
                    step_idx=s,
                    domain="degraded_real_sim",
                    q_rad=SAFE_POSE_Q_RAD,
                    q_vel_rad_s=[0.0] * 4,
                    gripper_m=0.056,
                    obs_vector=[0.0, 0.25, 0.235, 0.0],
                )
                self.assertEqual(out.policy_version, "fallback")
                # Real ACT temporal ensemble buffer MUST remain completely empty during fallback!
                self.assertEqual(len(client._chunk_buffer), 0)
                self.assertGreater(len(client._fallback_chunk_buffer), 0)
                time.sleep(0.015)

            # 2. Now connect to a live mock ACT server returning a distinct target
            server_action = [0.42, -0.60, 0.50, 0.40, 0.032]
            srv, live_port, stop_ev, th = _start_constant_chunk_server(
                server_action,
                policy_version="act_dr_finetune_dagger_v1",
                delay_sec=0.002,
            )
            try:
                client.set_server_addr(("127.0.0.1", live_port))
                # Trigger inference for step 5 and wait briefly for worker to receive chunk
                _ = client.step_20hz(
                    episode_id="EP-ISO-1",
                    step_idx=5,
                    domain="degraded_real_sim",
                    q_rad=SAFE_POSE_Q_RAD,
                    q_vel_rad_s=[0.0] * 4,
                    gripper_m=0.056,
                    obs_vector=[0.0, 0.25, 0.235, 0.0],
                )
                deadline = time.perf_counter() + 1.0
                while len(client._chunk_buffer) == 0 and time.perf_counter() < deadline:
                    time.sleep(0.01)
                self.assertGreaterEqual(len(client._chunk_buffer), 1)

                # Step 6 is covered by BOTH old fallback buffer (steps 0..4 with K=10) AND new server chunk (step 5)!
                # Because buffers are isolated, step 6 must equal pure server_action with ZERO fallback contamination!
                out_live = client.step_20hz(
                    episode_id="EP-ISO-1",
                    step_idx=6,
                    domain="degraded_real_sim",
                    q_rad=SAFE_POSE_Q_RAD,
                    q_vel_rad_s=[0.0] * 4,
                    gripper_m=0.056,
                    obs_vector=[0.0, 0.25, 0.235, 0.0],
                )
                self.assertEqual(out_live.policy_version, "act_dr_finetune_dagger_v1")
                self.assertFalse(out_live.failsafe_triggered)
                for a, b in zip(out_live.action_5d, server_action):
                    self.assertAlmostEqual(a, b, places=5)
            finally:
                stop_ev.set()
                srv.close()
                th.join(timeout=1.0)
        finally:
            client.close()

    def test_strict_ipc_timeout_reports_fallback_policy_version(self) -> None:
        dead_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        dead_srv.bind(("127.0.0.1", 0))
        dead_port = dead_srv.getsockname()[1]
        dead_srv.close()

        client = AsyncACTPolicyClient(
            server_addr=("127.0.0.1", dead_port),
            ipc_timeout_sec=0.04,
            strict_ipc_only=True,
        )
        try:
            _ = client.step_20hz(
                episode_id="EP-STRICT-1",
                step_idx=0,
                domain="degraded_real_sim",
                q_rad=[0.2, -0.5, 0.2, 0.4],
                q_vel_rad_s=[0.0] * 4,
                gripper_m=0.044,
                obs_vector=[0.0, 0.25, 0.235, 0.0],
            )
            time.sleep(0.06)
            out = client.step_20hz(
                episode_id="EP-STRICT-1",
                step_idx=1,
                domain="degraded_real_sim",
                q_rad=[0.2, -0.5, 0.2, 0.4],
                q_vel_rad_s=[0.0] * 4,
                gripper_m=0.044,
                obs_vector=[0.0, 0.25, 0.235, 0.0],
            )
            self.assertEqual(out.policy_version, "fallback")
            self.assertTrue(out.failsafe_triggered)
            self.assertEqual(out.action_5d[:4], list(SAFE_POSE_Q_RAD))
            self.assertEqual(len(client._chunk_buffer), 0)
        finally:
            client.close()


class TestP2_2_CoordinateFrameConsistency(unittest.TestCase):
    def test_fms_simulator_and_fallback_defaults_use_plus_y_0_25(self) -> None:
        self.assertEqual(PACK_TRAY_DEFAULT_LOCAL_XY, (0.0, 0.25))
        arm = _ArmRuntime(name="omx_pack")
        self.assertAlmostEqual(arm.act_obs_vector[0], 0.0, places=5)
        self.assertAlmostEqual(arm.act_obs_vector[1], 0.25, places=5)

        # Verify fallback generator default matches +Y (0.0, 0.25) -> joint1 near +pi/2
        gen = _InProcessACTChunkGenerator()
        traj = gen._build_dense_trajectory([])
        hover_q = traj[9][:4]  # end of first segment (q_hover)
        self.assertAlmostEqual(hover_q[0], math.pi / 2.0, delta=0.15)

    def test_interfaces_doc_section_6_2_matches_plus_y_0_25(self) -> None:
        doc = (ROOT / "docs" / "INTERFACES.md").read_text(encoding="utf-8")
        sec_idx = doc.index("### 6.2")
        sec_end = doc.index("### 6.3", sec_idx)
        section = doc[sec_idx:sec_end]
        self.assertIn("+Y", section)
        m = re.search(r'"obs_vector"\s*:\s*\[([^\]]+)\]', section)
        self.assertIsNotNone(m, "obs_vector example missing in INTERFACES.md §6.2")
        vals = [float(x.strip()) for x in m.group(1).split(",")]
        self.assertEqual(len(vals), 4)
        self.assertLess(abs(vals[0]), 0.05, f"Expected x near 0.0 (+Y axis), got {vals}")
        self.assertAlmostEqual(vals[1], 0.25, delta=0.05, msg=f"Expected y near +0.25 (+Y axis), got {vals}")


if __name__ == "__main__":
    unittest.main()
