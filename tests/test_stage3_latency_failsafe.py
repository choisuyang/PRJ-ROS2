"""P1-4 (PLAN §6.3.3 / ADR-007 §2): 추론 지연 스파이크·100ms 타임아웃 주입 시 안전 평면 보호.

실제 `AsyncACTPolicyClient` + `SafetyInterpolator100Hz` 를 벽시계 20Hz 로 돌리고 임시 포트의 모의 ACT 서버가
지연을 주입한다(`fms_bridge.act_spike_harness`). torch·mujoco 없이 호스트 python 에서도 돈다.

  ① 20Hz 제어 루프·안전 하트비트 블로킹 0건 (유효 청크 잔여 스텝으로 앙상블 유지)
  ② >100ms 지연/연결 단절 + 유효 청크 소진 → 그 틱에 failsafe_triggered, policy_version="fallback", SAFE_POSE
  ③ 100Hz 보간: <= 2.5 rad/s, <= 35.0 rad/s², z_tcp >= 0.08 m, safety_violations == 0
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import random
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
for entry in (str(ROOT), str(ROOT / "ros2_ws" / "src")):
    if entry not in sys.path:
        sys.path.insert(0, entry)

from fms_bridge import act_spike_harness as harness  # noqa: E402
from fms_bridge.act_async_client import DEFAULT_CHUNK_SIZE, DEFAULT_IPC_TIMEOUT_SEC  # noqa: E402
from fms_bridge.safety_interpolator_100hz import (  # noqa: E402
    DEFAULT_MAX_JOINT_ACC_RAD_S2, DEFAULT_MAX_JOINT_VEL_RAD_S, DEFAULT_MIN_TCP_Z_M, SafetyInterpolator100Hz,
)
from omx_kinematics import SAFE_POSE_Q_RAD  # noqa: E402

MAX_VEL = 2.5
MAX_ACC = 35.0
MIN_Z = 0.08
REPORT = ROOT / "ai_pipeline" / "kpi_benchmark_report.json"
HAS_SIM = all(importlib.util.find_spec(m) is not None for m in ("mujoco", "torch", "pyarrow", "imageio"))


class SpikeScenarioCase(unittest.TestCase):
    """시나리오마다 한 번 실행하고 여러 테스트가 결과를 나눠 본다."""

    scenario = ""
    schedule: dict = {}
    strict = True
    result: dict = {}

    @classmethod
    def setUpClass(cls):
        if cls is SpikeScenarioCase:
            raise unittest.SkipTest("기반 클래스")
        # 벽시계 측정이라 테스트 스위트의 다른 스레드와 GIL 을 나누지 않도록 새 인터프리터에서 돌린다.
        cls.result = harness.run_spike_scenario_isolated(cls.scenario, strict_ipc_only=cls.strict)
        cls.schedule = harness.SCHEDULES[cls.scenario]
        cls.rows = cls.result["rows"]

    # ① 블로킹 0건
    def test_control_loop_and_heartbeat_never_block(self):
        r = self.result
        self.assertEqual(r["control_loop_blocking_events"], 0,
                         f"step_20hz 최대 {r['step_call_max_ms']}ms, 틱 처리 최대 {r['tick_work_max_ms']}ms")
        self.assertLess(r["step_call_max_ms"], harness.BLOCKING_THRESHOLD_MS)
        self.assertLess(r["tick_work_max_ms"], harness.BLOCKING_THRESHOLD_MS)
        self.assertEqual(r["heartbeat_blocking_events"], 0, f"하트비트 최대 간격 {r['heartbeat_max_gap_ms']}ms")
        self.assertGreaterEqual(r["heartbeat_count"], r["ticks"] * 0.9, "하트비트가 10Hz+ 로 나가지 않음")
        self.assertLess(r["heartbeat_max_gap_ms"], 500.0, "500ms Watchdog 초과")

    # ③ 100Hz 안전 보간 (10ms 서브스텝 전수)
    def test_safety_interpolator_has_no_joint_jump(self):
        r = self.result
        self.assertEqual(r["substeps_audited"], r["ticks"] * harness.SUBSTEPS)
        self.assertLessEqual(r["max_joint_vel_rad_s"], MAX_VEL + 1e-6)
        self.assertLessEqual(r["max_joint_acc_rad_s2"], MAX_ACC + 1e-6)
        self.assertGreaterEqual(r["min_z_tcp_m"], MIN_Z)
        self.assertEqual(r["safety_violations"], 0)
        self.assertEqual(r["boundary_stop_substeps"], 0, "가속 한계는 예외 없이 전 서브스텝에 적용돼야 한다")

    def test_failsafe_and_fallback_always_coincide(self):
        # 서버 주소가 있는 클라이언트에서 fallback 은 곧 유효 ACT 청크 소진이다. 그때는 반드시 fail-safe 여야 한다.
        self.assertEqual(self.result["fallback_ticks_without_failsafe"], 0)
        for row in self.rows:
            self.assertEqual(row["failsafe_triggered"], row["policy_version"] == "fallback", row)


class Spike35To80msTest(SpikeScenarioCase):
    """35~80ms 단발 스파이크: 예산(35ms)은 넘지만 100ms 타임아웃 안 → 잔여 청크로 계속 간다."""

    scenario = "spike_35_80ms"

    def test_spikes_were_really_injected_and_observed(self):
        delays = [i["delay_ms"] for i in self.result["injected"]]
        self.assertEqual(len(delays), len(self.schedule))
        self.assertTrue(all(35.0 <= d <= 80.0 for d in delays), delays)
        self.assertGreater(self.result["observed_max_infer_latency_ms"], 35.0)
        self.assertGreaterEqual(self.result["ticks_over_budget_35ms"], 1)
        self.assertLess(self.result["observed_max_infer_latency_ms"], 100.0)

    def test_no_failsafe_and_act_policy_keeps_running(self):
        r = self.result
        self.assertEqual(r["client_timeout_count"], 0)
        self.assertEqual(r["failsafe_ticks"], 0)
        self.assertEqual(r["fallback_ticks"], 0)
        self.assertTrue(all(row["policy_version"] == harness.POLICY_VERSION for row in self.rows))
        self.assertGreater(r["max_home_err_rad"], 0.5, "팔이 실제로 움직이는 구간에서 주입해야 한다")


class TimeoutOver100msTest(SpikeScenarioCase):
    """1초 정지(>100ms): 타임아웃 뒤 잔여 청크를 다 쓰면 fail-safe, 서버가 돌아오면 ACT 로 복귀."""

    scenario = "timeout_gt_100ms"
    stall_step = 26

    def test_timeout_is_detected_at_100ms(self):
        self.assertEqual(DEFAULT_IPC_TIMEOUT_SEC, 0.100)
        self.assertGreaterEqual(self.result["client_timeout_count"], 1)
        self.assertGreater(self.result["max_injected_delay_ms"], 100.0)

    def test_buffered_chunk_steps_are_used_before_failsafe(self):
        first = self.result["first_failsafe_step"]
        self.assertIsNotNone(first)
        # 마지막 정상 청크(base <= stall_step - 1)는 K=10 스텝을 덮는다. 그 안에서는 fail-safe 가 아니다.
        self.assertGreater(first, self.stall_step)
        self.assertLessEqual(first, self.stall_step - 1 + DEFAULT_CHUNK_SIZE)
        for row in self.rows[:first]:
            self.assertFalse(row["failsafe_triggered"], row)
            self.assertEqual(row["policy_version"], harness.POLICY_VERSION, row)

    def test_failsafe_fires_on_the_first_exhausted_tick_with_safe_pose_target(self):
        first = self.result["first_failsafe_step"]
        row = self.rows[first]
        self.assertTrue(row["failsafe_triggered"])
        self.assertEqual(row["policy_version"], "fallback")
        self.assertTrue(row["target_is_safe_pose"])
        self.assertTrue(self.result["failsafe_targets_all_safe_pose"])
        # 발동 순간 팔은 SAFE_POSE 에서 멀리 있고(동작 중), 이후 한 틱에 2.5rad/s 이상으로 뛰지 않는다.
        self.assertGreater(row["home_err_rad"], 0.3)
        for a, b in zip(self.rows[first:], self.rows[first + 1:]):
            if b["failsafe_triggered"]:
                self.assertLessEqual(a["home_err_rad"] - b["home_err_rad"], MAX_VEL * harness.CONTROL_DT_SEC + 1e-6)

    def test_recovers_to_act_after_server_returns(self):
        self.assertEqual(self.result["final_policy_version"], harness.POLICY_VERSION)
        self.assertFalse(self.rows[-1]["failsafe_triggered"])


class DisconnectTest(SpikeScenarioCase):
    """연결 단절(서버 소멸): 잔여 청크 소진 후 끝까지 fail-safe, SAFE_POSE 로 감속 복귀해 유지."""

    scenario = "disconnect"

    def test_failsafe_latches_and_arm_returns_to_safe_pose(self):
        r = self.result
        first = r["first_failsafe_step"]
        self.assertIsNotNone(first)
        self.assertGreaterEqual(r["client_timeout_count"], 1)
        for row in self.rows[first:]:
            self.assertTrue(row["failsafe_triggered"], row)
            self.assertEqual(row["policy_version"], "fallback", row)
            self.assertTrue(row["target_is_safe_pose"], row)
            self.assertFalse(row["ipc_connected"], row)
        self.assertEqual(r["final_policy_version"], "fallback")
        self.assertLessEqual(r["final_home_err_rad"], harness.SAFE_POSE_TOL_RAD)
        # 도착한 뒤에는 SAFE_POSE 를 유지한다.
        arrived = next(i for i, row in enumerate(self.rows) if i >= first and row["home_err_rad"] <= 1e-6)
        self.assertTrue(all(row["home_err_rad"] <= 1e-6 for row in self.rows[arrived:]))


class DisconnectNonStrictFmsDefaultTest(SpikeScenarioCase):
    """FMS 기본(strict 아님): 단절 시 내장 폴백 청크로 넘어가되 fail-safe 표시와 policy_version 은 같다."""

    scenario = "disconnect"
    strict = False

    def test_failsafe_flag_and_fallback_version_are_reported(self):
        first = self.result["first_failsafe_step"]
        self.assertIsNotNone(first)
        for row in self.rows[first:]:
            self.assertTrue(row["failsafe_triggered"], row)
            self.assertEqual(row["policy_version"], "fallback", row)


class SafetyInterpolatorAccelerationTest(unittest.TestCase):
    """100Hz 보간기는 가속뿐 아니라 감속(목표 도달·목표 급변)에서도 35 rad/s² 를 지킨다."""

    def test_limits_hold_for_abrupt_target_changes(self):
        self.assertEqual((DEFAULT_MAX_JOINT_VEL_RAD_S, DEFAULT_MAX_JOINT_ACC_RAD_S2, DEFAULT_MIN_TCP_Z_M),
                         (MAX_VEL, MAX_ACC, MIN_Z))
        rng = random.Random(7)
        interpolator = SafetyInterpolator100Hz()
        low, high = interpolator.kin.p.q_min, interpolator.kin.p.q_max
        q, q_vel, g, g_vel = list(SAFE_POSE_Q_RAD), [0.0] * 4, 0.056, 0.0
        trace: list = []
        target = [*SAFE_POSE_Q_RAD, 0.056]
        for tick in range(600):
            if tick % rng.choice((1, 2, 3, 7, 15)) == 0:  # 틱마다 바뀌기도, 오래 유지되기도 하는 목표
                target = [rng.uniform(lo, hi) for lo, hi in zip(low, high)] + [rng.uniform(0.0, 0.058)]
                if rng.random() < 0.2:
                    target = [*SAFE_POSE_Q_RAD, 0.056]  # fail-safe 처럼 갑자기 SAFE_POSE 로
            result = harness.step_100hz_audited(interpolator, q, q_vel, g, g_vel, target, trace)
            q, q_vel, g, g_vel = result.q, result.q_vel, result.gripper_m, result.gripper_vel
        self.assertEqual(len(trace), 3000)
        self.assertLessEqual(max(abs(v) for t in trace for v in t["q_vel"]), MAX_VEL + 1e-6)
        self.assertGreater(max(abs(v) for t in trace for v in t["q_vel"]), 2.0, "속도 한계 근처까지 시험해야 한다")
        self.assertGreaterEqual(min(t["z_tcp"] for t in trace), MIN_Z - 1e-9)
        self.assertEqual(interpolator.safety_violations, 0)
        # 작업영역·관절 한계 경계의 보호 정지는 즉시 멈추는 동작이라 가속 한계 판정에서 빼되, 건수를 센다.
        stops = sum(t["boundary_stop"] for t in trace)
        self.assertEqual(stops, interpolator.boundary_stop_count)
        self.assertLess(stops, len(trace) * 0.2, "보호 정지가 대부분이면 가속 한계를 시험한 것이 아니다")
        worst = max(abs(a) for t in trace if not t["boundary_stop"] for a in t["q_acc"])
        self.assertLessEqual(worst, MAX_ACC + 1e-6)

    def test_holds_target_exactly_and_converges_from_rest(self):
        interpolator = SafetyInterpolator100Hz()
        q, q_vel, g, g_vel = list(SAFE_POSE_Q_RAD), [0.0] * 4, 0.056, 0.0
        target = [0.9, -0.4, 0.3, 0.6, 0.03]
        for _ in range(60):
            result = interpolator.step_20hz_to_100hz(cur_q=q, cur_q_vel=q_vel, cur_gripper_m=g, cur_gripper_vel=g_vel,
                                                    target_action=target)
            q, q_vel, g, g_vel = result.q, result.q_vel, result.gripper_m, result.gripper_vel
        self.assertTrue(result.reached)
        self.assertEqual(q, target[:4])
        self.assertEqual(q_vel, [0.0] * 4)
        self.assertAlmostEqual(g, 0.03, places=6)


@unittest.skipUnless(HAS_SIM, ".venv 전용 (ai_pipeline 의존성)")
class PerRunLatencyVerdictTest(unittest.TestCase):
    """런 단독 p99 판정: 합산 백분위수로 나쁜 런을 가릴 수 없어야 한다."""

    def test_one_bad_run_fails_even_when_pooled_p99_is_within_budget(self):
        from ai_pipeline import eval_kpi_benchmark as bench
        good = [12.0] * 594 + [20.0] * 6
        bad = [12.0] * 588 + [60.0] * 12          # 이 런 단독 p99 = 60ms
        summary = bench.summarize_latency_runs([good, good, good, good, bad], [good] * 5)
        self.assertLessEqual(summary["pooled_reference_only"]["tcp_round_trip_ms"]["p99"], 35.0, "합산이면 통과하는 구성")
        self.assertFalse(summary["all_runs_within_budget"])
        self.assertEqual((summary["runs_passed"], summary["runs_total"], summary["worst_run"]), (4, 5, 5))
        self.assertEqual(summary["worst_run_p99_ms"], 60.0)
        self.assertEqual([r["pass"] for r in summary["runs"]], [True, True, True, True, False])

    def test_single_spike_above_budget_does_not_fail_a_run(self):
        from ai_pipeline import eval_kpi_benchmark as bench
        run = [12.0] * 599 + [140.0]              # max > 100ms 단발, p99 는 예산 안
        summary = bench.summarize_latency_runs([run] * 3, [run] * 3)
        self.assertTrue(summary["all_runs_within_budget"])
        self.assertEqual((summary["over_budget_samples"], summary["over_100ms_samples"], summary["max_ms"]),
                         (3, 3, 140.0))

    @unittest.skipUnless(REPORT.exists(), "KPI 리포트 없음")
    def test_saved_report_discloses_every_run_and_each_run_passes(self):
        report = json.loads(REPORT.read_text(encoding="utf-8"))
        latency = report["latency"]
        self.assertGreaterEqual(len(latency["runs"]), 3)
        self.assertEqual(latency["samples_per_run"], 600)
        for run in latency["runs"]:
            for key in ("p50", "p95", "p99", "max"):
                self.assertIn(key, run)
            self.assertGreaterEqual(run["samples"], 600, run)
            self.assertLessEqual(run["p99"], 35.0, f"런 {run['run']} 단독 p99 초과")
            self.assertEqual(run["pass"], run["p99"] <= 35.0)
        self.assertTrue(latency["all_runs_within_budget"])
        self.assertEqual(report["p99_infer_latency_ms"], max(r["p99"] for r in latency["runs"]))
        log = (ROOT / "docs" / "experiments" / "KPI_LOG.md").read_text(encoding="utf-8")
        for run in latency["runs"]:
            self.assertIn(f"| {run['run']} | {run['p50']} | {run['p95']} | {run['p99']} | {run['max']} |", log)
        spikes = report["spike_protection"]
        self.assertTrue(spikes["all_pass"])
        for scenario in spikes["scenarios"].values():
            self.assertEqual(scenario["control_loop_blocking_events"], 0)
            self.assertEqual(scenario["heartbeat_blocking_events"], 0)
            self.assertEqual(scenario["safety_violations"], 0)
            self.assertLessEqual(scenario["max_joint_acc_rad_s2"], 35.0 + 1e-6)


if __name__ == "__main__":
    unittest.main()
