"""3단계 Gate 1 서브 개발 검증: MuJoCo 접촉 물리, Parquet+MP4 변환, PyTorch ACT 추론, KPI, 웹 콘솔 v3.

  .\\.venv\\Scripts\\python.exe -m unittest tests.test_stage3_act_and_sim2sim

mujoco·pyarrow·imageio·체크포인트가 없는 호스트 python 에서는 해당 항목만 사유를 밝히고 건너뛴다.
"""

from __future__ import annotations

import base64
import importlib.util
import json
from pathlib import Path
import socket
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
for entry in (str(ROOT), str(ROOT / "ros2_ws" / "src"), str(ROOT / "tests")):
    if entry not in sys.path:
        sys.path.insert(0, entry)

import test_stage1_mvp_e2e as stage1  # noqa: E402

MISSING = [m for m in ("mujoco", "torch", "pyarrow", "imageio", "imageio_ffmpeg", "PIL")
           if importlib.util.find_spec(m) is None]
CHECKPOINTS = ROOT / "ai_pipeline" / "checkpoints"
FINAL = CHECKPOINTS / "act_dr_finetune_dagger.pt"
REPORT = ROOT / "ai_pipeline" / "kpi_benchmark_report.json"
NEEDS_SIM = unittest.skipIf(MISSING, f".venv 전용 (없는 패키지: {', '.join(MISSING)})")
NEEDS_MODEL = unittest.skipIf(MISSING or not FINAL.exists(),
                              ".venv 와 학습된 체크포인트(ai_pipeline/checkpoints)가 필요")
SAFE = [0.0, -1.05, 0.35, 0.70]
LATENCY_BUDGET_MS = 35.0


# --------------------------------------------------------------------------- 1. MuJoCo 환경

@NEEDS_SIM
class MujocoPackEnvTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from ai_pipeline import mujoco_omx_pack_env as envmod
        cls.envmod = envmod
        cls.clean = envmod.OMXPackEnv("clean_sim")
        cls.degraded = envmod.OMXPackEnv("degraded_real_sim")
        cls.addClassCleanup(cls.clean.close)
        cls.addClassCleanup(cls.degraded.close)

    def test_mujoco_tcp_matches_project_fk(self):
        self.assertLess(self.envmod.kinematic_consistency_error(self.clean), 1e-6)

    def test_offscreen_cameras_render_the_red_object(self):
        from ai_pipeline.scripted_policies import red_centroid
        self.clean.reset(seed=5, perturbation=(0.01, -0.01, 0.1))
        obs = self.clean.observe()
        for key in ("overhead", "wrist"):
            self.assertEqual(obs[key].shape, (64, 64, 3))
            self.assertGreater(int(obs[key].std()), 5, key)
        self.assertIsNotNone(red_centroid(obs["overhead"]))
        self.assertEqual(obs["proprio"].shape, (5,))

    def test_degraded_domain_differs_from_clean(self):
        import numpy as np
        for env in (self.clean, self.degraded):
            env.reset(seed=5, perturbation=(0.0, 0.0, 0.0))
        a, b = self.clean.observe()["overhead"], self.degraded.observe()["overhead"]
        self.assertGreater(float(np.abs(a.astype(float) - b.astype(float)).mean()), 3.0)
        dp = self.degraded.dp
        self.assertEqual(dp.action_delay_ticks, 1)
        self.assertTrue(0.009 <= float(np.linalg.norm(dp.cam_offset)) <= 0.012)
        self.assertGreater(abs(dp.joint_bias[1]), 0.0)

    def test_expert_grasps_by_contact_and_places_on_conveyor(self):
        from ai_pipeline.scripted_policies import ExpertPolicy
        env = self.clean
        env.reset(seed=11, perturbation=(0.03, -0.02, 0.15))
        expert, both_pads = ExpertPolicy(env), 0
        while not env.done and expert.i < len(expert.traj):
            env.step(expert.act())
            both_pads += env.grasp_contacts() == 2
        self.assertGreater(both_pads, 10, "양 손가락 접촉 파지가 아님")
        self.assertTrue(env.lifted)
        self.assertTrue(env.success, env.failure_mode())
        self.assertEqual(env.safety.safety_violations, 0)

    def test_open_gripper_never_moves_the_object(self):
        from ai_pipeline.scripted_policies import ExpertPolicy
        env = self.clean
        env.reset(seed=11, perturbation=(0.0, 0.0, 0.0))
        expert = ExpertPolicy(env)
        while not env.done and expert.i < len(expert.traj):
            action = expert.act()
            action[4] = 0.056  # 파지 명령을 지우면 물체가 따라오면 안 된다 (가짜 부착 금지)
            env.step(action)
        self.assertFalse(env.lifted)
        self.assertFalse(env.success)


# --------------------------------------------------------------------------- 2. MCAP → Parquet + MP4

@NEEDS_SIM
class LeRobotExportTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from ai_pipeline import collect_demos as demos
        from ai_pipeline.mujoco_omx_pack_env import OMXPackEnv
        from tools import mcap_to_lerobot as m2l

        folder = tempfile.TemporaryDirectory(prefix="prj-act-", ignore_cleanup_errors=True)
        cls.addClassCleanup(folder.cleanup)
        cls.out = Path(folder.name) / "dataset"
        mcap = Path(folder.name) / "demo.mcap"
        env = OMXPackEnv("clean_sim")
        good, success = demos.run_expert_episode(env, 21)
        assert success
        bad, success = demos.run_expert_episode(env, 21, xy_noise=0.06, dart=False)
        assert not success
        env.close()
        hil = [dict(f, hil=i >= len(good) // 2, source="ACT") for i, f in enumerate(good)]
        cls.frames, cls.hil_count = len(good), sum(f["hil"] for f in hil)
        with m2l.McapWriter(mcap) as writer:
            recorder = demos.EpisodeRecorder(writer, "test")
            recorder.record("EP-T-OK", "mujoco_expert_v1", good, True, "mujoco_contact_state")
            recorder.record("EP-T-FAIL", "mujoco_expert_noisy_v1", bad, False, "mujoco_contact_state")
            recorder.record("EP-T-HIL", "act_hil_v1", hil, True, "mujoco_contact_state")
        cls.summary = m2l.convert(mcap, cls.out)

    def test_sanity_gate_promotes_successes_and_rejects_failure(self):
        self.assertEqual((self.summary["promoted"], self.summary["rejected"]), (2, 1))

    def test_parquet_columns_and_hil_mask(self):
        import pyarrow.parquet as pq
        files = sorted(self.out.rglob("episode_*.parquet"))
        self.assertEqual(len(files), 2)
        flags = []
        for path in files:
            table = pq.read_table(path)
            for column in ("timestamp", "frame_index", "episode_index", "observation.state", "observation.effort",
                           "action", "is_human_intervention", "next.done"):
                self.assertIn(column, table.column_names)
            self.assertEqual(table.num_rows, self.frames)
            flags.append(sum(bool(v) for v in table["is_human_intervention"].to_pylist()))
        self.assertEqual(sorted(flags), [0, self.hil_count])

    def test_mp4_videos_hold_every_20hz_frame(self):
        import imageio.v2 as imageio
        for camera in ("observation.images.overhead", "observation.images.wrist"):
            videos = sorted(self.out.rglob(f"{camera}/episode_*.mp4"))
            self.assertEqual(len(videos), 2, camera)
            with imageio.get_reader(videos[0]) as reader:
                self.assertAlmostEqual(reader.get_meta_data()["fps"], 20.0, places=1)
                self.assertEqual(sum(1 for _ in reader), self.frames)
        info = json.loads((self.out / "meta" / "info.json").read_text(encoding="utf-8"))
        self.assertIn("video_path", info)


# --------------------------------------------------------------------------- 3. ACT 추론

@NEEDS_SIM
class ActModelTest(unittest.TestCase):
    def test_forward_returns_ten_step_chunk_and_zero_latent_is_deterministic(self):
        import torch
        from ai_pipeline.act_model import ACTPolicyNet
        torch.manual_seed(0)
        net = ACTPolicyNet().eval()
        images, state = torch.zeros(2, 2, 3, 64, 64), torch.zeros(2, 5)
        with torch.no_grad():
            first, mu, logvar = net(images, state)
            second, _, _ = net(images, state)
        self.assertEqual(tuple(first.shape), (2, 10, 5))
        self.assertTrue(torch.equal(first, second))
        _, mu, logvar = net(images, state, torch.zeros(2, 10, 5))  # 학습 경로(CVAE 인코더)
        self.assertEqual(tuple(mu.shape), tuple(logvar.shape))

    def test_temporal_ensemble_weights_overlapping_chunks(self):
        import numpy as np
        from ai_pipeline.act_model import TemporalEnsembler
        ensembler = TemporalEnsembler(0.01)
        ensembler.step(np.full((10, 5), 1.0, dtype=np.float32))
        mixed = ensembler.step(np.full((10, 5), 3.0, dtype=np.float32))
        self.assertTrue(np.all((mixed > 1.0) & (mixed < 3.0)))


@NEEDS_MODEL
class ActInferenceServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from ai_pipeline.act_inference_server import ACTInferenceServer
        cls.server = ACTInferenceServer(port=0)
        cls.port = cls.server.start()
        cls.addClassCleanup(cls.server.stop)

    def request(self, i, **extra):
        body = {"schema_version": "1.2", "type": "act_infer_request", "request_id": f"t-{i}", "episode_id": "EP-T",
                "step_idx": i, "domain": "degraded_real_sim", "q_rad": SAFE, "q_vel_rad_s": [0.0] * 4,
                "gripper_m": 0.056, "obs_vector": [0.02, 0.27, 0.235, 0.1], "chunk_size": 10}
        body.update(extra)
        return body

    def exchange(self, sock, body):
        from ai_pipeline.act_inference_server import recv_message, send_message
        send_message(sock, body)
        return recv_message(sock)

    def test_tcp_round_trip_within_20hz_budget(self):
        round_trips = []
        with socket.create_connection(("127.0.0.1", self.port), timeout=5) as sock:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            for i in range(60):
                start = time.perf_counter()
                reply = self.exchange(sock, self.request(i))
                round_trips.append((time.perf_counter() - start) * 1000.0)
                self.assertTrue(reply["ok"], reply)
        self.assertEqual(reply["request_id"], "t-59")
        self.assertEqual(reply["model_backend"], "pytorch_act_cvae_transformer")
        self.assertEqual(reply["policy_version"], "act_dr_finetune_dagger_v1")
        self.assertEqual((len(reply["action_chunk"]), len(reply["action_chunk"][0])), (10, 5))
        p95 = sorted(round_trips)[int(len(round_trips) * 0.95)]
        self.assertLess(p95, LATENCY_BUDGET_MS, f"p95={p95:.1f}ms")

    def test_client_images_are_used_and_bad_requests_are_refused(self):
        black = base64.b64encode(bytes(64 * 64 * 3)).decode()
        with socket.create_connection(("127.0.0.1", self.port), timeout=5) as sock:
            rendered = self.exchange(sock, self.request(0))
            blind = self.exchange(sock, self.request(1, overhead_rgb_b64=black, wrist_rgb_b64=black))
            refused = self.exchange(sock, self.request(2, q_rad=[0.0, "x"]))
        self.assertTrue(blind["ok"])
        self.assertNotEqual(rendered["action_chunk"], blind["action_chunk"])
        self.assertFalse(refused["ok"])
        self.assertEqual(refused["action_chunk"], [])


# --------------------------------------------------------------------------- 4. 정량 KPI

@NEEDS_MODEL
class KpiBenchmarkTest(unittest.TestCase):
    def test_saved_report_matches_spec_and_targets(self):
        report = json.loads(REPORT.read_text(encoding="utf-8"))
        for key in ("unstructured_act_success_rate", "unstructured_rule_success_rate", "zero_shot_success_rate",
                    "scratch_success_rate", "dr_finetune_success_rate", "dr_finetune_dagger_success_rate",
                    "rule_recalibrated_success_rate", "dr_zero_shot_success_rate", "scratch_low_success_rate",
                    "dr_finetune_low_success_rate", "low_data_demos",
                    "mean_infer_latency_ms", "p95_infer_latency_ms", "p99_infer_latency_ms", "safety_violations"):
            self.assertIn(key, report)
        self.assertEqual(sorted(report["buckets"]), sorted(["±1cm", "±3cm", "±4cm_15deg"]))
        for name, bucket in report["buckets"].items():
            self.assertGreaterEqual(bucket["trials"], 30, name)
            # 저장된 비율이 시행별 기록과 일치해야 한다 (수기 수정 방지).
        keys = {"±1cm": "A_1cm_5deg", "±3cm": "B_3cm_10deg", "±4cm_15deg": "C_4cm_15deg"}
        for policy, detail in report["trials_detail"].items():
            for bucket, raw in keys.items():
                rows = detail[raw]
                self.assertAlmostEqual(sum(r["success"] for r in rows) / len(rows),
                                       report["buckets"][bucket][policy], places=3, msg=f"{policy} {bucket}")
        for bucket in ("±3cm", "±4cm_15deg"):
            self.assertGreaterEqual(report["buckets"][bucket]["act_dr_finetune_dagger"], 0.85, bucket)
        self.assertGreaterEqual(report["unstructured_act_success_rate"], 0.85)
        # 우위 주장은 수동 재보정 없는 조건(둘 다 타깃 데이터 0)으로만 한다: ACT DR Zero-shot vs 미보정 Rule.
        self.assertGreater(report["dr_zero_shot_success_rate"], report["unstructured_rule_success_rate"])
        # 대표 p99 는 합산 백분위수가 아니라 가장 나쁜 런의 단독 p99 다.
        self.assertEqual(report["p99_infer_latency_ms"], max(r["p99"] for r in report["latency"]["runs"]))
        self.assertLessEqual(report["p99_infer_latency_ms"], LATENCY_BUDGET_MS)
        self.assertEqual(report["safety_violations"], 0)
        self.assertTrue((ROOT / "docs" / "experiments" / "KPI_LOG.md").is_file())

    def test_seeded_recheck_on_unseen_seeds(self):
        from ai_pipeline import eval_kpi_benchmark as bench
        from ai_pipeline.scripted_policies import calibrate_pixel_to_metre
        results = bench.evaluate(("rule_ik", "act_dr_finetune_dagger"), trials=10, workers=1, base=870_000,
                                 calibrations={"rule_ik": calibrate_pixel_to_metre()})
        rate = {}
        for name, buckets in results.items():
            rows = buckets["B_3cm_10deg"] + buckets["C_4cm_15deg"]
            rate[name] = sum(r["success"] for r in rows) / len(rows)
            self.assertEqual(sum(r["safety_violations"] for r in rows), 0)
        self.assertGreaterEqual(rate["act_dr_finetune_dagger"], 0.85, rate)


# --------------------------------------------------------------------------- 5. 웹 콘솔 v3

class ConsoleV3PreviewTest(stage1.BrowserCase):
    def test_demo_button_act_panel_and_ghost_trajectory_without_server(self):
        self.addCleanup(lambda: self.browser.goto("about:blank"))
        self.open((ROOT / "dashboard" / "index.html").as_uri() + "?ws=off")
        self.browser.wait("PRJ.app.mode === 'preview' && PRJ.app.view.kind === 'webgl'")
        self.assertEqual(self.browser.eval("document.querySelectorAll('[data-skill]').length"), 3)
        self.assertEqual(self.browser.eval("document.querySelectorAll('#act-kpi-bars li').length"), 9)
        self.assertEqual(self.browser.eval("document.getElementById('demo-banner').hidden"), True)
        self.browser.eval("document.getElementById('btn-demo30').click()")
        self.browser.wait("!document.getElementById('demo-banner').hidden")
        self.assertIn("MULTI_FLEET_WHCA", self.text("demo-phase"))
        self.assertIn("모의", self.text("act-status"))
        self.assertIn("- /", self.text("act-latency"), "프리뷰가 지연 측정값을 지어내면 안 됨")
        self.browser.wait("PRJ.app.view.actVisual().line && PRJ.app.view.actVisual().points >= 5", timeout=90)
        self.browser.eval("document.getElementById('btn-hil').click()")
        self.browser.wait("PRJ.app.view.actVisual().hil")
        self.assertNoConsoleErrors()


@NEEDS_MODEL
class ConsoleV3LiveTest(stage1.BrowserCase):
    def setUp(self):
        from ai_pipeline.act_inference_server import ACTInferenceServer
        server = ACTInferenceServer(port=0)
        port = server.start()
        self.addCleanup(server.stop)
        folder = tempfile.TemporaryDirectory(prefix="prj-live3-", ignore_cleanup_errors=True)
        self.addCleanup(folder.cleanup)
        original = stage1.FMSSimulator
        stage1.FMSSimulator = lambda **kw: original(enable_multifleet=True, act_server_addr=("127.0.0.1", port), **kw)
        try:
            self.live = stage1.LiveGateway(Path(folder.name))
        finally:
            stage1.FMSSimulator = original
        self.addCleanup(self.live.close)
        self.addCleanup(lambda: self.browser.goto("about:blank"))
        self.open(self.live.page)
        self.browser.wait("PRJ.app.mode === 'live' && !!PRJ.app.telemetry.act_telemetry")

    def test_commands_reach_fms_and_real_act_chunks_are_drawn(self):
        self.browser.eval("document.querySelector('[data-skill=\"ACT\"]').click()")
        self.browser.wait("PRJ.app.telemetry.act_telemetry.skill_mode === 'ACT' "
                          "|| PRJ.app.telemetry.act_telemetry.pending_skill_mode === 'ACT'")
        self.browser.eval("document.getElementById('btn-demo30').click()")
        self.browser.wait("PRJ.app.telemetry.act_telemetry.demo_30s.active")
        self.browser.wait("!document.getElementById('demo-banner').hidden")
        self.browser.wait("PRJ.app.telemetry.act_telemetry.ipc_connected "
                          "&& PRJ.app.telemetry.act_telemetry.model_backend === 'pytorch_act_cvae_transformer'",
                          timeout=90)
        # 소프트웨어 WebGL 부하로 100ms 타임아웃이 나면 표시가 잠깐 '미연결' 이 되므로 두 조건을 함께 기다린다.
        self.browser.wait("document.getElementById('act-status').textContent === 'PyTorch ACT 서버 연결' "
                          "&& PRJ.app.view.actVisual().line", timeout=90)
        self.assertEqual(self.browser.eval("PRJ.app.telemetry.act_telemetry.safety_violations"), 0)
        self.assertNoConsoleErrors()


if __name__ == "__main__":
    unittest.main()
