"""P2-3 / P1-5 (PLAN v2.4 §6.3.1~§6.3.2, ADR-007 §3~§4) 규격 검증.

  P2-3  비중첩 3구간 사각 링 버킷: 샘플링 경계·비중첩·균등성, 정책 간 동일 외란
  P1-5  9종 공식 비교군·이중 Rule 동등 병기·Wilson 95% CI·저데이터 비교, 우위 주장 문구 한정

샘플링 코드가 mujoco 를 import 하는 모듈에 있어 `.venv` 전용이다. 문구 점검은 호스트에서도 돈다.
"""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
import re
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
for entry in (str(ROOT), str(ROOT / "ros2_ws" / "src")):
    if entry not in sys.path:
        sys.path.insert(0, entry)

MISSING = [m for m in ("mujoco", "torch", "pyarrow", "imageio", "imageio_ffmpeg", "PIL")
           if importlib.util.find_spec(m) is None]
NEEDS_SIM = unittest.skipIf(MISSING, f".venv 전용 (없는 패키지: {', '.join(MISSING)})")
REPORT = ROOT / "ai_pipeline" / "kpi_benchmark_report.json"
KPI_LOG = ROOT / "docs" / "experiments" / "KPI_LOG.md"
NEEDS_REPORT = unittest.skipIf(bool(MISSING) or not REPORT.exists(), ".venv 와 KPI 리포트가 필요")

# PLAN §6.3.1 표: (r_xy 하한 [mm], 하한 포함?, r_xy 상한 [mm], |dyaw| 상한 [deg])
SPEC = {
    "A_1cm_5deg": (0.0, True, 10.0, 5.0),
    "B_3cm_10deg": (10.0, False, 30.0, 10.0),
    "C_4cm_15deg": (30.0, False, 40.0, 15.0),
}
REPORT_KEYS = {"A_1cm_5deg": "±1cm", "B_3cm_10deg": "±3cm", "C_4cm_15deg": "±4cm_15deg"}
OFFICIAL_POLICIES = ("rule_ik", "rule_ik_target_recalibrated", "act_zero_shot", "act_dr_pretrain_only",
                     "act_scratch_low", "act_dr_finetune_low", "act_scratch", "act_dr_finetune",
                     "act_dr_finetune_dagger")
SAMPLES = 4000


@NEEDS_SIM
class DisjointAnnularBucketTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import numpy as np
        from ai_pipeline import mujoco_omx_pack_env as envmod
        cls.np, cls.envmod = np, envmod
        cls.samples = {}
        for index, bucket in enumerate(SPEC):
            rng = np.random.default_rng(1234 + index)
            cls.samples[bucket] = [envmod.sample_bucket_perturbation(rng, bucket) for _ in range(SAMPLES)]

    def test_bucket_table_matches_plan(self):
        self.assertEqual(list(self.envmod.BUCKETS), list(SPEC))
        for bucket, (low, _, high, yaw) in SPEC.items():
            inner, outer, yaw_deg = self.envmod.BUCKETS[bucket]
            self.assertAlmostEqual(inner * 1000.0, low, places=9)
            self.assertAlmostEqual(outer * 1000.0, high, places=9)
            self.assertEqual(yaw_deg, yaw)
        self.assertEqual(self.envmod.UNSTRUCTURED_BUCKETS, ("B_3cm_10deg", "C_4cm_15deg"))

    def test_every_sample_lies_inside_its_own_ring(self):
        for bucket, (low, inclusive, high, yaw) in SPEC.items():
            for dx, dy, dyaw in self.samples[bucket]:
                r = max(abs(dx), abs(dy)) * 1000.0
                self.assertTrue(r >= low if inclusive else r > low, f"{bucket}: r_xy={r:.4f}mm <= {low}")
                self.assertLessEqual(r, high, bucket)
                self.assertLessEqual(abs(math.degrees(dyaw)), yaw + 1e-9, bucket)
                self.assertAlmostEqual(self.envmod.chebyshev_radius_mm(dx, dy), r, places=9)

    def test_b_and_c_never_overlap_a_lower_bucket(self):
        radius = {b: [max(abs(dx), abs(dy)) * 1000.0 for dx, dy, _ in rows] for b, rows in self.samples.items()}
        self.assertLessEqual(max(radius["A_1cm_5deg"]), 10.0)
        self.assertTrue(all(10.0 < r <= 30.0 for r in radius["B_3cm_10deg"]))
        self.assertTrue(all(30.0 < r <= 40.0 for r in radius["C_4cm_15deg"]))
        self.assertLess(max(radius["A_1cm_5deg"]), min(radius["B_3cm_10deg"]))
        self.assertLess(max(radius["B_3cm_10deg"]), min(radius["C_4cm_15deg"]))
        for bucket, rows in self.samples.items():  # 분류기도 같은 버킷 하나만 돌려준다
            self.assertEqual({self.envmod.bucket_of(*row) for row in rows}, {bucket})

    def test_ring_sampling_is_uniform_over_the_ring_area(self):
        # 링 위 균등이면 r_xy <= t 인 비율이 넓이비 (t² - inner²)/(outer² - inner²) 이고, 네 변 쪽에 고르게 놓인다.
        for bucket, (low, _, high, _) in SPEC.items():
            rows = self.samples[bucket]
            mid = (low + high) / 2.0
            expected = (mid ** 2 - low ** 2) / (high ** 2 - low ** 2)
            observed = sum(max(abs(dx), abs(dy)) * 1000.0 <= mid for dx, dy, _ in rows) / len(rows)
            self.assertAlmostEqual(observed, expected, delta=0.035, msg=bucket)
            sides = [0, 0, 0, 0]
            for dx, dy, _ in rows:
                sides[(0 if dx > 0 else 1) if abs(dx) >= abs(dy) else (2 if dy > 0 else 3)] += 1
            for count in sides:
                self.assertAlmostEqual(count / len(rows), 0.25, delta=0.035, msg=f"{bucket} {sides}")
            yaws = [math.degrees(dyaw) for _, _, dyaw in rows]
            self.assertAlmostEqual(sum(yaws) / len(yaws), 0.0, delta=SPEC[bucket][3] * 0.06, msg=bucket)
            self.assertGreater(max(yaws), SPEC[bucket][3] * 0.95)
            self.assertLess(min(yaws), -SPEC[bucket][3] * 0.95)

    def test_bucket_of_boundaries(self):
        of = self.envmod.bucket_of
        self.assertEqual(of(0.0, 0.0, 0.0), "A_1cm_5deg")
        self.assertEqual(of(0.010, -0.004, 0.0), "A_1cm_5deg")            # r_xy = 10.0mm 은 A
        self.assertEqual(of(0.0100001, 0.0, 0.0), "B_3cm_10deg")          # 10.0mm 초과는 B
        self.assertEqual(of(0.002, -0.030, 0.0), "B_3cm_10deg")           # r_xy = 30.0mm 은 B
        self.assertEqual(of(0.0300001, 0.0, 0.0), "C_4cm_15deg")
        self.assertEqual(of(-0.040, 0.040, math.radians(15.0)), "C_4cm_15deg")
        self.assertIsNone(of(0.0400001, 0.0, 0.0))
        self.assertIsNone(of(0.005, 0.0, math.radians(5.1)))              # A 구간인데 yaw 초과
        self.assertIsNone(of(0.020, 0.0, math.radians(10.1)))

    def test_full_box_sampling_keeps_the_legacy_random_stream(self):
        # 학습 데이터(고정 시드)는 inner=0 전체 상자에서 뽑는다. 난수 소비 순서가 바뀌면 데이터가 재현되지 않는다.
        np = self.np
        for seed in (0, 7, 300_001):
            a, b = np.random.default_rng(seed), np.random.default_rng(seed)
            legacy = (float(a.uniform(-0.045, 0.045)), float(a.uniform(-0.045, 0.045)),
                      float(math.radians(a.uniform(-18.0, 18.0))))
            self.assertEqual(self.envmod.sample_perturbation(b, 0.045, 18.0), legacy)

    def test_eval_perturbation_depends_only_on_bucket_and_seed(self):
        from ai_pipeline import eval_kpi_benchmark as bench
        for index, bucket in enumerate(SPEC):
            seeds = [bench.eval_seed(index, trial, bench.EVAL_SEED_BASE) for trial in range(50)]
            first = [bench.bucket_perturbation(bucket, seed) for seed in seeds]
            self.assertEqual(first, [bench.bucket_perturbation(bucket, seed) for seed in seeds])
            self.assertEqual({self.envmod.bucket_of(*p) for p in first}, {bucket})
        self.assertEqual(bench.BUCKET_KEYS, REPORT_KEYS)
        self.assertEqual(bench.UNSTRUCTURED, ("±3cm", "±4cm_15deg"))


@NEEDS_SIM
class StatisticsTest(unittest.TestCase):
    def test_wilson_interval_reference_values(self):
        from ai_pipeline.eval_kpi_benchmark import wilson
        self.assertEqual(wilson(100, 100), [0.963, 1.0])
        self.assertEqual(wilson(37, 100), [0.2818, 0.4678])
        self.assertEqual(wilson(0, 50), [0.0, 0.0714])
        low, high = wilson(45, 50)
        self.assertTrue(low < 0.9 < high)

    def test_paired_comparison_counts_discordant_pairs(self):
        from ai_pipeline.eval_kpi_benchmark import paired_comparison
        a = [{"seed": i, "success": i < 4} for i in range(10)]       # 4/10
        b = [{"seed": i, "success": i != 0} for i in range(10)]      # 9/10, 0번만 실패
        out = paired_comparison(a, b)
        self.assertEqual((out["b_only_success"], out["a_only_success"], out["gain_pp"]), (6, 1, 50.0))
        self.assertAlmostEqual(out["mcnemar_exact_p"], 2 * (1 + 7) / 2 ** 7, places=6)
        self.assertEqual(paired_comparison(a, a)["mcnemar_exact_p"], 1.0)
        with self.assertRaises(ValueError):
            paired_comparison(a, list(reversed(b)))


@NEEDS_REPORT
class OfficialComparisonReportTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = json.loads(REPORT.read_text(encoding="utf-8"))
        cls.log = KPI_LOG.read_text(encoding="utf-8")

    def test_nine_official_policies_in_plan_order(self):
        from ai_pipeline import eval_kpi_benchmark as bench
        self.assertEqual(tuple(self.report["main_policies"]), OFFICIAL_POLICIES)
        self.assertEqual(bench.MAIN_POLICIES, OFFICIAL_POLICIES)
        self.assertGreaterEqual(self.report["trials_per_bucket"], 30)
        self.assertTrue(5 <= self.report["low_data_demos"] <= 20)

    def test_every_trial_is_in_its_bucket_with_identical_perturbations_across_policies(self):
        from ai_pipeline.mujoco_omx_pack_env import bucket_of
        detail = self.report["trials_detail"]
        reference = detail["rule_ik"]
        for policy in OFFICIAL_POLICIES:
            for bucket, (low, inclusive, high, yaw) in SPEC.items():
                rows = detail[policy][bucket]
                self.assertEqual(len(rows), self.report["trials_per_bucket"])
                for row, ref in zip(rows, reference[bucket]):
                    dx, dy, dyaw = row["perturbation"]
                    r = max(abs(dx), abs(dy)) * 1000.0
                    self.assertTrue((r >= low if inclusive else r > low) and r <= high, f"{policy} {bucket} {r}")
                    self.assertLessEqual(abs(math.degrees(dyaw)), yaw + 1e-9)
                    self.assertEqual(bucket_of(dx, dy, dyaw), bucket)
                    self.assertEqual((row["seed"], row["perturbation"]), (ref["seed"], ref["perturbation"]))

    def test_rates_and_wilson_intervals_are_recomputed_from_trials(self):
        from ai_pipeline.eval_kpi_benchmark import wilson
        detail, n = self.report["trials_detail"], self.report["trials_per_bucket"]
        for policy in OFFICIAL_POLICIES:
            pooled = 0
            for bucket, key in REPORT_KEYS.items():
                wins = sum(r["success"] for r in detail[policy][bucket])
                self.assertAlmostEqual(self.report["buckets"][key][policy], wins / n, places=4)
                self.assertEqual(self.report["buckets"][key]["ci95"][policy], wilson(wins, n))
                pooled += wins if bucket != "A_1cm_5deg" else 0
            summary = self.report["summary"][policy]
            self.assertEqual(summary["unstructured_trials"], 2 * n)
            self.assertAlmostEqual(summary["unstructured_success_rate"], pooled / (2 * n), places=4)
            self.assertEqual(summary["unstructured_ci95"], wilson(pooled, 2 * n))

    def test_final_act_meets_85_percent_in_b_c_and_b_plus_c(self):
        acceptance = self.report["acceptance"]
        for key in ("final_act_B", "final_act_C", "final_act_B_plus_C"):
            self.assertGreaterEqual(acceptance[key], 0.85, key)
        self.assertTrue(acceptance["final_act_success_pass"])
        self.assertEqual(acceptance["final_act_B"], self.report["buckets"]["±3cm"]["act_dr_finetune_dagger"])
        self.assertEqual(acceptance["final_act_C"], self.report["buckets"]["±4cm_15deg"]["act_dr_finetune_dagger"])

    def test_low_data_comparison_uses_the_same_demos_for_both_policies(self):
        checkpoints = self.report["checkpoints"]
        standard = str(self.report["low_data_demos"])
        self.assertIn(standard, self.report["low_data_comparison"])
        for key, row in self.report["low_data_comparison"].items():
            scratch, finetune = checkpoints[row["scratch_policy"]], checkpoints[row["finetune_policy"]]
            self.assertEqual((scratch["episodes"], finetune["episodes"]), (int(key), int(key)))
            self.assertEqual(scratch["frames"], finetune["frames"], "같은 앞쪽 N 데모여야 한다")
            self.assertIsNone(scratch["init"])
            self.assertEqual(finetune["init"], "act_dr_pretrain.pt")
            self.assertEqual(row["scratch_unstructured"],
                             self.report["summary"][row["scratch_policy"]]["unstructured_success_rate"])
            self.assertEqual(row["finetune_unstructured"],
                             self.report["summary"][row["finetune_policy"]]["unstructured_success_rate"])
        row = self.report["low_data_comparison"][standard]
        self.assertEqual((row["scratch_policy"], row["finetune_policy"]), ("act_scratch_low", "act_dr_finetune_low"))

    def test_kpi_log_main_table_lists_both_rule_baselines_as_equals(self):
        table = [line for line in self.log.splitlines() if re.match(r"\| \d \| `", line)]
        self.assertEqual([re.search(r"`([a-z_]+)`", line).group(1) for line in table], list(OFFICIAL_POLICIES))
        for line in table[:2]:
            self.assertNotIn("보조", line)
            self.assertIn("Rule", line)
        for policy, line in zip(OFFICIAL_POLICIES, table):
            rate = self.report["summary"][policy]["unstructured_success_rate"]
            low, high = self.report["summary"][policy]["unstructured_ci95"]
            self.assertIn(f"**{rate * 100:.1f}%** [{low * 100:.1f}, {high * 100:.1f}]", line)
        self.assertIn(self.report["generated_at"], self.log)
        self.assertIn("개입 수집 분포", self.log)


class SuperiorityClaimWordingTest(unittest.TestCase):
    """ACT 의 Rule 대비 우위 표현은 '수동 재보정 없는 조건(act_dr_pretrain_only vs rule_ik)' 으로만 쓴다."""

    FILES = ("docs/experiments/KPI_LOG.md", "ai_pipeline/kpi_analysis_notes.md", "ai_pipeline/STAGE3_SUB_REPORT.md",
             "dashboard/index.html", "dashboard/js/act_panel.js", "dashboard/README.md", "docs/STAGE_GATES.md")
    # 과장 표현: 조건 없는 Rule 압도/우월, 재보정 Rule 보다 낫다는 주장
    BANNED = (r"Rule\s*(?:을|를|보다)\s*(?:압도|능가)", r"Rule\s*대비\s*(?:무조건|항상|압도)",
              r"재보정\s*Rule[^.\n|]*(?:보다|대비)[^.\n|]*(?:우수|우월|낫다|높다|앞선다)(?!고\s*할\s*수\s*없)",
              r"ACT\s*(?:가|는)\s*Rule\s*보다\s*(?:항상|언제나)")

    def test_no_unconditional_superiority_wording(self):
        for name in self.FILES:
            path = ROOT / name
            if not path.exists():
                continue
            text = path.read_text(encoding="utf-8")
            for pattern in self.BANNED:
                match = re.search(pattern, text)
                self.assertIsNone(match, f"{name}: 과장 표현 '{match.group(0) if match else ''}'")

    def test_every_superiority_statement_names_the_no_recalibration_condition(self):
        for name in self.FILES:
            path = ROOT / name
            if not path.exists():
                continue
            for line in path.read_text(encoding="utf-8").splitlines():
                if "우위" not in line:
                    continue
                scoped = ("재보정 없" in line or "재보정하지 않" in line or "미보정" in line or "주장하지 않" in line or "한정" in line
                          or "측정되지 않" in line or "없다" in line)
                self.assertTrue(scoped, f"{name}: 조건 없는 우위 문구 → {line.strip()[:120]}")

    def test_dashboard_states_the_claim_scope_and_shows_both_rules(self):
        panel = (ROOT / "dashboard" / "js" / "act_panel.js").read_text(encoding="utf-8")
        page = (ROOT / "dashboard" / "index.html").read_text(encoding="utf-8")
        for key in ("unstructured_rule_success_rate", "rule_recalibrated_success_rate", "dr_zero_shot_success_rate",
                    "scratch_low_success_rate", "dr_finetune_low_success_rate"):
            self.assertIn(key, panel)
        self.assertIn("미보정 Rule", panel)
        self.assertIn("재보정 Rule", panel)
        self.assertIn("수동 재보정 없이", page)
        self.assertIn("재보정 Rule 대비 우위는 주장하지 않", page)


class Stage3FmsReportFreshnessTest(unittest.TestCase):
    """`run_stage3_e2e.py` 산출물이 최신 KPI 리포트와 같은 측정을 가리키는지 (P2-4)."""

    FMS_REPORT = ROOT / "ros2_ws" / "src" / "fms_core" / "stage3_fms_report.json"

    def test_fms_report_is_pass_timestamped_and_linked_to_the_kpi_report(self):
        if not self.FMS_REPORT.exists():
            self.skipTest("stage3_fms_report.json 없음")
        fms = json.loads(self.FMS_REPORT.read_text(encoding="utf-8"))
        self.assertEqual(fms["status"], "PASS")
        self.assertRegex(fms["generated_at"], r"^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}[+-]\d{2}:\d{2}$")
        for section in ("hotswap_and_hil", "safety_100hz_and_async_ipc", "demo_30s_and_mcap",
                        "latency_spike_failsafe", "kpi_report_linkage"):
            self.assertTrue(fms[section]["passed"], section)
        for name in ("spike_35_80ms", "timeout_gt_100ms", "disconnect"):
            scenario = fms["latency_spike_failsafe"][name]
            self.assertEqual(scenario["control_loop_blocking_events"], 0, name)
            self.assertEqual(scenario["heartbeat_blocking_events"], 0, name)
            self.assertEqual(scenario["safety_violations"], 0, name)
            self.assertLessEqual(scenario["max_joint_vel_rad_s"], 2.5 + 1e-6, name)
            self.assertLessEqual(scenario["max_joint_acc_rad_s2"], 35.0 + 1e-6, name)
            self.assertGreaterEqual(scenario["min_z_tcp_m"], 0.08, name)
        if not REPORT.exists():
            self.skipTest("KPI 리포트 없음")
        kpi = json.loads(REPORT.read_text(encoding="utf-8"))
        linked = fms["kpi_report_linkage"]["kpi_comparison"]
        self.assertEqual(linked["status"], "measured")
        self.assertEqual(linked["report_source"], "ai_pipeline/kpi_benchmark_report.json")
        self.assertEqual(linked["measured_at"], kpi["generated_at"], "E2E 가 본 KPI 리포트가 최신본이 아님")
        self.assertGreaterEqual(fms["generated_at"], kpi["generated_at"], "E2E 는 KPI 재측정 뒤에 다시 돌려야 한다")
        for key in ("unstructured_rule_success_rate", "rule_recalibrated_success_rate", "dr_zero_shot_success_rate",
                    "scratch_low_success_rate", "dr_finetune_low_success_rate", "unstructured_act_success_rate"):
            self.assertAlmostEqual(linked[key], kpi[key], places=4, msg=key)
        dashboard = (ROOT / "dashboard" / "js" / "kpi_data.js").read_text(encoding="utf-8")
        self.assertIn(f'"generated_at": "{kpi["generated_at"]}"', dashboard)


if __name__ == "__main__":
    unittest.main()
