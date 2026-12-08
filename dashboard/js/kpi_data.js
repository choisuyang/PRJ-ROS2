/* eval_kpi_benchmark.py 가 생성한 실측값. 직접 수정하지 않는다. */
(window.PRJ = window.PRJ || {}).kpiReport = {
  "generated_at": "2026-12-08T19:19:30+09:00",
  "trials_per_bucket": 50,
  "unstructured_act_success_rate": 1.0,
  "unstructured_rule_success_rate": 0.46,
  "rule_recalibrated_success_rate": 1.0,
  "zero_shot_success_rate": 0.05,
  "dr_zero_shot_success_rate": 0.98,
  "low_data_demos": 10,
  "scratch_low_success_rate": 0.57,
  "dr_finetune_low_success_rate": 1.0,
  "scratch_success_rate": 0.97,
  "dr_finetune_success_rate": 1.0,
  "dr_finetune_dagger_success_rate": 1.0,
  "mean_infer_latency_ms": 15.83,
  "p95_infer_latency_ms": 25.09,
  "p99_infer_latency_ms": 31.997,
  "latency_all_runs_within_budget": true,
  "safety_violations": 0,
  "report_source": "ai_pipeline/kpi_benchmark_report.json",
  "superiority_claim_scope": "타깃 도메인 수동 재보정 없이 투입되는 조건 (act_dr_pretrain_only vs rule_ik)",
  "unstructured_ci95": {
    "rule_ik": [
      0.3656,
      0.5574
    ],
    "rule_ik_target_recalibrated": [
      0.963,
      1.0
    ],
    "act_zero_shot": [
      0.0215,
      0.1118
    ],
    "act_dr_pretrain_only": [
      0.93,
      0.9945
    ],
    "act_scratch_low": [
      0.4722,
      0.6627
    ],
    "act_dr_finetune_low": [
      0.963,
      1.0
    ],
    "act_scratch": [
      0.9155,
      0.9897
    ],
    "act_dr_finetune": [
      0.963,
      1.0
    ],
    "act_dr_finetune_dagger": [
      0.963,
      1.0
    ]
  },
  "latency_runs": [
    {
      "run": 1,
      "p50": 15.284,
      "p95": 19.805,
      "p99": 24.058,
      "max": 30.235,
      "pass": true
    },
    {
      "run": 2,
      "p50": 15.369,
      "p95": 19.797,
      "p99": 22.427,
      "max": 38.139,
      "pass": true
    },
    {
      "run": 3,
      "p50": 15.234,
      "p95": 20.016,
      "p99": 23.049,
      "max": 32.877,
      "pass": true
    },
    {
      "run": 4,
      "p50": 15.139,
      "p95": 25.09,
      "p99": 31.997,
      "max": 45.173,
      "pass": true
    },
    {
      "run": 5,
      "p50": 15.38,
      "p95": 19.985,
      "p99": 23.576,
      "max": 37.485,
      "pass": true
    }
  ],
  "buckets": {
    "±1cm": {
      "trials": 50,
      "rule_ik": 0.46,
      "rule_ik_target_recalibrated": 1.0,
      "act_zero_shot": 0.0,
      "act_dr_pretrain_only": 1.0,
      "act_scratch_low": 0.38,
      "act_dr_finetune_low": 1.0,
      "act_scratch": 1.0,
      "act_dr_finetune": 1.0,
      "act_dr_finetune_dagger": 1.0
    },
    "±3cm": {
      "trials": 50,
      "rule_ik": 0.42,
      "rule_ik_target_recalibrated": 1.0,
      "act_zero_shot": 0.02,
      "act_dr_pretrain_only": 0.98,
      "act_scratch_low": 0.6,
      "act_dr_finetune_low": 1.0,
      "act_scratch": 1.0,
      "act_dr_finetune": 1.0,
      "act_dr_finetune_dagger": 1.0
    },
    "±4cm_15deg": {
      "trials": 50,
      "rule_ik": 0.5,
      "rule_ik_target_recalibrated": 1.0,
      "act_zero_shot": 0.08,
      "act_dr_pretrain_only": 0.98,
      "act_scratch_low": 0.54,
      "act_dr_finetune_low": 1.0,
      "act_scratch": 0.94,
      "act_dr_finetune": 1.0,
      "act_dr_finetune_dagger": 1.0
    }
  }
};
