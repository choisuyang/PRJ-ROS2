"""정량 KPI 벤치마크: degraded_real_sim 에서 고정 시드로 정책들을 동일 초기 조건 평가.

  python -m ai_pipeline.eval_kpi_benchmark --trials 50

출력: ai_pipeline/kpi_benchmark_report.json, docs/experiments/KPI_LOG.md, dashboard/js/kpi_data.js

규격(PLAN v2.4 §6.3 / ADR-007):
  P2-3  r_xy = max(|dx|,|dy|) 비중첩 3구간 사각 링 버킷 (A 0~10mm, B 10초과~30mm, C 30초과~40mm)
  P1-5  9종 공식 비교군(미보정·재보정 Rule 동등 병기, 저데이터 Scratch vs DR+Fine-tune), Wilson 95% CI
  P1-4  20Hz 추론 지연은 런마다 따로 판정(런 단독 p99 <= 35ms, 합산 판정 없음) + 스파이크 주입 안전 보호
"""

from __future__ import annotations

import argparse
import dataclasses
from datetime import datetime
import json
import math
import multiprocessing as mp
from pathlib import Path
import platform
import socket
import subprocess
import sys
import time

import numpy as np

from ai_pipeline.collect_demos import CHECKPOINTS, DAGGER_PERTURBATION, DATA_ROOT, git_commit
from ai_pipeline.mujoco_omx_pack_env import (
    BUCKETS, UNSTRUCTURED_BUCKETS, OMXPackEnv, bucket_of, chebyshev_radius_mm, kinematic_consistency_error,
    sample_bucket_perturbation, sample_domain,
)
from ai_pipeline.scripted_policies import (
    VisionCompensatedRuleIKPolicy, calibrate_pixel_to_metre, red_centroid,
)
from ai_pipeline.train_act import LOW_DATA_DEMOS, STANDARD_LOW_DEMOS

ROOT = Path(__file__).resolve().parents[1]
REPORT_PATH = ROOT / "ai_pipeline" / "kpi_benchmark_report.json"
LOG_PATH = ROOT / "docs" / "experiments" / "KPI_LOG.md"
NOTES_PATH = ROOT / "ai_pipeline" / "kpi_analysis_notes.md"
DASHBOARD_DATA = ROOT / "dashboard" / "js" / "kpi_data.js"
EVAL_SEED_BASE = 900_000
BUCKET_KEYS = {"A_1cm_5deg": "±1cm", "B_3cm_10deg": "±3cm", "C_4cm_15deg": "±4cm_15deg"}
UNSTRUCTURED = tuple(BUCKET_KEYS[b] for b in UNSTRUCTURED_BUCKETS)
SUCCESS_TARGET = 0.85
LATENCY_BUDGET_MS = 35.0
LATENCY_SAMPLES_PER_RUN = 600
LATENCY_RUNS = 5
LATENCY_WARMUP_REQUESTS = 40
SWEEP_DEMOS = tuple(n for n in LOW_DATA_DEMOS if n != STANDARD_LOW_DEMOS)

CHECKPOINT_OF = {
    "act_zero_shot": "act_clean_zeroshot.pt",
    "act_dr_pretrain_only": "act_dr_pretrain.pt",
    "act_scratch_low": f"act_target_scratch_low{STANDARD_LOW_DEMOS}.pt",
    "act_dr_finetune_low": f"act_dr_finetune_low{STANDARD_LOW_DEMOS}.pt",
    "act_scratch": "act_target_scratch.pt",
    "act_dr_finetune": "act_dr_finetune.pt",
    "act_dr_finetune_dagger": "act_dr_finetune_dagger.pt",
    "act_final_no_ensemble": "act_dr_finetune_dagger.pt",
    **{f"act_scratch_low{n}": f"act_target_scratch_low{n}.pt" for n in SWEEP_DEMOS},
    **{f"act_dr_finetune_low{n}": f"act_dr_finetune_low{n}.pt" for n in SWEEP_DEMOS},
}
# PLAN §6.3.2 주 테이블 표준 행 (순서 고정). 두 Rule 은 같은 지위로 맨 위에 나란히 둔다.
MAIN_POLICIES = ("rule_ik", "rule_ik_target_recalibrated", "act_zero_shot", "act_dr_pretrain_only",
                 "act_scratch_low", "act_dr_finetune_low", "act_scratch", "act_dr_finetune",
                 "act_dr_finetune_dagger")
EXTRA_POLICIES = (*(f"act_scratch_low{n}" for n in SWEEP_DEMOS), *(f"act_dr_finetune_low{n}" for n in SWEEP_DEMOS),
                  "act_final_no_ensemble")
ALL_POLICIES = (*MAIN_POLICIES, *EXTRA_POLICIES)
FINAL_POLICY = "act_dr_finetune_dagger"
LABELS = {
    "rule_ik": "미보정 Rule (소스 공칭 고정 베이스라인)",
    "rule_ik_target_recalibrated": "재보정 Rule (타깃 오프셋 보정 / 오라클 베이스라인)",
    "act_zero_shot": "ACT Clean Zero-shot",
    "act_dr_pretrain_only": "ACT DR Zero-shot (수동 재보정 없음)",
    "act_scratch_low": f"ACT Target Scratch (저데이터 {STANDARD_LOW_DEMOS} 데모)",
    "act_dr_finetune_low": f"ACT DR + Target Fine-tune (저데이터 {STANDARD_LOW_DEMOS} 데모)",
    "act_scratch": "ACT Target Scratch (40 데모)",
    "act_dr_finetune": "ACT DR + Target Fine-tune (40 데모)",
    "act_dr_finetune_dagger": "ACT DR + Fine-tune + DAgger-lite HIL (Final)",
    "act_final_no_ensemble": "(보조) Final ACT, Temporal Ensembling 끔",
    **{f"act_scratch_low{n}": f"(보조) ACT Target Scratch ({n} 데모)" for n in SWEEP_DEMOS},
    **{f"act_dr_finetune_low{n}": f"(보조) ACT DR + Target Fine-tune ({n} 데모)" for n in SWEEP_DEMOS},
}
TARGET_DATA = {
    "rule_ik": "0 (소스 `clean_sim` 보정 고정)",
    "rule_ik_target_recalibrated": "타깃 40 데모로 픽셀→미터 재보정",
    "act_zero_shot": "0 (`clean_sim` 1600 데모 학습)",
    "act_dr_pretrain_only": "0 (DR 1600 데모 사전학습)",
    "act_scratch_low": f"타깃 {STANDARD_LOW_DEMOS} 데모",
    "act_dr_finetune_low": f"DR 사전학습 + 같은 타깃 {STANDARD_LOW_DEMOS} 데모",
    "act_scratch": "타깃 40 데모",
    "act_dr_finetune": "DR 사전학습 + 타깃 40 데모",
    "act_dr_finetune_dagger": "DR 사전학습 + 타깃 40 데모 + HIL 20 에피소드",
}


def low_pair(n: int) -> tuple[str, str]:
    """(scratch, finetune) 비교군 ID. 표준 N_low 는 접미사 없는 공식 ID 를 쓴다."""
    if n == STANDARD_LOW_DEMOS:
        return "act_scratch_low", "act_dr_finetune_low"
    return f"act_scratch_low{n}", f"act_dr_finetune_low{n}"


def eval_seed(bucket_index: int, trial: int, base: int) -> int:
    return base + bucket_index * 1_000 + trial


def recalibrated_rule_matrix() -> np.ndarray:
    """타깃 도메인 데모의 (첫 프레임 센트로이드 → 파지 명령의 FK 위치) 선형 회귀."""
    from ai_pipeline.dataset_pipeline import load_dataset
    from ai_pipeline.mujoco_omx_pack_env import OMX4DOFKinematics, OMXParams

    data = load_dataset(DATA_ROOT / "target")
    kin = OMX4DOFKinematics(OMXParams())
    pixels, metres, start = [], [], 0
    for length in data["lengths"]:
        action = data["action"][start:start + length]
        centroid = red_centroid(data["images"][start, 0])
        closing = int(np.argmax(action[:, 4] < 0.055))
        if centroid is not None and closing > 0:
            pixels.append((*centroid, 1.0))
            metres.append(kin.forward_kinematics(action[closing - 1][:4])[0][:2])
        start += length
    matrix, *_ = np.linalg.lstsq(np.array(pixels), np.array(metres), rcond=None)
    return matrix.T


_WORKER: dict = {}


def _policy(name: str, calibrations: dict):
    if name.startswith("rule"):
        return VisionCompensatedRuleIKPolicy(calibrations[name])
    from ai_pipeline.act_model import ACTRunner
    return ACTRunner(CHECKPOINTS / CHECKPOINT_OF[name], temporal_ensemble=name != "act_final_no_ensemble")


def run_trial(env: OMXPackEnv, policy, seed: int, perturbation, domain_params=None) -> dict:
    env.reset(seed=seed, perturbation=perturbation, domain_params=domain_params)
    policy.reset()
    is_rule = isinstance(policy, VisionCompensatedRuleIKPolicy)
    grasp_error, previous, jerk, last_delta = None, None, [], None
    while not env.done:
        if is_rule:
            action = policy.act(env.observe() if not policy.traj else {})
        else:
            action = policy.act(env.observe())
        if grasp_error is None and action[4] < 0.045:
            grasp_error = float(np.linalg.norm(env.tcp_pos[:2] - env.cube_pos[:2]) * 1000.0)
        if previous is not None:
            delta = np.asarray(action[:4]) - previous
            if last_delta is not None:
                jerk.append(float(np.abs(delta - last_delta).mean()))
            last_delta = delta
        previous = np.asarray(action[:4])
        env.step(action)
    return {
        "success": bool(env.success), "failure": env.failure_mode(), "steps": env.step_count,
        "grasp_xy_error_mm": grasp_error, "action_jerk_rad": float(np.mean(jerk)) if jerk else 0.0,
        "safety_violations": env.safety.safety_violations, "safety_clamps": env.safety.safety_clamp_count,
    }


def bucket_perturbation(bucket: str, seed: int) -> tuple[float, float, float]:
    """평가용 초기 외란. 정책과 무관하게 (버킷, 시드)만으로 정해져 전 정책이 같은 외란을 받는다."""
    return sample_bucket_perturbation(np.random.default_rng(seed), bucket)


def _evaluate_job(job: tuple) -> tuple:
    name, bucket, bucket_index, trials, base, calibrations = job
    if "env" not in _WORKER:
        _WORKER["env"] = OMXPackEnv("degraded_real_sim")
    env = _WORKER["env"]
    policy = _policy(name, calibrations)
    rows = []
    for trial in range(trials):
        seed = eval_seed(bucket_index, trial, base)
        perturbation = bucket_perturbation(bucket, seed)
        rows.append({"seed": seed, "perturbation": perturbation,
                     "r_xy_mm": round(chebyshev_radius_mm(perturbation[0], perturbation[1]), 4),
                     "dyaw_deg": round(math.degrees(perturbation[2]), 4),
                     **run_trial(env, policy, seed, perturbation)})
    return name, bucket, rows


def evaluate(policies, trials: int, workers: int = 4, base: int = EVAL_SEED_BASE, calibrations=None) -> dict:
    jobs = [(name, bucket, i, trials, base, calibrations)
            for name in policies for i, bucket in enumerate(BUCKETS)]
    results: dict = {name: {} for name in policies}
    if workers <= 1:
        outputs = map(_evaluate_job, jobs)
    else:
        pool = mp.get_context("spawn").Pool(workers)
        outputs = pool.imap_unordered(_evaluate_job, jobs)
    for name, bucket, rows in outputs:
        results[name][bucket] = rows
        print(f"{name:30s} {bucket:12s} {sum(r['success'] for r in rows)}/{len(rows)}", flush=True)
    if workers > 1:
        pool.close()
        pool.join()
    return results


def wilson(successes: int, n: int, z: float = 1.96) -> list[float]:
    if n == 0:
        return [0.0, 0.0]
    p = successes / n
    d = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / d
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(max(0.0, centre - half), 4), round(min(1.0, centre + half), 4)]


def paired_comparison(rows_a: list[dict], rows_b: list[dict]) -> dict:
    """같은 시드·같은 외란으로 평가한 두 정책(A 기준, B 비교)의 짝 비교. 정확 McNemar(양측 이항) p 값."""
    if [r["seed"] for r in rows_a] != [r["seed"] for r in rows_b]:
        raise ValueError("짝 비교는 같은 시드 순서가 필요합니다")
    only_b = sum(1 for a, b in zip(rows_a, rows_b) if b["success"] and not a["success"])
    only_a = sum(1 for a, b in zip(rows_a, rows_b) if a["success"] and not b["success"])
    n = only_a + only_b
    p_value = 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, k) for k in range(min(only_a, only_b) + 1)) / 2 ** n)
    rate = lambda rows: sum(r["success"] for r in rows) / len(rows)
    return {"trials": len(rows_a), "gain_pp": round((rate(rows_b) - rate(rows_a)) * 100, 2),
            "b_only_success": only_b, "a_only_success": only_a, "mcnemar_exact_p": float(f"{p_value:.4g}")}


def rule_sensitivity(calibration: np.ndarray, trials: int = 30) -> list[dict]:
    """Rule 성공률이 카메라 횡방향 편향·joint1 영점 편향에 얼마나 민감한지 (B+C 구간)."""
    env = OMXPackEnv("degraded_real_sim")
    policy = VisionCompensatedRuleIKPolicy(calibration)
    rows = []
    for cam_x in (0.0075, 0.0090, 0.0100, 0.0110):
        for q1 in (-0.008, 0.0, 0.008):
            successes = 0
            for trial in range(trials):
                seed = 950_000 + trial
                dp = sample_domain("degraded_real_sim", np.random.default_rng(seed))
                dp = dataclasses.replace(dp, cam_offset=(-cam_x, 0.005, 0.0), joint_bias=(q1, *dp.joint_bias[1:]))
                perturbation = bucket_perturbation("B_3cm_10deg" if trial % 2 else "C_4cm_15deg", seed)
                successes += run_trial(env, policy, seed, perturbation, dp)["success"]
            rows.append({"cam_offset_norm_cm": round(math.hypot(0.005, cam_x) * 100, 2),
                         "cam_lateral_cm": round(cam_x * 100, 2), "joint1_bias_rad": q1,
                         "success_rate": round(successes / trials, 4), "trials": trials})
    env.close()
    return rows


# --------------------------------------------------------------------------- 지연 (P1-4)

def _percentiles(values: list[float]) -> dict:
    a = np.asarray(values)
    return {"mean": round(float(a.mean()), 3), "p50": round(float(np.percentile(a, 50)), 3),
            "p95": round(float(np.percentile(a, 95)), 3), "p99": round(float(np.percentile(a, 99)), 3),
            "max": round(float(a.max()), 3), "samples": len(values)}


def _latency_request(run: int, i: int, rng: np.random.Generator) -> dict:
    return {
        "schema_version": "1.2", "type": "act_infer_request", "request_id": f"lat-{run}-{i}",
        "episode_id": f"EP-LAT-{run}-{i // 85}", "step_idx": i % 85, "domain": "degraded_real_sim",
        "q_rad": [1.57, -0.4, 0.3, 0.6], "q_vel_rad_s": [0.0] * 4, "gripper_m": 0.056,
        "obs_vector": [float(rng.uniform(-0.04, 0.04)), 0.25 + float(rng.uniform(-0.04, 0.04)), 0.235, 0.0],
        "chunk_size": 10,
    }


class _ServerProcess:
    """추론 서버를 배포 형태 그대로 별도 프로세스·임시 포트로 띄운다(18765 잔존 리스너와 무관)."""

    def __init__(self, device: str) -> None:
        self.proc = subprocess.Popen(
            [sys.executable, "-u", "-m", "ai_pipeline.act_inference_server", "--port", "0", "--device", device],
            cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8")
        self.banner = ""
        self.port = 0
        deadline = time.time() + 180
        while time.time() < deadline:
            line = self.proc.stdout.readline()
            if not line:
                break
            if "ACT inference server 127.0.0.1:" in line:
                self.banner = line.strip()
                self.port = int(line.split("127.0.0.1:")[1].split()[0])
                return
        self.close()
        raise RuntimeError("ACT 추론 서버 프로세스가 시작되지 않았습니다")

    def close(self) -> None:
        if self.proc.poll() is None:
            if sys.platform == "win32":  # venv 런처가 띄운 실제 인터프리터까지 함께 끝낸다
                subprocess.run(["taskkill", "/PID", str(self.proc.pid), "/T", "/F"], capture_output=True)
            else:
                self.proc.terminate()
        try:
            self.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def summarize_latency_runs(runs_round_trip: list[list[float]], runs_server: list[list[float]],
                           budget_ms: float = LATENCY_BUDGET_MS) -> dict:
    """런별 통계와 판정. 판정은 런마다 따로 한다. 합산(pooled) 값은 참고용이며 판정에 쓰지 않는다."""
    runs = []
    for index, (round_trip, server) in enumerate(zip(runs_round_trip, runs_server), start=1):
        stats = _percentiles(round_trip)
        runs.append({"run": index, **stats, "server_p99": round(float(np.percentile(server, 99)), 3),
                     "over_budget_samples": sum(v > budget_ms for v in round_trip),
                     "over_100ms_samples": sum(v > 100.0 for v in round_trip),
                     "pass": bool(stats["p99"] <= budget_ms)})
    pooled = [v for run in runs_round_trip for v in run]
    worst = max(runs, key=lambda r: r["p99"])
    return {
        "verdict_basis": "per_run_p99 (합산 판정 없음)", "budget_ms": budget_ms,
        "runs": runs, "runs_total": len(runs), "runs_passed": sum(r["pass"] for r in runs),
        "all_runs_within_budget": all(r["pass"] for r in runs),
        "worst_run": worst["run"], "worst_run_p99_ms": worst["p99"],
        "worst_run_p95_ms": max(r["p95"] for r in runs), "max_ms": max(r["max"] for r in runs),
        "over_budget_samples": sum(r["over_budget_samples"] for r in runs),
        "over_100ms_samples": sum(r["over_100ms_samples"] for r in runs),
        "pooled_reference_only": {"tcp_round_trip_ms": _percentiles(pooled),
                                  "server_processing_ms": _percentiles([v for run in runs_server for v in run])},
    }


def measure_latency(samples: int = LATENCY_SAMPLES_PER_RUN, rate_hz: float = 20.0, device: str = "cpu",
                    repeats: int = LATENCY_RUNS, warmup: int = LATENCY_WARMUP_REQUESTS) -> dict:
    """20Hz 간격으로 TCP 요청을 보내 왕복 지연(장면 렌더 포함)과 서버 처리 시간을 런별로 잰다.

    각 런 앞의 warmup 회 요청(소켓·캐시 워밍업)은 표본에서 뺀다. 런 사이에 표본을 버리거나 고르지 않는다.
    """
    from ai_pipeline.act_inference_server import recv_message, send_message

    server = _ServerProcess(device)
    runs_round_trip, runs_server = [], []
    try:
        with socket.create_connection(("127.0.0.1", server.port), timeout=5) as sock:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            rng = np.random.default_rng(0)
            for run in range(repeats):
                round_trip, server_side = [], []
                next_tick = time.perf_counter()
                for i in range(-warmup, samples):
                    request = _latency_request(run, max(i, 0), rng)
                    start = time.perf_counter()
                    send_message(sock, request)
                    response = recv_message(sock)
                    elapsed = (time.perf_counter() - start) * 1000.0
                    if not response.get("ok"):
                        raise RuntimeError(f"추론 실패: {response}")
                    if i >= 0:
                        round_trip.append(elapsed)
                        server_side.append(response["infer_latency_ms"])
                    next_tick += 1.0 / rate_hz
                    time.sleep(max(0.0, next_tick - time.perf_counter()))
                runs_round_trip.append(round_trip)
                runs_server.append(server_side)
                print(f"latency[{device}] run {run + 1}: {_percentiles(round_trip)}", flush=True)
    finally:
        server.close()
    return {**summarize_latency_runs(runs_round_trip, runs_server), "rate_hz": rate_hz, "device": device,
            "samples_per_run": samples, "warmup_requests_per_run": warmup, "server_process": "separate",
            "server_banner": server.banner,
            "measured_at": datetime.now().astimezone().isoformat(timespec="seconds")}


def benchmark_latency() -> dict:
    latency = measure_latency()
    latency["gpu_comparison"] = (measure_latency(device="cuda", repeats=1)
                                 if hardware()["gpu"] != "cpu" else None)
    return latency


def spike_protection() -> dict:
    """35~80ms 스파이크 / >100ms 정지 / 연결 단절 주입 시 안전 평면 보호 (fms_bridge.act_spike_harness)."""
    from fms_bridge.act_spike_harness import run_all_spike_scenarios

    scenarios = run_all_spike_scenarios()
    for scenario in scenarios.values():
        scenario.pop("rows")
        limits = scenario["limits"]
        scenario["pass"] = bool(
            scenario["control_loop_blocking_events"] == 0 and scenario["heartbeat_blocking_events"] == 0
            and scenario["fallback_ticks_without_failsafe"] == 0 and scenario["failsafe_targets_all_safe_pose"]
            and scenario["max_joint_vel_rad_s"] <= limits["max_joint_vel_rad_s"] + 1e-6
            and scenario["max_joint_acc_rad_s2"] <= limits["max_joint_acc_rad_s2"] + 1e-6
            and scenario["min_z_tcp_m"] >= limits["min_z_tcp_m"] and scenario["safety_violations"] == 0
            and scenario["boundary_stop_substeps"] == 0)
    scenarios["spike_35_80ms"]["pass"] &= scenarios["spike_35_80ms"]["failsafe_ticks"] == 0
    for name in ("timeout_gt_100ms", "disconnect"):
        scenarios[name]["pass"] &= scenarios[name]["failsafe_ticks"] > 0
    return {"measured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
            "all_pass": all(s["pass"] for s in scenarios.values()), "scenarios": scenarios}


def hardware() -> dict:
    import torch
    return {"platform": platform.platform(), "python": platform.python_version(), "torch": torch.__version__,
            "gpu": torch.cuda.get_device_name(0) if torch.cuda.is_available() else "cpu"}


# --------------------------------------------------------------------------- 리포트

def bucket_definitions() -> dict:
    out = {}
    for bucket, (inner, outer, yaw) in BUCKETS.items():
        out[bucket] = {
            "report_key": BUCKET_KEYS[bucket], "r_xy_metric": "max(|dx|, |dy|) [mm]",
            "r_xy_min_mm": inner * 1000.0, "r_xy_min_inclusive": inner == 0.0, "r_xy_max_mm": outer * 1000.0,
            "r_xy_max_inclusive": True, "yaw_abs_max_deg": yaw,
            "sampling": (f"[-{outer * 1000:.1f}, +{outer * 1000:.1f}]^2 mm"
                         + (f" \\ [-{inner * 1000:.1f}, +{inner * 1000:.1f}]^2 mm 사각 링" if inner else "")
                         + f" 균등 × U(-{yaw:.1f}°, +{yaw:.1f}°)"),
            "unstructured": bucket in UNSTRUCTURED_BUCKETS,
        }
    return out


def check_bucket_membership(results: dict) -> dict:
    """모든 시행의 외란이 제 버킷의 r_xy 구간·yaw 한계 안에 있고, 정책 간 외란이 같은지 확인한다."""
    observed = {}
    reference = next(iter(results.values()))
    for bucket in BUCKETS:
        for name, per_bucket in results.items():
            for row, ref in zip(per_bucket[bucket], reference[bucket]):
                if bucket_of(*row["perturbation"]) != bucket:
                    raise ValueError(f"{name} {bucket} seed {row['seed']}: 외란이 버킷 밖 {row['perturbation']}")
                if list(row["perturbation"]) != list(ref["perturbation"]) or row["seed"] != ref["seed"]:
                    raise ValueError(f"{name} {bucket} seed {row['seed']}: 정책 간 초기 외란 불일치")
        radii = [r["r_xy_mm"] for r in reference[bucket]]
        yaws = [abs(r["dyaw_deg"]) for r in reference[bucket]]
        observed[bucket] = {"r_xy_min_mm": round(min(radii), 3), "r_xy_max_mm": round(max(radii), 3),
                            "yaw_abs_max_deg": round(max(yaws), 3), "trials": len(radii)}
    return observed


def build_report(results: dict, trials: int, latency: dict, spikes: dict, sensitivity: list, base: int) -> dict:
    import mujoco
    from ai_pipeline.act_model import load_checkpoint

    count = lambda rows: sum(r["success"] for r in rows)
    rate = lambda rows: count(rows) / len(rows)
    observed = check_bucket_membership(results)
    buckets: dict = {}
    for bucket, key in BUCKET_KEYS.items():
        entry = {"trials": trials, "bucket_id": bucket}
        for name in ALL_POLICIES:
            entry[name] = round(rate(results[name][bucket]), 4)
        entry["ci95"] = {name: wilson(count(results[name][bucket]), trials) for name in ALL_POLICIES}
        buckets[key] = entry
    unstructured_rows = lambda name: [r for bucket in UNSTRUCTURED_BUCKETS for r in results[name][bucket]]
    summary: dict = {}
    for name in ALL_POLICIES:
        rows = unstructured_rows(name)
        every = [r for bucket in BUCKET_KEYS for r in results[name][bucket]]
        failures: dict = {}
        for r in every:
            if not r["success"]:
                failures[r["failure"]] = failures.get(r["failure"], 0) + 1
        errors = lambda ok: [r["grasp_xy_error_mm"] for r in every
                             if r["success"] is ok and r["grasp_xy_error_mm"] is not None]
        summary[name] = {
            "label": LABELS[name],
            "unstructured_success_rate": round(rate(rows), 4),
            "unstructured_successes": count(rows),
            "unstructured_ci95": wilson(count(rows), len(rows)),
            "unstructured_trials": len(rows), "failure_modes": failures,
            "grasp_xy_error_mm_success": round(float(np.median(errors(True))), 2) if errors(True) else None,
            "grasp_xy_error_mm_failure": round(float(np.median(errors(False))), 2) if errors(False) else None,
            "mean_action_jerk_rad": round(float(np.mean([r["action_jerk_rad"] for r in every])), 5),
            "safety_violations": sum(r["safety_violations"] for r in every),
            "safety_clamps": sum(r["safety_clamps"] for r in every),
        }
    checkpoints = {name: load_checkpoint(CHECKPOINTS / CHECKPOINT_OF[name], "cpu")[2]
                   for name in ALL_POLICIES if name in CHECKPOINT_OF and name != "act_final_no_ensemble"}
    datasets = {p.parent.name: json.loads(p.read_text(encoding="utf-8"))
                for p in sorted(DATA_ROOT.glob("*/collection.json"))}
    env = OMXPackEnv("degraded_real_sim", render=False)
    fk_error = kinematic_consistency_error(env)
    domain = sample_domain("degraded_real_sim", np.random.default_rng(0)).as_dict()
    s = lambda name: summary[name]["unstructured_success_rate"]

    low_data = {}
    for n in LOW_DATA_DEMOS:
        scratch, finetune = low_pair(n)
        low_data[str(n)] = {
            "demos": n, "scratch_policy": scratch, "finetune_policy": finetune,
            "scratch_unstructured": s(scratch), "scratch_ci95": summary[scratch]["unstructured_ci95"],
            "finetune_unstructured": s(finetune), "finetune_ci95": summary[finetune]["unstructured_ci95"],
            "paired": paired_comparison(unstructured_rows(scratch), unstructured_rows(finetune)),
        }
    final = {key: buckets[key][FINAL_POLICY] for key in UNSTRUCTURED}
    acceptance = {
        "success_target": SUCCESS_TARGET,
        "final_act_B": final[UNSTRUCTURED[0]], "final_act_C": final[UNSTRUCTURED[1]],
        "final_act_B_plus_C": s(FINAL_POLICY),
        "final_act_success_pass": bool(min(*final.values(), s(FINAL_POLICY)) >= SUCCESS_TARGET),
        "trials_per_bucket_pass": trials >= 30,
        "latency_all_runs_pass": bool(latency["all_runs_within_budget"]),
        "spike_protection_pass": bool(spikes["all_pass"]),
        "safety_violations_pass": sum(v["safety_violations"] for v in summary.values()) == 0,
    }
    # ADR-007 §3: Rule 대비 우위 주장은 이 한 쌍(둘 다 타깃 데이터 0, 수동 재보정 없음)으로만 한다.
    claim = {
        "scope": "타깃 도메인 수동 재보정 없이 투입되는 조건 (act_dr_pretrain_only vs rule_ik)",
        "act_dr_pretrain_only": s("act_dr_pretrain_only"),
        "act_dr_pretrain_only_ci95": summary["act_dr_pretrain_only"]["unstructured_ci95"],
        "rule_ik": s("rule_ik"), "rule_ik_ci95": summary["rule_ik"]["unstructured_ci95"],
        "paired": paired_comparison(unstructured_rows("rule_ik"), unstructured_rows("act_dr_pretrain_only")),
        "not_claimed": "재보정 Rule(rule_ik_target_recalibrated) 대비 우위",
        "rule_ik_target_recalibrated": s("rule_ik_target_recalibrated"),
        "rule_ik_target_recalibrated_ci95": summary["rule_ik_target_recalibrated"]["unstructured_ci95"],
        "final_act_vs_recalibrated_rule": paired_comparison(unstructured_rows("rule_ik_target_recalibrated"),
                                                           unstructured_rows(FINAL_POLICY)),
    }
    pooled = latency["pooled_reference_only"]["tcp_round_trip_ms"]
    return {
        "schema_version": "2.0",
        "generated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "git_commit": git_commit(),
        "spec": "PLAN v2.4 §6.3 / ADR-007 (P1-4, P1-5, P2-3)",
        "domain": "degraded_real_sim", "eval_seed_base": base, "trials_per_bucket": trials,
        "bucket_definitions": bucket_definitions(), "bucket_observed": observed,
        "unstructured_definition": "B_3cm_10deg + C_4cm_15deg 합산 (10.0 mm < r_xy <= 40.0 mm)",
        "main_policies": list(MAIN_POLICIES), "extra_policies": list(EXTRA_POLICIES),
        "unstructured_act_success_rate": s(FINAL_POLICY),
        "unstructured_rule_success_rate": s("rule_ik"),
        "rule_recalibrated_success_rate": s("rule_ik_target_recalibrated"),
        "zero_shot_success_rate": s("act_zero_shot"),
        "dr_zero_shot_success_rate": s("act_dr_pretrain_only"),
        "low_data_demos": STANDARD_LOW_DEMOS,
        "scratch_low_success_rate": s("act_scratch_low"),
        "dr_finetune_low_success_rate": s("act_dr_finetune_low"),
        "scratch_success_rate": s("act_scratch"),
        "dr_finetune_success_rate": s("act_dr_finetune"),
        "dr_finetune_dagger_success_rate": s(FINAL_POLICY),
        # 지연 대표값: 평균은 전 런 참고값, p95/p99 는 가장 나쁜 런의 값(합산 백분위수가 아니다).
        "mean_infer_latency_ms": pooled["mean"],
        "p95_infer_latency_ms": latency["worst_run_p95_ms"],
        "p99_infer_latency_ms": latency["worst_run_p99_ms"],
        "latency_all_runs_within_budget": latency["all_runs_within_budget"],
        "safety_violations": sum(v["safety_violations"] for v in summary.values()),
        "acceptance": acceptance, "superiority_claim": claim, "low_data_comparison": low_data,
        "dagger_collection": {
            "half_width_m": DAGGER_PERTURBATION[0], "yaw_deg": DAGGER_PERTURBATION[1],
            "distribution": (f"[-{DAGGER_PERTURBATION[0] * 1000:.0f}, +{DAGGER_PERTURBATION[0] * 1000:.0f}]^2 mm 균등"
                             f"(링 아님) × U(-{DAGGER_PERTURBATION[1]:.0f}°, +{DAGGER_PERTURBATION[1]:.0f}°)"),
            "attempts": datasets.get("dagger", {}).get("attempts"),
            "kept_episodes": datasets.get("dagger", {}).get("promoted"),
            "hil_frames": checkpoints[FINAL_POLICY].get("hil_frames"),
            "intervention_rule": "스크립트 판정: 파지 순간 XY 오차 > 6mm 또는 48틱까지 들지 못함 → 전문가 개입",
        },
        "buckets": buckets, "summary": summary, "latency": latency, "spike_protection": spikes,
        "rule_sensitivity": sensitivity,
        "checkpoints": checkpoints, "datasets": datasets, "degraded_domain_params": domain,
        "fk_max_error_m": fk_error,
        "environment": {**hardware(), "mujoco": mujoco.__version__},
        "trials_detail": {name: results[name] for name in results},
    }


def _pct(value: float) -> str:
    return f"{value * 100:.1f}%"


def _p(value: float) -> str:
    return "< 0.0001" if value < 1e-4 else f"{value:.2g}"


def _ci(ci: list[float]) -> str:
    return f"[{ci[0] * 100:.1f}, {ci[1] * 100:.1f}]"


def write_markdown(report: dict) -> None:
    keys = list(BUCKET_KEYS.values())
    n = report["trials_per_bucket"]
    summary, buckets, latency = report["summary"], report["buckets"], report["latency"]
    acceptance, claim = report["acceptance"], report["superiority_claim"]
    verdict = lambda ok: "PASS" if ok else "**FAIL**"
    lines = [
        "# PRJ-ROS2 3단계 KPI 실측 로그",
        "",
        "> `ai_pipeline/eval_kpi_benchmark.py` 가 생성한다(직접 고치지 않는다). 수치는 MuJoCo 시뮬레이션(가상 실기"
        " `degraded_real_sim`) 측정값이며 **실제 하드웨어 측정이 아니다**. 규격: `PLAN.md` v2.4 §6.3 / `ADR-007`.",
        "",
        f"- 생성: {report['generated_at']} · 기준 커밋 `{report['git_commit']}` (작업 트리에 미커밋 변경 포함)"
        f" · 원자료 `ai_pipeline/kpi_benchmark_report.json`",
        f"- 환경: {report['environment']['gpu']} · torch {report['environment']['torch']} · MuJoCo "
        f"{report['environment']['mujoco']} · Python {report['environment']['python']}",
        f"- 시행: 버킷당 N={n}, 평가 시드 {report['eval_seed_base']}~ (학습·DAgger 시드와 분리). 전 정책이 같은 시드·"
        "같은 초기 외란을 받는다(리포트 생성 시 시행별로 대조).",
        f"- 기구학 정합: 해석 FK 대비 MuJoCo TCP 최대 오차 {report['fk_max_error_m']:.2e} m",
        "",
        "## 0. 오차 버킷 정의 (`P2-3` 비중첩 3구간 사각 링)",
        "",
        "척도: `tray_center_frame` 공칭 중심 대비 `r_xy = max(|Δx|, |Δy|) [mm]`, 회전 `|Δψ| [deg]`.",
        "",
        "| 버킷 ID | 리포트 키 | `r_xy` 경계 | `\\|Δψ\\|` 경계 | 샘플링 | 비정형 집계 | 실제 표본 `r_xy` 범위 / 최대 `\\|Δψ\\|` |",
        "|---|---|---|---|---|---|---|",
    ]
    for bucket, d in report["bucket_definitions"].items():
        o = report["bucket_observed"][bucket]
        low = (f"{d['r_xy_min_mm']:.1f} mm <= r_xy" if d["r_xy_min_inclusive"] else f"{d['r_xy_min_mm']:.1f} mm < r_xy")
        lines.append(
            f"| `{bucket}` | `{d['report_key']}` | `{low} <= {d['r_xy_max_mm']:.1f} mm` | "
            f"`0.0° <= \\|Δψ\\| <= {d['yaw_abs_max_deg']:.1f}°` | {d['sampling'].replace('|', chr(92) + '|')} | "
            f"{'포함 (B+C)' if d['unstructured'] else '제외 (정형 대조군)'} | "
            f"{o['r_xy_min_mm']:.2f}~{o['r_xy_max_mm']:.2f} mm / {o['yaw_abs_max_deg']:.2f}° (N={o['trials']}) |")
    lines += [
        "",
        "## 1. 파지-적재 성공률 — 9종 공식 비교군 (`P1-5`)",
        "",
        f"성공률과 Wilson 95% 신뢰구간 `[lo, hi]` (%). 버킷당 N={n}, 비정형 `B+C` 는 N={2 * n}. 두 Rule 베이스라인은 같은"
        " 지위의 공식 기준선이다.",
        "",
        "| # | 비교군 ID | 공식 표기명 | 타깃 데이터·보정 | A `±1cm` | B `±3cm` | C `±4cm_15deg` | 비정형 `B+C` |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for index, name in enumerate(MAIN_POLICIES, start=1):
        cells = " | ".join(f"{_pct(buckets[k][name])} {_ci(buckets[k]['ci95'][name])}" for k in keys)
        s = summary[name]
        lines.append(f"| {index} | `{name}` | {LABELS[name]} | {TARGET_DATA[name]} | {cells} | "
                     f"**{_pct(s['unstructured_success_rate'])}** {_ci(s['unstructured_ci95'])} |")
    lines += [
        "",
        "성공 = 양 손가락 접촉으로 z > 0.26m 까지 든 뒤 컨베이어 투입 존에 놓고 손가락이 떨어진 상태 4틱 유지.",
        "",
        "### 1.1 최종 ACT 합격 판정 (각 `>= 85.0%`)",
        "",
        "| 구간 | 최종 ACT (`act_dr_finetune_dagger`) | 합격선 | 판정 |",
        "|---|---|---|---|",
    ]
    for label, key in (("B `±3cm`", UNSTRUCTURED[0]), ("C `±4cm_15deg`", UNSTRUCTURED[1])):
        value = buckets[key][FINAL_POLICY]
        lines.append(f"| {label} | {_pct(value)} {_ci(buckets[key]['ci95'][FINAL_POLICY])} | 85.0% | "
                     f"{verdict(value >= SUCCESS_TARGET)} |")
    final = summary[FINAL_POLICY]
    lines.append(f"| 비정형 `B+C` | {_pct(final['unstructured_success_rate'])} {_ci(final['unstructured_ci95'])} | "
                 f"85.0% | {verdict(final['unstructured_success_rate'] >= SUCCESS_TARGET)} |")
    pair = claim["paired"]
    versus = claim["final_act_vs_recalibrated_rule"]
    lines += [
        "",
        "### 1.2 미보정 Rule 대비 우위 주장의 범위 (타깃 재보정 없는 조건 한정)",
        "",
        "ACT 의 Rule 대비 우위는 **타깃 도메인 수동 재보정 없이 투입되는 조건**, 곧 `act_dr_pretrain_only`(타깃 데이터 0)"
        " 대 `rule_ik`(미보정 Rule) 비교로만 주장한다.",
        "",
        f"- `act_dr_pretrain_only` {_pct(claim['act_dr_pretrain_only'])} {_ci(claim['act_dr_pretrain_only_ci95'])} 대 "
        f"`rule_ik` {_pct(claim['rule_ik'])} {_ci(claim['rule_ik_ci95'])} (비정형 `B+C`, 같은 시드 N={pair['trials']}): "
        f"차이 {pair['gain_pp']:+.1f}%p, ACT 만 성공 {pair['b_only_success']}회 / Rule 만 성공 {pair['a_only_success']}회, "
        f"정확 McNemar p {_p(pair['mcnemar_exact_p'])}.",
        f"- `rule_ik_target_recalibrated`(재보정 Rule) 은 {_pct(claim['rule_ik_target_recalibrated'])} "
        f"{_ci(claim['rule_ik_target_recalibrated_ci95'])} 이다. 최종 ACT 와의 차이는 {versus['gain_pp']:+.1f}%p"
        f"(ACT 만 성공 {versus['b_only_success']}회 / Rule 만 성공 {versus['a_only_success']}회, p {_p(versus['mcnemar_exact_p'])})"
        " 이고, **재보정 Rule 대비 ACT 우위는 주장하지 않는다.**",
        "",
        "### 1.3 타깃 저데이터 적응 비교 (`act_scratch_low` vs `act_dr_finetune_low`)",
        "",
        "두 정책은 타깃 데이터셋의 **같은 앞쪽 N 개 데모**를 쓰고 데모 수 외 하이퍼파라미터는 40 데모 단계와 같다."
        f" 표준 `N_low = {report['low_data_demos']}`, 나머지는 보조 스윕. 비정형 `B+C` (N={2 * n}).",
        "",
        "| 타깃 데모 수 | Target Scratch | DR + Target Fine-tune | 차이 | Fine-tune 만 성공 / Scratch 만 성공 | 정확 McNemar p |",
        "|---|---|---|---|---|---|",
    ]
    for key, row in report["low_data_comparison"].items():
        mark = " (표준)" if row["demos"] == report["low_data_demos"] else ""
        p = row["paired"]
        lines.append(f"| {key}{mark} | {_pct(row['scratch_unstructured'])} {_ci(row['scratch_ci95'])} | "
                     f"{_pct(row['finetune_unstructured'])} {_ci(row['finetune_ci95'])} | {p['gain_pp']:+.1f}%p | "
                     f"{p['b_only_success']} / {p['a_only_success']} | {_p(p['mcnemar_exact_p'])} |")
    full = paired_comparison(
        [r for b in UNSTRUCTURED_BUCKETS for r in report["trials_detail"]["act_scratch"][b]],
        [r for b in UNSTRUCTURED_BUCKETS for r in report["trials_detail"]["act_dr_finetune"][b]])
    lines.append(f"| 40 | {_pct(summary['act_scratch']['unstructured_success_rate'])} "
                 f"{_ci(summary['act_scratch']['unstructured_ci95'])} | "
                 f"{_pct(summary['act_dr_finetune']['unstructured_success_rate'])} "
                 f"{_ci(summary['act_dr_finetune']['unstructured_ci95'])} | {full['gain_pp']:+.1f}%p | "
                 f"{full['b_only_success']} / {full['a_only_success']} | {_p(full['mcnemar_exact_p'])} |")
    dagger = report["dagger_collection"]
    lines += [
        "",
        "### 1.4 DAgger-lite HIL 개입 수집 분포 (`act_dr_finetune_dagger`)",
        "",
        f"- 초기 외란: {dagger['distribution']}. 평가 버킷(최대 40mm / 15°)보다 넓은 범위다.",
        f"- {dagger['attempts']}회 시도 중 개입 후 성공한 {dagger['kept_episodes']} 에피소드 채택, 개입 프레임 "
        f"{dagger['hil_frames']}개. {dagger['intervention_rule']}.",
        "",
        "## 2. 20Hz 추론 지연 (`P1-4`, 루프백 TCP 왕복, 장면 렌더 포함)",
        "",
        f"판정은 **런마다 따로** 한다(각 런 단독 `p99 <= {latency['budget_ms']} ms`). 런 사이 표본 합산으로 판정하지 않는다."
        f" 런당 {latency['samples_per_run']} 표본 @ {latency['rate_hz']:.0f}Hz, 각 런 앞 {latency['warmup_requests_per_run']}회"
        " 워밍업 요청은 표본에서 뺐다. 서버는 별도 프로세스·임시 포트.",
        "",
        "| 런 | p50 | p95 | p99 | max | mean | 35ms 초과 | 100ms 초과 | 표본 | 판정 (`p99 <= 35.0`) |",
        "|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in latency["runs"]:
        lines.append(f"| {r['run']} | {r['p50']} | {r['p95']} | {r['p99']} | {r['max']} | {r['mean']} | "
                     f"{r['over_budget_samples']} | {r['over_100ms_samples']} | {r['samples']} | {verdict(r['pass'])} |")
    pooled = latency["pooled_reference_only"]
    lines += [
        "",
        f"- 결과: {latency['runs_passed']} / {latency['runs_total']} 런 통과 → {verdict(latency['all_runs_within_budget'])}."
        f" 가장 나쁜 런은 런 {latency['worst_run']} (p99 {latency['worst_run_p99_ms']} ms), 전 런 최대 {latency['max_ms']} ms.",
        f"- 단발 스파이크: 35ms 초과 {latency['over_budget_samples']}회, 100ms 초과 {latency['over_100ms_samples']}회"
        f" (전체 {pooled['tcp_round_trip_ms']['samples']} 표본). 스파이크가 있어도 안전 평면이 보호되는지는 §2.1.",
        f"- 서버: `{latency['server_banner']}` · 측정 {latency['measured_at']}",
        f"- 참고(판정에 쓰지 않음, 전 런 합산): TCP 왕복 mean {pooled['tcp_round_trip_ms']['mean']} · p50 "
        f"{pooled['tcp_round_trip_ms']['p50']} ms, 서버 처리 mean {pooled['server_processing_ms']['mean']} ms.",
        *([f"- 참고(GPU 추론 1런): p50 {g['p50']} · p95 {g['p95']} · p99 {g['p99']} · max {g['max']} ms. "
           "기본 장치는 CPU 다."]
          if (g := ((latency.get("gpu_comparison") or {}).get("runs") or [None])[0]) else []),
        "",
        "### 2.1 지연 스파이크·타임아웃 주입 시 안전 평면 보호",
        "",
        "`fms_bridge/act_spike_harness.py` 가 실제 `AsyncACTPolicyClient`(strict) + `SafetyInterpolator100Hz` 를 벽시계"
        " 20Hz 로 돌리며 모의 서버 지연을 주입한 결과다(자동화 테스트 `tests/test_stage3_latency_failsafe.py` 가 같은"
        " 하네스로 매번 검증).",
        "",
        "| 시나리오 | 주입 | ① 제어 루프 블로킹 / 하트비트 블로킹 | `step_20hz` 최대 [ms] | 하트비트 최대 간격 [ms] | "
        "② fail-safe 틱 (첫 발동 step) | fallback 인데 fail-safe 아님 | ③ 최대 속도 [rad/s] | 최대 가속 [rad/s²] | "
        "최소 z_tcp [m] | safety_violations | 판정 |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for name, sc in report["spike_protection"]["scenarios"].items():
        injected = ", ".join(f"step {i['step_idx']}: " + (f"{i['delay_ms']:.0f}ms" if i["kind"] == "delay" else "단절")
                             for i in sc["injected"])
        lines.append(
            f"| `{name}` | {injected} | {sc['control_loop_blocking_events']} / {sc['heartbeat_blocking_events']} | "
            f"{sc['step_call_max_ms']} | {sc['heartbeat_max_gap_ms']} | {sc['failsafe_ticks']} "
            f"({sc['first_failsafe_step']}) | {sc['fallback_ticks_without_failsafe']} | {sc['max_joint_vel_rad_s']} | "
            f"{sc['max_joint_acc_rad_s2']} | {sc['min_z_tcp_m']} | {sc['safety_violations']} | {verdict(sc['pass'])} |")
    limits = next(iter(report["spike_protection"]["scenarios"].values()))["limits"]
    final, plain = summary[FINAL_POLICY], summary["act_final_no_ensemble"]
    lines += [
        "",
        f"- 블로킹 기준: `step_20hz()` 호출 또는 틱당 처리 시간 `>= {limits['blocking_threshold_ms']} ms`, 하트비트(20Hz"
        f" 발행) 간격 `> {limits['heartbeat_max_gap_ms']} ms`. 한계: `<= {limits['max_joint_vel_rad_s']} rad/s`, "
        f"`<= {limits['max_joint_acc_rad_s2']} rad/s²`, `z_tcp >= {limits['min_z_tcp_m']} m`. 속도·가속은 10ms 서브스텝 전수.",
        "- 35~80ms 스파이크에서는 남은 청크 스텝으로 앙상블을 이어 가 fail-safe 가 발동하지 않는다. 100ms 타임아웃·단절"
        " 뒤에는 유효 청크가 소진된 첫 틱에 `failsafe_triggered=True`, `policy_version=\"fallback\"`, `SAFE_POSE` 목표가"
        " 나가고 100Hz 보간기가 감속 복귀시킨다.",
        "",
        "## 3. Temporal Ensembling 유무 (Final ACT)",
        "",
        "| 실행 방식 | 비정형 성공률 | 평균 명령 2차 차분 [rad] |",
        "|---|---|---|",
        f"| 매 틱 추론 + w=exp(-0.01·i) 앙상블 | {_pct(final['unstructured_success_rate'])} | "
        f"{final['mean_action_jerk_rad']} |",
        f"| 10스텝 청크 open-loop | {_pct(plain['unstructured_success_rate'])} | {plain['mean_action_jerk_rad']} |",
        "",
        "## 4. 100Hz 안전 래퍼 (`fms_bridge/safety_interpolator_100hz.py`)",
        "",
        f"- 전체 평가 시행의 safety_violations 합계: **{report['safety_violations']}**",
        f"- Final ACT 클램프 개입 틱 합계: {final['safety_clamps']}",
        "",
        "## 5. 실패 모드 (전 버킷)",
        "",
        "| 정책 | 실패 유형별 건수 | 파지 시 XY 오차 중앙값 성공/실패 [mm] |",
        "|---|---|---|",
    ]
    for name in MAIN_POLICIES:
        s = summary[name]
        modes = ", ".join(f"{k} {v}" for k, v in sorted(s["failure_modes"].items())) or "없음"
        lines.append(f"| {LABELS[name]} | {modes} | {s['grasp_xy_error_mm_success']} / "
                     f"{s['grasp_xy_error_mm_failure']} |")
    lines += [
        "",
        "## 6. 미보정 Rule 민감도 (비정형 구간, 조합당 N=30)",
        "",
        "| 카메라 편향 크기 [cm] | 횡방향 성분 [cm] | joint1 영점 편향 [rad] | 미보정 Rule 성공률 |",
        "|---|---|---|---|",
    ]
    for row in report["rule_sensitivity"]:
        lines.append(f"| {row['cam_offset_norm_cm']} | {row['cam_lateral_cm']} | {row['joint1_bias_rad']:+.3f} | "
                     f"{_pct(row['success_rate'])} |")
    p = report["degraded_domain_params"]
    lines += [
        "",
        "## 7. 가상 실기 도메인 파라미터",
        "",
        f"- 오버헤드 카메라 외부편향 {tuple(p['cam_offset'])} m, 색 이득 {tuple(p['color_gain'])}, 픽셀 노이즈 σ={p['pixel_noise']}",
        f"- 관절 편향(q1~q4) {tuple(p['joint_bias'])} rad, 제어 지연 {p['action_delay_ticks']} 틱, 서보 게인 ×{p['gain_scale']}",
        f"- 접촉 마찰 {p['friction']} (공칭 1.2), 에피소드별 도킹 잔류 오차 ±7mm, 큐브 37~39mm / 52~62g",
        "",
        "## 8. 데이터셋과 체크포인트",
        "",
        "| 데이터셋 | 도메인 | 승격 | 반려 | 프레임 |",
        "|---|---|---|---|---|",
    ]
    for name, d in report["datasets"].items():
        lines.append(f"| {name} | {d['domain']} | {d['promoted']} | {d['rejected']} | {d['total_frames']} |")
    lines += ["", "| 체크포인트 | 학습 에피소드 | HIL 프레임 | iters | 최종 L1(정규화) | 학습 시간 [s] |",
              "|---|---|---|---|---|---|"]
    for name, meta in report["checkpoints"].items():
        lines.append(f"| {name} | {meta['episodes']} | {meta['hil_frames']} | {meta['iters']} | "
                     f"{meta['final_l1']} | {meta['train_sec']} |")
    if NOTES_PATH.exists():
        lines += ["", NOTES_PATH.read_text(encoding="utf-8").rstrip()]
    stages = " ".join(f"scratch_low{k} finetune_low{k}" for k in LOW_DATA_DEMOS)
    lines += [
        "",
        "## 재현 명령 (저장소 루트, `.venv`)",
        "",
        "```powershell",
        "python -m venv .venv --system-site-packages",
        r".\.venv\Scripts\python.exe -m pip install mujoco pyarrow imageio imageio-ffmpeg",
        r".\.venv\Scripts\python.exe -m ai_pipeline.collect_demos --set clean  --episodes 1600",
        r".\.venv\Scripts\python.exe -m ai_pipeline.collect_demos --set dr     --episodes 1600",
        r".\.venv\Scripts\python.exe -m ai_pipeline.collect_demos --set target --episodes 40 --rejects 4",
        r".\.venv\Scripts\python.exe -m ai_pipeline.train_act clean dr scratch finetune",
        rf".\.venv\Scripts\python.exe -m ai_pipeline.train_act {stages}",
        r".\.venv\Scripts\python.exe -m ai_pipeline.collect_demos --set dagger --episodes 20",
        r".\.venv\Scripts\python.exe -m ai_pipeline.train_act dagger",
        rf".\.venv\Scripts\python.exe -m ai_pipeline.eval_kpi_benchmark --trials {n}",
        "```",
        "",
        "GPU 학습은 비결정적 연산이 있어 재학습 수치는 소폭 달라질 수 있다.",
        "",
    ]
    LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
    LOG_PATH.write_text("\n".join(lines), encoding="utf-8", newline="\n")


def write_dashboard_data(report: dict) -> None:
    keys = ("generated_at", "trials_per_bucket", "unstructured_act_success_rate", "unstructured_rule_success_rate",
            "rule_recalibrated_success_rate", "zero_shot_success_rate", "dr_zero_shot_success_rate", "low_data_demos",
            "scratch_low_success_rate", "dr_finetune_low_success_rate", "scratch_success_rate",
            "dr_finetune_success_rate", "dr_finetune_dagger_success_rate", "mean_infer_latency_ms",
            "p95_infer_latency_ms", "p99_infer_latency_ms", "latency_all_runs_within_budget", "safety_violations")
    data = {k: report[k] for k in keys}
    data["report_source"] = REPORT_PATH.relative_to(ROOT).as_posix()
    data["superiority_claim_scope"] = report["superiority_claim"]["scope"]
    data["unstructured_ci95"] = {name: report["summary"][name]["unstructured_ci95"] for name in MAIN_POLICIES}
    data["latency_runs"] = [{k: r[k] for k in ("run", "p50", "p95", "p99", "max", "pass")}
                            for r in report["latency"]["runs"]]
    data["buckets"] = {k: {n: v[n] for n in ("trials", *MAIN_POLICIES)} for k, v in report["buckets"].items()}
    DASHBOARD_DATA.write_text(
        "/* eval_kpi_benchmark.py 가 생성한 실측값. 직접 수정하지 않는다. */\n"
        "(window.PRJ = window.PRJ || {}).kpiReport = " + json.dumps(data, ensure_ascii=False, indent=2) + ";\n",
        encoding="utf-8", newline="\n")


def write_outputs(report: dict) -> None:
    REPORT_PATH.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8", newline="\n")
    write_markdown(report)
    write_dashboard_data(report)


def refresh_paired(report: dict) -> None:
    """저장된 시행 기록(trials_detail)으로 짝 비교 통계를 다시 계산한다. 성공률·시행 자체는 건드리지 않는다."""
    detail = report["trials_detail"]
    rows = lambda name: [r for bucket in UNSTRUCTURED_BUCKETS for r in detail[name][bucket]]
    for row in report["low_data_comparison"].values():
        row["paired"] = paired_comparison(rows(row["scratch_policy"]), rows(row["finetune_policy"]))
    claim = report["superiority_claim"]
    claim["paired"] = paired_comparison(rows("rule_ik"), rows("act_dr_pretrain_only"))
    claim["final_act_vs_recalibrated_rule"] = paired_comparison(rows("rule_ik_target_recalibrated"), rows(FINAL_POLICY))


def _apply_latency(report: dict, latency: dict) -> None:
    report["latency"] = latency
    report["mean_infer_latency_ms"] = latency["pooled_reference_only"]["tcp_round_trip_ms"]["mean"]
    report["p95_infer_latency_ms"] = latency["worst_run_p95_ms"]
    report["p99_infer_latency_ms"] = latency["worst_run_p99_ms"]
    report["latency_all_runs_within_budget"] = latency["all_runs_within_budget"]
    report["acceptance"]["latency_all_runs_pass"] = bool(latency["all_runs_within_budget"])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--trials", type=int, default=50)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--render-only", action="store_true", help="저장된 JSON 으로 문서만 다시 생성")
    parser.add_argument("--latency-only", action="store_true", help="지연만 다시 재어 저장된 결과에 반영")
    parser.add_argument("--spike-only", action="store_true", help="스파이크 주입 검증만 다시 해 저장된 결과에 반영")
    args = parser.parse_args()
    if args.render_only:
        report = json.loads(REPORT_PATH.read_text(encoding="utf-8"))
        refresh_paired(report)
        write_outputs(report)
        return
    if args.latency_only or args.spike_only:
        report = json.loads(REPORT_PATH.read_text(encoding="utf-8"))
        if args.latency_only:
            _apply_latency(report, benchmark_latency())
        if args.spike_only:
            report["spike_protection"] = spike_protection()
            report["acceptance"]["spike_protection_pass"] = bool(report["spike_protection"]["all_pass"])
        write_outputs(report)
        print(json.dumps(report["acceptance"], indent=2))
        return
    if args.trials < 30:
        parser.error("버킷당 최소 30회")
    missing = sorted({CHECKPOINT_OF[n] for n in ALL_POLICIES if n in CHECKPOINT_OF
                      and not (CHECKPOINTS / CHECKPOINT_OF[n]).exists()})
    if missing:
        parser.error(f"체크포인트 없음: {missing} (train_act 먼저 실행)")
    latency = benchmark_latency()  # 4 워커 평가 부하와 겹치지 않게 먼저 잰다
    spikes = spike_protection()
    calibration = calibrate_pixel_to_metre()
    calibrations = {"rule_ik": calibration, "rule_ik_target_recalibrated": recalibrated_rule_matrix()}
    results = evaluate(ALL_POLICIES, args.trials, args.workers, calibrations=calibrations)
    sensitivity = rule_sensitivity(calibration)
    report = build_report(results, args.trials, latency, spikes, sensitivity, EVAL_SEED_BASE)
    write_outputs(report)
    print(json.dumps({k: v for k, v in report.items()
                      if k.endswith("_success_rate") or k.endswith("_latency_ms") or k in ("acceptance",
                                                                                           "safety_violations")},
                     ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
