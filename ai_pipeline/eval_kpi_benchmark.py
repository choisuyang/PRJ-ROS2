"""정량 KPI 벤치마크: degraded_real_sim 에서 고정 시드로 정책들을 동일 초기 조건 평가.

  python -m ai_pipeline.eval_kpi_benchmark --trials 50

출력: ai_pipeline/kpi_benchmark_report.json, docs/experiments/KPI_LOG.md, dashboard/js/kpi_data.js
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
import time

import numpy as np

from ai_pipeline.collect_demos import CHECKPOINTS, DATA_ROOT, git_commit
from ai_pipeline.mujoco_omx_pack_env import (
    BUCKETS, OMXPackEnv, kinematic_consistency_error, sample_domain, sample_perturbation,
)
from ai_pipeline.scripted_policies import (
    VisionCompensatedRuleIKPolicy, calibrate_pixel_to_metre, red_centroid,
)

ROOT = Path(__file__).resolve().parents[1]
REPORT_PATH = ROOT / "ai_pipeline" / "kpi_benchmark_report.json"
LOG_PATH = ROOT / "docs" / "experiments" / "KPI_LOG.md"
NOTES_PATH = ROOT / "ai_pipeline" / "kpi_analysis_notes.md"
DASHBOARD_DATA = ROOT / "dashboard" / "js" / "kpi_data.js"
EVAL_SEED_BASE = 900_000
BUCKET_KEYS = {"A_1cm_5deg": "±1cm", "B_3cm_10deg": "±3cm", "C_4cm_15deg": "±4cm_15deg"}
UNSTRUCTURED = ("±3cm", "±4cm_15deg")
CHECKPOINT_OF = {
    "act_scratch": "act_target_scratch.pt",
    "act_zero_shot": "act_clean_zeroshot.pt",
    "act_dr_finetune": "act_dr_finetune.pt",
    "act_dr_finetune_dagger": "act_dr_finetune_dagger.pt",
    "act_dr_pretrain_only": "act_dr_pretrain.pt",
    "act_final_no_ensemble": "act_dr_finetune_dagger.pt",
}
MAIN_POLICIES = ("rule_ik", "act_scratch", "act_zero_shot", "act_dr_finetune", "act_dr_finetune_dagger")
EXTRA_POLICIES = ("rule_ik_target_recalibrated", "act_dr_pretrain_only", "act_final_no_ensemble")
LABELS = {
    "rule_ik": "Vision-Compensated Rule (IK)",
    "act_scratch": "ACT Target Scratch (40 demos)",
    "act_zero_shot": "ACT MuJoCo Clean Zero-shot",
    "act_dr_finetune": "ACT DR Pretrain + Target Fine-tune (40)",
    "act_dr_finetune_dagger": "ACT DR + Fine-tune + DAgger-lite HIL (Final)",
    "rule_ik_target_recalibrated": "(보조) Rule (IK) + 타깃 40데모 재보정",
    "act_dr_pretrain_only": "(보조) ACT DR Pretrain only (타깃 데이터 0)",
    "act_final_no_ensemble": "(보조) Final ACT, Temporal Ensembling 끔",
}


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


def _evaluate_job(job: tuple) -> tuple:
    name, bucket, bucket_index, trials, base, calibrations = job
    if "env" not in _WORKER:
        _WORKER["env"] = OMXPackEnv("degraded_real_sim")
    env = _WORKER["env"]
    policy = _policy(name, calibrations)
    half, yaw = BUCKETS[bucket]
    rows = []
    for trial in range(trials):
        seed = eval_seed(bucket_index, trial, base)
        perturbation = sample_perturbation(np.random.default_rng(seed), half, yaw)
        rows.append({"seed": seed, "perturbation": perturbation, **run_trial(env, policy, seed, perturbation)})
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
                half, yaw = BUCKETS["B_3cm_10deg" if trial % 2 else "C_4cm_15deg"]
                dp = sample_domain("degraded_real_sim", np.random.default_rng(seed))
                dp = dataclasses.replace(dp, cam_offset=(-cam_x, 0.005, 0.0), joint_bias=(q1, *dp.joint_bias[1:]))
                perturbation = sample_perturbation(np.random.default_rng(seed), half, yaw)
                successes += run_trial(env, policy, seed, perturbation, dp)["success"]
            rows.append({"cam_offset_norm_cm": round(math.hypot(0.005, cam_x) * 100, 2),
                         "cam_lateral_cm": round(cam_x * 100, 2), "joint1_bias_rad": q1,
                         "success_rate": round(successes / trials, 4), "trials": trials})
    env.close()
    return rows


def _percentiles(values: list[float]) -> dict:
    a = np.asarray(values)
    return {"mean": round(float(a.mean()), 3), "p50": round(float(np.percentile(a, 50)), 3),
            "p95": round(float(np.percentile(a, 95)), 3), "p99": round(float(np.percentile(a, 99)), 3),
            "max": round(float(a.max()), 3), "samples": len(values)}


def measure_latency(samples: int = 600, rate_hz: float = 20.0) -> dict:
    """20Hz 간격으로 TCP 요청을 보내 왕복 지연(렌더 포함)과 서버 처리 시간을 잰다."""
    from ai_pipeline.act_inference_server import ACTInferenceServer, recv_message, send_message

    server = ACTInferenceServer(port=0)
    port = server.start()
    round_trip, server_side = [], []
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=5) as sock:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            rng = np.random.default_rng(0)
            next_tick = time.perf_counter()
            for i in range(samples):
                request = {
                    "schema_version": "1.2", "type": "act_infer_request", "request_id": f"lat-{i}",
                    "episode_id": f"EP-LAT-{i // 85}", "step_idx": i % 85, "domain": "degraded_real_sim",
                    "q_rad": [1.57, -0.4, 0.3, 0.6], "q_vel_rad_s": [0.0] * 4, "gripper_m": 0.056,
                    "obs_vector": [float(rng.uniform(-0.04, 0.04)), 0.25 + float(rng.uniform(-0.04, 0.04)), 0.235, 0.0],
                    "chunk_size": 10,
                }
                start = time.perf_counter()
                send_message(sock, request)
                response = recv_message(sock)
                round_trip.append((time.perf_counter() - start) * 1000.0)
                if not response.get("ok"):
                    raise RuntimeError(f"추론 실패: {response}")
                server_side.append(response["infer_latency_ms"])
                next_tick += 1.0 / rate_hz
                time.sleep(max(0.0, next_tick - time.perf_counter()))
    finally:
        server.stop()
    return {"tcp_round_trip_ms": _percentiles(round_trip), "server_processing_ms": _percentiles(server_side),
            "rate_hz": rate_hz, "budget_ms": 35.0}


def hardware() -> dict:
    import torch
    return {"platform": platform.platform(), "python": platform.python_version(), "torch": torch.__version__,
            "gpu": torch.cuda.get_device_name(0) if torch.cuda.is_available() else "cpu"}


def build_report(results: dict, trials: int, latency: dict, sensitivity: list, base: int) -> dict:
    import mujoco
    from ai_pipeline.act_model import load_checkpoint

    rate = lambda rows: sum(r["success"] for r in rows) / len(rows)
    buckets: dict = {}
    for bucket, key in BUCKET_KEYS.items():
        entry = {"trials": trials}
        for name in (*MAIN_POLICIES, *EXTRA_POLICIES):
            entry[name] = round(rate(results[name][bucket]), 4)
        entry["ci95"] = {name: wilson(sum(r["success"] for r in results[name][bucket]), trials)
                         for name in (*MAIN_POLICIES, *EXTRA_POLICIES)}
        buckets[key] = entry
    summary: dict = {}
    for name in (*MAIN_POLICIES, *EXTRA_POLICIES):
        rows = [r for bucket, key in BUCKET_KEYS.items() if key in UNSTRUCTURED for r in results[name][bucket]]
        every = [r for bucket in BUCKET_KEYS for r in results[name][bucket]]
        failures: dict = {}
        for r in every:
            if not r["success"]:
                failures[r["failure"]] = failures.get(r["failure"], 0) + 1
        errors = lambda ok: [r["grasp_xy_error_mm"] for r in every
                             if r["success"] is ok and r["grasp_xy_error_mm"] is not None]
        summary[name] = {
            "unstructured_success_rate": round(rate(rows), 4),
            "unstructured_ci95": wilson(sum(r["success"] for r in rows), len(rows)),
            "unstructured_trials": len(rows), "failure_modes": failures,
            "grasp_xy_error_mm_success": round(float(np.median(errors(True))), 2) if errors(True) else None,
            "grasp_xy_error_mm_failure": round(float(np.median(errors(False))), 2) if errors(False) else None,
            "mean_action_jerk_rad": round(float(np.mean([r["action_jerk_rad"] for r in every])), 5),
            "safety_violations": sum(r["safety_violations"] for r in every),
            "safety_clamps": sum(r["safety_clamps"] for r in every),
        }
    checkpoints = {}
    for name in MAIN_POLICIES[1:] + ("act_dr_pretrain_only",):
        checkpoints[name] = load_checkpoint(CHECKPOINTS / CHECKPOINT_OF[name], "cpu")[2]
    datasets = {p.parent.name: json.loads(p.read_text(encoding="utf-8"))
                for p in sorted(DATA_ROOT.glob("*/collection.json"))}
    env = OMXPackEnv("degraded_real_sim", render=False)
    fk_error = kinematic_consistency_error(env)
    domain = sample_domain("degraded_real_sim", np.random.default_rng(0)).as_dict()
    s = lambda name: summary[name]["unstructured_success_rate"]
    return {
        "schema_version": "1.0",
        "generated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "git_commit": git_commit(),
        "domain": "degraded_real_sim", "eval_seed_base": base, "trials_per_bucket": trials,
        "unstructured_definition": "±3cm 와 ±4cm_15deg 구간 합산",
        "unstructured_act_success_rate": s("act_dr_finetune_dagger"),
        "unstructured_rule_success_rate": s("rule_ik"),
        "zero_shot_success_rate": s("act_zero_shot"),
        "scratch_success_rate": s("act_scratch"),
        "dr_finetune_success_rate": s("act_dr_finetune"),
        "dr_finetune_dagger_success_rate": s("act_dr_finetune_dagger"),
        "rule_recalibrated_success_rate": s("rule_ik_target_recalibrated"),
        "mean_infer_latency_ms": latency["tcp_round_trip_ms"]["mean"],
        "p95_infer_latency_ms": latency["tcp_round_trip_ms"]["p95"],
        "p99_infer_latency_ms": latency["tcp_round_trip_ms"]["p99"],
        "safety_violations": sum(v["safety_violations"] for v in summary.values()),
        "buckets": buckets, "summary": summary, "latency": latency, "rule_sensitivity": sensitivity,
        "checkpoints": checkpoints, "datasets": datasets, "degraded_domain_params": domain,
        "fk_max_error_m": fk_error,
        "environment": {**hardware(), "mujoco": mujoco.__version__},
        "trials_detail": {name: results[name] for name in results},
    }


def _pct(value: float) -> str:
    return f"{value * 100:.1f}%"


def write_markdown(report: dict) -> None:
    keys = list(BUCKET_KEYS.values())
    n = report["trials_per_bucket"]
    lines = [
        "# PRJ-ROS2 3단계 KPI 실측 로그",
        "",
        "> `ai_pipeline/eval_kpi_benchmark.py` 가 생성한다. 수치는 MuJoCo 시뮬레이션(가상 실기 `degraded_real_sim`)"
        " 측정값이며 **실제 하드웨어 측정이 아니다**.",
        "",
        f"- 생성: {report['generated_at']} · 기준 커밋 `{report['git_commit']}` (작업 트리 미커밋 상태)",
        f"- 환경: {report['environment']['gpu']} · torch {report['environment']['torch']} · MuJoCo "
        f"{report['environment']['mujoco']} · Python {report['environment']['python']}",
        f"- 시행: 버킷당 N={n}, 평가 시드 {report['eval_seed_base']}~ (학습·DAgger 시드와 분리), 정책 간 동일 초기 조건",
        f"- 기구학 정합: 해석 FK 대비 MuJoCo TCP 최대 오차 {report['fk_max_error_m']:.2e} m",
        "",
        "## 1. 파지-적재 성공률 (`degraded_real_sim`)",
        "",
        "| 정책 | " + " | ".join(keys) + " | 비정형(±3cm+±4cm) [95% CI] |",
        "|---|" + "---|" * (len(keys) + 1),
    ]
    for name in (*MAIN_POLICIES, *EXTRA_POLICIES):
        s = report["summary"][name]
        lo, hi = s["unstructured_ci95"]
        cells = " | ".join(_pct(report["buckets"][k][name]) for k in keys)
        lines.append(f"| {LABELS[name]} | {cells} | **{_pct(s['unstructured_success_rate'])}** "
                     f"[{_pct(lo)}, {_pct(hi)}] |")
    latency = report["latency"]
    lines += [
        "",
        "버킷: ±1cm(yaw ±5°) · ±3cm(±10°) · ±4cm(±15°). 성공 = 양 손가락 접촉으로 z > 0.26m 까지 든 뒤 컨베이어"
        " 투입 존에 놓고 손가락이 떨어진 상태 4틱 유지.",
        "",
        "## 2. 20Hz 추론 지연 (루프백 TCP, 장면 렌더 포함)",
        "",
        "| 구간 | mean | p50 | p95 | p99 | max | 표본 |",
        "|---|---|---|---|---|---|---|",
    ]
    for key, label in (("tcp_round_trip_ms", "TCP 왕복"), ("server_processing_ms", "서버 처리")):
        p = latency[key]
        lines.append(f"| {label} [ms] | {p['mean']} | {p['p50']} | {p['p95']} | {p['p99']} | {p['max']} "
                     f"| {p['samples']} |")
    final, plain = report["summary"]["act_dr_finetune_dagger"], report["summary"]["act_final_no_ensemble"]
    lines += [
        "",
        f"예산 35.0 ms 대비 최대 {latency['tcp_round_trip_ms']['max']} ms.",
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
    for name in (*MAIN_POLICIES, "rule_ik_target_recalibrated"):
        s = report["summary"][name]
        modes = ", ".join(f"{k} {v}" for k, v in sorted(s["failure_modes"].items())) or "없음"
        lines.append(f"| {LABELS[name]} | {modes} | {s['grasp_xy_error_mm_success']} / "
                     f"{s['grasp_xy_error_mm_failure']} |")
    lines += [
        "",
        "## 6. Rule 베이스라인 민감도 (비정형 구간, 조합당 N=30)",
        "",
        "| 카메라 편향 크기 [cm] | 횡방향 성분 [cm] | joint1 영점 편향 [rad] | Rule 성공률 |",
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
            "zero_shot_success_rate", "scratch_success_rate", "dr_finetune_success_rate",
            "dr_finetune_dagger_success_rate", "rule_recalibrated_success_rate", "mean_infer_latency_ms",
            "p95_infer_latency_ms", "p99_infer_latency_ms", "safety_violations")
    data = {k: report[k] for k in keys}
    data["buckets"] = {k: {n: v[n] for n in ("trials", *MAIN_POLICIES)} for k, v in report["buckets"].items()}
    DASHBOARD_DATA.write_text(
        "/* eval_kpi_benchmark.py 가 생성한 실측값. 직접 수정하지 않는다. */\n"
        "(window.PRJ = window.PRJ || {}).kpiReport = " + json.dumps(data, ensure_ascii=False, indent=2) + ";\n",
        encoding="utf-8", newline="\n")


def write_outputs(report: dict) -> None:
    REPORT_PATH.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8", newline="\n")
    write_markdown(report)
    write_dashboard_data(report)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--trials", type=int, default=50)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--render-only", action="store_true", help="저장된 JSON 으로 문서만 다시 생성")
    args = parser.parse_args()
    if args.render_only:
        write_outputs(json.loads(REPORT_PATH.read_text(encoding="utf-8")))
        return
    if args.trials < 30:
        parser.error("버킷당 최소 30회")
    calibration = calibrate_pixel_to_metre()
    calibrations = {"rule_ik": calibration, "rule_ik_target_recalibrated": recalibrated_rule_matrix()}
    results = evaluate((*MAIN_POLICIES, *EXTRA_POLICIES), args.trials, args.workers, calibrations=calibrations)
    latency = measure_latency()
    sensitivity = rule_sensitivity(calibration)
    report = build_report(results, args.trials, latency, sensitivity, EVAL_SEED_BASE)
    write_outputs(report)
    print(json.dumps({k: v for k, v in report.items() if k.startswith(("unstructured", "zero", "scratch", "dr_",
                                                                      "mean_", "p9", "safety", "rule_recal"))},
                     ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
