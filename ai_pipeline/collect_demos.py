"""MuJoCo 데모를 20Hz MCAP 으로 기록하고 tools.mcap_to_lerobot 으로 LeRobot(Parquet+MP4) 데이터셋을 만든다.

  python -m ai_pipeline.collect_demos --set clean  --episodes 1600
  python -m ai_pipeline.collect_demos --set dr     --episodes 1600
  python -m ai_pipeline.collect_demos --set target --episodes 40 --rejects 4
  python -m ai_pipeline.collect_demos --set dagger --episodes 20   (act_dr_finetune.pt 필요)
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import multiprocessing as mp
from pathlib import Path
import shutil
import subprocess

import numpy as np
from PIL import Image

from ai_pipeline.mujoco_omx_pack_env import (
    CONTROL_DT, GRIPPER_HOLD_CMD_M, OMXPackEnv, sample_perturbation,
)
from ai_pipeline.scripted_policies import ExpertPolicy
from tools import mcap_to_lerobot as m2l

ROOT = Path(__file__).resolve().parent
DATA_ROOT = ROOT / "outputs" / "datasets"
CHECKPOINTS = ROOT / "checkpoints"
PERIOD_NS = int(CONTROL_DT * 1e9)
SEED_BASE = {"clean": 100_000, "dr": 200_000, "target": 300_000, "dagger": 400_000}
DOMAIN_OF = {"clean": "clean_sim", "dr": "domain_randomized",
             "target": "degraded_real_sim", "dagger": "degraded_real_sim"}
ACTION_NOISE_RAD = 0.008  # DART: 실행에만 섞고 라벨은 전문가의 깨끗한 목표를 남긴다
# HIL 수집 범위(±m, ±deg). 평가 범위(±4cm/±15°)에서는 finetune 정책에 개입 사유가 생기지 않아 더 넓힌다.
DAGGER_PERTURBATION = (0.065, 25.0)


def git_commit() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, text=True).strip()
    except Exception:
        return "unknown"


def jpeg_b64(image: np.ndarray) -> str:
    buffer = io.BytesIO()
    Image.fromarray(image).save(buffer, format="JPEG", quality=95, subsampling=0)
    return base64.b64encode(buffer.getvalue()).decode("ascii")


class EpisodeRecorder:
    """MCAP 하나에 여러 에피소드를 이어 쓴다."""

    def __init__(self, writer: m2l.McapWriter, commit: str) -> None:
        self.writer = writer
        self.commit = commit
        self.tick = 0

    def record(self, episode_id: str, policy_version: str, frames: list[dict], success: bool,
               success_source: str) -> None:
        meta = {"order_id": episode_id.replace("EP", "ORD"), "episode_id": episode_id, "robot_id": "tb3_1",
                "bay_id": "PACK_A", "attempt": 1, "env": "mujoco", "policy_version": policy_version,
                "git_commit": self.commit, "task_prompt": "pack item from tray to conveyor"}
        w = self.writer
        w.write(m2l.TOPIC_EVENT, self.tick * PERIOD_NS, {**meta, "event_type": "START"})
        previous = frames[0]["state"]
        for frame in frames:
            t = self.tick * PERIOD_NS
            state = frame["state"]
            w.write(m2l.TOPIC_JOINTS, t, {
                "position": [round(float(v), 6) for v in state],
                "velocity": [round(float(v), 6) for v in (state - previous) / CONTROL_DT],
                "effort": [round(float(v), 6) for v in frame["effort"]]}, sequence=self.tick)
            action = [round(float(v), 6) for v in frame["action"]]
            action[4] = min(0.060, max(0.0, action[4]))
            w.write(m2l.TOPIC_ACTION, t, {
                "stamp": t / 1e9, "episode_id": episode_id, "position": action,
                "source": "TELEOP" if frame["hil"] else frame["source"],
                "is_human_intervention": frame["hil"]}, sequence=self.tick)
            for topic, key in ((m2l.TOPIC_CAM_FIXED, "overhead"), (m2l.TOPIC_CAM_WRIST, "wrist")):
                w.write(topic, t, {"format": "jpeg", "data": jpeg_b64(frame[key])}, sequence=self.tick)
            previous = state
            self.tick += 1
        w.write(m2l.TOPIC_EVENT, (self.tick - 1) * PERIOD_NS, {
            **meta, "event_type": "END", "success": bool(success), "success_source": success_source})
        self.tick += 20


def _frame(env: OMXPackEnv, obs: dict, action: np.ndarray, source: str, hil: bool) -> dict:
    return {"overhead": obs["overhead"], "wrist": obs["wrist"], "state": obs["proprio"],
            "effort": env.measured_effort(), "action": action, "source": source, "hil": hil}


def run_expert_episode(env: OMXPackEnv, seed: int, *, xy_noise: float = 0.0, dart: bool = True):
    rng = np.random.default_rng(seed + 1)
    env.reset(seed=seed)
    expert = ExpertPolicy(env, xy_noise=xy_noise, rng=rng)
    frames = []
    while expert.i < len(expert.traj):
        obs = env.observe()
        target = expert.act()
        frames.append(_frame(env, obs, target, "RULE", False))
        executed = target.copy()
        gripper_moving = GRIPPER_HOLD_CMD_M + 0.001 < target[4] < 0.055
        if dart and not gripper_moving:
            executed[:4] += rng.normal(0.0, ACTION_NOISE_RAD, 4)
        env.step(executed)
    return frames, env.success


def run_hil_episode(env: OMXPackEnv, runner, seed: int):
    """DAgger-lite: 정책이 주행하다가 파지 직전 오차가 크거나 파지에 실패하면 전문가가 개입한다."""
    rng = np.random.default_rng(seed + 1)
    env.reset(seed=seed, perturbation=sample_perturbation(rng, *DAGGER_PERTURBATION))
    runner.reset()
    frames, expert, checked = [], None, False
    while not env.done:
        obs = env.observe()
        if expert is None:
            action = runner.act(obs)
            closing = action[4] < 0.045
            miss = False
            if closing and not checked:
                checked = True
                error = env.tcp_pos[:2] - env.cube_pos[:2]
                miss = float(np.linalg.norm(error)) > 0.006
            stalled = env.step_count >= 48 and not env.lifted
            if miss or stalled:
                expert = ExpertPolicy(env, start=np.append(env.cmd_q, env.cmd_g), approach_steps=12)
        if expert is not None:
            if expert.i >= len(expert.traj):
                break
            action = expert.act()
        frames.append(_frame(env, obs, action, "ACT", expert is not None))
        env.step(action)
    return frames, env.success, expert is not None


def _convert(mcap: Path, out: Path) -> dict:
    summary = m2l.convert(mcap, out)
    return {k: summary[k] for k in ("total_episodes", "promoted", "rejected", "total_frames")}


def collect_shard(args: tuple) -> dict:
    set_name, shard, episodes, rejects, root = args
    folder = Path(root) / set_name
    mcap = folder / f"shard_{shard:03d}.mcap"
    env = OMXPackEnv(DOMAIN_OF[set_name])
    seed = SEED_BASE[set_name] + shard * 5_000
    attempts = 0
    with m2l.McapWriter(mcap) as writer:
        recorder = EpisodeRecorder(writer, git_commit())
        runner = None
        if set_name == "dagger":
            from ai_pipeline.act_model import ACTRunner
            runner = ACTRunner(CHECKPOINTS / "act_dr_finetune.pt")
        kept = 0
        while kept < episodes:
            attempts += 1
            if attempts > episodes * 40 + 50:
                raise RuntimeError(f"{set_name}: {attempts}회 시도에도 {kept}/{episodes} 에피소드")
            seed += 1
            if runner is None:
                frames, success = run_expert_episode(env, seed)
                if not success:
                    continue
                recorder.record(f"EP-{set_name}-{seed}", "mujoco_expert_v1", frames, True, "mujoco_contact_state")
            else:
                frames, success, intervened = run_hil_episode(env, runner, seed)
                if not (intervened and success):
                    continue
                recorder.record(f"EP-{set_name}-{seed}", "act_dr_finetune_hil_v1", frames, True,
                                "mujoco_contact_state")
            kept += 1
        # 실패 에피소드(END, success=False): 변환기가 학습셋에서 반려해야 한다.
        made = 0
        while made < rejects:
            seed += 1
            frames, success = run_expert_episode(env, seed, xy_noise=0.03, dart=False)
            if not success:
                recorder.record(f"EP-{set_name}-fail-{seed}", "mujoco_expert_noisy_v1", frames, False,
                                "mujoco_contact_state")
                made += 1
    env.close()
    summary = _convert(mcap, folder / f"shard_{shard:03d}")
    mcap_bytes = mcap.stat().st_size
    if set_name in ("clean", "dr"):
        mcap.unlink()  # 대량 사전학습 셋은 디스크 절약 (재현 가능: 고정 시드)
    return {**summary, "attempts": attempts, "mcap_bytes": mcap_bytes}


def collect(set_name: str, episodes: int, rejects: int = 0, workers: int = 6, root: Path = DATA_ROOT) -> dict:
    folder = Path(root) / set_name
    if folder.exists():
        shutil.rmtree(folder)
    folder.mkdir(parents=True)
    shards = max(1, min(workers * 3, episodes // 25)) if episodes >= 50 else 1
    sizes = [episodes // shards + (i < episodes % shards) for i in range(shards)]
    jobs = [(set_name, i, n, rejects if i == 0 else 0, str(root)) for i, n in enumerate(sizes)]
    if shards == 1:
        results = [collect_shard(jobs[0])]
    else:
        with mp.get_context("spawn").Pool(min(workers, shards)) as pool:
            results = pool.map(collect_shard, jobs)
    total = {k: sum(r[k] for r in results) for k in results[0]}
    total.update(set=set_name, domain=DOMAIN_OF[set_name], shards=shards, git_commit=git_commit())
    (folder / "collection.json").write_text(json.dumps(total, indent=2), encoding="utf-8")
    return total


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--set", required=True, choices=sorted(DOMAIN_OF))
    parser.add_argument("--episodes", type=int, required=True)
    parser.add_argument("--rejects", type=int, default=0)
    parser.add_argument("--workers", type=int, default=6)
    args = parser.parse_args()
    print(json.dumps(collect(args.set, args.episodes, args.rejects, args.workers), indent=2))


if __name__ == "__main__":
    main()
