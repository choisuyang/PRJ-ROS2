"""ACT 학습 체크포인트.

  clean     : clean_sim 데모만 (증강 없음)           → act_clean_zeroshot.pt
  dr        : domain_randomized 사전학습             → act_dr_pretrain.pt
  scratch   : 타깃(degraded) 40 데모 밑바닥 학습     → act_target_scratch.pt
  finetune  : dr 사전학습 + 타깃 40 데모 파인튜닝    → act_dr_finetune.pt
  dagger    : finetune + 타깃 40 + HIL 20 (개입 가중) → act_dr_finetune_dagger.pt

저데이터 비교(PLAN §6.3.2, N_low ∈ {5, 10, 20}; 표준 10). 타깃 데이터셋의 앞 N 개 데모를 두 단계가 똑같이 쓰고,
데모 수 외의 하이퍼파라미터는 40 데모 단계와 같다.
  scratch_low{N}  : 타깃 앞 N 데모 밑바닥 학습      → act_target_scratch_low{N}.pt
  finetune_low{N} : dr 사전학습 + 같은 N 데모 파인튜닝 → act_dr_finetune_low{N}.pt
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
import torch

from ai_pipeline.act_model import ACTPolicyNet, default_device, images_to_tensor, load_checkpoint, save_checkpoint
from ai_pipeline.collect_demos import CHECKPOINTS, DATA_ROOT
from ai_pipeline.dataset_pipeline import chunk_indices, concat, load_dataset, take_episodes

STAGES = {
    "clean":    {"data": ("clean",), "init": None, "iters": 30_000, "lr": 5e-4, "augment": False,
                 "out": "act_clean_zeroshot.pt"},
    "dr":       {"data": ("dr",), "init": None, "iters": 30_000, "lr": 5e-4, "augment": True,
                 "out": "act_dr_pretrain.pt"},
    "scratch":  {"data": ("target",), "init": None, "iters": 12_000, "lr": 5e-4, "augment": True,
                 "out": "act_target_scratch.pt"},
    "finetune": {"data": ("target",), "init": "act_dr_pretrain.pt", "iters": 5_000, "lr": 1e-4, "augment": True,
                 "out": "act_dr_finetune.pt"},
    "dagger":   {"data": ("target", "dagger"), "init": "act_dr_finetune.pt", "iters": 4_000, "lr": 8e-5,
                 "augment": True, "out": "act_dr_finetune_dagger.pt"},
}
LOW_DATA_DEMOS = (5, 10, 20)
STANDARD_LOW_DEMOS = 10
for _n in LOW_DATA_DEMOS:
    STAGES[f"scratch_low{_n}"] = {**STAGES["scratch"], "episodes": _n, "out": f"act_target_scratch_low{_n}.pt"}
    STAGES[f"finetune_low{_n}"] = {**STAGES["finetune"], "episodes": _n, "out": f"act_dr_finetune_low{_n}.pt"}
KL_WEIGHT = 10.0
HIL_WEIGHT = 3.0          # 사람(전문가) 개입 프레임 라벨 가중
PRE_HIL_WEIGHT = 0.2      # 개입 에피소드의 개입 전(실패로 향하던 정책) 라벨 가중


def label_weights(data: dict) -> np.ndarray:
    weights = np.ones(len(data["state"]), dtype=np.float32)
    start = 0
    for length in data["lengths"]:
        flags = data["intervention"][start:start + length]
        if flags.any():
            weights[start:start + length] = np.where(flags, HIL_WEIGHT, PRE_HIL_WEIGHT)
        start += length
    return weights


def augment(images: torch.Tensor) -> torch.Tensor:
    """(B,2,3,H,W): 카메라별 밝기·채널 이득 + 노이즈. 기하 변환은 하지 않는다(위치 회귀 보존)."""
    b = images.shape[0]
    gain = (1 + (torch.rand(b, 2, 1, 1, 1, device=images.device) - 0.5) * 0.3) * \
           (1 + (torch.rand(b, 2, 3, 1, 1, device=images.device) - 0.5) * 0.16)
    return ((images + 0.5) * gain - 0.5) + torch.randn_like(images) * 0.012


def train(stage: str, *, iters: int | None = None, batch: int = 192, seed: int = 0, data_root: Path = DATA_ROOT,
          checkpoint_dir: Path = CHECKPOINTS, log_every: int = 1000) -> dict:
    cfg = STAGES[stage]
    iters = iters or cfg["iters"]
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    device = default_device()
    parts = [load_dataset(Path(data_root) / name) for name in cfg["data"]]
    data = parts[0] if len(parts) == 1 else concat(*parts)
    if cfg.get("episodes"):
        data = take_episodes(data, cfg["episodes"])
    weights = label_weights(data)

    if cfg["init"]:
        model, stats, _ = load_checkpoint(checkpoint_dir / cfg["init"], device)
    else:
        model = ACTPolicyNet().to(device)
        stats = {
            "state_mean": torch.tensor(data["state"].mean(0), device=device),
            "state_std": torch.tensor(data["state"].std(0) + 1e-3, device=device),
            "action_mean": torch.tensor(data["action"].mean(0), device=device),
            "action_std": torch.tensor(data["action"].std(0) + 1e-3, device=device),
        }
    model.train()
    state = (torch.from_numpy(data["state"]).to(device) - stats["state_mean"]) / stats["state_std"]
    action = (torch.from_numpy(data["action"]).to(device) - stats["action_mean"]) / stats["action_std"]
    weight = torch.from_numpy(weights).to(device)
    # 파지 구간(그리퍼 폐합 직전~직후)은 프레임 수가 적어 더 자주 뽑는다.
    grip = data["action"][:, 4]
    key = np.zeros(len(grip), dtype=bool)
    closing = np.flatnonzero((grip[1:] < grip[:-1] - 1e-4) & (grip[1:] < 0.055)) + 1
    for offset in range(-14, 6):
        key[np.clip(closing + offset, 0, len(grip) - 1)] = True
    probability = np.where(key, 2.5, 1.0)
    cdf = np.cumsum(probability / probability.sum())

    optimizer = torch.optim.AdamW(model.parameters(), lr=cfg["lr"], weight_decay=1e-4)
    warmup = min(500, iters // 10)
    schedule = torch.optim.lr_scheduler.LambdaLR(
        optimizer, lambda i: min(1.0, (i + 1) / max(1, warmup))
        * (0.05 + 0.95 * 0.5 * (1 + math.cos(math.pi * min(1.0, i / iters)))))
    start = time.time()
    history = []
    running = 0.0
    for step in range(iters):
        index = np.minimum(np.searchsorted(cdf, rng.random(batch)), len(grip) - 1)
        steps, is_pad = chunk_indices(index, data["episode_end"])
        images = images_to_tensor(torch.from_numpy(data["images"][index]).to(device, non_blocking=True))
        if cfg["augment"]:
            images = augment(images)
        steps_t = torch.from_numpy(steps).to(device)
        pad = torch.from_numpy(is_pad).to(device)
        target = action[steps_t]
        index_t = torch.from_numpy(index).to(device)
        prediction, mu, logvar = model(images, state[index_t], target, pad)
        element_weight = weight[steps_t] * (~pad)
        l1 = ((prediction - target).abs().mean(-1) * element_weight).sum() / element_weight.sum()
        kl = (-0.5 * (1 + logvar - mu.pow(2) - logvar.exp())).sum(-1).mean()
        loss = l1 + KL_WEIGHT * kl * 0.01
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), 5.0)
        optimizer.step()
        schedule.step()
        running += l1.item()
        if (step + 1) % log_every == 0 or step + 1 == iters:
            count = (step % log_every) + 1
            history.append({"iter": step + 1, "l1": round(running / count, 5), "kl": round(kl.item(), 5),
                            "sec": round(time.time() - start, 1)})
            print(stage, history[-1], flush=True)
            running = 0.0
    meta = {
        "stage": stage, "iters": iters, "batch": batch, "seed": seed, "frames": int(len(grip)),
        "episodes": int(len(data["lengths"])), "hil_frames": int(data["intervention"].sum()),
        "datasets": list(cfg["data"]), "init": cfg["init"], "final_l1": history[-1]["l1"],
        "train_sec": round(time.time() - start, 1), "device": device,
    }
    save_checkpoint(checkpoint_dir / cfg["out"], model, {k: v.cpu().numpy() for k, v in stats.items()}, meta)
    return meta


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("stages", nargs="+", choices=list(STAGES))
    parser.add_argument("--iters", type=int)
    parser.add_argument("--batch", type=int, default=192)
    args = parser.parse_args()
    for stage in args.stages:
        print(json.dumps(train(stage, iters=args.iters, batch=args.batch), indent=2), flush=True)


if __name__ == "__main__":
    main()
