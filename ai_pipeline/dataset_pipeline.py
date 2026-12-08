"""LeRobot v2 데이터셋(Parquet + MP4) → 학습용 배열. 샤드별 캐시(.npz)를 남긴다."""

from __future__ import annotations

import multiprocessing as mp
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
import pyarrow.parquet as pq

from ai_pipeline.act_model import CHUNK_SIZE

CAMERAS = ("observation.images.overhead", "observation.images.wrist")


def _vectors(table, name: str) -> np.ndarray:
    column = table.column(name).combine_chunks()
    return column.flatten().to_numpy(zero_copy_only=False).astype(np.float32).reshape(len(column), -1)


def _read_video(path: Path, length: int) -> np.ndarray:
    with imageio.get_reader(path) as reader:
        frames = np.stack([frame for frame in reader])
    if len(frames) != length:
        raise ValueError(f"{path}: 영상 프레임 {len(frames)} != parquet {length}")
    return frames


def load_shard(shard: str | Path) -> dict[str, np.ndarray]:
    shard = Path(shard)
    cache = shard / "train_cache.npz"
    parquets = sorted(shard.glob("data/chunk-*/episode_*.parquet"))
    if not parquets:
        raise FileNotFoundError(f"parquet 에피소드가 없습니다: {shard}")
    if cache.exists() and cache.stat().st_mtime >= max(p.stat().st_mtime for p in parquets):
        with np.load(cache) as blob:
            return {k: blob[k] for k in blob.files}
    images, states, actions, intervention, lengths = [], [], [], [], []
    for path in parquets:
        table = pq.read_table(path)
        length = table.num_rows
        chunk = path.parent.name
        videos = [_read_video(shard / "videos" / chunk / key / f"{path.stem}.mp4", length) for key in CAMERAS]
        images.append(np.stack(videos, 1))
        states.append(_vectors(table, "observation.state"))
        actions.append(_vectors(table, "action"))
        intervention.append(table.column("is_human_intervention").to_numpy(zero_copy_only=False))
        lengths.append(length)
    out = {
        "images": np.concatenate(images), "state": np.concatenate(states), "action": np.concatenate(actions),
        "intervention": np.concatenate(intervention).astype(bool), "lengths": np.array(lengths),
    }
    np.savez(cache, **out)
    return out


def _cache_shard(shard: str) -> None:
    load_shard(shard)


def load_dataset(root: str | Path, workers: int = 6) -> dict[str, np.ndarray]:
    """root/shard_* 전부를 이어 붙인다. chunk_end 는 각 프레임이 속한 에피소드의 마지막 인덱스."""
    shards = sorted(p for p in Path(root).glob("shard_*") if p.is_dir())
    if not shards:
        raise FileNotFoundError(f"데이터셋이 없습니다: {root} (collect_demos 먼저 실행)")
    if len(shards) > 1:
        with mp.get_context("spawn").Pool(min(workers, len(shards))) as pool:
            pool.map(_cache_shard, [str(s) for s in shards])
    parts = [load_shard(s) for s in shards]
    out = {k: np.concatenate([p[k] for p in parts]) for k in parts[0]}
    ends = np.cumsum(out["lengths"]) - 1
    out["episode_end"] = np.repeat(ends, out["lengths"])
    return out


def concat(*datasets: dict) -> dict:
    out = {k: np.concatenate([d[k] for d in datasets]) for k in ("images", "state", "action", "intervention", "lengths")}
    ends = np.cumsum(out["lengths"]) - 1
    out["episode_end"] = np.repeat(ends, out["lengths"])
    return out


def take_episodes(data: dict, episodes: int) -> dict:
    """앞에서부터 episodes 개 에피소드만 남긴다 (저데이터 비교: scratch/finetune 이 같은 데모를 쓴다)."""
    if not 0 < episodes <= len(data["lengths"]):
        raise ValueError(f"episodes 는 1..{len(data['lengths'])} 이어야 합니다: {episodes}")
    frames = int(data["lengths"][:episodes].sum())
    out = {k: data[k][:frames] for k in ("images", "state", "action", "intervention")}
    out["lengths"] = data["lengths"][:episodes]
    out["episode_end"] = np.repeat(np.cumsum(out["lengths"]) - 1, out["lengths"])
    return out


def chunk_indices(index: np.ndarray, episode_end: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(B,) → 청크 인덱스 (B,K) 와 에피소드 끝 이후를 표시하는 is_pad (B,K)."""
    steps = index[:, None] + np.arange(CHUNK_SIZE)[None, :]
    end = episode_end[index][:, None]
    return np.minimum(steps, end), steps > end
