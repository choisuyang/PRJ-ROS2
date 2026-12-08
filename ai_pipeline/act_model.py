"""ACT (Action Chunking with Transformers) 경량 구현: CNN 시각 인코더 + CVAE + Transformer.

입력: 오버헤드·손목 RGB 64x64 + proprio[q1..q4, gripper]. 물체 좌표(obs_vector)는 입력이 아니다.
출력: 미래 K=10 스텝의 [q1..q4, gripper] 절대 목표.
"""

from __future__ import annotations

from collections import deque
import math
from pathlib import Path

import numpy as np
import torch
from torch import nn
import torch.nn.functional as F

CHUNK_SIZE = 10
STATE_DIM = 5
ACTION_DIM = 5
MODEL_BACKEND = "pytorch_act_cvae_transformer"


class CameraEncoder(nn.Module):
    """64x64 → 4x4 토큰 16개 + spatial-softmax 키포인트 토큰 1개. 좌표 채널로 위치 회귀를 돕는다."""

    def __init__(self, d_model: int, keypoints: int = 32) -> None:
        super().__init__()

        def block(i, o, k, s):
            return nn.Sequential(nn.Conv2d(i, o, k, s, k // 2), nn.GroupNorm(8, o), nn.ReLU())

        self.trunk = nn.Sequential(block(5, 32, 5, 2), block(32, 64, 3, 2), block(64, 128, 3, 2), block(128, 128, 3, 1))
        self.down = nn.Conv2d(128, d_model, 3, 2, 1)
        self.heat = nn.Conv2d(128, keypoints, 1)
        self.keypoint_proj = nn.Linear(keypoints * 2, d_model)

    def forward(self, image: torch.Tensor) -> torch.Tensor:
        b, _, h, w = image.shape
        ys = torch.linspace(-1, 1, h, device=image.device).view(1, 1, h, 1).expand(b, 1, h, w)
        xs = torch.linspace(-1, 1, w, device=image.device).view(1, 1, 1, w).expand(b, 1, h, w)
        feat = self.trunk(torch.cat([image, xs, ys], 1))
        heat = self.heat(feat)
        fh, fw = heat.shape[-2:]
        prob = heat.flatten(2).softmax(-1).view(b, -1, fh, fw)
        px = (prob.sum(2) * torch.linspace(-1, 1, fw, device=image.device)).sum(-1)
        py = (prob.sum(3) * torch.linspace(-1, 1, fh, device=image.device)).sum(-1)
        keypoint = self.keypoint_proj(torch.cat([px, py], -1)).unsqueeze(1)
        tokens = self.down(feat).flatten(2).transpose(1, 2)
        return torch.cat([keypoint, tokens], 1)


class ACTPolicyNet(nn.Module):
    def __init__(self, d_model: int = 128, nhead: int = 4, layers: int = 3, latent_dim: int = 16,
                 chunk_size: int = CHUNK_SIZE) -> None:
        super().__init__()
        self.chunk_size = chunk_size
        self.latent_dim = latent_dim
        self.config = {"d_model": d_model, "nhead": nhead, "layers": layers, "latent_dim": latent_dim,
                       "chunk_size": chunk_size}

        def layer():
            return nn.TransformerEncoderLayer(d_model, nhead, d_model * 4, dropout=0.0, batch_first=True,
                                              norm_first=True, activation="gelu")

        # CVAE 인코더: [CLS, proprio, a_1..a_K] → mu, logvar
        self.cls = nn.Parameter(torch.randn(1, 1, d_model) * 0.02)
        self.enc_state = nn.Linear(STATE_DIM, d_model)
        self.enc_action = nn.Linear(ACTION_DIM, d_model)
        self.enc_pos = nn.Parameter(torch.randn(1, chunk_size + 2, d_model) * 0.02)
        self.style_encoder = nn.TransformerEncoder(layer(), 2, enable_nested_tensor=False)
        self.latent_head = nn.Linear(d_model, latent_dim * 2)

        self.cameras = nn.ModuleList([CameraEncoder(d_model), CameraEncoder(d_model)])
        self.state_proj = nn.Sequential(nn.Linear(STATE_DIM, d_model), nn.GELU(), nn.Linear(d_model, d_model))
        self.latent_proj = nn.Linear(latent_dim, d_model)
        self.mem_pos = nn.Parameter(torch.randn(1, 2 * 17 + 2, d_model) * 0.02)
        self.encoder = nn.TransformerEncoder(layer(), layers, enable_nested_tensor=False)
        dec_layer = nn.TransformerDecoderLayer(d_model, nhead, d_model * 4, dropout=0.0, batch_first=True,
                                               norm_first=True, activation="gelu")
        self.decoder = nn.TransformerDecoder(dec_layer, layers)
        self.queries = nn.Parameter(torch.randn(1, chunk_size, d_model) * 0.02)
        self.head = nn.Sequential(nn.LayerNorm(d_model), nn.Linear(d_model, ACTION_DIM))

    def forward(self, images: torch.Tensor, state: torch.Tensor, actions: torch.Tensor | None = None,
                is_pad: torch.Tensor | None = None):
        """images (B,2,3,H,W) in [-0.5,0.5]; state/actions 정규화 값. 추론 시 z=0 (결정론적)."""
        b = state.shape[0]
        mu = logvar = None
        if actions is None:
            z = state.new_zeros(b, self.latent_dim)
        else:
            tokens = torch.cat([self.cls.expand(b, -1, -1), self.enc_state(state).unsqueeze(1),
                                self.enc_action(actions)], 1) + self.enc_pos
            pad = None
            if is_pad is not None:
                pad = torch.cat([is_pad.new_zeros(b, 2), is_pad], 1)
            out = self.style_encoder(tokens, src_key_padding_mask=pad)[:, 0]
            mu, logvar = self.latent_head(out).chunk(2, -1)
            z = mu + torch.randn_like(mu) * (0.5 * logvar).exp()
        memory = torch.cat([self.latent_proj(z).unsqueeze(1), self.state_proj(state).unsqueeze(1),
                            self.cameras[0](images[:, 0]), self.cameras[1](images[:, 1])], 1) + self.mem_pos
        memory = self.encoder(memory)
        out = self.decoder(self.queries.expand(b, -1, -1), memory)
        return self.head(out), mu, logvar


def images_to_tensor(images_uint8: torch.Tensor) -> torch.Tensor:
    """(B,2,H,W,3) uint8 → (B,2,3,H,W) float."""
    return images_uint8.permute(0, 1, 4, 2, 3).float().div_(255.0).sub_(0.5)


def save_checkpoint(path: str | Path, model: ACTPolicyNet, stats: dict, meta: dict) -> None:
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    torch.save({"model": model.state_dict(), "config": model.config,
                "stats": {k: np.asarray(v, dtype=np.float32).tolist() for k, v in stats.items()},
                "meta": meta}, path)


def load_checkpoint(path: str | Path, device: str):
    blob = torch.load(path, map_location=device, weights_only=True)
    model = ACTPolicyNet(**blob["config"]).to(device)
    model.load_state_dict(blob["model"])
    stats = {k: torch.tensor(v, device=device) for k, v in blob["stats"].items()}
    return model, stats, blob.get("meta", {})


def default_device() -> str:
    return "cuda" if torch.cuda.is_available() else "cpu"


class TemporalEnsembler:
    """ACT 논문식 앙상블: 같은 시각을 덮는 청크들을 w_i = exp(-m*i) (i=0 이 가장 오래됨) 로 평균."""

    def __init__(self, m: float = 0.01) -> None:
        self.m = m
        self.reset()

    def reset(self) -> None:
        self.t = 0
        self.chunks: deque = deque(maxlen=CHUNK_SIZE)

    def step(self, chunk: np.ndarray) -> np.ndarray:
        self.chunks.append((self.t, chunk))
        covering = [c[self.t - start] for start, c in self.chunks if self.t - start < len(c)]
        weights = np.array([math.exp(-self.m * i) for i in range(len(covering))])
        self.t += 1
        return (np.stack(covering) * weights[:, None]).sum(0) / weights.sum()


class ACTRunner:
    """체크포인트 추론 래퍼."""

    def __init__(self, checkpoint: str | Path, device: str | None = None, *, temporal_ensemble: bool = True,
                 m: float = 0.01) -> None:
        self.device = device or default_device()
        self.model, self.stats, self.meta = load_checkpoint(checkpoint, self.device)
        self.model.eval()
        self.temporal_ensemble = temporal_ensemble
        self.ensembler = TemporalEnsembler(m)
        self.reset()

    def reset(self) -> None:
        self.ensembler.reset()
        self._open_loop: list[np.ndarray] = []

    @torch.inference_mode()
    def predict_chunk(self, overhead: np.ndarray, wrist: np.ndarray, proprio: np.ndarray) -> np.ndarray:
        images = torch.from_numpy(np.stack([overhead, wrist])).unsqueeze(0).to(self.device)
        state = torch.from_numpy(np.asarray(proprio, dtype=np.float32)).unsqueeze(0).to(self.device)
        state = (state - self.stats["state_mean"]) / self.stats["state_std"]
        out, _, _ = self.model(images_to_tensor(images), state)
        out = out * self.stats["action_std"] + self.stats["action_mean"]
        return out[0].cpu().numpy()

    def act(self, obs: dict) -> np.ndarray:
        """20Hz 폐루프 1스텝. 앙상블을 끄면 청크를 다 소진한 뒤에만 다시 추론한다(open-loop 청크 실행)."""
        if self.temporal_ensemble:
            return self.ensembler.step(self.predict_chunk(obs["overhead"], obs["wrist"], obs["proprio"]))
        if not self._open_loop:
            self._open_loop = list(self.predict_chunk(obs["overhead"], obs["wrist"], obs["proprio"]))
        return self._open_loop.pop(0)
