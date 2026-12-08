"""Asynchronous 20Hz ACT Policy Client with Action Chunking (K=10) & Temporal Ensembling.

Implements `docs/INTERFACES.md` §6 (`schema_version: "1.2"`):
- Loopback TCP (`127.0.0.1`, `TCP_NODELAY`), 4-byte Big-Endian `uint32` length header (`!I`)
  + UTF-8 JSON framing.
- Decoupled background daemon thread for TCP IPC inference so the 20Hz control loop
  (`step_20hz()`) NEVER blocks on network/GPU inference latency (< 0.5ms call overhead).
- Action Chunking (`K = 10`) + Exponential-Decay Temporal Ensembling (`w_i = exp(-m * i)`,
  default `m = 0.01`) over a rolling ring buffer of recent chunks covering timestep `t`.
- Automatic live switching between external PyTorch ACT TCP server
  (`model_backend = "pytorch_act_cvae_transformer"`) when `server_addr` is reachable and
  built-in **In-Process Physics-Guided ACT Emulation Fallback**
  (`model_backend = "inproc_act_chunk_fallback"`) when running host-only without a server.
- Fail-safe deceleration to `SAFE_POSE` on TCP inference timeout (`> 100ms`) when no valid
  buffered chunk steps remain.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import socket
import struct
import sys
import threading
import time
from typing import Any, Optional, Sequence

import numpy as np

_THIS_DIR = Path(__file__).resolve().parent
_ROS2_SRC = _THIS_DIR.parent
if str(_ROS2_SRC) not in sys.path:
    sys.path.insert(0, str(_ROS2_SRC))

from omx_kinematics import OMX4DOFKinematics, OMXParams, SAFE_POSE_Q_RAD  # noqa: E402

HEADER_STRUCT = struct.Struct("!I")
SCHEMA_VERSION_IPC = "1.2"
DEFAULT_CHUNK_SIZE = 10
DEFAULT_TEMPORAL_ENSEMBLE_K = 0.01
DEFAULT_LATENCY_BUDGET_MS = 35.0
DEFAULT_IPC_TIMEOUT_SEC = 0.100  # 100 ms fail-safe timeout


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("Peer closed TCP IPC connection")
        buf.extend(chunk)
    return bytes(buf)


def send_ipc_json(sock: socket.socket, payload: dict[str, Any]) -> None:
    raw = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    sock.sendall(HEADER_STRUCT.pack(len(raw)) + raw)


def recv_ipc_json(sock: socket.socket) -> dict[str, Any]:
    hdr = _recv_exact(sock, HEADER_STRUCT.size)
    (length,) = HEADER_STRUCT.unpack(hdr)
    if length <= 0 or length > 8 * 1024 * 1024:
        raise ValueError(f"Invalid IPC frame length: {length}")
    body = _recv_exact(sock, length)
    return json.loads(body.decode("utf-8"))


@dataclass
class ACTStepOutput:
    action_5d: list[float]            # [q1, q2, q3, q4, gripper_m]
    chunk_preview: list[list[float]]  # Remaining K-step lookahead chunk
    chunk_step_index: int
    infer_latency_ms: float
    infer_p95_ms: float
    ipc_connected: bool
    policy_version: str
    model_backend: str
    failsafe_triggered: bool
    episode_complete_hint: bool


class _InProcessACTChunkGenerator:
    """Deterministic physics-guided K-step ACT chunk generator for standalone host mode."""

    def __init__(self, kin: Optional[OMX4DOFKinematics] = None) -> None:
        self.kin = kin or OMX4DOFKinematics(OMXParams(pedestal_height_m=0.180))
        self._episode_id: str = ""
        self._dense_traj: list[list[float]] = []

    def _solve(self, xyz: tuple[float, float, float]) -> tuple[float, float, float, float]:
        sol = self.kin.solve_ik_adaptive_topdown(xyz, preferred_pitch_deg=90.0, min_pitch_deg=45.0)
        if sol.reachable and sol.q is not None:
            return sol.q
        # Clamp radial distance softly inside reachable workspace if extreme perturbation occurs
        x, y, z = xyz
        r = math.hypot(x, y)
        if r > 0.30:
            scale = 0.30 / r
            sol2 = self.kin.solve_ik_adaptive_topdown((x * scale, y * scale, max(0.18, z)), 90.0, 45.0)
            if sol2.reachable and sol2.q is not None:
                return sol2.q
        return SAFE_POSE_Q_RAD

    def reset_episode(self) -> None:
        self._episode_id = ""
        self._dense_traj = []

    def _build_dense_trajectory(self, obs_vector: Sequence[float]) -> list[list[float]]:
        """Builds a smooth 20Hz joint-space reference trajectory adapting to unstructured `obs_vector`."""
        tx = float(obs_vector[0]) if len(obs_vector) >= 1 else 0.0
        ty = float(obs_vector[1]) if len(obs_vector) >= 2 else 0.25
        tz = float(obs_vector[2]) if len(obs_vector) >= 3 else 0.235
        cx, cy, cz = 0.0, -0.240, 0.220

        q_safe = list(SAFE_POSE_Q_RAD)
        q_hover = list(self._solve((tx, ty, max(0.285, tz + 0.070))))
        q_grasp = list(self._solve((tx, ty, max(0.215, tz))))
        q_conv_hover = list(self._solve((cx, cy, 0.295)))
        q_conv_place = list(self._solve((cx, cy, cz)))

        keyframes: list[tuple[list[float], float, int]] = [
            (q_safe, 0.056, 0),
            (q_hover, 0.058, 10),
            (q_grasp, 0.058, 7),
            (q_grasp, 0.044, 5),      # Grasp box
            (q_hover, 0.044, 6),      # Lift
            (q_conv_hover, 0.044, 12),
            (q_conv_place, 0.044, 7),
            (q_conv_place, 0.058, 5), # Release onto conveyor
            (q_conv_hover, 0.058, 6),
            (q_safe, 0.056, 10),      # Return SAFE_POSE
        ]
        traj: list[list[float]] = []
        prev_q, prev_g, _ = keyframes[0]
        for next_q, next_g, n_steps in keyframes[1:]:
            for s in range(1, n_steps + 1):
                alpha = 0.5 - 0.5 * math.cos(math.pi * s / n_steps)  # Smooth cosine ease
                q_interp = [prev_q[i] + alpha * (next_q[i] - prev_q[i]) for i in range(4)]
                g_interp = prev_g + alpha * (next_g - prev_g)
                traj.append([round(v, 5) for v in q_interp] + [round(g_interp, 5)])
            prev_q, prev_g = next_q, next_g
        return traj

    def predict_chunk(
        self,
        *,
        episode_id: str,
        step_idx: int,
        obs_vector: Sequence[float],
        chunk_size: int = DEFAULT_CHUNK_SIZE,
    ) -> tuple[list[list[float]], bool]:
        if episode_id != self._episode_id or not self._dense_traj:
            self._episode_id = episode_id
            self._dense_traj = self._build_dense_trajectory(obs_vector)
        else:
            # Refresh dynamically if live HIL perturbation shifts obs_vector
            self._dense_traj = self._build_dense_trajectory(obs_vector)

        total = len(self._dense_traj)
        chunk: list[list[float]] = []
        for k in range(chunk_size):
            idx = min(step_idx + k, total - 1)
            chunk.append(list(self._dense_traj[idx]))
        done = step_idx >= (total - 1)
        return chunk, done


class AsyncACTPolicyClient:
    """Non-blocking 20Hz ACT Action Chunking + Temporal Ensembling client over TCP IPC (§6)."""

    def __init__(
        self,
        server_addr: Optional[tuple[str, int]] = None,
        *,
        chunk_size: int = DEFAULT_CHUNK_SIZE,
        temporal_ensemble_k: float = DEFAULT_TEMPORAL_ENSEMBLE_K,
        latency_budget_ms: float = DEFAULT_LATENCY_BUDGET_MS,
        ipc_timeout_sec: float = DEFAULT_IPC_TIMEOUT_SEC,
        kinematics: Optional[OMX4DOFKinematics] = None,
        strict_ipc_only: bool = False,
    ) -> None:
        self.server_addr = server_addr
        self.chunk_size = max(1, int(chunk_size))
        self.temporal_ensemble_k = float(temporal_ensemble_k)
        self.latency_budget_ms = float(latency_budget_ms)
        self.ipc_timeout_sec = float(ipc_timeout_sec)
        self.strict_ipc_only = bool(strict_ipc_only)

        self._fallback_gen = _InProcessACTChunkGenerator(kinematics)
        self._lock = threading.Lock()
        self._req_event = threading.Event()
        self._stop_event = threading.Event()
        self._pending_req: Optional[dict[str, Any]] = None
        self._req_seq: int = 0

        # Temporal ensembling ring buffers: strictly separate real IPC ACT chunks from fallback chunks
        self._chunk_buffer: deque[tuple[int, list[list[float]]]] = deque(maxlen=max(16, self.chunk_size * 2))
        self._fallback_chunk_buffer: deque[tuple[int, list[list[float]]]] = deque(maxlen=max(16, self.chunk_size * 2))
        self._latest_chunk: list[list[float]] = [list(SAFE_POSE_Q_RAD) + [0.056]]
        self._latest_chunk_base_step: int = 0
        self._latencies_ms: deque[float] = deque(maxlen=200)

        self.ipc_connected: bool = False
        self._ipc_policy_version: str = "act_dr_finetune_dagger_v1"
        self.policy_version: str = self._ipc_policy_version if server_addr is not None else "fallback"
        self.model_backend: str = (
            "pytorch_act_cvae_transformer" if server_addr is not None else "inproc_act_chunk_fallback"
        )
        self.last_infer_latency_ms: float = 0.0
        self.timeout_count: int = 0
        self.last_error: str = ""
        self._in_flight_since: Optional[float] = None
        self._episode_complete_hint: bool = False

        self._worker: Optional[threading.Thread] = None
        if self.server_addr is not None:
            self._start_worker()

    def _start_worker(self) -> None:
        if self._worker is not None and self._worker.is_alive():
            return
        self._stop_event.clear()
        self._worker = threading.Thread(target=self._ipc_worker_loop, name="act-ipc-worker", daemon=True)
        self._worker.start()

    def set_server_addr(self, server_addr: Optional[tuple[str, int]]) -> None:
        self.close()
        self.server_addr = server_addr
        self.ipc_connected = False
        self.policy_version = self._ipc_policy_version if server_addr is not None else "fallback"
        self.model_backend = (
            "pytorch_act_cvae_transformer" if server_addr is not None else "inproc_act_chunk_fallback"
        )
        if server_addr is not None:
            self._start_worker()

    def reset_episode(self) -> None:
        with self._lock:
            self._chunk_buffer.clear()
            self._fallback_chunk_buffer.clear()
            self._latest_chunk = [list(SAFE_POSE_Q_RAD) + [0.056]]
            self._latest_chunk_base_step = 0
            self._pending_req = None
            self._in_flight_since = None
            self._episode_complete_hint = False
        self._fallback_gen.reset_episode()

    def close(self) -> None:
        self._stop_event.set()
        self._req_event.set()
        if self._worker is not None:
            self._worker.join(timeout=0.5)
            self._worker = None
        self.ipc_connected = False

    def _ipc_worker_loop(self) -> None:
        sock: Optional[socket.socket] = None
        while not self._stop_event.is_set():
            self._req_event.wait(timeout=0.05)
            if self._stop_event.is_set():
                break
            with self._lock:
                req = self._pending_req
                self._pending_req = None
                self._req_event.clear()
            if req is None or self.server_addr is None:
                continue

            t0 = time.perf_counter()
            try:
                if sock is None:
                    s = socket.create_connection(self.server_addr, timeout=self.ipc_timeout_sec)
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    s.settimeout(self.ipc_timeout_sec)
                    sock = s
                send_ipc_json(sock, req)
                resp = recv_ipc_json(sock)
                rtt_ms = (time.perf_counter() - t0) * 1000.0
                if (
                    isinstance(resp, dict)
                    and resp.get("type") == "act_infer_response"
                    and resp.get("ok") is True
                    and isinstance(resp.get("action_chunk"), list)
                    and len(resp["action_chunk"]) >= 1
                ):
                    chunk = [[float(v) for v in row[:5]] for row in resp["action_chunk"] if len(row) >= 5]
                    if chunk:
                        infer_ms = float(resp.get("infer_latency_ms", rtt_ms))
                        with self._lock:
                            self.ipc_connected = True
                            self._ipc_policy_version = str(resp.get("policy_version") or self._ipc_policy_version)
                            self.policy_version = self._ipc_policy_version
                            self.model_backend = str(resp.get("model_backend") or "pytorch_act_cvae_transformer")
                            self.last_infer_latency_ms = round(max(infer_ms, rtt_ms), 3)
                            self._latencies_ms.append(self.last_infer_latency_ms)
                            self._chunk_buffer.append((int(req["step_idx"]), chunk))
                            self._latest_chunk = chunk
                            self._latest_chunk_base_step = int(req["step_idx"])
                            self._in_flight_since = None
                            self.last_error = ""
                    else:
                        raise ValueError("Empty action_chunk in act_infer_response")
                else:
                    raise ValueError(f"Invalid act_infer_response: {resp!r}")
            except Exception as exc:
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass
                    sock = None
                with self._lock:
                    self.ipc_connected = False
                    self.policy_version = "fallback"
                    self.timeout_count += 1
                    self.last_error = str(exc)
                    self._in_flight_since = None

        if sock is not None:
            try:
                sock.close()
            except Exception:
                pass

    def infer_p95_ms(self) -> float:
        with self._lock:
            if not self._latencies_ms:
                return round(self.last_infer_latency_ms, 3)
            return round(float(np.percentile(np.asarray(self._latencies_ms, dtype=np.float64), 95)), 3)

    def _temporal_ensemble(
        self,
        step_idx: int,
        buffer: Optional[deque[tuple[int, list[list[float]]]]] = None,
    ) -> Optional[list[float]]:
        """Computes exponential-decay Temporal Ensembling `w_i = exp(-m * i)` over covering chunks."""
        buf = self._chunk_buffer if buffer is None else buffer
        covering: list[tuple[int, list[float]]] = []
        for base_step, chunk in buf:
            offset = step_idx - base_step
            if 0 <= offset < len(chunk):
                covering.append((offset, chunk[offset]))
        if not covering:
            return None

        # ACT paper temporal ensembling: oldest prediction gets weight exp(-m * 0),
        # or newer predictions weighted smoothly with decay m=0.01 across overlapping chunks
        m = self.temporal_ensemble_k
        weights = [math.exp(-m * idx) for idx in range(len(covering))]
        w_sum = sum(weights)
        out = [0.0, 0.0, 0.0, 0.0, 0.0]
        for w, (_, action) in zip(weights, covering):
            wn = w / w_sum
            for j in range(5):
                out[j] += wn * action[j]
        return out

    def step_20hz(
        self,
        *,
        episode_id: str,
        step_idx: int,
        domain: str,
        q_rad: Sequence[float],
        q_vel_rad_s: Sequence[float],
        gripper_m: float,
        obs_vector: Sequence[float],
        overhead_rgb_b64: str = "",
        wrist_rgb_b64: str = "",
    ) -> ACTStepOutput:
        """Non-blocking 20Hz control tick: submits async IPC request and returns ensembled 5D action."""
        self._req_seq += 1
        req_payload = {
            "schema_version": SCHEMA_VERSION_IPC,
            "type": "act_infer_request",
            "request_id": f"act-req-{self._req_seq:05d}",
            "timestamp_ms": int(time.time() * 1000),
            "episode_id": str(episode_id),
            "step_idx": int(step_idx),
            "domain": str(domain),
            "q_rad": [round(float(v), 5) for v in q_rad[:4]],
            "q_vel_rad_s": [round(float(v), 5) for v in q_vel_rad_s[:4]],
            "gripper_m": round(float(gripper_m), 5),
            "obs_vector": [round(float(v), 5) for v in obs_vector[:4]],
            "overhead_rgb_b64": str(overhead_rgb_b64 or ""),
            "wrist_rgb_b64": str(wrist_rgb_b64 or ""),
            "chunk_size": self.chunk_size,
        }

        failsafe = False
        if self.server_addr is not None:
            # Post non-blocking request to TCP IPC worker thread
            with self._lock:
                if self._in_flight_since is None:
                    self._in_flight_since = time.perf_counter()
                self._pending_req = req_payload
                self._req_event.set()
                in_flight_elapsed = (
                    (time.perf_counter() - self._in_flight_since) if self._in_flight_since is not None else 0.0
                )
                ensembled = self._temporal_ensemble(step_idx, buffer=self._chunk_buffer)
                connected = self.ipc_connected
                latest_chunk = [list(row) for row in self._latest_chunk]
                base_step = self._latest_chunk_base_step
                lat_ms = self.last_infer_latency_ms
                pol_ver = self._ipc_policy_version if ensembled is not None else "fallback"
                if ensembled is not None:
                    self.policy_version = pol_ver
                backend = self.model_backend

            if ensembled is not None:
                chunk_step = max(0, min(len(latest_chunk) - 1, step_idx - base_step))
                preview = latest_chunk[chunk_step:] if chunk_step < len(latest_chunk) else [ensembled]
                return ACTStepOutput(
                    action_5d=ensembled,
                    chunk_preview=preview,
                    chunk_step_index=chunk_step,
                    infer_latency_ms=lat_ms,
                    infer_p95_ms=self.infer_p95_ms(),
                    ipc_connected=connected,
                    policy_version=pol_ver,
                    model_backend=backend,
                    failsafe_triggered=False,
                    episode_complete_hint=False,
                )

            if in_flight_elapsed >= self.ipc_timeout_sec or self.timeout_count > 0:
                failsafe = True

            if self.strict_ipc_only:
                # Strict TCP mode with timeout / no covering chunk -> SAFE_POSE fail-safe deceleration!
                # Do NOT push fallback target into `_chunk_buffer` so future ACT chunks stay uncontaminated.
                with self._lock:
                    self.policy_version = "fallback"
                safe_target = list(SAFE_POSE_Q_RAD) + [0.056]
                return ACTStepOutput(
                    action_5d=safe_target,
                    chunk_preview=[safe_target],
                    chunk_step_index=0,
                    infer_latency_ms=lat_ms,
                    infer_p95_ms=self.infer_p95_ms(),
                    ipc_connected=connected,
                    policy_version="fallback",
                    model_backend=backend,
                    failsafe_triggered=failsafe,
                    episode_complete_hint=False,
                )

        # Standalone host mode (or external TCP server offline/delayed): built-in K-step fallback.
        # Kept strictly separated in `_fallback_chunk_buffer` so `_chunk_buffer` is NEVER polluted.
        t0 = time.perf_counter()
        chunk, done_hint = self._fallback_gen.predict_chunk(
            episode_id=episode_id,
            step_idx=step_idx,
            obs_vector=obs_vector,
            chunk_size=self.chunk_size,
        )
        infer_ms = round((time.perf_counter() - t0) * 1000.0, 3)
        with self._lock:
            self._fallback_chunk_buffer.append((int(step_idx), chunk))
            self.last_infer_latency_ms = infer_ms
            self._latencies_ms.append(infer_ms)
            self._episode_complete_hint = done_hint
            self.policy_version = "fallback"
            if not self.ipc_connected:
                self.model_backend = "inproc_act_chunk_fallback"
            ensembled = self._temporal_ensemble(step_idx, buffer=self._fallback_chunk_buffer) or chunk[0]
            backend = self.model_backend

        return ACTStepOutput(
            action_5d=ensembled,
            chunk_preview=chunk,
            chunk_step_index=0,
            infer_latency_ms=infer_ms,
            infer_p95_ms=self.infer_p95_ms(),
            ipc_connected=self.ipc_connected,
            policy_version="fallback",
            model_backend=backend,
            failsafe_triggered=failsafe,
            episode_complete_hint=done_hint,
        )
