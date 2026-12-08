"""로컬 루프백 TCP ACT 추론 서버 (INTERFACES §6, schema 1.2).

프레이밍: 4바이트 Big-Endian uint32 길이 + UTF-8 JSON. TCP_NODELAY.

  python -m ai_pipeline.act_inference_server --port 18765

`overhead_rgb_b64`/`wrist_rgb_b64` 가 없으면 내장 MuJoCo 장면을 (q_rad, gripper_m, obs_vector, domain)
에 동기화해 렌더한다. obs_vector 는 장면을 그리는 데만 쓰고 신경망에는 넣지 않는다.

꼬리 지연 억제(PLAN §6.3.3, 런 단독 p99 <= 35ms): intra-op 스레드 고정 + inter-op 1, inference_mode,
도메인별 사전 워밍업, TCP_NODELAY. 단독 프로세스(`python -m ...`)로 띄우면 추가로 GC 를 요청 사이 유휴
구간으로 옮기고(gc.freeze + 수동 수집) 프로세스 우선순위를 올린다(--no-tune 으로 끔).
"""

from __future__ import annotations

import argparse
import base64
import gc
import io
import json
import math
import os
from pathlib import Path
import queue
import socket
import struct
import threading
import time

import mujoco
import numpy as np
from PIL import Image
import torch

from ai_pipeline.act_model import CHUNK_SIZE, MODEL_BACKEND, ACTRunner
from ai_pipeline.mujoco_omx_pack_env import (
    GRIPPER_MAX_M, IMG_SIZE, TRAY_CENTER, TRAY_Z, DomainParams, OMXPackEnv, sample_domain,
)

HEADER = struct.Struct("!I")
SCHEMA_VERSION = "1.2"
MAX_FRAME_BYTES = 8 * 1024 * 1024
LATENCY_BUDGET_MS = 35.0
DEFAULT_PORT = 18765
# 20Hz 간격의 배치 1 추론은 GPU 가 요청 사이에 유휴 클럭으로 내려가 꼬리 지연이 커진다. CPU 를 기본으로 쓴다.
DEFAULT_DEVICE = "cpu"
# 요청 사이(50ms)마다 잠드는 intra-op 스레드 풀을 깨우는 비용이 꼬리 지연으로 나타나 1개로 고정한다.
CPU_THREADS = 1
WARMUP_REQUESTS = 40      # 도메인별. 첫 요청들의 할당·캐시 미스를 측정/제어 구간 밖으로 뺀다.
IDLE_GC_EVERY = 200       # tune_process: 응답을 보낸 직후(유휴 구간)에만 이 간격으로 GC 를 돌린다.
DEFAULT_CHECKPOINT = Path(__file__).resolve().parent / "checkpoints" / "act_dr_finetune_dagger.pt"
POLICY_VERSIONS = {"dagger": "act_dr_finetune_dagger_v1", "finetune": "act_dr_finetune_v1",
                   "scratch": "act_target_scratch_v1", "clean": "act_clean_zeroshot_v1", "dr": "act_dr_pretrain_v1"}
ERR_OK, ERR_BAD_REQUEST, ERR_INFERENCE = 0, 1, 2
RENDER_DOMAINS = ("clean_sim", "degraded_real_sim")


def configure_torch_threads(threads: int = CPU_THREADS) -> None:
    """intra-op 스레드 수 고정 + inter-op 1. inter-op 는 병렬 작업이 시작된 뒤에는 바꿀 수 없어 무시한다."""
    torch.set_num_threads(threads)
    try:
        torch.set_num_interop_threads(1)
    except RuntimeError:
        pass
    torch.set_flush_denormal(True)


def raise_process_priority() -> bool:
    """추론 서버 프로세스 우선순위를 한 단계 올린다 (Windows HIGH_PRIORITY_CLASS / POSIX nice -5)."""
    try:
        if os.name == "nt":
            import ctypes
            kernel32 = ctypes.windll.kernel32
            kernel32.GetCurrentProcess.restype = ctypes.c_void_p
            kernel32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
            return bool(kernel32.SetPriorityClass(kernel32.GetCurrentProcess(), 0x00000080))
        os.nice(-5)
        return True
    except (OSError, AttributeError, PermissionError):
        return False


def send_message(sock: socket.socket, payload: dict) -> None:
    raw = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    sock.sendall(HEADER.pack(len(raw)) + raw)


def _recv_exact(sock: socket.socket, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        piece = sock.recv(size - len(data))
        if not piece:
            raise ConnectionError("peer closed")
        data.extend(piece)
    return bytes(data)


def recv_raw(sock: socket.socket) -> bytes:
    (length,) = HEADER.unpack(_recv_exact(sock, HEADER.size))
    if not 0 < length <= MAX_FRAME_BYTES:
        raise ValueError(f"invalid frame length {length}")
    return _recv_exact(sock, length)


def recv_message(sock: socket.socket) -> dict:
    return json.loads(recv_raw(sock).decode("utf-8"))


def _numbers(value, length: int, name: str) -> list[float]:
    if (not isinstance(value, list) or len(value) < length
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                   for v in value[:length])):
        raise ValueError(f"{name} must be a list of {length} finite numbers")
    return [float(v) for v in value[:length]]


def decode_rgb(text: str) -> np.ndarray:
    """base64 JPEG/PNG 또는 raw RGB(64x64x3) → (64,64,3)."""
    raw = base64.b64decode(text, validate=True)
    if len(raw) == IMG_SIZE * IMG_SIZE * 3:
        return np.frombuffer(raw, np.uint8).reshape(IMG_SIZE, IMG_SIZE, 3).copy()
    image = Image.open(io.BytesIO(raw)).convert("RGB")
    if image.size != (IMG_SIZE, IMG_SIZE):
        image = image.resize((IMG_SIZE, IMG_SIZE), Image.BILINEAR)
    return np.asarray(image).copy()


class SceneMirror:
    """요청 상태를 MuJoCo 장면에 기구학적으로 옮겨 렌더한다 (물리 적분 없음).

    그리퍼가 물체 위치에서 닫히면 그 에피소드 동안 물체를 TCP 에 붙여 그리고, 열면 그 자리에 내려놓는다.
    """

    def __init__(self) -> None:
        self.envs = {d: OMXPackEnv(d) for d in RENDER_DOMAINS}
        for env in self.envs.values():
            params = sample_domain(env.domain, np.random.default_rng(0))
            if env.domain == "degraded_real_sim":
                params = DomainParams(**{**params.as_dict(), "dock_offset": (0.0, 0.0), "cube_size": 0.038})
            env.apply_domain(params)
        self.episode_id = None
        self.attached = False
        self.placed: tuple | None = None

    def render(self, domain: str, episode_id: str, q: list[float], gripper: float,
               obs_vector: list[float]) -> tuple[np.ndarray, np.ndarray]:
        env = self.envs[domain]
        if episode_id != self.episode_id:
            self.episode_id, self.attached, self.placed = episode_id, False, None
        x, y, _, yaw = obs_vector
        actual = [qi + b for qi, b in zip(q, env.dp.joint_bias)]
        for adr, value in zip(env._qadr, actual):
            env.data.qpos[adr] = value
        for adr in env._fadr:
            env.data.qpos[adr] = min(GRIPPER_MAX_M, max(0.0, gripper)) / 2
        tcp, _ = env.kin.forward_kinematics(actual)
        rest = (x, y, TRAY_Z + env.dp.cube_size / 2, yaw)
        closed = gripper < 0.046
        if not self.attached and self.placed is None and closed and math.dist(tcp, rest[:3]) < 0.03:
            self.attached = True
        elif self.attached and not closed:
            self.attached = False
            self.placed = (float(tcp[0]), float(tcp[1]), float(tcp[2]) - 0.004, yaw)
        if self.attached:
            pose = (float(tcp[0]), float(tcp[1]), float(tcp[2]), q[0])
        else:
            pose = self.placed or rest
        env.set_cube_pose(*pose)
        mujoco.mj_forward(env.model, env.data)
        return env.render_camera("overhead_cam"), env.render_camera("wrist_cam")

    def close(self) -> None:
        for env in self.envs.values():
            env.close()


class ACTInferenceServer:
    """접속마다 스레드, 렌더·추론은 GL 컨텍스트를 가진 단일 워커 스레드에서 처리한다."""

    def __init__(self, checkpoint: str | Path = DEFAULT_CHECKPOINT, host: str = "127.0.0.1",
                 port: int = DEFAULT_PORT, device: str = DEFAULT_DEVICE, *, tune_process: bool = False) -> None:
        """tune_process: 프로세스 전역 설정(GC 유휴 수집·우선순위)을 건드린다. 단독 서버 프로세스에서만 켠다."""
        if host not in ("127.0.0.1", "localhost"):
            raise ValueError("ACT 추론 서버는 루프백 전용입니다")
        self.checkpoint = Path(checkpoint)
        self.host, self.port, self.device = host, port, device
        self.tune_process = tune_process
        self.priority_raised = False
        self.policy_version = ""
        self._jobs: queue.Queue = queue.Queue()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._startup_error: BaseException | None = None
        self._sock: socket.socket | None = None
        self._threads: list[threading.Thread] = []

    # ------------------------------------------------------------------ lifecycle
    def start(self, timeout: float = 90.0) -> int:
        worker = threading.Thread(target=self._worker, name="act-infer", daemon=True)
        worker.start()
        self._threads.append(worker)
        if not self._ready.wait(timeout) or self._startup_error:
            raise RuntimeError(f"ACT 서버 시작 실패: {self._startup_error!r}")
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.bind((self.host, self.port))
        self._sock.listen(8)
        self._sock.settimeout(0.2)
        self.port = self._sock.getsockname()[1]
        acceptor = threading.Thread(target=self._accept, name="act-accept", daemon=True)
        acceptor.start()
        self._threads.append(acceptor)
        return self.port

    def stop(self) -> None:
        self._stop.set()
        if self._sock is not None:
            self._sock.close()
        self._jobs.put(None)
        for thread in self._threads:
            thread.join(timeout=5)

    # ------------------------------------------------------------------ networking
    def _accept(self) -> None:
        while not self._stop.is_set():
            try:
                connection, _ = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            connection.settimeout(None)
            threading.Thread(target=self._serve, args=(connection,), daemon=True).start()

    def _serve(self, connection: socket.socket) -> None:
        with connection:
            while not self._stop.is_set():
                try:
                    raw = recv_raw(connection)
                    try:
                        request = json.loads(raw.decode("utf-8"))
                    except ValueError:
                        send_message(connection, self._error("", ERR_BAD_REQUEST, "invalid JSON"))
                        continue
                    done: queue.Queue = queue.Queue(1)
                    self._jobs.put((request, done))
                    send_message(connection, done.get(timeout=10))
                except (OSError, ValueError, ConnectionError, queue.Empty):
                    break

    # ------------------------------------------------------------------ inference
    def _error(self, request_id: str, code: int, message: str) -> dict:
        return {"schema_version": SCHEMA_VERSION, "type": "act_infer_response", "request_id": request_id,
                "ok": False, "error_code": code, "message": message, "policy_version": self.policy_version,
                "model_backend": MODEL_BACKEND, "infer_latency_ms": 0.0, "chunk_size": 0, "action_chunk": []}

    def _worker(self) -> None:
        try:
            if self.device == "cpu":
                configure_torch_threads()
            runner = ACTRunner(self.checkpoint, self.device)
            self.policy_version = POLICY_VERSIONS.get(runner.meta.get("stage"), "act_unknown_v1")
            mirror = SceneMirror()
            # 첫 요청이 클라이언트의 100ms fail-safe 를 넘기지 않도록 미리 데운다.
            for domain in RENDER_DOMAINS:
                for _ in range(WARMUP_REQUESTS):
                    images = mirror.render(domain, "warmup", [0.0, -1.05, 0.35, 0.7], 0.056, [0.0, 0.25, 0.235, 0.0])
                    runner.predict_chunk(*images, np.array([0.0, -1.05, 0.35, 0.7, 0.056], dtype=np.float32))
        except BaseException as error:  # 시작 실패를 start() 로 전달
            self._startup_error = error
            self._ready.set()
            return
        if self.tune_process:
            # 모델·장면 객체를 영구 세대로 옮겨 수집 대상에서 빼고, 자동 GC 는 꺼서 요청 처리 중 멈춤을 없앤다.
            gc.collect()
            gc.freeze()
            gc.disable()
            self.priority_raised = raise_process_priority()
        self._ready.set()
        served = 0
        while not self._stop.is_set():
            job = self._jobs.get()
            if job is None:
                break
            request, done = job
            done.put(self._handle(request, runner, mirror))
            served += 1
            if self.tune_process and served % IDLE_GC_EVERY == 0:
                gc.collect()  # 응답을 넘긴 직후의 유휴 구간
        if self.tune_process:
            gc.enable()
        mirror.close()

    def _handle(self, request, runner: ACTRunner, mirror: SceneMirror) -> dict:
        start = time.perf_counter()
        request_id = str(request.get("request_id", "")) if isinstance(request, dict) else ""
        try:
            if not isinstance(request, dict) or request.get("type") != "act_infer_request":
                raise ValueError("type must be act_infer_request")
            domain = request.get("domain", "degraded_real_sim")
            if domain not in RENDER_DOMAINS:
                raise ValueError(f"domain must be one of {RENDER_DOMAINS}")
            q = _numbers(request.get("q_rad"), 4, "q_rad")
            gripper = _numbers([request.get("gripper_m")], 1, "gripper_m")[0]
            chunk_size = request.get("chunk_size", CHUNK_SIZE)
            if isinstance(chunk_size, bool) or not isinstance(chunk_size, int) or not 1 <= chunk_size <= CHUNK_SIZE:
                raise ValueError(f"chunk_size must be 1..{CHUNK_SIZE}")
            overhead_b64 = request.get("overhead_rgb_b64") or ""
            wrist_b64 = request.get("wrist_rgb_b64") or ""
            overhead = decode_rgb(overhead_b64) if overhead_b64 else None
            wrist = decode_rgb(wrist_b64) if wrist_b64 else None
            if overhead is None or wrist is None:
                obs_vector = _numbers(request.get("obs_vector"), 4, "obs_vector")
                rendered = mirror.render(domain, str(request.get("episode_id", "")), q, gripper, obs_vector)
                overhead = rendered[0] if overhead is None else overhead
                wrist = rendered[1] if wrist is None else wrist
        except (ValueError, TypeError, OSError) as error:
            return self._error(request_id, ERR_BAD_REQUEST, str(error))
        try:
            chunk = runner.predict_chunk(overhead, wrist, np.array([*q, gripper], dtype=np.float32))
        except Exception as error:  # 추론 실패는 응답으로 알린다
            return self._error(request_id, ERR_INFERENCE, repr(error))
        if not np.isfinite(chunk).all():
            return self._error(request_id, ERR_INFERENCE, "non-finite action")
        chunk[:, 4] = np.clip(chunk[:, 4], 0.0, GRIPPER_MAX_M)
        return {
            "schema_version": SCHEMA_VERSION, "type": "act_infer_response", "request_id": request_id,
            "ok": True, "error_code": ERR_OK, "policy_version": self.policy_version,
            "model_backend": MODEL_BACKEND,
            "infer_latency_ms": round((time.perf_counter() - start) * 1000.0, 3),
            "chunk_size": chunk_size,
            "action_chunk": [[round(float(v), 5) for v in row] for row in chunk[:chunk_size]],
        }


def main() -> None:
    parser = argparse.ArgumentParser(description="PyTorch ACT 루프백 추론 서버")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--checkpoint", default=str(DEFAULT_CHECKPOINT))
    parser.add_argument("--device", choices=("cpu", "cuda"), default=DEFAULT_DEVICE)
    parser.add_argument("--no-tune", action="store_true", help="GC 유휴 수집·프로세스 우선순위 상향을 끈다")
    args = parser.parse_args()
    server = ACTInferenceServer(args.checkpoint, port=args.port, device=args.device, tune_process=not args.no_tune)
    port = server.start()
    print(f"ACT inference server 127.0.0.1:{port} policy={server.policy_version} "
          f"device={args.device} tuned={server.tune_process} priority_raised={server.priority_raised}", flush=True)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()


if __name__ == "__main__":
    main()
