"""Stage 0 Gate 1 local IPC bridge latency benchmark (Python 3.12 asyncio loopback TCP).

Measures round-trip latency (RTT) for length-prefixed JSON framing over 127.0.0.1 with
TCP_NODELAY enabled — zero external packages beyond Python 3.12 stdlib + numpy.

Profiles:
1. `act_20hz`: 20Hz ACT policy observation -> 10-step action chunk response (600 RTTs)
2. `safety_100hz`: 100Hz low-level safety interpolator / heartbeat tick (1000 RTTs)

Pass criterion: p99 RTT < 5.0 ms for both profiles (PLAN.md total ACT budget: 35.0 ms).
Saves `ipc_benchmark_report.json` alongside this script.
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
import platform
import socket
import struct
import time
from typing import Any

import numpy as np

HEADER_STRUCT = struct.Struct("!I")
ACT_TOTAL_BUDGET_MS = 35.0
IPC_P99_TARGET_MS = 5.0


def _enable_tcp_nodelay(writer: asyncio.StreamWriter) -> None:
    sock = writer.get_extra_info("socket")
    if sock is not None:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)


async def send_frame(writer: asyncio.StreamWriter, payload: dict[str, Any]) -> int:
    raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    writer.write(HEADER_STRUCT.pack(len(raw)) + raw)
    await writer.drain()
    return 4 + len(raw)


async def recv_frame(reader: asyncio.StreamReader) -> tuple[dict[str, Any], int]:
    header = await reader.readexactly(HEADER_STRUCT.size)
    (length,) = HEADER_STRUCT.unpack(header)
    body = await reader.readexactly(length)
    return json.loads(body.decode("utf-8")), 4 + length


async def _handle_bridge_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
    _enable_tcp_nodelay(writer)
    try:
        while True:
            req, _ = await recv_frame(reader)
            profile = req["profile"]
            seq = req["seq"]
            if profile == "act_20hz":
                # Simulate returning a 10-step 5-DOF action chunk from isolated AI venv
                q = req["joint_positions"]
                chunk = [[round(q[j] + 0.002 * step, 5) for j in range(4)] + [0.048] for step in range(1, 11)]
                resp = {
                    "profile": profile,
                    "seq": seq,
                    "order_id": req["order_id"],
                    "episode_id": req["episode_id"],
                    "action_chunk": chunk,
                    "policy_version": "act_stage0_stub",
                    "server_ns": time.perf_counter_ns(),
                }
            else:
                # 100Hz safety interpolator velocity/torque clamp & watchdog echo
                resp = {
                    "profile": profile,
                    "seq": seq,
                    "clamped_cmd": req["target_q"],
                    "estop_latched": False,
                    "safe_pose_verified": False,
                    "server_ns": time.perf_counter_ns(),
                }
            await send_frame(writer, resp)
    except asyncio.IncompleteReadError:
        pass
    finally:
        writer.close()
        await writer.wait_closed()


async def run_profile(
    host: str,
    port: int,
    *,
    profile: str,
    target_hz: float,
    rounds: int,
    warmup: int = 25,
) -> dict[str, Any]:
    reader, writer = await asyncio.open_connection(host, port)
    _enable_tcp_nodelay(writer)

    rtts_ms: list[float] = []
    req_bytes_total = 0
    resp_bytes_total = 0
    period_sec = 1.0 / target_hz

    try:
        for i in range(-warmup, rounds):
            if profile == "act_20hz":
                payload = {
                    "profile": profile,
                    "seq": i,
                    "order_id": "ORD-BENCH-001",
                    "episode_id": "EP-BENCH-001-A1",
                    "joint_positions": [1.5708, 0.7064, -0.8639, 1.5189],
                    "joint_velocities": [0.01, -0.02, 0.015, 0.005],
                    "joint_efforts": [0.12, 0.45, 0.31, 0.09],
                    "gripper_width_m": 0.056,
                    "cameras": {
                        "overhead": {"stamp_ns": 1_796_646_700_000_000_000, "w": 640, "h": 480, "shm_slot": i % 8},
                        "wrist": {"stamp_ns": 1_796_646_700_000_500_000, "w": 640, "h": 480, "shm_slot": i % 8},
                    },
                    "client_ns": time.perf_counter_ns(),
                }
            else:
                payload = {
                    "profile": profile,
                    "seq": i,
                    "target_q": [1.5708, 0.7064, -0.8639, 1.5189, 0.048],
                    "max_vel_rad_s": 1.2,
                    "watchdog_seq": max(i, 0),
                    "client_ns": time.perf_counter_ns(),
                }

            t0 = time.perf_counter_ns()
            tx_n = await send_frame(writer, payload)
            resp, rx_n = await recv_frame(reader)
            t1 = time.perf_counter_ns()
            assert resp["seq"] == i, f"Sequence mismatch: expected {i}, got {resp['seq']}"

            if i >= 0:
                rtts_ms.append((t1 - t0) / 1_000_000.0)
                req_bytes_total += tx_n
                resp_bytes_total += rx_n

            # Light pacing check only for 1st few warmup steps; run full-rate back-to-back during measurement
            # so OS timer sleep resolution (~15.6ms on Windows) never pollutes pure IPC RTT measurement.
    finally:
        writer.close()
        await writer.wait_closed()

    arr = np.asarray(rtts_ms, dtype=np.float64)
    p99 = float(np.percentile(arr, 99))
    passed = p99 < IPC_P99_TARGET_MS
    return {
        "profile": profile,
        "target_hz": target_hz,
        "period_ms": round(period_sec * 1000.0, 2),
        "rounds": rounds,
        "avg_req_bytes": round(req_bytes_total / rounds, 1),
        "avg_resp_bytes": round(resp_bytes_total / rounds, 1),
        "rtt_mean_ms": round(float(np.mean(arr)), 4),
        "rtt_p50_ms": round(float(np.percentile(arr, 50)), 4),
        "rtt_p95_ms": round(float(np.percentile(arr, 95)), 4),
        "rtt_p99_ms": round(p99, 4),
        "rtt_max_ms": round(float(np.max(arr)), 4),
        "p99_target_ms": IPC_P99_TARGET_MS,
        "act_budget_ms": ACT_TOTAL_BUDGET_MS,
        "remaining_gpu_budget_ms": round(ACT_TOTAL_BUDGET_MS - p99, 4),
        "passed": passed,
    }


async def run_benchmark() -> dict[str, Any]:
    server = await asyncio.start_server(_handle_bridge_client, "127.0.0.1", 0)
    sock = server.sockets[0]
    host, port = sock.getsockname()[:2]

    async with server:
        act_res = await run_profile(host, port, profile="act_20hz", target_hz=20.0, rounds=600)
        safety_res = await run_profile(host, port, profile="safety_100hz", target_hz=100.0, rounds=1000)

    all_pass = act_res["passed"] and safety_res["passed"]
    return {
        "status": "PASS" if all_pass else "FAIL",
        "transport": "asyncio_loopback_tcp_length_prefixed_json",
        "tcp_nodelay": True,
        "platform": platform.platform(),
        "python_version": platform.python_version(),
        "profiles": {
            "act_20hz": act_res,
            "safety_100hz": safety_res,
        },
    }


def main() -> int:
    report = asyncio.run(run_benchmark())
    out_path = Path(__file__).resolve().parent / "ipc_benchmark_report.json"
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    print(f"[{report['status']}] Local TCP IPC Bridge Benchmark (TCP_NODELAY=True)")
    for name, r in report["profiles"].items():
        print(
            f"  - {name} ({r['rounds']} RTTs, {r['avg_req_bytes']}/{r['avg_resp_bytes']} B): "
            f"mean={r['rtt_mean_ms']:.4f} ms, p50={r['rtt_p50_ms']:.4f} ms, "
            f"p95={r['rtt_p95_ms']:.4f} ms, p99={r['rtt_p99_ms']:.4f} ms, max={r['rtt_max_ms']:.4f} ms "
            f"(target p99 < {r['p99_target_ms']} ms, GPU budget left={r['remaining_gpu_budget_ms']:.2f} ms)"
        )
    print(f"  - Report saved: {out_path}")
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
