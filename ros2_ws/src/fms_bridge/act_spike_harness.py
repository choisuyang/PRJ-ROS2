"""ACT 추론 지연 스파이크·타임아웃 주입 하네스 (PLAN §6.3.3 / ADR-007 §2, `P1-4`).

실제 `AsyncACTPolicyClient` + `SafetyInterpolator100Hz` 를 벽시계 20Hz 루프로 돌리면서, 루프백 TCP 모의 ACT
서버가 요청 `step_idx` 별로 지연(35~80ms 스파이크, >100ms 정지)이나 연결 단절을 주입한다. torch·mujoco 가
필요 없어 호스트 python 에서도 돈다. `tests/test_stage3_latency_failsafe.py` 와 `ai_pipeline.eval_kpi_benchmark`
(KPI 리포트 `spike_protection`)가 같은 함수를 쓴다.

측정 항목
  ① 블로킹: `step_20hz()` 호출 시간과 틱당 처리 시간(호출 + 100Hz 보간), 별도 스레드 20Hz 안전 하트비트 간격
  ② fail-safe: 유효 청크가 남은 동안은 앙상블 유지, 소진된 첫 틱에 `failsafe_triggered` + `policy_version="fallback"`
     + `SAFE_POSE` 목표
  ③ 100Hz 안전 보간: 10ms 서브스텝마다 관절 속도·가속도·`z_tcp`·`safety_violations`
"""

from __future__ import annotations

from pathlib import Path
import socket
import sys
import threading
import time
from typing import Any, Callable, Optional, Sequence

_THIS_DIR = Path(__file__).resolve().parent
_ROS2_SRC = _THIS_DIR.parent
if str(_ROS2_SRC) not in sys.path:
    sys.path.insert(0, str(_ROS2_SRC))

from omx_kinematics import SAFE_POSE_Q_RAD  # noqa: E402

from .act_async_client import (  # noqa: E402
    AsyncACTPolicyClient,
    _InProcessACTChunkGenerator,
    recv_ipc_json,
    send_ipc_json,
)
from .safety_interpolator_100hz import (  # noqa: E402
    DEFAULT_MAX_JOINT_ACC_RAD_S2,
    DEFAULT_MAX_JOINT_VEL_RAD_S,
    DEFAULT_MIN_TCP_Z_M,
    SafetyInterpolator100Hz,
)

CONTROL_DT_SEC = 0.05            # 20Hz
SUBSTEP_DT_SEC = 0.01            # 100Hz
SUBSTEPS = 5
BASE_INFER_DELAY_SEC = 0.012     # 평상시 모의 추론 시간
LATENCY_BUDGET_MS = 35.0
IPC_TIMEOUT_MS = 100.0
# 주입하는 가장 짧은 지연이 35ms 이므로, 제어 호출이 추론에 묶이면 반드시 이 값을 넘는다.
BLOCKING_THRESHOLD_MS = 20.0
HEARTBEAT_PERIOD_SEC = 0.05      # 안전 평면 20Hz (>= 10Hz)
HEARTBEAT_MAX_GAP_MS = 100.0     # 이보다 벌어지면 10Hz 미만
SAFE_POSE_TOL_RAD = 0.03
DISCONNECT = "disconnect"
POLICY_VERSION = "act_dr_finetune_dagger_v1"
OBS_VECTOR = (0.024, 0.262, 0.235, 0.15)

# step_idx -> 지연[s] 또는 DISCONNECT
SPIKE_35_80MS_SCHEDULE: dict[int, Any] = {18: 0.040, 30: 0.060, 44: 0.080, 45: 0.075, 60: 0.045}
TIMEOUT_STALL_SCHEDULE: dict[int, Any] = {26: 1.000}
DISCONNECT_SCHEDULE: dict[int, Any] = {26: DISCONNECT}


class SpikyActServer:
    """`INTERFACES.md` §6 모의 ACT 서버. 요청의 step_idx 에 따라 지연하거나 연결을 끊는다.

    접속을 한 스레드에서 차례로 처리하므로, 정지(stall) 중에는 재접속한 요청도 응답을 받지 못한다(멈춘 서버).
    """

    def __init__(self, schedule: dict[int, Any], *, base_delay_sec: float = BASE_INFER_DELAY_SEC) -> None:
        self.schedule = dict(schedule)
        self.base_delay_sec = base_delay_sec
        self.requests_seen = 0
        self.injected: list[dict[str, Any]] = []
        self._fired: set[int] = set()
        self._reference = _InProcessACTChunkGenerator()
        self._stop = threading.Event()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.bind(("127.0.0.1", 0))
        self._sock.listen(8)
        self._sock.settimeout(0.05)
        self.port = self._sock.getsockname()[1]
        self._thread = threading.Thread(target=self._serve, name="spiky-act-server", daemon=True)
        self._thread.start()

    def _serve(self) -> None:
        while not self._stop.is_set():
            try:
                connection, _ = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            connection.settimeout(0.2)
            try:
                while not self._stop.is_set():
                    request = recv_ipc_json(connection)
                    self.requests_seen += 1
                    step = int(request["step_idx"])
                    action = self.schedule.get(step) if step not in self._fired else None
                    started = time.perf_counter()
                    if action == DISCONNECT:
                        self._fired.add(step)
                        self.injected.append({"step_idx": step, "kind": DISCONNECT})
                        connection.close()
                        self._sock.close()
                        return
                    delay = float(action) if action is not None else self.base_delay_sec
                    if action is not None:
                        self._fired.add(step)
                        self.injected.append({"step_idx": step, "kind": "delay", "delay_ms": round(delay * 1000.0, 1)})
                    time.sleep(delay)
                    size = int(request.get("chunk_size", 10))
                    chunk, _ = self._reference.predict_chunk(
                        episode_id=str(request["episode_id"]), step_idx=step,
                        obs_vector=request["obs_vector"], chunk_size=size)
                    send_ipc_json(connection, {
                        "schema_version": "1.2", "type": "act_infer_response", "request_id": request["request_id"],
                        "ok": True, "error_code": 0, "policy_version": POLICY_VERSION,
                        "model_backend": "pytorch_act_cvae_transformer",
                        "infer_latency_ms": round((time.perf_counter() - started) * 1000.0, 3),
                        "chunk_size": size, "action_chunk": chunk,
                    })
            except Exception:
                pass
            finally:
                try:
                    connection.close()
                except OSError:
                    pass

    def close(self) -> None:
        self._stop.set()
        try:
            self._sock.close()
        except OSError:
            pass
        self._thread.join(timeout=2.0)


class _Heartbeat:
    """안전 평면 하트비트를 흉내 내는 독립 20Hz 스레드. 발행 시각만 기록한다."""

    def __init__(self, period_sec: float = HEARTBEAT_PERIOD_SEC) -> None:
        self.period_sec = period_sec
        self.stamps: list[float] = []
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="safety-heartbeat", daemon=True)

    def _run(self) -> None:
        next_beat = time.perf_counter()
        while not self._stop.is_set():
            self.stamps.append(time.perf_counter())
            next_beat += self.period_sec
            self._stop.wait(max(0.0, next_beat - time.perf_counter()))

    def __enter__(self) -> "_Heartbeat":
        self._thread.start()
        return self

    def __exit__(self, *_: Any) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)

    def gaps_ms(self) -> list[float]:
        return [(b - a) * 1000.0 for a, b in zip(self.stamps, self.stamps[1:])]


def step_100hz_audited(interpolator: SafetyInterpolator100Hz, q: Sequence[float], q_vel: Sequence[float],
                       gripper_m: float, gripper_vel: float, target: Sequence[float],
                       trace: Optional[list[dict[str, Any]]] = None):
    """20Hz 한 틱을 운영 호출(`step_20hz_to_100hz`, 5 서브스텝) 그대로 실행하고, 같은 입력을 10ms 서브스텝
    단위로 다시 풀어 속도·가속도·z_tcp 를 기록한다. 두 경로의 최종 상태가 다르면 예외."""
    result = interpolator.step_20hz_to_100hz(
        cur_q=q, cur_q_vel=q_vel, cur_gripper_m=gripper_m, cur_gripper_vel=gripper_vel,
        target_action=target, dt_20hz=CONTROL_DT_SEC)
    if trace is not None:
        shadow = SafetyInterpolator100Hz(
            interpolator.kin, max_joint_vel_rad_s=interpolator.max_joint_vel_rad_s,
            max_joint_acc_rad_s2=interpolator.max_joint_acc_rad_s2,
            max_gripper_vel_m_s=interpolator.max_gripper_vel_m_s, min_tcp_z_m=interpolator.min_tcp_z_m, substeps=1)
        # 운영 경로는 틱 시작에 목표를 한 번만 정제한다. 서브스텝 재생도 같은 정제 목표를 쓴다.
        target_q, target_g, _ = interpolator.sanitize_and_clamp_target(target, q, gripper_m)
        sq, sv, sg, sgv = list(q), list(q_vel), float(gripper_m), float(gripper_vel)
        for _ in range(SUBSTEPS):
            stops = shadow.boundary_stop_count
            sub = shadow.step_20hz_to_100hz(
                cur_q=sq, cur_q_vel=sv, cur_gripper_m=sg, cur_gripper_vel=sgv,
                target_action=[*target_q, target_g], dt_20hz=SUBSTEP_DT_SEC)
            acc = [(b - a) / SUBSTEP_DT_SEC for a, b in zip(sv, sub.q_vel)]
            trace.append({"q": list(sub.q), "q_vel": list(sub.q_vel), "q_acc": acc, "z_tcp": sub.tcp_xyz_local[2],
                          "boundary_stop": shadow.boundary_stop_count > stops})
            sq, sv, sg, sgv = sub.q, sub.q_vel, sub.gripper_m, sub.gripper_vel
        if max(abs(a - b) for a, b in zip(sq, result.q)) > 1e-9 or shadow.safety_violations:
            raise AssertionError("100Hz 서브스텝 재생이 운영 보간 결과와 다릅니다")
    return result


def run_spike_scenario(schedule: dict[int, Any], *, ticks: int = 110, strict_ipc_only: bool = True,
                       name: str = "", clock: Callable[[], float] = time.perf_counter) -> dict[str, Any]:
    """주입 일정대로 20Hz 실시간 루프를 돌려 블로킹·fail-safe·안전 보간 지표를 돌려준다."""
    server = SpikyActServer(schedule)
    client = AsyncACTPolicyClient(server_addr=("127.0.0.1", server.port), strict_ipc_only=strict_ipc_only)
    interpolator = SafetyInterpolator100Hz()
    q, q_vel, gripper, gripper_vel = list(SAFE_POSE_Q_RAD), [0.0] * 4, 0.056, 0.0
    rows: list[dict[str, Any]] = []
    trace: list[dict[str, Any]] = []
    safe_target = list(SAFE_POSE_Q_RAD)
    try:
        with _Heartbeat() as heartbeat:
            # 첫 청크가 도착한 뒤부터 측정한다(접속·첫 응답 전에는 SAFE_POSE 에서 대기).
            deadline = clock() + 2.0
            while not client._chunk_buffer and clock() < deadline:
                client.step_20hz(episode_id=f"EP-SPIKE-{name}", step_idx=0, domain="degraded_real_sim", q_rad=q,
                                 q_vel_rad_s=q_vel, gripper_m=gripper, obs_vector=OBS_VECTOR)
                time.sleep(CONTROL_DT_SEC)
            if not client._chunk_buffer:
                raise RuntimeError("모의 ACT 서버에서 첫 청크를 받지 못했습니다")
            loop_start = clock()
            for step in range(ticks):
                tick_due = loop_start + step * CONTROL_DT_SEC
                time.sleep(max(0.0, tick_due - clock()))
                started = clock()
                out = client.step_20hz(episode_id=f"EP-SPIKE-{name}", step_idx=step, domain="degraded_real_sim",
                                       q_rad=q, q_vel_rad_s=q_vel, gripper_m=gripper, obs_vector=OBS_VECTOR)
                call_ms = (clock() - started) * 1000.0
                result = step_100hz_audited(interpolator, q, q_vel, gripper, gripper_vel, out.action_5d, trace)
                q, q_vel, gripper, gripper_vel = result.q, result.q_vel, result.gripper_m, result.gripper_vel
                rows.append({
                    "step_idx": step, "call_ms": call_ms, "late_ms": (started - tick_due) * 1000.0,
                    "tick_ms": (clock() - started) * 1000.0,
                    "failsafe_triggered": out.failsafe_triggered, "policy_version": out.policy_version,
                    "ipc_connected": out.ipc_connected, "infer_latency_ms": out.infer_latency_ms,
                    "target_is_safe_pose": list(out.action_5d[:4]) == safe_target,
                    "home_err_rad": max(abs(a - b) for a, b in zip(q, SAFE_POSE_Q_RAD)),
                })
            gaps = heartbeat.gaps_ms()
    finally:
        client.close()
        server.close()

    fallback_ticks = [r["step_idx"] for r in rows if r["policy_version"] == "fallback"]
    failsafe_ticks = [r["step_idx"] for r in rows if r["failsafe_triggered"]]
    # 블로킹 = 틱 안에서 쓴 시간(step_20hz 호출, 또는 호출+100Hz 보간 전체)이 임계를 넘은 틱. 추론을 기다리면
    # 여기에 잡힌다. 틱 시작 지연(late_ms)은 OS 의 sleep 지터도 섞이므로 참고값으로만 남긴다.
    blocking = [r["step_idx"] for r in rows
                if r["call_ms"] >= BLOCKING_THRESHOLD_MS or r["tick_ms"] >= BLOCKING_THRESHOLD_MS]
    observed = [r["infer_latency_ms"] for r in rows]
    return {
        "name": name, "strict_ipc_only": strict_ipc_only, "ticks": ticks, "injected": server.injected,
        "max_injected_delay_ms": max((i.get("delay_ms", 0.0) for i in server.injected), default=0.0),
        "observed_max_infer_latency_ms": round(max(observed), 3),
        "ticks_over_budget_35ms": sum(v > LATENCY_BUDGET_MS for v in observed),
        "client_timeout_count": client.timeout_count,
        # ① 블로킹
        "step_call_max_ms": round(max(r["call_ms"] for r in rows), 3),
        "tick_work_max_ms": round(max(r["tick_ms"] for r in rows), 3),
        "tick_start_late_max_ms": round(max(r["late_ms"] for r in rows), 3),
        "control_loop_blocking_events": len(blocking),
        "heartbeat_count": len(gaps) + 1,
        "heartbeat_max_gap_ms": round(max(gaps), 3),
        "heartbeat_blocking_events": sum(g > HEARTBEAT_MAX_GAP_MS for g in gaps),
        # ② fail-safe
        "fallback_ticks": len(fallback_ticks),
        "first_fallback_step": fallback_ticks[0] if fallback_ticks else None,
        "failsafe_ticks": len(failsafe_ticks),
        "first_failsafe_step": failsafe_ticks[0] if failsafe_ticks else None,
        "fallback_ticks_without_failsafe": sum(1 for r in rows
                                               if r["policy_version"] == "fallback" and not r["failsafe_triggered"]),
        "failsafe_targets_all_safe_pose": all(r["target_is_safe_pose"] for r in rows if r["failsafe_triggered"]),
        "final_policy_version": rows[-1]["policy_version"],
        "final_home_err_rad": round(rows[-1]["home_err_rad"], 5),
        "max_home_err_rad": round(max(r["home_err_rad"] for r in rows), 5),
        # ③ 100Hz 안전 보간 (10ms 서브스텝 전수)
        "substeps_audited": len(trace),
        "max_joint_vel_rad_s": round(max(abs(v) for t in trace for v in t["q_vel"]), 4),
        "max_joint_acc_rad_s2": round(max(abs(a) for t in trace for a in t["q_acc"]), 4),
        "min_z_tcp_m": round(min(t["z_tcp"] for t in trace), 4),
        "boundary_stop_substeps": sum(t["boundary_stop"] for t in trace),
        "safety_violations": interpolator.safety_violations,
        "safety_clamp_count": interpolator.safety_clamp_count,
        "limits": {"max_joint_vel_rad_s": DEFAULT_MAX_JOINT_VEL_RAD_S,
                   "max_joint_acc_rad_s2": DEFAULT_MAX_JOINT_ACC_RAD_S2, "min_z_tcp_m": DEFAULT_MIN_TCP_Z_M,
                   "blocking_threshold_ms": BLOCKING_THRESHOLD_MS, "heartbeat_max_gap_ms": HEARTBEAT_MAX_GAP_MS,
                   "ipc_timeout_ms": IPC_TIMEOUT_MS},
        "rows": [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()} for r in rows],
    }


def run_all_spike_scenarios() -> dict[str, dict[str, Any]]:
    """KPI 리포트용 3종: 35~80ms 스파이크, >100ms 정지 후 복구, 연결 단절. 각각 새 인터프리터에서 돈다."""
    return {name: run_spike_scenario_isolated(name) for name in ("spike_35_80ms", "timeout_gt_100ms", "disconnect")}


SCHEDULES = {"spike_35_80ms": SPIKE_35_80MS_SCHEDULE, "timeout_gt_100ms": TIMEOUT_STALL_SCHEDULE,
             "disconnect": DISCONNECT_SCHEDULE}


def run_spike_scenario_isolated(scenario: str, *, strict_ipc_only: bool = True) -> dict[str, Any]:
    """시나리오를 새 인터프리터에서 돌린다. 벽시계 측정이라, 같은 프로세스에 남은 다른 스레드(테스트 스위트의
    서버·브라우저 구동 스레드 등)가 GIL 을 나눠 쓰면 추론과 무관한 지연이 섞이기 때문이다."""
    import json
    import subprocess

    command = [sys.executable, "-m", "fms_bridge.act_spike_harness", scenario]
    if not strict_ipc_only:
        command.append("--non-strict")
    done = subprocess.run(command, cwd=_ROS2_SRC, capture_output=True, text=True, encoding="utf-8", timeout=120)
    if done.returncode != 0:
        raise RuntimeError(f"스파이크 시나리오 실행 실패: {done.stderr[-2000:]}")
    return json.loads(done.stdout)


def _main() -> None:
    import argparse
    import json

    parser = argparse.ArgumentParser(description="ACT 지연 스파이크 주입 시나리오 1개를 실행해 JSON 으로 출력")
    parser.add_argument("scenario", choices=sorted(SCHEDULES))
    parser.add_argument("--non-strict", action="store_true")
    args = parser.parse_args()
    result = run_spike_scenario(SCHEDULES[args.scenario], strict_ipc_only=not args.non_strict, name=args.scenario)
    sys.stdout.write(json.dumps(result, ensure_ascii=True))


if __name__ == "__main__":
    _main()
