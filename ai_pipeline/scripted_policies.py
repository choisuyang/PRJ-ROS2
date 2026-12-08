"""스크립트 정책: 특권 전문가(데모 수집)와 공정 비교용 비전 보정 Rule(IK) 베이스라인.

두 정책은 같은 키프레임 궤적을 쓴다. 차이는 목표 (x, y) 의 출처와 관절 편향 보상 여부다.
  전문가: 시뮬 참값 물체 위치 + 관절 편향 보상 (특권)
  Rule  : 오버헤드 RGB 색상 센트로이드 → 선형 픽셀→미터 (clean_sim 에서 보정), 편향 보상 없음
"""

from __future__ import annotations

import math

import numpy as np

from ai_pipeline.mujoco_omx_pack_env import (
    CONVEYOR_CENTER, CONVEYOR_TOP_Z, CUBE_NOMINAL_SIZE, GRIPPER_HOLD_CMD_M, GRIPPER_OPEN_M,
    GRIPPER_MAX_M, SAFE_POSE_Q_RAD, TRAY_CENTER, TRAY_Z, OMXPackEnv, DomainParams,
    OMX4DOFKinematics, OMXParams,
)

HOVER_Z = 0.290
LIFT_Z = 0.295
GRASP_Z = TRAY_Z + CUBE_NOMINAL_SIZE / 2
PLACE_Z = CONVEYOR_TOP_Z + CUBE_NOMINAL_SIZE / 2 + 0.006

_KIN = OMX4DOFKinematics(OMXParams(pedestal_height_m=0.180))


def solve(x: float, y: float, z: float) -> np.ndarray:
    """반경에 따라 연속적으로 변하는 하향 피치로 IK."""
    r = math.hypot(x, y)
    pitch = 60.0 - 300.0 * max(0.0, r - 0.25)
    for extra in range(0, 40, 2):
        sol = _KIN.solve_ik((x, y, z), math.radians(pitch - extra))
        if sol.reachable:
            return np.array(sol.q)
    raise ValueError(f"unreachable target ({x:.3f}, {y:.3f}, {z:.3f})")


def _ramp(n: int) -> np.ndarray:
    """사다리꼴 속도 프로파일 (가감속 각 20%)."""
    t = np.linspace(0, 1, n + 1)[1:]
    a = 0.2
    v = 1.0 / (1.0 - a)
    return np.where(t < a, 0.5 * v * t * t / a,
                    np.where(t <= 1 - a, 0.5 * v * a + v * (t - a), 1.0 - 0.5 * v * (1 - t) ** 2 / a))


def _joint_segment(q0, q1, g0, g1, n):
    return [np.append(q0 + s * (q1 - q0), g0 + s * (g1 - g0)) for s in _ramp(n)]


def _cartesian_segment(p0, p1, g, n):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    return [np.append(solve(*(p0 + s * (p1 - p0))), g) for s in _ramp(n)]


def pick_place_trajectory(x: float, y: float, start: np.ndarray | None = None, *, approach_steps: int = 20) -> list[np.ndarray]:
    """20Hz [q1..q4, gripper] 목표열. start 는 [q1..q4, g] (기본 SAFE_POSE)."""
    if start is None:
        start = np.append(SAFE_POSE_Q_RAD, GRIPPER_OPEN_M)
    safe = np.array(SAFE_POSE_Q_RAD)
    cx, cy = CONVEYOR_CENTER
    hover, grasp, lift = solve(x, y, HOVER_Z), solve(x, y, GRASP_Z), solve(x, y, LIFT_Z)
    chover, place = solve(cx, cy, LIFT_Z), solve(cx, cy, PLACE_Z)
    o, h = GRIPPER_MAX_M, GRIPPER_HOLD_CMD_M
    traj = _joint_segment(start[:4], hover, start[4], o, approach_steps)
    traj += _cartesian_segment((x, y, HOVER_Z), (x, y, GRASP_Z), o, 7)
    traj += _joint_segment(grasp, grasp, o, h, 6)
    traj += _cartesian_segment((x, y, GRASP_Z), (x, y, LIFT_Z), h, 5)
    traj += _joint_segment(lift, chover, h, h, 32)
    traj += _cartesian_segment((cx, cy, LIFT_Z), (cx, cy, PLACE_Z), h, 6)
    traj += _joint_segment(place, place, h, o, 5)
    traj += _cartesian_segment((cx, cy, PLACE_Z), (cx, cy, LIFT_Z), o, 4)
    traj += _joint_segment(chover, safe, o, GRIPPER_OPEN_M, 16)
    traj += [np.append(safe, GRIPPER_OPEN_M)] * 2
    return traj


def compensate(traj: list[np.ndarray], dp: DomainParams) -> list[np.ndarray]:
    """특권 보상: 실제 관절이 q_enc + bias 에 서므로 명령에서 bias 를 뺀다. SAFE_POSE 복귀 구간은 유지."""
    bias = np.append(dp.joint_bias, 0.0)
    safe = np.array(SAFE_POSE_Q_RAD)
    out = []
    for a in traj:
        # SAFE_POSE 근처에서는 보상을 서서히 끊어 FMS 홈 판정이 어긋나지 않게 한다.
        w = min(1.0, float(np.max(np.abs(a[:4] - safe))) / 0.4)
        out.append(a - w * bias)
    return out


class ExpertPolicy:
    """특권 상태 기반 궤적 재생. hil 복구 시에는 현재 자세에서 다시 계획한다."""

    def __init__(self, env: OMXPackEnv, *, start: np.ndarray | None = None, approach_steps: int = 20,
                 xy_noise: float = 0.0, rng: np.random.Generator | None = None) -> None:
        x, y = env.cube_pos[:2]
        if xy_noise and rng is not None:
            x += rng.normal(0, xy_noise)
            y += rng.normal(0, xy_noise)
        self.traj = compensate(pick_place_trajectory(float(x), float(y), start, approach_steps=approach_steps), env.dp)
        self.i = 0

    def act(self, obs=None) -> np.ndarray:
        a = self.traj[min(self.i, len(self.traj) - 1)]
        self.i += 1
        return a


# --------------------------------------------------------------------------- Rule 베이스라인

def red_centroid(image: np.ndarray) -> tuple[float, float] | None:
    """색상 우세(r - max(g,b)) 임계 센트로이드 (u, v). 물체가 안 보이면 None."""
    img = image.astype(np.float32)
    r, g, b = img[..., 0], img[..., 1], img[..., 2]
    score = r - np.maximum(g, b)
    mask = (score > 35.0) & (r > 50.0)
    if mask.sum() < 4:
        return None
    v, u = np.nonzero(mask)
    return float(u.mean()), float(v.mean())


def calibrate_pixel_to_metre(env: OMXPackEnv | None = None, samples: int = 120, seed: int = 123) -> np.ndarray:
    """clean_sim 렌더로 [x, y] = M @ [u, v, 1] 최소제곱 보정 (실기의 1회 외부 보정에 해당)."""
    own = env is None
    env = env or OMXPackEnv("clean_sim")
    rng = np.random.default_rng(seed)
    pixels, metres = [], []
    for i in range(samples):
        env.reset(seed=seed + i, perturbation=(rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05), 0.0))
        c = red_centroid(env.render_camera("overhead_cam", noise=False))
        if c is None:
            continue
        pixels.append((*c, 1.0))
        metres.append(env.cube_pos[:2])
    if own:
        env.close()
    matrix, *_ = np.linalg.lstsq(np.array(pixels), np.array(metres), rcond=None)
    return matrix.T


class VisionCompensatedRuleIKPolicy:
    """첫 프레임의 오버헤드 이미지로 (x, y) 를 추정해 해석 IK 궤적을 실행한다."""

    def __init__(self, calibration: np.ndarray) -> None:
        self.calibration = np.asarray(calibration)
        self.reset()

    def reset(self) -> None:
        self.traj: list[np.ndarray] = []
        self.i = 0
        self.estimate: tuple[float, float] | None = None

    def locate(self, overhead: np.ndarray) -> tuple[float, float]:
        c = red_centroid(overhead)
        if c is None:
            return TRAY_CENTER
        xy = self.calibration @ np.array([c[0], c[1], 1.0])
        return float(np.clip(xy[0], -0.07, 0.07)), float(np.clip(xy[1], 0.19, 0.31))

    def act(self, obs: dict) -> np.ndarray:
        if not self.traj:
            self.estimate = self.locate(obs["overhead"])
            self.traj = pick_place_trajectory(*self.estimate)
        a = self.traj[min(self.i, len(self.traj) - 1)]
        self.i += 1
        return a
