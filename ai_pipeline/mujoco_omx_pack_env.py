"""OMX 4-DOF 패킹 MuJoCo 접촉 물리 환경 (omx_pack base frame, floor z=0).

기하는 `ros2_ws/src/omx_kinematics/kinematics.py` 의 OMXParams 를 그대로 읽어 MJCF 를 만든다.
도메인 3종:
  clean_sim          공칭 마찰·카메라·조명, 관절 편향 0
  domain_randomized  에피소드마다 물성·조명·카메라·관절 영점·지연 무작위
  degraded_real_sim  ADR-006 가상 실기: 고정 카메라 외부편향 ~1.12cm, 색온도/노이즈, 관절 처짐·백래시,
                     제어 지연 1틱, 마찰 저하, 도킹 잔류 오차

관절 편향 모델: 명령/엔코더 좌표 q_enc 에 대해 실제 관절은 q_enc + joint_bias 에 선다.
정책이 보는 proprio 는 q_enc (편향은 엔코더로 관측되지 않음).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field, asdict
import math
from pathlib import Path
import sys

import mujoco
import numpy as np

_ROS2_SRC = Path(__file__).resolve().parents[1] / "ros2_ws" / "src"
if str(_ROS2_SRC) not in sys.path:
    sys.path.insert(0, str(_ROS2_SRC))

from omx_kinematics.kinematics import OMX4DOFKinematics, OMXParams, SAFE_POSE_Q_RAD  # noqa: E402
from fms_bridge.safety_interpolator_100hz import SafetyInterpolator100Hz  # noqa: E402

DOMAINS = ("clean_sim", "domain_randomized", "degraded_real_sim")
IMG_SIZE = 64
CONTROL_DT = 0.05
PHYSICS_DT = 0.002
GRIPPER_OPEN_M = 0.056
GRIPPER_MAX_M = 0.058
GRIPPER_HOLD_CMD_M = 0.030

TRAY_CENTER = (0.0, 0.25)       # INTERFACES §1.3: 팔 +X 는 패킹-컨베이어 축 대비 90° 장착
TRAY_Z = 0.22
CONVEYOR_CENTER = (0.0, -0.24)
CONVEYOR_TOP_Z = 0.20
CONVEYOR_HALF = 0.060
LIFT_SUCCESS_Z = TRAY_Z + 0.04
CUBE_NOMINAL_SIZE = 0.038
OVERHEAD_POS = (0.0, 0.25, 0.60)
OVERHEAD_FOVY = 34.0
MAX_EPISODE_STEPS = 130

# PLAN §6.3.1 / ADR-007 §4: 상호 배타적 3구간 사각 링(Disjoint Annular Box).
# r_xy = max(|dx|, |dy|) 가 (inner, outer] 에 들고 |dyaw| <= yaw. A 만 inner 를 포함한다(0 <= r_xy <= 10mm).
# 값: (r_xy 안쪽 반폭 [m] (제외), r_xy 바깥 반폭 [m] (포함), dyaw 반폭 [deg])
BUCKETS = {
    "A_1cm_5deg": (0.0, 0.010, 5.0),
    "B_3cm_10deg": (0.010, 0.030, 10.0),
    "C_4cm_15deg": (0.030, 0.040, 15.0),
}
UNSTRUCTURED_BUCKETS = ("B_3cm_10deg", "C_4cm_15deg")


@dataclass
class DomainParams:
    joint_bias: tuple = (0.0, 0.0, 0.0, 0.0)
    action_delay_ticks: int = 0
    friction: float = 1.2
    cube_size: float = CUBE_NOMINAL_SIZE
    cube_mass: float = 0.055
    cube_rgb: tuple = (0.85, 0.18, 0.12)
    tray_rgb: tuple = (0.42, 0.43, 0.45)
    cam_offset: tuple = (0.0, 0.0, 0.0)       # overhead 외부 파라미터 편향 [m]
    cam_tilt_deg: tuple = (0.0, 0.0)          # roll(x), pitch(y)
    fovy_delta: float = 0.0
    wrist_offset: tuple = (0.0, 0.0, 0.0)
    light_diffuse: float = 0.6
    light_pos_xy: tuple = (-0.15, 0.1)
    ambient: float = 0.35
    color_gain: tuple = (1.0, 1.0, 1.0)       # 색온도
    pixel_noise: float = 0.0                  # 8bit 표준편차
    dock_offset: tuple = (0.0, 0.0)           # 트레이+물체 공통 도킹 잔류 오차
    gain_scale: float = 1.0

    def as_dict(self) -> dict:
        return asdict(self)


def sample_domain(domain: str, rng: np.random.Generator) -> DomainParams:
    if domain == "clean_sim":
        return DomainParams()
    u = rng.uniform
    if domain == "domain_randomized":
        offset = rng.normal(size=3)
        offset *= u(0.0, 0.012) / (np.linalg.norm(offset) + 1e-9)
        offset[2] *= 0.5
        return DomainParams(
            joint_bias=(u(-0.014, 0.014), u(-0.032, 0.036), u(-0.028, 0.032), u(-0.015, 0.015)),
            action_delay_ticks=int(rng.integers(0, 2)),
            friction=u(0.6, 1.4),
            cube_size=u(0.036, 0.040),
            cube_mass=u(0.045, 0.065),
            cube_rgb=(u(0.65, 1.0), u(0.05, 0.32), u(0.03, 0.26)),
            tray_rgb=tuple(u(0.30, 0.55) + u(-0.04, 0.04) for _ in range(3)),
            cam_offset=tuple(float(v) for v in offset),
            cam_tilt_deg=(u(-0.8, 0.8), u(-0.8, 0.8)),
            fovy_delta=u(-0.8, 0.8),
            wrist_offset=(u(-0.004, 0.004), u(-0.004, 0.004), u(-0.004, 0.004)),
            light_diffuse=u(0.35, 0.85),
            light_pos_xy=(u(-0.4, 0.4), u(-0.3, 0.5)),
            ambient=u(0.22, 0.50),
            color_gain=(u(0.85, 1.12), u(0.88, 1.08), u(0.82, 1.12)),
            pixel_noise=u(0.0, 7.0),
            dock_offset=(u(-0.010, 0.010), u(-0.010, 0.010)),
            gain_scale=u(0.8, 1.2),
        )
    if domain == "degraded_real_sim":
        return DomainParams(
            joint_bias=(0.0, 0.024, 0.018, 0.0),           # joint2/3 처짐·백래시
            action_delay_ticks=1,
            friction=0.70,
            cube_size=u(0.037, 0.039),
            cube_mass=u(0.052, 0.062),
            cube_rgb=(0.80, 0.22, 0.14),
            cam_offset=(-0.0100, 0.0050, 0.0),          # |1.12 cm| < ID:90 차단 임계 1.5 cm
            light_diffuse=0.50,
            light_pos_xy=(-0.30, -0.20),
            ambient=0.28,
            color_gain=(1.10, 0.97, 0.80),              # 따뜻한 색온도
            pixel_noise=6.0,
            dock_offset=(u(-0.007, 0.007), u(-0.007, 0.007)),
            gain_scale=0.85,
        )
    raise ValueError(f"unknown domain: {domain!r}")


def sample_perturbation(rng: np.random.Generator, half_m: float, yaw_deg: float,
                        inner_half_m: float = 0.0) -> tuple[float, float, float]:
    """[-half, +half]^2 균등 (dx, dy) 와 U(-yaw, +yaw) 회전.

    inner_half_m > 0 이면 안쪽 정사각형 [-inner, +inner]^2 를 뺀 사각 링에서 균등하게 뽑는다(기각 샘플링이라
    링 위 밀도가 균일하다). inner_half_m = 0 이면 난수 소비 순서가 기존과 같아 고정 시드 데이터가 재현된다.
    """
    while True:
        dx, dy = float(rng.uniform(-half_m, half_m)), float(rng.uniform(-half_m, half_m))
        if inner_half_m <= 0.0 or max(abs(dx), abs(dy)) > inner_half_m:
            break
    return dx, dy, float(math.radians(rng.uniform(-yaw_deg, yaw_deg)))


def sample_bucket_perturbation(rng: np.random.Generator, bucket: str) -> tuple[float, float, float]:
    """공식 버킷(BUCKETS)의 비중첩 사각 링에서 초기 외란 (dx [m], dy [m], dyaw [rad]) 을 뽑는다."""
    inner, outer, yaw = BUCKETS[bucket]
    return sample_perturbation(rng, outer, yaw, inner)


def chebyshev_radius_mm(dx_m: float, dy_m: float) -> float:
    """r_xy = max(|dx|, |dy|) [mm]."""
    return max(abs(dx_m), abs(dy_m)) * 1000.0


def bucket_of(dx_m: float, dy_m: float, dyaw_rad: float) -> str | None:
    """외란이 속하는 r_xy 구간의 버킷. 어느 구간에도 없거나 그 구간의 yaw 한계를 넘으면 None."""
    r = max(abs(dx_m), abs(dy_m))
    for name, (inner, outer, yaw) in BUCKETS.items():
        if (inner < r or inner == 0.0) and r <= outer:
            return name if abs(math.degrees(dyaw_rad)) <= yaw else None
    return None


def build_mjcf(p: OMXParams | None = None) -> str:
    p = p or OMXParams()
    tx, ty = TRAY_CENTER
    cx, cy = CONVEYOR_CENTER
    rim = "".join(
        f'<geom name="rim{i}" type="box" pos="{x} {y} {TRAY_Z + 0.004}" size="{sx} {sy} 0.004" rgba="0.2 0.2 0.22 1"/>'
        for i, (x, y, sx, sy) in enumerate((
            (0.098, 0, 0.003, 0.083), (-0.098, 0, 0.003, 0.083), (0, 0.083, 0.101, 0.003), (0, -0.083, 0.101, 0.003)))
    )
    # 손가락: 중심 x 는 TCP 기준 -4mm ~ 길이 36mm (끝단이 TCP 앞 14mm)
    fingers = "".join(
        f"""<body name="finger_{n}" pos="{p.link4_tcp_m - 0.004} 0 0">
              <joint name="finger_{n}" type="slide" axis="0 {s} 0" range="0 {GRIPPER_MAX_M / 2}" damping="4" armature="0.002"/>
              <geom name="pad_{n}" type="box" pos="0 {s * 0.003} 0" size="0.018 0.003 0.009" rgba="0.9 0.9 0.92 1"
                    mass="0.015" condim="4" friction="1.2 0.02 0.0002" solref="0.006 1" solimp="0.95 0.99 0.001"/>
            </body>"""
        for n, s in (("l", 1), ("r", -1))
    )
    link = 'type="capsule" size="0.012" contype="0" conaffinity="0" rgba="0.12 0.12 0.14 1"'
    actuators = "".join(
        f'<position name="a{i}" joint="joint{i}" kp="120" kv="5" forcerange="-10 10"/>' for i in range(1, 5)
    ) + "".join(f'<position name="a_{n}" joint="finger_{n}" kp="500" kv="6" forcerange="-4 4"/>' for n in ("l", "r"))
    return f"""
<mujoco model="omx_pack">
  <compiler angle="radian"/>
  <option timestep="{PHYSICS_DT}" integrator="implicitfast" cone="elliptic" impratio="8"/>
  <visual>
    <global offwidth="256" offheight="256"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.2 0.2 0.2" specular="0 0 0"/>
    <quality shadowsize="1024" offsamples="2"/>
    <map znear="0.01"/>
  </visual>
  <worldbody>
    <light name="key" pos="-0.15 0.1 1.0" dir="0 0 -1" diffuse="0.6 0.6 0.6" specular="0 0 0" directional="false"/>
    <geom name="floor" type="plane" size="1 1 0.05" rgba="0.16 0.17 0.19 1"/>
    <geom name="pedestal" type="box" pos="0 0 {p.pedestal_height_m / 2}" size="0.045 0.045 {p.pedestal_height_m / 2}" rgba="0.3 0.33 0.38 1"/>
    <body name="tray" pos="{tx} {ty} 0">
      <geom name="tray_floor" type="box" pos="0 0 {TRAY_Z - 0.005}" size="0.101 0.086 0.005" rgba="0.42 0.43 0.45 1" friction="0.8 0.01 0.0001"/>
      {rim}
    </body>
    <geom name="conveyor" type="box" pos="{cx} {cy} {CONVEYOR_TOP_Z - 0.01}" size="0.075 0.085 0.01" rgba="0.10 0.30 0.18 1" friction="1.0 0.01 0.0001"/>
    <camera name="overhead_cam" pos="{OVERHEAD_POS[0]} {OVERHEAD_POS[1]} {OVERHEAD_POS[2]}" xyaxes="1 0 0 0 1 0" fovy="{OVERHEAD_FOVY}"/>
    <body name="link1" pos="0 0 {p.pedestal_height_m}" gravcomp="1">
      <joint name="joint1" type="hinge" axis="0 0 1" range="{p.q_min[0]} {p.q_max[0]}" damping="0.4" armature="0.01"/>
      <geom {link} fromto="0 0 0 0 0 {p.base_to_shoulder_z_m}" mass="0.1"/>
      <body name="link2" pos="0 0 {p.base_to_shoulder_z_m}" gravcomp="1">
        <joint name="joint2" type="hinge" axis="0 1 0" range="{p.q_min[1]} {p.q_max[1]}" damping="0.4" armature="0.01"/>
        <geom {link} fromto="0 0 0 {p.link2_x_m} 0 {p.link2_z_m}" mass="0.1"/>
        <body name="link3" pos="{p.link2_x_m} 0 {p.link2_z_m}" gravcomp="1">
          <joint name="joint3" type="hinge" axis="0 1 0" range="{p.q_min[2]} {p.q_max[2]}" damping="0.3" armature="0.01"/>
          <geom {link} fromto="0 0 0 {p.link3_m} 0 0" mass="0.08"/>
          <body name="link4" pos="{p.link3_m} 0 0" gravcomp="1">
            <joint name="joint4" type="hinge" axis="0 1 0" range="{p.q_min[3]} {p.q_max[3]}" damping="0.3" armature="0.01"/>
            <geom type="capsule" size="0.010" contype="0" conaffinity="0" rgba="0.12 0.12 0.14 1" fromto="0 0 0 0.070 0 0" mass="0.05"/>
            <geom name="palm" type="box" pos="0.078 0 0" size="0.008 0.036 0.011" contype="0" conaffinity="0" rgba="0.2 0.2 0.24 1" mass="0.02"/>
            <site name="tcp" pos="{p.link4_tcp_m} 0 0" size="0.002" rgba="0 0 0 0"/>
            <camera name="wrist_cam" pos="0.035 0 0.075" xyaxes="0 -1 0 0.62 0 0.785" fovy="58"/>
            {fingers}
          </body>
        </body>
      </body>
    </body>
    <body name="cube" pos="{tx} {ty} {TRAY_Z + CUBE_NOMINAL_SIZE / 2}">
      <freejoint name="cube_free"/>
      <geom name="cube" type="box" size="{CUBE_NOMINAL_SIZE / 2} {CUBE_NOMINAL_SIZE / 2} {CUBE_NOMINAL_SIZE / 2}"
            mass="0.055" rgba="0.85 0.18 0.12 1" condim="4" friction="1.2 0.02 0.0002" solref="0.006 1" solimp="0.95 0.99 0.001"/>
    </body>
  </worldbody>
  <equality><joint joint1="finger_l" joint2="finger_r" solref="0.004 1"/></equality>
  <actuator>{actuators}</actuator>
</mujoco>
"""


class OMXPackEnv:
    """20Hz 정책 인터페이스. 명령은 프로젝트의 100Hz 안전 래퍼를 통과한 뒤 물리에 들어간다."""

    def __init__(self, domain: str = "clean_sim", *, render: bool = True, image_size: int = IMG_SIZE) -> None:
        if domain not in DOMAINS:
            raise ValueError(f"unknown domain: {domain!r}")
        self.domain = domain
        self.image_size = image_size
        self.params = OMXParams(pedestal_height_m=0.180)
        self.kin = OMX4DOFKinematics(self.params)
        self.model = mujoco.MjModel.from_xml_string(build_mjcf(self.params))
        self.data = mujoco.MjData(self.model)
        self.safety = SafetyInterpolator100Hz(kinematics=self.kin)
        self._renderer = mujoco.Renderer(self.model, image_size, image_size) if render else None

        m = self.model
        name = lambda kind, n: mujoco.mj_name2id(m, kind, n)
        geom = mujoco.mjtObj.mjOBJ_GEOM
        self._g_cube = name(geom, "cube")
        self._g_pads = (name(geom, "pad_l"), name(geom, "pad_r"))
        self._g_tray = name(geom, "tray_floor")
        self._b_cube = name(mujoco.mjtObj.mjOBJ_BODY, "cube")
        self._b_tray = name(mujoco.mjtObj.mjOBJ_BODY, "tray")
        self._c_over = name(mujoco.mjtObj.mjOBJ_CAMERA, "overhead_cam")
        self._c_wrist = name(mujoco.mjtObj.mjOBJ_CAMERA, "wrist_cam")
        self._s_tcp = name(mujoco.mjtObj.mjOBJ_SITE, "tcp")
        joint = mujoco.mjtObj.mjOBJ_JOINT
        self._qadr = [m.jnt_qposadr[name(joint, f"joint{i}")] for i in range(1, 5)]
        self._fadr = [m.jnt_qposadr[name(joint, f"finger_{n}")] for n in ("l", "r")]
        self._cube_adr = m.jnt_qposadr[name(joint, "cube_free")]
        self._base_cam_quat = m.cam_quat[self._c_over].copy()
        self._base_wrist_pos = m.cam_pos[self._c_wrist].copy()
        self._base_gain = m.actuator_gainprm[:4, 0].copy()
        self._base_bias = m.actuator_biasprm[:4, 1].copy()
        self.dp = DomainParams()
        self._noise_rng = np.random.default_rng(0)
        self.reset(seed=0)

    # ------------------------------------------------------------------ setup
    def apply_domain(self, dp: DomainParams) -> None:
        m = self.model
        self.dp = dp
        half = dp.cube_size / 2
        m.geom_size[self._g_cube] = (half, half, half)
        m.geom_rbound[self._g_cube] = half * math.sqrt(3)
        m.geom_aabb[self._g_cube] = (0, 0, 0, half, half, half)
        m.body_mass[self._b_cube] = dp.cube_mass
        m.body_inertia[self._b_cube] = dp.cube_mass * dp.cube_size ** 2 / 6
        for g in (self._g_cube, *self._g_pads):
            m.geom_friction[g, 0] = dp.friction
        m.geom_rgba[self._g_cube, :3] = dp.cube_rgb
        m.geom_rgba[self._g_tray, :3] = dp.tray_rgb
        m.cam_pos[self._c_over] = np.add(OVERHEAD_POS, dp.cam_offset)
        quat = self._base_cam_quat.copy()
        for axis, deg in zip(((1, 0, 0), (0, 1, 0)), dp.cam_tilt_deg):
            delta, out = np.zeros(4), np.zeros(4)
            mujoco.mju_axisAngle2Quat(delta, np.array(axis, dtype=np.float64), math.radians(deg))
            mujoco.mju_mulQuat(out, delta, quat)
            quat = out
        m.cam_quat[self._c_over] = quat
        m.cam_fovy[self._c_over] = OVERHEAD_FOVY + dp.fovy_delta
        m.cam_pos[self._c_wrist] = self._base_wrist_pos + dp.wrist_offset
        m.light_diffuse[0] = (dp.light_diffuse,) * 3
        m.light_pos[0, :2] = dp.light_pos_xy
        m.vis.headlight.ambient[:] = (dp.ambient,) * 3
        m.actuator_gainprm[:4, 0] = self._base_gain * dp.gain_scale
        m.actuator_biasprm[:4, 1] = self._base_bias * dp.gain_scale
        m.body_pos[self._b_tray, :2] = np.add(TRAY_CENTER, dp.dock_offset)
        mujoco.mj_setConst(m, self.data)

    def reset(
        self,
        *,
        seed: int,
        perturbation: tuple[float, float, float] | None = None,
        domain_params: DomainParams | None = None,
    ) -> None:
        rng = np.random.default_rng(seed)
        dp = domain_params or sample_domain(self.domain, rng)
        if perturbation is None:
            perturbation = sample_perturbation(rng, 0.045, 18.0)
        self.perturbation = perturbation
        self.apply_domain(dp)
        mujoco.mj_resetData(self.model, self.data)
        self._noise_rng = np.random.default_rng(seed + 7_919)

        self.cmd_q = list(SAFE_POSE_Q_RAD)
        self.cmd_qvel = [0.0] * 4
        self.cmd_g = GRIPPER_OPEN_M
        self.cmd_gvel = 0.0
        self.safety.reset_metrics()
        self._delay: deque = deque()
        self.step_count = 0
        self.lifted = False
        self.dropped = False
        self.success = False
        self._rest_ticks = 0

        d = self.data
        for adr, q, b in zip(self._qadr, self.cmd_q, dp.joint_bias):
            d.qpos[adr] = q + b
        for adr in self._fadr:
            d.qpos[adr] = self.cmd_g / 2
        d.ctrl[:4] = np.add(self.cmd_q, dp.joint_bias)
        d.ctrl[4:6] = self.cmd_g / 2
        dx, dy, dyaw = perturbation
        self.set_cube_pose(
            TRAY_CENTER[0] + dp.dock_offset[0] + dx, TRAY_CENTER[1] + dp.dock_offset[1] + dy,
            TRAY_Z + dp.cube_size / 2 + 0.0005, dyaw)
        mujoco.mj_forward(self.model, d)
        for _ in range(50):  # 물체 안착
            mujoco.mj_step(self.model, d)

    def set_cube_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        a = self._cube_adr
        self.data.qpos[a:a + 7] = (x, y, z, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))

    # ------------------------------------------------------------------ state
    @property
    def cube_pos(self) -> np.ndarray:
        return self.data.xpos[self._b_cube].copy()

    @property
    def tcp_pos(self) -> np.ndarray:
        return self.data.site_xpos[self._s_tcp].copy()

    def measured_q(self) -> np.ndarray:
        return np.array([self.data.qpos[a] - b for a, b in zip(self._qadr, self.dp.joint_bias)], dtype=np.float32)

    def measured_gripper(self) -> float:
        return float(sum(self.data.qpos[a] for a in self._fadr))

    def measured_effort(self) -> list[float]:
        force = self.data.actuator_force
        return [float(force[i]) for i in range(4)] + [float(abs(force[4]) + abs(force[5])) / 2]

    def proprio(self) -> np.ndarray:
        return np.append(self.measured_q(), np.float32(self.measured_gripper())).astype(np.float32)

    def _touching(self, g1: int, g2: int) -> bool:
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            if (c.geom1 == g1 and c.geom2 == g2) or (c.geom1 == g2 and c.geom2 == g1):
                return True
        return False

    def grasp_contacts(self) -> int:
        return sum(self._touching(pad, self._g_cube) for pad in self._g_pads)

    # ------------------------------------------------------------------ rendering
    def render_camera(self, camera: str, *, noise: bool = True) -> np.ndarray:
        if self._renderer is None:
            raise RuntimeError("env created with render=False")
        self._renderer.update_scene(self.data, camera=camera)
        img = self._renderer.render().astype(np.float32)
        img *= np.asarray(self.dp.color_gain, dtype=np.float32)
        if noise and self.dp.pixel_noise > 0:
            img += self._noise_rng.normal(0.0, self.dp.pixel_noise, img.shape).astype(np.float32)
        return np.clip(img, 0, 255).astype(np.uint8)

    def observe(self) -> dict:
        return {
            "overhead": self.render_camera("overhead_cam"),
            "wrist": self.render_camera("wrist_cam"),
            "proprio": self.proprio(),
        }

    # ------------------------------------------------------------------ control
    def step(self, action) -> None:
        """20Hz 한 틱. action = [q1, q2, q3, q4, gripper_m] (엔코더 좌표)."""
        self._delay.append([float(v) for v in action[:5]])
        if len(self._delay) > self.dp.action_delay_ticks:
            target = self._delay.popleft()
        else:
            target = [*self.cmd_q, self.cmd_g]
        prev_q, prev_g = list(self.cmd_q), self.cmd_g
        res = self.safety.step_20hz_to_100hz(
            cur_q=self.cmd_q, cur_q_vel=self.cmd_qvel, cur_gripper_m=self.cmd_g,
            cur_gripper_vel=self.cmd_gvel, target_action=target, dt_20hz=CONTROL_DT)
        self.cmd_q, self.cmd_qvel, self.cmd_g, self.cmd_gvel = res.q, res.q_vel, res.gripper_m, res.gripper_vel
        substeps = int(round(CONTROL_DT / PHYSICS_DT))
        bias = np.asarray(self.dp.joint_bias)
        for k in range(substeps):
            a = (k // 5 + 1) / (substeps // 5)  # 100Hz 명령 갱신
            self.data.ctrl[:4] = np.asarray(prev_q) + a * (np.asarray(self.cmd_q) - prev_q) + bias
            self.data.ctrl[4:6] = min(GRIPPER_MAX_M, prev_g + a * (self.cmd_g - prev_g)) / 2
            mujoco.mj_step(self.model, self.data)
        self.step_count += 1
        self._update_outcome()

    def _update_outcome(self) -> None:
        pos = self.cube_pos
        if pos[2] > LIFT_SUCCESS_Z and self.grasp_contacts() == 2:
            self.lifted = True
        if pos[2] < CONVEYOR_TOP_Z - 0.02:
            self.dropped = True
        in_zone = (abs(pos[0] - CONVEYOR_CENTER[0]) <= CONVEYOR_HALF
                   and abs(pos[1] - CONVEYOR_CENTER[1]) <= CONVEYOR_HALF
                   and pos[2] <= CONVEYOR_TOP_Z + self.dp.cube_size / 2 + 0.006)
        if self.lifted and in_zone and self.grasp_contacts() == 0:
            self._rest_ticks += 1
        else:
            self._rest_ticks = 0
        if self._rest_ticks >= 4:
            self.success = True

    @property
    def done(self) -> bool:
        return self.success or self.dropped or self.step_count >= MAX_EPISODE_STEPS

    def failure_mode(self) -> str:
        if self.success:
            return ""
        if not self.lifted:
            return "grasp_miss_or_slip"
        if self.dropped:
            return "dropped_in_transit"
        return "place_outside_zone_or_timeout"

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None


def kinematic_consistency_error(env: OMXPackEnv, samples: int = 200, seed: int = 0) -> float:
    """해석 FK 대비 MuJoCo TCP site 최대 오차 [m]."""
    rng = np.random.default_rng(seed)
    data = mujoco.MjData(env.model)
    worst = 0.0
    for _ in range(samples):
        q = [rng.uniform(lo, hi) for lo, hi in zip(env.params.q_min, env.params.q_max)]
        for adr, value in zip(env._qadr, q):
            data.qpos[adr] = value
        mujoco.mj_kinematics(env.model, data)
        xyz, _ = env.kin.forward_kinematics(q)
        worst = max(worst, float(np.linalg.norm(data.site_xpos[env._s_tcp] - xyz)))
    return worst
