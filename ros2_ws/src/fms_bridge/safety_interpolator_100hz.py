"""100Hz Low-Level Safety Interpolator & Workspace Guard for OpenMANIPULATOR-X (`omx_pack`).

Takes 20Hz (`dt = 0.05s`) high-level joint/gripper targets `[q1, q2, q3, q4, gripper_m]` from
ACT / RULE / TELEOP policies and interpolates them at **100Hz (5 substeps x 0.01s)** while
strictly enforcing:
1. ISO 13850 E-Stop / Hold immediate 0ms freeze (`q_vel = 0`, zero motion).
2. Non-finite (NaN / Inf) target rejection & fallback to current safe pose.
3. URDF joint angle hard clamp (`OMXParams.q_min` .. `OMXParams.q_max`) and gripper `[0.000, 0.060] m`.
4. Maximum joint angular velocity (`<= 2.5 rad/s`) and angular acceleration (`<= 35.0 rad/s^2`)
   on every 10ms substep, for speed-up AND braking (stopping-distance profile), to eliminate
   inter-chunk jump jerks. Only protective boundary stops (`boundary_stop_count`) are immediate.
5. Analytic FK 3D Workspace boundary guard (`z_tcp >= 0.08 m` floor/pedestal clearance and
   `r_tcp <= max_total_reach_m`), projecting any violating candidate back onto the safe segment
   so `safety_violations` always remains `0` while tracking `safety_clamp_count`.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Optional, Sequence

_THIS_DIR = Path(__file__).resolve().parent
_ROS2_SRC = _THIS_DIR.parent
if str(_ROS2_SRC) not in sys.path:
    sys.path.insert(0, str(_ROS2_SRC))

from omx_kinematics import OMX4DOFKinematics, OMXParams, SAFE_POSE_Q_RAD  # noqa: E402

GRIPPER_MIN_M = 0.0
GRIPPER_MAX_M = 0.060
DEFAULT_MAX_JOINT_VEL_RAD_S = 2.5
DEFAULT_MAX_JOINT_ACC_RAD_S2 = 35.0
DEFAULT_MAX_GRIPPER_VEL_M_S = 0.12
DEFAULT_MIN_TCP_Z_M = 0.080
DEFAULT_SUBSTEPS = 5  # 20Hz -> 100Hz (5 x 10ms)


@dataclass
class InterpolatorResult:
    q: list[float]
    q_vel: list[float]
    gripper_m: float
    gripper_vel: float
    tcp_xyz_local: tuple[float, float, float]
    reached: bool
    clamped: bool
    estop_frozen: bool
    substeps_executed: int


class SafetyInterpolator100Hz:
    """100Hz (10ms substep) deterministic safety wrapper protecting OpenMANIPULATOR-X."""

    def __init__(
        self,
        kinematics: Optional[OMX4DOFKinematics] = None,
        *,
        max_joint_vel_rad_s: float = DEFAULT_MAX_JOINT_VEL_RAD_S,
        max_joint_acc_rad_s2: float = DEFAULT_MAX_JOINT_ACC_RAD_S2,
        max_gripper_vel_m_s: float = DEFAULT_MAX_GRIPPER_VEL_M_S,
        min_tcp_z_m: float = DEFAULT_MIN_TCP_Z_M,
        substeps: int = DEFAULT_SUBSTEPS,
    ) -> None:
        self.kin = kinematics or OMX4DOFKinematics(OMXParams(pedestal_height_m=0.180))
        self.max_joint_vel_rad_s = float(max_joint_vel_rad_s)
        self.max_joint_acc_rad_s2 = float(max_joint_acc_rad_s2)
        self.max_gripper_vel_m_s = float(max_gripper_vel_m_s)
        self.min_tcp_z_m = float(min_tcp_z_m)
        self.max_tcp_reach_m = float(self.kin.p.max_total_reach_m) + 0.005
        self.substeps = max(1, int(substeps))

        self.safety_clamp_count: int = 0
        self.safety_violations: int = 0
        self.total_substeps: int = 0
        self.boundary_stop_count: int = 0

    def reset_metrics(self) -> None:
        self.safety_clamp_count = 0
        self.safety_violations = 0
        self.total_substeps = 0
        self.boundary_stop_count = 0

    def is_workspace_safe(self, q: Sequence[float]) -> tuple[bool, tuple[float, float, float]]:
        """Checks 3D FK TCP height and radial reach against physical safety boundaries."""
        xyz, _ = self.kin.forward_kinematics((float(q[0]), float(q[1]), float(q[2]), float(q[3])))
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        r_3d = math.sqrt(x * x + y * y + (z - self.kin.p.shoulder_z_m) ** 2)
        ok = (z >= self.min_tcp_z_m) and (r_3d <= self.max_tcp_reach_m + 1e-4)
        return ok, (x, y, z)

    def _stopping_speed(self, distance: float, sub_dt: float) -> float:
        """Largest speed for this substep from which braking at max_joint_acc (one max_dv per
        substep) still stops within `distance` (discrete-time exact, no overshoot)."""
        a_dt = self.max_joint_acc_rad_s2 * sub_dt
        if a_dt <= 0.0:
            return self.max_joint_vel_rad_s
        # After moving v*dt this substep, remaining distance must cover v, v-a_dt, ... -> 0.
        n = math.floor((-1.0 + math.sqrt(1.0 + 8.0 * distance / (a_dt * sub_dt))) / 2.0)
        return distance / ((n + 1) * sub_dt) + 0.5 * n * a_dt

    def sanitize_and_clamp_target(
        self,
        target_action: Sequence[float],
        fallback_q: Sequence[float],
        fallback_g: float,
    ) -> tuple[list[float], float, bool]:
        """Sanitizes NaN/Inf and hard-clamps target `[q1..q4, gripper_m]` to URDF & workspace bounds."""
        clamped = False
        if len(target_action) < 5:
            return [float(v) for v in fallback_q[:4]], float(fallback_g), True

        tgt_q: list[float] = []
        for i in range(4):
            raw = target_action[i]
            if not isinstance(raw, (int, float)) or isinstance(raw, bool) or not math.isfinite(float(raw)):
                tgt_q.append(float(fallback_q[i]))
                clamped = True
                continue
            v = float(raw)
            lo, hi = self.kin.p.q_min[i], self.kin.p.q_max[i]
            if v < lo:
                v = lo
                clamped = True
            elif v > hi:
                v = hi
                clamped = True
            tgt_q.append(v)

        raw_g = target_action[4]
        if not isinstance(raw_g, (int, float)) or isinstance(raw_g, bool) or not math.isfinite(float(raw_g)):
            tgt_g = float(fallback_g)
            clamped = True
        else:
            tgt_g = float(raw_g)
            if tgt_g < GRIPPER_MIN_M:
                tgt_g = GRIPPER_MIN_M
                clamped = True
            elif tgt_g > GRIPPER_MAX_M:
                tgt_g = GRIPPER_MAX_M
                clamped = True

        # Workspace boundary projection on target (floor / pedestal / reach protection)
        ws_ok, _ = self.is_workspace_safe(tgt_q)
        if not ws_ok:
            clamped = True
            anchor = [float(v) for v in fallback_q[:4]]
            anchor_ok, _ = self.is_workspace_safe(anchor)
            if not anchor_ok:
                anchor = list(SAFE_POSE_Q_RAD)
            # Bisection along anchor -> tgt_q to find closest safe configuration
            lo_a, hi_a = 0.0, 1.0
            best_q = list(anchor)
            for _ in range(10):
                mid = 0.5 * (lo_a + hi_a)
                cand = [anchor[i] + mid * (tgt_q[i] - anchor[i]) for i in range(4)]
                if self.is_workspace_safe(cand)[0]:
                    best_q = cand
                    lo_a = mid
                else:
                    hi_a = mid
            tgt_q = best_q

        return tgt_q, tgt_g, clamped

    def step_20hz_to_100hz(
        self,
        *,
        cur_q: Sequence[float],
        cur_q_vel: Sequence[float],
        cur_gripper_m: float,
        cur_gripper_vel: float,
        target_action: Sequence[float],
        dt_20hz: float = 0.05,
        estop_active: bool = False,
        enable_acc_limit: bool = True,
    ) -> InterpolatorResult:
        """Executes 5 x 10ms (100Hz) safety-clamped substeps for one 20Hz control tick."""
        q = [float(cur_q[i]) for i in range(4)]
        q_vel = [float(cur_q_vel[i]) for i in range(4)]
        g = float(cur_gripper_m)
        g_vel = float(cur_gripper_vel)

        # ISO 13850: immediate 0ms freeze on E-Stop or Hold
        if estop_active:
            _, xyz = self.is_workspace_safe(q)
            return InterpolatorResult(
                q=q,
                q_vel=[0.0, 0.0, 0.0, 0.0],
                gripper_m=g,
                gripper_vel=0.0,
                tcp_xyz_local=xyz,
                reached=False,
                clamped=False,
                estop_frozen=True,
                substeps_executed=0,
            )

        tgt_q, tgt_g, target_clamped = self.sanitize_and_clamp_target(target_action, q, g)
        sub_dt = float(dt_20hz) / self.substeps
        max_step = self.max_joint_vel_rad_s * sub_dt
        max_dv = self.max_joint_acc_rad_s2 * sub_dt
        max_g_step = self.max_gripper_vel_m_s * sub_dt

        any_clamped = target_clamped
        # Check whether target jump exceeds full 20Hz velocity envelope
        for i in range(4):
            if abs(tgt_q[i] - q[i]) > self.max_joint_vel_rad_s * dt_20hz + 1e-4:
                any_clamped = True

        reached = False
        substeps_done = 0
        for _ in range(self.substeps):
            prev_q = list(q)
            prev_g = g
            cand_q = list(q)
            done_all = True
            boundary_stop = False

            for i in range(4):
                diff = tgt_q[i] - q[i]
                if enable_acc_limit:
                    # Stopping-distance profile: never carry more speed than can be shed at
                    # max_joint_acc before the target, and limit |dv| per 10ms substep in BOTH
                    # directions (speed-up and braking) so |acc| <= max_joint_acc_rad_s2.
                    v_stop = self._stopping_speed(abs(diff), sub_dt)
                    desired_v = math.copysign(min(self.max_joint_vel_rad_s, v_stop), diff) if diff else 0.0
                    dv = desired_v - q_vel[i]
                    if abs(dv) > max_dv:
                        desired_v = q_vel[i] + math.copysign(max_dv, dv)
                    step_v = max(-max_step, min(max_step, desired_v * sub_dt))
                    if abs(diff) <= 1e-3 and abs(diff - q_vel[i] * sub_dt) <= max_dv * sub_dt:
                        cand_q[i] = tgt_q[i]  # final settle: the snap itself stays within max_dv
                    else:
                        nq = q[i] + step_v
                        if nq < self.kin.p.q_min[i] or nq > self.kin.p.q_max[i]:
                            # Overshoot into a URDF limit after an abrupt target change: hard stop.
                            nq = max(self.kin.p.q_min[i], min(self.kin.p.q_max[i], nq))
                            boundary_stop = True
                        cand_q[i] = nq
                    if abs(tgt_q[i] - cand_q[i]) > 1e-9 or abs(cand_q[i] - q[i]) > 1e-9:
                        done_all = False
                elif abs(diff) > 1e-3:
                    desired_v = max(-self.max_joint_vel_rad_s, min(self.max_joint_vel_rad_s, diff / sub_dt))
                    step_v = max(-max_step, min(max_step, desired_v * sub_dt))
                    nq = max(self.kin.p.q_min[i], min(self.kin.p.q_max[i], q[i] + step_v))
                    cand_q[i] = nq
                    done_all = False
                else:
                    cand_q[i] = tgt_q[i]

            # Per-substep 3D workspace safety check
            ws_ok, _ = self.is_workspace_safe(cand_q)
            if not ws_ok:
                any_clamped = True
                boundary_stop = True
                # Hold at previous safe configuration (or nudge toward SAFE_POSE if needed)
                if self.is_workspace_safe(prev_q)[0]:
                    cand_q = list(prev_q)
                else:
                    cand_q = [
                        prev_q[i] + max(-max_step, min(max_step, SAFE_POSE_Q_RAD[i] - prev_q[i]))
                        for i in range(4)
                    ]
                done_all = False

            if boundary_stop:
                # Protective stops at the workspace / joint boundary are immediate by design and
                # are the only substeps allowed to exceed max_joint_acc_rad_s2.
                self.boundary_stop_count += 1
            for i in range(4):
                q[i] = cand_q[i]
                q_vel[i] = (q[i] - prev_q[i]) / sub_dt

            g_diff = tgt_g - g
            if abs(g_diff) > 5e-4:
                g = max(GRIPPER_MIN_M, min(GRIPPER_MAX_M, g + max(-max_g_step, min(max_g_step, g_diff))))
                done_all = False
            else:
                g = tgt_g
            g_vel = (g - prev_g) / sub_dt

            substeps_done += 1
            self.total_substeps += 1

            # Post-substep invariant audit
            ws_post, _ = self.is_workspace_safe(q)
            limits_ok = all(
                (self.kin.p.q_min[i] - 1e-6) <= q[i] <= (self.kin.p.q_max[i] + 1e-6)
                and abs(q_vel[i]) <= (self.max_joint_vel_rad_s + 1e-3)
                for i in range(4)
            )
            grip_ok = (GRIPPER_MIN_M - 1e-6) <= g <= (GRIPPER_MAX_M + 1e-6)
            if not (ws_post and limits_ok and grip_ok):
                self.safety_violations += 1

            if done_all:
                reached = True
                break

        if any_clamped:
            self.safety_clamp_count += 1

        _, tcp_xyz = self.is_workspace_safe(q)
        return InterpolatorResult(
            q=q,
            q_vel=q_vel,
            gripper_m=g,
            gripper_vel=g_vel,
            tcp_xyz_local=tcp_xyz,
            reached=reached,
            clamped=any_clamped,
            estop_frozen=False,
            substeps_executed=substeps_done,
        )
