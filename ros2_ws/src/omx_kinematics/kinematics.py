"""Analytic 4-DOF FK/IK for Robotis OpenMANIPULATOR-X (18cm pedestal) & 2D OBB/SAT collision check.

Coordinate convention (`omx_*/world` frame, floor Z=0):
- Base sits on a pedestal of height `pedestal_height_m` (default 0.180 m, spec 0.15~0.20 m).
- Shoulder pivot (joint2) sits at z = pedestal_height_m + base_to_shoulder_z (0.180 + 0.077 = 0.257 m).
- Link 2 is the official L-shaped shoulder-to-elbow link: x2=0.024 m, z2=0.128 m (L2=0.13023 m).
- Link 3 (elbow-to-wrist): L3=0.124 m.
- Link 4 (wrist-to-TCP): L4=0.126 m.
- Frozen SAFE_POSE_Q_RAD = (0.0, -1.05, 0.35, 0.70) rad (+/- 0.03 rad).
- TurtleBot3 Waffle chassis: L=0.281 m, W=0.306 m, tray static TF dx=+0.080 m, dz=+0.220 m.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

import numpy as np

# Frozen physical constants (identical to INTERFACES.md v1.1 and prj_ros2_interfaces_py)
SAFE_POSE_Q_RAD: tuple[float, float, float, float] = (0.0, -1.05, 0.35, 0.70)
SAFE_POSE_TOL_RAD: float = 0.03
WAFFLE_LENGTH_M: float = 0.281
WAFFLE_WIDTH_M: float = 0.306
TRAY_OFFSET_DX_M: float = 0.080
TRAY_OFFSET_DZ_M: float = 0.220


@dataclass(frozen=True)
class OMXParams:
    """Official OpenMANIPULATOR-X (RM-X52-TNM) link dimensions and conservative URDF joint limits."""

    pedestal_height_m: float = 0.180      # 18cm pedestal (PLAN.md §1.1: 15~20cm)
    base_to_shoulder_z_m: float = 0.077   # link1 + joint1 + joint2 offset
    link2_x_m: float = 0.024
    link2_z_m: float = 0.128
    link3_m: float = 0.124
    link4_tcp_m: float = 0.126
    gripper_max_open_m: float = 0.058     # Custom finger jaw opening 55~60mm (nominal 58mm)
    # Official URDF joint limits (rad)
    q_min: tuple[float, float, float, float] = (-2.8274, -1.7907, -0.9425, -1.7907)
    q_max: tuple[float, float, float, float] = (2.8274, 1.5708, 1.3823, 2.0420)
    # Frozen SAFE_POSE home configuration (rad)
    safe_pose_q: tuple[float, float, float, float] = SAFE_POSE_Q_RAD

    @property
    def shoulder_z_m(self) -> float:
        return self.pedestal_height_m + self.base_to_shoulder_z_m

    @property
    def l2_m(self) -> float:
        return math.hypot(self.link2_x_m, self.link2_z_m)

    @property
    def alpha0_rad(self) -> float:
        return math.atan2(self.link2_x_m, self.link2_z_m)

    @property
    def max_planar_wrist_reach_m(self) -> float:
        return self.l2_m + self.link3_m

    @property
    def max_total_reach_m(self) -> float:
        return self.l2_m + self.link3_m + self.link4_tcp_m


@dataclass(frozen=True)
class IKSolution:
    reachable: bool
    q: Optional[tuple[float, float, float, float]]
    pitch_rad: float
    fk_error_m: float
    min_joint_margin_rad: float
    elbow_singularity_margin: float  # |sin(beta)| in [0, 1]; 0 = singular
    reason: str = "OK"


class OMX4DOFKinematics:
    """Closed-form 4-DOF FK and IK solver with joint-limit and singularity verification."""

    def __init__(self, params: Optional[OMXParams] = None) -> None:
        self.p = params or OMXParams()

    def forward_kinematics(self, q: tuple[float, float, float, float] | np.ndarray) -> tuple[np.ndarray, float]:
        """Returns (tcp_xyz [m] in omx_*/world frame with floor Z=0, downward pitch phi [rad])."""
        q1, q2, q3, q4 = float(q[0]), float(q[1]), float(q[2]), float(q[3])
        r_elbow = self.p.l2_m * math.sin(q2 + self.p.alpha0_rad)
        z_elbow = self.p.shoulder_z_m + self.p.l2_m * math.cos(q2 + self.p.alpha0_rad)

        r_wrist = r_elbow + self.p.link3_m * math.cos(q2 + q3)
        z_wrist = z_elbow - self.p.link3_m * math.sin(q2 + q3)

        phi = q2 + q3 + q4
        r_tcp = r_wrist + self.p.link4_tcp_m * math.cos(phi)
        z_tcp = z_wrist - self.p.link4_tcp_m * math.sin(phi)

        xyz = np.array([r_tcp * math.cos(q1), r_tcp * math.sin(q1), z_tcp], dtype=np.float64)
        return xyz, phi

    def joint_limit_margin(self, q: tuple[float, float, float, float]) -> float:
        """Minimum distance (rad) from any joint limit. Negative means out of limits."""
        margins = [
            min(qi - qmin, qmax - qi)
            for qi, qmin, qmax in zip(q, self.p.q_min, self.p.q_max)
        ]
        return float(min(margins))

    def solve_ik(
        self,
        target_xyz: tuple[float, float, float] | np.ndarray,
        pitch_rad: float,
        elbow_up: bool = True,
    ) -> IKSolution:
        """Analytic 4-DOF IK for a fixed downward pitch `pitch_rad` (+pi/2 = vertical top-down)."""
        x, y, z = float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2])
        r = math.hypot(x, y)
        q1 = math.atan2(y, x) if r > 1e-9 else 0.0

        r_w = r - self.p.link4_tcp_m * math.cos(pitch_rad)
        z_w = z + self.p.link4_tcp_m * math.sin(pitch_rad)
        dz = z_w - self.p.shoulder_z_m

        if r_w < -1e-6:
            return IKSolution(False, None, pitch_rad, float("inf"), -1.0, 0.0, "wrist behind base axis")

        d2 = r_w * r_w + dz * dz
        d = math.sqrt(d2)
        l2, l3 = self.p.l2_m, self.p.link3_m
        if d > (l2 + l3) - 1e-7 or d < abs(l2 - l3) + 1e-7:
            return IKSolution(
                False,
                None,
                pitch_rad,
                float("inf"),
                -1.0,
                0.0,
                f"wrist distance {d:.4f}m outside [{abs(l2-l3):.4f}, {l2+l3:.4f}]m",
            )

        cos_beta = (d2 - l2 * l2 - l3 * l3) / (2.0 * l2 * l3)
        cos_beta = max(-1.0, min(1.0, cos_beta))
        beta = -math.acos(cos_beta) if elbow_up else math.acos(cos_beta)
        sin_beta = math.sin(beta)

        q3 = self.p.alpha0_rad - (math.pi / 2.0) - beta
        gamma = math.atan2(dz, r_w)
        psi2 = gamma - math.atan2(l3 * sin_beta, l2 + l3 * cos_beta)
        q2 = (math.pi / 2.0) - self.p.alpha0_rad - psi2
        q4 = pitch_rad - q2 - q3

        q = (q1, q2, q3, q4)
        margin = self.joint_limit_margin(q)
        if margin < 0.0:
            return IKSolution(
                False,
                q,
                pitch_rad,
                float("inf"),
                margin,
                abs(sin_beta),
                f"joint limit violated (min_margin={margin:.4f} rad)",
            )

        fk_xyz, fk_phi = self.forward_kinematics(q)
        pos_err = float(np.linalg.norm(fk_xyz - np.array([x, y, z], dtype=np.float64)))
        if pos_err > 1e-5 or abs(fk_phi - pitch_rad) > 1e-5:
            return IKSolution(False, q, pitch_rad, pos_err, margin, abs(sin_beta), "FK consistency check failed")

        return IKSolution(
            reachable=True,
            q=q,
            pitch_rad=pitch_rad,
            fk_error_m=pos_err,
            min_joint_margin_rad=margin,
            elbow_singularity_margin=abs(sin_beta),
            reason="OK",
        )

    def solve_ik_adaptive_topdown(
        self,
        target_xyz: tuple[float, float, float] | np.ndarray,
        preferred_pitch_deg: float = 90.0,
        min_pitch_deg: float = 45.0,
        step_deg: float = 1.0,
        min_singularity_margin: float = 0.25,
        min_joint_margin_rad: float = 0.175,
    ) -> IKSolution:
        """Finds steepest top-down pitch in [min_pitch_deg, preferred_pitch_deg] meeting safety margins."""
        best_fallback: Optional[IKSolution] = None
        pitch_deg = preferred_pitch_deg
        while pitch_deg >= min_pitch_deg - 1e-9:
            sol = self.solve_ik(target_xyz, math.radians(pitch_deg), elbow_up=True)
            if sol.reachable:
                if (
                    sol.elbow_singularity_margin >= min_singularity_margin
                    and sol.min_joint_margin_rad >= min_joint_margin_rad
                ):
                    return sol
                if best_fallback is None or (
                    min(sol.min_joint_margin_rad, sol.elbow_singularity_margin)
                    > min(best_fallback.min_joint_margin_rad, best_fallback.elbow_singularity_margin)
                ):
                    best_fallback = sol
            pitch_deg -= step_deg

        if best_fallback is not None:
            return best_fallback
        return IKSolution(
            reachable=False,
            q=None,
            pitch_rad=math.radians(preferred_pitch_deg),
            fk_error_m=float("inf"),
            min_joint_margin_rad=-1.0,
            elbow_singularity_margin=0.0,
            reason="Unreachable across entire top-down pitch band",
        )


def gripper_clearance_for_object(
    *,
    shape: str,
    size_mm: float,
    yaw_disturbance_deg: float,
    jaw_opening_mm: float = 58.0,
) -> dict[str, float | bool]:
    """Verifies 4-DOF missing-wrist-yaw graspability for cylinder (45~50mm) or cube (35~40mm)."""
    theta = math.radians(abs(yaw_disturbance_deg))
    if shape == "cylinder":
        projected_width_mm = float(size_mm)
    elif shape == "cube":
        projected_width_mm = float(size_mm * (abs(math.cos(theta)) + abs(math.sin(theta))))
    else:
        raise ValueError(f"Unsupported shape: {shape}")

    clearance_mm = float(jaw_opening_mm - projected_width_mm)
    return {
        "projected_width_mm": round(projected_width_mm, 3),
        "jaw_opening_mm": round(jaw_opening_mm, 3),
        "clearance_mm": round(clearance_mm, 3),
        "graspable_without_wrist_yaw": clearance_mm >= 4.0,
    }


def obb_corners(
    cx: float,
    cy: float,
    yaw_rad: float,
    length_m: float = WAFFLE_LENGTH_M,
    width_m: float = WAFFLE_WIDTH_M,
) -> np.ndarray:
    """Returns 4x2 counter-clockwise corners of a 2D Oriented Bounding Box (OBB)."""
    hl, hw = 0.5 * length_m, 0.5 * width_m
    local = np.array([[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]], dtype=np.float64)
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    rot = np.array([[c, -s], [s, c]], dtype=np.float64)
    return local @ rot.T + np.array([cx, cy], dtype=np.float64)


def _point_to_segment_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-12:
        return float(np.linalg.norm(p - a))
    t = max(0.0, min(1.0, float(np.dot(p - a, ab)) / denom))
    proj = a + t * ab
    return float(np.linalg.norm(p - proj))


def obb_sat_min_distance(corners_a: np.ndarray, corners_b: np.ndarray) -> dict[str, float | bool]:
    """2D OBB Separating Axis Theorem (SAT) collision & exact minimum Euclidean clearance check.

    Returns:
      - `collision`: True if OBBs overlap/touch (signed_distance_m <= 0)
      - `signed_distance_m`: > 0 exact Euclidean gap [m] if disjoint; <= 0 negative SAT penetration depth [m] if colliding.
    """
    axes = []
    for corners in (corners_a, corners_b):
        for i in range(2):
            edge = corners[(i + 1) % 4] - corners[i]
            norm = float(np.linalg.norm(edge))
            if norm > 1e-12:
                axes.append(np.array([-edge[1] / norm, edge[0] / norm], dtype=np.float64))

    separated = False
    min_overlap = float("inf")
    for axis in axes:
        proj_a = corners_a @ axis
        proj_b = corners_b @ axis
        min_a, max_a = float(np.min(proj_a)), float(np.max(proj_a))
        min_b, max_b = float(np.min(proj_b)), float(np.max(proj_b))
        overlap = min(max_a, max_b) - max(min_a, min_b)
        if overlap < 0.0:
            separated = True
            break
        min_overlap = min(min_overlap, overlap)

    if not separated:
        return {
            "collision": True,
            "signed_distance_m": round(-min_overlap, 5),
            "clearance_cm": round(-min_overlap * 100.0, 3),
        }

    # Exact Euclidean distance between two disjoint convex polygons = min vertex-to-edge distance
    min_dist = float("inf")
    for p in corners_a:
        for i in range(4):
            min_dist = min(min_dist, _point_to_segment_dist(p, corners_b[i], corners_b[(i + 1) % 4]))
    for p in corners_b:
        for i in range(4):
            min_dist = min(min_dist, _point_to_segment_dist(p, corners_a[i], corners_a[(i + 1) % 4]))

    return {
        "collision": False,
        "signed_distance_m": round(min_dist, 5),
        "clearance_cm": round(min_dist * 100.0, 3),
    }
