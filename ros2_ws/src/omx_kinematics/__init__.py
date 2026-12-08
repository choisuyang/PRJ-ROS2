"""OpenMANIPULATOR-X 4-DOF analytic kinematics and Stage 0 Gate 2 collision/workspace verification."""

from .kinematics import (
    IKSolution,
    OMX4DOFKinematics,
    OMXParams,
    SAFE_POSE_Q_RAD,
    SAFE_POSE_TOL_RAD,
    TRAY_OFFSET_DX_M,
    TRAY_OFFSET_DZ_M,
    WAFFLE_LENGTH_M,
    WAFFLE_WIDTH_M,
    gripper_clearance_for_object,
    obb_corners,
    obb_sat_min_distance,
)

__all__ = [
    "SAFE_POSE_Q_RAD",
    "SAFE_POSE_TOL_RAD",
    "WAFFLE_LENGTH_M",
    "WAFFLE_WIDTH_M",
    "TRAY_OFFSET_DX_M",
    "TRAY_OFFSET_DZ_M",
    "OMXParams",
    "IKSolution",
    "OMX4DOFKinematics",
    "gripper_clearance_for_object",
    "obb_corners",
    "obb_sat_min_distance",
]
