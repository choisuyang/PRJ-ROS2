"""Frozen Stage 0 enumerations and safety constants mirroring ROS 2 `prj_ros2_interfaces`."""

from __future__ import annotations

from enum import IntEnum, StrEnum

# Frozen physical/safety constants (INTERFACES.md v1.1)
SAFE_POSE_Q_RAD: tuple[float, float, float, float] = (0.0, -1.05, 0.35, 0.70)
SAFE_POSE_TOL_RAD: float = 0.03
CAMERA_DRIFT_MAX_M: float = 0.015    # >= 1.5 cm blocks execution
CAMERA_DRIFT_MAX_DEG: float = 2.0    # >= 2.0 deg blocks execution


class OrderState(IntEnum):
    CREATED = 0
    ASSIGNED = 1
    PICKING = 2
    IN_TRANSIT = 3
    PACKING = 4
    CONVEYOR_OUT = 5
    COMPLETED = 6
    CANCELLED = 7
    FAILED = 8


class RobotState(IntEnum):
    CHARGING = 0
    WAIT_CLEAR = 1
    UNDOCKING = 2
    NAV_TO_WAIT = 3
    NAV_TO_BAY = 4
    DOCKING = 5
    DOCKED_PICK = 6
    DOCKED_PACK = 7
    NAV_TO_CHARGE = 8
    RECOVERING = 9
    EVICTING = 10
    ESTOP_LATCHED = 11
    FAULT = 12


class SkillMode(IntEnum):
    RULE = 0
    TELEOP = 1
    ACT = 2


class DockMode(IntEnum):
    DOCK = 0
    UNDOCK = 1


class EpisodeEventType(IntEnum):
    START = 0
    END = 1
    ABORT = 2


class ConveyorBeltState(IntEnum):
    STOPPED = 0
    RUNNING = 1
    ESTOP = 2
    FAULT = 3


class ErrorCode(IntEnum):
    OK = 0
    # Safety plane (100~199)
    ESTOP_LATCHED = 101
    ESTOP_RESET_DENIED_FAULT_ACTIVE = 102
    ESTOP_RESET_DENIED_UNCONFIRMED = 103
    WATCHDOG_TIMEOUT = 104
    SAFE_POSE_NOT_VERIFIED = 105
    WORKSPACE_LOCKED = 106
    RESUME_REQUIRED = 107
    HEARTBEAT_NOT_RECEIVED = 108
    AMR_NOT_DOCKED_OR_MOVING = 109
    # Conveyor plane (200~299)
    CONVEYOR_NOT_STOPPED = 201
    CONVEYOR_START_INTERLOCK_DENIED = 202
    CONVEYOR_TIMEOUT_FAULT = 203
    # Docking / Navigation (300~399)
    ARUCO_LOST = 301
    DOCK_TIMEOUT = 302
    DOCK_TOLERANCE_EXCEEDED = 303
    WAIT_CLEAR_INTERLOCK_BLOCKED = 304
    DEADLOCK_TIMEOUT = 305
    # Manipulation / Physical AI (400~499)
    SKILL_TIMEOUT = 401
    SKILL_EXECUTION_FAILED = 402
    DOUBLE_FAIL_EVICTION = 403
    TRAY_OBJECT_MISSING = 404
    TORQUE_LIMIT_EXCEEDED = 405
    CAMERA_DRIFT_EXCEEDED = 406
    # Validation / General (500~599)
    INVALID_ARGUMENT = 501
    INVALID_STATE_TRANSITION = 502


class FaultCode(StrEnum):
    """Canonical 18 fault/edge-case codes (M1~M6 + E1~E12, 1:1 with PLAN.md, dashboard & tests)."""

    # Mandatory 6 fault injections
    M1_ESTOP_TRIGGER = "M1_ESTOP_TRIGGER"
    M2_HEARTBEAT_TIMEOUT = "M2_HEARTBEAT_TIMEOUT"
    M3_ARUCO_OCCLUSION = "M3_ARUCO_OCCLUSION"
    M4_CONVEYOR_JAM = "M4_CONVEYOR_JAM"
    M5_PACK_CONSECUTIVE_FAIL = "M5_PACK_CONSECUTIVE_FAIL"
    M6_WAIT_CLEAR_OCCUPIED = "M6_WAIT_CLEAR_OCCUPIED"
    # Custom Edge 12 scenarios (E1~E9 + E10~E12 from PLAN.md §1.4)
    E1_BAY_CONTENTION = "E1_BAY_CONTENTION"
    E2_TRANSIT_CARGO_DROP = "E2_TRANSIT_CARGO_DROP"
    E3_PICK_EMPTY_TRAY = "E3_PICK_EMPTY_TRAY"
    E4_FMS_RESTART_RESYNC = "E4_FMS_RESTART_RESYNC"
    E5_LOW_SOC_CHAIN_BLOCK = "E5_LOW_SOC_CHAIN_BLOCK"
    E6_CONVEYOR_ENTRY_FLICKER = "E6_CONVEYOR_ENTRY_FLICKER"
    E7_WAIT_CLEAR_AGING_DEADLOCK = "E7_WAIT_CLEAR_AGING_DEADLOCK"
    E8_CAMERA_POSE_DRIFT = "E8_CAMERA_POSE_DRIFT"
    E9_HIL_INTERVENTION_MASK = "E9_HIL_INTERVENTION_MASK"
    E10_ARUCO_BLIND_LOW_LIGHT = "E10_ARUCO_BLIND_LOW_LIGHT"
    E11_WIFI_JITTER_DELAY = "E11_WIFI_JITTER_DELAY"
    E12_ADJACENT_BAY_ARM_MOTION = "E12_ADJACENT_BAY_ARM_MOTION"


MANDATORY_6_FAULTS: frozenset[FaultCode] = frozenset(
    {
        FaultCode.M1_ESTOP_TRIGGER,
        FaultCode.M2_HEARTBEAT_TIMEOUT,
        FaultCode.M3_ARUCO_OCCLUSION,
        FaultCode.M4_CONVEYOR_JAM,
        FaultCode.M5_PACK_CONSECUTIVE_FAIL,
        FaultCode.M6_WAIT_CLEAR_OCCUPIED,
    }
)

EDGE_9_FAULTS: frozenset[FaultCode] = frozenset(
    {
        FaultCode.E1_BAY_CONTENTION,
        FaultCode.E2_TRANSIT_CARGO_DROP,
        FaultCode.E3_PICK_EMPTY_TRAY,
        FaultCode.E4_FMS_RESTART_RESYNC,
        FaultCode.E5_LOW_SOC_CHAIN_BLOCK,
        FaultCode.E6_CONVEYOR_ENTRY_FLICKER,
        FaultCode.E7_WAIT_CLEAR_AGING_DEADLOCK,
        FaultCode.E8_CAMERA_POSE_DRIFT,
        FaultCode.E9_HIL_INTERVENTION_MASK,
    }
)

EDGE_12_FAULTS: frozenset[FaultCode] = EDGE_9_FAULTS | frozenset(
    {
        FaultCode.E10_ARUCO_BLIND_LOW_LIGHT,
        FaultCode.E11_WIFI_JITTER_DELAY,
        FaultCode.E12_ADJACENT_BAY_ARM_MOTION,
    }
)

ALL_15_FAULTS: frozenset[FaultCode] = MANDATORY_6_FAULTS | EDGE_9_FAULTS
ALL_18_FAULTS: frozenset[FaultCode] = MANDATORY_6_FAULTS | EDGE_12_FAULTS
ALL_FAULT_CODES: frozenset[FaultCode] = ALL_18_FAULTS
