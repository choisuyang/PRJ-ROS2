"""Dataclass mirrors and field/range/QoS validators for `prj_ros2_interfaces` (v1.1)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any

from .enums import (
    CAMERA_DRIFT_MAX_DEG,
    CAMERA_DRIFT_MAX_M,
    ConveyorBeltState,
    DockMode,
    EpisodeEventType,
    ErrorCode,
    OrderState,
    RobotState,
    SkillMode,
)

VALID_ITEM_COLORS = frozenset({"RED", "BLUE", "GREEN"})
VALID_ENVS = frozenset({"mujoco", "real"})
VALID_ACTION_SOURCES = frozenset({"RULE", "TELEOP", "ACT"})
VALID_ARUCO_IDS = frozenset({1, 2, 3, 11, 12, 21, 90})


class ValidationError(ValueError):
    """Raised when a message payload violates frozen Stage 0 constraints."""


def is_camera_drift_ok(translation_drift_m: float, rotation_drift_deg: float) -> bool:
    """Blocks execution when translation >= 0.015 m (1.5 cm) OR rotation >= 2.0 deg."""
    if not (math.isfinite(translation_drift_m) and math.isfinite(rotation_drift_deg)):
        return False
    return (abs(translation_drift_m) < CAMERA_DRIFT_MAX_M) and (abs(rotation_drift_deg) < CAMERA_DRIFT_MAX_DEG)


def _check_finite(name: str, val: float) -> None:
    if not isinstance(val, (int, float)) or not math.isfinite(val):
        raise ValidationError(f"{name} must be a finite number, got {val!r}")


def _check_non_empty(name: str, val: str) -> None:
    if not isinstance(val, str) or not val.strip():
        raise ValidationError(f"{name} must be a non-empty string")


@dataclass
class RosTime:
    sec: int = 0
    nanosec: int = 0

    def validate(self) -> None:
        if self.sec < 0:
            raise ValidationError(f"stamp.sec must be >= 0, got {self.sec}")
        if not (0 <= self.nanosec < 1_000_000_000):
            raise ValidationError(f"stamp.nanosec must be in [0, 1e9), got {self.nanosec}")

    def to_sec(self) -> float:
        return self.sec + self.nanosec * 1e-9

    @classmethod
    def from_sec(cls, t: float) -> "RosTime":
        if t < 0 or not math.isfinite(t):
            raise ValidationError(f"timestamp must be finite >= 0, got {t!r}")
        sec = int(t)
        nanosec = int(round((t - sec) * 1_000_000_000))
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        return cls(sec=sec, nanosec=nanosec)


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    def validate(self) -> None:
        _check_finite("pose.x", self.x)
        _check_finite("pose.y", self.y)
        _check_finite("pose.theta", self.theta)


@dataclass
class RobotStatus:
    stamp: RosTime
    robot_id: str
    order_id: str
    state: RobotState
    pose: Pose2D
    battery_soc: float
    dock_lateral_err_m: float = 0.0
    dock_yaw_err_rad: float = 0.0
    current_bay_id: str = ""
    rear_lidar_clear: bool = True
    error_code: ErrorCode = ErrorCode.OK

    def validate(self) -> None:
        self.stamp.validate()
        _check_non_empty("robot_id", self.robot_id)
        RobotState(self.state)
        self.pose.validate()
        _check_finite("battery_soc", self.battery_soc)
        if not (0.0 <= self.battery_soc <= 1.0):
            raise ValidationError(f"battery_soc must be in [0.0, 1.0], got {self.battery_soc}")
        _check_finite("dock_lateral_err_m", self.dock_lateral_err_m)
        _check_finite("dock_yaw_err_rad", self.dock_yaw_err_rad)
        ErrorCode(self.error_code)


@dataclass
class OrderStatus:
    stamp: RosTime
    order_id: str
    episode_id: str
    robot_id: str
    item_color: str
    state: OrderState
    pick_attempt: int = 0
    pack_attempt: int = 0
    error_code: ErrorCode = ErrorCode.OK

    def validate(self) -> None:
        self.stamp.validate()
        _check_non_empty("order_id", self.order_id)
        if self.item_color not in VALID_ITEM_COLORS:
            raise ValidationError(f"item_color must be in {sorted(VALID_ITEM_COLORS)}, got {self.item_color!r}")
        OrderState(self.state)
        if self.pick_attempt < 0 or self.pick_attempt > 10:
            raise ValidationError(f"pick_attempt out of range: {self.pick_attempt}")
        if self.pack_attempt < 0 or self.pack_attempt > 10:
            raise ValidationError(f"pack_attempt out of range: {self.pack_attempt}")
        ErrorCode(self.error_code)


@dataclass
class SafetyHeartbeat:
    stamp: RosTime
    node_name: str
    seq: int
    healthy: bool
    safe_pose_verified: bool
    max_joint_home_err_rad: float
    skill_idle: bool
    error_code: ErrorCode = ErrorCode.OK

    def validate(self) -> None:
        self.stamp.validate()
        _check_non_empty("node_name", self.node_name)
        if self.seq < 0:
            raise ValidationError(f"seq must be >= 0, got {self.seq}")
        _check_finite("max_joint_home_err_rad", self.max_joint_home_err_rad)
        if self.max_joint_home_err_rad < 0.0:
            raise ValidationError("max_joint_home_err_rad must be >= 0.0")
        ErrorCode(self.error_code)


@dataclass
class EStopState:
    stamp: RosTime
    estop_latched: bool
    resume_required: bool
    hardware_estop_active: bool
    fault_condition_active: bool
    latched_by: str = ""
    reason: str = ""
    error_code: ErrorCode = ErrorCode.OK

    def validate(self) -> None:
        self.stamp.validate()
        if self.estop_latched and not self.reason.strip():
            raise ValidationError("estop_latched=True requires a non-empty reason")
        ErrorCode(self.error_code)


@dataclass
class ConveyorSensorState:
    stamp: RosTime
    entry_detected: bool
    exit_detected: bool
    state: ConveyorBeltState
    running_elapsed_sec: float = 0.0
    active_order_id: str = ""
    error_code: ErrorCode = ErrorCode.OK

    def validate(self) -> None:
        self.stamp.validate()
        ConveyorBeltState(self.state)
        _check_finite("running_elapsed_sec", self.running_elapsed_sec)
        if self.running_elapsed_sec < 0.0:
            raise ValidationError("running_elapsed_sec must be >= 0.0")
        ErrorCode(self.error_code)


@dataclass
class EpisodeEvent:
    stamp: RosTime
    order_id: str
    episode_id: str
    robot_id: str
    bay_id: str
    attempt: int
    event_type: EpisodeEventType
    success: bool
    success_source: str
    policy_version: str
    git_commit: str
    env: str
    is_human_intervention: bool = False
    error_code: ErrorCode = ErrorCode.OK

    def validate(self) -> None:
        self.stamp.validate()
        _check_non_empty("order_id", self.order_id)
        _check_non_empty("episode_id", self.episode_id)
        _check_non_empty("robot_id", self.robot_id)
        _check_non_empty("bay_id", self.bay_id)
        if self.attempt < 1:
            raise ValidationError(f"attempt must be >= 1, got {self.attempt}")
        EpisodeEventType(self.event_type)
        if self.env not in VALID_ENVS:
            raise ValidationError(f"env must be in {sorted(VALID_ENVS)}, got {self.env!r}")
        ErrorCode(self.error_code)


@dataclass
class CellLockState:
    stamp: RosTime
    cell_ids: list[str] = field(default_factory=list)
    owner_robot_ids: list[str] = field(default_factory=list)
    occupied: list[bool] = field(default_factory=list)
    workspace_locked: list[bool] = field(default_factory=list)

    def validate(self) -> None:
        self.stamp.validate()
        n = len(self.cell_ids)
        if not (len(self.owner_robot_ids) == n and len(self.occupied) == n and len(self.workspace_locked) == n):
            raise ValidationError("CellLockState parallel arrays must have identical lengths")
        if len(set(self.cell_ids)) != n:
            raise ValidationError("cell_ids must contain unique IDs")


@dataclass
class ArmActionTarget:
    """20Hz learning-plane action target (/omx_pack/action).

    Units: position[0..3] = joint1..joint4 in rad; position[4] = gripper width in m (0.000 ~ 0.060 m).
    """

    stamp: RosTime
    episode_id: str
    position: tuple[float, float, float, float, float] | list[float]
    source: str
    is_human_intervention: bool = False

    def validate(self) -> None:
        self.stamp.validate()
        _check_non_empty("episode_id", self.episode_id)
        if len(self.position) != 5:
            raise ValidationError(f"ArmActionTarget.position must have length 5, got {len(self.position)}")
        for idx, val in enumerate(self.position):
            _check_finite(f"position[{idx}]", val)
        if not (0.0 <= float(self.position[4]) <= 0.060):
            raise ValidationError(f"position[4] (gripper width m) must be in [0.000, 0.060], got {self.position[4]}")
        if self.source not in VALID_ACTION_SOURCES:
            raise ValidationError(f"source must be in {sorted(VALID_ACTION_SOURCES)}, got {self.source!r}")


@dataclass
class SetConveyorStateRequest:
    target_state: ConveyorBeltState
    order_id: str
    requester: str

    def validate(self) -> None:
        ConveyorBeltState(self.target_state)
        _check_non_empty("requester", self.requester)


@dataclass
class SetConveyorStateResponse:
    accepted: bool
    current_state: ConveyorBeltState
    error_code: ErrorCode
    message: str = ""

    def validate(self) -> None:
        ConveyorBeltState(self.current_state)
        ErrorCode(self.error_code)


@dataclass
class TriggerEStopRequest:
    operator_id: str
    reason: str

    def validate(self) -> None:
        _check_non_empty("operator_id", self.operator_id)
        _check_non_empty("reason", self.reason)


@dataclass
class TriggerEStopResponse:
    accepted: bool
    message: str = ""

    def validate(self) -> None:
        if not isinstance(self.accepted, bool):
            raise ValidationError("accepted must be bool")


@dataclass
class ResetEStopRequest:
    operator_id: str
    confirm_clear: bool
    reason: str = ""

    def validate(self) -> None:
        if not isinstance(self.operator_id, str):
            raise ValidationError("operator_id must be a string")
        if not isinstance(self.confirm_clear, bool):
            raise ValidationError("confirm_clear must be a bool")


@dataclass
class ResetEStopResponse:
    success: bool
    estop_latched: bool
    error_code: ErrorCode
    message: str = ""

    def validate(self) -> None:
        ErrorCode(self.error_code)


@dataclass
class ResumeOperationRequest:
    operator_id: str

    def validate(self) -> None:
        if not isinstance(self.operator_id, str):
            raise ValidationError("operator_id must be a string")


@dataclass
class ResumeOperationResponse:
    success: bool
    error_code: ErrorCode
    message: str = ""

    def validate(self) -> None:
        ErrorCode(self.error_code)


@dataclass
class DockArucoGoal:
    aruco_id: int
    mode: DockMode
    target_dist_m: float
    timeout_sec: float = 15.0

    def validate(self) -> None:
        if self.aruco_id not in VALID_ARUCO_IDS:
            raise ValidationError(f"aruco_id must be in {sorted(VALID_ARUCO_IDS)}, got {self.aruco_id}")
        DockMode(self.mode)
        _check_finite("target_dist_m", self.target_dist_m)
        if not (0.05 <= self.target_dist_m <= 1.5):
            raise ValidationError(f"target_dist_m out of range [0.05, 1.5]: {self.target_dist_m}")
        _check_finite("timeout_sec", self.timeout_sec)
        if self.timeout_sec <= 0.0:
            raise ValidationError("timeout_sec must be > 0")


@dataclass
class DockArucoResult:
    success: bool
    lateral_err_m: float
    yaw_err_rad: float
    error_code: ErrorCode
    message: str = ""

    def validate(self) -> None:
        _check_finite("lateral_err_m", self.lateral_err_m)
        _check_finite("yaw_err_rad", self.yaw_err_rad)
        ErrorCode(self.error_code)


@dataclass
class DockArucoFeedback:
    dist_remaining_m: float
    lateral_err_m: float
    yaw_err_rad: float
    marker_visible: bool
    phase: str

    def validate(self) -> None:
        _check_finite("dist_remaining_m", self.dist_remaining_m)
        _check_finite("lateral_err_m", self.lateral_err_m)
        _check_finite("yaw_err_rad", self.yaw_err_rad)
        _check_non_empty("phase", self.phase)


@dataclass
class ExecuteSkillGoal:
    order_id: str
    episode_id: str
    robot_id: str
    bay_id: str
    attempt: int
    skill_name: str
    mode: SkillMode
    task_prompt: str
    timeout_sec: float = 25.0

    def validate(self) -> None:
        _check_non_empty("order_id", self.order_id)
        _check_non_empty("episode_id", self.episode_id)
        _check_non_empty("robot_id", self.robot_id)
        _check_non_empty("bay_id", self.bay_id)
        if self.attempt < 1 or self.attempt > 5:
            raise ValidationError(f"attempt must be in [1, 5], got {self.attempt}")
        _check_non_empty("skill_name", self.skill_name)
        SkillMode(self.mode)
        _check_finite("timeout_sec", self.timeout_sec)
        if self.timeout_sec <= 0.0:
            raise ValidationError("timeout_sec must be > 0")


@dataclass
class ExecuteSkillResult:
    success: bool
    error_code: ErrorCode
    duration_sec: float
    message: str = ""

    def validate(self) -> None:
        ErrorCode(self.error_code)
        _check_finite("duration_sec", self.duration_sec)
        if self.duration_sec < 0.0:
            raise ValidationError("duration_sec must be >= 0.0")


@dataclass
class ExecuteSkillFeedback:
    phase: str
    step_count: int
    is_human_intervention: bool = False

    def validate(self) -> None:
        _check_non_empty("phase", self.phase)
        if self.step_count < 0:
            raise ValidationError("step_count must be >= 0")


TOPIC_SPECS: dict[str, dict[str, Any]] = {
    # Safety plane (10~20Hz, Reliable)
    "/safety/estop": {"plane": "safety", "rate_hz": (10.0, 20.0), "reliability": "RELIABLE", "durability": "TRANSIENT_LOCAL", "schema": "prj_ros2_interfaces/msg/EStopState"},
    "/fms/heartbeat": {"plane": "safety", "rate_hz": (10.0, 20.0), "reliability": "RELIABLE", "durability": "VOLATILE", "watchdog_ms": 500.0, "schema": "prj_ros2_interfaces/msg/SafetyHeartbeat"},
    "/conveyor/heartbeat": {"plane": "safety", "rate_hz": (10.0, 20.0), "reliability": "RELIABLE", "durability": "VOLATILE", "watchdog_ms": 500.0, "schema": "prj_ros2_interfaces/msg/SafetyHeartbeat"},
    "/omx_pick/heartbeat": {"plane": "safety", "rate_hz": (10.0, 20.0), "reliability": "RELIABLE", "durability": "VOLATILE", "watchdog_ms": 500.0, "schema": "prj_ros2_interfaces/msg/SafetyHeartbeat"},
    "/omx_pack/heartbeat": {"plane": "safety", "rate_hz": (10.0, 20.0), "reliability": "RELIABLE", "durability": "VOLATILE", "watchdog_ms": 500.0, "schema": "prj_ros2_interfaces/msg/SafetyHeartbeat"},
    "/conveyor/sensor_state": {"plane": "safety", "rate_hz": (10.0, 20.0), "reliability": "RELIABLE", "durability": "VOLATILE", "schema": "prj_ros2_interfaces/msg/ConveyorSensorState"},
    # Telemetry plane (1~5Hz)
    "/fms/robot_status": {"plane": "telemetry", "rate_hz": (1.0, 5.0), "reliability": "RELIABLE", "durability": "VOLATILE", "schema": "prj_ros2_interfaces/msg/RobotStatus"},
    "/fms/order_status": {"plane": "telemetry", "rate_hz": (1.0, 5.0), "reliability": "RELIABLE", "durability": "TRANSIENT_LOCAL", "schema": "prj_ros2_interfaces/msg/OrderStatus"},
    "/fms/cell_locks": {"plane": "telemetry", "rate_hz": (1.0, 5.0), "reliability": "RELIABLE", "durability": "TRANSIENT_LOCAL", "schema": "prj_ros2_interfaces/msg/CellLockState"},
    # Learning plane (20Hz unified)
    "/omx_pack/action": {"plane": "learning", "rate_hz": (20.0, 20.0), "reliability": "RELIABLE", "durability": "VOLATILE", "schema": "prj_ros2_interfaces/msg/ArmActionTarget"},
    "/omx_pack/episode_event": {"plane": "learning", "rate_hz": (0.0, 20.0), "reliability": "RELIABLE", "durability": "TRANSIENT_LOCAL", "schema": "prj_ros2_interfaces/msg/EpisodeEvent"},
    "/omx_pack/joint_states": {"plane": "learning", "rate_hz": (20.0, 20.0), "reliability": "RELIABLE", "durability": "VOLATILE", "schema": "sensor_msgs/msg/JointState"},
    "/omx_pack/camera_overhead/compressed": {"plane": "learning", "rate_hz": (20.0, 20.0), "reliability": "BEST_EFFORT", "durability": "VOLATILE", "schema": "sensor_msgs/msg/CompressedImage"},
    "/omx_pack/camera_wrist/compressed": {"plane": "learning", "rate_hz": (20.0, 20.0), "reliability": "BEST_EFFORT", "durability": "VOLATILE", "schema": "sensor_msgs/msg/CompressedImage"},
}
