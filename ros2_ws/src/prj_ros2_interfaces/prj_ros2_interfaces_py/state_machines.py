"""Decoupled OrderState / RobotState machines and ISO 13850 Fail-Closed SafetyLatchController."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from .enums import (
    ConveyorBeltState,
    ErrorCode,
    OrderState,
    RobotState,
    SAFE_POSE_Q_RAD,
    SAFE_POSE_TOL_RAD,
)
from .messages import (
    ConveyorSensorState,
    EStopState,
    ResetEStopRequest,
    ResetEStopResponse,
    ResumeOperationRequest,
    ResumeOperationResponse,
    RosTime,
    SafetyHeartbeat,
    SetConveyorStateRequest,
    SetConveyorStateResponse,
    TriggerEStopRequest,
    TriggerEStopResponse,
)


class TransitionError(RuntimeError):
    """Raised on an illegal state transition or safety interlock violation."""


ORDER_TRANSITIONS: dict[OrderState, frozenset[OrderState]] = {
    OrderState.CREATED: frozenset({OrderState.ASSIGNED, OrderState.CANCELLED}),
    OrderState.ASSIGNED: frozenset({OrderState.PICKING, OrderState.CANCELLED, OrderState.FAILED}),
    OrderState.PICKING: frozenset({OrderState.IN_TRANSIT, OrderState.FAILED, OrderState.CANCELLED}),
    OrderState.IN_TRANSIT: frozenset({OrderState.PACKING, OrderState.FAILED, OrderState.CANCELLED}),
    OrderState.PACKING: frozenset({OrderState.CONVEYOR_OUT, OrderState.FAILED, OrderState.CANCELLED}),
    OrderState.CONVEYOR_OUT: frozenset({OrderState.COMPLETED, OrderState.FAILED}),
    OrderState.COMPLETED: frozenset(),
    OrderState.CANCELLED: frozenset(),
    OrderState.FAILED: frozenset(),
}

ROBOT_TRANSITIONS: dict[RobotState, frozenset[RobotState]] = {
    RobotState.CHARGING: frozenset({RobotState.WAIT_CLEAR, RobotState.ESTOP_LATCHED, RobotState.FAULT}),
    RobotState.WAIT_CLEAR: frozenset(
        {RobotState.UNDOCKING, RobotState.RECOVERING, RobotState.ESTOP_LATCHED, RobotState.FAULT}
    ),
    RobotState.UNDOCKING: frozenset(
        {
            RobotState.NAV_TO_WAIT,
            RobotState.NAV_TO_BAY,
            RobotState.NAV_TO_CHARGE,
            RobotState.RECOVERING,
            RobotState.ESTOP_LATCHED,
            RobotState.FAULT,
        }
    ),
    RobotState.NAV_TO_WAIT: frozenset(
        {RobotState.NAV_TO_BAY, RobotState.NAV_TO_CHARGE, RobotState.RECOVERING, RobotState.ESTOP_LATCHED, RobotState.FAULT}
    ),
    RobotState.NAV_TO_BAY: frozenset(
        {RobotState.DOCKING, RobotState.NAV_TO_WAIT, RobotState.RECOVERING, RobotState.ESTOP_LATCHED, RobotState.FAULT}
    ),
    RobotState.DOCKING: frozenset(
        {
            RobotState.DOCKED_PICK,
            RobotState.DOCKED_PACK,
            RobotState.CHARGING,
            RobotState.RECOVERING,
            RobotState.ESTOP_LATCHED,
            RobotState.FAULT,
        }
    ),
    RobotState.DOCKED_PICK: frozenset(
        {RobotState.WAIT_CLEAR, RobotState.EVICTING, RobotState.ESTOP_LATCHED, RobotState.FAULT}
    ),
    RobotState.DOCKED_PACK: frozenset(
        {RobotState.WAIT_CLEAR, RobotState.EVICTING, RobotState.ESTOP_LATCHED, RobotState.FAULT}
    ),
    RobotState.NAV_TO_CHARGE: frozenset(
        {RobotState.DOCKING, RobotState.RECOVERING, RobotState.ESTOP_LATCHED, RobotState.FAULT}
    ),
    RobotState.RECOVERING: frozenset(
        {
            RobotState.CHARGING,
            RobotState.NAV_TO_WAIT,
            RobotState.NAV_TO_BAY,
            RobotState.NAV_TO_CHARGE,
            RobotState.WAIT_CLEAR,
            RobotState.ESTOP_LATCHED,
            RobotState.FAULT,
        }
    ),
    RobotState.EVICTING: frozenset(
        {RobotState.WAIT_CLEAR, RobotState.UNDOCKING, RobotState.RECOVERING, RobotState.ESTOP_LATCHED, RobotState.FAULT}
    ),
    # ISO 13850: ESTOP_LATCHED may ONLY exit into RECOVERING (never directly into motion/charging)
    RobotState.ESTOP_LATCHED: frozenset({RobotState.RECOVERING}),
    RobotState.FAULT: frozenset({RobotState.RECOVERING, RobotState.ESTOP_LATCHED}),
}


@dataclass
class OrderStateMachine:
    """Decoupled order lifecycle; CONVEYOR_OUT is never blocked by AMR WAIT_CLEAR."""

    order_id: str
    item_color: str
    state: OrderState = OrderState.CREATED
    robot_id: str = ""
    episode_id: str = ""
    pick_attempt: int = 0
    pack_attempt: int = 0
    error_code: ErrorCode = ErrorCode.OK
    history: list[OrderState] = field(default_factory=lambda: [OrderState.CREATED])

    def transition(self, next_state: OrderState, error_code: ErrorCode = ErrorCode.OK) -> OrderState:
        if next_state not in ORDER_TRANSITIONS[self.state]:
            raise TransitionError(
                f"Order {self.order_id}: illegal transition {self.state.name} -> {next_state.name}"
            )
        self.state = next_state
        self.error_code = error_code
        self.history.append(next_state)
        return self.state

    def record_pack_failure(self, max_attempts: int = 2) -> bool:
        """Record a packing attempt failure. Returns True when max attempts reached (eviction required)."""
        if self.state != OrderState.PACKING:
            raise TransitionError(f"Order {self.order_id}: pack failure only valid in PACKING, got {self.state.name}")
        self.pack_attempt += 1
        if self.pack_attempt >= max_attempts:
            self.transition(OrderState.FAILED, ErrorCode.DOUBLE_FAIL_EVICTION)
            return True
        return False

    def record_pick_failure(self, max_attempts: int = 2) -> bool:
        """Record a picking attempt failure. Returns True when max attempts reached (eviction required)."""
        if self.state != OrderState.PICKING:
            raise TransitionError(f"Order {self.order_id}: pick failure only valid in PICKING, got {self.state.name}")
        self.pick_attempt += 1
        if self.pick_attempt >= max_attempts:
            self.transition(OrderState.FAILED, ErrorCode.DOUBLE_FAIL_EVICTION)
            return True
        return False


@dataclass
class RobotStateMachine:
    """Decoupled AMR state machine enforcing ISO 13850 Reset != Restart & battery chain dispatch."""

    robot_id: str
    state: RobotState = RobotState.CHARGING
    battery_soc: float = 1.0
    current_bay_id: str = "CHG_1"
    carrying_order_id: str = ""
    error_code: ErrorCode = ErrorCode.OK
    history: list[RobotState] = field(default_factory=lambda: [RobotState.CHARGING])

    def transition(
        self,
        next_state: RobotState,
        *,
        estop_reset_authorized: bool = False,
        operation_resumed: bool = False,
        wait_clear_authorized: bool = False,
        safe_pose_verified: bool = False,
        error_code: ErrorCode = ErrorCode.OK,
    ) -> RobotState:
        if next_state not in ROBOT_TRANSITIONS[self.state]:
            raise TransitionError(
                f"Robot {self.robot_id}: illegal transition {self.state.name} -> {next_state.name}"
            )
        # ISO 13850 step 1: ESTOP_LATCHED -> RECOVERING requires explicit ResetEStop authorization
        if self.state == RobotState.ESTOP_LATCHED and not estop_reset_authorized:
            raise TransitionError(
                f"Robot {self.robot_id}: cannot leave ESTOP_LATCHED without explicit ResetEStop authorization"
            )
        # ISO 13850 step 2: RECOVERING -> operational state requires estop_latched==False AND resume_required==False
        if (
            self.state == RobotState.RECOVERING
            and next_state not in (RobotState.ESTOP_LATCHED, RobotState.FAULT)
            and not operation_resumed
        ):
            raise TransitionError(
                f"Robot {self.robot_id}: RECOVERING -> {next_state.name} denied until resume_operation completes"
            )
        # Any transition into UNDOCKING (WAIT_CLEAR -> UNDOCKING, EVICTING -> UNDOCKING) requires 3-way interlock approval
        if next_state == RobotState.UNDOCKING and not wait_clear_authorized:
            raise TransitionError(
                f"Robot {self.robot_id}: {self.state.name} -> UNDOCKING denied without 3-way interlock approval"
            )
        # Entering EVICTING from docked bay requires arm SAFE_POSE verification first
        if next_state == RobotState.EVICTING and not safe_pose_verified:
            raise TransitionError(
                f"Robot {self.robot_id}: EVICTING denied until bay arm SAFE_POSE is verified"
            )
        self.state = next_state
        self.error_code = error_code
        self.history.append(next_state)
        return self.state

    def can_chain_dispatch(
        self,
        next_order_soc_cost: float,
        return_charge_soc_cost: float,
        safety_margin: float = 0.15,
    ) -> bool:
        """PLAN.md §2.2.4: SOC >= next_order + return_charge + 15% safety margin."""
        return self.battery_soc >= (next_order_soc_cost + return_charge_soc_cost + safety_margin)


@dataclass(frozen=True)
class WaitClearEvaluation:
    permitted: bool
    arm_safe_pose_ok: bool
    staging_cell_free_ok: bool
    rear_lidar_clear_ok: bool
    aging_boost: bool
    deadlock_recovery_triggered: bool
    reason: str


class SafetyLatchController:
    """Single source of truth for ISO 13850 Fail-Closed Safety Plane (Reset != Restart)."""

    WATCHDOG_TIMEOUT_SEC: float = 0.500
    SAFE_POSE_Q_RAD: tuple[float, float, float, float] = SAFE_POSE_Q_RAD
    SAFE_POSE_TOL_RAD: float = SAFE_POSE_TOL_RAD
    CONVEYOR_MAX_RUN_SEC: float = 6.0
    WAIT_CLEAR_AGING_SEC: float = 15.0
    WAIT_CLEAR_DEADLOCK_SEC: float = 30.0
    REQUIRED_HEARTBEAT_NODES: tuple[str, ...] = ("fms", "conveyor", "omx_pick", "omx_pack")
    REGISTERED_BAYS: frozenset[str] = frozenset({"CHG_1", "CHG_2", "CHG_3", "PICK_A", "PICK_B", "PACK_A"})
    BAY_TO_ARM: dict[str, str] = {
        "PICK_A": "omx_pick",
        "PICK_B": "omx_pick",
        "PACK_A": "omx_pack",
    }
    ARM_WORKSPACE_GROUPS: dict[str, tuple[str, ...]] = {
        "omx_pick": ("omx_pick", "PICK_A", "PICK_B"),
        "omx_pack": ("omx_pack", "PACK_A"),
    }

    def __init__(self, initial_time_sec: float = 0.0) -> None:
        self._boot_time_sec: float = initial_time_sec
        self._estop_latched: bool = False
        self._resume_required: bool = False
        self._hardware_estop_active: bool = False
        self._active_faults: dict[str, str] = {}
        self._latched_by: str = ""
        self._latch_reason: str = ""
        self._last_error: ErrorCode = ErrorCode.OK

        # Fail-Closed boot: all 4 required safety heartbeats start unreceived (None)
        self._heartbeats: dict[str, Optional[SafetyHeartbeat]] = {
            node: None for node in self.REQUIRED_HEARTBEAT_NODES
        }
        self._heartbeat_rx_time: dict[str, Optional[float]] = {
            node: None for node in self.REQUIRED_HEARTBEAT_NODES
        }

        # Conveyor stop-and-go latch state
        self._conveyor_state: ConveyorBeltState = ConveyorBeltState.STOPPED
        self._conveyor_start_time: Optional[float] = None
        self._conveyor_running_elapsed: float = 0.0
        self._conveyor_order_id: str = ""

        # Cell locks & bidirectional workspace mutual exclusion
        self._cell_locks: dict[str, str] = {}  # cell_id -> owner_robot_id
        self._workspace_locks: set[str] = set()  # arm/bay locked during active arm motion
        self._bay_amr_transit: set[str] = set()  # bay_ids where an AMR is actively DOCKING or UNDOCKING

    @staticmethod
    def check_safe_pose_vector(q_rad: tuple[float, float, float, float]) -> tuple[bool, float]:
        """Checks joint vector against frozen SAFE_POSE_Q_RAD = (0.0, -1.05, 0.35, 0.70) +/- 0.03 rad."""
        max_err = max(abs(qi - hi) for qi, hi in zip(q_rad, SAFE_POSE_Q_RAD))
        return max_err <= SAFE_POSE_TOL_RAD, float(max_err)

    @property
    def estop_latched(self) -> bool:
        return self._estop_latched

    @property
    def resume_required(self) -> bool:
        return self._resume_required

    @property
    def active_faults(self) -> list[str]:
        return sorted(self._active_faults.keys())

    @property
    def conveyor_state(self) -> ConveyorBeltState:
        return self._conveyor_state

    def is_heartbeat_fresh(self, node_name: str, now_sec: float) -> bool:
        hb = self._heartbeats.get(node_name)
        rx_t = self._heartbeat_rx_time.get(node_name)
        if hb is None or rx_t is None or not hb.healthy:
            return False
        age = now_sec - rx_t
        return 0.0 <= age <= self.WATCHDOG_TIMEOUT_SEC

    def all_heartbeats_fresh(self, now_sec: float) -> bool:
        return all(self.is_heartbeat_fresh(n, now_sec) for n in self.REQUIRED_HEARTBEAT_NODES)

    def get_estop_state(self, now_sec: float) -> EStopState:
        return EStopState(
            stamp=RosTime.from_sec(now_sec),
            estop_latched=self._estop_latched,
            resume_required=self._resume_required,
            hardware_estop_active=self._hardware_estop_active,
            fault_condition_active=bool(self._active_faults),
            latched_by=self._latched_by,
            reason=self._latch_reason,
            error_code=self._last_error,
        )

    def trigger_estop(
        self,
        source: str,
        reason: str,
        *,
        persistent_fault: bool = False,
        hardware: bool = False,
        error_code: ErrorCode = ErrorCode.ESTOP_LATCHED,
    ) -> None:
        """Latches E-Stop + sets resume_required=True.

        Momentary SW triggers (`persistent_fault=False, hardware=False`) do NOT remain stuck in
        `_active_faults`, allowing explicit Reset -> Resume once safe. Persistent hardware E-Stop
        pins or injected fault conditions (`persistent_fault=True`) block Reset until cleared.
        """
        self._estop_latched = True
        self._resume_required = True
        if hardware:
            self._hardware_estop_active = True
        if persistent_fault or hardware:
            self._active_faults[source] = reason
        if not self._latched_by:
            self._latched_by = source
            self._latch_reason = reason
        self._last_error = error_code
        if self._conveyor_state != ConveyorBeltState.FAULT:
            self._conveyor_state = ConveyorBeltState.ESTOP
        self._conveyor_start_time = None

    def trigger_estop_service(self, req: TriggerEStopRequest) -> TriggerEStopResponse:
        """1st-class `/safety/trigger_estop` service handler (momentary SW E-Stop event)."""
        req.validate()
        self.trigger_estop(
            source=req.operator_id,
            reason=req.reason,
            persistent_fault=False,
            hardware=False,
            error_code=ErrorCode.ESTOP_LATCHED,
        )
        return TriggerEStopResponse(
            accepted=True,
            message=f"E-Stop latched by {req.operator_id}: {req.reason}",
        )

    def clear_fault_condition(self, source: str, *, clear_hardware: bool = False) -> None:
        """Clears an underlying persistent fault cause ONLY; estop_latched & resume_required remain True."""
        self._active_faults.pop(source, None)
        if clear_hardware:
            self._hardware_estop_active = False

    @property
    def watchdog_timeout_sec(self) -> float:
        return self.WATCHDOG_TIMEOUT_SEC

    def ingest_heartbeat(
        self,
        hb: SafetyHeartbeat,
        now_sec: float,
        *,
        strict_monotonic: bool = False,
    ) -> bool:
        """Ingests a safety heartbeat. Rejects regressed sequence numbers (returns False without refreshing watchdog)."""
        hb.validate()
        prev_hb = self._heartbeats.get(hb.node_name)
        if prev_hb is not None:
            if hb.seq < prev_hb.seq or (strict_monotonic and hb.seq <= prev_hb.seq):
                return False
        prev_ts = self._heartbeat_rx_time.get(hb.node_name)
        gap_expired = prev_ts is not None and (now_sec - prev_ts) > self.WATCHDOG_TIMEOUT_SEC
        self._heartbeats[hb.node_name] = hb
        self._heartbeat_rx_time[hb.node_name] = now_sec
        if gap_expired:
            assert prev_ts is not None
            self.trigger_estop(
                source=f"watchdog:{hb.node_name}",
                reason=(
                    f"Heartbeat gap exceeded 500ms for {hb.node_name} "
                    f"({(now_sec - prev_ts) * 1000.0:.1f}ms > 500ms)"
                ),
                persistent_fault=not hb.healthy,
                error_code=ErrorCode.WATCHDOG_TIMEOUT,
            )
        if not hb.healthy:
            self.trigger_estop(
                source=f"heartbeat:{hb.node_name}",
                reason=f"Node {hb.node_name} reported healthy=False",
                persistent_fault=True,
                error_code=ErrorCode.WATCHDOG_TIMEOUT,
            )
        else:
            self._active_faults.pop(f"watchdog:{hb.node_name}", None)
            self._active_faults.pop(f"heartbeat:{hb.node_name}", None)
        return True

    def check_watchdogs(self, now_sec: float) -> list[str]:
        """Checks 500ms Watchdog for all 4 required safety nodes; latches E-Stop on expiry."""
        expired: list[str] = []
        for node in self.REQUIRED_HEARTBEAT_NODES:
            rx_t = self._heartbeat_rx_time[node]
            if rx_t is None:
                # Fail-Closed: unreceived node expires once >500ms past boot
                if (now_sec - self._boot_time_sec) > self.WATCHDOG_TIMEOUT_SEC:
                    expired.append(node)
                    self.trigger_estop(
                        source=f"watchdog:{node}",
                        reason=f"Initial heartbeat never received for {node} (>500ms after boot)",
                        persistent_fault=True,
                        error_code=ErrorCode.WATCHDOG_TIMEOUT,
                    )
                continue
            age = now_sec - rx_t
            if age > self.WATCHDOG_TIMEOUT_SEC:
                expired.append(node)
                self.trigger_estop(
                    source=f"watchdog:{node}",
                    reason=f"Watchdog expired for {node} ({age * 1000.0:.1f}ms > 500ms)",
                    persistent_fault=True,
                    error_code=ErrorCode.WATCHDOG_TIMEOUT,
                )
        return expired

    def reset_estop(self, req: ResetEStopRequest, now_sec: float) -> ResetEStopResponse:
        """ISO 13850 Step 1 (`/safety/reset_estop`): clears estop_latched, KEEPS resume_required=True."""
        req.validate()
        expired = self.check_watchdogs(now_sec)
        if not req.confirm_clear or not req.operator_id.strip():
            return ResetEStopResponse(
                success=False,
                estop_latched=self._estop_latched,
                error_code=ErrorCode.ESTOP_RESET_DENIED_UNCONFIRMED,
                message="Reset denied: operator_id and confirm_clear=True are mandatory (ISO 13850).",
            )
        if not self.all_heartbeats_fresh(now_sec):
            missing = [n for n in self.REQUIRED_HEARTBEAT_NODES if not self.is_heartbeat_fresh(n, now_sec)]
            return ResetEStopResponse(
                success=False,
                estop_latched=self._estop_latched,
                error_code=ErrorCode.HEARTBEAT_NOT_RECEIVED,
                message=f"Reset denied: stale/missing safety heartbeats ({missing}).",
            )
        if self._hardware_estop_active or self._active_faults or expired:
            return ResetEStopResponse(
                success=False,
                estop_latched=self._estop_latched,
                error_code=ErrorCode.ESTOP_RESET_DENIED_FAULT_ACTIVE,
                message=f"Reset denied: active faults remain ({self.active_faults}).",
            )
        self._estop_latched = False
        # ISO 13850 Reset != Restart: keep resume_required=True until explicit resume_operation
        self._resume_required = True
        self._latched_by = ""
        self._latch_reason = ""
        self._last_error = ErrorCode.OK
        if self._conveyor_state in (ConveyorBeltState.ESTOP, ConveyorBeltState.FAULT):
            self._conveyor_state = ConveyorBeltState.STOPPED
            self._conveyor_running_elapsed = 0.0
            self._conveyor_start_time = None
            self._conveyor_order_id = ""
        return ResetEStopResponse(
            success=True,
            estop_latched=False,
            error_code=ErrorCode.OK,
            message=f"E-Stop latch cleared by {req.operator_id}; resume_operation required to restart.",
        )

    def resume_operation(self, req: ResumeOperationRequest, now_sec: float) -> ResumeOperationResponse:
        """ISO 13850 Step 2 (`/safety/resume_operation`): clears resume_required Hold."""
        req.validate()
        expired = self.check_watchdogs(now_sec)
        if not req.operator_id.strip():
            return ResumeOperationResponse(
                success=False,
                error_code=ErrorCode.INVALID_ARGUMENT,
                message="Resume denied: operator_id must be non-empty.",
            )
        if self._estop_latched:
            return ResumeOperationResponse(
                success=False,
                error_code=ErrorCode.ESTOP_LATCHED,
                message="Resume denied: E-Stop is still latched (call reset_estop first).",
            )
        if not self.all_heartbeats_fresh(now_sec):
            missing = [n for n in self.REQUIRED_HEARTBEAT_NODES if not self.is_heartbeat_fresh(n, now_sec)]
            return ResumeOperationResponse(
                success=False,
                error_code=ErrorCode.HEARTBEAT_NOT_RECEIVED,
                message=f"Resume denied: stale/missing safety heartbeats ({missing}).",
            )
        if self._hardware_estop_active or self._active_faults or expired:
            return ResumeOperationResponse(
                success=False,
                error_code=ErrorCode.ESTOP_RESET_DENIED_FAULT_ACTIVE,
                message=f"Resume denied: active faults remain ({self.active_faults}).",
            )
        self._resume_required = False
        return ResumeOperationResponse(
            success=True,
            error_code=ErrorCode.OK,
            message=f"Operation resumed by {req.operator_id}.",
        )

    def is_arm_safe_pose(self, arm_node: str, now_sec: float) -> bool:
        """Fail-Closed SAFE_POSE verification: fresh heartbeat + <=0.03 rad home error + skill_idle."""
        if not self.all_heartbeats_fresh(now_sec):
            return False
        if not self.is_heartbeat_fresh(arm_node, now_sec):
            return False
        hb = self._heartbeats[arm_node]
        assert hb is not None
        return (
            hb.healthy
            and hb.safe_pose_verified
            and hb.max_joint_home_err_rad <= self.SAFE_POSE_TOL_RAD
            and hb.skill_idle
        )

    def can_omx_pack_place_on_conveyor(self, now_sec: float) -> bool:
        """Fail-Closed check: omx_pack placement forbidden unless fresh HBs, no E-Stop/Hold, and belt STOPPED."""
        self.check_watchdogs(now_sec)
        if self._estop_latched or self._resume_required:
            return False
        if not self.all_heartbeats_fresh(now_sec):
            return False
        return self._conveyor_state == ConveyorBeltState.STOPPED

    def set_bay_amr_transit(self, bay_id: str, active: bool) -> None:
        """Tracks whether an AMR is actively DOCKING into or UNDOCKING from `bay_id` (bidirectional Workspace Lock)."""
        key = bay_id.strip().upper()
        if active:
            self._bay_amr_transit.add(key)
        else:
            self._bay_amr_transit.discard(key)

    def is_arm_zone_in_amr_transit(self, zone_id: str) -> bool:
        """Returns True if any bay sharing the same arm workspace has an AMR actively DOCKING/UNDOCKING."""
        key = zone_id.strip().upper()
        if key in self._bay_amr_transit:
            return True
        arm = self.BAY_TO_ARM.get(key, zone_id)
        group = self.ARM_WORKSPACE_GROUPS.get(arm, ())
        return any(g.upper() in self._bay_amr_transit for g in group)

    def can_execute_arm_skill(
        self,
        *,
        bay_id: str,
        amr_docked: bool,
        amr_cmd_vel_zero: bool,
        conveyor_stopped: bool,
        now_sec: float,
    ) -> bool:
        """Checks full safety preconditions + bidirectional AMR-transit Workspace Lock before /omx_*/execute_skill."""
        self.check_watchdogs(now_sec)
        if self._estop_latched or self._resume_required:
            return False
        if not self.all_heartbeats_fresh(now_sec):
            return False
        bay_key = bay_id.strip().upper()
        if bay_key not in self.BAY_TO_ARM:
            return False
        if not (amr_docked and amr_cmd_vel_zero):
            return False
        # Bidirectional Workspace Lock: forbid arm motion while ANY AMR in the shared arm zone is DOCKING/UNDOCKING
        if self.is_arm_zone_in_amr_transit(bay_key):
            return False
        if bay_key.startswith("PACK"):
            if not (conveyor_stopped and self._conveyor_state == ConveyorBeltState.STOPPED):
                return False
        return True

    def set_conveyor_state(self, req: SetConveyorStateRequest, now_sec: float) -> SetConveyorStateResponse:
        """`/conveyor/set_state` service handler gated by safety interlocks."""
        req.validate()
        self.check_watchdogs(now_sec)
        if self._estop_latched:
            return SetConveyorStateResponse(
                accepted=False,
                current_state=self._conveyor_state,
                error_code=ErrorCode.ESTOP_LATCHED,
                message="Denied: E-Stop latched.",
            )
        if not self.all_heartbeats_fresh(now_sec):
            return SetConveyorStateResponse(
                accepted=False,
                current_state=self._conveyor_state,
                error_code=ErrorCode.HEARTBEAT_NOT_RECEIVED,
                message="Denied: Fail-Closed waiting for all 4 safety heartbeats.",
            )
        if req.target_state == ConveyorBeltState.STOPPED:
            if self._conveyor_state in (ConveyorBeltState.RUNNING, ConveyorBeltState.STOPPED):
                self._conveyor_state = ConveyorBeltState.STOPPED
                self._conveyor_start_time = None
                self._conveyor_order_id = ""
                return SetConveyorStateResponse(True, self._conveyor_state, ErrorCode.OK, "Conveyor stopped.")
            return SetConveyorStateResponse(False, self._conveyor_state, ErrorCode.CONVEYOR_TIMEOUT_FAULT, "Fault active.")
        if req.target_state == ConveyorBeltState.RUNNING:
            if self._resume_required:
                return SetConveyorStateResponse(
                    accepted=False,
                    current_state=self._conveyor_state,
                    error_code=ErrorCode.RESUME_REQUIRED,
                    message="Denied: resume_operation required after E-Stop reset (ISO 13850).",
                )
            if not self.is_arm_safe_pose("omx_pack", now_sec):
                return SetConveyorStateResponse(
                    accepted=False,
                    current_state=self._conveyor_state,
                    error_code=ErrorCode.CONVEYOR_START_INTERLOCK_DENIED,
                    message="Denied: omx_pack SAFE_POSE not verified.",
                )
            self._conveyor_state = ConveyorBeltState.RUNNING
            self._conveyor_start_time = now_sec
            self._conveyor_order_id = req.order_id
            return SetConveyorStateResponse(True, self._conveyor_state, ErrorCode.OK, "Conveyor latched RUNNING.")
        return SetConveyorStateResponse(False, self._conveyor_state, ErrorCode.INVALID_ARGUMENT, "Unsupported target state.")

    def update_conveyor(
        self,
        *,
        entry_detected: bool,
        exit_detected: bool,
        now_sec: float,
        order_id: str = "",
    ) -> ConveyorSensorState:
        """Stop-and-Go latch dual interlock; never auto-starts under Fail-Closed or resume_required."""
        self.check_watchdogs(now_sec)
        if self._estop_latched:
            if self._conveyor_state != ConveyorBeltState.FAULT:
                self._conveyor_state = ConveyorBeltState.ESTOP
            self._conveyor_start_time = None
            return ConveyorSensorState(
                stamp=RosTime.from_sec(now_sec),
                entry_detected=entry_detected,
                exit_detected=exit_detected,
                state=self._conveyor_state,
                running_elapsed_sec=self._conveyor_running_elapsed,
                active_order_id=self._conveyor_order_id,
                error_code=self._last_error,
            )

        error_code = ErrorCode.OK
        if self._conveyor_state == ConveyorBeltState.STOPPED:
            self._conveyor_running_elapsed = 0.0
            if entry_detected:
                if not self.all_heartbeats_fresh(now_sec):
                    error_code = ErrorCode.HEARTBEAT_NOT_RECEIVED
                elif self._resume_required:
                    error_code = ErrorCode.RESUME_REQUIRED
                elif self.is_arm_safe_pose("omx_pack", now_sec):
                    self._conveyor_state = ConveyorBeltState.RUNNING
                    self._conveyor_start_time = now_sec
                    self._conveyor_order_id = order_id
                else:
                    error_code = ErrorCode.CONVEYOR_START_INTERLOCK_DENIED
        elif self._conveyor_state == ConveyorBeltState.RUNNING:
            assert self._conveyor_start_time is not None
            self._conveyor_running_elapsed = max(0.0, now_sec - self._conveyor_start_time)
            if exit_detected:
                self._conveyor_state = ConveyorBeltState.STOPPED
                self._conveyor_start_time = None
                self._conveyor_order_id = ""
            elif self._conveyor_running_elapsed >= self.CONVEYOR_MAX_RUN_SEC - 1e-9:
                self._conveyor_state = ConveyorBeltState.FAULT
                self._conveyor_start_time = None
                error_code = ErrorCode.CONVEYOR_TIMEOUT_FAULT
                self.trigger_estop(
                    source="conveyor:timeout",
                    reason=f"Conveyor run exceeded {self.CONVEYOR_MAX_RUN_SEC:.1f}s timeout without exit detection",
                    persistent_fault=True,
                    error_code=ErrorCode.CONVEYOR_TIMEOUT_FAULT,
                )

        return ConveyorSensorState(
            stamp=RosTime.from_sec(now_sec),
            entry_detected=entry_detected,
            exit_detected=exit_detected,
            state=self._conveyor_state,
            running_elapsed_sec=self._conveyor_running_elapsed,
            active_order_id=self._conveyor_order_id,
            error_code=error_code,
        )

    def lock_cell(self, cell_id: str, robot_id: str) -> bool:
        owner = self._cell_locks.get(cell_id)
        if owner is not None and owner != robot_id:
            return False
        self._cell_locks[cell_id] = robot_id
        return True

    def unlock_cell(self, cell_id: str, robot_id: str) -> None:
        if self._cell_locks.get(cell_id) == robot_id:
            del self._cell_locks[cell_id]

    def get_cell_owner(self, cell_id: str) -> Optional[str]:
        return self._cell_locks.get(cell_id)

    def set_workspace_lock(self, zone_id: str, locked: bool) -> None:
        if locked:
            self._workspace_locks.add(zone_id)
        else:
            self._workspace_locks.discard(zone_id)

    def is_workspace_locked(self, zone_id: str) -> bool:
        if zone_id in self._workspace_locks:
            return True
        # Check shared arm/bay workspace group (e.g. PICK_A motion locks PICK_B & omx_pick)
        arm = self.BAY_TO_ARM.get(zone_id.upper(), zone_id)
        group = self.ARM_WORKSPACE_GROUPS.get(arm, ())
        return any(key in self._workspace_locks for key in group)

    def can_enter_bay(self, bay_id: str, now_sec: float) -> tuple[bool, str]:
        """Workspace Lock & Fail-Closed gate for AMR docking entry (STAGE_* -> PICK_A/B, PACK_A, CHG_*).

        Blocks entry into a bay or its adjacent shared-arm bay (e.g. PICK_B while omx_pick works on
        PICK_A) whenever the serving arm is not in verified SAFE_POSE or workspace lock is active.
        """
        self.check_watchdogs(now_sec)
        if self._estop_latched:
            return False, "Blocked: ESTOP_LATCHED active"
        if self._resume_required:
            return False, "Blocked: resume_operation required (ISO 13850)"
        if not self.all_heartbeats_fresh(now_sec):
            return False, "Blocked: Fail-Closed awaiting all 4 safety heartbeats"

        bay_key = bay_id.strip().upper()
        if bay_key not in self.REGISTERED_BAYS:
            return False, f"Blocked: unregistered bay_id {bay_id!r}"
        arm_node = self.BAY_TO_ARM.get(bay_key)
        if arm_node is not None:
            if not self.is_arm_safe_pose(arm_node, now_sec):
                return False, f"Blocked: {arm_node} not in verified SAFE_POSE for {bay_key} entry"
            if self.is_workspace_locked(bay_key) or self.is_workspace_locked(arm_node):
                return False, f"Blocked: workspace lock active in {arm_node} shared zone ({bay_key})"
        elif self.is_workspace_locked(bay_key):
            return False, f"Blocked: workspace lock active for {bay_key}"

        return True, f"Permitted: bay {bay_key} entry clear (arm SAFE_POSE & workspace unlocked)"

    def evaluate_wait_clear(
        self,
        *,
        robot_id: str,
        arm_node: Optional[str],
        staging_cell_id: str,
        staging_cell_physically_empty: bool,
        rear_lidar_clear: bool,
        wait_elapsed_sec: float,
        now_sec: float,
        atomic_lock_on_pass: bool = True,
    ) -> WaitClearEvaluation:
        """Evaluates PLAN.md §2.2.3 triple interlock + Fail-Closed & ISO 13850 Hold."""
        self.check_watchdogs(now_sec)
        aging = wait_elapsed_sec > self.WAIT_CLEAR_AGING_SEC
        deadlock = wait_elapsed_sec > self.WAIT_CLEAR_DEADLOCK_SEC

        if self._estop_latched:
            return WaitClearEvaluation(False, False, False, rear_lidar_clear, aging, deadlock, "Blocked: ESTOP_LATCHED active")
        if self._resume_required:
            return WaitClearEvaluation(False, False, False, rear_lidar_clear, aging, deadlock, "Blocked: resume_operation required (ISO 13850)")
        if not self.all_heartbeats_fresh(now_sec):
            return WaitClearEvaluation(False, False, False, rear_lidar_clear, aging, deadlock, "Blocked: Fail-Closed awaiting all 4 safety heartbeats")

        arm_ok = True if arm_node is None else (self.is_arm_safe_pose(arm_node, now_sec) and not self.is_workspace_locked(arm_node))
        owner = self._cell_locks.get(staging_cell_id)
        staging_ok = staging_cell_physically_empty and (owner is None or owner == robot_id)
        lidar_ok = bool(rear_lidar_clear)

        permitted = arm_ok and staging_ok and lidar_ok
        if permitted and atomic_lock_on_pass:
            self._cell_locks[staging_cell_id] = robot_id
            reason = f"Permitted: triple interlock passed, atomically locked {staging_cell_id}"
        else:
            reasons = []
            if not arm_ok:
                reasons.append("arm SAFE_POSE/workspace check failed")
            if not staging_ok:
                reasons.append(f"staging cell {staging_cell_id} occupied or locked by {owner}")
            if not lidar_ok:
                reasons.append("rear LiDAR sector (150-210 deg, 0.8m) obstructed")
            reason = "Blocked: " + "; ".join(reasons)

        return WaitClearEvaluation(permitted, arm_ok, staging_ok, lidar_ok, aging, deadlock, reason)

    def can_undock_wait_clear(
        self,
        *,
        robot_id: str,
        arm_node: Optional[str],
        staging_cell_id: str,
        staging_cell_physically_empty: bool,
        rear_lidar_clear: bool,
        wait_elapsed_sec: float,
        now_sec: float,
        atomic_lock_on_pass: bool = False,
    ) -> bool:
        """Boolean convenience wrapper for WAIT_CLEAR triple interlock check."""
        return self.evaluate_wait_clear(
            robot_id=robot_id,
            arm_node=arm_node,
            staging_cell_id=staging_cell_id,
            staging_cell_physically_empty=staging_cell_physically_empty,
            rear_lidar_clear=rear_lidar_clear,
            wait_elapsed_sec=wait_elapsed_sec,
            now_sec=now_sec,
            atomic_lock_on_pass=atomic_lock_on_pass,
        ).permitted
