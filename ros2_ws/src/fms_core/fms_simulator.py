"""Stage 1/2 closed-loop FMS simulator: 3-robot WHCA*, 2D OBB/SAT metering, 18 faults, 20Hz MCAP.

Stage 2 Gate 2 concurrency & livelock hardened:
- Lock-safe `_try_yield_sidestep`: never overwrites active `target_cell`, strictly avoids
  `conflict_peers` of the cell being cleared, clears `r.path`, and enforces yield cooldown.
- Bay Occupancy Reservation Invariant: physical occupant (`current_cell`/`target_cell`/`recover_backout_bay`)
  exclusively owns `bay_reservations[bay]`; unreserved bays are NEVER forced into `goal_bay`.
- Ghost empty-tray packing guard in `RECOVERING` and `_start_pack_skill`.
- Strict Total-Order Asymmetric Priority (`_robot_priority_key`) + Cooperative WHCA* +
  Traffic Arbiter (8s) + honest Goal-Progress Livelock detector (`deadlocks_30s`).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
import random
import sys
import time
from typing import Any, Optional

_ROS2_SRC = Path(__file__).resolve().parent.parent
_IFACE_PKG = _ROS2_SRC / "prj_ros2_interfaces"
for _p in (str(_ROS2_SRC), str(_IFACE_PKG)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from omx_kinematics import (  # noqa: E402
    OMX4DOFKinematics,
    OMXParams,
    TRAY_OFFSET_DX_M,
    WAFFLE_LENGTH_M,
    WAFFLE_WIDTH_M,
    obb_corners,
    obb_sat_min_distance,
)
from prj_ros2_interfaces_py import (  # noqa: E402
    ALL_18_FAULTS,
    ConveyorBeltState,
    ErrorCode,
    FaultCode,
    OrderState,
    OrderStateMachine,
    ResetEStopRequest,
    ResumeOperationRequest,
    RobotState,
    RobotStateMachine,
    RosTime,
    SAFE_POSE_Q_RAD,
    SAFE_POSE_TOL_RAD,
    SafetyHeartbeat,
    SafetyLatchController,
    SetConveyorStateRequest,
    TriggerEStopRequest,
    is_camera_drift_ok,
)

from .episode_recorder import EpisodeMcapRecorder
from .grid_graph import (
    ADJACENCY,
    CANONICAL_CELLS,
    GridLockManager,
    OMX_PACK_ORIGIN_XY,
    OMX_PICK_ORIGIN_XY,
    STAGING_OF_BAY,
    conflict_peers,
    shortest_path,
)
from .whca_planner import PlanRequest, WHCAPlanner

SCHEMA_VERSION = "1.1"
COLORS = ("RED", "BLUE", "GREEN")
ODOM_BLIND_SPOT_M = 0.22
DOCK_TIMEOUT_SEC = 15.0
MAX_ARM_JOINT_VEL_RAD_S = 2.5
MAX_ROBOT_ANG_VEL_RAD_S = 2.0
SAFETY_INTERP_SUBSTEPS = 5  # 5 substeps per 20Hz (0.05s) tick = 100Hz safety interpolation

# Non-staging corridor holding cells (safe to wait for full bays without blocking any staging cell)
CORRIDOR_HOLD_CELLS: tuple[str, ...] = ("CORR_1_1", "CORR_1_0", "CORR_1_2", "CORR_2_0", "CORR_2_1", "CORR_0_1", "CORR_0_0")


def _polar_xy(r: float, deg: float) -> tuple[float, float]:
    rad = math.radians(deg)
    return r * math.cos(rad), r * math.sin(rad)


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


@dataclass
class _ArmRuntime:
    name: str
    q: list[float] = field(default_factory=lambda: list(SAFE_POSE_Q_RAD))
    q_vel: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    gripper_m: float = 0.056
    gripper_vel: float = 0.0
    mode: str = "RULE"
    busy: bool = False
    active_bay: str = ""
    active_robot_id: str = ""
    active_order_id: str = ""
    waypoints: list[tuple[tuple[float, float, float, float], float]] = field(default_factory=list)
    wp_index: int = 0
    step_count: int = 0
    episode_id: str = ""
    carrying_object: bool = False
    needs_homing: bool = False

    def max_home_err(self) -> float:
        return max(abs(qi - hi) for qi, hi in zip(self.q, SAFE_POSE_Q_RAD))

    def is_at_safe_pose(self) -> bool:
        return (not self.busy) and (not self.needs_homing) and (self.max_home_err() <= SAFE_POSE_TOL_RAD)

    def compute_effort(self) -> list[float]:
        load = 0.22 if self.carrying_object else 0.0
        t1 = 0.08 + 0.05 * abs(self.q_vel[0])
        t2 = 0.42 * math.cos(self.q[1]) + 0.25 * (1.0 + load) + 0.04 * self.q_vel[1]
        t3 = 0.24 * math.cos(self.q[1] + self.q[2]) + 0.14 * (1.0 + load) + 0.03 * self.q_vel[2]
        t4 = 0.11 * math.cos(self.q[1] + self.q[2] + self.q[3]) + 0.06 * (1.0 + load)
        tg = 0.35 if self.carrying_object else 0.05
        return [round(t1, 5), round(t2, 5), round(t3, 5), round(t4, 5), round(tg, 5)]


@dataclass
class _RobotRuntime:
    robot_id: str
    charge_bay: str
    active_in_fleet: bool
    sm: RobotStateMachine
    current_cell: str
    x: float
    y: float
    yaw: float
    cmd_vel_lin: float = 0.0
    cmd_vel_ang: float = 0.0
    twist_mux_source: str = "idle"
    path: list[str] = field(default_factory=list)
    goal_bay: str = ""
    next_bay: str = ""
    pending_bay_kind: str = ""  # "" | "PICK" | "PACK" | "CHARGE" when waiting for a full bay
    target_cell: str = ""
    move_from_xy: tuple[float, float] = (0.0, 0.0)
    move_speed_mps: float = 0.65
    dock_lateral_err_m: float = 0.0
    dock_yaw_err_rad: float = 0.0
    dock_euclidean_err_m: float = 0.0
    dock_phase: str = "IDLE"
    dock_timer: float = 0.0
    dock_retry_count: int = 0
    wait_clear_since: float = 0.0
    wait_clear_aged: bool = False
    rear_lidar_clear: bool = True
    carrying_color: Optional[str] = None
    recover_timer: float = 0.0
    recover_action: str = ""
    evict_timer: float = 0.0
    workspace_waiting: bool = False
    occluded: bool = False
    low_light_timer: float = 0.0
    drop_count: int = 0
    pre_estop_state: Optional[RobotState] = None
    recover_backout_bay: str = ""
    recover_redock_bay: str = ""
    # Closed-loop 2-stage ArUco -> odom docking estimator state
    dock_odom_x: float = 0.0
    dock_odom_y: float = 0.0
    dock_odom_yaw: float = 0.0
    dock_in_blind_spot: bool = False
    dock_slip_yaw_bias: float = 0.0
    dock_slip_lin_bias: float = 0.0
    # Asymmetric yielding cooldown & goal-progress livelock tracking
    blocked_wait_sec: float = 0.0
    yield_hold_until: float = 0.0
    yielded_from_cell: str = ""
    last_progress_time: float = 0.0
    last_progress_key: tuple[Any, ...] = field(default_factory=tuple)
    best_goal_dist: float = float("inf")
    deadlock_counted: bool = False


class FMSSimulator:
    """Closed-loop Stage 1/2 FMS runtime with WHCA*, 2D OBB metering, 18 faults, and 20Hz MCAP."""

    def __init__(
        self,
        *,
        mcap_path: Optional[str | Path] = None,
        active_robots: Optional[tuple[str, ...]] = None,
        num_active_robots: Optional[int] = None,
        enable_multifleet: bool = False,
        sim_speed_scale: float = 1.0,
    ) -> None:
        self.sim_time: float = 0.0
        self.wall_time: float = 0.0
        self.sim_speed_scale: float = max(0.5, float(sim_speed_scale))
        self._rng = random.Random(20261207)
        self.safety = SafetyLatchController(initial_time_sec=0.0)
        self.grid_locks = GridLockManager()
        self.whca = WHCAPlanner(window_steps=20)
        self.kin = OMX4DOFKinematics(OMXParams(pedestal_height_m=0.180))
        self.recorder: Optional[EpisodeMcapRecorder] = (
            EpisodeMcapRecorder(mcap_path) if mcap_path is not None else None
        )

        if active_robots is not None:
            active_set = set(active_robots)
        elif num_active_robots is not None:
            n = max(1, min(3, int(num_active_robots)))
            active_set = set(("tb3_1", "tb3_2", "tb3_3")[:n])
        elif enable_multifleet:
            active_set = {"tb3_1", "tb3_2", "tb3_3"}
        else:
            active_set = {"tb3_1"}
        self.active_robot_ids: tuple[str, ...] = tuple(r for r in ("tb3_1", "tb3_2", "tb3_3") if r in active_set)

        self._hb_seq: dict[str, int] = {n: 0 for n in self.safety.REQUIRED_HEARTBEAT_NODES}
        self._hb_suppress_until: dict[str, float] = {}

        self.arms: dict[str, _ArmRuntime] = {
            "omx_pick": _ArmRuntime(name="omx_pick", mode="RULE"),
            "omx_pack": _ArmRuntime(name="omx_pack", mode="RULE"),
        }

        self.robots: dict[str, _RobotRuntime] = {}
        for idx, chg in enumerate(("CHG_1", "CHG_2", "CHG_3"), start=1):
            rid = f"tb3_{idx}"
            cell = CANONICAL_CELLS[chg]
            soc = 0.95 if idx == 1 else (0.90 if idx == 2 else 0.86)
            sm = RobotStateMachine(robot_id=rid, state=RobotState.CHARGING, battery_soc=soc, current_bay_id=chg)
            self.robots[rid] = _RobotRuntime(
                robot_id=rid,
                charge_bay=chg,
                active_in_fleet=(rid in active_set),
                sm=sm,
                current_cell=chg,
                x=cell.x,
                y=cell.y,
                yaw=cell.yaw,
            )
            self.grid_locks.try_lock(chg, rid)

        self._bay_reservations: dict[str, str] = {"CHG_1": "tb3_1", "CHG_2": "tb3_2", "CHG_3": "tb3_3"}

        self._order_seq: int = 0
        self.orders: dict[str, OrderStateMachine] = {}
        self.order_list: list[OrderStateMachine] = []
        self._order_seq_map: dict[str, int] = {}
        self._order_requested_mode: dict[str, str] = {}

        self.conveyor_entry_detected: bool = False
        self.conveyor_exit_detected: bool = False
        self._conveyor_exit_clear_at: float = 0.0
        self._conveyor_parcel_progress: float = 0.0
        self._conveyor_active_order_id: str = ""
        self._conveyor_jam_active: bool = False
        self._conveyor_flicker_active: bool = False

        self.camera_drift_m: float = 0.003
        self.camera_drift_deg: float = 0.35
        self.promoted_episodes: int = 0
        self.rejected_episodes: int = 0

        self._active_fault_tags: dict[str, float] = {}
        self._persistent_injected_faults: set[str] = set()
        self._fault_injected_at: dict[str, float] = {}
        self.last_mttr_sec: float = 0.0
        self._mttr_samples: list[float] = []
        self._fault_flags: dict[str, Any] = {
            "aruco_occlude": False,
            "pack_double_fail": False,
            "pick_empty_tray": False,
            "transit_drop": False,
            "block_staging_sec": 0.0,
            "hil_frames_left": 0,
            "low_light": False,
            "wifi_jitter_until": 0.0,
            "hold_pick_arm_remaining": 0.0,
        }
        self._episode_attempt_seq: dict[str, int] = {}

        self.telemetry_jitter_ms: float = 0.0
        self._delayed_telemetry_snapshot: Optional[dict[str, Any]] = None

        self.orders_completed: int = 0
        self.orders_failed: int = 0
        self.obb_collisions: int = 0
        self.collisions: int = 0
        self.min_inter_robot_clearance_m: float = float("inf")
        self.deadlocks: int = 0
        self.deadlocks_30s: int = 0
        self.illegal_transitions: int = 0
        self.max_dock_lateral_err_m: float = 0.0
        self.max_dock_yaw_err_rad: float = 0.0
        self.max_dock_euclidean_m: float = 0.0
        self.max_yaw_delta_per_tick_rad: float = 0.0
        self.chain_dispatches: int = 0
        self.wait_clear_blocks: list[dict[str, Any]] = []
        self.conveyor_completed_while_robot_wait_clear: int = 0
        self._arbiter_cooldown_until: float = 0.0

    def close(self) -> None:
        if self.recorder is not None:
            self.recorder.close()

    # ------------------------------------------------------------------ Public API
    def create_order(self, sku_color: str = "RED", *, priority: int = 1, pack_mode: str = "RULE") -> str:
        color = str(sku_color or "RED").upper()
        if color not in COLORS:
            color = COLORS[self._order_seq % len(COLORS)]
        mode = str(pack_mode or "RULE").upper()
        if mode not in ("RULE", "TELEOP", "ACT"):
            mode = "RULE"
        self._order_seq += 1
        oid = f"ORD-S1-{self._order_seq:04d}"
        ep_id = f"EP-S1-{self._order_seq:04d}-A1"
        om = OrderStateMachine(order_id=oid, item_color=color, episode_id=ep_id)
        self.orders[oid] = om
        self.order_list.append(om)
        self._order_seq_map[oid] = self._order_seq
        self._order_requested_mode[oid] = mode
        return oid

    def _safe_transition_robot(self, r: _RobotRuntime, next_state: RobotState, **kwargs: Any) -> bool:
        try:
            r.sm.transition(next_state, **kwargs)
            return True
        except Exception:
            self.illegal_transitions += 1
            return False

    def _safe_transition_order(self, om: OrderStateMachine, next_state: OrderState, error_code: ErrorCode = ErrorCode.OK) -> bool:
        try:
            om.transition(next_state, error_code=error_code)
            return True
        except Exception:
            self.illegal_transitions += 1
            return False

    def _publish_heartbeats(self) -> None:
        now = self.sim_time
        for node in self.safety.REQUIRED_HEARTBEAT_NODES:
            if now < self._hb_suppress_until.get(node, 0.0):
                continue
            self._hb_seq[node] += 1
            if node in self.arms:
                arm = self.arms[node]
                home_err = arm.max_home_err()
                safe_ok = arm.is_at_safe_pose()
                skill_idle = (not arm.busy) and (not arm.needs_homing)
            else:
                home_err = 0.0
                safe_ok = True
                skill_idle = True
            hb = SafetyHeartbeat(
                stamp=RosTime.from_sec(now),
                node_name=node,
                seq=self._hb_seq[node],
                healthy=True,
                safe_pose_verified=safe_ok,
                max_joint_home_err_rad=float(home_err),
                skill_idle=skill_idle,
                error_code=ErrorCode.OK,
            )
            self.safety.ingest_heartbeat(hb, now_sec=now)

    def _abort_arms_on_estop(self) -> None:
        for name, arm in self.arms.items():
            if arm.busy:
                if name == "omx_pack" and self.recorder is not None and self.recorder._active_episode is not None:
                    self.recorder.end_episode(
                        success=False,
                        success_source="estop_aborted",
                        abort=True,
                        error_code=int(ErrorCode.ESTOP_LATCHED),
                    )
                    self.rejected_episodes += 1
                arm.busy = False
                arm.waypoints.clear()
                arm.wp_index = 0
                arm.active_bay = ""
                arm.active_robot_id = ""
                arm.active_order_id = ""
                arm.carrying_object = False
                arm.q_vel = [0.0, 0.0, 0.0, 0.0]
                arm.gripper_vel = 0.0
            if arm.max_home_err() > SAFE_POSE_TOL_RAD:
                arm.needs_homing = True
                arm.waypoints = [(SAFE_POSE_Q_RAD, 0.056)]
                arm.wp_index = 0
            else:
                arm.needs_homing = False
                self.safety.set_workspace_lock(name, False)
                if name == "omx_pick":
                    self.safety.set_workspace_lock("PICK_A", False)
                    self.safety.set_workspace_lock("PICK_B", False)
                else:
                    self.safety.set_workspace_lock("PACK_A", False)

    def _halt_all_actuators_on_safety(self) -> None:
        if self.safety.estop_latched:
            self._abort_arms_on_estop()
        for r in self.robots.values():
            r.cmd_vel_lin = 0.0
            r.cmd_vel_ang = 0.0
            r.twist_mux_source = "estop"
            if self.safety.estop_latched and r.sm.state != RobotState.ESTOP_LATCHED:
                if r.sm.state != RobotState.RECOVERING and r.pre_estop_state is None:
                    r.pre_estop_state = r.sm.state
                self._safe_transition_robot(r, RobotState.ESTOP_LATCHED, error_code=ErrorCode.ESTOP_LATCHED)

    def _meter_inter_robot_obb_collisions(self) -> None:
        rlist = list(self.robots.values())
        boxes = [obb_corners(r.x, r.y, r.yaw, WAFFLE_LENGTH_M, WAFFLE_WIDTH_M) for r in rlist]
        for i in range(len(rlist)):
            for j in range(i + 1, len(rlist)):
                sat = obb_sat_min_distance(boxes[i], boxes[j])
                dist = float(sat["signed_distance_m"])
                if dist < self.min_inter_robot_clearance_m:
                    self.min_inter_robot_clearance_m = dist
                if sat["collision"] or dist <= 0.0:
                    self.obb_collisions += 1
                    self.collisions = self.obb_collisions

    def _lidar_proximity_blocked(self, r: _RobotRuntime, next_x: float, next_y: float) -> bool:
        cur_box = obb_corners(r.x, r.y, r.yaw, WAFFLE_LENGTH_M, WAFFLE_WIDTH_M)
        nxt_box = obb_corners(next_x, next_y, r.yaw, WAFFLE_LENGTH_M, WAFFLE_WIDTH_M)
        for other in self.robots.values():
            if other.robot_id == r.robot_id:
                continue
            other_box = obb_corners(other.x, other.y, other.yaw, WAFFLE_LENGTH_M, WAFFLE_WIDTH_M)
            d_cur = float(obb_sat_min_distance(cur_box, other_box)["signed_distance_m"])
            d_nxt = float(obb_sat_min_distance(nxt_box, other_box)["signed_distance_m"])
            if d_nxt < 0.05 and d_nxt < d_cur:
                return True
        return False

    def _is_robot_intentionally_fault_held(self, r: _RobotRuntime) -> bool:
        """Returns True ONLY when THIS specific robot is intentionally held by an injected fault."""
        if r.occluded or r.low_light_timer > 0.0:
            return True
        if r.workspace_waiting and self._fault_flags["hold_pick_arm_remaining"] > 0.0:
            return True
        if r.sm.state == RobotState.WAIT_CLEAR and r.current_cell in STAGING_OF_BAY:
            stage = STAGING_OF_BAY[r.current_cell]
            if self.grid_locks.is_blocked_by_obstacle(stage):
                return True
        if r.sm.state == RobotState.DOCKED_PACK and not is_camera_drift_ok(self.camera_drift_m, self.camera_drift_deg):
            return True
        return False

    def _goal_distance_for_progress(self, r: _RobotRuntime) -> float:
        if r.goal_bay and r.goal_bay in CANONICAL_CELLS:
            dest = r.goal_bay if r.goal_bay == "WAIT_PACK" else STAGING_OF_BAY.get(r.goal_bay, r.goal_bay)
            return self.whca.h(r.current_cell, dest)
        return 0.0

    def _run_traffic_arbiter(self) -> None:
        """Deterministic Traffic Arbiter: breaks multi-robot corridor contention well before 30s."""
        if self.sim_time < self._arbiter_cooldown_until:
            return
        stalled = [
            r for r in self.robots.values()
            if r.active_in_fleet
            and r.sm.state in (RobotState.NAV_TO_BAY, RobotState.NAV_TO_WAIT, RobotState.NAV_TO_CHARGE, RobotState.WAIT_CLEAR, RobotState.RECOVERING)
            and (self.sim_time - r.last_progress_time) >= 8.0
            and not self._is_robot_intentionally_fault_held(r)
        ]
        if not stalled:
            return

        # Pick single highest-priority stalled robot as the arbiter winner
        winner = min(stalled, key=self._robot_priority_key)
        winner_dest = ""
        if winner.sm.state == RobotState.WAIT_CLEAR and winner.current_cell in STAGING_OF_BAY:
            winner_dest = STAGING_OF_BAY[winner.current_cell]
            winner_corridor = {winner_dest} | set(conflict_peers(winner_dest))
        elif winner.goal_bay:
            winner_dest = winner.goal_bay if winner.goal_bay == "WAIT_PACK" else STAGING_OF_BAY.get(winner.goal_bay, winner.goal_bay)
            direct = shortest_path(winner.current_cell, winner_dest) if winner.current_cell != winner_dest else []
            winner_corridor = set(direct[:4]) | ({winner.target_cell} if winner.target_cell else set())
        else:
            winner_corridor = set()

        # Move ONLY lower-priority stationary NAV robots that actually block winner's corridor
        any_trapped_blocker = False
        for other in self.robots.values():
            if other.robot_id == winner.robot_id:
                continue
            if other.target_cell != "":
                continue
            if other.sm.state not in (RobotState.NAV_TO_BAY, RobotState.NAV_TO_WAIT, RobotState.NAV_TO_CHARGE):
                continue
            if self._robot_priority_key(other) <= self._robot_priority_key(winner):
                continue
            if other.current_cell in winner_corridor or (winner_dest and other.current_cell in conflict_peers(winner_dest)):
                moved = self._try_yield_sidestep(
                    other,
                    clear_conflict_of=winner_dest or other.current_cell,
                    avoid_cells=winner_corridor,
                    hold_sec=2.2,
                )
                if not moved:
                    any_trapped_blocker = True

        if winner.sm.state in (RobotState.NAV_TO_BAY, RobotState.NAV_TO_WAIT, RobotState.NAV_TO_CHARGE) and winner.target_cell == "" and winner_dest:
            winner.yield_hold_until = 0.0
            blocked_hop = {winner.path[0]} if (winner.path and not self.grid_locks.is_free_for(winner.path[0], winner.robot_id)) else None
            alt = self._plan_path_whca(winner, winner_dest, extra_avoid=blocked_hop)
            if any_trapped_blocker and (not alt or (blocked_hop and alt[0] in blocked_hop)):
                # Cul-de-sac deadlock breaker: step winner 1 cell off the mouth so the trapped blocker can exit!
                self._try_yield_sidestep(
                    winner,
                    clear_conflict_of=winner.current_cell,
                    avoid_cells=blocked_hop or set(),
                    hold_sec=2.2,
                )
            else:
                winner.path = alt
        self._arbiter_cooldown_until = self.sim_time + 2.0

    def step(self, dt_sec: float = 0.05) -> None:
        dt = float(dt_sec)
        self.wall_time += dt
        self.sim_time = round(self.sim_time + dt, 6)

        prev_yaws = {rid: r.yaw for rid, r in self.robots.items()}

        for k in [k for k, until in self._active_fault_tags.items() if self.sim_time >= until and k not in self._persistent_injected_faults]:
            del self._active_fault_tags[k]
        self.grid_locks.clear_expired_obstacles(self.sim_time)

        if self.sim_time < self._fault_flags["wifi_jitter_until"]:
            self.telemetry_jitter_ms = round(80.0 + self._rng.uniform(20.0, 180.0), 1)
        else:
            self.telemetry_jitter_ms = 0.0
            self._delayed_telemetry_snapshot = None

        # 1. Safety Plane heartbeats & 500ms Watchdog evaluation
        self._publish_heartbeats()
        self.safety.check_watchdogs(self.sim_time)

        self._step_conveyor(dt)

        if self.safety.estop_latched or self.safety.resume_required or not self.safety.all_heartbeats_fresh(self.sim_time):
            self._halt_all_actuators_on_safety()
            self._meter_inter_robot_obb_collisions()
            return

        # 2. Step arms
        self._step_arm_pick(dt)
        self._step_arm_pack(dt)

        # 3. Step robots in strict total-order priority
        self.wait_clear_blocks = []
        ordered_robots = sorted(self.robots.values(), key=self._robot_priority_key)
        for r in ordered_robots:
            self._step_robot(r, dt)

        # 4. Run Traffic Arbiter if any robot shows >=8s lack of goal progress
        self._run_traffic_arbiter()

        # 5. Track continuous yaw step, honest progress-based livelock/deadlock detection, & 2D OBB/SAT
        for rid, r in self.robots.items():
            dy = abs(_wrap_angle(r.yaw - prev_yaws[rid]))
            if dy > self.max_yaw_delta_per_tick_rad:
                self.max_yaw_delta_per_tick_rad = dy

            om = self.orders.get(r.sm.carrying_order_id)
            arm_actively_working = (
                (r.sm.state == RobotState.DOCKED_PICK and self.arms["omx_pick"].busy and self.arms["omx_pick"].active_robot_id == r.robot_id)
                or (r.sm.state == RobotState.DOCKED_PACK and self.arms["omx_pack"].busy and self.arms["omx_pack"].active_robot_id == r.robot_id)
            )
            def _holder_progressing(bay_id: str) -> bool:
                hid = self._bay_reservations.get(bay_id)
                if not hid or hid == r.robot_id:
                    return False
                hr = self.robots.get(hid)
                return hr is not None and (self.sim_time - hr.last_progress_time) < 15.0

            # Waiting legally in queue while bay holders are actively making progress is normal queuing, not deadlock
            normal_pack_queue = (
                (r.sm.state == RobotState.NAV_TO_WAIT and r.current_cell == "WAIT_PACK" and _holder_progressing("PACK_A"))
                or (
                    r.sm.state == RobotState.DOCKED_PICK
                    and r.carrying_color is not None
                    and _holder_progressing("PACK_A")
                    and self._bay_reservations.get("WAIT_PACK") not in (None, r.robot_id)
                )
                or (
                    r.pending_bay_kind == "PICK"
                    and self._bay_reservations.get("PICK_A") not in (None, r.robot_id)
                    and self._bay_reservations.get("PICK_B") not in (None, r.robot_id)
                    and (_holder_progressing("PICK_A") or _holder_progressing("PICK_B"))
                )
                or (
                    r.pending_bay_kind == "PACK"
                    and self._bay_reservations.get("PACK_A") not in (None, r.robot_id)
                    and self._bay_reservations.get("WAIT_PACK") not in (None, r.robot_id)
                    and (_holder_progressing("PACK_A") or _holder_progressing("WAIT_PACK"))
                )
            )
            pkey = (
                r.sm.state,
                r.sm.carrying_order_id,
                r.goal_bay,
                r.pending_bay_kind,
                om.state if om is not None else None,
                r.carrying_color,
            )
            gdist = self._goal_distance_for_progress(r)
            if (
                r.sm.state in (RobotState.CHARGING, RobotState.ESTOP_LATCHED)
                or arm_actively_working
                or normal_pack_queue
                or (r.sm.state == RobotState.DOCKING and not r.occluded and r.low_light_timer <= 0.0)
                or self._is_robot_intentionally_fault_held(r)
            ):
                r.last_progress_time = self.sim_time
                r.last_progress_key = pkey
                r.best_goal_dist = gdist
                r.deadlock_counted = False
            elif pkey != r.last_progress_key:
                r.last_progress_time = self.sim_time
                r.last_progress_key = pkey
                r.best_goal_dist = gdist
                r.deadlock_counted = False
            elif gdist < r.best_goal_dist - 0.05:
                r.last_progress_time = self.sim_time
                r.best_goal_dist = gdist
                r.deadlock_counted = False
            elif (self.sim_time - r.last_progress_time) >= 30.0 and not r.deadlock_counted:
                r.deadlock_counted = True
                self.deadlocks_30s += 1
                self.deadlocks += 1

        self._meter_inter_robot_obb_collisions()

    # ------------------------------------------------------------------ Strict Total-Order Priority & WHCA*
    def _robot_priority_key(self, r: _RobotRuntime) -> tuple[int, int, str]:
        """Strict total order (never ties): (tier, order_seq, robot_id)."""
        st = r.sm.state
        cell_kind = CANONICAL_CELLS[r.current_cell].kind
        in_bay = cell_kind in ("bay", "charge")
        leaving_staging = (
            cell_kind == "staging"
            and st in (RobotState.NAV_TO_BAY, RobotState.NAV_TO_WAIT, RobotState.NAV_TO_CHARGE)
            and STAGING_OF_BAY.get(r.goal_bay, "") != r.current_cell
        )
        if st in (RobotState.UNDOCKING, RobotState.EVICTING) or (st == RobotState.RECOVERING and (in_bay or bool(r.recover_backout_bay))):
            tier = 0
        elif st == RobotState.WAIT_CLEAR and r.wait_clear_aged:
            tier = 1
        elif r.pending_bay_kind and not r.goal_bay:
            tier = 5
        elif leaving_staging:
            tier = 1
        elif r.carrying_color is not None:
            tier = 2
        elif r.sm.carrying_order_id:
            tier = 3
        else:
            tier = 4
        oseq = self._order_seq_map.get(r.sm.carrying_order_id, 999999)
        return (tier, oseq, r.robot_id)

    def _robot_priority(self, r: _RobotRuntime) -> int:
        """Backward-compatible integer priority tier accessor."""
        return self._robot_priority_key(r)[0]

    def _plan_path_whca(
        self,
        r: _RobotRuntime,
        target_cell: str,
        *,
        extra_avoid: Optional[set[str]] = None,
    ) -> list[str]:
        if r.current_cell == target_cell:
            return []
        requests: list[PlanRequest] = []
        stationary: dict[str, str] = {}
        avoid: set[str] = set(extra_avoid or ())

        for other in self.robots.values():
            if other.robot_id == r.robot_id:
                requests.append(PlanRequest(r.robot_id, r.current_cell, target_cell, self._robot_priority_key(r)[0]))
                continue
            if other.sm.state == RobotState.WAIT_CLEAR and other.current_cell in STAGING_OF_BAY:
                avoid.add(STAGING_OF_BAY[other.current_cell])
            if other.sm.state in (RobotState.NAV_TO_BAY, RobotState.NAV_TO_WAIT, RobotState.NAV_TO_CHARGE) and other.goal_bay:
                o_dst = other.goal_bay if other.goal_bay == "WAIT_PACK" else STAGING_OF_BAY.get(other.goal_bay, other.goal_bay)
                requests.append(PlanRequest(other.robot_id, other.current_cell, o_dst, self._robot_priority_key(other)[0]))
            else:
                stationary[other.robot_id] = other.current_cell
                if other.target_cell:
                    stationary[f"{other.robot_id}:tgt"] = other.target_cell

        blocked = set(self.grid_locks._obstacles.keys())
        # Also discourage returning immediately to a cell we just yielded from during cooldown
        if self.sim_time < r.yield_hold_until and r.yielded_from_cell:
            avoid.add(r.yielded_from_cell)

        plans = self.whca.plan_fleet(
            requests,
            stationary_robots=stationary,
            blocked_cells=blocked,
            avoid_cells=avoid,
        )
        planned = plans.get(r.robot_id, [])
        if not planned and r.current_cell != target_cell:
            planned = shortest_path(r.current_cell, target_cell)
        return planned

    def _try_yield_sidestep(
        self,
        r: _RobotRuntime,
        *,
        clear_conflict_of: str = "",
        avoid_cells: Optional[set[str]] = None,
        hold_sec: float = 2.5,
    ) -> bool:
        """Lock-safe non-leaking sidestep: NEVER overwrites active `target_cell`, clears `conflict_peers`."""
        # P1-A strict precondition guard: never interrupt a moving robot or non-NAV state!
        if r.sm.state not in (RobotState.NAV_TO_BAY, RobotState.NAV_TO_WAIT, RobotState.NAV_TO_CHARGE):
            return False
        if r.target_cell != "":
            return False
        if CANONICAL_CELLS[r.current_cell].kind not in ("corridor", "staging", "wait"):
            return False

        blocked_cell = clear_conflict_of or r.current_cell
        conflict_forbidden = set(conflict_peers(blocked_cell)) | {r.current_cell}
        avoid = set(avoid_cells or ())

        # Avoid staging cells where another robot is waiting in WAIT_CLEAR
        wait_clear_stages = {
            STAGING_OF_BAY[o.current_cell]
            for o in self.robots.values()
            if o.robot_id != r.robot_id and o.sm.state == RobotState.WAIT_CLEAR and o.current_cell in STAGING_OF_BAY
        }

        tier1: list[str] = []  # Corridor cell outside conflict_peers, avoid, and WAIT_CLEAR stages
        tier2: list[str] = []  # Corridor cell outside conflict_peers (even if in avoid)
        tier3: list[str] = []  # Non-bay staging/wait outside conflict_peers & avoid

        for nbr in ADJACENCY[r.current_cell]:
            kind = CANONICAL_CELLS[nbr].kind
            if kind in ("bay", "charge", "wait"):
                continue
            if nbr in conflict_forbidden:
                continue
            if not self.grid_locks.is_free_for(nbr, r.robot_id):
                continue
            if kind == "corridor":
                if nbr not in avoid and nbr not in wait_clear_stages:
                    tier1.append(nbr)
                else:
                    tier2.append(nbr)
            elif nbr not in avoid and nbr not in wait_clear_stages:
                tier3.append(nbr)

        candidates = tier1 or tier2 or tier3
        for chosen in candidates:
            if self.grid_locks.try_lock(chosen, r.robot_id):
                self.safety.lock_cell(chosen, r.robot_id)
                r.path.clear()
                r.yielded_from_cell = r.current_cell
                r.yield_hold_until = self.sim_time + hold_sec
                r.blocked_wait_sec = 0.0
                self._begin_move(r, chosen, speed_mps=0.70, mux_source="nav2")
                return True
        return False

    def _clear_stage_for_exiting_robot(self, exiting: _RobotRuntime, stage: str) -> None:
        """Asks any stationary NAV robot occupying `stage` or its conflict_peers to yield cleanly."""
        peers = set(conflict_peers(stage))
        for other in self.robots.values():
            if other.robot_id == exiting.robot_id:
                continue
            if other.target_cell != "":
                continue
            if other.current_cell in peers:
                self._try_yield_sidestep(other, clear_conflict_of=stage, avoid_cells=peers, hold_sec=3.0)

    # ------------------------------------------------------------------ Bay Occupancy & Reservations
    def _physically_occupying_bay(self, bay_id: str) -> Optional[str]:
        for rb in self.robots.values():
            if rb.current_cell == bay_id or rb.target_cell == bay_id or rb.recover_backout_bay == bay_id:
                return rb.robot_id
        return None

    def _reserve_bay(self, bay_id: str, robot_id: str) -> bool:
        # P1-B Invariant 1: physical bay occupant exclusively owns reservation
        occ = self._physically_occupying_bay(bay_id)
        if occ is not None and occ != robot_id:
            return False
        cur = self._bay_reservations.get(bay_id)
        if cur is not None and cur != robot_id:
            return False
        self._bay_reservations[bay_id] = robot_id
        return True

    def _release_bay(self, bay_id: str, robot_id: str) -> None:
        rb = self.robots.get(robot_id)
        if rb is not None and (rb.current_cell == bay_id or rb.target_cell == bay_id or rb.recover_backout_bay == bay_id):
            return  # Never release while physically inside/backing out of bay!
        if self._bay_reservations.get(bay_id) == robot_id:
            del self._bay_reservations[bay_id]

    def _reserve_free_charge_bay(self, r: _RobotRuntime) -> Optional[str]:
        candidates = (r.charge_bay,) + tuple(b for b in ("CHG_1", "CHG_2", "CHG_3") if b != r.charge_bay)
        for chg in candidates:
            if self._reserve_bay(chg, r.robot_id):
                return chg
        return None

    def _pick_corridor_hold_cell(self, r: _RobotRuntime) -> str:
        if r.current_cell in CORRIDOR_HOLD_CELLS:
            return r.current_cell
        best = CORRIDOR_HOLD_CELLS[0]
        best_d = float("inf")
        for cid in CORRIDOR_HOLD_CELLS:
            if self.grid_locks.is_free_for(cid, r.robot_id):
                d = self.whca.h(r.current_cell, cid)
                if d < best_d:
                    best_d = d
                    best = cid
        return best

    def _try_acquire_pending_bay(self, r: _RobotRuntime) -> bool:
        """Attempts to acquire a reserved bay for a robot holding with `pending_bay_kind != ''`."""
        kind = r.pending_bay_kind
        if not kind:
            return False
        if kind == "PICK":
            pick_bay = next((b for b in ("PICK_A", "PICK_B") if self._reserve_bay(b, r.robot_id)), None)
            if pick_bay is None:
                return False
            r.pending_bay_kind = ""
            r.goal_bay = pick_bay
            r.path = self._plan_path_whca(r, STAGING_OF_BAY[pick_bay])
            if r.sm.state != RobotState.NAV_TO_BAY:
                self._safe_transition_robot(r, RobotState.NAV_TO_BAY)
            return True
        if kind == "PACK":
            if "WAIT_PACK" not in self._bay_reservations and self._reserve_bay("PACK_A", r.robot_id):
                r.pending_bay_kind = ""
                r.goal_bay = "PACK_A"
                r.path = self._plan_path_whca(r, STAGING_OF_BAY["PACK_A"])
                if r.sm.state != RobotState.NAV_TO_BAY:
                    self._safe_transition_robot(r, RobotState.NAV_TO_BAY)
                return True
            if self._reserve_bay("WAIT_PACK", r.robot_id):
                r.pending_bay_kind = ""
                r.goal_bay = "WAIT_PACK"
                r.path = self._plan_path_whca(r, "WAIT_PACK")
                if r.sm.state != RobotState.NAV_TO_WAIT:
                    self._safe_transition_robot(r, RobotState.NAV_TO_WAIT)
                return True
            return False
        if kind == "CHARGE":
            chg = self._reserve_free_charge_bay(r)
            if chg is None:
                return False
            r.pending_bay_kind = ""
            r.goal_bay = chg
            r.path = self._plan_path_whca(r, STAGING_OF_BAY[chg])
            if r.sm.state != RobotState.NAV_TO_CHARGE:
                self._safe_transition_robot(r, RobotState.NAV_TO_CHARGE)
            return True
        return False

    # ------------------------------------------------------------------ Arm Planning & 100Hz Interpolation
    def _solve_ik_or_safe(self, xyz: tuple[float, float, float]) -> tuple[float, float, float, float]:
        sol = self.kin.solve_ik_adaptive_topdown(xyz, preferred_pitch_deg=90.0, min_pitch_deg=45.0)
        assert sol.reachable and sol.q is not None, f"OMX IK failed for {xyz}: {sol.reason}"
        return sol.q

    def _robot_tray_world_xy(self, r: _RobotRuntime) -> tuple[float, float]:
        return (
            r.x + TRAY_OFFSET_DX_M * math.cos(r.yaw),
            r.y + TRAY_OFFSET_DX_M * math.sin(r.yaw),
        )

    def _start_pick_skill(self, r: _RobotRuntime, om: OrderStateMachine) -> bool:
        arm = self.arms["omx_pick"]
        if arm.busy:
            return False
        if not self.safety.can_execute_arm_skill(
            bay_id=r.current_cell,
            amr_docked=True,
            amr_cmd_vel_zero=(abs(r.cmd_vel_lin) < 1e-6 and abs(r.cmd_vel_ang) < 1e-6),
            conveyor_stopped=True,
            now_sec=self.sim_time,
        ):
            return False

        jig_ang = {"RED": 65.0, "BLUE": 90.0, "GREEN": 115.0}.get(om.item_color, 90.0)
        jx, jy = _polar_xy(0.23, jig_ang)
        tray_wx, tray_wy = self._robot_tray_world_xy(r)
        bx = tray_wx - OMX_PICK_ORIGIN_XY[0]
        by = tray_wy - OMX_PICK_ORIGIN_XY[1]

        q_jig_hover = self._solve_ik_or_safe((jx, jy, 0.285))
        q_jig_grasp = self._solve_ik_or_safe((jx, jy, 0.215))
        q_bay_hover = self._solve_ik_or_safe((bx, by, 0.305))
        q_bay_place = self._solve_ik_or_safe((bx, by, 0.235))

        arm.waypoints = [
            (q_jig_hover, 0.058),
            (q_jig_grasp, 0.058),
            (q_jig_grasp, 0.044),
            (q_jig_hover, 0.044),
            (q_bay_hover, 0.044),
            (q_bay_place, 0.044),
            (q_bay_place, 0.058),
            (q_bay_hover, 0.058),
            (SAFE_POSE_Q_RAD, 0.056),
        ]
        arm.wp_index = 0
        arm.step_count = 0
        arm.busy = True
        arm.mode = "RULE"
        arm.active_bay = r.current_cell
        arm.active_robot_id = r.robot_id
        arm.active_order_id = om.order_id
        arm.carrying_object = False
        self.safety.set_workspace_lock("omx_pick", True)
        self.safety.set_workspace_lock(r.current_cell, True)
        return True

    def _start_pack_skill(self, r: _RobotRuntime, om: OrderStateMachine) -> bool:
        # P1-B Invariant 3: NEVER ghost-pack an empty tray!
        if r.carrying_color is None:
            return False
        arm = self.arms["omx_pack"]
        if arm.busy:
            return False
        if not is_camera_drift_ok(self.camera_drift_m, self.camera_drift_deg):
            return False
        if self.conveyor_entry_detected:
            return False
        if not self.safety.can_execute_arm_skill(
            bay_id="PACK_A",
            amr_docked=True,
            amr_cmd_vel_zero=(abs(r.cmd_vel_lin) < 1e-6 and abs(r.cmd_vel_ang) < 1e-6),
            conveyor_stopped=(self.safety.conveyor_state == ConveyorBeltState.STOPPED),
            now_sec=self.sim_time,
        ):
            return False

        tray_wx, tray_wy = self._robot_tray_world_xy(r)
        dx_map = tray_wx - OMX_PACK_ORIGIN_XY[0]
        dy_map = tray_wy - OMX_PACK_ORIGIN_XY[1]
        tray_local_x = dy_map
        tray_local_y = -dx_map

        idx = self._order_seq + om.pack_attempt
        box_dx = (((idx * 7) % 5) - 2) * 0.010
        box_dy = (((idx * 3) % 5) - 2) * 0.010
        tx, ty = tray_local_x + box_dx, tray_local_y + box_dy
        cx, cy = 0.0, -0.240

        q_tray_hover = self._solve_ik_or_safe((tx, ty, 0.305))
        q_tray_grasp = self._solve_ik_or_safe((tx, ty, 0.235))
        q_conv_hover = self._solve_ik_or_safe((cx, cy, 0.295))
        q_conv_place = self._solve_ik_or_safe((cx, cy, 0.220))

        arm.waypoints = [
            (q_tray_hover, 0.058),
            (q_tray_grasp, 0.058),
            (q_tray_grasp, 0.044),
            (q_tray_hover, 0.044),
            (q_conv_hover, 0.044),
            (q_conv_place, 0.044),
            (q_conv_place, 0.058),
            (q_conv_hover, 0.058),
            (SAFE_POSE_Q_RAD, 0.056),
        ]
        arm.wp_index = 0
        arm.step_count = 0
        arm.busy = True
        arm.active_bay = "PACK_A"
        arm.active_robot_id = r.robot_id
        arm.active_order_id = om.order_id
        arm.mode = "RULE"
        arm.carrying_object = False

        attempt_num = self._episode_attempt_seq.get(om.order_id, 0) + 1
        self._episode_attempt_seq[om.order_id] = attempt_num
        ep_id = f"{om.order_id.replace('ORD', 'EP')}-A{attempt_num}"
        om.episode_id = ep_id
        arm.episode_id = ep_id

        self.safety.set_workspace_lock("omx_pack", True)
        self.safety.set_workspace_lock("PACK_A", True)
        if self.recorder is not None:
            self.recorder.start_episode(
                order_id=om.order_id,
                episode_id=ep_id,
                robot_id=r.robot_id,
                bay_id="PACK_A",
                attempt=attempt_num,
                policy_version="rule_ik_stage2_v1",
                git_commit="stage2_fleet",
                env="mujoco",
            )
        return True

    def _interpolate_arm_100hz(self, arm: _ArmRuntime, dt: float) -> tuple[bool, list[float]]:
        target_q, target_g = arm.waypoints[arm.wp_index]
        sub_dt = dt / SAFETY_INTERP_SUBSTEPS
        max_step = MAX_ARM_JOINT_VEL_RAD_S * sub_dt
        max_g_step = 0.12 * sub_dt

        reached = False
        for _ in range(SAFETY_INTERP_SUBSTEPS):
            prev_q = list(arm.q)
            prev_g = arm.gripper_m
            done_all = True
            for i in range(4):
                diff = target_q[i] - arm.q[i]
                if abs(diff) > 1e-3:
                    step_v = max(-max_step, min(max_step, diff))
                    nq = arm.q[i] + step_v
                    nq = max(self.kin.p.q_min[i], min(self.kin.p.q_max[i], nq))
                    arm.q[i] = nq
                    done_all = False
                else:
                    arm.q[i] = target_q[i]
                arm.q_vel[i] = (arm.q[i] - prev_q[i]) / sub_dt

            g_diff = target_g - arm.gripper_m
            if abs(g_diff) > 5e-4:
                arm.gripper_m += max(-max_g_step, min(max_g_step, g_diff))
                arm.gripper_m = max(0.0, min(0.060, arm.gripper_m))
                done_all = False
            else:
                arm.gripper_m = target_g
            arm.gripper_vel = (arm.gripper_m - prev_g) / sub_dt
            if done_all:
                reached = True
                break

        action_pos = [float(target_q[0]), float(target_q[1]), float(target_q[2]), float(target_q[3]), float(target_g)]
        return reached, action_pos

    def _step_arm_homing(self, arm: _ArmRuntime, dt: float) -> bool:
        if not arm.needs_homing:
            return False
        if not arm.waypoints:
            arm.waypoints = [(SAFE_POSE_Q_RAD, 0.056)]
            arm.wp_index = 0
        reached, _ = self._interpolate_arm_100hz(arm, dt)
        if reached or arm.max_home_err() <= SAFE_POSE_TOL_RAD:
            arm.q = list(SAFE_POSE_Q_RAD)
            arm.q_vel = [0.0, 0.0, 0.0, 0.0]
            arm.gripper_m = 0.056
            arm.gripper_vel = 0.0
            arm.waypoints.clear()
            arm.wp_index = 0
            arm.needs_homing = False
            self.safety.set_workspace_lock(arm.name, False)
            if arm.name == "omx_pick":
                self.safety.set_workspace_lock("PICK_A", False)
                self.safety.set_workspace_lock("PICK_B", False)
            else:
                self.safety.set_workspace_lock("PACK_A", False)
        return True

    def _step_arm_pick(self, dt: float) -> None:
        arm = self.arms["omx_pick"]
        if self._step_arm_homing(arm, dt):
            return
        if not arm.busy:
            return
        if self._fault_flags["hold_pick_arm_remaining"] > 0.0 and arm.wp_index == 4:
            self._fault_flags["hold_pick_arm_remaining"] = max(0.0, self._fault_flags["hold_pick_arm_remaining"] - dt)
            return
        reached, _ = self._interpolate_arm_100hz(arm, dt)
        arm.step_count += 1
        if reached:
            if arm.wp_index == 2:
                arm.carrying_object = True
            elif arm.wp_index == 6:
                arm.carrying_object = False
            arm.wp_index += 1
            if arm.wp_index >= len(arm.waypoints):
                arm.q = list(SAFE_POSE_Q_RAD)
                arm.q_vel = [0.0, 0.0, 0.0, 0.0]
                arm.busy = False
                bay = arm.active_bay
                rid = arm.active_robot_id
                oid = arm.active_order_id
                arm.active_bay = ""
                arm.active_robot_id = ""
                arm.active_order_id = ""
                self.safety.set_workspace_lock("omx_pick", False)
                self.safety.set_workspace_lock(bay, False)

                r = self.robots[rid]
                om = self.orders[oid]
                if self._fault_flags["pick_empty_tray"]:
                    if om.state == OrderState.PICKING:
                        evict = om.record_pick_failure(max_attempts=2)
                    else:
                        om.pick_attempt += 1
                        evict = om.pick_attempt >= 2
                        if evict:
                            self._safe_transition_order(om, OrderState.FAILED, ErrorCode.DOUBLE_FAIL_EVICTION)
                    if not evict:
                        return
                    self._fault_flags["pick_empty_tray"] = False
                    self.orders_failed += 1
                    r.carrying_color = None
                    r.sm.carrying_order_id = ""
                    r.evict_timer = 0.0
                    self._safe_transition_robot(r, RobotState.EVICTING, safe_pose_verified=True, error_code=ErrorCode.DOUBLE_FAIL_EVICTION)
                    return

                r.carrying_color = om.item_color

    def _step_arm_pack(self, dt: float) -> None:
        arm = self.arms["omx_pack"]
        if self._step_arm_homing(arm, dt):
            return
        if not arm.busy:
            return
        reached, action_pos = self._interpolate_arm_100hz(arm, dt)
        arm.step_count += 1

        hil_active = self._fault_flags["hil_frames_left"] > 0
        if hil_active:
            self._fault_flags["hil_frames_left"] -= 1

        actual_source = "TELEOP" if hil_active else "RULE"
        if self.recorder is not None:
            self.recorder.record_tick_20hz(
                joint_pos=[*arm.q, arm.gripper_m],
                joint_vel=[*arm.q_vel, arm.gripper_vel],
                joint_effort=arm.compute_effort(),
                action_pos=action_pos,
                source=actual_source,
                is_human_intervention=hil_active,
            )

        if reached:
            if arm.wp_index == 2:
                arm.carrying_object = True
            elif arm.wp_index == 6:
                arm.carrying_object = False
            arm.wp_index += 1
            if arm.wp_index >= len(arm.waypoints):
                arm.q = list(SAFE_POSE_Q_RAD)
                arm.q_vel = [0.0, 0.0, 0.0, 0.0]
                arm.busy = False
                rid = arm.active_robot_id
                oid = arm.active_order_id
                arm.active_bay = ""
                arm.active_robot_id = ""
                arm.active_order_id = ""
                self.safety.set_workspace_lock("omx_pack", False)
                self.safety.set_workspace_lock("PACK_A", False)

                r = self.robots[rid]
                om = self.orders[oid]

                if self._fault_flags["pack_double_fail"]:
                    if self.recorder is not None:
                        self.recorder.end_episode(
                            success=False,
                            success_source="pack_grasp_failed",
                            abort=True,
                            error_code=int(ErrorCode.SKILL_EXECUTION_FAILED),
                        )
                    self.rejected_episodes += 1
                    evict = om.record_pack_failure(max_attempts=2)
                    if not evict:
                        return
                    self._fault_flags["pack_double_fail"] = False
                    self.orders_failed += 1
                    r.carrying_color = None
                    r.sm.carrying_order_id = ""
                    r.evict_timer = 0.0
                    self._safe_transition_robot(r, RobotState.EVICTING, safe_pose_verified=True, error_code=ErrorCode.DOUBLE_FAIL_EVICTION)
                    return

                if self.recorder is not None:
                    self.recorder.end_episode(success=True, success_source="conveyor_entry_sensor", abort=False)
                self.promoted_episodes += 1

                self._hb_seq["omx_pack"] += 1
                self.safety.ingest_heartbeat(
                    SafetyHeartbeat(
                        stamp=RosTime.from_sec(self.sim_time),
                        node_name="omx_pack",
                        seq=self._hb_seq["omx_pack"],
                        healthy=True,
                        safe_pose_verified=True,
                        max_joint_home_err_rad=0.0,
                        skill_idle=True,
                    ),
                    now_sec=self.sim_time,
                )

                self._safe_transition_order(om, OrderState.CONVEYOR_OUT)
                self.conveyor_entry_detected = True
                self._conveyor_active_order_id = om.order_id
                self._conveyor_parcel_progress = 0.0

                r.carrying_color = None
                r.sm.carrying_order_id = ""
                r.wait_clear_since = self.sim_time
                r.wait_clear_aged = False
                self._safe_transition_robot(r, RobotState.WAIT_CLEAR)

    # ------------------------------------------------------------------ Conveyor Dual Interlock
    def _step_conveyor(self, dt: float) -> None:
        if self.conveyor_exit_detected and self.sim_time >= self._conveyor_exit_clear_at:
            self.conveyor_exit_detected = False

        if self.safety.conveyor_state == ConveyorBeltState.RUNNING:
            if self._conveyor_jam_active:
                self._conveyor_parcel_progress = min(0.75, self._conveyor_parcel_progress + dt / 2.0)
            else:
                self._conveyor_parcel_progress += dt / (1.8 / self.sim_speed_scale)
            if self._conveyor_flicker_active:
                self.conveyor_entry_detected = (int(self.sim_time * 10) % 2) == 0
                if self._conveyor_parcel_progress > 0.5:
                    self._conveyor_flicker_active = False
                    self.conveyor_entry_detected = False
            elif self._conveyor_parcel_progress > 0.15:
                self.conveyor_entry_detected = False

            if self._conveyor_parcel_progress >= 1.0 and not self._conveyor_jam_active:
                self.conveyor_entry_detected = False
                self.conveyor_exit_detected = True
                self._conveyor_exit_clear_at = self.sim_time + 0.4

        if (
            self.safety.conveyor_state == ConveyorBeltState.STOPPED
            and not self.safety.estop_latched
            and not self.safety.resume_required
            and not self.conveyor_entry_detected
            and not self.conveyor_exit_detected
            and self._conveyor_active_order_id
            and self._conveyor_active_order_id in self.orders
            and self.orders[self._conveyor_active_order_id].state == OrderState.CONVEYOR_OUT
            and self.safety.is_arm_safe_pose("omx_pack", self.sim_time)
        ):
            self.safety.set_conveyor_state(
                SetConveyorStateRequest(
                    target_state=ConveyorBeltState.RUNNING,
                    order_id=self._conveyor_active_order_id,
                    requester="fms_resume_in_flight",
                ),
                now_sec=self.sim_time,
            )

        prev_state = self.safety.conveyor_state
        st = self.safety.update_conveyor(
            entry_detected=self.conveyor_entry_detected,
            exit_detected=self.conveyor_exit_detected,
            now_sec=self.sim_time,
            order_id=self._conveyor_active_order_id,
        )

        if prev_state == ConveyorBeltState.RUNNING and st.state == ConveyorBeltState.STOPPED and self.conveyor_exit_detected:
            oid = self._conveyor_active_order_id
            self._conveyor_active_order_id = ""
            self.safety._conveyor_order_id = ""
            if oid and oid in self.orders and self.orders[oid].state == OrderState.CONVEYOR_OUT:
                self._safe_transition_order(self.orders[oid], OrderState.COMPLETED)
                self.orders_completed += 1
                if any(rb.sm.state == RobotState.WAIT_CLEAR for rb in self.robots.values()):
                    self.conveyor_completed_while_robot_wait_clear += 1
        elif st.state == ConveyorBeltState.FAULT:
            oid = self._conveyor_active_order_id
            self._conveyor_active_order_id = ""
            self.safety._conveyor_order_id = ""
            if oid and oid in self.orders and self.orders[oid].state == OrderState.CONVEYOR_OUT:
                self._safe_transition_order(self.orders[oid], OrderState.FAILED, ErrorCode.CONVEYOR_TIMEOUT_FAULT)
                self.orders_failed += 1
        elif st.state == ConveyorBeltState.RUNNING and self._conveyor_active_order_id:
            self.safety._conveyor_order_id = self._conveyor_active_order_id

    # ------------------------------------------------------------------ Continuous Motion & Yaw Control
    def _begin_move(self, r: _RobotRuntime, target_cell: str, *, speed_mps: float, mux_source: str) -> None:
        r.target_cell = target_cell
        r.move_from_xy = (r.x, r.y)
        r.move_speed_mps = max(0.15, float(speed_mps))
        r.twist_mux_source = mux_source

    def _finish_move_arrival(self, r: _RobotRuntime) -> None:
        dst = CANONICAL_CELLS[r.target_cell]
        prev_cell = r.current_cell
        arrived_cell = r.target_cell
        r.x, r.y = dst.x, dst.y
        r.cmd_vel_lin = 0.0
        r.cmd_vel_ang = 0.0
        r.current_cell = arrived_cell
        r.target_cell = ""
        if prev_cell != arrived_cell:
            self.grid_locks.unlock(prev_cell, r.robot_id)
            self.safety.unlock_cell(prev_cell, r.robot_id)
            if prev_cell == "WAIT_PACK":
                self._release_bay("WAIT_PACK", r.robot_id)

    def _advance_move(self, r: _RobotRuntime, dt: float, *, reverse: bool = False) -> bool:
        dst = CANONICAL_CELLS[r.target_cell]
        dx = dst.x - r.x
        dy = dst.y - r.y
        rem = math.hypot(dx, dy)
        if rem <= 0.008:
            self._finish_move_arrival(r)
            return True

        travel_yaw = math.atan2(dy, dx)
        desired_yaw = _wrap_angle(travel_yaw + math.pi) if reverse else travel_yaw
        dyaw = _wrap_angle(desired_yaw - r.yaw)
        max_dyaw = MAX_ROBOT_ANG_VEL_RAD_S * dt
        step_yaw = max(-max_dyaw, min(max_dyaw, dyaw))
        r.yaw = _wrap_angle(r.yaw + step_yaw)
        r.cmd_vel_ang = step_yaw / max(dt, 1e-6)

        if abs(dyaw) > 0.30:
            r.cmd_vel_lin = 0.0
            r.sm.battery_soc = max(0.05, r.sm.battery_soc - dt * 0.0005)
            return False

        step_dist = min(rem, r.move_speed_mps * self.sim_speed_scale * dt)
        nx = r.x + (dx / rem) * step_dist
        ny = r.y + (dy / rem) * step_dist

        if self._lidar_proximity_blocked(r, nx, ny):
            r.cmd_vel_lin = 0.0
            r.cmd_vel_ang = 0.0
            return False

        r.x, r.y = nx, ny
        r.cmd_vel_lin = (step_dist / max(dt, 1e-6)) * (-1.0 if reverse else 1.0)
        r.sm.battery_soc = max(0.05, r.sm.battery_soc - dt * 0.0022)

        if math.hypot(dst.x - r.x, dst.y - r.y) <= 0.008:
            self._finish_move_arrival(r)
            return True
        return False

    def _next_created_order(self) -> Optional[OrderStateMachine]:
        for om in self.order_list:
            if om.state == OrderState.CREATED:
                return om
        return None

    def _step_robot(self, r: _RobotRuntime, dt: float) -> None:
        st = r.sm.state

        if st == RobotState.CHARGING:
            r.cmd_vel_lin = 0.0
            r.cmd_vel_ang = 0.0
            r.twist_mux_source = "idle"
            r.pending_bay_kind = ""
            r.sm.battery_soc = min(1.0, r.sm.battery_soc + dt * 0.040)
            if not r.active_in_fleet:
                return
            om = self._next_created_order()
            if om is None or r.sm.battery_soc < 0.42:
                return
            pick_bay = next((b for b in ("PICK_A", "PICK_B") if self._reserve_bay(b, r.robot_id)), None)
            if pick_bay is None:
                return
            self._safe_transition_order(om, OrderState.ASSIGNED)
            om.robot_id = r.robot_id
            r.sm.carrying_order_id = om.order_id
            r.next_bay = pick_bay
            r.wait_clear_since = self.sim_time
            r.wait_clear_aged = False
            self._safe_transition_robot(r, RobotState.WAIT_CLEAR)
            return

        if st == RobotState.WAIT_CLEAR:
            r.cmd_vel_lin = 0.0
            r.cmd_vel_ang = 0.0
            r.twist_mux_source = "idle"
            stage = STAGING_OF_BAY.get(r.current_cell, "CORR_0_2")

            if self._fault_flags["block_staging_sec"] > 0.0 and not self.grid_locks.is_blocked_by_obstacle(stage):
                self.grid_locks.block_cell(stage, self.sim_time + self._fault_flags["block_staging_sec"])
                self._fault_flags["block_staging_sec"] = 0.0

            arm_node = self.safety.BAY_TO_ARM.get(r.current_cell)
            wait_elapsed = self.sim_time - r.wait_clear_since
            stage_free = self.grid_locks.is_free_for(stage, r.robot_id)

            # P1-B: If another stationary NAV robot is blocking our exit staging cell, make it yield immediately!
            if not stage_free and not self.grid_locks.is_blocked_by_obstacle(stage):
                self._clear_stage_for_exiting_robot(r, stage)
                stage_free = self.grid_locks.is_free_for(stage, r.robot_id)

            wc = self.safety.evaluate_wait_clear(
                robot_id=r.robot_id,
                arm_node=arm_node,
                staging_cell_id=stage,
                staging_cell_physically_empty=stage_free,
                rear_lidar_clear=r.rear_lidar_clear,
                wait_elapsed_sec=wait_elapsed,
                now_sec=self.sim_time,
                atomic_lock_on_pass=True,
            )
            if wc.aging_boost:
                r.wait_clear_aged = True
            if wc.deadlock_recovery_triggered:
                self.deadlocks += 1
                self.deadlocks_30s += 1
                r.recover_timer = 0.0
                r.recover_action = "wait_clear_deadlock"
                self._safe_transition_robot(r, RobotState.RECOVERING, error_code=ErrorCode.DEADLOCK_TIMEOUT)
                return
            if not wc.permitted:
                self.wait_clear_blocks.append(
                    {"robot_id": r.robot_id, "bay_id": r.current_cell, "staging_cell": stage, "reason": wc.reason}
                )
                return
            if not self.grid_locks.try_lock(stage, r.robot_id):
                self.safety.unlock_cell(stage, r.robot_id)
                return
            self.safety.set_bay_amr_transit(r.current_cell, True)
            self._safe_transition_robot(r, RobotState.UNDOCKING, wait_clear_authorized=True)
            self._begin_move(r, stage, speed_mps=0.55, mux_source="dock_aruco")
            return

        if st == RobotState.UNDOCKING:
            left_bay = r.current_cell
            if not self._advance_move(r, dt, reverse=True):
                return
            # Physically exited `left_bay` (current_cell is now `stage`, target_cell is "") -> safe to release bay!
            self.safety.set_bay_amr_transit(left_bay, False)
            self._release_bay(left_bay, r.robot_id)
            r.sm.current_bay_id = ""
            self._route_after_undock(r)
            return

        if st in (RobotState.NAV_TO_BAY, RobotState.NAV_TO_WAIT, RobotState.NAV_TO_CHARGE):
            # E2 transit cargo drop check
            if (
                self._fault_flags["transit_drop"]
                and r.carrying_color is not None
                and st == RobotState.NAV_TO_BAY
                and r.target_cell == ""
                and CANONICAL_CELLS[r.current_cell].kind == "corridor"
            ):
                self._fault_flags["transit_drop"] = False
                r.carrying_color = None
                r.drop_count += 1
                r.path.clear()
                r.recover_timer = 0.0
                r.recover_action = "transit_drop"
                self._safe_transition_robot(r, RobotState.RECOVERING, error_code=ErrorCode.TRAY_OBJECT_MISSING)
                return

            if r.target_cell:
                self._advance_move(r, dt, reverse=False)
                return

            # P1-A cooldown hold after yielding: stay parked to let higher-priority robot pass cleanly
            if self.sim_time < r.yield_hold_until:
                r.cmd_vel_lin = 0.0
                r.cmd_vel_ang = 0.0
                # Still poll pending bay reservations while holding
                if r.pending_bay_kind:
                    self._try_acquire_pending_bay(r)
                return

            # P1-B: If holding for a full bay (no reserved goal_bay yet), poll reservation & vacate staging + staging conflict peers (CORR_0_2/2_2)
            if r.pending_bay_kind:
                if self._try_acquire_pending_bay(r):
                    return
                if any(CANONICAL_CELLS[p].kind == "staging" for p in conflict_peers(r.current_cell)):
                    self._try_yield_sidestep(r, clear_conflict_of=r.current_cell, hold_sec=1.5)
                r.cmd_vel_lin = 0.0
                r.cmd_vel_ang = 0.0
                return

            # Dedicated WAIT_PACK cell handling
            if st == RobotState.NAV_TO_WAIT and r.goal_bay == "WAIT_PACK":
                if self._reserve_bay("PACK_A", r.robot_id):
                    if r.current_cell != "WAIT_PACK":
                        self._release_bay("WAIT_PACK", r.robot_id)
                    r.goal_bay = "PACK_A"
                    r.path = self._plan_path_whca(r, "STAGE_PACK")
                    self._safe_transition_robot(r, RobotState.NAV_TO_BAY)
                    return
                if r.current_cell == "WAIT_PACK":
                    r.cmd_vel_lin = 0.0
                    r.cmd_vel_ang = 0.0
                    return

            if r.path:
                nxt = r.path[0]
                if self.grid_locks.try_lock(nxt, r.robot_id):
                    self.safety.lock_cell(nxt, r.robot_id)
                    r.path.pop(0)
                    r.blocked_wait_sec = 0.0
                    if r.current_cell == "WAIT_PACK" and r.goal_bay == "PACK_A":
                        self._release_bay("WAIT_PACK", r.robot_id)
                    self._begin_move(r, nxt, speed_mps=0.80, mux_source="nav2")
                else:
                    r.cmd_vel_lin = 0.0
                    r.cmd_vel_ang = 0.0
                    r.blocked_wait_sec += dt
                    blocker_id = self.grid_locks.conflict_blocker(nxt, r.robot_id)
                    blocker = self.robots.get(blocker_id) if blocker_id else None

                    # P1-C: Strict Total-Order Asymmetric Contention Resolution (NEVER symmetric mutual sidestep!)
                    if blocker is not None:
                        my_key = self._robot_priority_key(r)
                        blk_key = self._robot_priority_key(blocker)
                        if my_key < blk_key:
                            # I have HIGHER priority -> I NEVER sidestep; ask lower-priority blocker to yield!
                            if r.blocked_wait_sec >= 0.35 and blocker.target_cell == "":
                                avoid = set(r.path[:4]) | {r.current_cell}
                                if not self._try_yield_sidestep(blocker, clear_conflict_of=nxt, avoid_cells=avoid, hold_sec=2.8):
                                    # Blocker is docked/trapped (cannot yield) -> replan around it via WHCA*,
                                    # or step aside 1 cell off a cul-de-sac mouth if blocker is trapped behind us!
                                    if r.blocked_wait_sec >= 0.8:
                                        dest_cell = r.goal_bay if r.goal_bay == "WAIT_PACK" else STAGING_OF_BAY.get(r.goal_bay, r.goal_bay)
                                        alt = self._plan_path_whca(r, dest_cell, extra_avoid=set(conflict_peers(nxt)))
                                        if alt and alt[0] != nxt and self.grid_locks.is_free_for(alt[0], r.robot_id):
                                            r.path = alt
                                            r.blocked_wait_sec = 0.0
                                        elif (
                                            r.blocked_wait_sec >= 1.2
                                            and blocker.sm.state in (RobotState.NAV_TO_BAY, RobotState.NAV_TO_WAIT, RobotState.NAV_TO_CHARGE)
                                        ):
                                            self._try_yield_sidestep(
                                                r,
                                                clear_conflict_of=r.current_cell,
                                                avoid_cells={nxt, blocker.current_cell},
                                                hold_sec=2.2,
                                            )
                        else:
                            # I have LOWER priority -> first try alternate WHCA* route, else I yield & hold!
                            if r.blocked_wait_sec >= 0.6:
                                dest_cell = r.goal_bay if r.goal_bay == "WAIT_PACK" else STAGING_OF_BAY.get(r.goal_bay, r.goal_bay)
                                alt = self._plan_path_whca(r, dest_cell, extra_avoid=set(conflict_peers(nxt)))
                                if alt and alt[0] != nxt and self.grid_locks.is_free_for(alt[0], r.robot_id):
                                    r.path = alt
                                    r.blocked_wait_sec = 0.0
                                elif r.blocked_wait_sec >= 1.1:
                                    avoid = set(blocker.path[:4]) | {blocker.current_cell}
                                    if blocker.target_cell:
                                        avoid.add(blocker.target_cell)
                                    self._try_yield_sidestep(r, clear_conflict_of=r.current_cell, avoid_cells=avoid, hold_sec=2.0)
                    elif r.blocked_wait_sec >= 0.8:
                        dest_cell = r.goal_bay if r.goal_bay == "WAIT_PACK" else STAGING_OF_BAY.get(r.goal_bay, r.goal_bay)
                        alt = self._plan_path_whca(r, dest_cell, extra_avoid=set(conflict_peers(nxt)))
                        if alt and alt[0] != nxt:
                            r.path = alt
                            r.blocked_wait_sec = 0.0
                return

            if not r.goal_bay:
                return

            expected_stage = r.goal_bay if r.goal_bay == "WAIT_PACK" else STAGING_OF_BAY.get(r.goal_bay, r.goal_bay)
            if r.current_cell != expected_stage:
                r.path = self._plan_path_whca(r, expected_stage)
                return

            if r.goal_bay == "WAIT_PACK":
                return

            # P1-B Invariant 2: Must own bay reservation BEFORE entering DOCKING!
            if self._bay_reservations.get(r.goal_bay) != r.robot_id:
                if not self._reserve_bay(r.goal_bay, r.robot_id):
                    # Convert to pending reservation wait & vacate staging cell!
                    if r.goal_bay.startswith("PICK"):
                        r.pending_bay_kind = "PICK"
                    elif r.goal_bay == "PACK_A":
                        r.pending_bay_kind = "PACK"
                    else:
                        r.pending_bay_kind = "CHARGE"
                    r.goal_bay = ""
                    self._try_yield_sidestep(r, clear_conflict_of=r.current_cell, hold_sec=1.5)
                    return

            can_enter, _ = self.safety.can_enter_bay(r.goal_bay, self.sim_time)
            if not can_enter:
                r.workspace_waiting = True
                r.cmd_vel_lin = 0.0
                r.cmd_vel_ang = 0.0
                return
            if not self.grid_locks.try_lock(r.goal_bay, r.robot_id):
                r.cmd_vel_lin = 0.0
                r.cmd_vel_ang = 0.0
                return

            r.workspace_waiting = False
            self.safety.set_bay_amr_transit(r.goal_bay, True)
            r.dock_timer = 0.0
            r.dock_phase = "ALIGN_YAW"
            r.occluded = False
            r.dock_in_blind_spot = False
            r.dock_odom_x, r.dock_odom_y, r.dock_odom_yaw = r.x, r.y, r.yaw
            r.dock_slip_yaw_bias = self._rng.uniform(-0.012, 0.012)
            r.dock_slip_lin_bias = self._rng.uniform(-0.0015, 0.0015)
            self._safe_transition_robot(r, RobotState.DOCKING)
            r.target_cell = r.goal_bay
            r.twist_mux_source = "dock_aruco"
            return

        if st == RobotState.DOCKING:
            if self._fault_flags["aruco_occlude"] and not r.occluded:
                self._fault_flags["aruco_occlude"] = False
                r.occluded = True
                r.dock_timer = 0.0
            if r.occluded:
                r.cmd_vel_lin = 0.0
                r.cmd_vel_ang = 0.0
                r.dock_phase = "OCCLUDED_WAIT"
                r.dock_timer += dt
                if r.dock_timer >= DOCK_TIMEOUT_SEC:
                    r.occluded = False
                    self.safety.set_bay_amr_transit(r.goal_bay, False)
                    r.recover_timer = 0.0
                    r.recover_action = "dock_retry"
                    self._safe_transition_robot(r, RobotState.RECOVERING, error_code=ErrorCode.DOCK_TIMEOUT)
                    stage = STAGING_OF_BAY[r.goal_bay]
                    if self.grid_locks.try_lock(stage, r.robot_id):
                        self._begin_move(r, stage, speed_mps=0.40, mux_source="dock_aruco")
                return

            bay = r.goal_bay
            dst = CANONICAL_CELLS[bay]
            ux, uy = math.cos(dst.yaw), math.sin(dst.yaw)
            lx, ly = -uy, ux

            dx_true = r.x - dst.x
            dy_true = r.y - dst.y
            along_true = dx_true * ux + dy_true * uy
            lat_true = dx_true * lx + dy_true * ly
            yaw_true = _wrap_angle(r.yaw - dst.yaw)
            dist_rem = max(0.0, -along_true)

            if self._fault_flags["low_light"] and dist_rem > ODOM_BLIND_SPOT_M:
                self._fault_flags["low_light"] = False
                r.low_light_timer = 1.5
            if r.low_light_timer > 0.0:
                r.low_light_timer = max(0.0, r.low_light_timer - dt)
                r.cmd_vel_lin = 0.0
                r.cmd_vel_ang = 0.0
                r.dock_phase = "LOW_LIGHT_REACQUIRE"
                return

            if not r.dock_in_blind_spot and dist_rem > 0.25 and abs(yaw_true) > 0.08:
                r.dock_phase = "ALIGN_YAW"
                w_cmd = max(-1.8, min(1.8, -2.5 * yaw_true))
                r.cmd_vel_lin = 0.0
                r.cmd_vel_ang = w_cmd
                r.twist_mux_source = "dock_aruco"
                r.yaw = _wrap_angle(r.yaw + w_cmd * dt)
                r.dock_odom_x, r.dock_odom_y, r.dock_odom_yaw = r.x, r.y, r.yaw
                return

            if not r.dock_in_blind_spot and dist_rem > ODOM_BLIND_SPOT_M:
                r.dock_phase = "ARUCO_SERVO"
                lat_meas = lat_true + self._rng.uniform(-0.0012, 0.0012)
                yaw_meas = yaw_true + self._rng.uniform(-0.0035, 0.0035)
                v_cmd = max(0.10, min(0.26, 0.85 * dist_rem))
                desired_rel_yaw = math.atan2(-2.5 * lat_meas, max(0.18, v_cmd))
                w_cmd = max(-1.2, min(1.2, 3.2 * _wrap_angle(desired_rel_yaw - yaw_meas)))
                r.dock_odom_x = r.x + self._rng.uniform(-0.0010, 0.0010)
                r.dock_odom_y = r.y + self._rng.uniform(-0.0010, 0.0010)
                r.dock_odom_yaw = _wrap_angle(r.yaw + self._rng.uniform(-0.0030, 0.0030))
            else:
                r.dock_in_blind_spot = True
                r.dock_phase = "ODOM_FINAL"
                odx = r.dock_odom_x - dst.x
                ody = r.dock_odom_y - dst.y
                odom_along = odx * ux + ody * uy
                odom_lat = odx * lx + ody * ly
                odom_yaw = _wrap_angle(r.dock_odom_yaw - dst.yaw)
                odom_rem = max(0.0, -odom_along)
                if odom_rem <= 0.003:
                    euclid_err = math.hypot(along_true, lat_true)
                    if (euclid_err > 0.015 or abs(yaw_true) > math.radians(3.0)) and r.dock_retry_count < 1:
                        r.dock_retry_count += 1
                        r.cmd_vel_lin = 0.0
                        r.cmd_vel_ang = 0.0
                        self.safety.set_bay_amr_transit(bay, False)
                        r.recover_timer = 0.0
                        r.recover_action = "dock_retry"
                        self._safe_transition_robot(r, RobotState.RECOVERING, error_code=ErrorCode.DOCK_TOLERANCE_EXCEEDED)
                        stage = STAGING_OF_BAY[bay]
                        if self.grid_locks.try_lock(stage, r.robot_id):
                            self._begin_move(r, stage, speed_mps=0.40, mux_source="dock_aruco")
                        return

                    prev_cell = r.current_cell
                    r.cmd_vel_lin = 0.0
                    r.cmd_vel_ang = 0.0
                    r.twist_mux_source = "idle"
                    if prev_cell != bay:
                        self.grid_locks.unlock(prev_cell, r.robot_id)
                        self.safety.unlock_cell(prev_cell, r.robot_id)
                    r.current_cell = bay
                    r.target_cell = ""
                    r.sm.current_bay_id = bay
                    r.dock_phase = "DOCKED"
                    r.dock_retry_count = 0
                    self.safety.set_bay_amr_transit(bay, False)
                    # Guarantee reservation reflects physical occupancy
                    self._bay_reservations[bay] = r.robot_id

                    r.dock_lateral_err_m = round(float(lat_true), 5)
                    r.dock_yaw_err_rad = round(float(yaw_true), 5)
                    r.dock_euclidean_err_m = round(float(euclid_err), 5)
                    self.max_dock_lateral_err_m = max(self.max_dock_lateral_err_m, abs(r.dock_lateral_err_m))
                    self.max_dock_yaw_err_rad = max(self.max_dock_yaw_err_rad, abs(r.dock_yaw_err_rad))
                    self.max_dock_euclidean_m = max(self.max_dock_euclidean_m, euclid_err)

                    if bay.startswith("CHG"):
                        self._release_bay("WAIT_PACK", r.robot_id)
                        self._safe_transition_robot(r, RobotState.CHARGING)
                    elif bay.startswith("PICK"):
                        self._release_bay("WAIT_PACK", r.robot_id)
                        self._safe_transition_robot(r, RobotState.DOCKED_PICK)
                        om = self.orders.get(r.sm.carrying_order_id)
                        if om is not None and om.state == OrderState.ASSIGNED:
                            self._safe_transition_order(om, OrderState.PICKING)
                    elif bay == "PACK_A":
                        self._release_bay("WAIT_PACK", r.robot_id)
                        self._safe_transition_robot(r, RobotState.DOCKED_PACK)
                        om = self.orders.get(r.sm.carrying_order_id)
                        if om is not None and om.state == OrderState.IN_TRANSIT:
                            if r.carrying_color is not None:
                                self._safe_transition_order(om, OrderState.PACKING)
                    return

                v_cmd = max(0.03, min(0.14, 0.80 * odom_rem))
                desired_rel_yaw = math.atan2(-1.6 * odom_lat, max(0.15, v_cmd))
                w_cmd = max(-0.6, min(0.6, 2.2 * _wrap_angle(desired_rel_yaw - odom_yaw)))

            v_true = max(0.0, v_cmd + r.dock_slip_lin_bias + self._rng.uniform(-0.001, 0.001))
            w_true = w_cmd + r.dock_slip_yaw_bias + self._rng.uniform(-0.006, 0.006)
            nyaw = _wrap_angle(r.yaw + w_true * dt)
            nx = r.x + v_true * math.cos(nyaw) * dt
            ny = r.y + v_true * math.sin(nyaw) * dt
            if self._lidar_proximity_blocked(r, nx, ny):
                r.cmd_vel_lin = 0.0
                r.cmd_vel_ang = 0.0
                return

            r.cmd_vel_lin = v_cmd
            r.cmd_vel_ang = w_cmd
            r.twist_mux_source = "dock_aruco"
            if r.dock_in_blind_spot:
                r.dock_odom_yaw = _wrap_angle(r.dock_odom_yaw + w_cmd * dt)
                r.dock_odom_x += v_cmd * math.cos(r.dock_odom_yaw) * dt
                r.dock_odom_y += v_cmd * math.sin(r.dock_odom_yaw) * dt
            r.yaw = nyaw
            r.x, r.y = nx, ny
            r.sm.battery_soc = max(0.05, r.sm.battery_soc - dt * 0.0015)
            return

        if st == RobotState.DOCKED_PICK:
            r.cmd_vel_lin = 0.0
            r.cmd_vel_ang = 0.0
            om = self.orders.get(r.sm.carrying_order_id)
            if om is not None and r.carrying_color is None:
                self._start_pick_skill(r, om)
                return
            if r.carrying_color is not None:
                dest: Optional[str] = None
                if "WAIT_PACK" not in self._bay_reservations and self._reserve_bay("PACK_A", r.robot_id):
                    dest = "PACK_A"
                elif self._reserve_bay("WAIT_PACK", r.robot_id):
                    dest = "WAIT_PACK"
                if dest is not None:
                    r.next_bay = dest
                    r.wait_clear_since = self.sim_time
                    r.wait_clear_aged = False
                    self._safe_transition_robot(r, RobotState.WAIT_CLEAR)
            return

        if st == RobotState.DOCKED_PACK:
            r.cmd_vel_lin = 0.0
            r.cmd_vel_ang = 0.0
            om = self.orders.get(r.sm.carrying_order_id)
            if om is not None and r.carrying_color is None:
                # P1-B Invariant 3: Ghost empty tray guard — divert back to pickup recovery instead of packing empty tray
                r.wait_clear_since = self.sim_time
                r.next_bay = ""
                self._safe_transition_robot(r, RobotState.WAIT_CLEAR)
                return
            if om is not None and om.state == OrderState.PACKING:
                self._start_pack_skill(r, om)
            return

        if st == RobotState.EVICTING:
            r.cmd_vel_lin = 0.0
            r.cmd_vel_ang = 0.0
            r.evict_timer += dt
            if r.evict_timer >= 0.5:
                r.wait_clear_since = self.sim_time
                r.wait_clear_aged = False
                self._safe_transition_robot(r, RobotState.WAIT_CLEAR)
            return

        if st == RobotState.RECOVERING:
            bay_arm_name = self.safety.BAY_TO_ARM.get(r.current_cell) or self.safety.BAY_TO_ARM.get(r.goal_bay)
            if bay_arm_name and self.arms[bay_arm_name].needs_homing:
                r.cmd_vel_lin = 0.0
                r.cmd_vel_ang = 0.0
                return

            if r.pre_estop_state == RobotState.DOCKING:
                stage = STAGING_OF_BAY.get(r.goal_bay, r.current_cell)
                if not self.grid_locks.is_free_for(stage, r.robot_id):
                    self._clear_stage_for_exiting_robot(r, stage)
                if not self.grid_locks.try_lock(stage, r.robot_id):
                    r.cmd_vel_lin = 0.0
                    r.cmd_vel_ang = 0.0
                    return
                r.pre_estop_state = None
                r.recover_backout_bay = r.goal_bay
                r.recover_redock_bay = r.goal_bay
                self._begin_move(r, stage, speed_mps=0.40, mux_source="dock_aruco")

            if r.pre_estop_state == RobotState.UNDOCKING and r.current_cell in STAGING_OF_BAY:
                stage = STAGING_OF_BAY[r.current_cell]
                if not self.grid_locks.is_free_for(stage, r.robot_id):
                    self._clear_stage_for_exiting_robot(r, stage)
                if not self.grid_locks.try_lock(stage, r.robot_id):
                    r.cmd_vel_lin = 0.0
                    r.cmd_vel_ang = 0.0
                    return
                r.pre_estop_state = None
                r.recover_backout_bay = r.current_cell
                r.recover_redock_bay = ""
                if r.target_cell != stage:
                    self._begin_move(r, stage, speed_mps=0.55, mux_source="dock_aruco")

            if r.target_cell:
                is_rev = bool(r.recover_backout_bay or r.recover_action == "dock_retry")
                self._advance_move(r, dt, reverse=is_rev)
                return

            if r.recover_backout_bay:
                left_bay = r.recover_backout_bay
                r.recover_backout_bay = ""
                self.safety.set_bay_amr_transit(left_bay, False)
                self.grid_locks.unlock(left_bay, r.robot_id)
                r.sm.current_bay_id = ""
                if r.recover_redock_bay == left_bay:
                    # Keep physical reservation & re-dock cleanly into the same bay
                    self._bay_reservations[left_bay] = r.robot_id
                    r.goal_bay = left_bay
                    r.path = []
                    r.recover_redock_bay = ""
                    r.pre_estop_state = None
                    next_nav = RobotState.NAV_TO_CHARGE if left_bay.startswith("CHG") else RobotState.NAV_TO_BAY
                    self._safe_transition_robot(r, next_nav, operation_resumed=True)
                    return
                self._release_bay(left_bay, r.robot_id)
                r.pre_estop_state = None
                self._resume_route_from_corridor_or_staging(r)
                return

            r.recover_timer += dt
            if r.recover_timer < 0.2:
                return
            action = r.recover_action
            r.recover_action = ""
            if action == "dock_retry":
                stage = STAGING_OF_BAY.get(r.goal_bay, r.current_cell)
                if r.current_cell != stage and not r.target_cell:
                    if not self.grid_locks.is_free_for(stage, r.robot_id):
                        self._clear_stage_for_exiting_robot(r, stage)
                    if not self.grid_locks.try_lock(stage, r.robot_id):
                        r.recover_action = "dock_retry"
                        return
                    self._begin_move(r, stage, speed_mps=0.40, mux_source="dock_aruco")
                    r.recover_action = "dock_retry"
                    return
                # P2 cleanup: unlock bay lock once safely back at staging
                if r.goal_bay and r.goal_bay != r.current_cell:
                    self.grid_locks.unlock(r.goal_bay, r.robot_id)
                target_state = RobotState.NAV_TO_CHARGE if r.goal_bay.startswith("CHG") else RobotState.NAV_TO_BAY
                self._safe_transition_robot(r, target_state, operation_resumed=True)
                return
            if action == "wait_clear_deadlock":
                stage = STAGING_OF_BAY.get(r.current_cell, "")
                if stage:
                    self.grid_locks.unblock_cell(stage)
                    self._clear_stage_for_exiting_robot(r, stage)
                r.wait_clear_since = self.sim_time
                r.wait_clear_aged = True
                self._safe_transition_robot(r, RobotState.WAIT_CLEAR, operation_resumed=True)
                return
            if action == "transit_drop":
                om = self.orders.get(r.sm.carrying_order_id)
                self._release_bay("PACK_A", r.robot_id)
                self._release_bay("WAIT_PACK", r.robot_id)
                if om is not None and r.drop_count == 1:
                    # P1-B Invariant 2: NEVER force unreserved "PICK_A" fallback when both PICK_A/B are full!
                    pick_bay = next((b for b in ("PICK_A", "PICK_B") if self._reserve_bay(b, r.robot_id)), None)
                    if pick_bay is not None:
                        r.goal_bay = pick_bay
                        r.pending_bay_kind = ""
                        r.path = self._plan_path_whca(r, STAGING_OF_BAY[pick_bay])
                    else:
                        r.goal_bay = ""
                        r.pending_bay_kind = "PICK"
                        hold = self._pick_corridor_hold_cell(r)
                        r.path = self._plan_path_whca(r, hold) if r.current_cell != hold else []
                    self._safe_transition_robot(r, RobotState.NAV_TO_BAY, operation_resumed=True)
                else:
                    if om is not None and om.state not in (OrderState.COMPLETED, OrderState.FAILED, OrderState.CANCELLED):
                        self._safe_transition_order(om, OrderState.FAILED, ErrorCode.TRAY_OBJECT_MISSING)
                        self.orders_failed += 1
                    r.sm.carrying_order_id = ""
                    r.drop_count = 0
                    chg = self._reserve_free_charge_bay(r)
                    if chg is not None:
                        r.goal_bay = chg
                        r.pending_bay_kind = ""
                        r.path = self._plan_path_whca(r, STAGING_OF_BAY[chg])
                    else:
                        r.goal_bay = ""
                        r.pending_bay_kind = "CHARGE"
                        r.path = []
                    self._safe_transition_robot(r, RobotState.NAV_TO_CHARGE, operation_resumed=True)
                return

            r.pre_estop_state = None
            om = self.orders.get(r.sm.carrying_order_id)

            # P1-B Invariant 3: Re-dock PICK_* if PICKING OR IN_TRANSIT(E2 retry) with empty tray!
            if (
                r.current_cell.startswith("PICK")
                and om is not None
                and om.state in (OrderState.PICKING, OrderState.IN_TRANSIT)
                and r.carrying_color is None
            ):
                stage = STAGING_OF_BAY[r.current_cell]
                if not self.grid_locks.is_free_for(stage, r.robot_id):
                    self._clear_stage_for_exiting_robot(r, stage)
                if not self.grid_locks.try_lock(stage, r.robot_id):
                    return
                self.safety.set_bay_amr_transit(r.current_cell, True)
                r.recover_backout_bay = r.current_cell
                r.recover_redock_bay = r.current_cell
                self._begin_move(r, stage, speed_mps=0.55, mux_source="dock_aruco")
                return

            # Re-dock PACK_A ONLY if carrying cargo & order is still PACKING
            if r.current_cell == "PACK_A" and om is not None and om.state == OrderState.PACKING and r.carrying_color is not None:
                stage = STAGING_OF_BAY["PACK_A"]
                if not self.grid_locks.is_free_for(stage, r.robot_id):
                    self._clear_stage_for_exiting_robot(r, stage)
                if not self.grid_locks.try_lock(stage, r.robot_id):
                    return
                self.safety.set_bay_amr_transit("PACK_A", True)
                r.recover_backout_bay = "PACK_A"
                r.recover_redock_bay = "PACK_A"
                self._begin_move(r, stage, speed_mps=0.55, mux_source="dock_aruco")
                return

            if CANONICAL_CELLS[r.current_cell].kind in ("bay", "charge"):
                # P1-B Invariant 1: physically inside a bay -> guarantee reservation belongs to us!
                self._bay_reservations[r.current_cell] = r.robot_id
                if r.current_cell.startswith("CHG") and not r.sm.carrying_order_id:
                    self._safe_transition_robot(r, RobotState.CHARGING, operation_resumed=True)
                else:
                    r.wait_clear_since = self.sim_time
                    self._safe_transition_robot(r, RobotState.WAIT_CLEAR, operation_resumed=True)
                return

            self._resume_route_from_corridor_or_staging(r)

    def _resume_route_from_corridor_or_staging(self, r: _RobotRuntime) -> None:
        """P1-B Invariant 2: Rebuilds route strictly honoring `_reserve_bay` (ZERO unreserved bay routing)."""
        om = self.orders.get(r.sm.carrying_order_id)
        if om is not None and (om.state == OrderState.ASSIGNED or (om.state in (OrderState.PICKING, OrderState.IN_TRANSIT) and r.carrying_color is None)):
            pref = r.goal_bay if r.goal_bay.startswith("PICK") else (r.next_bay if r.next_bay.startswith("PICK") else "PICK_A")
            alt = "PICK_B" if pref == "PICK_A" else "PICK_A"
            pick_bay = next((b for b in (pref, alt) if self._reserve_bay(b, r.robot_id)), None)
            if pick_bay is not None:
                r.goal_bay = pick_bay
                r.pending_bay_kind = ""
                r.path = self._plan_path_whca(r, STAGING_OF_BAY[pick_bay])
            else:
                r.goal_bay = ""
                r.pending_bay_kind = "PICK"
                hold = self._pick_corridor_hold_cell(r)
                r.path = self._plan_path_whca(r, hold) if r.current_cell != hold else []
            self._safe_transition_robot(r, RobotState.NAV_TO_BAY, operation_resumed=True)
            return

        if om is not None and om.state in (OrderState.PICKING, OrderState.IN_TRANSIT, OrderState.PACKING) and r.carrying_color is not None:
            if om.state == OrderState.PICKING:
                self._safe_transition_order(om, OrderState.IN_TRANSIT)
            if self._bay_reservations.get("PACK_A") == r.robot_id or ("WAIT_PACK" not in self._bay_reservations and self._reserve_bay("PACK_A", r.robot_id)):
                r.goal_bay = "PACK_A"
                r.pending_bay_kind = ""
                r.path = self._plan_path_whca(r, STAGING_OF_BAY["PACK_A"])
                self._safe_transition_robot(r, RobotState.NAV_TO_BAY, operation_resumed=True)
            elif self._reserve_bay("WAIT_PACK", r.robot_id):
                r.goal_bay = "WAIT_PACK"
                r.pending_bay_kind = ""
                r.path = self._plan_path_whca(r, "WAIT_PACK")
                self._safe_transition_robot(r, RobotState.NAV_TO_WAIT, operation_resumed=True)
            else:
                # Both PACK_A & WAIT_PACK reserved by other robots -> hold in corridor until one frees!
                r.goal_bay = ""
                r.pending_bay_kind = "PACK"
                hold = self._pick_corridor_hold_cell(r)
                r.path = self._plan_path_whca(r, hold) if r.current_cell != hold else []
                self._safe_transition_robot(r, RobotState.NAV_TO_WAIT, operation_resumed=True)
            return

        nxt_order = self._next_created_order()
        if nxt_order is not None and r.sm.can_chain_dispatch(0.15, 0.08, 0.15):
            pick_bay = next((b for b in ("PICK_A", "PICK_B") if self._reserve_bay(b, r.robot_id)), None)
            if pick_bay is not None:
                self._safe_transition_order(nxt_order, OrderState.ASSIGNED)
                nxt_order.robot_id = r.robot_id
                r.sm.carrying_order_id = nxt_order.order_id
                r.goal_bay = pick_bay
                r.pending_bay_kind = ""
                r.path = self._plan_path_whca(r, STAGING_OF_BAY[pick_bay])
                self.chain_dispatches += 1
                self._safe_transition_robot(r, RobotState.NAV_TO_BAY, operation_resumed=True)
                return

        chg = self._reserve_free_charge_bay(r)
        if chg is not None:
            r.goal_bay = chg
            r.pending_bay_kind = ""
            r.path = self._plan_path_whca(r, STAGING_OF_BAY[chg])
        else:
            r.goal_bay = ""
            r.pending_bay_kind = "CHARGE"
            hold = self._pick_corridor_hold_cell(r)
            r.path = self._plan_path_whca(r, hold) if r.current_cell != hold else []
        self._safe_transition_robot(r, RobotState.NAV_TO_CHARGE, operation_resumed=True)

    def _route_after_undock(self, r: _RobotRuntime) -> None:
        om = self.orders.get(r.sm.carrying_order_id)
        if om is not None and (om.state == OrderState.ASSIGNED or (om.state in (OrderState.PICKING, OrderState.IN_TRANSIT) and r.carrying_color is None)):
            pref = r.next_bay if r.next_bay.startswith("PICK") else "PICK_A"
            alt = "PICK_B" if pref == "PICK_A" else "PICK_A"
            pick_bay = next((b for b in (pref, alt) if self._reserve_bay(b, r.robot_id)), None)
            if pick_bay is not None:
                r.goal_bay = pick_bay
                r.pending_bay_kind = ""
                r.path = self._plan_path_whca(r, STAGING_OF_BAY[pick_bay])
            else:
                r.goal_bay = ""
                r.pending_bay_kind = "PICK"
                hold = self._pick_corridor_hold_cell(r)
                r.path = self._plan_path_whca(r, hold) if r.current_cell != hold else []
            self._safe_transition_robot(r, RobotState.NAV_TO_BAY)
            return

        if om is not None and om.state in (OrderState.PICKING, OrderState.IN_TRANSIT) and r.carrying_color is not None:
            if om.state == OrderState.PICKING:
                self._safe_transition_order(om, OrderState.IN_TRANSIT)
            if r.next_bay == "WAIT_PACK" and self._reserve_bay("WAIT_PACK", r.robot_id):
                r.goal_bay = "WAIT_PACK"
                r.pending_bay_kind = ""
                r.path = self._plan_path_whca(r, "WAIT_PACK")
                self._safe_transition_robot(r, RobotState.NAV_TO_WAIT)
            elif self._bay_reservations.get("PACK_A") == r.robot_id or ("WAIT_PACK" not in self._bay_reservations and self._reserve_bay("PACK_A", r.robot_id)):
                r.goal_bay = "PACK_A"
                r.pending_bay_kind = ""
                r.path = self._plan_path_whca(r, STAGING_OF_BAY["PACK_A"])
                self._safe_transition_robot(r, RobotState.NAV_TO_BAY)
            elif self._reserve_bay("WAIT_PACK", r.robot_id):
                r.goal_bay = "WAIT_PACK"
                r.pending_bay_kind = ""
                r.path = self._plan_path_whca(r, "WAIT_PACK")
                self._safe_transition_robot(r, RobotState.NAV_TO_WAIT)
            else:
                r.goal_bay = ""
                r.pending_bay_kind = "PACK"
                hold = self._pick_corridor_hold_cell(r)
                r.path = self._plan_path_whca(r, hold) if r.current_cell != hold else []
                self._safe_transition_robot(r, RobotState.NAV_TO_WAIT)
            return

        nxt_order = self._next_created_order()
        if nxt_order is not None and r.sm.can_chain_dispatch(0.15, 0.08, 0.15):
            pick_bay = next((b for b in ("PICK_A", "PICK_B") if self._reserve_bay(b, r.robot_id)), None)
            if pick_bay is not None:
                self._safe_transition_order(nxt_order, OrderState.ASSIGNED)
                nxt_order.robot_id = r.robot_id
                r.sm.carrying_order_id = nxt_order.order_id
                r.goal_bay = pick_bay
                r.pending_bay_kind = ""
                r.path = self._plan_path_whca(r, STAGING_OF_BAY[pick_bay])
                self.chain_dispatches += 1
                self._safe_transition_robot(r, RobotState.NAV_TO_BAY)
                return

        chg = self._reserve_free_charge_bay(r)
        if chg is not None:
            r.goal_bay = chg
            r.pending_bay_kind = ""
            r.path = self._plan_path_whca(r, STAGING_OF_BAY[chg])
        else:
            r.goal_bay = ""
            r.pending_bay_kind = "CHARGE"
            hold = self._pick_corridor_hold_cell(r)
            r.path = self._plan_path_whca(r, hold) if r.current_cell != hold else []
        self._safe_transition_robot(r, RobotState.NAV_TO_CHARGE)

    # ------------------------------------------------------------------ WebSocket Command & Payloads
    def _ack(self, req_id: str, cmd: str, accepted: bool, error_code: ErrorCode | int, message: str) -> dict[str, Any]:
        return {
            "schema_version": SCHEMA_VERSION,
            "type": "command_ack",
            "timestamp_ms": int(time.time() * 1000),
            "request_id": str(req_id or ""),
            "command": cmd,
            "accepted": bool(accepted),
            "error_code": int(error_code),
            "message": message,
        }

    def _record_mttr(self, fault_key: str) -> None:
        t0 = self._fault_injected_at.pop(fault_key, None)
        if t0 is not None:
            mttr = max(0.0, round(self.sim_time - t0, 3))
            self.last_mttr_sec = mttr
            self._mttr_samples.append(mttr)

    def handle_ws_command(self, msg: Any) -> dict[str, Any]:
        if not isinstance(msg, dict):
            return self._ack("", "unknown", False, ErrorCode.INVALID_ARGUMENT, "Command payload must be a JSON object")

        raw_type = msg.get("type")
        cmd = raw_type if isinstance(raw_type, str) else ""
        raw_req_id = msg.get("request_id")
        req_id = raw_req_id if isinstance(raw_req_id, str) else ""

        try:
            if cmd == "trigger_estop":
                raw_op = msg.get("operator_id")
                raw_reason = msg.get("reason")
                op = raw_op.strip() if isinstance(raw_op, str) and raw_op.strip() else "unspecified_operator"
                reason = raw_reason.strip() if isinstance(raw_reason, str) and raw_reason.strip() else "emergency_trigger"
                res = self.safety.trigger_estop_service(TriggerEStopRequest(operator_id=op, reason=reason))
                self._fault_injected_at.setdefault("ESTOP", self.sim_time)
                self._halt_all_actuators_on_safety()
                return self._ack(req_id, cmd, res.accepted, ErrorCode.OK, res.message)

            if cmd == "reset_estop":
                raw_op = msg.get("operator_id")
                raw_confirm = msg.get("confirm_clear")
                raw_reason = msg.get("reason")
                if not isinstance(raw_op, str) or not raw_op.strip():
                    return self._ack(
                        req_id, cmd, False, ErrorCode.ESTOP_RESET_DENIED_UNCONFIRMED,
                        "Reset denied: non-empty string operator_id required.",
                    )
                if raw_confirm is not True:
                    return self._ack(
                        req_id, cmd, False, ErrorCode.ESTOP_RESET_DENIED_UNCONFIRMED,
                        "Reset denied: confirm_clear must be strictly boolean true (ISO 13850).",
                    )
                reason = raw_reason if isinstance(raw_reason, str) else ""
                res = self.safety.reset_estop(ResetEStopRequest(raw_op.strip(), True, reason), now_sec=self.sim_time)
                if res.success:
                    for r in self.robots.values():
                        if r.sm.state == RobotState.ESTOP_LATCHED:
                            self._safe_transition_robot(r, RobotState.RECOVERING, estop_reset_authorized=True)
                return self._ack(req_id, cmd, res.success, res.error_code, res.message)

            if cmd == "resume_operation":
                raw_op = msg.get("operator_id")
                if not isinstance(raw_op, str) or not raw_op.strip():
                    return self._ack(
                        req_id, cmd, False, ErrorCode.INVALID_ARGUMENT,
                        "Resume denied: non-empty string operator_id required.",
                    )
                res = self.safety.resume_operation(ResumeOperationRequest(raw_op.strip()), now_sec=self.sim_time)
                if res.success:
                    self._record_mttr("ESTOP")
                    for k in list(self._fault_injected_at.keys()):
                        if k in (FaultCode.M1_ESTOP_TRIGGER.value, FaultCode.M2_HEARTBEAT_TIMEOUT.value, FaultCode.M4_CONVEYOR_JAM.value, FaultCode.E4_FMS_RESTART_RESYNC.value):
                            self._record_mttr(k)
                return self._ack(req_id, cmd, res.success, res.error_code, res.message)

            if cmd == "create_order":
                raw_color = msg.get("item_color") if isinstance(msg.get("item_color"), str) else msg.get("sku_color")
                color = raw_color if isinstance(raw_color, str) and raw_color.strip() else "RED"
                raw_prio = msg.get("priority", 1)
                if isinstance(raw_prio, bool) or not isinstance(raw_prio, int):
                    return self._ack(req_id, cmd, False, ErrorCode.INVALID_ARGUMENT, "priority must be an integer")
                raw_mode = msg.get("pack_mode")
                pack_mode = raw_mode if isinstance(raw_mode, str) and raw_mode.strip() else "RULE"
                oid = self.create_order(sku_color=color, priority=raw_prio, pack_mode=pack_mode)
                return self._ack(req_id, cmd, True, ErrorCode.OK, f"Created order {oid} ({color})")

            if cmd == "inject_fault":
                return self._handle_inject_fault(req_id, msg)

            return self._ack(req_id, cmd, False, ErrorCode.INVALID_ARGUMENT, f"Unknown command type: {cmd!r}")
        except Exception as exc:
            return self._ack(req_id, cmd or "unknown", False, ErrorCode.INVALID_ARGUMENT, f"Invalid command payload: {exc}")

    def _handle_inject_fault(self, req_id: str, msg: dict[str, Any]) -> dict[str, Any]:
        raw_code = msg.get("fault_code")
        if not isinstance(raw_code, str) or not raw_code.strip():
            return self._ack(req_id, "inject_fault", False, ErrorCode.INVALID_ARGUMENT, "fault_code must be a non-empty string")
        clear = msg.get("clear") is True
        raw_params = msg.get("params")
        params = raw_params if isinstance(raw_params, dict) else {}

        if clear and raw_code.lower() == "all":
            for src in list(self.safety.active_faults):
                self.safety.clear_fault_condition(src, clear_hardware=True)
            self._conveyor_jam_active = False
            self._conveyor_flicker_active = False
            if self.safety.conveyor_state == ConveyorBeltState.STOPPED and not self._conveyor_active_order_id:
                self.conveyor_entry_detected = False
            self._hb_suppress_until.clear()
            self.camera_drift_m = 0.003
            self.camera_drift_deg = 0.35
            self.telemetry_jitter_ms = 0.0
            self._delayed_telemetry_snapshot = None
            self._fault_flags["aruco_occlude"] = False
            self._fault_flags["pack_double_fail"] = False
            self._fault_flags["pick_empty_tray"] = False
            self._fault_flags["transit_drop"] = False
            self._fault_flags["block_staging_sec"] = 0.0
            self._fault_flags["hil_frames_left"] = 0
            self._fault_flags["low_light"] = False
            self._fault_flags["wifi_jitter_until"] = 0.0
            self._fault_flags["hold_pick_arm_remaining"] = 0.0
            for cid in list(self.grid_locks._obstacles.keys()):
                self.grid_locks.unblock_cell(cid)
            for rb in self.robots.values():
                rb.occluded = False
                rb.low_light_timer = 0.0
            self._persistent_injected_faults.clear()
            self._active_fault_tags.clear()
            return self._ack(req_id, "inject_fault", True, ErrorCode.OK, "Cleared all injected faults")

        try:
            fc = FaultCode(raw_code)
        except ValueError:
            return self._ack(req_id, "inject_fault", False, ErrorCode.INVALID_ARGUMENT, f"Unknown fault_code: {raw_code!r}")
        assert fc in ALL_18_FAULTS

        if clear:
            self._active_fault_tags.pop(fc.value, None)
            self._persistent_injected_faults.discard(fc.value)
            if fc == FaultCode.M1_ESTOP_TRIGGER:
                self.safety.clear_fault_condition(fc.value, clear_hardware=True)
            elif fc in (FaultCode.M2_HEARTBEAT_TIMEOUT, FaultCode.E4_FMS_RESTART_RESYNC):
                self._hb_suppress_until.pop("fms", None)
                self.safety.clear_fault_condition("watchdog:fms")
            elif fc == FaultCode.M3_ARUCO_OCCLUSION:
                self._fault_flags["aruco_occlude"] = False
                for rb in self.robots.values():
                    rb.occluded = False
            elif fc == FaultCode.M4_CONVEYOR_JAM:
                self._conveyor_jam_active = False
                if self.safety.conveyor_state == ConveyorBeltState.STOPPED and not self._conveyor_active_order_id:
                    self.conveyor_entry_detected = False
                self.safety.clear_fault_condition("conveyor:timeout")
                self.safety.clear_fault_condition(fc.value)
            elif fc == FaultCode.M5_PACK_CONSECUTIVE_FAIL:
                self._fault_flags["pack_double_fail"] = False
            elif fc in (FaultCode.M6_WAIT_CLEAR_OCCUPIED, FaultCode.E7_WAIT_CLEAR_AGING_DEADLOCK):
                self._fault_flags["block_staging_sec"] = 0.0
                for cid in list(self.grid_locks._obstacles.keys()):
                    self.grid_locks.unblock_cell(cid)
            elif fc == FaultCode.E2_TRANSIT_CARGO_DROP:
                self._fault_flags["transit_drop"] = False
            elif fc == FaultCode.E3_PICK_EMPTY_TRAY:
                self._fault_flags["pick_empty_tray"] = False
            elif fc == FaultCode.E6_CONVEYOR_ENTRY_FLICKER:
                self._conveyor_flicker_active = False
                if self.safety.conveyor_state == ConveyorBeltState.STOPPED and not self._conveyor_active_order_id:
                    self.conveyor_entry_detected = False
            elif fc == FaultCode.E8_CAMERA_POSE_DRIFT:
                self.camera_drift_m = 0.003
                self.camera_drift_deg = 0.35
                self._record_mttr(fc.value)
            elif fc == FaultCode.E9_HIL_INTERVENTION_MASK:
                self._fault_flags["hil_frames_left"] = 0
            elif fc == FaultCode.E10_ARUCO_BLIND_LOW_LIGHT:
                self._fault_flags["low_light"] = False
                for rb in self.robots.values():
                    rb.low_light_timer = 0.0
            elif fc == FaultCode.E11_WIFI_JITTER_DELAY:
                self._fault_flags["wifi_jitter_until"] = 0.0
                self.telemetry_jitter_ms = 0.0
                self._delayed_telemetry_snapshot = None
                self._hb_suppress_until.pop("fms", None)
                self._record_mttr(fc.value)
            elif fc == FaultCode.E12_ADJACENT_BAY_ARM_MOTION:
                self._fault_flags["hold_pick_arm_remaining"] = 0.0
            return self._ack(req_id, "inject_fault", True, ErrorCode.OK, f"Cleared fault {fc.value}")

        self._fault_injected_at[fc.value] = self.sim_time
        self._active_fault_tags[fc.value] = self.sim_time + float(params.get("duration_sec", 12.0))

        if fc == FaultCode.M1_ESTOP_TRIGGER:
            self._persistent_injected_faults.add(fc.value)
            self.safety.trigger_estop(fc.value, "Injected M1 E-Stop", persistent_fault=True, hardware=True)
            self._halt_all_actuators_on_safety()
        elif fc == FaultCode.M2_HEARTBEAT_TIMEOUT:
            self._hb_suppress_until["fms"] = self.sim_time + float(params.get("duration_sec", 1.2))
        elif fc == FaultCode.M3_ARUCO_OCCLUSION:
            self._fault_flags["aruco_occlude"] = True
        elif fc == FaultCode.M4_CONVEYOR_JAM:
            self._persistent_injected_faults.add(fc.value)
            self._conveyor_jam_active = True
            if self.safety.conveyor_state == ConveyorBeltState.STOPPED and not self.arms["omx_pack"].busy:
                self.conveyor_entry_detected = True
        elif fc == FaultCode.M5_PACK_CONSECUTIVE_FAIL:
            self._fault_flags["pack_double_fail"] = True
        elif fc == FaultCode.M6_WAIT_CLEAR_OCCUPIED:
            self._fault_flags["block_staging_sec"] = float(params.get("duration_sec", 6.0))
        elif fc == FaultCode.E1_BAY_CONTENTION:
            count = int(params.get("burst_count", 6))
            for i in range(max(3, min(12, count))):
                self.create_order(COLORS[i % 3])
        elif fc == FaultCode.E2_TRANSIT_CARGO_DROP:
            self._fault_flags["transit_drop"] = True
        elif fc == FaultCode.E3_PICK_EMPTY_TRAY:
            self._fault_flags["pick_empty_tray"] = True
        elif fc == FaultCode.E4_FMS_RESTART_RESYNC:
            self._hb_suppress_until["fms"] = self.sim_time + float(params.get("duration_sec", 1.0))
        elif fc == FaultCode.E5_LOW_SOC_CHAIN_BLOCK:
            target_id = str(params.get("robot_id") or self.active_robot_ids[0])
            if target_id in self.robots:
                self.robots[target_id].sm.battery_soc = 0.20
        elif fc == FaultCode.E6_CONVEYOR_ENTRY_FLICKER:
            self._conveyor_flicker_active = True
            if self.safety.conveyor_state == ConveyorBeltState.STOPPED and not self.arms["omx_pack"].busy:
                self.conveyor_entry_detected = True
        elif fc == FaultCode.E7_WAIT_CLEAR_AGING_DEADLOCK:
            self._fault_flags["block_staging_sec"] = float(params.get("duration_sec", 35.0))
        elif fc == FaultCode.E8_CAMERA_POSE_DRIFT:
            self._persistent_injected_faults.add(fc.value)
            self.camera_drift_m = float(params.get("drift_m", 0.018))
            self.camera_drift_deg = float(params.get("drift_deg", 2.5))
        elif fc == FaultCode.E9_HIL_INTERVENTION_MASK:
            self._fault_flags["hil_frames_left"] = int(params.get("frames", 10))
        elif fc == FaultCode.E10_ARUCO_BLIND_LOW_LIGHT:
            self._fault_flags["low_light"] = True
        elif fc == FaultCode.E11_WIFI_JITTER_DELAY:
            dur = float(params.get("duration_sec", 4.0))
            self._fault_flags["wifi_jitter_until"] = self.sim_time + dur
            if params.get("affect_safety_hb") is True:
                self._hb_suppress_until["fms"] = self.sim_time + max(0.8, min(dur, 1.2))
        elif fc == FaultCode.E12_ADJACENT_BAY_ARM_MOTION:
            self._fault_flags["hold_pick_arm_remaining"] = float(params.get("duration_sec", 4.0))

        return self._ack(req_id, "inject_fault", True, ErrorCode.OK, f"Injected fault {fc.value}")

    def build_safety_state(self) -> dict[str, Any]:
        now = self.sim_time
        est = self.safety.get_estop_state(now)
        heartbeats: dict[str, Any] = {}
        for node in self.safety.REQUIRED_HEARTBEAT_NODES:
            rx = self.safety._heartbeat_rx_time[node]
            hb = self.safety._heartbeats[node]
            received = rx is not None and hb is not None
            age_ms = round((now - rx) * 1000.0, 2) if rx is not None else -1.0
            ok = self.safety.is_heartbeat_fresh(node, now)
            entry: dict[str, Any] = {
                "received": received,
                "age_ms": age_ms,
                "healthy": bool(hb.healthy) if hb is not None else False,
                "ok": ok,
            }
            if node in self.arms:
                entry["safe_pose_verified"] = self.safety.is_arm_safe_pose(node, now)
            heartbeats[node] = entry

        return {
            "schema_version": SCHEMA_VERSION,
            "type": "safety_state",
            "timestamp_ms": int(time.time() * 1000),
            "estop_latched": est.estop_latched,
            "resume_required": est.resume_required,
            "hardware_estop_active": est.hardware_estop_active,
            "active_faults": sorted(set(self.safety.active_faults) | set(self._persistent_injected_faults)),
            "latched_by": est.latched_by,
            "reason": est.reason,
            "heartbeats": heartbeats,
            "conveyor_interlock_ready": (
                (not est.estop_latched)
                and (not est.resume_required)
                and self.safety.is_arm_safe_pose("omx_pack", now)
            ),
            "wait_clear_blocks": list(self.wait_clear_blocks),
        }

    def build_telemetry_tick(self) -> dict[str, Any]:
        now = self.sim_time
        occupied_by = {r.current_cell: r.robot_id for r in self.robots.values()}
        ws_cells = {r.current_cell for r in self.robots.values() if r.workspace_waiting}
        finished = self.orders_completed + self.orders_failed
        total_eps = self.promoted_episodes + self.rejected_episodes

        arms_payload: dict[str, Any] = {}
        for name, arm in self.arms.items():
            q_round = [round(v, 4) for v in arm.q]
            g_round = round(arm.gripper_m, 4)
            safe_ok = arm.is_at_safe_pose()
            mode_eff = "TELEOP" if (name == "omx_pack" and self._fault_flags["hil_frames_left"] > 0) else "RULE"
            arms_payload[name] = {
                "joint_positions": q_round,
                "gripper_width_m": g_round,
                "safe_pose_verified": safe_ok,
                "skill_idle": (not arm.busy) and (not arm.needs_homing),
                "active_mode": mode_eff,
                "workspace_locked": self.safety.is_workspace_locked(name),
                "q": q_round,
                "gripper_m": g_round,
                "safe_pose": safe_ok,
                "mode": mode_eff,
                "busy": arm.busy or arm.needs_homing,
            }

        pack_arm = self.arms["omx_pack"]
        drift_ok = is_camera_drift_ok(self.camera_drift_m, self.camera_drift_deg)

        planned_paths: dict[str, list[str]] = {}
        for rid, r in self.robots.items():
            seq: list[str] = []
            if r.target_cell:
                seq.append(r.target_cell)
            seq.extend(r.path)
            if r.goal_bay and (not seq or seq[-1] != r.goal_bay) and r.current_cell != r.goal_bay:
                seq.append(r.goal_bay)
            planned_paths[rid] = seq

        bay_reservations: dict[str, Optional[str]] = {
            bay: self._bay_reservations.get(bay)
            for bay in ("PICK_A", "PICK_B", "PACK_A", "WAIT_PACK", "CHG_1", "CHG_2", "CHG_3")
        }

        avg_mttr = round(sum(self._mttr_samples) / len(self._mttr_samples), 3) if self._mttr_samples else 0.0
        orders_per_min = round(self.orders_completed / (now / 60.0), 3) if now > 0.0 else 0.0
        min_clr = round(self.min_inter_robot_clearance_m, 4) if math.isfinite(self.min_inter_robot_clearance_m) else 0.8

        tick = {
            "schema_version": SCHEMA_VERSION,
            "type": "telemetry_tick",
            "timestamp_ms": int(time.time() * 1000),
            "sim_time_sec": round(now, 3),
            "robots": [
                {
                    "robot_id": r.robot_id,
                    "state": r.sm.state.name,
                    "order_id": r.sm.carrying_order_id,
                    "pose": {"x": round(r.x, 4), "y": round(r.y, 4), "yaw": round(r.yaw, 4)},
                    "battery_soc": round(r.sm.battery_soc, 4),
                    "current_bay_id": r.current_cell if CANONICAL_CELLS[r.current_cell].kind in ("bay", "charge") else "",
                    "dock_lateral_err_m": r.dock_lateral_err_m,
                    "dock_yaw_err_rad": r.dock_yaw_err_rad,
                    "rear_lidar_clear": r.rear_lidar_clear,
                    "error_code": int(r.sm.error_code),
                }
                for r in self.robots.values()
            ],
            "arms": arms_payload,
            "conveyor": {
                "state": self.safety.conveyor_state.name,
                "entry_detected": self.conveyor_entry_detected,
                "exit_detected": self.conveyor_exit_detected,
                "running_elapsed_sec": round(self.safety._conveyor_running_elapsed, 3),
                "active_order_id": self._conveyor_active_order_id,
            },
            "orders": [
                {
                    "order_id": o.order_id,
                    "episode_id": o.episode_id,
                    "robot_id": o.robot_id,
                    "item_color": o.item_color,
                    "state": o.state.name,
                    "pick_attempt": o.pick_attempt,
                    "pack_attempt": o.pack_attempt,
                    "error_code": int(o.error_code),
                }
                for o in self.order_list[-25:]
            ],
            "cell_locks": self.grid_locks.snapshot(occupied_by, ws_cells),
            "wait_clear_blocks": list(self.wait_clear_blocks),
            "planned_paths": planned_paths,
            "bay_reservations": bay_reservations,
            "learning_state": {
                "episode_id": pack_arm.episode_id if pack_arm.busy else "",
                "skill_mode": arms_payload["omx_pack"]["active_mode"],
                "is_human_intervention": bool(self._fault_flags["hil_frames_left"] > 0),
                "sanity_pass_rate": round(self.promoted_episodes / total_eps, 4) if total_eps else 1.0,
                "promoted_episodes": self.promoted_episodes,
                "rejected_episodes": self.rejected_episodes,
                "camera_drift_m": round(self.camera_drift_m, 4),
                "camera_drift_deg": round(self.camera_drift_deg, 3),
                "camera_drift_ok": drift_ok,
            },
            "active_faults": sorted(
                set(self.safety.active_faults)
                | set(self._persistent_injected_faults)
                | set(self._active_fault_tags.keys())
            ),
            "kpi": {
                "orders_completed": self.orders_completed,
                "orders_failed": self.orders_failed,
                "e2e_success_rate": round(self.orders_completed / finished, 4) if finished else 1.0,
                "collisions": self.obb_collisions,
                "deadlocks": self.deadlocks_30s,
                "avg_mttr_sec": avg_mttr,
            },
            "fleet_kpis": {
                "completed_orders": self.orders_completed,
                "failed_orders": self.orders_failed,
                "orders_per_min": orders_per_min,
                "obb_collisions": self.obb_collisions,
                "min_inter_robot_clearance_m": min_clr,
                "deadlocks_30s": self.deadlocks_30s,
                "max_dock_euclidean_m": round(self.max_dock_euclidean_m, 5),
                "max_dock_yaw_deg": round(math.degrees(self.max_dock_yaw_err_rad), 3),
                "last_mttr_sec": self.last_mttr_sec,
                "chain_dispatches": self.chain_dispatches,
                "active_robots": len(self.active_robot_ids),
            },
        }
        if self.telemetry_jitter_ms > 0.0:
            prev = self._delayed_telemetry_snapshot
            self._delayed_telemetry_snapshot = tick
            if prev is not None and (int(now * 20) % 2 == 1):
                return prev
        return tick
