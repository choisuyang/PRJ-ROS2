"""Self-verification runner for Stage 0 Gate 2 `prj_ros2_interfaces` (IDL + ISO 13850 Fail-Closed)."""

from __future__ import annotations

from dataclasses import fields
from pathlib import Path
import re
import sys

PKG_ROOT = Path(__file__).resolve().parent.parent
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from prj_ros2_interfaces_py import (  # noqa: E402
    ALL_15_FAULTS,
    ALL_18_FAULTS,
    ALL_FAULT_CODES,
    ArmActionTarget,
    CellLockState,
    ConveyorBeltState,
    ConveyorSensorState,
    DockArucoFeedback,
    DockArucoGoal,
    DockArucoResult,
    DockMode,
    EDGE_12_FAULTS,
    EDGE_9_FAULTS,
    EStopState,
    EpisodeEvent,
    EpisodeEventType,
    ErrorCode,
    ExecuteSkillFeedback,
    ExecuteSkillGoal,
    ExecuteSkillResult,
    FaultCode,
    MANDATORY_6_FAULTS,
    OrderState,
    OrderStateMachine,
    OrderStatus,
    Pose2D,
    ResetEStopRequest,
    ResetEStopResponse,
    ResumeOperationRequest,
    ResumeOperationResponse,
    RobotState,
    RobotStateMachine,
    RobotStatus,
    RosTime,
    SAFE_POSE_Q_RAD,
    SafetyHeartbeat,
    SafetyLatchController,
    SetConveyorStateRequest,
    SetConveyorStateResponse,
    SkillMode,
    TOPIC_SPECS,
    TransitionError,
    TriggerEStopRequest,
    TriggerEStopResponse,
    ValidationError,
    is_camera_drift_ok,
)


def _seed_all_heartbeats(ctrl: SafetyLatchController, now_sec: float, seq: int = 1, omx_pack_safe: bool = True) -> None:
    for node in ctrl.REQUIRED_HEARTBEAT_NODES:
        safe = omx_pack_safe if node == "omx_pack" else True
        err = 0.005 if safe else 0.15
        ctrl.ingest_heartbeat(
            SafetyHeartbeat(RosTime.from_sec(now_sec), node, seq, True, safe, err, safe),
            now_sec=now_sec,
        )


def _parse_idl_sections(path: Path) -> list[list[str]]:
    sections: list[list[str]] = [[]]
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        if line == "---":
            sections.append([])
            continue
        if "=" in line:
            continue
        parts = line.split()
        if len(parts) < 2:
            raise AssertionError(f"Malformed IDL line in {path}: {raw_line!r}")
        sections[-1].append(parts[1])
    return sections


def verify_idl_parity() -> int:
    cmake_text = (PKG_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    checked = 0

    msg_map = {
        "msg/RobotStatus.msg": [RobotStatus],
        "msg/OrderStatus.msg": [OrderStatus],
        "msg/SafetyHeartbeat.msg": [SafetyHeartbeat],
        "msg/EStopState.msg": [EStopState],
        "msg/ConveyorSensorState.msg": [ConveyorSensorState],
        "msg/EpisodeEvent.msg": [EpisodeEvent],
        "msg/CellLockState.msg": [CellLockState],
        "msg/ArmActionTarget.msg": [ArmActionTarget],
        "srv/SetConveyorState.srv": [SetConveyorStateRequest, SetConveyorStateResponse],
        "srv/TriggerEStop.srv": [TriggerEStopRequest, TriggerEStopResponse],
        "srv/ResetEStop.srv": [ResetEStopRequest, ResetEStopResponse],
        "srv/ResumeOperation.srv": [ResumeOperationRequest, ResumeOperationResponse],
        "action/DockAruco.action": [DockArucoGoal, DockArucoResult, DockArucoFeedback],
        "action/ExecuteSkill.action": [ExecuteSkillGoal, ExecuteSkillResult, ExecuteSkillFeedback],
    }

    for rel_path, dc_list in msg_map.items():
        idl_path = PKG_ROOT / rel_path
        assert idl_path.exists(), f"Missing IDL file: {idl_path}"
        assert f'"{rel_path}"' in cmake_text, f"{rel_path} not registered in CMakeLists.txt"
        sections = _parse_idl_sections(idl_path)
        assert len(sections) == len(dc_list), f"{rel_path}: expected {len(dc_list)} sections, got {len(sections)}"
        for sec_idx, (idl_fields, dc_cls) in enumerate(zip(sections, dc_list)):
            py_fields = [f.name for f in fields(dc_cls)]
            assert idl_fields == py_fields, f"{rel_path} sec {sec_idx}: IDL={idl_fields} vs Py={py_fields}"
            checked += 1

    pkg_xml = (PKG_ROOT / "package.xml").read_text(encoding="utf-8")
    assert "rosidl_default_generators" in pkg_xml
    assert "rosidl_interface_packages" in pkg_xml
    assert re.search(r"rosidl_generate_interfaces\s*\(", cmake_text)
    return checked


def verify_message_validators() -> int:
    t = RosTime.from_sec(12.345)
    valid_msgs = [
        RobotStatus(t, "tb3_1", "ORD-001", RobotState.DOCKED_PACK, Pose2D(3.67, 0.80, 0.0), 0.82, 0.005, 0.01, "PACK_A", True),
        OrderStatus(t, "ORD-001", "EP-001", "tb3_1", "RED", OrderState.PACKING, 1, 1),
        SafetyHeartbeat(t, "omx_pack", 42, True, True, 0.008, True),
        EStopState(t, True, True, False, True, "watchdog:fms", "Watchdog timeout", ErrorCode.WATCHDOG_TIMEOUT),
        EpisodeEvent(t, "ORD-001", "EP-001", "tb3_1", "PACK_A", 1, EpisodeEventType.START, False, "pending", "act_v0.1", "abc1234", "mujoco"),
        CellLockState(t, ["STAGE_PACK", "WAIT_PACK"], ["tb3_1", ""], [True, False], [False, False]),
        ArmActionTarget(t, "EP-001", (0.0, -1.05, 0.35, 0.70, 0.056), "ACT", False),
        TriggerEStopRequest("operator_1", "Manual stop"),
        ResumeOperationRequest("operator_1"),
        DockArucoGoal(11, DockMode.DOCK, 0.22, 15.0),
        ExecuteSkillGoal("ORD-001", "EP-001", "tb3_1", "PACK_A", 1, "pack_to_conveyor", SkillMode.ACT, "pack box", 25.0),
    ]
    for msg in valid_msgs:
        msg.validate()

    bad_cases = [
        lambda: RobotStatus(t, "tb3_1", "", RobotState.CHARGING, Pose2D(), battery_soc=1.2).validate(),
        lambda: OrderStatus(t, "ORD-001", "", "", "PURPLE", OrderState.CREATED).validate(),
        lambda: ArmActionTarget(t, "EP-001", (0.0, 0.0, 0.0, 0.0), "ACT", False).validate(),
        lambda: ArmActionTarget(t, "EP-001", (0.0, 0.0, 0.0, 0.0, 0.080), "ACT", False).validate(),
        lambda: ArmActionTarget(t, "EP-001", (0.0, 0.0, 0.0, 0.0, 0.0), "UNKNOWN", False).validate(),
        lambda: TriggerEStopRequest("", "reason").validate(),
        lambda: DockArucoGoal(99, DockMode.DOCK, 0.22).validate(),
        lambda: ExecuteSkillGoal("ORD-1", "EP-1", "tb3_1", "PACK_A", 0, "pack", SkillMode.ACT, "").validate(),
        lambda: EStopState(t, True, True, False, True, "op", "").validate(),
    ]
    for case in bad_cases:
        try:
            case()
        except ValidationError:
            pass
        else:
            raise AssertionError("Expected ValidationError was not raised")

    # Verify canonical 18 fault codes (6 + 12, backward-compat 9/15 sets preserved) & camera drift boundary
    assert len(MANDATORY_6_FAULTS) == 6
    assert len(EDGE_9_FAULTS) == 9
    assert len(EDGE_12_FAULTS) == 12
    assert len(ALL_15_FAULTS) == 15
    assert len(ALL_18_FAULTS) == 18
    assert ALL_FAULT_CODES == ALL_18_FAULTS
    assert FaultCode.M2_HEARTBEAT_TIMEOUT in MANDATORY_6_FAULTS
    assert FaultCode.E10_ARUCO_BLIND_LOW_LIGHT in EDGE_12_FAULTS
    assert FaultCode.E11_WIFI_JITTER_DELAY in EDGE_12_FAULTS
    assert FaultCode.E12_ADJACENT_BAY_ARM_MOTION in EDGE_12_FAULTS
    assert "/omx_pack/action" in TOPIC_SPECS
    assert is_camera_drift_ok(0.0149, 1.99) is True
    assert is_camera_drift_ok(0.015, 0.0) is False
    assert is_camera_drift_ok(0.0, 2.0) is False
    return len(valid_msgs) + len(bad_cases) + 4


def verify_fail_closed_and_iso13850() -> int:
    """Verifies Fail-Closed boot, 1st-class trigger_estop, Reset != Restart, and arm/conveyor interlocks."""
    checks = 0

    # 1. Fail-Closed boot: before 4 heartbeats arrive, EVERYTHING must be denied
    ctrl = SafetyLatchController(initial_time_sec=0.0)
    assert not ctrl.all_heartbeats_fresh(0.0)
    assert not ctrl.is_arm_safe_pose("omx_pack", 0.0)
    assert not ctrl.is_arm_safe_pose("omx_pick", 0.0)
    assert not ctrl.can_omx_pack_place_on_conveyor(0.0)
    enter_boot_ok, _ = ctrl.can_enter_bay("PICK_B", 0.0)
    assert not enter_boot_ok
    assert not ctrl.can_undock_wait_clear(
        robot_id="tb3_1",
        arm_node="omx_pack",
        staging_cell_id="STAGE_PACK",
        staging_cell_physically_empty=True,
        rear_lidar_clear=True,
        wait_elapsed_sec=0.0,
        now_sec=0.0,
    )
    assert not ctrl.can_execute_arm_skill(
        bay_id="PACK_A",
        amr_docked=True,
        amr_cmd_vel_zero=True,
        conveyor_stopped=True,
        now_sec=0.0,
    )
    st_boot = ctrl.update_conveyor(entry_detected=True, exit_detected=False, now_sec=0.0, order_id="ORD-0")
    assert st_boot.state == ConveyorBeltState.STOPPED and st_boot.error_code == ErrorCode.HEARTBEAT_NOT_RECEIVED
    srv_boot = ctrl.set_conveyor_state(SetConveyorStateRequest(ConveyorBeltState.RUNNING, "ORD-0", "fms"), now_sec=0.0)
    assert not srv_boot.accepted and srv_boot.error_code == ErrorCode.HEARTBEAT_NOT_RECEIVED
    checks += 6

    # Verify SAFE_POSE vector constant (0.0, -1.05, 0.35, 0.70) +/- 0.03 rad
    ok_home, err_home = ctrl.check_safe_pose_vector(SAFE_POSE_Q_RAD)
    assert ok_home and err_home == 0.0
    ok_bad, _ = ctrl.check_safe_pose_vector((0.0, -1.05, 0.35, 0.74))
    assert not ok_bad
    checks += 1

    # Seed all 4 heartbeats at t=0.1 -> now Fail-Closed lifts
    _seed_all_heartbeats(ctrl, now_sec=0.1, seq=1)
    assert ctrl.all_heartbeats_fresh(0.1)
    assert ctrl.is_arm_safe_pose("omx_pack", 0.1)
    assert ctrl.can_execute_arm_skill(
        bay_id="PACK_A", amr_docked=True, amr_cmd_vel_zero=True, conveyor_stopped=True, now_sec=0.1
    )
    assert not ctrl.can_execute_arm_skill(
        bay_id="PACK_A", amr_docked=True, amr_cmd_vel_zero=False, conveyor_stopped=True, now_sec=0.1
    )
    checks += 3

    # 2. 1st-class SW trigger_estop -> Reset (leaves resume_required=True Hold!) -> Resume
    trig_res = ctrl.trigger_estop_service(TriggerEStopRequest(operator_id="op_console", reason="Operator E-Stop"))
    assert trig_res.accepted and ctrl.estop_latched and ctrl.resume_required
    assert ctrl.active_faults == []  # Momentary SW trigger must NOT stick in persistent active_faults
    assert ctrl.get_estop_state(0.15).resume_required is True

    # Resume before Reset must fail
    premature_resume = ctrl.resume_operation(ResumeOperationRequest("op_console"), now_sec=0.15)
    assert not premature_resume.success and premature_resume.error_code == ErrorCode.ESTOP_LATCHED

    # Reset succeeds directly (no stuck fault) -> estop_latched=False, BUT resume_required=True (Hold!)
    reset_res = ctrl.reset_estop(ResetEStopRequest("op_console", True, "Verified safe"), now_sec=0.2)
    assert reset_res.success and not ctrl.estop_latched and ctrl.resume_required

    # While resume_required==True, conveyor MUST NOT auto-start even with entry_detected=True,
    # and arm skill + WAIT_CLEAR undock MUST remain blocked!
    st_hold = ctrl.update_conveyor(entry_detected=True, exit_detected=False, now_sec=0.22, order_id="ORD-HOLD")
    assert st_hold.state == ConveyorBeltState.STOPPED and st_hold.error_code == ErrorCode.RESUME_REQUIRED
    assert not ctrl.can_execute_arm_skill(
        bay_id="PACK_A", amr_docked=True, amr_cmd_vel_zero=True, conveyor_stopped=True, now_sec=0.22
    )
    assert not ctrl.can_undock_wait_clear(
        robot_id="tb3_1",
        arm_node="omx_pack",
        staging_cell_id="STAGE_PACK",
        staging_cell_physically_empty=True,
        rear_lidar_clear=True,
        wait_elapsed_sec=0.5,
        now_sec=0.22,
    )
    srv_hold = ctrl.set_conveyor_state(SetConveyorStateRequest(ConveyorBeltState.RUNNING, "ORD-HOLD", "fms"), now_sec=0.22)
    assert not srv_hold.accepted and srv_hold.error_code == ErrorCode.RESUME_REQUIRED

    # Explicit resume_operation unlocks Hold
    res_resume = ctrl.resume_operation(ResumeOperationRequest("op_console"), now_sec=0.25)
    assert res_resume.success and not ctrl.resume_required
    assert ctrl.can_execute_arm_skill(
        bay_id="PACK_A", amr_docked=True, amr_cmd_vel_zero=True, conveyor_stopped=True, now_sec=0.25
    )
    checks += 7

    # 3. Persistent injected fault (M1 / HW E-Stop) blocks reset until cleared
    ctrl.trigger_estop("M1_ESTOP_TRIGGER", "Hardware E-Stop active", persistent_fault=True, hardware=True)
    assert "M1_ESTOP_TRIGGER" in ctrl.active_faults
    denied_reset = ctrl.reset_estop(ResetEStopRequest("op_console", True, "try"), now_sec=0.3)
    assert not denied_reset.success and denied_reset.error_code == ErrorCode.ESTOP_RESET_DENIED_FAULT_ACTIVE
    ctrl.clear_fault_condition("M1_ESTOP_TRIGGER", clear_hardware=True)
    assert ctrl.estop_latched  # Clearing fault NEVER auto-resumes
    ok_reset = ctrl.reset_estop(ResetEStopRequest("op_console", True, "cleared"), now_sec=0.32)
    assert ok_reset.success and not ctrl.estop_latched and ctrl.resume_required
    ok_resume = ctrl.resume_operation(ResumeOperationRequest("op_console"), now_sec=0.35)
    assert ok_resume.success and not ctrl.resume_required
    checks += 4

    # 4. RobotStateMachine ISO 13850: ESTOP_LATCHED -> RECOVERING ONLY, then RECOVERING -> normal requires resume
    rb = RobotStateMachine("tb3_1", state=RobotState.DOCKED_PACK)
    rb.transition(RobotState.ESTOP_LATCHED)
    # Direct jump ESTOP_LATCHED -> CHARGING or WAIT_CLEAR must fail
    for illegal_target in (RobotState.CHARGING, RobotState.WAIT_CLEAR, RobotState.UNDOCKING):
        try:
            rb.transition(illegal_target, estop_reset_authorized=True, operation_resumed=True)
            raise AssertionError(f"ESTOP_LATCHED -> {illegal_target.name} must be forbidden")
        except TransitionError:
            pass
    # Must enter RECOVERING on reset
    rb.transition(RobotState.RECOVERING, estop_reset_authorized=True)
    # Cannot exit RECOVERING while resume_required=True (operation_resumed=False)
    try:
        rb.transition(RobotState.WAIT_CLEAR, operation_resumed=False)
        raise AssertionError("Leaving RECOVERING without resume_operation must fail")
    except TransitionError:
        pass
    rb.transition(RobotState.WAIT_CLEAR, operation_resumed=True)
    assert rb.state == RobotState.WAIT_CLEAR
    checks += 3

    # 5. Workspace Lock adjacent-bay entry blocking (E12: PICK_A active blocks PICK_B entry)
    ws = SafetyLatchController(initial_time_sec=50.0)
    _seed_all_heartbeats(ws, now_sec=50.1, seq=1)
    ok_pick_b, _ = ws.can_enter_bay("PICK_B", 50.1)
    assert ok_pick_b
    # Case A: omx_pick leaves SAFE_POSE while working on PICK_A -> PICK_B entry MUST be blocked
    ws.ingest_heartbeat(SafetyHeartbeat(RosTime.from_sec(50.2), "omx_pick", 2, True, False, 0.25, False), now_sec=50.2)
    blocked_motion, _ = ws.can_enter_bay("PICK_B", 50.2)
    assert not blocked_motion
    # Case B: omx_pick back in SAFE_POSE, but PICK_A workspace lock still held -> PICK_B entry MUST be blocked
    ws.ingest_heartbeat(SafetyHeartbeat(RosTime.from_sec(50.3), "omx_pick", 3, True, True, 0.005, True), now_sec=50.3)
    ws.set_workspace_lock("PICK_A", True)
    blocked_lock, _ = ws.can_enter_bay("PICK_B", 50.3)
    assert not blocked_lock
    # Release PICK_A workspace lock -> PICK_B entry permitted again
    ws.set_workspace_lock("PICK_A", False)
    ok_after_unlock, _ = ws.can_enter_bay("PICK_B", 50.35)
    assert ok_after_unlock
    checks += 4

    # 6. ingest_heartbeat >500ms gap latches E-Stop immediately even before check_watchdogs() is called
    gap_ctrl = SafetyLatchController(initial_time_sec=60.0)
    _seed_all_heartbeats(gap_ctrl, now_sec=60.0, seq=1)
    assert not gap_ctrl.estop_latched
    gap_ctrl.ingest_heartbeat(
        SafetyHeartbeat(RosTime.from_sec(60.55), "fms", 2, True, True, 0.0, True),
        now_sec=60.55,
    )
    assert gap_ctrl.estop_latched and gap_ctrl.resume_required
    checks += 1

    # 7. Stage 0 P2 safety backlog: unregistered bay_id, bidirectional AMR transit -> arm block,
    #    EVICTING -> UNDOCKING wait_clear gate, evaluate_wait_clear watchdog latch, seq regression block,
    #    reset_estop clearing _conveyor_order_id.
    p2 = SafetyLatchController(initial_time_sec=70.0)
    _seed_all_heartbeats(p2, now_sec=70.1, seq=5)
    for bad_bay in ("", "PICK_C", "STAGE_PICK_A", "UNKNOWN"):
        ok_bad, _ = p2.can_enter_bay(bad_bay, 70.1)
        assert not ok_bad
    # Bidirectional Workspace Lock: AMR DOCKING into PICK_B blocks omx_pick skill on PICK_A!
    assert p2.can_execute_arm_skill(bay_id="PICK_A", amr_docked=True, amr_cmd_vel_zero=True, conveyor_stopped=True, now_sec=70.1)
    p2.set_bay_amr_transit("PICK_B", True)
    assert not p2.can_execute_arm_skill(bay_id="PICK_A", amr_docked=True, amr_cmd_vel_zero=True, conveyor_stopped=True, now_sec=70.1)
    p2.set_bay_amr_transit("PICK_B", False)
    assert p2.can_execute_arm_skill(bay_id="PICK_A", amr_docked=True, amr_cmd_vel_zero=True, conveyor_stopped=True, now_sec=70.1)
    # Sequence regression rejected (seq=4 < prev seq=5); equal or greater allowed unless strict_monotonic=True
    assert p2.ingest_heartbeat(SafetyHeartbeat(RosTime.from_sec(70.15), "fms", 4, True, True, 0.0, True), now_sec=70.15) is False
    assert p2.ingest_heartbeat(SafetyHeartbeat(RosTime.from_sec(70.15), "fms", 5, True, True, 0.0, True), now_sec=70.15, strict_monotonic=True) is False
    assert p2.ingest_heartbeat(SafetyHeartbeat(RosTime.from_sec(70.15), "fms", 6, True, True, 0.0, True), now_sec=70.15, strict_monotonic=True) is True
    # EVICTING -> UNDOCKING must also require wait_clear_authorized=True
    rb_ev = RobotStateMachine("tb3_1", state=RobotState.EVICTING)
    try:
        rb_ev.transition(RobotState.UNDOCKING, wait_clear_authorized=False)
        raise AssertionError("EVICTING -> UNDOCKING without wait_clear_authorized must fail")
    except TransitionError:
        pass
    rb_ev.transition(RobotState.UNDOCKING, wait_clear_authorized=True)
    # evaluate_wait_clear latches expired watchdog immediately
    wc_exp = p2.evaluate_wait_clear(
        robot_id="tb3_1", arm_node="omx_pack", staging_cell_id="STAGE_PACK",
        staging_cell_physically_empty=True, rear_lidar_clear=True, wait_elapsed_sec=0.1, now_sec=70.8,
    )
    assert not wc_exp.permitted and p2.estop_latched
    # reset_estop clears _conveyor_order_id
    p2._conveyor_order_id = "ORD-STALE"
    _seed_all_heartbeats(p2, now_sec=70.85, seq=10)
    r_clr = p2.reset_estop(ResetEStopRequest("op_1", True, "clear"), now_sec=70.86)
    assert r_clr.success and p2._conveyor_order_id == ""
    checks += 6

    return checks


def verify_decoupled_sm_conveyor_and_watchdog() -> int:
    """Verifies decoupled Order/Robot SM, double-fail eviction, conveyor latch/timeout, and 500ms Watchdog."""
    checks = 0
    ctrl = SafetyLatchController(initial_time_sec=10.0)
    _seed_all_heartbeats(ctrl, now_sec=10.1, seq=1)

    # 1. Decoupled OrderState vs RobotState (INV-1)
    order = OrderStateMachine("ORD-100", "BLUE")
    robot = RobotStateMachine("tb3_1", battery_soc=0.80)
    order.transition(OrderState.ASSIGNED)
    order.transition(OrderState.PICKING)
    order.transition(OrderState.IN_TRANSIT)
    order.transition(OrderState.PACKING)

    robot.transition(RobotState.WAIT_CLEAR)
    wc = ctrl.evaluate_wait_clear(
        robot_id="tb3_1",
        arm_node=None,
        staging_cell_id="STAGE_CHG_1",
        staging_cell_physically_empty=True,
        rear_lidar_clear=True,
        wait_elapsed_sec=0.5,
        now_sec=10.15,
    )
    assert wc.permitted and ctrl.get_cell_owner("STAGE_CHG_1") == "tb3_1"
    robot.transition(RobotState.UNDOCKING, wait_clear_authorized=True)
    robot.transition(RobotState.NAV_TO_BAY)
    robot.transition(RobotState.DOCKING)
    robot.transition(RobotState.DOCKED_PACK)
    robot.transition(RobotState.WAIT_CLEAR)

    ctrl.lock_cell("STAGE_PACK", "tb3_2")
    wc_blk = ctrl.evaluate_wait_clear(
        robot_id="tb3_1",
        arm_node="omx_pack",
        staging_cell_id="STAGE_PACK",
        staging_cell_physically_empty=False,
        rear_lidar_clear=True,
        wait_elapsed_sec=31.0,
        now_sec=10.2,
    )
    assert not wc_blk.permitted and wc_blk.aging_boost and wc_blk.deadlock_recovery_triggered
    order.transition(OrderState.CONVEYOR_OUT)
    order.transition(OrderState.COMPLETED)
    assert robot.state == RobotState.WAIT_CLEAR and order.state == OrderState.COMPLETED
    checks += 3

    # 2. Double packing failure -> FAILED + EVICTING (INV-2)
    order2 = OrderStateMachine("ORD-101", "GREEN")
    order2.transition(OrderState.ASSIGNED)
    order2.transition(OrderState.PICKING)
    order2.transition(OrderState.IN_TRANSIT)
    order2.transition(OrderState.PACKING)
    assert not order2.record_pack_failure()
    assert order2.record_pack_failure()
    assert order2.state == OrderState.FAILED and order2.error_code == ErrorCode.DOUBLE_FAIL_EVICTION
    robot2 = RobotStateMachine("tb3_2", state=RobotState.DOCKED_PACK)
    robot2.transition(RobotState.EVICTING, safe_pose_verified=True, error_code=ErrorCode.DOUBLE_FAIL_EVICTION)
    checks += 2

    # 3. Conveyor Stop-and-Go latch + 6s timeout + set_conveyor_state
    _seed_all_heartbeats(ctrl, now_sec=10.3, seq=2, omx_pack_safe=False)
    st = ctrl.update_conveyor(entry_detected=True, exit_detected=False, now_sec=10.3, order_id="ORD-200")
    assert st.state == ConveyorBeltState.STOPPED and st.error_code == ErrorCode.CONVEYOR_START_INTERLOCK_DENIED

    _seed_all_heartbeats(ctrl, now_sec=10.4, seq=3, omx_pack_safe=True)
    st = ctrl.update_conveyor(entry_detected=True, exit_detected=False, now_sec=10.4, order_id="ORD-200")
    assert st.state == ConveyorBeltState.RUNNING
    assert not ctrl.can_omx_pack_place_on_conveyor(10.4)
    assert not ctrl.can_execute_arm_skill(
        bay_id="PACK_A", amr_docked=True, amr_cmd_vel_zero=True, conveyor_stopped=False, now_sec=10.4
    )

    _seed_all_heartbeats(ctrl, now_sec=10.7, seq=4, omx_pack_safe=True)
    st = ctrl.update_conveyor(entry_detected=False, exit_detected=False, now_sec=10.7)
    assert st.state == ConveyorBeltState.RUNNING  # Latched even after entry flicker/clear
    st = ctrl.update_conveyor(entry_detected=False, exit_detected=True, now_sec=10.8)
    assert st.state == ConveyorBeltState.STOPPED

    # Start via service, then trigger 6.0s timeout -> FAULT + ESTOP_LATCHED
    _seed_all_heartbeats(ctrl, now_sec=10.9, seq=5, omx_pack_safe=True)
    srv_run = ctrl.set_conveyor_state(SetConveyorStateRequest(ConveyorBeltState.RUNNING, "ORD-201", "fms"), now_sec=10.9)
    assert srv_run.accepted and ctrl.conveyor_state == ConveyorBeltState.RUNNING
    for step in range(1, 16):
        t_now = 10.9 + step * 0.4
        _seed_all_heartbeats(ctrl, now_sec=t_now, seq=10 + step, omx_pack_safe=True)
        st = ctrl.update_conveyor(entry_detected=False, exit_detected=False, now_sec=t_now)
    assert st.state == ConveyorBeltState.FAULT and st.error_code == ErrorCode.CONVEYOR_TIMEOUT_FAULT and ctrl.estop_latched
    checks += 5

    # 4. 500ms Watchdog expiry + Chain dispatch battery margin
    w = SafetyLatchController(initial_time_sec=100.0)
    _seed_all_heartbeats(w, now_sec=100.0, seq=1)
    assert w.check_watchdogs(100.49) == []
    expired = w.check_watchdogs(100.51)
    assert len(expired) == 4 and w.estop_latched and w.resume_required
    rb3 = RobotStateMachine("tb3_3", battery_soc=0.45)
    assert rb3.can_chain_dispatch(0.15, 0.10)
    assert not rb3.can_chain_dispatch(0.20, 0.15)
    checks += 2

    return checks


def main() -> int:
    idl_checked = verify_idl_parity()
    msg_checked = verify_message_validators()
    iso_checked = verify_fail_closed_and_iso13850()
    sm_checked = verify_decoupled_sm_conveyor_and_watchdog()
    print(
        f"[PASS] prj_ros2_interfaces verification succeeded: "
        f"idl_sections={idl_checked}, message_checks={msg_checked}, "
        f"iso13850_fail_closed_checks={iso_checked}, sm_conveyor_watchdog_checks={sm_checked}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
