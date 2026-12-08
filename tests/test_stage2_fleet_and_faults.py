"""2단계 통합 테스트: 3대 멀티플릿·WHCA*·18종 장애·웹 콘솔 v2.

실행: ``python -m unittest discover -s tests -v``

충돌·도킹·정지 시간은 시뮬레이터의 자체 카운터를 믿지 않고 자세 이력에서 따로 잰다.
ros2_ws 는 다른 담당 영역이라 __pycache__ 와 리포트를 그 안에 남기지 않는다.
브라우저와 Three.js CDN 접속이 필요하다. 없으면 skip 하지 않고 실패한다.
"""

from __future__ import annotations

import collections
import contextlib
import io
import itertools
import json
import math
import random
import sys
import tempfile
import time
import unittest
from pathlib import Path

TESTS = Path(__file__).resolve().parent
ROOT = TESTS.parent
sys.path[:0] = [str(ROOT), str(TESTS)]

import test_stage0_suite as stage0  # noqa: E402  (TestCase 가 중복 수집되지 않게 모듈로만 참조)
import test_stage1_mvp_e2e as stage1  # noqa: E402
from tools import mcap_to_lerobot as m2l  # noqa: E402
from tools import sanity_check as sanity  # noqa: E402

_previous = sys.dont_write_bytecode
sys.dont_write_bytecode = True
try:
    from fms_core import CANONICAL_CELLS, FMSSimulator, PlanRequest, WHCAPlanner  # noqa: E402
    from fms_core import run_stage2_fleet_e2e as runner  # noqa: E402
    from fms_core.grid_graph import ADJACENCY, GridLockManager, conflict_peers  # noqa: E402
    from prj_ros2_interfaces_py.enums import OrderState, RobotState  # noqa: E402
finally:
    sys.dont_write_bytecode = _previous

DT = 0.05
ROBOTS = ("tb3_1", "tb3_2", "tb3_3")
COLORS = ("RED", "BLUE", "GREEN")
BODY = (0.281, 0.306)  # TurtleBot3 Waffle Pi 길이·폭 [m]
MAX_ANG_VEL = 2.0      # [rad/s]
command = stage1.command


def run_until(sim, predicate, seconds=120.0):
    for _ in range(int(seconds / DT)):
        if predicate(sim):
            return True
        sim.step(DT)
    return bool(predicate(sim))


def inject(sim, code, clear=False, **params):
    return command(sim, "inject_fault", fault_code=code, target_id="system", params=params, clear=clear)


# --------------------------------------------------------------------------- 1. WHCA*

class SpaceTimePlanner(WHCAPlanner):
    """plan_fleet 은 압축한 경로만 주므로, 로봇별 시공간 수열을 따로 받아 둔다."""

    def plan_single(self, req, **kwargs):
        sequence = super().plan_single(req, **kwargs)
        self.sequences[req.robot_id] = sequence
        return sequence

    def fleet(self, *requests, **kwargs):
        self.sequences = {}
        plans = self.plan_fleet([PlanRequest(*r) for r in requests], **kwargs)
        return plans, self.sequences


def conflicts(first, second, hold_last=True):
    """두 시공간 수열의 (정점·Conflict Group, 정면 교차) 충돌. hold_last 면 도착 후 그 칸에 머문다."""
    length = (max if hold_last else min)(len(first), len(second))
    a = [first[min(t, len(first) - 1)] for t in range(length)]
    b = [second[min(t, len(second) - 1)] for t in range(length)]
    found = [("vertex", t, a[t], b[t]) for t in range(length) if a[t] in conflict_peers(b[t])]
    found += [("swap", t, a[t], a[t + 1]) for t in range(length - 1)
              if a[t] != a[t + 1] and a[t] == b[t + 1] and a[t + 1] == b[t]]
    return found


class WhcaPlannerTest(unittest.TestCase):
    def setUp(self):
        self.planner = SpaceTimePlanner()

    def plan(self, start, goal, vertex=None, edge=None):
        self.planner.sequences = {}
        return self.planner.plan_single(PlanRequest("tb3_1", start, goal, 3),
                                        vertex_res=vertex or {}, edge_res=edge or {})

    def test_head_on_swap_is_never_planned(self):
        self.assertIn("CORR_1_1", ADJACENCY["CORR_0_1"])
        for first, second in ((2, 3), (3, 2), (2, 2)):
            with self.subTest(priorities=(first, second)):
                plans, seq = self.planner.fleet(("tb3_1", "CORR_0_1", "CORR_1_1", first),
                                                ("tb3_2", "CORR_1_1", "CORR_0_1", second))
                self.assertEqual(conflicts(seq["tb3_1"], seq["tb3_2"]), [])
                self.assertEqual((plans["tb3_1"][-1], plans["tb3_2"][-1]), ("CORR_1_1", "CORR_0_1"))

    def test_reserved_edge_blocks_the_opposite_traversal(self):
        self.assertEqual(self.plan("CORR_0_1", "CORR_1_1")[:2], ["CORR_0_1", "CORR_1_1"])
        sequence = self.plan("CORR_0_1", "CORR_1_1", edge={("CORR_1_1", "CORR_0_1", 0): "tb3_2"})
        self.assertNotEqual(sequence[1], "CORR_1_1")
        self.assertEqual(sequence[-1], "CORR_1_1")

    def test_reserved_vertex_is_not_co_occupied(self):
        sequence = self.plan("CORR_0_1", "CORR_1_1", vertex={("CORR_1_1", 1): "tb3_2"})
        self.assertNotEqual(sequence[1], "CORR_1_1")
        self.assertEqual(sequence[-1], "CORR_1_1")

    def test_conflict_groups_are_mutually_exclusive(self):
        for staging, corridor in (("STAGE_PICK_A", "CORR_0_2"), ("STAGE_PICK_B", "CORR_2_2")):
            for held, wanted in ((staging, corridor), (corridor, staging)):
                with self.subTest(held=held, wanted=wanted):
                    self.assertIn(wanted, conflict_peers(held))
                    start = next(c for c in ADJACENCY[wanted] if c not in conflict_peers(held)
                                 and CANONICAL_CELLS[c].kind not in ("bay", "charge"))
                    reserved = {(held, t): "tb3_2" for t in (1, 2, 3)}
                    sequence = self.plan(start, wanted, vertex=reserved)
                    for t in (1, 2, 3):
                        self.assertNotEqual(sequence[min(t, len(sequence) - 1)], wanted, sequence)
                    locks = GridLockManager()
                    self.assertTrue(locks.try_lock(held, "tb3_2"))
                    self.assertFalse(locks.try_lock(wanted, "tb3_1"))
                    locks.unlock(held, "tb3_2")
                    self.assertTrue(locks.try_lock(wanted, "tb3_1"))

    def test_random_three_robot_requests_have_no_conflict_while_both_are_planned(self):
        cells = [c for c, cell in CANONICAL_CELLS.items() if cell.kind in ("corridor", "staging", "wait")]

        def apart(chosen):
            return not any(a in conflict_peers(b) for a, b in itertools.combinations(chosen, 2))

        rng, trials = random.Random(7), 0
        while trials < 600:
            starts, goals = rng.sample(cells, 3), rng.sample(cells, 3)
            if not (apart(starts) and apart(goals)):
                continue
            trials += 1
            _, seq = self.planner.fleet(*((ROBOTS[i], starts[i], goals[i], 2 + i) for i in range(3)))
            for a, b in itertools.combinations(ROBOTS, 2):
                self.assertEqual(conflicts(seq[a], seq[b], hold_last=False), [], (starts, goals, seq))

    def test_higher_priority_takes_the_direct_path(self):
        for winner, loser, priorities in (("tb3_1", "tb3_2", (1, 2)), ("tb3_2", "tb3_1", (2, 1))):
            with self.subTest(winner=winner):
                ends = {"tb3_1": ("CORR_0_1", "CORR_1_1"), "tb3_2": ("CORR_1_1", "CORR_0_1")}
                _, seq = self.planner.fleet(("tb3_1", *ends["tb3_1"], priorities[0]),
                                            ("tb3_2", *ends["tb3_2"], priorities[1]))
                self.assertGreater(len(seq[loser]), len(seq[winner]), seq)

    def test_wait_clear_ages_after_15s_and_outranks_loaded_robots(self):
        sim = FMSSimulator(active_robots=("tb3_1",))
        robot = sim.robots["tb3_1"]
        sim.create_order("RED")
        self.assertTrue(inject(sim, "E7_WAIT_CLEAR_AGING_DEADLOCK", duration_sec=25.0)["accepted"])
        self.assertTrue(run_until(sim, lambda s: robot.sm.state == RobotState.WAIT_CLEAR))
        started = sim.sim_time
        self.assertTrue(run_until(sim, lambda s: s.sim_time - started >= 14.0))
        self.assertFalse(robot.wait_clear_aged)
        self.assertGreater(sim._robot_priority(robot), 2)
        self.assertTrue(run_until(sim, lambda s: robot.wait_clear_aged, 3.0))
        self.assertAlmostEqual(sim.sim_time - started, 15.0, delta=0.3)
        # IN_TRANSIT(2) 보다 앞선다.
        self.assertEqual(sim._robot_priority(robot), 1)


# --------------------------------------------------------------------------- 2. 3대·20주문 폐루프

class FleetMeter:
    """매 tick 의 자세에서 충돌 간격·회전·도킹 오차·정지 시간·예약 상태를 잰다."""

    def __init__(self, sim):
        self.sim = sim
        self.history = {i: 1 for i in sim.robots}
        self.min_gap = math.inf
        self.max_yaw_step = 0.0
        self.docks = []
        self.still = {i: 0.0 for i in sim.robots}
        self.max_still = {i: (0.0, "") for i in sim.robots}
        self.served = collections.defaultdict(set)
        self.double_buffer = 0
        self.wait_pack = 0
        self.orphan_wait_pack = 0.0
        self.max_orphan_wait_pack = 0.0

    def step(self):
        sim = self.sim
        before = {i: (r.x, r.y, r.yaw, r.sm.state) for i, r in sim.robots.items()}
        sim.step(DT)
        boxes = []
        for ident, r in sim.robots.items():
            boxes.append(stage0.rectangle(r.x, r.y, r.yaw, *BODY))
            turn = abs(math.remainder(r.yaw - before[ident][2], math.tau))
            self.max_yaw_step = max(self.max_yaw_step, turn)
            for old, new in zip(r.sm.history[self.history[ident] - 1:], r.sm.history[self.history[ident]:]):
                if old == RobotState.DOCKING and new in (RobotState.DOCKED_PICK, RobotState.DOCKED_PACK,
                                                         RobotState.CHARGING):
                    goal = CANONICAL_CELLS[r.current_cell]
                    self.docks.append((math.hypot(r.x - goal.x, r.y - goal.y),
                                       abs(math.remainder(r.yaw - goal.yaw, math.tau)), r.current_cell))
            self.history[ident] = len(r.sm.history)
            # CHARGING 은 일이 없을 때의 대기라 제외한다. 도킹 상태는 포함한다(팔을 기다리다 멈출 수 있다).
            idle = (r.x, r.y, r.yaw, r.sm.state) == before[ident] and r.sm.state != RobotState.CHARGING
            self.still[ident] = self.still[ident] + DT if idle else 0.0
            if self.still[ident] > self.max_still[ident][0]:
                self.max_still[ident] = (self.still[ident], r.sm.state.name)
            if r.sm.carrying_order_id:
                self.served[ident].add(r.sm.carrying_order_id)
        self.min_gap = min(self.min_gap, min(stage0.separation(a, b)
                                             for a, b in itertools.combinations(boxes, 2)))
        docked = {r.current_cell for r in sim.robots.values() if r.sm.state == RobotState.DOCKED_PICK}
        self.double_buffer += {"PICK_A", "PICK_B"} <= docked
        self.wait_pack += any(r.current_cell == "WAIT_PACK" for r in sim.robots.values())
        holder = sim.robots.get(sim.build_telemetry_tick()["bay_reservations"].get("WAIT_PACK") or "")
        orphan = holder is not None and holder.sm.state in (RobotState.CHARGING, RobotState.NAV_TO_CHARGE)
        self.orphan_wait_pack = self.orphan_wait_pack + DT if orphan else 0.0
        self.max_orphan_wait_pack = max(self.max_orphan_wait_pack, self.orphan_wait_pack)


class FleetTwentyOrdersTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = FMSSimulator(enable_multifleet=True)
        cls.orders = [cls.sim.create_order(COLORS[i % 3]) for i in range(20)]
        cls.meter = FleetMeter(cls.sim)
        done = (OrderState.COMPLETED, OrderState.FAILED)
        for _ in range(int(900 / DT)):
            cls.meter.step()
            if all(cls.sim.orders[o].state in done for o in cls.orders):
                break
        cls.states = collections.Counter(cls.sim.orders[o].state.name for o in cls.orders)

    def test_success_rate_is_at_least_90_percent(self):
        self.assertGreaterEqual(self.states["COMPLETED"], 18, dict(self.states))

    def test_bodies_never_touch(self):
        self.assertGreater(self.meter.min_gap, 0.0)
        self.assertEqual(self.sim.obb_collisions, 0)
        self.assertGreater(self.sim.min_inter_robot_clearance_m, 0.0)

    def test_no_robot_or_fleet_stalls_for_30_seconds(self):
        for ident, (seconds, state) in self.meter.max_still.items():
            self.assertLess(seconds, 30.0, f"{ident} {state}")
        self.assertEqual(self.sim.deadlocks_30s, 0)
        self.assertLess(self.meter.max_orphan_wait_pack, 5.0, "충전하러 간 로봇이 WAIT_PACK 예약을 쥐고 있음")

    def test_docking_error_and_heading_continuity(self):
        self.assertGreaterEqual(len(self.meter.docks), 40)
        self.assertLessEqual(max(d[0] for d in self.meter.docks), 0.015)
        self.assertLessEqual(math.degrees(max(d[1] for d in self.meter.docks)), 3.0)
        self.assertLessEqual(self.meter.max_yaw_step, MAX_ANG_VEL * DT + 1e-9)
        self.assertEqual(self.sim.illegal_transitions, 0)

    def test_all_robots_share_the_work_with_buffering_and_chaining(self):
        self.assertEqual(set(self.meter.served), set(ROBOTS))
        self.assertGreater(self.meter.double_buffer, 0, "PICK_A·PICK_B 동시 도킹 없음")
        self.assertGreater(self.meter.wait_pack, 0, "WAIT_PACK 대기 없음")
        self.assertGreater(self.sim.chain_dispatches, 0)

    def test_telemetry_kpis_match_the_run(self):
        tick = self.sim.build_telemetry_tick()
        kpis = tick["fleet_kpis"]
        self.assertEqual(kpis["completed_orders"], self.states["COMPLETED"])
        self.assertEqual(kpis["failed_orders"], self.states["FAILED"])
        self.assertEqual(kpis["chain_dispatches"], self.sim.chain_dispatches)
        self.assertEqual((kpis["obb_collisions"], kpis["deadlocks_30s"]), (0, 0))
        self.assertGreater(kpis["orders_per_min"], 0)
        self.assertEqual(set(tick["planned_paths"]) - set(ROBOTS), set())


class Stage2RunnerTest(stage0.TempDirCase):
    def test_runner_passes_and_writes_only_to_the_output_dir(self):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            code = runner.main(["--output-dir", str(self.tmp)])
        report = json.loads((self.tmp / "stage2_fleet_report.json").read_text(encoding="utf-8"))
        self.assertEqual((code, report["status"]), (0, "PASS"), out.getvalue())
        self.assertGreaterEqual(report["fleet_e2e"]["completed_orders"], 18)
        faults = report["fault_matrix_18"]
        self.assertEqual((faults["passed"], faults["total"]), (18, 18))


# --------------------------------------------------------------------------- 3. 18종 장애

class FaultCase(unittest.TestCase):
    def setUp(self):
        self.sim = FMSSimulator(enable_multifleet=True)

    def solo(self, **kwargs):
        self.sim = FMSSimulator(active_robots=("tb3_1",), **kwargs)

    @property
    def robot(self):
        return self.sim.robots["tb3_1"]

    def order(self, color="RED"):
        return self.sim.create_order(color)

    def until(self, predicate, seconds=120.0, message=""):
        self.assertTrue(run_until(self.sim, predicate, seconds), message or "조건 시간 초과")

    def until_robot(self, state, seconds=120.0):
        self.until(lambda s: self.robot.sm.state == state, seconds, f"tb3_1 {state.name} 미도달 ({self.robot.sm.state.name})")

    def completed(self, *orders):
        self.until(lambda s: all(s.orders[o].state == OrderState.COMPLETED for o in orders), 300.0,
                   f"주문 미완료: {[self.sim.orders[o].state.name for o in orders]}")
        self.assertEqual((self.sim.obb_collisions, self.sim.illegal_transitions), (0, 0))

    def inject(self, code, **params):
        ack = inject(self.sim, code, **params)
        self.assertTrue(ack["accepted"], ack)

    def active(self):
        return set(self.sim.build_safety_state()["active_faults"]) | set(self.sim.build_telemetry_tick()["active_faults"])

    def clear(self, code):
        """해제 명령 한 번으로 안전 상태와 텔레메트리 양쪽에서 사라져야 한다."""
        ack = inject(self.sim, code, clear=True)
        self.assertTrue(ack["accepted"], ack)
        self.assertNotIn(code, self.active())

    def reset_and_resume(self):
        self.assertTrue(self.sim.safety.estop_latched)
        reset = command(self.sim, "reset_estop", confirm_clear=True, reason="checked")
        self.assertTrue(reset["accepted"], reset)
        self.sim.step(DT)
        poses = [(r.x, r.y, r.yaw) for r in self.sim.robots.values()]
        for _ in range(20):
            self.sim.step(DT)
        self.assertEqual(poses, [(r.x, r.y, r.yaw) for r in self.sim.robots.values()], "Reset 만으로 재기동함")
        resume = command(self.sim, "resume_operation")
        self.assertTrue(resume["accepted"], resume)


class MandatoryFaultsTest(FaultCase):
    def test_m1_estop_stays_latched_until_clear_reset_resume(self):
        code, order = "M1_ESTOP_TRIGGER", self.order()
        self.until_robot(RobotState.NAV_TO_BAY)
        self.inject(code)
        self.assertTrue(self.sim.safety.estop_latched)
        self.assertIn(code, self.sim.build_safety_state()["active_faults"])
        # 문서에 없는 clear_faults 필드로는 활성 장애를 지우고 Reset 할 수 없다.
        denied = command(self.sim, "reset_estop", confirm_clear=True, clear_faults=True, reason="bypass")
        self.assertFalse(denied["accepted"], denied)
        self.assertTrue(self.sim.safety.estop_latched)
        self.assertIn(code, self.sim.build_safety_state()["active_faults"])
        self.clear(code)
        self.sim.step(DT)
        self.assertTrue(self.sim.safety.estop_latched, "해제만으로 래치가 풀림")
        self.reset_and_resume()
        self.completed(order)

    def test_m2_heartbeat_loss_trips_watchdog(self):
        code, order = "M2_HEARTBEAT_TIMEOUT", self.order("BLUE")
        self.until_robot(RobotState.NAV_TO_BAY)
        started = self.sim.sim_time
        self.inject(code, duration_sec=5.0)
        self.until(lambda s: s.safety.estop_latched, 1.0)
        self.assertGreater(self.sim.sim_time - started, 0.4)
        self.clear(code)  # 5초를 기다리지 않고 해제 한 번으로 하트비트가 돌아온다.
        self.until(lambda s: s.safety.all_heartbeats_fresh(s.sim_time), 0.5)
        self.assertTrue(self.sim.safety.estop_latched)
        self.reset_and_resume()
        self.completed(order)

    def test_m3_aruco_occlusion_times_out_and_retries(self):
        code, order = "M3_ARUCO_OCCLUSION", self.order("GREEN")
        self.inject(code)
        self.until(lambda s: self.robot.occluded, 60.0)
        started = self.sim.sim_time
        self.until_robot(RobotState.RECOVERING, 20.0)
        self.assertAlmostEqual(self.sim.sim_time - started, 15.0, delta=0.5)
        self.clear(code)
        self.completed(order)

    def test_m4_conveyor_jam_faults_belt_and_clears_with_one_click(self):
        code = "M4_CONVEYOR_JAM"
        self.sim.step(DT)
        self.inject(code)
        self.until(lambda s: s.safety.estop_latched and s.safety.conveyor_state.name == "FAULT", 10.0)
        self.assertIn(code, self.sim.build_safety_state()["active_faults"])
        denied = command(self.sim, "reset_estop", confirm_clear=True, clear_faults=True, reason="bypass")
        self.assertFalse(denied["accepted"], denied)
        self.assertTrue(self.sim.safety.estop_latched)
        self.clear(code)
        self.assertEqual(self.sim.build_safety_state()["active_faults"], [])
        self.reset_and_resume()
        self.sim.step(DT)
        self.assertEqual(self.sim.safety.conveyor_state.name, "STOPPED")
        self.completed(self.order())

    def test_m5_double_pack_failure_evicts_safely(self):
        code, order = "M5_PACK_CONSECUTIVE_FAIL", self.order()
        self.inject(code)
        self.until_robot(RobotState.EVICTING, 100.0)
        self.assertEqual(self.sim.orders[order].state, OrderState.FAILED)
        self.assertTrue(self.sim.arms["omx_pack"].is_at_safe_pose())
        self.until(lambda s: self.robot.current_cell != "PACK_A", 30.0)
        self.clear(code)
        self.completed(self.order())

    def test_m6_occupied_staging_holds_wait_clear(self):
        code, order = "M6_WAIT_CLEAR_OCCUPIED", self.order("BLUE")
        self.inject(code, duration_sec=4.0)
        self.until(lambda s: s.build_safety_state()["wait_clear_blocks"], 60.0)
        pose = (self.robot.x, self.robot.y)
        for _ in range(20):
            self.sim.step(DT)
        self.assertEqual((self.robot.sm.state, (self.robot.x, self.robot.y)), (RobotState.WAIT_CLEAR, pose))
        self.until_robot(RobotState.UNDOCKING, 10.0)
        self.clear(code)
        self.completed(order)


class EdgeFaultsTest(FaultCase):
    def test_e1_order_burst_is_served_without_collision_or_deadlock(self):
        code = "E1_BAY_CONTENTION"
        self.sim.step(DT)
        self.inject(code, burst_count=6)
        orders = [o.order_id for o in self.sim.order_list]
        self.assertEqual(len(orders), 6)
        self.completed(*orders)
        self.assertEqual(self.sim.deadlocks_30s, 0)
        self.clear(code)

    def test_e2_cargo_drop_recovers_and_completes(self):
        code, order = "E2_TRANSIT_CARGO_DROP", self.order("GREEN")
        self.inject(code)
        self.until_robot(RobotState.RECOVERING, 60.0)
        self.assertEqual(self.robot.drop_count, 1)
        self.clear(code)
        self.completed(order)

    def test_e3_empty_tray_fails_the_order_with_arm_safe(self):
        code, order = "E3_PICK_EMPTY_TRAY", self.order()
        self.inject(code)
        self.until_robot(RobotState.EVICTING, 60.0)
        self.assertEqual(self.sim.orders[order].state, OrderState.FAILED)
        self.assertTrue(self.sim.arms["omx_pick"].is_at_safe_pose())
        self.clear(code)
        self.completed(self.order())

    def test_e4_fms_restart_latches_then_resyncs(self):
        code, order = "E4_FMS_RESTART_RESYNC", self.order("BLUE")
        self.until_robot(RobotState.NAV_TO_BAY)
        self.inject(code, duration_sec=5.0)
        self.until(lambda s: s.safety.estop_latched, 1.0)
        self.clear(code)
        self.until(lambda s: s.safety.all_heartbeats_fresh(s.sim_time), 0.5)
        self.reset_and_resume()
        self.completed(order)

    def test_e5_low_battery_blocks_chain_dispatch(self):
        code = "E5_LOW_SOC_CHAIN_BLOCK"
        self.solo()
        first, second = self.order(), self.order("BLUE")
        self.until(lambda s: s.orders[first].state == OrderState.PACKING, 90.0)
        self.inject(code, robot_id="tb3_1")
        self.until_robot(RobotState.NAV_TO_CHARGE, 40.0)
        self.assertEqual(self.sim.chain_dispatches, 0)
        self.clear(code)
        self.completed(first, second)

    def test_e6_sensor_flicker_keeps_belt_latched_running(self):
        code = "E6_CONVEYOR_ENTRY_FLICKER"
        self.sim.step(DT)
        self.inject(code)
        self.until(lambda s: s.safety.conveyor_state.name == "RUNNING", 1.0)
        entries = set()
        while self.sim.safety.conveyor_state.name == "RUNNING" and not self.sim.conveyor_exit_detected:
            entries.add(self.sim.conveyor_entry_detected)
            self.sim.step(DT)
            self.assertLess(self.sim.sim_time, 30.0)
        self.assertEqual(entries, {True, False}, "입구 센서가 깜빡이지 않음")
        self.until(lambda s: s.safety.conveyor_state.name == "STOPPED" and s.conveyor_exit_detected, 6.0)
        self.assertFalse(self.sim.safety.estop_latched)
        self.clear(code)

    def test_e7_blocked_wait_clear_ages_then_recovers(self):
        code = "E7_WAIT_CLEAR_AGING_DEADLOCK"
        self.solo()
        order = self.order()
        self.inject(code, duration_sec=35.0)
        self.until(lambda s: self.robot.wait_clear_aged, 60.0)
        self.until_robot(RobotState.RECOVERING, 20.0)
        self.clear(code)
        self.completed(order)

    def test_e8_camera_drift_blocks_packing_until_cleared(self):
        code = "E8_CAMERA_POSE_DRIFT"
        self.solo()
        order = self.order("GREEN")
        self.inject(code)
        self.assertIn(code, self.sim.build_safety_state()["active_faults"])
        self.assertFalse(self.sim.build_telemetry_tick()["learning_state"]["camera_drift_ok"])
        self.until_robot(RobotState.DOCKED_PACK, 90.0)
        for _ in range(int(20 / DT)):  # 주입 태그의 12초 만료 뒤에도 해제 전까지는 차단
            self.sim.step(DT)
            self.assertFalse(self.sim.arms["omx_pack"].busy)
        self.assertIn(code, self.sim.build_safety_state()["active_faults"])
        self.clear(code)
        self.assertTrue(self.sim.build_telemetry_tick()["learning_state"]["camera_drift_ok"])
        self.completed(order)

    def test_e9_human_intervention_frames_are_masked(self):
        code = "E9_HIL_INTERVENTION_MASK"
        with tempfile.TemporaryDirectory(prefix="prj-e9-") as folder:
            mcap = Path(folder) / "e9.mcap"
            self.solo(mcap_path=mcap)
            self.addCleanup(self.sim.close)
            order = self.order()
            self.until_robot(RobotState.DOCKED_PACK, 90.0)
            self.inject(code, frames=8)
            self.completed(order)
            self.clear(code)
            self.sim.close()
            episodes, _ = m2l.split_episodes(m2l.read_mcap(mcap))
            reports = sanity.check_episodes(episodes)
        self.assertEqual(len(reports), 1)
        self.assertTrue(reports[0].passed, reports[0].errors)
        self.assertGreaterEqual(reports[0].metrics["intervention_frames"], 8)

    def test_e10_low_light_pauses_then_docks_within_tolerance(self):
        code = "E10_ARUCO_BLIND_LOW_LIGHT"
        self.solo()
        order = self.order("BLUE")
        self.inject(code)
        self.until(lambda s: self.robot.dock_phase == "LOW_LIGHT_REACQUIRE", 60.0)
        pose = (self.robot.x, self.robot.y)
        self.sim.step(DT)
        self.assertEqual((self.robot.x, self.robot.y), pose)
        self.clear(code)
        self.completed(order)
        self.assertLessEqual(self.sim.max_dock_euclidean_m, 0.015)
        self.assertLessEqual(math.degrees(self.sim.max_dock_yaw_err_rad), 3.0)

    def test_e11_telemetry_jitter_does_not_touch_the_10hz_safety_heartbeat(self):
        code, order = "E11_WIFI_JITTER_DELAY", self.order("GREEN")
        self.until_robot(RobotState.NAV_TO_BAY)
        self.inject(code, duration_sec=3.0)
        jitter, oldest = 0.0, 0.0
        for _ in range(int(3.0 / DT)):
            self.sim.step(DT)
            self.sim.build_telemetry_tick()
            jitter = max(jitter, self.sim.telemetry_jitter_ms)
            oldest = max(oldest, self.sim.build_safety_state()["heartbeats"]["fms"]["age_ms"])
        self.assertGreater(jitter, 0.0)
        self.assertLessEqual(oldest, 150.0)
        self.assertFalse(self.sim.safety.estop_latched)
        self.clear(code)
        self.completed(order)

    def test_e11_heartbeat_gap_over_500ms_trips_watchdog(self):
        code = "E11_WIFI_JITTER_DELAY"
        order = self.order()
        self.until_robot(RobotState.NAV_TO_BAY)
        self.inject(code, duration_sec=1.0, affect_safety_hb=True)
        self.until(lambda s: s.safety.estop_latched, 1.5)
        self.clear(code)
        self.until(lambda s: s.safety.all_heartbeats_fresh(s.sim_time), 1.5)
        self.reset_and_resume()
        self.completed(order)

    def test_e12_arm_motion_holds_the_adjacent_bay_entry(self):
        code, first = "E12_ADJACENT_BAY_ARM_MOTION", self.order()
        self.inject(code, duration_sec=12.0)
        self.until(lambda s: s.arms["omx_pick"].busy, 60.0)
        second = self.order("BLUE")
        self.until(lambda s: s.arms["omx_pick"].busy and any(r.workspace_waiting for r in s.robots.values()), 40.0)
        waiting = next(r for r in self.sim.robots.values() if r.workspace_waiting)
        self.assertTrue(waiting.current_cell.startswith("STAGE_PICK"), waiting.current_cell)
        self.clear(code)
        self.completed(first, second)


class FaultCommandTest(FaultCase):
    def test_clear_all_removes_every_persistent_fault(self):
        for code in ("M1_ESTOP_TRIGGER", "M4_CONVEYOR_JAM", "E8_CAMERA_POSE_DRIFT"):
            self.inject(code)
        self.assertTrue(inject(self.sim, "all", clear=True)["accepted"])
        self.assertEqual(self.active(), set())
        self.assertTrue(self.sim.safety.estop_latched, "일괄 해제가 E-Stop 까지 풀면 안 됨")

    def test_unknown_or_malformed_fault_requests_are_rejected(self):
        for body in ({"fault_code": "E13_NOPE"}, {"fault_code": ""}, {"fault_code": 7}, {}):
            with self.subTest(body=body):
                self.assertFalse(command(self.sim, "inject_fault", **body)["accepted"])
        self.assertEqual(self.active(), set())


# 주입 즉시 효과가 확정되는 M1(래치)·E1(주문 생성)·E5(SOC 변경)를 뺀, 발현을 기다리는 장애
PENDING_FAULTS = {
    "M2_HEARTBEAT_TIMEOUT": {}, "M3_ARUCO_OCCLUSION": {}, "M4_CONVEYOR_JAM": {},
    "M5_PACK_CONSECUTIVE_FAIL": {}, "M6_WAIT_CLEAR_OCCUPIED": {}, "E2_TRANSIT_CARGO_DROP": {},
    "E3_PICK_EMPTY_TRAY": {}, "E4_FMS_RESTART_RESYNC": {}, "E6_CONVEYOR_ENTRY_FLICKER": {},
    "E7_WAIT_CLEAR_AGING_DEADLOCK": {}, "E8_CAMERA_POSE_DRIFT": {}, "E9_HIL_INTERVENTION_MASK": {},
    "E10_ARUCO_BLIND_LOW_LIGHT": {}, "E11_WIFI_JITTER_DELAY": {"affect_safety_hb": True},
    "E12_ADJACENT_BAY_ARM_MOTION": {},
}


class ClearedBeforeTriggerTest(unittest.TestCase):
    """발현 전에 해제한 장애는 흔적 없이 사라져야 한다: 장애를 넣지 않은 실행과 같아야 한다."""

    def run_order(self, code=None, target=None):
        sim = FMSSimulator(active_robots=("tb3_1",))
        robot = sim.robots["tb3_1"]
        sim.step(DT)
        if code:
            self.assertTrue(inject(sim, code, **PENDING_FAULTS[code])["accepted"])
            self.assertTrue(inject(sim, target, clear=True)["accepted"])
        seen = set()

        def watch():
            sim.step(DT)
            tick = sim.build_telemetry_tick()
            if tick["active_faults"] or sim.build_safety_state()["active_faults"]:
                seen.add("active_faults")
            if sim.safety.estop_latched:
                seen.add("estop")
            if tick["learning_state"]["is_human_intervention"]:
                seen.add("human_intervention")
            if not tick["learning_state"]["camera_drift_ok"]:
                seen.add("camera_drift")
            if sim.wait_clear_blocks:
                seen.add("wait_clear_block")
            if robot.dock_phase in ("OCCLUDED_WAIT", "LOW_LIGHT_REACQUIRE"):
                seen.add(robot.dock_phase)

        for _ in range(int(3.0 / DT)):  # 주문 전: 유령 상자로 벨트가 돌면 안 된다.
            watch()
            if sim.safety.conveyor_state.name != "STOPPED" or sim.conveyor_entry_detected:
                seen.add("belt_moved_without_parcel")
        order = sim.create_order("RED")
        entries, was_detected = 0, False
        for _ in range(int(200 / DT)):
            watch()
            entries += sim.conveyor_entry_detected and not was_detected
            was_detected = sim.conveyor_entry_detected
            if sim.orders[order].state in (OrderState.COMPLETED, OrderState.FAILED):
                break
        if entries > 1:
            seen.add("entry_sensor_flicker")
        return sim.orders[order].state.name, [s.name for s in robot.sm.history], sim.sim_time, seen

    def test_pending_fault_never_fires_after_clear(self):
        state, history, finished, seen = self.run_order()
        self.assertEqual((state, seen), ("COMPLETED", set()), "기준 실행이 깨끗하지 않음")
        for code in PENDING_FAULTS:
            for target in (code, "all"):
                with self.subTest(fault=code, clear="all" if target == "all" else "single"):
                    result = self.run_order(code, target)
                    self.assertEqual((result[0], result[3]), ("COMPLETED", set()))
                    self.assertEqual(result[1], history)
                    self.assertAlmostEqual(result[2], finished, delta=0.5)


# --------------------------------------------------------------------------- 4. Gate 2 P1 적대적 회귀

PICK_BAYS = ("PICK_A", "PICK_B")
STALE_LOCK_LIMIT = 5.0  # [s] 현재 칸·이동 목표·목표 베이가 아닌 칸의 Lock 이 이보다 오래 남으면 누수


class AdversarialCase(FaultCase):
    """매 tick 자세를 재면서 Lock 누수·미예약 베이 진입·빈 트레이 패킹을 감시한다."""

    def fleet(self, orders=0, **kwargs):
        self.sim = FMSSimulator(enable_multifleet=True, **kwargs)
        self.meter = FleetMeter(self.sim)
        self.ticks = 0
        self.stale = {}
        self.leaked = set()
        self.violations = []
        self.dropped = set()
        self.repicks = collections.Counter()
        self.skills = {name: None for name in self.sim.arms}
        return [self.order(COLORS[i % 3]) for i in range(orders)]

    def tick(self):
        sim = self.sim
        drops = {i: r.drop_count for i, r in sim.robots.items()}
        self.meter.step()
        self.ticks += 1
        telemetry = sim.build_telemetry_tick()

        held = set()
        for lock in telemetry["cell_locks"]:
            r = sim.robots.get(lock["owner_robot_id"])
            if r is not None and lock["cell_id"] not in (r.current_cell, r.target_cell, r.goal_bay):
                held.add((r.robot_id, lock["cell_id"]))
        self.stale = {key: self.stale.get(key, 0.0) + DT for key in held}
        self.leaked |= {key for key, age in self.stale.items() if age > STALE_LOCK_LIMIT}

        for ident, r in sim.robots.items():
            if r.drop_count > drops[ident]:
                self.dropped.add(ident)
            if (r.sm.state in (RobotState.NAV_TO_BAY, RobotState.DOCKING) and r.goal_bay in PICK_BAYS
                    and telemetry["bay_reservations"][r.goal_bay] != ident):
                self.violations.append(f"t={sim.sim_time}: {ident} 가 예약 없이 {r.goal_bay} 로 진입")
        for name, arm in sim.arms.items():
            # 팔이 한 tick 안에서 끝내고 바로 다음 로봇을 시작할 수 있어 busy 상승 에지로는 못 센다.
            skill = (arm.active_robot_id, arm.active_order_id) if arm.busy else None
            if skill and skill != self.skills[name]:
                r = sim.robots[arm.active_robot_id]
                if name == "omx_pick":
                    self.repicks[r.robot_id] += r.robot_id in self.dropped
                else:
                    color = sim.orders[arm.active_order_id].item_color
                    if r.carrying_color != color:
                        self.violations.append(f"t={sim.sim_time}: {r.robot_id} 빈 트레이 패킹 "
                                               f"({r.carrying_color} != {color})")
                    if r.robot_id in self.dropped and not self.repicks[r.robot_id]:
                        self.violations.append(f"t={sim.sim_time}: {r.robot_id} 재상차 없이 패킹")
            self.skills[name] = skill

    def tick_until(self, predicate, seconds=120.0, message="조건 시간 초과"):
        for _ in range(int(seconds / DT)):
            if predicate():
                return
            self.tick()
        self.assertTrue(predicate(), f"{message}: {self.snapshot()}")

    def snapshot(self):
        robots = {i: (r.sm.state.name, r.current_cell, r.target_cell, r.goal_bay) for i, r in self.sim.robots.items()}
        return (f"t={self.sim.sim_time} {dict(collections.Counter(o.state.name for o in self.sim.order_list))} "
                f"{robots} 예약={self.sim.build_telemetry_tick()['bay_reservations']}")

    def estop_cycle(self):
        trigger = command(self.sim, "trigger_estop", reason="adversarial")
        self.assertTrue(trigger["accepted"], trigger)
        for _ in range(5):
            self.tick()
        self.reset_and_resume()

    def all_completed(self, count, seconds=600.0):
        self.tick_until(lambda: len(self.sim.order_list) == count
                        and all(o.state in (OrderState.COMPLETED, OrderState.FAILED) for o in self.sim.order_list),
                        seconds, "교착·라이브락으로 주문 미완료")
        self.assertEqual([o.state for o in self.sim.order_list], [OrderState.COMPLETED] * count, self.snapshot())
        self.assertEqual((self.sim.obb_collisions, self.sim.illegal_transitions), (0, 0))
        self.assertGreater(self.meter.min_gap, 0.0)
        self.assertEqual(self.violations, [])

    def assert_no_lock_leak(self):
        self.tick_until(lambda: all(r.sm.state == RobotState.CHARGING for r in self.sim.robots.values()),
                        120.0, "충전소 복귀 실패")
        locks = {c["cell_id"]: c["owner_robot_id"] for c in self.sim.build_telemetry_tick()["cell_locks"]}
        self.assertEqual(locks, {r.current_cell: i for i, r in self.sim.robots.items()}, "유령 cell_locks")
        self.assertEqual(self.leaked, set(), "주행 중 누수된 cell_locks")


class LivelockRegressionTest(AdversarialCase):
    def test_trickle_orders_no_livelock_or_lock_leak(self):
        count = 16
        for seed, speed in ((3, 1.5), (17, 1.0)):
            with self.subTest(seed=seed, speed=speed):
                self.fleet(sim_speed_scale=speed)
                rng, due = random.Random(seed), 0.0
                for _ in range(count):
                    self.tick_until(lambda: self.sim.sim_time >= due - 1e-9, 30.0)
                    self.order(rng.choice(COLORS))
                    due += rng.uniform(0.0, 20.0)
                self.all_completed(count)
                self.assertEqual(self.sim.deadlocks_30s, 0)
                self.assert_no_lock_leak()

    def test_e5_low_soc_under_10_order_load_no_stall(self):
        for at in (1, 200):
            with self.subTest(tick=at):
                self.fleet(orders=10)
                for _ in range(at):
                    self.tick()
                self.inject("E5_LOW_SOC_CHAIN_BLOCK", robot_id="tb3_1")
                self.all_completed(10)
                self.assertEqual(self.sim.deadlocks_30s, 0)
                self.assert_no_lock_leak()

    def test_livelock_oscillation_detected_if_forced(self):
        """칸과 속도는 계속 바뀌지만 목표에 가까워지지 않는 왕복도 30초 교착으로 세야 한다."""
        self.solo()
        self.order()
        robot, ends = self.robot, ("CORR_0_1", "CORR_1_1")
        self.assertIn(ends[1], ADJACENCY[ends[0]])
        self.until(lambda s: robot.sm.state == RobotState.NAV_TO_BAY and robot.current_cell in ends
                   and not robot.target_cell, 60.0, "왕복을 시작할 통로 칸을 지나지 않음")
        started, visits = self.sim.sim_time, [robot.current_cell]
        while self.sim.sim_time - started < 75.0:
            if not robot.target_cell:
                robot.path = [ends[1] if robot.current_cell == ends[0] else ends[0]]
            self.sim.step(DT)
            if robot.current_cell != visits[-1]:
                visits.append(robot.current_cell)
            if self.sim.sim_time - started < 25.0:
                self.assertEqual(self.sim.deadlocks_30s, 0, "30초 전에 교착으로 셈")
        self.assertEqual((robot.sm.state, set(visits)), (RobotState.NAV_TO_BAY, set(ends)))
        self.assertGreater(len(visits), 20, "왕복이 아니라 정지 상태였음")
        self.assertGreaterEqual(self.sim.deadlocks_30s, 1, "왕복 라이브락을 감지하지 못함")
        self.assertEqual(self.sim.build_telemetry_tick()["fleet_kpis"]["deadlocks_30s"], self.sim.deadlocks_30s)


class CargoDropRegressionTest(AdversarialCase):
    def drop_while_pick_bays_full(self):
        """PICK_A·PICK_B 를 타 로봇 2대가 쥔 순간에 제3 로봇의 화물을 떨어뜨린다."""
        orders = self.fleet(orders=6)

        def victim():
            reserved = self.sim.build_telemetry_tick()["bay_reservations"]
            holders = {reserved["PICK_A"], reserved["PICK_B"]}
            if None in holders or len(holders) != 2:
                return None
            return next((r for i, r in self.sim.robots.items()
                         if i not in holders and r.carrying_color is not None and not r.target_cell
                         and r.sm.state == RobotState.NAV_TO_BAY
                         and CANONICAL_CELLS[r.current_cell].kind == "corridor"), None)

        self.tick_until(lambda: victim() is not None, 300.0, "PICK 베이 만석 중 운반 로봇이 없음")
        robot = victim()
        self.inject("E2_TRANSIT_CARGO_DROP")
        self.tick()
        self.assertEqual((robot.drop_count, robot.carrying_color), (1, None), self.snapshot())
        return orders, robot

    def test_e2_cargo_drop_when_pickup_bays_full_and_estop_during_repick(self):
        phases = {
            None: lambda r: True,
            "recovering": lambda r: r.sm.state == RobotState.RECOVERING,
            "nav_to_pick": lambda r: r.sm.state == RobotState.NAV_TO_BAY and r.goal_bay in PICK_BAYS,
            "docking_pick": lambda r: r.sm.state == RobotState.DOCKING and r.goal_bay in PICK_BAYS,
            "docked_before_arm": lambda r: r.sm.state == RobotState.DOCKED_PICK and r.carrying_color is None,
            "arm_picking": lambda r: (r.sm.state == RobotState.DOCKED_PICK and r.carrying_color is None
                                      and self.sim.arms["omx_pick"].active_robot_id == r.robot_id),
        }
        for phase, reached in phases.items():
            with self.subTest(estop_during=phase or "none"):
                orders, robot = self.drop_while_pick_bays_full()
                order = robot.sm.carrying_order_id
                if phase:
                    self.tick_until(lambda: reached(robot), 120.0, f"재상차 단계 {phase} 미도달")
                    self.estop_cycle()
                self.all_completed(len(orders))
                self.assertEqual(self.sim.orders[order].state, OrderState.COMPLETED)
                self.assertGreaterEqual(self.repicks[robot.robot_id], 1, "재상차를 하지 않음")

    def test_e2_pending_bay_evacuates_conflict_peer_cells(self):
        """베이를 기다리는 로봇이 스테이징 Conflict Peer 칸에 서 있으면 베이에서 나올 길이 막힌다."""
        peers = ("CORR_0_2", "CORR_2_2")
        for seed, gap in ((1, 12.0), (14, 12.0), (3, 6.0), (18, 20.0)):
            with self.subTest(seed=seed, gap=gap):
                self.fleet()
                rng, due, ordered = random.Random(seed), 0.0, 0
                victim, blocked, longest, waited = None, collections.Counter(), 0.0, False
                for _ in range(int(600 / DT)):
                    if ordered < 12 and self.sim.sim_time >= due - 1e-9:
                        self.order(rng.choice(COLORS))
                        ordered, due = ordered + 1, due + rng.uniform(0.0, gap)
                    if victim is None:
                        reserved = self.sim.build_telemetry_tick()["bay_reservations"]
                        holders = {reserved["PICK_A"], reserved["PICK_B"]} - {None}
                        victim = next((r for i, r in self.sim.robots.items()
                                       if len(holders) == 2 and i not in holders and r.carrying_color is not None
                                       and r.sm.state == RobotState.NAV_TO_BAY and not r.target_cell
                                       and r.current_cell in peers), None)
                        if victim is not None:
                            self.inject("E2_TRANSIT_CARGO_DROP")
                    self.tick()
                    for ident, r in self.sim.robots.items():
                        parked = bool(r.pending_bay_kind) and not r.target_cell and r.current_cell in peers
                        blocked[ident] = blocked[ident] + DT if parked else 0.0
                        longest = max(longest, blocked[ident])
                    waited |= victim is not None and bool(victim.pending_bay_kind)
                    if ordered == 12 and all(o.state in (OrderState.COMPLETED, OrderState.FAILED)
                                             for o in self.sim.order_list):
                        break
                self.assertIsNotNone(victim, "PICK 베이 만석 중 Conflict Peer 칸을 지나는 운반 로봇이 없음")
                self.assertTrue(waited and victim.drop_count == 1, "낙하 로봇이 베이 대기를 거치지 않음")
                self.all_completed(12, seconds=0.0)
                self.assertEqual(self.sim.deadlocks_30s, 0, self.snapshot())
                self.assertLess(longest, 5.0, "베이 대기 로봇이 CORR_0_2/CORR_2_2 를 막고 서 있음")


class PackCircularWaitRegressionTest(AdversarialCase):
    def pack_and_wait_full(self, occupied):
        reserved = self.sim.build_telemetry_tick()["bay_reservations"]
        if not (reserved["PACK_A"] and reserved["WAIT_PACK"]):
            return False
        return not occupied or {"PACK_A", "WAIT_PACK"} <= {r.current_cell for r in self.sim.robots.values()}

    def test_multifleet_estop_pack_bay_full_and_repeated_estop_no_circular_wait(self):
        for speed, occupied in itertools.product((1.0, 1.5), (False, True)):
            with self.subTest(case="pack_full", speed=speed, occupied=occupied):
                self.fleet(orders=10, sim_speed_scale=speed)
                self.tick_until(lambda: self.pack_and_wait_full(occupied), 300.0, "PACK_A·WAIT_PACK 만석 없음")
                self.estop_cycle()
                self.all_completed(10)

        for speed, at in ((1.0, 820), (1.0, 828), (1.5, 748), (1.5, 756)):
            for count in (8, 10):
                with self.subTest(case="single", speed=speed, orders=count, tick=at):
                    self.fleet(orders=count, sim_speed_scale=speed)
                    for _ in range(at):
                        self.tick()
                    self.estop_cycle()
                    self.all_completed(count)

        for speed, (cycles, period) in itertools.product((1.0, 1.5), ((5, 233), (8, 97))):
            with self.subTest(case="repeated", speed=speed, cycles=cycles, period=period):
                self.fleet(orders=10, sim_speed_scale=speed)
                for _ in range(cycles):
                    for _ in range(period):
                        self.tick()
                    self.estop_cycle()
                self.all_completed(10)


# --------------------------------------------------------------------------- 5. 웹 콘솔 v2

FAULT_BUTTON = "document.querySelector('.fault-btn[data-scenario=\"{}\"]')"


class ConsoleCase(stage1.BrowserCase):
    def overlay(self):
        return self.browser.eval("PRJ.app.view.overlayState()")

    def click(self, element_id):
        self.browser.eval(f"document.getElementById('{element_id}').click()")

    def press(self, scenario):
        self.browser.eval(FAULT_BUTTON.format(scenario) + ".click()")

    def pressed(self, scenario):
        return FAULT_BUTTON.format(scenario) + ".getAttribute('aria-pressed') === 'true'"

    def choose(self, element_id, value):
        self.browser.eval(f"document.getElementById('{element_id}').value = {json.dumps(value)}")


class PreviewConsoleTest(ConsoleCase):
    def test_offline_preview_runs_three_robots_with_v2_overlays(self):
        self.addCleanup(lambda: self.browser.goto("about:blank"))
        self.open((ROOT / "dashboard" / "index.html").as_uri() + "?ws=off")
        self.browser.wait("PRJ.app.mode === 'preview' && PRJ.app.telemetry.robots.length === 3")
        self.assertEqual(self.browser.eval("PRJ.app.view.kind"), "webgl")
        self.assertEqual(self.browser.eval("document.getElementById('pack-mode').value"), "RULE")
        self.click("btn-order-batch")
        self.browser.wait("(() => { const o = PRJ.app.view.overlayState(); return Object.keys(o.paths).length >= 2 "
                          "&& Object.keys(o.reservations).length >= 2; })()", timeout=30)
        colors = [p["color"] for p in self.overlay()["paths"].values()]
        self.assertEqual(len(colors), len(set(colors)), "로봇별 경로 색이 겹침")
        self.browser.wait("document.getElementById('kpi-collisions').textContent === '0'")
        self.assertEqual(self.text("kpi-deadlocks"), "0")
        self.assertNoConsoleErrors()


class LiveFleetGateway(stage1.LiveGateway):
    def __init__(self, dataset_dir: Path):
        original = stage1.FMSSimulator
        stage1.FMSSimulator = lambda **kwargs: original(enable_multifleet=True, **kwargs)
        try:
            super().__init__(dataset_dir)
        finally:
            stage1.FMSSimulator = original


class LiveConsoleTest(ConsoleCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory(prefix="prj-live2-", ignore_cleanup_errors=True)
        self.addCleanup(folder.cleanup)
        self.live = LiveFleetGateway(Path(folder.name))
        self.addCleanup(self.live.close)
        self.addCleanup(lambda: self.browser.goto("about:blank"))  # 서버를 닫기 전에 페이지를 떼어 낸다
        self.sim = self.live.sim
        self.open(self.live.page)
        self.browser.wait("PRJ.app.mode === 'live' && PRJ.app.telemetry.robots.length === 3 && !!PRJ.app.safety")

    def server(self, predicate, timeout=15.0, message="서버 상태 시간 초과"):
        deadline = time.monotonic() + timeout
        while not predicate():
            self.assertLess(time.monotonic(), deadline, message)
            time.sleep(0.05)

    def modes(self):
        return [self.sim._order_requested_mode[o.order_id] for o in list(self.sim.order_list)]

    def test_orders_overlays_and_kpis_follow_the_real_gateway(self):
        self.assertEqual(sorted(self.sim.active_robot_ids), list(ROBOTS))
        self.click("btn-order-batch")
        self.server(lambda: len(self.sim.order_list) == 5)
        self.assertEqual(self.modes(), ["RULE"] * 5)
        self.choose("pack-mode", "ACT")
        self.choose("order-color", "GREEN")
        self.click("btn-order")
        self.server(lambda: len(self.sim.order_list) == 6)
        self.assertEqual(self.modes()[-1], "ACT")
        color = self.browser.wait("PRJ.app.telemetry.orders.length === 6 && PRJ.app.telemetry.orders[5].item_color")
        self.assertEqual(color, "GREEN")

        # 서버가 보낸 planned_paths·bay_reservations 가 3D 장면에 반영된다.
        self.browser.wait(
            "(() => { const t = PRJ.app.telemetry, o = PRJ.app.view.overlayState();"
            " const server = Object.entries(t.bay_reservations).filter(([, v]) => v);"
            " const paths = Object.keys(o.paths);"
            " return paths.length >= 2 && paths.every((id) => (t.planned_paths[id] || []).length > 0)"
            " && paths.every((id) => o.paths[id].vertices > 0) && server.length >= 2"
            " && server.every(([bay, id]) => o.reservations[bay] === id); })()", timeout=30)
        self.assertEqual(self.browser.eval("PRJ.app.view.kind"), "webgl")
        self.browser.wait("Object.keys(PRJ.app.view.overlayState().beams).length > 0", timeout=60)
        self.browser.wait("PRJ.app.view.overlayState().waitClear.length > 0", timeout=60)
        self.browser.wait("PRJ.app.telemetry.fleet_kpis.completed_orders >= 1 && "
                          "document.getElementById('kpi-done').textContent === "
                          "String(PRJ.app.telemetry.fleet_kpis.completed_orders)", timeout=90)
        self.assertEqual(self.text("kpi-collisions"), "0")
        self.assertEqual(self.text("kpi-deadlocks"), "0")
        self.assertRegex(self.text("kpi-clearance"), r"^\d+\.\d cm$")
        self.assertRegex(self.text("kpi-dock-cm"), r"^\d+\.\d\d cm$")
        self.assertEqual(self.sim.obb_collisions, 0)
        self.assertNoConsoleErrors()

    def test_fault_buttons_toggle_server_faults_with_one_click(self):
        for scenario, code in (("E8", "E8_CAMERA_POSE_DRIFT"), ("M4", "M4_CONVEYOR_JAM"),
                               ("M1", "M1_ESTOP_TRIGGER")):
            with self.subTest(scenario=scenario):
                self.press(scenario)
                self.server(lambda: code in self.sim.build_safety_state()["active_faults"])
                self.browser.wait(self.pressed(scenario))
                self.assertIn(scenario, self.text("fault-summary"))
                if scenario == "M4":  # 6초 뒤 conveyor:timeout 까지 생긴 상태에서도 한 번에 해제
                    self.server(lambda: "conveyor:timeout" in self.sim.build_safety_state()["active_faults"])
                time.sleep(1.6)  # 같은 버튼의 연타 방지 시간
                self.press(scenario)
                self.server(lambda: not self.sim.build_safety_state()["active_faults"])
                self.browser.wait("!(" + self.pressed(scenario) + ")")
                self.assertEqual(self.text("fault-summary"), "활성 장애 없음")
                if self.sim.safety.estop_latched:
                    self.browser.eval("document.getElementById('confirm-clear').checked = true; "
                                      "document.getElementById('reset-form').requestSubmit()")
                    self.browser.wait("!document.getElementById('btn-resume').hidden")
                    self.click("btn-resume")
                    self.server(lambda: not self.sim.safety.estop_latched and not self.sim.safety.resume_required)
        self.browser.wait("document.getElementById('kpi-mttr').textContent.endsWith(' s')")
        self.assertNoConsoleErrors()


if __name__ == "__main__":
    unittest.main()
