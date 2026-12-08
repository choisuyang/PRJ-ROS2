"""1단계 MVP 통합 테스트. 실행: ``python -m unittest discover -s tests -v``

1. tools: 그리퍼 범위·JPEG 매직·주문↔에피소드 1:1 추적성
2. dashboard: 헤드리스 Edge/Chrome + 모의 게이트웨이(INTERFACES §5 예시 프레임 기반)
3. fms_core: 실제 FMSSimulator·FMSWebGateway·run_mvp_e2e 직접 구동 (10회 연속, E-Stop 복구, 라이브 WS·브라우저)

ros2_ws 는 다른 담당 영역이라 __pycache__ 와 E2E 리포트를 그 안에 남기지 않는다.

브라우저와 Three.js CDN 접속이 필요하다. 없으면 skip 하지 않고 실패한다.
"""

from __future__ import annotations

import asyncio
import base64
import copy
import json
import math
import re
import socket
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

TESTS = Path(__file__).resolve().parent
ROOT = TESTS.parent
sys.path[:0] = [str(ROOT), str(TESTS)]

import stage1_support as support  # noqa: E402
import test_stage0_suite as stage0  # noqa: E402  (TestCase 가 중복 수집되지 않게 모듈로만 참조)
from tools import mcap_to_lerobot as m2l  # noqa: E402
from tools import sanity_check as sanity  # noqa: E402

_previous = sys.dont_write_bytecode
sys.dont_write_bytecode = True
sys.path[:0] = [str(ROOT / "ros2_ws" / "src"), str(stage0.MIRROR_PARENT)]
try:
    from fms_core import CANONICAL_CELLS, FMSSimulator, FMSWebGateway, run_mvp_e2e  # noqa: E402
    from prj_ros2_interfaces_py.enums import RobotState  # noqa: E402
    from prj_ros2_interfaces_py.state_machines import ROBOT_TRANSITIONS  # noqa: E402
finally:
    sys.dont_write_bytecode = _previous


# --------------------------------------------------------------------------- 1. tools

def set_gripper(value):
    def mutate(stream, tick, data):
        if stream == "action" and tick == 5:
            data["position"][4] = value
    return mutate


def set_image(raw: bytes, fmt="jpeg"):
    def mutate(stream, tick, data):
        if stream == "image_wrist" and tick == 5:
            data["data"] = base64.b64encode(raw).decode("ascii")
            data["format"] = fmt
    return mutate


class GripperAndJpegTest(stage0.TempDirCase):
    def test_gripper_width_range(self):
        for value in (0.000, 0.035, 0.060):
            with self.subTest(value=value):
                report = self.check_one(frames=10, mutate=set_gripper(value))
                self.assertTrue(report.passed, report.errors)
        for value in (0.5, 0.0601, -0.001):
            with self.subTest(value=value):
                report = self.check_one(frames=10, mutate=set_gripper(value))
                self.assertFalse(report.passed)
                self.assertIn("gripper_out_of_range", " / ".join(report.errors))

    def test_out_of_range_episode_is_not_promoted(self):
        path = self.record({"frames": 20, "mutate": set_gripper(0.5)}, {"frames": 20})
        summary = m2l.convert(path, self.tmp / "dataset")
        self.assertEqual((summary["promoted"], summary["rejected"]), (1, 1))
        self.assertIn("gripper_out_of_range", " ".join(summary["rejections"][0]["reasons"]))

    def test_jpeg_magic_bytes(self):
        for fmt in ("jpeg", "jpg", "rgb8; jpeg compressed bgr8", "JPEG"):
            with self.subTest(fmt=fmt):
                bad = self.check_one(frames=10, mutate=set_image(b"\x89PNG\r\n\x1a\n", fmt))
                self.assertFalse(bad.passed)
                self.assertIn("invalid_jpeg_magic", " / ".join(bad.errors))
                good = self.check_one(frames=10, mutate=set_image(b"\xff\xd8\xff\xd9", fmt))
                self.assertTrue(good.passed, good.errors)

    def test_magic_check_applies_only_to_declared_jpeg(self):
        report = self.check_one(frames=10, mutate=set_image(b"\x89PNG\r\n\x1a\n", "png"))
        self.assertTrue(report.passed, report.errors)


class TraceabilityTest(stage0.TempDirCase):
    ORDERS = [f"ORD-{n:03d}" for n in range(1, 11)]

    def dataset(self, *episodes, name="dataset"):
        out = self.tmp / name
        m2l.convert(self.record(*episodes, name=name + ".mcap"), out)
        return out

    def test_ten_consecutive_orders_map_one_to_one(self):
        out = self.dataset(*({"frames": 30} for _ in range(10)))
        result = sanity.verify_order_episode_traceability(self.ORDERS, out)
        self.assertTrue(result["ok"], result["errors"])
        self.assertEqual((result["expected"], result["episodes"], result["matched"]), (10, 10, 10))
        self.assertEqual(result["mapping"]["ORD-007"], "EP-007-A1")

    def test_failed_attempt_then_retry_counts_once(self):
        out = self.dataset({"frames": 20, "meta": stage0.episode_meta(1, success=False)},
                           {"frames": 20, "meta": stage0.episode_meta(1, attempt=2)})
        result = sanity.verify_order_episode_traceability(["ORD-001"], out)
        self.assertTrue(result["ok"], result["errors"])
        self.assertEqual(result["mapping"], {"ORD-001": "EP-001-A2"})

    def test_missing_duplicate_and_unexpected_are_reported(self):
        out = self.dataset({"frames": 20, "meta": stage0.episode_meta(1)},
                           {"frames": 20, "meta": stage0.episode_meta(1, attempt=2)},
                           {"frames": 20, "meta": stage0.episode_meta(9)})
        result = sanity.verify_order_episode_traceability(["ORD-001", "ORD-002"], out)
        self.assertFalse(result["ok"])
        self.assertEqual(result["missing_orders"], ["ORD-002"])
        self.assertEqual(result["duplicate_orders"], ["ORD-001"])
        self.assertEqual(result["unexpected_orders"], ["ORD-009"])
        self.assertEqual(result["matched"], 0)

    def test_fail_closed_inputs(self):
        out = self.dataset({"frames": 20})
        self.assertFalse(sanity.verify_order_episode_traceability([], out)["ok"])
        self.assertFalse(sanity.verify_order_episode_traceability(["ORD-001", "ORD-001"], out)["ok"])
        self.assertFalse(sanity.verify_order_episode_traceability(["ORD-001"], self.tmp / "nope")["ok"])
        (out / "data" / "chunk-000" / "episode_000000.npz").unlink()
        self.assertFalse(sanity.verify_order_episode_traceability(["ORD-001"], out)["ok"])


# --------------------------------------------------------------------------- 2. dashboard (브라우저)

def contract_examples() -> dict:
    text = (ROOT / "docs" / "INTERFACES.md").read_text(encoding="utf-8")
    blocks = [json.loads(b) for b in re.findall(r"```json\n(.*?)```", text, re.S)]
    return {b["type"]: b for b in blocks}


SAFE = [0.0, -1.05, 0.35, 0.70]


def close(a, b, tol=0.02):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


class BrowserCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.browser = support.Browser()
        cls.addClassCleanup(cls.browser.close)

    def open(self, url):
        self.browser.goto("about:blank")
        time.sleep(0.2)
        self.browser.errors.clear()
        self.browser.goto(url)
        self.browser.wait("!!(window.PRJ && PRJ.app)")

    def assertNoConsoleErrors(self):
        self.browser.eval("1")  # 밀린 이벤트를 받아 온다
        self.assertEqual(self.browser.errors, [])

    def text(self, element_id):
        return self.browser.eval(f"document.getElementById('{element_id}').textContent")


class DashboardLiveTest(BrowserCase):
    def setUp(self):
        self.gateway = support.MockGateway()
        self.addCleanup(self.gateway.close)
        self.addCleanup(lambda: self.browser.goto("about:blank"))  # 서버를 닫기 전에 페이지를 떼어 낸다
        examples = contract_examples()
        self.tick = copy.deepcopy(examples["telemetry_tick"])
        self.safety = copy.deepcopy(examples["safety_state"])

    def send(self):
        self.gateway.broadcast(self.safety)
        self.gateway.broadcast(self.tick)

    def wait(self, expression, **kwargs):
        return self.browser.wait(expression, tick=self.send, **kwargs)

    def start(self, extra=""):
        self.open(self.gateway.page_url + extra)
        self.wait("PRJ.app.mode === 'live' && PRJ.app.telemetry.robots.length > 0 && !!PRJ.app.safety")

    def pose(self, arm):
        return self.browser.eval(f"PRJ.app.view.armPose('{arm}')")

    def wait_pose(self, arm, q, width):
        self.wait(f"(() => {{ const p = PRJ.app.view.armPose('{arm}'); return !!p && "
                  f"p.joint_positions.every((v, i) => Math.abs(v - {json.dumps(q)}[i]) < 0.02) && "
                  f"Math.abs(p.gripper_width_m - {width}) < 0.002; }})()")

    def test_query_override_connects_and_renders_3d_without_errors(self):
        self.start()
        self.assertEqual(self.browser.eval("PRJ.app.view.kind"), "webgl")
        self.wait("document.getElementById('mode-badge').textContent === 'LIVE 연결됨'")
        self.assertEqual(self.gateway.connections, 1)
        self.assertNoConsoleErrors()

    def test_arms_follow_server_joints_for_contract_and_short_field_names(self):
        self.start()
        self.wait_pose("omx_pack", [1.57, -0.40, 0.85, 0.65], 0.048)
        self.tick["arms"] = {
            "omx_pick": {"q": [-0.5, 0.2, 0.1, 0.9], "gripper_m": 0.0, "safe_pose": False,
                         "mode": "RULE", "busy": True},
            "omx_pack": {"q": SAFE, "gripper_m": 0.03, "safe_pose": True, "mode": "ACT", "busy": False},
        }
        self.wait_pose("omx_pick", [-0.5, 0.2, 0.1, 0.9], 0.0)  # 폭 0 도 0 으로 그린다
        self.wait_pose("omx_pack", SAFE, 0.03)
        self.wait("document.getElementById('arm-rows').textContent.includes('서버')")
        self.assertIn("동작 · RULE", self.text("arm-rows"))
        self.assertNoConsoleErrors()

    def test_missing_arms_fall_back_to_state_keyframes_and_freeze_on_estop(self):
        del self.tick["arms"]
        robot = self.tick["robots"][0]
        robot.update(state="DOCKED_PACK", current_bay_id="PACK_A")
        self.tick["orders"][0].update(state="PACKING", robot_id=robot["robot_id"])
        self.start()
        self.wait("(() => { const p = PRJ.app.view.armPose('omx_pack'); return !!p && Math.abs(p.joint_positions[0]) > 0.5; })()")
        self.assertTrue(close(self.pose("omx_pick")["joint_positions"], SAFE))
        self.assertIn("추정", self.text("arm-rows"))
        self.safety.update(estop_latched=True, resume_required=True, latched_by="op", reason="test")
        self.wait("PRJ.app.safety.estop_latched")
        time.sleep(0.8)
        self.send()
        first = self.pose("omx_pack")["joint_positions"]
        time.sleep(0.8)
        self.send()
        self.assertTrue(close(first, self.pose("omx_pack")["joint_positions"], 0.005))
        self.assertNoConsoleErrors()

    def test_conveyor_belt_sensors_and_parcel(self):
        self.tick["conveyor"].update(state="RUNNING", entry_detected=True, running_elapsed_sec=0.2,
                                     active_order_id="ORD-20261207-001")
        self.start()
        self.wait("PRJ.app.view.conveyorVisual().entryLed === '#22c55e'")
        before = self.browser.eval("PRJ.app.view.conveyorVisual()")
        self.tick["conveyor"].update(entry_detected=False, running_elapsed_sec=2.5)
        self.wait(f"PRJ.app.view.conveyorVisual().parcelX > {before['parcelX'] + 0.3}")
        after = self.browser.eval("PRJ.app.view.conveyorVisual()")
        self.assertNotEqual(before["beltOffset"], after["beltOffset"])
        self.assertEqual(after["entryLed"], "#334155")

        self.tick["conveyor"].update(state="ESTOP")
        self.wait("PRJ.app.view.conveyorVisual().tint === '#fbbf24'")
        stopped = self.browser.eval("PRJ.app.view.conveyorVisual()")
        time.sleep(0.5)
        self.assertEqual(stopped, self.browser.eval("PRJ.app.view.conveyorVisual()"))

        self.tick["conveyor"].update(state="STOPPED", exit_detected=True)
        self.wait("PRJ.app.view.conveyorVisual().exitLed === '#ef4444'")
        self.tick["conveyor"].update(exit_detected=False, active_order_id="")
        self.wait("PRJ.app.view.conveyorVisual().parcelX === null")
        self.tick["conveyor"].update(state="FAULT")
        self.wait("PRJ.app.view.conveyorVisual().tint === '#f87171'")
        self.wait("document.getElementById('conveyor-state').textContent.includes('컨베이어 FAULT')")
        self.assertNoConsoleErrors()

    def test_fault_and_block_entries_of_any_shape_are_readable(self):
        self.safety["active_faults"] = [
            "M4_CONVEYOR_JAM", "watchdog:fms", {"source": "heartbeat:omx_pick", "reason": "healthy=False"},
            None, 7, "<img src=x onerror=alert(1)>",
        ]
        self.safety["wait_clear_blocks"] = [
            "tb3_1: rear LiDAR obstructed",
            {"robot_id": "tb3_1", "staging_cell_id": "STAGE_PACK", "reason": "Blocked: staging cell occupied"},
        ]
        self.tick["active_faults"] = [{"fault_code": "E8_CAMERA_POSE_DRIFT", "target_id": "omx_pack"}]
        self.start()
        # HUD 는 250ms 마다 그린다. 두 프레임(safety·telemetry)이 모두 반영된 렌더를 기다린다.
        self.wait("['Watchdog', 'E8'].every((s) => document.getElementById('fault-list').textContent.includes(s))")
        faults = self.text("fault-list")
        for expected in ("M4 컨베이어 잼", "Watchdog 만료 (fms)", "하트비트 비정상 (omx_pick) · healthy=False",
                         "E8 카메라 드리프트", "알 수 없는 항목", "<img src=x"):
            self.assertIn(expected, faults)
        self.assertNotIn("[object Object]", faults + self.text("block-list"))
        self.assertIn("tb3_1 @ STAGE_PACK · Blocked: staging cell occupied", self.text("block-list"))
        active = self.browser.eval(
            "Array.from(document.querySelectorAll('.fault-btn.active'), (b) => b.dataset.scenario)")
        self.assertEqual(active, ["M4", "E8"])
        self.assertNoConsoleErrors()

    def test_reconnects_after_server_drop(self):
        self.start()
        self.gateway.drop_clients()
        self.browser.wait("PRJ.app.mode === 'lost'")
        self.browser.wait("document.getElementById('mode-badge').textContent.startsWith('재연결 대기')")
        self.assertIn("수신 끊김", self.text("estop-banner"))
        self.wait("PRJ.app.mode === 'live' && PRJ.app.telemetry.robots.length > 0")
        self.assertEqual(self.gateway.connections, 2)

    def test_buttons_send_contract_commands(self):
        self.start()
        self.browser.eval("document.getElementById('btn-estop').click();"
                          "document.getElementById('btn-order').click();")
        self.wait("true")
        deadline = time.monotonic() + 5
        while len(self.gateway.received) < 2 and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertEqual([m["type"] for m in self.gateway.received], ["trigger_estop", "create_order"])
        for message in self.gateway.received:
            self.assertEqual(message["schema_version"], "1.1")
            self.assertIn("timestamp_ms", message)


# 프리뷰 DemoSim 에 E-Stop·Reset·Resume 를 무작위로 끼워 넣고 로봇 상태 전이를 모두 모은다.
FUZZ_JS = """
(() => {
  const real = Math.random;
  const transitions = new Set(), held = new Set(), heldResets = [];
  let completed = 0, stalled = [];
  for (let run = 0; run < 40; run += 1) {
    let seed = run + 1;
    Math.random = () => ((seed = (seed * 48271) % 2147483647) / 2147483647);
    const sim = new PRJ.DemoSim(() => {});
    let before = sim.robots.map((r) => r.state);
    const record = () => sim.robots.forEach((r, i) => {
      if (r.state !== before[i]) transitions.add(before[i] + ">" + r.state + (sim.halted ? ":halted" : ""));
      before[i] = r.state;
    });
    for (let n = 0; n < 3000; n += 1) {
      const roll = Math.random();
      if (!sim.estop.latched && roll < (sim.awaitingResume ? 0.03 : 0.006)) {
        if (!sim.awaitingResume) sim.robots.forEach((r) => held.add(r.state));
        sim.triggerEstop("op");
      } else if (sim.estop.latched && roll < 0.1) sim.resetEstop("op", true);
      else if (sim.awaitingResume && roll > 0.9) sim.resume("op");
      record();
      sim.step(0.1);
      record();
    }
    sim.resetEstop("op", true);
    record();
    sim.resume("op");
    record();
    const done = sim.kpi.done;
    for (let n = 0; n < 3000; n += 1) { sim.step(0.1); record(); }
    completed += sim.kpi.done;
    if (sim.kpi.done - done < 3) stalled.push([run + 1, sim.robots.map((r) => r.state + "@" + r.at)]);
  }
  Math.random = real;
  return { transitions: Array.from(transitions), held: Array.from(held), completed, stalled };
})()
"""


class DashboardPreviewTest(BrowserCase):
    def test_estop_reset_resume_goes_through_recovering(self):
        self.open((support.DASHBOARD / "index.html").as_uri() + "?ws=off")
        self.assertEqual(self.text("mode-badge"), "오프라인 프리뷰 (모의 동작)")
        states = "PRJ.app.sim.robots.map((r) => r.state)"
        self.browser.eval("document.getElementById('btn-estop').click()")
        self.assertEqual(self.browser.eval(states), ["ESTOP_LATCHED"] * 3)
        self.browser.eval("document.getElementById('confirm-clear').checked = true;"
                          "document.getElementById('reset-form').requestSubmit()")
        self.assertEqual(self.browser.eval(states), ["RECOVERING"] * 3)
        self.browser.wait("!document.getElementById('btn-resume').hidden")
        time.sleep(0.4)
        self.assertEqual(self.browser.eval(states), ["RECOVERING"] * 3, "Reset 만으로 재기동하면 안 된다")
        self.browser.eval("document.getElementById('btn-resume').click()")
        self.assertNotIn("RECOVERING", self.browser.eval(states))
        self.assertNotIn("ESTOP_LATCHED", self.browser.eval(states))
        self.assertNoConsoleErrors()

    def test_random_estops_only_make_legal_transitions_and_never_stall(self):
        self.open((support.DASHBOARD / "index.html").as_uri() + "?ws=off&renderer=2d")
        result = self.browser.eval(FUZZ_JS)
        illegal = []
        for item in result["transitions"]:
            pair, _, halted = item.partition(":")
            source, target = (RobotState[name] for name in pair.split(">"))
            if target not in ROBOT_TRANSITIONS[source]:
                illegal.append(item)
            # Hold 중에는 정지(ESTOP_LATCHED)와 복구 대기(RECOVERING)로만 바뀐다.
            elif halted and target not in (RobotState.ESTOP_LATCHED, RobotState.RECOVERING):
                illegal.append(item)
        self.assertEqual(illegal, [])
        self.assertLessEqual({"DOCKING", "DOCKED_PICK", "DOCKED_PACK", "UNDOCKING", "NAV_TO_BAY",
                              "WAIT_CLEAR"}, set(result["held"]))
        self.assertEqual(result["stalled"], [])
        self.assertGreater(result["completed"], 100)
        self.assertNoConsoleErrors()


# --------------------------------------------------------------------------- 3. fms_core 실제 연동

DT = 0.05


def command(sim, kind, **body):
    return sim.handle_ws_command({"schema_version": "1.1", "type": kind, "request_id": "t",
                                  "timestamp_ms": 0, "operator_id": "op_test", **body})


class FmsConsecutiveOrdersTest(stage0.TempDirCase):
    def test_run_mvp_e2e_reports_ten_of_ten(self):
        # 리포트가 ros2_ws 안에 써지지 않게 출력 위치를 임시 폴더로 돌린다.
        original = run_mvp_e2e._THIS_DIR
        run_mvp_e2e._THIS_DIR = self.tmp
        self.addCleanup(setattr, run_mvp_e2e, "_THIS_DIR", original)
        report = run_mvp_e2e.run_consecutive_orders(10, self.tmp)
        self.assertEqual(report["status"], "PASS", report)
        self.assertEqual((report["orders_completed"], report["orders_failed"]), (10, 0))
        self.assertEqual((report["collisions"], report["deadlocks"], report["illegal_transitions"]), (0, 0, 0))
        self.assertLessEqual(report["max_dock_lateral_err_m"], 0.015)
        self.assertLessEqual(report["max_dock_yaw_err_deg"], 3.0)
        mcap = report["mcap_sanity"]
        self.assertEqual((mcap["sanity_passed"], mcap["promoted"], mcap["rejected"]), (10, 10, 0), mcap)

    def test_ten_orders_independently_verified_from_simulator_and_dataset(self):
        """리포트를 믿지 않고 상태 이력과 승격 데이터셋을 직접 대조한다."""
        sim = FMSSimulator(mcap_path=self.tmp / "run.mcap")
        self.addCleanup(sim.close)
        orders = [sim.create_order(("RED", "BLUE", "GREEN")[i % 3]) for i in range(10)]
        robot = sim.robots["tb3_1"]
        docks, moved_during_output, seen = [], set(), 1
        for _ in range(20000):
            sim.step(DT)
            state = robot.sm.state
            # 한 틱에 두 번 전이할 수 있으므로 표본이 아니라 상태머신 이력을 검사한다.
            for source, target in zip(robot.sm.history[seen - 1:], robot.sm.history[seen:]):
                self.assertIn(target, ROBOT_TRANSITIONS[source])
                if source == RobotState.DOCKING and target.name.startswith(("DOCKED", "CHARGING")):
                    docks.append((robot.dock_lateral_err_m, robot.dock_yaw_err_rad))
            seen = len(robot.sm.history)
            if state in (RobotState.UNDOCKING, RobotState.NAV_TO_BAY, RobotState.NAV_TO_CHARGE):
                moved_during_output.update(o for o in orders if sim.orders[o].state.name == "CONVEYOR_OUT")
            if all(sim.orders[o].state.name == "COMPLETED" for o in orders):
                break
        self.assertEqual([sim.orders[o].state.name for o in orders], ["COMPLETED"] * 10)
        self.assertGreaterEqual(len(docks), 20)  # 주문마다 픽업·패킹 도킹
        for lateral, yaw in docks:
            self.assertLessEqual(abs(lateral), 0.015)
            self.assertLessEqual(abs(yaw), math.radians(3.0))
        self.assertEqual(moved_during_output, set(orders), "CONVEYOR_OUT 중에 AMR 이 움직이지 않은 주문")
        sim.close()
        summary = m2l.convert(self.tmp / "run.mcap", self.tmp / "dataset")
        self.assertEqual((summary["promoted"], summary["rejected"]), (10, 0), summary["rejections"])
        trace = sanity.verify_order_episode_traceability(orders, self.tmp / "dataset")
        self.assertTrue(trace["ok"], trace["errors"])
        self.assertEqual(trace["matched"], 10)

    def test_conveyor_output_completes_while_robot_is_held_in_wait_clear(self):
        sim = FMSSimulator()
        order = sim.create_order("RED")
        for _ in range(3000):
            sim.step(DT)
            if sim.robots["tb3_1"].sm.state == RobotState.DOCKED_PACK:
                break
        sim.grid_locks.block_cell("STAGE_PACK", sim.sim_time + 20.0)  # 출차 전방 셀 점유
        robot = sim.robots["tb3_1"]
        seen = []
        for _ in range(400):
            sim.step(DT)
            state = sim.orders[order].state.name
            if state in ("CONVEYOR_OUT", "COMPLETED"):
                seen.append(state)
                self.assertEqual((robot.sm.state, robot.current_cell), (RobotState.WAIT_CLEAR, "PACK_A"),
                                 f"주문 {state} 시점에 tb3_1 은 출차 대기 중이어야 한다")
            if state == "COMPLETED":
                break
        self.assertEqual((seen[0], seen[-1]), ("CONVEYOR_OUT", "COMPLETED"))
        self.assertEqual(sim.orders_completed, 1)
        for _ in range(600):  # 점유가 풀리면 그때 출차한다
            sim.step(DT)
            if robot.current_cell != "PACK_A":
                break
        self.assertNotEqual(robot.current_cell, "PACK_A")


class FmsDockingResidualTest(unittest.TestCase):
    """P1-1: 도킹 정지 포즈는 정준 좌표로 스냅하지 않고, 보고 오차는 실제 편차여야 한다."""

    def test_reported_dock_error_matches_actual_stop_pose(self):
        sim = FMSSimulator()
        for color in ("RED", "BLUE", "GREEN"):
            sim.create_order(color)
        robot = sim.robots["tb3_1"]
        docks, seen = [], 1
        for _ in range(8000):
            sim.step(DT)
            for source, target in zip(robot.sm.history[seen - 1:], robot.sm.history[seen:]):
                if source == RobotState.DOCKING and target.name.startswith(("DOCKED", "CHARGING")):
                    docks.append(self.measure(sim, robot))
            seen = len(robot.sm.history)
            if sim.orders_completed == 3 and robot.sm.state == RobotState.CHARGING:
                break
        self.assertLessEqual({"PICK", "PACK", "CHG"}, {d["bay"].split("_")[0] for d in docks})
        for dock in docks:
            with self.subTest(**dock):
                self.assertGreater(dock["distance"], 1e-4, "위치가 정준 좌표로 스냅됨")
                self.assertGreater(dock["yaw"], 1e-4, "방향이 정준 좌표로 스냅됨")
                self.assertLessEqual(dock["distance"], 0.015)
                self.assertLessEqual(dock["yaw"], math.radians(3.0))
                self.assertAlmostEqual(dock["reported_lateral"], dock["lateral"], delta=2e-4)
                self.assertAlmostEqual(dock["reported_yaw"], dock["yaw"], delta=2e-4)

    def measure(self, sim, robot):
        cell = CANONICAL_CELLS[robot.current_cell]
        dx, dy = robot.x - cell.x, robot.y - cell.y
        status = next(r for r in sim.build_telemetry_tick()["robots"] if r["robot_id"] == robot.robot_id)
        self.assertAlmostEqual(status["pose"]["x"], robot.x, delta=1e-4)
        self.assertAlmostEqual(status["pose"]["y"], robot.y, delta=1e-4)
        return {
            "bay": robot.current_cell,
            "distance": math.hypot(dx, dy),
            "lateral": abs(-dx * math.sin(cell.yaw) + dy * math.cos(cell.yaw)),  # 베이 진입축의 좌우 편차
            "yaw": abs(math.atan2(math.sin(robot.yaw - cell.yaw), math.cos(robot.yaw - cell.yaw))),
            "reported_lateral": abs(status["dock_lateral_err_m"]),
            "reported_yaw": abs(status["dock_yaw_err_rad"]),
        }


# E-Stop 을 넣는 시점: (로봇 상태, 픽업 팔 동작, 패킹 팔 동작, 벨트 RUNNING)
ESTOP_PHASES = {
    "WAIT_CLEAR": lambda s, r: r == "WAIT_CLEAR",
    "UNDOCKING": lambda s, r: r == "UNDOCKING",
    "NAV_TO_BAY": lambda s, r: r == "NAV_TO_BAY",
    "DOCKING": lambda s, r: r == "DOCKING",
    "DOCKED_PICK_arm_busy": lambda s, r: r == "DOCKED_PICK" and s.arms["omx_pick"].busy,
    "DOCKED_PACK_before_skill": lambda s, r: r == "DOCKED_PACK" and not s.arms["omx_pack"].busy,
    "DOCKED_PACK_arm_busy": lambda s, r: r == "DOCKED_PACK" and s.arms["omx_pack"].busy,
    "CONVEYOR_RUNNING": lambda s, r: s.safety.conveyor_state.name == "RUNNING",
}


class FmsEStopRecoveryTest(unittest.TestCase):
    def snapshot(self, sim):
        return ([(r.x, r.y, r.sm.state) for r in sim.robots.values()],
                [list(a.q) + [a.gripper_m] for a in sim.arms.values()])

    def run_phase(self, reached, latches=1):
        sim = FMSSimulator()
        order = sim.order_list
        sim.create_order("RED")
        robot = sim.robots["tb3_1"]
        for _ in range(3000):
            sim.step(DT)
            if reached(sim, robot.sm.state.name):
                break
        else:
            self.fail("해당 단계에 도달하지 못함")
        self.assertTrue(command(sim, "trigger_estop", reason="test")["accepted"])
        self.assertFalse(command(sim, "resume_operation")["accepted"], "Reset 전 Resume 은 거부")
        frozen = None
        for _ in range(10):
            sim.step(DT)
            frozen = frozen or self.snapshot(sim)
        self.assertEqual(self.snapshot(sim), frozen)
        self.assertTrue(command(sim, "reset_estop", confirm_clear=True)["accepted"])
        for _ in range(latches - 1):  # Resume 전에 다시 정지
            sim.step(DT)
            self.assertTrue(command(sim, "trigger_estop", reason="again")["accepted"])
            sim.step(DT)
            self.assertTrue(command(sim, "reset_estop", confirm_clear=True)["accepted"])
        self.assertTrue(sim.safety.resume_required)
        held = self.snapshot(sim)
        for _ in range(40):
            sim.step(DT)
            self.assertNotEqual(sim.safety.conveyor_state.name, "RUNNING")
        self.assertEqual(self.snapshot(sim), held, "Reset 후 Hold 중에는 움직이면 안 된다")
        self.assertTrue(command(sim, "resume_operation")["accepted"])
        for _ in range(4000):
            sim.step(DT)
            if order[0].state.name in ("COMPLETED", "FAILED"):
                break
        self.assertEqual(
            (order[0].state.name, sim.illegal_transitions, sim.collisions), ("COMPLETED", 0, 0),
            f"복구 후 (주문, 불법 전이, 충돌), robot={robot.sm.state.name}")


def _phase_test(name, latches):
    return lambda self: self.run_phase(ESTOP_PHASES[name], latches)


for _name in ESTOP_PHASES:
    setattr(FmsEStopRecoveryTest, f"test_recover_from_{_name}", _phase_test(_name, 1))
    setattr(FmsEStopRecoveryTest, f"test_recover_after_relatch_during_hold_{_name}", _phase_test(_name, 2))


class LiveGateway:
    """실제 FMSWebGateway 를 임시 포트로 별도 스레드의 이벤트 루프에서 돌린다."""

    def __init__(self, dataset_dir: Path, **options):
        self.sim = FMSSimulator(mcap_path=dataset_dir / "live.mcap")
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.thread.start()
        self.gateway = FMSWebGateway(self.sim, http_port=0, ws_port=0, **options)
        self._run(self.gateway.start())
        self.http = f"http://127.0.0.1:{self.gateway.actual_http_port}/"
        self.ws = f"ws://127.0.0.1:{self.gateway.actual_ws_port}/ws"
        self.page = f"{self.http}?ws={self.ws}"

    def _run(self, coroutine):
        return asyncio.run_coroutine_threadsafe(coroutine, self.loop).result(15)

    def close(self):
        try:
            self._run(self.gateway.stop())
        finally:
            self.loop.call_soon_threadsafe(self.loop.stop)
            self.thread.join(10)
            self.loop.close()
            self.sim.close()


class FmsWebSocketCase(stage0.TempDirCase):
    """실제 게이트웨이 + 클라이언트 1개. 테스트는 하위 클래스에 둔다."""

    def setUp(self):
        super().setUp()
        self.live = LiveGateway(self.tmp)
        self.addCleanup(self.live.close)
        self.client = support.WsClient(self.live.ws)
        self.addCleanup(self.client.close)

    def until(self, kind, predicate=lambda m: True, timeout=30.0):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            message = self.client.recv(max(0.001, deadline - time.monotonic()))
            if message["type"] == kind:
                last = message
                if predicate(message):
                    return message
        self.fail(f"{kind} 조건 시간 초과: {json.dumps(last, ensure_ascii=False)[:600]}")

    def request(self, kind, **body):
        ident = f"req-{kind}-{time.monotonic_ns()}"
        self.client.send({"schema_version": "1.1", "type": kind, "request_id": ident,
                          "timestamp_ms": int(time.time() * 1000), **body})
        return self.until("command_ack", lambda m: m["request_id"] == ident)


class FmsWebSocketTest(FmsWebSocketCase):
    def test_messages_carry_every_contract_field(self):
        examples = contract_examples()
        for kind in ("safety_state", "telemetry_tick"):
            message = self.until(kind)
            self.assertEqual(message["schema_version"], "1.1")
            self.assertEqual(set(examples[kind]) - set(message), set(), kind)
        tick = self.until("telemetry_tick")
        for name in ("omx_pick", "omx_pack"):
            self.assertEqual(set(examples["telemetry_tick"]["arms"][name]) - set(tick["arms"][name]), set())
        self.assertEqual(set(examples["telemetry_tick"]["learning_state"]) - set(tick["learning_state"]), set())

    def test_foreign_and_opaque_origins_cannot_open_the_command_socket(self):
        # "null" 은 외부 사이트의 sandbox iframe 이 보내는 값이다.
        for origin in ("http://attacker.example", "null"):
            with self.subTest(origin=origin), self.assertRaisesRegex(ConnectionError, "403"):
                support.WsClient(self.live.ws, origin=origin).close()
        support.WsClient(self.live.ws, origin=self.live.http.rstrip("/")).close()

    def test_order_estop_reset_hold_resume_over_websocket(self):
        self.assertFalse(self.until("safety_state")["estop_latched"])
        ack = self.request("create_order", item_color="BLUE", priority=1, pack_mode="RULE")
        self.assertTrue(ack["accepted"], ack)
        order_id = re.search(r"ORD-[\w-]+", ack["message"]).group()
        robot = lambda m: m["robots"][0]
        self.until("telemetry_tick", lambda m: robot(m)["state"] == "NAV_TO_BAY")

        self.assertTrue(self.request("trigger_estop", operator_id="op_test", reason="e2e")["accepted"])
        self.until("safety_state", lambda m: m["estop_latched"] and m["resume_required"])
        self.until("telemetry_tick", lambda m: robot(m)["state"] == "ESTOP_LATCHED")
        self.assertFalse(self.request("resume_operation", operator_id="op_test")["accepted"])
        self.assertFalse(self.request("reset_estop", operator_id="op_test", confirm_clear=False,
                                      reason="x")["accepted"])

        self.assertTrue(self.request("reset_estop", operator_id="op_test", confirm_clear=True,
                                     reason="clear")["accepted"])
        self.until("safety_state", lambda m: not m["estop_latched"] and m["resume_required"])
        held = self.until("telemetry_tick", lambda m: robot(m)["state"] == "RECOVERING")
        for _ in range(6):  # 5Hz 로 약 1.2초
            now = self.until("telemetry_tick")
        self.assertEqual((robot(now)["state"], robot(now)["pose"]), ("RECOVERING", robot(held)["pose"]))
        self.assertEqual(now["arms"], held["arms"])
        self.assertNotEqual(now["conveyor"]["state"], "RUNNING")

        self.assertTrue(self.request("resume_operation", operator_id="op_test")["accepted"])
        self.until("safety_state", lambda m: not m["resume_required"])
        done = self.until("telemetry_tick", timeout=90.0, predicate=lambda m: any(
            o["order_id"] == order_id and o["state"] == "COMPLETED" for o in m["orders"]))
        self.assertEqual(done["kpi"]["orders_completed"], 1)


class GatewayInputHardeningTest(FmsWebSocketCase):
    """P1-3: 잘못된 명령·프레임이 안전 래치를 풀거나 서버를 멈추지 않아야 한다."""

    def assertStillServing(self):
        other = support.WsClient(self.live.ws)
        self.addCleanup(other.close)
        self.assertEqual(other.recv()["type"], "safety_state")

    def recover(self):
        self.assertTrue(self.request("reset_estop", operator_id="op_test", confirm_clear=True, reason="ok")["accepted"])
        self.assertTrue(self.request("resume_operation", operator_id="op_test")["accepted"])

    def test_reset_requires_boolean_true_confirmation(self):
        self.assertTrue(self.request("trigger_estop", operator_id="op_test", reason="t")["accepted"])
        for value in ("false", "0", [0], 1, "true", {"a": 1}, None):
            with self.subTest(confirm_clear=value):
                ack = self.request("reset_estop", operator_id="op_test", confirm_clear=value, reason="x")
                self.assertFalse(ack["accepted"], ack)
                self.assertTrue(self.live.sim.safety.estop_latched)
                self.assertTrue(self.until("safety_state")["estop_latched"])
        ack = self.request("reset_estop", operator_id="op_test", confirm_clear=True, reason="ok")
        self.assertTrue(ack["accepted"], ack)
        self.assertFalse(self.live.sim.safety.estop_latched)
        self.assertTrue(self.live.sim.safety.resume_required)

    def test_blank_operator_or_reason_still_latches_estop(self):
        cases = ({"operator_id": "op_test", "reason": ""}, {"operator_id": "   ", "reason": "stop"},
                 {"operator_id": "   ", "reason": ""}, {"operator_id": "", "reason": "   "})
        for body in cases:
            with self.subTest(**body):
                ack = self.request("trigger_estop", **body)
                self.assertTrue(ack["accepted"], ack)
                self.assertTrue(self.live.sim.safety.estop_latched)
                self.until("safety_state", lambda m: m["estop_latched"])
                self.recover()  # 같은 연결이 계속 살아 있다

    def test_non_object_json_gets_error_ack_and_connection_survives(self):
        for raw in (b"[]", b"123", b'"hello"', b"null"):
            with self.subTest(raw=raw):
                self.client.send_frame(support.OP_TEXT, raw)
                ack = self.until("command_ack", timeout=5.0)
                self.assertFalse(ack["accepted"], ack)
                self.assertNotEqual(ack["error_code"], 0)
        self.assertTrue(self.request("create_order", item_color="RED", priority=1, pack_mode="RULE")["accepted"])

    def estop_bytes(self, padding=0):
        return json.dumps({"schema_version": "1.1", "type": "trigger_estop", "request_id": "bad",
                           "timestamp_ms": 0, "operator_id": "op_test", "reason": "x" + "y" * padding}).encode()

    def test_unmasked_client_frame_is_closed_with_1002(self):
        self.client.send_bytes(support.frame(support.OP_TEXT, self.estop_bytes(), masked=False))
        self.assertEqual(self.client.close_code(), 1002)
        self.assertFalse(self.live.sim.safety.estop_latched, "거부한 프레임의 명령을 실행하면 안 된다")
        self.assertStillServing()

    def test_oversized_frames_are_rejected_without_executing(self):
        huge_header = bytes([0x81, 0xFF]) + (1 << 40).to_bytes(8, "big") + b"\0\0\0\0"  # 본문 없이 길이만 선언
        for name, data in (("70KB", support.frame(support.OP_TEXT, self.estop_bytes(70_000), masked=True)),
                           ("declared_1TB", huge_header)):
            with self.subTest(name=name):
                client = support.WsClient(self.live.ws)
                self.addCleanup(client.close)
                try:
                    client.send_bytes(data)
                except OSError:
                    pass  # 서버가 본문을 다 받기 전에 끊을 수 있다
                self.assertIn(client.close_code(), (1009, 1002, None))
                self.assertFalse(self.live.sim.safety.estop_latched)
                self.assertStillServing()

    def test_ping_between_fragments_is_answered_and_message_is_assembled(self):
        message = json.dumps({"schema_version": "1.1", "type": "trigger_estop", "request_id": "frag",
                              "timestamp_ms": 0, "operator_id": "op_test", "reason": "fragmented"}).encode()
        self.client.send_frame(support.OP_TEXT, message[:20], fin=False)
        self.client.send_frame(support.OP_PING, b"mid-fragment")
        deadline = time.monotonic() + 5
        while True:  # 마지막 조각을 보내기 전에 PONG 이 와야 한다
            opcode, payload = self.client.reader.next(max(0.001, deadline - time.monotonic()))
            if opcode == support.OP_PONG:
                break
        self.assertEqual(payload, b"mid-fragment")
        self.assertFalse(self.live.sim.safety.estop_latched)
        self.client.send_frame(0x0, message[20:50], fin=False)
        self.client.send_frame(support.OP_PING, b"again")
        self.client.send_frame(0x0, message[50:])
        ack = self.until("command_ack", lambda m: m["request_id"] == "frag", timeout=5.0)
        self.assertTrue(ack["accepted"], ack)
        self.assertTrue(self.live.sim.safety.estop_latched)

    def test_stalled_client_does_not_block_simulation_or_other_clients(self):
        stalled = support.WsClient(self.live.ws, rcvbuf=2048)  # 접속만 하고 읽지 않는다
        self.addCleanup(stalled.sock.close)
        started = self.live.sim.sim_time
        # 모르는 명령도 ack + 전체 방송을 일으키므로 읽지 않는 쪽의 송신 버퍼가 빨리 찬다.
        for _ in range(600):
            self.request("noop")
        flooded = self.live.sim.sim_time
        self.assertGreater(flooded, started)
        deadline = time.monotonic() + 8
        while self.live.sim.sim_time < flooded + 2.0 and time.monotonic() < deadline:
            self.until("telemetry_tick", timeout=3.0)  # 3초 넘게 끊기면 실패
        self.assertGreaterEqual(self.live.sim.sim_time, flooded + 2.0, "시뮬레이터 루프가 멈춤")


class GatewayPathTraversalTest(stage0.TempDirCase):
    """P1-2: 이름이 dashboard 로 시작하는 형제 폴더를 포함해 루트 밖 파일은 주지 않는다."""

    def get(self, port, target):
        with socket.create_connection(("127.0.0.1", port), timeout=5) as sock:
            sock.sendall(f"GET {target} HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n".encode("latin-1"))
            data = b""
            while chunk := sock.recv(65536):
                data += chunk
        head, _, body = data.partition(b"\r\n\r\n")
        return int(head.split()[1]), body

    def test_requests_outside_the_dashboard_root_are_blocked(self):
        for relative, content in (("dashboard/index.html", "<p>ok</p>"),
                                  ("dashboard_secret/secret.txt", "TOP-SECRET"),
                                  ("ros2_ws/src/code.py", "TOP-SECRET")):
            path = self.tmp / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="utf-8")
        live = LiveGateway(self.tmp, dashboard_dir=self.tmp / "dashboard")
        self.addCleanup(live.close)
        port = live.gateway.actual_http_port
        self.assertEqual(self.get(port, "/index.html"), (200, b"<p>ok</p>"))
        absolute = (self.tmp / "dashboard_secret" / "secret.txt").as_posix()
        for target in ("/../dashboard_secret/secret.txt", "/..\\dashboard_secret\\secret.txt",
                       "/../ros2_ws/src/code.py", "/..\\ros2_ws\\src\\code.py",
                       "/js/../../dashboard_secret/secret.txt", "/%2e%2e/dashboard_secret/secret.txt",
                       "/" + absolute, "//" + absolute):
            with self.subTest(target=target):
                status, body = self.get(port, target)
                self.assertIn(status, (403, 404))
                self.assertNotIn(b"TOP-SECRET", body)


class FmsBrowserTest(BrowserCase):
    def test_live_console_renders_3d_and_drives_estop_cycle_without_errors(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        live = LiveGateway(Path(temp.name))
        self.addCleanup(live.close)
        self.addCleanup(lambda: self.browser.goto("about:blank"))
        browser = self.browser
        self.open(live.page)
        browser.wait("PRJ.app.mode === 'live' && PRJ.app.telemetry.robots.length === 3 && !!PRJ.app.safety")
        browser.wait("document.getElementById('mode-badge').textContent === 'LIVE 연결됨'")
        self.assertEqual(browser.eval("PRJ.app.view.kind"), "webgl")

        browser.eval("document.getElementById('btn-order').click()")
        browser.wait("PRJ.app.arms.omx_pick && PRJ.app.arms.omx_pick.source === 'server' && "
                     "Math.abs(PRJ.app.view.armPose('omx_pick').joint_positions[0]) > 0.3", timeout=60)

        browser.eval("document.getElementById('btn-estop').click()")
        browser.wait("document.getElementById('estop-banner').textContent.includes('ESTOP_LATCHED')")
        browser.eval("document.getElementById('confirm-clear').checked = true;"
                     "document.getElementById('reset-form').requestSubmit()")
        browser.wait("!document.getElementById('btn-resume').hidden && "
                     "document.getElementById('estop-banner').textContent.includes('자동 기동 차단')")
        browser.eval("document.getElementById('btn-resume').click()")
        browser.wait("document.getElementById('estop-banner').hidden")
        browser.wait("PRJ.app.telemetry.conveyor.state === 'RUNNING' && "
                     "PRJ.app.view.conveyorVisual().parcelX !== null", timeout=90)
        browser.wait("PRJ.app.telemetry.kpi.orders_completed === 1", timeout=60)
        self.assertNoConsoleErrors()


if __name__ == "__main__":
    unittest.main()
