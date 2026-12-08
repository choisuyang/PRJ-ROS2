"""0단계 단위·경계값·계약 테스트. 실행: ``python -m unittest discover -s tests -v``

대시보드 항목은 node 없이 가능한 정적 검사다. JavaScript 동작 자체는 여기서 실행하지 않는다.
"""

from __future__ import annotations

import base64
import dataclasses
import importlib
import itertools
import json
import math
import re
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools import camera_drift_check as drift  # noqa: E402
from tools import mcap_to_lerobot as m2l  # noqa: E402
from tools import sanity_check as sanity  # noqa: E402

DASHBOARD = ROOT / "dashboard"
MIRROR_PARENT = ROOT / "ros2_ws" / "src" / "prj_ros2_interfaces"
PERIOD = sanity.PERIOD_NS
BASE_NS = 1_796_646_700_000_000_000
STREAMS = tuple(m2l.STREAM_TOPICS)
JPEG = base64.b64encode(b"\xff\xd8demo-frame\xff\xd9").decode("ascii")


def episode_meta(number=1, attempt=1, **overrides):
    meta = {
        "order_id": f"ORD-{number:03d}", "episode_id": f"EP-{number:03d}-A{attempt}",
        "robot_id": "tb3_1", "bay_id": "PACK_A", "attempt": attempt, "success": True,
        "success_source": "conveyor_entry_sensor", "policy_version": "rule-0.1",
        "git_commit": "8c009a8", "env": "mujoco",
    }
    meta.update(overrides)
    return meta


def payload(stream, tick, teleop, episode_id="EP-001-A1"):
    if stream == "joint_states":
        return {
            "name": ["joint1", "joint2", "joint3", "joint4", "gripper"],
            "position": [0.01 * tick] * 5, "velocity": [0.2] * 5, "effort": [0.4, 0.5, 0.3, 0.2, 0.1],
        }
    if stream == "action":
        return {
            "stamp": {"sec": 1, "nanosec": 0}, "episode_id": episode_id,
            "position": [0.01 * tick + 0.01] * 4 + [0.035],  # [4] 는 그리퍼 폭 0.000~0.060 m
            "source": "TELEOP" if teleop else "ACT", "is_human_intervention": teleop,
        }
    return {"format": "jpeg", "data": JPEG}


def write_episode(writer, start_ns, meta, frames=100, *, end_event="END", skew=None,
                  drop=(), mutate=None, teleop_ticks=()):
    """합성 에피소드 하나를 쓰고 다음 에피소드를 시작할 수 있는 시각을 돌려준다.

    skew: {(stream, tick): ns}, drop: {(stream, tick)}, mutate(stream, tick, data)
    """
    skew = skew or {}
    writer.write(m2l.TOPIC_EVENT, start_ns - 1_000_000, {**meta, "event_type": "START"})
    last = start_ns
    for tick in range(frames):
        for stream in STREAMS:
            if (stream, tick) in drop:
                continue
            stamp = start_ns + tick * PERIOD + skew.get((stream, tick), 0)
            data = payload(stream, tick, tick in teleop_ticks, meta.get("episode_id"))
            if mutate:
                mutate(stream, tick, data)
            writer.write(m2l.STREAM_TOPICS[stream], stamp, data, sequence=tick)
            last = max(last, stamp)
    if end_event:
        writer.write(m2l.TOPIC_EVENT, last + 1_000_000, {**meta, "event_type": end_event})
    return last + 20 * PERIOD


class TempDirCase(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.tmp = Path(temp.name)

    def record(self, *episodes, tick_sequence=True, name="bag.mcap"):
        """episodes: write_episode 에 넘길 kwargs dict 목록."""
        path = self.tmp / name
        with m2l.McapWriter(path, tick_sequence=tick_sequence) as writer:
            at = BASE_NS
            for number, kwargs in enumerate(episodes, start=1):
                kwargs = dict(kwargs)
                meta = kwargs.pop("meta", episode_meta(number))
                at = write_episode(writer, at, meta, **kwargs)
        return path

    def check_one(self, tick_sequence=True, **kwargs):
        path = self.record(kwargs, tick_sequence=tick_sequence)
        episodes, _ = m2l.split_episodes(m2l.read_mcap(path))
        (report,) = sanity.check_episodes(episodes)
        return report


class McapContainerTest(TempDirCase):
    def test_magic_and_round_trip(self):
        path = self.record({"frames": 3})
        blob = path.read_bytes()
        self.assertTrue(blob.startswith(b"\x89MCAP0\r\n"))
        self.assertTrue(blob.endswith(b"\x89MCAP0\r\n"))
        messages = m2l.read_mcap(path)
        self.assertEqual(len(messages), 2 + 3 * 4)
        self.assertEqual(messages[1].sequence, 0)
        self.assertTrue(messages[1].tick_sequence)

    def test_truncated_file_is_rejected(self):
        path = self.record({"frames": 3})
        path.write_bytes(path.read_bytes()[:-20])
        with self.assertRaises(m2l.McapError):
            m2l.read_mcap(path)

    def test_cdr_encoding_is_refused_not_misread(self):
        path = self.record({"frames": 1})
        path.write_bytes(path.read_bytes().replace(b"\x04\x00\x00\x00json", b"\x04\x00\x00\x00cdr1"))
        with self.assertRaisesRegex(m2l.McapError, "인코딩"):
            m2l.read_mcap(path)


class SplitTest(TempDirCase):
    def test_boundary_frames_are_kept_and_episodes_separated(self):
        path = self.record({"frames": 40}, {"frames": 60})
        episodes, warnings = m2l.split_episodes(m2l.read_mcap(path))
        self.assertEqual(warnings, [])
        self.assertEqual([len(e.streams["action"]) for e in episodes], [40, 60])
        self.assertEqual([e.status for e in episodes], ["END", "END"])

    def test_missing_end_becomes_abort(self):
        path = self.record({"frames": 10, "end_event": None}, {"frames": 10})
        episodes, _ = m2l.split_episodes(m2l.read_mcap(path))
        self.assertEqual([e.status for e in episodes], ["ABORT", "END"])
        self.assertEqual(len(episodes[0].streams["action"]), 10)


class ConversionTest(TempDirCase):
    def test_normal_episodes_pass_and_convert(self):
        path = self.record(
            {"frames": 100, "meta": episode_meta(1)},
            {"frames": 80, "meta": episode_meta(1, attempt=2)},
        )
        out = self.tmp / "dataset"
        summary = m2l.convert(path, out)
        self.assertEqual((summary["promoted"], summary["rejected"]), (2, 0), summary["rejections"])

        info = json.loads((out / "meta" / "info.json").read_text(encoding="utf-8"))
        self.assertEqual((info["fps"], info["total_episodes"], info["total_frames"]), (20, 2, 180))
        rows = [json.loads(line) for line in
                (out / "meta" / "episodes.jsonl").read_text(encoding="utf-8").splitlines()]
        self.assertEqual([(r["order_id"], r["attempt"]) for r in rows],
                         [("ORD-001", 1), ("ORD-001", 2)])
        for key in ("episode_id", "robot_id", "bay_id", "success_source", "policy_version",
                    "git_commit", "env"):
            self.assertTrue(rows[0][key], key)

        with np.load(out / "data" / "chunk-000" / "episode_000001.npz") as data:
            self.assertEqual(data["observation.state"].shape, (80, 5))
            for key in ("observation.velocity", "observation.effort", "action"):
                self.assertEqual(data[key].shape, (80, 5), key)
                self.assertTrue(np.isfinite(data[key]).all(), key)
            self.assertEqual(int(data["index"][0]), 100)
            offsets = data["observation.images.wrist.offsets"]
            first = data["observation.images.wrist.data"][offsets[0]:offsets[1]].tobytes()
            self.assertEqual(first, base64.b64decode(JPEG))
        self.assertTrue((out / "data" / "chunk-000" / "episode_000001.json").exists())

    def test_abort_is_excluded_from_training_set(self):
        path = self.record({"frames": 50, "end_event": "ABORT"}, {"frames": 50})
        summary = m2l.convert(path, self.tmp / "dataset")
        self.assertEqual((summary["promoted"], summary["rejected"]), (1, 1))
        self.assertIn("ABORT", " ".join(summary["rejections"][0]["reasons"]))
        self.assertEqual(len(list((self.tmp / "dataset" / "data").rglob("*.npz"))), 1)

    def test_refuses_to_overwrite_existing_dataset(self):
        path = self.record({"frames": 20})
        m2l.convert(path, self.tmp / "dataset")
        with self.assertRaises(FileExistsError):
            m2l.convert(path, self.tmp / "dataset")

    def test_human_intervention_mask_is_preserved(self):
        path = self.record({"frames": 60, "teleop_ticks": range(20, 35)})
        m2l.convert(path, self.tmp / "dataset")
        with np.load(self.tmp / "dataset" / "data" / "chunk-000" / "episode_000000.npz") as data:
            self.assertEqual(np.flatnonzero(data["is_human_intervention"]).tolist(),
                             list(range(20, 35)))


class SanityBoundaryTest(TempDirCase):
    def assertRejected(self, report, keyword):
        self.assertFalse(report.passed)
        self.assertIn(keyword, " / ".join(report.errors))

    def test_skew_boundary(self):
        ok = self.check_one(skew={("image_wrist", 50): 25_000_000})
        self.assertTrue(ok.passed, ok.errors)
        self.assertEqual(ok.metrics["max_skew_ms"], 25.0)
        self.assertRejected(self.check_one(skew={("image_wrist", 50): 25_100_000}), "스큐")
        self.assertRejected(self.check_one(skew={("joint_states", 50): -30_000_000}), "스큐")

    def test_drop_rate_boundary(self):
        ok = self.check_one(drop={("image_fixed", 40)})
        self.assertTrue(ok.passed, ok.errors)
        self.assertAlmostEqual(ok.metrics["drop_rate"], 0.01)
        self.assertRejected(
            self.check_one(drop={("image_fixed", 40), ("image_fixed", 41)}), "드롭률")

    def test_frames_lost_at_episode_head_and_tail_are_counted(self):
        for ticks in ((0, 1), (98, 99)):
            with self.subTest(ticks=ticks):
                drop = {(s, t) for s in STREAMS for t in ticks}
                path = self.record({"drop": drop, "end_event": None})
                # END 는 원래 녹화 종료 시각에 찍어 꼬리 손실이 드러나게 한다.
                messages = m2l.read_mcap(path)
                messages.append(m2l.Message(
                    m2l.TOPIC_EVENT, 0, BASE_NS + 99 * PERIOD + 1_000_000,
                    BASE_NS + 99 * PERIOD + 1_000_000, {**episode_meta(), "event_type": "END"}))
                (episode,), _ = m2l.split_episodes(messages)
                self.assertRejected(sanity.check_episode(episode), "드롭률")

    def test_timestamp_only_source_without_tick_sequence(self):
        ok = self.check_one(tick_sequence=False)
        self.assertTrue(ok.passed, ok.errors)
        self.assertRejected(
            self.check_one(tick_sequence=False, skew={("action", 50): 30_000_000}), "스큐")
        self.assertRejected(
            self.check_one(tick_sequence=False,
                           drop={("image_wrist", 10), ("image_wrist", 60)}), "드롭률")

    def test_slow_recorder_is_rejected(self):
        slow = {(s, t): t * 10_000_000 for s in STREAMS for t in range(100)}  # 60ms 주기
        self.assertFalse(self.check_one(tick_sequence=False, skew=slow).passed)

    def test_effort_missing_empty_zero_nan(self):
        def effort(value, only_tick=None):
            def mutate(stream, tick, data):
                if stream == "joint_states" and only_tick in (None, tick):
                    if value is None:
                        data.pop("effort")
                    else:
                        data["effort"] = value
            return mutate

        cases = {
            "missing": effort(None, 5),
            "empty": effort([], 5),
            "short": effort([0.1], 5),
            "nan": effort([math.nan] * 5, 5),
            "all_zero": effort([0.0] * 5),
        }
        for name, mutate in cases.items():
            with self.subTest(name=name):
                self.assertRejected(self.check_one(mutate=mutate), "effort")
        self.assertTrue(self.check_one(mutate=effort([0.0] * 5, 5)).passed)

    def test_order_episode_traceability(self):
        for key in ("order_id", "episode_id", "robot_id", "bay_id"):
            with self.subTest(key=key):
                self.assertRejected(self.check_one(meta=episode_meta(**{key: ""})), key)
        self.assertRejected(self.check_one(meta=episode_meta(attempt=0)), "attempt")
        self.assertRejected(self.check_one(meta=episode_meta(env="gazebo")), "env")

    def test_end_event_with_different_order_id(self):
        path = self.record({"end_event": None})
        messages = m2l.read_mcap(path)
        stamp = BASE_NS + 99 * PERIOD + 1_000_000
        messages.append(m2l.Message(
            m2l.TOPIC_EVENT, 0, stamp, stamp, {**episode_meta(2), "event_type": "END"}))
        (episode,), _ = m2l.split_episodes(messages)
        self.assertRejected(sanity.check_episode(episode), "order_id")

    def test_duplicate_episode_id_and_attempt(self):
        path = self.record({"meta": episode_meta(1)}, {"meta": episode_meta(1)})
        episodes, _ = m2l.split_episodes(m2l.read_mcap(path))
        first, second = sanity.check_episodes(episodes)
        self.assertTrue(first.passed, first.errors)
        self.assertRejected(second, "중복")

    def test_intervention_flag_consistency(self):
        def lie(stream, tick, data):
            if stream == "action" and tick == 7:
                data["is_human_intervention"] = True  # source 는 ACT

        def missing(stream, tick, data):
            if stream == "action" and tick == 7:
                del data["is_human_intervention"]

        self.assertRejected(self.check_one(mutate=lie), "불일치")
        self.assertRejected(self.check_one(mutate=missing), "누락")
        report = self.check_one(teleop_ticks=range(10, 20))
        self.assertEqual(report.metrics["intervention_frames"], 10)


class SuccessGateTest(TempDirCase):
    def end_with(self, **end_overrides):
        """START 는 정상, END 의 필드만 바꾼 에피소드. 값 None 은 필드 삭제."""
        path = self.record({"frames": 20, "end_event": None})
        messages = m2l.read_mcap(path)
        end = {**episode_meta(), "event_type": "END", **end_overrides}
        end = {k: v for k, v in end.items() if v is not None}
        stamp = BASE_NS + 19 * PERIOD + 1_000_000
        messages.append(m2l.Message(m2l.TOPIC_EVENT, 0, stamp, stamp, end))
        (episode,), _ = m2l.split_episodes(messages)
        return episode

    def test_only_explicit_true_is_promoted(self):
        self.assertTrue(sanity.check_episode(self.end_with()).ok)
        for value in (False, None, 1, "true"):
            with self.subTest(success=value):
                report = sanity.check_episode(self.end_with(success=value))
                self.assertFalse(report.ok)
                self.assertIn("episode_unsuccessful", report.errors)

    def test_debug_override_is_opt_in(self):
        episode = self.end_with(success=False)
        self.assertTrue(sanity.check_episode(episode, allow_unsuccessful=True).ok)

    def test_failed_episode_is_listed_in_rejected_jsonl(self):
        path = self.record({"meta": episode_meta(1, success=False)}, {"meta": episode_meta(2)})
        out = self.tmp / "dataset"
        summary = m2l.convert(path, out)
        self.assertEqual((summary["promoted"], summary["rejected"]), (1, 1))
        (row,) = (out / "meta" / "rejected.jsonl").read_text(encoding="utf-8").splitlines()
        self.assertIn("episode_unsuccessful", json.loads(row)["reasons"])
        debug = m2l.convert(path, self.tmp / "debug", allow_unsuccessful=True)
        self.assertEqual(debug["promoted"], 2)

    def test_start_end_metadata_must_match(self):
        for key, value in (("order_id", "ORD-999"), ("robot_id", "tb3_2"), ("attempt", 2),
                           ("bay_id", "PICK_A"), ("env", "real")):
            with self.subTest(key=key):
                report = sanity.check_episode(self.end_with(**{key: value}))
                self.assertFalse(report.ok)
                self.assertIn(f"의 {key}=", " / ".join(report.errors))


class RobustnessTest(TempDirCase):
    def test_minimum_three_frames(self):
        self.assertTrue(self.check_one(frames=3).ok)
        for frames in (0, 1, 2):
            with self.subTest(frames=frames):
                report = self.check_one(frames=frames)
                self.assertIn("< 3개", " / ".join(report.errors))

    def test_joint_arrays_must_have_five_values(self):
        for stream, key in (("joint_states", "position"), ("joint_states", "velocity"),
                            ("joint_states", "effort"), ("action", "position")):
            for width in (4, 6):
                with self.subTest(stream=stream, key=key, width=width):
                    def mutate(s, tick, data, stream=stream, key=key, width=width):
                        if s == stream:
                            data[key] = [0.1] * width
                    self.assertFalse(self.check_one(frames=10, mutate=mutate).ok)

    def test_bool_values_are_not_numbers(self):
        for stream, key in (("joint_states", "effort"), ("action", "position")):
            with self.subTest(key=key):
                def mutate(s, tick, data, stream=stream, key=key):
                    if s == stream and tick == 3:
                        data[key] = [True, 0.2, 0.3, 0.4, 0.5]
                self.assertFalse(self.check_one(frames=10, mutate=mutate).ok)

    def test_wrong_types_do_not_crash(self):
        junk = (7, "abc", {"a": 1}, None, [[1]] * 5)
        for key in ("position", "velocity", "effort"):
            for value in junk:
                with self.subTest(key=key, value=value):
                    def mutate(s, tick, data, key=key, value=value):
                        if s in ("joint_states", "action") and tick == 3:
                            data[key] = value
                    self.assertFalse(self.check_one(frames=10, mutate=mutate).ok)

    def test_broken_base64_rejects_only_that_episode(self):
        def broken(stream, tick, data):
            if stream == "image_wrist" and tick == 3:
                data["data"] = "!!not-base64!!"

        path = self.record({"mutate": broken}, {})
        summary = m2l.convert(path, self.tmp / "dataset")
        self.assertEqual((summary["promoted"], summary["rejected"]), (1, 1))
        self.assertIn("base64", " ".join(summary["rejections"][0]["reasons"]))

    def test_non_dict_and_invalid_json_payloads(self):
        for name, raw in (("list", b"[1,2,3]"), ("number", b"5"), ("garbage", b"{oops")):
            with self.subTest(name=name):
                path = self.tmp / f"{name}.mcap"
                with m2l.McapWriter(path) as writer:
                    at = write_episode(writer, BASE_NS, episode_meta(1), frames=20, end_event=None)
                    writer.write_raw(m2l.TOPIC_JOINTS, BASE_NS + 5 * PERIOD, raw, sequence=5)
                    writer.write(m2l.TOPIC_EVENT, BASE_NS + 19 * PERIOD + 1_000_000,
                                 {**episode_meta(1), "event_type": "END"})
                    write_episode(writer, at, episode_meta(2), frames=20)
                summary = m2l.convert(path, self.tmp / f"ds-{name}")
                self.assertEqual((summary["promoted"], summary["rejected"]), (1, 1))

    def test_corrupt_end_event_never_promotes(self):
        path = self.tmp / "badevent.mcap"
        with m2l.McapWriter(path) as writer:
            write_episode(writer, BASE_NS, episode_meta(), frames=20, end_event=None)
            writer.write_raw(m2l.TOPIC_EVENT, BASE_NS + 19 * PERIOD + 1_000_000, b"[]")
        summary = m2l.convert(path, self.tmp / "dataset")
        self.assertEqual((summary["promoted"], summary["rejected"]), (0, 1))
        self.assertTrue(summary["warnings"])

    def test_unhashable_metadata_does_not_crash(self):
        meta = episode_meta()
        meta.update(order_id=["x"], task_prompt={"a": 1})
        self.assertIsInstance(self.check_one(meta=meta, frames=5), sanity.SanityReport)
        path = self.record({"meta": episode_meta(task_prompt={"a": 1}), "frames": 5}, name="t.mcap")
        self.assertEqual(m2l.convert(path, self.tmp / "dataset")["promoted"], 1)


class ActionSchemaTest(TempDirCase):
    def run_schema(self, schema, strip_episode_id=False, source=None):
        path = self.tmp / "schema.mcap"
        names = {m2l.TOPIC_ACTION: schema} if schema else None
        meta = episode_meta()
        with m2l.McapWriter(path, schema_names=names) as writer:
            def mutate(stream, tick, data):
                if stream == "action":
                    if strip_episode_id:
                        del data["episode_id"]
                    if source is not None:
                        data["source"] = source
            write_episode(writer, BASE_NS, meta, frames=10, mutate=mutate)
        messages = m2l.read_mcap(path)
        (episode,), _ = m2l.split_episodes(messages)
        return messages, sanity.check_episode(episode)

    def test_default_schema_is_arm_action_target(self):
        messages, report = self.run_schema(None)
        schemas = {m.schema for m in messages if m.topic == m2l.TOPIC_ACTION}
        self.assertEqual(schemas, {"prj_ros2_interfaces/msg/ArmActionTarget"})
        self.assertTrue(report.ok, report.errors)

    def test_legacy_schema_is_still_accepted(self):
        _, report = self.run_schema("prj_ros2/ActionTarget", strip_episode_id=True)
        self.assertTrue(report.ok, report.errors)

    def test_new_schema_requires_episode_id_and_unknown_schema_is_rejected(self):
        self.assertFalse(self.run_schema(None, strip_episode_id=True)[1].ok)
        self.assertFalse(self.run_schema("other/msg/Action")[1].ok)

    def test_integer_skill_mode_source(self):
        self.assertTrue(self.run_schema(None, source=2)[1].ok)  # ACT
        self.assertFalse(self.run_schema(None, source=1)[1].ok)  # TELEOP 인데 flag False


class CameraDriftTest(unittest.TestCase):
    reference = drift.MarkerPose(90, (0.05, -0.02, 0.60), (math.pi, 0.0, 0.0))

    def moved(self, centimetres=0.0, degrees=0.0):
        x, y, z = self.reference.tvec
        # 기준 자세에 카메라 광축 둘레 회전을 합성한다.
        angle = math.radians(degrees)
        turned = np.array([[math.cos(angle), -math.sin(angle), 0],
                           [math.sin(angle), math.cos(angle), 0], [0, 0, 1]])
        matrix = turned @ drift.rotation_matrix(self.reference.rvec)
        # Rz(angle)·Rx(pi) 는 축 (cos a/2, sin a/2, 0) 둘레 180° 회전이다.
        rvec = (math.pi * math.cos(angle / 2), math.pi * math.sin(angle / 2), 0.0)
        np.testing.assert_allclose(drift.rotation_matrix(rvec), matrix, atol=1e-9)
        return drift.MarkerPose(90, (x + centimetres / 100, y, z), rvec)

    def test_pass_and_fail_cases(self):
        self.assertTrue(drift.check_drift(self.reference, self.moved(1.2, 1.0)).ok)
        failed = drift.check_drift(self.reference, self.moved(1.8, 2.5))
        self.assertFalse(failed.ok)
        self.assertEqual(len(failed.reasons), 2)
        self.assertAlmostEqual(failed.translation_drift_m, 0.018)
        self.assertAlmostEqual(failed.rotation_drift_deg, 2.5, places=6)

    def test_limits_are_inclusive(self):
        self.assertTrue(drift.check_drift(self.reference, self.moved(1.49, 0)).ok)
        self.assertTrue(drift.check_drift(self.reference, self.moved(0, 1.99)).ok)
        self.assertFalse(drift.check_drift(self.reference, self.moved(1.5, 0)).ok)
        self.assertFalse(drift.check_drift(self.reference, self.moved(0, 2.0)).ok)
        # 부동소수 오차가 어느 방향이든 정확히 1.5cm 는 차단
        for base in (0.0, 0.05, 0.1, -0.3, 1.0):
            reference = dataclasses.replace(self.reference, tvec=(base, 0.0, 0.6))
            current = dataclasses.replace(self.reference, tvec=(base + 0.015, 0.0, 0.6))
            self.assertFalse(drift.check_drift(reference, current).ok, base)

    def test_fail_safe_inputs(self):
        cases = [None, dataclasses.replace(self.reference, marker_id=21)]
        for tvec in ((math.nan, 0, 0), (0, 0), (0, 0, 0, 0), "abc", None, 5, ((0, 0), 0, 0)):
            cases.append(dataclasses.replace(self.reference, tvec=tvec))
        for current in cases:
            with self.subTest(current=current):
                self.assertFalse(drift.check_drift(self.reference, current).ok)
        bad_reference = dataclasses.replace(self.reference, rvec=(0, 0))
        self.assertFalse(drift.check_drift(bad_reference, self.reference).ok)


FAULT_CODES = [
    "M1_ESTOP_TRIGGER", "M2_HEARTBEAT_TIMEOUT", "M3_ARUCO_OCCLUSION", "M4_CONVEYOR_JAM",
    "M5_PACK_CONSECUTIVE_FAIL", "M6_WAIT_CLEAR_OCCUPIED",
    "E1_BAY_CONTENTION", "E2_TRANSIT_CARGO_DROP", "E3_PICK_EMPTY_TRAY", "E4_FMS_RESTART_RESYNC",
    "E5_LOW_SOC_CHAIN_BLOCK", "E6_CONVEYOR_ENTRY_FLICKER", "E7_WAIT_CLEAR_AGING_DEADLOCK",
    "E8_CAMERA_POSE_DRIFT", "E9_HIL_INTERVENTION_MASK",
    "E10_ARUCO_BLIND_LOW_LIGHT", "E11_WIFI_JITTER_DELAY", "E12_ADJACENT_BAY_ARM_MOTION",
]


def rectangle(cx, cy, heading, length, width):
    c, s = math.cos(heading), math.sin(heading)
    return [(cx + dx * c - dy * s, cy + dx * s + dy * c)
            for dx, dy in ((length / 2, width / 2), (length / 2, -width / 2),
                           (-length / 2, -width / 2), (-length / 2, width / 2))]


def separation(a, b):
    """볼록 다각형의 분리축 간격(m). 음수면 겹침."""
    best = -math.inf
    for polygon in (a, b):
        for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
            length = math.hypot(x2 - x1, y2 - y1)
            nx, ny = (y2 - y1) / length, (x1 - x2) / length
            pa = [x * nx + y * ny for x, y in a]
            pb = [x * nx + y * ny for x, y in b]
            best = max(best, min(pb) - max(pa), min(pa) - max(pb))
    return best


class PickGeometryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g = marked_json("warehouse3d.js", "GEOMETRY")

    def docked_pair(self, angle_deg):
        reach = self.g["pick_tray_radius_m"] + self.g["tray_offset_m"]
        pair = []
        for side in (-1, 1):
            angle = math.radians(angle_deg)
            pair.append(rectangle(side * reach * math.sin(angle), -reach * math.cos(angle),
                                  math.radians(90 + side * angle_deg),
                                  self.g["robot_length_m"], self.g["robot_width_m"]))
        return pair

    def test_frozen_dimensions(self):
        self.assertEqual(
            (self.g["robot_length_m"], self.g["robot_width_m"], self.g["tray_offset_m"],
             self.g["pick_tray_radius_m"], self.g["pick_angle_deg"]),
            (0.281, 0.306, 0.08, 0.27, 52.5))
        self.assertAlmostEqual(self.g["pick_tray_radius_m"] + self.g["tray_offset_m"], 0.35)
        self.assertEqual(self.g["safe_pose_rad"], [0.0, -1.05, 0.35, 0.70])

    def test_two_docked_waffles_do_not_collide(self):
        gap = separation(*self.docked_pair(self.g["pick_angle_deg"]))
        # 두 대 모두 도킹 허용오차 1.5cm 만큼 안쪽으로 어긋나도 여유가 남아야 한다.
        self.assertGreater(gap, 2 * 0.015 + 0.05, f"간격 {gap:.3f} m")

    def test_check_detects_the_old_tight_layout(self):
        self.assertLess(separation(*self.docked_pair(37.5)), 0.015)

    def test_cell_coordinates_match_interfaces_document(self):
        cells = marked_json("warehouse3d.js", "CELLS")
        text = (ROOT / "docs" / "INTERFACES.md").read_text(encoding="utf-8")
        rows = re.findall(
            r"^\| `(\w+)` \|[^|]*\| `(-?[\d.]+)` \| `(-?[\d.]+)` \| `(-?[\d.]+)`", text, re.M)
        if not rows:
            self.skipTest("INTERFACES.md 에 정준 좌표표가 아직 없음")
        self.assertEqual(set(cells), {row[0] for row in rows})
        for name, *values in rows:
            with self.subTest(cell=name):
                for mine, documented in zip(cells[name], map(float, values)):
                    self.assertAlmostEqual(mine, documented, places=3)

    def test_pick_docks_sit_on_the_fan(self):
        cells = marked_json("warehouse3d.js", "CELLS")
        reach = self.g["pick_tray_radius_m"] + self.g["tray_offset_m"]
        for name, side in (("PICK_A", -1), ("PICK_B", 1)):
            angle = math.radians(self.g["pick_angle_deg"])
            x, y, yaw = cells[name]
            self.assertAlmostEqual(x, 1.6 + side * reach * math.sin(angle), places=3)
            self.assertAlmostEqual(y, 2.75 - reach * math.cos(angle), places=3)
            self.assertAlmostEqual(yaw, math.radians(90 + side * self.g["pick_angle_deg"]), places=3)

    def test_all_canonical_cells_are_at_least_55cm_apart(self):
        points = {name: (x, y) for name, (x, y, _) in marked_json("warehouse3d.js", "CELLS").items()}
        points.update({f"CORR_{c}_{r}": (0.8 + 0.8 * c, 0.8 * r) for c in range(3) for r in range(3)})
        self.assertEqual(len(points), 19)
        for (a, pa), (b, pb) in itertools.combinations(points.items(), 2):
            with self.subTest(pair=(a, b)):
                self.assertGreaterEqual(math.dist(pa, pb), 0.55)

    def test_renderer_uses_the_constants(self):
        text = (DASHBOARD / "js" / "warehouse3d.js").read_text(encoding="utf-8")
        self.assertNotIn("0.266", text)
        self.assertNotIn("37.5", text)
        self.assertGreaterEqual(text.count("ROBOT_W"), 5)
        app = (DASHBOARD / "js" / "app.js").read_text(encoding="utf-8")
        self.assertIn("LAYOUT.geometry.safe_pose_rad", app)
        self.assertNotIn("-0.75, 0.45", app)


def marked_json(filename, marker):
    text = (DASHBOARD / "js" / filename).read_text(encoding="utf-8")
    match = re.search(rf"/\* {marker}-BEGIN \*/(.*?)/\* {marker}-END \*/", text, re.S)
    return json.loads(match.group(1))


class DashboardStaticTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.html = (DASHBOARD / "index.html").read_text(encoding="utf-8")
        cls.js = {p.name: p.read_text(encoding="utf-8") for p in (DASHBOARD / "js").glob("*.js")}
        cls.schema = marked_json("telemetry_ws.js", "SCHEMA")
        cls.scenarios = marked_json("fault_panel.js", "SCENARIOS")

    def test_required_files_and_references(self):
        for name in ("index.html", "css/style.css", "js/warehouse3d.js", "js/telemetry_ws.js",
                     "js/fault_panel.js", "js/app.js", "README.md"):
            self.assertTrue((DASHBOARD / name).is_file(), name)
        for ref in re.findall(r'(?:src|href)="([^"]+)"', self.html):
            self.assertTrue((DASHBOARD / ref).is_file(), ref)

    def test_every_element_id_used_by_script_exists(self):
        ids = set(re.findall(r'id="([^"]+)"', self.html))
        used = set(re.findall(r'\$\("([\w-]+)"\)', self.js["app.js"]))
        used |= {f"hb-{node}" for node in self.schema["enums"]["watchdog_node"]}
        self.assertEqual(used - ids, set())

    def test_opens_from_file_url_and_has_fallback(self):
        # ES module <script> 는 file:// 에서 차단되므로 일반 스크립트만 쓴다.
        self.assertNotIn('type="module"', self.html)
        warehouse = self.js["warehouse3d.js"]
        self.assertRegex(warehouse, r"three@\d+\.\d+\.\d+/build/three\.module\.js")
        self.assertIn("createCanvasView", warehouse)
        self.assertIn("catch (error)", warehouse)

    def test_eighteen_fault_codes_without_null(self):
        self.assertEqual([s["fault_code"] for s in self.scenarios], FAULT_CODES)
        self.assertEqual([s["id"] for s in self.scenarios],
                         [code.split("_")[0] for code in FAULT_CODES])
        groups = [s["group"] for s in self.scenarios]
        self.assertEqual((groups.count("mandatory"), groups.count("edge")), (6, 12))
        self.assertNotIn("disabled", self.js["fault_panel.js"])

    def test_every_scenario_has_a_preview_handler(self):
        handlers = re.findall(r"^        ([ME]\d+): ", self.js["app.js"], re.M)
        self.assertEqual(handlers, [s["id"] for s in self.scenarios])

    def test_websocket_url_and_commands(self):
        self.assertEqual(self.schema["url"], "ws://127.0.0.1:8765/ws")
        sent = set(re.findall(r'client\.send\("(\w+)"', self.js["app.js"]))
        self.assertEqual(sent, set(self.schema["client"]))

    def test_every_client_command_carries_timestamp(self):
        self.assertEqual(set(self.schema["client"]),
                         {"trigger_estop", "reset_estop", "resume_operation",
                          "inject_fault", "create_order"})
        for kind, fields in self.schema["client"].items():
            self.assertIn("timestamp_ms", fields, kind)
        self.assertRegex(self.js["telemetry_ws.js"], r"timestamp_ms: Date\.now\(\)")

    def test_estop_button_and_resume_use_first_class_commands(self):
        app = self.js["app.js"]
        estop = app[app.index('$("btn-estop")'):app.index('$("reset-form")')]
        self.assertIn('client.send("trigger_estop"', estop)
        self.assertNotIn("inject_fault", estop)
        self.assertIn('reason: "UI emergency stop"', estop)
        for command in ("trigger_estop", "reset_estop", "resume_operation"):
            self.assertRegex(app, rf'client\.send\("{command}", \{{ operator_id: operator\b')
        self.assertIn('$("operator-id").value.trim()', app)
        self.assertIn('id="operator-id" value="op_console_1"', self.html)
        self.assertIn("resume_required", self.schema["server"]["safety_state"])
        self.assertIn("자동 기동 차단", app)

    def test_learning_state_is_wired_to_hud(self):
        render = self.js["app.js"]
        render = render[render.index("function renderLearning"):render.index("function world()")]
        for field in self.schema["learning_state"]:
            self.assertIn(f"s.{field}", render, field)

    def test_live_switch_clears_preview_values(self):
        app = self.js["app.js"]
        switch = app[app.index('if (mode === "live") {'):app.index("onMessage:")]
        for text in ("telemetry = emptyTelemetry()", "safety = null", "renderSafety()"):
            self.assertIn(text, switch)

    def test_schema_matches_interfaces_document(self):
        document = ROOT / "docs" / "INTERFACES.md"
        if not document.is_file():
            self.skipTest("docs/INTERFACES.md 미생성")
        text = document.read_text(encoding="utf-8")
        if "trigger_estop" not in text:
            self.skipTest("INTERFACES.md 가 Gate 2 갱신 전 (trigger_estop 없음)")
        for command in ("trigger_estop", "resume_operation", "resume_required", "learning_state"):
            self.assertIn(command, text)
        for block in re.findall(r"```json\n(.*?)```", text, re.S):
            data = json.loads(block)
            kind = data.get("type")
            with self.subTest(message=kind):
                if kind in self.schema["client"]:
                    # 문서가 요구하는 필드를 모두 보낸다.
                    self.assertLessEqual(set(data), set(self.schema["client"][kind]))
                elif kind in self.schema["server"]:
                    # 문서에 없는 필드를 요구하지 않는다.
                    self.assertLessEqual(set(self.schema["server"][kind]), set(data))


class InterfaceContractTest(unittest.TestCase):
    """prj_ros2_interfaces_py 미러가 있으면 실제 import 해서 대조한다."""

    @classmethod
    def setUpClass(cls):
        if not (MIRROR_PARENT / "prj_ros2_interfaces_py" / "__init__.py").is_file():
            raise unittest.SkipTest("prj_ros2_interfaces_py 미생성 (병렬 작업 중)")
        sys.path.insert(0, str(MIRROR_PARENT))
        cls.addClassCleanup(sys.path.remove, str(MIRROR_PARENT))
        previous = sys.dont_write_bytecode
        sys.dont_write_bytecode = True  # 다른 담당 영역(ros2_ws)에 __pycache__ 를 만들지 않는다
        try:
            cls.mirror = importlib.import_module("prj_ros2_interfaces_py")
        except Exception as error:
            raise unittest.SkipTest(f"미러 import 실패 (병렬 수정 중일 수 있음): {error!r}")
        finally:
            sys.dont_write_bytecode = previous

    def test_dashboard_enums(self):
        enums = marked_json("telemetry_ws.js", "SCHEMA")["enums"]
        for key, name in (("robot_state", "RobotState"), ("order_state", "OrderState"),
                          ("conveyor_state", "ConveyorBeltState"), ("skill_mode", "SkillMode")):
            with self.subTest(enum=name):
                self.assertEqual(enums[key], [m.name for m in getattr(self.mirror, name)])
        self.assertEqual(list(sanity.SKILL_MODES), [m.name for m in self.mirror.SkillMode])

    def test_fault_codes(self):
        codes = {str(c) for c in self.mirror.FaultCode}
        if "E12_ADJACENT_BAY_ARM_MOTION" not in codes:
            self.skipTest("미러 FaultCode 가 Gate 2 갱신 전")
        self.assertEqual(codes, set(FAULT_CODES))

    def test_arm_action_target_fields(self):
        target = getattr(self.mirror, "ArmActionTarget", None)
        if target is None:
            self.skipTest("미러에 ArmActionTarget 이 아직 없음")
        names = {f.name for f in dataclasses.fields(target)}
        self.assertLessEqual(
            {"stamp", "episode_id", "position", "source", "is_human_intervention"}, names)

    def test_tool_topics_and_event_types(self):
        for topic in (m2l.TOPIC_EVENT, m2l.TOPIC_JOINTS, m2l.TOPIC_CAM_FIXED, m2l.TOPIC_CAM_WRIST):
            self.assertIn(topic, self.mirror.TOPIC_SPECS)
        self.assertEqual({int(e): e.name for e in self.mirror.EpisodeEventType}, m2l.EVENT_TYPES)

    def test_mirror_episode_event_converts(self):
        """미러의 EpisodeEvent 를 직렬화한 모양(정수 event_type)도 그대로 변환된다."""
        meta = episode_meta()

        def event(kind):
            message = self.mirror.EpisodeEvent(
                stamp=self.mirror.RosTime.from_sec(1.0), event_type=kind, **meta)
            message.validate()
            return json.loads(json.dumps(dataclasses.asdict(message)))

        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "mirror.mcap"
            with m2l.McapWriter(path) as writer:
                writer.write(m2l.TOPIC_EVENT, BASE_NS - 1_000_000,
                             event(self.mirror.EpisodeEventType.START))
                for tick in range(30):
                    for stream in STREAMS:
                        writer.write(m2l.STREAM_TOPICS[stream], BASE_NS + tick * PERIOD,
                                     payload(stream, tick, False, meta["episode_id"]), sequence=tick)
                writer.write(m2l.TOPIC_EVENT, BASE_NS + 29 * PERIOD + 1_000_000,
                             event(self.mirror.EpisodeEventType.END))
            summary = m2l.convert(path, Path(temp) / "dataset")
        self.assertEqual(summary["promoted"], 1, summary["rejections"])


class SafetyLatchContractTest(unittest.TestCase):
    """미러 SafetyLatchController 의 Workspace Lock 과 하트비트 공백 래치."""

    setUpClass = InterfaceContractTest.__dict__["setUpClass"]
    NODES = ("fms", "conveyor", "omx_pick", "omx_pack")

    def beat(self, controller, now, nodes=NODES, busy=()):
        for node in nodes:
            idle = node not in busy
            controller.ingest_heartbeat(self.mirror.SafetyHeartbeat(
                stamp=self.mirror.RosTime.from_sec(now), node_name=node, seq=1, healthy=True,
                safe_pose_verified=idle, max_joint_home_err_rad=0.0 if idle else 0.5,
                skill_idle=idle), now)

    def controller(self):
        controller = self.mirror.SafetyLatchController(initial_time_sec=10.0)
        self.beat(controller, 10.0)
        return controller

    def assertEntry(self, controller, now, expected):
        for bay, allowed in expected.items():
            with self.subTest(bay=bay, now=now):
                ok, reason = controller.can_enter_bay(bay, now)
                self.assertIs(ok, allowed, reason)

    def test_arm_motion_blocks_both_pick_bays_until_safe_pose(self):
        controller = self.controller()
        self.assertEntry(controller, 10.1, {"PICK_A": True, "PICK_B": True, "PACK_A": True})
        self.beat(controller, 10.2, busy=("omx_pick",))
        self.assertEntry(controller, 10.3, {"PICK_A": False, "PICK_B": False, "PACK_A": True})
        self.beat(controller, 10.4)
        self.assertEntry(controller, 10.5, {"PICK_A": True, "PICK_B": True})
        self.assertFalse(controller.estop_latched)  # 진입 차단은 E-Stop 이 아니다

    def test_workspace_lock_covers_the_adjacent_bay(self):
        controller = self.controller()
        controller.set_workspace_lock("PICK_A", True)
        self.assertEntry(controller, 10.1, {"PICK_A": False, "PICK_B": False, "PACK_A": True})
        controller.set_workspace_lock("PICK_A", False)
        self.assertEntry(controller, 10.2, {"PICK_B": True})

    def test_no_entry_without_all_heartbeats(self):
        controller = self.mirror.SafetyLatchController(initial_time_sec=10.0)
        self.assertEntry(controller, 10.1, {"PICK_B": False})

    def test_gap_of_500ms_is_tolerated(self):
        controller = self.controller()
        self.beat(controller, 10.5)
        self.assertFalse(controller.estop_latched)

    def test_preview_recovery_sequences_are_legal_robot_transitions(self):
        """E2 주행 중 낙하와 E3 빈 트레이의 상태 순서를 동결 RobotStateMachine 으로 검증."""
        state = self.mirror.RobotState

        def run(path):
            first, *rest = [state[name] for name in path.split()]
            machine = self.mirror.RobotStateMachine("tb3_1", state=first)
            for next_state in rest:
                machine.transition(next_state, operation_resumed=True,
                                   wait_clear_authorized=True, safe_pose_verified=True)

        run("NAV_TO_BAY RECOVERING NAV_TO_BAY DOCKING DOCKED_PICK")  # E2 1차
        run("NAV_TO_BAY RECOVERING NAV_TO_CHARGE DOCKING CHARGING")  # E2 재실패
        run("DOCKED_PICK EVICTING WAIT_CLEAR UNDOCKING NAV_TO_CHARGE")  # E3
        for shortcut in ("RECOVERING EVICTING", "RECOVERING DOCKING", "EVICTING NAV_TO_CHARGE"):
            with self.subTest(shortcut=shortcut), self.assertRaises(self.mirror.TransitionError):
                run(shortcut)

    def test_late_heartbeat_latches_even_without_watchdog_poll(self):
        controller = self.controller()
        self.beat(controller, 10.6)  # check_watchdogs 를 부르지 않고 재수신만 한다
        self.assertTrue(controller.estop_latched)
        self.assertTrue(controller.resume_required)
        self.assertEntry(controller, 10.65, {"PICK_B": False})

        # 재수신만으로는 풀리지 않고 Reset → Resume 를 거쳐야 한다.
        self.beat(controller, 10.7)
        self.assertTrue(controller.estop_latched)
        controller.reset_estop(self.mirror.ResetEStopRequest("op_console_1", True), 10.75)
        self.assertFalse(controller.estop_latched)
        self.assertEntry(controller, 10.8, {"PICK_B": False})
        controller.resume_operation(self.mirror.ResumeOperationRequest("op_console_1"), 10.85)
        self.assertFalse(controller.resume_required)
        self.assertEntry(controller, 10.9, {"PICK_B": True})


if __name__ == "__main__":
    unittest.main()
