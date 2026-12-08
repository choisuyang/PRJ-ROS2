"""에피소드 학습셋 승격 전 품질 검사 (PLAN.md §4, INTERFACES.md §3.3).

판정 기준
  1. 타임스탬프 스큐: 20Hz 격자(50ms) 대비 모든 스트림의 최대 편차 <= 25.0 ms
  2. 프레임 드롭률: 네 스트림 중 하나라도 빠진 틱 / 기대 틱 <= 1.0 %
  3. 관절·action 배열 길이 5, effort 누락·bool·NaN 프레임 없음, effort 전 구간 0 아님
  4. 추적성 필드 완비와 START/END 일치, ABORT·success!=true(episode_unsuccessful) 승격 제외
  5. 프레임마다 is_human_intervention(bool) 존재, 명령 source == TELEOP 인 프레임과 일치
  6. 완전한 프레임 3개 이상, 손상 페이로드·base64 없음
  7. action position[4](그리퍼 개구 폭) 0.000~0.060 m (gripper_out_of_range)
  8. format 이 jpeg/jpg 인 이미지는 디코딩 바이트가 FF D8 로 시작 (invalid_jpeg_magic)

승격 결과의 주문 추적성은 ``verify_order_episode_traceability`` 로 대조한다.

CLI: ``python -m tools.sanity_check input.mcap``
"""

from __future__ import annotations

import argparse
import base64
import binascii
import json
import math
import sys
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from statistics import median

from tools import mcap_to_lerobot

PERIOD_NS = 50_000_000
MAX_SKEW_NS = 25_000_000
MAX_DROP_RATE = 0.01
MIN_FRAMES = 3  # 이보다 적으면 스큐·드롭 통계가 무의미
JOINT_COUNT = 5  # joint1~4 + gripper
REASON_UNSUCCESSFUL = "episode_unsuccessful"
REASON_GRIPPER_RANGE = "gripper_out_of_range"
REASON_JPEG_MAGIC = "invalid_jpeg_magic"
GRIPPER_RANGE_M = (0.000, 0.060)  # INTERFACES §3.3 ArmActionTarget.position[4]
JPEG_MAGIC = b"\xff\xd8"

SKILL_MODES = ("RULE", "TELEOP", "ACT")
ENVS = ("mujoco", "real")
REQUIRED_START_FIELDS = (
    "order_id", "episode_id", "robot_id", "bay_id", "policy_version", "git_commit",
)


@dataclass
class SanityReport:
    episode_id: str
    errors: list[str] = field(default_factory=list)
    metrics: dict = field(default_factory=dict)

    @property
    def passed(self) -> bool:
        return not self.errors

    ok = passed


def assign_slots(episode) -> dict[str, dict[int, object]]:
    """스트림별 {틱 번호: 메시지}. 틱 0 은 에피소드에서 가장 이른 데이터 메시지 기준.

    sequence 가 녹화 틱인 채널은 그 값을 쓰고, 아니면 시각을 50ms 격자에 반올림하되
    한 틱에 두 메시지가 들어가지 않게 뒤로 민다(밀린 만큼 스큐로 드러난다).
    """
    everything = [m for msgs in episode.streams.values() for m in msgs]
    if not everything:
        return {name: {} for name in episode.streams}
    t0 = min(m.publish_time_ns for m in everything)
    ticked = [m for m in everything if m.tick_sequence]
    seq0 = min((m.sequence for m in ticked), default=0)

    slots: dict[str, dict[int, object]] = {}
    for name, msgs in episode.streams.items():
        table: dict[int, object] = {}
        last = -1
        for msg in sorted(msgs, key=lambda m: m.publish_time_ns):
            if msg.tick_sequence:
                tick = msg.sequence - seq0
            else:
                tick = max(last + 1, round((msg.publish_time_ns - t0) / PERIOD_NS))
            table[tick] = msg
            last = tick
        slots[name] = table
    return slots


def _timing(episode, slots) -> dict:
    offsets = [
        msg.publish_time_ns - tick * PERIOD_NS
        for table in slots.values()
        for tick, msg in table.items()
    ]
    if not offsets:
        return {"frames": 0, "expected_frames": 0, "max_skew_ms": 0.0, "drop_rate": 1.0}
    # 중앙값을 격자 위상으로 삼아, 첫 프레임 하나가 늦어도 전체가 어긋나지 않게 한다.
    phase = int(median(offsets))
    max_skew_ns = max(abs(o - phase) for o in offsets)

    all_ticks = set().union(*slots.values())
    complete = set.intersection(*(set(t) for t in slots.values()))
    first, last = min(all_ticks), max(all_ticks)
    expected = last - first + 1
    # START/END 경계에 비해 앞뒤가 통째로 빠진 틱도 드롭으로 센다.
    head_gap = phase + first * PERIOD_NS - episode.start_ns
    expected += max(0, head_gap // PERIOD_NS)
    if episode.end_ns is not None:
        tail_gap = episode.end_ns - (phase + last * PERIOD_NS)
        expected += max(0, tail_gap // PERIOD_NS)

    return {
        "frames": len(complete),
        "expected_frames": expected,
        "max_skew_ms": max_skew_ns / 1e6,
        "drop_rate": (expected - len(complete)) / expected,
    }


def _check_trace(episode, errors: list[str], allow_unsuccessful: bool) -> None:
    start = episode.start
    for key in REQUIRED_START_FIELDS:
        if not str(start.get(key) or "").strip():
            errors.append(f"START 메타데이터 '{key}' 누락")
    attempt = start.get("attempt")
    if not isinstance(attempt, int) or isinstance(attempt, bool) or attempt < 1:
        errors.append("START 메타데이터 'attempt' 는 1 이상의 정수여야 함")
    if start.get("env") not in ENVS:
        errors.append(f"env 는 {ENVS} 중 하나여야 함: {start.get('env')!r}")
    if episode.status == "END":
        if not str((episode.end or {}).get("success_source") or "").strip():
            errors.append("END 메타데이터 'success_source' 누락")
        if (episode.end or {}).get("success") is not True and not allow_unsuccessful:
            errors.append(REASON_UNSUCCESSFUL)


def _check_vectors(episode, errors: list[str]) -> None:
    bad_effort = bad_state = 0
    any_nonzero = False
    for msg in episode.streams["joint_states"]:
        data = msg.data
        if not (_finite(data.get("position")) and _finite(data.get("velocity"))):
            bad_state += 1
        effort = data.get("effort")
        if not _finite(effort):
            bad_effort += 1
        elif any(v != 0 for v in effort):
            any_nonzero = True
    if bad_effort:
        errors.append(f"effort 누락/길이!={JOINT_COUNT}/bool/NaN 프레임 {bad_effort}개")
    elif episode.streams["joint_states"] and not any_nonzero:
        errors.append("effort 가 전 구간 0")
    if bad_state:
        errors.append(f"position/velocity 누락·길이!={JOINT_COUNT}·비수치 프레임 {bad_state}개")

    _check_actions(episode, errors)

    for name in ("image_fixed", "image_wrist"):
        bad = not_jpeg = 0
        for msg in episode.streams[name]:
            raw = _decode(msg.data.get("data"))
            if not raw:
                bad += 1
            elif _declares_jpeg(msg.data.get("format")) and not raw.startswith(JPEG_MAGIC):
                not_jpeg += 1
        if bad:
            errors.append(f"{name} 빈 이미지 또는 깨진 base64 {bad}개")
        if not_jpeg:
            errors.append(f"{REASON_JPEG_MAGIC}: {name} JPEG 매직 바이트 없는 프레임 {not_jpeg}개")


def _check_actions(episode, errors: list[str]) -> None:
    bad = wrong_episode = 0
    out_of_range = []
    schemas = set()
    for msg in episode.streams["action"]:
        schemas.add(msg.schema)
        position = msg.data.get("position")
        if not _finite(position):
            bad += 1
        elif not GRIPPER_RANGE_M[0] <= position[4] <= GRIPPER_RANGE_M[1]:
            out_of_range.append(position[4])
        # 동결 IDL(ArmActionTarget)은 episode_id 가 필수, 구 스키마는 있을 때만 대조한다.
        required = msg.schema != mcap_to_lerobot.LEGACY_ACTION_SCHEMA
        if (required or "episode_id" in msg.data) and msg.data.get("episode_id") != episode.start.get("episode_id"):
            wrong_episode += 1
    if bad:
        errors.append(f"action 누락/길이!={JOINT_COUNT}/비수치 프레임 {bad}개")
    if out_of_range:
        errors.append(
            f"{REASON_GRIPPER_RANGE}: 그리퍼 개구 폭이 {GRIPPER_RANGE_M[0]:.3f}~{GRIPPER_RANGE_M[1]:.3f} m "
            f"밖인 프레임 {len(out_of_range)}개 (예: {out_of_range[0]:.4f} m)"
        )
    if wrong_episode:
        errors.append(f"action 의 episode_id 누락/불일치 프레임 {wrong_episode}개")
    unknown = schemas - set(mcap_to_lerobot.ACTION_SCHEMAS) - {""}
    if unknown:
        errors.append(f"지원하지 않는 action 스키마: {sorted(unknown)}")


def _finite(values, length: int = JOINT_COUNT) -> bool:
    # bool 은 int 의 서브클래스이므로 따로 걸러야 한다.
    if not isinstance(values, list) or len(values) != length:
        return False
    return all(
        isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
        for v in values
    )


def _decode(data) -> bytes:
    """base64 문자열을 바이트로. 비었거나 깨졌으면 b""."""
    if not isinstance(data, str) or not data:
        return b""
    try:
        return base64.b64decode(data, validate=True)
    except (binascii.Error, ValueError):
        return b""


def _declares_jpeg(value) -> bool:
    # ROS CompressedImage.format 은 "jpeg" 또는 "rgb8; jpeg compressed bgr8" 꼴이다.
    text = str(value or "").lower()
    return "jpeg" in text or "jpg" in text


def _source_name(value):
    """source 는 문자열 또는 SkillMode 정수(0~2)를 받는다."""
    if isinstance(value, int) and not isinstance(value, bool) and 0 <= value < len(SKILL_MODES):
        return SKILL_MODES[value]
    return value


def _check_intervention(episode, errors: list[str]) -> int:
    missing = mismatch = count = 0
    for msg in episode.streams["action"]:
        flag = msg.data.get("is_human_intervention")
        source = _source_name(msg.data.get("source"))
        if not isinstance(flag, bool) or source not in SKILL_MODES:
            missing += 1
            continue
        count += flag
        if flag != (source == "TELEOP"):
            mismatch += 1
    if missing:
        errors.append(f"is_human_intervention(bool)/source 누락 프레임 {missing}개")
    if mismatch:
        errors.append(f"is_human_intervention 과 명령 source 불일치 프레임 {mismatch}개")
    return count


def check_episode(episode, *, allow_unsuccessful: bool = False) -> SanityReport:
    report = SanityReport(episode.episode_id)
    errors = report.errors
    errors.extend(episode.split_errors)
    if episode.status != "END":
        errors.append("ABORT 에피소드는 학습셋 승격 제외")
    _check_trace(episode, errors, allow_unsuccessful)

    for name, msgs in episode.streams.items():
        if not msgs:
            errors.append(f"'{name}' 스트림에 메시지 없음")
        broken = sorted({m.error for m in msgs if m.error})
        if broken:
            errors.append(f"'{name}' 손상 메시지: {', '.join(broken)}")

    timing = _timing(episode, assign_slots(episode))
    if timing["frames"] < MIN_FRAMES:
        errors.append(f"완전한 프레임 {timing['frames']}개 < {MIN_FRAMES}개")
    if timing["max_skew_ms"] > MAX_SKEW_NS / 1e6:
        errors.append(f"타임스탬프 스큐 {timing['max_skew_ms']:.2f} ms > 25.0 ms")
    if timing["drop_rate"] > MAX_DROP_RATE:
        errors.append(f"프레임 드롭률 {timing['drop_rate'] * 100:.2f} % > 1.0 %")

    _check_vectors(episode, errors)
    timing["intervention_frames"] = _check_intervention(episode, errors)
    report.metrics = timing
    return report


def check_episodes(episodes, *, allow_unsuccessful: bool = False) -> list[SanityReport]:
    """개별 검사 + 파일 전체의 order_id ↔ episode_id 추적성 검사.

    episode_id 는 고유해야 하고, 한 주문의 재시도는 (order_id, bay_id, attempt) 로 구분한다.
    """
    reports = []
    for episode in episodes:
        try:
            reports.append(check_episode(episode, allow_unsuccessful=allow_unsuccessful))
        except Exception as error:  # 예상 못 한 손상도 해당 에피소드 반려로 끝낸다
            reports.append(SanityReport(episode.episode_id, [f"검사 중 오류: {error!r}"]))
    seen_ids: set[str] = set()
    seen_attempts: set[tuple] = set()
    for episode, report in zip(episodes, reports):
        if episode.episode_id in seen_ids:
            report.errors.append(f"episode_id 중복: {episode.episode_id}")
        seen_ids.add(episode.episode_id)
        key = tuple(repr(episode.start.get(k)) for k in ("order_id", "bay_id", "attempt"))
        if episode.start.get("order_id") and key in seen_attempts:
            report.errors.append(f"(order_id, bay_id, attempt) 중복: {key}")
        seen_attempts.add(key)
    return reports


def verify_order_episode_traceability(expected_order_ids: list[str], dataset_dir: Path) -> dict:
    """주문 목록과 승격된 LeRobot ``meta/episodes.jsonl`` 이 1:1 인지 대조한다.

    ``ok`` 는 기대 주문마다 에피소드가 정확히 하나(데이터 파일 포함)이고, 남는 에피소드와
    중복 episode_id 가 없을 때만 True. 데이터셋을 읽지 못하거나 기대 목록이 비어도 False.
    """
    root = Path(dataset_dir)
    expected = list(expected_order_ids)
    errors: list[str] = []
    rows: list[dict] = []
    try:
        for line in (root / "meta" / "episodes.jsonl").read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise ValueError("행이 JSON 객체가 아님")
                rows.append(row)
    except (OSError, ValueError) as error:
        errors.append(f"episodes.jsonl 읽기 실패: {error}")

    by_order: dict[str, list[str]] = {}
    missing_files = []
    for row in rows:
        order_id = str(row.get("order_id") or "")
        by_order.setdefault(order_id, []).append(str(row.get("episode_id") or ""))
        index = row.get("episode_index")
        if not isinstance(index, int) or not (
            root / "data" / f"chunk-{index // mcap_to_lerobot.CHUNK_SIZE:03d}" / f"episode_{index:06d}.npz"
        ).is_file():
            missing_files.append(str(row.get("episode_id") or ""))

    wanted = set(expected)
    episode_ids = Counter(str(row.get("episode_id") or "") for row in rows)
    result = {
        "expected": len(expected),
        "episodes": len(rows),
        "missing_orders": [o for o in expected if o not in by_order],
        "duplicate_orders": sorted(o for o, ids in by_order.items() if len(ids) > 1),
        "unexpected_orders": sorted(set(by_order) - wanted),
        "duplicate_expected_ids": sorted(o for o, n in Counter(expected).items() if n > 1),
        "duplicate_episode_ids": sorted(e for e, n in episode_ids.items() if n > 1),
        "empty_episode_ids": episode_ids.get("", 0),
        "missing_data_files": missing_files,
        "mapping": {o: by_order[o][0] for o in expected if len(by_order.get(o, ())) == 1},
    }
    result["matched"] = len(result["mapping"])
    for key in ("missing_orders", "duplicate_orders", "unexpected_orders", "duplicate_expected_ids",
                "duplicate_episode_ids", "empty_episode_ids", "missing_data_files"):
        if result[key]:
            errors.append(f"{key}: {result[key]}")
    if not expected:
        errors.append("기대 order_id 목록이 비어 있음")
    result["errors"] = errors
    result["ok"] = not errors
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="MCAP 에피소드 Sanity Check")
    parser.add_argument("mcap")
    args = parser.parse_args(argv)
    try:
        episodes, warnings = mcap_to_lerobot.split_episodes(mcap_to_lerobot.read_mcap(args.mcap))
    except (OSError, mcap_to_lerobot.McapError) as error:
        print(f"읽기 실패: {error}", file=sys.stderr)
        return 2
    reports = check_episodes(episodes)
    passed = sum(r.passed for r in reports)
    print(json.dumps(
        {
            "passed": passed,
            "total": len(reports),
            "warnings": warnings,
            "episodes": [
                {"episode_id": r.episode_id, "passed": r.passed, "errors": r.errors, **r.metrics}
                for r in reports
            ],
        },
        ensure_ascii=False,
        indent=2,
    ))
    return 0 if reports and passed == len(reports) else 1


if __name__ == "__main__":
    sys.exit(main())
