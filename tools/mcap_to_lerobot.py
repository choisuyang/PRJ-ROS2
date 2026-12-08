"""20Hz 학습 평면 MCAP → LeRobot v2 레이아웃 오프라인 변환기 (표준 라이브러리 + numpy).

MCAP 컨테이너는 공개 스펙의 레코드(Header/Schema/Channel/Message/Chunk/DataEnd/Footer)를 직접
읽고 쓴다. 0단계 제약:

* 메시지 인코딩은 ``json`` 만 해석한다. 실기 ``rosbag2`` 의 ``cdr`` 은 ``mcap``/``mcap_ros2``
  설치 승인 후 지원해야 하며, 지금은 명시적으로 오류를 낸다.
* 압축 Chunk(lz4/zstd)는 지원하지 않는다.
* ``pyarrow``/영상 코덱이 없으므로 Parquet+MP4 대신 ``npz``(JPEG 바이트 그대로 보관)를 쓴다.
  LeRobot 로더로 바로 읽는 형식이 아니라 같은 디렉터리·필드 이름을 쓰는 중간 형식이다.

프레임 정렬 규약: 채널 metadata 에 ``sequence=tick20hz`` 가 있으면 Message.sequence 를 20Hz
녹화 틱 번호로 쓴다. 없으면 타임스탬프로 슬롯을 추정한다(``tools.sanity_check.assign_slots``).

승격 조건(그리퍼 폭·JPEG 매직 바이트 포함)은 ``tools.sanity_check`` 가 정하고, 승격 뒤 주문 추적성은
``tools.sanity_check.verify_order_episode_traceability`` 로 대조한다.

CLI: ``python -m tools.mcap_to_lerobot input.mcap out_dataset_dir``
"""

from __future__ import annotations

import argparse
import base64
import json
import struct
import sys
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterator

import numpy as np

from tools import sanity_check

MAGIC = b"\x89MCAP0\r\n"

OP_HEADER = 0x01
OP_FOOTER = 0x02
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_CHUNK = 0x06
OP_DATA_END = 0x0F

TICK_METADATA = ("sequence", "tick20hz")
FPS = 20
CHUNK_SIZE = 1000

# 토픽 이름은 docs/INTERFACES.md §3.3.
TOPIC_EVENT = "/omx_pack/episode_event"
TOPIC_JOINTS = "/omx_pack/joint_states"
TOPIC_ACTION = "/omx_pack/action"
TOPIC_CAM_FIXED = "/omx_pack/camera_overhead/compressed"
TOPIC_CAM_WRIST = "/omx_pack/camera_wrist/compressed"

STREAM_TOPICS = {
    "action": TOPIC_ACTION,
    "joint_states": TOPIC_JOINTS,
    "image_fixed": TOPIC_CAM_FIXED,
    "image_wrist": TOPIC_CAM_WRIST,
}
TOPIC_ALIASES = {"/joint_states": TOPIC_JOINTS}

SCHEMA_NAMES = {
    TOPIC_EVENT: "prj_ros2_interfaces/msg/EpisodeEvent",
    TOPIC_JOINTS: "sensor_msgs/msg/JointState",
    TOPIC_ACTION: "prj_ros2_interfaces/msg/ArmActionTarget",
    TOPIC_CAM_FIXED: "sensor_msgs/msg/CompressedImage",
    TOPIC_CAM_WRIST: "sensor_msgs/msg/CompressedImage",
}

LEGACY_ACTION_SCHEMA = "prj_ros2/ActionTarget"  # 하위 호환 (episode_id 없음)
ACTION_SCHEMAS = (SCHEMA_NAMES[TOPIC_ACTION], LEGACY_ACTION_SCHEMA)

# EpisodeEvent.msg 의 uint8 event_type 과 문자열 표기를 모두 받는다.
EVENT_TYPES = {0: "START", 1: "END", 2: "ABORT"}


class McapError(ValueError):
    """MCAP 파일 구조가 깨졌거나 지원 범위를 벗어난 경우."""


@dataclass
class Message:
    topic: str
    sequence: int
    log_time_ns: int
    publish_time_ns: int
    data: dict
    tick_sequence: bool = False
    schema: str = ""
    error: str = ""  # 페이로드를 해석하지 못한 이유 (data 는 빈 dict)


@dataclass
class Episode:
    """START~END/ABORT 구간 하나. streams 는 이름별 Message 목록(시간순)."""

    start: dict
    start_ns: int
    end: dict | None = None
    end_ns: int | None = None
    status: str = "ABORT"  # END | ABORT
    streams: dict[str, list[Message]] = field(
        default_factory=lambda: {name: [] for name in STREAM_TOPICS}
    )
    split_errors: list[str] = field(default_factory=list)

    @property
    def episode_id(self) -> str:
        return str(self.start.get("episode_id", ""))


# --------------------------------------------------------------------------- MCAP 쓰기

def _str(value: str) -> bytes:
    raw = value.encode("utf-8")
    return struct.pack("<I", len(raw)) + raw


def _str_map(values: dict[str, str]) -> bytes:
    body = b"".join(_str(k) + _str(v) for k, v in values.items())
    return struct.pack("<I", len(body)) + body


class McapWriter:
    """비압축·비청크 MCAP 라이터. ``with McapWriter(path) as w: w.write(...)``"""

    def __init__(self, path: str | Path, tick_sequence: bool = True,
                 schema_names: dict[str, str] | None = None):
        self.path = Path(path)
        self.tick_sequence = tick_sequence
        self.schema_names = {**SCHEMA_NAMES, **(schema_names or {})}
        self._channels: dict[str, int] = {}
        self._crc = 0
        self._file = None

    def __enter__(self) -> "McapWriter":
        self._file = self.path.open("wb")
        self._emit(MAGIC)
        self._record(OP_HEADER, _str("") + _str("prj-ros2-tools"))
        return self

    def __exit__(self, *exc) -> None:
        self._record(OP_DATA_END, struct.pack("<I", self._crc))
        self._record(OP_FOOTER, struct.pack("<QQI", 0, 0, 0))
        self._emit(MAGIC)
        self._file.close()

    def _emit(self, blob: bytes) -> None:
        self._file.write(blob)
        self._crc = zlib.crc32(blob, self._crc)

    def _record(self, opcode: int, content: bytes) -> None:
        self._emit(struct.pack("<BQ", opcode, len(content)) + content)

    def _channel(self, topic: str) -> int:
        if topic not in self._channels:
            ident = len(self._channels) + 1
            schema = b'{"type":"object"}'
            name = self.schema_names.get(topic, topic.strip("/"))
            self._record(
                OP_SCHEMA,
                struct.pack("<H", ident) + _str(name) + _str("jsonschema")
                + struct.pack("<I", len(schema)) + schema,
            )
            metadata = dict([TICK_METADATA]) if self.tick_sequence and topic != TOPIC_EVENT else {}
            self._record(
                OP_CHANNEL,
                struct.pack("<HH", ident, ident) + _str(topic) + _str("json") + _str_map(metadata),
            )
            self._channels[topic] = ident
        return self._channels[topic]

    def write(self, topic: str, time_ns: int, data: dict, sequence: int = 0) -> None:
        payload = json.dumps(data, separators=(",", ":")).encode("utf-8")
        self.write_raw(topic, time_ns, payload, sequence)

    def write_raw(self, topic: str, time_ns: int, payload: bytes, sequence: int = 0) -> None:
        channel = self._channel(topic)
        self._record(
            OP_MESSAGE, struct.pack("<HIQQ", channel, sequence, time_ns, time_ns) + payload
        )


# --------------------------------------------------------------------------- MCAP 읽기

class _Cursor:
    def __init__(self, blob: bytes):
        self.blob = blob
        self.pos = 0

    def take(self, size: int) -> bytes:
        if self.pos + size > len(self.blob):
            raise McapError("레코드가 중간에서 잘렸습니다")
        piece = self.blob[self.pos : self.pos + size]
        self.pos += size
        return piece

    def unpack(self, fmt: str) -> tuple:
        return struct.unpack(fmt, self.take(struct.calcsize(fmt)))

    def string(self) -> str:
        return self.take(self.unpack("<I")[0]).decode("utf-8")

    def rest(self) -> bytes:
        return self.take(len(self.blob) - self.pos)


def _records(blob: bytes) -> Iterator[tuple[int, bytes]]:
    cursor = _Cursor(blob)
    while cursor.pos < len(blob):
        opcode, length = cursor.unpack("<BQ")
        yield opcode, cursor.take(length)


def read_mcap(path: str | Path) -> list[Message]:
    """MCAP 파일의 JSON 메시지를 파일 순서대로 읽는다."""
    blob = Path(path).read_bytes()
    if len(blob) < 2 * len(MAGIC) or not blob.startswith(MAGIC) or not blob.endswith(MAGIC):
        raise McapError("MCAP 매직 바이트가 없거나 파일이 잘렸습니다")

    schemas: dict[int, str] = {}
    channels: dict[int, tuple[str, str, dict, str]] = {}
    messages: list[Message] = []

    def handle(opcode: int, content: bytes) -> None:
        cursor = _Cursor(content)
        if opcode == OP_SCHEMA:
            ident = cursor.unpack("<H")[0]
            schemas[ident] = cursor.string()
        elif opcode == OP_CHANNEL:
            ident, schema_id = cursor.unpack("<HH")
            topic, encoding = cursor.string(), cursor.string()
            meta_cursor = _Cursor(cursor.take(cursor.unpack("<I")[0]))
            metadata = {}
            while meta_cursor.pos < len(meta_cursor.blob):
                key = meta_cursor.string()
                metadata[key] = meta_cursor.string()
            channels[ident] = (topic, encoding, metadata, schemas.get(schema_id, ""))
        elif opcode == OP_MESSAGE:
            ident, sequence, log_time, publish_time = cursor.unpack("<HIQQ")
            if ident not in channels:
                raise McapError(f"정의되지 않은 channel_id {ident}")
            topic, encoding, metadata, schema = channels[ident]
            if encoding != "json":
                raise McapError(f"{topic}: 지원하지 않는 메시지 인코딩 '{encoding}' (json 만 지원)")
            data, error = {}, ""
            try:
                data = json.loads(cursor.rest())
                if not isinstance(data, dict):
                    data, error = {}, "JSON 객체가 아닌 페이로드"
            except (ValueError, RecursionError):
                error = "JSON 파싱 실패"
            messages.append(
                Message(
                    topic=TOPIC_ALIASES.get(topic, topic),
                    sequence=sequence,
                    log_time_ns=log_time,
                    publish_time_ns=publish_time,
                    data=data,
                    schema=schema,
                    error=error,
                    tick_sequence=metadata.get(TICK_METADATA[0]) == TICK_METADATA[1],
                )
            )
        elif opcode == OP_CHUNK:
            cursor.unpack("<QQQI")  # start, end, uncompressed_size, crc
            compression = cursor.string()
            if compression:
                raise McapError(f"압축 Chunk('{compression}')는 지원하지 않습니다")
            for inner_op, inner in _records(cursor.take(cursor.unpack("<Q")[0])):
                handle(inner_op, inner)

    for opcode, content in _records(blob[len(MAGIC) : -len(MAGIC)]):
        handle(opcode, content)
    return messages


# --------------------------------------------------------------------------- 에피소드 분할

def event_type_name(value) -> str:
    if isinstance(value, str):
        return value.upper()
    if isinstance(value, int) and not isinstance(value, bool):
        return EVENT_TYPES.get(value, str(value))
    return str(value)


def split_episodes(messages: list[Message]) -> tuple[list[Episode], list[str]]:
    """episode_event 로 구간을 나눈다. 경계 시각과 같은 메시지도 포함한다(앞뒤 프레임 손실 방지).

    END 없이 다음 START 가 오거나 파일이 끝나면 해당 에피소드는 ABORT 로 확정한다.
    """
    episodes: list[Episode] = []
    warnings: list[str] = []
    current: Episode | None = None

    for msg in messages:
        if msg.topic != TOPIC_EVENT:
            continue
        if msg.error:
            warnings.append(f"손상된 episode_event (log_time {msg.log_time_ns}): {msg.error}")
            continue
        kind = event_type_name(msg.data.get("event_type"))
        if kind == "START":
            if current is not None:
                current.split_errors.append("END/ABORT 없이 다음 START 수신")
                current.end_ns = msg.log_time_ns - 1
                episodes.append(current)
            current = Episode(start=msg.data, start_ns=msg.log_time_ns)
        elif kind in ("END", "ABORT"):
            if current is None:
                warnings.append(f"START 없는 {kind}: {msg.data.get('episode_id')}")
                continue
            for key in ("order_id", "episode_id", "robot_id", "attempt", "bay_id", "env"):
                if msg.data.get(key) != current.start.get(key):
                    current.split_errors.append(
                        f"{kind} 의 {key}={msg.data.get(key)!r} 가 START 와 다름"
                    )
            current.end, current.end_ns, current.status = msg.data, msg.log_time_ns, kind
            episodes.append(current)
            current = None
        else:
            warnings.append(f"알 수 없는 event_type: {msg.data.get('event_type')!r}")

    if current is not None:
        current.split_errors.append("파일 끝까지 END/ABORT 없음")
        episodes.append(current)

    # 파일 기록 순서가 시간순이 아닐 수 있으므로 이벤트를 모두 확정한 뒤 시각으로 배정한다.
    topic_to_stream = {topic: name for name, topic in STREAM_TOPICS.items()}
    ordered = sorted(
        (m for m in messages if m.topic in topic_to_stream), key=lambda m: m.log_time_ns
    )
    times = [m.log_time_ns for m in ordered]
    for episode in episodes:
        lo = int(np.searchsorted(times, episode.start_ns, side="left"))
        hi = (
            len(times)
            if episode.end_ns is None
            else int(np.searchsorted(times, episode.end_ns, side="right"))
        )
        for msg in ordered[lo:hi]:
            episode.streams[topic_to_stream[msg.topic]].append(msg)
    return episodes, warnings


# --------------------------------------------------------------------------- LeRobot 변환

def _matrix(messages: list[Message], key: str, width: int) -> np.ndarray:
    out = np.full((len(messages), width), np.nan, dtype=np.float32)
    for row, msg in enumerate(messages):
        values = msg.data.get(key)
        if isinstance(values, list) and len(values) == width:
            out[row] = [np.nan if v is None else v for v in values]
    return out


def _blobs(messages: list[Message]) -> tuple[np.ndarray, np.ndarray]:
    """가변 길이 JPEG 바이트를 pickle 없이 저장하기 위한 (연결 버퍼, 오프셋)."""
    chunks = [base64.b64decode(m.data.get("data", "")) for m in messages]
    offsets = np.cumsum([0] + [len(c) for c in chunks], dtype=np.int64)
    return np.frombuffer(b"".join(chunks), dtype=np.uint8), offsets


def build_frames(episode: Episode, episode_index: int, global_index: int) -> dict[str, np.ndarray]:
    """네 스트림이 모두 존재하는 20Hz 틱만 프레임으로 만든다."""
    slots = sanity_check.assign_slots(episode)
    ticks = sorted(set.intersection(*(set(s) for s in slots.values())))
    picked = {name: [slots[name][k] for k in ticks] for name in STREAM_TOPICS}
    joints, action = picked["joint_states"], picked["action"]
    n_joint = len(joints[0].data.get("position") or [])
    n_action = len(action[0].data.get("position") or [])
    stamps = np.array([m.publish_time_ns for m in action], dtype=np.int64)

    frames = {
        "observation.state": _matrix(joints, "position", n_joint),
        "observation.velocity": _matrix(joints, "velocity", n_joint),
        "observation.effort": _matrix(joints, "effort", n_joint),
        "action": _matrix(action, "position", n_action),
        "timestamp": ((stamps - stamps[0]) / 1e9).astype(np.float64),
        "timestamp_ns": stamps,
        "frame_index": np.arange(len(ticks), dtype=np.int64),
        "episode_index": np.full(len(ticks), episode_index, dtype=np.int64),
        "index": np.arange(global_index, global_index + len(ticks), dtype=np.int64),
        "is_human_intervention": np.array(
            [bool(m.data.get("is_human_intervention")) for m in action], dtype=np.bool_
        ),
    }
    for stream, column in (("image_fixed", "fixed"), ("image_wrist", "wrist")):
        data, offsets = _blobs(picked[stream])
        frames[f"observation.images.{column}.data"] = data
        frames[f"observation.images.{column}.offsets"] = offsets
    return frames


def _features(frames: dict[str, np.ndarray]) -> dict:
    return {
        name: {"dtype": str(arr.dtype), "shape": list(arr.shape[1:]) or [1]}
        for name, arr in frames.items()
    }


def _write_jsonl(path: Path, rows: list[dict]) -> None:
    path.write_text(
        "".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8"
    )


def convert(mcap_path: str | Path, out_dir: str | Path, *, allow_unsuccessful: bool = False) -> dict:
    """MCAP 을 분할·검사해 통과한 에피소드만 데이터셋으로 승격한다. 요약 dict 를 돌려준다."""
    out = Path(out_dir)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f"출력 디렉터리가 비어 있지 않습니다: {out}")

    episodes, warnings = split_episodes(read_mcap(mcap_path))
    reports = sanity_check.check_episodes(episodes, allow_unsuccessful=allow_unsuccessful)

    (out / "meta").mkdir(parents=True, exist_ok=True)
    promoted: list[dict] = []
    rejected: list[dict] = []
    tasks: dict[str, int] = {}
    features: dict = {}
    total_frames = 0

    for episode, report in zip(episodes, reports):
        start, end = episode.start, episode.end or {}
        trace = {
            key: start.get(key)
            for key in ("order_id", "episode_id", "robot_id", "bay_id", "attempt")
        }
        if not report.passed:
            rejected.append({**trace, "status": episode.status, "reasons": report.errors})
            continue

        index = len(promoted)
        task = str(start.get("task_prompt") or "pack item from tray to conveyor")
        try:
            frames = build_frames(episode, index, total_frames)
        except Exception as error:  # 한 에피소드의 손상이 배치 전체를 멈추지 않게 한다
            rejected.append({**trace, "status": episode.status, "reasons": [f"변환 실패: {error!r}"]})
            continue
        task_index = tasks.setdefault(task, len(tasks))
        length = len(frames["frame_index"])
        frames["task_index"] = np.full(length, task_index, dtype=np.int64)
        features = _features(frames)

        chunk = out / "data" / f"chunk-{index // CHUNK_SIZE:03d}"
        chunk.mkdir(parents=True, exist_ok=True)
        np.savez(chunk / f"episode_{index:06d}.npz", **frames)

        meta = {
            "episode_index": index,
            "length": length,
            "tasks": [task],
            **trace,
            "success": end.get("success"),
            "success_source": end.get("success_source"),
            "policy_version": start.get("policy_version"),
            "git_commit": start.get("git_commit"),
            "env": start.get("env"),
            "intervention_frames": int(frames["is_human_intervention"].sum()),
            "sanity": report.metrics,
        }
        (chunk / f"episode_{index:06d}.json").write_text(
            json.dumps({**meta, "features": features}, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        promoted.append(meta)
        total_frames += length

    info = {
        "codebase_version": "v2.0",
        "storage_format": "npz",
        "fps": FPS,
        "robot_type": "omx_pack",
        "total_episodes": len(promoted),
        "total_frames": total_frames,
        "total_tasks": len(tasks),
        "total_chunks": (len(promoted) + CHUNK_SIZE - 1) // CHUNK_SIZE,
        "chunks_size": CHUNK_SIZE,
        "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.npz",
        "splits": {"train": f"0:{len(promoted)}"},
        "features": features,
    }
    (out / "meta" / "info.json").write_text(
        json.dumps(info, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    _write_jsonl(out / "meta" / "episodes.jsonl", promoted)
    _write_jsonl(out / "meta" / "rejected.jsonl", rejected)
    _write_jsonl(
        out / "meta" / "tasks.jsonl", [{"task_index": i, "task": t} for t, i in tasks.items()]
    )
    return {
        "total_episodes": len(episodes),
        "promoted": len(promoted),
        "rejected": len(rejected),
        "total_frames": total_frames,
        "warnings": warnings,
        "rejections": rejected,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="20Hz MCAP → LeRobot v2 레이아웃 변환")
    parser.add_argument("mcap")
    parser.add_argument("out_dir")
    parser.add_argument("--allow-unsuccessful", action="store_true",
                        help="디버그 전용: success 가 true 가 아닌 에피소드도 승격")
    args = parser.parse_args(argv)
    try:
        summary = convert(args.mcap, args.out_dir, allow_unsuccessful=args.allow_unsuccessful)
    except (OSError, McapError) as error:
        print(f"변환 실패: {error}", file=sys.stderr)
        return 2
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary["promoted"] else 1


if __name__ == "__main__":
    sys.exit(main())
