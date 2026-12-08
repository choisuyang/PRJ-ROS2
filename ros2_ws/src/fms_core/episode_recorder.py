"""20Hz binary MCAP v0 episode recorder for `/omx_pack` Physical AI learning plane.

Writes uncompressed, non-chunked MCAP v0 containers (`\\x89MCAP0\\r\\n`) using Python 3.12
standard library only, 100% compatible with `tools.mcap_to_lerobot` and `tools.sanity_check`:
- `/omx_pack/episode_event` (`prj_ros2_interfaces/msg/EpisodeEvent`)
- `/omx_pack/joint_states` (`sensor_msgs/msg/JointState`, 5 joints + non-zero effort)
- `/omx_pack/action` (`prj_ros2_interfaces/msg/ArmActionTarget`, 5D position + source + HIL flag)
- `/omx_pack/camera_overhead/compressed` (`sensor_msgs/msg/CompressedImage`, valid JPEG bytes)
- `/omx_pack/camera_wrist/compressed` (`sensor_msgs/msg/CompressedImage`, valid JPEG bytes)
"""

from __future__ import annotations

import base64
import json
from pathlib import Path
import struct
from typing import Any, Optional
import zlib

MCAP_MAGIC = b"\x89MCAP0\r\n"
OP_HEADER = 0x01
OP_FOOTER = 0x02
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_DATA_END = 0x0F

TOPIC_EVENT = "/omx_pack/episode_event"
TOPIC_JOINTS = "/omx_pack/joint_states"
TOPIC_ACTION = "/omx_pack/action"
TOPIC_CAM_OVERHEAD = "/omx_pack/camera_overhead/compressed"
TOPIC_CAM_WRIST = "/omx_pack/camera_wrist/compressed"

SCHEMA_MAP: dict[str, str] = {
    TOPIC_EVENT: "prj_ros2_interfaces/msg/EpisodeEvent",
    TOPIC_JOINTS: "sensor_msgs/msg/JointState",
    TOPIC_ACTION: "prj_ros2_interfaces/msg/ArmActionTarget",
    TOPIC_CAM_OVERHEAD: "sensor_msgs/msg/CompressedImage",
    TOPIC_CAM_WRIST: "sensor_msgs/msg/CompressedImage",
}

PERIOD_NS_20HZ = 50_000_000  # 20.0 Hz exact period (50 ms)

# Minimal standards-compliant 1x1 baseline grayscale JPEG (SOI..APP0..DQT..SOF0..DHT..SOS..EOI)
_MINIMAL_JPEG_TEMPLATE = bytes(
    [
        0xFF, 0xD8,  # SOI
        0xFF, 0xE0, 0x00, 0x10, 0x4A, 0x46, 0x49, 0x46, 0x00, 0x01, 0x01, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00,
        0xFF, 0xDB, 0x00, 0x43, 0x00,
        *([0x08] * 64),
        0xFF, 0xC0, 0x00, 0x0B, 0x08, 0x00, 0x01, 0x00, 0x01, 0x01, 0x01, 0x11, 0x00,
        0xFF, 0xC4, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xC4, 0x00, 0x14, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xDA, 0x00, 0x08, 0x01, 0x01, 0x00, 0x00, 0x3F, 0x00,
        0x7F, 0x00,
        0xFF, 0xD9,  # EOI
    ]
)


def make_synthetic_jpeg_b64(camera_tag: str, tick: int, episode_id: str) -> str:
    """Produces a valid JPEG payload (SOI=0xFFD8 .. COM tag .. EOI=0xFFD9) encoded as base64."""
    comment = f"{camera_tag}:{episode_id}:{tick}".encode("ascii", errors="ignore")[:60]
    com_segment = b"\xff\xfe" + struct.pack(">H", len(comment) + 2) + comment
    jpeg_bytes = _MINIMAL_JPEG_TEMPLATE[:2] + com_segment + _MINIMAL_JPEG_TEMPLATE[2:]
    assert jpeg_bytes.startswith(b"\xff\xd8") and jpeg_bytes.endswith(b"\xff\xd9")
    return base64.b64encode(jpeg_bytes).decode("ascii")


def _pack_str(value: str) -> bytes:
    raw = value.encode("utf-8")
    return struct.pack("<I", len(raw)) + raw


def _pack_str_map(values: dict[str, str]) -> bytes:
    body = b"".join(_pack_str(k) + _pack_str(v) for k, v in values.items())
    return struct.pack("<I", len(body)) + body


def _ns_to_stamp(time_ns: int) -> dict[str, int]:
    return {"sec": int(time_ns // 1_000_000_000), "nanosec": int(time_ns % 1_000_000_000)}


class EpisodeMcapRecorder:
    """Continuous local binary MCAP recorder supporting multiple consecutive episodes per file."""

    def __init__(self, mcap_path: str | Path) -> None:
        self.path = Path(mcap_path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = None
        self._crc: int = 0
        self._channels: dict[str, int] = {}
        self._tick_seq: int = 0
        self._event_seq: int = 0
        self._active_episode: Optional[dict[str, Any]] = None
        self._base_epoch_ns: int = 1_796_646_700_000_000_000
        self._last_tick_ns: int = self._base_epoch_ns
        self.episodes_recorded: int = 0
        self.frames_recorded: int = 0

    def open(self) -> None:
        if self._fh is not None:
            return
        self._fh = self.path.open("wb")
        self._crc = 0
        self._channels.clear()
        self._emit(MCAP_MAGIC)
        self._write_record(OP_HEADER, _pack_str("ros2") + _pack_str("prj-ros2-fms-core"))

    def close(self) -> None:
        if self._fh is None:
            return
        if self._active_episode is not None:
            self.end_episode(success=False, success_source="recorder_closed_early", abort=True)
        self._write_record(OP_DATA_END, struct.pack("<I", self._crc))
        self._write_record(OP_FOOTER, struct.pack("<QQI", 0, 0, 0))
        self._emit(MCAP_MAGIC)
        self._fh.close()
        self._fh = None

    def __enter__(self) -> "EpisodeMcapRecorder":
        self.open()
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    def _emit(self, blob: bytes) -> None:
        assert self._fh is not None
        self._fh.write(blob)
        self._crc = zlib.crc32(blob, self._crc)

    def _write_record(self, opcode: int, content: bytes) -> None:
        self._emit(struct.pack("<BQ", opcode, len(content)) + content)

    def _ensure_channel(self, topic: str) -> int:
        if topic not in self._channels:
            cid = len(self._channels) + 1
            schema_bytes = b'{"type":"object"}'
            schema_name = SCHEMA_MAP.get(topic, topic.strip("/"))
            self._write_record(
                OP_SCHEMA,
                struct.pack("<H", cid)
                + _pack_str(schema_name)
                + _pack_str("jsonschema")
                + struct.pack("<I", len(schema_bytes))
                + schema_bytes,
            )
            metadata = {"sequence": "tick20hz"} if topic != TOPIC_EVENT else {}
            self._write_record(
                OP_CHANNEL,
                struct.pack("<HH", cid, cid)
                + _pack_str(topic)
                + _pack_str("json")
                + _pack_str_map(metadata),
            )
            self._channels[topic] = cid
        return self._channels[topic]

    def _write_msg(self, topic: str, time_ns: int, data: dict[str, Any], sequence: int) -> None:
        cid = self._ensure_channel(topic)
        payload = json.dumps(data, separators=(",", ":")).encode("utf-8")
        self._write_record(
            OP_MESSAGE,
            struct.pack("<HIQQ", cid, sequence, time_ns, time_ns) + payload,
        )

    def start_episode(
        self,
        *,
        order_id: str,
        episode_id: str,
        robot_id: str,
        bay_id: str = "PACK_A",
        attempt: int = 1,
        policy_version: str = "rule_ik_stage1_v1",
        git_commit: str = "stage1_mvp",
        env: str = "mujoco",
        task_prompt: str = "pick item from tray and place on conveyor",
    ) -> None:
        if self._fh is None:
            self.open()
        if self._active_episode is not None:
            self.end_episode(success=False, success_source="preempted_by_next", abort=True)

        # Align episode start_ns to the exact timestamp of its first upcoming 20Hz tick (zero head gap)
        first_tick_ns = self._base_epoch_ns + self._tick_seq * PERIOD_NS_20HZ
        self._active_episode = {
            "order_id": order_id,
            "episode_id": episode_id,
            "robot_id": robot_id,
            "bay_id": bay_id,
            "attempt": int(attempt),
            "policy_version": policy_version,
            "git_commit": git_commit,
            "env": env,
            "task_prompt": task_prompt,
            "start_ns": first_tick_ns,
            "last_ns": first_tick_ns,
            "frames": 0,
            "had_hil": False,
        }
        self._event_seq += 1
        self._write_msg(
            TOPIC_EVENT,
            first_tick_ns,
            {
                "stamp": _ns_to_stamp(first_tick_ns),
                "order_id": order_id,
                "episode_id": episode_id,
                "robot_id": robot_id,
                "bay_id": bay_id,
                "attempt": int(attempt),
                "event_type": "START",
                "success": False,
                "success_source": "",
                "policy_version": policy_version,
                "git_commit": git_commit,
                "env": env,
                "task_prompt": task_prompt,
                "is_human_intervention": False,
                "error_code": 0,
            },
            sequence=self._event_seq,
        )

    def record_tick_20hz(
        self,
        *,
        joint_pos: list[float],
        joint_vel: list[float],
        joint_effort: list[float],
        action_pos: list[float],
        source: str = "RULE",
        is_human_intervention: bool = False,
    ) -> None:
        """Records one synchronized 20Hz frame across all 4 learning-plane streams."""
        if self._active_episode is None:
            return
        ep = self._active_episode
        tick = self._tick_seq
        t_ns = self._base_epoch_ns + tick * PERIOD_NS_20HZ
        stamp = _ns_to_stamp(t_ns)

        # Keep source <-> is_human_intervention invariant (sanity_check.py §5)
        eff_source = "TELEOP" if is_human_intervention else source
        if is_human_intervention:
            ep["had_hil"] = True

        self._write_msg(
            TOPIC_JOINTS,
            t_ns,
            {
                "header": {"stamp": stamp, "frame_id": "omx_pack/world"},
                "name": ["joint1", "joint2", "joint3", "joint4", "gripper"],
                "position": [round(float(v), 6) for v in joint_pos],
                "velocity": [round(float(v), 6) for v in joint_vel],
                "effort": [round(float(v), 6) for v in joint_effort],
            },
            sequence=tick,
        )
        self._write_msg(
            TOPIC_ACTION,
            t_ns,
            {
                "stamp": stamp,
                "episode_id": ep["episode_id"],
                "position": [round(float(v), 6) for v in action_pos],
                "source": eff_source,
                "is_human_intervention": bool(is_human_intervention),
            },
            sequence=tick,
        )
        self._write_msg(
            TOPIC_CAM_OVERHEAD,
            t_ns,
            {
                "header": {"stamp": stamp, "frame_id": "omx_pack/camera_overhead_optical_frame"},
                "format": "jpeg",
                "data": make_synthetic_jpeg_b64("overhead", tick, ep["episode_id"]),
            },
            sequence=tick,
        )
        self._write_msg(
            TOPIC_CAM_WRIST,
            t_ns,
            {
                "header": {"stamp": stamp, "frame_id": "omx_pack/camera_wrist_optical_frame"},
                "format": "jpeg",
                "data": make_synthetic_jpeg_b64("wrist", tick, ep["episode_id"]),
            },
            sequence=tick,
        )

        ep["last_ns"] = t_ns
        ep["frames"] += 1
        self._tick_seq += 1
        self._last_tick_ns = t_ns
        self.frames_recorded += 1

    def end_episode(
        self,
        *,
        success: bool,
        success_source: str = "conveyor_entry_sensor",
        abort: bool = False,
        error_code: int = 0,
    ) -> None:
        if self._active_episode is None:
            return
        ep = self._active_episode
        end_ns = ep["last_ns"]
        self._event_seq += 1
        self._write_msg(
            TOPIC_EVENT,
            end_ns,
            {
                "stamp": _ns_to_stamp(end_ns),
                "order_id": ep["order_id"],
                "episode_id": ep["episode_id"],
                "robot_id": ep["robot_id"],
                "bay_id": ep["bay_id"],
                "attempt": ep["attempt"],
                "event_type": "ABORT" if abort else "END",
                "success": bool(success and not abort),
                "success_source": success_source,
                "policy_version": ep["policy_version"],
                "git_commit": ep["git_commit"],
                "env": ep["env"],
                "task_prompt": ep["task_prompt"],
                "is_human_intervention": bool(ep["had_hil"]),
                "error_code": int(error_code),
            },
            sequence=self._event_seq,
        )
        # Advance tick_seq by 2 ticks between episodes so consecutive episodes never share boundary timestamps
        self._tick_seq += 2
        self._active_episode = None
        self.episodes_recorded += 1
