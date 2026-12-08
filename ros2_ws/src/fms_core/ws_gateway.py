"""Pure Python 3.12 stdlib dual HTTP static server (`dashboard/`) + RFC 6455 WebSocket gateway.

Endpoints:
- HTTP static UI: `http://127.0.0.1:8080/` (serves `dashboard/` with MIME types & path traversal guard)
- WebSocket telemetry/command: `ws://127.0.0.1:8765/ws`
  * 20 Hz simulation loop (`sim.step(0.05)`)
  * 10 Hz `safety_state` broadcast + immediate push on command
  *  5 Hz `telemetry_tick` broadcast
  * Full RFC 6455 handshake (SHA-1 `258EAFA5-E914-47DA-95CA-C5AB0DC85B11`), masking/unmasking,
    16/64-bit extended payload lengths, fragmented frames, ping/pong, close, multi-client broadcast.
- Supports `http_port=0, ws_port=0` ephemeral port binding for conflict-free automated tests
  (`actual_http_port`, `actual_ws_port`).
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import hashlib
import json
import mimetypes
from pathlib import Path
import struct
import sys
import time
from typing import Any, Awaitable, Callable, Optional
from urllib.parse import unquote, urlparse

_THIS_DIR = Path(__file__).resolve().parent
_ROS2_SRC = _THIS_DIR.parent
_REPO_ROOT = _ROS2_SRC.parent.parent
if str(_ROS2_SRC) not in sys.path:
    sys.path.insert(0, str(_ROS2_SRC))

from fms_core.fms_simulator import FMSSimulator  # noqa: E402

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
OP_CONT = 0x0
OP_TEXT = 0x1
OP_BIN = 0x2
OP_CLOSE = 0x8
OP_PING = 0x9
OP_PONG = 0xA
VALID_OPCODES = frozenset({OP_CONT, OP_TEXT, OP_BIN, OP_CLOSE, OP_PING, OP_PONG})
CONTROL_OPCODES = frozenset({OP_CLOSE, OP_PING, OP_PONG})

MAX_WS_PAYLOAD_BYTES = 65536  # 64 KB hard cap (RFC 6455 close 1009 on exceed)
MAX_JSON_DEPTH = 32           # Prevent RecursionError on deeply nested JSON payloads
DRAIN_TIMEOUT_SEC = 0.25      # Protect 20Hz loop & healthy clients from stalled slow readers


def _check_json_depth(text: str, max_depth: int = MAX_JSON_DEPTH) -> bool:
    """Fast O(n) pre-parse nesting depth scanner guarding `json.loads` against RecursionError."""
    depth = 0
    in_str = False
    escaped = False
    for ch in text:
        if in_str:
            if escaped:
                escaped = False
            elif ch == "\\":
                escaped = True
            elif ch == '"':
                in_str = False
            continue
        if ch == '"':
            in_str = True
        elif ch in "{[":
            depth += 1
            if depth > max_depth:
                return False
        elif ch in "}]":
            depth -= 1
    return True


class WSProtocolError(Exception):
    """RFC 6455 framing/protocol error carrying WebSocket close code (1002/1007/1009)."""

    def __init__(self, code: int, reason: str) -> None:
        super().__init__(reason)
        self.code = int(code)
        self.reason = reason


def encode_ws_close(code: int = 1000, reason: str = "") -> bytes:
    payload = struct.pack("!H", int(code)) + reason.encode("utf-8")[:120]
    return encode_ws_frame(payload, OP_CLOSE, masked=False)


def _is_allowed_ws_origin(origin: Optional[str], *, allow_null_origin: bool = False) -> bool:
    """Allows non-browser clients (no Origin) and loopback HTTP(S) origins.

    Rejects `Origin: null` and `file://` by default to prevent `<iframe sandbox>` CSWSH;
    pass `allow_null_origin=True` only when explicitly opting in for local file:// testing.
    """
    if origin is None or not origin.strip():
        return True
    cleaned = origin.strip().lower()
    if cleaned == "null" or cleaned.startswith("file://"):
        return bool(allow_null_origin)
    parsed = urlparse(cleaned)
    if parsed.scheme not in ("http", "https"):
        return False
    return parsed.hostname in ("127.0.0.1", "localhost", "::1")


def _ws_accept_key(sec_websocket_key: str) -> str:
    digest = hashlib.sha1((sec_websocket_key.strip() + WS_GUID).encode("ascii")).digest()
    return base64.b64encode(digest).decode("ascii")


def encode_ws_frame(payload: bytes, opcode: int = OP_TEXT, *, masked: bool = False, mask_key: bytes = b"\x12\x34\x56\x78") -> bytes:
    """Encodes a single FIN=1 RFC 6455 frame (server->client unmasked, client->server masked)."""
    b0 = 0x80 | (opcode & 0x0F)
    length = len(payload)
    mask_bit = 0x80 if masked else 0x00
    if length < 126:
        header = struct.pack("!BB", b0, mask_bit | length)
    elif length < 65536:
        header = struct.pack("!BBH", b0, mask_bit | 126, length)
    else:
        header = struct.pack("!BBQ", b0, mask_bit | 127, length)
    if masked:
        masked_payload = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))
        return header + mask_key + masked_payload
    return header + payload


async def read_ws_frame(
    reader: asyncio.StreamReader,
    *,
    expect_masked: bool = False,
    max_payload_bytes: int = MAX_WS_PAYLOAD_BYTES,
    on_ping: Optional[Callable[[bytes], Awaitable[None]]] = None,
) -> tuple[int, bytes]:
    """Reads one complete RFC 6455 message with strict protocol & payload-limit validation.

    - Rejects non-zero RSV bits, invalid/reserved opcodes, fragmented or >125B control frames,
      and (when `expect_masked=True`) unmasked client frames with WSProtocolError(1002).
    - Rejects frames or reassembled messages exceeding `max_payload_bytes` BEFORE allocating
      with WSProtocolError(1009).
    - Preserves in-progress fragment buffers when PING/PONG control frames are interleaved.
    """
    fragments: list[bytes] = []
    total_len = 0
    msg_opcode: Optional[int] = None

    while True:
        hdr = await reader.readexactly(2)
        fin = (hdr[0] & 0x80) != 0
        rsv = hdr[0] & 0x70
        opcode = hdr[0] & 0x0F
        masked = (hdr[1] & 0x80) != 0
        length = hdr[1] & 0x7F

        if rsv != 0:
            raise WSProtocolError(1002, "Non-zero RSV bits")
        if opcode not in VALID_OPCODES:
            raise WSProtocolError(1002, f"Invalid/reserved opcode 0x{opcode:x}")
        if expect_masked and not masked:
            raise WSProtocolError(1002, "Client-to-server frame must be masked")

        if length == 126:
            (length,) = struct.unpack("!H", await reader.readexactly(2))
        elif length == 127:
            (length,) = struct.unpack("!Q", await reader.readexactly(8))

        if opcode in CONTROL_OPCODES:
            if not fin:
                raise WSProtocolError(1002, "Control frame must not be fragmented")
            if length > 125:
                raise WSProtocolError(1002, "Control frame payload exceeds 125 bytes")
            mask_key = await reader.readexactly(4) if masked else b""
            data = await reader.readexactly(length) if length > 0 else b""
            if masked and length > 0:
                data = bytes(b ^ mask_key[i & 3] for i, b in enumerate(data))
            if msg_opcode is not None:
                # Interleaved control frame inside fragmented message — preserve fragments!
                if opcode == OP_PING:
                    if on_ping is not None:
                        await on_ping(data)
                    continue
                if opcode == OP_PONG:
                    continue
                return opcode, data  # OP_CLOSE terminates cleanly
            return opcode, data

        # Data frame (OP_CONT, OP_TEXT, OP_BIN)
        if msg_opcode is None:
            if opcode == OP_CONT:
                raise WSProtocolError(1002, "Unexpected continuation frame without initial fragment")
            msg_opcode = opcode
        else:
            if opcode != OP_CONT:
                raise WSProtocolError(1002, "Expected continuation frame for fragmented message")

        if length > max_payload_bytes or (total_len + length) > max_payload_bytes:
            raise WSProtocolError(1009, f"Message exceeds {max_payload_bytes} byte limit")

        mask_key = await reader.readexactly(4) if masked else b""
        data = await reader.readexactly(length) if length > 0 else b""
        if masked and length > 0:
            data = bytes(b ^ mask_key[i & 3] for i, b in enumerate(data))

        fragments.append(data)
        total_len += length
        if fin:
            return msg_opcode, b"".join(fragments)


async def _read_http_request(reader: asyncio.StreamReader) -> tuple[str, str, dict[str, str]]:
    raw = await reader.readuntil(b"\r\n\r\n")
    lines = raw.decode("iso-8859-1").split("\r\n")
    req_line = lines[0].split()
    if len(req_line) < 2:
        raise ValueError("Malformed HTTP request line")
    method, target = req_line[0].upper(), req_line[1]
    headers: dict[str, str] = {}
    for line in lines[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()
    return method, target, headers


class FMSWebGateway:
    """Dual asyncio HTTP static server (`dashboard/`) + RFC 6455 WebSocket server (`/ws`)."""

    def __init__(
        self,
        sim: Optional[FMSSimulator] = None,
        *,
        host: str = "127.0.0.1",
        http_port: int = 8080,
        ws_port: int = 8765,
        dashboard_dir: Optional[str | Path] = None,
        auto_orders: bool = False,
        tick_hz: float = 20.0,
        allow_null_origin: bool = False,
    ) -> None:
        self.sim = sim or FMSSimulator()
        self.host = host
        self._requested_http_port = int(http_port)
        self._requested_ws_port = int(ws_port)
        self.dashboard_dir = Path(dashboard_dir) if dashboard_dir else (_REPO_ROOT / "dashboard")
        self.auto_orders = auto_orders
        self.tick_hz = float(tick_hz)
        self.allow_null_origin = bool(allow_null_origin)

        self._http_server: Optional[asyncio.AbstractServer] = None
        self._ws_server: Optional[asyncio.AbstractServer] = None
        self._clients: set[asyncio.StreamWriter] = set()
        self._loop_task: Optional[asyncio.Task[None]] = None
        self._running: bool = False

    @property
    def actual_http_port(self) -> int:
        if self._http_server is None or not self._http_server.sockets:
            return 0
        return int(self._http_server.sockets[0].getsockname()[1])

    @property
    def actual_ws_port(self) -> int:
        if self._ws_server is None or not self._ws_server.sockets:
            return 0
        return int(self._ws_server.sockets[0].getsockname()[1])

    async def start(self) -> None:
        if self._running:
            return
        self._http_server = await asyncio.start_server(self._handle_http, self.host, self._requested_http_port)
        self._ws_server = await asyncio.start_server(self._handle_ws, self.host, self._requested_ws_port)
        self._running = True
        self._loop_task = asyncio.create_task(self._sim_broadcast_loop())

    async def stop(self) -> None:
        self._running = False
        if self._loop_task is not None:
            self._loop_task.cancel()
            try:
                await self._loop_task
            except asyncio.CancelledError:
                pass
            self._loop_task = None

        for writer in list(self._clients):
            try:
                writer.write(encode_ws_frame(b"", OP_CLOSE))
                await asyncio.wait_for(writer.drain(), timeout=DRAIN_TIMEOUT_SEC)
            except Exception:
                pass
            try:
                writer.close()
                if writer.transport is not None:
                    writer.transport.abort()
            except Exception:
                pass
        self._clients.clear()

        for srv in (self._ws_server, self._http_server):
            if srv is not None:
                srv.close()
                await srv.wait_closed()
        self._ws_server = None
        self._http_server = None

    async def _send_ws_json(self, writer: asyncio.StreamWriter, payload: dict[str, Any]) -> None:
        raw = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        writer.write(encode_ws_frame(raw, OP_TEXT, masked=False))
        await asyncio.wait_for(writer.drain(), timeout=DRAIN_TIMEOUT_SEC)

    async def _broadcast_json(self, payload: dict[str, Any]) -> None:
        if not self._clients:
            return
        frame = encode_ws_frame(
            json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8"),
            OP_TEXT,
            masked=False,
        )
        dead: list[asyncio.StreamWriter] = []
        for writer in list(self._clients):
            try:
                writer.write(frame)
                await asyncio.wait_for(writer.drain(), timeout=DRAIN_TIMEOUT_SEC)
            except Exception:
                dead.append(writer)
        for w in dead:
            self._clients.discard(w)
            try:
                w.close()
                if w.transport is not None:
                    w.transport.abort()
            except Exception:
                pass

    async def _sim_broadcast_loop(self) -> None:
        dt = 1.0 / self.tick_hz
        step_idx = 0
        if self.auto_orders and not self.sim.order_list:
            self.sim.create_order("RED")
            self.sim.create_order("BLUE")
        next_tick = time.monotonic()
        while self._running:
            self.sim.step(dt)
            if self.auto_orders:
                pending = sum(1 for o in self.sim.order_list if o.state.name == "CREATED")
                if pending < 2:
                    self.sim.create_order(("RED", "BLUE", "GREEN")[step_idx % 3])
            # 10 Hz safety_state (every 2 ticks at 20Hz), 5 Hz telemetry_tick (every 4 ticks at 20Hz)
            if step_idx % 2 == 0:
                await self._broadcast_json(self.sim.build_safety_state())
            if step_idx % 4 == 0:
                await self._broadcast_json(self.sim.build_telemetry_tick())
            step_idx += 1
            next_tick += dt
            now = time.monotonic()
            if now > next_tick + dt:
                next_tick = now
            await asyncio.sleep(max(0.001, next_tick - now))

    # ------------------------------------------------------------------ HTTP Static Handler
    async def _handle_http(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            method, target, _ = await asyncio.wait_for(_read_http_request(reader), timeout=5.0)
            if method not in ("GET", "HEAD"):
                writer.write(b"HTTP/1.1 405 Method Not Allowed\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
                await writer.drain()
                return

            path_part = unquote(target.split("?", 1)[0])
            if "\x00" in path_part or "\\" in path_part:
                body = b"403 Forbidden"
                hdr = (
                    f"HTTP/1.1 403 Forbidden\r\nContent-Type: text/plain\r\n"
                    f"Content-Length: {len(body)}\r\nConnection: close\r\n\r\n"
                ).encode("ascii")
                writer.write(hdr + (b"" if method == "HEAD" else body))
                await writer.drain()
                return

            if path_part == "/" or path_part == "":
                rel = "index.html"
            else:
                rel = path_part.lstrip("/")

            base = self.dashboard_dir.resolve()
            file_path = (base / rel).resolve()
            if not file_path.is_relative_to(base):
                body = b"403 Forbidden"
                hdr = (
                    f"HTTP/1.1 403 Forbidden\r\nContent-Type: text/plain\r\n"
                    f"Content-Length: {len(body)}\r\nConnection: close\r\n\r\n"
                ).encode("ascii")
                writer.write(hdr + (b"" if method == "HEAD" else body))
                await writer.drain()
                return
            if not file_path.is_file():
                body = b"404 Not Found"
                hdr = (
                    f"HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\n"
                    f"Content-Length: {len(body)}\r\nConnection: close\r\n\r\n"
                ).encode("ascii")
                writer.write(hdr + (b"" if method == "HEAD" else body))
                await writer.drain()
                return

            ctype, _ = mimetypes.guess_type(str(file_path))
            if not ctype:
                ctype = "application/octet-stream"
            if ctype.startswith("text/") or ctype in ("application/javascript", "application/json"):
                ctype += "; charset=utf-8"
            body = file_path.read_bytes()
            hdr = (
                f"HTTP/1.1 200 OK\r\nContent-Type: {ctype}\r\n"
                f"Content-Length: {len(body)}\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n"
            ).encode("ascii")
            writer.write(hdr + (b"" if method == "HEAD" else body))
            await writer.drain()
        except Exception:
            pass
        finally:
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:
                pass

    # ------------------------------------------------------------------ RFC 6455 WebSocket Handler
    async def _handle_ws(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            method, target, headers = await asyncio.wait_for(_read_http_request(reader), timeout=5.0)
            ws_key = headers.get("sec-websocket-key", "")
            upgrade = headers.get("upgrade", "").lower()
            path_only = target.split("?", 1)[0]

            if method != "GET" or upgrade != "websocket" or not ws_key or path_only not in ("/ws", "/"):
                writer.write(b"HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
                await writer.drain()
                return

            if not _is_allowed_ws_origin(headers.get("origin"), allow_null_origin=self.allow_null_origin):
                body = b"403 Origin Forbidden"
                writer.write(
                    (
                        f"HTTP/1.1 403 Forbidden\r\nContent-Type: text/plain\r\n"
                        f"Content-Length: {len(body)}\r\nConnection: close\r\n\r\n"
                    ).encode("ascii")
                    + body
                )
                await writer.drain()
                return

            accept = _ws_accept_key(ws_key)
            resp = (
                "HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
            ).encode("ascii")
            writer.write(resp)
            await writer.drain()

            self._clients.add(writer)
            # Push immediate initial snapshots upon connect
            await self._send_ws_json(writer, self.sim.build_safety_state())
            await self._send_ws_json(writer, self.sim.build_telemetry_tick())

            async def _reply_pong(ping_data: bytes) -> None:
                writer.write(encode_ws_frame(ping_data, OP_PONG))
                await asyncio.wait_for(writer.drain(), timeout=DRAIN_TIMEOUT_SEC)

            while self._running:
                opcode, data = await read_ws_frame(
                    reader,
                    expect_masked=True,
                    max_payload_bytes=MAX_WS_PAYLOAD_BYTES,
                    on_ping=_reply_pong,
                )
                if opcode == OP_CLOSE:
                    writer.write(encode_ws_close(1000, "Normal closure"))
                    await asyncio.wait_for(writer.drain(), timeout=DRAIN_TIMEOUT_SEC)
                    break
                if opcode == OP_PING:
                    await _reply_pong(data)
                    continue
                if opcode == OP_PONG:
                    continue
                if opcode == OP_TEXT:
                    try:
                        text = data.decode("utf-8")
                    except UnicodeDecodeError:
                        raise WSProtocolError(1007, "Invalid UTF-8 in text frame")
                    if not _check_json_depth(text, MAX_JSON_DEPTH):
                        ack = self.sim._ack("", "unknown", False, 501, f"JSON nesting depth exceeds {MAX_JSON_DEPTH}")
                        await self._send_ws_json(writer, ack)
                        continue
                    try:
                        cmd_obj = json.loads(text)
                    except (ValueError, RecursionError):
                        ack = self.sim._ack("", "unknown", False, 501, "Malformed JSON payload")
                        await self._send_ws_json(writer, ack)
                        continue
                    ack = self.sim.handle_ws_command(cmd_obj)
                    await self._send_ws_json(writer, ack)
                    # Push updated safety & telemetry state immediately after command
                    await self._broadcast_json(self.sim.build_safety_state())
                    await self._broadcast_json(self.sim.build_telemetry_tick())
        except WSProtocolError as err:
            try:
                writer.write(encode_ws_close(err.code, err.reason))
                await asyncio.wait_for(writer.drain(), timeout=DRAIN_TIMEOUT_SEC)
            except Exception:
                pass
        except (asyncio.IncompleteReadError, ConnectionError, asyncio.TimeoutError, asyncio.CancelledError):
            pass
        finally:
            self._clients.discard(writer)
            try:
                writer.close()
                await writer.wait_closed()
            except Exception:
                pass


def _parse_act_server(spec: Optional[str]) -> Optional[tuple[str, int]]:
    if not spec or not str(spec).strip():
        return None
    text = str(spec).strip()
    if ":" not in text:
        raise ValueError(f"--act-server must be HOST:PORT, got {spec!r}")
    host, port_str = text.rsplit(":", 1)
    return (host.strip() or "127.0.0.1", int(port_str))


async def _run_cli(args: argparse.Namespace) -> int:
    act_addr = _parse_act_server(args.act_server)
    sim = FMSSimulator(
        enable_multifleet=args.multifleet,
        act_server_addr=act_addr,
        default_pack_mode=args.pack_mode,
        sim_domain=args.sim_domain,
        packing_eval_mode=args.packing_eval_mode,
    )
    gw = FMSWebGateway(
        sim=sim,
        host=args.host,
        http_port=args.http_port,
        ws_port=args.ws_port,
        auto_orders=args.auto_orders,
        allow_null_origin=args.allow_null_origin,
    )
    await gw.start()
    print(
        f"FMSWebGateway listening: HTTP http://{args.host}:{gw.actual_http_port}/  "
        f"WS ws://{args.host}:{gw.actual_ws_port}/ws  "
        f"(multifleet={args.multifleet}, pack_mode={args.pack_mode}, domain={args.sim_domain}, act_server={act_addr})"
    )
    try:
        while True:
            await asyncio.sleep(1.0)
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass
    finally:
        await gw.stop()
        sim.close()
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="PRJ-ROS2 Stage 1-3 Dual HTTP Static (dashboard/) + RFC 6455 WebSocket Gateway"
    )
    parser.add_argument("--host", default="127.0.0.1", help="Bind address (default: 127.0.0.1)")
    parser.add_argument("--http-port", type=int, default=8080, help="HTTP static UI port (0 = ephemeral)")
    parser.add_argument("--ws-port", type=int, default=8765, help="WebSocket telemetry/command port (0 = ephemeral)")
    parser.add_argument("--auto-orders", action="store_true", help="Continuously enqueue sample orders")
    parser.add_argument("--multifleet", action="store_true", help="Enable 3-robot WHCA* multi-fleet (tb3_1~3)")
    parser.add_argument(
        "--pack-mode",
        choices=("RULE", "TELEOP", "ACT"),
        default="RULE",
        help="Initial omx_pack skill mode (default: RULE)",
    )
    parser.add_argument(
        "--sim-domain",
        choices=("clean_sim", "degraded_real_sim"),
        default="clean_sim",
        help="Initial packing domain (default: clean_sim)",
    )
    parser.add_argument(
        "--packing-eval-mode",
        choices=("fms_scenario", "mujoco_physics", "auto"),
        default="fms_scenario",
        help="Packing result evaluation source (default: fms_scenario)",
    )
    parser.add_argument(
        "--act-server",
        default=None,
        help="Optional local TCP ACT inference server address HOST:PORT (e.g. 127.0.0.1:18765)",
    )
    parser.add_argument(
        "--allow-null-origin",
        action="store_true",
        help="Allow Origin: null / file:// browser clients (disabled by default)",
    )
    args = parser.parse_args(argv)
    return asyncio.run(_run_cli(args))


if __name__ == "__main__":
    raise SystemExit(main())
