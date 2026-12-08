"""1단계 E2E 테스트 도구: 표준 라이브러리 WebSocket 클라이언트, 모의 게이트웨이, 헤드리스 브라우저(CDP).

설치 없이 돌아야 하므로 websockets·selenium 대신 직접 구현한다. 테스트 전용이다.
"""

from __future__ import annotations

import base64
import hashlib
import http.server
import json
import os
import shutil
import socket
import struct
import subprocess
import tempfile
import threading
import time
import urllib.request
from pathlib import Path
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[1]
DASHBOARD = ROOT / "dashboard"
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
OP_TEXT, OP_CLOSE, OP_PING, OP_PONG = 0x1, 0x8, 0x9, 0xA


def frame(opcode: int, payload: bytes, *, masked: bool, fin: bool = True) -> bytes:
    head = bytearray([(0x80 if fin else 0) | opcode])
    bit = 0x80 if masked else 0
    if len(payload) < 126:
        head.append(bit | len(payload))
    elif len(payload) < 65536:
        head += bytes([bit | 126]) + struct.pack(">H", len(payload))
    else:
        head += bytes([bit | 127]) + struct.pack(">Q", len(payload))
    if masked:
        key = os.urandom(4)
        head += key
        payload = bytes(b ^ key[i % 4] for i, b in enumerate(payload))
    return bytes(head) + payload


class FrameReader:
    """부분 수신에도 상태가 깨지지 않게 버퍼에 쌓아 두고 완성된 메시지만 꺼낸다."""

    def __init__(self, sock: socket.socket, buffered: bytes = b""):
        self.sock = sock
        self.buffer = bytearray(buffered)
        self.partial = bytearray()
        self.partial_op = None

    def _take(self):
        data = self.buffer
        if len(data) < 2:
            return None
        fin, opcode, masked, length = data[0] & 0x80, data[0] & 0x0F, data[1] & 0x80, data[1] & 0x7F
        offset = 2
        if length in (126, 127):
            size = 2 if length == 126 else 8
            if len(data) < offset + size:
                return None
            length = int.from_bytes(data[offset:offset + size], "big")
            offset += size
        key = b""
        if masked:
            key, offset = bytes(data[offset:offset + 4]), offset + 4
        if len(data) < offset + length:
            return None
        payload = bytes(data[offset:offset + length])
        del data[:offset + length]
        if masked:
            payload = bytes(b ^ key[i % 4] for i, b in enumerate(payload))
        return bool(fin), opcode, payload

    def next(self, timeout: float) -> tuple[int, bytes]:
        deadline = time.monotonic() + timeout
        while True:
            piece = self._take()
            if piece is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("WebSocket 수신 시간 초과")
                self.sock.settimeout(remaining)
                try:
                    chunk = self.sock.recv(65536)
                except socket.timeout:
                    raise TimeoutError("WebSocket 수신 시간 초과") from None
                if not chunk:
                    raise ConnectionError("WebSocket 연결 종료")
                self.buffer += chunk
                continue
            fin, opcode, payload = piece
            if opcode >= 0x8:
                return opcode, payload
            self.partial_op = opcode or self.partial_op
            self.partial += payload
            if fin:
                message, self.partial = bytes(self.partial), bytearray()
                return self.partial_op, message


def _read_head(sock: socket.socket) -> tuple[bytes, bytes]:
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = sock.recv(4096)
        if not chunk:
            raise ConnectionError("HTTP 헤더 수신 전 종료")
        data += chunk
    head, _, rest = data.partition(b"\r\n\r\n")
    return head, rest


def _accept_key(key: str) -> str:
    return base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()


class WsClient:
    """RFC 6455 §5.1 대로 클라이언트 프레임은 항상 마스킹한다. 위반 프레임은 send_bytes 로만 만든다."""

    def __init__(self, url: str, timeout: float = 10.0, origin: str | None = None, rcvbuf: int | None = None):
        parts = urlsplit(url)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if rcvbuf:  # 수신 창을 줄이려면 연결 전에 설정해야 한다
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, rcvbuf)
        self.sock.settimeout(timeout)
        self.sock.connect((parts.hostname, parts.port or 80))
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((
            f"GET {parts.path or '/'} HTTP/1.1\r\nHost: {parts.netloc}\r\nUpgrade: websocket\r\n"
            f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n"
            + (f"Origin: {origin}\r\n" if origin else "") + "\r\n"
        ).encode())
        head, rest = _read_head(self.sock)
        lines = head.decode("latin-1").split("\r\n")
        headers = {k.strip().lower(): v.strip() for k, _, v in (line.partition(":") for line in lines[1:])}
        if " 101" not in lines[0] or headers.get("sec-websocket-accept") != _accept_key(key):
            self.sock.close()
            raise ConnectionError(f"WebSocket 핸드셰이크 실패: {lines[0]}")
        self.reader = FrameReader(self.sock, rest)

    def send(self, message: dict) -> None:
        self.send_frame(OP_TEXT, json.dumps(message).encode())

    def send_frame(self, opcode: int, payload: bytes, *, fin: bool = True) -> None:
        self.send_bytes(frame(opcode, payload, masked=True, fin=fin))

    def send_bytes(self, data: bytes) -> None:
        self.sock.settimeout(10.0)
        self.sock.sendall(data)

    def close_code(self, timeout: float = 5.0) -> int | None:
        """서버가 연결을 끊을 때까지 읽는다. close 프레임의 코드, 프레임 없이 끊겼으면 None."""
        deadline = time.monotonic() + timeout
        while True:
            try:
                opcode, payload = self.reader.next(max(0.001, deadline - time.monotonic()))
            except TimeoutError:
                raise AssertionError("서버가 연결을 끊지 않음") from None
            except OSError:
                return None
            if opcode == OP_CLOSE:
                return int.from_bytes(payload[:2], "big") if len(payload) >= 2 else None

    def recv(self, timeout: float = 5.0) -> dict:
        deadline = time.monotonic() + timeout
        while True:
            opcode, payload = self.reader.next(max(0.001, deadline - time.monotonic()))
            if opcode == OP_TEXT:
                return json.loads(payload)
            if opcode == OP_PING:
                self.sock.sendall(frame(OP_PONG, payload, masked=True))
            elif opcode == OP_CLOSE:
                raise ConnectionError("서버가 close 프레임 전송")

    def close(self) -> None:
        try:
            self.sock.sendall(frame(OP_CLOSE, struct.pack(">H", 1000), masked=True))
        except OSError:
            pass
        self.sock.close()


# --------------------------------------------------------------------------- 모의 게이트웨이

class MockGateway:
    """dashboard/ 정적 서빙 + /ws. 테스트가 원하는 프레임을 그대로 브라우저에 보낸다."""

    def __init__(self):
        gateway = self
        self.clients: list[socket.socket] = []
        self.received: list[dict] = []
        self.connections = 0
        self._lock = threading.Lock()

        class Handler(http.server.SimpleHTTPRequestHandler):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=str(DASHBOARD), **kwargs)

            def log_message(self, *args):
                pass

            def do_GET(self):
                if urlsplit(self.path).path != "/ws":
                    return super().do_GET()
                self.close_connection = True
                self.connection.sendall((
                    "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                    f"Sec-WebSocket-Accept: {_accept_key(self.headers['Sec-WebSocket-Key'])}\r\n\r\n"
                ).encode())
                gateway._serve(self.connection)

        self.server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    @property
    def page_url(self) -> str:
        return f"http://127.0.0.1:{self.port}/?ws=ws://127.0.0.1:{self.port}/ws"

    def _serve(self, sock: socket.socket) -> None:
        with self._lock:
            self.clients.append(sock)
            self.connections += 1
        reader = FrameReader(sock)
        try:
            while True:
                try:
                    opcode, payload = reader.next(0.5)
                except TimeoutError:
                    continue
                if opcode == OP_CLOSE:
                    break
                if opcode == OP_TEXT:
                    self.received.append(json.loads(payload))
        except (OSError, ValueError):
            pass
        finally:
            with self._lock:
                if sock in self.clients:
                    self.clients.remove(sock)

    def broadcast(self, message: dict) -> None:
        data = frame(OP_TEXT, json.dumps(message).encode(), masked=False)
        with self._lock:
            for sock in list(self.clients):
                try:
                    sock.sendall(data)
                except OSError:
                    self.clients.remove(sock)

    def drop_clients(self) -> None:
        with self._lock:
            for sock in self.clients:
                try:
                    sock.sendall(frame(OP_CLOSE, struct.pack(">H", 1001), masked=False))
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
            self.clients.clear()

    def close(self) -> None:
        self.drop_clients()
        self.server.shutdown()
        self.server.server_close()


# --------------------------------------------------------------------------- 헤드리스 브라우저

def find_browser() -> str:
    candidates = [os.environ.get("PRJ_BROWSER", "")]
    for base in (os.environ.get("ProgramFiles(x86)"), os.environ.get("ProgramFiles"), os.environ.get("LOCALAPPDATA")):
        if base:
            candidates += [str(Path(base) / "Microsoft/Edge/Application/msedge.exe"),
                           str(Path(base) / "Google/Chrome/Application/chrome.exe")]
    candidates += [shutil.which(n) or "" for n in ("msedge", "google-chrome", "chromium", "chromium-browser")]
    for path in candidates:
        if path and Path(path).is_file():
            return path
    raise RuntimeError("Edge/Chrome 을 찾지 못함 (PRJ_BROWSER 환경변수로 지정)")


class Browser:
    """DevTools 프로토콜로 페이지 하나를 연다. errors 에 JS 예외·console.error·네트워크 오류를 모은다."""

    def __init__(self):
        self.profile = tempfile.TemporaryDirectory(prefix="prj-browser-", ignore_cleanup_errors=True)
        self.process = subprocess.Popen(
            [find_browser(), "--headless=new", "--remote-debugging-port=0",
             f"--user-data-dir={self.profile.name}", "--no-first-run", "--no-default-browser-check",
             "--disable-extensions", "--disable-sync", "--disable-background-networking",
             "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--window-size=1400,900",
             "about:blank"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.errors: list[str] = []
        self._next_id = 0
        self.page = None
        try:
            port_file = Path(self.profile.name) / "DevToolsActivePort"
            deadline = time.monotonic() + 30
            targets = []
            while not targets:
                if time.monotonic() > deadline:
                    raise RuntimeError("브라우저 DevTools 포트가 열리지 않음")
                time.sleep(0.1)
                try:
                    lines = port_file.read_text().split()
                except OSError:  # 아직 없거나 브라우저가 쓰는 중
                    lines = []
                if lines:
                    with urllib.request.urlopen(f"http://127.0.0.1:{lines[0]}/json/list", timeout=5) as reply:
                        targets = [t for t in json.load(reply) if t.get("type") == "page"]
            self.page = WsClient(targets[0]["webSocketDebuggerUrl"])
            for domain in ("Runtime", "Log", "Page"):
                self.call(domain + ".enable")
        except BaseException:
            self.close()
            raise

    def _event(self, message: dict) -> None:
        method, params = message.get("method"), message.get("params", {})
        if method == "Runtime.exceptionThrown":
            detail = params["exceptionDetails"]
            self.errors.append("예외: " + str(detail.get("exception", {}).get("description") or detail.get("text")))
        elif method == "Runtime.consoleAPICalled" and params.get("type") in ("error", "assert"):
            self.errors.append("console: " + " ".join(str(a.get("value", a.get("description"))) for a in params["args"]))
        elif method == "Log.entryAdded" and params["entry"].get("level") == "error":
            self.errors.append(f"log: {params['entry'].get('text')} {params['entry'].get('url', '')}")

    def call(self, method: str, params: dict | None = None, timeout: float = 60.0) -> dict:
        self._next_id += 1
        ident = self._next_id
        self.page.send({"id": ident, "method": method, "params": params or {}})
        deadline = time.monotonic() + timeout
        while True:
            message = self.page.recv(max(0.001, deadline - time.monotonic()))
            if message.get("id") == ident:
                if "error" in message:
                    raise RuntimeError(f"{method}: {message['error']}")
                return message.get("result", {})
            self._event(message)

    def goto(self, url: str) -> None:
        self.call("Page.navigate", {"url": url})

    def eval(self, expression: str):
        result = self.call("Runtime.evaluate",
                           {"expression": expression, "returnByValue": True, "awaitPromise": True})
        if "exceptionDetails" in result:
            raise RuntimeError(result["exceptionDetails"].get("exception", {}).get("description"))
        return result["result"].get("value")

    def wait(self, expression: str, timeout: float = 20.0, tick=None):
        """식이 참이 될 때까지 폴링한다. tick 은 폴링마다 부를 콜백(서버 프레임 송신 등)."""
        deadline = time.monotonic() + timeout
        value = None
        while time.monotonic() < deadline:
            if tick:
                tick()
            try:
                value = self.eval(expression)
            except RuntimeError as error:  # 페이지 로딩 중에는 PRJ 가 아직 없다
                value = None
                last = error
            if value:
                return value
            time.sleep(0.1)
        raise AssertionError(f"시간 초과: {expression} (마지막 값 {value!r}, 오류 {self.errors})")

    def close(self) -> None:
        if self.page:
            try:
                self.call("Browser.close", timeout=5)
            except (OSError, RuntimeError, TimeoutError):
                pass
            self.page.close()
        try:
            self.process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait(timeout=10)
        self.profile.cleanup()
