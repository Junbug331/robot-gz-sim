"""Linux PTY and Unix control-socket daemon for VirtualIoBoardModel."""

from __future__ import annotations

import errno
import fcntl
import json
import os
from pathlib import Path
import pty
import select
import socket
import termios
import threading
import time
import tty
from typing import Any, Callable, Dict, List, Optional

from .model import VirtualIoBoardModel
from .protocol import DEFAULT_UID_HEX, parse_uid_hex


def _now_ms() -> int:
    return int(time.monotonic() * 1000.0)


def _set_nonblocking(fd: int) -> None:
    flags = fcntl.fcntl(fd, fcntl.F_GETFL)
    fcntl.fcntl(fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)


def _safe_unlink(path: Optional[Path]) -> None:
    if path is None:
        return
    try:
        path.unlink()
    except FileNotFoundError:
        pass
    except OSError:
        pass


class VirtualIoBoardDaemon:
    """Runs VirtualIoBoardModel attached to a Linux PTY symlink and a Unix control socket."""

    def __init__(
        self,
        pty_link: Path,
        control_socket: Optional[Path] = None,
        state_file: Optional[Path] = None,
        uid_hex: str = DEFAULT_UID_HEX,
        clock_ms: Callable[[], int] = _now_ms,
        lamp_bounce_enabled: bool = False,
        lamp_bounce_sw0_delay_ms: int = 60,
        lamp_bounce_sw1_delay_ms: int = 550,
        lamp_bounce_pulse_ms: int = 40,
    ) -> None:
        self.pty_link = Path(pty_link)
        self.control_socket = Path(control_socket) if control_socket is not None else None
        self.state_file = Path(state_file) if state_file is not None else None
        self._clock_ms = clock_ms
        self.model = VirtualIoBoardModel(
            uid=parse_uid_hex(uid_hex),
            now_ms=self._clock_ms(),
            lamp_bounce_enabled=lamp_bounce_enabled,
            lamp_bounce_sw0_delay_ms=lamp_bounce_sw0_delay_ms,
            lamp_bounce_sw1_delay_ms=lamp_bounce_sw1_delay_ms,
            lamp_bounce_pulse_ms=lamp_bounce_pulse_ms,
        )

        self._master_fd: Optional[int] = None
        self._slave_fd: Optional[int] = None
        self._slave_path: Optional[str] = None
        self._ctrl_sock: Optional[socket.socket] = None
        self._stop_event = threading.Event()
        self._ready_event = threading.Event()
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None

    @property
    def attached(self) -> bool:
        return self._master_fd is not None

    @property
    def slave_path(self) -> Optional[str]:
        return self._slave_path

    def _attach_pty(self) -> None:
        if self._master_fd is not None:
            return
        master_fd, slave_fd = pty.openpty()
        try:
            tty.setraw(slave_fd, termios.TCSANOW)
            attrs = termios.tcgetattr(slave_fd)
            attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
            attrs[2] |= termios.CLOCAL | termios.CREAD
            attrs[2] &= ~termios.HUPCL
            termios.tcsetattr(slave_fd, termios.TCSANOW, attrs)
            _set_nonblocking(master_fd)
            slave_path = os.ttyname(slave_fd)
            try:
                os.chmod(slave_path, 0o666)
            except OSError:
                pass
            self.pty_link.parent.mkdir(parents=True, exist_ok=True)
            _safe_unlink(self.pty_link)
            os.symlink(slave_path, self.pty_link)
        except Exception:
            os.close(master_fd)
            os.close(slave_fd)
            raise
        self._master_fd = master_fd
        self._slave_fd = slave_fd
        self._slave_path = slave_path
        self.model.rx.reset()

    def _detach_pty(self) -> None:
        _safe_unlink(self.pty_link)
        if self._master_fd is not None:
            try:
                os.close(self._master_fd)
            except OSError:
                pass
            self._master_fd = None
        if self._slave_fd is not None:
            try:
                os.close(self._slave_fd)
            except OSError:
                pass
            self._slave_fd = None
        self._slave_path = None
        self.model.rx.reset()
        self.model.host_control = False
        self.model._update_leds(self.model.uptime_ms(self._clock_ms()))

    def _open_control_socket(self) -> None:
        if self.control_socket is None:
            return
        self.control_socket.parent.mkdir(parents=True, exist_ok=True)
        _safe_unlink(self.control_socket)
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.bind(str(self.control_socket))
        sock.listen(8)
        sock.setblocking(False)
        self._ctrl_sock = sock

    def _write_frame(self, frame: bytes) -> None:
        if self._master_fd is None:
            return
        try:
            written = os.write(self._master_fd, frame)
            if written != len(frame):
                self.model.tx_dropped = (self.model.tx_dropped + 1) & 0xFFFF
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                self.model.tx_dropped = (self.model.tx_dropped + 1) & 0xFFFF
            elif exc.errno == errno.EIO:
                pass
            else:
                self.model.tx_dropped = (self.model.tx_dropped + 1) & 0xFFFF

    def _publish_state_file(self) -> None:
        if self.state_file is None:
            return
        snap = self.snapshot()
        self.state_file.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.state_file.with_suffix(self.state_file.suffix + ".tmp")
        tmp.write_text(json.dumps(snap, indent=2) + "\n", encoding="utf-8")
        os.replace(tmp, self.state_file)

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            out = self.model.state_dict(self._clock_ms())
            out["attached"] = self.attached
            out["pty_link"] = str(self.pty_link)
            out["slave_path"] = self._slave_path
            return out

    def execute_command(self, req: Dict[str, Any]) -> Dict[str, Any]:
        cmd = str(req.get("cmd", "")).strip().lower()
        now = self._clock_ms()
        with self._lock:
            if cmd == "status":
                pass
            elif cmd == "press":
                sw = int(req["sw"])
                duration_ms = int(req.get("duration_ms", 50))
                ev = self.model.press_switch(sw, now, duration_ms=duration_ms)
                if ev is not None:
                    self._write_frame(ev)
            elif cmd == "toggle":
                sw = int(req["sw"])
                ev = self.model.toggle_switch(sw, now)
                if ev is not None:
                    self._write_frame(ev)
            elif cmd == "set_switch":
                sw = int(req["sw"])
                pressed = bool(req["pressed"])
                ev = self.model.set_switch(sw, pressed, now)
                if ev is not None:
                    self._write_frame(ev)
            elif cmd == "disconnect":
                self._detach_pty()
            elif cmd == "reconnect":
                self._attach_pty()
            elif cmd == "reboot":
                self.model.reboot(now)
            elif cmd in ("lamp_bounce", "lamp-bounce"):
                self.model.set_lamp_bounce(
                    bool(req.get("enabled", True)),
                    led=req.get("led"),
                    sw0_delay_ms=req.get("sw0_delay_ms"),
                    sw1_delay_ms=req.get("sw1_delay_ms"),
                    pulse_ms=req.get("pulse_ms"),
                )
            elif cmd == "shutdown":
                self._stop_event.set()
            else:
                return {"ok": False, "error": f"unknown command '{cmd}'"}

            state = self.model.state_dict(now)
            state["attached"] = self.attached
            state["pty_link"] = str(self.pty_link)
            state["slave_path"] = self._slave_path
        self._publish_state_file()
        return {"ok": True, "state": state}

    def _handle_control_client(self, conn: socket.socket) -> None:
        try:
            conn.settimeout(1.0)
            chunks: List[bytes] = []
            while True:
                data = conn.recv(4096)
                if not data:
                    break
                chunks.append(data)
                if b"\n" in data or sum(len(c) for c in chunks) > 65536:
                    break
            raw = b"".join(chunks).decode("utf-8", errors="replace").strip()
            if not raw:
                resp: Dict[str, Any] = {"ok": False, "error": "empty request"}
            else:
                try:
                    req = json.loads(raw)
                    if not isinstance(req, dict):
                        resp = {"ok": False, "error": "request must be a JSON object"}
                    else:
                        resp = self.execute_command(req)
                except (ValueError, KeyError, TypeError) as exc:
                    resp = {"ok": False, "error": str(exc)}
            conn.sendall((json.dumps(resp) + "\n").encode("utf-8"))
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def start(self) -> None:
        self._attach_pty()
        self._open_control_socket()
        self._publish_state_file()
        self._ready_event.set()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=2.0)
        self.cleanup()

    def cleanup(self) -> None:
        with self._lock:
            self._detach_pty()
            if self._ctrl_sock is not None:
                try:
                    self._ctrl_sock.close()
                except OSError:
                    pass
                self._ctrl_sock = None
            _safe_unlink(self.control_socket)

    def serve_forever(self) -> None:
        if not self._ready_event.is_set():
            self.start()
        try:
            last_state_publish_ms = self._clock_ms()
            while not self._stop_event.is_set():
                rlist: List[Any] = []
                master_fd = self._master_fd
                if master_fd is not None:
                    rlist.append(master_fd)
                if self._ctrl_sock is not None:
                    rlist.append(self._ctrl_sock)

                try:
                    readable, _, _ = select.select(rlist, [], [], 0.005)
                except (OSError, ValueError):
                    if self._stop_event.is_set():
                        break
                    continue

                now = self._clock_ms()
                state_dirty = False

                if self._ctrl_sock is not None and self._ctrl_sock in readable:
                    try:
                        conn, _ = self._ctrl_sock.accept()
                        self._handle_control_client(conn)
                    except OSError:
                        pass

                if master_fd is not None and master_fd in readable:
                    with self._lock:
                        if self._master_fd == master_fd:
                            try:
                                data = os.read(master_fd, 512)
                            except OSError as exc:
                                data = b""
                                if exc.errno not in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                                    pass
                            if data:
                                replies = self.model.feed_bytes(data, now)
                                for frame in replies:
                                    self._write_frame(frame)
                                state_dirty = True

                with self._lock:
                    unsol = self.model.tick(now)
                    for frame in unsol:
                        self._write_frame(frame)
                    if unsol:
                        state_dirty = True

                if self.state_file is not None and (state_dirty or now - last_state_publish_ms >= 200):
                    self._publish_state_file()
                    last_state_publish_ms = now
        finally:
            self.cleanup()

    def start_background(self, ready_timeout_s: float = 2.0) -> None:
        self.start()
        self._thread = threading.Thread(target=self.serve_forever, name="virtual-io-board", daemon=True)
        self._thread.start()
        self._ready_event.wait(timeout=ready_timeout_s)


def send_control_command(socket_path: Path, payload: Dict[str, Any], timeout_s: float = 2.0) -> Dict[str, Any]:
    """Send one JSON command to a running VirtualIoBoardDaemon over its Unix socket."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.settimeout(timeout_s)
        sock.connect(str(socket_path))
        sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
        chunks: List[bytes] = []
        while True:
            data = sock.recv(4096)
            if not data:
                break
            chunks.append(data)
            if b"\n" in data:
                break
    raw = b"".join(chunks).decode("utf-8", errors="replace").strip()
    if not raw:
        raise RuntimeError("empty response from virtual I/O board control socket")
    return json.loads(raw)
