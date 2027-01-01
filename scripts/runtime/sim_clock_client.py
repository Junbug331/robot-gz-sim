#!/usr/bin/env python3
"""Lightweight stdlib GZS1 SimClock subscriber for runtime helper pacing under fast-forward.

Subscribes to GazeboSimLinkBridge's MSG_SIM_CLOCK ZMTP PUB socket (port 26549 + slot*100)
and exposes both synchronous (`SimClockClient`) and asyncio (`AsyncSimClockClient`) helpers
for `now_s()` and `sleep_s(duration_s)` in simulated time.

When no endpoint is configured (or if the clock stream is unavailable), callers fall back
cleanly to wall-clock time without blocking or raising.
"""

from __future__ import annotations

import asyncio
import math
import os
import socket
import struct
import sys
import threading
import time
from typing import Callable

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from gzs1_edge_relay import parse_sim_clock_payload

ZMTP_GREETING = (
    b"\xff\x00\x00\x00\x00\x00\x00\x00\x00\x7f"
    + b"\x03\x00"
    + b"NULL"
    + (b"\x00" * 16)
    + b"\x00"
    + (b"\x00" * 31)
)


def parse_host_port(spec: str) -> tuple[str, int]:
    """Parse 'host:port' or 'tcp://host:port' into (host, port)."""
    raw = (spec or "").strip()
    if raw.startswith("tcp://"):
        raw = raw[len("tcp://"):]
    if ":" not in raw:
        raise ValueError(f"invalid sim-clock endpoint '{spec}' (expected host:port)")
    host, port_s = raw.rsplit(":", 1)
    if not host:
        raise ValueError(f"invalid sim-clock endpoint '{spec}' (empty host)")
    try:
        port = int(port_s)
    except ValueError as exc:
        raise ValueError(f"invalid port in sim-clock endpoint '{spec}'") from exc
    if not (1 <= port <= 65535):
        raise ValueError(f"port out of range 1..65535 in sim-clock endpoint '{spec}'")
    return host, port


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    chunks = bytearray()
    while len(chunks) < n:
        part = sock.recv(n - len(chunks))
        if not part:
            raise ConnectionError("EOF on ZMTP socket")
        chunks.extend(part)
    return bytes(chunks)


class SimClockClient:
    """Thread-backed synchronous GZS1 SimClock reader for CLI helpers (`--duration`)."""

    def __init__(self, endpoint: str | tuple[str, int]) -> None:
        self._ep = parse_host_port(endpoint) if isinstance(endpoint, str) else endpoint
        self._mtx = threading.Lock()
        self._cv = threading.Condition(self._mtx)
        self._stop = False
        self._has_clock = False
        self._sim_time_s = 0.0
        self._paused = False
        self._last_wall_s = 0.0
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def close(self) -> None:
        with self._cv:
            self._stop = True
            self._cv.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def __enter__(self) -> "SimClockClient":
        self.start()
        return self

    def __exit__(self, *_exc) -> None:
        self.close()

    def observe(self, sim_time_ns: int, paused: bool) -> None:
        with self._cv:
            self._has_clock = True
            self._sim_time_s = float(sim_time_ns) * 1e-9
            self._paused = bool(paused)
            self._last_wall_s = time.monotonic()
            self._cv.notify_all()

    def _run(self) -> None:
        while True:
            with self._mtx:
                if self._stop:
                    return
            sock: socket.socket | None = None
            try:
                sock = socket.create_connection(self._ep, timeout=1.0)
                sock.settimeout(0.25)
                sock.sendall(ZMTP_GREETING)
                _recv_exact(sock, 64)
                prop = b"\x0bSocket-Type" + struct.pack(">I", 3) + b"SUB"
                ready = bytes((0x04, len(b"\x05READY" + prop))) + b"\x05READY" + prop
                sock.sendall(ready + bytes((0x00, 1, 0x01)))
                fl = _recv_exact(sock, 1)[0]
                sz = struct.unpack(">Q", _recv_exact(sock, 8))[0] if (fl & 0x02) else _recv_exact(sock, 1)[0]
                _recv_exact(sock, sz)
                while True:
                    with self._mtx:
                        if self._stop:
                            return
                    try:
                        fl = _recv_exact(sock, 1)[0]
                    except socket.timeout:
                        continue
                    sz = struct.unpack(">Q", _recv_exact(sock, 8))[0] if (fl & 0x02) else _recv_exact(sock, 1)[0]
                    data = _recv_exact(sock, sz)
                    if fl & 0x04:
                        continue
                    parsed = parse_sim_clock_payload(data)
                    if parsed is not None:
                        self.observe(parsed[0], parsed[1])
            except OSError:
                time.sleep(0.1)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def wait_ready(self, timeout_s: float = 2.0) -> bool:
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._cv:
            while not self._has_clock and not self._stop:
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    return False
                self._cv.wait(timeout=min(rem, 0.05))
            return self._has_clock

    def now_s(self) -> float:
        with self._mtx:
            return self._sim_time_s if self._has_clock else time.monotonic()

    def sleep_s(self, duration_s: float, *, max_wall_s: float | None = None) -> None:
        """Sleep until `duration_s` of simulated time elapses (handles pause, reset, and fallback)."""
        dur = float(duration_s)
        if not math.isfinite(dur) or dur <= 0.0:
            return
        if not self.wait_ready(timeout_s=1.0):
            time.sleep(dur)
            return
        wall_cap = max_wall_s if max_wall_s is not None else max(30.0, dur * 20.0)
        wall_deadline = time.monotonic() + wall_cap
        with self._cv:
            prev_sim = self._sim_time_s
            elapsed_sim = 0.0
            while elapsed_sim < dur and not self._stop:
                rem_wall = wall_deadline - time.monotonic()
                if rem_wall <= 0.0:
                    return
                self._cv.wait(timeout=min(rem_wall, 0.05))
                cur_sim = self._sim_time_s
                if cur_sim > prev_sim:
                    elapsed_sim += cur_sim - prev_sim
                prev_sim = cur_sim


class AsyncSimClockClient:
    """Asyncio GZS1 SimClock tracker with sim-time `now_s()`, `sleep_s()`, and `call_later()`."""

    def __init__(self, endpoint: str | tuple[str, int] | None = None) -> None:
        self._ep = parse_host_port(endpoint) if isinstance(endpoint, str) else endpoint
        self.has_clock = False
        self.sim_time_s = 0.0
        self.paused = False
        self.rtf = 1.0
        self._last_wall_s: float | None = None
        self._last_sim_s: float | None = None
        self._tick_event = asyncio.Event()

    async def wait_ready(self, timeout_s: float = 2.0) -> bool:
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while not self.has_clock:
            rem = deadline - time.monotonic()
            if rem <= 0.0:
                return False
            ev = self._tick_event
            try:
                await asyncio.wait_for(ev.wait(), timeout=min(rem, 0.05))
            except asyncio.TimeoutError:
                pass
        return self.has_clock

    def observe(self, sim_time_ns: int, paused: bool, wall_s: float | None = None) -> None:
        now_w = time.monotonic() if wall_s is None else float(wall_s)
        sim_s = float(sim_time_ns) * 1e-9
        if self._last_wall_s is not None and self._last_sim_s is not None and not paused and not self.paused:
            dw = now_w - self._last_wall_s
            ds = sim_s - self._last_sim_s
            if dw >= 0.005 and ds >= 0.0:
                inst = max(0.1, min(20.0, ds / dw))
                self.rtf = 0.7 * self.rtf + 0.3 * inst
        self.has_clock = True
        self.sim_time_s = sim_s
        self.paused = bool(paused)
        self._last_wall_s = now_w
        self._last_sim_s = sim_s
        self._tick_event.set()
        self._tick_event = asyncio.Event()

    def now_s(self) -> float:
        if not self.has_clock:
            return time.monotonic()
        if self.paused or self._last_wall_s is None:
            return self.sim_time_s
        dt_w = max(0.0, min(0.5, time.monotonic() - self._last_wall_s))
        return self.sim_time_s + dt_w * self.rtf

    async def sleep_s(self, duration_s: float, stop: asyncio.Event | None = None) -> None:
        dur = float(duration_s)
        if not math.isfinite(dur) or dur <= 0.0:
            return
        if not self.has_clock:
            await asyncio.sleep(dur)
            return
        prev_sim = self.sim_time_s
        elapsed = 0.0
        while elapsed < dur:
            if stop is not None and stop.is_set():
                return
            rem_sim = dur - elapsed
            scale = self.rtf if (not self.paused and self.rtf > 0.1) else 1.0
            wait_w = min(0.05, max(0.001, rem_sim / scale))
            ev = self._tick_event
            try:
                await asyncio.wait_for(ev.wait(), timeout=wait_w)
            except asyncio.TimeoutError:
                pass
            cur_sim = self.sim_time_s
            if cur_sim > prev_sim:
                elapsed += cur_sim - prev_sim
            prev_sim = cur_sim

    def schedule_later(
        self,
        delay_s: float,
        callback: Callable[[], None],
        stop: asyncio.Event | None = None,
    ) -> asyncio.Task:
        async def _runner() -> None:
            await self.sleep_s(delay_s, stop=stop)
            if stop is None or not stop.is_set():
                callback()

        return asyncio.create_task(_runner())

    async def _watch(self, stop: asyncio.Event) -> None:
        assert self._ep is not None
        while not stop.is_set():
            writer: asyncio.StreamWriter | None = None
            try:
                reader, writer = await asyncio.open_connection(self._ep[0], self._ep[1])
                writer.write(ZMTP_GREETING)
                await writer.drain()
                await reader.readexactly(64)
                prop = b"\x0bSocket-Type" + struct.pack(">I", 3) + b"SUB"
                ready = bytes((0x04, len(b"\x05READY" + prop))) + b"\x05READY" + prop
                writer.write(ready + bytes((0x00, 1, 0x01)))
                await writer.drain()
                fl = (await reader.readexactly(1))[0]
                sz = struct.unpack(">Q", await reader.readexactly(8))[0] if (fl & 0x02) else (await reader.readexactly(1))[0]
                await reader.readexactly(sz)
                while not stop.is_set():
                    fl = (await reader.readexactly(1))[0]
                    sz = struct.unpack(">Q", await reader.readexactly(8))[0] if (fl & 0x02) else (await reader.readexactly(1))[0]
                    data = await reader.readexactly(sz)
                    if fl & 0x04:
                        continue
                    parsed = parse_sim_clock_payload(data)
                    if parsed is not None:
                        self.observe(parsed[0], parsed[1])
            except asyncio.CancelledError:
                raise
            except Exception:
                try:
                    await asyncio.wait_for(stop.wait(), timeout=0.2)
                except asyncio.TimeoutError:
                    pass
            finally:
                if writer is not None:
                    try:
                        writer.close()
                        await asyncio.wait_for(writer.wait_closed(), timeout=0.3)
                    except (OSError, asyncio.TimeoutError):
                        pass

    def start(self, stop: asyncio.Event) -> list[asyncio.Task]:
        if not self._ep:
            return []
        return [asyncio.create_task(self._watch(stop))]
