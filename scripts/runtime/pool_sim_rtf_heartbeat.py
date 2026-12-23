#!/usr/bin/env python3
"""Zero-dependency buildpool --kind sim RTF heartbeat daemon.

Passively subscribes over loopback TCP (ZMTP 3.0 NULL SUB) to either GZS1
SimClock (127.0.0.1:<26549 + slot*100>) or GZS1 ground-truth
(127.0.0.1:<26595 + slot*100>), computes rolling 1.0 s real-time factor
(delta_sim / delta_wall on CLOCK_MONOTONIC), and atomically writes
"<unix_s> <lowest_1s_rtf_of_last_10s> <mean_rtf_of_last_10s>" (or
"<unix_s> idle" when no active simulator stream is connected or between cells)
to $BUILDPOOL_SIM_RTF_FILE every <= 5 s (default 2.0 s).
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import struct
import sys
import time
from typing import Callable, Optional

GZS1_MAGIC = 0x31535A47
GZS1_VERSION = 1
GZS1_TYPE_SIM_CLOCK = 9
GZS1_HEADER_BYTES = 32
GZS1_SIM_CLOCK_PAYLOAD_BYTES = 16

BASE_SIM_CLOCK_PORT = 26549
BASE_GROUND_TRUTH_PORT = 26595
SLOT_PORT_STRIDE = 100
MAX_SLOTS = 10
MAX_ZMTP_FRAME_BYTES = 1024 * 1024

ZMTP_GREETING = (
    b"\xff\x00\x00\x00\x00\x00\x00\x00\x00\x7f"
    + b"\x03\x00"
    + b"NULL"
    + (b"\x00" * 16)
    + b"\x00"
    + (b"\x00" * 31)
)


def _encode_zmtp_frame(flags: int, payload: bytes) -> bytes:
    if len(payload) < 256:
        return bytes((flags, len(payload))) + payload
    return bytes((flags | 0x02,)) + struct.pack(">Q", len(payload)) + payload


def _make_ready_frame(socket_type: str) -> bytes:
    stype = socket_type.encode("ascii")
    prop = b"\x0bSocket-Type" + struct.pack(">I", len(stype)) + stype
    return _encode_zmtp_frame(0x04, b"\x05READY" + prop)


def _recv_exact(sock: socket.socket, count: int, deadline: float) -> bytes:
    chunks = bytearray()
    while len(chunks) < count:
        rem = deadline - time.monotonic()
        if rem <= 0.0:
            raise TimeoutError("timed out reading ZMTP stream")
        sock.settimeout(rem)
        data = sock.recv(count - len(chunks))
        if not data:
            raise ConnectionError("ZMTP peer closed connection")
        chunks.extend(data)
    return bytes(chunks)


class ZmtpSubStream:
    """Minimal stdlib ZMTP 3.0 NULL-security SUB client over loopback TCP."""

    def __init__(self, host: str, port: int, kind: str, connect_timeout_s: float = 0.25) -> None:
        self.host = host
        self.port = port
        self.kind = kind
        self.sock: Optional[socket.socket] = None
        self._connect(connect_timeout_s)

    def _connect(self, timeout_s: float) -> None:
        deadline = time.monotonic() + max(0.05, timeout_s)
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(max(0.05, deadline - time.monotonic()))
            sock.connect((self.host, self.port))
            sock.sendall(ZMTP_GREETING)
            peer_greet = _recv_exact(sock, 64, deadline)
            if len(peer_greet) != 64 or peer_greet[0] != 0xFF:
                raise ConnectionError("invalid ZMTP greeting from peer")
            sock.sendall(_make_ready_frame("SUB"))
            self._read_frame(deadline, sock)
            # ZMTP 3.0 subscribe-all (empty prefix): message frame with leading 0x01 byte.
            sock.sendall(_encode_zmtp_frame(0x00, b"\x01"))
            self.sock = sock
        except Exception:
            sock.close()
            raise

    @staticmethod
    def _read_frame(deadline: float, sock: socket.socket) -> tuple[int, bytes]:
        flags = _recv_exact(sock, 1, deadline)[0]
        if flags & 0x02:
            size = struct.unpack(">Q", _recv_exact(sock, 8, deadline))[0]
        else:
            size = _recv_exact(sock, 1, deadline)[0]
        if size > MAX_ZMTP_FRAME_BYTES:
            raise ConnectionError(f"ZMTP frame exceeds cap ({size} bytes)")
        return flags, _recv_exact(sock, size, deadline)

    def recv_message(self, timeout_s: float) -> Optional[bytes]:
        if self.sock is None:
            raise ConnectionError("ZMTP socket is closed")
        deadline = time.monotonic() + max(0.0, timeout_s)
        while True:
            rem = max(0.0, deadline - time.monotonic())
            ready, _, _ = select.select([self.sock], [], [], rem)
            if not ready:
                return None
            read_deadline = max(deadline, time.monotonic()) + 0.5
            flags, body = self._read_frame(read_deadline, self.sock)
            if flags & 0x04:
                if timeout_s <= 0.0 or time.monotonic() >= deadline:
                    return None
                continue
            return body

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None


def decode_sim_clock_frame(buf: bytes) -> tuple[int, bool]:
    """Decode GZS1 SimClock (type=9) payload -> (sim_time_ns, paused)."""
    expected_len = GZS1_HEADER_BYTES + GZS1_SIM_CLOCK_PAYLOAD_BYTES
    if len(buf) != expected_len:
        raise ValueError(f"bad SimClock length {len(buf)} (expected {expected_len})")
    magic, ver, mtype, _sid, _flags, _seq, _stamp_ns, pbytes, _res = struct.unpack_from("<IHHHHIqII", buf, 0)
    if magic != GZS1_MAGIC or ver != GZS1_VERSION or mtype != GZS1_TYPE_SIM_CLOCK or pbytes != GZS1_SIM_CLOCK_PAYLOAD_BYTES:
        raise ValueError(f"bad SimClock header magic={magic:#x} ver={ver} type={mtype} pbytes={pbytes}")
    sim_time_ns, paused, _payload_res = struct.unpack_from("<qII", buf, GZS1_HEADER_BYTES)
    if sim_time_ns < 0:
        raise ValueError(f"negative SimClock sim_time_ns={sim_time_ns}")
    return sim_time_ns, paused != 0


def decode_ground_truth_frame(buf: bytes) -> int:
    """Decode GZS1 ground-truth JSON payload -> sim_time_ns."""
    doc = json.loads(buf.decode("utf-8"))
    if not isinstance(doc, dict) or "sim_time_ns" not in doc:
        raise ValueError("ground-truth JSON missing sim_time_ns")
    raw = doc["sim_time_ns"]
    if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(float(raw)):
        raise ValueError(f"invalid ground-truth sim_time_ns={raw!r}")
    sim_time_ns = int(raw)
    if sim_time_ns < 0:
        raise ValueError(f"negative ground-truth sim_time_ns={sim_time_ns}")
    return sim_time_ns


class RollingRtfTracker:
    """Computes rolling 1 s RTF and tracks lowest 1 s and mean RTF over the last 10 s."""

    def __init__(self, window_s: float = 1.0, horizon_s: float = 10.0) -> None:
        if not math.isfinite(window_s) or window_s <= 0.0:
            raise ValueError(f"window_s must be > 0 (got {window_s})")
        if not math.isfinite(horizon_s) or horizon_s < window_s:
            raise ValueError(f"horizon_s must be >= window_s (got {horizon_s} < {window_s})")
        self.window_s = float(window_s)
        self.horizon_s = float(horizon_s)
        self._samples: deque[tuple[float, float]] = deque()
        self._horizon_samples: deque[tuple[float, float]] = deque()
        self._rtf_history: deque[tuple[float, float]] = deque()
        self._last_wall_s: Optional[float] = None
        self._last_sim_s: Optional[float] = None

    def reset(self) -> None:
        self._samples.clear()
        self._horizon_samples.clear()
        self._rtf_history.clear()
        self._last_wall_s = None
        self._last_sim_s = None

    def _prune_history(self, now_wall_s: float) -> None:
        cutoff = now_wall_s - self.horizon_s
        while self._rtf_history and self._rtf_history[0][0] < cutoff:
            self._rtf_history.popleft()

    def _prune_horizon_samples(self, now_wall_s: float) -> None:
        horizon_min = self.horizon_s - 1e-9
        while len(self._horizon_samples) >= 2 and (now_wall_s - self._horizon_samples[1][0]) >= horizon_min:
            self._horizon_samples.popleft()

    def add_sample(self, wall_s: float, sim_s: float) -> Optional[float]:
        """Record (wall_s, sim_s) in seconds; returns latest 1 s RTF once a window completes."""
        if not (math.isfinite(wall_s) and math.isfinite(sim_s)) or sim_s < 0.0:
            return None
        if self._last_wall_s is not None and wall_s <= self._last_wall_s:
            return None
        if self._last_sim_s is not None and sim_s < self._last_sim_s:
            # Simulation restarted (e.g. next cell on the same slot); discard prior cell history.
            self.reset()

        window_min = self.window_s - 1e-9
        while len(self._samples) >= 2 and (wall_s - self._samples[1][0]) >= window_min:
            self._samples.popleft()

        rtf_1s: Optional[float] = None
        if self._samples and (wall_s - self._samples[0][0]) >= window_min:
            wall_dt = wall_s - self._samples[0][0]
            sim_dt = sim_s - self._samples[0][1]
            if wall_dt > 0.0 and sim_dt >= 0.0:
                rtf_1s = sim_dt / wall_dt
                self._rtf_history.append((wall_s, rtf_1s))
                self._prune_history(wall_s)

        self._samples.append((wall_s, sim_s))
        self._horizon_samples.append((wall_s, sim_s))
        self._prune_horizon_samples(wall_s)
        self._last_wall_s = wall_s
        self._last_sim_s = sim_s
        return rtf_1s

    def lowest_1s_rtf(self, now_wall_s: float) -> Optional[float]:
        """Return minimum 1 s RTF recorded within [now_wall_s - horizon_s, now_wall_s], or None."""
        if not math.isfinite(now_wall_s):
            return None
        self._prune_history(now_wall_s)
        if not self._rtf_history:
            return None
        return min(val for _, val in self._rtf_history)

    def mean_horizon_rtf(self, now_wall_s: float) -> Optional[float]:
        """Return mean RTF over [now_wall_s - horizon_s, now_wall_s], or None if no 1 s window completed."""
        if not math.isfinite(now_wall_s):
            return None
        self._prune_history(now_wall_s)
        if not self._rtf_history:
            return None
        self._prune_horizon_samples(now_wall_s)
        if len(self._horizon_samples) >= 2:
            wall_dt = self._horizon_samples[-1][0] - self._horizon_samples[0][0]
            sim_dt = self._horizon_samples[-1][1] - self._horizon_samples[0][1]
            if wall_dt > 0.0 and sim_dt >= 0.0:
                return sim_dt / wall_dt
        return sum(val for _, val in self._rtf_history) / len(self._rtf_history)


def format_heartbeat_line(unix_s: int, rtf: Optional[float], mean_rtf: Optional[float] = None) -> str:
    """Format one buildpool_simwatch-compatible heartbeat line."""
    epoch = int(unix_s)
    if rtf is None or not math.isfinite(rtf):
        return f"{epoch} idle\n"
    if mean_rtf is not None and math.isfinite(mean_rtf):
        return f"{epoch} {rtf:.4f} {mean_rtf:.4f}\n"
    return f"{epoch} {rtf:.4f}\n"


def atomic_write_heartbeat(
    path: Path,
    unix_s: int,
    rtf: Optional[float],
    mean_rtf: Optional[float] = None,
) -> str:
    """Atomically write the single-line RTF heartbeat file via sibling temp file + os.replace."""
    line = format_heartbeat_line(unix_s, rtf, mean_rtf)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = path.parent / f".{path.name}.tmp.{os.getpid()}"
    try:
        with open(tmp_path, "w", encoding="utf-8") as fh:
            fh.write(line)
            fh.flush()
        os.replace(tmp_path, path)
    except Exception:
        try:
            tmp_path.unlink(missing_ok=True)
        except OSError:
            pass
        raise
    return line


def _parent_alive(parent_pid: Optional[int], direct_parent: bool) -> bool:
    if parent_pid is None:
        return True
    if direct_parent:
        return os.getppid() == parent_pid
    try:
        os.kill(parent_pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def run_heartbeat_loop(
    *,
    rtf_file: Path,
    host: str = "127.0.0.1",
    sim_clock_port: int = BASE_SIM_CLOCK_PORT,
    ground_truth_port: int = BASE_GROUND_TRUTH_PORT,
    interval_s: float = 2.0,
    window_s: float = 1.0,
    horizon_s: float = 10.0,
    stale_s: float = 3.0,
    connect_timeout_s: float = 0.2,
    parent_pid: Optional[int] = None,
    stop_check: Optional[Callable[[], bool]] = None,
) -> int:
    candidates: list[tuple[str, int]] = []
    if sim_clock_port > 0:
        candidates.append(("sim_clock", sim_clock_port))
    if ground_truth_port > 0:
        candidates.append(("ground_truth", ground_truth_port))
    if not candidates:
        raise ValueError("at least one stream port must be > 0")

    direct_parent = parent_pid is not None and os.getppid() == parent_pid
    tracker = RollingRtfTracker(window_s=window_s, horizon_s=horizon_s)
    stream: Optional[ZmtpSubStream] = None
    cand_idx = 0
    last_rx_mono = 0.0
    had_active_rtf = False

    now_mono = time.monotonic()
    atomic_write_heartbeat(rtf_file, int(time.time()), None)
    last_write_mono = now_mono

    def should_stop() -> bool:
        if stop_check is not None and stop_check():
            return True
        return not _parent_alive(parent_pid, direct_parent)

    def disconnect_stream(*, write_idle_if_active: bool) -> None:
        nonlocal stream, had_active_rtf, last_write_mono
        if stream is not None:
            stream.close()
            stream = None
        tracker.reset()
        if write_idle_if_active and had_active_rtf:
            had_active_rtf = False
            atomic_write_heartbeat(rtf_file, int(time.time()), None)
            last_write_mono = time.monotonic()

    try:
        while not should_stop():
            now_mono = time.monotonic()
            rem_to_write = max(0.0, (last_write_mono + interval_s) - now_mono)

            if stream is None:
                connected = False
                for _ in range(len(candidates)):
                    if should_stop():
                        break
                    kind, port = candidates[cand_idx % len(candidates)]
                    cand_idx = (cand_idx + 1) % len(candidates)
                    try:
                        stream = ZmtpSubStream(host, port, kind, connect_timeout_s=connect_timeout_s)
                        last_rx_mono = time.monotonic()
                        connected = True
                        break
                    except OSError:
                        continue
                if not connected and not should_stop():
                    sleep_s = min(0.25, max(0.02, (last_write_mono + interval_s) - time.monotonic()))
                    time.sleep(sleep_s)
            else:
                poll_s = min(0.2, max(0.01, rem_to_write))
                try:
                    msg = stream.recv_message(poll_s)
                except (OSError, TimeoutError):
                    disconnect_stream(write_idle_if_active=True)
                    msg = None

                if msg is not None:
                    rx_mono = time.monotonic()
                    try:
                        if stream.kind == "sim_clock":
                            sim_ns, paused = decode_sim_clock_frame(msg)
                            last_rx_mono = rx_mono
                            if not paused:
                                tracker.add_sample(rx_mono, sim_ns * 1e-9)
                        else:
                            sim_ns = decode_ground_truth_frame(msg)
                            last_rx_mono = rx_mono
                            tracker.add_sample(rx_mono, sim_ns * 1e-9)
                    except (ValueError, UnicodeDecodeError):
                        disconnect_stream(write_idle_if_active=True)
                elif stream is not None and (time.monotonic() - last_rx_mono) >= stale_s:
                    disconnect_stream(write_idle_if_active=True)

            now_mono = time.monotonic()
            if (now_mono - last_write_mono) >= interval_s:
                lowest = tracker.lowest_1s_rtf(now_mono)
                mean_10s = tracker.mean_horizon_rtf(now_mono)
                had_active_rtf = lowest is not None
                atomic_write_heartbeat(rtf_file, int(time.time()), lowest, mean_10s)
                last_write_mono = now_mono
    finally:
        if stream is not None:
            stream.close()
    return 0


def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    env_slot_raw = os.environ.get("BUILDPOOL_SIM_SLOT", "0")
    try:
        env_slot = int(env_slot_raw) if env_slot_raw.strip() else 0
    except ValueError:
        env_slot = -1

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--rtf-file",
        default=os.environ.get("BUILDPOOL_SIM_RTF_FILE", ""),
        help="Path to heartbeat file (default: $BUILDPOOL_SIM_RTF_FILE).",
    )
    parser.add_argument(
        "--slot",
        type=int,
        default=env_slot,
        help="Parallel simulation slot 0..9 (default: $BUILDPOOL_SIM_SLOT or 0).",
    )
    parser.add_argument("--host", default="127.0.0.1", help="Loopback host (default: 127.0.0.1).")
    parser.add_argument(
        "--sim-clock-port",
        type=int,
        default=None,
        help="Override SimClock port (default: 26549 + slot*100; 0 disables).",
    )
    parser.add_argument(
        "--ground-truth-port",
        type=int,
        default=None,
        help="Override ground-truth port (default: 26595 + slot*100; 0 disables).",
    )
    parser.add_argument(
        "--interval-s",
        type=float,
        default=2.0,
        help="Heartbeat write interval in seconds (must be in (0, 5.0], default: 2.0).",
    )
    parser.add_argument(
        "--window-s",
        type=float,
        default=1.0,
        help="Rolling RTF measurement window in seconds (default: 1.0).",
    )
    parser.add_argument(
        "--horizon-s",
        type=float,
        default=10.0,
        help="Lookback horizon for lowest 1 s RTF in seconds (default: 10.0).",
    )
    parser.add_argument(
        "--stale-s",
        type=float,
        default=3.0,
        help="Disconnect and rotate stream after this many seconds without frames (default: 3.0).",
    )
    parser.add_argument(
        "--parent-pid",
        type=int,
        default=None,
        help="Optional parent PID; exit cleanly if this parent disappears.",
    )
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> int:
    args = parse_args(argv)
    if not args.rtf_file:
        print("[pool_sim_rtf_heartbeat] REFUSED: --rtf-file or BUILDPOOL_SIM_RTF_FILE is required", file=sys.stderr)
        return 2
    if args.slot < 0 or args.slot >= MAX_SLOTS:
        print(f"[pool_sim_rtf_heartbeat] REFUSED: invalid --slot {args.slot} (expected 0..{MAX_SLOTS - 1})", file=sys.stderr)
        return 2
    if not math.isfinite(args.interval_s) or args.interval_s <= 0.0 or args.interval_s > 5.0:
        print(f"[pool_sim_rtf_heartbeat] REFUSED: --interval-s must be in (0, 5.0] (got {args.interval_s})", file=sys.stderr)
        return 2

    shift = args.slot * SLOT_PORT_STRIDE
    sim_clock_port = (BASE_SIM_CLOCK_PORT + shift) if args.sim_clock_port is None else args.sim_clock_port
    ground_truth_port = (BASE_GROUND_TRUTH_PORT + shift) if args.ground_truth_port is None else args.ground_truth_port

    stop_flag = [False]

    def _on_signal(_signum: int, _frame: object) -> None:
        stop_flag[0] = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    return run_heartbeat_loop(
        rtf_file=Path(args.rtf_file),
        host=args.host,
        sim_clock_port=sim_clock_port,
        ground_truth_port=ground_truth_port,
        interval_s=args.interval_s,
        window_s=args.window_s,
        horizon_s=args.horizon_s,
        stale_s=args.stale_s,
        parent_pid=args.parent_pid,
        stop_check=lambda: stop_flag[0],
    )


if __name__ == "__main__":
    raise SystemExit(main())
