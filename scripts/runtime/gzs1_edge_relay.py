#!/usr/bin/env python3
"""Multi-host GZS1 edge relay with Cristian/NTP CLOCK_MONOTONIC translation and SimClock freshness gate.

Runs on a remote client host so unmodified hardware-mode client software connects to
127.0.0.1:<local_port_base + offset> while the simulator runs on another host (default B1:
SSH loopback tunnel; opt-in B2: direct RFC1918 LAN IP). Zero external dependencies (pure stdlib ZMTP 3.0).
"""

from __future__ import annotations

import argparse
import asyncio
import collections
import math
import os
import signal
import socket
import statistics
import struct
import subprocess
import sys
import time

GZS1_MAGIC = 0x31535A47   # "GZS1"
GZS1_VERSION = 1
GZS1_HEADER_BYTES = 32
GZS1_TYPE_LIDAR_SCAN = 2
GZS1_HEADER_FLAG_ACQ_TIME_VALID = 0x0001
GZS1_TYPE_SIM_CLOCK = 9
GZS1_TYPE_WHEEL_CMD = 101
GZS1_TYPE_ARM_CMD = 102
GZCS_MAGIC = 0x53435A47   # "GZCS" Cristian clock-sync probe

ZMTP_GREETING = (
    b"\xff\x00\x00\x00\x00\x00\x00\x00\x00\x7f"
    + b"\x03\x00"
    + b"NULL"
    + (b"\x00" * 16)
    + b"\x00"
    + (b"\x00" * 31)
)

DEFAULT_STREAM_OFFSETS = (-1, 0, 10, 11, 20, 25, 26, 32, 45)
DEFAULT_CMD_OFFSETS = (1, 33)
CAMERA_STREAM_OFFSETS = (36, 37, 40)
LIFT_FALLBACK_STREAM_OFFSET = 30
LIFT_FALLBACK_CMD_OFFSET = 31


def _encode_zmtp_frame(flags: int, payload: bytes) -> bytes:
    if len(payload) < 256:
        return bytes((flags, len(payload))) + payload
    return bytes((flags | 0x02,)) + struct.pack(">Q", len(payload)) + payload


def _make_ready_frame(socket_type: str) -> bytes:
    stype = socket_type.encode("ascii")
    prop = b"\x0bSocket-Type" + struct.pack(">I", len(stype)) + stype
    return _encode_zmtp_frame(0x04, b"\x05READY" + prop)


async def _read_zmtp_frame(reader: asyncio.StreamReader) -> tuple[int, bytes] | None:
    try:
        hdr = await reader.readexactly(1)
    except (asyncio.IncompleteReadError, ConnectionError, OSError):
        return None
    flags = hdr[0]
    try:
        if flags & 0x02:
            size = struct.unpack(">Q", await reader.readexactly(8))[0]
        else:
            size = (await reader.readexactly(1))[0]
        payload = await reader.readexactly(size)
    except (asyncio.IncompleteReadError, ConnectionError, OSError):
        return None
    return (flags & ~0x02), payload


class ClockOffsetEstimator:
    """Sliding-window min-RTT Cristian/NTP monotonic clock-offset estimator with slew clamping.

    Estimates delta_mono_ns = t_mono_sim - t_mono_client so:
      sim_stamp   = client_stamp + delta_mono_ns
      client_stamp = sim_stamp - delta_mono_ns
    """

    def __init__(self, window_size: int = 8, max_slew_ppm: float = 500.0) -> None:
        self._window: collections.deque[tuple[int, int]] = collections.deque(maxlen=max(1, window_size))
        self._max_slew_ppm = max(1.0, float(max_slew_ppm))
        self._offset_ns: int = 0
        self._locked: bool = False
        self._last_update_ns: int = 0
        self._best_rtt_ns: int = 0
        self._sample_count: int = 0

    @property
    def locked(self) -> bool:
        return self._locked

    @property
    def offset_ns(self) -> int:
        return self._offset_ns

    @property
    def best_rtt_ns(self) -> int:
        return self._best_rtt_ns

    @property
    def sample_count(self) -> int:
        return self._sample_count

    def observe(self, t1_client_ns: int, t2_sim_ns: int, t3_sim_ns: int, t4_client_ns: int) -> tuple[int, int]:
        """Ingest one 4-timestamp Cristian sample; return (smoothed_offset_ns, rtt_ns)."""
        rtt_ns = max(0, (t4_client_ns - t1_client_ns) - max(0, t3_sim_ns - t2_sim_ns))
        raw_offset_ns = ((t2_sim_ns - t1_client_ns) + (t3_sim_ns - t4_client_ns)) // 2
        self._window.append((rtt_ns, raw_offset_ns))
        self._sample_count += 1
        best_rtt, target_offset = min(self._window, key=lambda pair: pair[0])
        self._best_rtt_ns = best_rtt
        if not self._locked:
            self._offset_ns = target_offset
            self._locked = True
            self._last_update_ns = t4_client_ns
            return self._offset_ns, rtt_ns
        dt_ns = max(1_000_000, t4_client_ns - self._last_update_ns)
        max_step = max(1, int((dt_ns * self._max_slew_ppm) / 1_000_000.0))
        diff = target_offset - self._offset_ns
        if abs(diff) > max_step:
            self._offset_ns += max_step if diff > 0 else -max_step
        else:
            self._offset_ns = target_offset
        self._last_update_ns = t4_client_ns
        return self._offset_ns, rtt_ns


class SimClockFreshnessGate:
    """Rejects outbound commands when SimClock (GZS1 type=9) is missing, stale, or frozen while unpaused."""

    def __init__(self, stale_timeout_ms: float = 100.0, require_sim_clock: bool = True) -> None:
        self._stale_ns = int(round(max(1.0, stale_timeout_ms) * 1_000_000.0))
        self._require = require_sim_clock
        self._have_clock = False
        self._last_rx_wall_ns = 0
        self._last_sim_time_ns = -1
        self._last_advance_wall_ns = 0
        self._paused = False
        self.refused_count = 0

    def observe(self, sim_time_ns: int, paused: bool, now_wall_ns: int) -> None:
        if not self._have_clock or sim_time_ns != self._last_sim_time_ns or paused:
            self._last_advance_wall_ns = now_wall_ns
        self._have_clock = True
        self._last_rx_wall_ns = now_wall_ns
        self._last_sim_time_ns = sim_time_ns
        self._paused = paused

    def check(self, now_wall_ns: int) -> tuple[bool, str]:
        if not self._require:
            return True, "ok"
        if not self._have_clock:
            self.refused_count += 1
            return False, "no SimClock frame received yet"
        rx_age_ns = now_wall_ns - self._last_rx_wall_ns
        if rx_age_ns > self._stale_ns:
            self.refused_count += 1
            return False, f"SimClock silent for {rx_age_ns / 1e6:.1f} ms (limit {self._stale_ns / 1e6:.1f} ms)"
        if self._paused:
            self.refused_count += 1
            return False, "SimClock reports simulation paused"
        stall_ns = now_wall_ns - self._last_advance_wall_ns
        if stall_ns > self._stale_ns:
            self.refused_count += 1
            return False, f"SimClock sim_time_ns stalled for {stall_ns / 1e6:.1f} ms"
        return True, "ok"


def parse_gzs1_header(frame: bytes) -> tuple[int, int, int, int, int, int] | None:
    """Return (msg_type, sensor_id, seq, stamp_mono_ns, payload_bytes, flags) or None if not GZS1 v1."""
    if len(frame) < GZS1_HEADER_BYTES:
        return None
    magic, version, msg_type, sensor_id, flags, seq, stamp_mono_ns, payload_bytes, _reserved = struct.unpack_from(
        "<IHHHHIqII", frame, 0
    )
    if magic != GZS1_MAGIC or version != GZS1_VERSION or payload_bytes != len(frame) - GZS1_HEADER_BYTES:
        return None
    return msg_type, sensor_id, seq, stamp_mono_ns, payload_bytes, flags


def parse_sim_clock_payload(frame: bytes) -> tuple[int, bool] | None:
    """Parse GZS1 type=9 SimClock frame -> (sim_time_ns, paused) or None."""
    hdr = parse_gzs1_header(frame)
    if hdr is None or hdr[0] != GZS1_TYPE_SIM_CLOCK or hdr[4] != 16:
        return None
    sim_time_ns, paused_u32, _ = struct.unpack_from("<qII", frame, GZS1_HEADER_BYTES)
    return sim_time_ns, paused_u32 != 0


def translate_gzs1_frame(frame: bytes, delta_mono_ns: int, direction: str) -> bytes:
    """Shift GZS1 CLOCK_MONOTONIC timestamps between simulator and remote client epochs.

    delta_mono_ns = t_mono_sim - t_mono_client.
      direction == 'sim_to_client': subtract delta_mono_ns (also shifts LiDAR scan_start/end_ns
        and clears GZS1_HEADER_FLAG_ACQ_TIME_VALID even when delta_mono_ns == 0).
      direction == 'client_to_sim': add delta_mono_ns.
    """
    hdr = parse_gzs1_header(frame)
    if hdr is None:
        return frame
    msg_type, _, _, stamp_mono_ns, payload_bytes, flags = hdr
    clear_acq_flag = (
        direction == "sim_to_client"
        and msg_type == GZS1_TYPE_LIDAR_SCAN
        and (flags & GZS1_HEADER_FLAG_ACQ_TIME_VALID) != 0
    )
    if delta_mono_ns == 0 and not clear_acq_flag:
        return frame
    shift = -delta_mono_ns if direction == "sim_to_client" else delta_mono_ns
    out = bytearray(frame)
    if clear_acq_flag:
        struct.pack_into("<H", out, 10, flags & ~GZS1_HEADER_FLAG_ACQ_TIME_VALID)
    if delta_mono_ns != 0:
        struct.pack_into("<q", out, 16, max(1, stamp_mono_ns + shift))
        if direction == "sim_to_client" and msg_type == GZS1_TYPE_LIDAR_SCAN and payload_bytes >= 48:
            scan_start_ns, scan_end_ns = struct.unpack_from("<qq", frame, GZS1_HEADER_BYTES)
            dur_ns = max(0, scan_end_ns - scan_start_ns)
            new_end = max(1, scan_end_ns + shift)
            new_start = max(1, new_end - dur_ns)
            struct.pack_into("<qq", out, GZS1_HEADER_BYTES, new_start, new_end)
    return bytes(out)


def probe_clock_sync_once(host: str, port: int, timeout_s: float = 2.0) -> tuple[int, int, int, int]:
    """Perform one stdlib ZMTP 3.0 REQ/REP Cristian clock-sync probe against GazeboSimLinkBridge."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(timeout_s)
    try:
        sock.connect((host, port))
        sock.sendall(ZMTP_GREETING)

        def recv_exact(n: int) -> bytes:
            buf = bytearray()
            while len(buf) < n:
                chunk = sock.recv(n - len(buf))
                if not chunk:
                    raise ConnectionError("clock_sync peer closed")
                buf.extend(chunk)
            return bytes(buf)

        peer_g = recv_exact(64)
        if len(peer_g) != 64 or peer_g[0] != 0xFF:
            raise ConnectionError("invalid ZMTP greeting on clock_sync")
        sock.sendall(_make_ready_frame("REQ"))
        # Drain peer READY command frame.
        fl = recv_exact(1)[0]
        sz = struct.unpack(">Q", recv_exact(8))[0] if (fl & 0x02) else recv_exact(1)[0]
        recv_exact(sz)

        t1_ns = time.monotonic_ns()
        req_body = struct.pack("<Iq", GZCS_MAGIC, t1_ns)
        # ZMTP 3.0 REQ sends empty delimiter frame (MORE=0x01) + body frame (0x00).
        sock.sendall(_encode_zmtp_frame(0x01, b"") + _encode_zmtp_frame(0x00, req_body))

        reply_body = b""
        while True:
            rfl = recv_exact(1)[0]
            rsz = struct.unpack(">Q", recv_exact(8))[0] if (rfl & 0x02) else recv_exact(1)[0]
            part = recv_exact(rsz)
            if rfl & 0x04:
                continue
            if (rfl & 0x01) == 0:
                reply_body = part
                break
        t4_ns = time.monotonic_ns()
        if len(reply_body) != 28:
            raise ValueError(f"unexpected clock_sync reply len={len(reply_body)}")
        magic, echo_t1, t2_ns, t3_ns = struct.unpack("<Iqqq", reply_body)
        if magic != GZCS_MAGIC or echo_t1 != t1_ns:
            raise ValueError("clock_sync magic/t1 mismatch")
        return t1_ns, t2_ns, t3_ns, t4_ns
    finally:
        sock.close()


def run_drift_probe(host: str, clock_sync_port: int, duration_s: float, interval_s: float = 1.0) -> int:
    """Measure cross-host CLOCK_MONOTONIC offset, RTT error bound, and drift over duration_s seconds."""
    est = ClockOffsetEstimator(window_size=8, max_slew_ppm=500.0)
    samples: list[tuple[float, int, int, int]] = []  # (elapsed_s, raw_off_ns, smoothed_off_ns, rtt_ns)
    t_start = time.monotonic()
    while True:
        now = time.monotonic()
        elapsed = now - t_start
        if elapsed > duration_s and len(samples) >= 2:
            break
        try:
            t1, t2, t3, t4 = probe_clock_sync_once(host, clock_sync_port, timeout_s=2.0)
            raw_off = ((t2 - t1) + (t3 - t4)) // 2
            smooth_off, rtt_ns = est.observe(t1, t2, t3, t4)
            samples.append((elapsed, raw_off, smooth_off, rtt_ns))
            if len(samples) == 1 or len(samples) % 30 == 0:
                print(
                    f"[gzs1_edge_relay] DRIFT_SAMPLE n={len(samples)} t={elapsed:.1f}s "
                    f"offset_ms={smooth_off / 1e6:.3f} rtt_ms={rtt_ns / 1e6:.3f}",
                    flush=True,
                )
        except Exception as exc:
            print(f"[gzs1_edge_relay] DRIFT_PROBE_WARN t={elapsed:.1f}s err={exc}", file=sys.stderr, flush=True)
        sleep_rem = min(interval_s, max(0.0, (t_start + duration_s) - time.monotonic()))
        if elapsed >= duration_s:
            break
        if sleep_rem > 0:
            time.sleep(sleep_rem)

    if len(samples) < 2:
        print("[gzs1_edge_relay] FATAL: insufficient clock-sync samples", file=sys.stderr)
        return 1

    rtts_ms = [s[3] / 1e6 for s in samples]
    rtts_sorted = sorted(rtts_ms)
    p95_rtt = rtts_sorted[min(len(rtts_sorted) - 1, int(0.95 * len(rtts_sorted)))]
    raw_offs = [s[1] for s in samples]
    base_off = samples[0][1]
    rel_us = [(o - base_off) / 1e3 for o in raw_offs]
    times_s = [s[0] for s in samples]
    # Ordinary least squares slope (us/s == ppm).
    t_mean = statistics.mean(times_s)
    y_mean = statistics.mean(rel_us)
    denom = sum((t - t_mean) ** 2 for t in times_s)
    slope_ppm = (sum((t - t_mean) * (y - y_mean) for t, y in zip(times_s, rel_us)) / denom) if denom > 1e-9 else 0.0
    residuals_us = [y - (y_mean + slope_ppm * (t - t_mean)) for t, y in zip(times_s, rel_us)]
    span_s = max(1e-6, times_s[-1] - times_s[0])
    total_drift_us = slope_ppm * span_s
    residual_rms_us = math.sqrt(statistics.mean(r * r for r in residuals_us))
    print(
        f"CLOCK_DRIFT_PROOF: samples={len(samples)} span_s={span_s:.1f} "
        f"initial_offset_s={base_off / 1e9:.6f} "
        f"rtt_min_ms={min(rtts_ms):.3f} rtt_med_ms={statistics.median(rtts_ms):.3f} "
        f"rtt_p95_ms={p95_rtt:.3f} rtt_max_ms={max(rtts_ms):.3f} "
        f"half_rtt_bound_ms={min(rtts_ms) / 2.0:.3f} "
        f"drift_ppm={slope_ppm:.3f} total_drift_us={total_drift_us:.1f} "
        f"residual_rms_us={residual_rms_us:.1f}",
        flush=True,
    )
    return 0


async def _bridge_zmtp_channel(
    c_reader: asyncio.StreamReader,
    c_writer: asyncio.StreamWriter,
    sim_host: str,
    sim_port: int,
    is_cmd_channel: bool,
    estimator: ClockOffsetEstimator,
    gate: SimClockFreshnessGate,
) -> None:
    try:
        s_reader, s_writer = await asyncio.open_connection(sim_host, sim_port)
    except OSError:
        c_writer.close()
        await c_writer.wait_closed()
        return

    for w in (c_writer, s_writer):
        sock = w.get_extra_info("socket")
        if sock is not None:
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass

    async def pipe_dir(
        src: asyncio.StreamReader, dst: asyncio.StreamWriter, direction: str
    ) -> None:
        try:
            greet = await src.readexactly(64)
            dst.write(greet)
            await dst.drain()
            while True:
                item = await _read_zmtp_frame(src)
                if item is None:
                    break
                flags, payload = item
                if (flags & 0x04) == 0 and len(payload) >= GZS1_HEADER_BYTES:
                    if direction == "sim_to_client":
                        clk = parse_sim_clock_payload(payload)
                        if clk is not None:
                            gate.observe(clk[0], clk[1], time.monotonic_ns())
                        payload = translate_gzs1_frame(payload, estimator.offset_ns, "sim_to_client")
                    elif is_cmd_channel:
                        fresh, why = gate.check(time.monotonic_ns())
                        if not fresh:
                            if gate.refused_count == 1 or gate.refused_count % 200 == 0:
                                print(
                                    f"[gzs1_edge_relay] REFUSED outbound cmd (count={gate.refused_count}): {why}",
                                    file=sys.stderr,
                                    flush=True,
                                )
                            continue
                        payload = translate_gzs1_frame(payload, estimator.offset_ns, "client_to_sim")
                dst.write(_encode_zmtp_frame(flags, payload))
                await dst.drain()
        except (asyncio.IncompleteReadError, ConnectionError, OSError, asyncio.CancelledError):
            pass

    t1 = asyncio.create_task(pipe_dir(c_reader, s_writer, "client_to_sim"))
    t2 = asyncio.create_task(pipe_dir(s_reader, c_writer, "sim_to_client"))
    try:
        await asyncio.gather(t1, t2)
    finally:
        for t in (t1, t2):
            if not t.done():
                t.cancel()
        for w in (c_writer, s_writer):
            try:
                w.close()
            except OSError:
                pass


async def _sim_clock_watcher(sim_host: str, sim_clock_port: int, gate: SimClockFreshnessGate, stop: asyncio.Event) -> None:
    """Dedicated SimClock subscriber feeding SimClockFreshnessGate even if no client subscribes to SimClock."""
    while not stop.is_set():
        writer = None
        try:
            reader, writer = await asyncio.open_connection(sim_host, sim_clock_port)
            writer.write(ZMTP_GREETING)
            await writer.drain()
            await reader.readexactly(64)
            writer.write(_make_ready_frame("SUB"))
            await writer.drain()
            await _read_zmtp_frame(reader)
            writer.write(_encode_zmtp_frame(0x00, b"\x01"))
            await writer.drain()
            while not stop.is_set():
                item = await asyncio.wait_for(_read_zmtp_frame(reader), timeout=0.5)
                if item is None:
                    break
                flags, payload = item
                if (flags & 0x04) == 0:
                    clk = parse_sim_clock_payload(payload)
                    if clk is not None:
                        gate.observe(clk[0], clk[1], time.monotonic_ns())
        except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError):
            await asyncio.sleep(0.1)
        finally:
            if writer is not None:
                try:
                    writer.close()
                except OSError:
                    pass


async def _clock_sync_loop(
    sim_host: str, clock_sync_port: int, estimator: ClockOffsetEstimator, stop: asyncio.Event
) -> None:
    loop = asyncio.get_running_loop()
    while not stop.is_set():
        try:
            t1, t2, t3, t4 = await loop.run_in_executor(None, probe_clock_sync_once, sim_host, clock_sync_port, 0.5)
            estimator.observe(t1, t2, t3, t4)
        except Exception:
            pass
        try:
            await asyncio.wait_for(stop.wait(), timeout=1.0)
        except asyncio.TimeoutError:
            continue


async def run_edge_relay(args: argparse.Namespace) -> int:
    ssh_proc: subprocess.Popen | None = None
    sim_host = args.sim_host
    sim_base = args.sim_port_base
    local_base = args.local_port_base
    stream_offsets = set(DEFAULT_STREAM_OFFSETS)
    cmd_offsets = set(DEFAULT_CMD_OFFSETS)
    if getattr(args, "enable_cameras", False):
        stream_offsets.update(CAMERA_STREAM_OFFSETS)
    if getattr(args, "enable_lift_fallback", False):
        stream_offsets.add(LIFT_FALLBACK_STREAM_OFFSET)
        cmd_offsets.add(LIFT_FALLBACK_CMD_OFFSET)
    active_offsets = sorted(stream_offsets | cmd_offsets)

    estimator = ClockOffsetEstimator(window_size=8, max_slew_ppm=500.0)
    gate = SimClockFreshnessGate(stale_timeout_ms=args.stale_timeout_ms, require_sim_clock=True)
    stop_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, stop_event.set)
        except NotImplementedError:
            pass

    sync_task: asyncio.Task | None = None
    clk_task: asyncio.Task | None = None
    servers: list[asyncio.AbstractServer] = []
    active_tasks: set[asyncio.Task] = set()

    def track(coro) -> None:
        t = asyncio.create_task(coro)
        active_tasks.add(t)
        t.add_done_callback(active_tasks.discard)

    try:
        if args.ssh_host:
            if stop_event.is_set():
                return 0
            # B1 multi-host default: tunnel remote loopback ports over SSH onto ephemeral local tunnel ports.
            tunnel_base = args.ssh_tunnel_base
            ssh_cmd = [
                "ssh", "-N", "-o", "BatchMode=yes", "-o", "ExitOnForwardFailure=yes",
                "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=3",
            ]
            for off in list(active_offsets) + [44]:
                ssh_cmd.extend(["-L", f"127.0.0.1:{tunnel_base + off}:127.0.0.1:{sim_base + off}"])
            ssh_cmd.append(args.ssh_host)
            ssh_proc = subprocess.Popen(ssh_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            sim_host = "127.0.0.1"
            sim_base = tunnel_base
            # Wait for SSH tunnel clock_sync port to bind; fail closed on timeout or stop signal.
            deadline = time.monotonic() + 10.0
            tunnel_ready = False
            while time.monotonic() < deadline and not stop_event.is_set():
                if ssh_proc.poll() is not None:
                    err = ssh_proc.stderr.read().decode("utf-8", errors="replace") if ssh_proc.stderr else ""
                    print(f"[gzs1_edge_relay] FATAL: ssh tunnel failed: {err.strip()}", file=sys.stderr)
                    return 1
                try:
                    s = socket.create_connection(("127.0.0.1", sim_base + 44), timeout=0.2)
                    s.close()
                    tunnel_ready = True
                    break
                except OSError:
                    try:
                        await asyncio.wait_for(stop_event.wait(), timeout=0.1)
                    except asyncio.TimeoutError:
                        pass
            if stop_event.is_set():
                return 0
            if not tunnel_ready:
                print(
                    f"[gzs1_edge_relay] FATAL: ssh tunnel timed out waiting for clock_sync port 127.0.0.1:{sim_base + 44}",
                    file=sys.stderr,
                )
                return 1

        sync_task = asyncio.create_task(_clock_sync_loop(sim_host, sim_base + 44, estimator, stop_event))
        clk_task = asyncio.create_task(_sim_clock_watcher(sim_host, sim_base - 1, gate, stop_event))
        for off in active_offsets:
            is_cmd = off in cmd_offsets
            srv = await asyncio.start_server(
                lambda r, w, sp=sim_base + off, ic=is_cmd: track(
                    _bridge_zmtp_channel(r, w, sim_host, sp, ic, estimator, gate)
                ),
                host="127.0.0.1",
                port=local_base + off,
                reuse_address=True,
            )
            servers.append(srv)
        if args.ready_file:
            tmp = f"{args.ready_file}.tmp.{os.getpid()}"
            with open(tmp, "w", encoding="utf-8") as fh:
                fh.write("READY\n")
            os.replace(tmp, args.ready_file)
        print(
            f"[gzs1_edge_relay] RUNNING local=127.0.0.1:{local_base} -> sim={sim_host}:{sim_base} "
            f"stale_ms={args.stale_timeout_ms}",
            flush=True,
        )
        await stop_event.wait()
    finally:
        stop_event.set()
        bg_tasks = [t for t in (sync_task, clk_task) if t is not None]
        for t in bg_tasks:
            t.cancel()
        for t in list(active_tasks):
            t.cancel()
        for srv in servers:
            srv.close()
        if bg_tasks or active_tasks:
            await asyncio.gather(*bg_tasks, *list(active_tasks), return_exceptions=True)
        for srv in servers:
            try:
                await asyncio.wait_for(srv.wait_closed(), timeout=0.5)
            except (OSError, asyncio.TimeoutError):
                pass
        if ssh_proc is not None:
            if ssh_proc.poll() is None:
                ssh_proc.terminate()
                try:
                    ssh_proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    ssh_proc.kill()
                    ssh_proc.wait(timeout=1)
            if ssh_proc.stderr is not None:
                try:
                    ssh_proc.stderr.close()
                except OSError:
                    pass
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sim-host", default="127.0.0.1", help="Simulator host IP (B2 direct RFC1918 or 127.0.0.1).")
    p.add_argument("--ssh-host", default="", help="B1 multi-host SSH target (forwards remote loopback ports).")
    p.add_argument("--ssh-tunnel-base", type=int, default=31550, help="Local tunnel base port when --ssh-host is set.")
    p.add_argument("--sim-port-base", type=int, default=26550, help="Robot port_base on simulator host.")
    p.add_argument("--local-port-base", type=int, default=26550, help="Local 127.0.0.1 port_base for client software.")
    p.add_argument("--stale-timeout-ms", type=float, default=100.0, help="SimClock freshness gate limit (ms).")
    p.add_argument("--ready-file", default="", help="Write READY atomically once bound.")
    p.add_argument("--enable-cameras", action="store_true", help="Also relay camera frame/catalog ports (+36, +37, +40).")
    p.add_argument("--enable-lift-fallback", action="store_true", help="Also relay Wave 2 lift fallback ports (+30, +31).")
    p.add_argument("--probe-drift-s", type=float, default=0.0, help="Run clock-sync drift probe for N seconds and exit.")
    p.add_argument("--probe-interval-s", type=float, default=1.0, help="Seconds between drift probe samples.")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        if args.probe_drift_s > 0.0:
            return run_drift_probe(args.sim_host, args.sim_port_base + 44, args.probe_drift_s, args.probe_interval_s)
        return asyncio.run(run_edge_relay(args))
    except OSError as exc:
        print(f"[gzs1_edge_relay] FATAL: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
