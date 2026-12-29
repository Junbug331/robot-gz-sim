#!/usr/bin/env python3
"""Unprivileged multi-robot Device-to-Device (D2D) wireless mesh simulator.

Simulates an N-robot wireless network (Wi-Fi / UWB / encrypted ZeroMQ-over-TCP D2D)
on loopback with zero root or CAP_NET_ADMIN privileges:
  - Per-robot UDP broadcast TX socket -> fans out to all peers through independent links
  - Per-ordered-pair (src -> dst) UDP unicast TX socket -> delivers to dst's UDP RX port
  - Per-ordered-pair (src -> dst) TCP peer proxy -> forwards to dst's d2d_link_port
    (cart_peers DEALER/ROUTER CURVE listener, separate from ZmqBridge d2d_pub_port) with
    realistic radio-over-TCP behavior:
      * Silent hold on blackout or out-of-range (never sends FIN/RST, accepts new connects
        silently and holds them until recovery, flushes held bytes in strict FIFO order on
        recovery, drops held bytes if an endpoint closes its own socket during blackout)
      * Separate POST /fault action="reset" for immediate TCP disconnect (AP/process restart)
      * Immediate bidirectional coupling: one-way blackout or out-of-range on either
        src->dst or dst->src stalls both directions of that TCP pair immediately
      * Pipelined timestamped delay queue (each chunk released at max(prev, t_read + delay),
        avoiding double-delay and clumping) + RFC 6298 exponential TCP RTO backoff starting
        at tcp_rto_base_ms (default 200 ms, doubling on repeated loss, capped at 4.0 s)
  - Live 3D ground-truth distance tracking from every robot's Gazebo GT ZMTP PUB socket
  - Configurable wall vs sim time base (default wall to match host-clock timers in cart_peers)
    with continuous Gazebo SimClock RTF + min_1s_rtf telemetry and shutdown summary
  - Live HTTP/JSON control & telemetry API (/health, /status, /links, /fault, /reset)
"""

from __future__ import annotations

import argparse
import asyncio
import collections
import json
import math
import os
import random
import re
import signal
import struct
import sys
import time
from dataclasses import dataclass
from typing import Any, Callable

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from d2d_link_impair import LinkImpairmentModel, ZMTP_GREETING  # noqa: E402
from fleet_seed import sha256_u32  # noqa: E402
from gzs1_edge_relay import parse_sim_clock_payload  # noqa: E402

MAX_INFLIGHT_UDP = 4096
MAX_HELD_TCP_BYTES = 4 * 1024 * 1024  # 4 MiB per direction before applying TCP backpressure
MAX_TCP_RETRANS_ATTEMPTS = 6
_QUEUE_CLOSED = object()


async def _wait_any_event(events: tuple[asyncio.Event, ...], timeout_s: float | None = None) -> None:
    """Wait until any event in events is set (or timeout_s expires)."""
    for ev in events:
        if ev.is_set():
            return
    tasks = [asyncio.create_task(ev.wait()) for ev in events]
    try:
        await asyncio.wait(tasks, timeout=timeout_s, return_when=asyncio.FIRST_COMPLETED)
    finally:
        for t in tasks:
            if not t.done():
                t.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)


async def _zmtp_subscribe_loop(
    host: str,
    port: int,
    stop: asyncio.Event,
    on_frame: Any,
) -> None:
    """Connect to a Gazebo ZMTP PUB socket (NULL security) and dispatch message payloads."""
    while not stop.is_set():
        writer: asyncio.StreamWriter | None = None
        try:
            reader, writer = await asyncio.open_connection(host, port)
            writer.write(ZMTP_GREETING)
            await writer.drain()
            await reader.readexactly(64)
            prop = b"\x0bSocket-Type" + struct.pack(">I", 3) + b"SUB"
            ready = bytes((0x04, len(b"\x05READY" + prop))) + b"\x05READY" + prop
            writer.write(ready + bytes((0x00, 1, 0x01)))
            await writer.drain()
            fl = (await reader.readexactly(1))[0]
            sz = (
                struct.unpack(">Q", await reader.readexactly(8))[0]
                if (fl & 0x02)
                else (await reader.readexactly(1))[0]
            )
            await reader.readexactly(sz)
            while not stop.is_set():
                fl = (await reader.readexactly(1))[0]
                sz = (
                    struct.unpack(">Q", await reader.readexactly(8))[0]
                    if (fl & 0x02)
                    else (await reader.readexactly(1))[0]
                )
                data = await reader.readexactly(sz)
                if fl & 0x04:
                    continue
                on_frame(data)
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


class SimTimeTracker:
    """Tracks Gazebo GZS1 SimClock (type=9), instantaneous/mean/min_1s RTF, and sim-time delays."""

    def __init__(self, endpoint: tuple[str, int] | None = None) -> None:
        self._endpoint = endpoint
        self.has_clock = False
        self.sim_time_s = 0.0
        self.paused = False
        self.rtf = 1.0
        self.min_1s_rtf: float | None = None
        self.rtf_1s_samples = 0
        self._last_wall_s: float | None = None
        self._last_sim_s: float | None = None
        self._win_wall_s: float | None = None
        self._win_sim_s: float | None = None
        self._unpaused_wall_s = 0.0
        self._unpaused_sim_s = 0.0

    def observe(self, sim_time_ns: int, paused: bool, wall_s: float | None = None) -> None:
        now_w = time.monotonic() if wall_s is None else float(wall_s)
        sim_s = float(sim_time_ns) * 1e-9
        was_paused = self.paused
        if self._last_wall_s is not None and self._last_sim_s is not None:
            dw = now_w - self._last_wall_s
            ds = sim_s - self._last_sim_s
            if not paused and not was_paused and dw > 0.0 and ds >= 0.0:
                self._unpaused_wall_s += dw
                self._unpaused_sim_s += ds
                if dw >= 0.01:
                    inst_rtf = max(0.1, min(20.0, ds / dw))
                    self.rtf = 0.7 * self.rtf + 0.3 * inst_rtf
                if self._win_wall_s is None:
                    self._win_wall_s = self._last_wall_s
                    self._win_sim_s = self._last_sim_s
                if now_w - self._win_wall_s >= 1.0:
                    win_sim = sim_s if self._win_sim_s is None else self._win_sim_s
                    rtf_1s = max(0.0, (sim_s - win_sim) / (now_w - self._win_wall_s))
                    self.min_1s_rtf = rtf_1s if self.min_1s_rtf is None else min(self.min_1s_rtf, rtf_1s)
                    self.rtf_1s_samples += 1
                    self._win_wall_s = now_w
                    self._win_sim_s = sim_s
            elif paused:
                self._win_wall_s = None
                self._win_sim_s = None
        elif not paused:
            self._win_wall_s = now_w
            self._win_sim_s = sim_s
        self.has_clock = True
        self.sim_time_s = sim_s
        self.paused = bool(paused)
        self._last_wall_s = now_w
        self._last_sim_s = sim_s

    def mean_rtf(self) -> float | None:
        if self._unpaused_wall_s < 0.05:
            return None
        return self._unpaused_sim_s / self._unpaused_wall_s

    def now_s(self) -> float:
        if not self.has_clock:
            return time.monotonic()
        if self.paused or self._last_wall_s is None:
            return self.sim_time_s
        dt_w = max(0.0, min(0.5, time.monotonic() - self._last_wall_s))
        return self.sim_time_s + dt_w * self.rtf

    def sim_delay_to_wall_s(self, sim_delay_s: float) -> float:
        if sim_delay_s <= 0.0:
            return 0.0
        scale = self.rtf if (self.has_clock and not self.paused and self.rtf > 0.1) else 1.0
        return sim_delay_s / scale

    def start(self, stop: asyncio.Event) -> list[asyncio.Task]:
        if not self._endpoint:
            return []

        def _on_frame(data: bytes) -> None:
            parsed = parse_sim_clock_payload(data)
            if parsed is not None:
                self.observe(parsed[0], parsed[1])

        return [
            asyncio.create_task(
                _zmtp_subscribe_loop(self._endpoint[0], self._endpoint[1], stop, _on_frame)
            )
        ]


class FleetGroundTruthTracker:
    """Tracks live 3D poses for all fleet robots from their Gazebo GT JSON ZMTP PUB sockets."""

    def __init__(
        self,
        endpoints: dict[str, tuple[str, int]],
        on_pose_update: Callable[[str], None] | None = None,
    ) -> None:
        self._endpoints = dict(endpoints)
        self._poses: dict[str, tuple[float, float, float, float, float]] = {}
        self._on_pose_update = on_pose_update

    def set_pose(
        self,
        robot: str,
        x: float,
        y: float,
        z: float = 0.0,
        yaw: float = 0.0,
        wall_s: float | None = None,
    ) -> None:
        self._poses[robot] = (
            float(x),
            float(y),
            float(z),
            float(yaw),
            time.monotonic() if wall_s is None else float(wall_s),
        )
        if self._on_pose_update is not None:
            self._on_pose_update(robot)

    def distance_m(self, src: str, dst: str) -> float | None:
        pa = self._poses.get(src)
        pb = self._poses.get(dst)
        if pa is None or pb is None:
            return None
        return math.sqrt((pa[0] - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2 + (pa[2] - pb[2]) ** 2)

    def snapshot(self) -> dict[str, dict[str, Any]]:
        now_w = time.monotonic()
        out: dict[str, dict[str, Any]] = {}
        for name in sorted(set(self._endpoints.keys()) | set(self._poses.keys())):
            p = self._poses.get(name)
            if p is None:
                out[name] = {"pose_ready": False, "x": None, "y": None, "z": None, "yaw": None, "age_s": None}
            else:
                out[name] = {
                    "pose_ready": True,
                    "x": round(p[0], 4),
                    "y": round(p[1], 4),
                    "z": round(p[2], 4),
                    "yaw": round(p[3], 4),
                    "age_s": round(max(0.0, now_w - p[4]), 3),
                }
        return out

    def start(self, stop: asyncio.Event) -> list[asyncio.Task]:
        tasks: list[asyncio.Task] = []
        for rname, ep in self._endpoints.items():

            def _make_cb(name: str):
                def _cb(data: bytes) -> None:
                    try:
                        obj = json.loads(data.decode("utf-8", errors="ignore"))
                    except ValueError:
                        return
                    if not isinstance(obj, dict) or "x" not in obj or "y" not in obj:
                        return
                    self.set_pose(
                        name,
                        float(obj["x"]),
                        float(obj["y"]),
                        float(obj.get("z", 0.0)),
                        float(obj.get("yaw", 0.0)),
                    )

                return _cb

            tasks.append(asyncio.create_task(_zmtp_subscribe_loop(ep[0], ep[1], stop, _make_cb(rname))))
        return tasks


@dataclass
class FaultOverride:
    action: str  # "blackout" or "impair"
    until_s: float  # <= 0 means indefinite until cleared
    latency_ms: float | None = None
    jitter_ms: float | None = None
    loss_prob: float | None = None


class MeshLinkChannel:
    """Directed wireless channel (src -> dst) combining base RF model, path fade, and live faults."""

    def __init__(
        self,
        src: str,
        dst: str,
        *,
        mode: str = "impaired",
        latency_ms: float = 15.0,
        jitter_ms: float = 5.0,
        loss_prob: float = 0.0,
        burst_prob: float = 0.0,
        burst_duration_ms: float = 250.0,
        tcp_rto_base_ms: float = 200.0,
        tcp_rto_max_ms: float = 4000.0,
        max_range_m: float = 0.0,
        range_fade_start_m: float = 0.0,
        latency_ms_per_m: float = 0.0,
        seed: int = 1,
    ) -> None:
        self.src = src
        self.dst = dst
        self.mode = mode
        if mode == "passthrough":
            latency_ms = 0.0
            jitter_ms = 0.0
            loss_prob = 0.0
            burst_prob = 0.0
            burst_duration_ms = 0.0
            max_range_m = 0.0
            range_fade_start_m = 0.0
            latency_ms_per_m = 0.0
        self.base = LinkImpairmentModel(
            latency_ms=latency_ms,
            jitter_ms=jitter_ms,
            loss_prob=loss_prob,
            burst_prob=burst_prob,
            burst_duration_ms=burst_duration_ms,
            max_range_m=max_range_m,
            seed=seed,
        )
        self.tcp_rto_base_s = max(0.0, float(tcp_rto_base_ms)) / 1000.0
        self.tcp_rto_max_s = max(self.tcp_rto_base_s, float(tcp_rto_max_ms) / 1000.0)
        self.range_fade_start_m = max(0.0, float(range_fade_start_m))
        self.latency_ms_per_m = max(0.0, float(latency_ms_per_m))
        self._fade_rng = random.Random(sha256_u32(f"{seed}:fade"))
        self._fault: FaultOverride | None = None
        self.dropped_fault = 0
        self.dropped_fade = 0
        self.tcp_retransmits = 0
        self.tcp_held_chunks = 0
        self.tcp_dropped_on_close_bytes = 0
        self.bytes_forwarded = 0
        self.last_distance_m: float | None = None
        self.last_delay_s = 0.0

    def set_fault(
        self,
        action: str,
        now_s: float,
        *,
        duration_s: float = 0.0,
        latency_ms: float | None = None,
        jitter_ms: float | None = None,
        loss_prob: float | None = None,
    ) -> None:
        if action == "clear":
            self._fault = None
            return
        until_s = (now_s + float(duration_s)) if duration_s > 0.0 else 0.0
        self._fault = FaultOverride(
            action=action,
            until_s=until_s,
            latency_ms=latency_ms,
            jitter_ms=jitter_ms,
            loss_prob=loss_prob,
        )

    def reset_stats(self) -> None:
        self._fault = None
        self.base.sent_count = 0
        self.base.dropped_loss = 0
        self.base.dropped_burst = 0
        self.base.dropped_range = 0
        self.dropped_fault = 0
        self.dropped_fade = 0
        self.tcp_retransmits = 0
        self.tcp_held_chunks = 0
        self.tcp_dropped_on_close_bytes = 0
        self.bytes_forwarded = 0
        self.last_delay_s = 0.0

    def active_fault(self, now_s: float) -> FaultOverride | None:
        if self._fault is None:
            return None
        if self._fault.until_s > 0.0 and now_s >= self._fault.until_s:
            self._fault = None
            return None
        return self._fault

    def is_blacked_out(self, now_s: float, distance_m: float | None) -> tuple[bool, str, float | None]:
        """Return (held, reason, remaining_s_or_None) for blackout, 100% fault loss, or out-of-range."""
        fault = self.active_fault(now_s)
        if fault is not None and fault.action == "blackout":
            rem = None if fault.until_s <= 0.0 else max(0.0, fault.until_s - now_s)
            return True, "fault_blackout", rem
        if fault is not None and fault.action == "impair" and fault.loss_prob is not None and fault.loss_prob >= 1.0:
            rem = None if fault.until_s <= 0.0 else max(0.0, fault.until_s - now_s)
            return True, "fault_loss_100pct", rem
        if self.base.max_range_m > 0.0 and distance_m is not None and distance_m > self.base.max_range_m:
            return True, "range_exceeded", None
        return False, "", None

    def extra_fade_loss_prob(self, distance_m: float | None) -> float:
        if (
            distance_m is None
            or self.base.max_range_m <= 0.0
            or self.range_fade_start_m <= 0.0
            or self.range_fade_start_m >= self.base.max_range_m
            or distance_m <= self.range_fade_start_m
        ):
            return 0.0
        if distance_m >= self.base.max_range_m:
            return 1.0
        frac = (distance_m - self.range_fade_start_m) / (self.base.max_range_m - self.range_fade_start_m)
        return min(0.95, frac * frac)

    def decide(self, now_s: float, distance_m: float | None = None, payload_bytes: int = 0) -> tuple[bool, float, str]:
        """Datagram (UDP) decision: returns (deliver, delay_s, reason)."""
        self.last_distance_m = distance_m
        fault = self.active_fault(now_s)
        if fault is not None and fault.action == "blackout":
            self.dropped_fault += 1
            return False, 0.0, "fault_blackout"

        if fault is not None and fault.action == "impair":
            eff_loss = self.base.loss_prob if fault.loss_prob is None else min(1.0, max(0.0, float(fault.loss_prob)))
            if eff_loss > 0.0 and self._fade_rng.random() < eff_loss:
                self.dropped_fault += 1
                return False, 0.0, "fault_loss"
            lat_s = (
                self.base.latency_s
                if fault.latency_ms is None
                else max(0.0, float(fault.latency_ms)) / 1000.0
            )
            jit_s = (
                self.base.jitter_s
                if fault.jitter_ms is None
                else max(0.0, float(fault.jitter_ms)) / 1000.0
            )
            delay_s = max(0.0, lat_s + (self._fade_rng.gauss(0.0, jit_s) if jit_s > 0.0 else 0.0))
            if distance_m is not None and self.latency_ms_per_m > 0.0:
                delay_s += (distance_m * self.latency_ms_per_m) / 1000.0
            self.base.sent_count += 1
            self.bytes_forwarded += max(0, int(payload_bytes))
            self.last_delay_s = delay_s
            return True, delay_s, "delivered_fault_impair"

        deliver, delay_s, reason = self.base.decide(now_s, distance_m)
        if not deliver:
            return False, 0.0, reason

        fade_p = self.extra_fade_loss_prob(distance_m)
        if fade_p > 0.0 and self._fade_rng.random() < fade_p:
            self.base.sent_count = max(0, self.base.sent_count - 1)
            self.dropped_fade += 1
            return False, 0.0, "range_fade_loss"

        if distance_m is not None and self.latency_ms_per_m > 0.0:
            delay_s += (distance_m * self.latency_ms_per_m) / 1000.0

        self.bytes_forwarded += max(0, int(payload_bytes))
        self.last_delay_s = delay_s
        return True, delay_s, "delivered"

    def _sample_one_way_delay(self, fault: FaultOverride | None, distance_m: float | None) -> float:
        if fault is not None and fault.action == "impair":
            lat_s = (
                self.base.latency_s
                if fault.latency_ms is None
                else max(0.0, float(fault.latency_ms)) / 1000.0
            )
            jit_s = (
                self.base.jitter_s
                if fault.jitter_ms is None
                else max(0.0, float(fault.jitter_ms)) / 1000.0
            )
            delay_s = max(0.0, lat_s + (self._fade_rng.gauss(0.0, jit_s) if jit_s > 0.0 else 0.0))
        else:
            delay_s = max(0.0, self.base.latency_s + (self._fade_rng.gauss(0.0, self.base.jitter_s) if self.base.jitter_s > 0.0 else 0.0))
        if distance_m is not None and self.latency_ms_per_m > 0.0:
            delay_s += (distance_m * self.latency_ms_per_m) / 1000.0
        return delay_s

    def _roll_tcp_loss(self, t_try: float, fault: FaultOverride | None, distance_m: float | None) -> bool:
        """Return True if a TCP transmission attempt at t_try is lost (not including blackout/range hold)."""
        if fault is not None and fault.action == "impair":
            eff_loss = self.base.loss_prob if fault.loss_prob is None else min(1.0, max(0.0, float(fault.loss_prob)))
            if eff_loss > 0.0 and self._fade_rng.random() < eff_loss:
                self.dropped_fault += 1
                return True
            return False
        deliver, _, _ = self.base.decide(t_try, distance_m=None)
        if not deliver:
            return True
        fade_p = self.extra_fade_loss_prob(distance_m)
        if fade_p > 0.0 and self._fade_rng.random() < fade_p:
            self.base.sent_count = max(0, self.base.sent_count - 1)
            self.dropped_fade += 1
            return True
        return False

    def sample_tcp_delivery(
        self,
        now_s: float,
        distance_m: float | None = None,
        payload_bytes: int = 0,
    ) -> tuple[float, int]:
        """Sample TCP chunk one-way delay + RFC 6298 exponential RTO backoff on radio loss.

        Blackout and out-of-range holding are enforced separately at the bidirectional pair level
        so chunks are silently queued and never prematurely dropped or double-counted here.
        """
        self.last_distance_m = distance_m
        fault = self.active_fault(now_s)
        one_way_s = self._sample_one_way_delay(fault, distance_m)
        if fault is not None and fault.action == "blackout":
            self.tcp_held_chunks += 1
            self.bytes_forwarded += max(0, int(payload_bytes))
            self.last_delay_s = one_way_s
            return one_way_s, 0
        if self.base.max_range_m > 0.0 and distance_m is not None and distance_m > self.base.max_range_m:
            self.tcp_held_chunks += 1
            self.bytes_forwarded += max(0, int(payload_bytes))
            self.last_delay_s = one_way_s
            return one_way_s, 0

        extra_s = 0.0
        retransmits = 0
        # RFC 6298 style initial RTO: at least tcp_rto_base_s (200 ms default) or estimated RTT (2 * one-way).
        rto_s = max(self.tcp_rto_base_s, 2.0 * one_way_s)
        if rto_s > self.tcp_rto_max_s:
            rto_s = self.tcp_rto_max_s

        t_try = now_s
        for attempt in range(MAX_TCP_RETRANS_ATTEMPTS):
            lost = self._roll_tcp_loss(t_try, fault, distance_m)
            if not lost:
                break
            retransmits += 1
            extra_s += rto_s
            t_try = now_s + extra_s
            rto_s = min(self.tcp_rto_max_s, rto_s * 2.0) if rto_s > 0.0 else 0.0
            if attempt == MAX_TCP_RETRANS_ATTEMPTS - 1:
                self.base.sent_count += 1
        else:
            pass

        if fault is not None and fault.action == "impair" and retransmits == 0:
            self.base.sent_count += 1

        total_delay_s = one_way_s + extra_s
        self.tcp_retransmits += retransmits
        self.bytes_forwarded += max(0, int(payload_bytes))
        self.last_delay_s = total_delay_s
        return total_delay_s, retransmits

    def stats(self, now_s: float, distance_m: float | None) -> dict[str, Any]:
        fault = self.active_fault(now_s)
        held, _, _ = self.is_blacked_out(now_s, distance_m)
        return {
            "src": self.src,
            "dst": self.dst,
            "mode": self.mode,
            "distance_m": None if distance_m is None else round(distance_m, 4),
            "max_range_m": self.base.max_range_m,
            "in_range": not held,
            "active_fault": None
            if fault is None
            else {
                "action": fault.action,
                "remaining_s": None if fault.until_s <= 0.0 else round(max(0.0, fault.until_s - now_s), 3),
                "latency_ms": fault.latency_ms,
                "jitter_ms": fault.jitter_ms,
                "loss_prob": fault.loss_prob,
            },
            "sent": self.base.sent_count,
            "dropped_loss": self.base.dropped_loss,
            "dropped_burst": self.base.dropped_burst,
            "dropped_range": self.base.dropped_range,
            "dropped_fade": self.dropped_fade,
            "dropped_fault": self.dropped_fault,
            "tcp_retransmits": self.tcp_retransmits,
            "tcp_held_chunks": self.tcp_held_chunks,
            "tcp_dropped_on_close_bytes": self.tcp_dropped_on_close_bytes,
            "bytes_forwarded": self.bytes_forwarded,
            "last_delay_ms": round(self.last_delay_s * 1000.0, 3),
        }


def _sanitize_cart_peers_name(name: str) -> str:
    return re.sub(r"[^A-Za-z0-9-]+", "-", name).strip("-")[:32]


def build_mesh_plan_from_resolved_fleet(resolved: dict[str, Any]) -> dict[str, Any]:
    """Build canonical D2D mesh runtime config from a check_fleet_config resolved JSON dict."""
    d2d = resolved.get("d2d") or {}
    mesh = d2d.get("mesh") or {}
    robots = resolved.get("robots") or []
    bind_host = "127.0.0.1"
    gt_endpoints: dict[str, list[Any]] = {}
    sim_clock_ep: list[Any] | None = None
    robot_entries: dict[str, dict[str, Any]] = {}
    for idx, r in enumerate(robots):
        name = str(r["name"])
        ports = r.get("ports") or {}
        if r.get("expose_ground_truth") and "ground_truth" in ports:
            gt_endpoints[name] = [bind_host, int(ports["ground_truth"])]
        if idx == 0 and (resolved.get("sim_clock") or {}).get("enabled", True) and "sim_clock" in ports:
            sim_clock_ep = [bind_host, int(ports["sim_clock"])]
        rmesh = (mesh.get("robots") or {}).get(name) or {}
        default_link_p = (5570 + idx) if idx < 6 else (5970 + idx)
        robot_entries[name] = {
            "index": idx,
            "name": name,
            "cart_peers_name": str(r.get("cart_peers_name") or _sanitize_cart_peers_name(name)),
            "role": str(r.get("role", "peer")),
            "web_port": int(r.get("web_port", 9090 + idx)),
            "d2d_pub_port": int(r.get("d2d_pub_port", 5556 + idx * 10)),
            "d2d_sub_port": int(r.get("d2d_sub_port", 5557 + idx * 10)),
            "d2d_link_port": int(r.get("d2d_link_port", default_link_p)),
            "udp_rx_port": int(rmesh["udp_rx_port"]),
            "udp_bcast_tx_port": int(rmesh["udp_bcast_tx_port"]),
            "peers": rmesh.get("peers") or {},
        }
    return {
        "mode": str(d2d.get("mode", "passthrough")),
        "time_base": str(d2d.get("time_base", "wall")),
        "stage_cart_peers": bool(d2d.get("stage_cart_peers", False)),
        "seed": int(d2d.get("seed", 1)),
        "latency_ms": float(d2d.get("latency_ms", 15.0)),
        "jitter_ms": float(d2d.get("jitter_ms", 5.0)),
        "loss_prob": float(d2d.get("loss_prob", 0.0)),
        "burst_prob": float(d2d.get("burst_prob", 0.0)),
        "burst_duration_ms": float(d2d.get("burst_duration_ms", 250.0)),
        "tcp_rto_base_ms": float(d2d.get("tcp_rto_base_ms", 200.0)),
        "tcp_rto_max_ms": float(d2d.get("tcp_rto_max_ms", 4000.0)),
        "max_range_m": float(d2d.get("max_range_m", 0.0)),
        "range_fade_start_m": float(d2d.get("range_fade_start_m", 0.0)),
        "latency_ms_per_m": float(d2d.get("latency_ms_per_m", 0.0)),
        "control_port": int(mesh["control_port"]),
        "sim_clock_endpoint": sim_clock_ep,
        "gt_endpoints": gt_endpoints,
        "robots": robot_entries,
    }


def build_cart_peers_config_map(plan: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """Build per-robot cart_peers Tool config dicts (lower-index peer dial topology, zero team_code)."""
    robots = plan["robots"]
    ordered = sorted(robots.values(), key=lambda r: (int(r.get("index", 0)), str(r["name"])))
    out: dict[str, dict[str, Any]] = {}
    for pos, me in enumerate(ordered):
        rname = str(me["name"])
        cp_name = str(me.get("cart_peers_name") or _sanitize_cart_peers_name(rname))
        peers = me.get("peers") or {}
        dial_entries = []
        for prev in ordered[:pos]:
            pname = str(prev["name"])
            p_cp = str(prev.get("cart_peers_name") or _sanitize_cart_peers_name(pname))
            tport = int(peers[pname]["tcp_proxy_port"])
            dial_entries.append(f"{p_cp} 127.0.0.1:{tport}")
        out[rname] = {
            "name": cp_name,
            "listen_address": "127.0.0.1",
            "port": int(me["d2d_link_port"]),
            "robots": ", ".join(dial_entries),
        }
    return out


def write_robot_topology_files(plan: dict[str, Any], per_robot_paths: dict[str, str], summary_path: str = "") -> None:
    """Write per-robot d2d_topology.json manifests (never containing team_code) and optional summary."""
    ctl_url = f"http://127.0.0.1:{int(plan['control_port'])}"
    robots = plan["robots"]
    cp_configs = build_cart_peers_config_map(plan)
    for rname, out_path in per_robot_paths.items():
        if rname not in robots:
            continue
        me = robots[rname]
        cp_me = cp_configs.get(rname) or {}
        peers_doc: dict[str, Any] = {}
        for pname, pinfo in sorted((me.get("peers") or {}).items()):
            peer_meta = robots.get(pname) or {}
            peers_doc[pname] = {
                "role": peer_meta.get("role", "peer"),
                "cart_peers_name": str(peer_meta.get("cart_peers_name") or _sanitize_cart_peers_name(pname)),
                "udp_tx_endpoint": f"127.0.0.1:{int(pinfo['udp_tx_port'])}",
                "udp_tx_port": int(pinfo["udp_tx_port"]),
                "tcp_proxy_endpoint": f"127.0.0.1:{int(pinfo['tcp_proxy_port'])}",
                "tcp_proxy_port": int(pinfo["tcp_proxy_port"]),
                "zmq_sub_endpoint": f"tcp://127.0.0.1:{int(pinfo['tcp_proxy_port'])}",
                "peer_d2d_link_port": int(peer_meta.get("d2d_link_port", peer_meta.get("d2d_pub_port", 0))),
                "peer_d2d_pub_port": int(peer_meta.get("d2d_pub_port", 0)),
                "peer_web_url": f"http://127.0.0.1:{int(peer_meta.get('web_port', 0))}",
            }
        doc = {
            "d2d_schema_version": 2,
            "robot_id": rname,
            "cart_peers_name": cp_me.get("name", _sanitize_cart_peers_name(rname)),
            "role": me.get("role", "peer"),
            "mode": plan["mode"],
            "time_base": plan.get("time_base", "wall"),
            "control_url": ctl_url,
            "channel": {
                "latency_ms": plan["latency_ms"],
                "jitter_ms": plan["jitter_ms"],
                "loss_prob": plan["loss_prob"],
                "burst_prob": plan["burst_prob"],
                "burst_duration_ms": plan["burst_duration_ms"],
                "tcp_rto_base_ms": plan.get("tcp_rto_base_ms", 200.0),
                "tcp_rto_max_ms": plan.get("tcp_rto_max_ms", 4000.0),
                "max_range_m": plan["max_range_m"],
                "range_fade_start_m": plan["range_fade_start_m"],
                "latency_ms_per_m": plan["latency_ms_per_m"],
            },
            "self": {
                "udp_rx_endpoint": f"127.0.0.1:{int(me['udp_rx_port'])}",
                "udp_rx_port": int(me["udp_rx_port"]),
                "udp_bcast_tx_endpoint": f"127.0.0.1:{int(me['udp_bcast_tx_port'])}",
                "udp_bcast_tx_port": int(me["udp_bcast_tx_port"]),
                "d2d_link_port": int(me.get("d2d_link_port", 0)),
                "cart_peers_robots_hint": cp_me.get("robots", ""),
                "zmq_pub_endpoint": f"tcp://127.0.0.1:{int(me['d2d_pub_port'])}",
                "zmq_sub_endpoint": f"tcp://127.0.0.1:{int(me['d2d_sub_port'])}",
            },
            "peers": peers_doc,
        }
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        with open(out_path, "w", encoding="utf-8") as fh:
            json.dump(doc, fh, indent=2)
            fh.write("\n")
    if summary_path:
        os.makedirs(os.path.dirname(os.path.abspath(summary_path)), exist_ok=True)
        with open(summary_path, "w", encoding="utf-8") as fh:
            json.dump(plan, fh, indent=2)
            fh.write("\n")


class _BoundedTimedByteQueue:
    """In-order FIFO queue of (chunk_or_None, release_t) with byte-level TCP backpressure."""

    def __init__(self, max_bytes: int = MAX_HELD_TCP_BYTES) -> None:
        self._max_bytes = max(65536, int(max_bytes))
        self._buf: collections.deque[tuple[bytes | None, float]] = collections.deque()
        self.queued_bytes = 0
        self.closed = False
        self._cond = asyncio.Condition()

    async def put(self, chunk: bytes | None, release_t: float) -> bool:
        async with self._cond:
            while (
                not self.closed
                and chunk is not None
                and self.queued_bytes >= self._max_bytes
            ):
                await self._cond.wait()
            if self.closed:
                return False
            self._buf.append((chunk, release_t))
            if chunk is not None:
                self.queued_bytes += len(chunk)
            self._cond.notify_all()
            return True

    async def get(self) -> Any:
        async with self._cond:
            while not self._buf and not self.closed:
                await self._cond.wait()
            if self.closed:
                return _QUEUE_CLOSED
            item = self._buf.popleft()
            if item[0] is not None:
                self.queued_bytes = max(0, self.queued_bytes - len(item[0]))
            self._cond.notify_all()
            return item

    async def clear_and_close(self) -> int:
        async with self._cond:
            dropped = self.queued_bytes
            self._buf.clear()
            self.queued_bytes = 0
            self.closed = True
            self._cond.notify_all()
            return dropped


class _TcpProxyConnection:
    """One accepted full-duplex radio-emulated TCP proxy connection between src and dst."""

    def __init__(
        self,
        daemon: D2DMeshDaemon,
        src: str,
        dst: str,
        target_port: int,
        c_reader: asyncio.StreamReader,
        c_writer: asyncio.StreamWriter,
    ) -> None:
        self.daemon = daemon
        self.src = src
        self.dst = dst
        self.pair_key = (min(src, dst), max(src, dst))
        self.target_port = int(target_port)
        self.c_reader = c_reader
        self.c_writer = c_writer
        self.t_reader: asyncio.StreamReader | None = None
        self.t_writer: asyncio.StreamWriter | None = None
        self.ch_s2d = daemon.channels[(src, dst)]
        self.ch_d2s = daemon.channels[(dst, src)]
        self.reset_event = asyncio.Event()
        self.peer_closed_in_blackout = asyncio.Event()
        self.q_c2t = _BoundedTimedByteQueue(MAX_HELD_TCP_BYTES)
        self.q_t2c = _BoundedTimedByteQueue(MAX_HELD_TCP_BYTES)
        self._tasks: list[asyncio.Task] = []

    def trigger_reset(self) -> None:
        """Immediately cut this TCP connection (used by POST /fault action='reset' and shutdown)."""
        self.reset_event.set()
        self.daemon.notify_pair(self.pair_key)
        for w in (self.c_writer, self.t_writer):
            if w is not None and not w.is_closing():
                try:
                    w.close()
                except OSError:
                    pass

    async def _reader_loop(
        self,
        reader: asyncio.StreamReader,
        queue: _BoundedTimedByteQueue,
        chan: MeshLinkChannel,
    ) -> None:
        prev_release_t = 0.0
        try:
            while (
                not self.daemon.stop_event.is_set()
                and not self.reset_event.is_set()
                and not self.peer_closed_in_blackout.is_set()
            ):
                chunk = await reader.read(65536)
                if not chunk:
                    if self.daemon.is_pair_blacked_out(self.src, self.dst)[0]:
                        # Peer closed its own socket during blackout -> drop held bytes and tear down cleanly.
                        self.peer_closed_in_blackout.set()
                        self.daemon.notify_pair(self.pair_key)
                        return
                    await queue.put(None, prev_release_t)
                    return
                t_read = self.daemon.now_s()
                dist = self.daemon.gt.distance_m(chan.src, chan.dst)
                delay_s, _ = chan.sample_tcp_delivery(t_read, dist, payload_bytes=len(chunk))
                release_t = max(prev_release_t, t_read + delay_s)
                prev_release_t = release_t
                if not await queue.put(chunk, release_t):
                    return
        except (ConnectionError, OSError):
            self.reset_event.set()
            self.daemon.notify_pair(self.pair_key)
        except asyncio.CancelledError:
            raise

    async def _writer_loop(
        self,
        queue: _BoundedTimedByteQueue,
        writer: asyncio.StreamWriter,
    ) -> None:
        abort = (self.reset_event, self.peer_closed_in_blackout)
        try:
            while (
                not self.daemon.stop_event.is_set()
                and not self.reset_event.is_set()
                and not self.peer_closed_in_blackout.is_set()
            ):
                item = await queue.get()
                if item is _QUEUE_CLOSED:
                    return
                chunk, release_t = item
                # Hold while pair is blacked out / out-of-range, and pace release_t without double-delay.
                while True:
                    if (
                        self.daemon.stop_event.is_set()
                        or self.reset_event.is_set()
                        or self.peer_closed_in_blackout.is_set()
                    ):
                        return
                    held, _, _ = self.daemon.is_pair_blacked_out(self.src, self.dst)
                    if held:
                        ok = await self.daemon.wait_pair_clear(self.src, self.dst, abort_events=abort)
                        if not ok:
                            return
                        continue
                    rem_s = release_t - self.daemon.now_s()
                    if rem_s <= 0.0:
                        break
                    wait_wall_s = min(0.05, max(0.001, self.daemon.delay_to_wall_s(rem_s)))
                    await self.daemon.wait_pair_event(self.pair_key, timeout_s=wait_wall_s, abort_events=abort)

                # Re-verify immediately before writing so zero bytes leak across a simultaneous blackout trigger.
                if self.daemon.is_pair_blacked_out(self.src, self.dst)[0]:
                    ok = await self.daemon.wait_pair_clear(self.src, self.dst, abort_events=abort)
                    if not ok:
                        return
                if (
                    self.daemon.stop_event.is_set()
                    or self.reset_event.is_set()
                    or self.peer_closed_in_blackout.is_set()
                ):
                    return
                if chunk is None:
                    if writer.can_write_eof() and not writer.is_closing():
                        try:
                            writer.write_eof()
                        except OSError:
                            pass
                    return
                if writer.is_closing():
                    return
                writer.write(chunk)
                await writer.drain()
        except (ConnectionError, OSError):
            self.reset_event.set()
            self.daemon.notify_pair(self.pair_key)
        except asyncio.CancelledError:
            raise

    async def run(self) -> None:
        self.daemon.register_tcp_conn(self)
        c_reader_task = asyncio.create_task(self._reader_loop(self.c_reader, self.q_c2t, self.ch_s2d))
        self._tasks = [c_reader_task]
        try:
            # If the pair is currently in blackout or out-of-range, accept the client silently,
            # buffer any client bytes in q_c2t, and defer connecting to target_port until clear.
            if self.daemon.is_pair_blacked_out(self.src, self.dst)[0]:
                ok = await self.daemon.wait_pair_clear(
                    self.src,
                    self.dst,
                    abort_events=(self.reset_event, self.peer_closed_in_blackout),
                )
                if not ok:
                    return

            if self.daemon.stop_event.is_set() or self.reset_event.is_set() or self.peer_closed_in_blackout.is_set():
                return

            try:
                self.t_reader, self.t_writer = await asyncio.open_connection("127.0.0.1", self.target_port)
            except OSError:
                return

            c2t_writer_task = asyncio.create_task(self._writer_loop(self.q_c2t, self.t_writer))
            t_reader_task = asyncio.create_task(self._reader_loop(self.t_reader, self.q_t2c, self.ch_d2s))
            t2c_writer_task = asyncio.create_task(self._writer_loop(self.q_t2c, self.c_writer))
            self._tasks.extend([c2t_writer_task, t_reader_task, t2c_writer_task])

            # Wait until both writers finish naturally OR reset/blackout-close/shutdown aborts the connection.
            both_writers = asyncio.gather(c2t_writer_task, t2c_writer_task, return_exceptions=True)
            abort_task = asyncio.create_task(
                _wait_any_event((self.daemon.stop_event, self.reset_event, self.peer_closed_in_blackout))
            )
            try:
                done, pending = await asyncio.wait(
                    {both_writers, abort_task},
                    return_when=asyncio.FIRST_COMPLETED,
                )
                for p in pending:
                    p.cancel()
                if pending:
                    await asyncio.gather(*pending, return_exceptions=True)
            finally:
                if not abort_task.done():
                    abort_task.cancel()
                    await asyncio.gather(abort_task, return_exceptions=True)
        finally:
            dropped_c2t = await self.q_c2t.clear_and_close()
            dropped_t2c = await self.q_t2c.clear_and_close()
            if dropped_c2t > 0:
                self.ch_s2d.tcp_dropped_on_close_bytes += dropped_c2t
            if dropped_t2c > 0:
                self.ch_d2s.tcp_dropped_on_close_bytes += dropped_t2c
            for t in self._tasks:
                if not t.done():
                    t.cancel()
            if self._tasks:
                await asyncio.gather(*self._tasks, return_exceptions=True)
            self._tasks.clear()
            self.daemon.unregister_tcp_conn(self)
            for w in (self.c_writer, self.t_writer):
                if w is not None:
                    try:
                        w.close()
                        await asyncio.wait_for(w.wait_closed(), timeout=0.3)
                    except (OSError, asyncio.TimeoutError):
                        pass


class D2DMeshDaemon:
    """Asyncio multi-robot D2D wireless mesh server (UDP broadcast/unicast + TCP proxies + HTTP API)."""

    def __init__(self, plan: dict[str, Any], *, ready_file: str = "", time_base_override: str | None = None) -> None:
        self.plan = plan
        self.ready_file = ready_file
        self.robots: dict[str, dict[str, Any]] = plan["robots"]
        tb = (time_base_override or str(plan.get("time_base", "wall"))).strip().lower()
        if tb not in ("wall", "sim"):
            raise ValueError(f"invalid time_base '{tb}' (expected wall|sim)")
        self.time_base = tb
        self.stop_event = asyncio.Event()
        self._started_wall_s = time.monotonic()

        sc_ep = plan.get("sim_clock_endpoint")
        self.clock = SimTimeTracker((str(sc_ep[0]), int(sc_ep[1])) if sc_ep else None)
        gt_eps = {k: (str(v[0]), int(v[1])) for k, v in (plan.get("gt_endpoints") or {}).items()}
        self.gt = FleetGroundTruthTracker(gt_eps, on_pose_update=self._on_robot_pose_update)

        self.channels: dict[tuple[str, str], MeshLinkChannel] = {}
        base_seed = int(plan.get("seed", 1))
        for src, rinfo in self.robots.items():
            for dst in (rinfo.get("peers") or {}).keys():
                link_seed = sha256_u32(f"{base_seed}:{src}->{dst}")
                self.channels[(src, dst)] = MeshLinkChannel(
                    src,
                    dst,
                    mode=str(plan.get("mode", "impaired")),
                    latency_ms=float(plan.get("latency_ms", 15.0)),
                    jitter_ms=float(plan.get("jitter_ms", 5.0)),
                    loss_prob=float(plan.get("loss_prob", 0.0)),
                    burst_prob=float(plan.get("burst_prob", 0.0)),
                    burst_duration_ms=float(plan.get("burst_duration_ms", 250.0)),
                    tcp_rto_base_ms=float(plan.get("tcp_rto_base_ms", 200.0)),
                    tcp_rto_max_ms=float(plan.get("tcp_rto_max_ms", 4000.0)),
                    max_range_m=float(plan.get("max_range_m", 0.0)),
                    range_fade_start_m=float(plan.get("range_fade_start_m", 0.0)),
                    latency_ms_per_m=float(plan.get("latency_ms_per_m", 0.0)),
                    seed=link_seed,
                )

        self._udp_transports: list[asyncio.DatagramTransport] = []
        self._tcp_servers: list[asyncio.AbstractServer] = []
        self._http_server: asyncio.AbstractServer | None = None
        self._active_tasks: set[asyncio.Task] = set()
        self._bg_tasks: list[asyncio.Task] = []
        self._pair_waiters: dict[tuple[str, str], set[asyncio.Event]] = {}
        self._tcp_conns: dict[tuple[str, str], set[_TcpProxyConnection]] = {}
        self._tcp_resets_total = 0
        self._inflight_udp = 0
        self._udp_queue_drops = 0

    def now_s(self) -> float:
        if self.time_base == "sim":
            return self.clock.now_s()
        return time.monotonic() - self._started_wall_s

    def delay_to_wall_s(self, delay_s: float) -> float:
        if delay_s <= 0.0:
            return 0.0
        if self.time_base == "sim":
            return self.clock.sim_delay_to_wall_s(delay_s)
        return float(delay_s)

    def notify_pair(self, pair_key: tuple[str, str]) -> None:
        for ev in list(self._pair_waiters.get(pair_key, ())):
            ev.set()

    def notify_all_pairs(self) -> None:
        for evs in list(self._pair_waiters.values()):
            for ev in list(evs):
                ev.set()

    def _on_robot_pose_update(self, robot: str) -> None:
        for pair_key in list(self._pair_waiters.keys()):
            if robot in pair_key:
                self.notify_pair(pair_key)

    def register_tcp_conn(self, conn: _TcpProxyConnection) -> None:
        self._tcp_conns.setdefault(conn.pair_key, set()).add(conn)

    def unregister_tcp_conn(self, conn: _TcpProxyConnection) -> None:
        s = self._tcp_conns.get(conn.pair_key)
        if s is not None:
            s.discard(conn)

    def is_pair_blacked_out(self, src: str, dst: str) -> tuple[bool, str, float | None]:
        """True if EITHER directed link (src->dst or dst->src) is blacked out or out of range."""
        now_s = self.now_s()
        dist = self.gt.distance_m(src, dst)
        ch_a = self.channels.get((src, dst))
        ch_b = self.channels.get((dst, src))
        rems: list[float] = []
        reason = ""
        held = False
        for ch in (ch_a, ch_b):
            if ch is None:
                continue
            h, r, rem = ch.is_blacked_out(now_s, dist)
            if h:
                held = True
                if not reason:
                    reason = r
                if rem is not None:
                    rems.append(rem)
        rem_out = max(rems) if rems else None
        return held, reason, rem_out

    async def wait_pair_event(
        self,
        pair_key: tuple[str, str],
        *,
        timeout_s: float | None = None,
        abort_events: tuple[asyncio.Event, ...] = (),
    ) -> None:
        ev = asyncio.Event()
        waiters = self._pair_waiters.setdefault(pair_key, set())
        waiters.add(ev)
        try:
            await _wait_any_event((ev, self.stop_event, *abort_events), timeout_s=timeout_s)
        finally:
            waiters.discard(ev)

    async def wait_pair_clear(
        self,
        src: str,
        dst: str,
        *,
        abort_events: tuple[asyncio.Event, ...] = (),
    ) -> bool:
        """Hold silently until neither src->dst nor dst->src is blacked out/out-of-range.

        Returns True when the pair is clear, or False if aborted by stop/reset/peer-close.
        """
        pair_key = (min(src, dst), max(src, dst))
        while True:
            if self.stop_event.is_set() or any(ev.is_set() for ev in abort_events):
                return False
            ev = asyncio.Event()
            waiters = self._pair_waiters.setdefault(pair_key, set())
            waiters.add(ev)
            try:
                held, _, rem_s = self.is_pair_blacked_out(src, dst)
                if not held:
                    return True
                if rem_s is not None:
                    wait_wall_s = min(0.1, max(0.001, self.delay_to_wall_s(rem_s)))
                else:
                    wait_wall_s = 0.1
                await _wait_any_event((ev, self.stop_event, *abort_events), timeout_s=wait_wall_s)
            finally:
                waiters.discard(ev)

    def _schedule_udp_delivery(
        self,
        loop: asyncio.AbstractEventLoop,
        transport: asyncio.DatagramTransport,
        src: str,
        dst: str,
        dst_rx_port: int,
        data: bytes,
    ) -> None:
        chan = self.channels[(src, dst)]
        now_s = self.now_s()
        dist_m = self.gt.distance_m(src, dst)
        deliver, delay_s, _ = chan.decide(now_s, dist_m, payload_bytes=len(data))
        if not deliver or transport.is_closing():
            return
        delay_wall_s = self.delay_to_wall_s(delay_s)
        if delay_wall_s <= 0.0:
            transport.sendto(data, ("127.0.0.1", dst_rx_port))
            return
        if self._inflight_udp >= MAX_INFLIGHT_UDP:
            self._udp_queue_drops += 1
            return
        self._inflight_udp += 1

        def _send(payload: bytes = data, port: int = dst_rx_port, tr: asyncio.DatagramTransport = transport) -> None:
            self._inflight_udp = max(0, self._inflight_udp - 1)
            if not tr.is_closing():
                tr.sendto(payload, ("127.0.0.1", port))

        loop.call_later(delay_wall_s, _send)

    async def _start_udp_endpoints(self, loop: asyncio.AbstractEventLoop) -> None:
        daemon = self

        for src, rinfo in self.robots.items():
            peers = rinfo.get("peers") or {}
            bcast_targets = [(dst, int(self.robots[dst]["udp_rx_port"])) for dst in sorted(peers.keys())]

            class _BcastProto(asyncio.DatagramProtocol):
                def __init__(self, s: str = src, tgts: list[tuple[str, int]] = bcast_targets) -> None:
                    self._src = s
                    self._targets = tgts
                    self.transport: asyncio.DatagramTransport | None = None

                def connection_made(self, transport: asyncio.BaseTransport) -> None:
                    self.transport = transport  # type: ignore[assignment]

                def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
                    if self.transport is None:
                        return
                    for dst, rx_port in self._targets:
                        daemon._schedule_udp_delivery(loop, self.transport, self._src, dst, rx_port, data)

            tr, _ = await loop.create_datagram_endpoint(
                _BcastProto, local_addr=("127.0.0.1", int(rinfo["udp_bcast_tx_port"]))
            )
            self._udp_transports.append(tr)  # type: ignore[arg-type]

            for dst, pinfo in sorted(peers.items()):
                rx_port = int(self.robots[dst]["udp_rx_port"])

                class _UnicastProto(asyncio.DatagramProtocol):
                    def __init__(self, s: str = src, d: str = dst, rp: int = rx_port) -> None:
                        self._src = s
                        self._dst = d
                        self._rx_port = rp
                        self.transport: asyncio.DatagramTransport | None = None

                    def connection_made(self, transport: asyncio.BaseTransport) -> None:
                        self.transport = transport  # type: ignore[assignment]

                    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
                        if self.transport is None:
                            return
                        daemon._schedule_udp_delivery(loop, self.transport, self._src, self._dst, self._rx_port, data)

                u_tr, _ = await loop.create_datagram_endpoint(
                    _UnicastProto, local_addr=("127.0.0.1", int(pinfo["udp_tx_port"]))
                )
                self._udp_transports.append(u_tr)  # type: ignore[arg-type]

    async def _start_tcp_proxies(self) -> None:
        for src, rinfo in self.robots.items():
            for dst, pinfo in sorted((rinfo.get("peers") or {}).items()):
                listen_port = int(pinfo["tcp_proxy_port"])
                dst_meta = self.robots[dst]
                # Point TCP proxy at dedicated cart_peers d2d_link_port (fallback d2d_pub_port only for legacy JSON).
                target_port = int(dst_meta.get("d2d_link_port") or dst_meta["d2d_pub_port"])

                async def _make_handler(
                    c_reader: asyncio.StreamReader,
                    c_writer: asyncio.StreamWriter,
                    *,
                    t_port: int = target_port,
                    s_name: str = src,
                    d_name: str = dst,
                ) -> None:
                    task = asyncio.current_task()
                    if task is not None:
                        self._active_tasks.add(task)
                    try:
                        conn = _TcpProxyConnection(self, s_name, d_name, t_port, c_reader, c_writer)
                        await conn.run()
                    finally:
                        if task is not None:
                            self._active_tasks.discard(task)

                srv = await asyncio.start_server(_make_handler, host="127.0.0.1", port=listen_port, reuse_address=True)
                self._tcp_servers.append(srv)

    def _clock_snapshot(self) -> dict[str, Any]:
        mean_r = self.clock.mean_rtf()
        return {
            "time_base": self.time_base,
            "has_sim_clock": self.clock.has_clock,
            "sim_time_s": round(self.clock.now_s() if self.clock.has_clock else 0.0, 4),
            "wall_time_s": round(max(0.0, time.monotonic() - self._started_wall_s), 4),
            "paused": self.clock.paused,
            "rtf": round(self.clock.rtf, 3),
            "mean_rtf": None if mean_r is None else round(mean_r, 3),
            "min_1s_rtf": None if self.clock.min_1s_rtf is None else round(self.clock.min_1s_rtf, 3),
            "rtf_1s_samples": self.clock.rtf_1s_samples,
        }

    def build_status(self) -> dict[str, Any]:
        now_s = self.now_s()
        links = {}
        for (src, dst), chan in sorted(self.channels.items()):
            links[f"{src}->{dst}"] = chan.stats(now_s, self.gt.distance_m(src, dst))
        active_tcp = sum(len(s) for s in self._tcp_conns.values())
        return {
            "ok": True,
            "mode": self.plan["mode"],
            "time_base": self.time_base,
            "control_port": int(self.plan["control_port"]),
            "uptime_wall_s": round(max(0.0, time.monotonic() - self._started_wall_s), 3),
            "clock": self._clock_snapshot(),
            "active_tcp_connections": active_tcp,
            "tcp_resets_total": self._tcp_resets_total,
            "inflight_udp": self._inflight_udp,
            "udp_queue_drops": self._udp_queue_drops,
            "robots": self.gt.snapshot(),
            "links": links,
        }

    def apply_fault_request(self, body: dict[str, Any]) -> tuple[int, dict[str, Any]]:
        action = str(body.get("action", "")).strip().lower()
        if action not in ("blackout", "impair", "clear", "reset"):
            return 400, {"ok": False, "error": f"invalid action '{action}' (expected blackout|impair|clear|reset)"}
        src_sel = str(body.get("src", "*")).strip() or "*"
        dst_sel = str(body.get("dst", "*")).strip() or "*"
        bidirectional = bool(body.get("bidirectional", False))
        try:
            duration_s = float(body.get("duration_s", 0.0))
            lat_ms = None if body.get("latency_ms") is None else float(body["latency_ms"])
            jit_ms = None if body.get("jitter_ms") is None else float(body["jitter_ms"])
            loss_p = None if body.get("loss_prob") is None else float(body["loss_prob"])
        except (TypeError, ValueError) as exc:
            return 400, {"ok": False, "error": f"invalid numeric field: {exc}"}
        if not math.isfinite(duration_s) or duration_s < 0.0:
            return 400, {"ok": False, "error": "duration_s must be finite and >= 0"}

        now_s = self.now_s()
        matched: list[str] = []
        matched_pairs: set[tuple[str, str]] = set()
        for (src, dst), chan in sorted(self.channels.items()):
            fwd = (src_sel in ("*", src)) and (dst_sel in ("*", dst))
            rev = bidirectional and (src_sel in ("*", dst)) and (dst_sel in ("*", src))
            if fwd or rev:
                if action != "reset":
                    chan.set_fault(
                        action,
                        now_s,
                        duration_s=duration_s,
                        latency_ms=lat_ms,
                        jitter_ms=jit_ms,
                        loss_prob=loss_p,
                    )
                matched.append(f"{src}->{dst}")
                matched_pairs.add((min(src, dst), max(src, dst)))
        if not matched:
            return 404, {"ok": False, "error": f"no link matched src='{src_sel}' dst='{dst_sel}'"}

        reset_conns = 0
        if action == "reset":
            for pk in matched_pairs:
                for conn in list(self._tcp_conns.get(pk, ())):
                    conn.trigger_reset()
                    reset_conns += 1
            self._tcp_resets_total += reset_conns
        else:
            for pk in matched_pairs:
                self.notify_pair(pk)

        resp: dict[str, Any] = {
            "ok": True,
            "action": action,
            "matched_links": matched,
            "time_base": self.time_base,
            "sim_time_s": round(self.clock.now_s() if self.clock.has_clock else 0.0, 4),
            "now_s": round(now_s, 4),
        }
        if action == "reset":
            resp["reset_connections"] = reset_conns
        return 200, resp

    async def _handle_http(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            req_line = await asyncio.wait_for(reader.readline(), timeout=2.0)
            if not req_line:
                return
            parts = req_line.decode("ascii", errors="replace").strip().split(" ")
            if len(parts) < 2:
                return
            method, path = parts[0].upper(), parts[1].split("?", 1)[0]
            content_len = 0
            while True:
                hline = await asyncio.wait_for(reader.readline(), timeout=2.0)
                if not hline or hline in (b"\r\n", b"\n"):
                    break
                hstr = hline.decode("ascii", errors="replace")
                if ":" in hstr:
                    k, v = hstr.split(":", 1)
                    if k.strip().lower() == "content-length":
                        try:
                            content_len = max(0, min(65536, int(v.strip())))
                        except ValueError:
                            content_len = 0
            raw_body = b""
            if content_len > 0:
                raw_body = await asyncio.wait_for(reader.readexactly(content_len), timeout=2.0)

            code = 200
            payload: dict[str, Any]
            if method == "GET" and path == "/health":
                clk = self._clock_snapshot()
                payload = {
                    "ok": True,
                    "mode": self.plan["mode"],
                    "time_base": self.time_base,
                    "robots": sorted(self.robots.keys()),
                    "links": len(self.channels),
                    "sim_time_s": clk["sim_time_s"],
                    "rtf": clk["rtf"],
                    "mean_rtf": clk["mean_rtf"],
                    "min_1s_rtf": clk["min_1s_rtf"],
                }
            elif method == "GET" and path == "/status":
                payload = self.build_status()
            elif method == "GET" and path == "/links":
                payload = {"ok": True, "links": self.build_status()["links"]}
            elif method == "POST" and path == "/fault":
                try:
                    body = json.loads(raw_body.decode("utf-8")) if raw_body else {}
                    if not isinstance(body, dict):
                        raise ValueError("JSON body must be an object")
                except ValueError as exc:
                    code, payload = 400, {"ok": False, "error": str(exc)}
                else:
                    code, payload = self.apply_fault_request(body)
            elif method == "POST" and path == "/reset":
                for ch in self.channels.values():
                    ch.reset_stats()
                self.notify_all_pairs()
                payload = {"ok": True, "reset": True}
            else:
                code, payload = 404, {"ok": False, "error": f"unknown route {method} {path}"}

            body_bytes = (json.dumps(payload) + "\n").encode("utf-8")
            reason = {200: "OK", 400: "Bad Request", 404: "Not Found"}.get(code, "Error")
            hdr = (
                f"HTTP/1.1 {code} {reason}\r\n"
                "Content-Type: application/json\r\n"
                f"Content-Length: {len(body_bytes)}\r\n"
                "Connection: close\r\n\r\n"
            ).encode("ascii")
            writer.write(hdr + body_bytes)
            await writer.drain()
        except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError):
            pass
        finally:
            try:
                writer.close()
                await asyncio.wait_for(writer.wait_closed(), timeout=0.3)
            except (OSError, asyncio.TimeoutError):
                pass

    async def start(self) -> None:
        loop = asyncio.get_running_loop()
        self._bg_tasks.extend(self.clock.start(self.stop_event))
        self._bg_tasks.extend(self.gt.start(self.stop_event))
        await self._start_udp_endpoints(loop)
        await self._start_tcp_proxies()
        self._http_server = await asyncio.start_server(
            self._handle_http,
            host="127.0.0.1",
            port=int(self.plan["control_port"]),
            reuse_address=True,
        )
        if self.ready_file:
            tmp = f"{self.ready_file}.tmp.{os.getpid()}"
            with open(tmp, "w", encoding="utf-8") as fh:
                fh.write(
                    f"READY mode={self.plan['mode']} time_base={self.time_base} "
                    f"control_port={int(self.plan['control_port'])} "
                    f"robots={len(self.robots)} links={len(self.channels)}\n"
                )
            os.replace(tmp, self.ready_file)
        print(
            f"[d2d_mesh_sim] READY mode={self.plan['mode']} time_base={self.time_base} "
            f"control=http://127.0.0.1:{int(self.plan['control_port'])} "
            f"robots={','.join(sorted(self.robots.keys()))} links={len(self.channels)}",
            flush=True,
        )

    async def close(self) -> None:
        self.stop_event.set()
        self.notify_all_pairs()
        for conns in list(self._tcp_conns.values()):
            for conn in list(conns):
                conn.trigger_reset()
        for tr in self._udp_transports:
            try:
                tr.close()
            except OSError:
                pass
        self._udp_transports.clear()
        for srv in self._tcp_servers:
            srv.close()
        if self._http_server is not None:
            self._http_server.close()
        for t in list(self._active_tasks) + list(self._bg_tasks):
            t.cancel()
        all_t = list(self._active_tasks) + list(self._bg_tasks)
        if all_t:
            await asyncio.gather(*all_t, return_exceptions=True)
        self._active_tasks.clear()
        self._bg_tasks.clear()
        for srv in self._tcp_servers:
            try:
                await asyncio.wait_for(srv.wait_closed(), timeout=0.5)
            except (OSError, asyncio.TimeoutError):
                pass
        self._tcp_servers.clear()
        if self._http_server is not None:
            try:
                await asyncio.wait_for(self._http_server.wait_closed(), timeout=0.5)
            except (OSError, asyncio.TimeoutError):
                pass
            self._http_server = None
        if self.ready_file:
            try:
                os.unlink(self.ready_file)
            except OSError:
                pass
        clk = self._clock_snapshot()
        print(
            f"[d2d_mesh_sim] D2D_MESH_SUMMARY mode={self.plan['mode']} time_base={self.time_base} "
            f"has_sim_clock={clk['has_sim_clock']} sim_time_s={clk['sim_time_s']} "
            f"wall_time_s={clk['wall_time_s']} mean_rtf={clk['mean_rtf']} "
            f"min_1s_rtf={clk['min_1s_rtf']} rtf_1s_samples={clk['rtf_1s_samples']} "
            f"tcp_resets={self._tcp_resets_total}",
            flush=True,
        )

    async def serve_forever(self) -> None:
        await self.start()
        try:
            await self.stop_event.wait()
        finally:
            await self.close()


async def _run_cli(args: argparse.Namespace) -> int:
    with open(args.fleet_json, encoding="utf-8") as fh:
        raw = json.load(fh)
    if "robots" in raw and isinstance(raw["robots"], list):
        plan = build_mesh_plan_from_resolved_fleet(raw)
    else:
        plan = raw
    daemon = D2DMeshDaemon(plan, ready_file=args.ready_file, time_base_override=args.time_base)
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, daemon.stop_event.set)
        except NotImplementedError:
            pass
    await daemon.serve_forever()
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--fleet-json", required=True, help="Resolved fleet JSON from check_fleet_config.py --json (or mesh plan JSON).")
    p.add_argument("--ready-file", default="", help="Optional path to atomically write READY once all D2D sockets are bound.")
    p.add_argument("--time-base", choices=("wall", "sim"), default=None, help="Override d2d.time_base (default from fleet JSON: wall).")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        return asyncio.run(_run_cli(args))
    except (ValueError, KeyError) as exc:
        print(f"[d2d_mesh_sim] REFUSED: {exc}", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"[d2d_mesh_sim] FATAL: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
