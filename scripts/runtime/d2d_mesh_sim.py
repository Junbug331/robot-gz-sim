#!/usr/bin/env python3
"""Unprivileged multi-robot Device-to-Device (D2D) wireless mesh simulator.

Simulates an N-robot wireless network (Wi-Fi / UWB / mesh D2D) on loopback with zero
root or CAP_NET_ADMIN privileges:
  - Per-robot UDP broadcast TX socket -> fans out to all peers through independent links
  - Per-ordered-pair (src -> dst) UDP unicast TX socket -> delivers to dst's UDP RX port
  - Per-ordered-pair (src -> dst) TCP/ZMQ peer proxy -> forwards to dst's d2d_pub_port
    without corrupting byte-stream framing (stalls on loss/burst, disconnects on blackout/range)
  - Live 3D ground-truth distance tracking from every robot's Gazebo GT ZMTP PUB socket
  - Live simulated-time clock tracking (GZS1 type=9 SimClock) so delays and bursts scale
    accurately in both 1x wall mode and fast_forward mode
  - Live HTTP/JSON control & telemetry API (/health, /status, /links, /fault, /reset)
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import random
import signal
import struct
import sys
import time
from dataclasses import dataclass
from typing import Any

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from d2d_link_impair import LinkImpairmentModel, ZMTP_GREETING  # noqa: E402
from fleet_seed import sha256_u32  # noqa: E402
from gzs1_edge_relay import parse_sim_clock_payload  # noqa: E402

MAX_INFLIGHT_UDP = 4096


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
    """Tracks Gazebo GZS1 SimClock (type=9) so delays & burst/fault timers follow simulated time."""

    def __init__(self, endpoint: tuple[str, int] | None = None) -> None:
        self._endpoint = endpoint
        self.has_clock = False
        self.sim_time_s = 0.0
        self.paused = False
        self.rtf = 1.0
        self._last_wall_s: float | None = None
        self._last_sim_s: float | None = None

    def observe(self, sim_time_ns: int, paused: bool, wall_s: float | None = None) -> None:
        now_w = time.monotonic() if wall_s is None else float(wall_s)
        sim_s = float(sim_time_ns) * 1e-9
        if self._last_wall_s is not None and self._last_sim_s is not None:
            dw = now_w - self._last_wall_s
            ds = sim_s - self._last_sim_s
            if not paused and dw >= 0.01 and ds >= 0.0:
                inst_rtf = max(0.1, min(20.0, ds / dw))
                self.rtf = 0.7 * self.rtf + 0.3 * inst_rtf
        self.has_clock = True
        self.sim_time_s = sim_s
        self.paused = bool(paused)
        self._last_wall_s = now_w
        self._last_sim_s = sim_s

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

    def __init__(self, endpoints: dict[str, tuple[str, int]]) -> None:
        self._endpoints = dict(endpoints)
        self._poses: dict[str, tuple[float, float, float, float, float]] = {}

    def set_pose(self, robot: str, x: float, y: float, z: float = 0.0, yaw: float = 0.0, wall_s: float | None = None) -> None:
        self._poses[robot] = (
            float(x),
            float(y),
            float(z),
            float(yaw),
            time.monotonic() if wall_s is None else float(wall_s),
        )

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
        self.range_fade_start_m = max(0.0, float(range_fade_start_m))
        self.latency_ms_per_m = max(0.0, float(latency_ms_per_m))
        self._fade_rng = random.Random(sha256_u32(f"{seed}:fade"))
        self._fault: FaultOverride | None = None
        self.dropped_fault = 0
        self.dropped_fade = 0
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
        self.bytes_forwarded = 0
        self.last_delay_s = 0.0

    def active_fault(self, now_s: float) -> FaultOverride | None:
        if self._fault is None:
            return None
        if self._fault.until_s > 0.0 and now_s >= self._fault.until_s:
            self._fault = None
            return None
        return self._fault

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
            # Undo base.sent_count increment for fade drop so sent_count reflects actual deliveries.
            self.base.sent_count = max(0, self.base.sent_count - 1)
            self.dropped_fade += 1
            return False, 0.0, "range_fade_loss"

        if distance_m is not None and self.latency_ms_per_m > 0.0:
            delay_s += (distance_m * self.latency_ms_per_m) / 1000.0

        self.bytes_forwarded += max(0, int(payload_bytes))
        self.last_delay_s = delay_s
        return True, delay_s, "delivered"

    def stats(self, now_s: float, distance_m: float | None) -> dict[str, Any]:
        fault = self.active_fault(now_s)
        in_range = True
        if self.base.max_range_m > 0.0 and distance_m is not None and distance_m > self.base.max_range_m:
            in_range = False
        if fault is not None and fault.action == "blackout":
            in_range = False
        return {
            "src": self.src,
            "dst": self.dst,
            "mode": self.mode,
            "distance_m": None if distance_m is None else round(distance_m, 4),
            "max_range_m": self.base.max_range_m,
            "in_range": in_range,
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
            "bytes_forwarded": self.bytes_forwarded,
            "last_delay_ms": round(self.last_delay_s * 1000.0, 3),
        }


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
        robot_entries[name] = {
            "name": name,
            "role": str(r.get("role", "peer")),
            "web_port": int(r.get("web_port", 9090 + idx)),
            "d2d_pub_port": int(r.get("d2d_pub_port", 5556 + idx * 10)),
            "d2d_sub_port": int(r.get("d2d_sub_port", 5557 + idx * 10)),
            "udp_rx_port": int(rmesh["udp_rx_port"]),
            "udp_bcast_tx_port": int(rmesh["udp_bcast_tx_port"]),
            "peers": rmesh.get("peers") or {},
        }
    return {
        "mode": str(d2d.get("mode", "passthrough")),
        "seed": int(d2d.get("seed", 1)),
        "latency_ms": float(d2d.get("latency_ms", 15.0)),
        "jitter_ms": float(d2d.get("jitter_ms", 5.0)),
        "loss_prob": float(d2d.get("loss_prob", 0.0)),
        "burst_prob": float(d2d.get("burst_prob", 0.0)),
        "burst_duration_ms": float(d2d.get("burst_duration_ms", 250.0)),
        "max_range_m": float(d2d.get("max_range_m", 0.0)),
        "range_fade_start_m": float(d2d.get("range_fade_start_m", 0.0)),
        "latency_ms_per_m": float(d2d.get("latency_ms_per_m", 0.0)),
        "control_port": int(mesh["control_port"]),
        "sim_clock_endpoint": sim_clock_ep,
        "gt_endpoints": gt_endpoints,
        "robots": robot_entries,
    }


def write_robot_topology_files(plan: dict[str, Any], per_robot_paths: dict[str, str], summary_path: str = "") -> None:
    """Write per-robot d2d_topology.json manifests (and optional full summary manifest)."""
    ctl_url = f"http://127.0.0.1:{int(plan['control_port'])}"
    robots = plan["robots"]
    for rname, out_path in per_robot_paths.items():
        if rname not in robots:
            continue
        me = robots[rname]
        peers_doc: dict[str, Any] = {}
        for pname, pinfo in sorted((me.get("peers") or {}).items()):
            peer_meta = robots.get(pname) or {}
            peers_doc[pname] = {
                "role": peer_meta.get("role", "peer"),
                "udp_tx_endpoint": f"127.0.0.1:{int(pinfo['udp_tx_port'])}",
                "udp_tx_port": int(pinfo["udp_tx_port"]),
                "tcp_proxy_endpoint": f"127.0.0.1:{int(pinfo['tcp_proxy_port'])}",
                "tcp_proxy_port": int(pinfo["tcp_proxy_port"]),
                "zmq_sub_endpoint": f"tcp://127.0.0.1:{int(pinfo['tcp_proxy_port'])}",
                "peer_d2d_pub_port": int(peer_meta.get("d2d_pub_port", 0)),
                "peer_web_url": f"http://127.0.0.1:{int(peer_meta.get('web_port', 0))}",
            }
        doc = {
            "d2d_schema_version": 1,
            "robot_id": rname,
            "role": me.get("role", "peer"),
            "mode": plan["mode"],
            "control_url": ctl_url,
            "channel": {
                "latency_ms": plan["latency_ms"],
                "jitter_ms": plan["jitter_ms"],
                "loss_prob": plan["loss_prob"],
                "burst_prob": plan["burst_prob"],
                "burst_duration_ms": plan["burst_duration_ms"],
                "max_range_m": plan["max_range_m"],
                "range_fade_start_m": plan["range_fade_start_m"],
                "latency_ms_per_m": plan["latency_ms_per_m"],
            },
            "self": {
                "udp_rx_endpoint": f"127.0.0.1:{int(me['udp_rx_port'])}",
                "udp_rx_port": int(me["udp_rx_port"]),
                "udp_bcast_tx_endpoint": f"127.0.0.1:{int(me['udp_bcast_tx_port'])}",
                "udp_bcast_tx_port": int(me["udp_bcast_tx_port"]),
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


class D2DMeshDaemon:
    """Asyncio multi-robot D2D wireless mesh server (UDP broadcast/unicast + TCP/ZMQ proxies + HTTP API)."""

    def __init__(self, plan: dict[str, Any], *, ready_file: str = "") -> None:
        self.plan = plan
        self.ready_file = ready_file
        self.robots: dict[str, dict[str, Any]] = plan["robots"]
        self.stop_event = asyncio.Event()
        sc_ep = plan.get("sim_clock_endpoint")
        self.clock = SimTimeTracker((str(sc_ep[0]), int(sc_ep[1])) if sc_ep else None)
        gt_eps = {k: (str(v[0]), int(v[1])) for k, v in (plan.get("gt_endpoints") or {}).items()}
        self.gt = FleetGroundTruthTracker(gt_eps)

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
        self._inflight_udp = 0
        self._udp_queue_drops = 0
        self._started_wall_s = time.monotonic()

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
        now_s = self.clock.now_s()
        dist_m = self.gt.distance_m(src, dst)
        deliver, delay_sim_s, _ = chan.decide(now_s, dist_m, payload_bytes=len(data))
        if not deliver or transport.is_closing():
            return
        delay_wall_s = self.clock.sim_delay_to_wall_s(delay_sim_s)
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
                target_port = int(self.robots[dst]["d2d_pub_port"])
                # Subscriber src connects to peer dst's PUB port: data flows dst -> src (and control src -> dst).
                chan_fwd = self.channels[(dst, src)]
                chan_rev = self.channels[(src, dst)]

                async def _make_handler(
                    c_reader: asyncio.StreamReader,
                    c_writer: asyncio.StreamWriter,
                    *,
                    t_port: int = target_port,
                    ch_d2s: MeshLinkChannel = chan_fwd,
                    ch_s2d: MeshLinkChannel = chan_rev,
                    s_name: str = src,
                    d_name: str = dst,
                ) -> None:
                    task = asyncio.current_task()
                    if task is not None:
                        self._active_tasks.add(task)
                    t_writer: asyncio.StreamWriter | None = None
                    try:
                        # If link is currently in blackout or out of range, refuse immediately.
                        now_s = self.clock.now_s()
                        dist_m = self.gt.distance_m(d_name, s_name)
                        fault = ch_d2s.active_fault(now_s)
                        if (fault is not None and fault.action == "blackout") or (
                            ch_d2s.base.max_range_m > 0.0 and dist_m is not None and dist_m > ch_d2s.base.max_range_m
                        ):
                            return
                        try:
                            t_reader, t_writer = await asyncio.open_connection("127.0.0.1", t_port)
                        except OSError:
                            return

                        async def _pipe(
                            reader: asyncio.StreamReader,
                            writer: asyncio.StreamWriter,
                            chan: MeshLinkChannel,
                        ) -> bool:
                            try:
                                while not self.stop_event.is_set():
                                    chunk = await reader.read(65536)
                                    if not chunk:
                                        if writer.can_write_eof() and not writer.is_closing():
                                            try:
                                                writer.write_eof()
                                            except OSError:
                                                pass
                                        return False
                                    dist = self.gt.distance_m(chan.src, chan.dst)
                                    deliver, delay_sim_s, reason = chan.decide(
                                        self.clock.now_s(), dist, payload_bytes=len(chunk)
                                    )
                                    if not deliver:
                                        if reason in ("range_exceeded", "fault_blackout"):
                                            if not writer.is_closing():
                                                try:
                                                    writer.close()
                                                except OSError:
                                                    pass
                                            return True
                                        stall_sim_s = max(
                                            delay_sim_s,
                                            chan.base.burst_duration_s if chan.base.burst_duration_s > 0.0 else 0.05,
                                        )
                                        await asyncio.sleep(self.clock.sim_delay_to_wall_s(stall_sim_s))
                                    elif delay_sim_s > 0.0:
                                        await asyncio.sleep(self.clock.sim_delay_to_wall_s(delay_sim_s))
                                    if writer.is_closing():
                                        return False
                                    writer.write(chunk)
                                    await writer.drain()
                                return False
                            except (ConnectionError, OSError, asyncio.CancelledError):
                                return False

                        t1 = asyncio.create_task(_pipe(c_reader, t_writer, ch_s2d))
                        t2 = asyncio.create_task(_pipe(t_reader, c_writer, ch_d2s))
                        try:
                            done, pending = await asyncio.wait({t1, t2}, return_when=asyncio.FIRST_COMPLETED)
                            hard_cut = any(
                                (not t.cancelled()) and t.exception() is None and t.result() is True for t in done
                            )
                            if hard_cut:
                                for t in pending:
                                    t.cancel()
                                if pending:
                                    await asyncio.gather(*pending, return_exceptions=True)
                            elif pending:
                                await asyncio.gather(*pending, return_exceptions=True)
                        finally:
                            for t in (t1, t2):
                                if not t.done():
                                    t.cancel()
                            await asyncio.gather(t1, t2, return_exceptions=True)
                    finally:
                        if task is not None:
                            self._active_tasks.discard(task)
                        for w in (c_writer, t_writer):
                            if w is not None:
                                try:
                                    w.close()
                                    await asyncio.wait_for(w.wait_closed(), timeout=0.3)
                                except (OSError, asyncio.TimeoutError):
                                    pass

                srv = await asyncio.start_server(_make_handler, host="127.0.0.1", port=listen_port, reuse_address=True)
                self._tcp_servers.append(srv)

    def build_status(self) -> dict[str, Any]:
        now_s = self.clock.now_s()
        links = {}
        for (src, dst), chan in sorted(self.channels.items()):
            links[f"{src}->{dst}"] = chan.stats(now_s, self.gt.distance_m(src, dst))
        return {
            "ok": True,
            "mode": self.plan["mode"],
            "control_port": int(self.plan["control_port"]),
            "uptime_wall_s": round(max(0.0, time.monotonic() - self._started_wall_s), 3),
            "clock": {
                "has_sim_clock": self.clock.has_clock,
                "sim_time_s": round(now_s, 4),
                "paused": self.clock.paused,
                "rtf": round(self.clock.rtf, 3),
            },
            "inflight_udp": self._inflight_udp,
            "udp_queue_drops": self._udp_queue_drops,
            "robots": self.gt.snapshot(),
            "links": links,
        }

    def apply_fault_request(self, body: dict[str, Any]) -> tuple[int, dict[str, Any]]:
        action = str(body.get("action", "")).strip().lower()
        if action not in ("blackout", "impair", "clear"):
            return 400, {"ok": False, "error": f"invalid action '{action}' (expected blackout|impair|clear)"}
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

        now_s = self.clock.now_s()
        matched: list[str] = []
        for (src, dst), chan in sorted(self.channels.items()):
            fwd = (src_sel in ("*", src)) and (dst_sel in ("*", dst))
            rev = bidirectional and (src_sel in ("*", dst)) and (dst_sel in ("*", src))
            if fwd or rev:
                chan.set_fault(
                    action,
                    now_s,
                    duration_s=duration_s,
                    latency_ms=lat_ms,
                    jitter_ms=jit_ms,
                    loss_prob=loss_p,
                )
                matched.append(f"{src}->{dst}")
        if not matched:
            return 404, {"ok": False, "error": f"no link matched src='{src_sel}' dst='{dst_sel}'"}
        return 200, {"ok": True, "action": action, "matched_links": matched, "sim_time_s": round(now_s, 4)}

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
                payload = {
                    "ok": True,
                    "mode": self.plan["mode"],
                    "robots": sorted(self.robots.keys()),
                    "links": len(self.channels),
                    "sim_time_s": round(self.clock.now_s(), 4),
                    "rtf": round(self.clock.rtf, 3),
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
                    f"READY mode={self.plan['mode']} control_port={int(self.plan['control_port'])} "
                    f"robots={len(self.robots)} links={len(self.channels)}\n"
                )
            os.replace(tmp, self.ready_file)
        print(
            f"[d2d_mesh_sim] READY mode={self.plan['mode']} control=http://127.0.0.1:{int(self.plan['control_port'])} "
            f"robots={','.join(sorted(self.robots.keys()))} links={len(self.channels)}",
            flush=True,
        )

    async def close(self) -> None:
        self.stop_event.set()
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
    daemon = D2DMeshDaemon(plan, ready_file=args.ready_file)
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
