#!/usr/bin/env python3
"""Unprivileged D2D link impairment proxy (latency, jitter, random/burst loss, optional GT range cutoff).

Supports UDP datagrams and TCP/ZMQ byte streams with zero privileges (no CAP_NET_ADMIN / tc netem).
Default fleet mode is passthrough (no proxy); this tool is opt-in under d2d.mode: impaired.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import random
import signal
import socket
import struct
import sys
import time

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

try:
    from sim_clock_client import AsyncSimClockClient  # noqa: E402
except ImportError:
    AsyncSimClockClient = None  # type: ignore[assignment,misc]

ZMTP_GREETING = (
    b"\xff\x00\x00\x00\x00\x00\x00\x00\x00\x7f"
    + b"\x03\x00"
    + b"NULL"
    + (b"\x00" * 16)
    + b"\x00"
    + (b"\x00" * 31)
)


class LinkImpairmentModel:
    """Deterministic RF/wireless impairment model (latency, Gaussian jitter, loss, Gilbert-Elliott burst, range)."""

    def __init__(
        self,
        *,
        latency_ms: float = 15.0,
        jitter_ms: float = 5.0,
        loss_prob: float = 0.01,
        burst_prob: float = 0.002,
        burst_duration_ms: float = 250.0,
        max_range_m: float = 0.0,
        seed: int = 1,
    ) -> None:
        self.latency_s = max(0.0, float(latency_ms)) / 1000.0
        self.jitter_s = max(0.0, float(jitter_ms)) / 1000.0
        self.loss_prob = min(1.0, max(0.0, float(loss_prob)))
        self.burst_prob = min(1.0, max(0.0, float(burst_prob)))
        self.burst_duration_s = max(0.0, float(burst_duration_ms)) / 1000.0
        self.max_range_m = max(0.0, float(max_range_m))
        self._rng = random.Random(int(seed))
        self._burst_until_s = 0.0
        self.sent_count = 0
        self.dropped_loss = 0
        self.dropped_burst = 0
        self.dropped_range = 0

    def decide(self, now_s: float, distance_m: float | None = None) -> tuple[bool, float, str]:
        """Decide whether a packet/message is delivered and with what delay_s.

        Returns (deliver, delay_s, reason).
        """
        if self.max_range_m > 0.0 and distance_m is not None and distance_m > self.max_range_m:
            self.dropped_range += 1
            return False, 0.0, "range_exceeded"
        if now_s < self._burst_until_s:
            self.dropped_burst += 1
            return False, 0.0, "burst_blackout"
        if self.burst_prob > 0.0 and self.burst_duration_s > 0.0 and self._rng.random() < self.burst_prob:
            self._burst_until_s = now_s + self.burst_duration_s
            self.dropped_burst += 1
            return False, 0.0, "burst_blackout"
        if self.loss_prob > 0.0 and self._rng.random() < self.loss_prob:
            self.dropped_loss += 1
            return False, 0.0, "random_loss"
        delay = self.latency_s
        if self.jitter_s > 0.0:
            delay = max(0.0, delay + self._rng.gauss(0.0, self.jitter_s))
        self.sent_count += 1
        return True, delay, "delivered"


class GroundTruthDistanceTracker:
    """Subscribes to two Gazebo GT JSON ZMTP PUB sockets to compute live inter-robot distance."""

    def __init__(self, ep_a: tuple[str, int] | None, ep_b: tuple[str, int] | None) -> None:
        self._ep_a = ep_a
        self._ep_b = ep_b
        self._pose_a: tuple[float, float] | None = None
        self._pose_b: tuple[float, float] | None = None

    def distance_m(self) -> float | None:
        if self._pose_a is None or self._pose_b is None:
            return None
        return math.hypot(self._pose_a[0] - self._pose_b[0], self._pose_a[1] - self._pose_b[1])

    async def _watch(self, ep: tuple[str, int], slot: str, stop: asyncio.Event) -> None:
        while not stop.is_set():
            writer = None
            try:
                reader, writer = await asyncio.open_connection(ep[0], ep[1])
                writer.write(ZMTP_GREETING)
                await writer.drain()
                await reader.readexactly(64)
                prop = b"\x0bSocket-Type" + struct.pack(">I", 3) + b"SUB"
                ready = bytes((0x04, len(b"\x05READY" + prop))) + b"\x05READY" + prop
                writer.write(ready + bytes((0x00, 1, 0x01)))
                await writer.drain()
                # Read peer READY.
                fl = (await reader.readexactly(1))[0]
                sz = struct.unpack(">Q", await reader.readexactly(8))[0] if (fl & 0x02) else (await reader.readexactly(1))[0]
                await reader.readexactly(sz)
                while not stop.is_set():
                    fl = (await reader.readexactly(1))[0]
                    sz = struct.unpack(">Q", await reader.readexactly(8))[0] if (fl & 0x02) else (await reader.readexactly(1))[0]
                    data = await reader.readexactly(sz)
                    if fl & 0x04:
                        continue
                    obj = json.loads(data.decode("utf-8", errors="ignore"))
                    xy = (float(obj["x"]), float(obj["y"]))
                    if slot == "a":
                        self._pose_a = xy
                    else:
                        self._pose_b = xy
            except Exception:
                await asyncio.sleep(0.2)
            finally:
                if writer is not None:
                    try:
                        writer.close()
                        await writer.wait_closed()
                    except OSError:
                        pass

    def start(self, stop: asyncio.Event) -> list[asyncio.Task]:
        tasks = []
        if self._ep_a and self._ep_b:
            tasks.append(asyncio.create_task(self._watch(self._ep_a, "a", stop)))
            tasks.append(asyncio.create_task(self._watch(self._ep_b, "b", stop)))
        return tasks


def _parse_hp(spec: str) -> tuple[str, int]:
    if ":" not in spec:
        raise ValueError(f"invalid host:port '{spec}' (missing ':')")
    host, port_s = spec.rsplit(":", 1)
    if not host:
        raise ValueError(f"invalid host:port '{spec}' (empty host)")
    try:
        port = int(port_s)
    except ValueError as exc:
        raise ValueError(f"invalid port in '{spec}'") from exc
    if not (1 <= port <= 65535):
        raise ValueError(f"port out of range 1..65535 in '{spec}'")
    return host, port


async def _run_udp_proxy(
    listen_hp: tuple[str, int],
    target_hp: tuple[str, int],
    model: LinkImpairmentModel,
    tracker: GroundTruthDistanceTracker,
    stop: asyncio.Event,
    ready_file: str,
    sim_clock: AsyncSimClockClient | None = None,
) -> None:
    loop = asyncio.get_running_loop()
    delayed_tasks: set[asyncio.Task] = set()

    class UdpImpairProtocol(asyncio.DatagramProtocol):
        def __init__(self) -> None:
            self.transport: asyncio.DatagramTransport | None = None

        def connection_made(self, transport: asyncio.BaseTransport) -> None:
            self.transport = transport  # type: ignore[assignment]

        def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
            now_s = sim_clock.now_s() if sim_clock is not None else time.monotonic()
            deliver, delay_s, _ = model.decide(now_s, tracker.distance_m())
            if not deliver or self.transport is None:
                return
            if delay_s <= 0.0:
                if not self.transport.is_closing():
                    self.transport.sendto(data, target_hp)
            else:
                def _send_delayed(d: bytes = data) -> None:
                    if self.transport is not None and not self.transport.is_closing():
                        self.transport.sendto(d, target_hp)

                if sim_clock is not None:
                    task = sim_clock.schedule_later(delay_s, _send_delayed, stop=stop)
                    delayed_tasks.add(task)
                    task.add_done_callback(delayed_tasks.discard)
                else:
                    loop.call_later(delay_s, _send_delayed)

    transport, _ = await loop.create_datagram_endpoint(UdpImpairProtocol, local_addr=listen_hp)
    if ready_file:
        tmp = f"{ready_file}.tmp.{os.getpid()}"
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write("READY\n")
        os.replace(tmp, ready_file)
    try:
        await stop.wait()
    finally:
        for t in list(delayed_tasks):
            t.cancel()
        if delayed_tasks:
            await asyncio.gather(*list(delayed_tasks), return_exceptions=True)
        transport.close()


async def _run_tcp_proxy(
    listen_hp: tuple[str, int],
    target_hp: tuple[str, int],
    model: LinkImpairmentModel,
    tracker: GroundTruthDistanceTracker,
    stop: asyncio.Event,
    ready_file: str,
    sim_clock: AsyncSimClockClient | None = None,
) -> None:
    active_handlers: set[asyncio.Task] = set()

    async def handle(c_reader: asyncio.StreamReader, c_writer: asyncio.StreamWriter) -> None:
        task = asyncio.current_task()
        if task is not None:
            active_handlers.add(task)
        t_writer: asyncio.StreamWriter | None = None
        try:
            try:
                t_reader, t_writer = await asyncio.open_connection(target_hp[0], target_hp[1])
            except OSError:
                return

            async def pipe_impaired(src: asyncio.StreamReader, dst: asyncio.StreamWriter) -> bool:
                try:
                    while True:
                        chunk = await src.read(65536)
                        if not chunk:
                            if dst.can_write_eof() and not dst.is_closing():
                                try:
                                    dst.write_eof()
                                except OSError:
                                    pass
                            return False
                        now_s = sim_clock.now_s() if sim_clock is not None else time.monotonic()
                        deliver, delay_s, reason = model.decide(now_s, tracker.distance_m())
                        if not deliver:
                            # On TCP/ZMQ byte streams, dropping payload bytes would corrupt framing;
                            # disconnect cleanly on range cutoff, or sleep to emulate retransmit stall then forward intact.
                            if reason == "range_exceeded":
                                if not dst.is_closing():
                                    try:
                                        dst.close()
                                    except OSError:
                                        pass
                                return True
                            stall_s = max(delay_s, model.burst_duration_s if model.burst_duration_s > 0.0 else 0.05)
                            if sim_clock is not None:
                                await sim_clock.sleep_s(stall_s, stop=stop)
                            else:
                                await asyncio.sleep(stall_s)
                        elif delay_s > 0.0:
                            if sim_clock is not None:
                                await sim_clock.sleep_s(delay_s, stop=stop)
                            else:
                                await asyncio.sleep(delay_s)
                        dst.write(chunk)
                        await dst.drain()
                except (ConnectionError, OSError, asyncio.CancelledError):
                    return False

            t1 = asyncio.create_task(pipe_impaired(c_reader, t_writer))
            t2 = asyncio.create_task(pipe_impaired(t_reader, c_writer))
            try:
                done, pending = await asyncio.wait({t1, t2}, return_when=asyncio.FIRST_COMPLETED)
                range_cut = any(not t.cancelled() and t.exception() is None and t.result() is True for t in done)
                if range_cut:
                    for t in pending:
                        t.cancel()
                    if pending:
                        await asyncio.gather(*pending, return_exceptions=True)
                elif pending:
                    await asyncio.gather(*pending)
            finally:
                for t in (t1, t2):
                    if not t.done():
                        t.cancel()
                await asyncio.gather(t1, t2, return_exceptions=True)
        finally:
            if task is not None:
                active_handlers.discard(task)
            for w in (c_writer, t_writer):
                if w is not None:
                    try:
                        w.close()
                        await asyncio.wait_for(w.wait_closed(), timeout=0.5)
                    except (OSError, asyncio.TimeoutError):
                        pass

    srv = await asyncio.start_server(handle, host=listen_hp[0], port=listen_hp[1], reuse_address=True)
    if ready_file:
        tmp = f"{ready_file}.tmp.{os.getpid()}"
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write("READY\n")
        os.replace(tmp, ready_file)
    try:
        await stop.wait()
    finally:
        srv.close()
        for t in list(active_handlers):
            t.cancel()
        if active_handlers:
            await asyncio.gather(*list(active_handlers), return_exceptions=True)
        try:
            await asyncio.wait_for(srv.wait_closed(), timeout=1.0)
        except (OSError, asyncio.TimeoutError):
            pass


async def run_main(args: argparse.Namespace) -> int:
    model = LinkImpairmentModel(
        latency_ms=args.latency_ms,
        jitter_ms=args.jitter_ms,
        loss_prob=args.loss_prob,
        burst_prob=args.burst_prob,
        burst_duration_ms=args.burst_duration_ms,
        max_range_m=args.max_range_m,
        seed=args.seed,
    )
    ep_a = _parse_hp(args.gt_a) if args.gt_a else None
    ep_b = _parse_hp(args.gt_b) if args.gt_b else None
    ep_clk = _parse_hp(args.sim_clock_endpoint) if args.sim_clock_endpoint else None
    tracker = GroundTruthDistanceTracker(ep_a, ep_b)
    if ep_clk is not None and AsyncSimClockClient is None:
        raise RuntimeError("--sim-clock-endpoint requires sim_clock_client.py beside d2d_link_impair.py")
    sim_clock = AsyncSimClockClient(ep_clk) if ep_clk is not None else None
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, stop.set)
        except NotImplementedError:
            pass
    gt_tasks = tracker.start(stop)
    if sim_clock is not None:
        gt_tasks.extend(sim_clock.start(stop))
    try:
        listen_hp = _parse_hp(args.listen)
        target_hp = _parse_hp(args.target)
        if args.mode == "udp":
            await _run_udp_proxy(listen_hp, target_hp, model, tracker, stop, args.ready_file, sim_clock=sim_clock)
        else:
            await _run_tcp_proxy(listen_hp, target_hp, model, tracker, stop, args.ready_file, sim_clock=sim_clock)
    finally:
        stop.set()
        for t in gt_tasks:
            t.cancel()
        if gt_tasks:
            await asyncio.gather(*gt_tasks, return_exceptions=True)
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode", choices=("udp", "tcp"), default="udp")
    p.add_argument("--listen", required=True, help="Local listen host:port.")
    p.add_argument("--target", required=True, help="Target host:port.")
    p.add_argument("--latency-ms", type=float, default=15.0)
    p.add_argument("--jitter-ms", type=float, default=5.0)
    p.add_argument("--loss-prob", type=float, default=0.01)
    p.add_argument("--burst-prob", type=float, default=0.002)
    p.add_argument("--burst-duration-ms", type=float, default=250.0)
    p.add_argument("--max-range-m", type=float, default=0.0)
    p.add_argument("--gt-a", default="", help="Optional Gazebo GT host:port for robot A.")
    p.add_argument("--gt-b", default="", help="Optional Gazebo GT host:port for robot B.")
    p.add_argument("--sim-clock-endpoint", default="", help="Optional GZS1 SimClock host:port for fast-forward pacing.")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--ready-file", default="")
    return p


def main(argv: list[str] | None = None) -> int:
    try:
        return asyncio.run(run_main(build_arg_parser().parse_args(argv)))
    except ValueError as exc:
        print(f"[d2d_link_impair] REFUSED: {exc}", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"[d2d_link_impair] FATAL: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
