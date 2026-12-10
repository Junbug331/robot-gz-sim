#!/usr/bin/env python3
"""Measure loopback TCP delay with vs without tcp_uds_relay.py (FIDELITY.md C-NET-1).

Supports two reproducible modes:
  1. Default (microbenchmark): loopback echo RTT/one-way comparison for 68 B and 8720 B
     payloads on identical asyncio sockets, isolating both halves of tcp_uds_relay.py.
  2. --live-gzs1 --container <name>: measures live two-process GZS1 wheel_state
     (port 26550, 96 B) and lidar_scan (port 26560, 8720 B) one-way delay (arrival_mono_ns
     minus frame stamp_mono_ns, sharing one kernel CLOCK_MONOTONIC) directly inside the
     simulator container (pyzmq on 127.0.0.1) vs on the host (stdlib ZmtpClient on 127.0.0.1
     through both live relay halves), sampled sequentially. Its delta therefore includes
     the receiver-stack difference and sequential sampling alongside the two relay hops.
"""

import argparse
import asyncio
import json
import os
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
RUNTIME_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "runtime"))
BRIDGE_SCRIPTS = os.path.abspath(
    os.path.join(SCRIPT_DIR, "..", "..", "ros2_ws", "src", "gazebo_sim_bridge", "scripts")
)
for _p in (SCRIPT_DIR, RUNTIME_DIR, BRIDGE_SCRIPTS):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from gzs1_wire import decode_header  # noqa: E402
import tcp_uds_relay  # noqa: E402
from zmtp_parity_check import ZmtpClient  # noqa: E402

GZS1_MAGIC = b"GZS1"


def _temp_parent() -> str:
    return os.environ.get("TMPDIR") or tempfile.gettempdir()


def _math_ceil(value: float) -> int:
    iv = int(value)
    return iv if value <= iv else iv + 1


def _percentile(sorted_vals: list[float], pct: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = min(len(sorted_vals) - 1, int(_math_ceil(len(sorted_vals) * pct / 100.0)) - 1)
    return sorted_vals[max(0, idx)]


async def _measure_rtts_ms(port: int, payload_bytes: int, samples: int, warmup: int) -> list[float]:
    reader, writer = await asyncio.open_connection("127.0.0.1", port)
    sock = writer.get_extra_info("socket")
    if sock is not None:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    payload = GZS1_MAGIC + (b"\x5a" * max(0, payload_bytes - 4))
    rtts_ms: list[float] = []
    try:
        for i in range(warmup + samples):
            t0 = time.perf_counter_ns()
            writer.write(payload)
            await writer.drain()
            echoed = await reader.readexactly(len(payload))
            t1 = time.perf_counter_ns()
            if len(echoed) != len(payload):
                raise RuntimeError("short echo frame")
            if i >= warmup:
                rtts_ms.append((t1 - t0) / 1e6)
    finally:
        writer.close()
        await writer.wait_closed()
    return rtts_ms


async def run_benchmark(payload_bytes: int, samples: int, warmup: int) -> dict[str, float]:
    async def echo_handler(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        sock = writer.get_extra_info("socket")
        if sock is not None:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            while True:
                chunk = await reader.readexactly(payload_bytes)
                writer.write(chunk)
                await writer.drain()
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass
        finally:
            writer.close()
            await writer.wait_closed()

    echo_srv = await asyncio.start_server(echo_handler, host="127.0.0.1", port=0)
    echo_port = echo_srv.sockets[0].getsockname()[1]

    with tempfile.TemporaryDirectory(prefix="relay_lat_", dir=_temp_parent()) as scratch:
        uds_path = os.path.join(scratch, "lat.sock")
        uds_srvs, created_uds, uds_tasks = await tcp_uds_relay.start_relay_servers(
            "uds-to-tcp", [("127.0.0.1", echo_port, uds_path)]
        )
        tcp_srvs, _, tcp_tasks = await tcp_uds_relay.start_relay_servers(
            "tcp-to-uds", [("127.0.0.1", 0, uds_path)]
        )
        relay_port = tcp_srvs[0].sockets[0].getsockname()[1]
        try:
            direct_rtt = sorted(await _measure_rtts_ms(echo_port, payload_bytes, samples, warmup))
            relay_rtt = sorted(await _measure_rtts_ms(relay_port, payload_bytes, samples, warmup))
        finally:
            await tcp_uds_relay.close_relay_servers(tcp_srvs, [], tcp_tasks)
            await tcp_uds_relay.close_relay_servers(uds_srvs, created_uds, uds_tasks)
            echo_srv.close()
            await echo_srv.wait_closed()

    # One-way delay is half of symmetric loopback round-trip time.
    direct_ow = [v * 0.5 for v in direct_rtt]
    relay_ow = [v * 0.5 for v in relay_rtt]
    return {
        "direct_ow_med_ms": statistics.median(direct_ow),
        "direct_ow_p99_ms": _percentile(direct_ow, 99.0),
        "relay_ow_med_ms": statistics.median(relay_ow),
        "relay_ow_p99_ms": _percentile(relay_ow, 99.0),
        "delta_ow_med_ms": statistics.median(relay_ow) - statistics.median(direct_ow),
        "delta_ow_p99_ms": _percentile(relay_ow, 99.0) - _percentile(direct_ow, 99.0),
        "direct_rtt_med_ms": statistics.median(direct_rtt),
        "relay_rtt_med_ms": statistics.median(relay_rtt),
    }


def sample_live_gzs1_delays_ms(host: str, port: int, count: int, warmup: int, timeout_s: float) -> tuple[list[float], int]:
    """Receive GZS1 PUB frames over stdlib ZMTP and record (CLOCK_MONOTONIC - stamp_mono_ns) in ms."""
    sub = ZmtpClient(host, port, "SUB", timeout_s=min(5.0, timeout_s))
    delays_ms: list[float] = []
    frame_len = 0
    deadline = time.monotonic() + timeout_s
    seen = 0
    try:
        while len(delays_ms) < count and time.monotonic() < deadline:
            raw = sub.recv_message(timeout_s=min(2.0, max(0.1, deadline - time.monotonic())))
            if raw is None or len(raw) < 32 or raw[:4] != GZS1_MAGIC:
                continue
            now_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            _, _, _, stamp_ns = decode_header(raw)
            seen += 1
            frame_len = len(raw)
            if seen > warmup:
                delays_ms.append((now_ns - stamp_ns) / 1e6)
    finally:
        sub.close()
    if len(delays_ms) < count:
        raise RuntimeError(f"timed out collecting {count} GZS1 frames on {host}:{port} (got {len(delays_ms)})")
    return sorted(delays_ms), frame_len


def _sample_direct_in_container(container: str, port: int, count: int, warmup: int, timeout_s: float) -> tuple[list[float], int]:
    """Run direct 127.0.0.1 pyzmq SUB sampler inside the simulator container (same kernel CLOCK_MONOTONIC)."""
    inline_py = (
        "import json, sys, time, zmq; "
        "sys.path.insert(0, '/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts'); "
        "from gzs1_wire import decode_header; "
        "port, count, warmup, timeout_s = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4]); "
        "ctx = zmq.Context.instance(); s = ctx.socket(zmq.SUB); s.setsockopt(zmq.LINGER, 0); "
        "s.setsockopt(zmq.SUBSCRIBE, b''); s.setsockopt(zmq.RCVTIMEO, 2000); s.connect(f'tcp://127.0.0.1:{port}'); "
        "vals, seen, flen, dl = [], 0, 0, time.monotonic() + timeout_s; "
        "\nwhile len(vals) < count and time.monotonic() < dl:\n"
        "  try:\n    raw = s.recv()\n  except zmq.Again:\n    continue\n"
        "  if len(raw) < 32 or raw[:4] != b'GZS1': continue\n"
        "  now_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)\n"
        "  _, _, _, stamp_ns = decode_header(raw)\n"
        "  seen += 1; flen = len(raw)\n"
        "  if seen > warmup: vals.append((now_ns - stamp_ns) / 1e6)\n"
        "s.close(); vals.sort(); print(json.dumps({'delays': vals, 'bytes': flen}))"
    )
    proc = subprocess.run(
        ["docker", "exec", container, "python3", "-B", "-c", inline_py, str(port), str(count), str(warmup), str(timeout_s)],
        capture_output=True,
        text=True,
        timeout=timeout_s + 15.0,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"direct container probe failed rc={proc.returncode}: {proc.stderr.strip()}")
    data = json.loads(proc.stdout.strip().splitlines()[-1])
    if len(data["delays"]) < count:
        raise RuntimeError(f"direct container probe collected {len(data['delays'])}/{count} on port {port}")
    return data["delays"], int(data["bytes"])


def run_live_gzs1(container: str, host: str, wheel_n: int, lidar_n: int, timeout_s: float) -> int:
    streams = (
        ("wheel_state", 26550, wheel_n, 20),
        ("lidar_scan", 26560, lidar_n, 5),
    )
    for name, port, count, warmup in streams:
        direct_ms, d_bytes = _sample_direct_in_container(container, port, count, warmup, timeout_s)
        relay_ms, r_bytes = sample_live_gzs1_delays_ms(host, port, count, warmup, timeout_s)
        d_med, d_p99 = statistics.median(direct_ms), _percentile(direct_ms, 99.0)
        r_med, r_p99 = statistics.median(relay_ms), _percentile(relay_ms, 99.0)
        print(
            f"RELAY_LATENCY_LIVE stream={name}_{r_bytes}B samples={count} direct_bytes={d_bytes} "
            f"direct_med_ms={d_med:.3f} direct_p99_ms={d_p99:.3f} "
            f"relay_med_ms={r_med:.3f} relay_p99_ms={r_p99:.3f} "
            f"added_med_ms={r_med - d_med:.3f} added_p99_ms={r_p99 - d_p99:.3f}",
            flush=True,
        )
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=1000)
    parser.add_argument("--warmup", type=int, default=50)
    parser.add_argument("--live-gzs1", action="store_true", help="Measure live GZS1 streams direct vs relayed.")
    parser.add_argument("--container", default="", help="Running simulator container name for --live-gzs1.")
    parser.add_argument("--host", default="127.0.0.1", help="Host loopback address for --live-gzs1.")
    parser.add_argument("--wheel-samples", type=int, default=300)
    parser.add_argument("--lidar-samples", type=int, default=40)
    parser.add_argument("--timeout-s", type=float, default=20.0)
    args = parser.parse_args(argv)

    if args.live_gzs1:
        if not args.container:
            parser.error("--live-gzs1 requires --container <running_gazebo_sim_container>")
        return run_live_gzs1(args.container, args.host, args.wheel_samples, args.lidar_samples, args.timeout_s)

    for label, size in (("wheel_cmd_68B", 68), ("lidar_scan_8720B", 8720)):
        res = asyncio.run(run_benchmark(size, args.samples, args.warmup))
        print(
            f"RELAY_LATENCY payload={label} samples={args.samples} "
            f"direct_oneway_med_ms={res['direct_ow_med_ms']:.3f} direct_oneway_p99_ms={res['direct_ow_p99_ms']:.3f} "
            f"relay_oneway_med_ms={res['relay_ow_med_ms']:.3f} relay_oneway_p99_ms={res['relay_ow_p99_ms']:.3f} "
            f"added_oneway_med_ms={res['delta_ow_med_ms']:.3f} added_oneway_p99_ms={res['delta_ow_p99_ms']:.3f} "
            f"direct_rtt_med_ms={res['direct_rtt_med_ms']:.3f} relay_rtt_med_ms={res['relay_rtt_med_ms']:.3f}",
            flush=True,
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
