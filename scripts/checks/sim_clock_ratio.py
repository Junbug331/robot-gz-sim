#!/usr/bin/env python3
"""Measure Gazebo speed from the simulator and real timestamps in /clock."""
import argparse
from contextlib import contextmanager, redirect_stdout
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import sys
import time

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
_RUNTIME_DIR = str(Path(__file__).resolve().parent.parent / "runtime")
for _p in (_SCRIPT_DIR, _RUNTIME_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from process_guard import stop_process  # noqa: E402
from zmtp_parity_check import DEFAULT_MIN_RTF, DEFAULT_WARN_RTF

DEFAULT_TIMEOUT_S = 11
PERIOD_S = 10
ENTRYPOINT = "/usr/local/bin/gazebo_sim_entrypoint.sh"
TOPIC = ["gz", "topic", "-e", "-t", "/clock", "--json-output"]


def format_summary(ratio):
    if ratio == 0:
        return "paused (sim clock stopped)"
    if ratio >= DEFAULT_WARN_RTF:
        return f"simulator speed {ratio:.3f} of real time (OK: >= {DEFAULT_WARN_RTF}; one real-time clock)"
    severity = "VOID" if ratio < DEFAULT_MIN_RTF else "WARNING"
    limit = (f"< {DEFAULT_MIN_RTF}; run invalid for timing claims" if severity == "VOID"
             else f"< {DEFAULT_WARN_RTF}")
    cp = " (braking distance matches CP)" if severity == "WARNING" else ""
    return (f"{severity}: simulator speed {ratio:.3f} of real time ({limit}): "
            f"the robot moves at {ratio:.2f}x commanded speed, wheel/IMU odometry reads "
            f"{1/ratio:.2f}x long against the map and SLAM, and stop timeouts run "
            f"{1/ratio:.2f}x short{cp}; free host CPU or use --headless")


def clock_frame(line):
    msg = json.loads(line)
    def seconds(stamp):
        return int(stamp.get("sec", 0)) + int(stamp.get("nsec", 0)) * 1e-9
    return seconds(msg["sim"]), seconds(msg["real"])


def speed(start, end):
    ds, dr = (b - a for a, b in zip(start, end))
    if ds < 0 or dr < 0 or (ds > 0 and dr == 0):
        raise ValueError("discontinuous Gazebo clock")
    return ds / dr if ds else 0.0


@contextmanager
def subscription(cid):
    # Closing Docker stdin also stops the in-container subscriber on a silent topic.
    reader = 'setsid "$@" & p=$!; read -r _; kill -- "-$p" 2>/dev/null; wait "$p"'
    proc = subprocess.Popen(["docker", "exec", "-i", cid, ENTRYPOINT, "bash", "-c",
                             reader, "_", *TOPIC], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
        yield proc.stdout
    finally:
        proc.stdin.close()
        proc.stdout.close()
        try:
            proc.wait(timeout=DEFAULT_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            with redirect_stdout(sys.stderr):
                ended = stop_process(proc, name="sim_clock_ratio docker exec",
                                     stop_signal=signal.SIGKILL, expect_status=-signal.SIGKILL)
            if ended.failure:
                print(f"[sim_clock_ratio] teardown note: {ended.failure}", file=sys.stderr, flush=True)


def frames(stream, startup_timeout, timeout, stop_deadline):
    deadline = time.monotonic() + startup_timeout
    pending = b""
    while True:
        remaining = min(deadline, stop_deadline()) - time.monotonic()
        if remaining <= 0:
            yield None
            return
        if not select.select([stream], [], [], min(remaining, 0.2))[0]:
            continue
        chunk = os.read(stream.fileno(), 65536)
        if not chunk:
            return
        *lines, pending = (pending + chunk).split(b"\n")
        for line in lines:
            if line.strip():
                yield clock_frame(line)
                deadline = time.monotonic() + timeout


def snapshot(cid, timeout):
    cmd = ["docker", "exec", cid, ENTRYPOINT, "timeout", str(timeout),
           *TOPIC, "-n", "1"]
    try:
        result = subprocess.run(cmd, stdout=subprocess.PIPE, timeout=timeout, check=False)
    except subprocess.TimeoutExpired:
        return None
    if result.returncode == 0 and result.stdout.strip():
        return clock_frame(result.stdout.splitlines()[0])
    return None


def emit(args, phase, message):
    if args.monitor:
        message = f"[{datetime.now():%Y-%m-%d %H:%M:%S}] {phase} {message}"
        if args.monitor is not sys.stdout:
            print(message, file=args.monitor, flush=True)
    print(message, flush=True)


def clock_missing(had_clock, args):
    message = "VOID (clock silent)" if had_clock else f"unavailable (no /clock within {args.startup_timeout_s:g}s)"
    emit(args, "EXIT" if had_clock else "STARTUP", message)
    return 3 if had_clock else 1


def simulator_exited(args, stream_closed):
    if args.stopping_file and args.stopping_file.exists():
        return True
    if stream_closed:
        # The exec pipe can close before Docker publishes the exit status.
        command = ["docker", "wait", args.container]
    else:
        command = ["docker", "inspect", "-f", "{{.State.Running}}", args.container]
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=args.timeout_s)
    except subprocess.TimeoutExpired:
        return False
    if result.returncode == 0:
        return result.stdout.strip().isdecimal() if stream_closed else result.stdout.strip() == "false"
    return bool(args.stopping_file and args.stopping_file.exists())


def measure(args):
    stop_by = math.inf
    def stop(*_):
        nonlocal stop_by
        stop_by = min(stop_by, time.monotonic() + args.timeout_s)
    if args.monitor:
        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)

    start = last = bucket = None
    worst = None
    startup = True
    previous = ""
    started = periodic = bucket_wall = 0.0
    def report(phase, ratio):
        worst_text = "n/a" if worst is None else f"{worst:.4f}"
        whole = speed(start, last)
        line = format_summary(ratio)
        if ratio:
            line += f" | window RTF={ratio:.4f} whole RTF={whole:.4f} worst 1s RTF={worst_text}"
        elif args.monitor:
            line += f" | worst 1s RTF={worst_text}"
        emit(args, phase, line)

    with subscription(args.container) as stream:
        for frame in frames(stream, args.startup_timeout_s, args.timeout_s, lambda: stop_by):
            if frame is None:
                if start is not None and simulator_exited(args, stream_closed=False):
                    break
                return clock_missing(start is not None, args)
            last = frame
            now = time.monotonic()
            if start is None:
                start = bucket = last
                started = periodic = bucket_wall = now
            ratio = speed(bucket, last)
            if last[1] - bucket[1] >= 1 or (ratio == 0 and now - bucket_wall >= 1):
                if ratio > 0:
                    worst = ratio if worst is None else min(ratio, worst)
                state = ("paused" if ratio == 0 else "VOID" if ratio < DEFAULT_MIN_RTF else
                         "WARNING" if ratio < DEFAULT_WARN_RTF else "OK")
                if args.monitor and (startup or state != previous or now - periodic >= PERIOD_S):
                    report("STARTUP" if startup else "LIVE", ratio)
                    if startup or now - periodic >= PERIOD_S:
                        periodic = now
                    startup = False
                previous, bucket, bucket_wall = state, last, now
            if math.isfinite(stop_by) or (not args.monitor and now - started >= args.window_s):
                break
        else:
            if start is None:
                return clock_missing(False, args)
            if math.isinf(stop_by) and not simulator_exited(args, stream_closed=True):
                return clock_missing(True, args)
    ratio = speed(start, last)
    if args.write_start:
        args.write_start.write_text(f"{last[0]:.9f} {last[1]:.9f}\n")
    report("EXIT", ratio)
    return 3 if 0 < ratio < DEFAULT_MIN_RTF else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--container", required=True, help="12-64 char hex Docker container ID")
    ap.add_argument("--window-s", type=float, default=1.1, help="Wall seconds (0 = snapshot)")
    ap.add_argument("--timeout-s", type=float, default=DEFAULT_TIMEOUT_S, help="Silent clock timeout")
    ap.add_argument("--startup-timeout-s", type=float, help="Initial clock discovery timeout")
    ap.add_argument("--monitor", nargs="?", const=sys.stdout, type=argparse.FileType("w"), metavar="LOG",
                    help="Report until TERM, with live updates every 10 s and an optional log file")
    ap.add_argument("--stopping-file", type=Path, help="Launcher marker for an expected end of stream")
    ap.add_argument("--write-start", type=Path)
    ap.add_argument("--since-start", type=Path)
    args = ap.parse_args()
    if args.startup_timeout_s is None:
        args.startup_timeout_s = args.timeout_s
    if not re.fullmatch(r"[0-9a-f]{12,64}", args.container):
        ap.error("invalid container ID")
    if not all(math.isfinite(t) and t > 0 for t in (args.timeout_s, args.startup_timeout_s)):
        ap.error("timeouts must be finite and positive")
    if not math.isfinite(args.window_s) or args.window_s < 0:
        ap.error("window must be finite and nonnegative")
    try:
        if args.since_start or (args.window_s == 0 and not args.monitor):
            end = snapshot(args.container, args.timeout_s)
            if end is None:
                print("VOID (clock silent)" if args.since_start else
                      f"unavailable (no /clock within {args.timeout_s:g}s)")
                return 3 if args.since_start else 1
            if args.since_start:
                start = tuple(map(float, args.since_start.read_text().split()))
                if len(start) != 2:
                    raise ValueError("invalid baseline")
                ratio = speed(start, end)
                text = format_summary(ratio)
                if ratio:
                    text += f" | whole RTF={ratio:.4f} worst 1s RTF=n/a"
                print(text)
                return 3 if 0 < ratio < DEFAULT_MIN_RTF else 0
            if args.write_start:
                args.write_start.write_text(f"{end[0]:.9f} {end[1]:.9f}\n")
            print(f"clock snapshot sim={end[0]:.9f}s real={end[1]:.9f}s")
            return 0
        return measure(args)
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        emit(args, "EXIT", f"VOID (clock measurement failed: {exc})")
        return 3


if __name__ == "__main__":
    sys.exit(main())
