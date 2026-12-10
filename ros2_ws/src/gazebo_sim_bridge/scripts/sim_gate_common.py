#!/usr/bin/env python3
"""Shared helpers, constants, and service callers for live simulator verification gates."""

import json
import math
import re
import subprocess
import time
import xml.etree.ElementTree as ET

import zmq

from stop_bound_policy import compute_post_watchdog_stop_bound_s
from stop_bound_policy import parse_diff_drive_xacro
from stop_bound_policy import parse_world_step_dt_s

ANSI_ESCAPE_RE = re.compile(r"\x1b\[[0-9;]*m")


def strip_ansi(text):
    return ANSI_ESCAPE_RE.sub("", text)


DISCLAIMER = "Generic diff-drive rig result — claims nothing about any physical robot."
WHEEL_RADIUS_M = 0.08
WHEEL_BASE_M = 0.50
ROOM_HALF_M = 4.90
DEFAULT_XACRO_PATH = "/opt/gazebo_sim/models/generic_diff_drive/generic_diff_drive.urdf.xacro"
DEFAULT_WORLD_SDF_PATH = "/opt/gazebo_sim/worlds/basic/calibration_room.sdf"


def derive_rig_watchdog_limits(xacro_path=DEFAULT_XACRO_PATH, world_sdf_path=DEFAULT_WORLD_SDF_PATH):
    """Read configured speed/ramp/lag/step from xacro and world SDF and derive post-watchdog stop bound."""
    try:
        cfg = parse_diff_drive_xacro(xacro_path)
        step_dt_s = parse_world_step_dt_s(world_sdf_path)
    except (OSError, ValueError, ET.ParseError) as exc:
        raise CannotRunError(f"failed to derive watchdog stop bound from rig/world config: {exc}") from exc
    bound_s = compute_post_watchdog_stop_bound_s(
        cfg["max_wheel_speed_rad_s"],
        cfg["decel_limit_rad_s2"],
        cfg["tau_motor_s"],
        step_dt_s,
    )
    return {
        "max_wheel_speed_rad_s": cfg["max_wheel_speed_rad_s"],
        "stop_decel_rad_s2": cfg["decel_limit_rad_s2"],
        "tau_motor_s": cfg["tau_motor_s"],
        "step_dt_s": step_dt_s,
        "max_stop_after_expiry_ms": bound_s * 1000.0,
    }


class CannotRunError(RuntimeError):
    """Raised when the simulator, a required stream, or a required service is unavailable (exit code 2)."""


def decode_ground_truth(raw):
    return json.loads(raw.decode("utf-8"))


def open_sub(ctx, endpoint):
    sock = ctx.socket(zmq.SUB)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.SUBSCRIBE, b"")
    sock.connect(endpoint)
    return sock


def open_push(ctx, endpoint, immediate=True):
    sock = ctx.socket(zmq.PUSH)
    sock.setsockopt(zmq.LINGER, 0)
    if immediate:
        sock.setsockopt(zmq.IMMEDIATE, 1)
    sock.connect(endpoint)
    return sock


def drain_latest(sock, decoder):
    latest = None
    while True:
        try:
            raw = sock.recv(zmq.NOBLOCK)
        except zmq.Again:
            return latest
        latest = decoder(raw)


def drain_all(sock, decoder):
    items = []
    while True:
        try:
            raw = sock.recv(zmq.NOBLOCK)
        except zmq.Again:
            return items
        items.append(decoder(raw))


def wait_for_stream(sock, decoder, name, timeout_s=25.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        item = drain_latest(sock, decoder)
        if item is not None:
            return item
        time.sleep(0.05)
    raise CannotRunError(f"timed out waiting {timeout_s:.1f}s for simulator {name} stream")


def wall_rms_for_scan(scan, gt_x, gt_y, yaw_start, omega_applied):
    errs = []
    amin = scan["angle_min"]
    ainc = scan["angle_inc"]
    sdir = scan["sweep_dir"]
    offsets = scan["offsets_us"]
    for i, r in enumerate(scan["ranges"]):
        if r <= 0.2 or r >= 12.0:
            continue
        dt_s = (offsets[i] * 1e-6) if offsets else 0.0
        theta = yaw_start + omega_applied * dt_s
        lx = gt_x + 0.18 * math.cos(theta)
        ly = gt_y + 0.18 * math.sin(theta)
        angle = theta + amin + i * sdir * ainc
        wx = lx + r * math.cos(angle)
        wy = ly + r * math.sin(angle)
        if math.hypot(wx - 4.2, wy - 4.1) < 0.45:
            continue
        dist = min(
            abs(ROOM_HALF_M - wx),
            abs(-ROOM_HALF_M - wx),
            abs(ROOM_HALF_M - wy),
            abs(-ROOM_HALF_M - wy),
        )
        errs.append(dist)
    if not errs:
        return 9.9, 9.9
    errs.sort()
    rms = math.sqrt(sum(e * e for e in errs) / len(errs))
    return rms, errs[len(errs) // 2]


def best_wall_rms(scan, gt_x, gt_y, yaw_guess, omega_applied):
    best_rms = 9.9
    best_med = 9.9
    best_y = yaw_guess
    for k in range(-25, 26):
        yaw = yaw_guess + k * 0.008
        rms, med = wall_rms_for_scan(scan, gt_x, gt_y, yaw, omega_applied)
        if rms < best_rms:
            best_rms = rms
            best_med = med
            best_y = yaw
    for k in range(-10, 11):
        yaw = best_y + k * 0.001
        rms, med = wall_rms_for_scan(scan, gt_x, gt_y, yaw, omega_applied)
        if rms < best_rms:
            best_rms = rms
            best_med = med
    return best_rms, best_med


def call_fault_service(fault_type, magnitude, duration_s, sensor_id=0, timeout_s=15.0):
    req = f"{{fault_type: '{fault_type}', magnitude: {magnitude}, duration_s: {duration_s}, sensor_id: {sensor_id}}}"
    try:
        proc = subprocess.run(
            ["ros2", "service", "call", "/gazebo_sim/inject_fault", "gazebo_sim_bridge/srv/InjectFault", req],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        raise CannotRunError(f"inject_fault({fault_type}) timed out after {timeout_s:.1f}s") from exc
    except OSError as exc:
        raise CannotRunError(f"inject_fault({fault_type}) failed to invoke ros2 CLI: {exc}") from exc
    if proc.returncode != 0 or "accepted=True" not in proc.stdout:
        raise CannotRunError(f"inject_fault({fault_type}) failed rc={proc.returncode} out={proc.stdout.strip()}")


def call_world_pause(world_name, paused, timeout_s=10.0):
    req = f"pause: {'true' if paused else 'false'}"
    try:
        proc = subprocess.run(
            [
                "gz",
                "service",
                "-s",
                f"/world/{world_name}/control",
                "--reqtype",
                "gz.msgs.WorldControl",
                "--reptype",
                "gz.msgs.Boolean",
                "--timeout",
                str(int(timeout_s * 1000)),
                "--req",
                req,
            ],
            capture_output=True,
            text=True,
            timeout=timeout_s + 2.0,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        raise CannotRunError(f"world pause({paused}) timed out after {timeout_s:.1f}s") from exc
    except OSError as exc:
        raise CannotRunError(f"world pause({paused}) failed to invoke gz CLI: {exc}") from exc
    if proc.returncode != 0 or "data: true" not in proc.stdout:
        raise CannotRunError(
            f"world pause({paused}) failed rc={proc.returncode} out={proc.stdout.strip()} err={proc.stderr.strip()}"
        )
