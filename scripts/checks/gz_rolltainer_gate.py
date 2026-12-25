#!/usr/bin/env python3
"""Standalone one-command multi-cold-start regression gate (G6) for robot-gz-sim.

Verifies repeated cold starts of the isolated Gazebo Jetty simulator using only
scripts/run_gazebo_sim.sh, loopback GZS1/ground-truth TCP streams, and container-private
SocketCAN can2 (zero external runtime dependencies beyond Python 3 stdlib and Docker).
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any

SIM_ROOT = Path(__file__).resolve().parents[2]
CHECKS_DIR = Path(__file__).resolve().parent
BRIDGE_SCRIPTS = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
for _p in (str(BRIDGE_SCRIPTS), str(CHECKS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from check_loopback_ports import find_port_holders  # noqa: E402
from gzs1_wire import decode_header, decode_imu, decode_lidar_scan, decode_wheel_state  # noqa: E402
from zmtp_parity_check import CannotRunError, ZmtpClient  # noqa: E402

SIM_FAIL_CLASSES = frozenset({
    "LAUNCH_REFUSED",
    "READY_TIMEOUT",
    "VCAN_SETUP",
    "STREAM_MISSING",
    "STREAM_STALL",
    "STREAM_RATE",
    "STREAM_WIRE",
    "RTF_LOW",
    "LIFT_CAN",
    "NOISE_REPEAT",
    "SEED_DIVERGE",
    "TEARDOWN_LEAK",
})

# Lift physical/protocol constants matching cpp/orgo_lift/OrgoDeckController.cpp.
LIFT_TX_ID = 0x607
LIFT_RX_ID = 0x587
LIFT_PULSES_PER_M = 120000.0
LIFT_FULL_STROKE_PULSES = 12000
LIFT_SWITCH_TOL_PULSES = 4

# Stream specification: (name, port, gzs1_type_or_None, sensor_id, min_hz).
STREAM_SPECS: tuple[tuple[str, int, int | None, int, float], ...] = (
    ("sim_clock", 26549, 9, 0, 5.0),
    ("wheel_state", 26550, 1, 0, 45.0),
    ("lidar_0", 26560, 2, 0, 8.0),
    ("lidar_1", 26561, 2, 1, 8.0),
    ("imu", 26570, 3, 0, 50.0),
    ("depth_0", 26575, 8, 0, 5.0),
    ("depth_1", 26576, 8, 1, 5.0),
    ("ground_truth", 26595, None, 0, 5.0),
)

ALL_TARGET_PORTS = (26549, 26550, 26551, 26560, 26561, 26570, 26575, 26576, 26595)


@dataclass(frozen=True)
class RobotGateProfile:
    robot: str
    can_lift_deck: bool
    has_lidar_1: bool
    has_front_depth: bool
    has_back_depth: bool
    stream_specs: tuple[tuple[str, int, int | None, int, float], ...]
    target_ports: tuple[int, ...]

    @property
    def has_depth(self) -> bool:
        return self.has_front_depth or self.has_back_depth


def _parse_model_yaml_sections(path: Path) -> tuple[dict[str, str], set[str]]:
    """Stdlib parser for top-level capabilities booleans and sensors subkeys in model.yaml."""
    capabilities: dict[str, str] = {}
    sensors: set[str] = set()
    section: str | None = None
    for raw in path.read_text(encoding="utf-8").splitlines():
        stripped = raw.split("#", 1)[0].rstrip()
        if not stripped:
            continue
        indent = len(raw) - len(raw.lstrip(" "))
        if indent == 0:
            key = stripped.split(":", 1)[0].strip()
            section = key if stripped.endswith(":") else None
        elif indent == 2 and ":" in stripped:
            key, val = stripped.strip().split(":", 1)
            key = key.strip()
            val = val.strip()
            if section == "capabilities":
                capabilities[key] = val.lower()
            elif section == "sensors":
                sensors.add(key)
    return capabilities, sensors


def resolve_robot_gate_profile(robot: str, sim_root: Path = SIM_ROOT, slot: int = 0) -> RobotGateProfile:
    """Derive active GZS1 streams, depth, and lift capabilities from models/<robot>/model.yaml."""
    if not (0 <= slot <= 9):
        raise ValueError(f"--slot must be in 0..9 (got {slot!r})")
    port_offset = slot * 100
    model_yaml = sim_root / "models" / robot / "model.yaml"
    if not model_yaml.is_file():
        raise ValueError(f"model.yaml not found for --robot {robot!r}: {model_yaml}")
    capabilities, sensors = _parse_model_yaml_sections(model_yaml)
    can_lift_deck = capabilities.get("can_lift_deck", "false") == "true"
    has_lidar_1 = "lidar_1" in sensors
    has_front_depth = "front_depth" in sensors
    has_back_depth = "back_depth" in sensors

    specs: list[tuple[str, int, int | None, int, float]] = [
        ("sim_clock", 26549 + port_offset, 9, 0, 5.0),
        ("wheel_state", 26550 + port_offset, 1, 0, 45.0),
        ("lidar_0", 26560 + port_offset, 2, 0, 8.0),
    ]
    if has_lidar_1:
        specs.append(("lidar_1", 26561 + port_offset, 2, 1, 8.0))
    specs.append(("imu", 26570 + port_offset, 3, 0, 50.0))
    if has_front_depth:
        specs.append(("depth_0", 26575 + port_offset, 8, 0, 5.0))
    if has_back_depth:
        specs.append(("depth_1", 26576 + port_offset, 8, 1, 5.0))
    specs.append(("ground_truth", 26595 + port_offset, None, 0, 5.0))

    ports = sorted({s[1] for s in specs} | {26551 + port_offset})
    return RobotGateProfile(
        robot=robot,
        can_lift_deck=can_lift_deck,
        has_lidar_1=has_lidar_1,
        has_front_depth=has_front_depth,
        has_back_depth=has_back_depth,
        stream_specs=tuple(specs),
        target_ports=tuple(ports),
    )
DEFAULT_MIN_RTF = 0.90
DEFAULT_MAX_GAP_MS = 300.0
DEFAULT_WARMUP_S = 2.0
DEFAULT_HOLD_S = 10.0
DEFAULT_READY_TIMEOUT_S = 45.0
NOISE_CORR_THRESHOLD = 0.95
NOISE_IDENTICAL_EPS = 1e-6
MAX_IMU_FINGERPRINT = 200
MAX_LIDAR_FINGERPRINT = 20


@dataclass(frozen=True)
class FailureRecord:
    fail_class: str
    repeat: int
    detail: str

    def format_line(self) -> str:
        if self.fail_class not in SIM_FAIL_CLASSES:
            raise ValueError(f"unknown SIM_FAIL class: {self.fail_class!r}")
        return f"SIM_FAIL[{self.fail_class}]: repeat={self.repeat} {self.detail}"


def format_sim_fail(fail_class: str, repeat: int, detail: str) -> str:
    return FailureRecord(fail_class=fail_class, repeat=repeat, detail=detail).format_line()


def decode_sim_clock(buf: bytes) -> dict[str, Any]:
    mtype, sid, seq, stamp_ns = decode_header(buf)
    if mtype != 9 or sid != 0:
        raise ValueError(f"expected sim_clock type=9 sid=0 got type={mtype} sid={sid}")
    if len(buf) != 48:
        raise ValueError(f"expected 48-byte sim_clock frame got {len(buf)}")
    sim_time_ns, paused, reserved = struct.unpack_from("<qII", buf, 32)
    if sim_time_ns < 0 or reserved != 0:
        raise ValueError(f"invalid sim_clock payload sim_time_ns={sim_time_ns} reserved={reserved}")
    return {
        "seq": seq,
        "stamp_ns": stamp_ns,
        "sim_time_ns": sim_time_ns,
        "paused": bool(paused),
    }


def decode_depth_frame_meta(buf: bytes, expected_sid: int) -> dict[str, Any]:
    mtype, sid, seq, stamp_ns = decode_header(buf)
    if mtype != 8 or sid != expected_sid:
        raise ValueError(f"expected depth type=8 sid={expected_sid} got type={mtype} sid={sid}")
    if len(buf) < 48:
        raise ValueError(f"short depth frame len={len(buf)}")
    width, height, encoding_id, reserved = struct.unpack_from("<4I", buf, 32)
    if width == 0 or height == 0 or encoding_id not in (1, 2) or reserved != 0:
        raise ValueError(
            f"bad depth header width={width} height={height} enc={encoding_id} reserved={reserved} len={len(buf)}"
        )
    pixel_offset = 88 if encoding_id == 2 else 48
    expected_len = pixel_offset + 2 * width * height
    if len(buf) != expected_len:
        raise ValueError(
            f"bad depth length width={width} height={height} enc={encoding_id} "
            f"len={len(buf)} expected={expected_len}"
        )
    meta: dict[str, Any] = {
        "sensor_id": sid,
        "seq": seq,
        "stamp_ns": stamp_ns,
        "width": width,
        "height": height,
        "encoding_id": encoding_id,
    }
    if encoding_id == 2:
        fx, fy, cx, cy, capture_ns = struct.unpack_from("<4dq", buf, 48)
        if not (all(math.isfinite(v) for v in (fx, fy, cx, cy)) and fx > 0.0 and fy > 0.0):
            raise ValueError(f"invalid depth pinhole intrinsics fx={fx} fy={fy} cx={cx} cy={cy}")
        if not (0 < capture_ns <= stamp_ns):
            raise ValueError(f"invalid depth capture_mono_ns={capture_ns} stamp_ns={stamp_ns}")
        meta["intrinsics"] = (fx, fy, cx, cy)
        meta["capture_mono_ns"] = capture_ns
    meta["has_valid_depth"] = buf[pixel_offset:].strip(b"\x00") != b""
    return meta


@dataclass
class StreamAnalysis:
    name: str
    port: int
    total_frames: int
    post_warmup_frames: int
    rate_hz: float
    max_arrival_gap_ms: float
    max_stamp_gap_ms: float
    tail_silence_ms: float
    wire_errors: list[str] = field(default_factory=list)
    failures: list[FailureRecord] = field(default_factory=list)


def analyze_stream_series(
    name: str,
    port: int,
    samples: list[tuple[int, int, int]],
    *,
    repeat: int,
    warmup_end_ns: int,
    window_end_ns: int,
    min_hz: float,
    max_gap_ms: float,
    wire_errors: list[str] | None = None,
) -> StreamAnalysis:
    """Analyze (receipt_ns, stamp_ns, seq) samples collected during a hold window."""
    errors = list(wire_errors or ())
    failures: list[FailureRecord] = []
    if errors:
        failures.append(FailureRecord("STREAM_WIRE", repeat, f"stream={name} port={port} {errors[0]}"))

    total = len(samples)
    if total == 0:
        failures.append(FailureRecord("STREAM_MISSING", repeat, f"stream={name} port={port} frames=0"))
        return StreamAnalysis(
            name=name,
            port=port,
            total_frames=0,
            post_warmup_frames=0,
            rate_hz=0.0,
            max_arrival_gap_ms=math.inf,
            max_stamp_gap_ms=math.inf,
            tail_silence_ms=math.inf,
            wire_errors=errors,
            failures=failures,
        )

    post = [s for s in samples if s[0] >= warmup_end_ns]
    if len(post) < 2:
        failures.append(
            FailureRecord(
                "STREAM_MISSING",
                repeat,
                f"stream={name} port={port} post_warmup_frames={len(post)} total_frames={total}",
            )
        )
        return StreamAnalysis(
            name=name,
            port=port,
            total_frames=total,
            post_warmup_frames=len(post),
            rate_hz=0.0,
            max_arrival_gap_ms=math.inf,
            max_stamp_gap_ms=math.inf,
            tail_silence_ms=math.inf,
            wire_errors=errors,
            failures=failures,
        )

    max_arrival_gap_ms = 0.0
    max_stamp_gap_ms = 0.0
    mono_issues: list[str] = []

    # Check initial gap from warmup boundary to first post-warmup frame if we already had warmup frames.
    if samples[0][0] < warmup_end_ns:
        lead_gap_ms = max(0.0, (post[0][0] - warmup_end_ns) * 1e-6)
        max_arrival_gap_ms = max(max_arrival_gap_ms, lead_gap_ms)

    for prev, cur in zip(post, post[1:]):
        arr_dt_ms = (cur[0] - prev[0]) * 1e-6
        if arr_dt_ms > max_arrival_gap_ms:
            max_arrival_gap_ms = arr_dt_ms
        if cur[1] <= 0 or prev[1] <= 0:
            mono_issues.append(f"non-positive stamp_ns ({prev[1]} -> {cur[1]})")
        else:
            st_dt_ms = (cur[1] - prev[1]) * 1e-6
            if st_dt_ms < 0.0:
                mono_issues.append(f"backward stamp_ns ({prev[1]} -> {cur[1]})")
            elif st_dt_ms > max_stamp_gap_ms:
                max_stamp_gap_ms = st_dt_ms
        if cur[2] >= 0 and prev[2] >= 0 and cur[2] <= prev[2]:
            mono_issues.append(f"non-increasing seq ({prev[2]} -> {cur[2]})")

    tail_silence_ms = max(0.0, (window_end_ns - post[-1][0]) * 1e-6)
    worst_arrival_gap_ms = max(max_arrival_gap_ms, tail_silence_ms)
    hold_span_s = max(1e-6, (post[-1][0] - post[0][0]) * 1e-9)
    rate_hz = (len(post) - 1) / hold_span_s

    if mono_issues:
        errors.append(mono_issues[0])
        failures.append(FailureRecord("STREAM_WIRE", repeat, f"stream={name} port={port} {mono_issues[0]}"))
    if worst_arrival_gap_ms > max_gap_ms or max_stamp_gap_ms > max_gap_ms:
        failures.append(
            FailureRecord(
                "STREAM_STALL",
                repeat,
                f"stream={name} port={port} max_arrival_gap_ms={worst_arrival_gap_ms:.1f} "
                f"max_stamp_gap_ms={max_stamp_gap_ms:.1f} tail_ms={tail_silence_ms:.1f} "
                f"limit_ms={max_gap_ms:.1f}",
            )
        )
    if rate_hz < min_hz:
        failures.append(
            FailureRecord(
                "STREAM_RATE",
                repeat,
                f"stream={name} port={port} rate_hz={rate_hz:.2f} min_hz={min_hz:.2f}",
            )
        )

    return StreamAnalysis(
        name=name,
        port=port,
        total_frames=total,
        post_warmup_frames=len(post),
        rate_hz=rate_hz,
        max_arrival_gap_ms=worst_arrival_gap_ms,
        max_stamp_gap_ms=max_stamp_gap_ms,
        tail_silence_ms=tail_silence_ms,
        wire_errors=errors,
        failures=failures,
    )


def verify_sim_clock_rtf(
    clock_samples: list[tuple[int, int, bool]],
    *,
    repeat: int,
    warmup_end_ns: int,
    min_rtf: float,
) -> tuple[float, list[FailureRecord]]:
    """Compute RTF from (receipt_ns, sim_time_ns, paused) post-warmup samples."""
    post = [s for s in clock_samples if s[0] >= warmup_end_ns]
    if len(post) < 2:
        return 0.0, [FailureRecord("RTF_LOW", repeat, f"insufficient sim_clock samples ({len(post)})")]
    if any(paused for _, _, paused in post):
        return 0.0, [FailureRecord("RTF_LOW", repeat, "sim_clock reported paused=true during hold")]
    d_sim_s = (post[-1][1] - post[0][1]) * 1e-9
    d_wall_s = max(1e-6, (post[-1][0] - post[0][0]) * 1e-9)
    if d_sim_s <= 0.0:
        return 0.0, [FailureRecord("RTF_LOW", repeat, f"sim_clock did not advance (d_sim_s={d_sim_s:.6f})")]
    rtf = d_sim_s / d_wall_s
    if rtf < min_rtf:
        return rtf, [FailureRecord("RTF_LOW", repeat, f"rtf={rtf:.4f} < min_rtf={min_rtf:.2f}")]
    return rtf, []


# ---------------------------------------------------------------------------
# OrgoLift virtual CAN protocol (0x607 -> 0x587)
# ---------------------------------------------------------------------------

def encode_orgo_query(index_lo: int, sub: int) -> bytes:
    return bytes((0x40, index_lo & 0xFF, 0x27, sub & 0xFF, 0, 0, 0, 0))


def encode_orgo_control(b4: int = 0, b5: int = 0, b6: int = 0, b7: int = 0, sub: int = 0) -> bytes:
    return bytes((0x23, 0x00, 0x27, sub & 0xFF, b4 & 0xFF, b5 & 0xFF, b6 & 0xFF, b7 & 0xFF))


def decode_orgo_status(can_id: int, data: bytes) -> dict[str, int]:
    if can_id != LIFT_RX_ID or len(data) != 8:
        raise ValueError(f"bad lift status frame id=0x{can_id:x} len={len(data)}")
    if data[0] != 0x43 or data[1] != 0x10 or data[2] != 0x27 or data[3] != 0x00:
        raise ValueError(f"unexpected lift status header bytes={data[:4].hex()}")
    return {
        "homing": data[4],
        "motion": data[5],
        "left_switch": data[6],
        "right_switch": data[7],
    }


def decode_orgo_pulses(can_id: int, data: bytes) -> dict[str, int]:
    if can_id != LIFT_RX_ID or len(data) != 8:
        raise ValueError(f"bad lift pulses frame id=0x{can_id:x} len={len(data)}")
    if data[0] != 0x43 or data[1] != 0x11 or data[2] != 0x27 or data[3] != 0x02:
        raise ValueError(f"unexpected lift pulses header bytes={data[:4].hex()}")
    left, right = struct.unpack_from("<hh", data, 4)
    return {"left_pulses": left, "right_pulses": right}


def decode_orgo_alarm(can_id: int, data: bytes) -> dict[str, int]:
    if can_id != LIFT_RX_ID or len(data) != 8:
        raise ValueError(f"bad lift alarm frame id=0x{can_id:x} len={len(data)}")
    if data[0] != 0x43 or data[1] != 0x10 or data[2] != 0x27 or data[3] != 0x01:
        raise ValueError(f"unexpected lift alarm header bytes={data[:4].hex()}")
    return {"alarm_active": data[6], "alarm_code": data[7]}


def verify_lift_consistency(
    status: dict[str, int],
    pulses: dict[str, int],
    alarm: dict[str, int],
    *,
    repeat: int,
    label: str = "query",
) -> list[FailureRecord]:
    """Verify exact OrgoLift status/pulse/switch/alarm consistency (catches GZ-06 straddle)."""
    failures: list[FailureRecord] = []
    if alarm["alarm_active"] != 0 or alarm["alarm_code"] != 0:
        failures.append(
            FailureRecord(
                "LIFT_CAN",
                repeat,
                f"stage={label} nonzero alarm active={alarm['alarm_active']} code={alarm['alarm_code']}",
            )
        )
    if status["motion"] == 0x10:
        failures.append(FailureRecord("LIFT_CAN", repeat, f"stage={label} lift in emergency state (0x10)"))
    if status["homing"] not in (0x00, 0x0F, 0xF0):
        failures.append(FailureRecord("LIFT_CAN", repeat, f"stage={label} unknown homing=0x{status['homing']:02x}"))
    if status["left_switch"] != status["right_switch"]:
        failures.append(
            FailureRecord(
                "LIFT_CAN",
                repeat,
                f"stage={label} switch channel mismatch left={status['left_switch']} right={status['right_switch']}",
            )
        )
    if pulses["left_pulses"] != pulses["right_pulses"]:
        failures.append(
            FailureRecord(
                "LIFT_CAN",
                repeat,
                f"stage={label} pulse channel mismatch left={pulses['left_pulses']} right={pulses['right_pulses']}",
            )
        )
    sw = status["left_switch"]
    cnt = pulses["left_pulses"]
    if sw == 2:
        if not (-LIFT_SWITCH_TOL_PULSES <= cnt <= LIFT_SWITCH_TOL_PULSES):
            failures.append(
                FailureRecord(
                    "LIFT_CAN",
                    repeat,
                    f"stage={label} bottom switch=2 inconsistent with pulses={cnt} "
                    f"(expected [-{LIFT_SWITCH_TOL_PULSES}, {LIFT_SWITCH_TOL_PULSES}])",
                )
            )
    elif sw == 4:
        lo = LIFT_FULL_STROKE_PULSES - LIFT_SWITCH_TOL_PULSES
        hi = LIFT_FULL_STROKE_PULSES + LIFT_SWITCH_TOL_PULSES
        if not (lo <= cnt <= hi):
            failures.append(
                FailureRecord(
                    "LIFT_CAN",
                    repeat,
                    f"stage={label} top switch=4 inconsistent with pulses={cnt} (expected [{lo}, {hi}])",
                )
            )
    elif sw == 1:
        lo = LIFT_SWITCH_TOL_PULSES
        hi = LIFT_FULL_STROKE_PULSES - LIFT_SWITCH_TOL_PULSES
        if not (lo < cnt < hi):
            failures.append(
                FailureRecord(
                    "LIFT_CAN",
                    repeat,
                    f"stage={label} mid switch=1 inconsistent with pulses={cnt} "
                    f"(expected strictly ({lo}, {hi}); boundary straddle)",
                )
            )
    else:
        failures.append(FailureRecord("LIFT_CAN", repeat, f"stage={label} invalid position switch={sw}"))
    return failures


# ---------------------------------------------------------------------------
# Cross-run noise non-repetition / deterministic seed comparison
# ---------------------------------------------------------------------------

def _pearson_r(xs: list[float], ys: list[float]) -> float | None:
    n = min(len(xs), len(ys))
    if n < 2:
        return None
    mx = sum(xs[:n]) / n
    my = sum(ys[:n]) / n
    num = 0.0
    dx2 = 0.0
    dy2 = 0.0
    for a, b in zip(xs[:n], ys[:n]):
        da = a - mx
        db = b - my
        num += da * db
        dx2 += da * da
        dy2 += db * db
    denom = math.sqrt(dx2 * dy2)
    if denom <= 1e-18:
        return None
    return num / denom


def compute_lidar_beam_residuals(
    scans: list[tuple[int, dict[int, float]]],
) -> list[tuple[int, float]]:
    """Subtract each beam's temporal mean across stationary scans so static geometry cancels."""
    if len(scans) < 2:
        return []
    beam_sums: dict[int, float] = {}
    beam_counts: dict[int, int] = {}
    for _, beams in scans:
        for slot, rv in beams.items():
            beam_sums[slot] = beam_sums.get(slot, 0.0) + rv
            beam_counts[slot] = beam_counts.get(slot, 0) + 1
    beam_means = {
        slot: beam_sums[slot] / beam_counts[slot]
        for slot in beam_sums
        if beam_counts[slot] >= 2
    }
    residuals: list[tuple[int, float]] = []
    for seq, beams in scans:
        for slot in sorted(beams):
            mean_val = beam_means.get(slot)
            if mean_val is not None:
                residuals.append((seq * 100 + slot, beams[slot] - mean_val))
    return residuals


def _align_series(
    run_a: list[Any],
    run_b: list[Any],
    deterministic: bool,
) -> tuple[list[float], list[float]]:
    if not run_a or not run_b:
        return [], []
    if isinstance(run_a[0], (tuple, list)) and isinstance(run_b[0], (tuple, list)):
        map_a = {int(k): float(v) for k, v in run_a}
        map_b = {int(k): float(v) for k, v in run_b}
        common = sorted(set(map_a) & set(map_b))
        if deterministic or len(common) >= 30:
            return [map_a[k] for k in common], [map_b[k] for k in common]
        vals_a = [float(v) for _, v in run_a]
        vals_b = [float(v) for _, v in run_b]
        n = min(len(vals_a), len(vals_b))
        return vals_a[:n], vals_b[:n]
    n = min(len(run_a), len(run_b))
    return [float(x) for x in run_a[:n]], [float(y) for y in run_b[:n]]


def compare_noise_series(
    sensor_name: str,
    run_a: list[Any],
    run_b: list[Any],
    *,
    repeat_a: int,
    repeat_b: int,
    deterministic: bool,
    corr_threshold: float = NOISE_CORR_THRESHOLD,
    identical_eps: float = NOISE_IDENTICAL_EPS,
) -> tuple[dict[str, Any], list[FailureRecord]]:
    """Compare two consecutive runs' noise series for non-repetition or deterministic replay."""
    a, b = _align_series(run_a, run_b, deterministic)
    n = len(a)
    if n < 30:
        fclass = "SEED_DIVERGE" if deterministic else "NOISE_REPEAT"
        return (
            {"sensor": sensor_name, "samples": n, "pearson_r": None, "max_abs_diff": None},
            [FailureRecord(fclass, repeat_b, f"sensor={sensor_name} insufficient samples n={n} (<30)")],
        )
    max_abs_diff = max(abs(x - y) for x, y in zip(a, b))
    r_val = _pearson_r(a, b)
    metrics = {
        "sensor": sensor_name,
        "pair": [repeat_a, repeat_b],
        "samples": n,
        "pearson_r": None if r_val is None else round(r_val, 6),
        "max_abs_diff": round(max_abs_diff, 8),
        "deterministic": deterministic,
    }
    failures: list[FailureRecord] = []
    if deterministic:
        is_match = max_abs_diff <= 1e-3 or (r_val is not None and r_val >= corr_threshold)
        if not is_match:
            failures.append(
                FailureRecord(
                    "SEED_DIVERGE",
                    repeat_b,
                    f"sensor={sensor_name} pair=({repeat_a},{repeat_b}) max_abs_diff={max_abs_diff:.6g} "
                    f"pearson_r={r_val}",
                )
            )
    else:
        is_repeating = max_abs_diff < identical_eps or (r_val is not None and abs(r_val) > corr_threshold)
        if is_repeating:
            failures.append(
                FailureRecord(
                    "NOISE_REPEAT",
                    repeat_b,
                    f"sensor={sensor_name} pair=({repeat_a},{repeat_b}) max_abs_diff={max_abs_diff:.6g} "
                    f"pearson_r={r_val} threshold={corr_threshold}",
                )
            )
    return metrics, failures


# ---------------------------------------------------------------------------
# Concurrent multi-stream observer
# ---------------------------------------------------------------------------

class StreamCollector:
    """Reads all active simulator TCP streams concurrently in dedicated threads."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        connect_timeout_s: float = 15.0,
        stream_specs: tuple[tuple[str, int, int | None, int, float], ...] = STREAM_SPECS,
    ) -> None:
        self.host = host
        self.connect_timeout_s = connect_timeout_s
        self.stream_specs = stream_specs
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._clients: list[ZmtpClient] = []
        self.samples: dict[str, list[tuple[int, int, int]]] = {s[0]: [] for s in stream_specs}
        self.wire_errors: dict[str, list[str]] = {s[0]: [] for s in stream_specs}
        self.clock_rows: list[tuple[int, int, bool]] = []
        self.gt_rows: list[tuple[int, int, float, float, float]] = []
        self.imu_gyro_z: list[tuple[int, float]] = []
        self.imu_accel_z: list[tuple[int, float]] = []
        self.imu_post_warmup_accel_norms: list[float] = []
        self.lidar0_scans: list[tuple[int, dict[int, float]]] = []
        self.depth_dims: dict[str, tuple[int, int]] = {}
        self.warmup_end_ns: int = 0
        self.window_end_ns: int = 0

    def _record_error(self, name: str, msg: str) -> None:
        if len(self.wire_errors[name]) < 8:
            self.wire_errors[name].append(msg)

    def _reader_loop(self, spec: tuple[str, int, int | None, int, float], client: ZmtpClient) -> None:
        name, port, gzs1_type, expected_sid, _ = spec
        gt_seq = 0
        try:
            while not self._stop.is_set():
                raw = client.recv_message(0.1)
                if raw is None:
                    continue
                receipt_ns = time.monotonic_ns()
                try:
                    if gzs1_type is None:
                        doc = json.loads(raw.decode("utf-8"))
                        sim_ns = int(doc["sim_time_ns"])
                        x = float(doc["x"])
                        y = float(doc["y"])
                        yaw = float(doc["yaw"])
                        if not all(math.isfinite(v) for v in (x, y, yaw)):
                            self._record_error(name, "non-finite ground_truth pose")
                            continue
                        gt_seq += 1
                        self.samples[name].append((receipt_ns, sim_ns, gt_seq))
                        self.gt_rows.append((receipt_ns, sim_ns, x, y, yaw))
                    elif gzs1_type == 9:
                        msg = decode_sim_clock(raw)
                        self.samples[name].append((receipt_ns, msg["stamp_ns"], msg["seq"]))
                        self.clock_rows.append((receipt_ns, msg["sim_time_ns"], msg["paused"]))
                    elif gzs1_type == 1:
                        msg = decode_wheel_state(raw)
                        if msg["fault_mask"] != 0:
                            self._record_error(name, f"wheel fault_mask={msg['fault_mask']}")
                        if not all(math.isfinite(msg[k]) for k in ("lp", "rp", "lv", "rv", "vbus")):
                            self._record_error(name, "non-finite wheel_state values")
                        self.samples[name].append((receipt_ns, msg["stamp_ns"], msg["seq"]))
                    elif gzs1_type == 2:
                        msg = decode_lidar_scan(raw)
                        if msg["sensor_id"] != expected_sid:
                            self._record_error(name, f"unexpected sensor_id={msg['sensor_id']}")
                        ranges = msg["ranges"]
                        if not ranges:
                            self._record_error(name, "empty lidar scan")
                        else:
                            finite = [r for r in ranges if math.isfinite(r) and r > 0.0]
                            if not finite:
                                self._record_error(name, "lidar scan has 0 finite positive ranges")
                            elif (
                                name == "lidar_0"
                                and self.warmup_end_ns > 0
                                and receipt_ns >= self.warmup_end_ns
                                and len(self.lidar0_scans) < MAX_LIDAR_FINGERPRINT
                            ):
                                # Sample 32 fixed beam slots per scan; static wall ranges are removed via per-beam temporal mean.
                                step = max(1, len(ranges) // 32)
                                sampled: dict[int, float] = {}
                                for slot, idx in enumerate(range(0, len(ranges), step)):
                                    if slot >= 32:
                                        break
                                    rv = ranges[idx]
                                    if math.isfinite(rv) and 0.1 < rv < 20.0:
                                        sampled[slot] = rv
                                if sampled:
                                    self.lidar0_scans.append((int(msg["seq"]), sampled))
                        self.samples[name].append((receipt_ns, msg["stamp_ns"], msg["seq"]))
                    elif gzs1_type == 3:
                        msg = decode_imu(raw)
                        accel = msg["accel"]
                        gyro = msg["gyro"]
                        quat = msg["quat"]
                        if not all(math.isfinite(v) for v in (*accel, *gyro, *quat)):
                            self._record_error(name, "non-finite imu sample")
                        elif self.warmup_end_ns > 0 and receipt_ns >= self.warmup_end_ns:
                            # Evaluate stationary gravity norm only post-warmup so spawn drop free-fall/landing is excluded.
                            anorm = math.sqrt(accel[0] ** 2 + accel[1] ** 2 + accel[2] ** 2)
                            self.imu_post_warmup_accel_norms.append(anorm)
                            if abs(anorm - 9.81) > 1.5:
                                self._record_error(name, f"unexpected stationary |accel|={anorm:.3f}")
                            if len(self.imu_gyro_z) < MAX_IMU_FINGERPRINT:
                                self.imu_gyro_z.append((int(msg["seq"]), float(gyro[2])))
                                self.imu_accel_z.append((int(msg["seq"]), float(accel[2])))
                        self.samples[name].append((receipt_ns, msg["stamp_ns"], msg["seq"]))
                    elif gzs1_type == 8:
                        msg = decode_depth_frame_meta(raw, expected_sid)
                        self.depth_dims[name] = (msg["width"], msg["height"])
                        if not msg["has_valid_depth"]:
                            self._record_error(name, "all-zero depth frame")
                        self.samples[name].append((receipt_ns, msg["stamp_ns"], msg["seq"]))
                except (ValueError, KeyError, json.JSONDecodeError, UnicodeDecodeError) as exc:
                    self._record_error(name, str(exc))
        except (OSError, TimeoutError, ConnectionError) as exc:
            if not self._stop.is_set():
                self._record_error(name, f"socket read error on port {port}: {exc}")

    def collect(self, warmup_s: float, hold_s: float) -> None:
        try:
            for spec in self.stream_specs:
                client = ZmtpClient(self.host, spec[1], "SUB", timeout_s=self.connect_timeout_s)
                self._clients.append(client)
                th = threading.Thread(target=self._reader_loop, args=(spec, client), daemon=True)
                self._threads.append(th)
                th.start()
            # Wait until every active stream delivers its first frame (robot spawned and sensors live)
            # before starting the warmup + steady hold measurement window.
            first_deadline = time.monotonic() + self.connect_timeout_s
            while time.monotonic() < first_deadline:
                if all(self.samples[s[0]] for s in self.stream_specs):
                    break
                time.sleep(0.05)
            t0_ns = time.monotonic_ns()
            self.warmup_end_ns = t0_ns + int(warmup_s * 1e9)
            end_s = time.monotonic() + warmup_s + hold_s
            while time.monotonic() < end_s:
                time.sleep(min(0.1, max(0.01, end_s - time.monotonic())))
            self.window_end_ns = time.monotonic_ns()
        finally:
            self._stop.set()
            for th in self._threads:
                th.join(timeout=2.0)
            for client in self._clients:
                client.close()


# ---------------------------------------------------------------------------
# In-container SocketCAN OrgoLift probe (runs inside container's private can2)
# ---------------------------------------------------------------------------

_CAN_PROBE_PY = r"""
import json, select, socket, struct, sys, time

mode = sys.argv[1]
iface = "can2"
TX_ID = 0x607
RX_ID = 0x587
CAN_FMT = "=IB3x8s"

def open_can():
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((iface,))
    return s

def xfer(s, payload, timeout_s=1.0):
    s.sendall(struct.pack(CAN_FMT, TX_ID, 8, payload))
    deadline = time.monotonic() + timeout_s
    while True:
        rem = deadline - time.monotonic()
        if rem <= 0:
            raise TimeoutError("timeout waiting for 0x587 reply")
        r, _, _ = select.select([s], [], [], rem)
        if not r:
            raise TimeoutError("timeout waiting for 0x587 reply")
        raw = s.recv(16)
        cid, dlc, data = struct.unpack(CAN_FMT, raw)
        cid &= 0x1FFFFFFF
        if cid == RX_ID and dlc == 8 and data[1] == payload[1] and data[2] == payload[2] and data[3] == payload[3]:
            return cid, list(data)

def snapshot(s):
    _, st = xfer(s, bytes((0x40, 0x10, 0x27, 0x00, 0, 0, 0, 0)))
    _, pl = xfer(s, bytes((0x40, 0x11, 0x27, 0x02, 0, 0, 0, 0)))
    _, al = xfer(s, bytes((0x40, 0x10, 0x27, 0x01, 0, 0, 0, 0)))
    return {"status": st, "pulses": pl, "alarm": al}

out = {"mode": mode, "snapshots": {}, "acks": {}}
try:
    sock = open_can()
except OSError as exc:
    print(json.dumps({"vcan_error": str(exc)}))
    sys.exit(3)

try:
    out["snapshots"]["initial"] = snapshot(sock)
    if mode == "stroke":
        _, ack_up = xfer(sock, bytes((0x23, 0x00, 0x27, 0x00, 0, 0xF0, 0, 0)))
        out["acks"]["up"] = ack_up
        time.sleep(0.65)
        out["snapshots"]["mid_up"] = snapshot(sock)
        _, ack_stop = xfer(sock, bytes((0x23, 0x00, 0x27, 0x00, 0, 0, 0, 0)))
        out["acks"]["stop"] = ack_stop
        stop_deadline = time.monotonic() + 5.0
        stopped = None
        while time.monotonic() < stop_deadline:
            cur = snapshot(sock)
            if cur["status"][5] == 0:
                stopped = cur
                break
            time.sleep(0.05)
        out["snapshots"]["stopped"] = stopped or snapshot(sock)
        _, ack_down = xfer(sock, bytes((0x23, 0x00, 0x27, 0x00, 0, 0x0F, 0, 0)))
        out["acks"]["down"] = ack_down
        deadline = time.monotonic() + 15.0
        settled = None
        while time.monotonic() < deadline:
            cur = snapshot(sock)
            if cur["status"][5] == 0 and cur["status"][6] == 2:
                settled = cur
                break
            time.sleep(0.15)
        out["snapshots"]["settled"] = settled or snapshot(sock)
    elif mode == "home":
        _, ack_home = xfer(sock, bytes((0x23, 0x00, 0x27, 0x00, 0, 0, 2, 0xCC)))
        out["acks"]["home"] = ack_home
        deadline = time.monotonic() + 30.0
        settled = None
        while time.monotonic() < deadline:
            cur = snapshot(sock)
            if cur["status"][4] == 0xF0 and cur["status"][5] == 0 and cur["status"][6] == 2:
                settled = cur
                break
            time.sleep(0.25)
        out["snapshots"]["settled"] = settled or snapshot(sock)
    print(json.dumps(out))
finally:
    sock.close()
"""


def run_container_lift_probe(
    container_id: str,
    mode: str,
    repeat: int,
    timeout_s: float = 40.0,
) -> tuple[dict[str, Any], list[FailureRecord]]:
    """Run SocketCAN OrgoLift probe inside the simulator container and validate replies."""
    cmd = ["docker", "exec", container_id, "python3", "-B", "-c", _CAN_PROBE_PY, mode]
    try:
        proc = subprocess.run(cmd, text=True, capture_output=True, timeout=timeout_s)
    except subprocess.TimeoutExpired:
        return {}, [FailureRecord("LIFT_CAN", repeat, f"can2 probe timed out after {timeout_s:.1f}s")]
    except OSError as exc:
        return {}, [FailureRecord("LIFT_CAN", repeat, f"docker exec failed: {exc}")]

    stdout = proc.stdout.strip()
    if proc.returncode == 3:
        return {"raw": stdout}, [FailureRecord("VCAN_SETUP", repeat, f"can2 open failed: {stdout}")]
    if proc.returncode != 0 or not stdout:
        err = (proc.stderr or stdout or f"rc={proc.returncode}").strip().splitlines()[-1]
        return {"raw": stdout, "stderr": proc.stderr}, [FailureRecord("LIFT_CAN", repeat, f"can2 probe error: {err}")]

    try:
        payload = json.loads(stdout.splitlines()[-1])
    except json.JSONDecodeError as exc:
        return {"raw": stdout}, [FailureRecord("LIFT_CAN", repeat, f"malformed probe JSON: {exc}")]

    failures: list[FailureRecord] = []
    parsed_snapshots: dict[str, Any] = {}
    for stage, snap in payload.get("snapshots", {}).items():
        try:
            st = decode_orgo_status(LIFT_RX_ID, bytes(snap["status"]))
            pl = decode_orgo_pulses(LIFT_RX_ID, bytes(snap["pulses"]))
            al = decode_orgo_alarm(LIFT_RX_ID, bytes(snap["alarm"]))
            parsed_snapshots[stage] = {"status": st, "pulses": pl, "alarm": al}
            failures.extend(verify_lift_consistency(st, pl, al, repeat=repeat, label=stage))
        except ValueError as exc:
            failures.append(FailureRecord("LIFT_CAN", repeat, f"stage={stage} {exc}"))

    for ack_name, ack_bytes in payload.get("acks", {}).items():
        if len(ack_bytes) != 8 or ack_bytes[0] != 0x60 or ack_bytes[2] != 0x27:
            failures.append(FailureRecord("LIFT_CAN", repeat, f"bad ACK for {ack_name}: {ack_bytes}"))

    if mode == "stroke" and "initial" in parsed_snapshots and "mid_up" in parsed_snapshots:
        p0 = parsed_snapshots["initial"]["pulses"]["left_pulses"]
        p_mid = parsed_snapshots["mid_up"]["pulses"]["left_pulses"]
        if p_mid - p0 < 100:
            failures.append(
                FailureRecord("LIFT_CAN", repeat, f"lift UP did not move enough: p0={p0} p_mid={p_mid}")
            )
        if "settled" in parsed_snapshots:
            st_end = parsed_snapshots["settled"]["status"]
            if st_end["left_switch"] != 2 or st_end["motion"] != 0:
                failures.append(
                    FailureRecord(
                        "LIFT_CAN",
                        repeat,
                        f"lift did not settle at bottom: switch={st_end['left_switch']} motion={st_end['motion']}",
                    )
                )
    elif mode == "home" and "settled" in parsed_snapshots:
        st_end = parsed_snapshots["settled"]["status"]
        if st_end["homing"] != 0xF0 or st_end["left_switch"] != 2 or st_end["motion"] != 0:
            failures.append(
                FailureRecord(
                    "LIFT_CAN",
                    repeat,
                    f"lift homing incomplete: homing=0x{st_end['homing']:02x} "
                    f"switch={st_end['left_switch']} motion={st_end['motion']}",
                )
            )

    return {"mode": mode, "snapshots": parsed_snapshots}, failures


# ---------------------------------------------------------------------------
# Launcher orchestration and leak-free teardown
# ---------------------------------------------------------------------------

def build_launcher_cmd(
    *,
    robot: str,
    world: str,
    image: str,
    gpu: str,
    enable_lift: bool,
    enable_depth: bool = True,
    realism: str = "standard",
    ready_file: Path,
    container_log: Path,
    run_meta_file: Path,
    run_id: str,
    seed: int | None,
    slot: int = 0,
    dry_run: bool = False,
) -> list[str]:
    cmd = [
        str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
        "--headless",
        "--robot",
        robot,
        "--world",
        world,
        "--image",
        image,
        "--gpu",
        gpu,
        "--realism",
        realism,
        "--enable-sim-clock",
        "--expose-ground-truth",
    ]
    if slot > 0:
        cmd.extend(["--slot", str(slot)])
    if enable_depth:
        cmd.append("--enable-depth")
    if enable_lift:
        cmd.append("--can-lift-deck")
    if dry_run:
        cmd.append("--dry-run")
    else:
        cmd.extend([
            "--ready-file",
            str(ready_file),
            "--container-log",
            str(container_log),
            "--run-meta-file",
            str(run_meta_file),
            "--run-id",
            run_id,
            "--parent-pid",
            str(os.getpid()),
        ])
    if seed is not None:
        cmd.extend(["--seed", str(seed)])
    return cmd


def parse_kv_file(path: Path) -> dict[str, str]:
    out: dict[str, str] = {}
    if not path.is_file():
        return out
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def _pid_matches_relay(pid: int, uds_dir: str) -> bool:
    cmdline_path = Path(f"/proc/{pid}/cmdline")
    if not cmdline_path.is_file():
        return False
    try:
        cmdline = cmdline_path.read_bytes().replace(b"\x00", b" ").decode("utf-8", errors="replace")
    except OSError:
        return False
    return "tcp_uds_relay.py" in cmdline and (not uds_dir or uds_dir in cmdline)


def _check_ports_free(ports: tuple[int, ...]) -> list[tuple[int, str]]:
    """Return [(port, holder_desc)] for active LISTEN/bound sockets (ignores TIME_WAIT)."""
    return find_port_holders(list(ports), bind_host="127.0.0.1")


def teardown_and_check_leaks(
    proc: subprocess.Popen[str] | None,
    run_id: str,
    run_meta_file: Path,
    repeat: int,
    target_ports: tuple[int, ...] = ALL_TARGET_PORTS,
) -> list[FailureRecord]:
    failures: list[FailureRecord] = []
    if proc is not None and proc.poll() is None:
        try:
            proc.terminate()
            proc.wait(timeout=15.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5.0)

    # Check for any lingering container matching our unique run_id label.
    try:
        ps = subprocess.run(
            ["docker", "ps", "-a", "-q", "--no-trunc", "--filter", f"label=gazebo_sim_run_id={run_id}"],
            text=True,
            capture_output=True,
            timeout=10.0,
        )
        leaked_ids = [cid.strip() for cid in ps.stdout.splitlines() if cid.strip()]
        if leaked_ids:
            failures.append(
                FailureRecord("TEARDOWN_LEAK", repeat, f"leaked container(s) for run_id={run_id}: {leaked_ids}")
            )
            for cid in leaked_ids:
                subprocess.run(["docker", "rm", "-f", cid], capture_output=True, timeout=10.0)
    except (OSError, subprocess.TimeoutExpired) as exc:
        failures.append(FailureRecord("TEARDOWN_LEAK", repeat, f"docker leak check failed: {exc}"))

    # Check host relay process if recorded.
    meta = parse_kv_file(run_meta_file)
    relay_pid_str = meta.get("host_relay_pid", "")
    uds_dir = meta.get("uds_dir", "")
    if relay_pid_str.isdigit():
        rpid = int(relay_pid_str)
        if _pid_matches_relay(rpid, uds_dir):
            failures.append(FailureRecord("TEARDOWN_LEAK", repeat, f"host relay pid={rpid} still running"))
            try:
                os.kill(rpid, signal.SIGTERM)
            except OSError:
                pass

    # Brief settle for socket release, then verify no LISTEN sockets remain on target ports.
    busy: list[tuple[int, str]] = []
    for _ in range(15):
        busy = _check_ports_free(target_ports)
        if not busy:
            break
        time.sleep(0.2)
    if busy:
        detail = ", ".join(f"{p}({desc})" for p, desc in busy)
        failures.append(FailureRecord("TEARDOWN_LEAK", repeat, f"loopback port(s) still bound: [{detail}]"))
    return failures


def run_single_iteration(
    args: argparse.Namespace,
    repeat: int,
    work_dir: Path,
    profile: RobotGateProfile | None = None,
) -> dict[str, Any]:
    slot = int(getattr(args, "slot", 0))
    prof = profile or resolve_robot_gate_profile(args.robot, slot=slot)
    enable_lift = prof.can_lift_deck and not args.no_lift
    run_id = f"gz_g6_{os.getpid()}_{int(time.time())}_r{repeat}"
    iter_dir = work_dir / f"repeat_{repeat}"
    iter_dir.mkdir(parents=True, exist_ok=True)
    ready_file = iter_dir / "ready.txt"
    container_log = iter_dir / "container.log"
    run_meta_file = iter_dir / "run.meta"
    launcher_log = iter_dir / "launcher.log"

    cmd = build_launcher_cmd(
        robot=args.robot,
        world=args.world,
        image=args.image,
        gpu=args.gpu,
        enable_lift=enable_lift,
        enable_depth=prof.has_depth,
        realism=args.realism,
        ready_file=ready_file,
        container_log=container_log,
        run_meta_file=run_meta_file,
        run_id=run_id,
        seed=args.seed,
        slot=slot,
    )
    env = os.environ.copy()
    if args.seed is not None:
        env["GAZEBO_SIM_SEED"] = str(args.seed)

    failures: list[FailureRecord] = []
    result: dict[str, Any] = {
        "repeat": repeat,
        "run_id": run_id,
        "wall_to_ready_s": None,
        "rtf": None,
        "streams": {},
        "lift": None,
        "failures": [],
        "passed": False,
        "fingerprints": {},
    }

    proc: subprocess.Popen[str] | None = None
    t_launch = time.monotonic()
    try:
        with launcher_log.open("w", encoding="utf-8") as log_fh:
            proc = subprocess.Popen(
                cmd,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                text=True,
                env=env,
                start_new_session=True,
            )
            deadline = t_launch + args.ready_timeout_s
            while time.monotonic() < deadline:
                if ready_file.is_file() and ready_file.read_text(encoding="utf-8", errors="replace").startswith("READY "):
                    break
                if proc.poll() is not None:
                    log_tail = launcher_log.read_text(encoding="utf-8", errors="replace").strip().splitlines()[-3:]
                    tail_txt = " | ".join(log_tail) if log_tail else f"exit_code={proc.returncode}"
                    fclass = "VCAN_SETUP" if "vcan" in tail_txt.lower() or "can2" in tail_txt.lower() else "LAUNCH_REFUSED"
                    failures.append(FailureRecord(fclass, repeat, f"launcher exited rc={proc.returncode}: {tail_txt}"))
                    break
                time.sleep(0.1)
            else:
                failures.append(
                    FailureRecord("READY_TIMEOUT", repeat, f"ready file not written within {args.ready_timeout_s:.1f}s")
                )

        if not failures:
            result["wall_to_ready_s"] = round(time.monotonic() - t_launch, 3)
            collector = StreamCollector(
                host="127.0.0.1",
                connect_timeout_s=min(15.0, args.ready_timeout_s),
                stream_specs=prof.stream_specs,
            )
            try:
                collector.collect(warmup_s=args.warmup_s, hold_s=args.hold_s)
            except CannotRunError as exc:
                failures.append(FailureRecord("STREAM_MISSING", repeat, str(exc)))

            for name, port, _, _, min_hz in prof.stream_specs:
                analysis = analyze_stream_series(
                    name,
                    port,
                    collector.samples[name],
                    repeat=repeat,
                    warmup_end_ns=collector.warmup_end_ns,
                    window_end_ns=collector.window_end_ns,
                    min_hz=min_hz,
                    max_gap_ms=args.max_gap_ms,
                    wire_errors=collector.wire_errors[name],
                )
                result["streams"][name] = {
                    "port": port,
                    "total_frames": analysis.total_frames,
                    "post_warmup_frames": analysis.post_warmup_frames,
                    "rate_hz": round(analysis.rate_hz, 2),
                    "max_arrival_gap_ms": round(analysis.max_arrival_gap_ms, 2)
                    if math.isfinite(analysis.max_arrival_gap_ms)
                    else None,
                    "max_stamp_gap_ms": round(analysis.max_stamp_gap_ms, 2)
                    if math.isfinite(analysis.max_stamp_gap_ms)
                    else None,
                    "tail_silence_ms": round(analysis.tail_silence_ms, 2)
                    if math.isfinite(analysis.tail_silence_ms)
                    else None,
                }
                if name in collector.depth_dims:
                    result["streams"][name]["dims"] = list(collector.depth_dims[name])
                if name == "imu" and collector.imu_post_warmup_accel_norms:
                    mean_a = sum(collector.imu_post_warmup_accel_norms) / len(collector.imu_post_warmup_accel_norms)
                    result["streams"][name]["mean_accel_norm_mps2"] = round(mean_a, 4)
                failures.extend(analysis.failures)

            rtf, rtf_failures = verify_sim_clock_rtf(
                collector.clock_rows,
                repeat=repeat,
                warmup_end_ns=collector.warmup_end_ns,
                min_rtf=args.min_rtf,
            )
            result["rtf"] = round(rtf, 4)
            failures.extend(rtf_failures)
            result["fingerprints"] = {
                "imu_gyro_z": collector.imu_gyro_z,
                "imu_accel_z": collector.imu_accel_z,
                "lidar0_ranges": compute_lidar_beam_residuals(collector.lidar0_scans),
            }

            if enable_lift:
                meta = parse_kv_file(run_meta_file)
                cid = meta.get("container_id", "")
                if not re.fullmatch(r"[0-9a-f]{12,64}", cid):
                    failures.append(FailureRecord("VCAN_SETUP", repeat, f"missing container_id in {run_meta_file}"))
                else:
                    lift_data, lift_failures = run_container_lift_probe(cid, args.lift_mode, repeat)
                    result["lift"] = lift_data
                    failures.extend(lift_failures)
    finally:
        teardown_failures = teardown_and_check_leaks(
            proc, run_id, run_meta_file, repeat, target_ports=prof.target_ports
        )
        failures.extend(teardown_failures)

    result["failures"] = [f.format_line() for f in failures]
    result["passed"] = len(failures) == 0
    for line in result["failures"]:
        print(line, flush=True)
    return result


# ---------------------------------------------------------------------------
# Summary formatting, CLI validation, and self-test
# ---------------------------------------------------------------------------

def format_summary_table(report: dict[str, Any]) -> str:
    repeats = report["repeats"]
    passed_count = sum(1 for r in repeats if r["passed"])
    total_count = len(repeats)
    cross_failures = report.get("cross_run_failures", [])
    overall_pass = passed_count == total_count and not cross_failures
    headline = f"{'PASS' if overall_pass else 'FAIL'} {passed_count}/{total_count}"
    lines = [
        f"G6_ROLLTAINER_GATE: {headline} (robot={report['robot']} world={report['world']} "
        f"hold_s={report['hold_s']} max_gap_ms={report['max_gap_ms']})",
        "| Repeat | Ready (s) | RTF | Worst Gap (ms) | Lift | Status |",
        "|---:|---:|---:|---:|---|---|",
    ]
    for r in repeats:
        ready = f"{r['wall_to_ready_s']:.2f}" if r["wall_to_ready_s"] is not None else "-"
        rtf = f"{r['rtf']:.3f}" if r["rtf"] is not None else "-"
        gaps = [
            s["max_arrival_gap_ms"]
            for s in r["streams"].values()
            if s.get("max_arrival_gap_ms") is not None
        ]
        worst_gap = f"{max(gaps):.1f}" if gaps else "-"
        if report["no_lift"]:
            lift_col = "skip"
        elif any(f.startswith(("SIM_FAIL[LIFT_CAN]", "SIM_FAIL[VCAN_SETUP]")) for f in r["failures"]):
            lift_col = "FAIL"
        elif r.get("lift") is not None:
            lift_col = "ok"
        else:
            lift_col = "-"
        status = "PASS" if r["passed"] else f"FAIL ({len(r['failures'])})"
        lines.append(f"| {r['repeat']} | {ready} | {rtf} | {worst_gap} | {lift_col} | {status} |")
    if cross_failures:
        lines.append("Cross-run failures:")
        lines.extend(f"  - {line}" for line in cross_failures)
    return "\n".join(lines)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repeats", type=int, default=3, help="Number of cold-start iterations (default: 3)")
    parser.add_argument("--robot", default="lifter_amr", help="Built-in robot model stem (default: lifter_amr)")
    parser.add_argument(
        "--world",
        default="rolltainer/rolltainer_real_rack.sdf",
        help="Built-in world SDF path (default: rolltainer/rolltainer_real_rack.sdf)",
    )
    parser.add_argument(
        "--image",
        default=os.environ.get("GAZEBO_SIM_IMAGE", "gazebo_sim:local"),
        help="Simulator Docker image tag (default: $GAZEBO_SIM_IMAGE or gazebo_sim:local)",
    )
    parser.add_argument("--gpu", choices=("auto", "nvidia", "cpu"), default="auto", help="GPU selection")
    parser.add_argument("--realism", default="standard", help="Explicit realism preset (default: standard)")
    parser.add_argument("--hold-s", type=float, default=DEFAULT_HOLD_S, help="Steady observation window seconds")
    parser.add_argument("--warmup-s", type=float, default=DEFAULT_WARMUP_S, help="Initial warmup seconds")
    parser.add_argument(
        "--ready-timeout-s", type=float, default=DEFAULT_READY_TIMEOUT_S, help="Wall timeout to READY"
    )
    parser.add_argument("--max-gap-ms", type=float, default=DEFAULT_MAX_GAP_MS, help="Max inter-frame gap ms")
    parser.add_argument("--min-rtf", type=float, default=DEFAULT_MIN_RTF, help="Minimum real-time factor")
    parser.add_argument(
        "--lift-mode",
        choices=("stroke", "home", "query"),
        default="stroke",
        help="OrgoLift can2 verification mode (default: stroke)",
    )
    parser.add_argument(
        "--slot",
        type=int,
        default=int(os.environ.get("BUILDPOOL_SIM_SLOT", os.environ.get("GAZEBO_SIM_SLOT", "0")) or "0"),
        help="Parallel simulation slot 0..9 (default: $BUILDPOOL_SIM_SLOT / $GAZEBO_SIM_SLOT / 0)",
    )
    parser.add_argument("--no-lift", action="store_true", help="Skip OrgoLift virtual CAN verification")
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Deterministic noise seed (when omitted, repeats >= 2 verifies non-repeating noise)",
    )
    parser.add_argument("--json-out", type=Path, default=None, help="Write machine-readable JSON summary")
    parser.add_argument("--work-dir", type=Path, default=None, help="Optional directory for per-repeat logs")
    parser.add_argument("--dry-run", action="store_true", help="Validate args and run launcher --dry-run only")
    parser.add_argument("--self-test", action="store_true", help="Run built-in pure-Python analyzer checks")
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if args.repeats < 1:
        raise ValueError("--repeats must be >= 1")
    if not math.isfinite(args.hold_s) or args.hold_s <= 0.0:
        raise ValueError("--hold-s must be a finite positive number")
    if not math.isfinite(args.warmup_s) or args.warmup_s < 0.0:
        raise ValueError("--warmup-s must be a finite non-negative number")
    if not math.isfinite(args.ready_timeout_s) or args.ready_timeout_s <= 0.0:
        raise ValueError("--ready-timeout-s must be a finite positive number")
    if not math.isfinite(args.max_gap_ms) or args.max_gap_ms <= 0.0:
        raise ValueError("--max-gap-ms must be a finite positive number")
    if not math.isfinite(args.min_rtf) or not (0.0 < args.min_rtf <= 2.0):
        raise ValueError("--min-rtf must be in (0, 2]")
    if not re.fullmatch(r"[A-Za-z0-9_.-]+", args.robot):
        raise ValueError(f"invalid --robot stem: {args.robot!r}")
    if args.seed is not None and not (1 <= args.seed <= 0xFFFFFFFF):
        raise ValueError(f"--seed must be in 1..4294967295 (got {args.seed!r})")
    slot = int(getattr(args, "slot", 0))
    if not (0 <= slot <= 9):
        raise ValueError(f"--slot must be in 0..9 (got {slot!r})")
    leased_slot = os.environ.get("BUILDPOOL_SIM_SLOT", "").strip()
    if leased_slot and str(slot) != leased_slot:
        raise ValueError(f"--slot {slot} conflicts with leased BUILDPOOL_SIM_SLOT={leased_slot!r}")


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise RuntimeError(message)


def run_self_test() -> int:
    """Fast stdlib self-check of stream, lift, noise, and SIM_FAIL logic without Docker."""
    base_ns = 10_000_000_000
    good = [(base_ns + i * 20_000_000, base_ns + i * 20_000_000, i + 1) for i in range(100)]
    ok_res = analyze_stream_series(
        "imu", 26570, good, repeat=1, warmup_end_ns=base_ns, window_end_ns=good[-1][0] + 20_000_000,
        min_hz=40.0, max_gap_ms=300.0,
    )
    _require(not ok_res.failures, f"unexpected failures: {ok_res.failures}")

    gapped = good[:20] + [(t + 400_000_000, st + 400_000_000, seq) for t, st, seq in good[20:]]
    gap_res = analyze_stream_series(
        "depth_0", 26575, gapped, repeat=1, warmup_end_ns=base_ns, window_end_ns=gapped[-1][0] + 20_000_000,
        min_hz=5.0, max_gap_ms=300.0,
    )
    _require(any(f.fail_class == "STREAM_STALL" for f in gap_res.failures), "expected STREAM_STALL")

    straddle = verify_lift_consistency(
        {"homing": 0, "motion": 0, "left_switch": 1, "right_switch": 1},
        {"left_pulses": 4, "right_pulses": 4},
        {"alarm_active": 0, "alarm_code": 0},
        repeat=1,
    )
    _require(any(f.fail_class == "LIFT_CAN" for f in straddle), "expected LIFT_CAN on boundary straddle")

    identical = [math.sin(i * 0.3) * 0.01 for i in range(60)]
    _, rep_fail = compare_noise_series("imu_gyro_z", identical, list(identical), repeat_a=1, repeat_b=2, deterministic=False)
    _require(any(f.fail_class == "NOISE_REPEAT" for f in rep_fail), "expected NOISE_REPEAT")

    print("G6_SELF_TEST: PASS", flush=True)
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    try:
        validate_args(args)
    except ValueError as exc:
        print(f"[gz_rolltainer_gate] REFUSED: {exc}", file=sys.stderr)
        return 2

    if args.self_test:
        return run_self_test()

    try:
        profile = resolve_robot_gate_profile(args.robot, slot=args.slot)
    except ValueError as exc:
        print(f"[gz_rolltainer_gate] REFUSED: {exc}", file=sys.stderr)
        return 2
    effective_lift = profile.can_lift_deck and not args.no_lift

    if args.dry_run:
        cmd = build_launcher_cmd(
            robot=args.robot,
            world=args.world,
            image=args.image,
            gpu=args.gpu,
            enable_lift=effective_lift,
            enable_depth=profile.has_depth,
            realism=args.realism,
            ready_file=Path("/tmp/unused_ready"),
            container_log=Path("/tmp/unused_container.log"),
            run_meta_file=Path("/tmp/unused.meta"),
            run_id="gz_g6_dry_run",
            seed=args.seed,
            slot=args.slot,
            dry_run=True,
        )
        proc = subprocess.run(cmd, text=True, capture_output=True, timeout=30.0)
        if proc.stdout:
            print(proc.stdout.rstrip())
        if proc.returncode != 0:
            if proc.stderr:
                print(proc.stderr.rstrip(), file=sys.stderr)
            return 2
        print(
            f"G6_DRY_RUN: PASS repeats={args.repeats} robot={args.robot} world={args.world} "
            f"depth={'on' if profile.has_depth else 'off'} lift={args.lift_mode if effective_lift else 'off'} "
            f"streams={len(profile.stream_specs)} seed={args.seed}"
        )
        return 0

    tmp_ctx = None
    if args.work_dir is not None:
        work_dir = args.work_dir
        work_dir.mkdir(parents=True, exist_ok=True)
    else:
        tmp_ctx = tempfile.TemporaryDirectory(prefix="gz_g6_gate_")
        work_dir = Path(tmp_ctx.name)

    def _on_sigterm(_signum: int, _frame: Any) -> None:
        raise SystemExit(143)

    prev_sigterm = signal.signal(signal.SIGTERM, _on_sigterm)
    try:
        repeat_results: list[dict[str, Any]] = []
        for idx in range(1, args.repeats + 1):
            repeat_results.append(run_single_iteration(args, idx, work_dir, profile=profile))

        cross_comparisons: list[dict[str, Any]] = []
        cross_failures: list[FailureRecord] = []
        if args.repeats >= 2:
            deterministic = args.seed is not None
            for prev, cur in zip(repeat_results, repeat_results[1:]):
                if not (prev["passed"] and cur["passed"]):
                    continue
                for key in ("imu_gyro_z", "imu_accel_z", "lidar0_ranges"):
                    metrics, flist = compare_noise_series(
                        key,
                        prev["fingerprints"].get(key, []),
                        cur["fingerprints"].get(key, []),
                        repeat_a=prev["repeat"],
                        repeat_b=cur["repeat"],
                        deterministic=deterministic,
                    )
                    cross_comparisons.append(metrics)
                    cross_failures.extend(flist)

        for fail in cross_failures:
            print(fail.format_line(), flush=True)

        # Strip raw sample arrays from JSON output to keep report compact.
        serializable_repeats = []
        for r in repeat_results:
            entry = {k: v for k, v in r.items() if k != "fingerprints"}
            serializable_repeats.append(entry)

        report = {
            "gate": "G6",
            "robot": args.robot,
            "world": args.world,
            "image": args.image,
            "gpu": args.gpu,
            "hold_s": args.hold_s,
            "warmup_s": args.warmup_s,
            "max_gap_ms": args.max_gap_ms,
            "min_rtf": args.min_rtf,
            "no_lift": not effective_lift,
            "lift_mode": args.lift_mode if effective_lift else None,
            "seed": args.seed,
            "repeats": serializable_repeats,
            "noise_comparisons": cross_comparisons,
            "cross_run_failures": [f.format_line() for f in cross_failures],
            "passed": all(r["passed"] for r in repeat_results) and not cross_failures,
        }
        if args.json_out is not None:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

        print(format_summary_table(report), flush=True)
        return 0 if report["passed"] else 1
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        if tmp_ctx is not None:
            tmp_ctx.cleanup()


if __name__ == "__main__":
    sys.exit(main())
