#!/usr/bin/env python3
"""Diagnostic Gate-0-style check for lifter_amr small-w turn response during 0.10 m/s creep.

Runs headless Gazebo DART lifter_amr over GZS1 (wheel_state :26550, wheel_cmd :26551,
ground_truth :26595) on an open 80 x 80 m floor with zero_slip:=false (default torque PI +
4 articulated swivel casters).

Drives at 0.10 m/s forward creep with small angular-rate pulses (default: 0.01, 0.014,
0.025, 0.05 rad/s), logs commanded vs true body yaw/rate, and emits a JSON receipt with
lag (t10/t50/t90), deadband detection, and yaw/rate overshoot metrics.

Supports --real-recording <path> (ADSR v1 directory with motor/ + optional imu/, or CSV,
or JSONL) to replay commanded (v, w) against Gazebo and compare simulated true body yaw
rate against the real dock recording directly.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import time
from typing import Any, Optional, Sequence

_SCRIPT_DIR = Path(__file__).resolve().parent
_SIM_ROOT = _SCRIPT_DIR.parents[1]
_BRIDGE_CANDIDATES = (
    Path("/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/scripts"),
    _SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts",
)

LIFTER_WHEEL_BASE_M = 0.605
LIFTER_WHEEL_RADIUS_M = 0.050
CREEP_SPEED_MPS = 0.10
DEFAULT_W_PULSES_RAD_S: tuple[float, ...] = (0.01, 0.014, 0.025, 0.05)
CMD_TICK_DT_S = 0.02


@dataclass(frozen=True)
class SmallWPulseMetrics:
    w_cmd_rad_s: float
    v_cmd_mps: float
    pulse_duration_s: float
    cmd_delta_yaw_rad: float
    meas_delta_yaw_rad: float
    in_pulse_delta_yaw_rad: float
    post_pulse_delta_yaw_rad: float
    yaw_gain_ratio: float
    yaw_overshoot_ratio: float
    steady_wz_rad_s: float
    rate_gain_ratio: float
    peak_wz_rad_s: float
    rate_overshoot_pct: float
    lag_t10_s: float
    lag_t50_s: float
    lag_t90_s: float
    deadband_detected: bool
    settle_residual_rad_s: float
    samples: int


@dataclass(frozen=True)
class RealComparisonSummary:
    recording_path: str
    samples: int
    sim_vs_real_wz_rms_rad_s: float
    sim_vs_real_yaw_end_err_rad: float
    real_deadband_fraction: float
    sim_deadband_fraction: float
    small_w_samples: int


def wrap_pi(angle_rad: float) -> float:
    wrapped = math.fmod(angle_rad + math.pi, 2.0 * math.pi)
    if wrapped < 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


def unwrap_yaw_series(world_yaw_base_series: Sequence[float]) -> list[float]:
    """Unwrap a world_yaw_base [rad] sequence continuously across +/-pi."""
    if not world_yaw_base_series:
        return []
    out: list[float] = [float(world_yaw_base_series[0])]
    if not math.isfinite(out[0]):
        return [float("nan")] * len(world_yaw_base_series)
    prev_raw = out[0]
    acc = out[0]
    for raw_v in world_yaw_base_series[1:]:
        cur = float(raw_v)
        if not math.isfinite(cur):
            return [float("nan")] * len(world_yaw_base_series)
        acc += wrap_pi(cur - prev_raw)
        prev_raw = cur
        out.append(acc)
    return out


def build_creep_pulse_schedule(
    w_pulses_rad_s: Sequence[float] = DEFAULT_W_PULSES_RAD_S,
    creep_v_mps: float = CREEP_SPEED_MPS,
    warmup_s: float = 2.0,
    pulse_s: float = 2.0,
    settle_s: float = 2.0,
    dt_s: float = CMD_TICK_DT_S,
) -> tuple[list[tuple[float, float]], list[dict[str, float]]]:
    """Build 50 Hz (base_vx_cmd, base_wz_cmd) schedule and pulse window metadata."""
    if not math.isfinite(dt_s) or dt_s <= 0.0:
        raise ValueError(f"dt_s must be finite > 0, got {dt_s}")
    n_warm = max(1, int(round(warmup_s / dt_s)))
    n_pulse = max(1, int(round(pulse_s / dt_s)))
    n_settle = max(1, int(round(settle_s / dt_s)))

    schedule: list[tuple[float, float]] = [(creep_v_mps, 0.0)] * n_warm
    windows: list[dict[str, float]] = []
    tick_cursor = n_warm
    for w_cmd in w_pulses_rad_s:
        w_val = float(w_cmd)
        if not math.isfinite(w_val):
            raise ValueError(f"non-finite w pulse value: {w_cmd}")
        t_start = tick_cursor * dt_s
        schedule.extend([(creep_v_mps, w_val)] * n_pulse)
        tick_cursor += n_pulse
        t_end = tick_cursor * dt_s
        schedule.extend([(creep_v_mps, 0.0)] * n_settle)
        tick_cursor += n_settle
        t_settle_end = tick_cursor * dt_s
        windows.append(
            {
                "w_cmd_rad_s": w_val,
                "v_cmd_mps": float(creep_v_mps),
                "pulse_start_s": t_start,
                "pulse_end_s": t_end,
                "settle_end_s": t_settle_end,
            }
        )
    return schedule, windows


def measure_small_w_pulse(
    time_s_series: Sequence[float],
    world_yaw_base_series: Sequence[float],
    world_wz_base_series: Sequence[float],
    w_cmd_rad_s: float,
    v_cmd_mps: float,
    pulse_start_s: float,
    pulse_end_s: float,
    settle_end_s: float,
) -> SmallWPulseMetrics:
    """Measure lag, deadband, and yaw/rate overshoot for one small-w pulse during creep."""
    nan = float("nan")
    n = min(len(time_s_series), len(world_yaw_base_series), len(world_wz_base_series))
    pulse_dur_s = pulse_end_s - pulse_start_s
    if (
        n < 5
        or not math.isfinite(w_cmd_rad_s)
        or abs(w_cmd_rad_s) < 1e-9
        or not math.isfinite(pulse_dur_s)
        or pulse_dur_s <= 0.0
    ):
        return SmallWPulseMetrics(
            w_cmd_rad_s, v_cmd_mps, pulse_dur_s, nan, nan, nan, nan, nan, nan,
            nan, nan, nan, nan, nan, nan, nan, False, nan, 0,
        )

    unwrapped = unwrap_yaw_series(world_yaw_base_series[:n])
    if any(not math.isfinite(v) for v in unwrapped):
        return SmallWPulseMetrics(
            w_cmd_rad_s, v_cmd_mps, pulse_dur_s, nan, nan, nan, nan, nan, nan,
            nan, nan, nan, nan, nan, nan, nan, False, nan, 0,
        )

    sgn = 1.0 if w_cmd_rad_s > 0.0 else -1.0
    mag = abs(w_cmd_rad_s)
    cmd_dyaw = w_cmd_rad_s * pulse_dur_s

    pulse_pts: list[tuple[float, float, float]] = []
    window_pts: list[tuple[float, float, float]] = []
    settle_tail_wz: list[float] = []
    settle_tail_start = pulse_end_s + 0.65 * max(0.0, settle_end_s - pulse_end_s)

    for i in range(n):
        t = float(time_s_series[i])
        yaw = unwrapped[i]
        wz = float(world_wz_base_series[i])
        if not (math.isfinite(t) and math.isfinite(yaw) and math.isfinite(wz)):
            return SmallWPulseMetrics(
                w_cmd_rad_s, v_cmd_mps, pulse_dur_s, cmd_dyaw, nan, nan, nan, nan, nan,
                nan, nan, nan, nan, nan, nan, nan, False, nan, 0,
            )
        if pulse_start_s <= t <= settle_end_s:
            window_pts.append((t - pulse_start_s, yaw, wz))
        if pulse_start_s <= t <= pulse_end_s:
            pulse_pts.append((t - pulse_start_s, yaw, wz))
        elif settle_tail_start <= t <= settle_end_s:
            settle_tail_wz.append(abs(wz))

    if len(pulse_pts) < 5 or len(window_pts) < 5:
        return SmallWPulseMetrics(
            w_cmd_rad_s, v_cmd_mps, pulse_dur_s, cmd_dyaw, nan, nan, nan, nan, nan,
            nan, nan, nan, nan, nan, nan, nan, False, nan, len(pulse_pts),
        )

    yaw0 = pulse_pts[0][1]
    yaw_pulse_end = pulse_pts[-1][1]
    yaw_settle_end = window_pts[-1][1]
    in_pulse_dyaw = yaw_pulse_end - yaw0
    total_dyaw = yaw_settle_end - yaw0
    post_pulse_dyaw = total_dyaw - in_pulse_dyaw

    yaw_gain = total_dyaw / cmd_dyaw
    max_signed_dyaw = max(sgn * (yaw - yaw0) for _, yaw, _ in window_pts)
    yaw_overshoot_ratio = max_signed_dyaw / abs(cmd_dyaw)

    tail_wz = [wz for dt_v, _, wz in pulse_pts if dt_v >= 0.70 * pulse_dur_s]
    steady_wz = sorted(tail_wz)[len(tail_wz) // 2] if tail_wz else pulse_pts[-1][2]
    rate_gain = steady_wz / w_cmd_rad_s

    peak_signed_wz = max(sgn * wz for _, _, wz in window_pts)
    peak_wz = sgn * peak_signed_wz
    rate_overshoot_pct = 100.0 * (peak_signed_wz / mag - 1.0)

    def first_crossing(frac: float) -> float:
        thresh = frac * mag
        for dt_v, _, wz in pulse_pts:
            if sgn * wz >= thresh:
                return dt_v
        return nan

    t10 = first_crossing(0.10)
    t50 = first_crossing(0.50)
    t90 = first_crossing(0.90)

    deadband_detected = (rate_gain < 0.20) and (sgn * in_pulse_dyaw < 0.25 * abs(cmd_dyaw))
    settle_res = max(settle_tail_wz) if settle_tail_wz else 0.0

    return SmallWPulseMetrics(
        w_cmd_rad_s=w_cmd_rad_s,
        v_cmd_mps=v_cmd_mps,
        pulse_duration_s=pulse_dur_s,
        cmd_delta_yaw_rad=cmd_dyaw,
        meas_delta_yaw_rad=total_dyaw,
        in_pulse_delta_yaw_rad=in_pulse_dyaw,
        post_pulse_delta_yaw_rad=post_pulse_dyaw,
        yaw_gain_ratio=yaw_gain,
        yaw_overshoot_ratio=yaw_overshoot_ratio,
        steady_wz_rad_s=steady_wz,
        rate_gain_ratio=rate_gain,
        peak_wz_rad_s=peak_wz,
        rate_overshoot_pct=rate_overshoot_pct,
        lag_t10_s=t10,
        lag_t50_s=t50,
        lag_t90_s=t90,
        deadband_detected=deadband_detected,
        settle_residual_rad_s=settle_res,
        samples=len(pulse_pts),
    )


def summarize_small_w_sweep(pulse_metrics: Sequence[SmallWPulseMetrics]) -> dict[str, Any]:
    """Summarize deadband threshold, lag, and overshoot across a small-w pulse sweep."""
    deadbanded = [abs(m.w_cmd_rad_s) for m in pulse_metrics if m.deadband_detected]
    responsive = [m for m in pulse_metrics if (not m.deadband_detected and math.isfinite(m.rate_gain_ratio))]
    t50_vals = sorted(m.lag_t50_s for m in responsive if math.isfinite(m.lag_t50_s))
    yaw_os_vals = [m.yaw_overshoot_ratio for m in pulse_metrics if math.isfinite(m.yaw_overshoot_ratio)]
    rate_os_vals = [m.rate_overshoot_pct for m in pulse_metrics if math.isfinite(m.rate_overshoot_pct)]

    return {
        "pulse_count": len(pulse_metrics),
        "deadbanded_w_rad_s": sorted(deadbanded),
        "deadband_upper_bound_rad_s": max(deadbanded) if deadbanded else 0.0,
        "responsive_min_w_rad_s": min((abs(m.w_cmd_rad_s) for m in responsive), default=float("nan")),
        "median_lag_t50_s": t50_vals[len(t50_vals) // 2] if t50_vals else float("nan"),
        "max_yaw_overshoot_ratio": max(yaw_os_vals) if yaw_os_vals else float("nan"),
        "max_rate_overshoot_pct": max(rate_os_vals) if rate_os_vals else float("nan"),
    }


def _interp_series(src_t: Sequence[float], src_y: Sequence[float], dst_t: Sequence[float]) -> list[float]:
    """Piecewise-linear interpolation onto dst_t (clamped at endpoints)."""
    if not src_t or not src_y or len(src_t) != len(src_y):
        return [float("nan")] * len(dst_t)
    out: list[float] = []
    j = 0
    n_src = len(src_t)
    for t in dst_t:
        while j + 1 < n_src and src_t[j + 1] < t:
            j += 1
        if t <= src_t[0]:
            out.append(src_y[0])
        elif j + 1 >= n_src or t >= src_t[-1]:
            out.append(src_y[-1])
        else:
            dt_seg = src_t[j + 1] - src_t[j]
            if dt_seg <= 1e-12:
                out.append(src_y[j])
            else:
                frac = (t - src_t[j]) / dt_seg
                out.append(src_y[j] + frac * (src_y[j + 1] - src_y[j]))
    return out


def _integrate_trapz(t_s: Sequence[float], y_vals: Sequence[float]) -> float:
    total = 0.0
    for i in range(1, min(len(t_s), len(y_vals))):
        dt = t_s[i] - t_s[i - 1]
        if dt > 0.0:
            total += 0.5 * (y_vals[i - 1] + y_vals[i]) * dt
    return total


def compare_sim_vs_real_series(
    sim_t_s: Sequence[float],
    sim_world_wz_base: Sequence[float],
    real_t_s: Sequence[float],
    real_base_wz: Sequence[float],
    cmd_w_rad_s: Sequence[float],
    recording_path: str = "",
) -> RealComparisonSummary:
    """Compare simulated true body yaw rate vs recorded real body/IMU yaw rate."""
    nan = float("nan")
    n_real = min(len(real_t_s), len(real_base_wz), len(cmd_w_rad_s))
    n_sim = min(len(sim_t_s), len(sim_world_wz_base))
    if n_real < 5 or n_sim < 5:
        return RealComparisonSummary(recording_path, 0, nan, nan, nan, nan, 0)

    rt = [float(real_t_s[i]) for i in range(n_real)]
    ry = [float(real_base_wz[i]) for i in range(n_real)]
    cw = [float(cmd_w_rad_s[i]) for i in range(n_real)]
    st = [float(sim_t_s[i]) for i in range(n_sim)]
    sy = [float(sim_world_wz_base[i]) for i in range(n_sim)]

    if any(not math.isfinite(v) for v in rt + ry + cw + st + sy):
        return RealComparisonSummary(recording_path, 0, nan, nan, nan, nan, 0)

    sim_on_real = _interp_series(st, sy, rt)
    se = 0.0
    small_w_count = 0
    real_db_count = 0
    sim_db_count = 0
    for i in range(n_real):
        diff = sim_on_real[i] - ry[i]
        se += diff * diff
        mag_w = abs(cw[i])
        if 0.005 <= mag_w <= 0.06:
            small_w_count += 1
            sgn = 1.0 if cw[i] > 0.0 else -1.0
            if sgn * ry[i] < 0.20 * mag_w:
                real_db_count += 1
            if sgn * sim_on_real[i] < 0.20 * mag_w:
                sim_db_count += 1

    rms = math.sqrt(se / float(n_real))
    yaw_err = _integrate_trapz(rt, sim_on_real) - _integrate_trapz(rt, ry)
    real_db_frac = (real_db_count / float(small_w_count)) if small_w_count > 0 else nan
    sim_db_frac = (sim_db_count / float(small_w_count)) if small_w_count > 0 else nan

    return RealComparisonSummary(
        recording_path=recording_path,
        samples=n_real,
        sim_vs_real_wz_rms_rad_s=rms,
        sim_vs_real_yaw_end_err_rad=yaw_err,
        real_deadband_fraction=real_db_frac,
        sim_deadband_fraction=sim_db_frac,
        small_w_samples=small_w_count,
    )


def _read_adsr_imu_wz(imu_dir: Path) -> tuple[list[float], list[float]]:
    """Read (host_time_s, imu_wz_rad_s) from an ADSR v1 imu/ directory."""
    if not imu_dir.is_dir():
        return [], []
    ts_s: list[float] = []
    wz_list: list[float] = []
    for fpath in sorted(imu_dir.glob("*.adsr")):
        data = fpath.read_bytes()
        if len(data) < 64 or data[:4] != b"ADSR":
            continue
        off = 64
        while off + 40 <= len(data):
            plen, _crc, _seq, hs_ns, _hw, _fl, _res = struct.unpack_from("<IIQqqII", data, off)
            if plen == 0xFFFFFFFF:
                break
            off += 40
            if off + plen > len(data):
                break
            pay = data[off : off + plen]
            off += plen
            if len(pay) < 128:
                continue
            gz = struct.unpack_from("<d", pay, 40)[0]
            if math.isfinite(gz):
                ts_s.append(hs_ns * 1e-9)
                wz_list.append(float(gz))
    return ts_s, wz_list


def load_real_dock_recording(recording_path: Path, max_duration_s: float = 40.0) -> list[dict[str, float]]:
    """Load real dock recording rows: t_s, v_cmd_mps, w_cmd_rad_s, meas_wz_rad_s.

    Accepts:
      - ADSR v1 recording directory (motor/*.adsr + optional imu/*.adsr for IMU gyro yaw rate),
      - CSV file with columns t_s, v_cmd_mps, w_cmd_rad_s, meas_wz_rad_s (or imu_wz_rad_s),
      - JSONL file with matching keys.
    """
    if recording_path.is_dir():
        motor_dir = recording_path / "motor"
        if not motor_dir.is_dir():
            return []
        imu_t, imu_wz = _read_adsr_imu_wz(recording_path / "imu")
        rows: list[dict[str, float]] = []
        t0_motor_s: Optional[float] = None
        t0_hs_s: Optional[float] = None
        for fpath in sorted(motor_dir.glob("*.adsr")):
            data = fpath.read_bytes()
            if len(data) < 64 or data[:4] != b"ADSR":
                continue
            off = 64
            while off + 40 <= len(data):
                plen, _crc, _seq, hs_ns, _hw, _fl, _res = struct.unpack_from("<IIQqqII", data, off)
                if plen == 0xFFFFFFFF:
                    break
                off += 40
                if off + plen > len(data):
                    break
                pay = data[off : off + plen]
                off += plen
                if len(pay) < 128:
                    continue
                _tick, t_us, _vi, _wi, v_cmd, w_cmd, _tl, _tr = struct.unpack_from("<Qq6d", pay, 0)
                _lp, vl, _lts, _lf, _ls = struct.unpack_from("<ddqIH", pay, 64)
                _rp, vr, _rts, _rf, _rs = struct.unpack_from("<ddqIH", pay, 96)
                t_s = t_us * 1e-6
                if t0_motor_s is None:
                    t0_motor_s = t_s
                    t0_hs_s = hs_ns * 1e-9
                t_rel = t_s - t0_motor_s
                if t_rel > max_duration_s:
                    break
                enc_wz = (vr - vl) * LIFTER_WHEEL_RADIUS_M / LIFTER_WHEEL_BASE_M
                rows.append(
                    {
                        "t_s": float(t_rel),
                        "host_s": float(hs_ns * 1e-9),
                        "v_cmd_mps": float(v_cmd),
                        "w_cmd_rad_s": float(w_cmd),
                        "meas_wz_rad_s": float(enc_wz),
                    }
                )
        if rows and imu_t and imu_wz and t0_hs_s is not None:
            imu_interp = _interp_series(imu_t, imu_wz, [r["host_s"] for r in rows])
            for row, gz_val in zip(rows, imu_interp):
                if math.isfinite(gz_val):
                    row["meas_wz_rad_s"] = float(gz_val)
        for row in rows:
            row.pop("host_s", None)
        return rows

    if not recording_path.is_file():
        return []

    suffix = recording_path.suffix.lower()
    raw_rows: list[dict[str, Any]] = []
    if suffix == ".csv":
        with recording_path.open("r", encoding="utf-8", newline="") as fh:
            reader = csv.DictReader(fh)
            raw_rows.extend(reader)
    else:
        for line in recording_path.read_text(encoding="utf-8").splitlines():
            s = line.strip()
            if not s:
                continue
            obj = json.loads(s)
            if isinstance(obj, dict):
                raw_rows.append(obj)

    out: list[dict[str, float]] = []
    t0: Optional[float] = None
    for item in raw_rows:
        t_raw = item.get("t_s", item.get("time_s"))
        v_raw = item.get("v_cmd_mps", item.get("v_cmd", 0.0))
        w_raw = item.get("w_cmd_rad_s", item.get("w_cmd", 0.0))
        wz_raw = item.get("meas_wz_rad_s", item.get("imu_wz_rad_s", item.get("world_wz_base")))
        if t_raw is None or wz_raw is None:
            continue
        t_val = float(t_raw)
        if t0 is None:
            t0 = t_val
        t_rel = t_val - t0
        if t_rel > max_duration_s:
            break
        out.append(
            {
                "t_s": t_rel,
                "v_cmd_mps": float(v_raw),
                "w_cmd_rad_s": float(w_raw),
                "meas_wz_rad_s": float(wz_raw),
            }
        )
    return out


def _open_floor_world_sdf() -> str:
    return """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="lifter_smallw_creep">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
        </visual>
      </link>
    </model>
  </world>
</sdf>
"""


def run_live_lifter_smallw_creep(
    w_pulses_rad_s: Sequence[float] = DEFAULT_W_PULSES_RAD_S,
    creep_v_mps: float = CREEP_SPEED_MPS,
    warmup_s: float = 2.0,
    pulse_s: float = 2.0,
    settle_s: float = 2.0,
    real_recording: Optional[Path] = None,
    replay_duration_s: float = 35.0,
    port_base: int = 26550,
) -> dict[str, Any]:
    """Launch headless Gazebo DART lifter_amr over GZS1 and run small-w creep diagnostics."""
    if str(_SCRIPT_DIR) not in sys.path:
        sys.path.insert(0, str(_SCRIPT_DIR))
    for cand in _BRIDGE_CANDIDATES:
        if cand.is_dir() and str(cand) not in sys.path:
            sys.path.insert(0, str(cand))

    from gzs1_wire import decode_wheel_state, encode_wheel_cmd  # noqa: E402
    from zmtp_parity_check import ZmtpClient  # noqa: E402

    ws_port = port_base
    wc_port = port_base + 1
    gt_port = port_base + 45

    schedule, windows = build_creep_pulse_schedule(
        w_pulses_rad_s=w_pulses_rad_s,
        creep_v_mps=creep_v_mps,
        warmup_s=warmup_s,
        pulse_s=pulse_s,
        settle_s=settle_s,
        dt_s=CMD_TICK_DT_S,
    )

    with tempfile.TemporaryDirectory(prefix="gz_lifter_smallw_") as run_tmp:
        os.chmod(run_tmp, 0o700)
        run_root = Path(run_tmp)
        world_path = run_root / "lifter_smallw_creep.sdf"
        world_path.write_text(_open_floor_world_sdf(), encoding="utf-8")

        env = os.environ.copy()
        env["HOME"] = str(run_root / "home")
        env["XDG_RUNTIME_DIR"] = str(run_root / "xdg")
        env["ROS_HOME"] = str(run_root / "ros")
        for key in ("HOME", "XDG_RUNTIME_DIR", "ROS_HOME"):
            os.makedirs(env[key], mode=0o700, exist_ok=True)

        launch_args = [
            "ros2", "launch", "gazebo_sim_bridge", "generic_diff_drive_sim.launch.py",
            f"world:={world_path}",
            "robot:=lifter_amr",
            "headless:=true",
            "transport_mode:=gzs1",
            "zero_slip:=false",
            f"wheel_state_port:={ws_port}",
            f"wheel_cmd_port:={wc_port}",
            f"ground_truth_port:={gt_port}",
        ]

        log_path = run_root / "launch.log"
        with open(log_path, "w", encoding="utf-8") as log_fh:
            proc = subprocess.Popen(
                launch_args,
                env=env,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                wh_sub = ZmtpClient("127.0.0.1", ws_port, "SUB", timeout_s=15.0)
                cmd_pub = ZmtpClient("127.0.0.1", wc_port, "PUSH", timeout_s=15.0)
                gt_sub = ZmtpClient("127.0.0.1", gt_port, "SUB", timeout_s=15.0)
                try:
                    deadline = time.monotonic() + 30.0
                    while time.monotonic() < deadline:
                        if gt_sub.drain_all() and wh_sub.drain_all():
                            break
                        time.sleep(0.05)
                    else:
                        raise RuntimeError("timed out waiting for lifter_amr GZS1 streams")
                    time.sleep(0.6)
                    wh_sub.drain_all()
                    gt_sub.drain_all()

                    seq = 1

                    def drive_profile(
                        prof: Sequence[tuple[float, float]],
                    ) -> dict[str, list[float]]:
                        nonlocal seq
                        ts_s: list[float] = []
                        cmd_v_list: list[float] = []
                        cmd_w_list: list[float] = []
                        base_vx_list: list[float] = []
                        world_yaw_base_list: list[float] = []
                        world_wz_base_list: list[float] = []
                        enc_wz_list: list[float] = []
                        last_gt: Optional[dict[str, Any]] = None
                        last_wh: Optional[dict[str, Any]] = None
                        t0_sim_ns: Optional[int] = None
                        t_next = time.monotonic()

                        for base_vx_cmd, base_wz_cmd in prof:
                            wl_cmd = (base_vx_cmd - 0.5 * LIFTER_WHEEL_BASE_M * base_wz_cmd) / LIFTER_WHEEL_RADIUS_M
                            wr_cmd = (base_vx_cmd + 0.5 * LIFTER_WHEEL_BASE_M * base_wz_cmd) / LIFTER_WHEEL_RADIUS_M
                            cmd_pub.send_message(encode_wheel_cmd(seq, True, wl_cmd, wr_cmd))
                            seq += 1

                            t_next += CMD_TICK_DT_S
                            sleep_s = t_next - time.monotonic()
                            if sleep_s > 0.0:
                                time.sleep(sleep_s)

                            gt_msgs = gt_sub.drain_all()
                            if gt_msgs:
                                last_gt = json.loads(gt_msgs[-1])
                            wh_msgs = wh_sub.drain_all()
                            if wh_msgs:
                                last_wh = decode_wheel_state(wh_msgs[-1])
                            if last_gt is None:
                                continue

                            sim_ns = int(last_gt.get("sim_time_ns", 0))
                            if t0_sim_ns is None:
                                t0_sim_ns = sim_ns
                            world_vx_base = float(last_gt.get("vx", 0.0))
                            world_vy_base = float(last_gt.get("vy", 0.0))
                            world_yaw_base = float(last_gt.get("yaw", 0.0))
                            base_vx_meas = (
                                world_vx_base * math.cos(world_yaw_base) + world_vy_base * math.sin(world_yaw_base)
                            )
                            world_wz_base = float(last_gt.get("wz", 0.0))
                            enc_wz = 0.0
                            if last_wh is not None:
                                enc_wz = (
                                    (float(last_wh["rv"]) - float(last_wh["lv"]))
                                    * LIFTER_WHEEL_RADIUS_M
                                    / LIFTER_WHEEL_BASE_M
                                )
                            ts_s.append((sim_ns - t0_sim_ns) * 1e-9)
                            cmd_v_list.append(base_vx_cmd)
                            cmd_w_list.append(base_wz_cmd)
                            base_vx_list.append(base_vx_meas)
                            world_yaw_base_list.append(world_yaw_base)
                            world_wz_base_list.append(world_wz_base)
                            enc_wz_list.append(enc_wz)
                        return {
                            "time_s": ts_s,
                            "cmd_v_mps": cmd_v_list,
                            "cmd_w_rad_s": cmd_w_list,
                            "base_vx_meas_mps": base_vx_list,
                            "world_yaw_base_rad": world_yaw_base_list,
                            "world_wz_base_rad_s": world_wz_base_list,
                            "enc_wz_rad_s": enc_wz_list,
                        }

                    sweep_trace = drive_profile(schedule)
                    pulse_results: list[SmallWPulseMetrics] = []
                    for win in windows:
                        pulse_results.append(
                            measure_small_w_pulse(
                                sweep_trace["time_s"],
                                sweep_trace["world_yaw_base_rad"],
                                sweep_trace["world_wz_base_rad_s"],
                                w_cmd_rad_s=win["w_cmd_rad_s"],
                                v_cmd_mps=win["v_cmd_mps"],
                                pulse_start_s=win["pulse_start_s"],
                                pulse_end_s=win["pulse_end_s"],
                                settle_end_s=win["settle_end_s"],
                            )
                        )

                    real_cmp: Optional[RealComparisonSummary] = None
                    if real_recording is not None:
                        real_rows = load_real_dock_recording(real_recording, max_duration_s=replay_duration_s)
                        if len(real_rows) >= 5:
                            replay_sched = [(r["v_cmd_mps"], r["w_cmd_rad_s"]) for r in real_rows]
                            replay_trace = drive_profile(replay_sched)
                            real_cmp = compare_sim_vs_real_series(
                                sim_t_s=replay_trace["time_s"],
                                sim_world_wz_base=replay_trace["world_wz_base_rad_s"],
                                real_t_s=[r["t_s"] for r in real_rows],
                                real_base_wz=[r["meas_wz_rad_s"] for r in real_rows],
                                cmd_w_rad_s=[r["w_cmd_rad_s"] for r in real_rows],
                                recording_path=str(real_recording),
                            )

                    cmd_pub.send_message(encode_wheel_cmd(seq, False, 0.0, 0.0))
                finally:
                    wh_sub.close()
                    cmd_pub.close()
                    gt_sub.close()
            finally:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    except ProcessLookupError:
                        pass

    return {
        "robot": "lifter_amr",
        "creep_speed_mps": creep_v_mps,
        "w_pulses_rad_s": [float(w) for w in w_pulses_rad_s],
        "summary": summarize_small_w_sweep(pulse_results),
        "pulses": [asdict(m) for m in pulse_results],
        "real_comparison": asdict(real_cmp) if real_cmp is not None else None,
        "trace": sweep_trace,
    }


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument(
        "--w-pulses",
        type=str,
        default=",".join(str(w) for w in DEFAULT_W_PULSES_RAD_S),
        help="Comma-separated angular-rate pulses [rad/s] (default: 0.01,0.014,0.025,0.05)",
    )
    ap.add_argument("--creep-speed-mps", type=float, default=CREEP_SPEED_MPS, help="Forward creep speed [m/s]")
    ap.add_argument("--warmup-s", type=float, default=2.0, help="Straight creep warmup duration [s]")
    ap.add_argument("--pulse-s", type=float, default=2.0, help="Duration of each w pulse [s]")
    ap.add_argument("--settle-s", type=float, default=2.0, help="Straight creep settle window after each pulse [s]")
    ap.add_argument(
        "--real-recording",
        type=Path,
        default=None,
        help="Optional real dock recording (ADSR v1 dir, CSV, or JSONL) for direct sim-vs-real comparison",
    )
    ap.add_argument("--replay-duration-s", type=float, default=35.0, help="Max duration for real recording replay [s]")
    ap.add_argument("--port-base", type=int, default=26550, help="GZS1 wheel_state base port (default 26550)")
    ap.add_argument("--json-out", type=Path, default=None, help="Optional JSON receipt output path")
    args = ap.parse_args(argv)

    w_pulses = [float(tok.strip()) for tok in args.w_pulses.split(",") if tok.strip()]
    receipt = run_live_lifter_smallw_creep(
        w_pulses_rad_s=w_pulses,
        creep_v_mps=args.creep_speed_mps,
        warmup_s=args.warmup_s,
        pulse_s=args.pulse_s,
        settle_s=args.settle_s,
        real_recording=args.real_recording,
        replay_duration_s=args.replay_duration_s,
        port_base=args.port_base,
    )
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")

    for m in receipt["pulses"]:
        print(
            f"[w={m['w_cmd_rad_s']:.3f} rad/s @ {m['v_cmd_mps']:.2f} m/s] "
            f"yaw_gain={m['yaw_gain_ratio']:.2f} yaw_os={m['yaw_overshoot_ratio']:.2f}x "
            f"rate_gain={m['rate_gain_ratio']:.2f} t50={m['lag_t50_s']:.3f}s "
            f"deadband={m['deadband_detected']}"
        )
    if receipt["real_comparison"] is not None:
        rc = receipt["real_comparison"]
        print(
            f"[real-compare {rc['recording_path']}] n={rc['samples']} "
            f"wz_rms={rc['sim_vs_real_wz_rms_rad_s']:.4f} rad/s "
            f"yaw_end_err={rc['sim_vs_real_yaw_end_err_rad']:+.4f} rad "
            f"deadband(real/sim)={rc['real_deadband_fraction']:.2f}/{rc['sim_deadband_fraction']:.2f}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
