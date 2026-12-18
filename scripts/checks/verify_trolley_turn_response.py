#!/usr/bin/env python3
"""Verify trolley_cart Gazebo body turn-response fidelity (command -> true body yaw rate).

Runs inside the robot-gz-sim container (headless DART, --network=none) over GZS1
(wheel_state :26550, wheel_cmd :26551, ground_truth :26595) on an open 40 x 40 m floor
with zero_slip:=false (default torque PI + 4 articulated swivel casters).

Measures and gates:
  1. In-place pivot steps (0 -> -0.52 rad/s and 0 -> +1.00 rad/s): true body yaw rate
     (world_wz_base) 2nd-order fit (wn, zeta, delay, G), overshoot %, and t90 rise time.
  2. Small-amplitude steering sine (0.15 rad/s at 2.7 rad/s while driving v = 0.90 m/s):
     true body yaw gain and phase lag at 2.7 rad/s (catches amplitude-dependent caster
     breakaway stall that large steps alone can mask).
  3. Forward step (0 -> 0.60 m/s -> 0): verifies forward motor lag (tau_motor_s) and
     standstill settling remain intact.
  4. Optional real ADSR v1 recording replay (--recordings-dir): replays real command
     sequences (e.g. *_spin_in_place, *_random_moving) at 50 Hz and fits 2nd-order
     (wn, zeta, delay, G) on Gazebo true body yaw rate vs recorded IMU gyro.
"""

from __future__ import annotations

import argparse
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

TROLLEY_WHEEL_BASE_M = 0.288
TROLLEY_WHEEL_RADIUS_M = 0.0855
CMD_TICK_DT_S = 0.02


@dataclass(frozen=True)
class SecondOrderFit:
    rms_rad_s: float
    delay_s: float
    wn_rad_s: float
    zeta: float
    gain: float


@dataclass(frozen=True)
class SineResponseMetrics:
    omega_rad_s: float
    amp_cmd_rad_s: float
    gain: float
    phase_lag_deg: float
    rms_rad_s: float
    samples: int


@dataclass(frozen=True)
class StepMetrics:
    target_rad_s: float
    steady_rad_s: float
    peak_rad_s: float
    overshoot_pct: float
    t10_s: float
    t50_s: float
    t90_s: float
    settle_residual_rad_s: float


def fit_second_order_turn(
    cmd_wz_series: Sequence[float],
    meas_wz_series: Sequence[float],
    dt_s: float = CMD_TICK_DT_S,
    max_delay_ticks: int = 8,
    substeps: int = 10,
) -> SecondOrderFit:
    """Fit a 2nd-order transfer function with pure delay to uniform-rate turn samples."""
    n = min(len(cmd_wz_series), len(meas_wz_series))
    if n < 10 or not math.isfinite(dt_s) or dt_s <= 0.0:
        return SecondOrderFit(float("nan"), float("nan"), float("nan"), float("nan"), float("nan"))
    u_arr = [float(cmd_wz_series[i]) for i in range(n)]
    y_arr = [float(meas_wz_series[i]) for i in range(n)]
    if any((not math.isfinite(v)) for v in u_arr) or any((not math.isfinite(v)) for v in y_arr):
        return SecondOrderFit(float("nan"), float("nan"), float("nan"), float("nan"), float("nan"))

    h = dt_s / float(max(1, substeps))
    best: Optional[SecondOrderFit] = None
    wn_grid = (2.5, 3.5, 5.0, 6.5, 8.0, 9.0, 10.0, 12.0, 14.0, 16.0, 20.0)
    zeta_grid = (0.25, 0.35, 0.45, 0.55, 0.70, 0.90, 1.15)
    gain_grid = (0.85, 0.95, 1.00, 1.05, 1.15)

    for d_ticks in range(0, max_delay_ticks + 1):
        for wn in wn_grid:
            wn2 = wn * wn
            for zeta in zeta_grid:
                two_z_wn = 2.0 * zeta * wn
                for gain in gain_grid:
                    x = 0.0
                    xd = 0.0
                    se = 0.0
                    for i in range(n):
                        u_in = u_arr[i - d_ticks] if i >= d_ticks else 0.0
                        for _ in range(substeps):
                            xdd = wn2 * (gain * u_in - x) - two_z_wn * xd
                            xd += xdd * h
                            x += xd * h
                        err = x - y_arr[i]
                        se += err * err
                    rms = math.sqrt(se / float(n))
                    if best is None or rms < best.rms_rad_s:
                        best = SecondOrderFit(
                            rms_rad_s=rms,
                            delay_s=d_ticks * dt_s,
                            wn_rad_s=wn,
                            zeta=zeta,
                            gain=gain,
                        )
    assert best is not None
    return best


def fit_first_order_forward(
    cmd_vx_series: Sequence[float],
    meas_vx_series: Sequence[float],
    dt_s: float = CMD_TICK_DT_S,
    max_delay_ticks: int = 5,
) -> tuple[float, float, float]:
    """Fit 1st-order forward velocity lag (rms_mps, delay_s, tau_s)."""
    n = min(len(cmd_vx_series), len(meas_vx_series))
    if n < 10 or not math.isfinite(dt_s) or dt_s <= 0.0:
        return float("nan"), float("nan"), float("nan")
    u_arr = [float(cmd_vx_series[i]) for i in range(n)]
    y_arr = [float(meas_vx_series[i]) for i in range(n)]
    if any((not math.isfinite(v)) for v in u_arr) or any((not math.isfinite(v)) for v in y_arr):
        return float("nan"), float("nan"), float("nan")

    best: Optional[tuple[float, float, float]] = None
    for d_ticks in range(0, max_delay_ticks + 1):
        for tau_s in (0.015, 0.025, 0.035, 0.040, 0.045, 0.050, 0.060, 0.080, 0.120):
            alpha = 1.0 - math.exp(-dt_s / tau_s)
            x = 0.0
            se = 0.0
            for i in range(n):
                u_in = u_arr[i - d_ticks] if i >= d_ticks else 0.0
                x += alpha * (u_in - x)
                err = x - y_arr[i]
                se += err * err
            rms = math.sqrt(se / float(n))
            if best is None or rms < best[0]:
                best = (rms, d_ticks * dt_s, tau_s)
    assert best is not None
    return best


def measure_sine_response(
    time_s_series: Sequence[float],
    meas_wz_series: Sequence[float],
    omega_rad_s: float,
    amp_cmd_rad_s: float,
    t_start_s: float,
    t_end_s: float,
) -> SineResponseMetrics:
    """Project measured body yaw rate onto sin(omega*t) and cos(omega*t) over an integer-period window."""
    if (
        not math.isfinite(omega_rad_s)
        or omega_rad_s <= 0.0
        or not math.isfinite(amp_cmd_rad_s)
        or amp_cmd_rad_s <= 0.0
    ):
        return SineResponseMetrics(omega_rad_s, amp_cmd_rad_s, float("nan"), float("nan"), float("nan"), 0)

    n = min(len(time_s_series), len(meas_wz_series))
    ts: list[float] = []
    ys: list[float] = []
    for i in range(n):
        t = float(time_s_series[i])
        y = float(meas_wz_series[i])
        if not (math.isfinite(t) and math.isfinite(y)):
            return SineResponseMetrics(omega_rad_s, amp_cmd_rad_s, float("nan"), float("nan"), float("nan"), 0)
        if t_start_s <= t <= t_end_s:
            ts.append(t)
            ys.append(y)

    if len(ts) < 20:
        return SineResponseMetrics(omega_rad_s, amp_cmd_rad_s, float("nan"), float("nan"), float("nan"), len(ts))

    # Least-squares fit y(t) = a_s * sin(w*t) + a_c * cos(w*t) + c0 so non-uniform sampling is exact.
    s_vals = [math.sin(omega_rad_s * t) for t in ts]
    c_vals = [math.cos(omega_rad_s * t) for t in ts]
    m_n = float(len(ts))
    ss = sum(s * s for s in s_vals)
    cc = sum(c * c for c in c_vals)
    sc = sum(s * c for s, c in zip(s_vals, c_vals))
    s1 = sum(s_vals)
    c1 = sum(c_vals)
    sy = sum(s * y for s, y in zip(s_vals, ys))
    cy = sum(c * y for c, y in zip(c_vals, ys))
    y1 = sum(ys)

    # Solve 3x3 normal equations via Gaussian elimination (no external dependency).
    mat = [
        [ss, sc, s1, sy],
        [sc, cc, c1, cy],
        [s1, c1, m_n, y1],
    ]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r_idx: abs(mat[r_idx][col]))
        if abs(mat[piv][col]) < 1e-12:
            return SineResponseMetrics(omega_rad_s, amp_cmd_rad_s, float("nan"), float("nan"), float("nan"), len(ts))
        mat[col], mat[piv] = mat[piv], mat[col]
        denom = mat[col][col]
        for j in range(col, 4):
            mat[col][j] /= denom
        for r_idx in range(3):
            if r_idx == col:
                continue
            factor = mat[r_idx][col]
            for j in range(col, 4):
                mat[r_idx][j] -= factor * mat[col][j]

    a_s, a_c, c0 = mat[0][3], mat[1][3], mat[2][3]
    amp_out = math.hypot(a_s, a_c)
    gain = amp_out / amp_cmd_rad_s
    # y(t) = amp_out * sin(omega*t - phase_lag) = amp_out*(sin*cos(lag) - cos*sin(lag))
    phase_lag_deg = math.degrees(math.atan2(-a_c, a_s))
    if phase_lag_deg < -180.0:
        phase_lag_deg += 360.0
    se = sum((a_s * s + a_c * c + c0 - y) ** 2 for s, c, y in zip(s_vals, c_vals, ys))
    rms = math.sqrt(se / m_n)
    return SineResponseMetrics(
        omega_rad_s=omega_rad_s,
        amp_cmd_rad_s=amp_cmd_rad_s,
        gain=gain,
        phase_lag_deg=phase_lag_deg,
        rms_rad_s=rms,
        samples=len(ts),
    )


def measure_step_metrics(
    time_s_series: Sequence[float],
    meas_wz_series: Sequence[float],
    target_rad_s: float,
    step_start_s: float,
    step_end_s: float,
    settle_end_s: float,
) -> StepMetrics:
    """Measure rise times (t10/t50/t90), peak overshoot %, steady value, and post-stop settle."""
    n = min(len(time_s_series), len(meas_wz_series))
    if n < 10 or not math.isfinite(target_rad_s) or abs(target_rad_s) < 1e-6:
        nan = float("nan")
        return StepMetrics(target_rad_s, nan, nan, nan, nan, nan, nan, nan)
    sgn = 1.0 if target_rad_s > 0.0 else -1.0
    mag = abs(target_rad_s)

    step_pts: list[tuple[float, float]] = []
    settle_pts: list[float] = []
    for i in range(n):
        t = float(time_s_series[i])
        y = float(meas_wz_series[i])
        if not (math.isfinite(t) and math.isfinite(y)):
            nan = float("nan")
            return StepMetrics(target_rad_s, nan, nan, nan, nan, nan, nan, nan)
        if step_start_s <= t <= step_end_s:
            step_pts.append((t - step_start_s, y))
        elif step_end_s + 0.65 <= t <= settle_end_s:
            settle_pts.append(abs(y))

    if len(step_pts) < 10:
        nan = float("nan")
        return StepMetrics(target_rad_s, nan, nan, nan, nan, nan, nan, nan)

    tail = [y for dt_v, y in step_pts if dt_v >= 0.70 * (step_end_s - step_start_s)]
    steady = sorted(tail)[len(tail) // 2] if tail else step_pts[-1][1]
    peak_signed = max(sgn * y for _, y in step_pts)
    peak = sgn * peak_signed
    overshoot_pct = 100.0 * (peak_signed / mag - 1.0)

    def first_crossing(frac: float) -> float:
        thresh = frac * mag
        for dt_v, y in step_pts:
            if sgn * y >= thresh:
                return dt_v
        return float("nan")

    settle_res = max(settle_pts) if settle_pts else 0.0
    return StepMetrics(
        target_rad_s=target_rad_s,
        steady_rad_s=steady,
        peak_rad_s=peak,
        overshoot_pct=overshoot_pct,
        t10_s=first_crossing(0.10),
        t50_s=first_crossing(0.50),
        t90_s=first_crossing(0.90),
        settle_residual_rad_s=settle_res,
    )


def evaluate_turn_gate(
    pivot_fit: SecondOrderFit,
    pivot_step: StepMetrics,
    sine_metrics: SineResponseMetrics,
    fwd_tau_s: float,
    replay_fits: Optional[dict[str, SecondOrderFit]] = None,
    *,
    min_wn_rad_s: float = 8.0,
    max_delay_s: float = 0.06,
    max_overshoot_pct: float = 25.0,
    max_t90_s: float = 0.25,
    sine_lag_bounds_deg: tuple[float, float] = (4.0, 32.0),
    sine_gain_bounds: tuple[float, float] = (0.85, 1.15),
    fwd_tau_bounds_s: tuple[float, float] = (0.025, 0.150),
) -> tuple[bool, list[str]]:
    """Evaluate Gate 0 pass/fail inequalities against real-robot turn & forward envelopes."""
    failures: list[str] = []

    if not (math.isfinite(pivot_fit.wn_rad_s) and math.isfinite(pivot_fit.delay_s) and math.isfinite(pivot_fit.gain)):
        failures.append("pivot_fit returned non-finite metrics")
    else:
        if pivot_fit.wn_rad_s < min_wn_rad_s:
            failures.append(f"pivot_fit wn={pivot_fit.wn_rad_s:.2f} rad/s < {min_wn_rad_s:.2f} rad/s")
        if pivot_fit.delay_s > max_delay_s:
            failures.append(f"pivot_fit delay={pivot_fit.delay_s:.3f} s > {max_delay_s:.3f} s")
        if not (0.90 <= pivot_fit.gain <= 1.10):
            failures.append(f"pivot_fit gain={pivot_fit.gain:.3f} outside [0.90, 1.10]")

    if not (math.isfinite(pivot_step.overshoot_pct) and math.isfinite(pivot_step.t90_s)):
        failures.append("pivot_step returned non-finite metrics")
    else:
        if pivot_step.overshoot_pct > max_overshoot_pct:
            failures.append(f"pivot_step overshoot={pivot_step.overshoot_pct:.1f}% > {max_overshoot_pct:.1f}%")
        if pivot_step.t90_s > max_t90_s:
            failures.append(f"pivot_step t90={pivot_step.t90_s:.3f} s > {max_t90_s:.3f} s")
        if pivot_step.settle_residual_rad_s > 0.02:
            failures.append(f"pivot_step settle_residual={pivot_step.settle_residual_rad_s:.4f} rad/s > 0.02")

    if not (math.isfinite(sine_metrics.gain) and math.isfinite(sine_metrics.phase_lag_deg)):
        failures.append("small_sine returned non-finite metrics")
    else:
        if not (sine_gain_bounds[0] <= sine_metrics.gain <= sine_gain_bounds[1]):
            failures.append(
                f"small_sine gain={sine_metrics.gain:.3f} outside [{sine_gain_bounds[0]:.2f}, {sine_gain_bounds[1]:.2f}]"
            )
        if not (sine_lag_bounds_deg[0] <= sine_metrics.phase_lag_deg <= sine_lag_bounds_deg[1]):
            failures.append(
                f"small_sine phase_lag={sine_metrics.phase_lag_deg:.1f} deg outside "
                f"[{sine_lag_bounds_deg[0]:.1f}, {sine_lag_bounds_deg[1]:.1f}] deg"
            )

    if not math.isfinite(fwd_tau_s) or not (fwd_tau_bounds_s[0] <= fwd_tau_s <= fwd_tau_bounds_s[1]):
        failures.append(
            f"fwd_step tau={fwd_tau_s:.4f} s outside [{fwd_tau_bounds_s[0]:.3f}, {fwd_tau_bounds_s[1]:.3f}] s"
        )

    if replay_fits:
        for rec_name, rfit in replay_fits.items():
            if not (math.isfinite(rfit.wn_rad_s) and math.isfinite(rfit.delay_s) and math.isfinite(rfit.gain)):
                failures.append(f"replay[{rec_name}] returned non-finite fit")
                continue
            if rfit.wn_rad_s < min_wn_rad_s:
                failures.append(f"replay[{rec_name}] wn={rfit.wn_rad_s:.2f} rad/s < {min_wn_rad_s:.2f}")
            if rfit.delay_s > max_delay_s:
                failures.append(f"replay[{rec_name}] delay={rfit.delay_s:.3f} s > {max_delay_s:.3f} s")
            if not (0.90 <= rfit.gain <= 1.10):
                failures.append(f"replay[{rec_name}] gain={rfit.gain:.3f} outside [0.90, 1.10]")

    return len(failures) == 0, failures


def load_adsr_turn_commands(rec_dir: Path, max_duration_s: float = 25.0) -> list[tuple[float, float, float, float]]:
    """Read (t_rel_s, v_cmd_mps, w_cmd_rad_s, enc_wz_rad_s) from an ADSR v1 motor recording."""
    motor_dir = rec_dir / "motor"
    if not motor_dir.is_dir():
        return []
    rows: list[tuple[float, float, float, float]] = []
    t0: Optional[float] = None
    for fpath in sorted(motor_dir.glob("*.adsr")):
        data = fpath.read_bytes()
        if len(data) < 64 or data[:4] != b"ADSR":
            continue
        off = 64
        while off + 40 <= len(data):
            plen, _crc, _seq, _hs, _hw, _fl, _res = struct.unpack_from("<IIQqqII", data, off)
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
            if t0 is None:
                t0 = t_s
            t_rel = t_s - t0
            if t_rel > max_duration_s:
                return rows
            enc_wz = (vr - vl) * TROLLEY_WHEEL_RADIUS_M / TROLLEY_WHEEL_BASE_M
            rows.append((t_rel, float(v_cmd), float(w_cmd), float(enc_wz)))
    return rows


def _open_floor_world_sdf() -> str:
    return """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="trolley_turn_gate">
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


def run_live_trolley_turn_gate(
    recordings_dir: Optional[Path] = None,
    replay_duration_s: float = 20.0,
    port_base: int = 26550,
    body_visual_xacro: str = "",
) -> dict[str, Any]:
    """Launch headless Gazebo DART trolley_cart over GZS1 and run all Gate 0 turn-response checks."""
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

    with tempfile.TemporaryDirectory(prefix="gz_trolley_turn_") as run_tmp:
        os.chmod(run_tmp, 0o700)
        run_root = Path(run_tmp)
        world_path = run_root / "trolley_turn_gate.sdf"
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
            "robot:=trolley_cart",
            "headless:=true",
            "transport_mode:=gzs1",
            "zero_slip:=false",
            f"wheel_state_port:={ws_port}",
            f"wheel_cmd_port:={wc_port}",
            f"ground_truth_port:={gt_port}",
        ]
        if body_visual_xacro:
            launch_args.append(f"body_visual_xacro:={body_visual_xacro}")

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
                        raise RuntimeError("timed out waiting for trolley_cart GZS1 streams")
                    time.sleep(0.6)
                    wh_sub.drain_all()
                    gt_sub.drain_all()

                    seq = 1

                    def drive_profile(
                        schedule: Sequence[tuple[float, float]],
                    ) -> tuple[list[float], list[float], list[float], list[float], list[float], list[float]]:
                        nonlocal seq
                        ts_s: list[float] = []
                        cmd_v_list: list[float] = []
                        cmd_w_list: list[float] = []
                        gt_vx_list: list[float] = []
                        gt_wz_list: list[float] = []
                        enc_wz_list: list[float] = []
                        last_gt: Optional[dict[str, Any]] = None
                        last_wh: Optional[dict[str, Any]] = None
                        t0_sim_ns: Optional[int] = None
                        t_next = time.monotonic()

                        for v_cmd, w_cmd in schedule:
                            wl_cmd = (v_cmd - 0.5 * TROLLEY_WHEEL_BASE_M * w_cmd) / TROLLEY_WHEEL_RADIUS_M
                            wr_cmd = (v_cmd + 0.5 * TROLLEY_WHEEL_BASE_M * w_cmd) / TROLLEY_WHEEL_RADIUS_M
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
                                    * TROLLEY_WHEEL_RADIUS_M
                                    / TROLLEY_WHEEL_BASE_M
                                )
                            ts_s.append((sim_ns - t0_sim_ns) * 1e-9)
                            cmd_v_list.append(v_cmd)
                            cmd_w_list.append(w_cmd)
                            gt_vx_list.append(base_vx_meas)
                            gt_wz_list.append(world_wz_base)
                            enc_wz_list.append(enc_wz)
                        return ts_s, cmd_v_list, cmd_w_list, gt_vx_list, gt_wz_list, enc_wz_list

                    # Phase 1a: In-place pivot step 0 -> -0.52 rad/s (2.2 s) + settle (1.0 s)
                    sched_p1a = [(0.0, 0.0)] * 15 + [(0.0, -0.52)] * 110 + [(0.0, 0.0)] * 50
                    t1a, _, cw1a, _, gw1a, ew1a = drive_profile(sched_p1a)
                    p1a_fit = fit_second_order_turn(cw1a, gw1a, dt_s=CMD_TICK_DT_S)
                    p1a_enc_fit = fit_second_order_turn(cw1a, ew1a, dt_s=CMD_TICK_DT_S)
                    p1a_step = measure_step_metrics(t1a, gw1a, -0.52, 0.30, 2.50, 3.45)

                    # Phase 1b: In-place pivot step 0 -> +1.00 rad/s (2.0 s) + settle (1.0 s)
                    sched_p1b = [(0.0, 0.0)] * 15 + [(0.0, 1.00)] * 100 + [(0.0, 0.0)] * 50
                    t1b, _, cw1b, _, gw1b, _ = drive_profile(sched_p1b)
                    p1b_fit = fit_second_order_turn(cw1b, gw1b, dt_s=CMD_TICK_DT_S)
                    p1b_step = measure_step_metrics(t1b, gw1b, 1.00, 0.30, 2.30, 3.25)

                    # Phase 2: Small-amplitude steering sine (0.15 rad/s @ 2.7 rad/s while driving 0.90 m/s)
                    omega_s = 2.7
                    amp_s = 0.15
                    period_s = 2.0 * math.pi / omega_s
                    n_warm = 75  # 1.50 s straight warmup so casters align at 0.90 m/s
                    n_sine = int(round(4.0 * period_s / CMD_TICK_DT_S))
                    sched_p2 = (
                        [(0.90, 0.0)] * n_warm
                        + [(0.90, amp_s * math.sin(omega_s * (k * CMD_TICK_DT_S))) for k in range(n_sine)]
                        + [(0.0, 0.0)] * 50
                    )
                    t2, _, _, _, gw2, _ = drive_profile(sched_p2)
                    t_sine0 = n_warm * CMD_TICK_DT_S
                    t2_rel = [t - t_sine0 for t in t2]
                    sine_m = measure_sine_response(t2_rel, gw2, omega_s, amp_s, period_s, 4.0 * period_s)

                    # Phase 3: Forward step (0 -> 0.60 m/s -> 0)
                    sched_p3 = [(0.0, 0.0)] * 15 + [(0.60, 0.0)] * 75 + [(0.0, 0.0)] * 50
                    _, cv3, _, gv3, _, _ = drive_profile(sched_p3)
                    fwd_rms, fwd_delay_s, fwd_tau_s = fit_first_order_forward(cv3, gv3, dt_s=CMD_TICK_DT_S)

                    # Phase 4 (optional): Replay real ADSR recordings (spin_in_place, random_moving)
                    replay_fits: dict[str, SecondOrderFit] = {}
                    if recordings_dir is not None and recordings_dir.is_dir():
                        for rec_dir in sorted(recordings_dir.iterdir()):
                            if not rec_dir.is_dir() or not (rec_dir / "manifest.json").is_file():
                                continue
                            lname = rec_dir.name.lower()
                            if "spin" not in lname and "random" not in lname:
                                continue
                            rows = load_adsr_turn_commands(rec_dir, max_duration_s=replay_duration_s)
                            if len(rows) < 50:
                                continue
                            sched_r = [(v_c, w_c) for _, v_c, w_c, _ in rows] + [(0.0, 0.0)] * 40
                            _, _, cwr, _, gwr, _ = drive_profile(sched_r)
                            replay_fits[rec_dir.name] = fit_second_order_turn(cwr, gwr, dt_s=CMD_TICK_DT_S)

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

    passed, failures = evaluate_turn_gate(
        pivot_fit=p1a_fit,
        pivot_step=p1a_step,
        sine_metrics=sine_m,
        fwd_tau_s=fwd_tau_s,
        replay_fits=replay_fits or None,
    )
    return {
        "pass": passed,
        "failures": failures,
        "pivot_neg_052": {
            "body_fit": asdict(p1a_fit),
            "encoder_fit": asdict(p1a_enc_fit),
            "step": asdict(p1a_step),
        },
        "pivot_pos_100": {
            "body_fit": asdict(p1b_fit),
            "step": asdict(p1b_step),
        },
        "small_sine_015_at_2p7": asdict(sine_m),
        "forward_step_060": {
            "rms_mps": fwd_rms,
            "delay_s": fwd_delay_s,
            "tau_s": fwd_tau_s,
        },
        "recording_replays": {k: asdict(v) for k, v in replay_fits.items()},
    }


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--recordings-dir", type=Path, default=None, help="Optional ADSR recordings dir for replay phase")
    ap.add_argument("--replay-duration-s", type=float, default=20.0, help="Max duration per recording replay [s]")
    ap.add_argument("--port-base", type=int, default=26550, help="GZS1 wheel_state base port (default 26550)")
    ap.add_argument("--body-visual-xacro", type=str, default="", help="Optional body_visual_xacro path")
    ap.add_argument("--json-out", type=Path, default=None, help="Optional JSON receipt output path")
    args = ap.parse_args(argv)

    receipt = run_live_trolley_turn_gate(
        recordings_dir=args.recordings_dir,
        replay_duration_s=args.replay_duration_s,
        port_base=args.port_base,
        body_visual_xacro=args.body_visual_xacro,
    )
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")

    p1a = receipt["pivot_neg_052"]
    s2 = receipt["small_sine_015_at_2p7"]
    f3 = receipt["forward_step_060"]
    print(
        f"[pivot -0.52] body wn={p1a['body_fit']['wn_rad_s']:.2f} z={p1a['body_fit']['zeta']:.2f} "
        f"delay={p1a['body_fit']['delay_s']:.3f}s G={p1a['body_fit']['gain']:.2f} "
        f"os={p1a['step']['overshoot_pct']:+.1f}% t90={p1a['step']['t90_s']:.3f}s"
    )
    print(
        f"[small sine 0.15@2.7] G={s2['gain']:.3f} lag={s2['phase_lag_deg']:.1f}deg rms={s2['rms_rad_s']:.4f}"
    )
    print(f"[forward 0.60] tau={f3['tau_s']:.3f}s delay={f3['delay_s']:.3f}s rms={f3['rms_mps']:.4f}m/s")
    for rname, rfit in receipt["recording_replays"].items():
        print(
            f"[replay {rname}] wn={rfit['wn_rad_s']:.2f} z={rfit['zeta']:.2f} "
            f"delay={rfit['delay_s']:.3f}s G={rfit['gain']:.2f} rms={rfit['rms_rad_s']:.4f}"
        )
    if receipt["failures"]:
        for fail in receipt["failures"]:
            print(f"FAIL: {fail}", file=sys.stderr)
        print("TROLLEY_TURN_RESPONSE_GATE: FAIL")
        return 1
    print("TROLLEY_TURN_RESPONSE_GATE: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
