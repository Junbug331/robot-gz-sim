#!/usr/bin/env python3
"""GPU LiDAR rolling-shutter motion distortion, thermal drift, and noise composer.

Subscribes to high-rate Gazebo GPU LiDAR sub-sweeps (bridged from <sensor type="gpu_lidar"> on OGRE2)
and stitches consecutive angular sectors across each revolution period as the robot moves, producing:
  - True ego-motion rolling-shutter distortion (rotation + translation + moving objects on GPU).
  - Realistic bounded Ornstein-Uhlenbeck thermal range-bias drift, distance-dependent extra noise,
    heavy-tail range outliers, edge-veiling ghosts, and contiguous burst dropouts.
  - Exact per-beam timestamps (ROS 2 sensor_msgs/LaserScan time_increment + scan_time, and GZS1
    GZ_LIDAR_SCAN beam_time_offset_us + synchronized CLOCK_MONOTONIC scan_start_ns / scan_end_ns)
    so downstream motion deskewing flattens walls back to sub-centimeter residual.
  - Reusable 3D multi-ring PointCloud2 azimuth sector stitcher for 3D spinning GPU LiDARs.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import os
import struct
import sys
import time
from typing import Iterable, Optional, Sequence

import numpy as np

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from gpu_lidar_realism import (
    AsyncJsonlWriter,
    GpuLidarGhostTracker,
    LidarGhostCommand,
    Pose2D,
    PoseHistory2D,
    apply_edge_stray_pass,
    apply_multipath_behind_pass,
    compute_jittered_period_ns,
    compute_physical_intensities,
    derive_sub_seed,
    evaluate_beam_bearing_bias_rad,
    parse_beam_bearing_bias_knots,
    parse_lidar_ghost_command,
    reproject_sector_beams_se2,
    sample_raw_with_jitter,
)
from gzs1_wire import encode_lidar_scan, mono_ns

_K_ROTOR_SEED_SALT = 0x524F544F


@dataclass
class ComposerConfig:
    sensor_id: int = 0
    frame_id: str = "lidar_0_link"
    num_beams: int = 811
    fov_min_deg: float = -45.0
    fov_max_deg: float = 225.0
    scan_rate_hz: float = 15.0
    sweep_direction: int = 1
    upside_down: bool = False
    min_range_m: float = 0.05
    max_range_m: float = 25.0
    sub_sweeps_per_rev: int = 10
    sim_view_deg: Optional[tuple[float, float]] = None
    mount_x_m: float = 0.0
    mount_y_m: float = 0.0
    mount_yaw_rad: float = 0.0
    range_noise_std_m: float = 0.003
    range_bias_m: float = 0.0
    range_sweep_jitter_std_m: float = 0.0
    range_bias_rw_std: float = 0.0005
    range_bias_corr_time_s: float = 120.0
    range_noise_per_m: float = 0.0004
    heavy_tail_prob: float = 0.005
    heavy_tail_std_m: float = 0.012
    edge_veiling_prob: float = 0.0
    edge_jump_m: float = 0.25
    edge_stray_prob: float = 0.0
    edge_stray_jump_m: float = 0.25
    edge_stray_offset_min_m: float = 0.13
    edge_stray_offset_max_m: float = 0.45
    multipath_behind_prob: float = 0.0
    multipath_behind_min_m: float = 0.60
    multipath_behind_max_m: float = 2.60
    multipath_intensity_scale: float = 0.72
    burst_dropout_prob: float = 0.001
    burst_dropout_max_len: int = 4
    dropout_prob: float = 0.0
    baseline_dropout_prob: float = 0.0
    grazing_noise_scale_m: float = 0.0
    grazing_grad_threshold: float = 0.04
    grazing_dropout_prob: float = 0.0
    stray_clutter_prob: float = 0.0
    stray_clutter_min_range_m: float = 0.25
    stray_clutter_max_range_m: float = 4.0
    beam_angle_jitter_rad: float = 0.0
    bearing_scale_error: float = 0.0
    beam_bearing_bias_deg: str = ""
    period_jitter_std_s: float = 0.0
    normal_intensity: float = 200.0
    physical_intensity_scaling: bool = False
    intensity_cos_floor: float = 0.15
    intensity_range_atten_k: float = 0.04
    low_remission_dropout_prob: float = 0.0
    low_remission_max_range_m: float = 0.0
    low_remission_intensity: float = 40.0
    scan_phase_offset_ns: int = 0
    lone_ghost_rate_per_scan: float = 0.0
    lone_ghost_min_range_m: float = 0.25
    lone_ghost_max_range_m: float = 4.0
    lone_ghost_min_bearing_deg: float = -180.0
    lone_ghost_max_bearing_deg: float = 180.0
    lone_ghost_min_sweeps: int = 1
    lone_ghost_max_sweeps: int = 2
    lone_ghost_open_clearance_m: float = 0.30
    lone_ghost_intensity: float = 46500.0
    lone_ghost_world_anchored: bool = True
    ghost_log_path: str = ""
    seed: int = 1398228304


@dataclass
class ComposedScan:
    sensor_id: int
    frame_id: str
    sim_start_ns: int
    sim_end_ns: int
    angle_min_rad: float
    angle_increment_rad: float
    sweep_direction: int
    range_min_m: float
    range_max_m: float
    scan_period_s: float
    ranges_m: np.ndarray        # float32[N], 0.0 for invalid/dropout
    intensities: np.ndarray     # float32[N]
    offsets_us: np.ndarray      # int32[N], monotonic us from sim_start_ns
    active_range_bias_m: float  # current OU thermal bias [m]


def build_ros_laserscan_fields(composed: ComposedScan, upside_down: bool) -> dict:
    """Build REP-117 ROS 2 sensor_msgs/LaserScan fields with ascending physical bearings when upside_down."""
    dur_ns = max(0, composed.sim_end_ns - composed.sim_start_ns)
    n = int(composed.ranges_m.size)
    time_inc_s = (dur_ns * 1e-9 / float(n - 1)) if n > 1 else 0.0
    signed_step = float(composed.sweep_direction) * float(composed.angle_increment_rad)
    reverse_beams = False
    if upside_down:
        phys_step = -signed_step
        abs_inc = abs(float(composed.angle_increment_rad))
        if phys_step < 0.0:
            dev_end = float(composed.angle_min_rad) + float(max(0, n - 1)) * signed_step
            angle_min = -dev_end
            angle_inc = abs_inc
            angle_max = -float(composed.angle_min_rad)
            reverse_beams = True
        else:
            angle_min = -float(composed.angle_min_rad)
            angle_inc = abs_inc
            angle_max = angle_min + float(max(0, n - 1)) * abs_inc
    else:
        angle_min = float(composed.angle_min_rad)
        angle_inc = signed_step
        angle_max = angle_min + float(max(0, n - 1)) * signed_step

    ros_ranges = np.where(composed.ranges_m > 0.0, composed.ranges_m, np.inf).astype(np.float32)
    ros_intensities = composed.intensities
    if reverse_beams:
        ros_ranges = ros_ranges[::-1]
        ros_intensities = ros_intensities[::-1]

    return {
        "angle_min": float(angle_min),
        "angle_max": float(angle_max),
        "angle_increment": float(angle_inc),
        "time_increment": float(time_inc_s),
        "scan_time": float(composed.scan_period_s),
        "range_min": float(composed.range_min_m),
        "range_max": float(composed.range_max_m),
        "ranges": ros_ranges.tolist(),
        "intensities": ros_intensities.tolist(),
    }


def sanitize_sim_rate(rate: float, min_rate: float = 0.3, max_rate: float = 1.2) -> float:
    if not math.isfinite(rate) or rate <= 0.0:
        return 1.0
    clamped = max(min_rate, min(max_rate, rate))
    return 1.0 if abs(clamped - 1.0) <= 1e-9 else clamped


def scale_scan_duration_ns_for_host_clock(sim_dur_ns: int, rate: float) -> int:
    if sim_dur_ns <= 0:
        return 0
    r = sanitize_sim_rate(rate)
    if r == 1.0:
        return int(sim_dur_ns)
    return int(round(float(sim_dur_ns) / r))


def scale_beam_offsets_us_for_host_clock(offsets_us: np.ndarray, rate: float) -> np.ndarray:
    r = sanitize_sim_rate(rate)
    if r == 1.0:
        return offsets_us
    return np.rint(offsets_us.astype(np.float64) / r).astype(np.int32)


class SimRateEstimator:
    """Sliding-window d_sim / d_host estimator matching policy SimRateScaler.h."""

    def __init__(
        self,
        window_ns: int = 100_000_000,
        min_span_ns: int = 20_000_000,
        min_rate: float = 0.3,
        max_rate: float = 1.2,
    ) -> None:
        self._window_ns = max(1, int(window_ns))
        self._min_span_ns = max(1, int(min_span_ns))
        self._min_rate = float(min_rate)
        self._max_rate = float(max_rate)
        self._window: deque[tuple[int, int]] = deque()
        self._has_last = False
        self._last_sim_ns = 0
        self._last_host_ns = 0
        self._rate = 1.0

    @property
    def rate(self) -> float:
        return self._rate

    def reset(self) -> None:
        self._window.clear()
        self._has_last = False
        self._last_sim_ns = 0
        self._last_host_ns = 0
        self._rate = 1.0

    def update(self, sim_ns: int, host_ns: int) -> float:
        if sim_ns < 0 or host_ns <= 0:
            return self._rate
        if not self._has_last:
            self._has_last = True
            self._last_sim_ns = sim_ns
            self._last_host_ns = host_ns
            self._window.append((sim_ns, host_ns))
            return self._rate
        if host_ns <= self._last_host_ns:
            return self._rate
        if sim_ns <= self._last_sim_ns:
            self._window.clear()
            self._last_sim_ns = sim_ns
            self._last_host_ns = host_ns
            self._window.append((sim_ns, host_ns))
            return self._rate
        self._last_sim_ns = sim_ns
        self._last_host_ns = host_ns
        self._window.append((sim_ns, host_ns))
        cutoff = host_ns - self._window_ns
        while len(self._window) >= 2 and self._window[1][1] <= cutoff:
            self._window.popleft()
        d_host = host_ns - self._window[0][1]
        d_sim = sim_ns - self._window[0][0]
        if d_host >= self._min_span_ns and d_sim > 0:
            self._rate = sanitize_sim_rate(float(d_sim) / float(d_host), self._min_rate, self._max_rate)
        return self._rate


def compute_midpoint_sectors(num_beams: int, num_captures: int) -> list[tuple[int, int]]:
    """Partition [0, num_beams) into num_captures midpoint-aligned contiguous sectors.

    Sector 0 is centered at beam 0, interior sector m is centered at m*(N-1)/(K-1), and
    sector K-1 is centered at beam N-1 so linear time_increment deskewing has zero phase bias.
    """
    n = int(num_beams)
    k = max(1, int(num_captures))
    if k == 1 or n <= 1:
        return [(0, n)]
    bounds = [0]
    for m in range(1, k):
        cut = int(round((m - 0.5) * (n - 1) / float(k - 1)))
        cut = max(bounds[-1], min(n, cut))
        bounds.append(cut)
    bounds.append(n)
    return [(bounds[m], bounds[m + 1]) for m in range(k)]


def step_ou_bias(current_bias_m: float, rw_std: float, corr_time_s: float, dt_s: float, z: float) -> float:
    """Advance bounded Ornstein-Uhlenbeck thermal range bias drift over dt_s."""
    if rw_std <= 0.0 or dt_s <= 0.0:
        return current_bias_m
    if corr_time_s > 0.0:
        decay = math.exp(-dt_s / corr_time_s)
        step_std = rw_std * math.sqrt(max(0.0, 0.5 * corr_time_s * (1.0 - decay * decay)))
        return current_bias_m * decay + step_std * z
    return current_bias_m + rw_std * math.sqrt(dt_s) * z


def _beam_in_view(bearing_rad: float, sim_view_deg: Optional[tuple[float, float]]) -> bool:
    if sim_view_deg is None:
        return True
    v0, v1 = sim_view_deg
    raw_span = v1 - v0
    if raw_span >= 360.0 - 1e-9:
        return True
    deg = math.degrees(bearing_rad)
    span = raw_span % 360.0
    rel = (deg - v0) % 360.0
    return rel <= span + 1e-9


def _despike_gpu_seam_glitches(raw_arr: np.ndarray, jump_m: float = 0.08, smooth_m: float = 0.05) -> np.ndarray:
    """Suppress isolated 1-pixel OGRE2 cube-face boundary depth spikes in raw GpuLidarSensor scans.

    OGRE2 GpuRays renders wide FOVs (>= 90 deg) across stitched cube faces; single beams landing
    exactly on a face seam (e.g. indices 270, 540, 810 on an 811-beam 270 deg scan) can sample an
    adjacent border texel. A single-beam glitch on an otherwise smooth surface is replaced by its
    interpolated neighbors before realistic noise, heavy-tail, and edge-veiling passes run.
    """
    n = raw_arr.size
    if n < 3:
        return raw_arr
    out = raw_arr.copy()
    left = raw_arr[:-2]
    mid = raw_arr[1:-1]
    right = raw_arr[2:]
    finite_all = np.isfinite(left) & np.isfinite(mid) & np.isfinite(right)
    smooth = finite_all & (np.abs(left - right) < smooth_m)
    interp = 0.5 * (left + right)
    glitch = smooth & (np.abs(mid - interp) > jump_m)
    if np.any(glitch):
        out[1:-1] = np.where(glitch, interp, mid)
    # Check first and last edge texels against their two interior neighbors.
    if np.isfinite(out[0]) and np.isfinite(out[1]) and np.isfinite(out[2]):
        if abs(float(out[1] - out[2])) < smooth_m and abs(float(out[0] - out[1])) > jump_m:
            out[0] = out[1]
    if np.isfinite(out[-1]) and np.isfinite(out[-2]) and np.isfinite(out[-3]):
        if abs(float(out[-2] - out[-3])) < smooth_m and abs(float(out[-1] - out[-2])) > jump_m:
            out[-1] = out[-2]
    return out


def _despike_gpu_seam_glitches_sector(
    raw_arr: np.ndarray,
    sector_lookup: np.ndarray,
    full_circle: bool,
    jump_m: float = 0.08,
    smooth_m: float = 0.05,
    pad: int = 4,
) -> np.ndarray:
    """Despike only the active sector slice of raw_arr (with a small neighbor margin for reprojection/jitter).

    Uses copy-on-write so glitch-free sub-sweeps avoid allocating a full-scan copy.
    """
    n = raw_arr.size
    if n < 3 or sector_lookup.size == 0:
        return raw_arr

    j_min = int(sector_lookup.min())
    j_max = int(sector_lookup.max())
    if full_circle and (j_max - j_min) > (n // 2):
        # Active sector straddles the 0 / n-1 wrap boundary: despike both boundary arcs.
        hi_part = sector_lookup[sector_lookup >= (n // 2)]
        lo_part = sector_lookup[sector_lookup < (n // 2)]
        arcs: list[tuple[int, int]] = []
        if lo_part.size > 0:
            arcs.append((0, min(n - 1, int(lo_part.max()) + pad)))
        if hi_part.size > 0:
            arcs.append((max(0, int(hi_part.min()) - pad), n - 1))
    else:
        arcs = [(max(0, j_min - pad), min(n - 1, j_max + pad))]

    out: Optional[np.ndarray] = None
    for a, b in arcs:
        lo = max(1, a)
        hi = min(n - 2, b)
        if hi >= lo:
            left = raw_arr[lo - 1 : hi]
            mid = raw_arr[lo : hi + 1]
            right = raw_arr[lo + 1 : hi + 2]
            finite_all = np.isfinite(left) & np.isfinite(mid) & np.isfinite(right)
            smooth = finite_all & (np.abs(left - right) < smooth_m)
            interp = 0.5 * (left + right)
            glitch = smooth & (np.abs(mid - interp) > jump_m)
            if np.any(glitch):
                if out is None:
                    out = raw_arr.copy()
                out[lo : hi + 1] = np.where(glitch, interp, mid)
        if a == 0:
            arr_ref = out if out is not None else raw_arr
            if np.isfinite(arr_ref[0]) and np.isfinite(arr_ref[1]) and np.isfinite(arr_ref[2]):
                if abs(float(arr_ref[1] - arr_ref[2])) < smooth_m and abs(float(arr_ref[0] - arr_ref[1])) > jump_m:
                    if out is None:
                        out = raw_arr.copy()
                    out[0] = out[1]
        if b == n - 1:
            arr_ref = out if out is not None else raw_arr
            if np.isfinite(arr_ref[-1]) and np.isfinite(arr_ref[-2]) and np.isfinite(arr_ref[-3]):
                if abs(float(arr_ref[-2] - arr_ref[-3])) < smooth_m and abs(float(arr_ref[-1] - arr_ref[-2])) > jump_m:
                    if out is None:
                        out = raw_arr.copy()
                    out[-1] = out[-2]
    return out if out is not None else raw_arr


class RollingShutterLidarComposer:
    """Stateful rolling-shutter sector stitcher + thermal drift & artifact model."""

    def __init__(self, cfg: ComposerConfig) -> None:
        self.cfg = cfg
        self.rng = np.random.default_rng(int(cfg.seed) & 0xFFFFFFFF)
        self._rotor_rng = np.random.default_rng(derive_sub_seed(int(cfg.seed), _K_ROTOR_SEED_SALT))
        fov_span_deg = cfg.fov_max_deg - cfg.fov_min_deg
        fov_span_rad = math.radians(fov_span_deg)
        self.full_circle = abs(fov_span_deg) >= 359.5
        self.sweep_dir = -1 if cfg.sweep_direction < 0 else 1
        self.angle_min_rad = math.radians(cfg.fov_min_deg if self.sweep_dir > 0 else cfg.fov_max_deg)
        denom = cfg.num_beams if self.full_circle else max(1, cfg.num_beams - 1)
        self.angle_inc_rad = abs(fov_span_rad) / float(denom)
        self.scan_period_s = 1.0 / max(0.5, float(cfg.scan_rate_hz))
        self._nominal_period_ns = int(round(self.scan_period_s * 1e9))
        self._active_frac = 1.0 if self.full_circle else max(0.05, min(1.0, abs(fov_span_deg) / 360.0))
        self._current_period_ns = self._nominal_period_ns
        self._current_span_ns = self._compute_span_ns(self._current_period_ns)

        sub_per_rev = max(1, int(cfg.sub_sweeps_per_rev))
        if sub_per_rev == 1:
            self.active_captures = 1
            self.dead_skips = 0
            self.overlap_boundary = False
        elif self.full_circle:
            # Overlap the revolution boundary sample so span covers the full revolution period.
            self.active_captures = sub_per_rev + 1
            self.dead_skips = 0
            self.overlap_boundary = True
        else:
            active_intervals = max(1, int(round(sub_per_rev * self._active_frac)))
            self.active_captures = active_intervals + 1
            self.dead_skips = max(0, sub_per_rev - self.active_captures)
            self.overlap_boundary = False

        self.sectors = compute_midpoint_sectors(cfg.num_beams, self.active_captures)

        # Precompute device bearings (plus optional opt-in bearing non-uniformity distortion) and sim_view mask.
        self._bearing_bias_knots = parse_beam_bearing_bias_knots(cfg.beam_bearing_bias_deg)
        idx = np.arange(cfg.num_beams, dtype=np.float64)
        dev_bearings = self.angle_min_rad + idx * float(self.sweep_dir) * self.angle_inc_rad
        if cfg.bearing_scale_error != 0.0 or self._bearing_bias_knots[0].size > 0:
            distorted_dev = dev_bearings + evaluate_beam_bearing_bias_rad(
                dev_bearings, self.angle_min_rad, cfg.bearing_scale_error, self._bearing_bias_knots
            )
            self.phys_bearings = -distorted_dev if cfg.upside_down else distorted_dev
        else:
            self.phys_bearings = -dev_bearings if cfg.upside_down else dev_bearings
        self.in_view_mask = np.array(
            [_beam_in_view(float(b), cfg.sim_view_deg) for b in self.phys_bearings],
            dtype=bool,
        )

        # Cached mapping from raw GPU LaserScan geometry -> device beam index.
        self._cached_raw_key: Optional[tuple[int, float, float]] = None
        self._phys_lookup: Optional[np.ndarray] = None

        # Causal pose history (world_T_lidar = world_T_base * base_T_lidar) & ghost tracker.
        self.pose_history = PoseHistory2D(cfg.mount_x_m, cfg.mount_y_m, cfg.mount_yaw_rad)
        self.ghost_tracker = GpuLidarGhostTracker(
            num_beams=cfg.num_beams,
            angle_min_rad=self.angle_min_rad,
            angle_inc_rad=self.angle_inc_rad,
            sweep_dir=self.sweep_dir,
            upside_down=cfg.upside_down,
            min_range_m=cfg.min_range_m,
            max_range_m=cfg.max_range_m,
            in_view_mask=self.in_view_mask,
            seed=cfg.seed,
        )
        self._pending_ghost_cmds: list[LidarGhostCommand] = []
        self._ghost_writer: Optional[AsyncJsonlWriter] = (
            AsyncJsonlWriter(cfg.ghost_log_path) if cfg.ghost_log_path else None
        )
        self._scan_seq = 0

        # Active accumulation state.
        self._ranges = np.zeros(cfg.num_beams, dtype=np.float32)
        self._intensities = np.zeros(cfg.num_beams, dtype=np.float32)
        self._offsets_us = np.zeros(cfg.num_beams, dtype=np.int32)
        self._capture_idx = 0
        phase_ns = max(0, int(cfg.scan_phase_offset_ns))
        if phase_ns > 0 and sub_per_rev > 1:
            sub_period_ns = float(self._nominal_period_ns) / float(sub_per_rev)
            self._skip_rem = int(round(float(phase_ns) / max(1.0, sub_period_ns))) % sub_per_rev
        else:
            self._skip_rem = 0
        self._scan_start_ns = 0
        self._last_sim_ns = -1
        self._last_published_end_ns = -1
        self._used_continuous_reproj = False

        # Thermal range bias state & fault overrides.
        self.active_range_bias_m = 0.0
        self.fault_dropout_override = -1.0
        self.fault_silence = False
        self.fault_expire_sim_ns = 0
        self._pending_fault_dur_ns = 0

    def _compute_span_ns(self, rev_period_ns: int) -> int:
        n = self.cfg.num_beams
        if n <= 1 or rev_period_ns <= 0:
            return 0
        if self.full_circle:
            return int(round(float(n - 1) * float(rev_period_ns) / float(n)))
        return max(1000, int(round(float(rev_period_ns) * self._active_frac)))

    def _arm_next_revolution_timing(self) -> None:
        if self.cfg.period_jitter_std_s > 0.0:
            z = float(self._rotor_rng.standard_normal())
            self._current_period_ns = compute_jittered_period_ns(
                self._nominal_period_ns, self.cfg.period_jitter_std_s, z
            )
        else:
            self._current_period_ns = self._nominal_period_ns
        self._current_span_ns = self._compute_span_ns(self._current_period_ns)

    def close(self) -> None:
        if self._ghost_writer is not None:
            self._ghost_writer.close()
            self._ghost_writer = None

    def reset(self) -> None:
        self._capture_idx = 0
        self._skip_rem = 0
        self._scan_start_ns = 0
        self._last_sim_ns = -1
        self._last_published_end_ns = -1
        self._used_continuous_reproj = False
        self.active_range_bias_m = 0.0
        self.fault_dropout_override = -1.0
        self.fault_silence = False
        self.fault_expire_sim_ns = 0
        self._pending_fault_dur_ns = 0
        self._current_period_ns = self._nominal_period_ns
        self._current_span_ns = self._compute_span_ns(self._current_period_ns)
        self.pose_history.reset()
        self.ghost_tracker.reset()
        self._pending_ghost_cmds.clear()
        self._ranges.fill(0.0)
        self._intensities.fill(0.0)
        self._offsets_us.fill(0)

    def ingest_pose(
        self,
        sim_ns: int,
        world_t_base_x_m: float,
        world_t_base_y_m: float,
        world_yaw_base_rad: float,
        base_vx_mps: float = 0.0,
        base_vy_mps: float = 0.0,
        base_wz_rad_s: float = 0.0,
    ) -> None:
        self.pose_history.ingest_base_pose(
            sim_ns,
            world_t_base_x_m,
            world_t_base_y_m,
            world_yaw_base_rad,
            base_vx_mps,
            base_vy_mps,
            base_wz_rad_s,
        )

    def enqueue_ghost_command(self, payload: str) -> bool:
        cmd, _ = parse_lidar_ghost_command(payload)
        if cmd is None:
            return False
        if cmd.target_sensor_id >= 0 and cmd.target_sensor_id != self.cfg.sensor_id:
            return True
        self._pending_ghost_cmds.append(cmd)
        return True

    def apply_fault_command(self, payload: str, sim_ns: int = 0) -> bool:
        parts = payload.strip().split()
        if len(parts) < 4:
            return False
        try:
            target_id = int(parts[0])
            dropout = float(parts[1])
            silence = int(parts[2]) != 0
            dur_s = float(parts[3])
        except ValueError:
            return False
        if not (math.isfinite(dropout) and math.isfinite(dur_s) and dur_s >= 0.0):
            return False
        if target_id >= 0 and target_id != self.cfg.sensor_id:
            return True
        self.fault_dropout_override = dropout
        self.fault_silence = silence
        if dur_s > 0.0:
            dur_ns = int(round(dur_s * 1e9))
            if sim_ns > 0:
                self.fault_expire_sim_ns = sim_ns + dur_ns
                self._pending_fault_dur_ns = 0
            else:
                self.fault_expire_sim_ns = 0
                self._pending_fault_dur_ns = dur_ns
        else:
            self.fault_expire_sim_ns = 0
            self._pending_fault_dur_ns = 0
        return True

    def _ensure_lookup(self, raw_len: int, raw_angle_min: float, raw_angle_inc: float) -> np.ndarray:
        key = (raw_len, round(raw_angle_min, 7), round(raw_angle_inc, 9))
        if self._cached_raw_key == key and self._phys_lookup is not None:
            return self._phys_lookup
        if raw_len <= 1 or abs(raw_angle_inc) < 1e-12:
            lookup = np.zeros(self.cfg.num_beams, dtype=np.int32)
        else:
            rel = self.phys_bearings - raw_angle_min
            if self.full_circle:
                rel = np.mod(rel, 2.0 * math.pi)
            j = np.rint(rel / raw_angle_inc).astype(np.int32)
            if self.full_circle:
                j = np.mod(j, raw_len)
            else:
                j = np.clip(j, 0, raw_len - 1)
            lookup = j
        self._cached_raw_key = key
        self._phys_lookup = lookup
        return lookup

    def _post_process_scan(
        self, ranges: np.ndarray, active_dropout: float, record_edge_veiling: bool = False
    ) -> tuple[np.ndarray, np.ndarray, list[tuple[int, float, float]]]:
        cfg = self.cfg
        out = ranges.astype(np.float64, copy=True)
        edge_veiling_hits: list[tuple[int, float, float]] = []

        # Advance slow thermal range-bias drift once per revolution.
        if cfg.range_bias_rw_std > 0.0:
            self.active_range_bias_m = step_ou_bias(
                self.active_range_bias_m,
                cfg.range_bias_rw_std,
                cfg.range_bias_corr_time_s,
                self.scan_period_s,
                float(self.rng.standard_normal()),
            )

        valid = np.isfinite(out) & (out >= cfg.min_range_m) & (out <= cfg.max_range_m) & self.in_view_mask
        out[~valid] = 0.0

        # Apply static + dynamic thermal range bias + shared per-sweep jitter and distance-proportional extra noise.
        sweep_jitter = (
            float(self.rng.standard_normal()) * cfg.range_sweep_jitter_std_m
            if cfg.range_sweep_jitter_std_m > 0.0
            else 0.0
        )
        total_bias = cfg.range_bias_m + self.active_range_bias_m + sweep_jitter
        if valid.any():
            if total_bias != 0.0:
                out[valid] += total_bias
            if cfg.range_noise_per_m > 0.0:
                sigma_extra = cfg.range_noise_per_m * out[valid]
                out[valid] += self.rng.standard_normal(int(valid.sum())) * sigma_extra
            bad = valid & ((out < cfg.min_range_m) | (out > cfg.max_range_m) | (~np.isfinite(out)))
            out[bad] = 0.0
            valid &= ~bad

        # Uniform beam dropout (nominal or fault-injected) + realism baseline dropout pass.
        if active_dropout > 0.0 and valid.any():
            drop = valid & (self.rng.random(out.size) < active_dropout)
            out[drop] = 0.0
            valid &= ~drop
        if cfg.baseline_dropout_prob > 0.0 and valid.any():
            bdrop = valid & (self.rng.random(out.size) < cfg.baseline_dropout_prob)
            out[bdrop] = 0.0
            valid &= ~bdrop

        # Edge-veiling mixed pixels at sharp depth jumps.
        if cfg.edge_veiling_prob > 0.0 and out.size >= 2:
            orig = out.copy()
            n_b = orig.size
            valid_e = orig > 0.0
            far_l = np.zeros(n_b, dtype=np.float64)
            far_r = np.zeros(n_b, dtype=np.float64)
            cond_l = valid_e[1:] & valid_e[:-1] & ((orig[:-1] - orig[1:]) >= cfg.edge_jump_m)
            far_l[1:] = np.where(cond_l, orig[:-1], 0.0)
            cond_r = valid_e[:-1] & valid_e[1:] & ((orig[1:] - orig[:-1]) >= cfg.edge_jump_m)
            far_r[:-1] = np.where(cond_r, orig[1:], 0.0)
            best_far = np.maximum(far_l, far_r)
            cand_idx = np.nonzero(best_far > 0.0)[0]
            if cand_idx.size > 0:
                hit_idx = cand_idx[self.rng.random(cand_idx.size) < cfg.edge_veiling_prob]
                if hit_idx.size > 0:
                    fracs = 0.15 + 0.55 * self.rng.random(hit_idx.size)
                    r_hit = orig[hit_idx]
                    mixed = r_hit + fracs * (best_far[hit_idx] - r_hit)
                    ok = (mixed >= cfg.min_range_m) & (mixed <= cfg.max_range_m)
                    ok_idx = hit_idx[ok]
                    ok_mixed = mixed[ok]
                    out[ok_idx] = ok_mixed
                    if record_edge_veiling and ok_idx.size > 0:
                        ok_orig = r_hit[ok]
                        for bi, ro, rm in zip(ok_idx.tolist(), ok_orig.tolist(), ok_mixed.tolist()):
                            edge_veiling_hits.append((bi, float(ro), float(rm)))

        # Near-edge stray perturbations (caster / thin-post speckles, matching applyEdgeStrayPass).
        if cfg.edge_stray_prob > 0.0 and out.size >= 2:
            apply_edge_stray_pass(
                out,
                cfg.min_range_m,
                cfg.max_range_m,
                cfg.edge_stray_prob,
                cfg.edge_stray_jump_m,
                cfg.edge_stray_offset_min_m,
                cfg.edge_stray_offset_max_m,
                self.rng,
            )

        # Grazing-angle incidence scatter & dropout (matching SweptLidarNoiseModel::applyGrazingAndClutterPass).
        if (cfg.grazing_noise_scale_m > 0.0 or cfg.grazing_dropout_prob > 0.0) and out.size >= 2:
            dtheta = max(abs(self.angle_inc_rad), 1e-9)
            orig = out.copy()
            valid_g = orig > 0.0
            dr_left = np.full(out.size, np.inf, dtype=np.float64)
            dr_right = np.full(out.size, np.inf, dtype=np.float64)
            dl = np.abs(orig[1:] - orig[:-1])
            ok_pair = valid_g[1:] & valid_g[:-1] & (dl < cfg.edge_jump_m)
            dr_left[1:] = np.where(ok_pair, dl, np.inf)
            dr_right[:-1] = np.where(ok_pair, dl, np.inf)
            best_dr = np.minimum(dr_left, dr_right)
            has_nb = valid_g & np.isfinite(best_dr)
            tan_inc = np.zeros(out.size, dtype=np.float64)
            tan_inc[has_nb] = best_dr[has_nb] / np.maximum(orig[has_nb] * dtheta, 1e-4)
            excess = np.clip(tan_inc - cfg.grazing_grad_threshold, 0.0, 10.0)
            trig = has_nb & (excess > 0.0)
            if np.any(trig):
                if cfg.grazing_dropout_prob > 0.0:
                    drop_p = np.clip(cfg.grazing_dropout_prob * np.minimum(1.0, excess * 0.5), 0.0, 1.0)
                    g_drop = trig & (self.rng.random(out.size) < drop_p)
                    out[g_drop] = 0.0
                    trig &= ~g_drop
                if cfg.grazing_noise_scale_m > 0.0 and np.any(trig):
                    idx_t = np.nonzero(trig)[0]
                    noisy = out[idx_t] + cfg.grazing_noise_scale_m * excess[idx_t] * self.rng.standard_normal(idx_t.size)
                    keep = np.isfinite(noisy) & (noisy >= cfg.min_range_m) & (noisy <= cfg.max_range_m)
                    out[idx_t] = np.where(keep, noisy, 0.0)

        # Optional stray near-field clutter / dust / multipath hits.
        if cfg.stray_clutter_prob > 0.0:
            c_lo = max(cfg.min_range_m, cfg.stray_clutter_min_range_m)
            c_hi = min(cfg.max_range_m, cfg.stray_clutter_max_range_m)
            if c_hi > c_lo:
                c_mask = self.rng.random(out.size) < cfg.stray_clutter_prob
                if np.any(c_mask):
                    c_idx = np.nonzero(c_mask)[0]
                    c_r = self.rng.uniform(c_lo, c_hi, size=c_idx.size)
                    take = (out[c_idx] <= 0.0) | (c_r < out[c_idx])
                    out[c_idx] = np.where(take, c_r, out[c_idx])

        # Heavy-tail range outliers and contiguous burst dropouts (SICK TiM571 class).
        if cfg.burst_dropout_prob > 0.0 or (cfg.heavy_tail_prob > 0.0 and cfg.heavy_tail_std_m > 0.0):
            valid_bh = out > 0.0
            if cfg.burst_dropout_prob > 0.0 and valid_bh.any():
                max_len = max(1, int(cfg.burst_dropout_max_len))
                burst_starts = np.nonzero(valid_bh & (self.rng.random(out.size) < cfg.burst_dropout_prob))[0]
                if burst_starts.size > 0:
                    blens = self.rng.integers(1, max_len + 1, size=burst_starts.size)
                    cur_end = -1
                    for start, blen in zip(burst_starts.tolist(), blens.tolist()):
                        if start < cur_end:
                            continue
                        end = min(out.size, start + blen)
                        out[start:end] = 0.0
                        valid_bh[start:end] = False
                        cur_end = end
            if cfg.heavy_tail_prob > 0.0 and cfg.heavy_tail_std_m > 0.0 and valid_bh.any():
                ht_idx = np.nonzero(valid_bh & (self.rng.random(out.size) < cfg.heavy_tail_prob))[0]
                if ht_idx.size > 0:
                    r_ht = out[ht_idx]
                    s0 = cfg.range_noise_std_m
                    s1 = cfg.range_noise_per_m * r_ht
                    base_var = s0 * s0 + s1 * s1
                    ht_var = cfg.heavy_tail_std_m * cfg.heavy_tail_std_m
                    extra_var = ht_var - base_var
                    extra_std = np.where(extra_var > 0.0, np.sqrt(np.maximum(extra_var, 0.0)), cfg.heavy_tail_std_m)
                    pert = r_ht + extra_std * self.rng.standard_normal(ht_idx.size)
                    keep = (pert >= cfg.min_range_m) & (pert <= cfg.max_range_m)
                    out[ht_idx] = np.where(keep, pert, 0.0)

        out_f32 = out.astype(np.float32)
        intens = compute_physical_intensities(
            out_f32,
            self.angle_inc_rad,
            cfg.edge_jump_m,
            cfg.normal_intensity,
            cfg.physical_intensity_scaling,
            cfg.intensity_cos_floor,
            cfg.intensity_range_atten_k,
        )
        if cfg.multipath_behind_prob > 0.0:
            apply_multipath_behind_pass(
                out_f32,
                intens,
                cfg.min_range_m,
                cfg.max_range_m,
                cfg.multipath_behind_prob,
                cfg.multipath_behind_min_m,
                cfg.multipath_behind_max_m,
                cfg.multipath_intensity_scale,
                cfg.normal_intensity,
                self.rng,
            )
        return out_f32, intens, edge_veiling_hits

    def _fill_sector(
        self,
        sector_idx: int,
        sim_ns: int,
        raw_arr: np.ndarray,
        raw_angle_min: float,
        raw_angle_inc: float,
        lookup: np.ndarray,
    ) -> None:
        i0, i1 = self.sectors[sector_idx]
        if i1 <= i0:
            return
        n = self.cfg.num_beams
        used_cont = False
        if self.active_captures > 1 and len(self.pose_history) > 0 and self._current_span_ns > 0 and n > 1:
            denom = float(max(1, n - 1))
            beam_idx = np.arange(i0, i1, dtype=np.float64)
            beam_off_ns = np.rint(beam_idx * float(self._current_span_ns) / denom).astype(np.int64)
            beam_t_ns = self._scan_start_ns + beam_off_ns
            world_T_lidar_tm = self.pose_history.sample_world_T_lidar(sim_ns)
            batch_ti = self.pose_history.sample_batch_world_T_lidar(beam_t_ns) if world_T_lidar_tm is not None else None
            if world_T_lidar_tm is not None and batch_ti is not None:
                wx_ti, wy_ti, wyaw_ti = batch_ti
                self._ranges[i0:i1] = reproject_sector_beams_se2(
                    raw_arr,
                    raw_angle_min,
                    raw_angle_inc,
                    self.full_circle,
                    self.phys_bearings[i0:i1],
                    world_T_lidar_tm,
                    wx_ti,
                    wy_ti,
                    wyaw_ti,
                    self.cfg.min_range_m,
                    self.cfg.max_range_m,
                    self.cfg.edge_jump_m,
                    self.cfg.beam_angle_jitter_rad,
                    self.rng,
                )
                self._offsets_us[i0:i1] = np.maximum(0, beam_off_ns // 1000).astype(np.int32)
                self._used_continuous_reproj = True
                used_cont = True
        if not used_cont:
            offset_us = 0 if self.active_captures == 1 else int((sim_ns - self._scan_start_ns) // 1000)
            if self.cfg.beam_angle_jitter_rad > 0.0:
                self._ranges[i0:i1] = sample_raw_with_jitter(
                    raw_arr,
                    raw_angle_min,
                    raw_angle_inc,
                    self.full_circle,
                    self.phys_bearings[i0:i1],
                    self.cfg.beam_angle_jitter_rad,
                    self.rng,
                )
            else:
                self._ranges[i0:i1] = raw_arr[lookup[i0:i1]]
            self._offsets_us[i0:i1] = offset_us

    def ingest_subscan(
        self,
        sim_ns: int,
        raw_ranges: Sequence[float] | np.ndarray,
        raw_angle_min: float,
        raw_angle_inc: float,
    ) -> Optional[ComposedScan]:
        """Ingest one GPU LiDAR sub-scan; returns a ComposedScan once a full sweep completes."""
        if sim_ns < 0:
            return None
        if self._last_sim_ns >= 0 and sim_ns < self._last_sim_ns:
            self.reset()
        self._last_sim_ns = sim_ns

        if self._pending_fault_dur_ns > 0:
            self.fault_expire_sim_ns = sim_ns + self._pending_fault_dur_ns
            self._pending_fault_dur_ns = 0

        if self.fault_expire_sim_ns > 0 and sim_ns >= self.fault_expire_sim_ns:
            self.fault_dropout_override = -1.0
            self.fault_silence = False
            self.fault_expire_sim_ns = 0

        if self._skip_rem > 0:
            self._skip_rem -= 1
            return None

        raw_in = np.asarray(raw_ranges, dtype=np.float32)
        lookup = self._ensure_lookup(raw_in.size, raw_angle_min, raw_angle_inc)
        s0, s1 = self.sectors[self._capture_idx]
        raw_arr = _despike_gpu_seam_glitches_sector(raw_in, lookup[s0:s1], self.full_circle)

        if self._capture_idx == 0:
            self._scan_start_ns = sim_ns
            self._used_continuous_reproj = False
            self._arm_next_revolution_timing()

        self._fill_sector(self._capture_idx, sim_ns, raw_arr, raw_angle_min, raw_angle_inc, lookup)

        self._capture_idx += 1
        if self._capture_idx < self.active_captures:
            return None

        # Revolution complete.
        scan_start_ns = self._scan_start_ns
        if self._used_continuous_reproj and self._current_span_ns > 0:
            scan_end_ns = scan_start_ns + self._current_span_ns
            rev_period_s = float(self._current_period_ns) * 1e-9
        else:
            raw_dur_ns = max(0, sim_ns - scan_start_ns)
            if self.cfg.period_jitter_std_s > 0.0 and self._nominal_period_ns > 0:
                delta_ns = self._current_period_ns - self._nominal_period_ns
                scan_end_ns = max(scan_start_ns + 1000, sim_ns + delta_ns)
                rev_period_s = float(self._current_period_ns) * 1e-9
            else:
                scan_end_ns = sim_ns
                rev_period_s = self.scan_period_s
        if self._last_published_end_ns > 0 and scan_end_ns <= self._last_published_end_ns:
            scan_end_ns = self._last_published_end_ns + 1000
        self._last_published_end_ns = scan_end_ns
        raw_completed = self._ranges.copy()
        offsets_completed = self._offsets_us.copy()

        if self.overlap_boundary:
            # Reuse this capture as sector 0 of the next revolution (zero-gap 360-deg stitching).
            self._scan_start_ns = sim_ns
            self._used_continuous_reproj = False
            self._arm_next_revolution_timing()
            s0_next, s1_next = self.sectors[0]
            raw_next = _despike_gpu_seam_glitches_sector(raw_arr, lookup[s0_next:s1_next], self.full_circle)
            self._fill_sector(0, sim_ns, raw_next, raw_angle_min, raw_angle_inc, lookup)
            self._capture_idx = 1
        else:
            self._capture_idx = 0
            self._skip_rem = self.dead_skips

        if self.fault_silence:
            return None

        active_dropout = self.fault_dropout_override if self.fault_dropout_override >= 0.0 else self.cfg.dropout_prob
        record_events = self._ghost_writer is not None
        ranges_out, intensities_out, edge_veiling_hits = self._post_process_scan(
            raw_completed, active_dropout, record_edge_veiling=record_events
        )

        self._scan_seq += 1
        cmds_now = self._pending_ghost_cmds
        self._pending_ghost_cmds = []
        world_T_end = self.pose_history.sample_world_T_lidar(scan_end_ns) or self.pose_history.latest_world_T_lidar()
        event_lines: list[str] = []
        if record_events and edge_veiling_hits:
            pose_ref = world_T_end if world_T_end is not None else Pose2D(0.0, 0.0, 0.0)
            for beam_idx, orig_r, mixed_r in edge_veiling_hits:
                dev_ang = self.angle_min_rad + float(beam_idx) * float(self.sweep_dir) * self.angle_inc_rad
                phys_ang = -dev_ang if self.cfg.upside_down else dev_ang
                w_ang = pose_ref.yaw_rad + phys_ang
                wx = pose_ref.x_m + mixed_r * math.cos(w_ang)
                wy = pose_ref.y_m + mixed_r * math.sin(w_ang)
                event_lines.append(
                    json.dumps(
                        {
                            "sim_ns": int(scan_end_ns),
                            "scan_seq": int(self._scan_seq),
                            "sensor_id": int(self.cfg.sensor_id),
                            "link_name": self.cfg.frame_id,
                            "kind": "edge_veiling",
                            "tag": "edge_veiling",
                            "ghost_id": 0,
                            "sweep_k": 1,
                            "lifetime_sweeps": 1,
                            "beam_idx": int(beam_idx),
                            "bearing_sensor_rad": round(dev_ang, 6),
                            "range_m": round(mixed_r, 4),
                            "true_range_m": round(orig_r, 4),
                            "intensity": round(float(intensities_out[beam_idx]), 1),
                            "world_x_m": round(wx, 4),
                            "world_y_m": round(wy, 4),
                            "lidar_world_x_m": round(pose_ref.x_m, 4),
                            "lidar_world_y_m": round(pose_ref.y_m, 4),
                            "lidar_world_yaw_rad": round(pose_ref.yaw_rad, 6),
                        },
                        separators=(",", ":"),
                    )
                    + "\n"
                )
        ghost_lines = self.ghost_tracker.step_scan(
            rate_per_scan=self.cfg.lone_ghost_rate_per_scan,
            min_range_m=self.cfg.lone_ghost_min_range_m,
            max_range_m=self.cfg.lone_ghost_max_range_m,
            min_bearing_deg=self.cfg.lone_ghost_min_bearing_deg,
            max_bearing_deg=self.cfg.lone_ghost_max_bearing_deg,
            min_sweeps=self.cfg.lone_ghost_min_sweeps,
            max_sweeps=self.cfg.lone_ghost_max_sweeps,
            open_clearance_m=self.cfg.lone_ghost_open_clearance_m,
            default_intensity=self.cfg.lone_ghost_intensity,
            default_world_anchored=self.cfg.lone_ghost_world_anchored,
            world_T_lidar=world_T_end,
            sim_ns=scan_end_ns,
            scan_seq=self._scan_seq,
            sensor_id=self.cfg.sensor_id,
            link_name=self.cfg.frame_id,
            pending_cmds=cmds_now,
            ranges_f32=ranges_out,
            intensities_f32=intensities_out,
            record_events=record_events,
        )
        if ghost_lines:
            event_lines.extend(ghost_lines)
        if self._ghost_writer is not None and event_lines:
            self._ghost_writer.write_lines(event_lines)

        # Enforce strict range > 0 <=> intensity > 0 invariant.
        intensities_out = np.where(ranges_out > 0.0, np.maximum(intensities_out, 1.0), 0.0).astype(np.float32)

        return ComposedScan(
            sensor_id=self.cfg.sensor_id,
            frame_id=self.cfg.frame_id,
            sim_start_ns=scan_start_ns,
            sim_end_ns=scan_end_ns,
            angle_min_rad=self.angle_min_rad,
            angle_increment_rad=self.angle_inc_rad,
            sweep_direction=self.sweep_dir,
            range_min_m=self.cfg.min_range_m,
            range_max_m=self.cfg.max_range_m,
            scan_period_s=rev_period_s,
            ranges_m=ranges_out,
            intensities=intensities_out,
            offsets_us=offsets_completed,
            active_range_bias_m=self.active_range_bias_m,
        )


def stitch_3d_pointcloud_sectors(
    sub_clouds: Sequence[tuple[int, np.ndarray]],
    range_bias_m: float = 0.0,
    pose_history: Optional[PoseHistory2D] = None,
) -> tuple[np.ndarray, int, int]:
    """Compose K consecutive 3D GPU LiDAR sub-sweeps (sim_ns, Nx3 float32 xyz) into one
    rolling-shutter distorted 3D pointcloud with columns [x, y, z, time_s].

    Each sub-sweep m in [0..K-1] supplies points whose azimuth angle phi = atan2(y, x)
    lies in sector [-pi + 2*pi*m/K, -pi + 2*pi*(m+1)/K). When pose_history is provided,
    every point is continuously reprojected from its sub-sweep capture pose world_T_lidar(t_m)
    to its exact azimuth firing time t_pt and stamped with (t_pt - t0_ns) * 1e-9 s; otherwise
    each sector is stamped with its exact capture time (t_m - t0_ns) * 1e-9 s.
    """
    if not sub_clouds:
        return np.zeros((0, 4), dtype=np.float32), 0, 0
    k = len(sub_clouds)
    t0_ns = int(sub_clouds[0][0])
    t_end_ns = int(sub_clouds[-1][0])
    span_ns = max(0, t_end_ns - t0_ns)
    chunks: list[np.ndarray] = []
    two_pi = 2.0 * math.pi
    for m, (t_ns, pts) in enumerate(sub_clouds):
        arr = np.asarray(pts, dtype=np.float32)
        if arr.ndim != 2 or arr.shape[1] < 3 or arr.shape[0] == 0:
            continue
        xyz = arr[:, :3]
        finite = np.all(np.isfinite(xyz), axis=1)
        xyz = xyz[finite]
        if xyz.shape[0] == 0:
            continue
        az = np.arctan2(xyz[:, 1], xyz[:, 0])
        lo = -math.pi + (two_pi * m) / float(k)
        hi = -math.pi + (two_pi * (m + 1)) / float(k)
        if m == k - 1:
            sel = (az >= lo) & (az <= hi + 1e-6)
        else:
            sel = (az >= lo) & (az < hi)
        sector_pts = xyz[sel]
        if sector_pts.shape[0] == 0:
            continue
        az_sel = az[sel]
        if range_bias_m != 0.0:
            norms = np.linalg.norm(sector_pts, axis=1, keepdims=True)
            nonzero = norms[:, 0] > 1e-6
            sector_pts = sector_pts.copy()
            sector_pts[nonzero] += sector_pts[nonzero] * (range_bias_m / norms[nonzero])

        reprojected = False
        if pose_history is not None and len(pose_history) > 0 and span_ns > 0:
            world_T_tm = pose_history.sample_world_T_lidar(int(t_ns))
            frac = np.clip((az_sel.astype(np.float64) + math.pi) / two_pi, 0.0, 1.0)
            pt_t_ns = t0_ns + np.rint(frac * float(span_ns)).astype(np.int64)
            batch = pose_history.sample_batch_world_T_lidar(pt_t_ns) if world_T_tm is not None else None
            if world_T_tm is not None and batch is not None:
                wx_ti, wy_ti, wyaw_ti = batch
                # Transform point from lidar(t_m) -> world -> lidar(t_pt).
                c_m = math.cos(world_T_tm.yaw_rad)
                s_m = math.sin(world_T_tm.yaw_rad)
                px_m = sector_pts[:, 0].astype(np.float64)
                py_m = sector_pts[:, 1].astype(np.float64)
                wx_pt = world_T_tm.x_m + c_m * px_m - s_m * py_m
                wy_pt = world_T_tm.y_m + s_m * px_m + c_m * py_m
                dx_w = wx_pt - wx_ti
                dy_w = wy_pt - wy_ti
                c_i = np.cos(wyaw_ti)
                s_i = np.sin(wyaw_ti)
                px_i = c_i * dx_w + s_i * dy_w
                py_i = -s_i * dx_w + c_i * dy_w
                sector_pts = np.column_stack((px_i, py_i, sector_pts[:, 2].astype(np.float64))).astype(np.float32)
                dt_s = ((pt_t_ns - t0_ns).astype(np.float64) * 1e-9).astype(np.float32).reshape(-1, 1)
                reprojected = True
        if not reprojected:
            dt_s = np.full((sector_pts.shape[0], 1), (int(t_ns) - t0_ns) * 1e-9, dtype=np.float32)
        chunks.append(np.hstack((sector_pts, dt_s)))
    if not chunks:
        return np.zeros((0, 4), dtype=np.float32), t0_ns, t_end_ns
    return np.vstack(chunks).astype(np.float32), t0_ns, t_end_ns


def _run_ros2_node(args: argparse.Namespace) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Empty, String
    import zmq

    sim_view = None
    if args.sim_view_deg:
        toks = args.sim_view_deg.split()
        if len(toks) == 2:
            sim_view = (float(toks[0]), float(toks[1]))

    cfg = ComposerConfig(
        sensor_id=args.sensor_id,
        frame_id=args.frame_id,
        num_beams=args.num_beams,
        fov_min_deg=args.fov_min_deg,
        fov_max_deg=args.fov_max_deg,
        scan_rate_hz=args.scan_rate_hz,
        sweep_direction=args.sweep_direction,
        upside_down=args.upside_down,
        min_range_m=args.min_range_m,
        max_range_m=args.max_range_m,
        sub_sweeps_per_rev=args.sub_sweeps_per_rev,
        sim_view_deg=sim_view,
        mount_x_m=args.mount_x,
        mount_y_m=args.mount_y,
        mount_yaw_rad=args.mount_yaw_rad,
        range_noise_std_m=args.range_noise_std_m,
        range_bias_m=args.range_bias_m,
        range_sweep_jitter_std_m=args.range_sweep_jitter_std_m,
        range_bias_rw_std=args.range_bias_rw_std,
        range_bias_corr_time_s=args.range_bias_corr_time_s,
        range_noise_per_m=args.range_noise_per_m,
        heavy_tail_prob=args.heavy_tail_prob,
        heavy_tail_std_m=args.heavy_tail_std_m,
        edge_veiling_prob=args.edge_veiling_prob,
        edge_jump_m=args.edge_jump_m,
        edge_stray_prob=args.edge_stray_prob,
        edge_stray_jump_m=args.edge_stray_jump_m,
        edge_stray_offset_min_m=args.edge_stray_offset_min_m,
        edge_stray_offset_max_m=args.edge_stray_offset_max_m,
        burst_dropout_prob=args.burst_dropout_prob,
        burst_dropout_max_len=args.burst_dropout_max_len,
        dropout_prob=args.dropout_prob,
        baseline_dropout_prob=args.baseline_dropout_prob,
        grazing_noise_scale_m=args.grazing_noise_scale_m,
        grazing_grad_threshold=args.grazing_grad_threshold,
        grazing_dropout_prob=args.grazing_dropout_prob,
        stray_clutter_prob=args.stray_clutter_prob,
        stray_clutter_min_range_m=args.stray_clutter_min_range_m,
        stray_clutter_max_range_m=args.stray_clutter_max_range_m,
        multipath_behind_prob=args.multipath_behind_prob,
        multipath_behind_min_m=args.multipath_behind_min_m,
        multipath_behind_max_m=args.multipath_behind_max_m,
        multipath_intensity_scale=args.multipath_intensity_scale,
        beam_angle_jitter_rad=args.beam_angle_jitter_rad,
        bearing_scale_error=args.bearing_scale_error,
        beam_bearing_bias_deg=args.beam_bearing_bias_deg,
        period_jitter_std_s=args.period_jitter_std_s,
        normal_intensity=args.normal_intensity,
        intensity_cos_floor=args.intensity_cos_floor,
        intensity_range_atten_k=args.intensity_range_atten_k,
        low_remission_dropout_prob=args.low_remission_dropout_prob,
        low_remission_max_range_m=args.low_remission_max_range_m,
        low_remission_intensity=args.low_remission_intensity,
        scan_phase_offset_ns=args.scan_phase_offset_ns,
        physical_intensity_scaling=args.physical_intensity_scaling,
        lone_ghost_rate_per_scan=args.lone_ghost_rate_per_scan,
        lone_ghost_min_range_m=args.lone_ghost_min_range_m,
        lone_ghost_max_range_m=args.lone_ghost_max_range_m,
        lone_ghost_min_bearing_deg=args.lone_ghost_min_bearing_deg,
        lone_ghost_max_bearing_deg=args.lone_ghost_max_bearing_deg,
        lone_ghost_min_sweeps=args.lone_ghost_min_sweeps,
        lone_ghost_max_sweeps=args.lone_ghost_max_sweeps,
        lone_ghost_open_clearance_m=args.lone_ghost_open_clearance_m,
        lone_ghost_intensity=args.lone_ghost_intensity,
        lone_ghost_world_anchored=not args.no_lone_ghost_world_anchored,
        ghost_log_path=args.ghost_log_path,
        seed=args.seed,
    )
    composer = RollingShutterLidarComposer(cfg)
    rate_estimator = SimRateEstimator()

    zmq_ctx = None
    zmq_pub = None
    if args.gzs1_port > 0:
        zmq_ctx = zmq.Context.instance()
        zmq_pub = zmq_ctx.socket(zmq.PUB)
        zmq_pub.setsockopt(zmq.LINGER, 0)
        zmq_pub.setsockopt(zmq.SNDHWM, 64)
        ep = f"tcp://{args.bind_host}:{args.gzs1_port}"
        zmq_pub.bind(ep)

    rclpy.init()

    class GpuLidarComposerNode(Node):
        def __init__(self) -> None:
            super().__init__(f"gpu_lidar_swept_composer_{args.sensor_id}")
            self._seq = 0
            pub_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            self._scan_pubs = [self.create_publisher(LaserScan, args.out_topic, pub_qos)]
            if args.ros2_alias_topic and args.ros2_alias_topic != args.out_topic:
                self._scan_pubs.append(self.create_publisher(LaserScan, args.ros2_alias_topic, pub_qos))
            self._raw_sub = self.create_subscription(
                LaserScan, args.raw_topic, self._on_raw_scan, qos_profile_sensor_data
            )
            self._fault_sub = self.create_subscription(
                String, args.fault_topic, self._on_fault, 10
            )
            self._ghost_sub = self.create_subscription(
                String, args.ghost_topic, self._on_ghost, 10
            )
            self._reset_sub = self.create_subscription(
                Empty, args.reset_topic, self._on_reset, 10
            )
            self._gt_sub = self.create_subscription(
                String, args.ground_truth_topic, self._on_ground_truth, qos_profile_sensor_data
            )
            self._last_sim_ns = 0
            self.get_logger().info(
                f"[GpuLidarComposer] id={cfg.sensor_id} raw={args.raw_topic} out={args.out_topic} "
                f"alias={args.ros2_alias_topic or '-'} gzs1_port={args.gzs1_port} "
                f"beams={cfg.num_beams} rate={cfg.scan_rate_hz}Hz sub_sweeps={cfg.sub_sweeps_per_rev} "
                f"active_captures={composer.active_captures} sweep={cfg.sweep_direction} "
                f"upside_down={cfg.upside_down} bias_rw={cfg.range_bias_rw_std}m/sqrt(s) "
                f"beam_jitter={cfg.beam_angle_jitter_rad:.5f}rad edge_stray={cfg.edge_stray_prob:.4f} "
                f"phys_int={cfg.physical_intensity_scaling} period_jitter={cfg.period_jitter_std_s:.5f}s "
                f"ghost_rate={cfg.lone_ghost_rate_per_scan:.4f}"
            )

        def _on_fault(self, msg: String) -> None:
            composer.apply_fault_command(msg.data, self._last_sim_ns)

        def _on_ghost(self, msg: String) -> None:
            composer.enqueue_ghost_command(msg.data)

        def _on_reset(self, _msg: Empty) -> None:
            composer.reset()
            rate_estimator.reset()
            self._last_sim_ns = 0

        def _on_ground_truth(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            sim_ns = int(data.get("sim_time_ns", -1))
            if sim_ns < 0:
                return
            composer.ingest_pose(
                sim_ns,
                float(data.get("x", 0.0)),
                float(data.get("y", 0.0)),
                float(data.get("yaw", 0.0)),
                float(data.get("vx", 0.0)),
                float(data.get("vy", 0.0)),
                float(data.get("wz", 0.0)),
            )

        def _on_raw_scan(self, msg: LaserScan) -> None:
            sim_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            recv_mono_ns = mono_ns()
            if self._last_sim_ns > 0 and sim_ns < self._last_sim_ns:
                rate_estimator.reset()
            sim_rate = rate_estimator.update(sim_ns, recv_mono_ns)
            self._last_sim_ns = sim_ns
            composed = composer.ingest_subscan(sim_ns, msg.ranges, msg.angle_min, msg.angle_increment)
            if composed is None:
                return
            self._seq += 1

            # 1. Publish ROS 2 LaserScan (REP-117: stamp = beam 0 sim time, ascending physical bearings when upside_down).
            dur_ns = max(0, composed.sim_end_ns - composed.sim_start_ns)
            fields = build_ros_laserscan_fields(composed, cfg.upside_down)

            out_msg = LaserScan()
            out_msg.header.stamp.sec = int(composed.sim_start_ns // 1_000_000_000)
            out_msg.header.stamp.nanosec = int(composed.sim_start_ns % 1_000_000_000)
            out_msg.header.frame_id = composed.frame_id
            out_msg.angle_min = fields["angle_min"]
            out_msg.angle_increment = fields["angle_increment"]
            out_msg.angle_max = fields["angle_max"]
            out_msg.time_increment = fields["time_increment"]
            out_msg.scan_time = fields["scan_time"]
            out_msg.range_min = fields["range_min"]
            out_msg.range_max = fields["range_max"]
            out_msg.ranges = fields["ranges"]
            out_msg.intensities = fields["intensities"]
            for pub in self._scan_pubs:
                pub.publish(out_msg)

            # 2. Publish GZS1 GZ_LIDAR_SCAN on host CLOCK_MONOTONIC scaled by d_sim / d_host.
            if zmq_pub is not None:
                end_mono_ns = mono_ns()
                host_dur_ns = scale_scan_duration_ns_for_host_clock(dur_ns, sim_rate)
                host_offsets_us = scale_beam_offsets_us_for_host_clock(composed.offsets_us, sim_rate)
                start_mono_ns = end_mono_ns - host_dur_ns
                frame = encode_lidar_scan(
                    composed.sensor_id,
                    self._seq,
                    end_mono_ns,
                    start_mono_ns,
                    end_mono_ns,
                    composed.angle_min_rad,
                    composed.angle_increment_rad,
                    composed.range_min_m,
                    composed.range_max_m,
                    composed.sweep_direction,
                    composed.ranges_m,
                    composed.intensities,
                    host_offsets_us,
                )
                try:
                    zmq_pub.send(frame, zmq.NOBLOCK)
                except zmq.Again:
                    pass

    node = GpuLidarComposerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        composer.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if zmq_pub is not None:
            zmq_pub.close()
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sensor-id", type=int, default=0)
    parser.add_argument("--frame-id", default="lidar_0_link")
    parser.add_argument("--raw-topic", default="/lidar_0/gpu_raw")
    parser.add_argument("--out-topic", default="/lidar_0/scan")
    parser.add_argument("--ros2-alias-topic", default="")
    parser.add_argument("--fault-topic", default="/gazebo_sim/fault/lidar")
    parser.add_argument("--ghost-topic", default="/gazebo_sim/fault/lidar_ghost")
    parser.add_argument("--reset-topic", default="/gazebo_sim/reset")
    parser.add_argument("--ground-truth-topic", default="/gazebo_sim/ground_truth")
    parser.add_argument("--bind-host", default="127.0.0.1")
    parser.add_argument("--gzs1-port", type=int, default=0)
    parser.add_argument("--num-beams", type=int, default=811)
    parser.add_argument("--fov-min-deg", type=float, default=-45.0)
    parser.add_argument("--fov-max-deg", type=float, default=225.0)
    parser.add_argument("--scan-rate-hz", type=float, default=15.0)
    parser.add_argument("--sweep-direction", type=int, default=1)
    parser.add_argument("--upside-down", action="store_true")
    parser.add_argument("--min-range-m", type=float, default=0.05)
    parser.add_argument("--max-range-m", type=float, default=25.0)
    parser.add_argument("--sub-sweeps-per-rev", type=int, default=10)
    parser.add_argument("--sim-view-deg", default="")
    parser.add_argument("--mount-x", type=float, default=0.0)
    parser.add_argument("--mount-y", type=float, default=0.0)
    parser.add_argument("--mount-yaw-rad", type=float, default=0.0)
    parser.add_argument("--range-noise-std-m", type=float, default=0.003)
    parser.add_argument("--range-bias-m", type=float, default=0.0)
    parser.add_argument("--range-sweep-jitter-std-m", type=float, default=0.0)
    parser.add_argument("--range-bias-rw-std", type=float, default=0.0005)
    parser.add_argument("--range-bias-corr-time-s", type=float, default=120.0)
    parser.add_argument("--range-noise-per-m", type=float, default=0.0004)
    parser.add_argument("--heavy-tail-prob", type=float, default=0.005)
    parser.add_argument("--heavy-tail-std-m", type=float, default=0.012)
    parser.add_argument("--edge-veiling-prob", type=float, default=0.0)
    parser.add_argument("--edge-jump-m", type=float, default=0.25)
    parser.add_argument("--edge-stray-prob", type=float, default=0.0)
    parser.add_argument("--edge-stray-jump-m", type=float, default=0.25)
    parser.add_argument("--edge-stray-offset-min-m", type=float, default=0.13)
    parser.add_argument("--edge-stray-offset-max-m", type=float, default=0.45)
    parser.add_argument("--multipath-behind-prob", type=float, default=0.0)
    parser.add_argument("--multipath-behind-min-m", type=float, default=0.60)
    parser.add_argument("--multipath-behind-max-m", type=float, default=2.60)
    parser.add_argument("--multipath-intensity-scale", type=float, default=0.72)
    parser.add_argument("--burst-dropout-prob", type=float, default=0.001)
    parser.add_argument("--burst-dropout-max-len", type=int, default=4)
    parser.add_argument("--dropout-prob", type=float, default=0.0)
    parser.add_argument("--baseline-dropout-prob", type=float, default=0.0)
    parser.add_argument("--grazing-noise-scale-m", type=float, default=0.0)
    parser.add_argument("--grazing-grad-threshold", type=float, default=0.04)
    parser.add_argument("--grazing-dropout-prob", type=float, default=0.0)
    parser.add_argument("--stray-clutter-prob", type=float, default=0.0)
    parser.add_argument("--stray-clutter-min-range-m", type=float, default=0.25)
    parser.add_argument("--stray-clutter-max-range-m", type=float, default=4.0)
    parser.add_argument("--beam-angle-jitter-rad", type=float, default=0.0)
    parser.add_argument("--bearing-scale-error", type=float, default=0.0)
    parser.add_argument("--beam-bearing-bias-deg", default="")
    parser.add_argument("--period-jitter-std-s", type=float, default=0.0)
    parser.add_argument("--normal-intensity", type=float, default=200.0)
    parser.add_argument("--intensity-cos-floor", type=float, default=0.15)
    parser.add_argument("--intensity-range-atten-k", type=float, default=0.04)
    parser.add_argument("--low-remission-dropout-prob", type=float, default=0.0)
    parser.add_argument("--low-remission-max-range-m", type=float, default=0.0)
    parser.add_argument("--low-remission-intensity", type=float, default=40.0)
    parser.add_argument("--scan-phase-offset-ns", type=int, default=0)
    parser.add_argument("--physical-intensity-scaling", action="store_true")
    parser.add_argument("--lone-ghost-rate-per-scan", type=float, default=0.0)
    parser.add_argument("--lone-ghost-min-range-m", type=float, default=0.25)
    parser.add_argument("--lone-ghost-max-range-m", type=float, default=4.0)
    parser.add_argument("--lone-ghost-min-bearing-deg", type=float, default=-180.0)
    parser.add_argument("--lone-ghost-max-bearing-deg", type=float, default=180.0)
    parser.add_argument("--lone-ghost-min-sweeps", type=int, default=1)
    parser.add_argument("--lone-ghost-max-sweeps", type=int, default=2)
    parser.add_argument("--lone-ghost-open-clearance-m", type=float, default=0.30)
    parser.add_argument("--lone-ghost-intensity", type=float, default=46500.0)
    parser.add_argument("--no-lone-ghost-world-anchored", action="store_true")
    parser.add_argument("--ghost-log-path", default="")
    parser.add_argument("--seed", type=int, default=1398228304)
    args = parser.parse_args(argv)
    return _run_ros2_node(args)


if __name__ == "__main__":
    sys.exit(main())
