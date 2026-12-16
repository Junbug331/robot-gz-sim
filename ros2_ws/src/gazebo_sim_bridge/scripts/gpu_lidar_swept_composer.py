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

from gzs1_wire import encode_lidar_scan, mono_ns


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
    range_bias_m: float = 0.0
    range_bias_rw_std: float = 0.0005
    range_bias_corr_time_s: float = 120.0
    range_noise_per_m: float = 0.0004
    heavy_tail_prob: float = 0.005
    heavy_tail_std_m: float = 0.012
    edge_veiling_prob: float = 0.0
    edge_jump_m: float = 0.25
    burst_dropout_prob: float = 0.001
    burst_dropout_max_len: int = 4
    dropout_prob: float = 0.0
    grazing_noise_scale_m: float = 0.0
    grazing_grad_threshold: float = 0.04
    grazing_dropout_prob: float = 0.0
    stray_clutter_prob: float = 0.0
    stray_clutter_min_range_m: float = 0.25
    stray_clutter_max_range_m: float = 4.0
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


class RollingShutterLidarComposer:
    """Stateful rolling-shutter sector stitcher + thermal drift & artifact model."""

    def __init__(self, cfg: ComposerConfig) -> None:
        self.cfg = cfg
        self.rng = np.random.default_rng(int(cfg.seed) & 0xFFFFFFFF)
        fov_span_deg = cfg.fov_max_deg - cfg.fov_min_deg
        fov_span_rad = math.radians(fov_span_deg)
        self.full_circle = abs(fov_span_deg) >= 359.5
        self.sweep_dir = -1 if cfg.sweep_direction < 0 else 1
        self.angle_min_rad = math.radians(cfg.fov_min_deg if self.sweep_dir > 0 else cfg.fov_max_deg)
        denom = cfg.num_beams if self.full_circle else max(1, cfg.num_beams - 1)
        self.angle_inc_rad = abs(fov_span_rad) / float(denom)
        self.scan_period_s = 1.0 / max(0.5, float(cfg.scan_rate_hz))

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
            active_frac = max(0.05, min(1.0, abs(fov_span_deg) / 360.0))
            active_intervals = max(1, int(round(sub_per_rev * active_frac)))
            self.active_captures = active_intervals + 1
            self.dead_skips = max(0, sub_per_rev - self.active_captures)
            self.overlap_boundary = False

        self.sectors = compute_midpoint_sectors(cfg.num_beams, self.active_captures)

        # Precompute device bearings and sim_view mask.
        idx = np.arange(cfg.num_beams, dtype=np.float64)
        dev_bearings = self.angle_min_rad + idx * float(self.sweep_dir) * self.angle_inc_rad
        self.phys_bearings = -dev_bearings if cfg.upside_down else dev_bearings
        self.in_view_mask = np.array(
            [_beam_in_view(float(b), cfg.sim_view_deg) for b in self.phys_bearings],
            dtype=bool,
        )

        # Cached mapping from raw GPU LaserScan geometry -> device beam index.
        self._cached_raw_key: Optional[tuple[int, float, float]] = None
        self._phys_lookup: Optional[np.ndarray] = None

        # Active accumulation state.
        self._ranges = np.zeros(cfg.num_beams, dtype=np.float32)
        self._intensities = np.zeros(cfg.num_beams, dtype=np.float32)
        self._offsets_us = np.zeros(cfg.num_beams, dtype=np.int32)
        self._capture_idx = 0
        self._skip_rem = 0
        self._scan_start_ns = 0
        self._last_sim_ns = -1

        # Thermal range bias state & fault overrides.
        self.active_range_bias_m = 0.0
        self.fault_dropout_override = -1.0
        self.fault_silence = False
        self.fault_expire_sim_ns = 0

    def reset(self) -> None:
        self._capture_idx = 0
        self._skip_rem = 0
        self._scan_start_ns = 0
        self._last_sim_ns = -1
        self.active_range_bias_m = 0.0
        self._ranges.fill(0.0)
        self._intensities.fill(0.0)
        self._offsets_us.fill(0)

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
        self.fault_expire_sim_ns = (sim_ns + int(round(dur_s * 1e9))) if dur_s > 0.0 else 0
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

    def _post_process_scan(self, ranges: np.ndarray, active_dropout: float) -> tuple[np.ndarray, np.ndarray]:
        cfg = self.cfg
        out = ranges.astype(np.float64, copy=True)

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

        # Apply static + dynamic thermal range bias and distance-proportional extra noise.
        total_bias = cfg.range_bias_m + self.active_range_bias_m
        if valid.any():
            if total_bias != 0.0:
                out[valid] += total_bias
            if cfg.range_noise_per_m > 0.0:
                sigma_extra = cfg.range_noise_per_m * out[valid]
                out[valid] += self.rng.standard_normal(int(valid.sum())) * sigma_extra
            bad = valid & ((out < cfg.min_range_m) | (out > cfg.max_range_m) | (~np.isfinite(out)))
            out[bad] = 0.0
            valid &= ~bad

        # Uniform beam dropout (nominal or fault-injected).
        if active_dropout > 0.0 and valid.any():
            drop = valid & (self.rng.random(out.size) < active_dropout)
            out[drop] = 0.0
            valid &= ~drop

        # Edge-veiling mixed pixels at sharp depth jumps.
        if cfg.edge_veiling_prob > 0.0 and out.size >= 2:
            orig = out.copy()
            for i in range(out.size):
                r = orig[i]
                if r <= 0.0:
                    continue
                far = 0.0
                if i > 0 and orig[i - 1] > 0.0 and orig[i - 1] - r >= cfg.edge_jump_m:
                    far = max(far, float(orig[i - 1]))
                if i + 1 < out.size and orig[i + 1] > 0.0 and orig[i + 1] - r >= cfg.edge_jump_m:
                    far = max(far, float(orig[i + 1]))
                if far > 0.0 and float(self.rng.random()) < cfg.edge_veiling_prob:
                    frac = 0.15 + 0.55 * float(self.rng.random())
                    mixed = r + frac * (far - r)
                    if cfg.min_range_m <= mixed <= cfg.max_range_m:
                        out[i] = mixed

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
            i = 0
            max_len = max(1, int(cfg.burst_dropout_max_len))
            while i < out.size:
                r = out[i]
                if r <= 0.0:
                    i += 1
                    continue
                if cfg.burst_dropout_prob > 0.0 and float(self.rng.random()) < cfg.burst_dropout_prob:
                    blen = int(self.rng.integers(1, max_len + 1))
                    out[i : min(out.size, i + blen)] = 0.0
                    i += blen
                    continue
                if cfg.heavy_tail_prob > 0.0 and cfg.heavy_tail_std_m > 0.0 and float(self.rng.random()) < cfg.heavy_tail_prob:
                    pert = r + cfg.heavy_tail_std_m * float(self.rng.standard_normal())
                    out[i] = pert if (cfg.min_range_m <= pert <= cfg.max_range_m) else 0.0
                i += 1

        out_f32 = out.astype(np.float32)
        intens = np.where(out_f32 > 0.0, 200.0, 0.0).astype(np.float32)
        return out_f32, intens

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

        if self.fault_expire_sim_ns > 0 and sim_ns >= self.fault_expire_sim_ns:
            self.fault_dropout_override = -1.0
            self.fault_silence = False
            self.fault_expire_sim_ns = 0

        if self._skip_rem > 0:
            self._skip_rem -= 1
            return None

        raw_arr = _despike_gpu_seam_glitches(np.asarray(raw_ranges, dtype=np.float32))
        lookup = self._ensure_lookup(raw_arr.size, raw_angle_min, raw_angle_inc)

        if self._capture_idx == 0:
            self._scan_start_ns = sim_ns

        i0, i1 = self.sectors[self._capture_idx]
        offset_us = 0 if self.active_captures == 1 else int((sim_ns - self._scan_start_ns) // 1000)
        if i1 > i0:
            self._ranges[i0:i1] = raw_arr[lookup[i0:i1]]
            self._offsets_us[i0:i1] = offset_us

        self._capture_idx += 1
        if self._capture_idx < self.active_captures:
            return None

        # Revolution complete.
        scan_start_ns = self._scan_start_ns
        scan_end_ns = sim_ns
        raw_completed = self._ranges.copy()
        offsets_completed = self._offsets_us.copy()

        if self.overlap_boundary:
            # Reuse this capture as sector 0 of the next revolution (zero-gap 360-deg stitching).
            self._scan_start_ns = sim_ns
            b0, b1 = self.sectors[0]
            if b1 > b0:
                self._ranges[b0:b1] = raw_arr[lookup[b0:b1]]
                self._offsets_us[b0:b1] = 0
            self._capture_idx = 1
        else:
            self._capture_idx = 0
            self._skip_rem = self.dead_skips

        if self.fault_silence:
            return None

        active_dropout = self.fault_dropout_override if self.fault_dropout_override >= 0.0 else self.cfg.dropout_prob
        ranges_out, intensities_out = self._post_process_scan(raw_completed, active_dropout)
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
            scan_period_s=self.scan_period_s,
            ranges_m=ranges_out,
            intensities=intensities_out,
            offsets_us=offsets_completed,
            active_range_bias_m=self.active_range_bias_m,
        )


def stitch_3d_pointcloud_sectors(
    sub_clouds: Sequence[tuple[int, np.ndarray]],
    range_bias_m: float = 0.0,
) -> tuple[np.ndarray, int, int]:
    """Compose K consecutive 3D GPU LiDAR sub-sweeps (sim_ns, Nx3 float32 xyz) into one
    rolling-shutter distorted 3D pointcloud with columns [x, y, z, time_s].

    Each sub-sweep m in [0..K-1] supplies points whose azimuth angle phi = atan2(y, x)
    lies in sector [-pi + 2*pi*m/K, -pi + 2*pi*(m+1)/K), tagged with exact time offset
    (sim_ns_m - sim_ns_0) * 1e-9 s for 3D LIO/SLAM motion deskewing.
    """
    if not sub_clouds:
        return np.zeros((0, 4), dtype=np.float32), 0, 0
    k = len(sub_clouds)
    t0_ns = int(sub_clouds[0][0])
    t_end_ns = int(sub_clouds[-1][0])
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
        if range_bias_m != 0.0:
            norms = np.linalg.norm(sector_pts, axis=1, keepdims=True)
            nonzero = norms[:, 0] > 1e-6
            sector_pts = sector_pts.copy()
            sector_pts[nonzero] += sector_pts[nonzero] * (range_bias_m / norms[nonzero])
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
    from std_msgs.msg import String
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
        range_bias_m=args.range_bias_m,
        range_bias_rw_std=args.range_bias_rw_std,
        range_bias_corr_time_s=args.range_bias_corr_time_s,
        range_noise_per_m=args.range_noise_per_m,
        heavy_tail_prob=args.heavy_tail_prob,
        heavy_tail_std_m=args.heavy_tail_std_m,
        edge_veiling_prob=args.edge_veiling_prob,
        burst_dropout_prob=args.burst_dropout_prob,
        burst_dropout_max_len=args.burst_dropout_max_len,
        dropout_prob=args.dropout_prob,
        grazing_noise_scale_m=args.grazing_noise_scale_m,
        grazing_grad_threshold=args.grazing_grad_threshold,
        grazing_dropout_prob=args.grazing_dropout_prob,
        stray_clutter_prob=args.stray_clutter_prob,
        stray_clutter_min_range_m=args.stray_clutter_min_range_m,
        stray_clutter_max_range_m=args.stray_clutter_max_range_m,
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
            self._last_sim_ns = 0
            self.get_logger().info(
                f"[GpuLidarComposer] id={cfg.sensor_id} raw={args.raw_topic} out={args.out_topic} "
                f"alias={args.ros2_alias_topic or '-'} gzs1_port={args.gzs1_port} "
                f"beams={cfg.num_beams} rate={cfg.scan_rate_hz}Hz sub_sweeps={cfg.sub_sweeps_per_rev} "
                f"active_captures={composer.active_captures} sweep={cfg.sweep_direction} "
                f"upside_down={cfg.upside_down} bias_rw={cfg.range_bias_rw_std}m/sqrt(s)"
            )

        def _on_fault(self, msg: String) -> None:
            composer.apply_fault_command(msg.data, self._last_sim_ns)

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

            # 1. Publish ROS 2 LaserScan (REP-117: stamp = beam 0 sim time, time_increment > 0).
            dur_ns = max(0, composed.sim_end_ns - composed.sim_start_ns)
            n = composed.ranges_m.size
            time_inc_s = (dur_ns * 1e-9 / float(n - 1)) if n > 1 else 0.0
            signed_step = float(composed.sweep_direction) * composed.angle_increment_rad

            out_msg = LaserScan()
            out_msg.header.stamp.sec = int(composed.sim_start_ns // 1_000_000_000)
            out_msg.header.stamp.nanosec = int(composed.sim_start_ns % 1_000_000_000)
            out_msg.header.frame_id = composed.frame_id
            out_msg.angle_min = float(composed.angle_min_rad)
            out_msg.angle_increment = float(signed_step)
            out_msg.angle_max = float(composed.angle_min_rad + (n - 1) * signed_step)
            out_msg.time_increment = float(time_inc_s)
            out_msg.scan_time = float(composed.scan_period_s)
            out_msg.range_min = float(composed.range_min_m)
            out_msg.range_max = float(composed.range_max_m)
            ros_ranges = np.where(composed.ranges_m > 0.0, composed.ranges_m, np.inf).astype(np.float32)
            out_msg.ranges = ros_ranges.tolist()
            out_msg.intensities = composed.intensities.tolist()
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
    parser.add_argument("--range-bias-m", type=float, default=0.0)
    parser.add_argument("--range-bias-rw-std", type=float, default=0.0005)
    parser.add_argument("--range-bias-corr-time-s", type=float, default=120.0)
    parser.add_argument("--range-noise-per-m", type=float, default=0.0004)
    parser.add_argument("--heavy-tail-prob", type=float, default=0.005)
    parser.add_argument("--heavy-tail-std-m", type=float, default=0.012)
    parser.add_argument("--edge-veiling-prob", type=float, default=0.0)
    parser.add_argument("--burst-dropout-prob", type=float, default=0.001)
    parser.add_argument("--burst-dropout-max-len", type=int, default=4)
    parser.add_argument("--dropout-prob", type=float, default=0.0)
    parser.add_argument("--grazing-noise-scale-m", type=float, default=0.0)
    parser.add_argument("--grazing-grad-threshold", type=float, default=0.04)
    parser.add_argument("--grazing-dropout-prob", type=float, default=0.0)
    parser.add_argument("--stray-clutter-prob", type=float, default=0.0)
    parser.add_argument("--stray-clutter-min-range-m", type=float, default=0.25)
    parser.add_argument("--stray-clutter-max-range-m", type=float, default=4.0)
    parser.add_argument("--seed", type=int, default=1398228304)
    args = parser.parse_args(argv)
    return _run_ros2_node(args)


if __name__ == "__main__":
    sys.exit(main())
