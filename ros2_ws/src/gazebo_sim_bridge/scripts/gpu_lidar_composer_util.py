"""Configuration, rate scaling, seam despiking, and 3D sector stitching helpers for GPU LiDAR."""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np

from gpu_lidar_realism import PoseHistory2D


@dataclass
class ComposerConfig:
    sensor_id: int = 0
    frame_id: str = "lidar_0_link"
    num_beams: int = 811
    fov_min_deg: float = -45.0
    fov_max_deg: float = 225.0
    scan_start_device_deg: Optional[float] = None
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
    wall_texture_std_m: float = 0.0
    wall_texture_corr_len_m: float = 0.25
    range_scatter_hump_enabled: bool = False
    range_scatter_hump_peak_std_m: float = 0.036
    range_scatter_hump_peak_range_m: float = 1.14
    range_scatter_hump_log_width: float = 0.24
    range_scatter_hump_floor_std_m: float = 0.0008
    range_scatter_hump_r2_coeff: float = 0.0033
    range_scatter_hump_patch_log_std: float = 0.78
    range_scatter_hump_spatial_corr: float = 0.90
    heavy_tail_prob: float = 0.005
    heavy_tail_std_m: float = 0.012
    edge_veiling_prob: float = 0.0
    edge_jump_m: float = 0.25
    edge_stray_prob: float = 0.0
    edge_stray_jump_m: float = 0.25
    edge_stray_offset_min_m: float = 0.13
    edge_stray_offset_max_m: float = 0.45
    stray_min_range_m: float = 0.0
    edge_spot_enabled: bool = False
    edge_spot_half_div_rad: float = 0.0072
    edge_spot_half_aperture_m: float = 0.0035
    edge_spot_jump_m: float = 0.25
    edge_spot_u_cutoff: float = 1.25
    edge_spot_peak_prob: float = 0.70
    edge_spot_sigma_u: float = 0.50
    edge_spot_temporal_corr: float = 0.88
    edge_spot_val_temporal_corr: float = 0.96
    edge_spot_spatial_val_corr: float = 0.94
    edge_spot_short_prob_near: float = 0.43
    edge_spot_short_decay_r_m: float = 2.0
    edge_spot_short_walk_min_m: float = 0.05
    edge_spot_short_walk_max_m: float = 0.40
    edge_spot_refl_log_mean: float = -0.8
    edge_spot_refl_log_std: float = 1.2
    edge_spot_short_motion_v_mps: float = 0.0
    edge_spot_short_motion_w_radps: float = 0.0
    edge_spot_stationary_prob_scale: float = 1.0
    edge_spot_beam_corr: float = 0.0
    edge_spot_val_beam_corr: float = -1.0
    edge_spot_beam_corr_ratio_mid: float = 0.0
    edge_spot_beam_corr_ratio_width: float = 0.20
    edge_spot_range_power: float = 2.0
    edge_spot_short_step_peak_m: float = 0.0
    edge_spot_short_step_sigma_m: float = 0.65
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
    bounded_period_jitter: bool = False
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




def build_composer_arg_parser(description: str | None = None) -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=description)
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
    parser.add_argument("--scan-start-device-deg", type=float, default=None)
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
    parser.add_argument("--stray-min-range-m", type=float, default=0.0)
    parser.add_argument("--edge-spot-enabled", action="store_true")
    parser.add_argument("--edge-spot-half-div-rad", type=float, default=0.0072)
    parser.add_argument("--edge-spot-half-aperture-m", type=float, default=0.0035)
    parser.add_argument("--edge-spot-jump-m", type=float, default=0.25)
    parser.add_argument("--edge-spot-u-cutoff", type=float, default=1.25)
    parser.add_argument("--edge-spot-peak-prob", type=float, default=0.70)
    parser.add_argument("--edge-spot-sigma-u", type=float, default=0.50)
    parser.add_argument("--edge-spot-temporal-corr", type=float, default=0.88)
    parser.add_argument("--edge-spot-val-temporal-corr", type=float, default=0.96)
    parser.add_argument("--range-scatter-hump-enabled", type=str, default="false")
    parser.add_argument("--wall-texture-std-m", type=float, default=0.0)
    parser.add_argument("--wall-texture-corr-len-m", type=float, default=0.25)
    parser.add_argument("--range-scatter-hump-peak-std-m", type=float, default=0.036)
    parser.add_argument("--range-scatter-hump-peak-range-m", type=float, default=1.14)
    parser.add_argument("--range-scatter-hump-log-width", type=float, default=0.24)
    parser.add_argument("--range-scatter-hump-floor-std-m", type=float, default=0.0008)
    parser.add_argument("--range-scatter-hump-r2-coeff", type=float, default=0.0033)
    parser.add_argument("--range-scatter-hump-patch-log-std", type=float, default=0.78)
    parser.add_argument("--range-scatter-hump-spatial-corr", type=float, default=0.90)
    parser.add_argument("--edge-spot-spatial-val-corr", type=float, default=0.94)
    parser.add_argument("--edge-spot-short-prob-near", type=float, default=0.43)
    parser.add_argument("--edge-spot-short-decay-r-m", type=float, default=2.0)
    parser.add_argument("--edge-spot-short-walk-min-m", type=float, default=0.05)
    parser.add_argument("--edge-spot-short-walk-max-m", type=float, default=0.40)
    parser.add_argument("--edge-spot-refl-log-mean", type=float, default=-0.8)
    parser.add_argument("--edge-spot-refl-log-std", type=float, default=1.2)
    parser.add_argument("--edge-spot-short-motion-v-mps", type=float, default=0.0)
    parser.add_argument("--edge-spot-short-motion-w-radps", type=float, default=0.0)
    parser.add_argument("--edge-spot-stationary-prob-scale", type=float, default=1.0)
    parser.add_argument("--edge-spot-beam-corr", type=float, default=0.0)
    parser.add_argument("--edge-spot-val-beam-corr", type=float, default=-1.0)
    parser.add_argument("--edge-spot-beam-corr-ratio-mid", type=float, default=0.0)
    parser.add_argument("--edge-spot-beam-corr-ratio-width", type=float, default=0.20)
    parser.add_argument("--edge-spot-range-power", type=float, default=2.0)
    parser.add_argument("--edge-spot-short-step-peak-m", type=float, default=0.0)
    parser.add_argument("--edge-spot-short-step-sigma-m", type=float, default=0.65)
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
    parser.add_argument("--bounded-period-jitter", action="store_true")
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
    parser.add_argument("--use-sim-time-clock", action="store_true")
    parser.add_argument("--seed", type=int, default=1398228304)
    return parser
