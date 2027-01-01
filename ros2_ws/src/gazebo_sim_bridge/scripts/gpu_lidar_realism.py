"""GPU 2D LiDAR continuous SE(2) motion reprojection, physical intensity, edge stray, and ghost parity.

Matches C++ SweptLidarNoiseModel.h and SweptLidarGhostModel.h formulas so the OGRE2 gpu_lidar
backend shares identical sensor realism and bug-fix behavior with CPU SweptLidarPlugin.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import queue
import threading
from typing import Optional

import numpy as np


from gpu_lidar_ghosts import (
    AsyncJsonlWriter,
    GpuLidarGhostTracker,
    LidarGhostCommand,
    _ActiveGhost,
    parse_lidar_ghost_command,
)
from gpu_lidar_types import (
    Pose2D,
    _K_GHOST_SEED_SALT,
    _K_ROTOR_SEED_SALT,
    _TWO_PI,
    derive_sub_seed,
    wrap_pi,
    wrap_pi_array,
)

def parse_beam_bearing_bias_knots(spec: str) -> tuple[np.ndarray, np.ndarray]:
    """Parse 'angle_deg:bias_deg,...' knot table into sorted (angles_deg, biases_deg) float64 arrays."""
    raw = (spec or "").strip()
    if not raw:
        return np.empty(0, dtype=np.float64), np.empty(0, dtype=np.float64)
    pairs: list[tuple[float, float]] = []
    for tok in raw.replace(",", " ").split():
        if ":" not in tok:
            raise ValueError(f"invalid beam_bearing_bias_deg token '{tok}' (expected angle_deg:bias_deg)")
        a_str, b_str = tok.split(":", 1)
        ang = float(a_str)
        bias = float(b_str)
        if not (math.isfinite(ang) and math.isfinite(bias)) or abs(bias) > 10.0:
            raise ValueError(f"out-of-range beam_bearing_bias_deg knot '{tok}'")
        pairs.append((ang, bias))
    pairs.sort(key=lambda item: item[0])
    for i in range(1, len(pairs)):
        if abs(pairs[i][0] - pairs[i - 1][0]) <= 1e-9:
            raise ValueError(f"duplicate beam_bearing_bias_deg knot angle {pairs[i][0]}")
    angles = np.array([p[0] for p in pairs], dtype=np.float64)
    biases = np.array([p[1] for p in pairs], dtype=np.float64)
    return angles, biases


def evaluate_beam_bearing_bias_rad(
    dev_bearings_rad: np.ndarray,
    angle_min_rad: float,
    bearing_scale_error: float = 0.0,
    knots: Optional[tuple[np.ndarray, np.ndarray]] = None,
) -> np.ndarray:
    """Evaluate per-beam bearing distortion [rad] matching SweptLidarNoiseModel::evaluateBeamBearingBiasRad."""
    has_knots = knots is not None and knots[0].size > 0
    if bearing_scale_error == 0.0 and not has_knots:
        return np.zeros_like(dev_bearings_rad, dtype=np.float64)
    delta_rad = np.zeros_like(dev_bearings_rad, dtype=np.float64)
    if bearing_scale_error != 0.0:
        delta_rad = delta_rad + float(bearing_scale_error) * (dev_bearings_rad - float(angle_min_rad))
    if has_knots:
        assert knots is not None
        knot_angles_deg, knot_biases_deg = knots
        dev_deg = np.degrees(dev_bearings_rad)
        out_of_range = (dev_deg < -180.0) | (dev_deg > 180.0)
        if np.any(out_of_range):
            dev_deg = np.array(dev_deg, dtype=np.float64, copy=True)
            wrapped = ((dev_deg[out_of_range] + 180.0) % 360.0) - 180.0
            wrapped[wrapped <= -180.0] = 180.0
            dev_deg[out_of_range] = wrapped
        bias_deg = np.interp(dev_deg, knot_angles_deg, knot_biases_deg)
        delta_rad = delta_rad + np.radians(bias_deg)
    return delta_rad


def compute_jittered_period_ns(
    nominal_period_ns: int,
    period_jitter_std_s: float,
    z_standard_normal: float,
) -> int:
    """Perturb one revolution period [ns] matching SweptLidarNoiseModel::computeJitteredScanPeriodNs."""
    if nominal_period_ns <= 0 or not math.isfinite(period_jitter_std_s) or period_jitter_std_s <= 0.0:
        return nominal_period_ns
    z = z_standard_normal if math.isfinite(z_standard_normal) else 0.0
    nominal_s = float(nominal_period_ns) * 1e-9
    max_abs_s = min(3.0 * period_jitter_std_s, 0.15 * nominal_s)
    delta_s = max(-max_abs_s, min(max_abs_s, period_jitter_std_s * z))
    jitter_ns = int(round(delta_s * 1e9))
    return max(1_000_000, nominal_period_ns + jitter_ns)


def compute_bounded_crystal_phase_offset_ns(
    nominal_period_ns: int,
    period_jitter_std_s: float,
    z_standard_normal: float,
) -> int:
    """Bounded crystal-clock phase offset [ns] matching computeBoundedCrystalPhaseOffsetNs."""
    if nominal_period_ns <= 0 or not math.isfinite(period_jitter_std_s) or period_jitter_std_s <= 0.0:
        return 0
    z = z_standard_normal if math.isfinite(z_standard_normal) else 0.0
    sigma_phi = period_jitter_std_s * 0.7071067811865475
    nominal_s = float(nominal_period_ns) * 1e-9
    max_abs_s = min(3.0 * sigma_phi, 0.15 * nominal_s)
    delta_s = max(-max_abs_s, min(max_abs_s, sigma_phi * z))
    return int(round(delta_s * 1e9))


class PoseHistory2D:
    """Bounded sim-time pose ring buffer storing world_T_lidar composed from world_T_base * base_T_lidar.

    Uses preallocated contiguous double-capacity NumPy arrays with incremental yaw unwrapping on
    ingest so vectorized batch queries take zero-copy views with zero per-call array rebuilds.
    """

    def __init__(
        self,
        base_t_lidar_x_m: float = 0.0,
        base_t_lidar_y_m: float = 0.0,
        base_yaw_lidar_rad: float = 0.0,
        maxlen: int = 256,
    ) -> None:
        self._base_t_lidar_x_m = float(base_t_lidar_x_m)
        self._base_t_lidar_y_m = float(base_t_lidar_y_m)
        self._base_yaw_lidar_rad = float(base_yaw_lidar_rad)
        self._cap = max(8, int(maxlen))
        buf_cap = self._cap * 2
        self._ts = np.empty(buf_cap, dtype=np.int64)
        self._x = np.empty(buf_cap, dtype=np.float64)
        self._y = np.empty(buf_cap, dtype=np.float64)
        self._yaw = np.empty(buf_cap, dtype=np.float64)
        self._unwrapped_yaw = np.empty(buf_cap, dtype=np.float64)
        self._vx = np.empty(buf_cap, dtype=np.float64)
        self._vy = np.empty(buf_cap, dtype=np.float64)
        self._wz = np.empty(buf_cap, dtype=np.float64)
        self._head = 0
        self._tail = 0

    def reset(self) -> None:
        self._head = 0
        self._tail = 0

    def __len__(self) -> int:
        return self._tail - self._head

    def latest_world_T_lidar(self) -> Optional[Pose2D]:
        if self._tail == self._head:
            return None
        last = self._tail - 1
        return Pose2D(float(self._x[last]), float(self._y[last]), float(self._yaw[last]))

    def ingest_base_pose(
        self,
        sim_ns: int,
        world_t_base_x_m: float,
        world_t_base_y_m: float,
        world_yaw_base_rad: float,
        base_vx_mps: float = 0.0,
        base_vy_mps: float = 0.0,
        base_wz_rad_s: float = 0.0,
    ) -> None:
        if sim_ns < 0:
            return
        if not all(
            math.isfinite(v)
            for v in (world_t_base_x_m, world_t_base_y_m, world_yaw_base_rad, base_vx_mps, base_vy_mps, base_wz_rad_s)
        ):
            return
        sim_ns_i = int(sim_ns)
        if self._tail > self._head:
            last_t = int(self._ts[self._tail - 1])
            if sim_ns_i < last_t:
                self._head = 0
                self._tail = 0
            elif sim_ns_i == last_t:
                self._tail -= 1

        c_b = math.cos(world_yaw_base_rad)
        s_b = math.sin(world_yaw_base_rad)
        world_lever_x = c_b * self._base_t_lidar_x_m - s_b * self._base_t_lidar_y_m
        world_lever_y = s_b * self._base_t_lidar_x_m + c_b * self._base_t_lidar_y_m
        world_t_lidar_x = world_t_base_x_m + world_lever_x
        world_t_lidar_y = world_t_base_y_m + world_lever_y
        world_yaw_lidar = wrap_pi(world_yaw_base_rad + self._base_yaw_lidar_rad)

        world_vx_base = c_b * base_vx_mps - s_b * base_vy_mps
        world_vy_base = s_b * base_vx_mps + c_b * base_vy_mps
        world_vx_lidar = world_vx_base - base_wz_rad_s * world_lever_y
        world_vy_lidar = world_vy_base + base_wz_rad_s * world_lever_x

        if self._tail > self._head:
            prev_u = float(self._unwrapped_yaw[self._tail - 1])
            unwrapped_yaw = prev_u + wrap_pi(world_yaw_lidar - prev_u)
        else:
            unwrapped_yaw = world_yaw_lidar

        if self._tail - self._head == self._cap:
            self._head += 1
        if self._tail == self._cap * 2:
            n = self._tail - self._head
            h = self._head
            t = self._tail
            self._ts[:n] = self._ts[h:t]
            self._x[:n] = self._x[h:t]
            self._y[:n] = self._y[h:t]
            self._yaw[:n] = self._yaw[h:t]
            self._unwrapped_yaw[:n] = self._unwrapped_yaw[h:t]
            self._vx[:n] = self._vx[h:t]
            self._vy[:n] = self._vy[h:t]
            self._wz[:n] = self._wz[h:t]
            self._head = 0
            self._tail = n

        idx = self._tail
        self._ts[idx] = sim_ns_i
        self._x[idx] = world_t_lidar_x
        self._y[idx] = world_t_lidar_y
        self._yaw[idx] = world_yaw_lidar
        self._unwrapped_yaw[idx] = unwrapped_yaw
        self._vx[idx] = world_vx_lidar
        self._vy[idx] = world_vy_lidar
        self._wz[idx] = base_wz_rad_s
        self._tail = idx + 1

    def sample_world_T_lidar(
        self,
        target_sim_ns: int,
        max_interp_gap_ns: int = 100_000_000,
        max_extrap_ns: int = 25_000_000,
    ) -> Optional[Pose2D]:
        h = self._head
        t = self._tail
        if t == h:
            return None
        t0 = int(self._ts[h])
        t_last = int(self._ts[t - 1])
        if target_sim_ns < t0:
            dt_ns = target_sim_ns - t0
            if -dt_ns > max_extrap_ns:
                return None
            dt_s = float(dt_ns) * 1e-9
            return Pose2D(
                float(self._x[h]) + float(self._vx[h]) * dt_s,
                float(self._y[h]) + float(self._vy[h]) * dt_s,
                wrap_pi(float(self._yaw[h]) + float(self._wz[h]) * dt_s),
            )
        if target_sim_ns >= t_last:
            dt_ns = target_sim_ns - t_last
            if dt_ns > max_extrap_ns:
                return None
            dt_s = float(dt_ns) * 1e-9
            last = t - 1
            return Pose2D(
                float(self._x[last]) + float(self._vx[last]) * dt_s,
                float(self._y[last]) + float(self._vy[last]) * dt_s,
                wrap_pi(float(self._yaw[last]) + float(self._wz[last]) * dt_s),
            )

        ts = self._ts[h:t]
        hi_rel = int(np.searchsorted(ts, target_sim_ns, side="right"))
        lo = h + hi_rel - 1
        hi = h + hi_rel
        span = int(self._ts[hi]) - int(self._ts[lo])
        if span <= 0 or span > max_interp_gap_ns:
            return None
        alpha = float(target_sim_ns - int(self._ts[lo])) / float(span)
        x = float(self._x[lo]) + alpha * (float(self._x[hi]) - float(self._x[lo]))
        y = float(self._y[lo]) + alpha * (float(self._y[hi]) - float(self._y[lo]))
        u0 = float(self._unwrapped_yaw[lo])
        u1 = float(self._unwrapped_yaw[hi])
        return Pose2D(x, y, wrap_pi(u0 + alpha * (u1 - u0)))

    def sample_batch_world_T_lidar(
        self,
        target_sim_ns_arr: np.ndarray,
        max_interp_gap_ns: int = 100_000_000,
        max_extrap_ns: int = 25_000_000,
    ) -> Optional[tuple[np.ndarray, np.ndarray, np.ndarray]]:
        """Vectorized pose sampling returning (world_x, world_y, world_yaw) or None if out of window."""
        h = self._head
        t = self._tail
        if t == h or target_sim_ns_arr.size == 0:
            return None
        ts = self._ts[h:t]
        xs = self._x[h:t]
        ys = self._y[h:t]
        yaws_u = self._unwrapped_yaw[h:t]

        t_min = int(target_sim_ns_arr.min())
        t_max = int(target_sim_ns_arr.max())
        if t_min < int(ts[0]) - max_extrap_ns or t_max > int(ts[-1]) + max_extrap_ns:
            return None

        idx_hi = np.searchsorted(ts, target_sim_ns_arr, side="right")
        n_buf = ts.size
        out_x = np.empty(target_sim_ns_arr.size, dtype=np.float64)
        out_y = np.empty(target_sim_ns_arr.size, dtype=np.float64)
        out_yaw = np.empty(target_sim_ns_arr.size, dtype=np.float64)

        before = idx_hi == 0
        after = idx_hi >= n_buf
        mid = ~(before | after)

        if np.any(before):
            dt_s = (target_sim_ns_arr[before] - ts[0]).astype(np.float64) * 1e-9
            out_x[before] = float(self._x[h]) + float(self._vx[h]) * dt_s
            out_y[before] = float(self._y[h]) + float(self._vy[h]) * dt_s
            out_yaw[before] = wrap_pi_array(float(self._yaw[h]) + float(self._wz[h]) * dt_s)

        if np.any(after):
            last = t - 1
            dt_s = (target_sim_ns_arr[after] - ts[-1]).astype(np.float64) * 1e-9
            out_x[after] = float(self._x[last]) + float(self._vx[last]) * dt_s
            out_y[after] = float(self._y[last]) + float(self._vy[last]) * dt_s
            out_yaw[after] = wrap_pi_array(float(self._yaw[last]) + float(self._wz[last]) * dt_s)

        if np.any(mid):
            i1 = idx_hi[mid]
            i0 = i1 - 1
            spans = ts[i1] - ts[i0]
            if np.any(spans <= 0) or np.any(spans > max_interp_gap_ns):
                return None
            alpha = (target_sim_ns_arr[mid] - ts[i0]).astype(np.float64) / spans.astype(np.float64)
            out_x[mid] = xs[i0] + alpha * (xs[i1] - xs[i0])
            out_y[mid] = ys[i0] + alpha * (ys[i1] - ys[i0])
            out_yaw[mid] = wrap_pi_array(yaws_u[i0] + alpha * (yaws_u[i1] - yaws_u[i0]))

        return out_x, out_y, out_yaw


def reproject_sector_beams_se2(
    raw_arr: np.ndarray,
    raw_angle_min: float,
    raw_angle_inc: float,
    full_circle: bool,
    phys_bearings_sec: np.ndarray,
    world_T_lidar_tm: Pose2D,
    world_x_ti: np.ndarray,
    world_y_ti: np.ndarray,
    world_yaw_ti: np.ndarray,
    min_range_m: float,
    max_range_m: float,
    edge_jump_m: float,
    beam_angle_jitter_rad: float = 0.0,
    rng: Optional[np.random.Generator] = None,
) -> np.ndarray:
    """Reproject one OGRE2 snapshot (at t_m) to each beam's continuous firing pose world_T_lidar(t_i).

    Uses 2D ray-segment intersection against adjacent smooth raw hits in lidar(t_m) frame so both
    fast rotation and translation produce sub-millimeter physically accurate rolling-shutter ranges.
    """
    m = phys_bearings_sec.size
    raw_len = raw_arr.size
    if m == 0 or raw_len == 0 or abs(raw_angle_inc) < 1e-12:
        return np.zeros(m, dtype=np.float32)

    phi_i = phys_bearings_sec
    if beam_angle_jitter_rad > 0.0 and rng is not None:
        phi_i = phi_i + rng.standard_normal(m) * beam_angle_jitter_rad

    # Express lidar(t_i) pose in lidar(t_m) frame: lidar_tm_T_lidar_ti = inv(world_T_lidar_tm) * world_T_lidar_ti.
    c_m = math.cos(world_T_lidar_tm.yaw_rad)
    s_m = math.sin(world_T_lidar_tm.yaw_rad)
    dx_w = world_x_ti - world_T_lidar_tm.x_m
    dy_w = world_y_ti - world_T_lidar_tm.y_m
    lidar_tm_o_x = c_m * dx_w + s_m * dy_w
    lidar_tm_o_y = -s_m * dx_w + c_m * dy_w
    lidar_tm_yaw_ti = wrap_pi_array(world_yaw_ti - world_T_lidar_tm.yaw_rad)

    phi_d = phi_i + lidar_tm_yaw_ti
    lidar_tm_d_x = np.cos(phi_d)
    lidar_tm_d_y = np.sin(phi_d)

    def _bearing_to_float_idx(ang: np.ndarray) -> np.ndarray:
        rel = ang - raw_angle_min
        if full_circle:
            rel = np.mod(rel, _TWO_PI)
        return rel / raw_angle_inc

    # Initial raw lookup + one Newton refinement step for sensor translation o_tm.
    f0 = _bearing_to_float_idx(phi_d)
    j_init = np.rint(f0).astype(np.int32)
    j_init = np.mod(j_init, raw_len) if full_circle else np.clip(j_init, 0, raw_len - 1)
    r_init = raw_arr[j_init].astype(np.float64)
    has_r_init = np.isfinite(r_init) & (r_init >= min_range_m) & (r_init <= max_range_m)

    phi_est = phi_d.copy()
    if np.any(has_r_init):
        qx = lidar_tm_o_x[has_r_init] + r_init[has_r_init] * lidar_tm_d_x[has_r_init]
        qy = lidar_tm_o_y[has_r_init] + r_init[has_r_init] * lidar_tm_d_y[has_r_init]
        phi_est[has_r_init] = np.arctan2(qy, qx)

    f_est = _bearing_to_float_idx(phi_est)
    j0 = np.floor(f_est).astype(np.int32)
    if full_circle:
        j0 = np.mod(j0, raw_len)
        j1 = np.mod(j0 + 1, raw_len)
        j_near = np.mod(np.rint(f_est).astype(np.int32), raw_len)
    else:
        j0 = np.clip(j0, 0, max(0, raw_len - 2))
        j1 = np.clip(j0 + 1, 0, raw_len - 1)
        j_near = np.clip(np.rint(f_est).astype(np.int32), 0, raw_len - 1)

    r0 = raw_arr[j0].astype(np.float64)
    r1 = raw_arr[j1].astype(np.float64)
    valid0 = np.isfinite(r0) & (r0 >= min_range_m) & (r0 <= max_range_m)
    valid1 = np.isfinite(r1) & (r1 >= min_range_m) & (r1 <= max_range_m)
    smooth = valid0 & valid1 & (np.abs(r1 - r0) < edge_jump_m)

    # Fallback: nearest raw hit shifted by translational projection along beam.
    r_near = raw_arr[j_near].astype(np.float64)
    valid_near = np.isfinite(r_near) & (r_near >= min_range_m) & (r_near <= max_range_m)
    proj = lidar_tm_o_x * lidar_tm_d_x + lidar_tm_o_y * lidar_tm_d_y
    out = np.where(valid_near, r_near - proj, 0.0)

    if np.any(smooth):
        ang0 = raw_angle_min + j0[smooth].astype(np.float64) * raw_angle_inc
        ang1 = raw_angle_min + j1[smooth].astype(np.float64) * raw_angle_inc
        p0x = r0[smooth] * np.cos(ang0)
        p0y = r0[smooth] * np.sin(ang0)
        p1x = r1[smooth] * np.cos(ang1)
        p1y = r1[smooth] * np.sin(ang1)
        ex = p1x - p0x
        ey = p1y - p0y
        dx = lidar_tm_d_x[smooth]
        dy = lidar_tm_d_y[smooth]
        diffx = p0x - lidar_tm_o_x[smooth]
        diffy = p0y - lidar_tm_o_y[smooth]
        denom = dx * ey - dy * ex
        good_den = np.abs(denom) > 1e-9
        safe_den = np.where(good_den, denom, 1.0)
        s = (diffx * ey - diffy * ex) / safe_den
        u = (diffx * dy - diffy * dx) / safe_den
        hit = good_den & (u >= -0.5) & (u <= 1.5) & (s >= min_range_m) & (s <= max_range_m)
        idx_sm = np.nonzero(smooth)[0]
        out[idx_sm] = np.where(hit, s, out[idx_sm])

    bad = (~np.isfinite(out)) | (out < min_range_m) | (out > max_range_m)
    out[bad] = 0.0
    return out.astype(np.float32)


def sample_raw_with_jitter(
    raw_arr: np.ndarray,
    raw_angle_min: float,
    raw_angle_inc: float,
    full_circle: bool,
    phys_bearings_sec: np.ndarray,
    beam_angle_jitter_rad: float,
    rng: np.random.Generator,
) -> np.ndarray:
    """Resample raw GPU beams at phys_bearings_sec + N(0, beam_angle_jitter_rad)."""
    raw_len = raw_arr.size
    if raw_len <= 1 or abs(raw_angle_inc) < 1e-12:
        return np.zeros(phys_bearings_sec.size, dtype=np.float32)
    jittered = phys_bearings_sec + rng.standard_normal(phys_bearings_sec.size) * beam_angle_jitter_rad
    rel = jittered - raw_angle_min
    if full_circle:
        rel = np.mod(rel, _TWO_PI)
    j = np.rint(rel / raw_angle_inc).astype(np.int32)
    j = np.mod(j, raw_len) if full_circle else np.clip(j, 0, raw_len - 1)
    return raw_arr[j]


def apply_edge_stray_pass(
    out: np.ndarray,
    min_range_m: float,
    max_range_m: float,
    edge_stray_prob: float,
    edge_stray_jump_m: float,
    edge_stray_offset_min_m: float,
    edge_stray_offset_max_m: float,
    rng: np.random.Generator,
    stray_min_range_m: float = 0.0,
) -> None:
    """In-place near-edge stray perturbation matching SweptLidarNoiseModel::applyEdgeStrayPass."""
    if edge_stray_prob <= 0.0 or out.size < 2:
        return
    orig = out.copy()
    valid = orig > 0.0
    both = valid[:-1] & valid[1:]
    diff_lr = orig[:-1] - orig[1:]
    has_far = np.zeros(out.size, dtype=bool)
    has_near = np.zeros(out.size, dtype=bool)
    has_far[1:] |= both & (diff_lr >= edge_stray_jump_m)
    has_near[1:] |= both & (-diff_lr >= edge_stray_jump_m)
    has_far[:-1] |= both & (-diff_lr >= edge_stray_jump_m)
    has_near[:-1] |= both & (diff_lr >= edge_stray_jump_m)

    cand_idx = np.nonzero(valid & (has_far | has_near))[0]
    if cand_idx.size == 0:
        return
    hit_idx = cand_idx[rng.random(cand_idx.size) < edge_stray_prob]
    if hit_idx.size == 0:
        return
    lo_off = max(0.0, float(edge_stray_offset_min_m))
    hi_off = max(lo_off, float(edge_stray_offset_max_m))
    delta = lo_off + (hi_off - lo_off) * rng.random(hit_idx.size)
    r_h = orig[hit_idx]
    pert = np.where(has_far[hit_idx], r_h + delta, r_h - delta)
    ok = (pert >= min_range_m) & (pert <= max_range_m)
    if stray_min_range_m > 0.0:
        ok &= pert >= stray_min_range_m
    if np.any(ok):
        out[hit_idx[ok]] = pert[ok]


class FiniteSpotEdgeState:
    """Persistent per-beam AR(1) / motion-coupled state matching C++ SweptLidarNoiseModel::FiniteSpotEdgeState."""

    def __init__(self) -> None:
        self.z_fire: Optional[np.ndarray] = None
        self.z_val: Optional[np.ndarray] = None
        self.u_beam_fire: Optional[np.ndarray] = None
        self.u_beam_val: Optional[np.ndarray] = None
        self.e_fire: Optional[np.ndarray] = None
        self.e_val: Optional[np.ndarray] = None

    def reset(self) -> None:
        self.z_fire = None
        self.z_val = None
        self.u_beam_fire = None
        self.u_beam_val = None
        self.e_fire = None
        self.e_val = None


def apply_finite_spot_edge_pass(
    out: np.ndarray,
    angle_inc_rad: float,
    state: FiniteSpotEdgeState,
    rng: np.random.Generator,
    min_range_m: float,
    max_range_m: float,
    edge_spot_enabled: bool = False,
    edge_spot_half_div_rad: float = 0.0072,
    edge_spot_half_aperture_m: float = 0.0035,
    edge_spot_jump_m: float = 0.25,
    edge_spot_u_cutoff: float = 1.25,
    edge_spot_peak_prob: float = 0.70,
    edge_spot_sigma_u: float = 0.50,
    edge_spot_temporal_corr: float = 0.88,
    edge_spot_val_temporal_corr: float = 0.96,
    edge_spot_spatial_val_corr: float = 0.94,
    edge_spot_short_prob_near: float = 0.43,
    edge_spot_short_decay_r_m: float = 2.0,
    edge_spot_short_walk_min_m: float = 0.05,
    edge_spot_short_walk_max_m: float = 0.40,
    edge_spot_refl_log_mean: float = -0.8,
    edge_spot_refl_log_std: float = 1.2,
    edge_spot_short_motion_v_mps: float = 0.0,
    edge_spot_short_motion_w_radps: float = 0.0,
    edge_spot_stationary_prob_scale: float = 1.0,
    edge_spot_beam_corr: float = 0.0,
    edge_spot_val_beam_corr: float = -1.0,
    edge_spot_beam_corr_ratio_mid: float = 0.0,
    edge_spot_beam_corr_ratio_width: float = 0.20,
    edge_spot_range_power: float = 2.0,
    edge_spot_short_step_peak_m: float = 0.0,
    edge_spot_short_step_sigma_m: float = 0.65,
    edge_spot_motion_linear_s: bool = False,
    edge_spot_beam_spatial_corr: float = 0.0,
    edge_spot_val_beam_spatial_corr: float = -1.0,
    linear_speed_mps: float = 0.0,
    angular_speed_radps: float = 0.0,
) -> None:
    """In-place finite-spot edge artifact pass matching SweptLidarNoiseModel::applyFiniteSpotEdgePass.

    Consumes zero RNG draws and leaves `out` bit-identical when edge_spot_enabled is False.
    """
    if not edge_spot_enabled or out.size < 2:
        return
    dtheta = abs(float(angle_inc_rad))
    if not math.isfinite(dtheta) or dtheta <= 1e-9 or edge_spot_peak_prob <= 0.0:
        return

    v_ref = float(edge_spot_short_motion_v_mps)
    w_ref = float(edge_spot_short_motion_w_radps)
    motion_gated = (v_ref > 0.0) or (w_ref > 0.0)
    rho_beam = (
        max(0.0, min(0.9999, float(edge_spot_beam_corr)))
        if (math.isfinite(edge_spot_beam_corr) and edge_spot_beam_corr > 0.0)
        else 0.0
    )
    motion_scale = 1.0
    motion_excess = 0.0
    if motion_gated or rho_beam > 0.0:
        v = float(linear_speed_mps) if (math.isfinite(linear_speed_mps) and linear_speed_mps > 0.0) else 0.0
        w = float(angular_speed_radps) if (math.isfinite(angular_speed_radps) and angular_speed_radps > 0.0) else 0.0
        v_eff = v_ref if motion_gated else 0.05
        w_eff = w_ref if motion_gated else 0.15
        m = 0.0
        if v_eff > 0.0:
            m = max(m, v / v_eff)
        if w_eff > 0.0:
            m = max(m, w / w_eff)
        standstill_deadband = 0.05
        motion_excess = 0.0 if m <= standstill_deadband else (m - standstill_deadband)
        motion_scale = 0.0 if motion_excess <= 0.0 else max(0.0, min(1.0, motion_excess / (1.0 - standstill_deadband)))
    stat_scale = max(0.0, min(1.0, float(edge_spot_stationary_prob_scale)))
    prob_scale = (stat_scale + (1.0 - stat_scale) * motion_scale) if motion_gated else 1.0

    n = out.size
    if rho_beam > 0.0:
        rho_val = (
            max(0.0, min(0.99999, float(edge_spot_val_beam_corr)))
            if (math.isfinite(edge_spot_val_beam_corr) and edge_spot_val_beam_corr >= 0.0)
            else rho_beam
        )
        s_rhof = math.sqrt(rho_beam)
        s_1mrhof = math.sqrt(max(0.0, 1.0 - rho_beam))
        s_rhov = math.sqrt(rho_val)
        s_1mrhov = math.sqrt(max(0.0, 1.0 - rho_val))
        rho_sf = max(0.0, min(0.999, float(edge_spot_beam_spatial_corr))) if math.isfinite(edge_spot_beam_spatial_corr) else 0.0
        rho_sv = (
            max(0.0, min(0.999, float(edge_spot_val_beam_spatial_corr)))
            if (math.isfinite(edge_spot_val_beam_spatial_corr) and edge_spot_val_beam_spatial_corr >= 0.0)
            else rho_sf
        )
        def _draw_beam_field(rho_s: float) -> np.ndarray:
            eps = rng.standard_normal(n)
            if rho_s <= 0.0:
                return eps.astype(np.float32)
            s = math.sqrt(max(0.0, 1.0 - rho_s * rho_s))
            arr = np.empty(n, dtype=np.float64)
            arr[0] = eps[0]
            for idx in range(1, n):
                arr[idx] = rho_s * arr[idx - 1] + s * eps[idx]
            return arr.astype(np.float32)

        if (
            state.z_fire is None
            or state.z_val is None
            or state.u_beam_fire is None
            or state.u_beam_val is None
            or state.e_fire is None
            or state.e_val is None
            or state.z_fire.size != n
        ):
            state.u_beam_fire = _draw_beam_field(rho_sf)
            state.u_beam_val = _draw_beam_field(rho_sv)
            state.e_fire = rng.standard_normal(n).astype(np.float32)
            state.e_val = rng.standard_normal(n).astype(np.float32)
            state.z_fire = (s_rhof * state.u_beam_fire + s_1mrhof * state.e_fire).astype(np.float32)
            state.z_val = (s_rhov * state.u_beam_val + s_1mrhov * state.e_val).astype(np.float32)
        else:
            if edge_spot_motion_linear_s:
                s_beam = motion_excess / (1.0 + motion_excess)
                a_beam = math.sqrt(max(0.0, 1.0 - s_beam * s_beam))
            else:
                a_beam = max(0.0, min(1.0, 1.0 - motion_scale))
                s_beam = math.sqrt(max(0.0, 1.0 - a_beam * a_beam))
            rf = float(edge_spot_temporal_corr)
            rv = float(edge_spot_val_temporal_corr)
            sf = math.sqrt(max(0.0, 1.0 - rf * rf))
            sv = math.sqrt(max(0.0, 1.0 - rv * rv))
            if a_beam < 1.0:
                state.u_beam_fire = (a_beam * state.u_beam_fire + s_beam * _draw_beam_field(rho_sf)).astype(np.float32)
                state.u_beam_val = (a_beam * state.u_beam_val + s_beam * _draw_beam_field(rho_sv)).astype(np.float32)
            state.e_fire = (rf * state.e_fire + sf * rng.standard_normal(n)).astype(np.float32)
            state.e_val = (rv * state.e_val + sv * rng.standard_normal(n)).astype(np.float32)
            state.z_fire = (s_rhof * state.u_beam_fire + s_1mrhof * state.e_fire).astype(np.float32)
            state.z_val = (s_rhov * state.u_beam_val + s_1mrhov * state.e_val).astype(np.float32)
    elif state.z_fire is None or state.z_val is None or state.z_fire.size != n or state.z_val.size != n:
        state.z_fire = rng.standard_normal(n).astype(np.float32)
        state.z_val = rng.standard_normal(n).astype(np.float32)
    else:
        rf = float(edge_spot_temporal_corr)
        rv = float(edge_spot_val_temporal_corr)
        sf = math.sqrt(max(0.0, 1.0 - rf * rf))
        sv = math.sqrt(max(0.0, 1.0 - rv * rv))
        state.z_fire = (rf * state.z_fire + sf * rng.standard_normal(n)).astype(np.float32)
        state.z_val = (rv * state.z_val + sv * rng.standard_normal(n)).astype(np.float32)

    orig = out.copy()
    valid = np.isfinite(orig) & (orig > 0.0)
    # Sparse scan: only evaluate indices with an adjacent foreground->background jump >= edge_spot_jump_m.
    left_jump = np.zeros(n, dtype=bool)
    right_jump = np.zeros(n, dtype=bool)
    both = valid[:-1] & valid[1:]
    left_jump[1:] = both & ((orig[:-1] - orig[1:]) >= edge_spot_jump_m)
    right_jump[:-1] = both & ((orig[1:] - orig[:-1]) >= edge_spot_jump_m)
    cand_indices = np.nonzero(left_jump | right_jump)[0]
    if cand_indices.size == 0:
        return

    inv_sqrt2 = 0.70710678118654752440
    sc = float(edge_spot_spatial_val_corr)
    sc_comp = math.sqrt(max(0.0, 1.0 - sc * sc))
    inv_sig_u = 1.0 / float(edge_spot_sigma_u)
    z_fire = state.z_fire
    z_val = state.z_val
    use_ratio_mod = (
        rho_beam > 0.0
        and math.isfinite(edge_spot_beam_corr_ratio_mid)
        and edge_spot_beam_corr_ratio_mid > 0.0
        and math.isfinite(edge_spot_beam_corr_ratio_width)
        and edge_spot_beam_corr_ratio_width > 0.0
    )
    u_beam_fire = state.u_beam_fire if use_ratio_mod else None
    e_fire = state.e_fire if use_ratio_mod else None

    for i_np in cand_indices:
        i = int(i_np)
        rn = float(orig[i])
        half_spot = edge_spot_half_div_rad + edge_spot_half_aperture_m / max(rn, min_range_m)
        max_steps = min(8, int(math.floor(edge_spot_u_cutoff * half_spot / dtheta)))
        if max_steps < 1:
            continue
        dirs = []
        if left_jump[i]:
            dirs.append(-1)
        if right_jump[i]:
            dirs.append(1)
        for dir_out in dirs:
            z_edge_val = 0.0
            for st in range(1, max_steps + 1):
                j = i + dir_out * st
                if j < 0 or j >= n:
                    break
                rf = float(orig[j])
                if not math.isfinite(rf) or rf < rn + edge_spot_jump_m:
                    break
                u = (float(st) * dtheta) / half_spot
                if u > edge_spot_u_cutoff:
                    break
                p_fire = prob_scale * edge_spot_peak_prob * math.exp(-0.5 * (u * inv_sig_u) * (u * inv_sig_u))
                z_fire_j = float(z_fire[j])
                if use_ratio_mod and u_beam_fire is not None and e_fire is not None:
                    ratio = rf / max(rn, min_range_m)
                    arg = max(
                        -40.0,
                        min(40.0, (ratio - float(edge_spot_beam_corr_ratio_mid)) / float(edge_spot_beam_corr_ratio_width)),
                    )
                    rho_eff = rho_beam / (1.0 + math.exp(arg))
                    z_fire_j = math.sqrt(rho_eff) * float(u_beam_fire[j]) + math.sqrt(max(0.0, 1.0 - rho_eff)) * float(e_fire[j])
                u_fire = 0.5 * math.erfc(-z_fire_j * inv_sqrt2)
                if u_fire >= p_fire:
                    break
                z_raw = float(z_val[j])
                z_eff = z_raw if st == 1 else (sc * z_edge_val + sc_comp * z_raw)
                if st == 1:
                    z_edge_val = z_eff
                q = 0.5 * math.erfc(-z_eff * inv_sqrt2)
                p_sh = edge_spot_short_prob_near * math.exp(-max(0.0, rn - 0.35) / edge_spot_short_decay_r_m)
                if edge_spot_short_step_peak_m > 0.0 and edge_spot_short_step_sigma_m > 0.0:
                    z_step = ((rf - rn) - float(edge_spot_short_step_peak_m)) / float(edge_spot_short_step_sigma_m)
                    p_sh *= math.exp(-0.5 * z_step * z_step)
                if p_sh > 0.0 and q < p_sh:
                    v = q / max(p_sh, 1e-6)
                    dr_walk = edge_spot_short_walk_min_m + (edge_spot_short_walk_max_m - edge_spot_short_walk_min_m) * v
                    r_new = max(min_range_m, rn - dr_walk)
                else:
                    alpha = 0.5 * math.erfc(u * inv_sqrt2)
                    v = (q - p_sh) / max(1.0 - p_sh, 1e-6)
                    log_beta = edge_spot_refl_log_mean + edge_spot_refl_log_std * (1.0 - 2.0 * v)
                    beta = math.exp(log_beta)
                    p_exp = float(edge_spot_range_power)
                    w_fg = (beta * alpha / (rn * rn)) if p_exp == 2.0 else (beta * alpha * (rn ** (-p_exp)))
                    w_bg = ((1.0 - alpha) / (rf * rf)) if p_exp == 2.0 else ((1.0 - alpha) * (rf ** (-p_exp)))
                    r_new = (w_fg * rn + w_bg * rf) / (w_fg + w_bg)
                r_new = max(min_range_m, min(max_range_m, r_new))
                if out[j] == orig[j] or r_new < out[j]:
                    out[j] = r_new


def apply_multipath_behind_pass(
    out: np.ndarray,
    intensities: Optional[np.ndarray],
    min_range_m: float,
    max_range_m: float,
    multipath_behind_prob: float,
    multipath_behind_min_m: float,
    multipath_behind_max_m: float,
    multipath_intensity_scale: float,
    normal_intensity: float,
    rng: np.random.Generator,
    stray_min_range_m: float = 0.0,
) -> None:
    """In-place behind-obstacle secondary-bounce multipath pass matching SweptLidarNoiseModel::applyMultipathBehindPass."""
    if multipath_behind_prob <= 0.0 or out.size == 0:
        return
    lo = max(0.0, float(multipath_behind_min_m))
    hi = max(lo, float(multipath_behind_max_m))
    if not (math.isfinite(lo) and math.isfinite(hi)) or hi <= 0.0:
        return
    valid = np.isfinite(out) & (out > 0.0)
    if not np.any(valid):
        return
    hit_idx = np.nonzero(valid & (rng.random(out.size) < multipath_behind_prob))[0]
    if hit_idx.size == 0:
        return
    r_mp = out[hit_idx].astype(np.float64) + (lo + (hi - lo) * rng.random(hit_idx.size))
    ok = np.isfinite(r_mp) & (r_mp >= min_range_m) & (r_mp <= max_range_m)
    if stray_min_range_m > 0.0:
        ok &= r_mp >= stray_min_range_m
    if not np.any(ok):
        return
    ok_idx = hit_idx[ok]
    out[ok_idx] = r_mp[ok]
    if intensities is not None and intensities.size == out.size:
        int_scale = max(0.01, min(1.0, float(multipath_intensity_scale)))
        base_default = float(max(0.0, normal_intensity))
        cur_i = intensities[ok_idx]
        intensities[ok_idx] = np.where(cur_i > 0.0, cur_i, base_default) * int_scale


def compute_physical_intensities(
    ranges_f32: np.ndarray,
    angle_inc_rad: float,
    edge_jump_m: float,
    normal_intensity: float,
    physical_intensity_scaling: bool,
    intensity_cos_floor: float = 0.15,
    intensity_range_atten_k: float = 0.04,
) -> np.ndarray:
    """Compute per-beam intensities matching SweptLidarNoiseModel::computeScaledRemissionIntensity."""
    valid = ranges_f32 > 0.0
    base = float(max(0.0, normal_intensity))
    if not physical_intensity_scaling or base <= 0.0:
        return np.where(valid, base, 0.0).astype(np.float32)

    r = ranges_f32.astype(np.float64)
    n = r.size
    cos_inc = np.ones(n, dtype=np.float64)
    if n >= 2 and abs(angle_inc_rad) > 1e-9:
        dtheta = abs(angle_inc_rad)
        dr_left = np.full(n, np.inf, dtype=np.float64)
        dr_right = np.full(n, np.inf, dtype=np.float64)
        dl = np.abs(r[1:] - r[:-1])
        ok_pair = valid[1:] & valid[:-1] & (dl < edge_jump_m)
        dr_left[1:] = np.where(ok_pair, dl, np.inf)
        dr_right[:-1] = np.where(ok_pair, dl, np.inf)
        best_dr = np.minimum(dr_left, dr_right)
        has_nb = valid & np.isfinite(best_dr)
        tan_inc = np.zeros(n, dtype=np.float64)
        tan_inc[has_nb] = best_dr[has_nb] / np.maximum(r[has_nb] * dtheta, 1e-4)
        cos_inc[has_nb] = 1.0 / np.sqrt(1.0 + tan_inc[has_nb] * tan_inc[has_nb])

    c_eff = np.clip(cos_inc, float(intensity_cos_floor), 1.0)
    atten = 1.0 / (1.0 + float(intensity_range_atten_k) * r * r)
    floor_val = min(base, 1.0)
    scaled = np.maximum(base * c_eff * atten, floor_val)
    return np.where(valid, scaled, 0.0).astype(np.float32)


class RangeScatterHumpState:
    """Persistent per-beam spatially correlated log-amplitude field (matches C++ RangeScatterHumpState)."""

    __slots__ = ("g_beam", "initialized")

    def __init__(self) -> None:
        self.g_beam: Optional[np.ndarray] = None
        self.initialized: bool = False

    def reset(self) -> None:
        self.g_beam = None
        self.initialized = False


def _sample_ar1_field(n: int, s_log: float, rho: float, rng: np.random.Generator) -> np.ndarray:
    out = np.zeros(n, dtype=np.float64)
    if s_log <= 0.0 or n <= 0:
        return out
    innov_s = s_log * math.sqrt(max(0.0, 1.0 - rho * rho))
    z = rng.standard_normal(n + 33)
    cur = s_log * float(z[0])
    for w in range(1, 33):
        cur = rho * cur + innov_s * float(z[w])
    for i in range(n):
        cur = rho * cur + innov_s * float(z[33 + i])
        out[i] = cur
    return out


def apply_range_scatter_hump_pass(
    out: np.ndarray,
    state: RangeScatterHumpState,
    rng: np.random.Generator,
    min_range_m: float,
    max_range_m: float,
    *,
    enabled: bool = False,
    peak_std_m: float = 0.036,
    peak_range_m: float = 1.14,
    log_width: float = 0.24,
    floor_std_m: float = 0.0008,
    r2_coeff: float = 0.0033,
    patch_log_std: float = 0.78,
    spatial_corr: float = 0.90,
    linear_speed_mps: float = 0.0,
    angular_speed_radps: float = 0.0,
    dt_s: float = 0.0,
) -> None:
    """Distance-dependent surface range scatter hump matching SweptLidarNoiseModel::applyRangeScatterHumpPass."""
    if not enabled or out.size == 0:
        return
    n = int(out.size)
    s_log = max(0.0, float(patch_log_std))
    rho = min(max(float(spatial_corr), 0.0), 0.999)

    if not state.initialized or state.g_beam is None or state.g_beam.size != n:
        state.g_beam = _sample_ar1_field(n, s_log, rho, rng)
        state.initialized = True
    elif s_log > 0.0 and math.isfinite(dt_s) and dt_s > 0.0:
        v_eff = linear_speed_mps if (math.isfinite(linear_speed_mps) and linear_speed_mps > 0.0) else 0.0
        w_eff = angular_speed_radps if (math.isfinite(angular_speed_radps) and angular_speed_radps > 0.0) else 0.0
        u_move = (v_eff * dt_s) / 0.25 + (w_eff * dt_s) / 0.25
        if u_move > 1e-6:
            alpha = math.exp(-u_move)
            beta = math.sqrt(max(0.0, 1.0 - alpha * alpha))
            g_new = _sample_ar1_field(n, s_log, rho, rng)
            state.g_beam = alpha * state.g_beam + beta * g_new

    valid = np.isfinite(out) & (out > 0.0)
    if not valid.any():
        return
    r = out[valid]
    peak_r = max(1e-6, float(peak_range_m))
    log_w = max(1e-6, float(log_width))
    log_d = np.log(r / peak_r) / log_w
    hump = float(peak_std_m) * np.exp(-0.5 * log_d * log_d)
    r2 = float(r2_coeff) * r * r
    amp = np.exp(np.clip(state.g_beam[valid], -2.2, 2.2))
    floor_s = float(floor_std_m)
    sigma = np.sqrt(floor_s * floor_s + (r2 * r2 + hump * hump) * amp * amp)
    noisy = r + rng.standard_normal(r.size) * sigma
    bad = (~np.isfinite(noisy)) | (noisy < min_range_m) | (noisy > max_range_m)
    noisy[bad] = 0.0
    out[valid] = noisy


def _hash_lattice_2d_uniform_signed(ix: np.ndarray, iy: np.ndarray, seed: int) -> np.ndarray:
    """Vectorized 64-bit SplitMix lattice hash matching LidarSurfaceTextureModel.h exactly."""
    u64 = np.uint64
    h = ix.astype(u64) * u64(0x9E3779B185EBCA87)
    h ^= iy.astype(u64) * u64(0xC2B2AE3D27D4EB4F)
    h ^= u64(seed & 0xFFFFFFFF) * u64(0x165667B19E3779F9)
    h ^= h >> u64(30)
    h *= u64(0xBF58476D1CE4E5B9)
    h ^= h >> u64(27)
    h *= u64(0x94D049BB133111EB)
    h ^= h >> u64(31)
    u01 = (h >> u64(11)).astype(np.float64) * (1.0 / 9007199254740992.0)
    return 2.0 * u01 - 1.0


def evaluate_world_surface_texture_m(
    world_hit_x_m: np.ndarray,
    world_hit_y_m: np.ndarray,
    wall_texture_std_m: float,
    wall_texture_corr_len_m: float,
    seed: int,
) -> np.ndarray:
    """Vectorized C^1 2D world-anchored wall texture matching evaluateWorldSurfaceTextureM."""
    if not math.isfinite(wall_texture_std_m) or wall_texture_std_m <= 0.0:
        return np.zeros_like(world_hit_x_m, dtype=np.float64)
    if not math.isfinite(wall_texture_corr_len_m) or wall_texture_corr_len_m <= 0.0:
        return np.zeros_like(world_hit_x_m, dtype=np.float64)
    inv_l = 1.0 / float(wall_texture_corr_len_m)
    gx = world_hit_x_m * inv_l
    gy = world_hit_y_m * inv_l
    fx0 = np.floor(gx)
    fy0 = np.floor(gy)
    ix = fx0.astype(np.int64)
    iy = fy0.astype(np.int64)
    tx = gx - fx0
    ty = gy - fy0
    sx = tx * tx * (3.0 - 2.0 * tx)
    sy = ty * ty * (3.0 - 2.0 * ty)
    u00 = _hash_lattice_2d_uniform_signed(ix, iy, seed)
    u10 = _hash_lattice_2d_uniform_signed(ix + 1, iy, seed)
    u01 = _hash_lattice_2d_uniform_signed(ix, iy + 1, seed)
    u11 = _hash_lattice_2d_uniform_signed(ix + 1, iy + 1, seed)
    row0 = u00 + sx * (u10 - u00)
    row1 = u01 + sx * (u11 - u01)
    raw = row0 + sy * (row1 - row0)
    return float(wall_texture_std_m) * (raw * 2.3316068563427586)



