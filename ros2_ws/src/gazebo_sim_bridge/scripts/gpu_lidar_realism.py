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

_TWO_PI = 2.0 * math.pi
_K_GHOST_SEED_SALT = 0x47485354
_K_ROTOR_SEED_SALT = 0x524F544F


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
        bias_deg = np.interp(dev_deg, knot_angles_deg, knot_biases_deg)
        delta_rad = delta_rad + np.radians(bias_deg)
    return delta_rad


def wrap_pi(angle_rad: float) -> float:
    w = (angle_rad + math.pi) % _TWO_PI
    return w - math.pi


def wrap_pi_array(angles_rad: np.ndarray) -> np.ndarray:
    return np.mod(angles_rad + math.pi, _TWO_PI) - math.pi


def derive_sub_seed(base_seed: int, salt: int) -> int:
    s = ((int(base_seed) & 0xFFFFFFFF) ^ (int(salt) & 0xFFFFFFFF)) & 0xFFFFFFFF
    s = ((s * 0x9E3779B1) ^ (s >> 16)) & 0xFFFFFFFF
    return s if s != 0 else 1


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


@dataclass(frozen=True)
class Pose2D:
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0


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
    if np.any(ok):
        out[hit_idx[ok]] = pert[ok]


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


@dataclass
class LidarGhostCommand:
    target_sensor_id: int = -1
    mode: str = ""  # beam|world|random_ahead|clear
    range_m: float = 0.5
    bearing_deg: float = 0.0
    world_pt_x_m: float = 0.0
    world_pt_y_m: float = 0.0
    min_range_m: float = 0.25
    max_range_m: float = 4.0
    min_bearing_deg: float = -45.0
    max_bearing_deg: float = 45.0
    clearance_m: float = 0.30
    sweeps: int = 1
    intensity: float = -1.0
    world_anchored: bool = True
    tag: str = ""


def parse_lidar_ghost_command(payload: str) -> tuple[Optional[LidarGhostCommand], str]:
    """Parse key=value ghost command string matching SweptLidarGhostModel::parseLidarGhostCommand."""
    cmd = LidarGhostCommand()
    has_range = has_bearing = has_x = has_y = False
    for tok in payload.strip().split():
        if tok == "clear":
            cmd.mode = "clear"
            continue
        if "=" not in tok:
            return None, f"invalid token '{tok}'"
        key, val = tok.split("=", 1)
        if not key or not val:
            return None, f"invalid token '{tok}'"
        try:
            if key == "sensor_id":
                v = int(val, 10)
                if v < -1 or v > 65535:
                    return None, f"invalid sensor_id={val}"
                cmd.target_sensor_id = v
            elif key == "mode":
                if val not in ("beam", "world", "random_ahead", "clear"):
                    return None, f"unknown mode={val}"
                cmd.mode = val
            elif key == "range":
                v = float(val)
                if not math.isfinite(v) or v <= 0.0:
                    return None, f"invalid range={val}"
                cmd.range_m = v
                has_range = True
            elif key == "bearing_deg":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid bearing_deg={val}"
                cmd.bearing_deg = v
                has_bearing = True
            elif key == "x":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid x={val}"
                cmd.world_pt_x_m = v
                has_x = True
            elif key == "y":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid y={val}"
                cmd.world_pt_y_m = v
                has_y = True
            elif key == "min_r":
                v = float(val)
                if not math.isfinite(v) or v <= 0.0:
                    return None, f"invalid min_r={val}"
                cmd.min_range_m = v
            elif key == "max_r":
                v = float(val)
                if not math.isfinite(v) or v <= 0.0:
                    return None, f"invalid max_r={val}"
                cmd.max_range_m = v
            elif key == "min_bearing_deg":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid min_bearing_deg={val}"
                cmd.min_bearing_deg = v
            elif key == "max_bearing_deg":
                v = float(val)
                if not math.isfinite(v):
                    return None, f"invalid max_bearing_deg={val}"
                cmd.max_bearing_deg = v
            elif key == "clearance_m":
                v = float(val)
                if not math.isfinite(v) or v < 0.0:
                    return None, f"invalid clearance_m={val}"
                cmd.clearance_m = v
            elif key == "sweeps":
                v = int(val, 10)
                if v < 1 or v > 1000:
                    return None, f"invalid sweeps={val}"
                cmd.sweeps = v
            elif key == "intensity":
                v = float(val)
                if not math.isfinite(v) or v < 0.0:
                    return None, f"invalid intensity={val}"
                cmd.intensity = v
            elif key == "world_anchored":
                if val in ("1", "true"):
                    cmd.world_anchored = True
                elif val in ("0", "false"):
                    cmd.world_anchored = False
                else:
                    return None, f"invalid world_anchored={val}"
            elif key == "tag":
                cmd.tag = "".join(c for c in val if c.isalnum() or c in "_-.")
            else:
                return None, f"unknown key '{key}'"
        except ValueError:
            return None, f"invalid {key}={val}"

    if not cmd.mode:
        return None, "missing mode"
    if cmd.mode == "beam" and not (has_range and has_bearing):
        return None, "mode=beam requires range and bearing_deg"
    if cmd.mode == "world" and not (has_x and has_y):
        return None, "mode=world requires x and y"
    if cmd.mode == "random_ahead" and (cmd.max_range_m <= cmd.min_range_m or cmd.max_bearing_deg < cmd.min_bearing_deg):
        return None, "invalid random_ahead bounds"
    return cmd, ""


@dataclass
class _ActiveGhost:
    ghost_id: int
    kind: str
    tag: str
    world_anchored: bool
    world_pt_x_m: float
    world_pt_y_m: float
    beam_idx: int
    range_m: float
    intensity: float
    lifetime_sweeps: int
    sweeps_emitted: int = 0


class AsyncJsonlWriter:
    """Non-blocking background JSONL writer so ghost event logging never stalls scan publishing."""

    def __init__(self, path: str) -> None:
        self._path = path
        self._q: queue.Queue[Optional[list[str]]] = queue.Queue(maxsize=256)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def write_lines(self, lines: list[str]) -> None:
        if not lines:
            return
        try:
            self._q.put_nowait(lines)
        except queue.Full:
            pass

    def close(self) -> None:
        try:
            self._q.put_nowait(None)
        except queue.Full:
            pass
        self._thread.join(timeout=1.5)

    def _run(self) -> None:
        fh = None
        try:
            while True:
                batch = self._q.get()
                if batch is None:
                    break
                if fh is None:
                    fh = open(self._path, "a", encoding="utf-8")
                for line in batch:
                    fh.write(line)
                fh.flush()
        except OSError:
            pass
        finally:
            if fh is not None:
                fh.close()


class GpuLidarGhostTracker:
    """Open-space lone ghost & live command injector matching SweptLidarGhostTracker."""

    def __init__(
        self,
        *,
        num_beams: int,
        angle_min_rad: float,
        angle_inc_rad: float,
        sweep_dir: int,
        upside_down: bool,
        min_range_m: float,
        max_range_m: float,
        in_view_mask: np.ndarray,
        seed: int,
    ) -> None:
        self._num_beams = int(num_beams)
        self._angle_min_rad = float(angle_min_rad)
        self._angle_inc_rad = float(angle_inc_rad)
        self._sweep_dir = -1 if sweep_dir < 0 else 1
        self._upside_down = bool(upside_down)
        self._min_range_m = float(min_range_m)
        self._max_range_m = float(max_range_m)
        self._in_view_mask = in_view_mask
        self._seed = derive_sub_seed(seed, _K_GHOST_SEED_SALT)
        self._rng = np.random.default_rng(self._seed)
        self._active: list[_ActiveGhost] = []
        self._next_id = 1

    def reset(self) -> None:
        self._active.clear()
        self._next_id = 1
        self._rng = np.random.default_rng(self._seed)

    def _dev_bearing(self, idx: int) -> float:
        return self._angle_min_rad + float(idx) * float(self._sweep_dir) * self._angle_inc_rad

    def _phys_bearing(self, idx: int) -> float:
        dev = self._dev_bearing(idx)
        return -dev if self._upside_down else dev

    def _find_nearest_beam(self, dev_bearing_rad: float) -> Optional[int]:
        if self._num_beams <= 0 or self._angle_inc_rad <= 0.0:
            return None
        d = float(self._sweep_dir)
        span = float(self._num_beams - 1) * self._angle_inc_rad
        delta = (dev_bearing_rad - self._angle_min_rad) * d
        while delta < -0.5 * self._angle_inc_rad:
            delta += _TWO_PI
        while delta > span + 0.5 * self._angle_inc_rad and delta - _TWO_PI >= -0.5 * self._angle_inc_rad:
            delta -= _TWO_PI
        if delta < -0.5 * self._angle_inc_rad or delta > span + 0.5 * self._angle_inc_rad:
            return None
        idx = int(round(delta / self._angle_inc_rad))
        if idx < 0 or idx >= self._num_beams or not bool(self._in_view_mask[idx]):
            return None
        return idx

    def _world_pt_to_beam(self, world_T_lidar: Pose2D, world_pt_x_m: float, world_pt_y_m: float) -> Optional[tuple[int, float, float]]:
        dx = world_pt_x_m - world_T_lidar.x_m
        dy = world_pt_y_m - world_T_lidar.y_m
        r = math.hypot(dx, dy)
        if not math.isfinite(r) or r < self._min_range_m or r > self._max_range_m:
            return None
        phys = wrap_pi(math.atan2(dy, dx) - world_T_lidar.yaw_rad)
        dev = -phys if self._upside_down else phys
        b_idx = self._find_nearest_beam(dev)
        if b_idx is None:
            return None
        return b_idx, r, self._dev_bearing(b_idx)

    def _lidar_pt_to_world(self, world_T_lidar: Pose2D, phys_bearing_rad: float, range_m: float) -> tuple[float, float]:
        ang = world_T_lidar.yaw_rad + phys_bearing_rad
        return world_T_lidar.x_m + range_m * math.cos(ang), world_T_lidar.y_m + range_m * math.sin(ang)

    def step_scan(
        self,
        *,
        rate_per_scan: float,
        min_range_m: float,
        max_range_m: float,
        min_bearing_deg: float,
        max_bearing_deg: float,
        min_sweeps: int,
        max_sweeps: int,
        open_clearance_m: float,
        default_intensity: float,
        default_world_anchored: bool,
        world_T_lidar: Optional[Pose2D],
        sim_ns: int,
        scan_seq: int,
        sensor_id: int,
        link_name: str,
        pending_cmds: list[LidarGhostCommand],
        ranges_f32: np.ndarray,
        intensities_f32: np.ndarray,
        record_events: bool = False,
    ) -> list[str]:
        if rate_per_scan <= 0.0 and not pending_cmds and not self._active:
            return []

        pose_ref = world_T_lidar if world_T_lidar is not None else Pose2D(0.0, 0.0, 0.0)
        have_world_pose = world_T_lidar is not None

        def _spawn_random(
            kind: str,
            r_min: float,
            r_max: float,
            b_min_deg: float,
            b_max_deg: float,
            clr_m: float,
            sweeps: int,
            intensity: float,
            world_anchored: bool,
            tag: str,
        ) -> None:
            lo_r = max(self._min_range_m, r_min)
            hi_r = min(self._max_range_m, r_max)
            if hi_r <= lo_r:
                return
            cand = [
                i
                for i in range(self._num_beams)
                if bool(self._in_view_mask[i]) and (b_min_deg - 1e-9 <= math.degrees(self._dev_bearing(i)) <= b_max_deg + 1e-9)
            ]
            if not cand:
                return
            for _ in range(32):
                b_idx = cand[int(self._rng.integers(0, len(cand)))]
                cand_r = float(self._rng.uniform(lo_r, hi_r))
                true_r = float(ranges_f32[b_idx])
                if true_r > 0.0 and true_r < cand_r + clr_m:
                    continue
                wx, wy = self._lidar_pt_to_world(pose_ref, self._phys_bearing(b_idx), cand_r)
                self._active.append(
                    _ActiveGhost(
                        ghost_id=self._next_id,
                        kind=kind,
                        tag=tag,
                        world_anchored=bool(world_anchored and have_world_pose),
                        world_pt_x_m=wx,
                        world_pt_y_m=wy,
                        beam_idx=b_idx,
                        range_m=cand_r,
                        intensity=intensity,
                        lifetime_sweeps=max(1, int(sweeps)),
                    )
                )
                self._next_id += 1
                return

        for cmd in pending_cmds:
            if cmd.mode == "clear":
                self._active.clear()
                continue
            eff_int = cmd.intensity if cmd.intensity >= 0.0 else default_intensity
            if cmd.mode == "beam":
                b_idx = self._find_nearest_beam(math.radians(cmd.bearing_deg))
                if b_idx is None or not (self._min_range_m <= cmd.range_m <= self._max_range_m):
                    continue
                wx, wy = self._lidar_pt_to_world(pose_ref, self._phys_bearing(b_idx), cmd.range_m)
                self._active.append(
                    _ActiveGhost(
                        ghost_id=self._next_id,
                        kind="scheduled_beam",
                        tag=cmd.tag,
                        world_anchored=bool(cmd.world_anchored and have_world_pose),
                        world_pt_x_m=wx,
                        world_pt_y_m=wy,
                        beam_idx=b_idx,
                        range_m=cmd.range_m,
                        intensity=eff_int,
                        lifetime_sweeps=max(1, int(cmd.sweeps)),
                    )
                )
                self._next_id += 1
            elif cmd.mode == "world":
                self._active.append(
                    _ActiveGhost(
                        ghost_id=self._next_id,
                        kind="scheduled_world",
                        tag=cmd.tag,
                        world_anchored=True,
                        world_pt_x_m=cmd.world_pt_x_m,
                        world_pt_y_m=cmd.world_pt_y_m,
                        beam_idx=0,
                        range_m=0.0,
                        intensity=eff_int,
                        lifetime_sweeps=max(1, int(cmd.sweeps)),
                    )
                )
                self._next_id += 1
            elif cmd.mode == "random_ahead":
                _spawn_random(
                    "scheduled_random_ahead",
                    cmd.min_range_m,
                    cmd.max_range_m,
                    cmd.min_bearing_deg,
                    cmd.max_bearing_deg,
                    cmd.clearance_m,
                    cmd.sweeps,
                    eff_int,
                    cmd.world_anchored,
                    cmd.tag,
                )

        if rate_per_scan > 0.0:
            n_new = min(20, int(self._rng.poisson(rate_per_scan)))
            lo_sw = max(1, int(min_sweeps))
            hi_sw = max(lo_sw, int(max_sweeps))
            for _ in range(n_new):
                sw = int(self._rng.integers(lo_sw, hi_sw + 1))
                _spawn_random(
                    "lone_ghost",
                    min_range_m,
                    max_range_m,
                    min_bearing_deg,
                    max_bearing_deg,
                    open_clearance_m,
                    sw,
                    default_intensity,
                    default_world_anchored,
                    "stochastic",
                )

        event_lines: list[str] = []
        survivors: list[_ActiveGhost] = []
        for g in self._active:
            visible = False
            emit_beam = g.beam_idx
            emit_r = g.range_m
            emit_dev = 0.0
            if g.world_anchored:
                proj = self._world_pt_to_beam(pose_ref, g.world_pt_x_m, g.world_pt_y_m)
                if proj is not None:
                    emit_beam, emit_r, emit_dev = proj
                    visible = True
            elif (
                0 <= emit_beam < self._num_beams
                and bool(self._in_view_mask[emit_beam])
                and self._min_range_m <= emit_r <= self._max_range_m
            ):
                emit_dev = self._dev_bearing(emit_beam)
                visible = True

            if visible:
                true_r = float(ranges_f32[emit_beam])
                force_out = g.kind == "scheduled_beam"
                if force_out or true_r <= 0.0 or emit_r < true_r:
                    ranges_f32[emit_beam] = np.float32(emit_r)
                    intensities_f32[emit_beam] = np.float32(g.intensity)
                    if record_events:
                        wx, wy = (
                            (g.world_pt_x_m, g.world_pt_y_m)
                            if g.world_anchored
                            else self._lidar_pt_to_world(pose_ref, self._phys_bearing(emit_beam), emit_r)
                        )
                        event_lines.append(
                            json.dumps(
                                {
                                    "sim_ns": int(sim_ns),
                                    "scan_seq": int(scan_seq),
                                    "sensor_id": int(sensor_id),
                                    "link_name": link_name,
                                    "kind": g.kind,
                                    "tag": g.tag,
                                    "ghost_id": g.ghost_id,
                                    "sweep_k": g.sweeps_emitted + 1,
                                    "lifetime_sweeps": g.lifetime_sweeps,
                                    "beam_idx": emit_beam,
                                    "bearing_sensor_rad": round(emit_dev, 6),
                                    "range_m": round(emit_r, 4),
                                    "true_range_m": round(true_r, 4),
                                    "intensity": round(g.intensity, 1),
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
            g.sweeps_emitted += 1
            if g.sweeps_emitted < g.lifetime_sweeps:
                survivors.append(g)
        self._active = survivors
        return event_lines
