#!/usr/bin/env python3
"""Offline real-recording replay validation for STL-27L, WT901/ICM-20648 IMU, and D435i depth presets.

Reads real-robot ADSR v1 recordings (default: ../sensor_recordings/ or $GAZEBO_SIM_RECORDINGS_DIR,
focusing on smart_cart/ STL-27L + WT901 and cross-checking ulamr_a600_vesc/ WT901 + TiM571),
simulates the repository's sensor realism models (STL-27L, WT901, ICM-20648, and D435i depth
quadratic/edge/glare post-pass), checks all statistical tolerances, and writes a JSON summary.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import struct
import sys
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / "scripts" / "lib"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import realism_presets as rp  # noqa: E402

# Canonical D435i depth realism presets (must match plugins/depth_camera/DepthRealismModel.h
# and models/common/realsense_d435.urdf.xacro).
D435I_PRESETS: dict[str, dict[str, float]] = {
    "none": {
        "depth_quad_noise_coeff": 0.0,
        "depth_edge_dropout_prob": 0.0,
        "depth_edge_jump_m": 0.15,
        "depth_edge_noise_std_m": 0.0,
        "depth_glare_dropout_prob": 0.0,
    },
    "d435i_typical": {
        "depth_quad_noise_coeff": 0.005,
        "depth_edge_dropout_prob": 0.25,
        "depth_edge_jump_m": 0.15,
        "depth_edge_noise_std_m": 0.015,
        "depth_glare_dropout_prob": 0.015,
    },
    "d435i_harsh": {
        "depth_quad_noise_coeff": 0.010,
        "depth_edge_dropout_prob": 0.50,
        "depth_edge_jump_m": 0.10,
        "depth_edge_noise_std_m": 0.035,
        "depth_glare_dropout_prob": 0.05,
    },
}

# TDK InvenSense ICM-20648 datasheet noise densities:
#   gyro  = 6.5 mdps/sqrt(Hz) = 0.00011344640137963142 rad/s/sqrt(Hz)
#   accel = 100 ug/sqrt(Hz)   = 0.000980665 m/s^2/sqrt(Hz)
ICM20648_GYRO_DENSITY_RAD_S_SQRT_HZ = 6.5e-3 * math.pi / 180.0
ICM20648_ACCEL_DENSITY_MPS2_SQRT_HZ = 100.0e-6 * 9.80665


def read_adsr_records(stream_dir: Path) -> list[tuple[int, int, int, int, bytes]]:
    if not stream_dir.is_dir():
        return []
    records: list[tuple[int, int, int, int, bytes]] = []
    for fpath in sorted(stream_dir.glob("*.adsr")):
        data = fpath.read_bytes()
        if len(data) < 64 or data[:4] != b"ADSR":
            continue
        off = 64
        while off + 40 <= len(data):
            plen, _crc, seq, h_steady, h_wall, flags, _res = struct.unpack_from("<IIQqqII", data, off)
            if plen == 0xFFFFFFFF:
                break
            off += 40
            if off + plen > len(data):
                break
            records.append((seq, h_steady, h_wall, flags, data[off : off + plen]))
            off += plen
    return records


def allan_deviation(vals: np.ndarray, dt_s: float, taus: tuple[float, ...] = (0.1, 1.0, 10.0)) -> dict[str, float]:
    out: dict[str, float] = {}
    n = len(vals)
    for tau in taus:
        m = max(1, int(round(tau / dt_s)))
        n_clusters = n // m
        if n_clusters < 2:
            out[f"{tau:g}s"] = float("nan")
            continue
        clusters = vals[: n_clusters * m].reshape(n_clusters, m).mean(axis=1)
        diffs = np.diff(clusters)
        out[f"{tau:g}s"] = float(math.sqrt(0.5 * float(np.mean(diffs * diffs))))
    return out


def estimate_quant_step(vals: np.ndarray) -> float:
    uniq = np.unique(np.round(vals, 9))
    if len(uniq) < 4:
        return 0.0
    diffs = np.diff(uniq)
    diffs = diffs[diffs > 1e-7]
    if len(diffs) == 0:
        return 0.0
    return float(np.percentile(diffs, 10))


def measure_real_imu(imu_dir: Path) -> dict[str, Any]:
    recs = read_adsr_records(imu_dir)
    rows = [(hs, struct.unpack_from("<6d3qQ4dBB", pay, 0)) for _, hs, _, _, pay in recs if len(pay) == 128]
    if len(rows) < 20:
        raise RuntimeError(f"insufficient IMU ADSR records in {imu_dir} (found {len(rows)})")
    ax = np.array([r[0] for _, r in rows], dtype=np.float64)
    ay = np.array([r[1] for _, r in rows], dtype=np.float64)
    az = np.array([r[2] for _, r in rows], dtype=np.float64)
    gx = np.array([r[3] for _, r in rows], dtype=np.float64)
    gy = np.array([r[4] for _, r in rows], dtype=np.float64)
    gz = np.array([r[5] for _, r in rows], dtype=np.float64)
    st = np.array([r[6] for _, r in rows], dtype=np.int64)
    hs = np.array([h for h, _ in rows], dtype=np.int64)
    dt_st_s = np.diff(st) * 1e-9
    dt_hs_s = np.diff(hs) * 1e-9
    lat_s = (hs - st) * 1e-9
    med_dt = float(np.median(dt_st_s))
    return {
        "samples": len(rows),
        "rate_hz": round(1.0 / med_dt, 3),
        "non_monotonic_st": int(np.sum(dt_st_s <= 0.0)),
        "non_monotonic_hs": int(np.sum(dt_hs_s <= 0.0)),
        "accel_std_xyz_mps2": [round(float(np.std(ax)), 6), round(float(np.std(ay)), 6), round(float(np.std(az)), 6)],
        "accel_std_mean_mps2": round(float(np.mean([np.std(ax), np.std(ay), np.std(az)])), 6),
        "gyro_std_xyz_rad_s": [round(float(np.std(gx)), 6), round(float(np.std(gy)), 6), round(float(np.std(gz)), 6)],
        "gyro_std_mean_rad_s": round(float(np.mean([np.std(gx), np.std(gy), np.std(gz)])), 6),
        "accel_quant_est_mps2": round(estimate_quant_step(az), 6),
        "gyro_quant_est_rad_s": round(estimate_quant_step(gx), 7),
        "gz_allan_rad_s": {k: round(v, 7) for k, v in allan_deviation(gz, med_dt).items()},
        "delivery_lat_std_ms": round(float(np.std(lat_s) * 1e3), 4),
    }


def measure_real_lidar(lidar_dir: Path, *, binned: bool) -> dict[str, Any]:
    recs = read_adsr_records(lidar_dir)
    hs_list: list[int] = []
    scans: list[tuple[np.ndarray, np.ndarray | None, float, float]] = []
    for _, hs, _, _, pay in recs:
        if len(pay) < 140:
            continue
        ang_min, _ang_max, ang_inc = struct.unpack_from("<3f", pay, 96)
        n_r, n_i, n_a = struct.unpack_from("<3I", pay, 128)
        if len(pay) < 140 + n_r * 4 or n_r == 0:
            continue
        r = np.frombuffer(pay, dtype=np.float32, count=n_r, offset=140).copy()
        ang_off = 140 + (n_r + n_i) * 4
        ang = (
            np.frombuffer(pay, dtype=np.float32, count=n_a, offset=ang_off).copy()
            if (n_a == n_r and len(pay) >= ang_off + n_a * 4)
            else None
        )
        hs_list.append(hs)
        scans.append((r, ang, float(ang_min), float(ang_inc)))
    if len(scans) < 20:
        raise RuntimeError(f"insufficient LiDAR ADSR scans in {lidar_dir} (found {len(scans)})")

    hs_arr = np.array(hs_list, dtype=np.int64)
    dt_hs_ms = np.diff(hs_arr) * 1e-6

    if binned:
        n_bins = 2160
        rmat = np.zeros((len(scans), n_bins), dtype=np.float32)
        visited = np.zeros((len(scans), n_bins), dtype=bool)
        valid = np.zeros((len(scans), n_bins), dtype=bool)
        two_pi = 2.0 * math.pi
        for idx, (r, ang, ang_min, ang_inc) in enumerate(scans):
            angles = ang.astype(np.float64) if ang is not None else (ang_min + np.arange(len(r)) * ang_inc)
            bins = np.floor((np.mod(angles, two_pi) / two_pi) * n_bins).astype(np.int64) % n_bins
            visited[idx, bins] = True
            v_scan = np.isfinite(r) & (r > 0.05) & (r < 25.0)
            rmat[idx, bins] = r
            rmat[idx, bins[v_scan]] = r[v_scan]
            valid[idx, bins[v_scan]] = True
    else:
        rmat = np.stack([s[0] for s in scans], axis=0)
        visited = np.ones(rmat.shape, dtype=bool)
        valid = np.isfinite(rmat) & (rmat > 0.05) & (rmat < 25.0)

    vis_counts = np.sum(visited, axis=0)
    bvf = np.sum(valid, axis=0) / np.maximum(1, vis_counts)
    stable = np.where((vis_counts >= len(scans) * 0.5) & (bvf >= 0.90))[0]
    med = np.array([float(np.median(rmat[valid[:, j], j])) if valid[:, j].any() else 0.0 for j in range(rmat.shape[1])])
    edge_mask = np.zeros(rmat.shape[1], dtype=bool)
    for j in stable:
        if (j > 0 and med[j - 1] > 0.05 and abs(med[j - 1] - med[j]) >= 0.25) or (
            j + 1 < rmat.shape[1] and med[j + 1] > 0.05 and abs(med[j + 1] - med[j]) >= 0.25
        ):
            edge_mask[j] = True

    near_stds_mm: list[float] = []
    mid_stds_mm: list[float] = []
    smooth_med_ranges_m: list[float] = []
    smooth_drop_num, smooth_drop_den = 0, 0
    for j in stable:
        if edge_mask[j]:
            continue
        vals = rmat[valid[:, j], j]
        drops = int(np.sum(visited[:, j] & ~valid[:, j]))
        smooth_drop_num += drops
        smooth_drop_den += int(vis_counts[j])
        smooth_med_ranges_m.append(round(float(med[j]), 4))
        if len(vals) >= 10:
            s_mm = float(np.std(vals)) * 1000.0
            if 0.5 <= med[j] < 2.0:
                near_stds_mm.append(s_mm)
            elif 2.0 <= med[j] <= 5.0:
                mid_stds_mm.append(s_mm)

    return {
        "scans": len(scans),
        "rate_hz": round(1000.0 / float(np.mean(dt_hs_ms)), 3),
        "period_mean_ms": round(float(np.mean(dt_hs_ms)), 3),
        "period_jitter_std_ms": round(float(np.std(dt_hs_ms)), 4),
        "range_scatter_0p5_2m_med_std_mm": round(float(np.median(near_stds_mm)), 3) if near_stds_mm else None,
        "range_scatter_2_5m_med_std_mm": round(float(np.median(mid_stds_mm)), 3) if mid_stds_mm else None,
        "smooth_dropout_rate": round(smooth_drop_num / max(1, smooth_drop_den), 6),
        "stable_beams": int(len(stable)),
        "smooth_median_ranges_m": smooth_med_ranges_m,
    }


def apply_d435i_depth_realism_post_pass(
    depth_mm: np.ndarray,
    *,
    min_depth_m: float,
    max_depth_m: float,
    quad_noise_coeff: float,
    edge_dropout_prob: float,
    edge_jump_m: float,
    edge_noise_std_m: float,
    glare_dropout_prob: float,
    rng: np.random.Generator | None,
) -> np.ndarray:
    """Exact Python mirror of plugins/depth_camera/DepthRealismModel.h::applyDepthRealismPostPass."""
    out = depth_mm.astype(np.uint16, copy=True)
    enabled = (
        quad_noise_coeff > 0.0
        or edge_dropout_prob > 0.0
        or edge_noise_std_m > 0.0
        or glare_dropout_prob > 0.0
    )
    if not enabled or rng is None or out.size == 0:
        return out

    rows, cols = out.shape
    orig = out.copy()
    check_edge = (edge_dropout_prob > 0.0 or edge_noise_std_m > 0.0) and (cols >= 2 or rows >= 2)

    for r in range(rows):
        for c in range(cols):
            raw_mm = int(orig[r, c])
            if raw_mm == 0:
                continue
            z_m = raw_mm * 0.001

            if glare_dropout_prob > 0.0 and float(rng.random()) < glare_dropout_prob:
                out[r, c] = 0
                continue

            is_edge = False
            if check_edge:
                for nr, nc in ((r, c - 1), (r, c + 1), (r - 1, c), (r + 1, c)):
                    if 0 <= nr < rows and 0 <= nc < cols:
                        nb_mm = int(orig[nr, nc])
                        if nb_mm != 0 and abs(nb_mm * 0.001 - z_m) >= edge_jump_m:
                            is_edge = True
                            break

            if is_edge and edge_dropout_prob > 0.0 and float(rng.random()) < edge_dropout_prob:
                out[r, c] = 0
                continue

            sigma_m = quad_noise_coeff * z_m * z_m if quad_noise_coeff > 0.0 else 0.0
            if is_edge and edge_noise_std_m > 0.0:
                sigma_m = math.hypot(sigma_m, edge_noise_std_m)
            if sigma_m > 0.0:
                noisy_m = z_m + sigma_m * float(rng.normal())
                if not math.isfinite(noisy_m) or noisy_m < min_depth_m or noisy_m > max_depth_m:
                    out[r, c] = 0
                else:
                    mm = int(max(1, min(65535, round(noisy_m * 1000.0))))
                    out[r, c] = mm
    return out


def simulate_stl27l_model(
    *,
    n_scans: int,
    rate_hz: float,
    range_noise_std_m: float,
    range_noise_per_m: float,
    baseline_dropout_prob: float,
    period_jitter_std_s: float,
    signal_dropout_s0: float = 0.0,
    signal_dropout_r_sat_m: float = 10.0,
    signal_dropout_slope: float = 1.15,
    signal_dropout_spatial_corr: float = 0.85,
    signal_dropout_rest_corr: float = 0.97,
    sample_ranges_m: list[float] | None = None,
    seed: int = 20261217,
) -> dict[str, Any]:
    rng = np.random.default_rng(seed)
    nom_p_s = 1.0 / rate_hz
    max_jit = min(3.0 * period_jitter_std_s, 0.15 * nom_p_s)
    jit = np.clip(rng.normal(0.0, period_jitter_std_s, size=n_scans), -max_jit, max_jit) if period_jitter_std_s > 0.0 else np.zeros(n_scans)
    periods_ms = np.maximum(0.001, nom_p_s + jit) * 1000.0

    # Evaluate scatter at 1.25 m (0.5-2 m band) and 3.5 m (2-5 m band)
    sig_near = math.hypot(range_noise_std_m, range_noise_per_m * 1.25)
    sig_mid = math.hypot(range_noise_std_m, range_noise_per_m * 3.5)
    near_obs = 1.25 + rng.normal(0.0, sig_near, size=(n_scans, 64))
    mid_obs = 3.50 + rng.normal(0.0, sig_mid, size=(n_scans, 64))
    if signal_dropout_s0 > 0.0:
        # Exact mirror of SweptLidarSignalDropout.h::applySignalMarginDropoutPass at rest.
        r_vec = (
            np.asarray(sample_ranges_m, dtype=np.float64)
            if sample_ranges_m
            else np.linspace(0.8, 5.0, 200, dtype=np.float64)
        )
        n_b = len(r_vec)
        r_sat = max(signal_dropout_r_sat_m, 0.1)
        s_marg = 1.0 / (1.0 + (r_vec / r_sat) ** 2)
        p_drop = 1.0 / (1.0 + (np.maximum(s_marg, 1e-9) / signal_dropout_s0) ** signal_dropout_slope)
        rho_s = max(0.0, min(0.99, signal_dropout_spatial_corr))
        s_innov = math.sqrt(max(0.0, 1.0 - rho_s * rho_s))
        rho_t = max(0.0, min(0.999, signal_dropout_rest_corr))
        t_innov = math.sqrt(max(0.0, 1.0 - rho_t * rho_t))
        inv_sqrt2 = 0.70710678118654752440
        z = np.zeros(n_b, dtype=np.float64)
        drops = np.zeros((n_scans, n_b), dtype=bool)
        raw_norm = rng.normal(0.0, 1.0, size=(n_scans, n_b))
        for k in range(n_scans):
            eps = np.empty(n_b, dtype=np.float64)
            eps[0] = raw_norm[k, 0]
            for i in range(1, n_b):
                eps[i] = rho_s * eps[i - 1] + s_innov * raw_norm[k, i]
            z = eps if k == 0 else (rho_t * z + t_innov * eps)
            u_cdf = np.fromiter((0.5 * math.erfc(-zi * inv_sqrt2) for zi in z), dtype=np.float64, count=n_b)
            drops[k] = u_cdf < p_drop
    elif baseline_dropout_prob > 0.0:
        drops = rng.random(size=(n_scans, 200)) < baseline_dropout_prob
    else:
        drops = np.zeros((n_scans, 200), dtype=bool)
    return {
        "rate_hz": round(1000.0 / float(np.mean(periods_ms)), 3),
        "period_jitter_std_ms": round(float(np.std(periods_ms)), 4),
        "range_scatter_1p25m_std_mm": round(float(np.median(np.std(near_obs, axis=0))) * 1000.0, 3),
        "range_scatter_3p5m_std_mm": round(float(np.median(np.std(mid_obs, axis=0))) * 1000.0, 3),
        "smooth_dropout_rate": round(float(np.mean(drops)), 6),
    }


def simulate_imu_model(
    *,
    n_samples: int,
    rate_hz: float,
    accel_noise_std: float,
    gyro_noise_std: float,
    accel_rw_std: float,
    gyro_rw_std: float,
    accel_rw_bound: float,
    gyro_rw_bound: float,
    accel_quant: float,
    gyro_quant: float,
    turnon_bias_radps: float,
    base_latency_s: float,
    delivery_jitter_std_s: float,
    seed: int = 20261217,
) -> dict[str, Any]:
    rng = np.random.default_rng(seed)
    dt_s = 1.0 / rate_hz
    root_dt = math.sqrt(dt_s)
    ab_origin = 0.0
    gb_origin = turnon_bias_radps * float(rng.normal()) if turnon_bias_radps > 0.0 else 0.0
    ab = ab_origin
    gb = gb_origin
    az = np.empty(n_samples, dtype=np.float64)
    gz = np.empty(n_samples, dtype=np.float64)
    arr_ns = np.arange(n_samples, dtype=np.int64) * int(round(dt_s * 1e9))
    rel_ns = np.empty(n_samples, dtype=np.int64)
    last_rel = -1
    max_jit = 3.0 * delivery_jitter_std_s

    for i in range(n_samples):
        ab += accel_rw_std * root_dt * float(rng.normal())
        gb += gyro_rw_std * root_dt * float(rng.normal())
        if accel_rw_bound > 0.0:
            ab = max(ab_origin - accel_rw_bound, min(ab_origin + accel_rw_bound, ab))
        if gyro_rw_bound > 0.0:
            gb = max(gb_origin - gyro_rw_bound, min(gb_origin + gyro_rw_bound, gb))
        a_val = 9.80665 + ab + accel_noise_std * float(rng.normal())
        g_val = gb + gyro_noise_std * float(rng.normal())
        if accel_quant > 0.0:
            a_val = round(a_val / accel_quant) * accel_quant
        if gyro_quant > 0.0:
            g_val = round(g_val / gyro_quant) * gyro_quant
        az[i] = a_val
        gz[i] = g_val

        jit = max(-max_jit, min(max_jit, delivery_jitter_std_s * float(rng.normal()))) if delivery_jitter_std_s > 0.0 else 0.0
        delay_ns = int(round(max(0.0, min(10.0, base_latency_s + jit)) * 1e9))
        r_ns = int(arr_ns[i]) + delay_ns
        if last_rel >= 0 and r_ns < last_rel + 1000:
            r_ns = last_rel + 1000
        last_rel = r_ns
        rel_ns[i] = r_ns

    lat_ms = (rel_ns - arr_ns) * 1e-6
    return {
        "rate_hz": round(rate_hz, 3),
        "accel_std_mps2": round(float(np.std(az)), 6),
        "gyro_std_rad_s": round(float(np.std(gz)), 6),
        "accel_quant_est_mps2": round(estimate_quant_step(az), 6),
        "gyro_quant_est_rad_s": round(estimate_quant_step(gz), 7),
        "gz_allan_rad_s": {k: round(v, 7) for k, v in allan_deviation(gz, dt_s).items()},
        "delivery_lat_std_ms": round(float(np.std(lat_ms)), 4),
        "non_monotonic_rel": int(np.sum(np.diff(rel_ns) <= 0)),
    }


def evaluate_d435i_depth_presets(seed: int = 20261217) -> dict[str, Any]:
    rng = np.random.default_rng(seed)
    test_depths_m = (0.5, 1.0, 2.0, 3.0, 4.0)
    results: dict[str, Any] = {}

    # Synthetic 64x48 frame with a 2.0 m background wall and two 4-px wide thin rack posts at 1.2 m
    base_frame = np.full((48, 64), 2000, dtype=np.uint16)
    base_frame[8:40, 18:22] = 1200
    base_frame[8:40, 42:46] = 1200

    # Precompute 4-connected edge mask on base_frame for edge_jump >= 0.15 m
    edge_mask = np.zeros_like(base_frame, dtype=bool)
    for r in range(48):
        for c in range(64):
            z0 = int(base_frame[r, c]) * 0.001
            for nr, nc in ((r, c - 1), (r, c + 1), (r - 1, c), (r + 1, c)):
                if 0 <= nr < 48 and 0 <= nc < 64 and abs(int(base_frame[nr, nc]) * 0.001 - z0) >= 0.15:
                    edge_mask[r, c] = True
                    break
    interior_mask = ~edge_mask

    for name, params in D435I_PRESETS.items():
        quad = params["depth_quad_noise_coeff"]
        curve: dict[str, Any] = {}
        for z in test_depths_m:
            flat = np.full((32, 32), int(round(z * 1000.0)), dtype=np.uint16)
            noisy = apply_d435i_depth_realism_post_pass(
                flat,
                min_depth_m=0.195,
                max_depth_m=10.0,
                quad_noise_coeff=quad,
                edge_dropout_prob=0.0,
                edge_jump_m=params["depth_edge_jump_m"],
                edge_noise_std_m=0.0,
                glare_dropout_prob=0.0,
                rng=rng,
            )
            valid = noisy[noisy > 0].astype(np.float64) * 0.001
            emp_rms_m = float(np.sqrt(np.mean((valid - z) ** 2))) if valid.size else 0.0
            theo_rms_m = quad * z * z
            curve[f"{z:g}m"] = {
                "theoretical_rms_mm": round(theo_rms_m * 1000.0, 3),
                "empirical_rms_mm": round(emp_rms_m * 1000.0, 3),
                "relative_rms_pct": round((emp_rms_m / z) * 100.0, 4),
            }

        # Average dropout & scatter over 12 synthetic rack-post frames
        edge_drops, edge_tot = 0, 0
        int_drops, int_tot = 0, 0
        max_abs_diff_mm = 0
        for _ in range(12):
            out = apply_d435i_depth_realism_post_pass(
                base_frame,
                min_depth_m=0.195,
                max_depth_m=10.0,
                quad_noise_coeff=quad,
                edge_dropout_prob=params["depth_edge_dropout_prob"],
                edge_jump_m=params["depth_edge_jump_m"],
                edge_noise_std_m=params["depth_edge_noise_std_m"],
                glare_dropout_prob=params["depth_glare_dropout_prob"],
                rng=rng,
            )
            diff = np.abs(out.astype(np.int32) - base_frame.astype(np.int32))
            max_abs_diff_mm = max(max_abs_diff_mm, int(np.max(diff)))
            edge_drops += int(np.sum(out[edge_mask] == 0))
            edge_tot += int(np.sum(edge_mask))
            int_drops += int(np.sum(out[interior_mask] == 0))
            int_tot += int(np.sum(interior_mask))

        results[name] = {
            "params": params,
            "quadratic_curve": curve,
            "rack_scene_max_abs_diff_mm": max_abs_diff_mm,
            "edge_dropout_rate": round(edge_drops / max(1, edge_tot), 4),
            "interior_glare_dropout_rate": round(int_drops / max(1, int_tot), 4),
        }
    return results


def run_validation(recordings_root: Path) -> dict[str, Any]:
    cart_idle = recordings_root / "smart_cart" / "sensor_recording_20261214T125816Z_idle_still"
    ulamr_idle = recordings_root / "ulamr_a600_vesc" / "sensor_recording_20261214T124835Z_idle_still"

    real_cart_imu = measure_real_imu(cart_idle / "imu")
    real_cart_stl = measure_real_lidar(cart_idle / "lidar0", binned=True)
    real_lifter_imu = measure_real_imu(ulamr_idle / "imu")
    real_lifter_tim = measure_real_lidar(ulamr_idle / "lidar0", binned=False)

    std_cart = rp.resolve_realism_overrides("standard", "trolley_cart")
    std_lifter = rp.resolve_realism_overrides("standard", "lifter_amr")

    sim_stl_std = simulate_stl27l_model(
        n_scans=450,
        rate_hz=9.90,
        range_noise_std_m=0.002,
        range_noise_per_m=0.001,
        baseline_dropout_prob=float(std_cart["lidar_baseline_dropout_prob"]),
        period_jitter_std_s=float(std_cart["lidar_period_jitter_std_s"]),
        signal_dropout_s0=float(std_cart.get("lidar_signal_dropout_s0", "0.0")),
        signal_dropout_r_sat_m=float(std_cart.get("lidar_signal_dropout_r_sat_m", "10.0")),
        signal_dropout_slope=float(std_cart.get("lidar_signal_dropout_slope", "1.15")),
        signal_dropout_spatial_corr=float(std_cart.get("lidar_signal_dropout_spatial_corr", "0.85")),
        signal_dropout_rest_corr=float(std_cart.get("lidar_signal_dropout_rest_corr", "0.97")),
        sample_ranges_m=real_cart_stl["smooth_median_ranges_m"],
    )
    sim_wt901_cart = simulate_imu_model(
        n_samples=6000,
        rate_hz=106.21,
        accel_noise_std=0.0082,
        gyro_noise_std=0.00062,
        accel_rw_std=float(std_cart["imu_accel_bias_rw_std"]),
        gyro_rw_std=float(std_cart["imu_gyro_bias_rw_std"]),
        accel_rw_bound=float(std_cart["imu_accel_bias_rw_bound_mps2"]),
        gyro_rw_bound=float(std_cart["imu_gyro_bias_rw_bound_rad_s"]),
        accel_quant=float(std_cart["imu_accel_quant_mps2"]),
        gyro_quant=float(std_cart["imu_gyro_quant_rad_s"]),
        turnon_bias_radps=0.00004,
        base_latency_s=0.011,
        delivery_jitter_std_s=float(std_cart["imu_delivery_jitter_std_s"]),
    )
    sim_wt901_lifter = simulate_imu_model(
        n_samples=6000,
        rate_hz=106.26,
        accel_noise_std=0.00516,
        gyro_noise_std=0.000527,
        accel_rw_std=float(std_lifter["imu_accel_bias_rw_std"]),
        gyro_rw_std=float(std_lifter["imu_gyro_bias_rw_std"]),
        accel_rw_bound=float(std_lifter["imu_accel_bias_rw_bound_mps2"]),
        gyro_rw_bound=float(std_lifter["imu_gyro_bias_rw_bound_rad_s"]),
        accel_quant=float(std_lifter["imu_accel_quant_mps2"]),
        gyro_quant=float(std_lifter["imu_gyro_quant_rad_s"]),
        turnon_bias_radps=0.00004,
        base_latency_s=0.011,
        delivery_jitter_std_s=float(std_lifter["imu_delivery_jitter_std_s"]),
    )
    icm_gyro_100 = ICM20648_GYRO_DENSITY_RAD_S_SQRT_HZ * math.sqrt(100.0)
    icm_accel_100 = ICM20648_ACCEL_DENSITY_MPS2_SQRT_HZ * math.sqrt(100.0)
    sim_icm20648 = simulate_imu_model(
        n_samples=6000,
        rate_hz=100.0,
        accel_noise_std=icm_accel_100,
        gyro_noise_std=icm_gyro_100,
        accel_rw_std=0.0005,
        gyro_rw_std=0.0001,
        accel_rw_bound=0.0,
        gyro_rw_bound=0.0,
        accel_quant=0.0,
        gyro_quant=0.0,
        turnon_bias_radps=0.0002,
        base_latency_s=0.010,
        delivery_jitter_std_s=0.001,
    )

    d435i = evaluate_d435i_depth_presets()

    checks = {
        "stl27l_rate_matches_real_cart": abs(sim_stl_std["rate_hz"] - real_cart_stl["rate_hz"]) <= 0.30,
        "stl27l_period_jitter_in_real_band": 0.25 <= sim_stl_std["period_jitter_std_ms"] <= 0.65,
        "stl27l_range_scatter_in_real_band": (
            real_cart_stl["range_scatter_0p5_2m_med_std_mm"] is not None
            and abs(sim_stl_std["range_scatter_1p25m_std_mm"] - real_cart_stl["range_scatter_0p5_2m_med_std_mm"]) <= 1.5
        ),
        "stl27l_smooth_dropout_matches_real_cart": abs(sim_stl_std["smooth_dropout_rate"] - real_cart_stl["smooth_dropout_rate"]) <= 0.005,
        "wt901_cart_rate_matches_real": abs(sim_wt901_cart["rate_hz"] - real_cart_imu["rate_hz"]) <= 0.5,
        "wt901_cart_gyro_floor_matches_real": abs(sim_wt901_cart["gyro_std_rad_s"] - real_cart_imu["gyro_std_mean_rad_s"]) <= 0.0004,
        "wt901_cart_quant_matches_real": (
            abs(sim_wt901_cart["accel_quant_est_mps2"] - real_cart_imu["accel_quant_est_mps2"]) < 1e-4
            and abs(sim_wt901_cart["gyro_quant_est_rad_s"] - real_cart_imu["gyro_quant_est_rad_s"]) < 1e-4
        ),
        "wt901_lifter_gyro_floor_matches_real": abs(sim_wt901_lifter["gyro_std_rad_s"] - real_lifter_imu["gyro_std_mean_rad_s"]) <= 0.0003,
        "wt901_timestamps_strictly_monotonic": sim_wt901_cart["non_monotonic_rel"] == 0 and sim_wt901_lifter["non_monotonic_rel"] == 0,
        "icm20648_datasheet_100hz_noise_matches_spec": (
            abs(icm_gyro_100 - 0.0011345) < 1e-5
            and abs(icm_accel_100 - 0.0098067) < 1e-5
            and 0.0008 <= sim_icm20648["gyro_std_rad_s"] <= 0.0018
            and 0.0070 <= sim_icm20648["accel_std_mps2"] <= 0.0150
        ),
        "d435i_none_bit_identical": (
            d435i["none"]["rack_scene_max_abs_diff_mm"] == 0
            and d435i["none"]["edge_dropout_rate"] == 0.0
            and d435i["none"]["interior_glare_dropout_rate"] == 0.0
        ),
        "d435i_typical_meets_2pct_at_2m_datasheet": (
            d435i["d435i_typical"]["quadratic_curve"]["2m"]["relative_rms_pct"] <= 2.0
            and abs(d435i["d435i_typical"]["quadratic_curve"]["2m"]["empirical_rms_mm"] - 20.0) <= 3.5
            and d435i["d435i_typical"]["quadratic_curve"]["4m"]["empirical_rms_mm"]
            > 3.0 * d435i["d435i_typical"]["quadratic_curve"]["2m"]["empirical_rms_mm"]
        ),
        "d435i_harsh_exceeds_typical_noise_and_dropout": (
            d435i["d435i_harsh"]["quadratic_curve"]["2m"]["empirical_rms_mm"]
            > d435i["d435i_typical"]["quadratic_curve"]["2m"]["empirical_rms_mm"]
            and d435i["d435i_harsh"]["edge_dropout_rate"] > d435i["d435i_typical"]["edge_dropout_rate"]
            and d435i["d435i_harsh"]["interior_glare_dropout_rate"] > d435i["d435i_typical"]["interior_glare_dropout_rate"]
        ),
    }

    return {
        "recordings_root": str(recordings_root),
        "verdict": "PASS" if all(checks.values()) else "FAIL",
        "passed": sum(1 for v in checks.values() if v),
        "total": len(checks),
        "checks": checks,
        "real_measurements": {
            "smart_cart_idle_wt901_imu": real_cart_imu,
            "smart_cart_idle_stl27l_lidar": real_cart_stl,
            "ulamr_a600_vesc_idle_wt901_imu": real_lifter_imu,
            "ulamr_a600_vesc_idle_tim571_lidar": real_lifter_tim,
        },
        "simulator_models": {
            "stl27l_standard": sim_stl_std,
            "wt901_cart_standard": sim_wt901_cart,
            "wt901_lifter_standard": sim_wt901_lifter,
            "icm20648_datasheet_100hz": {
                "gyro_density_rad_s_sqrt_hz": round(ICM20648_GYRO_DENSITY_RAD_S_SQRT_HZ, 8),
                "accel_density_mps2_sqrt_hz": round(ICM20648_ACCEL_DENSITY_MPS2_SQRT_HZ, 8),
                "theoretical_gyro_std_100hz_rad_s": round(icm_gyro_100, 7),
                "theoretical_accel_std_100hz_mps2": round(icm_accel_100, 7),
                "simulated": sim_icm20648,
            },
            "d435i_depth_presets": d435i,
        },
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--recordings-root",
        type=Path,
        default=Path(os.environ.get("GAZEBO_SIM_RECORDINGS_DIR", str(REPO_ROOT.parent / "sensor_recordings"))),
        help="Directory containing smart_cart/ and ulamr_a600_vesc/ ADSR v1 recordings",
    )
    parser.add_argument("--json-out", type=Path, default=None, help="Optional JSON summary output path")
    args = parser.parse_args(argv)

    summary = run_validation(args.recordings_root)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    print(f"Sensor Realism Preset Replay Validation: {summary['verdict']} ({summary['passed']}/{summary['total']})")
    for name, ok in summary["checks"].items():
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}")
    return 0 if summary["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
