#!/usr/bin/env python3
"""Validate upgraded LiDAR & IMU realism presets directly against real ADSR v1 recordings.

Measures WT901 IMU (quantization step, Allan deviation at 0.1/1/10 s, host delivery jitter)
and 2D LiDAR (TiM571 and STL-27L scan period jitter, baseline/grazing dropouts, >12 mm edge
outliers, and caster/edge stray returns) directly from ADSR v1 recordings on disk, then
compares side-by-side against old ideal defaults and new standard/high realism presets.
"""

from __future__ import annotations

import argparse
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


def allan_deviation(vals: np.ndarray, dt_s: float, taus: tuple[float, ...] = (0.1, 1.0, 10.0)) -> dict[float, float]:
    out: dict[float, float] = {}
    n = len(vals)
    for tau in taus:
        m = max(1, int(round(tau / dt_s)))
        n_clusters = n // m
        if n_clusters < 2:
            out[tau] = float("nan")
            continue
        clusters = vals[: n_clusters * m].reshape(n_clusters, m).mean(axis=1)
        diffs = np.diff(clusters)
        out[tau] = float(math.sqrt(0.5 * float(np.mean(diffs * diffs))))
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
        "rate_hz": 1.0 / med_dt,
        "non_monotonic_st": int(np.sum(dt_st_s <= 0.0)),
        "non_monotonic_hs": int(np.sum(dt_hs_s <= 0.0)),
        "accel_std_mean_mps2": float(np.mean([np.std(ax), np.std(ay), np.std(az)])),
        "gyro_std_mean_rad_s": float(np.mean([np.std(gx), np.std(gy), np.std(gz)])),
        "accel_quant_est_mps2": estimate_quant_step(az),
        "gyro_quant_est_rad_s": estimate_quant_step(gx),
        "gz_allan": allan_deviation(gz, med_dt),
        "az_allan": allan_deviation(az, med_dt),
        "delivery_lat_std_ms": float(np.std(lat_s) * 1e3),
        "dt_hs_std_ms": float(np.std(dt_hs_s) * 1e3),
    }


def measure_real_lidar(lidar_dir: Path, binned: bool = False) -> dict[str, Any]:
    recs = read_adsr_records(lidar_dir)
    hs_list: list[int] = []
    dev_ts_list: list[float] = []
    scans: list[tuple[np.ndarray, np.ndarray | None, float, float]] = []
    for _, hs, _, _, pay in recs:
        if len(pay) < 140:
            continue
        t0_us, _freq, _ = struct.unpack_from("<3d", pay, 0)
        ang_min, _ang_max, ang_inc = struct.unpack_from("<3f", pay, 96)
        n_r, n_i, n_a = struct.unpack_from("<3I", pay, 128)
        if len(pay) < 140 + n_r * 4 or n_r == 0:
            continue
        r = np.frombuffer(pay, dtype=np.float32, count=n_r, offset=140).copy()
        ang_off = 140 + (n_r + n_i) * 4
        ang = np.frombuffer(pay, dtype=np.float32, count=n_a, offset=ang_off).copy() if (n_a == n_r and len(pay) >= ang_off + n_a * 4) else None
        hs_list.append(hs)
        dev_ts_list.append(float(t0_us))
        scans.append((r, ang, float(ang_min), float(ang_inc)))
    hs_arr = np.array(hs_list, dtype=np.int64)
    dt_hs_ms = np.diff(hs_arr) * 1e-6
    dev_arr = np.array(dev_ts_list, dtype=np.float64)
    dt_dev_ms = np.diff(dev_arr) * 1e-3 if np.any(dev_arr > 0) else np.zeros(1)

    if binned:
        n_bins = 2160
        rmat = np.zeros((len(scans), n_bins), dtype=np.float32)
        two_pi = 2.0 * math.pi
        for idx, (r, ang, ang_min, ang_inc) in enumerate(scans):
            angles = ang.astype(np.float64) if ang is not None else (ang_min + np.arange(len(r)) * ang_inc)
            bins = np.floor((np.mod(angles, two_pi) / two_pi) * n_bins).astype(np.int64) % n_bins
            rmat[idx, bins] = r
    else:
        rmat = np.stack([s[0] for s in scans], axis=0)

    valid = np.isfinite(rmat) & (rmat > 0.05) & (rmat < 25.0)
    bvf = np.mean(valid, axis=0)
    stable = np.where(bvf >= 0.90)[0]
    med = np.array([float(np.median(rmat[valid[:, j], j])) if valid[:, j].any() else 0.0 for j in range(rmat.shape[1])])
    edge_mask = np.zeros(rmat.shape[1], dtype=bool)
    for j in stable:
        if (j > 0 and med[j - 1] > 0.05 and abs(med[j - 1] - med[j]) >= 0.25) or (
            j + 1 < rmat.shape[1] and med[j + 1] > 0.05 and abs(med[j + 1] - med[j]) >= 0.25
        ):
            edge_mask[j] = True

    smooth_drop_num, smooth_drop_den = 0, 0
    edge_obs, edge_gt12, edge_stray = 0, 0, 0
    for j in stable:
        vals = rmat[valid[:, j], j]
        drops = int(np.sum(~valid[:, j]))
        err = np.abs(vals - med[j])
        if edge_mask[j]:
            edge_obs += len(vals)
            edge_gt12 += int(np.sum(err > 0.012))
            edge_stray += int(np.sum((err >= 0.13) & (err <= 0.45)))
        else:
            smooth_drop_num += drops
            smooth_drop_den += len(vals) + drops

    return {
        "scans": len(scans),
        "period_mean_ms": float(np.mean(dt_hs_ms)),
        "host_period_jitter_std_ms": float(np.std(dt_hs_ms)),
        "dev_period_jitter_std_ms": float(np.std(dt_dev_ms)),
        "stable_smooth_dropout_rate": smooth_drop_num / max(1, smooth_drop_den),
        "edge_gt12mm_outlier_rate": edge_gt12 / max(1, edge_obs),
        "edge_stray_13_45cm_rate": edge_stray / max(1, edge_obs),
        "edge_beams": int(np.sum(edge_mask)),
    }


def simulate_imu_policy(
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
    base_latency_s: float,
    delivery_jitter_std_s: float,
    seed: int = 20261217,
) -> dict[str, Any]:
    """Mirror ImuNoiseModel + ImuDeliveryTimingModel math to evaluate realism preset statistics."""
    rng = np.random.default_rng(seed)
    dt_s = 1.0 / rate_hz
    root_dt = math.sqrt(dt_s)
    ab = 0.0
    gb = 0.0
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
            ab = max(-accel_rw_bound, min(accel_rw_bound, ab))
        if gyro_rw_bound > 0.0:
            gb = max(-gyro_rw_bound, min(gyro_rw_bound, gb))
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
    dt_rel_ms = np.diff(rel_ns) * 1e-6
    return {
        "accel_quant_est_mps2": estimate_quant_step(az),
        "gyro_quant_est_rad_s": estimate_quant_step(gz),
        "gz_allan": allan_deviation(gz, dt_s),
        "az_allan": allan_deviation(az, dt_s),
        "delivery_lat_std_ms": float(np.std(lat_ms)),
        "dt_rel_std_ms": float(np.std(dt_rel_ms)),
        "non_monotonic_rel": int(np.sum(np.diff(rel_ns) <= 0)),
    }


def simulate_lidar_policy(
    *,
    n_scans: int,
    nominal_period_s: float,
    range_noise_std_m: float,
    baseline_dropout_prob: float,
    edge_veiling_prob: float,
    edge_stray_prob: float,
    edge_stray_min_m: float,
    edge_stray_max_m: float,
    period_jitter_std_s: float,
    seed: int = 20261217,
) -> dict[str, Any]:
    """Mirror SweptLidarNoiseModel passes on a room + caster-edge benchmark scan."""
    rng = np.random.default_rng(seed)
    n_beams = 200
    base = np.full(n_beams, 4.5, dtype=np.float64)
    # 10 foreground caster-like edges across the scan (each 4 beams wide at 1.2 m)
    for k in range(10):
        c0 = 10 + k * 18
        base[c0 : c0 + 4] = 1.2
    edge_mask = np.zeros(n_beams, dtype=bool)
    for j in range(n_beams):
        if (j > 0 and abs(base[j - 1] - base[j]) >= 0.25) or (j + 1 < n_beams and abs(base[j + 1] - base[j]) >= 0.25):
            edge_mask[j] = True

    periods_ms = []
    smooth_drops, smooth_tot = 0, 0
    edge_obs, edge_gt12, edge_stray = 0, 0, 0
    max_jit = min(3.0 * period_jitter_std_s, 0.15 * nominal_period_s)
    prev_t = 0.0
    non_mono_rev = 0
    for _ in range(n_scans):
        jit = max(-max_jit, min(max_jit, period_jitter_std_s * float(rng.normal()))) if period_jitter_std_s > 0.0 else 0.0
        p_s = max(0.001, nominal_period_s + jit)
        next_t = prev_t + p_s
        if next_t <= prev_t:
            non_mono_rev += 1
        prev_t = next_t
        periods_ms.append(p_s * 1e3)

        r = base + rng.normal(0.0, range_noise_std_m, size=n_beams)
        if baseline_dropout_prob > 0.0:
            drop = rng.random(n_beams) < baseline_dropout_prob
            r[drop] = 0.0
        orig = r.copy()
        for j in range(n_beams):
            if orig[j] <= 0.0:
                continue
            far = 0.0
            near_jump = False
            if j > 0 and orig[j - 1] > 0.0:
                if orig[j - 1] - orig[j] >= 0.25:
                    far = max(far, orig[j - 1])
                if orig[j] - orig[j - 1] >= 0.25:
                    near_jump = True
            if j + 1 < n_beams and orig[j + 1] > 0.0:
                if orig[j + 1] - orig[j] >= 0.25:
                    far = max(far, orig[j + 1])
                if orig[j] - orig[j + 1] >= 0.25:
                    near_jump = True
            if far > 0.0 and edge_veiling_prob > 0.0 and float(rng.random()) < edge_veiling_prob:
                r[j] = orig[j] + float(rng.uniform(0.15, 0.70)) * (far - orig[j])
            elif (far > 0.0 or near_jump) and edge_stray_prob > 0.0 and float(rng.random()) < edge_stray_prob:
                delta = float(rng.uniform(edge_stray_min_m, edge_stray_max_m))
                r[j] = (orig[j] + delta) if far > 0.0 else (orig[j] - delta)

        for j in range(n_beams):
            if edge_mask[j]:
                if r[j] > 0.0:
                    edge_obs += 1
                    err = abs(r[j] - base[j])
                    if err > 0.012:
                        edge_gt12 += 1
                    if 0.13 <= err <= 0.45:
                        edge_stray += 1
            else:
                smooth_tot += 1
                if r[j] <= 0.0:
                    smooth_drops += 1

    return {
        "period_jitter_std_ms": float(np.std(periods_ms)),
        "non_monotonic_revs": non_mono_rev,
        "smooth_dropout_rate": smooth_drops / max(1, smooth_tot),
        "edge_gt12mm_outlier_rate": edge_gt12 / max(1, edge_obs),
        "edge_stray_13_45cm_rate": edge_stray / max(1, edge_obs),
    }


def build_validation_report(rec_root: Path) -> tuple[bool, str]:
    ulamr_idle = rec_root / "ulamr_a600_vesc" / "sensor_recording_20261214T124835Z_idle_still"
    ulamr_static = rec_root / "ulamr_a600_vesc" / "sensor_recording_20261215T104003Z_static_user"
    cart_idle = rec_root / "smart_cart" / "sensor_recording_20261214T125816Z_idle_still"

    real_imu_93 = measure_real_imu(ulamr_idle / "imu")
    real_imu_93_s = measure_real_imu(ulamr_static / "imu")
    real_imu_85 = measure_real_imu(cart_idle / "imu")
    real_tim0 = measure_real_lidar(ulamr_idle / "lidar0", binned=False)
    real_tim1 = measure_real_lidar(ulamr_idle / "lidar1", binned=False)
    real_stl = measure_real_lidar(cart_idle / "lidar0", binned=True)

    std_93 = rp.resolve_realism_overrides("standard", "lifter_amr")
    high_93 = rp.resolve_realism_overrides("high", "lifter_amr")
    std_85 = rp.resolve_realism_overrides("standard", "trolley_cart")

    # Old sim (ideal defaults on lifter_amr: no quant, no delivery jitter, no RW bound; no edge stray/period jitter/baseline drop)
    old_imu_93 = simulate_imu_policy(
        n_samples=6000, rate_hz=106.26, accel_noise_std=0.00516, gyro_noise_std=0.000527,
        accel_rw_std=0.001, gyro_rw_std=0.0002, accel_rw_bound=0.0, gyro_rw_bound=0.0,
        accel_quant=0.0, gyro_quant=0.0, base_latency_s=0.011, delivery_jitter_std_s=0.0,
    )
    new_imu_93_std = simulate_imu_policy(
        n_samples=6000, rate_hz=106.26, accel_noise_std=0.00516, gyro_noise_std=0.000527,
        accel_rw_std=float(std_93["imu_accel_bias_rw_std"]), gyro_rw_std=float(std_93["imu_gyro_bias_rw_std"]),
        accel_rw_bound=float(std_93["imu_accel_bias_rw_bound_mps2"]), gyro_rw_bound=float(std_93["imu_gyro_bias_rw_bound_rad_s"]),
        accel_quant=float(std_93["imu_accel_quant_mps2"]), gyro_quant=float(std_93["imu_gyro_quant_rad_s"]),
        base_latency_s=0.011, delivery_jitter_std_s=float(std_93["imu_delivery_jitter_std_s"]),
    )
    new_imu_93_high = simulate_imu_policy(
        n_samples=6000, rate_hz=106.26, accel_noise_std=0.00516, gyro_noise_std=0.000527,
        accel_rw_std=float(high_93["imu_accel_bias_rw_std"]), gyro_rw_std=float(high_93["imu_gyro_bias_rw_std"]),
        accel_rw_bound=float(high_93["imu_accel_bias_rw_bound_mps2"]), gyro_rw_bound=float(high_93["imu_gyro_bias_rw_bound_rad_s"]),
        accel_quant=float(high_93["imu_accel_quant_mps2"]), gyro_quant=float(high_93["imu_gyro_quant_rad_s"]),
        base_latency_s=0.011, delivery_jitter_std_s=float(high_93["imu_delivery_jitter_std_s"]),
    )

    old_tim = simulate_lidar_policy(
        n_scans=400, nominal_period_s=1.0 / 15.0, range_noise_std_m=0.003,
        baseline_dropout_prob=0.0, edge_veiling_prob=0.0, edge_stray_prob=0.0,
        edge_stray_min_m=0.13, edge_stray_max_m=0.45, period_jitter_std_s=0.0,
    )
    new_tim_std = simulate_lidar_policy(
        n_scans=400, nominal_period_s=1.0 / 15.0, range_noise_std_m=0.003,
        baseline_dropout_prob=float(std_93["lidar_baseline_dropout_prob"]),
        edge_veiling_prob=float(std_93["lidar_edge_veiling_prob"]),
        edge_stray_prob=float(std_93["lidar_edge_stray_prob"]),
        edge_stray_min_m=float(std_93["lidar_edge_stray_offset_min_m"]),
        edge_stray_max_m=float(std_93["lidar_edge_stray_offset_max_m"]),
        period_jitter_std_s=float(std_93["lidar_period_jitter_std_s"]),
    )
    new_tim_high = simulate_lidar_policy(
        n_scans=400, nominal_period_s=1.0 / 15.0, range_noise_std_m=0.003,
        baseline_dropout_prob=float(high_93["lidar_baseline_dropout_prob"]),
        edge_veiling_prob=float(high_93["lidar_edge_veiling_prob"]),
        edge_stray_prob=float(high_93["lidar_edge_stray_prob"]),
        edge_stray_min_m=float(high_93["lidar_edge_stray_offset_min_m"]),
        edge_stray_max_m=float(high_93["lidar_edge_stray_offset_max_m"]),
        period_jitter_std_s=float(high_93["lidar_period_jitter_std_s"]),
    )
    new_stl_std = simulate_lidar_policy(
        n_scans=400, nominal_period_s=1.0 / 9.90, range_noise_std_m=0.002,
        baseline_dropout_prob=float(std_85["lidar_baseline_dropout_prob"]),
        edge_veiling_prob=float(std_85["lidar_edge_veiling_prob"]),
        edge_stray_prob=float(std_85["lidar_edge_stray_prob"]),
        edge_stray_min_m=float(std_85["lidar_edge_stray_offset_min_m"]),
        edge_stray_max_m=float(std_85["lidar_edge_stray_offset_max_m"]),
        period_jitter_std_s=float(std_85["lidar_period_jitter_std_s"]),
    )

    checks = [
        ("imu_monotonic_new_std", new_imu_93_std["non_monotonic_rel"] == 0),
        ("imu_monotonic_new_high", new_imu_93_high["non_monotonic_rel"] == 0),
        ("imu_accel_quant_matches_wt901", abs(new_imu_93_std["accel_quant_est_mps2"] - real_imu_93["accel_quant_est_mps2"]) < 1e-4),
        ("imu_gyro_quant_matches_wt901", abs(new_imu_93_std["gyro_quant_est_rad_s"] - real_imu_85["gyro_quant_est_rad_s"]) < 1e-4),
        ("imu_delivery_jitter_in_real_band", 0.10 <= new_imu_93_std["delivery_lat_std_ms"] <= 0.80),
        ("tim571_edge_gt12mm_in_real_band", 0.05 <= new_tim_std["edge_gt12mm_outlier_rate"] <= 0.20),
        ("tim571_edge_stray_active", new_tim_std["edge_stray_13_45cm_rate"] > 0.005),
        ("stl27l_period_jitter_matches_real", 0.25 <= new_stl_std["period_jitter_std_ms"] <= 0.60),
        ("stl27l_dropout_in_real_band", 0.002 <= new_stl_std["smooth_dropout_rate"] <= 0.015),
        ("lidar_monotonic_revs", new_tim_std["non_monotonic_revs"] == 0 and new_stl_std["non_monotonic_revs"] == 0),
    ]
    all_ok = all(ok for _, ok in checks)

    lines = [
        "# Lane B Sensor Fidelity Validation Against Real ADSR v1 Recordings",
        "",
        f"- **Recordings root:** `{rec_root}`",
        "- **Real datasets measured:** `ulamr_a600_vesc` (`.93` TiM571 + WT901: `124835Z_idle_still`, `104003Z_static_user`) and `smart_cart` (`.85` STL-27L + WT901: `125816Z_idle_still`).",
        f"- **Overall validation verdict:** **{'PASS' if all_ok else 'FAIL'}** ({sum(ok for _, ok in checks)}/{len(checks)} checks passed).",
        "",
        "## 1. WT901 IMU Comparison (Real Recording vs Old Ideal Sim vs New Realism Presets)",
        "",
        "| Metric | Real `.93` idle / static | Real `.85` idle | Old Sim (`ideal`) | New Sim (`standard`) | New Sim (`high`) |",
        "|---|---:|---:|---:|---:|---:|",
        f"| Accel 16-bit ADC LSB (`m/s^2`) | `{real_imu_93['accel_quant_est_mps2']:.6f}` | `{real_imu_85['accel_quant_est_mps2']:.6f}` | `{old_imu_93['accel_quant_est_mps2']:.6f}` (none) | `{new_imu_93_std['accel_quant_est_mps2']:.6f}` | `{new_imu_93_high['accel_quant_est_mps2']:.6f}` |",
        f"| Gyro 16-bit ADC LSB (`rad/s`) | `{real_imu_93['gyro_quant_est_rad_s']:.7f}` | `{real_imu_85['gyro_quant_est_rad_s']:.7f}` | `{old_imu_93['gyro_quant_est_rad_s']:.7f}` (none) | `{new_imu_93_std['gyro_quant_est_rad_s']:.7f}` | `{new_imu_93_high['gyro_quant_est_rad_s']:.7f}` |",
        f"| Gyro Z Allan Dev @ `0.1 s` (`rad/s`) | `{real_imu_93['gz_allan'][0.1]:.6f}` | `{real_imu_85['gz_allan'][0.1]:.6f}` | `{old_imu_93['gz_allan'][0.1]:.6f}` | `{new_imu_93_std['gz_allan'][0.1]:.6f}` | `{new_imu_93_high['gz_allan'][0.1]:.6f}` |",
        f"| Gyro Z Allan Dev @ `1.0 s` (`rad/s`) | `{real_imu_93['gz_allan'][1.0]:.6f}` | `{real_imu_85['gz_allan'][1.0]:.6f}` | `{old_imu_93['gz_allan'][1.0]:.6f}` | `{new_imu_93_std['gz_allan'][1.0]:.6f}` | `{new_imu_93_high['gz_allan'][1.0]:.6f}` |",
        f"| Gyro Z Allan Dev @ `10.0 s` (`rad/s`) | `{real_imu_93['gz_allan'][10.0]:.6f}` | `{real_imu_85['gz_allan'][10.0]:.6f}` | `{old_imu_93['gz_allan'][10.0]:.6f}` | `{new_imu_93_std['gz_allan'][10.0]:.6f}` | `{new_imu_93_high['gz_allan'][10.0]:.6f}` |",
        f"| Host delivery latency jitter std (`ms`) | `{real_imu_93['delivery_lat_std_ms']:.3f}` / `{real_imu_93_s['delivery_lat_std_ms']:.3f}` | `{real_imu_85['delivery_lat_std_ms']:.3f}` | `{old_imu_93['delivery_lat_std_ms']:.3f}` | `{new_imu_93_std['delivery_lat_std_ms']:.3f}` | `{new_imu_93_high['delivery_lat_std_ms']:.3f}` |",
        f"| Non-monotonic timestamps | `{real_imu_93['non_monotonic_st']}` | `{real_imu_85['non_monotonic_st']}` | `{old_imu_93['non_monotonic_rel']}` | `{new_imu_93_std['non_monotonic_rel']}` | `{new_imu_93_high['non_monotonic_rel']}` |",
        "",
        "## 2. 2D LiDAR Comparison (SICK TiM571 `.93` & LDROBOT STL-27L `.85`)",
        "",
        "| Metric | Real TiM571 (`lidar0` / `lidar1`) | Real STL-27L (`.85`) | Old Sim (`ideal`) | New TiM571 (`standard` / `high`) | New STL-27L (`standard`) |",
        "|---|---:|---:|---:|---:|---:|",
        f"| Scan period jitter std (`ms`) | dev `{real_tim0['dev_period_jitter_std_ms']:.3f}` / host `{real_tim0['host_period_jitter_std_ms']:.3f}` | `{real_stl['host_period_jitter_std_ms']:.3f}` | `{old_tim['period_jitter_std_ms']:.3f}` | `{new_tim_std['period_jitter_std_ms']:.3f}` / `{new_tim_high['period_jitter_std_ms']:.3f}` | `{new_stl_std['period_jitter_std_ms']:.3f}` |",
        f"| Smooth-surface dropout rate | `{real_tim0['stable_smooth_dropout_rate']*100:.3f}%` / `{real_tim1['stable_smooth_dropout_rate']*100:.3f}%` | `{real_stl['stable_smooth_dropout_rate']*100:.3f}%` | `{old_tim['smooth_dropout_rate']*100:.3f}%` | `{new_tim_std['smooth_dropout_rate']*100:.3f}%` / `{new_tim_high['smooth_dropout_rate']*100:.3f}%` | `{new_stl_std['smooth_dropout_rate']*100:.3f}%` |",
        f"| Edge `>12 mm` outlier rate | `{real_tim0['edge_gt12mm_outlier_rate']*100:.2f}%` / `{real_tim1['edge_gt12mm_outlier_rate']*100:.2f}%` | n/a (binned) | `{old_tim['edge_gt12mm_outlier_rate']*100:.2f}%` | `{new_tim_std['edge_gt12mm_outlier_rate']*100:.2f}%` / `{new_tim_high['edge_gt12mm_outlier_rate']*100:.2f}%` | `{new_stl_std['edge_gt12mm_outlier_rate']*100:.2f}%` |",
        f"| Edge stray `[0.13, 0.45] m` rate | `{real_tim0['edge_stray_13_45cm_rate']*100:.3f}%` / `{real_tim1['edge_stray_13_45cm_rate']*100:.3f}%` | n/a | `{old_tim['edge_stray_13_45cm_rate']*100:.3f}%` | `{new_tim_std['edge_stray_13_45cm_rate']*100:.3f}%` / `{new_tim_high['edge_stray_13_45cm_rate']*100:.3f}%` | `{new_stl_std['edge_stray_13_45cm_rate']*100:.3f}%` |",
        "",
        "## 3. Automated Validation Checks",
        "",
    ]
    for name, ok in checks:
        lines.append(f"- [{'PASS' if ok else 'FAIL'}] `{name}`")
    lines.append("")
    return all_ok, "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--recordings-root",
        type=Path,
        default=Path(os.environ.get("GAZEBO_SIM_RECORDINGS_DIR", str(REPO_ROOT.parent / "sensor_recordings"))),
        help="Root directory containing ulamr_a600_vesc/ and smart_cart/ ADSR recordings",
    )
    parser.add_argument("--report-out", type=Path, default=None, help="Optional Markdown report output path")
    args = parser.parse_args(argv)

    ok, md = build_validation_report(args.recordings_root)
    print(md)
    if args.report_out is not None:
        args.report_out.parent.mkdir(parents=True, exist_ok=True)
        args.report_out.write_text(md, encoding="utf-8")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
