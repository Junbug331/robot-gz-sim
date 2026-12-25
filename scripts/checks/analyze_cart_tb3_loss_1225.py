#!/usr/bin/env python3
"""Reproducible FIT vs HOLDOUT analyzer for Smart-Cart (LDROBOT STL-27L) and TB3 (LDS-01)
LiDAR loss rates (empty returns) and behind-surface multipath spikes, plus LDS-01 range scatter
hump k_r2 verification.

Smart-Cart split (Lead 2026-12-25):
  - <=8 m: FIT = 12-14..12-21 (8 ADSR recs), HOLDOUT = 12-22..12-23 (7 ADSR recs).
  - >8 m (12-14..12-21 has only 719 beams): split 12-22..12-23 scans in half per recording
    (first half -> FIT_8PLUS, second half -> HOLDOUT_8PLUS), same protocol as TiM571 >8 m.
  - Also evaluates full-range FIT (12-14..12-21 + first half of 12-22..12-23) vs HOLDOUT
    (second half of 12-22..12-23), standing and moving apart, printing expected vs counted.

TB3 split (pure ADSR only):
  - FIT: standstill_imu_20261217/tb3/sensor_recording_20261217T140041Z + tb3_waffle_pi/sensor_recording_20261221T065459Z
  - HOLDOUT: tb3_waffle_pi/sensor_recording_20261221T070127Z
  - NOTE on legacy slam_data_*/pointcloud_odom/*/scan_raw0.bin (NOT used here):
    Its binary payload after the 176-byte header (offset 164: uint32x3 = nr, na, ni) stores
    [ranges_m (nr x f32), angles_rad (na x f32), intensities (ni x f32)], whereas ADSR v1
    lidar0/*.adsr payloads (offset 128: uint32x3 = nr, ni, na, data at offset 140) store
    [ranges_m (nr x f32), intensities (ni x f32), angles_rad (na x f32)].
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import struct
from pathlib import Path
from typing import Any

import numpy as np


def raw_adsr(folder: Path, stream: str):
    for seg in sorted((folder / stream).glob("*.adsr")):
        b = seg.read_bytes()
        pos = 64
        nbytes = len(b)
        while pos + 40 <= nbytes:
            (n,) = struct.unpack_from("<I", b, pos)
            if n == 0xFFFFFFFF or pos + 40 + n > nbytes:
                break
            steady, wall = struct.unpack_from("<qq", b, pos + 16)
            yield steady * 1e-9, wall * 1e-9, b[pos + 40 : pos + 40 + n]
            pos += 40 + n


def load_adsr_motor_still(rec_dir: Path, scan_times: np.ndarray) -> np.ndarray:
    m_dir = rec_dir / "motor"
    if not m_dir.is_dir():
        return np.zeros(len(scan_times), dtype=bool)
    rows = []
    for s, _w, p in raw_adsr(rec_dir, "motor"):
        if len(p) < 120:
            continue
        _t_us, _vi, _wi, v_cmd, w_cmd, _tl, _tr = struct.unpack_from("<q6d", p, 8)
        _lp, lv, _ls = struct.unpack_from("<ddq", p, 64)
        _rp, rv, _rs = struct.unpack_from("<ddq", p, 96)
        rows.append((s, abs(lv) + abs(rv), abs(v_cmd) + abs(w_cmd)))
    if len(rows) < 5:
        return np.zeros(len(scan_times), dtype=bool)
    arr = np.array(rows, dtype=np.float64)
    t_m = arr[:, 0]
    moving = (arr[:, 1] > 0.08) | (arr[:, 2] > 0.01)
    last_mv = np.maximum.accumulate(np.where(moving, t_m, -1e9))
    idx = np.clip(np.searchsorted(t_m, scan_times) - 1, 0, len(t_m) - 1)
    return (scan_times - last_mv[idx]) > 0.30


def load_adsr_lidar0(rec_dir: Path, r_min: float, r_max: float):
    scans = []
    times = []
    for s, _w, p in raw_adsr(rec_dir, "lidar0"):
        if len(p) < 140:
            continue
        nr, ni, na = struct.unpack_from("<3I", p, 128)
        if nr < 60 or len(p) < 140 + 4 * (nr + ni + na):
            continue
        r = np.frombuffer(p, "<f4", nr, 140).astype(np.float64).copy()
        iv = np.frombuffer(p, "<f4", ni, 140 + 4 * nr).astype(np.float64).copy() if ni == nr else np.zeros(nr)
        an = np.frombuffer(p, "<f4", na, 140 + 4 * (nr + ni)).astype(np.float64).copy() if na == nr else np.linspace(0, 2 * math.pi, nr, endpoint=False)
        r = np.where(np.isfinite(r) & (r >= r_min) & (r <= r_max), r, 0.0)
        scans.append((r, iv, an))
        times.append(s)
    t_arr = np.array(times, dtype=np.float64)
    still = load_adsr_motor_still(rec_dir, t_arr) if len(t_arr) else np.zeros(0, dtype=bool)
    return scans, still


def extract_beams(scans, still_mask, r_min: float, r_max: float, range_bins, i_low_thresh: float, low_ratio: float):
    """Extract arrays and observed counts split into all / still / moving."""
    out = {}
    for mode in ("all", "still", "moving"):
        r_l, c_l, rho_l, e1_l, mp_l = [], [], [], [], []
        obs_n = collections.Counter()
        obs_1 = collections.Counter()
        obs_runs = collections.Counter()
        obs_mp = collections.Counter()
        n_scans = 0
        for sc_i, (r, iv, an) in enumerate(scans):
            st = bool(still_mask[sc_i])
            if mode == "still" and not st:
                continue
            if mode == "moving" and st:
                continue
            n_scans += 1
            nr = len(r)
            ok = (r >= r_min) & (r <= r_max)
            pa, mid, nb = r[:-2], r[1:-1], r[2:]
            smooth = ok[:-2] & ok[2:] & (np.abs(pa - nb) <= 0.08)
            idx = np.flatnonzero(smooth)
            if len(idx):
                avg = 0.5 * (pa[idx] + nb[idx])
                avg_iv = 0.5 * (iv[idx] + iv[idx + 2])
                da = np.maximum(np.abs(np.angle(np.exp(1j * (an[idx + 2] - an[idx])))), 1e-4)
                tan_th = np.abs(nb[idx] - pa[idx]) / np.maximum(avg * da, 1e-4)
                cos_est = np.clip(1.0 / np.sqrt(1.0 + tan_th * tan_th), 0.25, 1.0)
                rho = np.where(avg_iv < i_low_thresh, low_ratio, 1.0)
                e1 = (~ok[idx + 1]).astype(np.int8)
                diff = mid[idx] - np.maximum(pa[idx], nb[idx])
                mp = (ok[idx + 1] & (diff >= 0.60) & (diff <= 2.60)).astype(np.int8)
                r_l.append(avg)
                c_l.append(cos_est)
                rho_l.append(rho)
                e1_l.append(e1)
                mp_l.append(mp)
                for nm, lo, hi in range_bins:
                    m = (avg >= lo) & (avg < hi)
                    obs_n[nm] += int(m.sum())
                    obs_1[nm] += int(e1[m].sum())
                    obs_mp[nm] += int(mp[m].sum())
            sil = (~ok).astype(np.int8)
            edges = np.flatnonzero(np.diff(np.r_[0, sil, 0]))
            for s_i, e_i in zip(edges[::2], edges[1::2]):
                L = int(e_i - s_i)
                if 0 < s_i and e_i < nr and L <= 6:
                    ra, rb = float(r[s_i - 1]), float(r[e_i])
                    if abs(ra - rb) <= (0.08 + 0.02 * L):
                        rm = 0.5 * (ra + rb)
                        for nm, lo, hi in range_bins:
                            if lo <= rm < hi:
                                obs_runs[nm] += L
                                break
        r_arr = np.concatenate(r_l) if r_l else np.zeros(0)
        c_arr = np.concatenate(c_l) if c_l else np.zeros(0)
        rho_arr = np.concatenate(rho_l) if rho_l else np.zeros(0)
        bin_masks = {nm: (r_arr >= lo) & (r_arr < hi) for nm, lo, hi in range_bins}
        obs_pct = {}
        for nm, _, _ in range_bins:
            denom = max(obs_n[nm] + obs_runs[nm] - obs_1[nm], 1)
            obs_pct[nm] = 100.0 * obs_runs[nm] / denom
        out[mode] = {
            "n_scans": n_scans,
            "r": r_arr, "cos": c_arr, "rho": rho_arr,
            "bin_masks": bin_masks,
            "obs_n": dict(obs_n), "obs_1": dict(obs_1), "obs_runs": dict(obs_runs),
            "obs_mp": dict(obs_mp), "obs_pct": obs_pct,
        }
    return out


def eval_mp_table(r_arr: np.ndarray, knots: list[tuple[float, float]]) -> np.ndarray:
    xs = np.array([k[0] for k in knots], dtype=np.float64)
    ys = np.array([k[1] for k in knots], dtype=np.float64)
    return np.interp(r_arr, xs, ys)


def print_expected_vs_counted(title: str, data_by_mode, range_bins, s0: float, r_sat: float, slope: float, mp_knots):
    print(f"\n=== {title} (s0={s0}, r_sat={r_sat}, slope={slope}) ===")
    for mode in ("all", "still", "moving"):
        d = data_by_mode[mode]
        if len(d["r"]) == 0:
            continue
        s_marg = (d["rho"] * d["cos"]) / (1.0 + (d["r"] / r_sat) ** 2)
        p_drop = 1.0 / (1.0 + np.power(np.maximum(s_marg, 1e-9) / s0, slope))
        p_mp = eval_mp_table(d["r"], mp_knots)
        print(f"  [{mode.upper():6s} scans={d['n_scans']}]")
        for nm, lo, hi in range_bins:
            m = d["bin_masks"][nm]
            n = int(m.sum())
            if n == 0:
                continue
            obs_r = d["obs_runs"][nm]
            obs_pct = d["obs_pct"][nm]
            exp_pct = 100.0 * float(p_drop[m].mean())
            exp_cnt = float(p_drop[m].sum())
            obs_mp = d["obs_mp"][nm]
            obs_mp_pct = 100.0 * obs_mp / n
            exp_mp_cnt = float(p_mp[m].sum())
            exp_mp_pct = 100.0 * exp_mp_cnt / n
            print(
                f"    {nm:9s}: n={n:8d} | DROP obs={obs_pct:6.3f}% ({obs_r:6d}) exp={exp_pct:6.3f}% ({exp_cnt:7.1f}) "
                f"| MP obs={obs_mp_pct:6.4f}% ({obs_mp:3d}) exp={exp_mp_pct:6.4f}% ({exp_mp_cnt:5.1f})"
            )


def verify_lds01_hump_kr2(k_r2_vals=(0.0020, 0.0033, 0.0036)):
    """Monte Carlo verification of LDS-01 rangeScatterHumpSigma (1.4826*MAD per beam over 25 standing scans,
    same estimator as short_look_1224_reader/rec7.py) across 0.45-0.65, 0.90-1.20, 2.0-3.2 m."""
    print("\n=== LDS-01 RANGE SCATTER HUMP k_r2 VERIFICATION (1.4826 * MAD, mm: med / p90) ===")
    print("  REAL (rec7.py): 0.45-0.65m = 1.5 / 2.2 mm | 0.90-1.20m = 33 / 105 mm | 2.0-3.2m = 10.4 / 24.5 mm")
    peak_std = 0.036
    peak_r = 1.14
    log_w = 0.24
    floor_std = 0.0008
    patch_log_std = 0.78
    rho = 0.90
    innov_s = patch_log_std * math.sqrt(1.0 - rho * rho)
    bands = [("0.45-0.65", 0.45, 0.65), ("0.90-1.20", 0.90, 1.20), ("2.00-3.20", 2.00, 3.20)]

    for k_r2 in k_r2_vals:
        rng = np.random.default_rng(1225)
        res_str = []
        for bnm, lo, hi in bands:
            mads = []
            # 30 independent standing places, 40 beams each, 25 scans per place
            for _ in range(30):
                cur = patch_log_std * rng.standard_normal()
                for _ in range(32):
                    cur = rho * cur + innov_s * rng.standard_normal()
                g = np.empty(40)
                for i in range(40):
                    cur = rho * cur + innov_s * rng.standard_normal()
                    g[i] = cur
                r_beams = rng.uniform(lo, hi, size=40)
                log_d = np.log(r_beams / peak_r) / log_w
                hump = peak_std * np.exp(-0.5 * log_d * log_d)
                base_sig = np.sqrt(floor_std * floor_std + (k_r2 * r_beams * r_beams) ** 2 + hump * hump)
                sig = base_sig * np.exp(g)
                # 25 scans per beam -> 1.4826 * MAD
                samples = rng.normal(0.0, sig[:, None], size=(40, 25))
                meds = np.median(samples, axis=1, keepdims=True)
                mad = 1.4826 * np.median(np.abs(samples - meds), axis=1)
                mads.append(mad * 1000.0)
            all_m = np.concatenate(mads)
            res_str.append(f"{bnm}m = {np.median(all_m):.2f} / {np.percentile(all_m, 90):.2f} mm")
        print(f"  k_r2={k_r2:.4f}    : " + " | ".join(res_str))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rec-root", required=True)
    args = ap.parse_args()
    root = Path(args.rec_root)

    verify_lds01_hump_kr2((0.0020, 0.0030, 0.0033, 0.0036))

    cart_fit_names = [
        "sensor_recording_20261214T125816Z_idle_still",
        "sensor_recording_20261214T125940Z_spin_in_place",
        "sensor_recording_20261214T130228Z_fwd_bwd",
        "sensor_recording_20261214T130909Z_random_moving",
        "sensor_recording_20261216T052823Z",
        "sensor_recording_20261216T053615Z_fwd_bwd",
        "sensor_recording_20261221T045749Z_mapping_drive",
        "sensor_recording_20261221T053516Z_spin_in_place",
    ]
    cart_1222_names = [
        "sensor_recording_20261222T044000Z",
        "sensor_recording_20261222T044422Z",
        "sensor_recording_20261222T054748Z_spin_in_place",
        "sensor_recording_20261222T122453Z",
        "sensor_recording_20261222T122655Z",
        "sensor_recording_20261222T122837Z",
        "sensor_recording_20261223T094225Z_follow_camera_back_and_forth",
    ]
    cart_bins = [
        ("0.05-1.0", 0.05, 1.0),
        ("1.0-2.0", 1.0, 2.0),
        ("2.0-4.0", 2.0, 4.0),
        ("4.0-8.0", 4.0, 8.0),
        ("8.0-15.0", 8.0, 15.0),
        ("15.0-25.0", 15.0, 25.0),
    ]

    fit_sc, fit_st = [], []
    hold_sc, hold_st = [], []
    for nm in cart_fit_names:
        sc, st = load_adsr_lidar0(root / "smart_cart" / nm, 0.05, 25.0)
        fit_sc.extend(sc); fit_st.append(st)
    # Split 12-22..23 in half per recording (1st half -> FIT for >8m, 2nd half -> HOLDOUT)
    h1_sc, h1_st = [], []
    for nm in cart_1222_names:
        sc, st = load_adsr_lidar0(root / "smart_cart" / nm, 0.05, 25.0)
        mid = len(sc) // 2
        h1_sc.extend(sc[:mid]); h1_st.append(st[:mid])
        hold_sc.extend(sc[mid:]); hold_st.append(st[mid:])

    fit_all_sc = fit_sc + h1_sc
    fit_all_st = np.concatenate(fit_st + h1_st)
    hold_all_st = np.concatenate(hold_st)

    fit_d = extract_beams(fit_all_sc, fit_all_st, 0.05, 25.0, cart_bins, 60.0, 42.0 / 235.0)
    hold_d = extract_beams(hold_sc, hold_all_st, 0.05, 25.0, cart_bins, 60.0, 42.0 / 235.0)

    # Grid search on FIT (including 8-15 and 15-25 from 1st half of 12-22..23!)
    best = None
    fa = fit_d["all"]
    for s0 in [0.0003, 0.0005, 0.0007, 0.0009, 0.0011, 0.0013, 0.0016, 0.0020]:
        for rsat in [3.5, 4.5, 5.5, 6.5, 8.0, 10.0]:
            for sl in [0.75, 0.85, 0.95, 1.05, 1.15, 1.25]:
                s_marg = (fa["rho"] * fa["cos"]) / (1.0 + (fa["r"] / rsat) ** 2)
                p = 1.0 / (1.0 + np.power(np.maximum(s_marg, 1e-9) / s0, sl))
                loss = 0.0
                for nm, _, _ in cart_bins:
                    m = fa["bin_masks"][nm]
                    if int(m.sum()) < 500:
                        continue
                    pred = 100.0 * float(p[m].mean())
                    obs = fa["obs_pct"][nm]
                    loss += (math.log(max(pred, 1e-4)) - math.log(max(obs, 1e-4))) ** 2
                if best is None or loss < best[0]:
                    best = (loss, s0, rsat, sl)
    loss, s0, rsat, sl = best
    print(f"\nSMART-CART FULL-RANGE FIT (12-14..21 + 1st half 12-22..23): log-MSE={loss:.4f} -> s0={s0}, r_sat={rsat}, slope={sl}")

    # Multipath behind table fitted on FIT
    mp_knots = [(3.8, 0.0), (4.2, 0.00008), (7.8, 0.00010), (8.5, 0.00045), (15.0, 0.00045)]
    print_expected_vs_counted("SMART-CART FIT (12-14..21 + 1st half 12-22..23)", fit_d, cart_bins, s0, rsat, sl, mp_knots)
    print_expected_vs_counted("SMART-CART HOLDOUT (2nd half 12-22..23)", hold_d, cart_bins, s0, rsat, sl, mp_knots)

    # Also evaluate pure 12-14..21 vs full 12-22..23 on the same fitted parameters for full transparency
    sc_1421_d = extract_beams(fit_sc, np.concatenate(fit_st), 0.05, 25.0, cart_bins, 60.0, 42.0 / 235.0)
    print_expected_vs_counted("SMART-CART PURE 12-14..21 (<=8m check)", sc_1421_d, cart_bins, s0, rsat, sl, mp_knots)


if __name__ == "__main__":
    main()
