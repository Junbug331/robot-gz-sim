#!/usr/bin/env python3
"""Decompose real Smart-Cart (LDROBOT STL-27L) wall scatter:
  (A) Pure temporal per-beam radial scatter at standstill (1.4826 * MAD over time at fixed bearing)
  (B) Pure static spatial wall texture/waviness (line-fit residual of time-averaged wall profile, odd vs even scans!)
  (C) Per-scan radial high-frequency scatter (beam-to-beam second-difference / sqrt(6) — kills linear slope & smooth curvature!)
  (D) Per-scan line-fit residual vs speed |v|, angular speed |w|, range r, and wall orientation (parallel vs oblique)

Split:
  - FIT:     12-14..12-21 (9 ADSR recs)
  - HOLDOUT: 12-22..12-23 (7 ADSR recs)
"""
from __future__ import annotations

import argparse
import math
import struct
from pathlib import Path
import numpy as np


def raw_adsr(folder: Path, stream: str):
    d = folder / stream
    if not d.is_dir():
        return
    for seg in sorted(d.glob("*.adsr")):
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


def load_motor_kinematics(rec_dir: Path, scan_times: np.ndarray):
    m_dir = rec_dir / "motor"
    if not m_dir.is_dir() or len(scan_times) == 0:
        z = np.zeros(len(scan_times), dtype=np.float64)
        return np.zeros(len(scan_times), dtype=bool), z, z
    rows = []
    for s, _w, p in raw_adsr(rec_dir, "motor"):
        if len(p) < 120:
            continue
        _t_us, vi, wi, v_cmd, w_cmd, _tl, _tr = struct.unpack_from("<q6d", p, 8)
        _lp, lv, _ls = struct.unpack_from("<ddq", p, 64)
        _rp, rv, _rs = struct.unpack_from("<ddq", p, 96)
        v_est = abs(vi) if (math.isfinite(vi) and abs(vi) > 1e-4) else abs(0.5 * (lv + rv) * 0.075)
        w_est = abs(wi) if (math.isfinite(wi) and abs(wi) > 1e-4) else abs((rv - lv) * 0.075 / 0.415)
        rows.append((s, abs(lv) + abs(rv), abs(v_cmd) + abs(w_cmd), v_est, w_est))
    if len(rows) < 5:
        z = np.zeros(len(scan_times), dtype=np.float64)
        return np.zeros(len(scan_times), dtype=bool), z, z
    arr = np.array(rows, dtype=np.float64)
    t_m = arr[:, 0]
    moving = (arr[:, 1] > 0.08) | (arr[:, 2] > 0.01)
    last_mv = np.maximum.accumulate(np.where(moving, t_m, -1e9))
    idx = np.clip(np.searchsorted(t_m, scan_times) - 1, 0, len(t_m) - 1)
    still = (scan_times - last_mv[idx]) > 0.30
    return still, arr[idx, 3], arr[idx, 4]


def load_lidar0(rec_dir: Path, r_min: float = 0.25, r_max: float = 12.0):
    scans, times = [], []
    for s, _w, p in raw_adsr(rec_dir, "lidar0"):
        if len(p) < 140:
            continue
        nr, ni, na = struct.unpack_from("<3I", p, 128)
        if nr < 60 or len(p) < 140 + 4 * (nr + ni + na):
            continue
        r = np.frombuffer(p, "<f4", nr, 140).astype(np.float64).copy()
        an = (
            np.frombuffer(p, "<f4", na, 140 + 4 * (nr + ni)).astype(np.float64).copy()
            if na == nr
            else np.linspace(0, 2 * math.pi, nr, endpoint=False)
        )
        r = np.where(np.isfinite(r) & (r >= r_min) & (r <= r_max), r, 0.0)
        scans.append((r, an))
        times.append(s)
    t_arr = np.array(times, dtype=np.float64)
    still, v_arr, w_arr = load_motor_kinematics(rec_dir, t_arr)
    return scans, t_arr, still, v_arr, w_arr


def extract_wall_segments(r: np.ndarray, an: np.ndarray, min_pts: int = 25, max_jump_m: float = 0.06):
    nr = len(r)
    ok = r > 0.0
    xs = r * np.cos(an)
    ys = r * np.sin(an)
    segs = []
    i = 0
    while i < nr:
        if not ok[i]:
            i += 1
            continue
        j = i + 1
        while j < nr and ok[j]:
            if math.hypot(xs[j] - xs[j - 1], ys[j] - ys[j - 1]) > max_jump_m:
                break
            j += 1
        if j - i >= min_pts:
            win = 30
            for k in range(i, j - min_pts + 1, win // 2):
                end = min(k + win, j)
                if end - k < min_pts:
                    continue
                px, py = xs[k:end], ys[k:end]
                if math.hypot(px[-1] - px[0], py[-1] - py[0]) < 0.35:
                    continue
                mx, my = px.mean(), py.mean()
                dx, dy = px - mx, py - my
                sxx = float(np.dot(dx, dx))
                syy = float(np.dot(dy, dy))
                sxy = float(np.dot(dx, dy))
                theta = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
                nx, ny = -math.sin(theta), math.cos(theta)
                res = dx * nx + dy * ny
                rms = float(np.sqrt(np.mean(res * res)))
                if rms > 0.018:
                    continue
                mad_sig = float(1.4826 * np.median(np.abs(res - np.median(res))))
                r_seg = r[k:end]
                r_mid = float(np.median(r_seg))
                ang_mid = float(an[(k + end) // 2])
                cos_inc = abs(math.cos(ang_mid) * nx + math.sin(ang_mid) * ny)
                # Second difference of range (kills constant, linear slope, and smooth curvature!)
                d2r = np.diff(r_seg, n=2)
                radial_hf = float(1.4826 * np.median(np.abs(d2r - np.median(d2r))) / math.sqrt(6.0))
                # First difference of perpendicular residual
                dres = np.diff(res)
                perp_hf = float(1.4826 * np.median(np.abs(dres - np.median(dres))) / math.sqrt(2.0))
                # Lag-1 autocorrelation of perpendicular residual
                r0 = res[:-1] - res[:-1].mean()
                r1 = res[1:] - res[1:].mean()
                denom = math.sqrt(float(np.dot(r0, r0) * np.dot(r1, r1)))
                lag1 = float(np.dot(r0, r1) / denom) if denom > 1e-12 else 0.0
                segs.append({
                    "k0": k, "k1": end, "r_mid": r_mid, "cos_inc": cos_inc,
                    "mad_mm": mad_sig * 1000.0, "rms_mm": rms * 1000.0,
                    "radial_hf_mm": radial_hf * 1000.0, "perp_hf_mm": perp_hf * 1000.0,
                    "lag1": lag1, "nx": nx, "ny": ny, "res": res,
                })
        i = j
    return segs


def analyze_still_temporal_vs_spatial(scans, still_mask):
    """Align still scans on a common 0.5-deg angular grid (STL-27L beam count varies slightly scan to scan!)
    and measure:
      - temporal per-bearing radial 1.4826 * MAD (pure white sensor noise at standstill)
      - odd-vs-even time-averaged wall residual correlation (pure static physical wall texture!)
      - spatial RMS/MAD of the static wall profile
    """
    n = len(scans)
    temp_radial_mads = []
    temp_radial_by_r = {b: [] for b in [(0.5, 1.5), (1.5, 3.0), (3.0, 5.0), (5.0, 8.0)]}
    odd_even_corrs = []
    static_wall_mads = []
    n_blocks = 0
    # 720-bin angular grid (0.5 deg)
    n_bins = 720
    bin_ang = np.linspace(-math.pi, math.pi, n_bins, endpoint=False) + (math.pi / n_bins)
    i = 0
    while i < n:
        if not still_mask[i]:
            i += 1
            continue
        j = i
        while j < n and still_mask[j]:
            j += 1
        if j - i >= 25:
            block = scans[i : min(j, i + 100)]
            T = len(block)
            grid = np.full((T, n_bins), np.nan, dtype=np.float64)
            for t_idx, (r, an) in enumerate(block):
                ok = r > 0.25
                a_wrap = (an[ok] + math.pi) % (2.0 * math.pi)
                b_idx = np.clip((a_wrap / (2.0 * math.pi) * n_bins).astype(np.int64), 0, n_bins - 1)
                grid[t_idx, b_idx] = r[ok]
            cnt = np.sum(np.isfinite(grid), axis=0)
            good = cnt >= int(0.75 * T)
            if good.sum() < 40:
                i = j
                continue
            n_blocks += 1
            med_all = np.zeros(n_bins, dtype=np.float64)
            med_odd = np.zeros(n_bins, dtype=np.float64)
            med_evn = np.zeros(n_bins, dtype=np.float64)
            med_all[good] = np.nanmedian(grid[:, good], axis=0)
            med_odd[good] = np.nanmedian(grid[0::2, good], axis=0)
            med_evn[good] = np.nanmedian(grid[1::2, good], axis=0)
            segs = extract_wall_segments(med_all, bin_ang, min_pts=20)
            for seg in segs:
                k0, k1 = seg["k0"], seg["k1"]
                static_wall_mads.append(seg["mad_mm"])
                # Temporal radial MAD per angle bin across the stationary scans
                sub = grid[:, k0:k1]
                b_med = np.nanmedian(sub, axis=0, keepdims=True)
                b_mad = 1.4826 * np.nanmedian(np.abs(sub - b_med), axis=0) * 1000.0
                b_mad = b_mad[np.isfinite(b_mad)]
                temp_radial_mads.extend(b_mad.tolist())
                for (lo, hi), lst in temp_radial_by_r.items():
                    if lo <= seg["r_mid"] < hi:
                        lst.extend(b_mad.tolist())
                # Odd vs even residual correlation on the exact same wall segment!
                xo, yo = med_odd[k0:k1] * np.cos(bin_ang[k0:k1]), med_odd[k0:k1] * np.sin(bin_ang[k0:k1])
                xe, ye = med_evn[k0:k1] * np.cos(bin_ang[k0:k1]), med_evn[k0:k1] * np.sin(bin_ang[k0:k1])
                ro = (xo - xo.mean()) * seg["nx"] + (yo - yo.mean()) * seg["ny"]
                re = (xe - xe.mean()) * seg["nx"] + (ye - ye.mean()) * seg["ny"]
                ro -= ro.mean()
                re -= re.mean()
                dn = math.sqrt(float(np.dot(ro, ro) * np.dot(re, re)))
                if dn > 1e-12:
                    odd_even_corrs.append(float(np.dot(ro, re) / dn))
        i = j
    return {
        "n_blocks": n_blocks,
        "n_segs": len(static_wall_mads),
        "temp_radial_mm": (np.median(temp_radial_mads), np.percentile(temp_radial_mads, 90)) if temp_radial_mads else (0.0, 0.0),
        "temp_by_r": {k: (np.median(v), len(v)) if v else (0.0, 0) for k, v in temp_radial_by_r.items()},
        "static_wall_mm": (np.median(static_wall_mads), np.percentile(static_wall_mads, 90)) if static_wall_mads else (0.0, 0.0),
        "odd_even_corr": float(np.median(odd_even_corrs)) if odd_even_corrs else 0.0,
    }


def analyze_split(name: str, root: Path, rec_names: list[str]):
    print(f"\n==================== {name} ({len(rec_names)} recs) ====================")
    all_rows = []
    all_temp_r = {b: [] for b in [(0.5, 1.5), (1.5, 3.0), (3.0, 5.0), (5.0, 8.0)]}
    print("  [1] Per-recording standstill decomposition (0.5-deg aligned grid):")
    for rn in rec_names:
        rec_dir = root / rn
        if not rec_dir.is_dir():
            continue
        scans, t_arr, still, v_arr, w_arr = load_lidar0(rec_dir)
        if not scans:
            continue
        d = analyze_still_temporal_vs_spatial(scans, still)
        if d["n_segs"] > 0:
            print(
                f"    {rn:42s} blk={d['n_blocks']:2d} segs={d['n_segs']:3d} | temp_rad={d['temp_radial_mm'][0]:4.2f}/{d['temp_radial_mm'][1]:4.2f}mm "
                f"| static_wall={d['static_wall_mm'][0]:4.2f}/{d['static_wall_mm'][1]:4.2f}mm | odd_even_r={d['odd_even_corr']:+.3f}"
            )
            for k, (val, cnt) in d["temp_by_r"].items():
                if cnt > 0:
                    all_temp_r[k].append((val, cnt))
        # Per-scan stats (every 3rd scan)
        rec_st_rad, rec_mv_rad, rec_st_mad, rec_mv_mad = [], [], [], []
        for idx in range(0, len(scans), 3):
            r, an = scans[idx]
            segs = extract_wall_segments(r, an)
            st, v, w = bool(still[idx]), float(v_arr[idx]), float(w_arr[idx])
            for seg in segs:
                # Wall normal dot robot forward X (|nx| ~ 0 means parallel side wall, |nx| ~ 1 means head-on wall)
                all_rows.append((
                    st, v, w, seg["r_mid"], seg["cos_inc"], seg["mad_mm"],
                    seg["radial_hf_mm"], seg["perp_hf_mm"], seg["lag1"], abs(seg["nx"])
                ))
                if 0.5 <= seg["r_mid"] <= 6.0:
                    if st:
                        rec_st_rad.append(seg["radial_hf_mm"])
                        rec_st_mad.append(seg["mad_mm"])
                    else:
                        rec_mv_rad.append(seg["radial_hf_mm"])
                        rec_mv_mad.append(seg["mad_mm"])
        st_s = f"st_rad={np.median(rec_st_rad):4.2f} st_mad={np.median(rec_st_mad):4.2f}" if rec_st_rad else "st=-"
        mv_s = f"mv_rad={np.median(rec_mv_rad):4.2f} mv_mad={np.median(rec_mv_mad):4.2f}" if rec_mv_rad else "mv=-"
        print(f"      -> {rn:40s} {st_s:28s} | {mv_s}")

    arr = np.array(all_rows, dtype=np.float64)
    st_m_raw, v, w, r_mid, cos_i, mad, rad_hf, perp_hf, lag1, abs_nx = [arr[:, c] for c in range(10)]
    st_m = st_m_raw > 0.5

    def show(lbl: str, m: np.ndarray):
        n = int(m.sum())
        if n < 15:
            print(f"    {lbl:34s}: n={n:5d} (too few)")
            return
        print(
            f"    {lbl:34s}: n={n:6d} | RAD_HF(d2/rt6)={np.median(rad_hf[m]):4.2f}/{np.percentile(rad_hf[m],90):4.2f}mm "
            f"| PERP_HF={np.median(perp_hf[m]):4.2f}mm | WALL_MAD={np.median(mad[m]):4.2f}/{np.percentile(mad[m],90):5.2f}mm | lag1={np.median(lag1[m]):+.2f}"
        )

    print("\n  [2] RADIAL white noise (d2r/sqrt(6)) vs WALL_MAD by range & motion (0.5-8 m):")
    for lo, hi in [(0.5, 1.5), (1.5, 3.0), (3.0, 5.0), (5.0, 8.0)]:
        rm = (r_mid >= lo) & (r_mid < hi)
        show(f"STILL  {lo:.1f}-{hi:.1f}m", st_m & rm)
        show(f"MOVING {lo:.1f}-{hi:.1f}m", (~st_m) & rm)

    print("\n  [3] RADIAL white noise vs WALL_MAD by speed (1.5-5.0 m):")
    rm = (r_mid >= 1.5) & (r_mid <= 5.0)
    show("STILL (v=0, w=0)", st_m & rm)
    show("STRAIGHT v in (0.05, 0.40]", (~st_m) & rm & (v > 0.05) & (v <= 0.40) & (w < 0.15))
    show("STRAIGHT v in (0.40, 0.80]", (~st_m) & rm & (v > 0.40) & (v <= 0.80) & (w < 0.15))
    show("STRAIGHT v > 0.80", (~st_m) & rm & (v > 0.80) & (w < 0.15))
    show("TURN w in (0.20, 0.60]", (~st_m) & rm & (w > 0.20) & (w <= 0.60))
    show("TURN w > 0.60", (~st_m) & rm & (w > 0.60))

    print("\n  [4] Moving side wall (|nx|<0.35) vs head-on wall (|nx|>0.65) (1.5-5 m, v>0.2, w<0.15):")
    smv = (~st_m) & rm & (v > 0.20) & (w < 0.15)
    show("SIDE WALL (parallel to motion)", smv & (abs_nx < 0.35))
    show("HEAD-ON WALL (perp to motion)", smv & (abs_nx > 0.65))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rec-root", required=True)
    args = ap.parse_args()
    root = Path(args.rec_root)
    fit_names = [
        "sensor_recording_20261214T125816Z_idle_still",
        "sensor_recording_20261214T125940Z_spin_in_place",
        "sensor_recording_20261214T130228Z_fwd_bwd",
        "sensor_recording_20261214T130909Z_random_moving",
        "sensor_recording_20261216T052823Z",
        "sensor_recording_20261216T053615Z_fwd_bwd",
        "sensor_recording_20261221T042517Z_idle_still_box",
        "sensor_recording_20261221T045749Z_mapping_drive",
        "sensor_recording_20261221T053516Z_spin_in_place",
    ]
    hold_names = [
        "sensor_recording_20261222T044000Z",
        "sensor_recording_20261222T044422Z",
        "sensor_recording_20261222T054748Z_spin_in_place",
        "sensor_recording_20261222T122453Z",
        "sensor_recording_20261222T122655Z",
        "sensor_recording_20261222T122837Z",
        "sensor_recording_20261223T094225Z_follow_camera_back_and_forth",
    ]
    analyze_split("FIT (12-14..12-21)", root, fit_names)
    analyze_split("HOLDOUT (12-22..12-23)", root, hold_names)


if __name__ == "__main__":
    main()
