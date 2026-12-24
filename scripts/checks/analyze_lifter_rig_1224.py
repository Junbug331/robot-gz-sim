#!/usr/bin/env python3
"""Reproducible first-half (FIT) vs second-half (HOLDOUT) sensor analyzer for real lifter rig ADSR recordings.

Default target: jetson-lifter-rig rolltainer demo recording
  sensor_recording_20261224T100754Z (488.06 s, 2 full pick-lift-carry-drop cycles).

Splits strictly at the temporal midpoint t_mid = duration / 2:
  - Half 1 (FIT):     t in [0, t_mid]
  - Half 2 (HOLDOUT): t in (t_mid, duration]

Reports full spreads (n, mean, std, p5, p25, p50, p75, p95, min, max) for:
  1. VESC wheel-velocity telemetry lag vs IMU gyro & encoder position derivative + fitted 1st-order tau_s.
  2. Dual SICK TiM571 LiDARs: period jitter, L0->L1 phase offset, normal wall intensity,
     standing sharp-edge BETWEEN & SHORT rates, and isolated < 3.0 m lone spikes [returns / scan / scanner].
  3. Rolltainer caster clusters in z = 0.120 m before vs after lift (per-corner FL/FR/RL/RR visibility by L0 & L1,
     point count, chord span, angular width, dropout rate).
  4. WitMotion WT901 IMU standstill noise (excluding lift bursts), lift-burst vibration, and 10 s gyro Z drift.

Read-only on the recording directory; zero external dependencies beyond Python stdlib + NumPy.
"""
from __future__ import annotations

import argparse
import json
import math
import struct
import sys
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


def spread(arr: Any, digits: int = 4) -> dict[str, Any]:
    a = np.asarray(arr, dtype=float)
    a = a[np.isfinite(a)]
    if a.size == 0:
        return {"n": 0}
    return {
        "n": int(a.size),
        "mean": round(float(np.mean(a)), digits),
        "std": round(float(np.std(a)), digits),
        "p5": round(float(np.percentile(a, 5)), digits),
        "p25": round(float(np.percentile(a, 25)), digits),
        "p50": round(float(np.percentile(a, 50)), digits),
        "p75": round(float(np.percentile(a, 75)), digits),
        "p95": round(float(np.percentile(a, 95)), digits),
        "min": round(float(np.min(a)), digits),
        "max": round(float(np.max(a)), digits),
    }


def parse_motor(rec_dir: Path) -> dict[str, np.ndarray]:
    rows = []
    for s, _w, p in raw_adsr(rec_dir, "motor"):
        t_us, v_in, w_in, v_cmd, w_cmd, tl, tr = struct.unpack_from("<q6d", p, 8)
        lp, lv, ls = struct.unpack_from("<ddq", p, 64)
        rp, rv, rs = struct.unpack_from("<ddq", p, 96)
        rows.append((t_us * 1e-6, v_in, w_in, v_cmd, w_cmd, tl, tr, lp, lv, ls * 1e-6, rp, rv, rs * 1e-6, s))
    arr = np.array(rows, dtype=float)
    cols = ["t", "v_in", "w_in", "v_cmd", "w_cmd", "tl", "tr", "lp", "lv", "ls", "rp", "rv", "rs", "rec"]
    return {k: arr[:, i] for i, k in enumerate(cols)}


def parse_imu(rec_dir: Path) -> dict[str, np.ndarray]:
    rows = [struct.unpack_from("<6dqq", p, 0) + (s,) for s, _w, p in raw_adsr(rec_dir, "imu")]
    arr = np.array(rows, dtype=float)
    return {
        "acc": arr[:, :3],
        "gyr": arr[:, 3:6],
        "t": arr[:, 6] * 1e-9,
        "arr": arr[:, 7] * 1e-9,
        "rec": arr[:, 8],
    }


def parse_lidar(rec_dir: Path, stream: str) -> list[dict[str, Any]]:
    out = []
    for s, _w, p in raw_adsr(rec_dir, stream):
        ts, fr, _mf, acq, _ae, _al, re_, _rl, de, rx = struct.unpack_from("<3d7q", p, 0)
        (inc,) = struct.unpack_from("<f", p, 112)
        nr, ni, na = struct.unpack_from("<3I", p, 128)
        r = np.frombuffer(p, "<f4", nr, 140).astype(np.float64)
        inten = np.frombuffer(p, "<f4", ni, 140 + 4 * nr).astype(np.float64) if ni else np.array([])
        an = np.frombuffer(p, "<f4", na, 140 + 4 * (nr + ni)).astype(np.float64)
        out.append({
            "ts": ts, "freq": fr, "acq": acq * 1e-6, "re": re_ * 1e-6,
            "de": de * 1e-6, "rx": rx * 1e-6, "rec": s, "inc": float(inc),
            "r": r, "i": inten, "a": an,
        })
    return out


def find_intervals(mask: np.ndarray, t: np.ndarray, min_dur_s: float) -> list[tuple[float, float]]:
    out: list[tuple[float, float]] = []
    in_seg = False
    i0 = 0
    for i, val in enumerate(mask):
        if val and not in_seg:
            in_seg, i0 = True, i
        elif not val and in_seg:
            in_seg = False
            if t[i - 1] - t[i0] >= min_dur_s:
                out.append((float(t[i0]), float(t[i - 1])))
    if in_seg and t[-1] - t[i0] >= min_dur_s:
        out.append((float(t[i0]), float(t[-1])))
    return out


def xcorr_ms(t_a: np.ndarray, a: np.ndarray, t_b: np.ndarray, b: np.ndarray, dt: float = 0.002, max_lag_s: float = 0.30):
    t0 = max(float(t_a[0]), float(t_b[0]))
    t1 = min(float(t_a[-1]), float(t_b[-1]))
    if t1 - t0 < 2.0:
        return None, None
    grid = np.arange(t0, t1, dt)
    xa = np.interp(grid, t_a, a)
    xb = np.interp(grid, t_b, b)
    xa -= np.mean(xa)
    xb -= np.mean(xb)
    if np.std(xa) < 1e-5 or np.std(xb) < 1e-5:
        return None, None
    max_k = int(round(max_lag_s / dt))
    best_r, best_k = -2.0, 0
    for k in range(-max_k, max_k + 1):
        u, v = (xa[: len(xa) - k], xb[k:]) if k >= 0 else (xa[-k:], xb[: len(xb) + k])
        if u.size < 20:
            continue
        r = float(np.dot(u, v) / (np.linalg.norm(u) * np.linalg.norm(v) + 1e-12))
        if r > best_r:
            best_r, best_k = r, k
    return round(best_k * dt * 1e3, 1), round(best_r, 5)


def apply_first_order_lpf(t: np.ndarray, x: np.ndarray, tau_s: float) -> np.ndarray:
    if tau_s <= 1e-6 or x.size == 0:
        return x.copy()
    y = np.empty_like(x)
    y[0] = x[0]
    for i in range(1, x.size):
        dt = max(0.0, float(t[i] - t[i - 1]))
        alpha = 1.0 - math.exp(-dt / tau_s)
        y[i] = y[i - 1] + alpha * (x[i] - y[i - 1])
    return y


def fit_lpf_tau(t_ref: np.ndarray, y_ref: np.ndarray, t_obs: np.ndarray, y_obs: np.ndarray, dt: float = 0.005):
    """Fit single first-order LPF tau_s minimizing RMSE between LPF(y_ref, tau) and y_obs."""
    t0 = max(float(t_ref[0]), float(t_obs[0]))
    t1 = min(float(t_ref[-1]), float(t_obs[-1]))
    if t1 - t0 < 2.0:
        return None
    grid = np.arange(t0, t1, dt)
    xr = np.interp(grid, t_ref, y_ref)
    xo = np.interp(grid, t_obs, y_obs)
    best = None
    for tau_ms in range(0, 141, 2):
        tau_s = tau_ms * 1e-3
        yf = apply_first_order_lpf(grid, xr, tau_s)
        rmse = float(np.sqrt(np.mean((yf - xo) ** 2)))
        if best is None or rmse < best[0]:
            best = (rmse, tau_s)
    assert best is not None
    raw_rmse = float(np.sqrt(np.mean((xr - xo) ** 2)))
    return {
        "tau_s": round(best[1], 4),
        "raw_rmse_radps": round(raw_rmse, 5),
        "fit_rmse_radps": round(best[0], 5),
    }


def eval_lpf_tau(t_ref: np.ndarray, y_ref: np.ndarray, t_obs: np.ndarray, y_obs: np.ndarray, tau_s: float, dt: float = 0.005):
    t0 = max(float(t_ref[0]), float(t_obs[0]))
    t1 = min(float(t_ref[-1]), float(t_obs[-1]))
    grid = np.arange(t0, t1, dt)
    xr = np.interp(grid, t_ref, y_ref)
    xo = np.interp(grid, t_obs, y_obs)
    yf = apply_first_order_lpf(grid, xr, tau_s)
    lag_after_ms, r_after = xcorr_ms(grid, yf, grid, xo, dt=0.002)
    return {
        "raw_rmse_radps": round(float(np.sqrt(np.mean((xr - xo) ** 2))), 5),
        "lpf_rmse_radps": round(float(np.sqrt(np.mean((yf - xo) ** 2))), 5),
        "residual_lag_ms": lag_after_ms,
        "r_after": r_after,
    }


def extract_caster_clusters(
    scans: list[dict[str, Any]],
    t0: float,
    ta: float,
    tb: float,
    b_T_s: list[float],
    max_r: float = 1.8,
) -> dict[str, Any]:
    R_mat = np.array(b_T_s, dtype=float).reshape(4, 4)
    idxs = [i for i, s in enumerate(scans) if ta <= s["rec"] - t0 <= tb]
    if not idxs:
        return {"n_scans": 0, "corners": {}, "clusters": []}
    R_stack = np.vstack([scans[i]["r"] for i in idxs])
    I_stack = np.vstack([scans[i]["i"] for i in idxs])
    a = scans[idxs[0]]["a"]
    valid = np.isfinite(R_stack) & (R_stack > 0.05) & (R_stack < 25.0)
    med_r = np.where(np.mean(valid, axis=0) > 0.5, np.nanmedian(np.where(valid, R_stack, np.nan), axis=0), np.nan)
    med_i = np.where(np.mean(valid, axis=0) > 0.5, np.nanmedian(np.where(valid, I_stack, np.nan), axis=0), np.nan)

    clusters = []
    cur = []
    for bi in range(len(med_r)):
        r = med_r[bi]
        if not np.isfinite(r) or r > max_r:
            if len(cur) >= 3:
                clusters.append(cur)
            cur = []
            continue
        ang = float(a[bi])
        px_s, py_s = r * math.cos(ang), r * math.sin(ang)
        bx = R_mat[0, 0] * px_s + R_mat[0, 1] * py_s + R_mat[0, 3]
        by = R_mat[1, 0] * px_s + R_mat[1, 1] * py_s + R_mat[1, 3]
        if cur and math.hypot(bx - cur[-1][0], by - cur[-1][1]) > 0.08:
            if len(cur) >= 3:
                clusters.append(cur)
            cur = []
        cur.append((bx, by, float(r), float(med_i[bi]) if np.isfinite(med_i[bi]) else 0.0, bi, ang))
    if len(cur) >= 3:
        clusters.append(cur)

    # Filter to caster-sized clusters within rolltainer deck vicinity (|bx| < 1.2 m, |by| < 0.85 m)
    out_cl = []
    corners: dict[str, dict[str, Any]] = {}
    for cl in clusters:
        xs = [c[0] for c in cl]
        ys = [c[1] for c in cl]
        mx, my = float(np.mean(xs)), float(np.mean(ys))
        span = math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])
        ang_w_deg = math.degrees(abs(cl[-1][5] - cl[0][5]))
        if not (0.03 <= span <= 0.28 and abs(mx) < 1.25 and abs(my) < 0.85):
            continue
        bis = [c[4] for c in cl]
        # Per-scan span spread across window
        scan_spans_mm = []
        scan_npts = []
        for k in range(len(idxs)):
            vk = [b for b in bis if valid[k, b]]
            scan_npts.append(len(vk))
            if len(vk) >= 2:
                pts_k = []
                for b in vk:
                    rk = float(R_stack[k, b])
                    ak = float(a[b])
                    px, py = rk * math.cos(ak), rk * math.sin(ak)
                    pts_k.append((
                        R_mat[0, 0] * px + R_mat[0, 1] * py + R_mat[0, 3],
                        R_mat[1, 0] * px + R_mat[1, 1] * py + R_mat[1, 3],
                    ))
                scan_spans_mm.append(math.hypot(pts_k[-1][0] - pts_k[0][0], pts_k[-1][1] - pts_k[0][1]) * 1e3)
        corner = ("F" if mx >= 0.0 else "R") + ("L" if my >= 0.0 else "R")
        rec_c = {
            "corner": corner,
            "bx_m": round(mx, 3),
            "by_m": round(my, 3),
            "r_m": round(float(np.mean([c[2] for c in cl])), 3),
            "med_n_pts": len(cl),
            "med_span_mm": round(span * 1e3, 1),
            "ang_width_deg": round(ang_w_deg, 2),
            "scan_n_pts_p50": round(float(np.median(scan_npts)), 1),
            "scan_span_mm_p50": round(float(np.median(scan_spans_mm)), 1) if scan_spans_mm else 0.0,
            "scan_span_mm_p5_p95": [
                round(float(np.percentile(scan_spans_mm, 5)), 1),
                round(float(np.percentile(scan_spans_mm, 95)), 1),
            ] if scan_spans_mm else [0.0, 0.0],
            "inten_med": round(float(np.median([c[3] for c in cl])), 0),
            "drop_rate": round(float(1.0 - np.mean(valid[:, bis])), 4),
        }
        out_cl.append(rec_c)
        if corner not in corners or rec_c["med_n_pts"] > corners[corner]["med_n_pts"]:
            corners[corner] = rec_c
    return {
        "n_scans": len(idxs),
        "visible_corners": sorted(corners.keys()),
        "corners": corners,
        "all_leg_clusters": out_cl,
    }


def analyze_half(
    half_name: str,
    t_lo: float,
    t_hi: float,
    t0: float,
    motor: dict[str, np.ndarray],
    imu: dict[str, np.ndarray],
    l0: list[dict[str, Any]],
    l1: list[dict[str, Any]],
    b_T_l0: list[float],
    b_T_l1: list[float],
    wb_m: float,
    wr_m: float,
    fitted_tau_s: float | None = None,
) -> dict[str, Any]:
    # Slice motor
    m_mask = (motor["rec"] - t0 >= t_lo) & (motor["rec"] - t0 <= t_hi)
    mt = motor["t"][m_mask]
    mrec = motor["rec"][m_mask]
    mlv = motor["lv"][m_mask]
    mrv = motor["rv"][m_mask]
    mlp = motor["lp"][m_mask]
    mrp = motor["rp"][m_mask]
    mls = motor["ls"][m_mask]
    mrs = motor["rs"][m_mask]
    mw_cmd = motor["w_cmd"][m_mask]
    mv_cmd = motor["v_cmd"][m_mask]
    v_whl = 0.5 * wr_m * (mlv + mrv)
    w_whl = wr_m * (mrv - mlv) / wb_m

    # Still vs moving intervals from motor
    is_still_m = (np.abs(v_whl) < 0.005) & (np.abs(w_whl) < 0.008) & (np.abs(mv_cmd) < 0.005) & (np.abs(mw_cmd) < 0.008)
    is_move_m = (np.abs(v_whl) > 0.04) | (np.abs(w_whl) > 0.06)
    still_iv = find_intervals(is_still_m, mrec, min_dur_s=2.0)
    move_iv = find_intervals(is_move_m, mrec, min_dur_s=1.0)
    turn_iv = find_intervals((np.abs(w_whl) > 0.06) | (np.abs(mw_cmd) > 0.06), mrec, min_dur_s=2.5)

    # Slice IMU
    i_mask = (imu["rec"] - t0 >= t_lo) & (imu["rec"] - t0 <= t_hi)
    it = imu["t"][i_mask]
    irec = imu["rec"][i_mask]
    iacc = imu["acc"][i_mask]
    igyr = imu["gyr"][i_mask]

    # --- ITEM 1: VESC wheel velocity lag, CAN age, async skew ---
    dt_m = np.diff(mt)
    t_mid = 0.5 * (mt[:-1] + mt[1:])
    w_pos_diff = wr_m * (np.diff(mrp) - np.diff(mlp)) / (np.maximum(dt_m, 1e-4) * wb_m)
    valid_st = (mls > 0) & (mrs > 0)
    l_age_ms = (mt[valid_st] - mls[valid_st]) * 1e3
    r_age_ms = (mt[valid_st] - mrs[valid_st]) * 1e3
    lr_skew_ms = (mls[valid_st] - mrs[valid_st]) * 1e3

    # Active spin/turn windows (pad by +-1.5 s to capture full ramp-up and ramp-down!)
    turn_lags = []
    fit_ts_ref, fit_ys_ref, fit_ts_obs, fit_ys_obs = [], [], [], []
    for a_t, b_t in turn_iv:
        pa, pb = max(float(mrec[0]), a_t - 1.5), min(float(mrec[-1]), b_t + 1.5)
        mi = (irec >= pa) & (irec <= pb)
        mm = (mrec >= pa) & (mrec <= pb)
        mp = (t_mid >= mt[mm][0]) & (t_mid <= mt[mm][-1]) if np.any(mm) else np.zeros_like(t_mid, dtype=bool)
        if np.sum(mi) < 100 or np.sum(mm) < 50:
            continue
        lag_iv, r_iv = xcorr_ms(it[mi], igyr[mi, 2], mt[mm], w_whl[mm])
        lag_ip, r_ip = xcorr_ms(it[mi], igyr[mi, 2], t_mid[mp], w_pos_diff[mp])
        lag_ci, r_ci = xcorr_ms(mt[mm], mw_cmd[mm], it[mi], igyr[mi, 2])
        lag_cv, r_cv = xcorr_ms(mt[mm], mw_cmd[mm], mt[mm], w_whl[mm])
        # Fit LPF tau from IMU gyro -> wheel velocity (shifted by -11 ms IMU serial latency? Report direct IMU->whl LPF!)
        lpf_fit = fit_lpf_tau(it[mi], igyr[mi, 2], mt[mm], w_whl[mm])
        entry = {
            "t_rel_s": [round(pa - t0, 1), round(pb - t0, 1)],
            "dur_s": round(pb - pa, 1),
            "peak_w_radps": round(float(np.max(np.abs(igyr[mi, 2]))), 3),
            "imu_to_whl_vel_ms": [lag_iv, r_iv],
            "imu_to_whl_posdiff_ms": [lag_ip, r_ip],
            "cmd_to_imu_ms": [lag_ci, r_ci],
            "cmd_to_whl_vel_ms": [lag_cv, r_cv],
            "lpf_fit_imu_to_whl": lpf_fit,
        }
        if fitted_tau_s is not None:
            entry["eval_with_fit_tau"] = eval_lpf_tau(it[mi], igyr[mi, 2], mt[mm], w_whl[mm], fitted_tau_s)
        turn_lags.append(entry)
        fit_ts_ref.append(it[mi])
        fit_ys_ref.append(igyr[mi, 2])
        fit_ts_obs.append(mt[mm])
        fit_ys_obs.append(w_whl[mm])

    # Pooled LPF fit across all active turn windows in this half (using 0.005 s grid concatenation)
    pooled_tau = None
    if fit_ts_ref:
        grids_r, grids_o = [], []
        for tr, yr, to, yo in zip(fit_ts_ref, fit_ys_ref, fit_ts_obs, fit_ys_obs):
            ta_, tb_ = max(float(tr[0]), float(to[0])), min(float(tr[-1]), float(to[-1]))
            g = np.arange(ta_, tb_, 0.005)
            grids_r.append(np.interp(g, tr, yr))
            grids_o.append(np.interp(g, to, yo))
        best = None
        for tau_ms in range(0, 141, 1):
            tau_s = tau_ms * 1e-3
            sq = 0.0
            cnt = 0
            for xr, xo in zip(grids_r, grids_o):
                g_local = np.arange(len(xr)) * 0.005
                yf = apply_first_order_lpf(g_local, xr, tau_s)
                sq += float(np.sum((yf - xo) ** 2))
                cnt += len(xr)
            rmse = math.sqrt(sq / max(1, cnt))
            if best is None or rmse < best[0]:
                best = (rmse, tau_s)
        pooled_tau = round(best[1], 4)

    # --- ITEM 2: Dual SICK TiM571 LiDARs ---
    l0_h = [s for s in l0 if t_lo <= s["rec"] - t0 <= t_hi]
    l1_h = [s for s in l1 if t_lo <= s["rec"] - t0 <= t_hi]

    def lidar_metrics(scans: list[dict[str, Any]]) -> dict[str, Any]:
        rec = np.array([s["rec"] for s in scans])
        rx = np.array([s["rx"] for s in scans])
        dt_rx_ms = np.diff(rx[rx > 0]) * 1e3
        R = np.vstack([s["r"] for s in scans])
        I = np.vstack([s["i"] for s in scans])
        n_beams = R.shape[1]
        valid = np.isfinite(R) & (R > 0.05) & (R < 25.0)

        # Normal wall intensity (< 10 m valid returns, subsampled every 5 scans)
        inten_wall = I[::5][valid[::5] & (R[::5] < 10.0) & (I[::5] > 0.0)]

        # Standing edge BETWEEN & SHORT (per-stretch + pooled; jump >= 0.25 m, near <= 3.0 m)
        edge_bet_tot, edge_sho_tot, edge_n_tot = 0, 0, 0
        stretch_bet_pcts, stretch_sho_pcts = [], []
        for a_t, b_t in still_iv:
            idx = np.where((rec >= a_t + 0.5) & (rec <= b_t - 0.5))[0]
            if len(idx) < 25:
                continue
            sub = R[idx]
            sub_v = valid[idx]
            with np.errstate(all="ignore"):
                med = np.where(np.any(sub_v, axis=0), np.nanmedian(np.where(sub_v, sub, np.nan), axis=0), np.nan)
            sb, ss, st = 0, 0, 0
            for bi in range(2, n_beams - 2):
                rp, rn = med[bi - 1], med[bi + 1]
                if not (np.isfinite(rp) and np.isfinite(rn)):
                    continue
                if abs(rp - rn) < 0.25:
                    continue
                r_near, r_far = min(rp, rn), max(rp, rn)
                if r_near > 3.0:
                    continue
                vals = sub[sub_v[:, bi], bi]
                st += len(vals)
                sb += int(np.sum((vals > r_near + 0.06) & (vals < r_far - 0.06)))
                ss += int(np.sum(vals < r_near - 0.06))
            if st >= 200:
                stretch_bet_pcts.append(100.0 * sb / st)
                stretch_sho_pcts.append(100.0 * ss / st)
            edge_bet_tot += sb
            edge_sho_tot += ss
            edge_n_tot += st

        # Isolated near-field lone spikes: unit = [returns / scan / scanner]
        # Definition: valid return 0.05 < r < 3.0 m with both immediate neighbours valid and > r + 0.25 m.
        spikes_still = []
        spikes_move = []
        for si in range(len(scans)):
            t_cur = rec[si]
            is_st = any(a + 0.3 <= t_cur <= b - 0.3 for a, b in still_iv)
            is_mv = any(a <= t_cur <= b for a, b in move_iv)
            if not (is_st or is_mv):
                continue
            r = R[si]
            v = valid[si]
            mid_v = v[1:-1] & v[:-2] & v[2:] & (r[1:-1] < 3.0)
            cnt = int(np.sum(mid_v & ((r[:-2] - r[1:-1]) > 0.25) & ((r[2:] - r[1:-1]) > 0.25)))
            if is_st:
                spikes_still.append(cnt)
            else:
                spikes_move.append(cnt)

        # Base smooth-wall range noise (2nd diff / sqrt(1.5) * 1.4826)
        wall_sig_mm = []
        for si in range(0, len(scans), 5):
            r = R[si]
            v = valid[si]
            m3 = v[:-2] & v[1:-1] & v[2:] & (r[1:-1] > 0.8) & (r[1:-1] < 6.0)
            flat = m3 & (np.abs(r[1:-1] - r[:-2]) < 0.04) & (np.abs(r[2:] - r[1:-1]) < 0.04)
            if np.sum(flat) > 50:
                res = np.abs(r[1:-1][flat] - 0.5 * (r[:-2][flat] + r[2:][flat])) / math.sqrt(1.5)
                wall_sig_mm.append(float(np.median(res) * 1.4826 * 1e3))

        return {
            "n_scans": len(scans),
            "dt_rx_ms": spread(dt_rx_ms, 3),
            "wall_intensity": spread(inten_wall, 1),
            "wall_noise_mm": spread(wall_sig_mm, 2),
            "edge_standing": {
                "n_edge_readings": edge_n_tot,
                "between_pct_pooled": round(100.0 * edge_bet_tot / max(1, edge_n_tot), 2),
                "short_pct_pooled": round(100.0 * edge_sho_tot / max(1, edge_n_tot), 2),
                "between_pct_by_stretch": spread(stretch_bet_pcts, 2),
                "short_pct_by_stretch": spread(stretch_sho_pcts, 2),
            },
            "lone_spikes_lt3m_per_scan": {
                "unit": "isolated_single_beam_returns_per_scan_per_scanner (r<3.0m, >0.25m nearer than both neighbours)",
                "standing": {
                    **spread(spikes_still, 4),
                    "frac_scans_ge1": round(float(np.mean(np.asarray(spikes_still) >= 1)), 4) if spikes_still else 0.0,
                },
                "moving": {
                    **spread(spikes_move, 4),
                    "frac_scans_ge1": round(float(np.mean(np.asarray(spikes_move) >= 1)), 4) if spikes_move else 0.0,
                },
            },
        }

    # Inter-scanner phase offset L0 -> L1 (nearest L1 rx after each L0 rx within one period 66.7 ms)
    rx0 = np.array([s["rx"] for s in l0_h if s["rx"] > 0])
    rx1 = np.array([s["rx"] for s in l1_h if s["rx"] > 0])
    phase_ms = []
    if rx0.size > 0 and rx1.size > 0:
        idx1 = np.searchsorted(rx1, rx0)
        for j, t_a in enumerate(rx0):
            if idx1[j] < rx1.size:
                d_ms = (rx1[idx1[j]] - t_a) * 1e3
                if 0.0 <= d_ms <= 66.7:
                    phase_ms.append(d_ms)

    # --- ITEM 4: WT901 IMU standstill noise, lift-motor bursts, 10 s drift ---
    # Split still intervals into 1 s windows; windows with az_std > 0.025 m/s^2 are lift-motor bursts!
    quiet_ax, quiet_ay, quiet_az, quiet_gx, quiet_gy, quiet_gz = [], [], [], [], [], []
    lift_burst_windows = []
    drift_10s_gz = []
    for a_t, b_t in still_iv:
        t_cur = a_t + 0.5
        # 1 s windows for quiet vs lift detection
        while t_cur + 1.0 <= b_t - 0.5:
            m1 = (irec >= t_cur) & (irec < t_cur + 1.0)
            if np.sum(m1) >= 80:
                az_s = float(np.std(iacc[m1, 2]))
                if az_s > 0.025:
                    lift_burst_windows.append({
                        "t_rel_s": [round(t_cur - t0, 1), round(t_cur + 1.0 - t0, 1)],
                        "az_std_mps2": round(az_s, 5),
                        "gz_std_radps": round(float(np.std(igyr[m1, 2])), 6),
                    })
                else:
                    quiet_ax.append(float(np.std(iacc[m1, 0])))
                    quiet_ay.append(float(np.std(iacc[m1, 1])))
                    quiet_az.append(az_s)
                    quiet_gx.append(float(np.std(igyr[m1, 0])))
                    quiet_gy.append(float(np.std(igyr[m1, 1])))
                    quiet_gz.append(float(np.std(igyr[m1, 2])))
            t_cur += 1.0
        # 10 s bias drift on quiet stretches
        if b_t - a_t >= 11.0:
            t_w = a_t + 0.5
            means = []
            while t_w + 10.0 <= b_t - 0.5:
                mw = (irec >= t_w) & (irec < t_w + 10.0)
                if np.sum(mw) >= 800 and float(np.std(iacc[mw, 2])) < 0.025:
                    means.append(float(np.mean(igyr[mw, 2])))
                t_w += 10.0
            for k in range(1, len(means)):
                drift_10s_gz.append(means[k] - means[k - 1])

    # --- ITEM 3: Detect lift burst in this half -> pre-lift vs post-lift caster visibility ---
    lift_cluster_check = None
    if lift_burst_windows:
        # Merge contiguous lift burst seconds into the main lift window
        t_lift_start = lift_burst_windows[0]["t_rel_s"][0]
        t_lift_end = lift_burst_windows[-1]["t_rel_s"][1]
        # Take longest contiguous burst (the actual 3-4 s deck raise)
        groups = [[lift_burst_windows[0]]]
        for w in lift_burst_windows[1:]:
            if w["t_rel_s"][0] <= groups[-1][-1]["t_rel_s"][1] + 1.5:
                groups[-1].append(w)
            else:
                groups.append([w])
        main_lift = max(groups, key=len)
        t_ls_rel = main_lift[0]["t_rel_s"][0]
        t_le_rel = main_lift[-1]["t_rel_s"][1]
        pre_a, pre_b = max(t_lo, t_ls_rel - 9.0), max(t_lo, t_ls_rel - 1.5)
        post_a, post_b = min(t_hi, t_le_rel + 1.0), min(t_hi, t_le_rel + 6.0)
        lift_cluster_check = {
            "lift_burst_rel_s": [t_ls_rel, t_le_rel],
            "pre_lift_rel_s": [round(pre_a, 1), round(pre_b, 1)],
            "post_lift_rel_s": [round(post_a, 1), round(post_b, 1)],
            "pre_lift": {
                "lidar0": extract_caster_clusters(l0, t0, pre_a, pre_b, b_T_l0),
                "lidar1": extract_caster_clusters(l1, t0, pre_a, pre_b, b_T_l1),
            },
            "post_lift": {
                "lidar0": extract_caster_clusters(l0, t0, post_a, post_b, b_T_l0),
                "lidar1": extract_caster_clusters(l1, t0, post_a, post_b, b_T_l1),
            },
        }

    return {
        "half": half_name,
        "t_rel_s": [round(t_lo, 2), round(t_hi, 2)],
        "n_still_intervals": len(still_iv),
        "n_move_intervals": len(move_iv),
        "item1_vesc": {
            "motor_rate_hz": round(1.0 / max(1e-6, float(np.median(dt_m))), 2),
            "left_can_age_ms": spread(l_age_ms, 2),
            "right_can_age_ms": spread(r_age_ms, 2),
            "lr_async_skew_ms": spread(lr_skew_ms, 2),
            "turn_windows": turn_lags,
            "imu_to_whl_vel_ms_spread": spread([w["imu_to_whl_vel_ms"][0] for w in turn_lags if w["imu_to_whl_vel_ms"][0] is not None], 1),
            "imu_to_whl_posdiff_ms_spread": spread([w["imu_to_whl_posdiff_ms"][0] for w in turn_lags if w["imu_to_whl_posdiff_ms"][0] is not None], 1),
            "pooled_lpf_tau_s": pooled_tau,
        },
        "item2_tim571": {
            "lidar0": lidar_metrics(l0_h),
            "lidar1": lidar_metrics(l1_h),
            "l0_to_l1_phase_ms": spread(phase_ms, 2),
        },
        "item3_rolltainer_casters": lift_cluster_check,
        "item4_wt901_imu": {
            "quiet_1s_windows": len(quiet_ax),
            "acc_x_std_mps2": spread(quiet_ax, 5),
            "acc_y_std_mps2": spread(quiet_ay, 5),
            "acc_z_std_mps2": spread(quiet_az, 5),
            "acc_rms_3axis_std_mps2": spread(
                [math.sqrt((x * x + y * y + z * z) / 3.0) for x, y, z in zip(quiet_ax, quiet_ay, quiet_az)], 5
            ),
            "gyr_x_std_radps": spread(quiet_gx, 6),
            "gyr_y_std_radps": spread(quiet_gy, 6),
            "gyr_z_std_radps": spread(quiet_gz, 6),
            "lift_burst_1s_windows": lift_burst_windows,
            "lift_burst_az_std_mps2": spread([w["az_std_mps2"] for w in lift_burst_windows], 5),
            "gyro_z_10s_drift_radps": spread(drift_10s_gz, 6),
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="FIT (first half) vs HOLDOUT (second half) real lifter rig analyzer")
    ap.add_argument("recording_dir", type=Path, help="Path to ADSR recording directory")
    ap.add_argument("--wheel-base-m", type=float, default=0.617)
    ap.add_argument("--wheel-radius-m", type=float, default=0.050)
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args()

    manifest = json.loads((args.recording_dir / "manifest.json").read_text(encoding="utf-8"))
    b_T_l0 = [s for s in manifest["streams"] if s["device_id"] == "lidar0"][0]["replay"]["b_T_sensor"]
    b_T_l1 = [s for s in manifest["streams"] if s["device_id"] == "lidar1"][0]["replay"]["b_T_sensor"]

    motor = parse_motor(args.recording_dir)
    imu = parse_imu(args.recording_dir)
    l0 = parse_lidar(args.recording_dir, "lidar0")
    l1 = parse_lidar(args.recording_dir, "lidar1")

    t0 = float(motor["rec"][0])
    dur = float(motor["rec"][-1] - t0)
    t_mid = dur * 0.5

    fit = analyze_half("fit_first_half", 0.0, t_mid, t0, motor, imu, l0, l1, b_T_l0, b_T_l1, args.wheel_base_m, args.wheel_radius_m)
    fit_tau = fit["item1_vesc"]["pooled_lpf_tau_s"]
    holdout = analyze_half(
        "holdout_second_half", t_mid, dur, t0, motor, imu, l0, l1, b_T_l0, b_T_l1, args.wheel_base_m, args.wheel_radius_m,
        fitted_tau_s=fit_tau,
    )

    result = {
        "recording": str(args.recording_dir),
        "duration_s": round(dur, 2),
        "split_midpoint_s": round(t_mid, 2),
        "wheel_base_m": args.wheel_base_m,
        "wheel_radius_m": args.wheel_radius_m,
        "fit_first_half": fit,
        "holdout_second_half": holdout,
    }
    txt = json.dumps(result, indent=2)
    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(txt + "\n", encoding="utf-8")
    print(txt)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
