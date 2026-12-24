#!/usr/bin/env python3
"""Reproducible FIT/HOLDOUT analysis for the 3 Lead-requested refinements on sensor_recording_20261224T100754Z:
  (2) Perpendicular wall intensity I_0 via the simulator's own law I(r, theta) = I_0 * clamp(cos_inc, 0.15, 1.0) / (1 + k * r^2)
      fitted on the first half (0..244.03 s) and evaluated on the second half (244.03..488.06 s) without retuning.
  (3) Isolated single returns inside the lifter's turning circle (1.02 m radius, outside 0.68 x 0.36 m hull,
      no other return within 0.10 m in same/prev/next scan — identical to rolltainer edge_on_wheel/lone_points.py),
      reported overall, FIT vs HOLDOUT, and by near-rolltainer vs open-floor distance.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
from pathlib import Path
import struct
import sys
from typing import Any

import numpy as np


def _spread(arr: Any, digits: int = 4) -> dict[str, Any]:
    a = np.asarray(arr, dtype=np.float64)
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
    }


def load_lidar_adsr(rec_dir: Path, stream: str) -> tuple[list[dict[str, Any]], tuple[float, float, float]]:
    manifest = json.loads((rec_dir / "manifest.json").read_text(encoding="utf-8"))
    lidar_streams = [s for s in manifest["streams"] if s["class"] == "lidar"]
    idx = 0 if stream == "lidar0" else 1
    m = np.array(lidar_streams[idx]["replay"]["b_T_sensor"], dtype=np.float64).reshape(4, 4)
    mount = (float(m[0, 3]), float(m[1, 3]), float(math.atan2(m[1, 0], m[0, 0])))

    scans: list[dict[str, Any]] = []
    for p in sorted(glob.glob(str(rec_dir / stream / "*.adsr"))):
        data = Path(p).read_bytes()
        o = 64
        while o + 40 <= len(data):
            (n,) = struct.unpack_from("<I", data, o)
            if n == 0xFFFFFFFF or o + 40 + n > len(data):
                break
            hdr_ts_ns = struct.unpack_from("<q", data, o + 16)[0]
            q = o + 40
            nr, ni = struct.unpack_from("<II", data, q + 128)
            ranges = np.frombuffer(data, dtype="<f4", count=nr, offset=q + 140).astype(np.float64)
            intens = (
                np.frombuffer(data, dtype="<f4", count=ni, offset=q + 140 + 4 * nr).astype(np.float64)
                if ni == nr
                else np.zeros(nr, dtype=np.float64)
            )
            scans.append({"ts_ns": int(hdr_ts_ns), "ranges": ranges, "intensities": intens})
            o += 40 + n
    return scans, mount


def estimate_wall_cos_and_i0(
    scans: list[dict[str, Any]],
    *,
    k_atten: float = 0.008,
    cos_floor: float = 0.15,
    max_r_m: float = 10.0,
    stride: int = 5,
) -> dict[str, Any]:
    """Compute local wall cos(theta_inc) and inverted I_0 = I * (1 + k*r^2) / clamp(cos, floor, 1) on smooth walls."""
    dtheta = math.pi / 540.0  # 1/3 deg (TiM571 811 beams over 270 deg)
    ang_base = -math.pi / 4.0 + np.arange(811, dtype=np.float64) * dtheta
    ca_base = np.cos(ang_base)
    sa_base = np.sin(ang_base)

    i_meas_all = []
    i0_all = []
    cos_all = []
    scale_all = []
    r_all = []

    for sc in scans[::max(1, stride)]:
        r = sc["ranges"]
        inten = sc["intensities"]
        n = r.size
        if n != 811:
            ang = -math.pi / 4.0 + np.arange(n, dtype=np.float64) * dtheta
            ca, sa = np.cos(ang), np.sin(ang)
        else:
            ca, sa = ca_base, sa_base

        # Valid smooth wall points: r in [0.5, max_r_m], intensity > 1000, smooth across j-2..j+2
        valid = np.isfinite(r) & (r > 0.5) & (r < max_r_m) & np.isfinite(inten) & (inten > 1000.0)
        if np.sum(valid) < 20:
            continue
        px = r * ca
        py = r * sa

        # Smooth wall mask for interior indices [2..n-3]
        ok = valid[2:-2] & valid[0:-4] & valid[1:-3] & valid[3:-1] & valid[4:]
        dr1 = np.abs(r[2:-2] - r[1:-3])
        dr2 = np.abs(r[3:-1] - r[2:-2])
        dr3 = np.abs(r[1:-3] - r[0:-4])
        dr4 = np.abs(r[4:] - r[3:-1])
        # Second difference check ensures locally flat wall (rejects corners and curved casters)
        d2 = np.abs((r[3:-1] - r[2:-2]) - (r[2:-2] - r[1:-3]))
        smooth = ok & (dr1 < 0.08) & (dr2 < 0.08) & (dr3 < 0.08) & (dr4 < 0.08) & (d2 < 0.015)
        idxs = np.flatnonzero(smooth) + 2
        if idxs.size == 0:
            continue

        # Local wall tangent from (j-2) to (j+2)
        tx = px[idxs + 2] - px[idxs - 2]
        ty = py[idxs + 2] - py[idxs - 2]
        tlen = np.hypot(tx, ty)
        good_t = tlen > 0.02
        idxs = idxs[good_t]
        tx = tx[good_t] / tlen[good_t]
        ty = ty[good_t] / tlen[good_t]
        # Surface normal is perpendicular to tangent: (-ty, tx).
        # Ray direction is (ca, sa); cos(theta_inc) = |ray . normal|.
        cos_inc = np.abs(-ty * ca[idxs] + tx * sa[idxs])
        # Restrict to well-conditioned wall angles (cos >= 0.25) to avoid noisy tangent inversion at grazing angles
        well = cos_inc >= 0.25
        idxs = idxs[well]
        cos_inc = cos_inc[well]
        if idxs.size == 0:
            continue

        rr = r[idxs]
        ii = inten[idxs]
        c_eff = np.clip(cos_inc, cos_floor, 1.0)
        atten = 1.0 / (1.0 + k_atten * rr * rr)
        scale = c_eff * atten
        i0 = ii / scale

        i_meas_all.append(ii)
        i0_all.append(i0)
        cos_all.append(cos_inc)
        scale_all.append(scale)
        r_all.append(rr)

    if not i0_all:
        return {"n": 0}
    im = np.concatenate(i_meas_all)
    i0v = np.concatenate(i0_all)
    cv = np.concatenate(cos_all)
    sv = np.concatenate(scale_all)
    rv = np.concatenate(r_all)
    # Also report near-perpendicular direct subset (cos >= 0.90) as sanity check!
    perp = cv >= 0.90
    return {
        "n_wall_pts": int(im.size),
        "measured_intensity": _spread(im, 1),
        "cos_incidence": _spread(cv, 4),
        "scale_factor_c_atten": _spread(sv, 4),
        "range_m": _spread(rv, 3),
        "inverted_i0": _spread(i0v, 1),
        "direct_near_perp_cos_ge_090_i0": _spread(i0v[perp], 1) if np.any(perp) else {"n": 0},
        "direct_near_perp_cos_ge_090_meas": _spread(im[perp], 1) if np.any(perp) else {"n": 0},
    }


def eval_i0_on_scans(
    scans: list[dict[str, Any]],
    i0_fit: float,
    *,
    k_atten: float = 0.008,
    cos_floor: float = 0.15,
    max_r_m: float = 10.0,
    stride: int = 5,
) -> dict[str, Any]:
    """Evaluate predicted I_pred = i0_fit * clamp(cos_inc, floor, 1) / (1 + k * r^2) against measured wall intensities."""
    dtheta = math.pi / 540.0
    ang = -math.pi / 4.0 + np.arange(811, dtype=np.float64) * dtheta
    ca, sa = np.cos(ang), np.sin(ang)

    meas_list = []
    pred_list = []
    for sc in scans[::max(1, stride)]:
        r = sc["ranges"]
        inten = sc["intensities"]
        if r.size != 811:
            continue
        valid = np.isfinite(r) & (r > 0.5) & (r < max_r_m) & np.isfinite(inten) & (inten > 1000.0)
        px, py = r * ca, r * sa
        ok = valid[2:-2] & valid[0:-4] & valid[1:-3] & valid[3:-1] & valid[4:]
        dr1 = np.abs(r[2:-2] - r[1:-3])
        dr2 = np.abs(r[3:-1] - r[2:-2])
        d2 = np.abs((r[3:-1] - r[2:-2]) - (r[2:-2] - r[1:-3]))
        idxs = np.flatnonzero(ok & (dr1 < 0.08) & (dr2 < 0.08) & (d2 < 0.015)) + 2
        if idxs.size == 0:
            continue
        tx = px[idxs + 2] - px[idxs - 2]
        ty = py[idxs + 2] - py[idxs - 2]
        tlen = np.hypot(tx, ty)
        good_t = tlen > 0.02
        idxs = idxs[good_t]
        tx = tx[good_t] / tlen[good_t]
        ty = ty[good_t] / tlen[good_t]
        cos_inc = np.abs(-ty * ca[idxs] + tx * sa[idxs])
        well = cos_inc >= 0.25
        idxs = idxs[well]
        cos_inc = cos_inc[well]
        if idxs.size == 0:
            continue
        c_eff = np.clip(cos_inc, cos_floor, 1.0)
        pred = i0_fit * c_eff / (1.0 + k_atten * r[idxs] * r[idxs])
        meas_list.append(inten[idxs])
        pred_list.append(pred)
    if not meas_list:
        return {"n": 0}
    m = np.concatenate(meas_list)
    p = np.concatenate(pred_list)
    rel_err = (p - m) / np.maximum(m, 1.0)
    return {
        "i0_used": round(i0_fit, 1),
        "measured_wall": _spread(m, 1),
        "predicted_wall": _spread(p, 1),
        "rel_error": _spread(rel_err, 4),
    }


def count_turning_circle_lone_points(
    scans: list[dict[str, Any]],
    mount: tuple[float, float, float],
) -> dict[str, Any]:
    """Exact port of rolltainer edge_on_wheel/lone_points.py (1.02 m circle outside 0.68 x 0.36 m hull)."""
    if len(scans) < 5:
        return {"n_scans": 0}
    dtheta = math.pi / 540.0
    mx, my, myaw = mount
    P = []
    has_near_caster = []
    for sc in scans:
        r = sc["ranges"]
        k = np.isfinite(r) & (r > 0.05) & (r < 3.0)
        a = (-math.pi / 4.0 + np.arange(r.size) * dtheta)[k] + myaw
        pts = np.stack([mx + r[k] * np.cos(a), my + r[k] * np.sin(a)], axis=1)
        P.append((pts, np.flatnonzero(k), r))
        # Check whether a near object/caster cluster exists within 1.5 m outside hull
        out_hull = ~((np.abs(pts[:, 0]) < 0.68) & (np.abs(pts[:, 1]) < 0.36))
        d_mid = np.hypot(pts[:, 0], pts[:, 1])
        has_near_caster.append(int(np.sum(out_hull & (d_mid < 1.35))) >= 15)

    def near_cnt(X: np.ndarray, p: np.ndarray, h: float = 0.10) -> int:
        if X.shape[0] == 0:
            return 0
        return int(np.sum(np.hypot(X[:, 0] - p[0], X[:, 1] - p[1]) < h))

    per = []
    per_near = []
    per_open = []
    rows = []
    for i in range(1, len(P) - 1):
        X, b, r = P[i]
        c = (np.hypot(X[:, 0], X[:, 1]) < 1.02) & ~((np.abs(X[:, 0]) < 0.68) & (np.abs(X[:, 1]) < 0.36))
        n = 0
        for j in np.flatnonzero(c):
            p = X[j]
            if near_cnt(X, p) == 1 and near_cnt(P[i - 1][0], p) == 0 and near_cnt(P[i + 1][0], p) == 0:
                n += 1
                before = float(P[i - 1][2][b[j]]) if b[j] < P[i - 1][2].size else 0.0
                rows.append((int(b[j]), float(r[b[j]]), float(p[0]), float(p[1]), before))
        per.append(n)
        if has_near_caster[i]:
            per_near.append(n)
        else:
            per_open.append(n)

    per_a = np.array(per, dtype=np.int32)
    on = per_a > 0
    runs = []
    c = 0
    for v in on:
        if v:
            c += 1
        elif c:
            runs.append(c)
            c = 0
    if c:
        runs.append(c)

    def _pct(arr: list[int]) -> dict[str, Any]:
        if not arr:
            return {"n_scans": 0}
        a = np.array(arr, dtype=np.int32)
        return {
            "n_scans": int(a.size),
            "with_one_pct": round(float(100.0 * np.mean(a == 1)), 3),
            "with_2plus_pct": round(float(100.0 * np.mean(a > 1)), 3),
            "with_any_pct": round(float(100.0 * np.mean(a > 0)), 3),
            "mean_per_scan": round(float(np.mean(a)), 4),
        }

    R = np.array(rows, dtype=np.float64) if rows else np.zeros((0, 5), dtype=np.float64)
    return {
        "all": _pct(per),
        "near_object_lt_135m": _pct(per_near),
        "open_floor_ge_135m": _pct(per_open),
        "longest_run_scans": int(max(runs, default=0)),
        "range_m_p50": round(float(np.median(R[:, 1])), 3) if R.shape[0] else 0.0,
        "under_025m_pct": round(float(100.0 * np.mean(R[:, 1] < 0.25)), 1) if R.shape[0] else 0.0,
        "prev_scan_beam_r_p50": round(float(np.median(R[:, 4])), 3) if R.shape[0] else 0.0,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("rec_dir", type=Path)
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args()

    l0, m0 = load_lidar_adsr(args.rec_dir, "lidar0")
    l1, m1 = load_lidar_adsr(args.rec_dir, "lidar1")
    t0 = min(l0[0]["ts_ns"], l1[0]["ts_ns"])
    t1 = max(l0[-1]["ts_ns"], l1[-1]["ts_ns"])
    t_mid = t0 + (t1 - t0) // 2

    l0_fit = [s for s in l0 if s["ts_ns"] <= t_mid]
    l0_hold = [s for s in l0 if s["ts_ns"] > t_mid]
    l1_fit = [s for s in l1 if s["ts_ns"] <= t_mid]
    l1_hold = [s for s in l1 if s["ts_ns"] > t_mid]

    int_l0_fit = estimate_wall_cos_and_i0(l0_fit)
    int_l1_fit = estimate_wall_cos_and_i0(l1_fit)
    i0_fit_mid = 0.5 * (int_l0_fit["inverted_i0"]["p50"] + int_l1_fit["inverted_i0"]["p50"])
    i0_perp_mid = 0.5 * (
        int_l0_fit["direct_near_perp_cos_ge_090_i0"]["p50"]
        + int_l1_fit["direct_near_perp_cos_ge_090_i0"]["p50"]
    )

    out = {
        "recording": str(args.rec_dir),
        "duration_s": round((t1 - t0) * 1e-9, 2),
        "refinement2_intensity": {
            "k_atten": 0.008,
            "cos_floor": 0.15,
            "fit_l0": int_l0_fit,
            "fit_l1": int_l1_fit,
            "fit_i0_midpoint_all_angles": round(i0_fit_mid, 1),
            "fit_i0_midpoint_near_perp": round(i0_perp_mid, 1),
            "holdout_eval_l0": eval_i0_on_scans(l0_hold, i0_fit_mid),
            "holdout_eval_l1": eval_i0_on_scans(l1_hold, i0_fit_mid),
        },
        "refinement3_turning_circle_lone_points": {
            "fit_l0": count_turning_circle_lone_points(l0_fit, m0),
            "fit_l1": count_turning_circle_lone_points(l1_fit, m1),
            "holdout_l0": count_turning_circle_lone_points(l0_hold, m0),
            "holdout_l1": count_turning_circle_lone_points(l1_hold, m1),
            "full_l0": count_turning_circle_lone_points(l0, m0),
            "full_l1": count_turning_circle_lone_points(l1, m1),
        },
    }
    txt = json.dumps(out, indent=2)
    if args.out_json:
        args.out_json.write_text(txt + "\n", encoding="utf-8")
    print(txt)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
