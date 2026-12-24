#!/usr/bin/env python3
"""Deep physics fit of the SICK TiM571 finite-spot edge law on 12-18 (FIT) and 12-24 (CHECK).

Measures:
  1. BETWEEN mix fraction f = (r - r_near) / (r_far - r_near) vs range ratio (r_far / r_near)
     to directly determine the optical weighting exponent p in w_fg/w_bg ~ (r_far/r_near)^p.
  2. Stochastic vs permanently-static SHORT & BETWEEN rates at sharp edges (separating genuine
     flickering edge artifacts from static 1-beam structural protrusions).
  3. Exact carried-wheel-excluded lone_points.py comparison on 12-18 (A/B/C), 12-24, and
     the 4 rolltainer finish-gate sim scenes (RM_1, KT4_2, KT4_4, KT4_5).
  4. Quantitative fit of the single motion-coupled static+fast edge law parameters on 12-18 (FIT)
     and blind check on 12-24 (CHECK).
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from analyze_tim571_edge_spot_1225 import (
    CHECK_RECS_1224,
    FIT_RECS_1218,
    SIM_MOUNTS,
    SIM_SCENES,
    TIM571_A0,
    TIM571_DA,
    TIM571_HALF_APERTURE_M,
    TIM571_HALF_DIV_RAD,
    classify_stationary_from_scans,
    load_adsr_lidar,
    load_sim_scans,
)

# Known carried-wheel pivots in robot frame (from rolltainer edge_law/look_KT4_5.py & wheel_circle/pack.py)
SIM_CARRIED_WHEELS = {
    "KT4_2": [(0.455, -0.745), (-0.190, -0.739), (0.471, 0.801), (-0.175, 0.807)],
    "KT4_4": [(0.455, -0.745), (-0.190, -0.739), (0.471, 0.801), (-0.175, 0.807)],
    "KT4_5": [(0.455, -0.745), (-0.190, -0.739), (0.471, 0.801), (-0.175, 0.807)],
    "RM_1": [],  # not carrying (rolltainer is 1.5 m ahead)
}


def lone_points_with_wheel_exclusion(
    ranges: np.ndarray,
    mount: tuple[float, float, float],
    wheel_pivots: list[tuple[float, float]],
    wheel_radius_m: float = 0.229,
) -> dict[str, Any]:
    """Exact lone_points.py count reporting both ALL and excluding points within wheel_radius_m of wheel_pivots."""
    n_scans, n_beams = ranges.shape
    angles = TIM571_A0 + np.arange(n_beams) * TIM571_DA + mount[2]
    cos_a, sin_a = np.cos(angles), np.sin(angles)

    pts_list = []
    beams_list = []
    for k in range(n_scans):
        r = ranges[k]
        valid = (r > 0.05) & (r < 3.0)
        x = mount[0] + r[valid] * cos_a[valid]
        y = mount[1] + r[valid] * sin_a[valid]
        pts_list.append(np.stack([x, y], axis=1))
        beams_list.append(np.flatnonzero(valid))

    def count_near(X: np.ndarray, p: np.ndarray, h: float = 0.10) -> int:
        if len(X) == 0:
            return 0
        d = X - p
        return int(np.count_nonzero(d[:, 0] * d[:, 0] + d[:, 1] * d[:, 1] < h * h))

    wp = np.array(wheel_pivots, dtype=np.float64) if wheel_pivots else np.zeros((0, 2))
    per_all = []
    per_nowheel = []
    n_in_wheel = 0
    n_out_wheel = 0
    for i in range(1, n_scans - 1):
        X = pts_list[i]
        in_c = (X[:, 0] ** 2 + X[:, 1] ** 2 < 1.02 ** 2) & ~((np.abs(X[:, 0]) < 0.68) & (np.abs(X[:, 1]) < 0.36))
        c_all = 0
        c_nw = 0
        for j in np.flatnonzero(in_c):
            p = X[j]
            if count_near(X, p) == 1 and count_near(pts_list[i - 1], p) == 0 and count_near(pts_list[i + 1], p) == 0:
                c_all += 1
                in_w = bool(len(wp) and np.min(np.hypot(wp[:, 0] - p[0], wp[:, 1] - p[1])) < wheel_radius_m)
                if in_w:
                    n_in_wheel += 1
                else:
                    n_out_wheel += 1
                    c_nw += 1
        per_all.append(c_all)
        per_nowheel.append(c_nw)
    pa = np.array(per_all)
    pnw = np.array(per_nowheel)
    return {
        "scans": int(len(pa)),
        "all_pct_any": round(100.0 * float((pa > 0).mean()), 2) if len(pa) else 0.0,
        "no_carried_wheel_pct_any": round(100.0 * float((pnw > 0).mean()), 2) if len(pnw) else 0.0,
        "pts_in_wheel_circle": int(n_in_wheel),
        "pts_outside_wheel_circle": int(n_out_wheel),
    }


def analyze_mix_power_and_stochastic_edges(ranges: np.ndarray, still_mask: np.ndarray) -> dict[str, Any]:
    """Measure BETWEEN mix fraction vs rf/rn ratio, and separate stochastic vs static SHORT/BETWEEN."""
    n_scans, n_beams = ranges.shape
    ratio_bins = [(1.1, 1.5), (1.5, 2.5), (2.5, 5.0), (5.0, 10.0), (10.0, 50.0)]
    ratio_fracs: dict[str, list[float]] = {f"{a:.1f}-{b:.1f}": [] for a, b in ratio_bins}
    ratio_log_odds: list[tuple[float, float]] = []  # (log(rf/rn), log(f/(1-f)))

    # Identify contiguous stationary stretches >= 30 scans (2 s) to distinguish static vs stochastic beams
    stretches: list[tuple[int, int]] = []
    st = None
    for s in range(n_scans):
        if still_mask[s]:
            if st is None:
                st = s
        else:
            if st is not None and s - st >= 30:
                stretches.append((st, s))
            st = None
    if st is not None and n_scans - st >= 30:
        stretches.append((st, n_scans))

    # Per-beam static-vs-flickering classification on stationary stretches
    stoch_btw_edges = 0
    stoch_sht_edges = 0
    static_btw_edges = 0
    static_sht_edges = 0
    total_still_edges = 0
    stoch_sht_undershoots: list[float] = []
    static_sht_undershoots: list[float] = []
    stoch_btw_fracs: list[float] = []
    flicker_btw_runs: list[int] = []
    flicker_sht_runs: list[int] = []
    flicker_btw_jump_mm: list[float] = []  # scan-to-scan |dr| while in BETWEEN run

    # Also measure edge-beam behavior on MOVING scans (cleanest check free of static 1-beam geometry!)
    move_edges = 0
    move_btw = 0
    move_sht = 0
    move_btw_by_ratio: dict[str, list[float]] = {f"{a:.1f}-{b:.1f}": [] for a, b in ratio_bins}
    move_sht_by_step: dict[str, list[int]] = {
        "0.25-0.50": [0, 0],
        "0.50-1.00": [0, 0],
        "1.00-2.00": [0, 0],
        "2.00-4.00": [0, 0],
        "4.00-30.0": [0, 0],
    }
    move_sht_undershoots: list[float] = []

    step_bounds = [(0.25, 0.50, "0.25-0.50"), (0.50, 1.00, "0.50-1.00"), (1.00, 2.00, "1.00-2.00"), (2.00, 4.00, "2.00-4.00"), (4.00, 30.0, "4.00-30.0")]

    # Pass 1: moving scans (pure sweep across edges)
    for s in range(n_scans):
        if still_mask[s]:
            continue
        r = ranges[s]
        for i in range(2, n_beams - 3):
            rn = r[i]
            if rn < 0.08 or rn > 2.5:
                continue
            for d in (-1, 1):
                if abs(r[i - d] - rn) > 0.06 or abs(r[i + d] - rn) <= 0.06:
                    continue
                found = None
                rf = 0.0
                for k in (0, 1, 2):
                    jf = i + (k + 1) * d
                    jf2 = jf + d
                    if jf < 0 or jf >= n_beams or jf2 < 0 or jf2 >= n_beams:
                        break
                    rf1, rf2 = r[jf], r[jf2]
                    if rf1 >= rn + 0.25 and rf2 >= rn + 0.25 and abs(rf1 - rf2) <= 0.12:
                        ok = True
                        for m in range(1, k + 1):
                            rm = r[i + m * d]
                            if rm > 0.0 and (abs(rm - rn) <= 0.06 or abs(rm - rf1) <= 0.08):
                                ok = False
                                break
                        if ok:
                            found = k
                            rf = rf1
                            break
                if found is None:
                    continue
                move_edges += 1
                dr_step = rf - rn
                rat = rf / rn
                has_b = False
                has_s = False
                for m in range(1, found + 1):
                    rm = r[i + m * d]
                    if rm <= 0.0:
                        continue
                    if rm < rn - 0.06:
                        has_s = True
                        move_sht_undershoots.append(rn - rm)
                    elif rn + 0.06 < rm < rf - 0.08:
                        has_b = True
                        f = (rm - rn) / dr_step
                        for a, b in ratio_bins:
                            if a <= rat < b:
                                ratio_fracs[f"{a:.1f}-{b:.1f}"].append(f)
                                move_btw_by_ratio[f"{a:.1f}-{b:.1f}"].append(f)
                                break
                        if 0.02 < f < 0.98:
                            ratio_log_odds.append((math.log(rat), math.log(f / (1.0 - f))))
                move_btw += int(has_b)
                move_sht += int(has_s)
                for lo, hi, lbl in step_bounds:
                    if lo <= dr_step < hi:
                        move_sht_by_step[lbl][0] += 1
                        move_sht_by_step[lbl][1] += int(has_s)
                        break

    # Pass 2: stationary stretches -> classify each geometric edge beam (using temporal median of stretch!)
    for s0, s1 in stretches:
        sub = ranges[s0:s1]
        L = s1 - s0
        rmed = np.median(sub, axis=0)
        for i in range(2, n_beams - 3):
            rn = rmed[i]
            if rn < 0.08 or rn > 2.5:
                continue
            for d in (-1, 1):
                if abs(rmed[i - d] - rn) > 0.05:
                    continue
                # Find far surface on temporal median at k=0, 1, or 2
                found = None
                rf = 0.0
                for k in (0, 1, 2):
                    jf = i + (k + 1) * d
                    jf2 = jf + d
                    if jf < 0 or jf >= n_beams or jf2 < 0 or jf2 >= n_beams:
                        break
                    if rmed[jf] >= rn + 0.25 and rmed[jf2] >= rn + 0.25 and abs(rmed[jf] - rmed[jf2]) <= 0.10:
                        if k == 0 and abs(rmed[i + d] - rn) <= 0.05:
                            break
                        found = k
                        rf = rmed[jf]
                        break
                if found is None:
                    continue
                # Inspect the boundary beam jb = i + d (st=1 outward from near surface) across all L scans
                jb = i + d
                col = sub[:, jb]
                is_btw = (col > rn + 0.06) & (col < rf - 0.08)
                is_sht = (col >= 0.05) & (col < rn - 0.06)
                total_still_edges += 1
                db = float(is_btw.mean())
                ds = float(is_sht.mean())
                if db >= 0.90:
                    static_btw_edges += 1
                elif db > 0.0:
                    stoch_btw_edges += 1
                    vals = col[is_btw]
                    for v in vals:
                        stoch_btw_fracs.append((float(v) - rn) / (rf - rn))
                    # Extract runs & scan-to-scan step
                    c = 0
                    for idx in range(L):
                        if is_btw[idx]:
                            if c > 0:
                                flicker_btw_jump_mm.append(1000.0 * abs(float(col[idx] - col[idx - 1])))
                            c += 1
                        elif c > 0:
                            flicker_btw_runs.append(c)
                            c = 0
                    if c > 0:
                        flicker_btw_runs.append(c)
                if ds >= 0.90:
                    static_sht_edges += 1
                    for v in col[is_sht]:
                        static_sht_undershoots.append(rn - float(v))
                elif ds > 0.0:
                    stoch_sht_edges += 1
                    for v in col[is_sht]:
                        stoch_sht_undershoots.append(rn - float(v))
                    c = 0
                    for idx in range(L):
                        if is_sht[idx]:
                            c += 1
                        elif c > 0:
                            flicker_sht_runs.append(c)
                            c = 0
                    if c > 0:
                        flicker_sht_runs.append(c)

    # Fit optical power p from log(f/(1-f)) = c - p * log(rf/rn)
    # Note: w_fg/w_bg = beta * (alpha/(1-alpha)) * (rf/rn)^p => f = 1 / (1 + w_fg/w_bg) => log(f/(1-f)) = -p * log(rf/rn) + const
    p_est = None
    c_est = None
    if len(ratio_log_odds) >= 30:
        arr = np.array(ratio_log_odds)
        x, y = arr[:, 0], arr[:, 1]
        xm, ym = x.mean(), y.mean()
        denom = float(((x - xm) ** 2).sum())
        if denom > 1e-6:
            slope = float(((x - xm) * (y - ym)).sum() / denom)
            p_est = round(-slope, 3)
            c_est = round(float(ym - slope * xm), 3)

    def _q(vals: list[float]) -> dict[str, Any]:
        if not vals:
            return {"n": 0}
        a = np.array(vals)
        return {
            "n": int(len(a)),
            "p10": round(float(np.percentile(a, 10)), 3),
            "p50": round(float(np.percentile(a, 50)), 3),
            "p90": round(float(np.percentile(a, 90)), 3),
            "mean": round(float(a.mean()), 3),
        }

    return {
        "optical_power_fit_p": p_est,
        "optical_intercept_c": c_est,
        "between_frac_by_rf_over_rn": {k: _q(v) for k, v in ratio_fracs.items()},
        "move_summary": {
            "edges": move_edges,
            "pct_between": round(100.0 * move_btw / max(1, move_edges), 2),
            "pct_short": round(100.0 * move_sht / max(1, move_edges), 2),
            "short_undershoot_m": _q(move_sht_undershoots),
            "short_by_step_m": {k: {"edges": v[0], "pct_short": round(100.0 * v[1] / max(1, v[0]), 2)} for k, v in move_sht_by_step.items()},
        },
        "still_beam_classification": {
            "stretches_ge30": len(stretches),
            "total_edges": total_still_edges,
            "static_btw_pct": round(100.0 * static_btw_edges / max(1, total_still_edges), 2),
            "stoch_btw_pct": round(100.0 * stoch_btw_edges / max(1, total_still_edges), 2),
            "static_sht_pct": round(100.0 * static_sht_edges / max(1, total_still_edges), 2),
            "stoch_sht_pct": round(100.0 * stoch_sht_edges / max(1, total_still_edges), 2),
            "stoch_btw_frac": _q(stoch_btw_fracs),
            "stoch_sht_undershoot_m": _q(stoch_sht_undershoots),
            "static_sht_undershoot_m": _q(static_sht_undershoots),
            "flicker_btw_runs": _q([float(x) for x in flicker_btw_runs]),
            "flicker_sht_runs": _q([float(x) for x in flicker_sht_runs]),
            "flicker_btw_scan_step_mm": _q(flicker_btw_jump_mm),
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--rec-root", type=Path, required=True)
    ap.add_argument("--sim-root", type=Path, required=True)
    ap.add_argument("--out-json", type=Path, required=True)
    args = ap.parse_args()

    out: dict[str, Any] = {"fit_1218": {}, "check_1224": {}, "sim_f11": {}}

    for grp, rmap in (("fit_1218", FIT_RECS_1218), ("check_1224", CHECK_RECS_1224)):
        for label, folder in rmap.items():
            rec_dir = args.rec_root / folder
            out[grp][label] = {}
            for lid in (0, 1):
                _, ranges, _, mount = load_adsr_lidar(rec_dir, lid)
                still = classify_stationary_from_scans(ranges)
                res = analyze_mix_power_and_stochastic_edges(ranges, still)
                out[grp][label][f"lidar_{lid}"] = res
                ms = res["move_summary"]
                sb = res["still_beam_classification"]
                print(
                    f"[{grp}] {label:24s} L{lid} | p_opt={res['optical_power_fit_p']} | "
                    f"move btw={ms['pct_between']:4.1f}% sht={ms['pct_short']:4.1f}% (sht_med={ms['short_undershoot_m'].get('p50')}) | "
                    f"still(n={sb['total_edges']:3d}) stat_btw={sb['static_btw_pct']:4.1f}% stoch_btw={sb['stoch_btw_pct']:4.1f}% "
                    f"stat_sht={sb['static_sht_pct']:4.1f}% stoch_sht={sb['stoch_sht_pct']:4.1f}% "
                    f"| flk_btw_run p50/p90={sb['flicker_btw_runs'].get('p50')}/{sb['flicker_btw_runs'].get('p90')} "
                    f"step_mm={sb['flicker_btw_scan_step_mm'].get('p50')}",
                    flush=True,
                )

    for sc in SIM_SCENES:
        sc_dir = args.sim_root / f"scans_{sc}"
        out["sim_f11"][sc] = {}
        for lid in (0, 1):
            ranges, _, mount = load_sim_scans(sc_dir, lid)
            still = classify_stationary_from_scans(ranges)
            lpw = lone_points_with_wheel_exclusion(ranges, mount, SIM_CARRIED_WHEELS[sc])
            res = analyze_mix_power_and_stochastic_edges(ranges, still)
            out["sim_f11"][sc][f"lidar_{lid}"] = {"lone_wheel_excl": lpw, "physics": res}
            sb = res["still_beam_classification"]
            print(
                f"[sim_f11] {sc:8s} L{lid} | lone all={lpw['all_pct_any']:5.2f}% no_wheel={lpw['no_carried_wheel_pct_any']:5.2f}% "
                f"(in_w={lpw['pts_in_wheel_circle']} out_w={lpw['pts_outside_wheel_circle']}) | "
                f"still(n={sb['total_edges']:2d}) stat_btw={sb['static_btw_pct']:4.1f}% stoch_btw={sb['stoch_btw_pct']:4.1f}% "
                f"stoch_sht={sb['stoch_sht_pct']:4.1f}% | flk_btw_step_mm={sb['flicker_btw_scan_step_mm'].get('p50')}",
                flush=True,
            )

    args.out_json.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
