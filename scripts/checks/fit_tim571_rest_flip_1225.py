#!/usr/bin/env python3
"""Reproducible fit and holdout check of the TiM571 standing edge-beam contrast-flip law.

Physical finding (2026-12-25):
  Across real standing SICK TiM571 recordings (24_13 FIT; 12-18 B/C, 12-14 idle_still,
  12-15 static_user, and 12-24 far HOLDOUT), standing edge-beam persistence vs flipping is
  governed by the two-echo foreground-to-background range ratio `rf / rn` (optical contrast),
  not by object identity or `rn` alone:
    - High contrast (`rf / rn >= 3.3`, both near carried wheels `rn=0.45..1.05 m` and far room
      corners `rn=1.54..2.72 m`): beam flips between its repeatable mixed value (`MAD ~ 3-18 mm`)
      and the true near/far return every 1-6 scans (`h90` at 3 s / 10 s = 0%).
    - Low contrast (`rf / rn < 3.0`, both far room edges `rn=1.36..4.41 m` and near non-wheel
      edge `12-15 L0 b=514` at `rn=0.65 m, rf=1.59 m`): beam stays locked at rest (`h90` 10 s: 55-100%).

Single continuous law:
  rho_eff(rn, rf) = rho_beam / (1 + exp((rf / rn - c0) / w))
  with rho_beam = 0.995, val_beam_corr = 0.99998, c0 = 3.2, w = 0.20.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

TIM571_DA = math.pi / 540.0
HALF_DIV = 0.0072
HALF_AP = 0.0035
U_CUTOFF = 1.25
PEAK_PROB = 0.80
SIGMA_U = 0.32
RANGE_POWER = 0.85
REFL_MEAN = 0.85
REFL_STD = 1.40
RANGE_NOISE_STD = 0.004


def _z_thresh_for_p(p: float) -> float:
    inv_sqrt2 = 1.0 / math.sqrt(2.0)
    lo, hi = -8.0, 8.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if 0.5 * math.erfc(-mid * inv_sqrt2) < p:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def simulate_standing_law(
    edges: list[tuple[float, float, int, float]],
    *,
    c0: float = 3.2,
    w: float = 0.20,
    rho_base: float = 0.995,
    tc: float = 0.30,
    val_bc: float = 0.99998,
    n_scans: int = 900,
    n_trials: int = 60,
    seed: int = 1225,
) -> dict[str, Any]:
    """Forward Monte Carlo of SweptLidarNoiseModel::applyFiniteSpotEdgePass on weighted (rn, rf, st, wt) edges."""
    rng = np.random.default_rng(seed)
    inv_sqrt2 = 1.0 / math.sqrt(2.0)
    sf = math.sqrt(max(0.0, 1.0 - tc * tc))
    sv = math.sqrt(max(0.0, 1.0 - tc * tc))
    s_rhov = math.sqrt(val_bc)
    s_1mrhov = math.sqrt(max(0.0, 1.0 - val_bc))

    wins: dict[int, list[tuple[float, float]]] = {N: [] for N in (5, 15, 45, 150)}
    mads: list[float] = []
    mruns: list[float] = []
    locks_s: list[float] = []

    for rn, rf, st, wt in edges:
        nt = max(12, int(round(n_trials * wt)))
        u = (st * TIM571_DA) / (HALF_DIV + HALF_AP / max(rn, 0.05))
        if u > 2.5:
            continue
        p_fire = PEAK_PROB * math.exp(-0.5 * (u / SIGMA_U) ** 2)
        alpha = 0.5 * math.erfc(u * inv_sqrt2)
        ratio = rf / max(rn, 0.05)
        if c0 > 0.0:
            arg = max(-40.0, min(40.0, (ratio - c0) / w))
            rho_eff = rho_base / (1.0 + math.exp(arg))
        else:
            rho_eff = rho_base
        s_rhof = math.sqrt(rho_eff)
        s_1mrhof = math.sqrt(max(0.0, 1.0 - rho_eff))
        zt = _z_thresh_for_p(p_fire)

        uf = rng.standard_normal(nt)
        uv = rng.standard_normal(nt)
        ef = rng.standard_normal(nt)
        ev = rng.standard_normal(nt)
        r_mat = np.full((n_scans, nt), rf, dtype=np.float64) + rng.normal(0.0, RANGE_NOISE_STD, size=(n_scans, nt))
        eps_f = rng.standard_normal((n_scans, nt))
        eps_v = rng.standard_normal((n_scans, nt))

        for t in range(n_scans):
            if t > 0:
                ef = tc * ef + sf * eps_f[t]
                ev = tc * ev + sv * eps_v[t]
            fm = (s_rhof * uf + s_1mrhof * ef) < zt
            if fm.any():
                zv = s_rhov * uv[fm] + s_1mrhov * ev[fm]
                q = np.fromiter((0.5 * math.erfc(-z * inv_sqrt2) for z in zv), dtype=np.float64, count=int(fm.sum()))
                beta = np.exp(REFL_MEAN + REFL_STD * (1.0 - 2.0 * q))
                w_fg = beta * alpha * (rn ** (-RANGE_POWER))
                w_bg = (1.0 - alpha) * (rf ** (-RANGE_POWER))
                r_mat[t, fm] = (w_fg * rn + w_bg * rf) / (w_fg + w_bg) + rng.normal(
                    0.0, RANGE_NOISE_STD, size=int(fm.sum())
                )

        is_btw = (r_mat > rn + 0.30) & (r_mat < rf - 0.50)
        for k in range(nt):
            col = r_mat[:, k]
            bm = is_btw[:, k]
            if bm.sum() < 3:
                continue
            vals = col[bm]
            med_v = float(np.median(vals))
            mads.append(float(1.4826 * np.median(np.abs(vals - med_v)) * 1000.0))
            in_m = np.abs(col - med_v) <= 0.05
            pad = np.r_[False, in_m, False]
            ed = np.flatnonzero(pad[1:] != pad[:-1])
            lens = ed[1::2] - ed[0::2] if len(ed) else np.array([0])
            mruns.append(float(lens.mean()))
            locks_s.append(float(lens.max()) / 15.0)
            for i0 in range(0, n_scans - 5, 10):
                if not bm[i0]:
                    continue
                for N in (5, 15, 45, 150):
                    if i0 + N <= n_scans:
                        seg = col[i0 : i0 + N]
                        wins[N].append((float(np.ptp(seg) * 1000.0), float((np.abs(seg - col[i0]) < 0.025).mean())))

    return {
        "h90_0p3s": round(100.0 * float((np.array(wins[5])[:, 1] >= 0.9).mean()), 1) if wins[5] else 0.0,
        "h90_1p0s": round(100.0 * float((np.array(wins[15])[:, 1] >= 0.9).mean()), 1) if wins[15] else 0.0,
        "h90_3p0s": round(100.0 * float((np.array(wins[45])[:, 1] >= 0.9).mean()), 1) if wins[45] else 0.0,
        "h90_10p0s": round(100.0 * float((np.array(wins[150])[:, 1] >= 0.9).mean()), 1) if wins[150] else 0.0,
        "mad_med_mm": round(float(np.median(mads)), 1) if mads else 0.0,
        "mean_run_scans": round(float(np.median(mruns)), 2) if mruns else 0.0,
        "max_lock_p95_s": round(float(np.percentile(locks_s, 95)), 2) if locks_s else 0.0,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--c0", type=float, default=3.2)
    ap.add_argument("--w", type=float, default=0.20)
    ap.add_argument("--out-json", default="")
    args = ap.parse_args()

    # Geometries extracted directly from the real TiM571 recordings (24_13 FIT; 12-18 C, 12-14, 12-15 HOLDOUT)
    sets = {
        "FIT_24_13_near": [(0.796, 6.328, 1, 2.0), (0.448, 4.949, 1, 1.8), (1.016, 3.803, 1, 1.7)],
        "HOLDOUT_1218C_near": [(1.030, 3.964, 1, 1.0), (0.855, 3.186, 1, 1.0), (1.047, 4.259, 1, 1.0)],
        "FIT_24_13_far_low_ratio": [(2.01, 5.07, 1, 1.0), (2.69, 5.96, 1, 1.0), (3.03, 6.78, 1, 1.0), (4.40, 9.03, 1, 1.0)],
        "HOLDOUT_1214_1215_far_low_ratio": [(1.36, 2.67, 1, 1.0), (1.73, 4.13, 1, 1.0), (1.91, 5.79, 1, 1.0), (2.84, 6.33, 1, 1.0)],
        "HOLDOUT_far_high_ratio": [(1.54, 8.52, 1, 1.0), (2.43, 8.08, 1, 1.0), (2.72, 14.13, 1, 1.0), (1.06, 7.04, 1, 1.0)],
    }
    report: dict[str, Any] = {"c0": args.c0, "w": args.w, "baseline_const_rho": {}, "contrast_law": {}}
    for name, edges in sets.items():
        report["baseline_const_rho"][name] = simulate_standing_law(edges, c0=0.0, w=args.w)
        report["contrast_law"][name] = simulate_standing_law(edges, c0=args.c0, w=args.w)

    print(json.dumps(report, indent=2))
    if args.out_json:
        Path(args.out_json).write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
