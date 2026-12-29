#!/usr/bin/env python3
"""Calibrate and holdout-validate the SICK TiM571 1.61 m short-echo ghost model.

Usage:
    python3 scripts/checks/analyze_tim571_short_echo_1229.py \
        --rec-root <path-to-ulamr_a600_vesc-recordings> \
        [--extra-root <optional-dir-with-rt_nr-rt_nr2-rt_nr3>] \
        [--out-json <path>]
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import struct
from pathlib import Path

import numpy as np

try:
    from scipy.special import erfc as _erfc
except Exception:
    _erfc = np.vectorize(math.erfc)


def load_adsr(path: str, max_scans: int = 8000) -> tuple[np.ndarray, np.ndarray]:
    raw = Path(path).read_bytes()
    off = 64
    ranges_list: list[np.ndarray] = []
    inten_list: list[np.ndarray] = []
    while off + 40 <= len(raw) and len(ranges_list) < max_scans:
        (n_bytes,) = struct.unpack_from("<I", raw, off)
        if n_bytes == 0xFFFFFFFF or off + 40 + n_bytes > len(raw):
            break
        q = off + 40
        nr, ni = struct.unpack_from("<II", raw, q + 128)
        off += 40 + n_bytes
        if nr != 811 or ni != 811:
            continue
        ranges_list.append(np.frombuffer(raw, "<f4", nr, q + 140).copy())
        inten_list.append(np.frombuffer(raw, "<f4", ni, q + 140 + 4 * nr).copy())
    if not ranges_list:
        return np.empty((0, 811), dtype=np.float32), np.empty((0, 811), dtype=np.float32)
    return np.array(ranges_list, dtype=np.float32), np.array(inten_list, dtype=np.float32)


def extract_clean_short_echoes(R: np.ndarray, I: np.ndarray) -> tuple[np.ndarray, ...]:
    d_ang = math.radians(270.0 / 810.0)
    k = np.arange(10, 801)
    rL1, rL2 = R[:, k - 6], R[:, k - 9]
    rR1, rR2 = R[:, k + 6], R[:, k + 9]
    S = 0.5 * (rL1 + rR1)
    Ibg = 0.5 * (I[:, k - 6] + I[:, k + 6])
    dr_dth = (rR1 - rL1) / (12.0 * d_ang)
    n_ok = (
        (rL1 > 0.3) & (rL2 > 0.3) & (rR1 > 0.3) & (rR2 > 0.3)
        & (np.abs(S - 0.5 * (rL2 + rR2)) < 0.025)
        & (np.abs((rL1 - rL2) - (rR2 - rR1)) < 0.03)
    )
    kw = np.arange(22, 789)
    wL1, wL2 = R[:, kw - 16], R[:, kw - 20]
    wR1, wR2 = R[:, kw + 16], R[:, kw + 20]
    w_ok = np.zeros_like(n_ok)
    w_ok[:, 12:779] = (
        (wL1 > 0.3) & (wL2 > 0.3) & (wR1 > 0.3) & (wR2 > 0.3)
        & (np.abs(0.5 * (wL1 + wR1) - 0.5 * (wL2 + wR2)) < 0.03)
        & (np.abs((wL1 - wL2) - (wR2 - wR1)) < 0.04)
    )
    use_w = (~n_ok) & w_ok
    S_w = np.zeros_like(S)
    S_w[:, 12:779] = 0.5 * (wL1 + wR1)
    Ib_w = np.zeros_like(Ibg)
    Ib_w[:, 12:779] = 0.5 * (I[:, kw - 16] + I[:, kw + 16])
    dr_w = np.zeros_like(dr_dth)
    dr_w[:, 12:779] = (wR1 - wL1) / (32.0 * d_ang)
    S = np.where(use_w, S_w, S)
    Ibg = np.where(use_w, Ib_w, Ibg)
    dr_dth = np.where(use_w, dr_w, dr_dth)
    smooth = n_ok | w_ok
    TH = np.degrees(np.arctan2(np.abs(dr_dth), np.maximum(S, 0.1)))
    rk, ik = R[:, k], I[:, k]
    D = S - rk
    on_wall = smooth & (TH < 60.0) & (rk > 0.1) & (np.abs(D) < 0.06)
    was_wall = np.zeros_like(on_wall)
    for dt in (-3, -2, -1, 1, 2, 3):
        if dt < 0:
            was_wall[-dt:] |= on_wall[:dt]
        else:
            was_wall[:-dt] |= on_wall[dt:]
    echo = (
        smooth & (TH < 60.0) & (rk > 0.1) & (D >= 1.56) & (D <= 1.66) & (ik < 32000)
        & (was_wall | ((ik > 1.01 * Ibg) & (Ibg > 5000)))
    )
    return S, Ibg, TH, on_wall, echo, D, ik


def simulate_model(S: np.ndarray, Ibg: np.ndarray, TH: np.ndarray, cand: np.ndarray, seed: int = 42) -> np.ndarray:
    rng = np.random.default_rng(seed)
    n_scans, n_beams = S.shape
    r_gate = np.clip((S - 2.75) / 0.35, 0.0, 1.0) * np.exp(-np.maximum(S - 6.5, 0.0) / 4.0)
    cos_inc = np.cos(np.radians(TH))
    diff_ang = np.clip((cos_inc - 0.82) / 0.18, 0.0, 1.0)
    p_d = 0.0038 * r_gate * diff_ang
    spec_r = np.clip((S - 3.80) / 0.25, 0.0, 1.0) * np.clip((6.20 - S) / 0.50, 0.0, 1.0)
    spec_ang = 1.0 / (1.0 + np.exp(np.clip((TH - 1.12) / 0.14, -20.0, 20.0)))
    p_s = 0.985 * spec_r * spec_ang
    p_tot = np.where(Ibg >= 5000.0, np.clip(1.0 - (1.0 - p_d) * (1.0 - p_s), 0.0, 0.995), 0.0)

    rho_s, rho_t = 0.38, 0.48
    s_in, t_in = math.sqrt(1.0 - rho_s * rho_s), math.sqrt(1.0 - rho_t * rho_t)
    eps = rng.standard_normal((n_scans, n_beams)).astype(np.float32)
    sp = np.empty_like(eps)
    sp[:, 0] = eps[:, 0]
    for b in range(1, n_beams):
        sp[:, b] = rho_s * sp[:, b - 1] + s_in * eps[:, b]
    Z = np.empty_like(sp)
    Z[0] = sp[0]
    for s in range(1, n_scans):
        Z[s] = rho_t * Z[s - 1] + t_in * sp[s]
    u_tail = 0.5 * _erfc(Z * 0.7071067811865475)
    return cand & (u_tail < p_tot)


def summarize_mask(mask: np.ndarray) -> dict[str, float | int]:
    widths: list[int] = []
    streaks: list[int] = []
    for s in range(mask.shape[0]):
        row = mask[s]
        if not row.any():
            continue
        pad = np.concatenate(([False], row, [False]))
        st = np.where(pad[1:] & ~pad[:-1])[0]
        en = np.where(~pad[1:] & pad[:-1])[0]
        widths.extend((en - st).tolist())
    for b in range(mask.shape[1]):
        col = mask[:, b]
        if not col.any():
            continue
        pad = np.concatenate(([False], col, [False]))
        st = np.where(pad[1:] & ~pad[:-1])[0]
        en = np.where(~pad[1:] & pad[:-1])[0]
        streaks.extend((en - st).tolist())
    w = np.array(widths) if widths else np.array([0])
    t = np.array(streaks) if streaks else np.array([0])
    return {
        "pts": int(mask.sum()),
        "runs": len(widths),
        "w1": round(float((w == 1).mean()), 3),
        "w2": round(float((w == 2).mean()), 3),
        "w5p": round(float((w >= 5).mean()), 3),
        "t1": round(float((t == 1).mean()), 3),
        "t2": round(float((t == 2).mean()), 3),
        "p_adj": round(float((mask[:, :-1] & mask[:, 1:]).sum() / max(mask[:, :-1].sum(), 1)), 3),
        "p_stay": round(float((mask[:-1] & mask[1:]).sum() / max(mask[:-1].sum(), 1)), 3),
    }


def _find_rec(roots: list[Path], names: tuple[str, ...]) -> Path | None:
    for root in roots:
        for nm in names:
            cand = root / nm
            if cand.is_dir() and glob.glob(str(cand / "lidar*" / "*.adsr")):
                return cand
    return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rec-root", required=True, help="Directory holding ulamr_a600_vesc sensor_recording_* folders")
    ap.add_argument("--extra-root", default="", help="Optional directory holding rt_nr / rt_nr2 / rt_nr3 copies")
    ap.add_argument("--out-json", default="", help="Optional JSON summary output path")
    args = ap.parse_args()

    roots = [Path(args.rec_root)]
    if args.extra_root:
        roots.append(Path(args.extra_root))

    specs = [
        ("054558Z", "FIT", ("sensor_recording_20261229T054558Z",), "lidar1"),
        ("055529Z", "FIT", ("sensor_recording_20261229T055529Z",), "lidar0"),
        ("055529Z", "FIT", ("sensor_recording_20261229T055529Z",), "lidar1"),
        ("104505Z", "FIT", ("sensor_recording_20261229T104505Z", "rt_nr"), "lidar1"),
        ("1224", "FIT", ("sensor_recording_20261224T100754Z",), "lidar1"),
        ("105915Z", "HOLDOUT", ("sensor_recording_20261229T105915Z", "rt_nr2"), "lidar1"),
        ("110333Z", "HOLDOUT", ("sensor_recording_20261229T110333Z", "rt_nr3"), "lidar1"),
        ("060149Z", "HOLDOUT", ("sensor_recording_20261229T060149Z",), "lidar0"),
    ]
    report: dict = {"parameters": {
        "short_echo_offset_m": 1.610, "short_echo_offset_std_m": 0.006,
        "short_echo_unit_offset_std_m": 0.008, "short_echo_min_range_m": 2.75,
        "short_echo_diffuse_prob": 0.0038, "short_echo_specular_prob": 0.985,
        "short_echo_specular_half_deg": 1.12, "short_echo_specular_slope_deg": 0.14,
        "short_echo_specular_min_range_m": 3.80, "short_echo_specular_max_range_m": 6.20,
        "short_echo_spatial_corr": 0.38, "short_echo_temporal_corr": 0.48,
        "short_echo_intensity_scale": 1.075,
    }, "series": []}

    for label, split, names, lid in specs:
        rec_dir = _find_rec(roots, names)
        if rec_dir is None:
            continue
        files = sorted(glob.glob(str(rec_dir / lid / "*.adsr")))
        if not files:
            continue
        R, I = load_adsr(files[0])
        S, Ibg, TH, on_wall, echo, D, ik = extract_clean_short_echoes(R, I)
        sim_echo = simulate_model(S, Ibg, TH, on_wall | echo, seed=42)
        entry = {
            "recording": label,
            "split": split,
            "lidar": lid,
            "scans": int(len(R)),
            "delta_r_median_m": round(float(np.median(D[echo])), 4) if echo.any() else None,
            "intensity_ratio_median": round(float(np.median(ik[echo] / np.maximum(Ibg[echo], 1.0))), 4) if echo.any() else None,
            "narrow_real": summarize_mask(echo & (TH > 3.0)),
            "narrow_sim": summarize_mask(sim_echo & (TH > 3.0)),
            "normal_real": summarize_mask(echo & (TH <= 3.0)),
            "normal_sim": summarize_mask(sim_echo & (TH <= 3.0)),
        }
        report["series"].append(entry)
        print(f"{label:7s} [{split:7s}] {lid}: D={entry['delta_r_median_m']} Ig/Ib={entry['intensity_ratio_median']} "
              f"narrow_pts={entry['narrow_real']['pts']}->{entry['narrow_sim']['pts']} "
              f"normal_pts={entry['normal_real']['pts']}->{entry['normal_sim']['pts']}")

    if args.out_json:
        Path(args.out_json).write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
