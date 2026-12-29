#!/usr/bin/env python3
"""Measure SICK TiM571 edge-spot artifacts on real 12-18 (FIT) and 12-24 (CHECK) recordings
and compare against simulator scans from the rolltainer finish-gate scenes.

Measures:
  (1) Common lone-point turning-circle count matching rolltainer edge_on_wheel/lone_points.py
      (1.02 m circle outside 0.68 x 0.36 m box, no neighbor within 0.10 m in scan i, i-1, i+1),
      using exact b_T_sensor yaw (fixing the -44.9 vs +44.9 deg lidar_0 sign bug in legacy SIM).
  (2) Per-edge physics across sharp depth edges (r_near < 2.5 m, step = r_far - r_near >= 0.25 m):
      a. Probability of BETWEEN / SHORT / NEAR / FAR as a function of step size delta_r,
         near range r_near, and normalized beam step u = st * dtheta / half_spot(r_near).
      b. At-rest temporal behavior on single beams: per-beam firing fraction, consecutive run
         lengths (mean, p50, p90, max) for BETWEEN and SHORT separately, plus scan-to-scan range
         stability (MAD/std within a run).
      c. Returned range distribution: normalized mix fraction f = (r - r_near) / (r_far - r_near)
         for BETWEEN, and undershoot dr = r_near - r for SHORT, plus intensity ratio vs near surface.

Read-only on sensor recordings. Reproducible CLI writing JSON + plain-text summary.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import struct
import sys
from pathlib import Path
from typing import Any

import numpy as np

_WORKSPACE_ROOT = Path(__file__).resolve().parents[3]
REC_ROOT = Path(
    os.environ.get("GAZEBO_SIM_ULAMR_RECORDINGS_DIR", str(_WORKSPACE_ROOT / "sensor_recordings" / "ulamr_a600_vesc"))
)
SIM_EDGE_LAW_ROOT = Path(
    os.environ.get(
        "GAZEBO_SIM_EDGE_LAW_DIR",
        str(_WORKSPACE_ROOT / "orca_work" / "scratch" / "lead" / "sublead_rolltainer" / "edge_law"),
    )
)

FIT_RECS_1218 = {
    "1218_A_pick_carry_drop": "sensor_recording_20261218T071643Z_rolltainer_pick_carry_drop",
    "1218_B_simple_pick_drop": "sensor_recording_20261218T071954Z_rolltainer_simple_pick_drop",
    "1218_C_loaded_spin_fwd": "sensor_recording_20261218T072346Z_rolltainer_loaded_carry_spin_fwd",
}
CHECK_RECS_1224 = {
    "1224_demo": "sensor_recording_20261224T100754Z",
}
CTRL_RECS = {
    "1214_idle_still": "sensor_recording_20261214T124835Z_idle_still",
    "1215_static_user": "sensor_recording_20261215T104003Z_static_user",
}
SIM_SCENES = ("RM_1", "KT4_2", "KT4_4", "KT4_5")

# Exact lifter_amr URDF / main.yaml sensor mounts (fixes lidar_0 +44.9 deg yaw sign!)
SIM_MOUNTS = {
    0: (-0.592210, 0.313885, 0.783978),
    1: (0.589487, -0.290578, -2.362682),
}

TIM571_A0 = -math.pi / 4.0
TIM571_DA = math.pi / 540.0  # 1/3 deg
TIM571_HALF_DIV_RAD = 0.0072
TIM571_HALF_APERTURE_M = 0.0035


def load_adsr_lidar(rec_dir: Path, lidar_idx: int) -> tuple[np.ndarray, np.ndarray, np.ndarray, tuple[float, float, float]]:
    man = json.loads((rec_dir / "manifest.json").read_text(encoding="utf-8"))
    lidar_streams = [s for s in man["streams"] if s.get("class") == "lidar"]
    b_T_s = np.array(lidar_streams[lidar_idx]["replay"]["b_T_sensor"], dtype=float).reshape(4, 4)
    mount = (float(b_T_s[0, 3]), float(b_T_s[1, 3]), float(math.atan2(b_T_s[1, 0], b_T_s[0, 0])))

    ts_list: list[float] = []
    r_list: list[np.ndarray] = []
    i_list: list[np.ndarray] = []
    for p in sorted(glob.glob(str(rec_dir / f"lidar{lidar_idx}" / "*.adsr"))):
        d = Path(p).read_bytes()
        o = 64
        while o + 40 <= len(d):
            (n,) = struct.unpack_from("<I", d, o)
            if n == 0xFFFFFFFF or o + 40 + n > len(d):
                break
            (steady_ns,) = struct.unpack_from("<Q", d, o + 16)
            q = o + 40
            nr, ni = struct.unpack_from("<II", d, q + 128)
            ranges = np.frombuffer(d, "<f4", nr, q + 140).astype(np.float64)
            ranges = np.where(np.isfinite(ranges) & (ranges >= 0.05) & (ranges <= 25.0), ranges, 0.0)
            if ni == nr:
                inten = np.frombuffer(d, "<f4", ni, q + 140 + 4 * nr).astype(np.float64)
            else:
                inten = np.zeros(nr, dtype=np.float64)
            ts_list.append(steady_ns * 1e-9)
            r_list.append(ranges)
            i_list.append(inten)
            o += 40 + n
    if not r_list:
        return np.zeros(0), np.zeros((0, 811)), np.zeros((0, 811)), mount
    return np.array(ts_list, dtype=np.float64), np.vstack(r_list), np.vstack(i_list), mount


def load_adsr_motor_speed(rec_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    """Return (t_s, is_moving_speed) from motor ADSR stream (max(|v_l|, |v_r|) in m/s or rad/s proxy)."""
    ts_list: list[float] = []
    spd_list: list[float] = []
    files = sorted(glob.glob(str(rec_dir / "motor" / "*.adsr")))
    if not files:
        return np.zeros(0), np.zeros(0)
    # Try motor ADSR layout: header 40B, steady_ns at +16; payload contains cmd/meas v, w or wheel speeds.
    # Use lidar scan-to-scan scene motion fallback if motor schema varies.
    for p in files:
        d = Path(p).read_bytes()
        o = 64
        while o + 40 <= len(d):
            (n,) = struct.unpack_from("<I", d, o)
            if n == 0xFFFFFFFF or o + 40 + n > len(d):
                break
            (steady_ns,) = struct.unpack_from("<Q", d, o + 16)
            q = o + 40
            if n >= 64:
                # Standard motor record: doubles at q+24..q+48 hold v/w or wheel vel; inspect safely
                vals = struct.unpack_from("<4d", d, q + 16)
                v_est = max(abs(x) for x in vals if math.isfinite(x) and abs(x) < 100.0) if vals else 0.0
                ts_list.append(steady_ns * 1e-9)
                spd_list.append(v_est)
            o += 40 + n
    return np.array(ts_list, dtype=np.float64), np.array(spd_list, dtype=np.float64)


def classify_stationary_from_scans(ranges: np.ndarray, median_diff_thresh_m: float = 0.008) -> np.ndarray:
    """Robustly classify each scan as stationary (True) or moving (False) directly from
    scan-to-scan range stability across valid beams (works identically for real & sim)."""
    n_scans = len(ranges)
    if n_scans < 3:
        return np.ones(n_scans, dtype=bool)
    diff_med = np.zeros(n_scans, dtype=np.float64)
    for k in range(1, n_scans):
        a = ranges[k - 1]
        b = ranges[k]
        ok = (a > 0.20) & (b > 0.20) & (a < 15.0) & (b < 15.0)
        if np.count_nonzero(ok) < 50:
            diff_med[k] = 1.0
        else:
            # 75th percentile of |dr| catches slow turns even if half the room is circular/distant
            diff_med[k] = float(np.percentile(np.abs(b[ok] - a[ok]), 75))
    diff_med[0] = diff_med[1]
    raw_still = diff_med <= median_diff_thresh_m
    # Smooth isolated 1-scan glitches
    still = raw_still.copy()
    for k in range(1, n_scans - 1):
        if raw_still[k - 1] == raw_still[k + 1]:
            still[k] = raw_still[k - 1]
    return still


def load_sim_scans(scene_dir: Path, lidar_idx: int) -> tuple[np.ndarray, np.ndarray, tuple[float, float, float]]:
    path = scene_dir / f"lidar_{lidar_idx}_scans.jsonl"
    r_list: list[np.ndarray] = []
    i_list: list[np.ndarray] = []
    with path.open("r", encoding="utf-8") as fh:
        for line in fh:
            if not line.strip():
                continue
            j = json.loads(line)
            arr = np.array([v if (v is not None and math.isfinite(v) and 0.05 <= v <= 25.0) else 0.0 for v in j["ranges"]], dtype=np.float64)
            r_list.append(arr)
            if "intensities" in j and len(j["intensities"]) == len(arr):
                i_list.append(np.array([v or 0.0 for v in j["intensities"]], dtype=np.float64))
            else:
                i_list.append(np.zeros(len(arr), dtype=np.float64))
    return np.vstack(r_list), np.vstack(i_list), SIM_MOUNTS[lidar_idx]


def lone_points_common(ranges: np.ndarray, mount: tuple[float, float, float], mask_scans: np.ndarray | None = None) -> dict[str, Any]:
    """Exact port of rolltainer edge_on_wheel/lone_points.py with exact mount yaw."""
    n_scans, n_beams = ranges.shape
    if n_scans < 5:
        return {"scans": 0}
    angles = TIM571_A0 + np.arange(n_beams) * TIM571_DA + mount[2]
    cos_a = np.cos(angles)
    sin_a = np.sin(angles)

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

    per = []
    rows = []
    for i in range(1, n_scans - 1):
        if mask_scans is not None and not mask_scans[i]:
            continue
        X = pts_list[i]
        b = beams_list[i]
        r = ranges[i]
        in_circle = (X[:, 0] ** 2 + X[:, 1] ** 2 < 1.02 ** 2) & ~((np.abs(X[:, 0]) < 0.68) & (np.abs(X[:, 1]) < 0.36))
        cnt = 0
        for j in np.flatnonzero(in_circle):
            p = X[j]
            if count_near(X, p) == 1 and count_near(pts_list[i - 1], p) == 0 and count_near(pts_list[i + 1], p) == 0:
                cnt += 1
                rows.append((int(b[j]), float(r[b[j]]), float(p[0]), float(p[1]), float(ranges[i - 1, b[j]])))
        per.append(cnt)

    per_arr = np.array(per, dtype=np.int32)
    on = per_arr > 0
    runs = []
    cur = 0
    for v in on:
        if v:
            cur += 1
        elif cur:
            runs.append(cur)
            cur = 0
    if cur:
        runs.append(cur)

    R = np.array(rows, dtype=np.float64) if rows else np.zeros((0, 5))
    top_beams: list[list[int]] = []
    if len(R):
        u_b, u_c = np.unique(R[:, 0].astype(int), return_counts=True)
        order = np.argsort(-u_c)[:8]
        top_beams = [[int(u_b[k]), int(u_c[k])] for k in order]
    return {
        "scans": int(len(per_arr)),
        "pct_with_1": round(100.0 * float((per_arr == 1).mean()), 3) if len(per_arr) else 0.0,
        "pct_with_2plus": round(100.0 * float((per_arr > 1).mean()), 3) if len(per_arr) else 0.0,
        "pct_any": round(100.0 * float((per_arr > 0).mean()), 3) if len(per_arr) else 0.0,
        "longest_run_scans": int(max(runs, default=0)),
        "total_lone_points": int(len(R)),
        "range_med_m": round(float(np.median(R[:, 1])), 3) if len(R) else None,
        "pct_under_0p25m": round(100.0 * float((R[:, 1] < 0.25).mean()), 1) if len(R) else 0.0,
        "prev_beam_range_med_m": round(float(np.median(R[:, 4])), 3) if len(R) else None,
        "top_beams": top_beams,
    }


def isolated_full_fov_count(ranges: np.ndarray, mask_scans: np.ndarray | None = None, r_max: float = 3.0, jump_m: float = 0.25) -> dict[str, Any]:
    """Full-FOV single-beam isolated spike count (r < r_max, both neighbors > r + jump_m) + per-beam run lengths."""
    n_scans, n_beams = ranges.shape
    if n_scans < 3:
        return {"scans": 0}
    per = []
    flag = np.zeros((n_scans, n_beams), dtype=bool)
    for k in range(n_scans):
        if mask_scans is not None and not mask_scans[k]:
            continue
        r = ranges[k]
        mid = r[1:-1]
        left = np.where(r[:-2] > 0.0, r[:-2], 1e3)
        right = np.where(r[2:] > 0.0, r[2:], 1e3)
        iso = (mid >= 0.05) & (mid < r_max) & (left > mid + jump_m) & (right > mid + jump_m)
        flag[k, 1:-1] = iso
        per.append(int(iso.sum()))
    # Per-beam run lengths over all scans (when mask is set, break runs across masked-out scans)
    runs: list[int] = []
    for b in range(1, n_beams - 1):
        c = 0
        for k in range(n_scans):
            if mask_scans is not None and not mask_scans[k]:
                if c > 0:
                    runs.append(c)
                    c = 0
                continue
            if flag[k, b]:
                c += 1
            elif c > 0:
                runs.append(c)
                c = 0
        if c > 0:
            runs.append(c)
    per_arr = np.array(per, dtype=np.int32)
    ra = np.array(runs, dtype=np.int32)
    return {
        "scans": int(len(per_arr)),
        "mean_per_scan": round(float(per_arr.mean()), 4) if len(per_arr) else 0.0,
        "pct_ge1": round(100.0 * float((per_arr >= 1).mean()), 2) if len(per_arr) else 0.0,
        "run_p50": round(float(np.percentile(ra, 50)), 1) if len(ra) else 0.0,
        "run_p90": round(float(np.percentile(ra, 90)), 1) if len(ra) else 0.0,
        "run_max": int(ra.max()) if len(ra) else 0,
    }


def analyze_edges_per_scan(
    ranges: np.ndarray,
    intensities: np.ndarray,
    still_mask: np.ndarray,
    *,
    jump_min_m: float = 0.25,
    max_near_m: float = 2.5,
    tol_surface_m: float = 0.06,
) -> dict[str, Any]:
    """Direct per-edge physics across sharp foreground->background depth edges.

    Finds every clean geometric edge where:
      - Near surface: >= 2 consecutive beams agreeing within tol_surface_m, r_near in [0.08, max_near_m].
      - Far surface: >= 2 consecutive beams agreeing within tol_surface_m (or dropout/far > r_near + jump_min_m),
        separated from the near edge by k in {0, 1, 2} intermediate transition beams.
    This lets us measure:
      (a) P(BETWEEN | edge), P(SHORT | edge) vs step size (r_far - r_near), r_near, and beam step st=1,2,
      (b) At-rest per-beam persistence: consecutive run lengths & fraction of scans active on one beam,
      (c) Range distribution: mix fraction f=(r - r_near)/(r_far - r_near) for BETWEEN, undershoot for SHORT.
    """
    n_scans, n_beams = ranges.shape

    # Collect per-edge events
    # Category counts by (state: still/move, step_bin, near_bin, st)
    edge_total = {"still": 0, "move": 0}
    edge_has_between = {"still": 0, "move": 0}
    edge_has_short = {"still": 0, "move": 0}
    edge_has_k1 = {"still": 0, "move": 0}
    edge_has_k2 = {"still": 0, "move": 0}

    # Step-size bins: [0.25,0.5), [0.5,1.0), [1.0,2.0), [2.0,4.0), [4.0, inf)
    step_bins = [(0.25, 0.50), (0.50, 1.00), (1.00, 2.00), (2.00, 4.00), (4.00, 30.0)]
    step_stats = {f"{a:.2f}-{b:.2f}": {"edges": 0, "between": 0, "short": 0} for a, b in step_bins}

    # Near-range bins: [0.08,0.6), [0.6,1.2), [1.2,2.5)
    near_bins = [(0.08, 0.60), (0.60, 1.20), (1.20, 2.50)]
    near_stats = {f"{a:.2f}-{b:.2f}": {"edges": 0, "between": 0, "short": 0, "k1": 0, "k2": 0} for a, b in near_bins}

    # u-offset bins (st=1 vs st=2, normalized by TiM571 half_spot(r_near))
    u_bins = [(0.0, 0.4), (0.4, 0.7), (0.7, 1.0), (1.0, 1.5), (1.5, 3.0)]
    u_stats = {f"{a:.1f}-{b:.1f}": {"beams": 0, "between": 0, "short": 0} for a, b in u_bins}

    between_fracs_still: list[float] = []
    between_fracs_move: list[float] = []
    between_int_ratio: list[float] = []
    short_undershoots_still: list[float] = []
    short_undershoots_move: list[float] = []
    short_int_ratio: list[float] = []

    # Track per-beam anomaly flags over scans for run-length analysis
    beam_between = np.zeros((n_scans, n_beams), dtype=bool)
    beam_short = np.zeros((n_scans, n_beams), dtype=bool)
    beam_near_edge = np.zeros((n_scans, n_beams), dtype=bool)
    beam_anom_range = np.full((n_scans, n_beams), np.nan, dtype=np.float64)

    for s in range(n_scans):
        r = ranges[s]
        inten = intensities[s]
        st_key = "still" if still_mask[s] else "move"

        # Scan for clean edges in both directions (dir_out = +1 and -1)
        for i in range(2, n_beams - 3):
            rn = r[i]
            if rn < 0.08 or rn > max_near_m:
                continue
            half_spot = TIM571_HALF_DIV_RAD + TIM571_HALF_APERTURE_M / max(rn, 0.05)

            for dir_out in (-1, 1):
                i_in = i - dir_out
                if abs(r[i_in] - rn) > tol_surface_m:
                    continue  # near side must be a >=2-beam surface

                # Check if beam i+dir_out is still on the same near surface -> not an edge
                j1 = i + dir_out
                if abs(r[j1] - rn) <= tol_surface_m:
                    continue

                # Find the far surface at k=0, 1, or 2 transition beams away (j_far = i + (k+1)*dir_out)
                # Far surface: >=2 consecutive beams agreeing within 0.12 m, AND rf >= rn + jump_min_m
                found_k = None
                rf = 0.0
                for k in (0, 1, 2):
                    jf = i + (k + 1) * dir_out
                    jf2 = jf + dir_out
                    if jf < 0 or jf >= n_beams or jf2 < 0 or jf2 >= n_beams:
                        break
                    r_f1 = r[jf]
                    r_f2 = r[jf2]
                    if r_f1 >= rn + jump_min_m and r_f2 >= rn + jump_min_m and abs(r_f1 - r_f2) <= 0.12:
                        # Check that all k transition beams are NOT on the near surface and NOT on the far surface
                        valid_trans = True
                        for m in range(1, k + 1):
                            rm = r[i + m * dir_out]
                            if rm <= 0.0:
                                # dropout inside transition -> allow as non-surface, skip
                                continue
                            if abs(rm - rn) <= tol_surface_m or abs(rm - r_f1) <= 0.08:
                                valid_trans = False
                                break
                        if valid_trans:
                            found_k = k
                            rf = r_f1
                            break

                if found_k is None:
                    continue

                delta_r = rf - rn
                edge_total[st_key] += 1

                # Classify transition beams (m = 1..found_k)
                has_btw = False
                has_sht = False
                for m in range(1, found_k + 1):
                    jb = i + m * dir_out
                    rm = r[jb]
                    if rm <= 0.0:
                        continue
                    beam_near_edge[s, jb] = True
                    if rm < rn - tol_surface_m:
                        has_sht = True
                        beam_short[s, jb] = True
                        beam_anom_range[s, jb] = rm
                        dr_sh = rn - rm
                        if st_key == "still":
                            short_undershoots_still.append(dr_sh)
                        else:
                            short_undershoots_move.append(dr_sh)
                        if inten[i] > 1.0 and inten[jb] > 0.0:
                            short_int_ratio.append(float(inten[jb] / inten[i]))
                    elif rn + tol_surface_m < rm < rf - 0.08:
                        has_btw = True
                        beam_between[s, jb] = True
                        beam_anom_range[s, jb] = rm
                        frac = (rm - rn) / delta_r
                        if st_key == "still":
                            between_fracs_still.append(frac)
                        else:
                            between_fracs_move.append(frac)
                        if inten[i] > 1.0 and inten[jb] > 0.0:
                            between_int_ratio.append(float(inten[jb] / inten[i]))

                # Also mark j1 as an edge-adjacent beam even when k==0 (clean jump, 0 anomalous beams)
                beam_near_edge[s, j1] = True

                if has_btw:
                    edge_has_between[st_key] += 1
                if has_sht:
                    edge_has_short[st_key] += 1
                if found_k == 1 and (has_btw or has_sht):
                    edge_has_k1[st_key] += 1
                if found_k == 2 and (has_btw or has_sht):
                    edge_has_k2[st_key] += 1

                # Bin by step size delta_r
                for a, b in step_bins:
                    if a <= delta_r < b:
                        sb = step_stats[f"{a:.2f}-{b:.2f}"]
                        sb["edges"] += 1
                        sb["between"] += int(has_btw)
                        sb["short"] += int(has_sht)
                        break

                # Bin by r_near
                for a, b in near_bins:
                    if a <= rn < b:
                        nb = near_stats[f"{a:.2f}-{b:.2f}"]
                        nb["edges"] += 1
                        nb["between"] += int(has_btw)
                        nb["short"] += int(has_sht)
                        nb["k1"] += int(found_k == 1 and (has_btw or has_sht))
                        nb["k2"] += int(found_k == 2 and (has_btw or has_sht))
                        break

                # Bin by normalized spot offset u for st=1, 2
                for st in (1, 2):
                    u = (st * TIM571_DA) / half_spot
                    jb = i + st * dir_out
                    if jb < 0 or jb >= n_beams:
                        continue
                    for a, b in u_bins:
                        if a <= u < b:
                            ub = u_stats[f"{a:.1f}-{b:.1f}"]
                            ub["beams"] += 1
                            if st <= found_k:
                                rm = r[jb]
                                if rm > 0.0 and rm < rn - tol_surface_m:
                                    ub["short"] += 1
                                elif rm > rn + tol_surface_m and rm < rf - 0.08:
                                    ub["between"] += 1
                            break

    # Compute at-rest contiguous stretches (>= 20 scans = 1.3 s) for question (b):
    # per-beam firing fraction, run lengths, and within-run range scatter
    stretches: list[tuple[int, int]] = []
    start = None
    for s in range(n_scans):
        if still_mask[s]:
            if start is None:
                start = s
        else:
            if start is not None and s - start >= 20:
                stretches.append((start, s))
            start = None
    if start is not None and n_scans - start >= 20:
        stretches.append((start, n_scans))

    def _run_stats(flag_mat: np.ndarray) -> dict[str, Any]:
        runs: list[int] = []
        beam_duty_cycles: list[float] = []
        within_run_stds: list[float] = []
        beams_active_at_edge = 0
        beams_total_at_edge = 0
        for s0, s1 in stretches:
            sub_f = flag_mat[s0:s1]
            sub_e = beam_near_edge[s0:s1]
            sub_r = beam_anom_range[s0:s1]
            L = s1 - s0
            for b in range(n_beams):
                edge_frac = float(sub_e[:, b].mean())
                if edge_frac < 0.5:
                    continue
                beams_total_at_edge += 1
                col = sub_f[:, b]
                cnt = int(col.sum())
                if cnt == 0:
                    continue
                beams_active_at_edge += 1
                beam_duty_cycles.append(cnt / L)
                # Extract consecutive runs
                c = 0
                r_start = 0
                for idx in range(L):
                    if col[idx]:
                        if c == 0:
                            r_start = idx
                        c += 1
                    elif c > 0:
                        runs.append(c)
                        if c >= 3:
                            vals = sub_r[r_start:idx, b]
                            vals = vals[np.isfinite(vals)]
                            if len(vals) >= 3:
                                within_run_stds.append(float(np.std(vals)))
                        c = 0
                if c > 0:
                    runs.append(c)
                    if c >= 3:
                        vals = sub_r[r_start:L, b]
                        vals = vals[np.isfinite(vals)]
                        if len(vals) >= 3:
                            within_run_stds.append(float(np.std(vals)))

        ra = np.array(runs, dtype=np.int32)
        dc = np.array(beam_duty_cycles, dtype=np.float64)
        ws = np.array(within_run_stds, dtype=np.float64)
        # Also extract runs strictly from flickering beams (duty < 0.90) to separate stochastic flicker from static beams
        flick_runs: list[int] = []
        for s0, s1 in stretches:
            sub_f = flag_mat[s0:s1]
            sub_e = beam_near_edge[s0:s1]
            L = s1 - s0
            for b in range(n_beams):
                if float(sub_e[:, b].mean()) < 0.5:
                    continue
                col = sub_f[:, b]
                dcy = float(col.mean())
                if 0.0 < dcy < 0.90:
                    c = 0
                    for idx in range(L):
                        if col[idx]:
                            c += 1
                        elif c > 0:
                            flick_runs.append(c)
                            c = 0
                    if c > 0:
                        flick_runs.append(c)
        fra = np.array(flick_runs, dtype=np.int32)
        return {
            "stretches_ge20": len(stretches),
            "edge_beam_stretches": beams_total_at_edge,
            "active_edge_beam_stretches": beams_active_at_edge,
            "n_runs": int(len(ra)),
            "run_mean": round(float(ra.mean()), 2) if len(ra) else 0.0,
            "run_p50": round(float(np.percentile(ra, 50)), 1) if len(ra) else 0.0,
            "run_p90": round(float(np.percentile(ra, 90)), 1) if len(ra) else 0.0,
            "run_p95": round(float(np.percentile(ra, 95)), 1) if len(ra) else 0.0,
            "run_max": int(ra.max()) if len(ra) else 0,
            "run_pct_le1": round(100.0 * float((ra <= 1).mean()), 1) if len(ra) else 0.0,
            "run_pct_le5": round(100.0 * float((ra <= 5).mean()), 1) if len(ra) else 0.0,
            "run_pct_gt10": round(100.0 * float((ra > 10).mean()), 1) if len(ra) else 0.0,
            "flicker_n_runs": int(len(fra)),
            "flicker_run_mean": round(float(fra.mean()), 2) if len(fra) else 0.0,
            "flicker_run_p50": round(float(np.percentile(fra, 50)), 1) if len(fra) else 0.0,
            "flicker_run_p90": round(float(np.percentile(fra, 90)), 1) if len(fra) else 0.0,
            "flicker_run_max": int(fra.max()) if len(fra) else 0,
            "duty_cycle_p50": round(float(np.percentile(dc, 50)), 3) if len(dc) else 0.0,
            "duty_cycle_p90": round(float(np.percentile(dc, 90)), 3) if len(dc) else 0.0,
            "duty_pct_lt_0p2": round(100.0 * float((dc < 0.2).mean()), 1) if len(dc) else 0.0,
            "duty_pct_0p2_0p8": round(100.0 * float(((dc >= 0.2) & (dc < 0.8)).mean()), 1) if len(dc) else 0.0,
            "duty_pct_ge_0p8": round(100.0 * float((dc >= 0.8).mean()), 1) if len(dc) else 0.0,
            "duty_pct_ge_0p95": round(100.0 * float((dc >= 0.95).mean()), 1) if len(dc) else 0.0,
            "within_run_range_std_p50_mm": round(1000.0 * float(np.median(ws)), 1) if len(ws) else None,
            "within_run_range_std_p90_mm": round(1000.0 * float(np.percentile(ws, 90)), 1) if len(ws) else None,
        }

    def _dist(vals: list[float]) -> dict[str, Any]:
        if not vals:
            return {"n": 0}
        a = np.array(vals, dtype=np.float64)
        return {
            "n": int(len(a)),
            "p10": round(float(np.percentile(a, 10)), 3),
            "p25": round(float(np.percentile(a, 25)), 3),
            "p50": round(float(np.percentile(a, 50)), 3),
            "p75": round(float(np.percentile(a, 75)), 3),
            "p90": round(float(np.percentile(a, 90)), 3),
            "mean": round(float(a.mean()), 3),
        }

    def _rates(k: str) -> dict[str, Any]:
        n = max(1, edge_total[k])
        return {
            "edges": edge_total[k],
            "pct_between": round(100.0 * edge_has_between[k] / n, 2),
            "pct_short": round(100.0 * edge_has_short[k] / n, 2),
            "pct_k1_anom": round(100.0 * edge_has_k1[k] / n, 2),
            "pct_k2_anom": round(100.0 * edge_has_k2[k] / n, 2),
        }

    for d in (step_stats, near_stats):
        for v in d.values():
            n = max(1, v["edges"])
            v["pct_between"] = round(100.0 * v["between"] / n, 2)
            v["pct_short"] = round(100.0 * v["short"] / n, 2)
    for v in u_stats.values():
        n = max(1, v["beams"])
        v["pct_between"] = round(100.0 * v["between"] / n, 2)
        v["pct_short"] = round(100.0 * v["short"] / n, 2)

    return {
        "still_scans": int(still_mask.sum()),
        "move_scans": int((~still_mask).sum()),
        "rates_still": _rates("still"),
        "rates_move": _rates("move"),
        "by_step_m": step_stats,
        "by_near_m": near_stats,
        "by_u": u_stats,
        "between_frac_still": _dist(between_fracs_still),
        "between_frac_move": _dist(between_fracs_move),
        "between_int_ratio": _dist(between_int_ratio),
        "short_undershoot_m_still": _dist(short_undershoots_still),
        "short_undershoot_m_move": _dist(short_undershoots_move),
        "short_int_ratio": _dist(short_int_ratio),
        "rest_runs_between": _run_stats(beam_between),
        "rest_runs_short": _run_stats(beam_short),
        "rest_runs_any": _run_stats(beam_between | beam_short),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out-json", type=Path, required=True)
    ap.add_argument("--rec-root", type=Path, default=REC_ROOT)
    ap.add_argument("--sim-root", type=Path, default=SIM_EDGE_LAW_ROOT)
    args = ap.parse_args()

    out: dict[str, Any] = {"real_fit_1218": {}, "real_check_1224": {}, "real_ctrl": {}, "sim_f11": {}}

    for group_key, rec_map in (
        ("real_fit_1218", FIT_RECS_1218),
        ("real_check_1224", CHECK_RECS_1224),
        ("real_ctrl", CTRL_RECS),
    ):
        for label, folder in rec_map.items():
            rec_dir = args.rec_root / folder
            if not rec_dir.is_dir():
                continue
            out[group_key][label] = {}
            for lid in (0, 1):
                _, ranges, inten, mount = load_adsr_lidar(rec_dir, lid)
                still = classify_stationary_from_scans(ranges)
                lp_all = lone_points_common(ranges, mount)
                lp_still = lone_points_common(ranges, mount, still)
                lp_move = lone_points_common(ranges, mount, ~still)
                iso_all = isolated_full_fov_count(ranges)
                iso_still = isolated_full_fov_count(ranges, still)
                iso_move = isolated_full_fov_count(ranges, ~still)
                edge = analyze_edges_per_scan(ranges, inten, still)
                out[group_key][label][f"lidar_{lid}"] = {
                    "scans": int(len(ranges)),
                    "mount": [round(x, 4) for x in mount],
                    "lone_all": lp_all,
                    "lone_still": lp_still,
                    "lone_move": lp_move,
                    "iso_full_fov_all": iso_all,
                    "iso_full_fov_still": iso_still,
                    "iso_full_fov_move": iso_move,
                    "edges": edge,
                }
                print(
                    f"[{group_key}] {label:24s} L{lid} scans={len(ranges):5d} (still={int(still.sum()):4d}) | "
                    f"lone_all={lp_all['pct_any']:5.2f}% (run={lp_all['longest_run_scans']:2d}) | "
                    f"edge_still btw={edge['rates_still']['pct_between']:5.1f}% sht={edge['rates_still']['pct_short']:4.1f}% "
                    f"(btw_run p50/p90/max={edge['rest_runs_between']['run_p50']}/{edge['rest_runs_between']['run_p90']}/{edge['rest_runs_between']['run_max']}, "
                    f"sht_run max={edge['rest_runs_short']['run_max']}) | "
                    f"edge_move btw={edge['rates_move']['pct_between']:5.1f}% sht={edge['rates_move']['pct_short']:4.1f}%",
                    flush=True,
                )

    for sc in SIM_SCENES:
        sc_dir = args.sim_root / f"scans_{sc}"
        if not sc_dir.is_dir():
            continue
        out["sim_f11"][sc] = {}
        for lid in (0, 1):
            ranges, inten, mount = load_sim_scans(sc_dir, lid)
            still = classify_stationary_from_scans(ranges)
            lp_all = lone_points_common(ranges, mount)
            iso_all = isolated_full_fov_count(ranges)
            edge = analyze_edges_per_scan(ranges, inten, still)
            out["sim_f11"][sc][f"lidar_{lid}"] = {
                "scans": int(len(ranges)),
                "mount": [round(x, 4) for x in mount],
                "lone_all": lp_all,
                "iso_full_fov_all": iso_all,
                "edges": edge,
            }
            print(
                f"[sim_f11] {sc:24s} L{lid} scans={len(ranges):5d} (still={int(still.sum()):4d}) | "
                f"lone_all={lp_all['pct_any']:5.2f}% (run={lp_all['longest_run_scans']:2d}) | "
                f"edge_still btw={edge['rates_still']['pct_between']:5.1f}% sht={edge['rates_still']['pct_short']:4.1f}% "
                f"(btw_run p50/p90/max={edge['rest_runs_between']['run_p50']}/{edge['rest_runs_between']['run_p90']}/{edge['rest_runs_between']['run_max']}, "
                f"sht_run max={edge['rest_runs_short']['run_max']})",
                flush=True,
            )

    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    print(f"WROTE {args.out_json}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
