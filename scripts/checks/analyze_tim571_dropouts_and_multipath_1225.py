#!/usr/bin/env python3
"""Measure SICK TiM571 empty returns (dropouts), behind-surface multipath spikes,
and carried-wheel interior slits (beam 93) on real 12-18 (FIT), real 12-24 (HOLDOUT),
and current simulator drives (7559474).

Read-only on all sensor recordings and simulator logs.
"""

from __future__ import annotations

import argparse
import collections
import glob
import json
import math
import os
import struct
import sys
from pathlib import Path
from typing import Any

import numpy as np

from analyze_tim571_edge_spot_1225 import (
    CHECK_RECS_1224,
    FIT_RECS_1218,
    REC_ROOT,
    SIM_EDGE_LAW_ROOT,
    TIM571_A0,
    TIM571_DA,
    classify_stationary_from_scans,
    load_adsr_lidar,
)

RANGE_BINS = [
    ("0.05-1.0", 0.05, 1.0),
    ("1.0-2.0", 1.0, 2.0),
    ("2.0-4.0", 2.0, 4.0),
    ("4.0-8.0", 4.0, 8.0),
    ("8.0-15.0", 8.0, 15.0),
    ("15.0-25.0", 15.0, 25.0),
]

ANGLE_BINS = [
    ("tan<1 (<45d)", 0.0, 1.0),
    ("1-2 (45-63d)", 1.0, 2.0),
    ("2-4 (63-76d)", 2.0, 4.0),
    ("4-8 (76-83d)", 4.0, 8.0),
    (">8 (>83d)", 8.0, 1e9),
]

INT_BINS = [
    ("<3000", 0.0, 3000.0),
    ("3000-6000", 3000.0, 6000.0),
    ("6000-9000", 6000.0, 9000.0),
    ("9000-13000", 9000.0, 13000.0),
    (">13000", 13000.0, 1e9),
]

COARSE_R_BINS = [
    ("<2m", 0.05, 2.0),
    ("2-6m", 2.0, 6.0),
    ("6-15m", 6.0, 15.0),
    ("15-25m", 15.0, 25.0),
]

ROLLTAINER_ROOT = Path(
    os.environ.get(
        "GAZEBO_SIM_ROLLTAINER_SCRATCH_DIR",
        str(Path(__file__).resolve().parents[3] / "orca_work" / "scratch" / "lead" / "sublead_rolltainer"),
    )
)


def rbin_name(val: float, bins: list[tuple[str, float, float]]) -> str | None:
    for name, lo, hi in bins:
        if lo <= val < hi:
            return name
    return None


def analyze_dropouts_and_multipath_dataset(
    name: str,
    scans_by_lidar: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray]],
    step: int = 1,
) -> dict[str, Any]:
    """Core measurement on one dataset (both lidars pooled + per-lidar summary)."""
    # Per-range smooth empty stats
    r_valid = collections.Counter()
    r_empty = collections.Counter()
    r_runs: dict[str, collections.Counter] = {k: collections.Counter() for k, _, _ in RANGE_BINS}

    # Range x Angle smooth stats
    ra_valid = collections.Counter()
    ra_empty = collections.Counter()
    a_valid = collections.Counter()
    a_empty = collections.Counter()

    # Range x Intensity smooth stats
    ri_valid = collections.Counter()
    ri_empty = collections.Counter()
    i_valid = collections.Counter()
    i_empty = collections.Counter()

    # Category breakdown ("what is hit")
    cat_runs: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
    cat_empty = collections.Counter()
    cat_valid = collections.Counter()

    # Overall active-beam run lengths (excluding permanent >98% empty blind beams)
    all_runs = collections.Counter()
    total_active_beams = 0
    total_empty_beams = 0
    total_scans = 0
    perm_blind_beams: dict[int, list[int]] = {}

    # Temporal duty at rest for empty beams
    rest_duty_hist = collections.Counter()  # "<10%", "10-50%", "50-90%", ">90%"

    # Multipath behind-surface (both neighbors agree within 0.08 m)
    mp_total = collections.Counter()
    mp_02_06 = collections.Counter()
    mp_06_26 = collections.Counter()
    mp_06_26_stoch = collections.Counter()
    mp_06_26_persist = collections.Counter()
    mp_gt_26 = collections.Counter()
    mp_gt_26_stoch = collections.Counter()
    mp_gt_26_persist = collections.Counter()

    per_lidar_summary: dict[str, Any] = {}

    for lid, (ts, ranges, inten) in sorted(scans_by_lidar.items()):
        if len(ranges) == 0:
            continue
        R = ranges[::step]
        I = inten[::step] if len(inten) == len(ranges) else np.zeros_like(R)
        n_scans, n_beams = R.shape
        total_scans += n_scans

        # Identify permanently blind beams (>98% empty across whole dataset)
        empty_frac_per_beam = (R <= 0.05).mean(axis=0)
        blind = empty_frac_per_beam > 0.98
        perm_blind_beams[lid] = [int(b) for b in np.flatnonzero(blind)]
        active_mask = ~blind

        lid_active = int(active_mask.sum()) * n_scans
        lid_empty = int(((R <= 0.05) & active_mask[None, :]).sum())
        total_active_beams += lid_active
        total_empty_beams += lid_empty
        per_lidar_summary[f"lidar_{lid}"] = {
            "scans": n_scans,
            "perm_blind_count": len(perm_blind_beams[lid]),
            "active_empty_pct": round(100.0 * lid_empty / max(1, lid_active), 4),
        }

        # Vectorized valid-beam stats (interior active beams with valid neighbors for angle)
        valid = (R > 0.05) & active_mask[None, :]
        # Range counts on valid beams
        for bname, lo, hi in RANGE_BINS:
            m = valid & (R >= lo) & (R < hi)
            r_valid[bname] += int(m.sum())

        # Smooth valid beams for angle & intensity & category
        v_prev = valid[:, :-2]
        v_mid = valid[:, 1:-1]
        v_next = valid[:, 2:]
        r_prev = R[:, :-2]
        r_mid = R[:, 1:-1]
        r_next = R[:, 2:]
        i_mid = I[:, 1:-1]

        smooth_v = v_prev & v_mid & v_next & (np.abs(r_next - r_prev) < 0.25)
        tan_v = np.abs(r_next - r_prev) / np.maximum(2.0 * r_mid * TIM571_DA, 1e-4)

        for aname, alo, ahi in ANGLE_BINS:
            ma = smooth_v & (tan_v >= alo) & (tan_v < ahi)
            a_valid[aname] += int(ma.sum())
            for crname, rlo, rhi in COARSE_R_BINS:
                ra_valid[(crname, aname)] += int((ma & (r_mid >= rlo) & (r_mid < rhi)).sum())

        if np.any(I > 0):
            for iname, ilo, ihi in INT_BINS:
                mi = smooth_v & (i_mid >= ilo) & (i_mid < ihi)
                i_valid[iname] += int(mi.sum())
                for crname, rlo, rhi in COARSE_R_BINS:
                    ri_valid[(crname, iname)] += int((mi & (r_mid >= rlo) & (r_mid < rhi)).sum())

        # Categories for valid beams
        cat_valid["smooth_near_<2.5m"] += int((smooth_v & (r_mid < 2.5)).sum())
        cat_valid["smooth_wall_2.5-8m"] += int((smooth_v & (r_mid >= 2.5) & (r_mid < 8.0)).sum())
        cat_valid["smooth_wall_8-15m"] += int((smooth_v & (r_mid >= 8.0) & (r_mid < 15.0)).sum())
        cat_valid["smooth_wall_>15m"] += int((smooth_v & (r_mid >= 15.0)).sum())

        # Multipath behind-surface check: both neighbors valid and agree within 0.08 m
        nb_agree = v_prev & v_next & (np.abs(r_prev - r_next) <= 0.08)
        r_surf = 0.5 * (r_prev + r_next)
        delta = r_mid - r_surf
        is_hit = v_mid & nb_agree

        # Check temporal persistence (same beam also behind > 0.40 m in scan k-1 or k+1)
        behind_06_26 = is_hit & (delta >= 0.60) & (delta <= 2.60)
        behind_gt_26 = is_hit & (delta > 2.60)
        behind_02_06 = is_hit & (delta >= 0.20) & (delta < 0.60)

        any_behind = is_hit & (delta >= 0.40)
        persist_mask = np.zeros_like(any_behind)
        if n_scans >= 3:
            persist_mask[1:-1] = any_behind[:-2] | any_behind[2:]
            persist_mask[0] = any_behind[1]
            persist_mask[-1] = any_behind[-2]

        for bname, lo, hi in RANGE_BINS:
            rb = (r_surf >= lo) & (r_surf < hi)
            mp_total[bname] += int((nb_agree & rb).sum())
            mp_02_06[bname] += int((behind_02_06 & rb).sum())
            b06 = behind_06_26 & rb
            mp_06_26[bname] += int(b06.sum())
            mp_06_26_persist[bname] += int((b06 & persist_mask).sum())
            mp_06_26_stoch[bname] += int((b06 & ~persist_mask).sum())
            bgt = behind_gt_26 & rb
            mp_gt_26[bname] += int(bgt.sum())
            mp_gt_26_persist[bname] += int((bgt & persist_mask).sum())
            mp_gt_26_stoch[bname] += int((bgt & ~persist_mask).sum())

        # Empty-run scan pass (skip permanently blind beams)
        has_int = bool(np.any(I > 0))
        for s in range(n_scans):
            r = R[s]
            iv = I[s]
            empty_idx = np.flatnonzero((r <= 0.05) & active_mask)
            if len(empty_idx) == 0:
                continue
            # Split into contiguous runs
            splits = np.flatnonzero(np.diff(empty_idx) > 1) + 1
            starts = np.concatenate(([0], splits))
            ends = np.concatenate((splits, [len(empty_idx)]))
            for st_i, en_i in zip(starts, ends):
                a = int(empty_idx[st_i])
                b = int(empty_idx[en_i - 1])
                L = b - a + 1
                lk = str(L) if L <= 4 else ("5-9" if L <= 9 else "10+")
                all_runs[lk] += 1

                r_l = float(r[a - 1]) if a > 0 and active_mask[a - 1] and r[a - 1] > 0.05 else 0.0
                r_r = float(r[b + 1]) if b + 1 < n_beams and active_mask[b + 1] and r[b + 1] > 0.05 else 0.0

                if r_l <= 0.0 or r_r <= 0.0:
                    cat_empty["unbounded_scan_edge_or_blind"] += L
                    cat_runs["unbounded_scan_edge_or_blind"][lk] += 1
                    continue

                diff_lr = abs(r_r - r_l)
                r_min = min(r_l, r_r)
                r_max = max(r_l, r_r)
                r_est = 0.5 * (r_l + r_r)

                if L >= 10 or r_max >= 15.0:
                    cat_empty["far_or_open_oor_L>=10_or_r>=15m"] += L
                    cat_runs["far_or_open_oor_L>=10_or_r>=15m"][lk] += 1
                    if diff_lr < 0.25:
                        bn = rbin_name(r_est, RANGE_BINS)
                        if bn:
                            r_empty[bn] += L
                            r_runs[bn][lk] += 1
                    continue

                if diff_lr >= 0.25:
                    cname = "depth_edge_near_<2.5m" if r_min < 2.5 else "depth_edge_far_>=2.5m"
                    cat_empty[cname] += L
                    cat_runs[cname][lk] += 1
                    continue

                # Smooth bounded run!
                bn = rbin_name(r_est, RANGE_BINS)
                if bn:
                    r_empty[bn] += L
                    r_runs[bn][lk] += 1

                if r_est < 2.5:
                    cat_empty["smooth_near_<2.5m"] += L
                    cat_runs["smooth_near_<2.5m"][lk] += 1
                elif r_est < 8.0:
                    cat_empty["smooth_wall_2.5-8m"] += L
                    cat_runs["smooth_wall_2.5-8m"][lk] += 1
                elif r_est < 15.0:
                    cat_empty["smooth_wall_8-15m"] += L
                    cat_runs["smooth_wall_8-15m"][lk] += 1
                else:
                    cat_empty["smooth_wall_>15m"] += L
                    cat_runs["smooth_wall_>15m"][lk] += 1

                tan_est = diff_lr / max((L + 1) * r_est * TIM571_DA, 1e-4)
                an = rbin_name(tan_est, ANGLE_BINS)
                crn = rbin_name(r_est, COARSE_R_BINS)
                if an:
                    a_empty[an] += L
                    if crn:
                        ra_empty[(crn, an)] += L

                if has_int:
                    i_est = 0.5 * (float(iv[a - 1]) + float(iv[b + 1]))
                    inm = rbin_name(i_est, INT_BINS)
                    if inm:
                        i_empty[inm] += L
                        if crn:
                            ri_empty[(crn, inm)] += L

        # Stationary temporal duty cycle of empty beams
        still = classify_stationary_from_scans(R)
        st = None
        for s in range(n_scans):
            if still[s]:
                if st is None:
                    st = s
            else:
                if st is not None and s - st >= 30:
                    sub = (R[st:s] <= 0.05) & active_mask[None, :]
                    duty = sub.mean(axis=0)
                    for d in duty[duty > 0]:
                        if d < 0.10:
                            rest_duty_hist["<10%_flicker"] += 1
                        elif d < 0.50:
                            rest_duty_hist["10-50%_intermittent"] += 1
                        elif d < 0.90:
                            rest_duty_hist["50-90%_mostly_empty"] += 1
                        else:
                            rest_duty_hist[">90%_static_empty"] += 1
                st = None
        if st is not None and n_scans - st >= 30:
            sub = (R[st:n_scans] <= 0.05) & active_mask[None, :]
            duty = sub.mean(axis=0)
            for d in duty[duty > 0]:
                if d < 0.10:
                    rest_duty_hist["<10%_flicker"] += 1
                elif d < 0.50:
                    rest_duty_hist["10-50%_intermittent"] += 1
                elif d < 0.90:
                    rest_duty_hist["50-90%_mostly_empty"] += 1
                else:
                    rest_duty_hist[">90%_static_empty"] += 1

    # Format output tables
    range_table = {}
    for bname, _, _ in RANGE_BINS:
        v = r_valid[bname]
        e = r_empty[bname]
        tot = v + e
        runs = r_runs[bname]
        n_runs = sum(runs.values())
        range_table[bname] = {
            "valid": v,
            "empty": e,
            "empty_pct": round(100.0 * e / max(1, tot), 4),
            "runs": n_runs,
            "run_start_pct": round(100.0 * n_runs / max(1, v + n_runs), 4),
            "len_1": runs["1"],
            "len_2": runs["2"],
            "len_3": runs["3"],
            "len_4": runs["4"],
            "len_5_9": runs["5-9"],
            "len_10p": runs["10+"],
        }

    angle_table = {}
    for aname, _, _ in ANGLE_BINS:
        v = a_valid[aname]
        e = a_empty[aname]
        angle_table[aname] = {
            "valid": v,
            "empty": e,
            "empty_pct": round(100.0 * e / max(1, v + e), 4),
        }

    range_x_angle = {}
    for crname, _, _ in COARSE_R_BINS:
        range_x_angle[crname] = {}
        for aname, _, _ in ANGLE_BINS:
            v = ra_valid[(crname, aname)]
            e = ra_empty[(crname, aname)]
            range_x_angle[crname][aname] = {
                "valid": v,
                "empty": e,
                "empty_pct": round(100.0 * e / max(1, v + e), 4),
            }

    intensity_table = {}
    for iname, _, _ in INT_BINS:
        v = i_valid[iname]
        e = i_empty[iname]
        intensity_table[iname] = {
            "valid": v,
            "empty": e,
            "empty_pct": round(100.0 * e / max(1, v + e), 4),
        }

    range_x_intensity = {}
    for crname, _, _ in COARSE_R_BINS:
        range_x_intensity[crname] = {}
        for iname, _, _ in INT_BINS:
            v = ri_valid[(crname, iname)]
            e = ri_empty[(crname, iname)]
            range_x_intensity[crname][iname] = {
                "valid": v,
                "empty": e,
                "empty_pct": round(100.0 * e / max(1, v + e), 4),
            }

    cat_table = {}
    for k in sorted(set(cat_empty.keys()) | set(cat_valid.keys())):
        v = cat_valid[k]
        e = cat_empty[k]
        runs = cat_runs[k]
        cat_table[k] = {
            "valid": v,
            "empty": e,
            "empty_pct": round(100.0 * e / max(1, v + e), 4) if v > 0 else None,
            "runs": sum(runs.values()),
            "len_1": runs["1"],
            "len_2": runs["2"],
            "len_3": runs["3"],
            "len_4": runs["4"],
            "len_5_9": runs["5-9"],
            "len_10p": runs["10+"],
        }

    multipath_table = {}
    for bname, _, _ in RANGE_BINS:
        tot = mp_total[bname]
        multipath_table[bname] = {
            "eligible_beams": tot,
            "behind_02_06": mp_02_06[bname],
            "behind_02_06_pct": round(100.0 * mp_02_06[bname] / max(1, tot), 5),
            "behind_06_26": mp_06_26[bname],
            "behind_06_26_pct": round(100.0 * mp_06_26[bname] / max(1, tot), 5),
            "behind_06_26_stoch": mp_06_26_stoch[bname],
            "behind_06_26_stoch_pct": round(100.0 * mp_06_26_stoch[bname] / max(1, tot), 5),
            "behind_06_26_persist": mp_06_26_persist[bname],
            "behind_gt_26": mp_gt_26[bname],
            "behind_gt_26_pct": round(100.0 * mp_gt_26[bname] / max(1, tot), 5),
            "behind_gt_26_stoch": mp_gt_26_stoch[bname],
            "behind_gt_26_persist": mp_gt_26_persist[bname],
        }

    return {
        "name": name,
        "scans_total": total_scans,
        "active_beams": total_active_beams,
        "empty_beams": total_empty_beams,
        "active_empty_pct": round(100.0 * total_empty_beams / max(1, total_active_beams), 4),
        "perm_blind_beams": perm_blind_beams,
        "per_lidar": per_lidar_summary,
        "all_runs": dict(all_runs),
        "by_range_smooth": range_table,
        "by_angle_smooth": angle_table,
        "by_range_x_angle": range_x_angle,
        "by_intensity_smooth": intensity_table,
        "by_range_x_intensity": range_x_intensity,
        "by_category": cat_table,
        "rest_empty_duty": dict(rest_duty_hist),
        "multipath_behind": multipath_table,
    }


def load_sim_stand_drive(drive_name: str, sim_edge_root: Path = SIM_EDGE_LAW_ROOT) -> dict[int, tuple[np.ndarray, np.ndarray, np.ndarray]]:
    rec_dirs = glob.glob(str(sim_edge_root / "stand" / "rec" / drive_name / "*"))
    if not rec_dirs:
        return {}
    rec_dir = Path(rec_dirs[0])
    out = {}
    for lid in (0, 1):
        ts, r, inten, _ = load_adsr_lidar(rec_dir, lid)
        out[lid] = (ts, r, inten)
    return out


def audit_beam93_and_wheel_slits(sim_edge_root: Path = SIM_EDGE_LAW_ROOT, true_poses_path: Path | None = None) -> dict[str, Any]:
    """Audit carried-wheel interior slits across all 13 saved sim drives + analytic caster SDF raycast."""
    drives = ["s9", "s10", "s11", "s12", "s13", "s15", "s16", "s17", "s18", "s19", "s20", "z1", "z2"]
    beam_hits_between = collections.Counter()  # (lidar, beam) -> count where both sides are wheel <1.1m and beam >1.15m
    beam_hits_far = collections.Counter()      # (lidar, beam) -> count where both sides are wheel <1.1m and beam >3.0m
    beam_hits_zero = collections.Counter()     # (lidar, beam) -> count where both sides are wheel <1.1m and beam == 0
    beam_drives_between: dict[tuple[int, int], set[str]] = collections.defaultdict(set)
    beam_drives_far: dict[tuple[int, int], set[str]] = collections.defaultdict(set)
    total_scans_checked = 0

    for dn in drives:
        data = load_sim_stand_drive(dn, sim_edge_root)
        for lid, (ts, R, _) in data.items():
            if len(R) == 0:
                continue
            total_scans_checked += len(R)
            # Inside carried wheel: both b-2..b-1 and b+1..b+2 have hits in [0.35, 1.10] m
            # Check single-beam and 2-beam slits inside a wheel arc
            # Fast check for 1-beam interior spike/hole where r[b-1] and r[b+1] are within 0.10m and in [0.35, 1.08]
            rL = R[:, :-2]
            rM = R[:, 1:-1]
            rR = R[:, 2:]
            wheel_nb = (rL >= 0.35) & (rL <= 1.08) & (rR >= 0.35) & (rR <= 1.08) & (np.abs(rL - rR) <= 0.12)
            r_w = 0.5 * (rL + rR)

            m_far = wheel_nb & (rM > 3.0)
            m_bet = wheel_nb & (rM > r_w + 0.25) & (rM <= 3.0)
            m_zer = wheel_nb & (rM <= 0.05)

            for b_off in np.flatnonzero(m_far.any(axis=0)):
                cnt = int(m_far[:, b_off].sum())
                b = int(b_off + 1)
                beam_hits_far[(lid, b)] += cnt
                beam_drives_far[(lid, b)].add(dn)
            for b_off in np.flatnonzero(m_bet.any(axis=0)):
                cnt = int(m_bet[:, b_off].sum())
                b = int(b_off + 1)
                beam_hits_between[(lid, b)] += cnt
                beam_drives_between[(lid, b)].add(dn)
            for b_off in np.flatnonzero(m_zer.any(axis=0)):
                cnt = int(m_zer[:, b_off].sum())
                b = int(b_off + 1)
                beam_hits_zero[(lid, b)] += cnt

    # Analytic 2D raycast at z_lidar = 0.120 m through rolltainer_real_rack.sdf caster colliders
    # Check actual lifted rack z from s10 true_poses.jsonl if available
    lift_z_m = 0.070
    tp_path = true_poses_path or (ROLLTAINER_ROOT / "finish_gate/gz/run/logs/FG_EDGE2_RM3s10/F11-RM-3/true_poses.jsonl")
    if tp_path.exists():
        z_vals = []
        for line in tp_path.read_text(encoding="utf-8", errors="replace").splitlines():
            try:
                j = json.loads(line)
                if "rolltainer_0" in j.get("entities", {}):
                    z_vals.append(float(j["entities"]["rolltainer_0"]["z"]))
            except Exception:
                pass
        if z_vals:
            lift_z_m = round(max(z_vals) - min(z_vals), 4)

    # Caster frame geometry at lidar z = 0.120 m (rack lifted by lift_z_m):
    # caster_0_swivel origin at z_swivel = 0.180 + lift_z_m
    # caster_0_wheel center at (-0.045, 0, 0.0625 + lift_z_m) relative to swivel xy
    # Let's check vertical z bounds of every collider in rolltainer_real_rack.sdf!
    z_lidar = 0.120
    z_swivel = 0.180 + lift_z_m
    z_wheel = 0.0625 + lift_z_m
    # Collider z intervals (world z):
    colliders_z = {
        "bearing_col": (z_swivel - 0.0130 - 0.0110, z_swivel - 0.0130 + 0.0110),
        "crown_col": (z_swivel - 0.0280 - 0.0070, z_swivel - 0.0280 + 0.0070),
        "yoke_web_col": (z_swivel - 0.0470 - 0.0230, z_swivel - 0.0470 + 0.0230),
        "rear_shroud_col": (z_swivel - 0.0600 - 0.0150, z_swivel - 0.0600 + 0.0150),
        # fork_leg_l/r: center (-0.0185, +-0.0285, -0.0707), pitch +0.44856 rad, box (0.060, 0.007, 0.1038)
        "fork_leg_l_r_approx_z": (z_swivel - 0.0707 - 0.060, z_swivel - 0.0707 + 0.060),
        "wheel_tire_col": (z_wheel - 0.0625, z_wheel + 0.0625),
    }

    # Exact 2D ray-box / ray-wheel slit check in caster local frame at z = z_lidar
    # At z = z_lidar, dz_swivel = z_lidar - z_swivel, dz_wheel = z_lidar - z_wheel
    dz_s = z_lidar - z_swivel
    dz_w = z_lidar - z_wheel
    # Check fork_leg_l and fork_leg_r x-interval at z = z_lidar (rotated by pitch = +0.44856 rad about y)
    # In fork_leg local frame (u, v, w): box half-extents (0.030, 0.0035, 0.0519)
    # World (x, z) relative to leg center (-0.0185, -0.0707):
    #   x_rel =  cos(p)*u + sin(p)*w
    #   z_rel = -sin(p)*u + cos(p)*w  =>  u = (cos(p)*w - z_rel) / sin(p) ... solve exact intersection with z_rel = dz_s - (-0.0707)
    p_ang = 0.44856
    cp, sp = math.cos(p_ang), math.sin(p_ang)
    z_rel_leg = dz_s - (-0.0707)
    # Sample u in [-0.030, 0.030], w in [-0.0519, 0.0519] where -sp*u + cp*w == z_rel_leg
    xs_leg = []
    for u in np.linspace(-0.030, 0.030, 401):
        w = (z_rel_leg + sp * u) / cp
        if -0.0519 <= w <= 0.0519:
            xs_leg.append(-0.0185 + cp * u + sp * w)
    leg_x_range = (round(min(xs_leg), 4), round(max(xs_leg), 4)) if xs_leg else None

    # Tire cylinder at (-0.045, y in [-0.018, 0.018], z_wheel), radius 0.0615
    if abs(dz_w) < 0.0615:
        dx_t = math.sqrt(0.0615 ** 2 - dz_w ** 2)
        tire_x_range = (round(-0.045 - dx_t, 4), round(-0.045 + dx_t, 4))
    else:
        tire_x_range = None

    # Check if yoke_web or rear_shroud intersect z_lidar
    yoke_hits_z = colliders_z["yoke_web_col"][0] <= z_lidar <= colliders_z["yoke_web_col"][1]
    shroud_hits_z = colliders_z["rear_shroud_col"][0] <= z_lidar <= colliders_z["rear_shroud_col"][1]

    # Lateral slit between tire (|y| <= 0.018) and fork leg (|y| in [0.025, 0.032]) = 7 mm gap!
    # Check ray straight along caster x-axis (swivel pointing toward/away from lidar) at y in (0.018, 0.025)
    # At r = 0.78 m (lidar_1 to rear/front wheel), 7 mm = 0.007 / 0.78 = 0.00897 rad = 1.54 TiM571 beams!

    return {
        "drives_checked": len(drives),
        "scans_checked": total_scans_checked,
        "top_interior_far_wall_beams": [
            {"lidar": k[0], "beam": k[1], "hits": v, "drives": len(beam_drives_far[k])}
            for k, v in beam_hits_far.most_common(15)
        ],
        "top_interior_between_beams": [
            {"lidar": k[0], "beam": k[1], "hits": v, "drives": len(beam_drives_between[k])}
            for k, v in beam_hits_between.most_common(15)
        ],
        "top_interior_zero_beams": [
            {"lidar": k[0], "beam": k[1], "hits": v}
            for k, v in beam_hits_zero.most_common(15)
        ],
        "caster_geometry_at_z_lidar": {
            "measured_lift_z_m": lift_z_m,
            "z_lidar_m": z_lidar,
            "z_swivel_m": round(z_swivel, 4),
            "z_wheel_center_m": round(z_wheel, 4),
            "colliders_z_bounds_m": {k: [round(a, 4), round(b, 4)] for k, (a, b) in colliders_z.items()},
            "yoke_web_intersects_z_lidar": yoke_hits_z,
            "rear_shroud_intersects_z_lidar": shroud_hits_z,
            "fork_leg_x_range_at_z_lidar_m": leg_x_range,
            "fork_leg_y_range_m": [0.0250, 0.0320],
            "tire_x_range_at_z_lidar_m": tire_x_range,
            "tire_y_range_m": [-0.0180, 0.0180],
            "lateral_air_gap_tire_to_fork_m": 0.0070,
            "gap_angular_width_at_0p78m_beams": round((0.0070 / 0.78) / TIM571_DA, 2),
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-json", required=True)
    ap.add_argument("--out-txt", required=True)
    ap.add_argument("--rec-root", default=str(REC_ROOT))
    ap.add_argument("--sim-edge-root", default=str(SIM_EDGE_LAW_ROOT))
    ap.add_argument("--true-poses", default="")
    args = ap.parse_args()

    rec_root = Path(args.rec_root)
    sim_edge_root = Path(args.sim_edge_root)
    tp_path = Path(args.true_poses) if args.true_poses else None

    # Load 12-18 FIT (3 recordings pooled + individual)
    fit_pooled: dict[int, list[tuple[np.ndarray, np.ndarray, np.ndarray]]] = {0: [], 1: []}
    fit_indiv = {}
    for label, dirname in FIT_RECS_1218.items():
        rec_dir = rec_root / dirname
        d = {}
        for lid in (0, 1):
            ts, r, inten, _ = load_adsr_lidar(rec_dir, lid)
            d[lid] = (ts, r, inten)
            fit_pooled[lid].append((ts, r, inten))
        fit_indiv[label] = analyze_dropouts_and_multipath_dataset(label, d, step=1)

    fit_all_scans = {
        lid: (
            np.concatenate([x[0] for x in fit_pooled[lid]]),
            np.vstack([x[1] for x in fit_pooled[lid]]),
            np.vstack([x[2] for x in fit_pooled[lid]]),
        )
        for lid in (0, 1)
    }
    fit_res = analyze_dropouts_and_multipath_dataset("FIT_1218_ALL", fit_all_scans, step=1)

    # Load 12-24 HOLDOUT
    hold_dir = rec_root / CHECK_RECS_1224["1224_demo"]
    hold_scans = {}
    for lid in (0, 1):
        ts, r, inten, _ = load_adsr_lidar(hold_dir, lid)
        hold_scans[lid] = (ts, r, inten)
    hold_res = analyze_dropouts_and_multipath_dataset("HOLDOUT_1224_ALL", hold_scans, step=1)

    # Load SIM 7559474 (s10, s16, z1 pooled)
    sim_pooled: dict[int, list[tuple[np.ndarray, np.ndarray, np.ndarray]]] = {0: [], 1: []}
    for dn in ("s10", "s16", "z1"):
        d = load_sim_stand_drive(dn, sim_edge_root)
        for lid in (0, 1):
            if lid in d and len(d[lid][0]) > 0:
                sim_pooled[lid].append(d[lid])
    sim_all_scans = {
        lid: (
            np.concatenate([x[0] for x in sim_pooled[lid]]),
            np.vstack([x[1] for x in sim_pooled[lid]]),
            np.vstack([x[2] for x in sim_pooled[lid]]),
        )
        for lid in (0, 1)
        if sim_pooled[lid]
    }
    sim_res = analyze_dropouts_and_multipath_dataset("SIM_7559474_s10_s16_z1", sim_all_scans, step=1)

    beam93_res = audit_beam93_and_wheel_slits(sim_edge_root, tp_path)

    out = {
        "fit_1218": fit_res,
        "fit_1218_indiv": fit_indiv,
        "holdout_1224": hold_res,
        "sim_7559474": sim_res,
        "beam93_and_caster_slit": beam93_res,
    }
    Path(args.out_json).write_text(json.dumps(out, indent=2), encoding="utf-8")

    # Pretty plain-text summary
    lines = []
    lines.append("=== 1. OVERALL ACTIVE-BEAM EMPTY RATES & RUN LENGTHS ===")
    for tag, res in [("FIT 12-18", fit_res), ("HOLDOUT 12-24", hold_res), ("SIM 7559474", sim_res)]:
        lines.append(
            f"{tag:14s}: scans={res['scans_total']:6d} active_empty={res['active_empty_pct']:.4f}% "
            f"({res['empty_beams']}/{res['active_beams']}) perm_blind={res['perm_blind_beams']} "
            f"runs={res['all_runs']} rest_duty={res['rest_empty_duty']}"
        )

    lines.append("\n=== 2. SMOOTH-BOUNDED EMPTY RATE & RUN LENGTHS BY RANGE ===")
    lines.append(f"{'Range':10s} | {'FIT 12-18 (e/tot, runs 1/2/3/4/5+)':42s} | {'HOLD 12-24':42s} | {'SIM 7559474':42s}")
    for bname, _, _ in RANGE_BINS:
        row = [f"{bname:10s}"]
        for res in (fit_res, hold_res, sim_res):
            d = res["by_range_smooth"][bname]
            row.append(
                f"{d['empty_pct']:6.3f}% ({d['empty']:6d}/{d['valid']+d['empty']:7d}) "
                f"{d['len_1']}/{d['len_2']}/{d['len_3']}/{d['len_4']}/{d['len_5_9']+d['len_10p']}"
            )
        lines.append(" | ".join(row))

    lines.append("\n=== 3. SMOOTH EMPTY RATE BY ANGLE OF INCIDENCE (|tan theta|) ===")
    for aname, _, _ in ANGLE_BINS:
        row = [f"{aname:15s}"]
        for res in (fit_res, hold_res, sim_res):
            d = res["by_angle_smooth"][aname]
            row.append(f"{d['empty_pct']:6.3f}% ({d['empty']:5d}/{d['valid']+d['empty']:7d})")
        lines.append(" | ".join(row))

    lines.append("\n=== 4. SMOOTH EMPTY RATE BY RANGE x ANGLE (FIT 12-18 / HOLD 12-24) ===")
    for crname, _, _ in COARSE_R_BINS:
        parts = [f"{crname:7s}"]
        for aname, _, _ in ANGLE_BINS:
            df = fit_res["by_range_x_angle"][crname][aname]
            dh = hold_res["by_range_x_angle"][crname][aname]
            parts.append(f"{aname.split()[0]}={df['empty_pct']:.3f}%/{dh['empty_pct']:.3f}%")
        lines.append(" | ".join(parts))

    lines.append("\n=== 5. SMOOTH EMPTY RATE BY NEIGHBOR INTENSITY (FIT 12-18 / HOLD 12-24) ===")
    for iname, _, _ in INT_BINS:
        df = fit_res["by_intensity_smooth"][iname]
        dh = hold_res["by_intensity_smooth"][iname]
        ds = sim_res["by_intensity_smooth"][iname]
        lines.append(
            f"{iname:12s} | FIT {df['empty_pct']:6.3f}% ({df['empty']:6d}/{df['valid']+df['empty']:7d}) "
            f"| HOLD {dh['empty_pct']:6.3f}% ({dh['empty']:6d}/{dh['valid']+dh['empty']:7d}) "
            f"| SIM {ds['empty_pct']:6.3f}% ({ds['empty']:6d}/{ds['valid']+ds['empty']:7d})"
        )

    lines.append("\n=== 6. EMPTY RATE BY RANGE x INTENSITY (FIT 12-18 / HOLD 12-24) ===")
    for crname, _, _ in COARSE_R_BINS:
        parts = [f"{crname:7s}"]
        for iname, _, _ in INT_BINS:
            df = fit_res["by_range_x_intensity"][crname][iname]
            dh = hold_res["by_range_x_intensity"][crname][iname]
            parts.append(f"{iname}={df['empty_pct']:.3f}%/{dh['empty_pct']:.3f}%")
        lines.append(" | ".join(parts))

    lines.append("\n=== 7. EMPTY RETURNS BY WHAT IS HIT (CATEGORY) ===")
    cats = sorted(set(fit_res["by_category"]) | set(hold_res["by_category"]) | set(sim_res["by_category"]))
    for c in cats:
        lines.append(f"  {c}:")
        for tag, res in [("FIT", fit_res), ("HLD", hold_res), ("SIM", sim_res)]:
            d = res["by_category"].get(c, {})
            if d:
                lines.append(
                    f"    {tag}: empty={d.get('empty',0):7d} valid={d.get('valid',0):8d} "
                    f"pct={d.get('empty_pct')} runs={d.get('runs',0):6d} "
                    f"1/2/3/4/5-9/10+={d.get('len_1',0)}/{d.get('len_2',0)}/{d.get('len_3',0)}/{d.get('len_4',0)}/{d.get('len_5_9',0)}/{d.get('len_10p',0)}"
                )

    lines.append("\n=== 8. MULTIPATH BEHIND-SURFACE (BOTH NEIGHBORS AGREE <= 0.08m) ===")
    lines.append(f"{'Range':10s} | {'FIT 12-18 [0.6-2.6m] all/stoch':36s} | {'HOLD 12-24 [0.6-2.6m] all/stoch':36s} | {'SIM 7559474 [0.6-2.6m] all/stoch':36s}")
    for bname, _, _ in RANGE_BINS:
        row = [f"{bname:10s}"]
        for res in (fit_res, hold_res, sim_res):
            d = res["multipath_behind"][bname]
            row.append(
                f"{d['behind_06_26_pct']:6.4f}%/{d['behind_06_26_stoch_pct']:6.4f}% "
                f"({d['behind_06_26']}/{d['behind_06_26_stoch']} of {d['eligible_beams']})"
            )
        lines.append(" | ".join(row))
    lines.append("--- Also [0.2-0.6m] and [>2.6m] (FIT / HOLD / SIM) ---")
    for bname, _, _ in RANGE_BINS:
        row = [f"{bname:10s}"]
        for res in (fit_res, hold_res, sim_res):
            d = res["multipath_behind"][bname]
            row.append(f"0.2-0.6:{d['behind_02_06_pct']:.4f}%({d['behind_02_06']}) >2.6:{d['behind_gt_26_pct']:.4f}%({d['behind_gt_26']},st={d['behind_gt_26_stoch']})")
        lines.append(" | ".join(row))

    lines.append("\n=== 9. BEAM 93 & CARRIED-WHEEL INTERIOR SLIT AUDIT (13 SIM DRIVES) ===")
    lines.append(json.dumps(beam93_res, indent=2))

    txt = "\n".join(lines) + "\n"
    Path(args.out_txt).write_text(txt, encoding="utf-8")
    print(txt)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
