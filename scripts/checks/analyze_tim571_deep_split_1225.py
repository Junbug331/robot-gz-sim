#!/usr/bin/env python3
"""Deep split for TiM571 dropout & multipath modeling (Lead msg_330caa820551):
  1. Identify what the 120 (12-18) + 49 (12-24) stochastic <1m behind-surface events actually are
     (lidar, beam index, (x,y) in robot frame, r_surf, delta, whether on own chassis/wheel/edge/clutter).
  2. Split FIT 12-18, 12-24 FIRST HALF (fit >8m), and 12-24 SECOND HALF (holdout >8m)
     by STANDING vs DRIVING across all range bands AND all intensity bands for BOTH
     empty returns and behind-surface multipath.
"""
from __future__ import annotations
import argparse, collections, json, math
from pathlib import Path
import numpy as np

from analyze_tim571_edge_spot_1225 import (
    CHECK_RECS_1224, FIT_RECS_1218, TIM571_A0, TIM571_DA,
    classify_stationary_from_scans, load_adsr_lidar,
)

RANGE_BINS = [("0.05-1.0", 0.05, 1.0), ("1.0-2.0", 1.0, 2.0), ("2.0-4.0", 2.0, 4.0),
              ("4.0-8.0", 4.0, 8.0), ("8.0-15.0", 8.0, 15.0), ("15.0-25.0", 15.0, 25.0)]
INT_BINS = [("<3000", 0.0, 3000.0), ("3000-6000", 3000.0, 6000.0), ("6000-9000", 6000.0, 9000.0),
            ("9000-13000", 9000.0, 13000.0), (">13000", 13000.0, 1e9)]


def split_stats(R: np.ndarray, I: np.ndarray, mask_scans: np.ndarray) -> dict:
    """Compute smooth empty rate by range & intensity, plus multipath behind [0.6-2.6m] by range."""
    Rs = R[mask_scans]
    Is = I[mask_scans]
    n_scans, n_beams = Rs.shape
    if n_scans == 0:
        return {"scans": 0}

    valid = Rs > 0.05
    r_valid, r_empty = collections.Counter(), collections.Counter()
    i_valid, i_empty = collections.Counter(), collections.Counter()
    mp_tot, mp_stoch, mp_all = collections.Counter(), collections.Counter(), collections.Counter()

    # Valid counts
    v_prev, v_mid, v_next = valid[:, :-2], valid[:, 1:-1], valid[:, 2:]
    r_prev, r_mid, r_next = Rs[:, :-2], Rs[:, 1:-1], Rs[:, 2:]
    i_mid = Is[:, 1:-1]
    smooth_v = v_prev & v_mid & v_next & (np.abs(r_next - r_prev) < 0.25)

    for bn, lo, hi in RANGE_BINS:
        r_valid[bn] += int((valid & (Rs >= lo) & (Rs < hi)).sum())
    for inm, lo, hi in INT_BINS:
        i_valid[inm] += int((smooth_v & (i_mid >= lo) & (i_mid < hi)).sum())

    # Multipath behind [0.6-2.6m]
    nb_agree = v_prev & v_next & (np.abs(r_prev - r_next) <= 0.08)
    r_surf = 0.5 * (r_prev + r_next)
    delta = r_mid - r_surf
    b06 = v_mid & nb_agree & (delta >= 0.60) & (delta <= 2.60)
    any_b = v_mid & nb_agree & (delta >= 0.40)
    pers = np.zeros_like(any_b)
    if n_scans >= 3:
        pers[1:-1] = any_b[:-2] | any_b[2:]
        pers[0] = any_b[1]
        pers[-1] = any_b[-2]
    for bn, lo, hi in RANGE_BINS:
        rb = (r_surf >= lo) & (r_surf < hi)
        mp_tot[bn] += int((nb_agree & rb).sum())
        mp_all[bn] += int((b06 & rb).sum())
        mp_stoch[bn] += int((b06 & ~pers & rb).sum())

    # Smooth bounded empty runs
    for s in range(n_scans):
        r = Rs[s]
        iv = Is[s]
        eidx = np.flatnonzero(r <= 0.05)
        if len(eidx) == 0:
            continue
        sp = np.flatnonzero(np.diff(eidx) > 1) + 1
        starts = np.concatenate(([0], sp))
        ends = np.concatenate((sp, [len(eidx)]))
        for st_i, en_i in zip(starts, ends):
            a, b = int(eidx[st_i]), int(eidx[en_i - 1])
            L = b - a + 1
            if a == 0 or b + 1 >= n_beams:
                continue
            rl, rr = float(r[a - 1]), float(r[b + 1])
            if rl <= 0.05 or rr <= 0.05:
                continue
            if abs(rr - rl) >= 0.25:
                continue
            re = 0.5 * (rl + rr)
            for bn, lo, hi in RANGE_BINS:
                if lo <= re < hi:
                    r_empty[bn] += L
                    break
            if L < 10 and max(rl, rr) < 15.0:
                ie = 0.5 * (float(iv[a - 1]) + float(iv[b + 1]))
                for inm, lo, hi in INT_BINS:
                    if lo <= ie < hi:
                        i_empty[inm] += L
                        break

    return {
        "scans": int(n_scans),
        "by_range": {bn: {"empty": r_empty[bn], "tot": r_valid[bn] + r_empty[bn],
                          "pct": round(100.0 * r_empty[bn] / max(1, r_valid[bn] + r_empty[bn]), 4)}
                     for bn, _, _ in RANGE_BINS},
        "by_int": {inm: {"empty": i_empty[inm], "tot": i_valid[inm] + i_empty[inm],
                         "pct": round(100.0 * i_empty[inm] / max(1, i_valid[inm] + i_empty[inm]), 4)}
                   for inm, _, _ in INT_BINS},
        "mp_06_26": {bn: {"all": mp_all[bn], "stoch": mp_stoch[bn], "tot": mp_tot[bn],
                          "stoch_pct": round(100.0 * mp_stoch[bn] / max(1, mp_tot[bn]), 5)}
                     for bn, _, _ in RANGE_BINS},
    }


def merge_splits(parts: list[dict]) -> dict:
    out = {"scans": sum(p.get("scans", 0) for p in parts), "by_range": {}, "by_int": {}, "mp_06_26": {}}
    for bn, _, _ in RANGE_BINS:
        e = sum(p.get("by_range", {}).get(bn, {}).get("empty", 0) for p in parts)
        t = sum(p.get("by_range", {}).get(bn, {}).get("tot", 0) for p in parts)
        out["by_range"][bn] = {"empty": e, "tot": t, "pct": round(100.0 * e / max(1, t), 4)}
        ma = sum(p.get("mp_06_26", {}).get(bn, {}).get("all", 0) for p in parts)
        ms = sum(p.get("mp_06_26", {}).get(bn, {}).get("stoch", 0) for p in parts)
        mt = sum(p.get("mp_06_26", {}).get(bn, {}).get("tot", 0) for p in parts)
        out["mp_06_26"][bn] = {"all": ma, "stoch": ms, "tot": mt, "stoch_pct": round(100.0 * ms / max(1, mt), 5)}
    for inm, _, _ in INT_BINS:
        e = sum(p.get("by_int", {}).get(inm, {}).get("empty", 0) for p in parts)
        t = sum(p.get("by_int", {}).get(inm, {}).get("tot", 0) for p in parts)
        out["by_int"][inm] = {"empty": e, "tot": t, "pct": round(100.0 * e / max(1, t), 4)}
    return out


def inspect_near_behind(label: str, rec_dirs: list[Path]) -> dict:
    """Inspect every stochastic [0.6-2.6m] behind-surface hit with r_surf < 1.0 m."""
    beam_hist = collections.Counter()
    examples = []
    near_edge_count = 0   # within 2 beams of a >=0.25m depth jump
    own_body_count = 0    # |x|<0.75, |y|<0.45 in robot frame
    wheel_zone_count = 0  # near carried wheel region (|x| in [0.1, 0.9], |y| in [0.3, 1.05])
    moving_count = 0
    standing_count = 0
    total_stoch = 0

    for rd in rec_dirs:
        for lid in (0, 1):
            ts, R, I, mount = load_adsr_lidar(rd, lid)
            if len(R) == 0:
                continue
            still = classify_stationary_from_scans(R)
            valid = R > 0.05
            v_prev, v_mid, v_next = valid[:, :-2], valid[:, 1:-1], valid[:, 2:]
            r_prev, r_mid, r_next = R[:, :-2], R[:, 1:-1], R[:, 2:]
            nb_agree = v_prev & v_next & (np.abs(r_prev - r_next) <= 0.08)
            r_surf = 0.5 * (r_prev + r_next)
            delta = r_mid - r_surf
            b06 = v_mid & nb_agree & (r_surf < 1.0) & (delta >= 0.60) & (delta <= 2.60)
            any_b = v_mid & nb_agree & (delta >= 0.40)
            pers = np.zeros_like(any_b)
            if len(R) >= 3:
                pers[1:-1] = any_b[:-2] | any_b[2:]
                pers[0] = any_b[1]
                pers[-1] = any_b[-2]
            stoch = b06 & ~pers
            ss, bb = np.nonzero(stoch)
            for s, boff in zip(ss, bb):
                b = int(boff + 1)
                total_stoch += 1
                beam_hist[(lid, b)] += 1
                if still[s]:
                    standing_count += 1
                else:
                    moving_count += 1
                rs = float(r_surf[s, boff])
                rm = float(r_mid[s, boff])
                ang = TIM571_A0 + b * TIM571_DA + mount[2]
                # Neighbor surface position in robot frame
                xs = mount[0] + rs * math.cos(ang)
                ys = mount[1] + rs * math.sin(ang)
                if abs(xs) < 0.72 and abs(ys) < 0.42:
                    own_body_count += 1
                elif abs(xs) < 0.95 and 0.30 <= abs(ys) <= 1.05:
                    wheel_zone_count += 1
                # Check if within 3 beams of a depth jump >= 0.25 m
                lo = max(0, b - 3)
                hi = min(R.shape[1], b + 4)
                win = R[s, lo:hi]
                win_nb = np.delete(win, b - lo)
                win_v = win_nb[win_nb > 0.05]
                if len(win_v) >= 2 and (win_v.max() - win_v.min()) >= 0.25:
                    near_edge_count += 1
                if len(examples) < 25:
                    examples.append({
                        "rec": rd.name, "lid": lid, "scan": int(s), "beam": b,
                        "still": bool(still[s]), "r_surf": round(rs, 3), "r_mid": round(rm, 3),
                        "delta": round(rm - rs, 3), "xy_surf": [round(xs, 3), round(ys, 3)],
                        "i_mid": round(float(I[s, b]), 0),
                        "i_nb": [round(float(I[s, b-1]), 0), round(float(I[s, b+1]), 0)],
                        "win_r": [round(float(v), 2) for v in R[s, max(0, b-3):min(R.shape[1], b+4)]],
                    })
    return {
        "label": label,
        "total_stoch_lt1m": total_stoch,
        "standing": standing_count,
        "moving": moving_count,
        "within_3beams_of_depth_jump": near_edge_count,
        "surf_in_own_body_box": own_body_count,
        "surf_in_wheel_zone": wheel_zone_count,
        "top_beams": [{"lid": k[0], "beam": k[1], "count": v} for k, v in beam_hist.most_common(15)],
        "examples": examples,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rec-root", required=True)
    ap.add_argument("--out-json", required=True)
    args = ap.parse_args()
    root = Path(args.rec_root)

    fit_dirs = [root / v for v in FIT_RECS_1218.values()]
    hold_dir = root / CHECK_RECS_1224["1224_demo"]

    fit_stand, fit_drive = [], []
    for rd in fit_dirs:
        for lid in (0, 1):
            _, R, I, _ = load_adsr_lidar(rd, lid)
            st = classify_stationary_from_scans(R)
            fit_stand.append(split_stats(R, I, st))
            fit_drive.append(split_stats(R, I, ~st))

    h1_stand, h1_drive, h2_stand, h2_drive = [], [], [], []
    for lid in (0, 1):
        _, R, I, _ = load_adsr_lidar(hold_dir, lid)
        mid = len(R) // 2
        st = classify_stationary_from_scans(R)
        h1_stand.append(split_stats(R[:mid], I[:mid], st[:mid]))
        h1_drive.append(split_stats(R[:mid], I[:mid], ~st[:mid]))
        h2_stand.append(split_stats(R[mid:], I[mid:], st[mid:]))
        h2_drive.append(split_stats(R[mid:], I[mid:], ~st[mid:]))

    res = {
        "fit_1218_standing": merge_splits(fit_stand),
        "fit_1218_driving": merge_splits(fit_drive),
        "hold_1224_h1_standing": merge_splits(h1_stand),
        "hold_1224_h1_driving": merge_splits(h1_drive),
        "hold_1224_h2_standing": merge_splits(h2_stand),
        "hold_1224_h2_driving": merge_splits(h2_drive),
        "near_behind_1218": inspect_near_behind("12-18", fit_dirs),
        "near_behind_1224": inspect_near_behind("12-24", [hold_dir]),
    }
    Path(args.out_json).write_text(json.dumps(res, indent=2), encoding="utf-8")
    print(json.dumps({
        "near_1218_summary": {k: v for k, v in res["near_behind_1218"].items() if k != "examples"},
        "near_1224_summary": {k: v for k, v in res["near_behind_1224"].items() if k != "examples"},
        "near_1218_ex5": res["near_behind_1218"]["examples"][:6],
        "near_1224_ex5": res["near_behind_1224"]["examples"][:6],
        "splits_by_range": {k: {bn: res[k]["by_range"][bn]["pct"] for bn, _, _ in RANGE_BINS}
                            for k in ("fit_1218_standing", "fit_1218_driving",
                                      "hold_1224_h1_standing", "hold_1224_h1_driving",
                                      "hold_1224_h2_standing", "hold_1224_h2_driving")},
        "splits_mp_stoch": {k: {bn: res[k]["mp_06_26"][bn]["stoch_pct"] for bn, _, _ in RANGE_BINS}
                            for k in ("fit_1218_standing", "fit_1218_driving",
                                      "hold_1224_h1_standing", "hold_1224_h1_driving",
                                      "hold_1224_h2_standing", "hold_1224_h2_driving")},
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
