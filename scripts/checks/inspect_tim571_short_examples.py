#!/usr/bin/env python3
"""Inspect actual (beam, rn, rm, rf, step) examples of SHORT returns in real 12-18 & 12-24
to verify whether the 1.0-2.0 m step SHORT peak is genuine pulse-overlap walk or static geometry."""
from __future__ import annotations
import argparse, json
from pathlib import Path
import numpy as np
from analyze_tim571_edge_spot_1225 import FIT_RECS_1218, CHECK_RECS_1224, load_adsr_lidar, classify_stationary_from_scans

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rec-root", type=Path, required=True)
    args = ap.parse_args()
    for label, folder in {**FIT_RECS_1218, **CHECK_RECS_1224}.items():
        for lid in (0, 1):
            _, ranges, inten, _ = load_adsr_lidar(args.rec_root / folder, lid)
            still = classify_stationary_from_scans(ranges)
            # Sample moving scans (up to 400) and collect (beam, rn, rm, rf, dr_step, dr_under, i_rat)
            move_idx = np.flatnonzero(~still)
            if len(move_idx) > 400:
                move_idx = move_idx[::len(move_idx)//400]
            rows = []
            for s in move_idx:
                r = ranges[s]
                it = inten[s]
                for i in range(2, len(r) - 3):
                    rn = r[i]
                    if rn < 0.08 or rn > 2.5: continue
                    for d in (-1, 1):
                        if abs(r[i - d] - rn) > 0.06 or abs(r[i + d] - rn) <= 0.06: continue
                        rm = r[i + d]
                        rf1, rf2 = r[i + 2*d], r[i + 3*d]
                        if rm >= 0.05 and rm < rn - 0.06 and rf1 >= rn + 0.25 and rf2 >= rn + 0.25 and abs(rf1 - rf2) <= 0.12:
                            rows.append((int(i + d), round(float(rn), 3), round(float(rm), 3), round(float(rf1), 3),
                                         round(float(rf1 - rn), 3), round(float(rn - rm), 3),
                                         round(float(rm / rf1), 3), round(float(it[i+d]/max(it[i],1.0)), 2)))
            if not rows:
                continue
            arr = np.array(rows)
            # Check beam concentration and rm/rf1 ratio (is rm ~ 0.5*rf1 half-range echo, or fixed robot-body beam?)
            ub, uc = np.unique(arr[:, 0].astype(int), return_counts=True)
            top = sorted(zip(ub.tolist(), uc.tolist()), key=lambda x: -x[1])[:8]
            in_1_2 = arr[(arr[:, 4] >= 1.0) & (arr[:, 4] < 2.0)]
            top_1_2 = []
            if len(in_1_2):
                ub2, uc2 = np.unique(in_1_2[:, 0].astype(int), return_counts=True)
                top_1_2 = sorted(zip(ub2.tolist(), uc2.tolist()), key=lambda x: -x[1])[:6]
            print(f"{label:24s} L{lid} | n_move_k1_sht={len(rows):5d} | top_beams={top[:6]} | step 1-2m n={len(in_1_2):4d} top_beams={top_1_2}")
            for ex in (in_1_2[:5] if len(in_1_2) else arr[:5]):
                print(f"    beam={int(ex[0]):3d} rn={ex[1]:.3f} rm={ex[2]:.3f} rf={ex[3]:.3f} step={ex[4]:.3f} under={ex[5]:.3f} rm/rf={ex[6]:.3f} I_rat={ex[7]:.2f}")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
