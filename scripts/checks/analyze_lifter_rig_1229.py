#!/usr/bin/env python3
"""Reproducible FIT vs HOLDOUT validation of lifter_rig_1229 vs standard on 2026-12-29 jetson-lifter-rig captures.

FIT set:
  - sensor_recording_20261229T055529Z Half 1 (0..125 s)
  - sensor_recording_20261229T054558Z (full 41.7 s)
HOLDOUT set:
  - sensor_recording_20261229T055529Z Half 2 (125..250 s)
  - sensor_recording_20261229T060149Z (full 40.4 s)

Compares current `standard` vs `lifter_rig_1229` predictions directly against measured real hardware.
Read-only on recordings; stdlib + NumPy + PyYAML only.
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

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts" / "lib"))
import realism_presets as rp  # noqa: E402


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


def load_recording(rec_dir: Path) -> dict[str, Any]:
    mrows = []
    for s, _w, p in raw_adsr(rec_dir, "motor"):
        t_us, v_in, w_in, v_cmd, w_cmd, tl, tr = struct.unpack_from("<q6d", p, 8)
        lp, lv, ls = struct.unpack_from("<ddq", p, 64)
        rp_, rv, rs = struct.unpack_from("<ddq", p, 96)
        mrows.append((s, v_cmd, w_cmd, lv, rv, lp, rp_))
    m = np.array(mrows, dtype=np.float64)
    irows = [struct.unpack_from("<6dqq", p, 0) + (s,) for s, _w, p in raw_adsr(rec_dir, "imu")]
    imu = np.array(irows, dtype=np.float64)
    l0, l1 = [], []
    for lst, st in ((l0, "lidar0"), (l1, "lidar1")):
        for s, _w, p in raw_adsr(rec_dir, st):
            nr, ni, _na = struct.unpack_from("<3I", p, 128)
            r = np.frombuffer(p, "<f4", nr, 140).astype(np.float64)
            inten = np.frombuffer(p, "<f4", ni, 140 + 4 * nr).astype(np.float64) if ni else np.array([])
            lst.append((s, r, inten))
    return {"t0": float(m[0, 0]), "m": m, "imu": imu, "l0": l0, "l1": l1}


def measure_slice(data: dict[str, Any], t_lo: float, t_hi: float, lift_wins: list[tuple[float, float]]) -> dict[str, Any]:
    t0 = data["t0"]
    m = data["m"]
    imu = data["imu"]
    tm = m[:, 0] - t0
    ti = imu[:, 8] - t0
    vw = 0.5 * (m[:, 3] + m[:, 4]) * 0.05
    ww = (m[:, 4] - m[:, 3]) * 0.05 / 0.617
    vi = np.interp(ti, tm, vw)
    wi = np.interp(ti, tm, ww)

    k = np.ones(25) / 25.0
    acc_hp = np.column_stack([imu[:, j] - np.convolve(imu[:, j], k, mode="same") for j in range(3)])
    gyr_hp = np.column_stack([imu[:, j + 3] - np.convolve(imu[:, j + 3], k, mode="same") for j in range(3)])

    in_w = (ti >= t_lo + 0.3) & (ti <= t_hi - 0.3)
    lift_m = np.zeros(len(ti), dtype=bool)
    for a, b in lift_wins:
        lift_m |= (ti >= a) & (ti <= b)

    m_cr = in_w & (np.abs(vi) > 0.38) & (np.abs(wi) < 0.05) & (~lift_m)
    m_lift = in_w & lift_m

    out: dict[str, Any] = {}
    if m_cr.sum() >= 50:
        out["cruise_v"] = float(np.mean(np.abs(vi[m_cr])))
        out["cruise_acc_std"] = [float(x) for x in acc_hp[m_cr].std(0)]
        out["cruise_gyr_std"] = [float(x) for x in gyr_hp[m_cr].std(0)]
        out["cruise_gyr_rho"] = [float(np.corrcoef(gyr_hp[m_cr][:-1, j], gyr_hp[m_cr][1:, j])[0, 1]) for j in range(3)]
    if m_lift.sum() >= 50:
        out["lift_acc_std"] = [float(x) for x in acc_hp[m_lift].std(0)]
        out["lift_acc_rho_z"] = float(np.corrcoef(acc_hp[m_lift][:-1, 2], acc_hp[m_lift][1:, 2])[0, 1])

    # LiDAR intensity bins + dt_rx std
    r_all, i_all, dts = [], [], []
    for lst in (data["l0"], data["l1"]):
        sub = [x for x in lst if t_lo <= x[0] - t0 <= t_hi]
        if len(sub) > 5:
            dts.append(np.diff([x[0] for x in sub]) * 1e3)
        for _s, r, inten in sub[::3]:
            ok = (r > 0.5) & (r < 18.0) & (inten > 500) & (inten < 25000)
            r_all.append(r[ok])
            i_all.append(inten[ok])
    R = np.concatenate(r_all)
    I = np.concatenate(i_all)
    rm, im = [], []
    for lo, hi in [(1.0, 2.0), (2.0, 3.5), (3.5, 5.5), (5.5, 8.5), (8.5, 13.0), (13.0, 17.0)]:
        bm = (R >= lo) & (R < hi)
        if bm.sum() >= 100:
            rm.append(float(np.median(R[bm])))
            im.append(float(np.median(I[bm])))
    out["lidar_dt_std_ms"] = float(np.std(np.concatenate(dts)))
    out["lidar_r_bins"] = rm
    out["lidar_I_bins"] = im

    # Wheel yaw slip ratio at |w| > 0.35
    in_m = (tm >= t_lo) & (tm <= t_hi)
    gz_m = np.interp(tm - 0.045, ti, imu[:, 5])
    rot = in_m & (np.abs(gz_m) > 0.35)
    if rot.sum() >= 30:
        out["wheel_yaw_slip_pct"] = float(np.median(np.abs(ww[rot] / gz_m[rot]) - 1.0) * 100.0)
    return out


def score_preset(preset_name: str, meas: dict[str, Any]) -> dict[str, float]:
    ov = rp.resolve_realism_overrides(preset_name, "lifter_amr")
    v = meas.get("cruise_v", 0.45)

    def _vec3(key: str) -> list[float]:
        return [float(x) for x in ov.get(key, "1.0,1.0,1.0").split(",")]

    va = float(ov["imu_vib_accel_per_mps"])
    sa = _vec3("imu_vib_accel_axis_scale")
    na = float(ov["imu_accel_noise_std_mps2"])
    pred_cr_a = [math.hypot(na, va * v * sa[k]) for k in range(3)]

    vg = float(ov["imu_vib_gyro_per_mps"])
    sg = _vec3("imu_vib_gyro_axis_scale")
    ng = float(ov["imu_gyro_noise_std_rad_s"])
    pred_cr_g = [math.hypot(ng, vg * v * sg[k]) for k in range(3)]

    vl = float(ov["imu_vib_lift_accel_mps2"])
    sl = _vec3("imu_vib_lift_accel_axis_scale")
    pred_lift_a = [math.hypot(na, vl * sl[k]) for k in range(3)]

    i0 = float(ov["lidar_normal_intensity"])
    ki = float(ov["lidar_intensity_range_atten_k"])
    pred_I = [i0 * 0.85 / (1.0 + ki * r * r) for r in meas["lidar_r_bins"]]
    i_rmse = float(np.sqrt(np.mean((np.array(pred_I) - np.array(meas["lidar_I_bins"])) ** 2)))

    dt_err_ms = abs(float(ov["lidar_period_jitter_std_s"]) * 1e3 - meas["lidar_dt_std_ms"])
    # Wheel yaw slip at 0.60 rad/s (onset=0.35 -> excess=0.25)
    pred_slip_pct = float(ov["wheel_yaw_rate_slip_quad"]) * (0.25 ** 2) * 100.0

    scores: dict[str, float] = {
        "lidar_I_rmse": round(i_rmse, 1),
        "lidar_dt_err_ms": round(dt_err_ms, 3),
        "pred_slip_at_060_pct": round(pred_slip_pct, 2),
    }
    if "cruise_acc_std" in meas:
        scores["cruise_acc_mae"] = round(float(np.mean(np.abs(np.array(pred_cr_a) - np.array(meas["cruise_acc_std"])))), 5)
        scores["cruise_gyr_mae"] = round(float(np.mean(np.abs(np.array(pred_cr_g) - np.array(meas["cruise_gyr_std"])))), 6)
    if "lift_acc_std" in meas:
        scores["lift_acc_mae"] = round(float(np.mean(np.abs(np.array(pred_lift_a) - np.array(meas["lift_acc_std"])))), 5)
        scores["lift_rho_z_err"] = round(abs(float(ov.get("imu_vib_lift_accel_ar1_rho", 0.0)) - meas["lift_acc_rho_z"]), 3)
    return scores


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--recordings-dir", type=Path, default=REPO_ROOT.parent / "sensor_recordings" / "ulamr_a600_vesc")
    ap.add_argument("--out-json", type=Path, default=None)
    args = ap.parse_args()

    r29 = load_recording(args.recordings_dir / "sensor_recording_20261229T055529Z")
    r58 = load_recording(args.recordings_dir / "sensor_recording_20261229T054558Z")
    r49 = load_recording(args.recordings_dir / "sensor_recording_20261229T060149Z")

    slices = {
        "FIT_055529Z_H1": measure_slice(r29, 0.0, 125.0, [(42.5, 48.5), (57.5, 63.5)]),
        "FIT_054558Z": measure_slice(r58, 0.0, 41.7, []),
        "HOLDOUT_055529Z_H2": measure_slice(r29, 125.0, 250.0, [(169.5, 175.5), (185.0, 191.0)]),
        "HOLDOUT_060149Z": measure_slice(r49, 0.0, 40.4, []),
    }

    report: dict[str, Any] = {}
    all_improved = True
    for name, meas in slices.items():
        s_std = score_preset("standard", meas)
        s_new = score_preset("lifter_rig_1229", meas)
        report[name] = {"measured": meas, "standard": s_std, "lifter_rig_1229": s_new}
        for k in ("cruise_acc_mae", "cruise_gyr_mae", "lift_acc_mae", "lift_rho_z_err", "lidar_I_rmse", "lidar_dt_err_ms"):
            if k in s_std and s_new[k] >= s_std[k]:
                all_improved = False

    report["verdict"] = "PASS" if all_improved else "FAIL"
    text = json.dumps(report, indent=2)
    print(text)
    if args.out_json:
        args.out_json.write_text(text + "\n", encoding="utf-8")
    return 0 if all_improved else 1


if __name__ == "__main__":
    raise SystemExit(main())
