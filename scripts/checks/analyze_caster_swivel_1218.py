#!/usr/bin/env python3
"""Measure hanging rolltainer caster swivel behavior on real 12-18 recordings
(071643Z load A = FIT, 072346Z load C = HOLDOUT) and fit rigid-body kingpin
Coulomb friction (SWIVEL_FRICTION_NM) and viscous damping (SWIVEL_DAMPING_NMS).

Read-only on all sensor recordings. Zero dependencies beyond Python stdlib + NumPy.
"""
from __future__ import annotations

import argparse
import json
import math
import os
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


def parse_motor(rec_dir: Path) -> dict[str, np.ndarray]:
    rows = []
    for s, _w, p in raw_adsr(rec_dir, "motor"):
        t_us, v_in, w_in, v_cmd, w_cmd, tl, tr = struct.unpack_from("<q6d", p, 8)
        lp, lv, ls = struct.unpack_from("<ddq", p, 64)
        rp, rv, rs = struct.unpack_from("<ddq", p, 96)
        rows.append((t_us * 1e-6, v_in, w_in, v_cmd, w_cmd, lv, rv, s))
    arr = np.array(rows, dtype=np.float64)
    return {
        "t": arr[:, 0],
        "v_cmd": arr[:, 3],
        "w_cmd": arr[:, 4],
        "lv": arr[:, 5],
        "rv": arr[:, 6],
        "rec": arr[:, 7],
    }


def parse_imu(rec_dir: Path) -> dict[str, np.ndarray]:
    rows = [struct.unpack_from("<6dqq", p, 0) + (s,) for s, _w, p in raw_adsr(rec_dir, "imu")]
    arr = np.array(rows, dtype=np.float64)
    return {
        "acc": arr[:, :3],
        "gyr": arr[:, 3:6],
        "t": arr[:, 6] * 1e-9,
        "rec": arr[:, 8],
    }


def parse_lidar(rec_dir: Path, stream: str) -> list[dict[str, Any]]:
    out = []
    for s, _w, p in raw_adsr(rec_dir, stream):
        ts, fr, _mf, acq, _ae, _al, re_, _rl, de, rx = struct.unpack_from("<3d7q", p, 0)
        (inc,) = struct.unpack_from("<f", p, 112)
        nr, ni, na = struct.unpack_from("<3I", p, 128)
        r = np.frombuffer(p, "<f4", nr, 140).astype(np.float64)
        an = np.frombuffer(p, "<f4", na, 140 + 4 * (nr + ni)).astype(np.float64)
        out.append({"t": acq * 1e-6, "rec": s, "r": r, "a": an})
    return out


def load_lidar_mounts(rec_dir: Path) -> dict[int, tuple[float, float, float]]:
    man = json.loads((rec_dir / "manifest.json").read_text(encoding="utf-8"))
    mounts: dict[int, tuple[float, float, float]] = {}
    for s in man["streams"]:
        did = s.get("device_id", "")
        if did in ("lidar0", "lidar1"):
            idx = int(did[-1])
            b = s["replay"]["b_T_sensor"]
            mounts[idx] = (float(b[3]), float(b[7]), float(math.atan2(b[4], b[0])))
    return mounts


def smooth_derivative(t: np.ndarray, y: np.ndarray, tau_s: float = 0.08) -> tuple[np.ndarray, np.ndarray]:
    """Zero-phase boxcar smoothing + central difference on a strictly increasing uniform grid."""
    dt = float(np.median(np.diff(t)))
    win = max(3, int(round(tau_s / max(dt, 1e-4))) | 1)
    kernel = np.ones(win, dtype=np.float64) / win
    ys = np.convolve(np.pad(y, win // 2, mode="edge"), kernel, mode="valid")
    dy = np.gradient(ys, dt)
    return ys, dy


def unwrap_mod180(deg_series: np.ndarray) -> np.ndarray:
    """Unwrap an axial angle (period 180 deg) to track continuous drift."""
    rad2 = np.radians(2.0 * deg_series)
    return 0.5 * np.degrees(np.unwrap(rad2))


def measure_real_recording(
    name: str,
    rec_dir: Path,
    t_win: tuple[float, float],
    wheel_approx: list[tuple[float, float]],
) -> dict[str, Any]:
    mounts = load_lidar_mounts(rec_dir)
    l0 = parse_lidar(rec_dir, "lidar0")
    l1 = parse_lidar(rec_dir, "lidar1")
    imu = parse_imu(rec_dir)
    mot = parse_motor(rec_dir)

    t0 = min(s["rec"] for s in l0)

    # Filter IMU & motor to loaded window (aligned on steady clock rec)
    imu_t = imu["rec"] - t0
    im_mask = (imu_t >= t_win[0]) & (imu_t <= t_win[1])
    t_im = imu_t[im_mask]
    # IMU gyro Z (check sign vs wheel yaw rate)
    mot_t = mot["rec"] - t0
    m_mask = (mot_t >= t_win[0]) & (mot_t <= t_win[1])
    v_mot = 0.5 * (mot["lv"][m_mask] + mot["rv"][m_mask]) * 0.050
    w_mot = (mot["rv"][m_mask] - mot["lv"][m_mask]) * 0.050 / 0.617

    # IMU gyro Z & linear accel in base frame (manifest b_T_sensor for imu)
    man = json.loads((rec_dir / "manifest.json").read_text(encoding="utf-8"))
    imu_s = [s for s in man["streams"] if s.get("device_id") == "imu"][0]
    b_T_imu = np.array(imu_s["replay"]["b_T_sensor"], dtype=np.float64).reshape(4, 4)
    R_b_imu = b_T_imu[:3, :3]
    gyr_b = (R_b_imu @ imu["gyr"][im_mask].T).T
    acc_b = (R_b_imu @ imu["acc"][im_mask].T).T
    # Remove standstill gravity/bias mean from acc_x, acc_y
    still_im = np.abs(gyr_b[:, 2]) < 0.02
    if np.sum(still_im) > 20:
        acc_b[:, 0] -= np.median(acc_b[still_im, 0])
        acc_b[:, 1] -= np.median(acc_b[still_im, 1])
        gyr_b[:, 2] -= np.median(gyr_b[still_im, 2])

    # Deduplicate strictly increasing timestamps and resample IMU to uniform 200 Hz grid
    keep_t = np.r_[True, np.diff(t_im) > 1e-5]
    t_im_u = t_im[keep_t]
    gyr_b_u = gyr_b[keep_t]
    acc_b_u = acc_b[keep_t]
    t_u = np.arange(t_im_u[0], t_im_u[-1], 0.005, dtype=np.float64)
    w_u = np.interp(t_u, t_im_u, gyr_b_u[:, 2])
    ax_u = np.interp(t_u, t_im_u, acc_b_u[:, 0])
    ay_u = np.interp(t_u, t_im_u, acc_b_u[:, 1])

    w_s, alpha_s = smooth_derivative(t_u, w_u, tau_s=0.10)
    ax_s, _ = smooth_derivative(t_u, ax_u, tau_s=0.10)
    ay_s, _ = smooth_derivative(t_u, ay_u, tau_s=0.10)
    t_im = t_u

    # Check gyro Z vs wheel omega correlation
    w_mot_interp = np.interp(t_im, mot_t[m_mask], w_mot)
    corr_w = float(np.corrcoef(w_s, w_mot_interp)[0, 1]) if np.std(w_s) > 1e-4 and np.std(w_mot_interp) > 1e-4 else 0.0

    # Track each wheel's LiDAR cluster every 5 s (and 2 s) using whichever scanner(s) see it
    wheels_5s: dict[int, dict[int, list[tuple[float, float, float]]]] = {w: {} for w in range(4)}
    for lid, scans in ((0, l0), (1, l1)):
        mx, my, myaw = mounts[lid]
        for sc in scans:
            tr = sc["rec"] - t0
            if not (t_win[0] <= tr <= t_win[1]):
                continue
            r = sc["r"]
            a = sc["a"] + myaw
            ok = np.isfinite(r) & (r >= 0.05) & (r <= 10.0)
            x = mx + r * np.cos(a)
            y = my + r * np.sin(a)
            ok &= ~((np.abs(x) <= 0.68) & (np.abs(y) <= 0.36))
            b5 = int((tr - t_win[0]) // 5.0)
            for w_idx, (wx, wy) in enumerate(wheel_approx):
                m = ok & (np.hypot(x - wx, y - wy) <= 0.16)
                if int(np.sum(m)) >= 5:
                    pts = np.stack([x[m], y[m]], axis=1)
                    # Reject edge outliers > 6 cm from cluster median
                    med = np.median(pts, axis=0)
                    keep = np.hypot(pts[:, 0] - med[0], pts[:, 1] - med[1]) <= 0.075
                    pts = pts[keep]
                    if len(pts) >= 5:
                        ctr = pts.mean(axis=0)
                        centered = pts - ctr
                        u = np.linalg.svd(centered, full_matrices=False)[2][0]
                        ang_deg = math.degrees(math.atan2(u[1], u[0])) % 180.0
                        wheels_5s[w_idx].setdefault(b5, []).append((float(ctr[0] - wx), float(ctr[1] - wy), ang_deg))

    wheel_stats: dict[str, Any] = {}
    for w_idx in range(4):
        bins = sorted(wheels_5s[w_idx].items())
        med_dx = np.array([np.median([z[0] for z in v]) for _, v in bins], dtype=np.float64)
        med_dy = np.array([np.median([z[1] for z in v]) for _, v in bins], dtype=np.float64)
        med_ang = np.array([np.median([z[2] for z in v]) for _, v in bins], dtype=np.float64)
        unw_ang = unwrap_mod180(med_ang) if len(med_ang) >= 2 else med_ang
        steps_5s = np.abs(np.diff(unw_ang)) if len(unw_ang) >= 2 else np.array([0.0])
        # Centroid travel from initial position (for a 45 mm trail, full 180 deg swivel = 90 mm shift)
        c_dist = np.hypot(med_dx - med_dx[0], med_dy - med_dy[0]) if len(med_dx) else np.array([0.0])
        c_span = float(np.max(np.hypot(med_dx[:, None] - med_dx[None, :], med_dy[:, None] - med_dy[None, :]))) if len(med_dx) >= 2 else 0.0
        # Implied swivel angle from centroid chord span on 45 mm trail radius: chord = 2 * R * sin(dtheta/2)
        implied_from_chord_deg = 2.0 * math.degrees(math.asin(min(1.0, c_span / (2.0 * 0.045)))) if c_span > 0 else 0.0
        wheel_stats[f"wheel_{w_idx}"] = {
            "n_5s_bins": len(bins),
            "pca_range_deg": round(float(np.ptp(unw_ang)), 1) if len(unw_ang) else 0.0,
            "pca_max_5s_step_deg": round(float(np.max(steps_5s)), 1),
            "pca_p95_5s_step_deg": round(float(np.percentile(steps_5s, 95)), 1),
            "centroid_span_mm": round(c_span * 1e3, 1),
            "centroid_max_from_start_mm": round(float(np.max(c_dist)) * 1e3, 1),
            "implied_angle_from_chord_deg": round(implied_from_chord_deg, 1),
            "series_5s_deg": [round(float(a), 1) for a in unw_ang],
        }

    dt_im = np.diff(t_im)
    cum_yaw_deg = float(np.degrees(np.sum(np.abs(w_s[:-1]) * dt_im)))
    return {
        "name": name,
        "duration_s": round(float(t_im[-1] - t_im[0]), 2),
        "imu_vs_wheel_w_corr": round(corr_w, 4),
        "cum_yaw_turned_deg": round(cum_yaw_deg, 1),
        "v_max_mps": round(float(np.max(np.abs(v_mot))), 3),
        "w_max_radps": round(float(np.max(np.abs(w_s))), 3),
        "w_p95_radps": round(float(np.percentile(np.abs(w_s), 95)), 3),
        "w_p99_radps": round(float(np.percentile(np.abs(w_s), 99)), 3),
        "alpha_max_radps2": round(float(np.max(np.abs(alpha_s))), 3),
        "alpha_p99_radps2": round(float(np.percentile(np.abs(alpha_s), 99)), 3),
        "acc_xy_p99_mps2": [
            round(float(np.percentile(np.abs(ax_s), 99)), 3),
            round(float(np.percentile(np.abs(ay_s), 99)), 3),
        ],
        "wheel_stats": wheel_stats,
        "_motion": (t_im, w_s, alpha_s, ax_s, ay_s),
    }


def simulate_hanging_caster_ode(
    t: np.ndarray,
    w: np.ndarray,
    alpha: np.ndarray,
    ax: np.ndarray,
    ay: np.ndarray,
    kingpin_xy: tuple[float, float],
    theta0_rad: float,
    fric_nm: float,
    damp_nms: float,
    *,
    m_sw: float = 0.5,
    m_wh: float = 0.5,
    off_m: float = 0.045,
    wr_m: float = 0.0625,
    wt_m: float = 0.036,
) -> tuple[float, float, float]:
    """Exact 1-DOF hanging-caster rigid-body ODE about vertical kingpin Z axis.

    Uses exact RealRackParams inertia matching rolltainer_real_rack_sdf.py:
      sw_izz = m_sw * (0.090^2 + 0.065^2) / 12
      wh_izz = m_wh * (3*wr^2 + wt^2) / 12
      I_k = sw_izz + m_sw*(off/2)^2 + wh_izz + m_wh*off^2
      mL  = m_sw*(off/2) + m_wh*off
    Returns (range_deg, p99_speed_degps, max_speed_degps).
    """
    sw_izz = m_sw * (0.090**2 + 0.065**2) / 12.0
    wh_izz = m_wh * (3.0 * wr_m**2 + wt_m**2) / 12.0
    I_k = sw_izz + m_sw * (0.5 * off_m) ** 2 + wh_izz + m_wh * (off_m**2)
    mL = m_sw * (0.5 * off_m) + m_wh * off_m
    xk, yk = kingpin_xy

    # Integrate on uniform 5 ms grid (matches 200 Hz IMU resampling; I_k/c >= 0.04 s >> 0.005 s)
    dt_sub = 0.005
    n_steps = int((t[-1] - t[0]) / dt_sub)
    ts = t[0] + np.arange(n_steps + 1, dtype=np.float64) * dt_sub
    ws = np.interp(ts, t, w)
    als = np.interp(ts, t, alpha)
    axs = np.interp(ts, t, ax)
    ays = np.interp(ts, t, ay)

    # Acceleration of kingpin in robot frame: a_k = (ax - alpha*yk - w^2*xk, ay + alpha*xk - w^2*yk)
    # Wait: centripetal acceleration of kingpin is (-w^2*xk, -w^2*yk), so inertial pseudo-force on
    # trailing mass (at -L*(cos th, sin th) from kingpin) is F_inert = -m * a_k = m * (-ax + alpha*yk + w^2*xk, -ay - alpha*xk + w^2*yk).
    # Torque about kingpin: r_cm x F_inert = (-L cos th) * F_y - (-L sin th) * F_x
    #   = L * [ sin(th)*F_x - cos(th)*F_y ]
    #   = mL * [ sin(th)*(-ax + alpha*yk + w^2*xk) - cos(th)*(-ay - alpha*xk + w^2*yk) ]
    #   = mL * [ (-ax + alpha*yk + w^2*xk)*sin(th) + (ay + alpha*xk - w^2*yk)*cos(th) ]
    # Note: at constant w>0 with xk>0, yk=0, sin(th)>0 -> +w^2*xk*sin(th) pushes trailing mass OUTWARD (th -> pi, away from origin)!
    # Let's verify: if wheel trails behind kingpin at (-L, 0) (th=0), wheel is CLOSER to origin (r = xk - L), unstable!
    # At th=pi, wheel is at (+L, 0) (r = xk + L, farthest from origin), centrifugal force pulls it radially outward -> stable!
    # Check d/dth of (+w^2*xk*sin(th)) at th=pi: w^2*xk*cos(pi) = -w^2*xk < 0 -> STABLE at th=pi! Exact!
    fx_term = -axs + als * yk + (ws**2) * xk
    fy_term = ays + als * xk - (ws**2) * yk

    th = theta0_rad
    thd = 0.0
    th_min = th
    th_max = th
    speeds = np.empty(n_steps, dtype=np.float64)

    for k in range(n_steps):
        tau_ext = -I_k * als[k] + mL * (fx_term[k] * math.sin(th) + fy_term[k] * math.cos(th))
        if abs(thd) < 1e-4:
            if abs(tau_ext) <= fric_nm:
                thd = 0.0
                speeds[k] = 0.0
                continue
            tau_net = tau_ext - math.copysign(fric_nm, tau_ext)
            thdd = tau_net / I_k
            thd_new = thd + thdd * dt_sub
        else:
            tau_fric = math.copysign(fric_nm, thd) + damp_nms * thd
            thdd = (tau_ext - tau_fric) / I_k
            thd_new = thd + thdd * dt_sub
            # Stick if velocity crosses zero and external torque cannot break static friction
            if thd * thd_new <= 0.0 and abs(tau_ext) <= fric_nm:
                thd_new = 0.0
        thd = thd_new
        th += thd * dt_sub
        if th < th_min:
            th_min = th
        if th > th_max:
            th_max = th
        speeds[k] = abs(thd)

    return (
        math.degrees(th_max - th_min),
        float(math.degrees(np.percentile(speeds, 99))),
        float(math.degrees(np.max(speeds))),
    )


def evaluate_grid(
    rec_a: dict[str, Any],
    rec_c: dict[str, Any],
    frics: list[float],
    damps: list[float],
) -> list[dict[str, Any]]:
    # 4 corner kingpins in robot frame (real_rack carried at 90 deg, long side along Y or X)
    # In real 12-18 recordings, wheel_approx are at (~+/-0.25, +/-0.70) -> r_k = 0.74 m!
    corners = [(-0.25, 0.70), (0.25, 0.70), (0.25, -0.70), (-0.25, -0.70)]
    init_angles = [k * math.pi / 4.0 for k in range(8)]

    # Floor breakout force for 45 kg cart (4 casters)
    fn = (45.0 * 9.81) / 4.0
    w_crown = 0.0040
    tau_patch = 0.85 * fn * (w_crown * 0.5)

    rows = []
    for fric in frics:
        for damp in damps:
            res_row: dict[str, Any] = {
                "fric_nm": fric,
                "damp_nms": damp,
                "f_breakout_4_N": round(4.0 * (tau_patch + fric) / 0.045, 2),
            }
            for tag, rec in (("A_fit", rec_a), ("C_holdout", rec_c)):
                t, w, alpha, ax, ay = rec["_motion"]
                rngs = []
                p99s = []
                for cxy in corners:
                    for th0 in init_angles:
                        rg, p99, _mx = simulate_hanging_caster_ode(t, w, alpha, ax, ay, cxy, th0, fric, damp)
                        rngs.append(rg)
                        p99s.append(p99)
                ra = np.array(rngs)
                pa = np.array(p99s)
                res_row[tag] = {
                    "range_p25_deg": round(float(np.percentile(ra, 25)), 1),
                    "range_p50_deg": round(float(np.percentile(ra, 50)), 1),
                    "range_p75_deg": round(float(np.percentile(ra, 75)), 1),
                    "range_p90_deg": round(float(np.percentile(ra, 90)), 1),
                    "range_max_deg": round(float(np.max(ra)), 1),
                    "frac_under_20deg": round(float(np.mean(ra <= 20.0)), 3),
                    "p99_speed_p50_degps": round(float(np.percentile(pa, 50)), 1),
                    "p99_speed_max_degps": round(float(np.max(pa)), 1),
                }
            rows.append(res_row)
    return rows


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--rec-root",
        default=os.environ.get(
            "GAZEBO_SIM_ULAMR_RECORDINGS_DIR",
            str(Path(__file__).resolve().parents[3] / "sensor_recordings" / "ulamr_a600_vesc"),
        ),
    )
    ap.add_argument("--out-json", required=True)
    args = ap.parse_args()

    root = Path(args.rec_root)
    rec_a_dir = root / "sensor_recording_20261218T071643Z_rolltainer_pick_carry_drop"
    rec_c_dir = root / "sensor_recording_20261218T072346Z_rolltainer_loaded_carry_spin_fwd"

    seen_a = [(-0.18, 0.695), (0.33, 0.72), (0.40, -0.675), (-0.085, -0.707)]
    seen_c = [(-0.137, 0.665), (0.385, 0.673), (0.377, -0.703), (-0.107, -0.72)]

    rec_a = measure_real_recording("A_071643Z", rec_a_dir, (46.0, 117.5), seen_a)
    rec_c = measure_real_recording("C_072346Z", rec_c_dir, (0.0, 160.0), seen_c)

    frics = [0.006, 0.020, 0.030, 0.040, 0.050, 0.060, 0.070, 0.080, 0.095]
    damps = [0.012, 0.040, 0.080, 0.120, 0.180]
    grid = evaluate_grid(rec_a, rec_c, frics, damps)

    # Strip heavy motion arrays before JSON dump
    rec_a_out = {k: v for k, v in rec_a.items() if k != "_motion"}
    rec_c_out = {k: v for k, v in rec_c.items() if k != "_motion"}
    out = {"real_A_fit": rec_a_out, "real_C_holdout": rec_c_out, "ode_grid": grid}
    Path(args.out_json).write_text(json.dumps(out, indent=2), encoding="utf-8")

    print("=== REAL RECORDING MOTION & HANGING CASTER DRIFT ===")
    for r in (rec_a_out, rec_c_out):
        print(f"\n{r['name']} ({r['duration_s']} s): cum_yaw={r['cum_yaw_turned_deg']} deg, "
              f"v_max={r['v_max_mps']} m/s, w_max/p95/p99={r['w_max_radps']}/{r['w_p95_radps']}/{r['w_p99_radps']} rad/s, "
              f"alpha_max/p99={r['alpha_max_radps2']}/{r['alpha_p99_radps2']} rad/s^2, corr_w={r['imu_vs_wheel_w_corr']}")
        for wk, wv in r["wheel_stats"].items():
            print(f"  {wk}: bins={wv['n_5s_bins']} pca_range={wv['pca_range_deg']} deg (max 5s step={wv['pca_max_5s_step_deg']} deg) "
                  f"| centroid_span={wv['centroid_span_mm']} mm (implied={wv['implied_angle_from_chord_deg']} deg)")

    print("\n=== ODE GRID (A_fit vs C_holdout; 4 corners x 8 initial headings = 32 trajectories) ===")
    print(f"{'fric':>6s} {'damp':>6s} {'F_brk':>6s} | {'A p25/p50/p75/max':>22s} {'A<20':>5s} {'A p99v':>6s} | {'C p25/p50/p75/max':>22s} {'C<20':>5s} {'C p99v':>6s}")
    for g in grid:
        a = g["A_fit"]
        c = g["C_holdout"]
        print(f"{g['fric_nm']:6.3f} {g['damp_nms']:6.3f} {g['f_breakout_4_N']:5.1f}N | "
              f"{a['range_p25_deg']:5.1f}/{a['range_p50_deg']:5.1f}/{a['range_p75_deg']:5.1f}/{a['range_max_deg']:5.1f} "
              f"{a['frac_under_20deg']:5.2f} {a['p99_speed_p50_degps']:6.1f} | "
              f"{c['range_p25_deg']:5.1f}/{c['range_p50_deg']:5.1f}/{c['range_p75_deg']:5.1f}/{c['range_max_deg']:5.1f} "
              f"{c['frac_under_20deg']:5.2f} {c['p99_speed_p50_degps']:6.1f}")


if __name__ == "__main__":
    main()
