#!/usr/bin/env python3
"""Verify simulator sensor & wheel model parameters against real-robot ADSR v1 recordings.

Client-agnostic checker: pass --recordings-dir pointing to a directory containing one or more
ADSR v1 recording folders (e.g., *_idle_still, *_spin_in_place, *_fwd_bwd, *_random_moving).
Measures real IMU noise/scale/drift/monotonicity, wheel standstill noise & coasting deceleration,
and 2D LiDAR range noise/edge amplification/outliers/angular sweep distortion, then validates
that the configured simulator model parameters lie within physically grounded envelopes.

Binary field-order note (ADSR v1 vs legacy slam_data scan_raw0.bin):
  - ADSR v1 lidar0/*.adsr payload (offset 128: uint32x3 = nr, ni, na; arrays start at offset 140)
    stores [ranges_m (nr x f32), intensities (ni x f32), angles_rad (na x f32)].
  - Legacy slam_data_*/pointcloud_odom/*/scan_raw0.bin (offset 164: uint32x3 = nr, na, ni; arrays
    start at offset 176) stores [ranges_m (nr x f32), angles_rad (na x f32), intensities (ni x f32)]
    — angles and intensities are swapped relative to ADSR v1. Do not read scan_raw0.bin with an
    ADSR array-order assumption.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import struct
import sys
from typing import Any, Optional

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
G_STD_MPS2 = 9.80665


@dataclass
class ImuMetrics:
    samples: int
    duration_s: float
    rate_hz: float
    dt_mean_ms: float
    dt_std_ms: float
    non_monotonic_count: int
    accel_mag_mean_mps2: float
    accel_scale_est: float
    accel_wn_mps2: tuple[float, float, float]
    gyro_wn_rad_s: tuple[float, float, float]
    gyro_z_1s_drift_std_rad_s: float


@dataclass
class MotorMetrics:
    samples: int
    duration_s: float
    rate_hz: float
    standstill_max_abs_vel_rad_s: float
    standstill_pos_drift_rad: float
    coast_decel_samples_rad_s2: list[float]
    spin_stop_post_max_vel_rad_s: Optional[float]


@dataclass
class LidarMetrics:
    device_id: str
    scans: int
    beams: int
    rate_hz: float
    active_sweep_ms: float
    raw_dropout_frac: float
    stable_temporal_dropout_frac: float
    smooth_med_std_m: float
    edge_med_std_m: float
    outlier_rate_frac: float
    peak_spin_sweep_deg: Optional[float]


def read_adsr_records(stream_dir: Path) -> list[tuple[int, int, int, int, bytes]]:
    """Read all valid records from ADSR v1 segment files in stream_dir."""
    if not stream_dir.is_dir():
        return []
    records: list[tuple[int, int, int, int, bytes]] = []
    for fpath in sorted(stream_dir.glob("*.adsr")):
        data = fpath.read_bytes()
        if len(data) < 64 or data[:4] != b"ADSR":
            continue
        off = 64
        while off + 40 <= len(data):
            plen, _crc, seq, h_steady, h_wall, flags, _res = struct.unpack_from("<IIQqqII", data, off)
            if plen == 0xFFFFFFFF:
                break
            off += 40
            if off + plen > len(data):
                break
            records.append((seq, h_steady, h_wall, flags, data[off : off + plen]))
            off += plen
    return records


def measure_imu_stream(stream_dir: Path) -> Optional[ImuMetrics]:
    recs = read_adsr_records(stream_dir)
    if len(recs) < 4:
        return None
    rows = [struct.unpack_from("<6d3qQ4dBB", pay, 0) for _, _, _, _, pay in recs if len(pay) == 128]
    if len(rows) < 4:
        return None
    ax = np.array([r[0] for r in rows], dtype=np.float64)
    ay = np.array([r[1] for r in rows], dtype=np.float64)
    az = np.array([r[2] for r in rows], dtype=np.float64)
    gx = np.array([r[3] for r in rows], dtype=np.float64)
    gy = np.array([r[4] for r in rows], dtype=np.float64)
    gz = np.array([r[5] for r in rows], dtype=np.float64)
    stamps = np.array([r[6] for r in rows], dtype=np.int64)
    diffs = np.diff(stamps)
    non_mono = int(np.sum(diffs <= 0))
    dt_ms = diffs * 1e-6
    dur_s = float(max((stamps[-1] - stamps[0]) * 1e-9, 1e-6))
    rate_hz = float(len(rows)) / dur_s
    amag = float(np.mean(np.sqrt(ax * ax + ay * ay + az * az)))
    inv_sqrt2 = 1.0 / math.sqrt(2.0)
    win = max(1, int(round(rate_hz)))
    n_win = len(rows) // win
    gz_1s_std = float(np.std([gz[k * win : (k + 1) * win].mean() for k in range(n_win)])) if n_win >= 2 else 0.0
    return ImuMetrics(
        samples=len(rows),
        duration_s=dur_s,
        rate_hz=rate_hz,
        dt_mean_ms=float(np.mean(dt_ms)),
        dt_std_ms=float(np.std(dt_ms)),
        non_monotonic_count=non_mono,
        accel_mag_mean_mps2=amag,
        accel_scale_est=amag / G_STD_MPS2,
        accel_wn_mps2=(
            float(np.std(np.diff(ax)) * inv_sqrt2),
            float(np.std(np.diff(ay)) * inv_sqrt2),
            float(np.std(np.diff(az)) * inv_sqrt2),
        ),
        gyro_wn_rad_s=(
            float(np.std(np.diff(gx)) * inv_sqrt2),
            float(np.std(np.diff(gy)) * inv_sqrt2),
            float(np.std(np.diff(gz)) * inv_sqrt2),
        ),
        gyro_z_1s_drift_std_rad_s=gz_1s_std,
    )


def measure_motor_stream(stream_dir: Path, is_idle: bool = False) -> Optional[MotorMetrics]:
    recs = read_adsr_records(stream_dir)
    if len(recs) < 4:
        return None
    t_list, tl_list, tr_list, lv_list, rv_list, lp_list, rp_list = [], [], [], [], [], [], []
    for _, _, _, _, pay in recs:
        if len(pay) < 144:
            continue
        _tick, t_us, _vi, _wi, _vc, _wc, tl, tr = struct.unpack_from("<Qq6d", pay, 0)
        lp, lv, _lts, _lf, _ls = struct.unpack_from("<ddqIH", pay, 64)
        rp, rv, _rts, _rf, _rs = struct.unpack_from("<ddqIH", pay, 96)
        t_list.append(t_us * 1e-6)
        tl_list.append(tl)
        tr_list.append(tr)
        lv_list.append(lv)
        rv_list.append(rv)
        lp_list.append(lp)
        rp_list.append(rp)
    if len(t_list) < 4:
        return None
    t = np.array(t_list, dtype=np.float64)
    t -= t[0]
    tl = np.array(tl_list, dtype=np.float64)
    tr = np.array(tr_list, dtype=np.float64)
    lv = np.array(lv_list, dtype=np.float64)
    rv = np.array(rv_list, dtype=np.float64)
    lp = np.array(lp_list, dtype=np.float64)
    rp = np.array(rp_list, dtype=np.float64)
    dur_s = float(max(t[-1], 1e-6))
    rate_hz = float(len(t)) / dur_s

    standstill_vel = float(max(np.max(np.abs(lv)), np.max(np.abs(rv)))) if is_idle else 0.0
    standstill_pos = float(max(np.max(np.abs(lp - lp[0])), np.max(np.abs(rp - rp[0])))) if is_idle else 0.0

    coast_decels: list[float] = []
    spin_post_max: Optional[float] = None
    active = (np.abs(tl) > 0.5) | (np.abs(tr) > 0.5)
    min_hold = min(40, max(5, len(t) // 4))
    for i in range(1, len(t) - min_hold):
        if active[i - 1] and (not active[i]) and bool(np.all(~active[i : i + min_hold])):
            v0l, v0r = float(lv[i]), float(rv[i])
            if max(abs(v0l), abs(v0r)) < 2.0:
                continue
            stop_idx = None
            for k in range(i + 1, min(len(t), i + 150)):
                if abs(float(tl[k])) >= 1e-3 or abs(float(tr[k])) >= 1e-3:
                    break
                if abs(lv[k]) < 0.05 and abs(rv[k]) < 0.05:
                    stop_idx = k
                    break
            if stop_idx is None:
                continue
            is_spin = (abs(v0l + v0r) < 0.5 * max(abs(v0l), abs(v0r))) and (abs(v0r - v0l) > 2.0)
            sl = np.abs(lv[i:stop_idx]) > 1.0
            sr = np.abs(rv[i:stop_idx]) > 1.0
            if not is_spin and int(sl.sum()) >= 3 and int(sr.sum()) >= 3:
                al = abs(float(np.polyfit(t[i:stop_idx][sl] - t[i], lv[i:stop_idx][sl], 1)[0]))
                ar = abs(float(np.polyfit(t[i:stop_idx][sr] - t[i], rv[i:stop_idx][sr], 1)[0]))
                coast_decels.append(0.5 * (al + ar))
            if is_spin:
                # Only evaluate post-stop settling while target command remains strictly zero.
                post_end = stop_idx
                while (
                    post_end < min(len(t), stop_idx + 25)
                    and abs(float(tl[post_end])) < 1e-3
                    and abs(float(tr[post_end])) < 1e-3
                ):
                    post_end += 1
                if post_end > stop_idx:
                    post_v = float(max(np.max(np.abs(lv[stop_idx:post_end])), np.max(np.abs(rv[stop_idx:post_end]))))
                    spin_post_max = post_v if spin_post_max is None else max(spin_post_max, post_v)

    return MotorMetrics(
        samples=len(t),
        duration_s=dur_s,
        rate_hz=rate_hz,
        standstill_max_abs_vel_rad_s=standstill_vel,
        standstill_pos_drift_rad=standstill_pos,
        coast_decel_samples_rad_s2=coast_decels,
        spin_stop_post_max_vel_rad_s=spin_post_max,
    )


def measure_lidar_stream(
    stream_dir: Path,
    device_id: str,
    is_idle: bool = False,
    imu_dir: Optional[Path] = None,
) -> Optional[LidarMetrics]:
    recs = read_adsr_records(stream_dir)
    if len(recs) < 4:
        return None
    scans = []
    scan_angles: list[Optional[np.ndarray]] = []
    scan_meta: list[tuple[float, float]] = []
    hs_list = []
    t_inc = 0.0
    for _, hs, _, _, pay in recs:
        if len(pay) < 140:
            continue
        ang_min, _ang_max, ang_inc = struct.unpack_from("<3f", pay, 96)
        t_inc = float(struct.unpack_from("<f", pay, 112)[0])
        n_r, n_i, n_a = struct.unpack_from("<3I", pay, 128)
        if len(pay) < 140 + n_r * 4 or n_r == 0:
            continue
        ranges = np.frombuffer(pay, dtype=np.float32, count=n_r, offset=140).copy()
        angles: Optional[np.ndarray] = None
        ang_off = 140 + (n_r + n_i) * 4
        if n_a == n_r and len(pay) >= ang_off + n_a * 4:
            angles = np.frombuffer(pay, dtype=np.float32, count=n_a, offset=ang_off).copy()
        scans.append(ranges)
        scan_angles.append(angles)
        scan_meta.append((float(ang_min), float(ang_inc)))
        hs_list.append(hs)
    if len(scans) < 4:
        return None

    lengths = {len(s) for s in scans}
    if len(lengths) == 1:
        r_mat = np.stack(scans, axis=0)
    else:
        # Variable-beam scanners (e.g., free-running STL-27L) bin onto a uniform angular grid.
        n_bins = int(round(float(np.median([len(s) for s in scans]))))
        n_bins = max(360, n_bins)
        r_mat = np.zeros((len(scans), n_bins), dtype=np.float32)
        two_pi = 2.0 * math.pi
        for row_idx, (ranges, angles, (ang_min, ang_inc)) in enumerate(zip(scans, scan_angles, scan_meta)):
            if angles is not None:
                ang = angles.astype(np.float64)
            else:
                step = ang_inc if abs(ang_inc) > 1e-9 else (two_pi / float(len(ranges)))
                ang = ang_min + np.arange(len(ranges), dtype=np.float64) * step
            bins = np.floor((np.mod(ang, two_pi) / two_pi) * n_bins).astype(np.int64) % n_bins
            r_mat[row_idx, bins] = ranges
    n_scans, n_beams = r_mat.shape
    hs_arr = np.array(hs_list, dtype=np.int64)
    dur_s = float(max((hs_arr[-1] - hs_arr[0]) * 1e-9, 1e-6))
    rate_hz = float(n_scans - 1) / dur_s
    active_sweep_ms = abs(t_inc) * float(max(1, n_beams - 1)) * 1e3
    valid = np.isfinite(r_mat) & (r_mat > 0.05) & (r_mat < 25.0)
    raw_dropout = float(1.0 - np.mean(valid))

    stable_drop = 0.0
    smooth_med_std = 0.0
    edge_med_std = 0.0
    outlier_frac = 0.0
    if is_idle:
        beam_valid_frac = np.mean(valid, axis=0)
        stable_idx = np.where(beam_valid_frac >= 0.90)[0]
        nv = np.where(beam_valid_frac >= 0.95)[0]
        if nv.size > 0:
            stable_drop = float(1.0 - np.mean(valid[:, nv]))
        med_scan = np.array([float(np.median(r_mat[valid[:, j], j])) if valid[:, j].any() else 0.0 for j in range(n_beams)])
        smooth_stds, edge_stds, out_rates = [], [], []
        for j in stable_idx:
            vals = r_mat[valid[:, j], j]
            med = float(np.median(vals))
            mad_std = 1.4826 * float(np.median(np.abs(vals - med)))
            s_raw = float(np.std(vals))
            out_rates.append(float(np.mean(np.abs(vals - med) > max(4.0 * mad_std, 0.015))))
            is_edge = (
                (j > 0 and med_scan[j - 1] > 0.05 and abs(med_scan[j - 1] - med_scan[j]) >= 0.25)
                or (j + 1 < n_beams and med_scan[j + 1] > 0.05 and abs(med_scan[j + 1] - med_scan[j]) >= 0.25)
            )
            if is_edge:
                edge_stds.append(s_raw)
            else:
                smooth_stds.append(s_raw)
        if smooth_stds:
            smooth_med_std = float(np.median(smooth_stds))
        if edge_stds:
            edge_med_std = float(np.median(edge_stds))
        if out_rates:
            outlier_frac = float(np.mean(out_rates))

    peak_spin_deg: Optional[float] = None
    if imu_dir is not None and imu_dir.is_dir():
        imu_recs = read_adsr_records(imu_dir)
        if imu_recs:
            gz_vals = np.array([struct.unpack_from("<d", p, 40)[0] for _, _, _, _, p in imu_recs if len(p) == 128])
            if gz_vals.size > 0:
                peak_wz = float(np.max(np.abs(gz_vals)))
                peak_spin_deg = math.degrees(peak_wz * (active_sweep_ms * 1e-3))

    return LidarMetrics(
        device_id=device_id,
        scans=n_scans,
        beams=n_beams,
        rate_hz=rate_hz,
        active_sweep_ms=active_sweep_ms,
        raw_dropout_frac=raw_dropout,
        stable_temporal_dropout_frac=stable_drop,
        smooth_med_std_m=smooth_med_std,
        edge_med_std_m=edge_med_std,
        outlier_rate_frac=outlier_frac,
        peak_spin_sweep_deg=peak_spin_deg,
    )


def load_sim_model_defaults(model: str = "lifter_amr", repo_root: Path = REPO_ROOT) -> dict[str, float]:
    """Parse key robot model parameters from launch_defaults.yaml and model.yaml without PyYAML dependency."""
    defaults: dict[str, float] = {}
    ld_path = repo_root / "models" / model / "launch_defaults.yaml"
    for line in ld_path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#") or ":" not in s:
            continue
        k, v = s.split(":", 1)
        v = v.strip().strip('"').strip("'")
        try:
            defaults[k.strip()] = float(v)
        except ValueError:
            pass
    my_path = repo_root / "models" / model / "model.yaml"
    for line in my_path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        for key in ("default_stop_decel_rad_s2", "range_noise_std_m", "range_noise_per_m", "rate_hz", "beams"):
            if s.startswith(f"{key}:"):
                val = s.split(":", 1)[1].strip()
                try:
                    defaults.setdefault(key, float(val))
                except ValueError:
                    pass
    return defaults


def load_sim_lifter_defaults(repo_root: Path = REPO_ROOT) -> dict[str, float]:
    return load_sim_model_defaults("lifter_amr", repo_root)


def evaluate_fidelity(
    recordings_dir: Path,
    repo_root: Path = REPO_ROOT,
    model: str = "lifter_amr",
) -> tuple[bool, dict[str, Any]]:
    sim_cfg = load_sim_model_defaults(model, repo_root)
    failures: list[str] = []
    report: dict[str, Any] = {"sim_defaults": sim_cfg, "recordings": {}, "checks": [], "failures": failures}

    rec_dirs = sorted(p for p in recordings_dir.iterdir() if p.is_dir() and (p / "manifest.json").is_file())
    if not rec_dirs:
        failures.append(f"No ADSR recordings with manifest.json found under {recordings_dir}")
        return False, report

    def check(name: str, ok: bool, detail: str) -> None:
        report["checks"].append({"name": name, "ok": ok, "detail": detail})
        if not ok:
            failures.append(f"{name}: {detail}")

    for rdir in rec_dirs:
        name = rdir.name
        is_idle = "idle" in name.lower()
        is_spin = "spin" in name.lower()
        entry: dict[str, Any] = {}

        imu_m = measure_imu_stream(rdir / "imu")
        if imu_m is not None:
            entry["imu"] = asdict(imu_m)
            check(f"{name}.imu_monotonic", imu_m.non_monotonic_count == 0, f"non_mono={imu_m.non_monotonic_count}")
            if is_idle:
                sim_a = sim_cfg.get("imu_accel_noise_std_mps2", 0.00516)
                sim_g = sim_cfg.get("imu_gyro_noise_std_rad_s", 0.000527)
                sim_as = sim_cfg.get("imu_accel_scale", 1.0353)
                mean_a_wn = sum(imu_m.accel_wn_mps2) / 3.0
                mean_g_wn = sum(imu_m.gyro_wn_rad_s) / 3.0
                check(
                    f"{name}.imu_accel_wn",
                    0.5 * sim_a <= mean_a_wn <= 2.0 * sim_a,
                    f"real={mean_a_wn:.5f} vs sim={sim_a:.5f} m/s^2",
                )
                check(
                    f"{name}.imu_gyro_wn",
                    0.5 * sim_g <= mean_g_wn <= 2.0 * sim_g,
                    f"real={mean_g_wn:.6f} vs sim={sim_g:.6f} rad/s",
                )
                check(
                    f"{name}.imu_accel_scale",
                    abs(imu_m.accel_scale_est - sim_as) <= 0.02,
                    f"real={imu_m.accel_scale_est:.4f} vs sim={sim_as:.4f}",
                )

        mot_m = measure_motor_stream(rdir / "motor", is_idle=is_idle)
        if mot_m is not None:
            entry["motor"] = asdict(mot_m)
            if is_idle:
                check(
                    f"{name}.wheel_standstill_vel",
                    mot_m.standstill_max_abs_vel_rad_s < 0.05,
                    f"max_abs_vel={mot_m.standstill_max_abs_vel_rad_s:.6f} rad/s",
                )
                check(
                    f"{name}.wheel_standstill_drift",
                    mot_m.standstill_pos_drift_rad < 0.005,
                    f"pos_drift={mot_m.standstill_pos_drift_rad:.6f} rad",
                )
            if mot_m.coast_decel_samples_rad_s2:
                med_decel = float(np.median(mot_m.coast_decel_samples_rad_s2))
                sim_decel = sim_cfg.get("default_stop_decel_rad_s2", 10.0)
                check(
                    f"{name}.wheel_coast_decel",
                    0.6 * sim_decel <= med_decel <= 1.4 * sim_decel,
                    f"real_med={med_decel:.2f} vs sim={sim_decel:.2f} rad/s^2",
                )
            if mot_m.spin_stop_post_max_vel_rad_s is not None:
                check(
                    f"{name}.wheel_spin_stop_settle",
                    mot_m.spin_stop_post_max_vel_rad_s < 0.15,
                    f"post_max_vel={mot_m.spin_stop_post_max_vel_rad_s:.4f} rad/s",
                )

        for lid in ("lidar0", "lidar1"):
            lm = measure_lidar_stream(rdir / lid, lid, is_idle=is_idle, imu_dir=(rdir / "imu") if is_spin else None)
            if lm is None:
                continue
            entry[lid] = asdict(lm)
            if is_idle and lm.smooth_med_std_m > 0.0:
                sim_sig = sim_cfg.get("lidar_noise_std_m", 0.003)
                check(
                    f"{name}.{lid}_smooth_noise",
                    0.5 * sim_sig <= lm.smooth_med_std_m <= 2.0 * sim_sig,
                    f"real_smooth_med={lm.smooth_med_std_m * 1e3:.2f}mm vs sim={sim_sig * 1e3:.2f}mm",
                )
                if lm.edge_med_std_m > 0.0:
                    check(
                        f"{name}.{lid}_edge_amplification",
                        lm.edge_med_std_m >= 1.2 * lm.smooth_med_std_m,
                        f"edge={lm.edge_med_std_m * 1e3:.2f}mm vs smooth={lm.smooth_med_std_m * 1e3:.2f}mm",
                    )
            if is_spin and lm.peak_spin_sweep_deg is not None:
                check(
                    f"{name}.{lid}_spin_sweep_distortion",
                    lm.peak_spin_sweep_deg >= 0.5,
                    f"peak_sweep_rot={lm.peak_spin_sweep_deg:.2f} deg",
                )

        report["recordings"][name] = entry

    return len(failures) == 0, report


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recordings-dir", type=Path, required=True, help="Directory with ADSR recording folders")
    parser.add_argument("--model", type=str, default="lifter_amr", help="Simulator robot model stem (default: lifter_amr)")
    parser.add_argument("--json-out", type=Path, default=None, help="Optional JSON report output path")
    args = parser.parse_args(argv)

    ok, report = evaluate_fidelity(args.recordings_dir, model=args.model)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for chk in report["checks"]:
        tag = "PASS" if chk["ok"] else "FAIL"
        print(f"[{tag}] {chk['name']}: {chk['detail']}")
    print(f"Fidelity summary: {sum(1 for c in report['checks'] if c['ok'])}/{len(report['checks'])} checks passed")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
