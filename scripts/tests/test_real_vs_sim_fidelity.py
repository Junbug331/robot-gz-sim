#!/usr/bin/env python3
"""Unit tests for real-vs-sim fidelity checker, upgraded GPU LiDAR composer, and LDS-03 preset."""

from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
CHECKS_DIR = REPO_ROOT / "scripts" / "checks"
BRIDGE_SCRIPTS_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
MODELS_DIR = REPO_ROOT / "models"

for p in (str(CHECKS_DIR), str(BRIDGE_SCRIPTS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import check_real_vs_sim_fidelity as fidelity  # noqa: E402
import gpu_lidar_swept_composer as glc  # noqa: E402


def _write_adsr_file(path: Path, stream_id: str, codec_id: str, payloads: list[tuple[int, bytes]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    sid_b = stream_id.encode("ascii")[:23].ljust(24, b"\x00")
    cid_b = codec_id.encode("ascii")[:23].ljust(24, b"\x00")
    buf = bytearray(struct.pack("<4sIII24s24s", b"ADSR", 1, 1, 1, sid_b, cid_b))
    for seq, (hs_ns, pay) in enumerate(payloads):
        buf += struct.pack("<IIQqqII", len(pay), 0, seq, hs_ns, hs_ns, 0, 0)
        buf += pay
    buf += struct.pack("<IIQqq4sI", 0xFFFFFFFF, 0, len(payloads), 0, 0, b"ADSE", 0)
    path.write_bytes(bytes(buf))


def _make_synthetic_idle_recording(rec_dir: Path, non_monotonic_imu: bool = False) -> None:
    rec_dir.mkdir(parents=True, exist_ok=True)
    (rec_dir / "manifest.json").write_text(json.dumps({"format_version": 1, "io_error": False}), encoding="utf-8")
    rng = np.random.default_rng(2026)

    # 1. IMU: 106.28 Hz, WT901 white noise & 1.0353g scale
    dt_ns = int(round(1e9 / 106.28))
    imu_rows = []
    for k in range(400):
        t_ns = 1_000_000_000 + k * dt_ns
        if non_monotonic_imu and k == 50:
            t_ns -= dt_ns * 2
        ax = float(rng.normal(0.0, 0.00516))
        ay = float(rng.normal(0.0, 0.00516))
        az = float(10.153 + rng.normal(0.0, 0.00516))
        gx = float(rng.normal(0.0, 0.000527))
        gy = float(rng.normal(0.0, 0.000527))
        gz = float(rng.normal(0.0, 0.000527))
        pay = struct.pack("<6d3qQ4dBB", ax, ay, az, gx, gy, gz, t_ns, t_ns, 0, k, 1.0, 0.0, 0.0, 0.0, 0, 1)
        pay += b"\x00" * (128 - len(pay))
        imu_rows.append((t_ns, pay))
    _write_adsr_file(rec_dir / "imu" / "imu_000001.adsr", "imu", "imu.sample", imu_rows)

    # 2. Motor: 50 Hz standstill
    mot_rows = []
    for k in range(150):
        t_ns = 1_000_000_000 + k * 20_000_000
        t_us = t_ns // 1000
        lv = float(rng.normal(0.0, 0.0001))
        rv = float(rng.normal(0.0, 0.0001))
        pay = bytearray(144)
        struct.pack_into("<Qq6d", pay, 0, k, t_us, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        struct.pack_into("<ddqIH", pay, 64, 0.0, lv, t_us, 0, 0)
        struct.pack_into("<ddqIH", pay, 96, 0.0, rv, t_us, 0, 0)
        mot_rows.append((t_ns, bytes(pay)))
    _write_adsr_file(rec_dir / "motor" / "motor_000001.adsr", "motor", "motor.tick", mot_rows)

    # 3. LiDAR0: 15 Hz, 811 beams, 3 mm smooth noise + 12 mm edge noise around beam 400
    lidar_rows = []
    base = np.full(811, 3.0, dtype=np.float32)
    base[400:] = 5.0
    for k in range(40):
        t_ns = 1_000_000_000 + k * 66_666_667
        r = base + rng.normal(0.0, 0.003, size=811).astype(np.float32)
        r[399] += float(rng.normal(0.0, 0.015))
        r[400] += float(rng.normal(0.0, 0.015))
        hdr = bytearray(140)
        struct.pack_into("<3d", hdr, 0, float(t_ns // 1000), 15.0, 16200.0)
        struct.pack_into("<fIHHB", hdr, 112, 61.728e-6, 0, k, 811, 0)
        struct.pack_into("<3I", hdr, 128, 811, 0, 0)
        lidar_rows.append((t_ns, bytes(hdr) + r.tobytes()))
    _write_adsr_file(rec_dir / "lidar0" / "lidar0_000001.adsr", "lidar0", "lidar.scan", lidar_rows)


class RealVsSimFidelityTests(unittest.TestCase):
    def test_synthetic_recording_passes_and_non_monotonic_imu_fails(self) -> None:
        with tempfile.TemporaryDirectory(prefix="fidelity_test_") as tmp:
            root = Path(tmp)
            _make_synthetic_idle_recording(root / "sensor_recording_idle_still", non_monotonic_imu=False)
            ok, report = fidelity.evaluate_fidelity(root, REPO_ROOT)
            self.assertTrue(ok, f"expected fidelity pass, got failures: {report['failures']}")
            self.assertGreaterEqual(len(report["checks"]), 7)

            bad_root = Path(tmp) / "bad"
            _make_synthetic_idle_recording(bad_root / "sensor_recording_idle_still", non_monotonic_imu=True)
            ok_bad, report_bad = fidelity.evaluate_fidelity(bad_root, REPO_ROOT)
            self.assertFalse(ok_bad)
            self.assertTrue(any("imu_monotonic" in f for f in report_bad["failures"]))

    def test_variable_beam_count_stl27l_recording_bins_cleanly_for_trolley_cart(self) -> None:
        with tempfile.TemporaryDirectory(prefix="fidelity_var_beams_") as tmp:
            rec_dir = Path(tmp) / "sensor_recording_idle_still"
            rec_dir.mkdir(parents=True, exist_ok=True)
            (rec_dir / "manifest.json").write_text(json.dumps({"format_version": 1, "io_error": False}), encoding="utf-8")
            rng = np.random.default_rng(1216)

            # Variable beam counts (2177..2188 like real free-running STL-27L)
            lidar_rows = []
            for k, n_b in enumerate((2177, 2180, 2182, 2185, 2188, 2181, 2179, 2184)):
                t_ns = 1_000_000_000 + k * 101_061_142
                ang = np.linspace(0.0, 2.0 * math.pi, n_b, endpoint=False, dtype=np.float32)
                r = np.full(n_b, 2.0, dtype=np.float32) + rng.normal(0.0, 0.0018, size=n_b).astype(np.float32)
                r[n_b // 2 :] += 2.0
                hdr = bytearray(140)
                struct.pack_into("<3d", hdr, 0, float(t_ns // 1000), 9.895, 21600.0)
                struct.pack_into("<3f", hdr, 96, 0.0, float(2.0 * math.pi), float(2.0 * math.pi / n_b))
                struct.pack_into("<fIHHB", hdr, 112, 46.296e-6, 0, k, n_b, 0)
                struct.pack_into("<3I", hdr, 128, n_b, 0, n_b)
                lidar_rows.append((t_ns, bytes(hdr) + r.tobytes() + ang.tobytes()))
            _write_adsr_file(rec_dir / "lidar0" / "lidar0_000001.adsr", "lidar0", "lidar.scan", lidar_rows)

            ok, report = fidelity.evaluate_fidelity(Path(tmp), REPO_ROOT, model="trolley_cart")
            self.assertTrue(ok, f"variable-beam STL-27L failed: {report['failures']}")
            lm = report["recordings"]["sensor_recording_idle_still"]["lidar0"]
            self.assertAlmostEqual(lm["rate_hz"], 9.895, places=2)
            self.assertGreater(lm["smooth_med_std_m"], 0.0)

    def test_gpu_lidar_composer_grazing_clutter_and_sim_rate_scaler(self) -> None:
        est = glc.SimRateEstimator()
        # Simulate RTF = 0.5 (sim advances 5 ms per 10 ms host time).
        r = 1.0
        for step in range(15):
            r = est.update(1_000_000_000 + step * 5_000_000, 10_000_000_000 + step * 10_000_000)
        self.assertAlmostEqual(r, 0.5, places=3)
        self.assertEqual(glc.scale_scan_duration_ns_for_host_clock(50_000_000, r), 100_000_000)
        scaled_offs = glc.scale_beam_offsets_us_for_host_clock(np.array([0, 25000, 50000], dtype=np.int32), r)
        np.testing.assert_array_equal(scaled_offs, np.array([0, 50000, 100000], dtype=np.int32))

        # Pause holds rate cleanly without NaN or divide-by-zero.
        r_pause = est.update(1_000_000_000 + 14 * 5_000_000, 10_000_000_000 + 20 * 10_000_000)
        self.assertAlmostEqual(r_pause, 0.5, places=3)

        # Grazing scatter and stray clutter perturb oblique wall + inject near-field clutter.
        cfg = glc.ComposerConfig(
            num_beams=360,
            fov_min_deg=-180.0,
            fov_max_deg=180.0,
            scan_rate_hz=10.0,
            sub_sweeps_per_rev=1,
            range_bias_rw_std=0.0,
            range_noise_per_m=0.0,
            heavy_tail_prob=0.0,
            burst_dropout_prob=0.0,
            grazing_noise_scale_m=0.01,
            grazing_grad_threshold=0.2,
            stray_clutter_prob=0.10,
            stray_clutter_min_range_m=0.3,
            stray_clutter_max_range_m=1.5,
            seed=77,
        )
        comp = glc.RollingShutterLidarComposer(cfg)
        raw = np.full(360, 6.0, dtype=np.float32)
        out = comp.ingest_subscan(1_000_000_000, raw, -math.pi, 2.0 * math.pi / 360.0)
        assert out is not None
        clutter_hits = int(np.sum((out.ranges_m >= 0.3) & (out.ranges_m <= 1.5)))
        self.assertGreater(clutter_hits, 10)

    def test_lds03_preset_in_xacro_and_tb3_models(self) -> None:
        macro_text = (MODELS_DIR / "common" / "tb3_lidar_2d.urdf.xacro").read_text(encoding="utf-8")
        self.assertIn("lds_03", macro_text)
        for tb3 in ("tb3_pi_omx", "tb3_pi_so101", "tb3_burger_omx"):
            yaml_text = (MODELS_DIR / tb3 / "model.yaml").read_text(encoding="utf-8")
            self.assertIn("lds_03", yaml_text, f"{tb3}/model.yaml missing lds_03")

        xacro_bin = shutil.which("xacro")
        if not xacro_bin:
            return
        for backend in ("swept", "gpu_lidar"):
            proc = subprocess.run(
                [
                    xacro_bin,
                    str(MODELS_DIR / "tb3_pi_omx" / "tb3_pi_omx.urdf.xacro"),
                    "lidar_model:=lds_03",
                    f"lidar_backend:={backend}",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            root = ET.fromstring(proc.stdout)
            if backend == "swept":
                plug = root.find(".//plugin[@filename='libSweptLidarPlugin.so']")
                assert plug is not None
                self.assertEqual(plug.findtext("num_beams"), "400")
                self.assertAlmostEqual(float(plug.findtext("scan_rate_hz") or "0"), 10.0)
                self.assertAlmostEqual(float(plug.findtext("min_range_m") or "0"), 0.05)
                self.assertAlmostEqual(float(plug.findtext("max_range_m") or "0"), 12.0)
                self.assertAlmostEqual(float(plug.findtext("range_noise_std_m") or "0"), 0.010)
                self.assertAlmostEqual(float(plug.findtext("range_noise_per_m") or "0"), 0.003)
            else:
                gpu = root.find(".//sensor[@type='gpu_lidar']")
                assert gpu is not None
                self.assertEqual(gpu.findtext(".//horizontal/samples"), "400")
                # Raw OGRE2 near clip (0.036 m) clears lds.stl (32.2 mm) while catching the arm column
                # (45.2 mm); gpu_lidar_swept_composer enforces the 0.05 m LDS-03 min_range_m.
                self.assertAlmostEqual(float(gpu.findtext(".//range/min") or "0"), 0.036)
                self.assertAlmostEqual(float(gpu.findtext(".//range/max") or "0"), 12.0)


if __name__ == "__main__":
    unittest.main()
