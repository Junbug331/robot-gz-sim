#!/usr/bin/env python3
"""Unit & contract tests for Batch 1 (lifter_rig_1230 preset, turning-point offset, and 5-node demo worlds)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts" / "lib"))
sys.path.insert(0, str(REPO_ROOT / "scripts" / "generators"))
sys.path.insert(0, str(REPO_ROOT / "scripts" / "runtime"))

import realism_presets as rp  # noqa: E402
import rolltainer_demo_1230_gen as demo_gen  # noqa: E402
import sim_launcher  # noqa: E402


class TestLifterRig1230Contract(unittest.TestCase):
    def test_preset_opt_in_and_1229_untouched(self) -> None:
        ov_1229 = rp.resolve_realism_overrides("lifter_rig_1229", "lifter_amr")
        ov_1230 = rp.resolve_realism_overrides("lifter_rig_1230", "lifter_amr")
        self.assertNotIn("lidar_edge_spot_phasor_period_m", ov_1229)
        self.assertNotIn("drive_axle_offset_x_m", ov_1229)
        self.assertNotIn("turn_slip_drift_m_per_rev", ov_1229)
        self.assertAlmostEqual(float(ov_1229["lidar_short_echo_spatial_corr"]), 0.38, places=3)
        self.assertAlmostEqual(float(ov_1229["lidar_short_echo_temporal_corr"]), 0.48, places=3)

        self.assertAlmostEqual(float(ov_1230["lidar_short_echo_spatial_corr"]), 0.86, places=3)
        self.assertAlmostEqual(float(ov_1230["lidar_short_echo_temporal_corr"]), 0.82, places=3)
        self.assertAlmostEqual(float(ov_1230["lidar_edge_spot_phasor_period_m"]), 1.605, places=4)
        self.assertAlmostEqual(float(ov_1230["lidar_edge_spot_phasor_phase_offset_rad"]), 0.0, places=4)
        self.assertAlmostEqual(float(ov_1230["lidar_edge_spot_range_power"]), 2.0, places=3)
        self.assertAlmostEqual(float(ov_1230["lidar_edge_spot_phasor_mark_rssi_mean"]), 12300.0, places=1)
        self.assertAlmostEqual(float(ov_1230["lidar_edge_spot_beam_corr"]), 0.9985, places=4)
        self.assertAlmostEqual(float(ov_1230["drive_axle_offset_x_m"]), -0.0034, places=5)
        self.assertAlmostEqual(float(ov_1230["drive_axle_offset_y_m"]), 0.012, places=5)
        self.assertAlmostEqual(float(ov_1230["turn_slip_drift_m_per_rev"]), 0.010, places=5)

    def test_cli_launchers_accept_lifter_rig_1230(self) -> None:
        self.assertEqual(sim_launcher.REALISM_MAP.get("lifter_rig_1230"), "lifter_rig_1230")
        args_sh = (REPO_ROOT / "scripts" / "lib" / "args.sh").read_text(encoding="utf-8")
        self.assertIn("lifter_rig_1230", args_sh)
        fleet_scripts = sorted((REPO_ROOT / "adapters").glob("*/scripts/run_gazebo_fleet.sh"))
        self.assertTrue(fleet_scripts, "missing adapter run_gazebo_fleet.sh")
        for fleet_path in fleet_scripts:
            self.assertIn("lifter_rig_1230", fleet_path.read_text(encoding="utf-8"))

    def test_lifter_xacro_declares_phasor_and_axle_args_with_safe_defaults(self) -> None:
        xacro_text = (REPO_ROOT / "models" / "lifter_amr" / "lifter_amr.urdf.xacro").read_text(encoding="utf-8")
        for token in (
            'name="lidar_edge_spot_phasor_period_m" default="0.0"',
            'name="drive_axle_offset_x_m" default="0.0"',
            'name="drive_axle_offset_y_m" default="0.0"',
            'name="turn_slip_drift_m_per_rev" default="0.0"',
            "<edge_spot_phasor_period_m>",
            "<turn_slip_drift_m_per_rev>",
        ):
            self.assertIn(token, xacro_text)
        self.assertEqual(xacro_text.count("<edge_spot_phasor_period_m>"), 2)

    def test_generated_demo_1230_worlds_exist_valid_and_match_measured_geometry(self) -> None:
        worlds_dir = REPO_ROOT / "worlds" / "rolltainer"
        for stem, exp_cx, exp_cy, exp_tilt in (
            ("rolltainer_demo_1230_straight", -4.952, 21.716, 0.0),
            ("rolltainer_demo_1230_tilted16", -5.510, 21.810, 16.0),
        ):
            sdf_path = worlds_dir / f"{stem}.sdf"
            nodes_path = worlds_dir / f"{stem}_nodes.json"
            meta_path = worlds_dir / f"{stem}_meta.json"
            self.assertTrue(sdf_path.is_file(), f"missing {sdf_path}")
            self.assertTrue(nodes_path.is_file(), f"missing {nodes_path}")
            self.assertTrue(meta_path.is_file(), f"missing {meta_path}")

            root = ET.fromstring(sdf_path.read_text(encoding="utf-8"))
            self.assertEqual(root.find("world").attrib["name"], stem)
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            self.assertAlmostEqual(meta["rolltainer"]["x"], exp_cx, places=3)
            self.assertAlmostEqual(meta["rolltainer"]["y"], exp_cy, places=3)
            self.assertAlmostEqual(meta["rolltainer"]["tilt_deg"], exp_tilt, places=2)
            self.assertAlmostEqual(meta["rolltainer"]["length_nom_m"], 1.430, places=3)
            self.assertAlmostEqual(meta["rolltainer"]["width_m"], 0.490, places=3)
            self.assertAlmostEqual(meta["edge_beam_gate"]["wheel_to_wall_gap_m"], 2.40, places=2)

            nodes = json.loads(nodes_path.read_text(encoding="utf-8"))["nodes"]
            self.assertEqual([n["id"] for n in nodes], [1, 2, 3, 4, 5])

        # Verify custom placement & tilt CLI works cleanly into a temp dir.
        with tempfile.TemporaryDirectory() as td:
            sdf_p, _, meta_p = demo_gen.write_preset_files(
                Path(td), "straight", rolltainer_xy=(-5.10, 21.90), rolltainer_tilt_deg=-12.5, check_meshes=False
            )
            self.assertTrue(sdf_p.is_file())
            m = json.loads(meta_p.read_text(encoding="utf-8"))
            self.assertAlmostEqual(m["rolltainer"]["x"], -5.10, places=3)
            self.assertAlmostEqual(m["rolltainer"]["tilt_deg"], -12.5, places=2)

        # Verify primitive-only compliance via check_world_primitives.py on both new SDFs.
        for stem in ("rolltainer_demo_1230_straight", "rolltainer_demo_1230_tilted16"):
            res = subprocess.run(
                [sys.executable, str(REPO_ROOT / "scripts" / "checks" / "check_world_primitives.py"),
                 str(worlds_dir / f"{stem}.sdf")],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(res.returncode, 0, msg=res.stdout + res.stderr)

    def test_lifter_rig_1231_opt_in_and_1230_untouched(self) -> None:
        ov_1230 = rp.resolve_realism_overrides("lifter_rig_1230", "lifter_amr")
        ov_1231 = rp.resolve_realism_overrides("lifter_rig_1231", "lifter_amr")
        # lifter_rig_1230 stays free of unified coarse-turn / spatial / iq_sigma keys.
        for k in (
            "lidar_edge_spot_phasor_coarse_overlap_m",
            "lidar_edge_spot_phasor_iq_sigma",
            "lidar_edge_spot_phasor_coarse_centroid_fallback",
            "lidar_edge_spot_motion_linear_s",
            "lidar_edge_spot_beam_spatial_corr",
            "lidar_edge_spot_val_beam_spatial_corr",
        ):
            self.assertNotIn(k, ov_1230)
        # lifter_rig_1231 keeps all non-edge lifter_rig_1230 mechanics (axle offset, slip, bracket offset).
        for k in ("drive_axle_offset_x_m", "drive_axle_offset_y_m", "turn_slip_drift_m_per_rev",
                  "lidar_1_mount_offset_x_m", "lidar_1_mount_offset_y_m", "lidar_1_extra_phase_offset_ns"):
            self.assertEqual(ov_1231[k], ov_1230[k])
        self.assertAlmostEqual(float(ov_1231["lidar_edge_spot_phasor_coarse_overlap_m"]), 2.66, places=4)
        self.assertAlmostEqual(float(ov_1231["lidar_edge_spot_phasor_coarse_width_m"]), 0.08, places=4)
        self.assertAlmostEqual(float(ov_1231["lidar_edge_spot_phasor_fg_near_lock"]), 0.50, places=4)
        self.assertAlmostEqual(float(ov_1231["lidar_edge_spot_phasor_cancel_drop_amp"]), 0.03, places=4)
        self.assertAlmostEqual(float(ov_1231["lidar_edge_spot_phasor_iq_sigma"]), 0.003, places=5)
        self.assertEqual(ov_1231["lidar_edge_spot_phasor_coarse_centroid_fallback"], "true")
        self.assertAlmostEqual(float(ov_1231["lidar_edge_spot_beam_spatial_corr"]), 0.69, places=4)
        self.assertAlmostEqual(float(ov_1231["lidar_edge_spot_val_beam_spatial_corr"]), 0.97, places=4)
        self.assertEqual(ov_1231["lidar_edge_spot_motion_linear_s"], "true")

        # CLI launchers accept --realism lifter_rig_1231.
        self.assertEqual(sim_launcher.REALISM_MAP.get("lifter_rig_1231"), "lifter_rig_1231")
        args_sh = (REPO_ROOT / "scripts" / "lib" / "args.sh").read_text(encoding="utf-8")
        self.assertIn("lifter_rig_1231", args_sh)
        for fleet_path in sorted((REPO_ROOT / "adapters").glob("*/scripts/run_gazebo_fleet.sh")):
            self.assertIn("lifter_rig_1231", fleet_path.read_text(encoding="utf-8"))

        # lifter_amr.urdf.xacro declares safe defaults and emits tags for both lidar_0 and lidar_1.
        xacro_text = (REPO_ROOT / "models" / "lifter_amr" / "lifter_amr.urdf.xacro").read_text(encoding="utf-8")
        for tok in (
            'name="lidar_edge_spot_phasor_coarse_overlap_m" default="0.0"',
            'name="lidar_edge_spot_phasor_iq_sigma" default="0.012"',
            'name="lidar_edge_spot_phasor_coarse_centroid_fallback" default="false"',
            'name="lidar_edge_spot_beam_spatial_corr" default="0.0"',
        ):
            self.assertIn(tok, xacro_text)
        self.assertEqual(xacro_text.count("<edge_spot_phasor_coarse_overlap_m>"), 2)
        self.assertEqual(xacro_text.count("<edge_spot_phasor_iq_sigma>"), 2)
        self.assertEqual(xacro_text.count("<edge_spot_phasor_coarse_centroid_fallback>"), 2)
        self.assertEqual(xacro_text.count("<edge_spot_beam_spatial_corr>"), 2)


if __name__ == "__main__":
    unittest.main()
