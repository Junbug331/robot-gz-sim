#!/usr/bin/env python3
"""Unit tests for opt-in STL-27L scan-turn seam (default, device_zero 0.0 deg, view_end 159.35 deg)."""
from __future__ import annotations

import math
import pathlib
import shutil
import subprocess
import sys
import unittest

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
LAUNCH_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
SCRIPTS_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
LIB_DIR = REPO_ROOT / "scripts" / "lib"
MODELS_DIR = REPO_ROOT / "models"

for _p in (str(LAUNCH_DIR), str(SCRIPTS_DIR), str(LIB_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from launch_lib.xacro_spawn import resolve_lidar_turn_seam_deg  # noqa: E402
import realism_presets as rp  # noqa: E402
from gpu_lidar_composer_util import ComposerConfig  # noqa: E402
from gpu_lidar_realism import evaluate_beam_bearing_bias_rad  # noqa: E402
from gpu_lidar_swept_composer import RollingShutterLidarComposer  # noqa: E402


class Stl27lTurnSeamTests(unittest.TestCase):
    def test_resolve_lidar_turn_seam_modes_and_validation(self) -> None:
        # Unset + no preset -> legacy empty string (0-byte URDF parity).
        val, lbl = resolve_lidar_turn_seam_deg("")
        self.assertEqual(val, "")
        self.assertIn("default(180.00deg)", lbl)

        # Unset + smart_cart_0102 preset "0.0" -> device_zero.
        val, lbl = resolve_lidar_turn_seam_deg("", preset_seam_deg="0.0")
        self.assertEqual(val, "0.0")
        self.assertIn("device_zero(0.00deg", lbl)

        # Explicit default overrides preset back to empty.
        val, lbl = resolve_lidar_turn_seam_deg("default", preset_seam_deg="0.0")
        self.assertEqual(val, "")
        self.assertIn("default(180.00deg,source=explicit)", lbl)

        # Explicit device_zero.
        val, lbl = resolve_lidar_turn_seam_deg("device_zero")
        self.assertEqual(val, "0.0")
        self.assertIn("device_zero", lbl)

        # view_end for Smart-Cart (cut_left=24, cut_right=0, upside_down=True, N=2160):
        # raw = 156 + 20*360/2160 = 159.3333... -> wire-safe 159.35 deg (> 159.3333 even under -0.01 wire fit tweak).
        val, lbl = resolve_lidar_turn_seam_deg("view_end", preset_seam_deg="0.0", cut_left_deg=24.0, cut_right_deg=0.0)
        self.assertEqual(val, "159.35")
        self.assertIn("view_end(159.35deg", lbl)

        # Small cut (2 deg -> half-span rule = 1 deg -> raw 179.00 -> wire-safe 179.01, strictly inside [178, 180]).
        val_sm, _ = resolve_lidar_turn_seam_deg("view_end", cut_left_deg=2.0, cut_right_deg=0.0)
        self.assertEqual(val_sm, "179.01")

        # Zero cut -> 0.0 (no cut means device zero).
        val_zero, _ = resolve_lidar_turn_seam_deg("view_end", cut_left_deg=0.0, cut_right_deg=0.0)
        self.assertEqual(val_zero, "0.0")

        # Explicit numeric angle.
        val_num, lbl_num = resolve_lidar_turn_seam_deg("160.5")
        self.assertEqual(val_num, "160.5")
        self.assertIn("custom(160.50deg", lbl_num)

        # Fail closed on out-of-range or garbage inputs.
        for bad in ("-1.0", "360.0", "nan", "inf", "bogus_mode"):
            with self.assertRaises(RuntimeError):
                resolve_lidar_turn_seam_deg(bad)

    def test_wire_quantization_wrap_matches_sweep_assembler_seam(self) -> None:
        """Verify GazeboStl27lWireEncoder trailing placeholder closes SweepAssembler(seam) on the same turn."""
        n = 2160
        step_deg = 360.0 / n
        for cut_l, seam_cfg, assembler_seam in [
            (24.0, 0.0, 0.0),
            (24.0, 159.35, 156.0 + 20.0 * step_deg),
            (2.0, 179.01, 178.0 + 1.0),
        ]:
            # Simulate device_deg(i) for CW turn starting at seam_cfg
            dev_last = (seam_cfg + (n - 1) * step_deg) % 360.0
            dev_placeholder = seam_cfg % 360.0
            # Hundredths-of-a-degree quantization with worst-case -0.01 deg frame-fit tweak on placeholder
            q_last = round(dev_last * 100.0) / 100.0
            q_ph_worst = (round(dev_placeholder * 100.0) - (0 if seam_cfg == 0.0 else 1)) / 100.0
            a_last = (q_last - assembler_seam) % 360.0
            a_ph = (q_ph_worst - assembler_seam) % 360.0
            self.assertGreater(a_last - a_ph, 180.0, f"failed to wrap on same turn for seam={seam_cfg}")

    def test_gpu_lidar_composer_seam_ages_and_bearing_bias_wrap(self) -> None:
        """Verify RollingShutterLidarComposer matches exact newest/oldest ages and wraps bias knots."""
        base_kw = dict(
            num_beams=2160,
            fov_min_deg=-180.0,
            fov_max_deg=180.0,
            scan_rate_hz=10.0,
            sweep_direction=-1,
            upside_down=True,
        )
        # Default (None -> +180 deg)
        c_def = RollingShutterLidarComposer(ComposerConfig(**base_kw))
        self.assertAlmostEqual(math.degrees(c_def.angle_min_rad), 180.0, places=6)

        # device_zero (0.0 deg -> +156 deg is ~56.7 ms before scan end, +2.8 deg is ~99.2 ms)
        c_z = RollingShutterLidarComposer(ComposerConfig(scan_start_device_deg=0.0, **base_kw))
        self.assertAlmostEqual(math.degrees(c_z.angle_min_rad), 0.0, places=6)
        phys_z = ((np.degrees(c_z.phys_bearings) + 180.0) % 360.0) - 180.0
        keep_z = np.nonzero((phys_z >= 2.8) & (phys_z <= 156.0))[0]
        newest_z_ms = (2159 - int(keep_z[-1])) * (100.0 / 2160.0)
        oldest_z_ms = (2159 - int(keep_z[0])) * (100.0 / 2160.0)
        self.assertAlmostEqual(newest_z_ms, 56.67, delta=0.25)
        self.assertAlmostEqual(oldest_z_ms, 99.20, delta=0.25)

        # view_end (159.35 deg -> +156 deg is ~0.9 ms before scan end, +2.8 deg is ~43.5 ms)
        c_v = RollingShutterLidarComposer(ComposerConfig(scan_start_device_deg=159.35, **base_kw))
        self.assertAlmostEqual(math.degrees(c_v.angle_min_rad), -159.35, places=4)
        phys_v = ((np.degrees(c_v.phys_bearings) + 180.0) % 360.0) - 180.0
        keep_v = np.nonzero((phys_v >= 2.8) & (phys_v <= 156.0))[0]
        newest_v_ms = (2159 - int(keep_v[-1])) * (100.0 / 2160.0)
        oldest_v_ms = (2159 - int(keep_v[0])) * (100.0 / 2160.0)
        self.assertLess(newest_v_ms, 1.5)
        self.assertAlmostEqual(oldest_v_ms, 43.45, delta=0.25)

        # Bearing bias knots stay physically identical across wrapped bearings
        knots = (np.array([-180.0, 0.0, 180.0]), np.array([0.1, 0.5, 0.1]))
        b_wrapped = evaluate_beam_bearing_bias_rad(np.radians(np.array([-450.0, -90.0])), 0.0, 0.0, knots)
        self.assertAlmostEqual(float(b_wrapped[0]), float(b_wrapped[1]), places=12)

    def test_args_sh_cli_validation_and_xacro_emission(self) -> None:
        args_sh = LIB_DIR / "args.sh"
        ok = subprocess.run(
            [
                "bash", "-c",
                f'source "{args_sh}" && init_sim_defaults && '
                'parse_sim_args --lidar-turn-seam view_end --lidar-cut-left-deg 24.0 --lidar-cut-right-deg 0.0 && '
                'validate_sim_args && echo "$LIDAR_TURN_SEAM|$LIDAR_CUT_LEFT_DEG|$LIDAR_CUT_RIGHT_DEG"',
            ],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(ok.returncode, 0, ok.stderr)
        self.assertEqual(ok.stdout.strip(), "view_end|24.0|0.0")

        bad = subprocess.run(
            [
                "bash", "-c",
                f'source "{args_sh}" && init_sim_defaults && parse_sim_args --lidar-turn-seam 360.0 && validate_sim_args',
            ],
            capture_output=True, text=True, check=False,
        )
        self.assertNotEqual(bad.returncode, 0)
        self.assertIn("invalid --lidar-turn-seam", bad.stderr)

        # Preset check: smart_cart_0102 has 0.0; standard and smart_cart_1231 omit it.
        self.assertEqual(rp.resolve_realism_overrides("smart_cart_0102", "trolley_cart").get("lidar_0_turn_seam_deg"), "0.0")
        self.assertNotIn("lidar_0_turn_seam_deg", rp.resolve_realism_overrides("smart_cart_1231", "trolley_cart"))
        self.assertNotIn("lidar_0_turn_seam_deg", rp.resolve_realism_overrides("standard", "trolley_cart"))

        xacro_bin = shutil.which("xacro")
        if xacro_bin:
            xacro_path = MODELS_DIR / "trolley_cart" / "trolley_cart.urdf.xacro"
            dummy = pathlib.Path("/tmp/test_stl27l_seam_dummy_vis.xacro")
            dummy.write_text('<robot xmlns:xacro="http://www.ros.org/wiki/xacro"><xacro:macro name="trolley_cart_body_visuals"/></robot>')
            try:
                p_def = subprocess.run([xacro_bin, str(xacro_path), f"body_visual_xacro:={dummy}"], capture_output=True, text=True, check=True)
                self.assertNotIn("<scan_start_device_deg>", p_def.stdout)
                p_z = subprocess.run([xacro_bin, str(xacro_path), f"body_visual_xacro:={dummy}", "lidar_0_turn_seam_deg:=0.0"], capture_output=True, text=True, check=True)
                self.assertIn("<scan_start_device_deg>0.0</scan_start_device_deg>", p_z.stdout)
                p_v = subprocess.run([xacro_bin, str(xacro_path), f"body_visual_xacro:={dummy}", "lidar_0_turn_seam_deg:=159.35"], capture_output=True, text=True, check=True)
                self.assertIn("<scan_start_device_deg>159.35</scan_start_device_deg>", p_v.stdout)
            finally:
                dummy.unlink(missing_ok=True)

    def test_tb3_lds01_0102_opt_in_preset_cw_geometry_and_parity(self) -> None:
        """Verify opt-in tb3_lds01_0102 gives CW LDS-01 (-1 deg -> 0 deg forward) while defaults stay unchanged."""
        for robot in ("tb3_pi_so101", "tb3_pi_omx", "tb3_burger_omx"):
            ov_new = rp.resolve_realism_overrides("tb3_lds01_0102", robot)
            self.assertEqual(ov_new.get("lidar_model"), "lds_01")
            self.assertEqual(ov_new.get("lidar_sweep_direction"), "-1")
            self.assertEqual(ov_new.get("lidar_0_turn_seam_deg"), "1.0")
            self.assertEqual(ov_new.get("lidar_signal_dropout_s0"), "0.022")

            # Existing presets must NOT carry CW direction or seam override.
            for legacy in ("standard", "ideal", "tb3_lds01_loss_1225"):
                ov_old = rp.resolve_realism_overrides(legacy, robot)
                self.assertNotIn("lidar_sweep_direction", ov_old)
                self.assertNotIn("lidar_0_turn_seam_deg", ov_old)

        # RollingShutterLidarComposer CW LDS-01 geometry matches real Lds01::begin()/finish():
        # beam 0 = -1 deg (oldest ~199.44 ms), beam 179 = -180/+180 deg, beam 359 = 0 deg forward (newest 0.0 ms).
        comp = RollingShutterLidarComposer(
            ComposerConfig(
                num_beams=360,
                fov_min_deg=-180.0,
                fov_max_deg=180.0,
                scan_rate_hz=5.0,
                sweep_direction=-1,
                upside_down=False,
                scan_start_device_deg=1.0,
            )
        )
        self.assertAlmostEqual(math.degrees(comp.angle_min_rad), -1.0, places=6)
        phys_deg = np.degrees(comp.phys_bearings)
        wrapped = ((phys_deg + 180.0) % 360.0) - 180.0
        self.assertAlmostEqual(float(wrapped[0]), -1.0, places=6)
        self.assertAlmostEqual(float(wrapped[89]), -90.0, places=6)
        self.assertAlmostEqual(float(wrapped[269]), 90.0, places=6)
        self.assertAlmostEqual(float(wrapped[359]), 0.0, places=6)

        xacro_bin = shutil.which("xacro")
        if xacro_bin:
            xacro_path = MODELS_DIR / "tb3_pi_so101" / "tb3_pi_so101.urdf.xacro"
            p_def = subprocess.run([xacro_bin, str(xacro_path)], capture_output=True, text=True, check=True)
            self.assertIn("<sweep_direction>1</sweep_direction>", p_def.stdout)
            self.assertNotIn("<scan_start_device_deg>", p_def.stdout)
            p_new = subprocess.run(
                [xacro_bin, str(xacro_path), "lidar_model:=lds_01", "lidar_sweep_direction:=-1", "lidar_0_turn_seam_deg:=1.0"],
                capture_output=True, text=True, check=True,
            )
            self.assertIn("<sweep_direction>-1</sweep_direction>", p_new.stdout)
            self.assertIn("<scan_start_device_deg>1.0</scan_start_device_deg>", p_new.stdout)
            self.assertIn("<min_range_m>0.12</min_range_m>", p_new.stdout)
            self.assertIn("<max_range_m>3.5</max_range_m>", p_new.stdout)


if __name__ == "__main__":
    unittest.main()
