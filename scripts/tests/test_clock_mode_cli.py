"""Unit tests for --clock-mode / --sim-speed CLI flags and world SDF RTF patching."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import unittest

SIM_ROOT = Path(__file__).resolve().parents[2]
LAUNCH_DIR = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
if str(LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(LAUNCH_DIR))

from launch_lib import world_setup  # noqa: E402


class ClockModeCliAndWorldRtfTests(unittest.TestCase):
    def test_patch_world_physics_rtf_preserves_max_step_size(self) -> None:
        sdf = (
            '<sdf version="1.9"><world name="demo">'
            '<physics name="1ms" type="ignored">'
            '<max_step_size>0.001</max_step_size>'
            '<real_time_factor>1.0</real_time_factor>'
            '<real_time_update_rate>1000</real_time_update_rate>'
            '</physics></world></sdf>'
        )
        patched_unthrottled = world_setup.patch_world_physics_rtf(sdf, 0.0)
        self.assertIn("<max_step_size>0.001</max_step_size>", patched_unthrottled)
        self.assertIn("<real_time_factor>0</real_time_factor>", patched_unthrottled)
        self.assertIn("<real_time_update_rate>0</real_time_update_rate>", patched_unthrottled)

        patched_10x = world_setup.patch_world_physics_rtf(sdf, 10.0)
        self.assertIn("<max_step_size>0.001</max_step_size>", patched_10x)
        self.assertIn("<real_time_factor>10</real_time_factor>", patched_10x)
        self.assertIn("<real_time_update_rate>10000</real_time_update_rate>", patched_10x)

        sdf_no_rtf = (
            '<sdf version="1.9"><world name="demo">'
            '<physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size></physics>'
            '</world></sdf>'
        )
        patched_inserted = world_setup.patch_world_physics_rtf(sdf_no_rtf, 0.0)
        self.assertIn("<max_step_size>0.001</max_step_size>", patched_inserted)
        self.assertIn("<real_time_factor>0</real_time_factor>", patched_inserted)

        with self.assertRaises(RuntimeError):
            world_setup.patch_world_physics_rtf(sdf, -1.0)

    def test_gpu_lidar_composer_parses_sim_time_clock_flag(self) -> None:
        try:
            import numpy  # noqa: F401
        except ModuleNotFoundError:
            self.skipTest("numpy is provided inside the simulator container")
        scripts_dir = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
        if str(scripts_dir) not in sys.path:
            sys.path.insert(0, str(scripts_dir))
        import gpu_lidar_composer_node as node_mod  # noqa: E402
        import gpu_lidar_composer_util as util_mod  # noqa: E402

        args = util_mod.build_composer_arg_parser().parse_args(
            ["--use-sim-time-clock", "--range-scatter-hump-enabled", "true"]
        )
        self.assertTrue(args.use_sim_time_clock)
        cfg = node_mod.build_composer_config_from_args(args)
        self.assertTrue(cfg.range_scatter_hump_enabled)

    def test_cli_clock_mode_dry_run_and_validation(self) -> None:
        env = dict(os.environ)
        env.pop("BUILDPOOL_SIM_SLOT", None)

        # Default wall mode leaves sim-clock disabled and clock_mode=wall.
        p_wall = subprocess.run(
            [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--headless",
                "--robot",
                "lifter_amr",
                "--world",
                "calibration_room.sdf",
                "--realism",
                "standard",
                "--image",
                "gazebo_sim:local",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(p_wall.returncode, 0, p_wall.stderr)
        self.assertIn("clock_mode=wall", p_wall.stdout)
        self.assertIn("GAZEBO_SIM_ENABLE_SIM_CLOCK=0", p_wall.stdout)

        # Fast-forward mode enables sim-clock relay (26549 & 26594) automatically.
        p_ff = subprocess.run(
            [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--headless",
                "--robot",
                "lifter_amr",
                "--world",
                "calibration_room.sdf",
                "--realism",
                "standard",
                "--clock-mode",
                "fast_forward",
                "--sim-speed",
                "0",
                "--image",
                "gazebo_sim:local",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(p_ff.returncode, 0, p_ff.stderr)
        self.assertIn("clock_mode=fast_forward", p_ff.stdout)
        self.assertIn("GAZEBO_SIM_ENABLE_SIM_CLOCK=1", p_ff.stdout)
        self.assertIn("GAZEBO_SIM_CLOCK_MODE=fast_forward", p_ff.stdout)
        self.assertIn("GAZEBO_SIM_SPEED=0", p_ff.stdout)
        self.assertIn("26594.sock", p_ff.stdout)

        # Lockstep mode enables sim-clock relay (26549 & 26594) automatically.
        p_ls = subprocess.run(
            [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--headless",
                "--robot",
                "lifter_amr",
                "--world",
                "calibration_room.sdf",
                "--realism",
                "standard",
                "--clock-mode",
                "lockstep",
                "--image",
                "gazebo_sim:local",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(p_ls.returncode, 0, p_ls.stderr)
        self.assertIn("clock_mode=lockstep", p_ls.stdout)
        self.assertIn("GAZEBO_SIM_ENABLE_SIM_CLOCK=1", p_ls.stdout)
        self.assertIn("GAZEBO_SIM_CLOCK_MODE=lockstep", p_ls.stdout)
        self.assertIn("26594.sock", p_ls.stdout)

        # Invalid clock mode refused.
        p_bad = subprocess.run(
            [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--headless",
                "--clock-mode",
                "warp_speed",
                "--image",
                "gazebo_sim:local",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(p_bad.returncode, 2)
        self.assertIn("unsupported --clock-mode", p_bad.stderr)

        # sim-speed != 1 in wall mode refused.
        p_bad_spd = subprocess.run(
            [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--headless",
                "--sim-speed",
                "5.0",
                "--image",
                "gazebo_sim:local",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(p_bad_spd.returncode, 2)
        self.assertIn("requires --clock-mode fast_forward", p_bad_spd.stderr)

        # --max-proven-speed forwarded as max_allowed_rtf:=<val> and invalid values refused.
        p_max = subprocess.run(
            [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--headless",
                "--robot",
                "lifter_amr",
                "--world",
                "calibration_room.sdf",
                "--realism",
                "standard",
                "--clock-mode",
                "fast_forward",
                "--sim-speed",
                "2.0",
                "--max-proven-speed",
                "2.0",
                "--image",
                "gazebo_sim:local",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(p_max.returncode, 0, p_max.stderr)
        self.assertIn("max_allowed_rtf:=2.0", p_max.stdout)

        p_bad_max = subprocess.run(
            [
                "bash",
                str(SIM_ROOT / "scripts" / "run_gazebo_sim.sh"),
                "--dry-run",
                "--headless",
                "--max-proven-speed",
                "-1.0",
                "--image",
                "gazebo_sim:local",
            ],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(p_bad_max.returncode, 2)
        self.assertIn("--max-proven-speed", p_bad_max.stderr)


if __name__ == "__main__":
    unittest.main()
