#!/usr/bin/env python3
"""End-user launcher tests for sim.sh / sim_launcher.py / run_gazebo_sim.sh (ROS 2, GZS1, realism, discovery)."""

from __future__ import annotations

from pathlib import Path
import subprocess
import sys
import unittest


REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts" / "runtime"))
import sim_launcher  # noqa: E402


class TestSimLauncherEndUser(unittest.TestCase):
    def test_schema_driven_robot_discovery(self) -> None:
        robots = sim_launcher.discover_robots(REPO_ROOT)
        stems = {r["stem"] for r in robots}
        expected = {
            "arm_amr",
            "compact_amr_wb461",
            "compact_amr_wb474",
            "dual_lidar_amr",
            "generic_diff_drive",
            "lifter_amr",
            "tb3_burger_omx",
            "tb3_pi_omx",
            "tb3_pi_so101",
            "trolley_cart",
        }
        self.assertEqual(stems, expected)
        # Prop/asset folders without model.yaml must never appear as robots.
        self.assertNotIn("human_actor", stems)
        self.assertNotIn("warehouse_props", stems)
        self.assertNotIn("rolltainers", stems)

    def test_ros2_mode_and_realism_presets_dry_run(self) -> None:
        r = subprocess.run(
            [
                str(REPO_ROOT / "sim.sh"),
                "--ros2", "--headless",
                "--robot", "generic",
                "--world", "warehouse",
                "--realism", "standard",
                "--ros-domain-id", "77",
                "--dry-run",
            ],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(r.returncode, 0, msg=f"STDOUT:\n{r.stdout}\nSTDERR:\n{r.stderr}")
        self.assertIn("transport=ros2", r.stdout)
        self.assertIn("realism=standard", r.stdout)
        self.assertIn("ros_domain_id=77", r.stdout)
        self.assertIn("ros2_standard_sim.launch.py", r.stdout)
        self.assertIn("wheel_state_rate_hz:=50.0", r.stdout)
        self.assertIn("enable_battery_discharge:=true", r.stdout)
        self.assertIn("hold_at_dock_torque_nm:=6.0", r.stdout)

    def test_field_realism_trolley_adds_stl27l_rotor_jitter(self) -> None:
        r = subprocess.run(
            [
                str(REPO_ROOT / "sim.sh"),
                "--sim-only", "--headless",
                "--robot", "trolley",
                "--world", "kt_tight_bend",
                "--realism", "field",
                "--dry-run",
            ],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(r.returncode, 0, msg=f"STDOUT:\n{r.stdout}\nSTDERR:\n{r.stderr}")
        self.assertIn("realism=field", r.stdout)
        self.assertIn("lidar_scan_rate_hz:=9.90", r.stdout)
        self.assertIn("lidar_heavy_tail_prob:=0.008", r.stdout)
        self.assertIn("lidar_burst_dropout_prob:=0.004", r.stdout)

    def test_cluttered_aisle_world_discovered_and_dry_run_clean(self) -> None:
        r = subprocess.run(
            [
                str(REPO_ROOT / "sim.sh"),
                "--sim-only", "--headless",
                "--robot", "lifter",
                "--world", "rolltainer_cluttered_aisle",
                "--dry-run",
            ],
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(r.returncode, 0, msg=f"STDOUT:\n{r.stdout}\nSTDERR:\n{r.stderr}")
        self.assertIn("rolltainer_cluttered_aisle.sdf", r.stdout)

    def test_invalid_transport_and_realism_refused(self) -> None:
        for bad_args in (["--transport", "bogus"], ["--realism", "bogus"], ["--ros-domain-id", "999"]):
            r = subprocess.run(
                [str(REPO_ROOT / "scripts/run_gazebo_sim.sh"), "--dry-run", *bad_args],
                text=True,
                capture_output=True,
                check=False,
            )
            self.assertEqual(r.returncode, 2, msg=f"expected rc=2 for {bad_args}, got {r.returncode}")

    def test_doctor_runs_cleanly(self) -> None:
        import re
        r = subprocess.run(
            [str(REPO_ROOT / "sim.sh"), "--doctor"],
            text=True,
            capture_output=True,
            check=False,
        )
        plain = re.sub(r"\x1b\[[0-9;]*m", "", r.stdout)
        self.assertIn("=== robot-gz-sim Doctor ===", plain)
        self.assertIn("Models:        10", plain)
        self.assertIn("./sim.sh --ros2", plain)


if __name__ == "__main__":
    unittest.main()
