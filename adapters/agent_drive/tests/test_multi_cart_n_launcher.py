#!/usr/bin/env python3
"""Tests for smart_cart2/smart_cart3 profiles, smart_cart_trio.yaml, and run_gazebo_multi_robots.sh."""

from __future__ import annotations

import hashlib
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
import unittest

import yaml

TEST_DIR = Path(__file__).resolve().parent
ADAPTER_DIR = TEST_DIR.parent
SIM_DIR = ADAPTER_DIR.parents[1]
CONFIG_DIR = ADAPTER_DIR / "config"
ROBOTS_DIR = ADAPTER_DIR / "robots"
SCRIPTS_DIR = ADAPTER_DIR / "scripts"
FLEETS_DIR = ADAPTER_DIR / "fleets"
MULTI_SCRIPT = SCRIPTS_DIR / "run_gazebo_multi_robots.sh"
FLEET_SCRIPT = SCRIPTS_DIR / "run_gazebo_fleet.sh"
STAGE_SCRIPT = SCRIPTS_DIR / "stage_robot_profile.py"
CHECK_FLEET = SIM_DIR / "scripts" / "checks" / "check_fleet_config.py"


def _write_fake_gazebo_on_binary(path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(
        b"#!/usr/bin/env bash\n"
        b"# Gazebo Sim wheels (the motor file's gazebo: block)\n"
        b"# [LiDAR-Gazebo]\n"
        b"exit 0\n"
    )
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


class SmartCartProfilesAndPresetTests(unittest.TestCase):
    def test_smart_cart2_and_smart_cart3_ready_to_run_profiles_and_parity(self) -> None:
        base_dir = CONFIG_DIR / "smart_cart"
        identical_files = (
            "camera0_calibration.json",
            "camera4_calibration.json",
            "collision_prevention.json",
            "surge_planner_2d_pointcloud.yaml",
            "tools/call_bell/config.yaml",
            "tools/r2r_esp32/config.yaml",
        )
        # Keep adapters/agent_drive/robots/ strictly 1:1 with physical robot types (no smart_cart2/3 descriptors).
        self.assertFalse((ROBOTS_DIR / "smart_cart2.robot.yaml").exists())
        self.assertFalse((ROBOTS_DIR / "smart_cart3.robot.yaml").exists())

        for name, port_base, tool_idx in (("smart_cart2", 26650, 1), ("smart_cart3", 26750, 2)):
            with self.subTest(profile=name):
                pdir = CONFIG_DIR / name
                self.assertTrue(pdir.is_dir(), f"missing {pdir}")

                for rel in identical_files:
                    self.assertEqual(
                        (pdir / rel).read_bytes(),
                        (base_dir / rel).read_bytes(),
                        f"{name}/{rel} diverged from smart_cart/{rel}",
                    )

                main_cfg = yaml.safe_load((pdir / "main.yaml").read_text(encoding="utf-8"))
                self.assertFalse(main_cfg["simulation_enabled"])
                self.assertEqual(main_cfg["robot"]["name"], name)
                self.assertEqual(main_cfg["robot"]["description"], "smart_cart")
                self.assertEqual(main_cfg["lidar"]["lidar_0"]["lidar_ip"], "127.0.0.1")
                self.assertEqual(int(main_cfg["lidar"]["lidar_0"]["lidar_port"]), port_base + 10)
                self.assertEqual(main_cfg["imu"]["gazebo"]["endpoint"], f"tcp://127.0.0.1:{port_base + 20}")
                self.assertEqual(main_cfg["camera_devices"], [])

                motor_cfg = yaml.safe_load((pdir / "motor.yaml").read_text(encoding="utf-8"))
                self.assertEqual(motor_cfg["gazebo"]["state_endpoint"], f"tcp://127.0.0.1:{port_base}")
                self.assertEqual(motor_cfg["gazebo"]["command_endpoint"], f"tcp://127.0.0.1:{port_base + 1}")

                node_cfg = yaml.safe_load((pdir / "tools" / "rgr_node_link" / "config.yaml").read_text(encoding="utf-8"))
                act_cfg = yaml.safe_load((pdir / "tools" / "rgr_action_link" / "config.yaml").read_text(encoding="utf-8"))
                grip_cfg = yaml.safe_load((pdir / "tools" / "dm_gripper_remote" / "config.yaml").read_text(encoding="utf-8"))
                self.assertEqual(int(node_cfg["port"]), 5610 + tool_idx * 10)
                self.assertEqual(int(act_cfg["port"]), 5611 + tool_idx * 10)
                self.assertEqual(int(grip_cfg["port"]), 7710 + tool_idx * 10)

                # Verify stage_robot_profile.py resolves smart_cart2/smart_cart3 cleanly and stages model.stl.
                with tempfile.TemporaryDirectory(prefix=f"stage_{name}_") as td:
                    out_dir = Path(td) / "staged"
                    proc = subprocess.run(
                        [
                            sys.executable, "-IB", str(STAGE_SCRIPT),
                            "--gazebo-dir", str(ADAPTER_DIR),
                            "--sim-dir", str(SIM_DIR),
                            "--profile", name,
                            "--robot", name,
                            "--out-dir", str(out_dir),
                        ],
                        capture_output=True, text=True, timeout=15, check=False,
                    )
                    self.assertEqual(proc.returncode, 0, proc.stderr)
                    src_sha = hashlib.sha256((SIM_DIR / "models" / "trolley_cart" / "model.stl").read_bytes()).hexdigest()
                    dst_sha = hashlib.sha256((out_dir / "model.stl").read_bytes()).hexdigest()
                    self.assertEqual(src_sha, dst_sha)

    def test_smart_cart_trio_preset_validates_and_passes_fleet_dry_run(self) -> None:
        preset = FLEETS_DIR / "smart_cart_trio.yaml"
        self.assertTrue(preset.is_file(), f"missing {preset}")

        chk = subprocess.run(
            [sys.executable, "-IB", str(CHECK_FLEET), str(preset), "--sim-dir", str(SIM_DIR)],
            capture_output=True, text=True, timeout=15, check=False,
        )
        self.assertEqual(chk.returncode, 0, chk.stderr)
        self.assertIn("robots=3", chk.stdout)

        dry = subprocess.run(
            [
                "bash", str(FLEET_SCRIPT),
                "--fleet", str(preset),
                "--sim-only", "--gpu", "cpu", "--dry-run",
            ],
            capture_output=True, text=True, timeout=25, check=False,
        )
        self.assertEqual(dry.returncode, 0, dry.stdout + dry.stderr)
        self.assertIn("DRY_RUN_FLEET: PASS", dry.stdout)
        self.assertIn("robot=smart_cart ", dry.stderr)
        self.assertIn("robot=smart_cart2 ", dry.stderr)
        self.assertIn("robot=smart_cart3 ", dry.stderr)


class RunGazeboMultiRobotsDryRunTests(unittest.TestCase):
    def _run_multi(self, *args: str, cwd: str | Path | None = None) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            ["bash", str(MULTI_SCRIPT), *args],
            cwd=str(cwd or SIM_DIR),
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )

    def test_n1_n3_n5_homogeneous_sim_only_dry_runs(self) -> None:
        # N=1
        p1 = self._run_multi(
            "--world", "calibration_room",
            "--robot", "smart_cart",
            "--count", "1",
            "--sim-only", "--gpu", "cpu", "--dry-run",
        )
        self.assertEqual(p1.returncode, 0, p1.stdout + p1.stderr)
        self.assertIn("DRY_RUN_MULTI_ROBOTS: PASS count=1", p1.stdout)
        self.assertIn("adapters/agent_drive/config/smart_cart/main.yaml --port=9091", p1.stdout)
        self.assertIn("robot=trolley_cart", p1.stdout)

        # N=3 reuses smart_cart, smart_cart2, smart_cart3 directly
        p3 = self._run_multi(
            "--world", "calibration_room",
            "--robot", "smart_cart",
            "--count", "3",
            "--sim-only", "--gpu", "cpu", "--dry-run",
        )
        self.assertEqual(p3.returncode, 0, p3.stdout + p3.stderr)
        self.assertIn("DRY_RUN_MULTI_ROBOTS: PASS count=3", p3.stdout)
        self.assertIn("adapters/agent_drive/config/smart_cart/main.yaml --port=9091", p3.stdout)
        self.assertIn("adapters/agent_drive/config/smart_cart2/main.yaml --port=9092", p3.stdout)
        self.assertIn("adapters/agent_drive/config/smart_cart3/main.yaml --port=9093", p3.stdout)
        self.assertIn("127.0.0.1:26550=", p3.stdout)
        self.assertIn("127.0.0.1:26650=", p3.stdout)
        self.assertIn("127.0.0.1:26750=", p3.stdout)

        # N=5 reuses 1..3 and auto-stages smart_cart4 and smart_cart5 with offset ports
        with tempfile.TemporaryDirectory(prefix="multi_n5_") as td:
            out_dir = Path(td) / "n5_cfg"
            p5 = self._run_multi(
                "--world", "calibration_room",
                "--robot", "smart_cart",
                "--count", "5",
                "--config-out-dir", str(out_dir),
                "--sim-only", "--gpu", "cpu", "--dry-run",
            )
            self.assertEqual(p5.returncode, 0, p5.stdout + p5.stderr)
            self.assertIn("DRY_RUN_MULTI_ROBOTS: PASS count=5", p5.stdout)
            self.assertIn("adapters/agent_drive/config/smart_cart/main.yaml --port=9091", p5.stdout)
            self.assertIn("adapters/agent_drive/config/smart_cart2/main.yaml --port=9092", p5.stdout)
            self.assertIn("adapters/agent_drive/config/smart_cart3/main.yaml --port=9093", p5.stdout)
            self.assertIn("smart_cart4/main.yaml --port=9094", p5.stdout)
            self.assertIn("smart_cart5/main.yaml --port=9095", p5.stdout)

            # Verify auto-staged smart_cart4 & smart_cart5 configs
            for name, port_base, tidx in (("smart_cart4", 26850, 3), ("smart_cart5", 26950, 4)):
                cdir = out_dir / "configs" / name
                self.assertTrue((cdir / "model.stl").is_file())
                mcfg = yaml.safe_load((cdir / "main.yaml").read_text(encoding="utf-8"))
                mot = yaml.safe_load((cdir / "motor.yaml").read_text(encoding="utf-8"))
                t_node = yaml.safe_load((cdir / "tools" / "rgr_node_link" / "config.yaml").read_text(encoding="utf-8"))
                self.assertEqual(mcfg["robot"]["name"], name)
                self.assertEqual(mcfg["robot"]["description"], "smart_cart")
                self.assertEqual(int(mcfg["lidar"]["lidar_0"]["lidar_port"]), port_base + 10)
                self.assertEqual(mcfg["imu"]["gazebo"]["endpoint"], f"tcp://127.0.0.1:{port_base + 20}")
                self.assertEqual(mot["gazebo"]["state_endpoint"], f"tcp://127.0.0.1:{port_base}")
                self.assertEqual(mot["gazebo"]["command_endpoint"], f"tcp://127.0.0.1:{port_base + 1}")
                self.assertEqual(int(t_node["port"]), 5610 + tidx * 10)

    def test_mixed_robots_and_cameras_staging_dry_runs(self) -> None:
        with tempfile.TemporaryDirectory(prefix="multi_mix_") as td:
            mix_dir = Path(td) / "mix"
            pm = self._run_multi(
                "--world", "calibration_room",
                "--robots", "smart_cart,smart_cart,ulamr_a600_vesc",
                "--config-out-dir", str(mix_dir),
                "--sim-only", "--gpu", "cpu", "--dry-run",
            )
            self.assertEqual(pm.returncode, 0, pm.stdout + pm.stderr)
            self.assertIn("DRY_RUN_MULTI_ROBOTS: PASS count=3", pm.stdout)
            self.assertIn("adapters/agent_drive/config/smart_cart/main.yaml --port=9091", pm.stdout)
            self.assertIn("adapters/agent_drive/config/smart_cart2/main.yaml --port=9092", pm.stdout)
            self.assertIn("ulamr_a600_vesc/main.yaml --port=9093", pm.stdout)

            ul_main = yaml.safe_load((mix_dir / "configs" / "ulamr_a600_vesc" / "main.yaml").read_text(encoding="utf-8"))
            ul_mot = yaml.safe_load((mix_dir / "configs" / "ulamr_a600_vesc" / "motor.yaml").read_text(encoding="utf-8"))
            self.assertEqual(int(ul_main["lidar"]["lidar_0"]["lidar_port"]), 26760)
            self.assertEqual(int(ul_main["lidar"]["lidar_1"]["lidar_port"]), 26761)
            self.assertEqual(ul_main["imu"]["gazebo"]["endpoint"], "tcp://127.0.0.1:26770")
            self.assertEqual(ul_mot["gazebo"]["state_endpoint"], "tcp://127.0.0.1:26750")

            # Vision+LiDAR benchmark with cameras enabled
            cam_dir = Path(td) / "cams"
            pc = self._run_multi(
                "--world", "vision_lidar_benchmark",
                "--robot", "smart_cart",
                "--count", "3",
                "--enable-cameras",
                "--camera-width", "1280",
                "--camera-height", "720",
                "--camera-fps", "15",
                "--config-out-dir", str(cam_dir),
                "--sim-only", "--gpu", "cpu", "--dry-run",
            )
            self.assertEqual(pc.returncode, 0, pc.stdout + pc.stderr)
            self.assertIn("DRY_RUN_MULTI_ROBOTS: PASS count=3", pc.stdout)
            self.assertIn("cameras=26586/26587/ctrl=26590", pc.stdout)
            self.assertIn("cameras=26686/26687/ctrl=26690", pc.stdout)
            self.assertIn("cameras=26786/26787/ctrl=26790", pc.stdout)
            c1 = yaml.safe_load((cam_dir / "configs" / "smart_cart" / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(c1["camera_source"], "gazebo")
            self.assertEqual(c1["camera_devices"], [0, 4])

    def test_launch_agents_mode_delegates_to_fleet_and_robot_launchers(self) -> None:
        with tempfile.TemporaryDirectory(prefix="multi_allinone_") as td:
            fake_ad = Path(td) / "agent_drive"
            (fake_ad / "app").mkdir(parents=True)
            (fake_ad / "CMakeLists.txt").write_text("project(agent_drive)\n", encoding="utf-8")
            fake_bin = fake_ad / "build_gazebo" / "app" / "agent_drive_web_live"
            _write_fake_gazebo_on_binary(fake_bin)

            p3 = self._run_multi(
                "--world", "calibration_room",
                "--robot", "smart_cart",
                "--count", "3",
                "--launch-agents",
                "--agent-drive-root", str(fake_ad),
                "--agent-container", "none",
                "--gpu", "cpu", "--dry-run",
            )
            self.assertEqual(p3.returncode, 0, p3.stdout + p3.stderr)
            self.assertIn("DRY_RUN_FLEET: PASS", p3.stdout)
            self.assertIn("DRY_RUN_MULTI_ROBOTS: PASS count=3", p3.stdout)

            p1 = self._run_multi(
                "--world", "calibration_room",
                "--robot", "smart_cart",
                "--count", "1",
                "--launch-agents",
                "--agent-drive-root", str(fake_ad),
                "--agent-container", "none",
                "--gpu", "cpu", "--dry-run",
            )
            self.assertEqual(p1.returncode, 0, p1.stdout + p1.stderr)
            self.assertIn("DRY_RUN_ROBOT: PASS", p1.stdout)
            self.assertIn("DRY_RUN_MULTI_ROBOTS: PASS count=1", p1.stdout)

    def test_refusals_for_invalid_world_robot_count_poses_and_ports(self) -> None:
        bad_cases = (
            ("unknown_world", ["--world", "no_such_world_xyz", "--robot", "smart_cart", "--count", "2"]),
            ("unknown_robot", ["--world", "calibration_room", "--robot", "no_such_robot_xyz", "--count", "2"]),
            ("zero_count", ["--world", "calibration_room", "--robot", "smart_cart", "--count", "0"]),
            ("overlapping_poses", ["--world", "calibration_room", "--robot", "smart_cart", "--count", "2", "--poses", "0,0,0;0.1,0,0"]),
            ("port_over_65535", ["--world", "calibration_room", "--robot", "smart_cart", "--count", "2", "--port-base", "65500"]),
            ("n1_custom_port_base", ["--world", "calibration_room", "--robot", "smart_cart", "--count", "1", "--port-base", "26650"]),
            ("mode_conflict", ["--world", "calibration_room", "--robot", "smart_cart", "--count", "2", "--sim-only", "--launch-agents"]),
            ("robot_and_robots", ["--world", "calibration_room", "--robot", "smart_cart", "--robots", "smart_cart,moons"]),
        )
        for label, args in bad_cases:
            with self.subTest(case=label):
                proc = self._run_multi(*args, "--gpu", "cpu", "--dry-run")
                self.assertEqual(proc.returncode, 2, f"{label}: stdout={proc.stdout} stderr={proc.stderr}")
                self.assertIn("REFUSED:", proc.stderr)
                self.assertNotIn("Traceback", proc.stderr)

    def test_fleet_and_robot_launchers_accept_realism_high_and_fleet_flag_parity(self) -> None:
        preset = FLEETS_DIR / "smart_cart_trio.yaml"
        with tempfile.TemporaryDirectory(prefix="fleet_parity_") as td:
            ready_path = Path(td) / "fleet.ready"
            p_fl = subprocess.run(
                [
                    "bash", str(FLEET_SCRIPT),
                    "--fleet", str(preset),
                    "--sim-only", "--headless", "--gpu", "cpu",
                    "--local-assets",
                    "--realism", "high",
                    "--seed", "42",
                    "--cpuset-cpus", "0-3",
                    "--enable-gripper",
                    "--ready-file", str(ready_path),
                    "--dry-run",
                ],
                capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(p_fl.returncode, 0, msg=p_fl.stdout + p_fl.stderr)
            self.assertIn("DRY_RUN: PASS", p_fl.stdout)
            self.assertIn("realism=field", p_fl.stdout)
            self.assertIn("seed=42", p_fl.stdout)
            self.assertIn("cpuset=0-3", p_fl.stdout)
            self.assertIn("GAZEBO_SIM_ENABLE_GRIPPER=1", p_fl.stdout)
            self.assertIn(f"{SIM_DIR}/models:/opt/gazebo_sim/models:ro", p_fl.stdout)
            self.assertIn(f"ready_file={ready_path}", p_fl.stdout)

        p_rb = subprocess.run(
            [
                "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                "--robot", "smart_cart",
                "--world", "calibration_room.sdf",
                "--sim-only", "--headless", "--gpu", "cpu",
                "--realism", "high",
                "--dry-run",
            ],
            capture_output=True, text=True, timeout=20, check=False,
        )
        self.assertEqual(p_rb.returncode, 0, msg=p_rb.stdout + p_rb.stderr)
        self.assertIn("realism=field", p_rb.stdout)


if __name__ == "__main__":
    unittest.main()
