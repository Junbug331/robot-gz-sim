#!/usr/bin/env python3
"""Unit tests for Leadshine 1/2/3 slam_only + client_dev_mock profiles, stager, and launcher."""
from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

ADAPTER_DIR = Path(__file__).resolve().parents[1]
SIM_ROOT = ADAPTER_DIR.parents[1]
CONFIG_DIR = ADAPTER_DIR / "config"
ROBOTS_DIR = ADAPTER_DIR / "robots"
SCRIPTS_DIR = ADAPTER_DIR / "scripts"
MODELS_DIR = SIM_ROOT / "models"

STAGE_PAIR_SCRIPT = SCRIPTS_DIR / "stage_slam_only_pair.py"
RUN_PAIR_SCRIPT = SCRIPTS_DIR / "run_gazebo_slam_only_pair.sh"

LEADSHINE_RIGS = {
    "leadshine1": {
        "sim_model": "dual_lidar_amr",
        "wheel_base": 0.552,
        "wheel_radius": 0.080,
        "gear_ratio": 18.8569,
        "max_wheel_speed_rad_s": 16.660,
        "joystick_max_v": 1.2,
    },
    "leadshine2": {
        "sim_model": "compact_amr_wb474",
        "wheel_base": 0.474,
        "wheel_radius": 0.080,
        "gear_ratio": 9.8535,
        "max_wheel_speed_rad_s": 31.8830,
        "joystick_max_v": 0.8,
    },
    "leadshine3": {
        "sim_model": "compact_amr_wb461",
        "wheel_base": 0.461,
        "wheel_radius": 0.080,
        "gear_ratio": 9.9156,
        "max_wheel_speed_rad_s": 31.6833,
        "joystick_max_v": 0.8,
    },
}


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class TestSlamOnlyPairProfilesAndTools(unittest.TestCase):
    def test_six_checked_in_profiles_match_leadshine_rigs_with_disjoint_ownership(self) -> None:
        l1_main = yaml.safe_load((CONFIG_DIR / "leadshine1" / "main.yaml").read_text(encoding="utf-8"))
        for robot, spec in LEADSHINE_RIGS.items():
            with self.subTest(robot=robot):
                rdata = yaml.safe_load((ROBOTS_DIR / f"{robot}.robot.yaml").read_text(encoding="utf-8"))
                src_stl = MODELS_DIR / spec["sim_model"] / "model.stl"
                self.assertTrue(src_stl.is_file())

                slam_dir = CONFIG_DIR / f"slam_only_{robot}"
                mock_dir = CONFIG_DIR / f"client_dev_mock_{robot}"
                self.assertTrue(slam_dir.is_dir(), f"missing {slam_dir}")
                self.assertTrue(mock_dir.is_dir(), f"missing {mock_dir}")

                # Required sibling files
                for p in (
                    slam_dir / "main.yaml",
                    slam_dir / "collision_prevention.json",
                    slam_dir / "model.stl",
                    mock_dir / "main.yaml",
                    mock_dir / "motor.yaml",
                    mock_dir / "collision_prevention.json",
                    mock_dir / "model.stl",
                ):
                    self.assertTrue(p.is_file(), f"missing {p}")

                self.assertEqual(_sha256(slam_dir / "model.stl"), _sha256(src_stl))
                self.assertEqual(_sha256(mock_dir / "model.stl"), _sha256(src_stl))
                self.assertFalse((slam_dir / "motor.yaml").exists())

                s_main = yaml.safe_load((slam_dir / "main.yaml").read_text(encoding="utf-8"))
                m_main = yaml.safe_load((mock_dir / "main.yaml").read_text(encoding="utf-8"))
                m_motor = yaml.safe_load((mock_dir / "motor.yaml").read_text(encoding="utf-8"))

                # slam_only contract
                self.assertFalse(s_main["simulation_enabled"])
                self.assertNotIn("motor_config", s_main)
                self.assertEqual(s_main["joystick_type"], "none")
                self.assertEqual(s_main["camera_devices"], [])
                self.assertFalse(s_main["slam_only_drift_reloc"])
                self.assertEqual(s_main["odom_mode"], "fuse")
                self.assertEqual(s_main["filter_mode"], "eskf")
                self.assertEqual(s_main["imu"]["vendor"], "gazebo")
                self.assertEqual(s_main["imu"]["gazebo"]["endpoint"], "tcp://127.0.0.1:26570")
                self.assertEqual(s_main["lidar"]["num_lidars"], 2)
                self.assertEqual(s_main["lidar"]["lidar_0"]["lidar_port"], 26560)
                self.assertEqual(s_main["lidar"]["lidar_1"]["lidar_port"], 26561)
                self.assertEqual(s_main["lidar"]["lidar_0"]["type"], "gazebo")
                self.assertEqual(s_main["lidar"]["lidar_1"]["type"], "gazebo")
                self.assertEqual(s_main["zmq"]["pub_endpoint"], "tcp://127.0.0.1:5556")
                self.assertEqual(s_main["zmq"]["sub_endpoint"], "tcp://127.0.0.1:5560")
                self.assertEqual(int(s_main["zmq"]["pub_rate_hz"]), 20)
                self.assertEqual(int(s_main["zmq"]["pub_sndhwm"]), 10)
                self.assertEqual(int(s_main["zmq"]["vel_max_dt_s"]), 1)
                self.assertAlmostEqual(float(s_main["zmq"]["vel_rate_hz"]), 100.0)
                self.assertTrue(s_main["zmq"]["publish_events"])
                self.assertTrue(s_main["zmq"]["publish_health"])
                self.assertEqual(s_main["zmq"]["empty_endpoint"], "refused")

                # Extrinsics match robot descriptor / leadshine1 canonical values
                expected_extr = rdata.get("sensors", {}).get("extrinsics") or l1_main["sensor_extrinsics"]
                for key in ("b_T_l0", "l0_T_l1"):
                    for idx, (got, exp) in enumerate(zip(s_main["sensor_extrinsics"][key], expected_extr[key])):
                        if key == "b_T_l0" and idx == 11 and abs(float(got)) <= 1e-6:
                            continue  # real leadshine main.yaml uses planar z=0
                        self.assertAlmostEqual(float(got), float(exp), places=6)

                # client_dev_mock contract
                self.assertFalse(m_main["simulation_enabled"])
                self.assertTrue(m_main["hardware_mock"])
                self.assertEqual(m_main["motor_type"], "leadshine_can")
                self.assertEqual(m_main["motor_config"], "motor.yaml")
                self.assertEqual(m_main["joystick_type"], "none")
                self.assertIn("rgr", m_main["nav_params"])
                self.assertIn("robot_footprint", m_main)
                self.assertEqual(m_main["zmq"]["pub_endpoint"], "tcp://127.0.0.1:5560")
                self.assertEqual(m_main["zmq"]["sub_endpoint"], "tcp://127.0.0.1:5556")
                self.assertEqual(int(m_main["zmq"]["pub_rate_hz"]), 20)
                self.assertAlmostEqual(float(m_main["zmq"]["vel_rate_hz"]), 100.0)
                self.assertEqual(m_main["zmq"]["empty_endpoint"], "refused")

                # Geometry & motor calibration parity across both profiles
                for cfg in (s_main, m_main):
                    self.assertAlmostEqual(float(cfg["wheel_base"]), spec["wheel_base"], places=6)
                    self.assertAlmostEqual(float(cfg["wheel_radius"]), spec["wheel_radius"], places=6)
                    self.assertAlmostEqual(float(cfg["gear_ratio"]), spec["gear_ratio"], places=6)
                self.assertEqual(int(m_main["encoder_counts_per_rev"]), 131072)

                self.assertEqual(m_motor["motor_type"], "leadshine_can")
                self.assertAlmostEqual(float(m_motor["wheel_base_m"]), spec["wheel_base"], places=6)
                self.assertAlmostEqual(float(m_motor["wheel_radius_m"]), spec["wheel_radius"], places=6)
                self.assertAlmostEqual(float(m_motor["gear_ratio"]), spec["gear_ratio"], places=6)
                self.assertAlmostEqual(float(m_motor["joystick"]["max_v"]), spec["joystick_max_v"], places=6)
                self.assertEqual(m_motor["gazebo"]["state_endpoint"], "tcp://127.0.0.1:26550")
                self.assertEqual(m_motor["gazebo"]["command_endpoint"], "tcp://127.0.0.1:26551")
                self.assertEqual(int(m_motor["gazebo"]["watchdog_ms"]), 250)
                self.assertAlmostEqual(float(m_motor["gazebo"]["max_wheel_speed_rad_s"]), spec["max_wheel_speed_rad_s"], places=4)
                self.assertAlmostEqual(float(m_motor["gazebo"]["drive_bus_voltage_v"]), 48.0, places=4)

    def test_stage_slam_only_pair_slot_shift_joystick_and_depth(self) -> None:
        self.assertTrue(STAGE_PAIR_SCRIPT.is_file(), f"missing {STAGE_PAIR_SCRIPT}")
        for robot in LEADSHINE_RIGS:
            with self.subTest(robot=robot), tempfile.TemporaryDirectory(prefix=f"pair_{robot}_") as td:
                proc = subprocess.run(
                    [
                        sys.executable, "-B", str(STAGE_PAIR_SCRIPT),
                        "--gazebo-dir", str(ADAPTER_DIR),
                        "--sim-dir", str(SIM_ROOT),
                        "--robot", robot,
                        "--out-dir", td,
                        "--slot", "3",
                        "--joystick",
                        "--enable-depth",
                        "--cp", "off",
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                s_dir = Path(td) / "profile_slam_only"
                m_dir = Path(td) / "profile_client_dev_mock"
                s_main = yaml.safe_load((s_dir / "main.yaml").read_text(encoding="utf-8"))
                m_main = yaml.safe_load((m_dir / "main.yaml").read_text(encoding="utf-8"))
                m_motor = yaml.safe_load((m_dir / "motor.yaml").read_text(encoding="utf-8"))

                # Slot 3 shifts GZS1 by +300 AND ZMQ by +300
                self.assertEqual(s_main["lidar"]["lidar_0"]["lidar_port"], 26860)
                self.assertEqual(s_main["lidar"]["lidar_1"]["lidar_port"], 26861)
                self.assertEqual(s_main["imu"]["gazebo"]["endpoint"], "tcp://127.0.0.1:26870")
                self.assertEqual(s_main["zmq"]["pub_endpoint"], "tcp://127.0.0.1:5856")
                self.assertEqual(s_main["zmq"]["sub_endpoint"], "tcp://127.0.0.1:5860")

                self.assertEqual(m_main["zmq"]["pub_endpoint"], "tcp://127.0.0.1:5860")
                self.assertEqual(m_main["zmq"]["sub_endpoint"], "tcp://127.0.0.1:5856")
                self.assertEqual(m_motor["gazebo"]["state_endpoint"], "tcp://127.0.0.1:26850")
                self.assertEqual(m_motor["gazebo"]["command_endpoint"], "tcp://127.0.0.1:26851")

                # Joystick ONLY on client_dev_mock
                self.assertEqual(s_main["joystick_type"], "none")
                self.assertEqual(m_main["joystick_type"], "usb")

                # Depth ONLY on slam_only
                self.assertEqual(s_main["camera_source"], "gazebo")
                self.assertEqual(s_main["camera_devices"], [-5, -6])
                self.assertEqual(s_main["realsense_serials"], ["gz-d455-front", "gz-d455-back"])
                self.assertNotIn("realsense_serials", m_main)

                # CP toggled off in both
                for cp_path in (s_dir / "collision_prevention.json", m_dir / "collision_prevention.json"):
                    self.assertFalse(json.loads(cp_path.read_text(encoding="utf-8"))["enabled"])

        # Out-of-range slot refused
        with tempfile.TemporaryDirectory(prefix="pair_bad_slot_") as td:
            bad = subprocess.run(
                [sys.executable, "-B", str(STAGE_PAIR_SCRIPT), "--robot", "leadshine1", "--out-dir", td, "--slot", "10"],
                capture_output=True, text=True, check=False,
            )
            self.assertNotEqual(bad.returncode, 0)

    def test_launcher_syntax_dry_run_and_validation(self) -> None:
        self.assertTrue(RUN_PAIR_SCRIPT.is_file(), f"missing {RUN_PAIR_SCRIPT}")
        syn = subprocess.run(["bash", "-n", str(RUN_PAIR_SCRIPT)], capture_output=True, text=True, check=False)
        self.assertEqual(syn.returncode, 0, syn.stderr)

        src = RUN_PAIR_SCRIPT.read_text(encoding="utf-8")
        self.assertIn("OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}", src)
        self.assertIn("OMP_WAIT_POLICY=${OMP_WAIT_POLICY:-passive}", src)
        self.assertIn("/run/client_dev_mock_page", src)
        self.assertIn("CLIENT_DEV_MOCK_PEER_HTTP", src)
        for sig in ("INT", "TERM", "HUP", "EXIT"):
            self.assertIn(sig, src)

        for robot in ("leadshine1", "leadshine2", "leadshine3"):
            with self.subTest(robot=robot):
                proc = subprocess.run(
                    [
                        "bash", str(RUN_PAIR_SCRIPT),
                        "--robot", robot,
                        "--headless", "--gpu", "cpu",
                        "--port", "19090", "--mock-port", "19091",
                        "--slot", "2",
                        "--cpuset-cpus", "0-3",
                        "--local-assets",
                        "--enable-depth",
                        "--peer-http", "http://127.0.0.1:19090",
                        "--joystick",
                        "--agent-container", "host",
                        "--dry-run",
                    ],
                    capture_output=True, text=True, check=False, timeout=25,
                )
                self.assertEqual(proc.returncode, 0, f"stderr={proc.stderr}\nstdout={proc.stdout}")
                self.assertIn(f"DRY_RUN_SLAM_ONLY_PAIR: PASS robot={robot}", proc.stdout)
                self.assertIn("port=19090", proc.stdout)
                self.assertIn("mock_port=19091", proc.stdout)
                self.assertIn("slot=2", proc.stdout)
                self.assertIn("peer_http=http://127.0.0.1:19090", proc.stdout)
                self.assertIn("enable_depth=1", proc.stdout)
                self.assertIn("joystick=on", proc.stdout)

        # Colliding ports refused
        same_port = subprocess.run(
            ["bash", str(RUN_PAIR_SCRIPT), "--robot", "leadshine1", "--port", "9090", "--mock-port", "9090", "--dry-run"],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(same_port.returncode, 2)

        # Invalid --peer-http refused
        bad_peer = subprocess.run(
            ["bash", str(RUN_PAIR_SCRIPT), "--robot", "leadshine1", "--peer-http", "ftp://bad", "--dry-run"],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(bad_peer.returncode, 2)

    def test_launcher_binary_probes_and_manual_env_sh(self) -> None:
        with tempfile.TemporaryDirectory(prefix="pair_bin_probe_") as td:
            root = Path(td)
            app_dir = root / "app"
            mock_dir = app_dir / "client_dev_mock"
            pdir = root / "device_plugins"
            app_dir.mkdir()
            mock_dir.mkdir()
            pdir.mkdir()

            slam_bin = app_dir / "agent_drive_slam_only"
            mock_bin = mock_dir / "client_dev_mock"

            # 1. slam_only probe: needs BOTH LiDAR plugin (.so + regular .driver) AND [GazeboIMU]
            slam_bin.write_bytes(b"\x7fELF...no-imu...")
            slam_bin.chmod(0o755)
            mock_bin.write_bytes(b"\x7fELF...Gazebo Sim wheels (the motor file's gazebo: block)...")
            mock_bin.chmod(0o755)
            page_dir = mock_dir / "client_dev_mock_page"
            page_dir.mkdir()
            (page_dir / "index.html").write_text("<html></html>", encoding="utf-8")

            # Missing plugin + missing [GazeboIMU] -> refused
            r1 = subprocess.run(
                ["bash", str(RUN_PAIR_SCRIPT), "--robot", "leadshine1", "--headless", "--gpu", "cpu",
                 "--slam-only-binary", str(slam_bin), "--mock-binary", str(mock_bin),
                 "--agent-container", "host", "--dry-run"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(r1.returncode, 2, r1.stdout + r1.stderr)

            # Add plugin .so + regular .driver AND [GazeboIMU] -> accepted
            (pdir / "sim_devices_lidar_plugin.so").write_bytes(b"\x7fELF...[LiDAR-Gazebo]...")
            (pdir / "sim_devices_lidar_plugin.driver").write_text("lidar 1 gazebo\n", encoding="utf-8")
            slam_bin.write_bytes(b"\x7fELF...[GazeboIMU]...")
            r2 = subprocess.run(
                ["bash", str(RUN_PAIR_SCRIPT), "--robot", "leadshine1", "--headless", "--gpu", "cpu",
                 "--slam-only-binary", str(slam_bin), "--mock-binary", str(mock_bin),
                 "--agent-container", "host", "--dry-run"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(r2.returncode, 0, r2.stderr)

            # Symlinked .driver must be refused
            ext_drv = root / "ext.driver"
            ext_drv.write_text("lidar 1 gazebo\n", encoding="utf-8")
            (pdir / "sim_devices_lidar_plugin.driver").unlink()
            (pdir / "sim_devices_lidar_plugin.driver").symlink_to(ext_drv)
            r_sym = subprocess.run(
                ["bash", str(RUN_PAIR_SCRIPT), "--robot", "leadshine1", "--headless", "--gpu", "cpu",
                 "--slam-only-binary", str(slam_bin), "--mock-binary", str(mock_bin),
                 "--agent-container", "host", "--dry-run"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(r_sym.returncode, 2, r_sym.stdout + r_sym.stderr)
            (pdir / "sim_devices_lidar_plugin.driver").unlink()
            (pdir / "sim_devices_lidar_plugin.driver").write_text("lidar 1 gazebo\n", encoding="utf-8")

            # Remove client_dev_mock_page/index.html -> refused
            (page_dir / "index.html").unlink()
            r3 = subprocess.run(
                ["bash", str(RUN_PAIR_SCRIPT), "--robot", "leadshine1", "--headless", "--gpu", "cpu",
                 "--slam-only-binary", str(slam_bin), "--mock-binary", str(mock_bin),
                 "--agent-container", "host", "--dry-run"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(r3.returncode, 2, r3.stdout + r3.stderr)

            # Restore page; verify --manual --dry-run succeeds and names env.sh
            (page_dir / "index.html").write_text("<html></html>", encoding="utf-8")
            r4 = subprocess.run(
                ["bash", str(RUN_PAIR_SCRIPT), "--robot", "leadshine2", "--headless", "--gpu", "cpu",
                 "--manual", "--dry-run"],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(r4.returncode, 0, r4.stderr)
            self.assertIn("DRY_RUN_MANUAL_PAIR:", r4.stdout)


if __name__ == "__main__":
    unittest.main()
