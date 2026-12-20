#!/usr/bin/env python3
"""Offline tests for multi-robot multiple-binaries launcher (fleet_runner.py, run_gazebo_multi_robots.sh, run_gazebo_fleet.sh)."""

from __future__ import annotations

import contextlib
import io
import json
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import yaml

TEST_DIR = Path(__file__).resolve().parent
ADAPTER_DIR = TEST_DIR.parent
SIM_DIR = ADAPTER_DIR.parents[1]
SCRIPTS_DIR = ADAPTER_DIR / "scripts"
RUNNER_SCRIPT = SCRIPTS_DIR / "fleet_runner.py"
MULTI_SCRIPT = SCRIPTS_DIR / "run_gazebo_multi_robots.sh"
FLEET_SCRIPT = SCRIPTS_DIR / "run_gazebo_fleet.sh"

if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))
import fleet_runner  # noqa: E402


def _make_fake_binary(path: Path, *, with_gazebo: bool = True) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    body = (
        b"#!/usr/bin/env bash\n# Gazebo Sim wheels\n# [LiDAR-Gazebo]\nexit 0\n"
        if with_gazebo
        else b"#!/usr/bin/env bash\n# no sim support\nexit 0\n"
    )
    path.write_bytes(body)
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return path


class MultiRobotBinariesTests(unittest.TestCase):
    def test_heterogeneous_mixed_fleet_with_distinct_binaries_dry_run(self) -> None:
        with tempfile.TemporaryDirectory(prefix="multi_bin_mix_") as td:
            root = Path(td)
            bin_a = _make_fake_binary(root / "bin_a" / "agent_drive_web_live")
            bin_b = _make_fake_binary(root / "bin_b" / "agent_drive_web_live")
            bin_c = _make_fake_binary(root / "bin_c" / "agent_drive_web_live")
            work_dir = root / "work"

            proc = subprocess.run(
                [
                    sys.executable, "-B", str(RUNNER_SCRIPT),
                    "--world", "calibration_room",
                    "--robot", f"lifter_amr@0,0,0:{bin_a}",
                    "--robot", f"smart_cart@3.5,0,0:{bin_b}",
                    "--robot", f"tb3_pi_omx@0,3.5,0:{bin_c}",
                    "--web-port-base", "8080",
                    "--fms-port-base", "5611",
                    "--gpu", "nvidia",
                    "--lidar-backend", "gpu_lidar",
                    "--work-dir", str(work_dir),
                    "--dry-run",
                ],
                capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("DRY_RUN_FLEET_RUNNER: PASS count=3 mode=auto", proc.stdout)

            manifest = json.loads((work_dir / "fleet_manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["robot_count"], 3)
            self.assertEqual(manifest["gpu_mode"], "nvidia")
            self.assertEqual(manifest["lidar_backend"], "gpu_lidar")
            self.assertEqual([r["model"] for r in manifest["robots"]], ["lifter_amr", "trolley_cart", "tb3_pi_omx"])
            self.assertEqual([r["binary"] for r in manifest["robots"]], [str(bin_a), str(bin_b), str(bin_c)])
            self.assertEqual([r["web_port"] for r in manifest["robots"]], [8080, 8081, 8082])
            self.assertEqual([r["fms_tcp_port"] for r in manifest["robots"]], [5611, 5612, 5613])
            self.assertEqual([r["vcan_iface"] for r in manifest["robots"]], ["vcan10", "vcan11", "vcan12"])

            # Verify every robot has distinct GZS1 ports, isolated staged config, and executable env_<robot>.sh.
            seen_ports: set[int] = set()
            for r in manifest["robots"]:
                for p in r["gzs1_ports"].values():
                    self.assertNotIn(p, seen_ports)
                    seen_ports.add(p)
                self.assertTrue(Path(r["host_main_yaml"]).is_file())
                env_p = Path(r["env_script"])
                self.assertTrue(env_p.is_file())
                env_txt = env_p.read_text(encoding="utf-8")
                self.assertIn(f"AGENT_DRIVE_WEB_PORT={r['web_port']}", env_txt)
                self.assertIn(f"FMS_TCP_PORT={r['fms_tcp_port']}", env_txt)
                self.assertIn(f"VCAN_IFACE={r['vcan_iface']}", env_txt)
                self.assertIn(r["binary"], env_txt)

    def test_refuses_binary_without_gazebo_support(self) -> None:
        with tempfile.TemporaryDirectory(prefix="multi_bin_bad_") as td:
            root = Path(td)
            good_bin = _make_fake_binary(root / "good_bin", with_gazebo=True)
            bad_bin = _make_fake_binary(root / "bad_bin", with_gazebo=False)
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(RUNNER_SCRIPT),
                    "--world", "calibration_room",
                    "--robot", f"smart_cart@0,0,0:{good_bin}",
                    "--robot", f"smart_cart@3.5,0,0:{bad_bin}",
                    "--work-dir", str(root / "work"),
                    "--dry-run",
                ],
                capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(proc.returncode, 2)
            self.assertIn("REFUSED:", proc.stderr)
            self.assertIn("missing Gazebo sim support", proc.stderr)

    def test_manual_mode_generates_copy_paste_commands_and_env_scripts(self) -> None:
        with tempfile.TemporaryDirectory(prefix="multi_manual_") as td:
            work_dir = Path(td) / "manual_work"
            proc = subprocess.run(
                [
                    "bash", str(MULTI_SCRIPT),
                    "--world", "calibration_room",
                    "--robot", "ulamr_a600_vesc@0,0,0",
                    "--robot", "smart_cart@3.5,0,0",
                    "--manual",
                    "--web-port-base", "8080",
                    "--gpu", "cpu",
                    "--lidar-backend", "swept",
                    "--config-out-dir", str(work_dir),
                    "--dry-run",
                ],
                capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("DRY_RUN_MULTI_ROBOTS: PASS count=2", proc.stdout)
            self.assertIn("source ", proc.stdout)
            self.assertIn("--port=8080", proc.stdout)
            self.assertIn("--port=8081", proc.stdout)
            self.assertTrue((work_dir / "env_ulamr_a600_vesc.sh").is_file())
            self.assertTrue((work_dir / "env_smart_cart.sh").is_file())
            self.assertTrue((work_dir / "fleet_manifest.json").is_file())

    def test_fleet_yaml_per_robot_custom_binaries_in_run_gazebo_fleet(self) -> None:
        with tempfile.TemporaryDirectory(prefix="fleet_custom_bins_") as td:
            root = Path(td)
            bin1 = _make_fake_binary(root / "v1" / "agent_drive_web_live")
            bin2 = _make_fake_binary(root / "v2" / "agent_drive_web_live")
            fleet_cfg = {
                "fleet_schema_version": 1,
                "world": "basic/calibration_room.sdf",
                "fleet_seed": 20261216,
                "robots": [
                    {"name": "bot_a", "model": "lifter_amr", "profile": "ulamr_a600_vesc", "binary": str(bin1),
                     "port_base": 26550, "web_port": 8180, "spawn": {"x": 0.0, "y": 0.0, "z": 0.02, "yaw": 0.0}},
                    {"name": "bot_b", "model": "trolley_cart", "profile": "smart_cart", "binary": str(bin2),
                     "port_base": 26650, "web_port": 8181, "spawn": {"x": 3.5, "y": 0.0, "z": 0.02, "yaw": 0.0}},
                ],
            }
            fleet_yaml = root / "two_bins.fleet.yaml"
            fleet_yaml.write_text(yaml.safe_dump(fleet_cfg, sort_keys=False), encoding="utf-8")

            proc = subprocess.run(
                [
                    "bash", str(FLEET_SCRIPT),
                    "--fleet", str(fleet_yaml),
                    "--agent-container", "none",
                    "--gpu", "cpu",
                    "--lidar-backend", "swept",
                    "--dry-run",
                ],
                capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("DRY_RUN_FLEET: PASS", proc.stdout)
            self.assertIn("8180", proc.stdout)
            self.assertIn("8181", proc.stdout)

    def test_stop_fleet_terminates_tracked_pids_and_cleans_state(self) -> None:
        with tempfile.TemporaryDirectory(prefix="fleet_stop_") as td:
            state_dir = Path(td)
            p1 = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
            p2 = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
            try:
                state = {
                    "sim_pid": p1.pid,
                    "sim_container_id": "",
                    "robots": [{"name": "r0", "pid": p2.pid, "container_id": ""}],
                }
                (state_dir / "fleet_state.json").write_text(json.dumps(state), encoding="utf-8")
                rc = fleet_runner.stop_fleet(state_dir)
                self.assertEqual(rc, 0)
                p1.wait(timeout=3.0)
                p2.wait(timeout=3.0)
                self.assertIsNotNone(p1.poll())
                self.assertIsNotNone(p2.poll())
                self.assertFalse((state_dir / "fleet_state.json").exists())
            finally:
                for p in (p1, p2):
                    if p.poll() is None:
                        p.kill()
                        p.wait(timeout=2.0)

    def test_status_table_rendering(self) -> None:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            fleet_runner.print_status_table([
                {"name": "bot_0", "profile": "ulamr_a600_vesc", "binary": "/opt/bin_a",
                 "web_url": "http://localhost:8080", "fms_tcp_port": 5611, "pid": 1234, "health": "READY"},
                {"name": "bot_1", "profile": "smart_cart", "binary": "/opt/bin_b",
                 "web_url": "http://localhost:8081", "fms_tcp_port": 5612, "pid": 1235, "health": "READY"},
            ])
        out = buf.getvalue()
        for tok in ("ROBOT_ID", "PROFILE", "BINARY", "WEB_URL", "FMS_PORT", "PID", "HEALTH", "bot_0", "bot_1", "/opt/bin_a", "/opt/bin_b", "READY"):
            self.assertIn(tok, out)

    def test_verify_gazebo_binary_accepts_modular_plugin_and_requires_driver(self) -> None:
        with tempfile.TemporaryDirectory(prefix="fleet_mod_bin_") as td:
            root = Path(td)
            app_dir = root / "app"
            app_dir.mkdir()
            b = app_dir / "agent_drive_web_live"
            b.write_bytes(b"#!/bin/sh\n# Gazebo Sim wheels\n")
            b.chmod(0o755)

            # Missing [LiDAR-Gazebo] everywhere -> refused
            with self.assertRaises(ValueError):
                fleet_runner.verify_gazebo_binary(b)

            # Parent device_plugins with .so only (missing .driver) -> refused
            pdir = root / "device_plugins"
            pdir.mkdir()
            (pdir / "sim_devices_lidar_plugin.so").write_bytes(b"ELF...[LiDAR-Gazebo]...")
            with self.assertRaises(ValueError):
                fleet_runner.verify_gazebo_binary(b)

            # Symlinked .driver -> refused
            ext_drv = root / "ext.driver"
            ext_drv.write_text("lidar 1 gazebo\n", encoding="utf-8")
            (pdir / "sim_devices_lidar_plugin.driver").symlink_to(ext_drv)
            with self.assertRaises(ValueError):
                fleet_runner.verify_gazebo_binary(b)
            (pdir / "sim_devices_lidar_plugin.driver").unlink()

            # Regular .driver + .so in parent ../device_plugins -> accepted
            (pdir / "sim_devices_lidar_plugin.driver").write_text("lidar 1 gazebo\n", encoding="utf-8")
            self.assertEqual(fleet_runner.verify_gazebo_binary(b), b.resolve())

    def test_fleet_runner_ephemeral_mounts_device_plugins_when_present(self) -> None:
        with tempfile.TemporaryDirectory(prefix="fleet_dp_mount_") as td:
            root = Path(td)
            rdir = root / "r0"
            log_dir = root / "logs"
            (root / "build" / "app").mkdir(parents=True)
            dp_dir = root / "build" / "device_plugins"
            dp_dir.mkdir(parents=True)
            (dp_dir / "sim_devices_lidar_plugin.so").write_bytes(b"ELF...[LiDAR-Gazebo]...")
            (dp_dir / "sim_devices_lidar_plugin.driver").write_text("lidar 1 gazebo\n", encoding="utf-8")
            rdir.mkdir()
            log_dir.mkdir()
            mod_bin = root / "build" / "app" / "agent_drive_web_live"
            mod_bin.write_bytes(b"#!/bin/sh\n# Gazebo Sim wheels\n")
            mod_bin.chmod(0o755)
            r = {
                "name": "r0",
                "runtime_root": str(rdir),
                "binary": str(mod_bin),
                "host_main_yaml": str(rdir / "profile" / "main.yaml"),
                "web_port": 19120,
            }
            with mock.patch("fleet_runner.subprocess.Popen") as mp:
                fleet_runner._launch_robot_process(r, agent_container="ephemeral", web_image="img:test", log_dir=log_dir)
                args, kwargs = mp.call_args
                if kwargs.get("stdout"):
                    kwargs["stdout"].close()
                cmd = args[0]
                self.assertIn(f"type=bind,src={dp_dir.resolve()},dst=/run/device_plugins,readonly", cmd)

            # Without device_plugins (legacy monolithic), no /run/device_plugins mount is added
            mono_bin = root / "mono" / "agent_drive_web_live"
            _make_fake_binary(mono_bin, with_gazebo=True)
            r["binary"] = str(mono_bin)
            with mock.patch("fleet_runner.subprocess.Popen") as mp:
                fleet_runner._launch_robot_process(r, agent_container="ephemeral", web_image="img:test", log_dir=log_dir)
                args, kwargs = mp.call_args
                if kwargs.get("stdout"):
                    kwargs["stdout"].close()
                cmd = args[0]
                self.assertFalse(any("/run/device_plugins" in str(a) for a in cmd))


if __name__ == "__main__":
    unittest.main()
