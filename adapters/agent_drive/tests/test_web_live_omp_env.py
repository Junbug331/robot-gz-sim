"""Unit tests verifying Gazebo web_live launchers match release image OpenMP env (C-OMP-1)."""
from __future__ import annotations

import os
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ADAPTER_DIR = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = ADAPTER_DIR / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import fleet_runner  # noqa: E402


class TestWebLiveOmpEnvParity(unittest.TestCase):
    def test_fidelity_register_has_c_omp_1_row(self) -> None:
        text = (ADAPTER_DIR / "FIDELITY.md").read_text(encoding="utf-8")
        m = re.search(r"^\|\s*C-OMP-1\s*\|.*$", text, re.MULTILINE)
        self.assertIsNotNone(m, "FIDELITY.md must contain row C-OMP-1")
        row = m.group(0)
        self.assertIn("OMP_NUM_THREADS=4", row)
        self.assertIn("OMP_WAIT_POLICY=passive", row)
        self.assertIn("| SAME", row)
        self.assertIn("| GENERIC", row)

    def test_manual_env_sh_defaults_and_overrides(self) -> None:
        with tempfile.TemporaryDirectory(prefix="test_omp_manual_") as td:
            run_dir = Path(td)
            (run_dir / "gazebo.meta").write_text("container_id=abc123\ncontainer_name=gz_test\n", encoding="utf-8")
            script = f"""
set -euo pipefail
RUN_DIR="{run_dir}"
CONT_RUN_DIR="{run_dir}"
LOG_DIR="{run_dir}"
CONT_LOG_DIR="{run_dir}"
MAP_FILE="maps/test.pcd"
WEB_PORT="19090"
ROBOT_STEM="ulamr_a600_vesc"
MAP_STEM="test"
ENABLE_ARM=0
ARM_INTERLOCK_KEY="ROBOT_MANIPULATOR_OBSERVE_ONLY"
parse_gazebo_meta() {{ META_CONTAINER_ID="abc123"; META_CONTAINER_NAME="gz_test"; }}
source "{SCRIPTS_DIR / 'lib' / 'manual_mode.sh'}"
write_manual_env_sh
"""
            subprocess.run(["bash", "-c", script], check=True)
            env_sh = run_dir / "env.sh"
            self.assertTrue(env_sh.is_file())

            # Unset env -> defaults to release image (4 / passive)
            clean_env = {k: v for k, v in os.environ.items() if k not in ("OMP_NUM_THREADS", "OMP_WAIT_POLICY")}
            out = subprocess.check_output(
                ["bash", "-c", f'source "{env_sh}"; printf "%s|%s" "$OMP_NUM_THREADS" "$OMP_WAIT_POLICY"'],
                env=clean_env, text=True,
            )
            self.assertEqual(out, "4|passive")

            # Caller override preserved verbatim
            ov_env = dict(clean_env, OMP_NUM_THREADS="2", OMP_WAIT_POLICY="active")
            out_ov = subprocess.check_output(
                ["bash", "-c", f'source "{env_sh}"; printf "%s|%s" "$OMP_NUM_THREADS" "$OMP_WAIT_POLICY"'],
                env=ov_env, text=True,
            )
            self.assertEqual(out_ov, "2|active")

    def test_fleet_runner_passes_omp_env_across_all_modes(self) -> None:
        with tempfile.TemporaryDirectory(prefix="test_omp_fleet_") as td:
            root = Path(td)
            rdir = root / "r0"
            log_dir = root / "logs"
            rdir.mkdir()
            log_dir.mkdir()
            fake_bin = root / "agent_drive_web_live"
            fake_bin.write_text("#!/bin/sh\n", encoding="utf-8")
            fake_bin.chmod(0o755)
            r = {
                "name": "r0",
                "runtime_root": str(rdir),
                "binary": str(fake_bin),
                "host_main_yaml": str(rdir / "profile" / "main.yaml"),
                "web_port": 19100,
            }

            base_env = {k: v for k, v in os.environ.items() if k not in ("OMP_NUM_THREADS", "OMP_WAIT_POLICY")}
            for mode in ("ephemeral", "agent_drive", "none"):
                with mock.patch.dict(os.environ, base_env, clear=True), mock.patch("fleet_runner.subprocess.Popen") as mp:
                    fleet_runner._launch_robot_process(r, agent_container=mode, web_image="img:test", log_dir=log_dir)
                    args, kwargs = mp.call_args
                    if kwargs.get("stdout"):
                        kwargs["stdout"].close()
                    cmd = args[0]
                    if mode == "none":
                        self.assertEqual(kwargs["env"]["OMP_NUM_THREADS"], "4")
                        self.assertEqual(kwargs["env"]["OMP_WAIT_POLICY"], "passive")
                    else:
                        self.assertIn("OMP_NUM_THREADS=4", cmd)
                        self.assertIn("OMP_WAIT_POLICY=passive", cmd)
                        self.assertNotIn("GOMP_SPINCOUNT=0", cmd)

                ov_env = dict(base_env, OMP_NUM_THREADS="1", OMP_WAIT_POLICY="active")
                with mock.patch.dict(os.environ, ov_env, clear=True), mock.patch("fleet_runner.subprocess.Popen") as mp:
                    fleet_runner._launch_robot_process(r, agent_container=mode, web_image="img:test", log_dir=log_dir)
                    args, kwargs = mp.call_args
                    if kwargs.get("stdout"):
                        kwargs["stdout"].close()
                    cmd = args[0]
                    if mode == "none":
                        self.assertEqual(kwargs["env"]["OMP_NUM_THREADS"], "1")
                        self.assertEqual(kwargs["env"]["OMP_WAIT_POLICY"], "active")
                    else:
                        self.assertIn("OMP_NUM_THREADS=1", cmd)
                        self.assertIn("OMP_WAIT_POLICY=active", cmd)

    def test_shell_and_python_launchers_pass_release_omp_env(self) -> None:
        for name in ("run_gazebo_robot.sh", "run_orgo_deck.sh", "run_gazebo_fleet.sh"):
            src = (SCRIPTS_DIR / name).read_text(encoding="utf-8")
            self.assertIn("OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}", src, name)
            self.assertIn("OMP_WAIT_POLICY=${OMP_WAIT_POLICY:-passive}", src, name)
            self.assertNotIn("GOMP_SPINCOUNT", src, name)

        # Verify run_gazebo_fleet.sh passes OMP env in all 3 launch branches (ephemeral, container, host).
        fleet_src = (SCRIPTS_DIR / "run_gazebo_fleet.sh").read_text(encoding="utf-8")
        self.assertGreaterEqual(
            len(re.findall(r'OMP_NUM_THREADS="?(\$\{OMP_NUM_THREADS:-4\})"?', fleet_src)), 3
        )
        self.assertGreaterEqual(
            len(re.findall(r'OMP_WAIT_POLICY="?(\$\{OMP_WAIT_POLICY:-passive\})"?', fleet_src)), 3
        )

        mls = (SCRIPTS_DIR / "measure_lift_sync.py").read_text(encoding="utf-8")
        self.assertIn('os.environ.get("OMP_NUM_THREADS") or "4"', mls)
        self.assertIn('os.environ.get("OMP_WAIT_POLICY") or "passive"', mls)
        self.assertNotIn("GOMP_SPINCOUNT", mls)

    def test_fleet_runner_env_script_defaults_and_overrides_omp(self) -> None:
        with tempfile.TemporaryDirectory(prefix="test_omp_fleet_env_") as td:
            work_dir = Path(td)
            manifest = {
                "bind_host": "127.0.0.1",
                "world_host_path": "",
                "robots": [
                    {
                        "name": "cart_0",
                        "profile": "smart_cart",
                        "base_profile": "smart_cart",
                        "robot_stem": "smart_cart",
                        "host": "local",
                        "web_port": 19110,
                        "port_base": 26550,
                        "d2d_pub_port": 27000,
                        "d2d_sub_port": 27001,
                        "node_link_port": 5610,
                        "fms_tcp_port": 5611,
                        "gripper_remote_port": 7710,
                        "vcan_iface": "vcan10",
                        "gzs1_ports": {
                            "wheel_state": 26550,
                            "wheel_cmd": 26551,
                            "lidar_0": 26560,
                            "imu": 26570,
                        },
                    }
                ],
            }
            fleet_runner.stage_fleet_configs(manifest, work_dir, mirror_for_runtime=False)
            env_sh = Path(manifest["robots"][0]["env_script"])
            self.assertTrue(env_sh.is_file())

            clean_env = {k: v for k, v in os.environ.items() if k not in ("OMP_NUM_THREADS", "OMP_WAIT_POLICY")}
            out = subprocess.check_output(
                ["bash", "-c", f'source "{env_sh}"; printf "%s|%s" "${{OMP_NUM_THREADS:-}}" "${{OMP_WAIT_POLICY:-}}"'],
                env=clean_env, text=True,
            )
            self.assertEqual(out, "4|passive")

            ov_env = dict(clean_env, OMP_NUM_THREADS="2", OMP_WAIT_POLICY="active")
            out_ov = subprocess.check_output(
                ["bash", "-c", f'source "{env_sh}"; printf "%s|%s" "${{OMP_NUM_THREADS:-}}" "${{OMP_WAIT_POLICY:-}}"'],
                env=ov_env, text=True,
            )
            self.assertEqual(out_ov, "2|active")

    def test_is_gazebo_on_binary_accepts_modular_lidar_plugin(self) -> None:
        with tempfile.TemporaryDirectory(prefix="test_gz_bin_probe_") as td:
            root = Path(td)
            app_dir = root / "app"
            app_dir.mkdir()
            b = app_dir / "agent_drive_web_live"
            b.write_bytes(b"#!/bin/sh\n# Gazebo Sim wheels (the motor file's gazebo: block)\n")
            b.chmod(0o755)
            helper = SCRIPTS_DIR / "gazebo_robot_helpers.sh"
            cmd = f'source "{helper}"; is_gazebo_on_binary "" "{b}"'
            # Without plugin or embedded [LiDAR-Gazebo], refused
            self.assertNotEqual(subprocess.run(["bash", "-c", cmd]).returncode, 0)

            # Dead AGENT_DRIVE_DEVICE_PLUGINS_DIR must NOT satisfy loader.cpp check
            ext_pdir = root / "external_plugins"
            ext_pdir.mkdir()
            (ext_pdir / "sim_devices_lidar_plugin.so").write_bytes(b"ELF...[LiDAR-Gazebo]...")
            (ext_pdir / "sim_devices_lidar_plugin.driver").write_text("lidar 1 gazebo\n", encoding="utf-8")
            env_with_dead = dict(os.environ, AGENT_DRIVE_DEVICE_PLUGINS_DIR=str(ext_pdir))
            self.assertNotEqual(subprocess.run(["bash", "-c", cmd], env=env_with_dead).returncode, 0)

            # With sibling .so ONLY (missing .driver), refused (matching loader.cpp:49-57)
            pdir = app_dir / "device_plugins"
            pdir.mkdir()
            (pdir / "sim_devices_lidar_plugin.so").write_bytes(b"ELF...[LiDAR-Gazebo]...")
            self.assertNotEqual(subprocess.run(["bash", "-c", cmd]).returncode, 0)

            # Symlinked .driver must also be refused (loader.cpp:49 !file.is_symlink())
            (pdir / "sim_devices_lidar_plugin.driver").symlink_to(ext_pdir / "sim_devices_lidar_plugin.driver")
            self.assertNotEqual(subprocess.run(["bash", "-c", cmd]).returncode, 0)
            (pdir / "sim_devices_lidar_plugin.driver").unlink()

            # With sibling .so AND regular .driver, accepted
            (pdir / "sim_devices_lidar_plugin.driver").write_text("lidar 1 gazebo\n", encoding="utf-8")
            self.assertEqual(subprocess.run(["bash", "-c", cmd]).returncode, 0)

            # With parent ../device_plugins/{.so,.driver} (build_gazebo/app layout), accepted
            (pdir / "sim_devices_lidar_plugin.so").unlink()
            (pdir / "sim_devices_lidar_plugin.driver").unlink()
            pdir.rmdir()
            parent_pdir = root / "device_plugins"
            parent_pdir.mkdir()
            (parent_pdir / "sim_devices_lidar_plugin.so").write_bytes(b"ELF...[LiDAR-Gazebo]...")
            (parent_pdir / "sim_devices_lidar_plugin.driver").write_text("lidar 1 gazebo\n", encoding="utf-8")
            self.assertEqual(subprocess.run(["bash", "-c", cmd]).returncode, 0)


if __name__ == "__main__":
    unittest.main()
