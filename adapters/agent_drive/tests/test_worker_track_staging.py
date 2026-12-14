#!/usr/bin/env python3
"""Unit tests for out-of-box camera worker-following staging, IO board toggle, and GPU depth forwarding."""
from __future__ import annotations

import json
import os
import pathlib
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest

import yaml

TEST_DIR = pathlib.Path(__file__).resolve().parent
ADAPTER_DIR = TEST_DIR.parent
SIM_ROOT = ADAPTER_DIR.parents[1]
SCRIPTS_DIR = ADAPTER_DIR / "scripts"
SIM_SCRIPTS_DIR = SIM_ROOT / "scripts"

sys.path.insert(0, str(SCRIPTS_DIR))
import stage_robot_profile as stager  # noqa: E402


def _write_executable(path: pathlib.Path, content: str) -> None:
    path.write_text(content, encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def _resolve_world_via_cli(name: str) -> str:
    return subprocess.check_output(
        ["bash", str(SIM_SCRIPTS_DIR / "run_gazebo_sim.sh"), "--resolve-world", name],
        text=True,
    ).strip()


class StageWorkerTrackProfileTests(unittest.TestCase):
    def test_stage_kt_cart_oci_enable_worker_track_defaults(self) -> None:
        src_main_before = (ADAPTER_DIR / "config" / "kt_cart_oci" / "main.yaml").read_text(encoding="utf-8")
        src_motor_before = (ADAPTER_DIR / "config" / "kt_cart_oci" / "motor.yaml").read_text(encoding="utf-8")

        with tempfile.TemporaryDirectory(prefix="stage_wt_default_") as tmp:
            out_dir = pathlib.Path(tmp) / "profile"
            stager.stage_profile(
                ADAPTER_DIR,
                SIM_ROOT,
                "kt_cart_oci",
                "kt_cart_oci",
                out_dir,
                enable_worker_track=True,
            )

            main_cfg = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
            motor_cfg = yaml.safe_load((out_dir / "motor.yaml").read_text(encoding="utf-8"))

            self.assertEqual(main_cfg["camera_source"], "gazebo")
            self.assertEqual(main_cfg["camera_devices"], [0, 4])
            self.assertTrue(main_cfg["tool_capabilities"]["camera"])
            self.assertFalse(main_cfg["tool_capabilities"]["io_board"])

            wt = main_cfg["vision"]["worker_track"]
            self.assertTrue(wt["enabled"])
            self.assertEqual(wt["camera"], 4)
            self.assertEqual(wt["model"], "yolov8n.onnx")
            self.assertEqual(wt["backend"], "auto")
            self.assertEqual(wt["imgsz"], 416)

            follow = motor_cfg["follow"]
            self.assertAlmostEqual(follow["distance_m"], 1.15, places=6)
            self.assertAlmostEqual(follow["max_v"], 3.0, places=6)
            self.assertAlmostEqual(follow["max_w"], 1.7, places=6)
            self.assertAlmostEqual(follow["braking_mps2"], 1.5, places=6)

        # Checked-in profile files remain untouched.
        self.assertEqual((ADAPTER_DIR / "config" / "kt_cart_oci" / "main.yaml").read_text(encoding="utf-8"), src_main_before)
        self.assertEqual((ADAPTER_DIR / "config" / "kt_cart_oci" / "motor.yaml").read_text(encoding="utf-8"), src_motor_before)

    def test_stage_custom_model_camera_io_board_and_calibrations(self) -> None:
        with tempfile.TemporaryDirectory(prefix="stage_wt_custom_") as tmp:
            tmp_path = pathlib.Path(tmp)
            calib_dir = tmp_path / "calibs"
            calib_dir.mkdir()
            c0_payload = json.dumps({"camera_id": 0, "lens_model": "standard", "fx": 1355.85}) + "\n"
            c4_payload = json.dumps({"camera_id": 4, "lens_model": "fisheye", "fx": 450.015}) + "\n"
            (calib_dir / "camera0_calibration.json").write_text(c0_payload, encoding="utf-8")
            (calib_dir / "camera4_calibration.json").write_text(c4_payload, encoding="utf-8")
            (calib_dir / "unrelated_notes.txt").write_text("do not copy\n", encoding="utf-8")

            out_dir = tmp_path / "profile"
            rc = stager.main([
                "--gazebo-dir", str(ADAPTER_DIR),
                "--sim-dir", str(SIM_ROOT),
                "--profile", "kt_cart_oci",
                "--robot", "kt_cart_oci",
                "--out-dir", str(out_dir),
                "--enable-worker-track",
                "--worker-track-model", "/opt/models/yolo26n_416.onnx",
                "--worker-track-camera", "0",
                "--camera-calib-dir", str(calib_dir),
                "--enable-io-board",
            ])
            self.assertEqual(rc, 0)

            main_cfg = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertTrue(main_cfg["tool_capabilities"]["io_board"])
            self.assertEqual(main_cfg["vision"]["worker_track"]["camera"], 0)
            self.assertEqual(main_cfg["vision"]["worker_track"]["model"], "/opt/models/yolo26n_416.onnx")
            self.assertEqual(main_cfg["vision"]["worker_track"]["backend"], "auto")
            self.assertEqual(main_cfg["vision"]["worker_track"]["imgsz"], 416)

            self.assertEqual((out_dir / "camera0_calibration.json").read_text(encoding="utf-8"), c0_payload)
            self.assertEqual((out_dir / "camera4_calibration.json").read_text(encoding="utf-8"), c4_payload)
            self.assertFalse((out_dir / "unrelated_notes.txt").exists())

    def test_stage_base_profile_robot_kt_cart_with_worker_track(self) -> None:
        with tempfile.TemporaryDirectory(prefix="stage_wt_base_") as tmp:
            out_dir = pathlib.Path(tmp) / "profile"
            stager.stage_profile(
                ADAPTER_DIR,
                SIM_ROOT,
                "kt_cart",
                "kt_cart",
                out_dir,
                enable_worker_track=True,
                worker_track_model="yolo26n.onnx",
                enable_io_board=True,
            )
            main_cfg = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
            motor_cfg = yaml.safe_load((out_dir / "motor.yaml").read_text(encoding="utf-8"))
            self.assertEqual(main_cfg["camera_source"], "gazebo")
            self.assertIn(4, main_cfg["camera_devices"])
            self.assertTrue(main_cfg["vision"]["worker_track"]["enabled"])
            self.assertEqual(main_cfg["vision"]["worker_track"]["camera"], 4)
            self.assertEqual(main_cfg["vision"]["worker_track"]["model"], "yolo26n.onnx")
            self.assertTrue(main_cfg["tool_capabilities"]["io_board"])
            self.assertEqual(motor_cfg["follow"], {"distance_m": 1.15, "max_v": 3.0, "max_w": 1.7, "braking_mps2": 1.5})

    def test_stage_refuses_invalid_worker_track_and_calib_inputs(self) -> None:
        with tempfile.TemporaryDirectory(prefix="stage_wt_bad_") as tmp:
            tmp_path = pathlib.Path(tmp)
            empty_dir = tmp_path / "empty"
            empty_dir.mkdir()
            out_dir = tmp_path / "profile"

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "kt_cart_oci", "kt_cart_oci", out_dir,
                    worker_track_model="yolov8n.onnx",
                )
            self.assertIn("requires --enable-worker-track", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "kt_cart_oci", "kt_cart_oci", out_dir,
                    worker_track_camera=4,
                )
            self.assertIn("requires --enable-worker-track", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "kt_cart_oci", "kt_cart_oci", out_dir,
                    enable_worker_track=True, worker_track_camera=-1,
                )
            self.assertIn("non-negative integer", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "kt_cart_oci", "kt_cart_oci", out_dir,
                    enable_worker_track=True, worker_track_model="   ",
                )
            self.assertIn("non-empty path", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "kt_cart_oci", "kt_cart_oci", out_dir,
                    camera_calib_dir=tmp_path / "does_not_exist",
                )
            self.assertIn("does not exist", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "kt_cart_oci", "kt_cart_oci", out_dir,
                    camera_calib_dir=empty_dir,
                )
            self.assertIn("no camera*_calibration.json", str(cm.exception))


class RunGazeboRobotWorkerTrackAndDepthForwardingTests(unittest.TestCase):
    def _build_fake_workspace(self, scratch: pathlib.Path) -> tuple[pathlib.Path, pathlib.Path, pathlib.Path]:
        fake_repo = scratch / "repo"
        fake_sim_root = fake_repo / "sim" / "robot-gz-sim"
        fake_adapter_scripts = fake_sim_root / "adapters" / "agent_drive" / "scripts"
        fake_sim_scripts = fake_sim_root / "scripts"
        fake_stage_worlds = scratch / "staged_worlds"
        for d in (
            fake_repo / "app",
            fake_adapter_scripts,
            fake_sim_scripts / "runtime",
            fake_sim_scripts / "checks",
            fake_sim_scripts / "generators",
            fake_stage_worlds,
        ):
            d.mkdir(parents=True, exist_ok=True)
        (fake_repo / "CMakeLists.txt").write_text("project(agent_drive)\n", encoding="utf-8")

        os.symlink(SIM_ROOT / "models", fake_sim_root / "models")
        os.symlink(ADAPTER_DIR / "robots", fake_sim_root / "adapters" / "agent_drive" / "robots")
        os.symlink(ADAPTER_DIR / "config", fake_sim_root / "adapters" / "agent_drive" / "config")
        for name in ("run_gazebo_robot.sh", "gazebo_robot_helpers.sh", "adapter_workspace.sh", "stage_robot_profile.py"):
            os.symlink(SCRIPTS_DIR / name, fake_adapter_scripts / name)
        for sub, name in (
            ("runtime", "checked_mktemp.sh"),
            ("runtime", "pid_guard.sh"),
            ("runtime", "joystick_passthrough.sh"),
            ("checks", "check_loopback_ports.py"),
            ("generators", "generate_world_map.py"),
            ("generators", "rolltainer_world_gen.py"),
            ("generators", "rolltainer_catalog_presets.py"),
            ("generators", "rolltainer_catalog_sdf.py"),
            ("generators", "rolltainer_real_rack_sdf.py"),
        ):
            src = SIM_SCRIPTS_DIR / sub / name
            if src.exists():
                os.symlink(src, fake_sim_scripts / sub / name)

        for wname in ("calibration_room.sdf", "worker_follow.sdf", "rolltainer_pick.sdf"):
            shutil.copyfile(_resolve_world_via_cli(wname), fake_stage_worlds / wname)

        recorded = scratch / "sim_argv.txt"
        snap_dir = scratch / "staged_profile_snap"
        _write_executable(
            fake_sim_scripts / "run_gazebo_sim.sh",
            "#!/usr/bin/env bash\n"
            "set -euo pipefail\n"
            'if [ "${1:-}" = "--list-models" ]; then printf "trolley_cart\\nlifter_amr\\ngeneric_diff_drive\\n"; exit 0; fi\n'
            f'if [ "${{1:-}}" = "--resolve-world" ]; then printf "%s/%s\\n" "{fake_stage_worlds}" "$2"; exit 0; fi\n'
            f'printf "%s\\n" "$@" > "{recorded}"\n'
            f'rm -rf "{snap_dir}"\n'
            'run_dir="$(ls -1d "${TMPDIR}"/.gazebo_robot_run.* | head -n 1)"\n'
            f'cp -R "${{run_dir}}/profile" "{snap_dir}"\n'
            "exit 0\n",
        )
        return fake_adapter_scripts / "run_gazebo_robot.sh", recorded, snap_dir

    def test_one_command_kt_cart_oci_worker_follow_staging_and_forwarding(self) -> None:
        with tempfile.TemporaryDirectory(prefix="robot_wt_cli_") as tmp:
            scratch = pathlib.Path(tmp)
            robot_sh, recorded, snap_dir = self._build_fake_workspace(scratch)
            calib_dir = scratch / "calibs"
            calib_dir.mkdir()
            (calib_dir / "camera0_calibration.json").write_text('{"id":0}\n', encoding="utf-8")
            (calib_dir / "camera4_calibration.json").write_text('{"id":4}\n', encoding="utf-8")

            env = dict(os.environ, TMPDIR=str(scratch))
            proc = subprocess.run(
                [
                    str(robot_sh),
                    "--robot", "kt_cart_oci",
                    "--world", "worker_follow.sdf",
                    "--enable-worker-track",
                    "--worker-track-model", "/models/yolo26n.onnx",
                    "--worker-track-camera", "4",
                    "--camera-calib-dir", str(calib_dir),
                    "--enable-io-board",
                    "--headless", "--sim-only", "--dry-run",
                ],
                env=env,
                capture_output=True,
                text=True,
                timeout=20,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("DRY_RUN_ROBOT: PASS", proc.stdout)
            self.assertIn("enable_worker_track=1", proc.stdout)
            self.assertIn("enable_io_board=1", proc.stdout)

            sim_argv = recorded.read_text(encoding="utf-8").splitlines()
            self.assertIn("--enable-cameras", sim_argv)
            self.assertEqual(sim_argv[sim_argv.index("--robot") + 1], "trolley_cart")

            staged_main = yaml.safe_load((snap_dir / "main.yaml").read_text(encoding="utf-8"))
            staged_motor = yaml.safe_load((snap_dir / "motor.yaml").read_text(encoding="utf-8"))
            self.assertEqual(staged_main["camera_source"], "gazebo")
            self.assertEqual(staged_main["camera_devices"], [0, 4])
            self.assertTrue(staged_main["tool_capabilities"]["io_board"])
            self.assertEqual(
                staged_main["vision"]["worker_track"],
                {
                    "enabled": True,
                    "camera": 4,
                    "model": "/models/yolo26n.onnx",
                    "backend": "auto",
                    "imgsz": 416,
                },
            )
            self.assertEqual(staged_motor["follow"], {"distance_m": 1.15, "max_v": 3.0, "max_w": 1.7, "braking_mps2": 1.5})
            self.assertTrue((snap_dir / "camera0_calibration.json").is_file())
            self.assertTrue((snap_dir / "camera4_calibration.json").is_file())

    def test_depth_mode_and_enable_gpu_depth_forwarding_in_run_gazebo_robot(self) -> None:
        with tempfile.TemporaryDirectory(prefix="robot_depth_cli_") as tmp:
            scratch = pathlib.Path(tmp)
            robot_sh, recorded, snap_dir = self._build_fake_workspace(scratch)
            env = dict(os.environ, TMPDIR=str(scratch))

            # 1. --enable-gpu-depth forwards --enable-gpu-depth and stages D455 depth IDs [-5, -6].
            p1 = subprocess.run(
                [
                    str(robot_sh),
                    "--robot", "ulamr_a600_vesc",
                    "--world", "calibration_room.sdf",
                    "--enable-gpu-depth",
                    "--headless", "--sim-only", "--dry-run",
                ],
                env=env, capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(p1.returncode, 0, p1.stderr)
            self.assertIn("depth_mode=gpu", p1.stdout)
            argv1 = recorded.read_text(encoding="utf-8").splitlines()
            self.assertIn("--enable-gpu-depth", argv1)
            staged_main = yaml.safe_load((snap_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(staged_main["camera_source"], "gazebo")
            self.assertEqual(staged_main["camera_devices"], [-5, -6])

            # 2. --enable-depth --depth-mode cpu forwards both flags cleanly.
            p2 = subprocess.run(
                [
                    str(robot_sh),
                    "--robot", "ulamr_a600_vesc",
                    "--world", "calibration_room.sdf",
                    "--enable-depth", "--depth-mode", "cpu",
                    "--headless", "--sim-only", "--dry-run",
                ],
                env=env, capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(p2.returncode, 0, p2.stderr)
            argv2 = recorded.read_text(encoding="utf-8").splitlines()
            self.assertIn("--enable-depth", argv2)
            self.assertEqual(argv2[argv2.index("--depth-mode") + 1], "cpu")

            # 3. Conflicts and invalid options fail closed with exit 2.
            for bad_args, needle in (
                (["--robot", "ulamr_a600_vesc", "--enable-gpu-depth", "--depth-mode", "cpu", "--headless", "--sim-only", "--dry-run"], "conflicts"),
                (["--robot", "kt_cart_oci", "--worker-track-model", "foo.onnx", "--headless", "--sim-only", "--dry-run"], "requires --enable-worker-track"),
                (["--robot", "kt_cart_oci", "--enable-worker-track", "--worker-track-camera", "abc", "--headless", "--sim-only", "--dry-run"], "non-negative integer"),
            ):
                with self.subTest(bad_args=bad_args):
                    pb = subprocess.run(
                        [str(robot_sh), *bad_args],
                        env=env, capture_output=True, text=True, timeout=20, check=False,
                    )
                    self.assertEqual(pb.returncode, 2, pb.stdout)
                    self.assertIn(needle, pb.stderr)


if __name__ == "__main__":
    unittest.main()
