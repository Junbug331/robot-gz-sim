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
    def test_stage_smart_cart_enable_worker_track_defaults(self) -> None:
        src_main_before = (ADAPTER_DIR / "config" / "smart_cart" / "main.yaml").read_text(encoding="utf-8")
        src_motor_before = (ADAPTER_DIR / "config" / "smart_cart" / "motor.yaml").read_text(encoding="utf-8")

        with tempfile.TemporaryDirectory(prefix="stage_wt_default_") as tmp:
            out_dir = pathlib.Path(tmp) / "profile"
            stager.stage_profile(
                ADAPTER_DIR,
                SIM_ROOT,
                "smart_cart",
                "smart_cart",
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
            self.assertEqual(wt["model"], "config/models/yolo26n_512.onnx")
            self.assertEqual(wt["backend"], "auto")
            self.assertEqual(wt["imgsz"], 512)

            follow = motor_cfg["follow"]
            self.assertAlmostEqual(follow["distance_m"], 1.15, places=6)
            self.assertAlmostEqual(follow["max_v"], 3.0, places=6)
            self.assertAlmostEqual(follow["max_w"], 1.7, places=6)
            self.assertAlmostEqual(follow["braking_mps2"], 1.5, places=6)

        # Checked-in profile files remain untouched.
        self.assertEqual((ADAPTER_DIR / "config" / "smart_cart" / "main.yaml").read_text(encoding="utf-8"), src_main_before)
        self.assertEqual((ADAPTER_DIR / "config" / "smart_cart" / "motor.yaml").read_text(encoding="utf-8"), src_motor_before)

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
                "--profile", "smart_cart",
                "--robot", "smart_cart",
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
            self.assertEqual(main_cfg["vision"]["worker_track"]["imgsz"], 512)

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
            # kt_cart now live-generates from agent_drive/config/KT-Cart (follow max_v=0.5, max_w=1.2)
            # and fills follow defaults (distance_m=1.5, braking_mps2=1.5) when worker_track is enabled.
            self.assertEqual(motor_cfg["follow"], {"max_v": 0.5, "max_w": 1.2, "distance_m": 1.5, "braking_mps2": 1.5})

    def test_stage_refuses_invalid_worker_track_and_calib_inputs(self) -> None:
        with tempfile.TemporaryDirectory(prefix="stage_wt_bad_") as tmp:
            tmp_path = pathlib.Path(tmp)
            empty_dir = tmp_path / "empty"
            empty_dir.mkdir()
            out_dir = tmp_path / "profile"

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "smart_cart", "smart_cart", out_dir,
                    worker_track_model="yolov8n.onnx",
                )
            self.assertIn("requires --enable-worker-track", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "smart_cart", "smart_cart", out_dir,
                    worker_track_camera=4,
                )
            self.assertIn("requires --enable-worker-track", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "smart_cart", "smart_cart", out_dir,
                    enable_worker_track=True, worker_track_camera=-1,
                )
            self.assertIn("non-negative integer", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "smart_cart", "smart_cart", out_dir,
                    enable_worker_track=True, worker_track_model="   ",
                )
            self.assertIn("non-empty path", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "smart_cart", "smart_cart", out_dir,
                    camera_calib_dir=tmp_path / "does_not_exist",
                )
            self.assertIn("does not exist", str(cm.exception))

            with self.assertRaises(SystemExit) as cm:
                stager.stage_profile(
                    ADAPTER_DIR, SIM_ROOT, "smart_cart", "smart_cart", out_dir,
                    camera_calib_dir=empty_dir,
                )
            self.assertIn("no camera*_calibration.json", str(cm.exception))

    def test_stage_existing_host_onnx_copies_into_profile_and_rewrites_basename(self) -> None:
        with tempfile.TemporaryDirectory(prefix="stage_wt_onnx_") as tmp:
            tmp_path = pathlib.Path(tmp)
            model_dir = tmp_path / "external_models"
            model_dir.mkdir()
            real_onnx = model_dir / "custom_yolo26n.onnx"
            payload = b"ONNX_TEST_MODEL_BYTES_V1"
            real_onnx.write_bytes(payload)
            link_onnx = model_dir / "linked_yolov8n.onnx"
            link_onnx.symlink_to(real_onnx)

            # Direct file copy
            out_dir = tmp_path / "profile_direct"
            stager.stage_profile(
                ADAPTER_DIR,
                SIM_ROOT,
                "smart_cart",
                "smart_cart",
                out_dir,
                enable_worker_track=True,
                worker_track_model=str(real_onnx),
            )
            main_cfg = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(main_cfg["vision"]["worker_track"]["model"], "custom_yolo26n.onnx")
            staged_file = out_dir / "custom_yolo26n.onnx"
            self.assertTrue(staged_file.is_file())
            self.assertFalse(staged_file.is_symlink())
            self.assertEqual(staged_file.read_bytes(), payload)

            # Symlink dereferenced to regular file inside staged profile (ephemeral Docker safe)
            out_link = tmp_path / "profile_link"
            stager.stage_profile(
                ADAPTER_DIR,
                SIM_ROOT,
                "smart_cart",
                "smart_cart",
                out_link,
                enable_worker_track=True,
                worker_track_model=str(link_onnx),
            )
            link_cfg = yaml.safe_load((out_link / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(link_cfg["vision"]["worker_track"]["model"], "linked_yolov8n.onnx")
            staged_link_file = out_link / "linked_yolov8n.onnx"
            self.assertTrue(staged_link_file.is_file())
            self.assertFalse(staged_link_file.is_symlink())
            self.assertEqual(staged_link_file.read_bytes(), payload)

    def test_stage_blob_tracker_coexistence_pins_exposure_and_slot_camera_endpoint(self) -> None:
        with tempfile.TemporaryDirectory(prefix="stage_wt_blob_slot_") as tmp:
            out_dir = pathlib.Path(tmp) / "profile"
            stager.stage_profile(
                ADAPTER_DIR,
                SIM_ROOT,
                "smart_cart",
                "smart_cart",
                out_dir,
                enable_worker_track=True,
                enable_blob_tracker=True,
                fusion_mode="vision_lidar",
                slot=2,
            )
            main_cfg = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(main_cfg["vision"]["camera"]["device"], 0)
            self.assertEqual(main_cfg["vision"]["camera"]["exposure"], 60)
            self.assertEqual(main_cfg["vision"]["worker_track"]["camera"], 4)
            self.assertTrue(main_cfg["vision"]["worker_track"]["enabled"])

            meta_path = out_dir / "staged_meta.json"
            self.assertTrue(meta_path.is_file(), "staged_meta.json must record slot-shifted camera control endpoint")
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            self.assertEqual(meta["slot"], 2)
            self.assertEqual(meta["camera_control_endpoint"], "tcp://127.0.0.1:26790")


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

    def test_one_command_smart_cart_worker_follow_staging_and_forwarding(self) -> None:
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
                    "--robot", "smart_cart",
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
            wt = staged_main["vision"]["worker_track"]
            self.assertIs(wt["enabled"], True)
            self.assertEqual(wt["camera"], 4)
            self.assertEqual(wt["model"], "/models/yolo26n.onnx")
            self.assertEqual(wt["backend"], "auto")
            self.assertEqual(wt["imgsz"], 512)
            self.assertEqual(wt["kp_v"], 2)
            self.assertEqual(wt["kp_w"], 4)
            self.assertEqual(wt["speed_pct"], 100)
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
                (["--robot", "smart_cart", "--worker-track-model", "foo.onnx", "--headless", "--sim-only", "--dry-run"], "requires --enable-worker-track"),
                (["--robot", "smart_cart", "--enable-worker-track", "--worker-track-camera", "abc", "--headless", "--sim-only", "--dry-run"], "non-negative integer"),
            ):
                with self.subTest(bad_args=bad_args):
                    pb = subprocess.run(
                        [str(robot_sh), *bad_args],
                        env=env, capture_output=True, text=True, timeout=20, check=False,
                    )
                    self.assertEqual(pb.returncode, 2, pb.stdout)
                    self.assertIn(needle, pb.stderr)

    def test_worker_track_fail_closed_missing_onnx_and_real_onnx_and_slot_camera_env(self) -> None:
        with tempfile.TemporaryDirectory(prefix="robot_wt_onnx_gate_") as tmp:
            scratch = pathlib.Path(tmp)
            robot_sh, _recorded, snap_dir = self._build_fake_workspace(scratch)
            fake_bin = scratch / "agent_drive_web_live"
            _write_executable(
                fake_bin,
                "#!/usr/bin/env bash\n"
                "# Gazebo Sim wheels (the motor file's gazebo: block)\n"
                "# [LiDAR-Gazebo]\n"
                "exit 0\n",
            )
            env = dict(os.environ, TMPDIR=str(scratch))

            # 1. Missing ONNX without --sim-only fails closed with actionable error.
            p_missing = subprocess.run(
                [
                    str(robot_sh),
                    "--robot", "smart_cart",
                    "--world", "worker_follow.sdf",
                    "--enable-worker-track",
                    "--binary", str(fake_bin),
                    "--agent-container", "none",
                    "--headless", "--dry-run",
                ],
                env=env, capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(p_missing.returncode, 2, p_missing.stdout + p_missing.stderr)
            self.assertIn("REFUSED:", p_missing.stderr)
            self.assertIn("yolov8n.onnx", p_missing.stderr)
            self.assertIn("--worker-track-model", p_missing.stderr)

            # 2. --allow-missing-worker-track-model permits offline YAML-only dry-run.
            p_allow = subprocess.run(
                [
                    str(robot_sh),
                    "--robot", "smart_cart",
                    "--world", "worker_follow.sdf",
                    "--enable-worker-track",
                    "--allow-missing-worker-track-model",
                    "--binary", str(fake_bin),
                    "--agent-container", "none",
                    "--headless", "--dry-run",
                ],
                env=env, capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(p_allow.returncode, 0, p_allow.stdout + p_allow.stderr)
            self.assertIn("DRY_RUN_ROBOT: PASS", p_allow.stdout)

            # 3. Passing a real host .onnx copies it into profile/ and passes --slot 2 camera endpoint.
            real_onnx = scratch / "host_yolov8n.onnx"
            real_onnx.write_bytes(b"FAKE_ONNX_PAYLOAD")
            p_real = subprocess.run(
                [
                    str(robot_sh),
                    "--robot", "smart_cart",
                    "--world", "worker_follow.sdf",
                    "--enable-worker-track",
                    "--worker-track-model", str(real_onnx),
                    "--enable-blob-tracker",
                    "--slot", "2",
                    "--binary", str(fake_bin),
                    "--agent-container", "none",
                    "--headless", "--dry-run",
                ],
                env=env, capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(p_real.returncode, 0, p_real.stdout + p_real.stderr)
            self.assertIn("DRY_RUN_ROBOT: PASS", p_real.stdout)
            self.assertIn("camera_endpoint=tcp://127.0.0.1:26790", p_real.stdout)
            staged_main = yaml.safe_load((snap_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(staged_main["vision"]["worker_track"]["model"], "host_yolov8n.onnx")
            self.assertEqual(staged_main["vision"]["camera"]["exposure"], 60)
            self.assertTrue((snap_dir / "host_yolov8n.onnx").is_file())
            self.assertEqual((snap_dir / "host_yolov8n.onnx").read_bytes(), b"FAKE_ONNX_PAYLOAD")

    def test_launchers_export_slot_and_fleet_gazebo_camera_endpoint(self) -> None:
        robot_src = (SCRIPTS_DIR / "run_gazebo_robot.sh").read_text(encoding="utf-8")
        fleet_src = (SCRIPTS_DIR / "run_gazebo_fleet.sh").read_text(encoding="utf-8")
        manual_src = (SCRIPTS_DIR / "lib" / "manual_mode.sh").read_text(encoding="utf-8")
        self.assertIn("AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT", robot_src)
        self.assertGreaterEqual(robot_src.count("AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT"), 2)
        self.assertGreaterEqual(fleet_src.count("AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT"), 3)
        self.assertIn("AGENT_DRIVE_GAZEBO_CAMERA_ENDPOINT", manual_src)

    def test_worker_track_e2e_verifier_help_and_helpers(self) -> None:
        verifier = SCRIPTS_DIR / "verify_cart_worker_track_e2e.py"
        self.assertTrue(verifier.is_file(), f"missing {verifier}")
        for cwd in (str(SIM_ROOT), "/tmp"):
            proc = subprocess.run(
                [sys.executable, "-IB", str(verifier), "--help"],
                cwd=cwd, capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(proc.returncode, 0, f"--help failed from {cwd}: {proc.stderr}")
            self.assertIn("--worker-track-model", proc.stdout)
            self.assertIn("--with-blob-tracker", proc.stdout)
            self.assertIn("--engage-follow", proc.stdout)

        import verify_cart_worker_track_e2e as wt_e2e  # noqa: E402
        self.assertEqual(
            wt_e2e.parse_rtf_samples(
                "[2026-12-20 12:00:00] tick simulator speed 0.994 of real time (OK)\n"
                "[2026-12-20 12:00:10] tick simulator speed 1.001 of real time (OK)\n"
            ),
            [0.994, 1.001],
        )
        ev_ok = wt_e2e.evaluate_worker_track_status({
            "tracker": {
                "thread_running": True,
                "source_ok": True,
                "model_state": "ready",
                "lock_state": "LOCKED",
                "n_tracks": 1,
                "range_m": 1.85,
            }
        })
        self.assertTrue(ev_ok["ready_and_locked"])
        self.assertAlmostEqual(ev_ok["range_m"], 1.85)
        ev_wait = wt_e2e.evaluate_worker_track_status({
            "tracker": {
                "thread_running": True,
                "source_ok": True,
                "model_state": "loading",
                "lock_state": "SEARCHING",
                "n_tracks": 0,
            }
        })
        self.assertFalse(ev_wait["ready_and_locked"])

    def test_stage_rewrites_usb_camera_paths_under_gazebo_without_blob_tracker(self) -> None:
        usb_c0 = "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:2:1.0-video-index0"
        usb_c4 = "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:4:1.0-video-index0"

        with tempfile.TemporaryDirectory(prefix="stage_usb_path_") as tmp:
            tmp_path = pathlib.Path(tmp)

            # Case A: live agent_drive profile through overlay generator strips USB paths cleanly.
            fake_ad = tmp_path / "agent_drive"
            prof_src = fake_ad / "config" / "Smart-Cart"
            shutil.copytree(ADAPTER_DIR / "config" / "smart_cart", prof_src)
            main_p = prof_src / "main.yaml"
            cfg = yaml.safe_load(main_p.read_text(encoding="utf-8"))
            cfg.setdefault("vision", {}).setdefault("camera", {})["device"] = usb_c0
            cfg.setdefault("vision", {}).setdefault("worker_track", {})["camera"] = usb_c4
            main_p.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")

            out_overlay = tmp_path / "out_overlay"
            stager.stage_profile(
                ADAPTER_DIR,
                SIM_ROOT,
                "smart_cart",
                "smart_cart",
                out_overlay,
                enable_worker_track=True,
                agent_drive_root=fake_ad,
            )
            staged_ov = yaml.safe_load((out_overlay / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(staged_ov["camera_source"], "gazebo")
            cam_dev_ov = (staged_ov.get("vision") or {}).get("camera", {}).get("device")
            self.assertFalse(isinstance(cam_dev_ov, str), f"USB path leaked through overlay: {cam_dev_ov!r}")
            self.assertEqual(staged_ov["vision"]["worker_track"]["camera"], 4)

            # Case B: fallback / custom profile without overlay stripping rewrites text USB paths to int IDs.
            fake_adapter = tmp_path / "adapter"
            shutil.copytree(ADAPTER_DIR / "robots", fake_adapter / "robots")
            shutil.copytree(ADAPTER_DIR / "config" / "smart_cart", fake_adapter / "config" / "smart_cart")
            fb_main = fake_adapter / "config" / "smart_cart" / "main.yaml"
            fb_cfg = yaml.safe_load(fb_main.read_text(encoding="utf-8"))
            fb_cfg.setdefault("vision", {}).setdefault("camera", {})["device"] = usb_c0
            fb_cfg.setdefault("vision", {}).setdefault("worker_track", {})["camera"] = usb_c4
            fb_main.write_text(yaml.safe_dump(fb_cfg, sort_keys=False), encoding="utf-8")

            for mode_name, kwargs in (
                ("worker_track_only", {"enable_worker_track": True}),
                ("cameras_only", {"enable_cameras": True}),
                ("depth_only", {"enable_depth": True}),
            ):
                out_dir = tmp_path / f"out_{mode_name}"
                stager.stage_profile(
                    fake_adapter,
                    SIM_ROOT,
                    "smart_cart",
                    "smart_cart",
                    out_dir,
                    **kwargs,
                )
                staged = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
                self.assertEqual(staged["camera_source"], "gazebo", mode_name)
                cam_dev = staged["vision"]["camera"]["device"]
                wt_cam = staged["vision"]["worker_track"]["camera"]
                self.assertIsInstance(cam_dev, int, f"{mode_name}: vision.camera.device={cam_dev!r}")
                self.assertEqual(cam_dev, 0, mode_name)
                self.assertIsInstance(wt_cam, int, f"{mode_name}: vision.worker_track.camera={wt_cam!r}")
                if mode_name != "depth_only":
                    self.assertEqual(wt_cam, 4, mode_name)


if __name__ == "__main__":
    unittest.main()
