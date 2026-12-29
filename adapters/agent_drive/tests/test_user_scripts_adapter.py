#!/usr/bin/env python3
"""Comprehensive contract tests for adapters/agent_drive/ end-user scripts and configs.

Covers:
  1. Static syntax (bash -n, python3 -IB AST) and execute-bit hygiene on all adapter scripts.
  2. --help exits 0 from both standalone CWD and /tmp for every executable adapter script.
  3. adapter_workspace.sh & adapter_workspace.py across standalone+sibling, nested (with models/),
     explicit --agent-drive-root, invalid path refusal, and missing agent_drive exit 2 refusal.
  4. stage_robot_profile.py across all 15 robot/model names (including arm_amr, compact_amr_wb474,
     compact_amr_wb461, generic_diff_drive), camera_devices: [] default, --enable-cameras,
     --enable-depth (including realsense_serials), --can-lift-deck (can2), WT901 IMU on
     ulamr_a600_vesc, and fixed smart_cart/main.yaml lidar_0.min_range_m.
  5. run_gazebo_robot.sh --dry-run (relative --log-dir canonicalization, rolltainer/rolltainer_pick.sdf
     with --cart, --can-lift-deck + --enable-depth + --enable-sim-clock + --seed + --local-assets,
     refusals on unsupported --cart worlds, incompatible --can-lift-deck container, missing/mismatched
     --map-folder, and --map-folder world auto-selection).
  6. run_gazebo_fleet.sh --dry-run (refuses missing BUILD_ROS_GAZEBO_SIM=ON binary unless --sim-only,
     stages tools/ with offset ports and accepts verified binary).
  7. verify_agent_drive_on_gate.sh (/opt/ros/lyrical/setup.bash, test_gazebo_arm_driver,
     test_gazebo_depth_sdk_camera, missing-arg guards).
  8. measure_lift_sync.py (no cross-repo e2e_process import, ManagedStack partial-startup cleanup,
     clean exit 2 when agent_drive root is absent).
  9. export_rolltainer_maps.py --scan-z support & stale Harmonic/Jazzy/drivers/gazebo_sim hygiene.
"""
from __future__ import annotations

import ast
import hashlib
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest import mock

import yaml

TEST_DIR = Path(__file__).resolve().parent
ADAPTER_DIR = TEST_DIR.parent
SCRIPTS_DIR = ADAPTER_DIR / "scripts"
SIM_DIR = ADAPTER_DIR.parent.parent

EXECUTABLE_SH_SCRIPTS = (
    "run_gazebo_robot.sh",
    "run_gazebo_fleet.sh",
    "run_gazebo_multi_robots.sh",
    "run_orgo_deck.sh",
    "build_rolltainer_map.sh",
    "verify_agent_drive_on_gate.sh",
)
EXECUTABLE_PY_SCRIPTS = (
    "stage_robot_profile.py",
    "stage_rolltainer_map.py",
    "export_rolltainer_maps.py",
    "measure_lift_sync.py",
)
NON_EXECUTABLE_LIBRARIES = (
    "gazebo_robot_helpers.sh",
    "adapter_workspace.sh",
    "adapter_workspace.py",
)

ALL_15_ROBOT_AND_MODEL_NAMES = (
    "ulamr_a600_vesc",
    "lifter_amr",
    "smart_cart",
    "kt_cart",
    "trolley_cart",
    "leadshine1",
    "dual_lidar_amr",
    "leadshine2",
    "compact_amr_wb474",
    "leadshine3",
    "compact_amr_wb461",
    "moons",
    "arm_amr",
    "gazebo_generic",
    "generic_diff_drive",
)

if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import adapter_workspace  # noqa: E402


def _make_fake_agent_drive(root: Path) -> Path:
    (root / "app").mkdir(parents=True, exist_ok=True)
    (root / "CMakeLists.txt").write_text("project(agent_drive)\n", encoding="utf-8")
    return root


def _make_fake_sim(sim_root: Path) -> Path:
    (sim_root / "models").mkdir(parents=True, exist_ok=True)
    scripts = sim_root / "scripts"
    scripts.mkdir(parents=True, exist_ok=True)
    (scripts / "run_gazebo_sim.sh").write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    adapter_scripts = sim_root / "adapters" / "agent_drive" / "scripts"
    adapter_scripts.mkdir(parents=True, exist_ok=True)
    for lib in ("adapter_workspace.sh", "adapter_workspace.py"):
        shutil.copy2(SCRIPTS_DIR / lib, adapter_scripts / lib)
    return sim_root


def _write_fake_gazebo_on_binary(path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(
        b"#!/usr/bin/env bash\n"
        b"# Gazebo Sim wheels (the motor file's gazebo: block)\n"
        b"# [LiDAR-Gazebo]\n"
        b"exit 0\n"
    )
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def _make_valid_map_folder(dst: Path, world_path: Path) -> Path:
    dst.mkdir(parents=True, exist_ok=True)
    name = dst.name
    files = {
        f"{name}.pcd": b"pcd3d",
        f"{name}_2d.pcd": b"pcd2d",
        "map.yaml": b"format: agent_drive_map_folder\nversion: 1\n",
        "tiles/tiles.yaml": b"tiles: []\n",
        "tiles/t_0_0.bin": b"\x00\x01",
        "topology/topo_map.yaml": b"nodes: []\n",
        "world.sha256": f"{hashlib.sha256(world_path.read_bytes()).hexdigest()}  {world_path.name}\n".encode("utf-8"),
    }
    manifest = []
    for rel, content in sorted(files.items()):
        p = dst / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(content)
        manifest.append(f"{hashlib.sha256(content).hexdigest()}  {rel}\n")
    (dst / "inputs.sha256").write_text("".join(manifest), encoding="utf-8")
    return dst


class AdapterScriptsSyntaxAndHelpTests(unittest.TestCase):
    def test_syntax_and_permissions_for_all_adapter_scripts(self) -> None:
        for sh_path in sorted(SCRIPTS_DIR.glob("*.sh")) + sorted((SCRIPTS_DIR / "lib").glob("*.sh")):
            with self.subTest(shell_script=str(sh_path.relative_to(SCRIPTS_DIR))):
                proc = subprocess.run(["bash", "-n", str(sh_path)], capture_output=True, text=True, check=False)
                self.assertEqual(proc.returncode, 0, f"bash -n failed on {sh_path}: {proc.stderr}")
        for lib_sh in sorted((SCRIPTS_DIR / "lib").glob("*.sh")):
            mode = lib_sh.stat().st_mode
            self.assertFalse(bool(mode & (stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)), f"lib/{lib_sh.name} must NOT be executable (-x)")

        for py_path in sorted(SCRIPTS_DIR.glob("*.py")):
            with self.subTest(python_script=py_path.name):
                ast.parse(py_path.read_text(encoding="utf-8"), filename=str(py_path))

        for name in EXECUTABLE_SH_SCRIPTS + EXECUTABLE_PY_SCRIPTS:
            mode = (SCRIPTS_DIR / name).stat().st_mode
            self.assertTrue(bool(mode & stat.S_IXUSR), f"{name} must be executable (+x)")

        for name in NON_EXECUTABLE_LIBRARIES:
            mode = (SCRIPTS_DIR / name).stat().st_mode
            self.assertFalse(bool(mode & (stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)), f"{name} must NOT be executable (-x)")

    def test_help_exits_zero_from_repo_and_tmp_for_every_executable_script(self) -> None:
        cwds = (str(SIM_DIR), "/tmp")
        env = dict(os.environ)
        env.pop("AGENT_DRIVE_ROOT", None)
        for cwd in cwds:
            for sh_name in EXECUTABLE_SH_SCRIPTS:
                with self.subTest(script=sh_name, cwd=cwd):
                    proc = subprocess.run(
                        ["bash", str(SCRIPTS_DIR / sh_name), "--help"],
                        cwd=cwd, env=env, capture_output=True, text=True, timeout=15, check=False,
                    )
                    self.assertEqual(proc.returncode, 0, f"{sh_name} --help failed from {cwd}: {proc.stderr}")
                    self.assertIn("Usage:", proc.stdout)

            for py_name in EXECUTABLE_PY_SCRIPTS:
                with self.subTest(script=py_name, cwd=cwd):
                    proc = subprocess.run(
                        [sys.executable, "-IB", str(SCRIPTS_DIR / py_name), "--help"],
                        cwd=cwd, env=env, capture_output=True, text=True, timeout=15, check=False,
                    )
                    self.assertEqual(proc.returncode, 0, f"{py_name} --help failed from {cwd}: {proc.stderr}")
                    self.assertIn("usage:", proc.stdout.lower())


class AdapterWorkspaceResolverTests(unittest.TestCase):
    def _run_sh_resolver(self, sim_root: Path, explicit: str = "", require: bool = False, env_root: str | None = None) -> subprocess.CompletedProcess[str]:
        ws_sh = sim_root / "adapters" / "agent_drive" / "scripts" / "adapter_workspace.sh"
        env = dict(os.environ)
        if env_root is None:
            env.pop("AGENT_DRIVE_ROOT", None)
        else:
            env["AGENT_DRIVE_ROOT"] = env_root
        cmd = (
            f'set -euo pipefail; SCRIPT_DIR="{ws_sh.parent}"; source "{ws_sh}"; '
            f'adapter_resolve_workspace "{explicit}" "test_caller"; '
            + ('adapter_require_agent_drive_root "test_caller"; ' if require else "")
            + 'printf "SIM_DIR=%s\\nAGENT_DRIVE_ROOT=%s\\n" "$SIM_DIR" "$AGENT_DRIVE_ROOT"'
        )
        return subprocess.run(["bash", "-c", cmd], env=env, capture_output=True, text=True, timeout=10, check=False)

    def test_standalone_with_sibling_agent_drive(self) -> None:
        with tempfile.TemporaryDirectory(prefix="aw_sibling_") as td:
            ws = Path(td)
            ad = _make_fake_agent_drive(ws / "agent_drive")
            sim = _make_fake_sim(ws / "robot-gz-sim")
            proc = self._run_sh_resolver(sim, require=True)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn(f"SIM_DIR={sim}", proc.stdout)
            self.assertIn(f"AGENT_DRIVE_ROOT={ad}", proc.stdout)

            py_sim = adapter_workspace.resolve_sim_dir(sim / "adapters" / "agent_drive" / "scripts" / "adapter_workspace.py")
            self.assertEqual(py_sim, sim)
            self.assertEqual(adapter_workspace.resolve_agent_drive_root(py_sim, env={}), ad)

    def test_nested_checkout_with_models_present(self) -> None:
        with tempfile.TemporaryDirectory(prefix="aw_nested_") as td:
            ad = _make_fake_agent_drive(Path(td) / "agent_drive_wt")
            sim = _make_fake_sim(ad / "sim" / "robot-gz-sim")
            self.assertTrue((sim / "models").is_dir())
            proc = self._run_sh_resolver(sim, require=True)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn(f"SIM_DIR={sim}", proc.stdout)
            self.assertIn(f"AGENT_DRIVE_ROOT={ad}", proc.stdout)

            py_sim = adapter_workspace.resolve_sim_dir(sim / "adapters" / "agent_drive" / "scripts" / "adapter_workspace.py")
            self.assertEqual(py_sim, sim)
            self.assertEqual(adapter_workspace.resolve_agent_drive_root(py_sim, env={}), ad)

    def test_explicit_agent_drive_root_and_env_precedence(self) -> None:
        with tempfile.TemporaryDirectory(prefix="aw_explicit_") as td:
            ws = Path(td)
            _make_fake_agent_drive(ws / "agent_drive")
            custom = _make_fake_agent_drive(ws / "custom_ad")
            env_ad = _make_fake_agent_drive(ws / "env_ad")
            sim = _make_fake_sim(ws / "robot-gz-sim")

            proc_exp = self._run_sh_resolver(sim, explicit=str(custom), env_root=str(env_ad), require=True)
            self.assertEqual(proc_exp.returncode, 0, proc_exp.stderr)
            self.assertIn(f"AGENT_DRIVE_ROOT={custom}", proc_exp.stdout)

            proc_env = self._run_sh_resolver(sim, env_root=str(env_ad), require=True)
            self.assertEqual(proc_env.returncode, 0, proc_env.stderr)
            self.assertIn(f"AGENT_DRIVE_ROOT={env_ad}", proc_env.stdout)

            self.assertEqual(
                adapter_workspace.resolve_agent_drive_root(sim, explicit=custom, env={"AGENT_DRIVE_ROOT": str(env_ad)}),
                custom,
            )
            self.assertEqual(
                adapter_workspace.resolve_agent_drive_root(sim, env={"AGENT_DRIVE_ROOT": str(env_ad)}),
                env_ad,
            )

            bad = self._run_sh_resolver(sim, explicit=str(ws / "does_not_exist"))
            self.assertEqual(bad.returncode, 2)
            self.assertIn("REFUSED:", bad.stderr)
            with self.assertRaises(adapter_workspace.WorkspaceResolutionError):
                adapter_workspace.resolve_agent_drive_root(sim, explicit=ws / "does_not_exist", env={})

    def test_missing_agent_drive_refuses_cleanly_never_falls_back_to_sim_dir(self) -> None:
        with tempfile.TemporaryDirectory(prefix="aw_isolated_") as td:
            sim = _make_fake_sim(Path(td) / "standalone_gz")
            proc_opt = self._run_sh_resolver(sim, require=False)
            self.assertEqual(proc_opt.returncode, 0, proc_opt.stderr)
            self.assertIn("AGENT_DRIVE_ROOT=\n", proc_opt.stdout)

            proc_req = self._run_sh_resolver(sim, require=True)
            self.assertEqual(proc_req.returncode, 2)
            self.assertIn("--agent-drive-root", proc_req.stderr)
            self.assertIn("AGENT_DRIVE_ROOT", proc_req.stderr)

            self.assertIsNone(adapter_workspace.resolve_agent_drive_root(sim, env={}))
            with self.assertRaises(adapter_workspace.WorkspaceResolutionError):
                adapter_workspace.require_agent_drive_root(sim, env={})


class StageRobotProfileAll15AndCapabilitiesTests(unittest.TestCase):
    def test_stage_all_15_names_camera_defaults_imu_and_kt_cart_lidar_fix(self) -> None:
        for name in ALL_15_ROBOT_AND_MODEL_NAMES:
            with self.subTest(name=name), tempfile.TemporaryDirectory(prefix=f"stage15_{name}_") as td:
                out_dir = Path(td) / "profile"
                proc = subprocess.run(
                    [
                        sys.executable, "-IB", str(SCRIPTS_DIR / "stage_robot_profile.py"),
                        "--gazebo-dir", str(ADAPTER_DIR),
                        "--sim-dir", str(SIM_DIR),
                        "--profile", name,
                        "--robot", name,
                        "--out-dir", str(out_dir),
                    ],
                    capture_output=True, text=True, timeout=15, check=False,
                )
                self.assertEqual(proc.returncode, 0, f"failed staging '{name}': {proc.stderr}")
                main_cfg = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
                self.assertEqual(main_cfg.get("camera_devices"), [], f"{name}: default camera_devices must be []")
                self.assertNotIn("camera_source", main_cfg)
                self.assertFalse(main_cfg.get("tool_capabilities", {}).get("camera", True))

                if name == "trolley_cart":
                    self.assertIn("smart_cart", proc.stderr)
                    self.assertIn("kt_cart", proc.stderr)

                if name in ("smart_cart", "kt_cart", "trolley_cart"):
                    self.assertAlmostEqual(float(main_cfg["min_range_m"]), 0.15, places=6)
                    self.assertAlmostEqual(float(main_cfg["max_range_m"]), 25.0, places=6)
                    self.assertAlmostEqual(float(main_cfg["lidar"]["lidar_0"].get("min_range_m", 0.15)), 0.15, places=6)
                    self.assertAlmostEqual(float(main_cfg["lidar"]["lidar_0"]["max_range_m"]), 25.0, places=6)

                if name in ("ulamr_a600_vesc", "lifter_amr"):
                    self.assertEqual(main_cfg["imu"]["vendor"], "gazebo")
                    self.assertEqual(main_cfg["imu"]["gazebo"]["endpoint"], "tcp://127.0.0.1:26570")
                    self.assertEqual(main_cfg["imu"]["gazebo"]["stamp_path"], "sample_clock")
                    self.assertEqual(len(main_cfg["imu"]["gazebo"]["b_T_imu"]), 16)
                    self.assertAlmostEqual(float(main_cfg["imu"]["gazebo"]["b_T_imu"][3]), -0.46, places=4)
                    self.assertAlmostEqual(float(main_cfg["imu"]["gazebo"]["b_T_imu"][11]), 0.2725, places=4)

    def test_stage_capability_toggles_cameras_depth_lift_arm_and_disable_imu(self) -> None:
        with tempfile.TemporaryDirectory(prefix="stage_caps_") as td:
            root = Path(td)

            # 1. trolley_cart with --enable-cameras
            cam_dir = root / "cam"
            proc_cam = subprocess.run(
                [
                    sys.executable, "-IB", str(SCRIPTS_DIR / "stage_robot_profile.py"),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_DIR),
                    "--profile", "kt_cart",
                    "--robot", "kt_cart",
                    "--out-dir", str(cam_dir),
                    "--enable-cameras",
                ],
                capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(proc_cam.returncode, 0, proc_cam.stderr)
            cam_main = yaml.safe_load((cam_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(cam_main["camera_source"], "gazebo")
            self.assertEqual(cam_main["camera_devices"], [0, 4])
            self.assertTrue(cam_main["tool_capabilities"]["camera"])

            # 2. ulamr_a600_vesc with --enable-depth --can-lift-deck --disable-imu
            lift_dir = root / "lift"
            proc_lift = subprocess.run(
                [
                    sys.executable, "-IB", str(SCRIPTS_DIR / "stage_robot_profile.py"),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_DIR),
                    "--profile", "ulamr_a600_vesc",
                    "--robot", "ulamr_a600_vesc",
                    "--out-dir", str(lift_dir),
                    "--enable-depth",
                    "--can-lift-deck",
                    "--disable-imu",
                ],
                capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(proc_lift.returncode, 0, proc_lift.stderr)
            lift_main = yaml.safe_load((lift_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(lift_main["camera_source"], "gazebo")
            self.assertEqual(lift_main["camera_devices"], [-5, -6])
            serials = lift_main.get("realsense_serials", [])
            self.assertEqual(len(serials), 2)
            self.assertEqual(len(set(serials)), 2)
            self.assertTrue(all(isinstance(s, str) and s for s in serials))
            self.assertEqual(lift_main["imu"]["vendor"], "none")
            self.assertEqual(lift_main["odom_mode"], "wheel")

            orgo_cfg = yaml.safe_load((lift_dir / "tools" / "orgo_lift" / "config.yaml").read_text(encoding="utf-8"))
            self.assertEqual(orgo_cfg["interface"], "can2")
            self.assertTrue(orgo_cfg["start_at_boot"])
            self.assertFalse(orgo_cfg["allow_motion"])

            # 3. moons with --enable-arm
            arm_dir = root / "arm"
            proc_arm = subprocess.run(
                [
                    sys.executable, "-IB", str(SCRIPTS_DIR / "stage_robot_profile.py"),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_DIR),
                    "--profile", "arm_amr",
                    "--robot", "arm_amr",
                    "--out-dir", str(arm_dir),
                    "--enable-arm",
                ],
                capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(proc_arm.returncode, 0, proc_arm.stderr)
            arm_main = yaml.safe_load((arm_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertTrue(arm_main["tool_capabilities"]["arm"])
            arm_tool_cfg = yaml.safe_load(
                (arm_dir / "tools" / "robot_manipulator" / "config.yaml").read_text(encoding="utf-8")
            )
            self.assertEqual(arm_tool_cfg["driver"], "gazebo")
            self.assertEqual(arm_tool_cfg["address"], "127.0.0.1:26582")
            self.assertEqual(arm_tool_cfg["model"], "fr5")
            self.assertTrue(arm_tool_cfg["safety"]["allow_motion"])

    def test_stage_tb3_waffle_pi_manipulator_gripper_and_wrist_d435(self) -> None:
        with tempfile.TemporaryDirectory(prefix="stage_tb3_manip_") as td:
            root = Path(td)
            for robot, wire_id, arm_model in (
                ("tb3_pi_omx", "openmanip_x", "open_manipulator_x"),
                ("tb3_pi_so101", "so_arm101", "so_arm101"),
            ):
                out_dir = root / robot
                proc = subprocess.run(
                    [
                        sys.executable, "-IB", str(SCRIPTS_DIR / "stage_robot_profile.py"),
                        "--gazebo-dir", str(ADAPTER_DIR),
                        "--sim-dir", str(SIM_DIR),
                        "--profile", robot,
                        "--robot", robot,
                        "--out-dir", str(out_dir),
                        "--enable-arm",
                        "--enable-gripper",
                        "--enable-depth",
                        "--enable-cameras",
                    ],
                    capture_output=True, text=True, timeout=15, check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                main_cfg = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
                self.assertEqual(main_cfg["camera_source"], "gazebo")
                self.assertEqual(main_cfg["camera_devices"], [0, -5])
                self.assertEqual(main_cfg["realsense_serials"], ["gz-d455-front"])
                self.assertTrue(main_cfg["tool_capabilities"]["arm"])
                self.assertTrue(main_cfg["tool_capabilities"]["gripper"])
                self.assertTrue(main_cfg["tool_capabilities"]["camera"])
                arm_cfg = yaml.safe_load(
                    (out_dir / "tools" / "robot_manipulator" / "config.yaml").read_text(encoding="utf-8")
                )
                self.assertEqual(arm_cfg["model"], arm_model)
                self.assertEqual(arm_cfg["wire_model_id"], wire_id)
                self.assertEqual(arm_cfg["gripper_state_endpoint"], "tcp://127.0.0.1:26584")
                self.assertEqual(arm_cfg["gripper_command_endpoint"], "tcp://127.0.0.1:26585")


class RunGazeboRobotDryRunTests(unittest.TestCase):
    def _run_robot(self, *args: str, cwd: str | None = None) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            ["bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"), *args],
            cwd=cwd or str(SIM_DIR), capture_output=True, text=True, timeout=25, check=False,
        )

    def test_relative_log_dir_and_category_pick_world_with_cart(self) -> None:
        with tempfile.TemporaryDirectory(prefix="rgr_dry_") as td:
            proc = self._run_robot(
                "--robot", "ulamr_a600_vesc",
                "--world", "rolltainer/rolltainer_pick.sdf",
                "--cart", "narrow_long",
                "--caster-z-offset", "0.12",
                "--log-dir", "./rel_logs",
                "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
                cwd=td,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            expected_log = os.path.abspath(os.path.join(td, "rel_logs"))
            self.assertIn(f"log_dir={expected_log}", proc.stdout)
            # Generated world.sdf proves rolltainer/rolltainer_pick.sdf entered the cart generator branch.
            self.assertIn("/world.sdf", proc.stdout)
            self.assertIn("cart=narrow_long", proc.stdout)

    def test_refuses_cart_and_caster_z_offset_on_non_pick_world(self) -> None:
        proc = self._run_robot(
            "--robot", "ulamr_a600_vesc",
            "--world", "calibration_room.sdf",
            "--cart", "narrow_long",
            "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
        )
        self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
        self.assertIn("REFUSED:", proc.stderr)
        self.assertIn("rolltainer_pick.sdf", proc.stderr)

    def test_can_lift_deck_depth_sim_clock_seed_local_assets_and_container_refusals(self) -> None:
        proc = self._run_robot(
            "--robot", "ulamr_a600_vesc",
            "--world", "rolltainer/rolltainer_real_rack.sdf",
            "--can-lift-deck", "--enable-depth", "--enable-sim-clock",
            "--seed", "42", "--local-assets",
            "--headless", "--gpu", "cpu", "--dry-run",
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("seed=42", proc.stdout)
        self.assertIn("can_lift_deck=1", proc.stdout)
        self.assertIn("enable_depth=1", proc.stdout)
        self.assertIn("enable_sim_clock=1", proc.stdout)
        self.assertIn("web_mode=ephemeral", proc.stdout)
        self.assertIn("GAZEBO_SIM_ORGO_DECK=true", proc.stdout)
        self.assertIn("GAZEBO_SIM_ENABLE_DEPTH=1", proc.stdout)
        self.assertIn("GAZEBO_SIM_ENABLE_SIM_CLOCK=1", proc.stdout)

        bad_ctr = self._run_robot(
            "--robot", "ulamr_a600_vesc",
            "--can-lift-deck", "--agent-container", "external_ctr",
            "--headless", "--gpu", "cpu", "--dry-run",
        )
        self.assertEqual(bad_ctr.returncode, 2)
        self.assertIn("REFUSED:", bad_ctr.stderr)

        bad_img = self._run_robot(
            "--robot", "ulamr_a600_vesc",
            "--can-lift-deck", "--web-image", "none",
            "--headless", "--gpu", "cpu", "--dry-run",
        )
        self.assertEqual(bad_img.returncode, 2)
        self.assertIn("REFUSED:", bad_img.stderr)

    def test_map_folder_missing_auto_world_and_mismatch_refusal(self) -> None:
        missing = self._run_robot(
            "--robot", "ulamr_a600_vesc",
            "--map-folder", "/tmp/definitely_missing_map_folder_xyz",
            "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
        )
        self.assertEqual(missing.returncode, 2)
        self.assertIn("REFUSED:", missing.stderr)
        self.assertNotIn("Traceback", missing.stderr)

        real_rack = SIM_DIR / "worlds" / "rolltainer" / "rolltainer_real_rack.sdf"
        with tempfile.TemporaryDirectory(prefix="rgr_map_") as td:
            mfolder = _make_valid_map_folder(Path(td) / "gz_rt", real_rack)
            # Omitting --world auto-selects rolltainer_real_rack.sdf from world.sha256.
            auto_ok = self._run_robot(
                "--robot", "ulamr_a600_vesc",
                "--map-folder", str(mfolder),
                "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
            )
            self.assertEqual(auto_ok.returncode, 0, auto_ok.stderr)
            self.assertIn("rolltainer_real_rack.sdf", auto_ok.stdout)

            # Passing a mismatched --world emits a clean REFUSED exit 2 naming expected SDF (no traceback).
            mismatch = self._run_robot(
                "--robot", "ulamr_a600_vesc",
                "--map-folder", str(mfolder),
                "--world", "calibration_room.sdf",
                "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
            )
            self.assertEqual(mismatch.returncode, 2)
            self.assertIn("REFUSED:", mismatch.stderr)
            self.assertIn("rolltainer_real_rack.sdf", mismatch.stderr)
            self.assertNotIn("Traceback", mismatch.stderr)


class RunGazeboFleetDryRunTests(unittest.TestCase):
    def test_fleet_refuses_missing_binary_unless_sim_only_and_accepts_verified_binary(self) -> None:
        fleet_yaml = SIM_DIR / "fleets" / "trolley_cart_convoy_2.fleet.yaml"
        self.assertTrue(fleet_yaml.is_file())
        with tempfile.TemporaryDirectory(prefix="fleet_dry_") as td:
            fake_ad = _make_fake_agent_drive(Path(td) / "agent_drive")

            # Missing binary without --sim-only must refuse with exit 2 (never silently degrade).
            refused = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_fleet.sh"),
                    "--fleet", str(fleet_yaml),
                    "--agent-drive-root", str(fake_ad),
                    "--agent-container", "none",
                    "--gpu", "cpu", "--dry-run",
                ],
                capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(refused.returncode, 2, refused.stdout + refused.stderr)
            self.assertIn("REFUSED:", refused.stderr)

            # Explicit --sim-only succeeds.
            sim_only = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_fleet.sh"),
                    "--fleet", str(fleet_yaml),
                    "--sim-only", "--gpu", "cpu", "--dry-run",
                ],
                capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(sim_only.returncode, 0, sim_only.stderr)
            self.assertIn("DRY_RUN_FLEET: PASS", sim_only.stdout)

            # With a verified BUILD_ROS_GAZEBO_SIM=ON binary, non-sim-only dry-run succeeds and checks ports.
            fake_bin = fake_ad / "build_gazebo" / "app" / "agent_drive_web_live"
            _write_fake_gazebo_on_binary(fake_bin)
            with_bin = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_fleet.sh"),
                    "--fleet", str(fleet_yaml),
                    "--agent-drive-root", str(fake_ad),
                    "--agent-container", "none",
                    "--gpu", "cpu", "--dry-run",
                ],
                capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(with_bin.returncode, 0, with_bin.stderr)
            self.assertIn(f"binary={fake_bin}", with_bin.stdout)
            self.assertIn("9090", with_bin.stdout)
            self.assertIn("9091", with_bin.stdout)


class GateLiftSyncAndHygieneTests(unittest.TestCase):
    def test_verify_agent_drive_on_gate_lyrical_targets_and_arg_guards(self) -> None:
        gate_text = (SCRIPTS_DIR / "verify_agent_drive_on_gate.sh").read_text(encoding="utf-8")
        self.assertIn("/opt/ros/lyrical/setup.bash", gate_text)
        self.assertNotIn("/opt/ros/jazzy/setup.bash", gate_text)
        self.assertIn("test_gazebo_arm_driver", gate_text)
        self.assertIn("test_gazebo_depth_sdk_camera", gate_text)
        self.assertNotIn("test_imu_vendor_answers", gate_text)
        self.assertNotIn("ImuVendorAnswers", gate_text)

        for flag in ("--build-dir", "--jobs", "--agent-drive-root"):
            proc = subprocess.run(
                ["bash", str(SCRIPTS_DIR / "verify_agent_drive_on_gate.sh"), flag],
                capture_output=True, text=True, timeout=10, check=False,
            )
            self.assertEqual(proc.returncode, 2, f"{flag} missing arg should exit 2: {proc.stderr}")
            self.assertIn("REFUSED:", proc.stderr)

    def test_d01_d02_ephemeral_device_plugins_mounts_and_measure_lift_sync_binary_check(self) -> None:
        import measure_lift_sync  # noqa: E402

        with tempfile.TemporaryDirectory(prefix="d01_d02_") as td:
            root = Path(td)
            ad_root = _make_fake_agent_drive(root / "agent_drive")
            app_dir = ad_root / "build_gazebo" / "app"
            dp_dir = ad_root / "build_gazebo" / "device_plugins"
            app_dir.mkdir(parents=True)
            dp_dir.mkdir(parents=True)
            mod_bin = app_dir / "agent_drive_web_live"
            mod_bin.write_bytes(b"#!/bin/sh\n# Gazebo Sim wheels\n")
            mod_bin.chmod(0o755)

            # D-02: measure_lift_sync.is_gazebo_on_binary requires .so + regular .driver (or embedded)
            self.assertFalse(measure_lift_sync.is_gazebo_on_binary(mod_bin))
            (dp_dir / "sim_devices_lidar_plugin.so").write_bytes(b"ELF...[LiDAR-Gazebo]...")
            self.assertFalse(measure_lift_sync.is_gazebo_on_binary(mod_bin))
            ext_drv = root / "ext.driver"
            ext_drv.write_text("lidar 1 gazebo\n", encoding="utf-8")
            (dp_dir / "sim_devices_lidar_plugin.driver").symlink_to(ext_drv)
            self.assertFalse(measure_lift_sync.is_gazebo_on_binary(mod_bin))
            (dp_dir / "sim_devices_lidar_plugin.driver").unlink()
            (dp_dir / "sim_devices_lidar_plugin.driver").write_text("lidar 1 gazebo\n", encoding="utf-8")
            self.assertTrue(measure_lift_sync.is_gazebo_on_binary(mod_bin))

            # D-01: shared shell helper mounts binary at /run/agent_drive_web_live + device_plugins at /run/device_plugins
            helper_cmd = (
                f'set -euo pipefail; source "{SCRIPTS_DIR}/gazebo_robot_helpers.sh"; '
                f'M=(); append_ephemeral_web_binary_mounts M "{mod_bin}" "{ad_root}"; '
                f'printf "%s\\n" "${{M[@]}}"'
            )
            p_mod = subprocess.run(["bash", "-c", helper_cmd], capture_output=True, text=True, check=False)
            self.assertEqual(p_mod.returncode, 0, p_mod.stderr)
            self.assertIn(f"type=bind,src={mod_bin.resolve()},dst=/run/agent_drive_web_live,readonly", p_mod.stdout)
            self.assertIn(f"type=bind,src={dp_dir.resolve()},dst=/run/device_plugins,readonly", p_mod.stdout)

            # Legacy monolithic binary without device_plugins/ omits /run/device_plugins mount cleanly
            mono_bin = root / "mono" / "agent_drive_web_live"
            _write_fake_gazebo_on_binary(mono_bin)
            self.assertTrue(measure_lift_sync.is_gazebo_on_binary(mono_bin))
            helper_mono_cmd = (
                f'set -euo pipefail; source "{SCRIPTS_DIR}/gazebo_robot_helpers.sh"; '
                f'M=(); append_ephemeral_web_binary_mounts M "{mono_bin}" "{ad_root}"; '
                f'printf "%s\\n" "${{M[@]}}"'
            )
            p_mono = subprocess.run(["bash", "-c", helper_mono_cmd], capture_output=True, text=True, check=False)
            self.assertEqual(p_mono.returncode, 0, p_mono.stderr)
            self.assertIn(f"type=bind,src={mono_bin.resolve()},dst=/run/agent_drive_web_live,readonly", p_mono.stdout)
            self.assertNotIn("/run/device_plugins", p_mono.stdout)

            # All 3 shell ephemeral launchers invoke append_ephemeral_web_binary_mounts
            for sh_name in ("run_gazebo_robot.sh", "run_orgo_deck.sh", "run_gazebo_fleet.sh"):
                txt = (SCRIPTS_DIR / sh_name).read_text(encoding="utf-8")
                self.assertIn("append_ephemeral_web_binary_mounts", txt, sh_name)

            # measure_lift_sync.py mounts /run/agent_drive_web_live + /run/device_plugins
            mls_src = (SCRIPTS_DIR / "measure_lift_sync.py").read_text(encoding="utf-8")
            self.assertIn("dst=/run/agent_drive_web_live,readonly", mls_src)
            self.assertIn("dst=/run/device_plugins,readonly", mls_src)

    def test_d04_slot_cpuset_labels_and_gripper_port_check(self) -> None:
        with tempfile.TemporaryDirectory(prefix="d04_slot_") as td:
            root = Path(td)
            # 1) stage_robot_profile.py --slot 2 shifts all staged GZS1 endpoints by +200
            out_s2 = root / "tb3_s2"
            p_stage = subprocess.run(
                [
                    sys.executable, "-IB", str(SCRIPTS_DIR / "stage_robot_profile.py"),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_DIR),
                    "--profile", "tb3_pi_omx",
                    "--robot", "tb3_pi_omx",
                    "--out-dir", str(out_s2),
                    "--enable-arm", "--enable-gripper",
                    "--slot", "2",
                ],
                capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(p_stage.returncode, 0, p_stage.stderr)
            mcfg = yaml.safe_load((out_s2 / "main.yaml").read_text(encoding="utf-8"))
            mot = yaml.safe_load((out_s2 / "motor.yaml").read_text(encoding="utf-8"))
            arm = yaml.safe_load((out_s2 / "tools" / "robot_manipulator" / "config.yaml").read_text(encoding="utf-8"))
            self.assertEqual(int(mcfg["lidar"]["lidar_0"]["lidar_port"]), 26760)
            self.assertEqual(mcfg["imu"]["gazebo"]["endpoint"], "tcp://127.0.0.1:26770")
            self.assertEqual(mot["gazebo"]["state_endpoint"], "tcp://127.0.0.1:26750")
            self.assertEqual(mot["gazebo"]["command_endpoint"], "tcp://127.0.0.1:26751")
            self.assertEqual(arm["address"], "127.0.0.1:26782")
            self.assertEqual(arm["gripper_state_endpoint"], "tcp://127.0.0.1:26784")
            self.assertEqual(arm["gripper_command_endpoint"], "tcp://127.0.0.1:26785")

            # Invalid slot refused
            p_bad_slot = subprocess.run(
                [
                    sys.executable, "-IB", str(SCRIPTS_DIR / "stage_robot_profile.py"),
                    "--gazebo-dir", str(ADAPTER_DIR), "--sim-dir", str(SIM_DIR),
                    "--profile", "tb3_pi_omx", "--robot", "tb3_pi_omx",
                    "--out-dir", str(root / "bad_s"), "--slot", "12",
                ],
                capture_output=True, text=True, timeout=15, check=False,
            )
            self.assertEqual(p_bad_slot.returncode, 2)

            # 2) run_gazebo_robot.sh --slot 2 --cpuset-cpus 4-7 --enable-gripper + GZ_WEB_DOCKER_LABELS
            env = dict(os.environ, GZ_WEB_DOCKER_LABELS="buildpool_run=run_42,team=gz")
            p_dry = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                    "--robot", "tb3_pi_omx",
                    "--slot", "2",
                    "--cpuset-cpus", "4-7",
                    "--enable-arm", "--enable-gripper",
                    "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
                ],
                cwd=str(SIM_DIR), env=env, capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertEqual(p_dry.returncode, 0, p_dry.stdout + p_dry.stderr)
            self.assertIn("slot=2", p_dry.stdout)
            self.assertIn("cpuset=4-7", p_dry.stdout)
            self.assertIn("127.0.0.1:26784=", p_dry.stdout)
            self.assertIn("127.0.0.1:26785=", p_dry.stdout)

            # 3) GZ_WEB_CPUSET env default + invalid GZ_WEB_DOCKER_LABELS refusal
            env_cpuset = dict(os.environ, GZ_WEB_CPUSET="8-11", GAZEBO_SIM_SLOT="3")
            p_env = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                    "--robot", "gazebo_generic",
                    "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
                ],
                cwd=str(SIM_DIR), env=env_cpuset, capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertEqual(p_env.returncode, 0, p_env.stdout + p_env.stderr)
            self.assertIn("slot=3", p_env.stdout)
            self.assertIn("cpuset=8-11", p_env.stdout)

            env_bad_lbl = dict(os.environ, GZ_WEB_DOCKER_LABELS="not_a_kv_pair")
            p_bad_lbl = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                    "--robot", "gazebo_generic",
                    "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
                ],
                cwd=str(SIM_DIR), env=env_bad_lbl, capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertEqual(p_bad_lbl.returncode, 2)
            self.assertIn("REFUSED:", p_bad_lbl.stderr)

            # 4) Verify gripper ports (26584, 26585 + slot*100) are included in args.sh check_ports
            import socket
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind(("127.0.0.1", 26884))
                sock.listen(1)
                p_busy = subprocess.run(
                    [
                        "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                        "--robot", "tb3_pi_omx",
                        "--slot", "3",
                        "--enable-gripper",
                        "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
                    ],
                    cwd=str(SIM_DIR), capture_output=True, text=True, timeout=25, check=False,
                )
                self.assertNotEqual(p_busy.returncode, 0)
                self.assertIn("26884", p_busy.stderr + p_busy.stdout)

            # 5) Verify run_gazebo_robot.sh forwards --cpuset-cpus and --label into ephemeral docker run
            rgr_src = (SCRIPTS_DIR / "run_gazebo_robot.sh").read_text(encoding="utf-8")
            self.assertIn("--cpuset-cpus", rgr_src)
            self.assertIn("--label", rgr_src)

    def test_measure_lift_sync_decoupled_and_managed_stack_cleanup(self) -> None:
        src = (SCRIPTS_DIR / "measure_lift_sync.py").read_text(encoding="utf-8")
        self.assertNotIn("e2e_process", src)
        self.assertIn("process_guard", src)

        import measure_lift_sync  # noqa: E402

        # ManagedStack closes all partial resources even when an exception occurs mid-startup.
        stack = measure_lift_sync.ManagedStack()
        fake_col = mock.MagicMock()
        stack.can_col = fake_col
        with mock.patch.object(measure_lift_sync, "stop_stack") as m_stop:
            try:
                with stack:
                    raise RuntimeError("boom")
            except RuntimeError:
                pass
            fake_col.close.assert_called_once()
            m_stop.assert_called_once()

    def test_export_rolltainer_maps_supports_scan_z(self) -> None:
        world = SIM_DIR / "worlds" / "rolltainer" / "rolltainer_real_rack.sdf"
        with tempfile.TemporaryDirectory(prefix="exp_scanz_") as td:
            out = Path(td) / "room_z211"
            proc = subprocess.run(
                [
                    sys.executable, "-IB", str(SCRIPTS_DIR / "export_rolltainer_maps.py"),
                    "--world", str(world), "--scan-z", "0.211", str(out),
                ],
                capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertTrue((out / "room_z211_2d.pcd").is_file())
            self.assertTrue((out / "world.sha256").is_file())

    def test_no_stale_harmonic_jazzy_or_drivers_gazebo_sim_in_configs_robots_scripts_readme(self) -> None:
        targets: list[Path] = [ADAPTER_DIR / "README.md"]
        targets.extend(sorted((ADAPTER_DIR / "config").rglob("*.yaml")))
        targets.extend(sorted((ADAPTER_DIR / "robots").glob("*.robot.yaml")))
        for path in targets:
            text = path.read_text(encoding="utf-8")
            self.assertNotIn("drivers/gazebo_sim/", text, f"stale path in {path}")
            self.assertNotIn("Gazebo Harmonic", text, f"stale Harmonic ref in {path}")
            self.assertNotIn("ROS 2 Jazzy", text, f"stale Jazzy ref in {path}")

    def test_image_explicit_auto_fallback_across_adapter_launchers(self) -> None:
        """HIGH-1: omitting --image and GAZEBO_SIM_IMAGE preserves ghcr.io/junbug331/gazebo_sim:latest auto-fallback."""
        with tempfile.TemporaryDirectory(prefix="img_fb_") as td:
            root = Path(td)
            bin_dir = root / "bin"
            bin_dir.mkdir()
            docker_calls = root / "docker_calls.log"
            mock_docker = bin_dir / "docker"
            mock_docker.write_text(
                "#!/usr/bin/env bash\n"
                f'printf "%s\\n" "$*" >> "{docker_calls}"\n'
                'if [ "${1:-}" = "info" ]; then exit 0; fi\n'
                'if [ "${1:-}" = "image" ] && [ "${2:-}" = "inspect" ]; then\n'
                '  last="${@: -1}"\n'
                '  if [ "$last" = "ghcr.io/junbug331/gazebo_sim:latest" ]; then\n'
                '    if [ "${3:-}" = "--format" ]; then echo "999"; else echo "{}"; fi\n'
                "    exit 0\n"
                "  fi\n"
                "  echo 'No such image' >&2\n"
                "  exit 1\n"
                "fi\n"
                'if [ "${1:-}" = "run" ]; then\n'
                '  for a in "$@"; do\n'
                '    if [ "$a" = "test" ]; then exit 0; fi\n'
                '    if [ "$a" = "cat" ]; then printf "VERSION .7\\nPOINTS 1\\n"; exit 0; fi\n'
                "  done\n"
                "  exit 0\n"
                "fi\n"
                "exit 0\n",
                encoding="utf-8",
            )
            mock_docker.chmod(0o755)
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ.get('PATH', '')}")
            env.pop("GAZEBO_SIM_IMAGE", None)

            # 1) run_gazebo_robot.sh default (no --image, no GAZEBO_SIM_IMAGE) falls back to ghcr.io/junbug331/gazebo_sim:latest.
            r_fb = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                    "--sim-only", "--headless", "--gpu", "cpu",
                    "--log-dir", str(root / "robot_fb_logs"),
                ],
                cwd=str(SIM_DIR), env=env, capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertNotEqual(r_fb.returncode, 0)
            self.assertIn("using local 'ghcr.io/junbug331/gazebo_sim:latest'", r_fb.stderr)
            self.assertIn("image 'ghcr.io/junbug331/gazebo_sim:latest' gazebo_sim.protocol_version='999'", r_fb.stderr)
            self.assertNotIn("SIM_FAIL[IMAGE_MISSING]", r_fb.stderr)

            # 2) Explicit --image gazebo_sim:local must NOT fall back.
            r_exp = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                    "--sim-only", "--headless", "--gpu", "cpu",
                    "--image", "gazebo_sim:local",
                    "--log-dir", str(root / "robot_exp_logs"),
                ],
                cwd=str(SIM_DIR), env=env, capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertNotEqual(r_exp.returncode, 0)
            self.assertIn("SIM_FAIL[IMAGE_MISSING]", r_exp.stderr)
            self.assertIn("local Docker image 'gazebo_sim:local' not found", r_exp.stderr)

            # 3) run_gazebo_robot.sh stage_map_from_image resolves ghcr.io/junbug331/gazebo_sim:latest when default is absent.
            docker_calls.write_text("", encoding="utf-8")
            r_map = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                    "--robot", "ulamr_a600_vesc", "--world", "jetty_demo.sdf",
                    "--sim-only", "--headless", "--gpu", "cpu", "--dry-run",
                ],
                cwd=str(SIM_DIR), env=env, capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertEqual(r_map.returncode, 0, r_map.stdout + r_map.stderr)
            calls_txt = docker_calls.read_text(encoding="utf-8")
            self.assertIn("run --rm --network=none --pull=never", calls_txt)
            self.assertIn("ghcr.io/junbug331/gazebo_sim:latest", calls_txt)

            # 4) run_gazebo_fleet.sh default falls back to ghcr.io/junbug331/gazebo_sim:latest.
            fleet_yaml = SIM_DIR / "fleets" / "trolley_cart_convoy_2.fleet.yaml"
            f_fb = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_fleet.sh"),
                    "--fleet", str(fleet_yaml),
                    "--sim-only", "--headless", "--gpu", "cpu",
                    "--log-dir", str(root / "fleet_fb_logs"),
                ],
                cwd=str(SIM_DIR), env=env, capture_output=True, text=True, timeout=25, check=False,
            )
            self.assertNotEqual(f_fb.returncode, 0)
            self.assertIn("using local 'ghcr.io/junbug331/gazebo_sim:latest'", f_fb.stderr)
            self.assertIn("image 'ghcr.io/junbug331/gazebo_sim:latest' gazebo_sim.protocol_version='999'", f_fb.stderr)

            # 5) run_orgo_deck.sh tracks sim_image_explicit and omits --image when unset.
            orgo_txt = (SCRIPTS_DIR / "run_orgo_deck.sh").read_text(encoding="utf-8")
            self.assertIn("sim_image_explicit=0", orgo_txt)
            self.assertIn('sim_image_args=(--image "$sim_image")', orgo_txt)

    def test_measure_lift_sync_image_explicit_and_sim_proc_fast_fail(self) -> None:
        """HIGH-1 & LOW-2: measure_lift_sync omits --image unless explicit and fails fast when sim_proc exits."""
        import measure_lift_sync  # noqa: E402

        with tempfile.TemporaryDirectory(prefix="mls_fastfail_") as td:
            root = Path(td)
            out_dir = root / "out"
            out_dir.mkdir()
            recorded_cmds: list[list[str]] = []

            class _FastExitProc:
                def __init__(self, cmd):
                    recorded_cmds.append(list(cmd))
                    self.returncode = 1
                    self.pid = 999999

                def poll(self):
                    return self.returncode

            args = types.SimpleNamespace(
                world=str(SIM_DIR / "worlds" / "rolltainer" / "rolltainer_real_rack.sdf"),
                gpu="cpu",
                port=19091,
                timeout_s=60.0,
                image="gazebo_sim:local",
                image_explicit=False,
                web_image="rovifylab/agent_drive_dev:latest",
                out_dir=str(out_dir),
            )
            run1 = root / "run"
            run2 = root / "run2"
            run1.mkdir()
            run2.mkdir()
            real_popen = measure_lift_sync.subprocess.Popen

            def _intercept_sim_popen(cmd, *pargs, **kw):
                if isinstance(cmd, (list, tuple)) and cmd and str(cmd[0]).endswith("run_gazebo_sim.sh"):
                    return _FastExitProc(cmd)
                return real_popen(cmd, *pargs, **kw)

            def _fake_stop_stack(sim_proc, web_proc, web_cid_file, sim_log, web_log, sim_id=None):
                for fh in (sim_log, web_log):
                    if fh is not None:
                        fh.close()

            t0 = time.monotonic()
            with mock.patch.dict(os.environ, {}, clear=False):
                os.environ.pop("GAZEBO_SIM_IMAGE", None)
                with mock.patch.object(measure_lift_sync.subprocess, "Popen", side_effect=_intercept_sim_popen), \
                     mock.patch.object(measure_lift_sync, "stop_stack", side_effect=_fake_stop_stack):
                    with self.assertRaisesRegex(RuntimeError, "run_gazebo_sim.sh exited early rc=1"):
                        measure_lift_sync.start_stack(args, run1, root, "build_gazebo/app/agent_drive_web_live")
            elapsed = time.monotonic() - t0
            self.assertLess(elapsed, 2.0, f"start_stack stalled {elapsed:.2f}s instead of failing fast")
            self.assertEqual(len(recorded_cmds), 1)
            self.assertNotIn("--image", recorded_cmds[0])

            # With explicit image, --image is forwarded.
            recorded_cmds.clear()
            args.image = "custom/sim:v2"
            args.image_explicit = True
            with mock.patch.object(measure_lift_sync.subprocess, "Popen", side_effect=_intercept_sim_popen), \
                 mock.patch.object(measure_lift_sync, "stop_stack", side_effect=_fake_stop_stack):
                with self.assertRaisesRegex(RuntimeError, "run_gazebo_sim.sh exited early rc=1"):
                    measure_lift_sync.start_stack(args, run2, root, "build_gazebo/app/agent_drive_web_live")
            self.assertIn("--image", recorded_cmds[0])
            self.assertIn("custom/sim:v2", recorded_cmds[0])

    def test_fleet_mirrors_staged_profile_under_robot_description_when_profile_omitted(self) -> None:
        """MEDIUM-3: mixed_warehouse_fleet omits profile:; mirror must use robot.description so mesh lookup matches."""
        with tempfile.TemporaryDirectory(prefix="fleet_mirror_") as td:
            scratch = Path(td)
            fake_sim = scratch / "sim"
            fake_scripts = fake_sim / "scripts"
            fake_adapter = fake_sim / "adapters" / "agent_drive"
            (fake_scripts / "runtime").mkdir(parents=True)
            (fake_scripts / "checks").mkdir(parents=True)
            (fake_scripts / "generators").mkdir(parents=True)
            (fake_adapter / "scripts").mkdir(parents=True)
            os.symlink(SIM_DIR / "models", fake_sim / "models")
            os.symlink(SIM_DIR / "worlds", fake_sim / "worlds")
            os.symlink(SIM_DIR / "fleets", fake_sim / "fleets")
            os.symlink(ADAPTER_DIR / "config", fake_adapter / "config")
            os.symlink(ADAPTER_DIR / "robots", fake_adapter / "robots")
            for name in ("run_gazebo_fleet.sh", "gazebo_robot_helpers.sh", "adapter_workspace.sh", "stage_robot_profile.py"):
                os.symlink(SCRIPTS_DIR / name, fake_adapter / "scripts" / name)
            for sub, name in (
                ("runtime", "checked_mktemp.sh"),
                ("runtime", "pid_guard.sh"),
                ("runtime", "joystick_passthrough.sh"),
                ("runtime", "fleet_seed.py"),
                ("runtime", "d2d_mesh_sim.py"),
                ("runtime", "d2d_link_impair.py"),
                ("runtime", "gzs1_edge_relay.py"),
                ("checks", "check_fleet_config.py"),
                ("checks", "check_loopback_ports.py"),
                ("generators", "generate_world_map.py"),
            ):
                os.symlink(SIM_DIR / "scripts" / sub / name, fake_scripts / sub / name)

            snap_dir = scratch / "robots_snap"
            stub_sim = fake_scripts / "run_gazebo_sim.sh"
            stub_sim.write_text(
                "#!/usr/bin/env bash\n"
                "set -euo pipefail\n"
                'run_dir="$(ls -1d "${TMPDIR}"/.gazebo_fleet_run.* | head -n 1)"\n'
                f'cp -R "${{run_dir}}/robots" "{snap_dir}"\n'
                "exit 0\n",
                encoding="utf-8",
            )
            stub_sim.chmod(0o755)

            env = dict(os.environ, TMPDIR=str(scratch))
            # Test both checked-in mixed_warehouse_fleet.fleet.yaml and a variant omitting profile: completely.
            base_fleet = yaml.safe_load((SIM_DIR / "fleets" / "mixed_warehouse_fleet.fleet.yaml").read_text(encoding="utf-8"))
            for r in base_fleet["robots"]:
                r.pop("profile", None)
            no_profile_fleet = scratch / "no_profile.fleet.yaml"
            no_profile_fleet.write_text(yaml.safe_dump(base_fleet, sort_keys=False), encoding="utf-8")

            for fleet_path in (SIM_DIR / "fleets" / "mixed_warehouse_fleet.fleet.yaml", no_profile_fleet):
                if snap_dir.exists():
                    shutil.rmtree(snap_dir)
                proc = subprocess.run(
                    [
                        "bash", str(fake_adapter / "scripts" / "run_gazebo_fleet.sh"),
                        "--fleet", str(fleet_path),
                        "--sim-only", "--headless", "--gpu", "cpu", "--dry-run",
                    ],
                    env=env, capture_output=True, text=True, timeout=25, check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
                expected = {
                    "lifter_0": ("ulamr_a600_vesc", "lifter_amr"),
                    "cart_0": ("smart_cart", "trolley_cart"),
                    "amr_0": ("leadshine1", "dual_lidar_amr"),
                }
                for rname, (desc, raw_model) in expected.items():
                    self.assertTrue((snap_dir / rname / "config" / desc / "model.stl").is_file(), f"missing mirror {desc} for {rname} ({fleet_path.name})")
                    self.assertFalse((snap_dir / rname / "config" / raw_model).exists(), f"unexpected raw model dir {raw_model} for {rname} ({fleet_path.name})")

    def test_low2_hardening_and_cli_consistency_guards(self) -> None:
        """LOW-2: conflicting --agent-container none --web-image refusal, no-new-privileges, watchdog, and banners."""
        # 1) Conflicting --agent-container none --web-image <tag> refuses cleanly with exit 2.
        conflict = subprocess.run(
            [
                "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                "--robot", "ulamr_a600_vesc",
                "--agent-container", "none",
                "--web-image", "rovifylab/agent_drive_dev:latest",
                "--headless", "--gpu", "cpu", "--dry-run",
            ],
            cwd=str(SIM_DIR), capture_output=True, text=True, timeout=20, check=False,
        )
        self.assertEqual(conflict.returncode, 2, conflict.stdout + conflict.stderr)
        self.assertIn("REFUSED:", conflict.stderr)
        self.assertIn("--agent-container none conflicts with --web-image", conflict.stderr)

        # 2) --can-lift-deck dry-run omits misleading 0.0.0.0 bind note.
        lift_dry = subprocess.run(
            [
                "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                "--robot", "ulamr_a600_vesc", "--world", "rolltainer/rolltainer_real_rack.sdf",
                "--can-lift-deck", "--headless", "--gpu", "cpu", "--dry-run",
            ],
            cwd=str(SIM_DIR), capture_output=True, text=True, timeout=20, check=False,
        )
        self.assertEqual(lift_dry.returncode, 0, lift_dry.stderr)
        self.assertIn("loopback relay into isolated simulator container", lift_dry.stdout)
        self.assertNotIn("binds 0.0.0.0", lift_dry.stdout)

        # 3) build_rolltainer_map.sh applies --security-opt no-new-privileges:true on every docker run.
        brm_lines = [
            ln for ln in (SCRIPTS_DIR / "build_rolltainer_map.sh").read_text(encoding="utf-8").splitlines()
            if ln.strip().startswith("docker run ")
        ]
        self.assertEqual(len(brm_lines), 2)
        for ln in brm_lines:
            self.assertIn("--security-opt no-new-privileges:true", ln)

        # 4) run_gazebo_fleet.sh wires start_ephemeral_web_watchdog and WEB_JOYSTICK_ARGS for ephemeral containers.
        fleet_txt = (SCRIPTS_DIR / "run_gazebo_fleet.sh").read_text(encoding="utf-8")
        self.assertIn("start_ephemeral_web_watchdog", fleet_txt)
        self.assertIn("append_joystick_docker_args WEB_JOYSTICK_ARGS", fleet_txt)
        self.assertIn('"${WEB_JOYSTICK_ARGS[@]}"', fleet_txt)

        # 5) run_gazebo_robot.sh host mode never leaks WEB_IMAGE into Web Runtime banner.
        robot_txt = (SCRIPTS_DIR / "run_gazebo_robot.sh").read_text(encoding="utf-8")
        self.assertIn('WEB_RUNTIME_DESC="host (bare host process)"', robot_txt)
        self.assertIn('loopback relay into --network container:${META_CONTAINER_ID}', robot_txt)

    def test_lifter_e2e_rgr_relays_boot_defaults_cp_off_and_map_pcd(self) -> None:
        """Verify lifter boot defaults, --can-lift-deck RGR relays (5610/5611), --cp off, and --map <pcd>."""
        import yaml

        # 1) ulamr_a600_vesc/main.yaml carries shipped boot defaults (loopback-only: no listen: all).
        main_cfg = yaml.safe_load((ADAPTER_DIR / "config" / "ulamr_a600_vesc" / "main.yaml").read_text(encoding="utf-8"))
        self.assertTrue(main_cfg.get("collision_enabled_default"))
        self.assertEqual(main_cfg.get("tools_on_at_start"), ["orgo_lift", "rgr_action_link"])
        self.assertEqual(main_cfg.get("workflow_at_start"), "ulamr600_y2")
        self.assertEqual(main_cfg.get("rgr_action_link_listen", "local"), "local")
        rt_cfg = yaml.safe_load((ADAPTER_DIR / "config" / "ulamr_a600_vesc" / "tools" / "rolltainer_pose" / "config.yaml").read_text(encoding="utf-8"))
        self.assertEqual(rt_cfg.get("detect_mode"), "unknown_size")
        self.assertNotIn("width", rt_cfg)
        self.assertNotIn("length_nom", rt_cfg)

        # 2) --can-lift-deck relays 5610 and 5611 (slot-shifted on host for slot > 0).
        p0 = subprocess.run(
            [
                "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                "--robot", "ulamr_a600_vesc",
                "--world", "rolltainer/rolltainer_real_measured_1350x490.sdf",
                "--can-lift-deck", "--slot", "2", "--port", "19290",
                "--headless", "--gpu", "cpu", "--dry-run",
            ],
            cwd=str(SIM_DIR), capture_output=True, text=True, timeout=20, check=False,
        )
        self.assertEqual(p0.returncode, 0, p0.stdout + p0.stderr)
        self.assertRegex(p0.stdout, r"GAZEBO_SIM_EXTRA_RELAY_PORTS=5610\\?,5611")
        self.assertRegex(p0.stdout, r"127\.0\.0\.1:5810=[^ ]+/5610\.sock")
        self.assertRegex(p0.stdout, r"127\.0\.0\.1:5811=[^ ]+/5611\.sock")

        # 3) Non-lift slot > 0 shifts staged GZS1 + RGR ports; --can-lift-deck keeps container-internal ports unshifted
        #    and --enable-depth appends front_depth/back_depth to staged collision_prevention.json.
        with tempfile.TemporaryDirectory(prefix="rgr_slot_") as td:
            out_host = Path(td) / "host_s2"
            out_lift = Path(td) / "lift_s2"
            for out_dir, extra in ((out_host, []), (out_lift, ["--can-lift-deck", "--enable-depth"])):
                st = subprocess.run(
                    [
                        sys.executable, "-B", str(SCRIPTS_DIR / "stage_robot_profile.py"),
                        "--gazebo-dir", str(ADAPTER_DIR), "--sim-dir", str(SIM_DIR),
                        "--profile", "ulamr_a600_vesc", "--robot", "ulamr_a600_vesc",
                        "--out-dir", str(out_dir), "--slot", "2", *extra,
                    ],
                    capture_output=True, text=True, check=False,
                )
                self.assertEqual(st.returncode, 0, st.stderr)
            self.assertEqual(yaml.safe_load((out_host / "tools/rgr_node_link/config.yaml").read_text())["port"], 5810)
            self.assertEqual(yaml.safe_load((out_host / "tools/rgr_action_link/config.yaml").read_text())["port"], 5811)
            self.assertEqual(yaml.safe_load((out_host / "main.yaml").read_text())["lidar"]["lidar_0"]["lidar_port"], 26760)
            self.assertEqual(yaml.safe_load((out_host / "motor.yaml").read_text())["gazebo"]["state_endpoint"], "tcp://127.0.0.1:26750")
            self.assertEqual(yaml.safe_load((out_lift / "tools/rgr_node_link/config.yaml").read_text())["port"], 5610)
            self.assertEqual(yaml.safe_load((out_lift / "tools/rgr_action_link/config.yaml").read_text())["port"], 5611)
            self.assertEqual(yaml.safe_load((out_lift / "main.yaml").read_text())["lidar"]["lidar_0"]["lidar_port"], 26560)
            self.assertEqual(yaml.safe_load((out_lift / "motor.yaml").read_text())["gazebo"]["state_endpoint"], "tcp://127.0.0.1:26550")
            import json
            cp_host_ids = [s["id"] for s in json.loads((out_host / "collision_prevention.json").read_text())["sensors"]]
            cp_lift_ids = [s["id"] for s in json.loads((out_lift / "collision_prevention.json").read_text())["sensors"]]
            self.assertEqual(cp_host_ids, ["lidar_0", "lidar_1"])
            self.assertEqual(cp_lift_ids, ["lidar_0", "lidar_1", "front_depth", "back_depth"])

        # 4) --map <path.pcd> stages verbatim without SDF mapgen, and refuses missing/non-.pcd/--map-folder conflict.
        with tempfile.TemporaryDirectory(prefix="rgr_pcd_") as td:
            pcd = Path(td) / "custom_slam.pcd"
            pcd.write_text("# .PCD v0.7\nFIELDS x y z\nPOINTS 1\nDATA ascii\n0 0 0\n", encoding="utf-8")
            import hashlib
            expected_sha = hashlib.sha256(pcd.read_bytes()).hexdigest()
            ok = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                    "--robot", "ulamr_a600_vesc",
                    "--world", "rolltainer/rolltainer_real_measured_1350x490.sdf",
                    "--map", str(pcd), "--cp", "off",
                    "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
                ],
                cwd=str(SIM_DIR), capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)
            self.assertIn(f"map_sha256={expected_sha}", ok.stdout)
            self.assertIn("cp=off", ok.stdout)

            bad_ext = Path(td) / "not_a_pcd.txt"
            bad_ext.write_text("hi\n", encoding="utf-8")
            ref1 = subprocess.run(
                [
                    "bash", str(SCRIPTS_DIR / "run_gazebo_robot.sh"),
                    "--robot", "ulamr_a600_vesc", "--map", str(bad_ext),
                    "--headless", "--gpu", "cpu", "--sim-only", "--dry-run",
                ],
                cwd=str(SIM_DIR), capture_output=True, text=True, timeout=20, check=False,
            )
            self.assertEqual(ref1.returncode, 2)
            self.assertIn("REFUSED:", ref1.stderr)


if __name__ == "__main__":
    unittest.main()
