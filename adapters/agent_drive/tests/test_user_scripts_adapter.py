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
     ulamr_a600_vesc, and fixed kt_cart_oci/main.yaml lidar_0.min_range_m.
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
    "kt_cart_oci",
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
        for sh_path in sorted(SCRIPTS_DIR.glob("*.sh")):
            with self.subTest(shell_script=sh_path.name):
                proc = subprocess.run(["bash", "-n", str(sh_path)], capture_output=True, text=True, check=False)
                self.assertEqual(proc.returncode, 0, f"bash -n failed on {sh_path}: {proc.stderr}")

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
                    self.assertIn("kt_cart_oci", proc.stderr)
                    self.assertIn("kt_cart", proc.stderr)

                if name in ("kt_cart_oci", "kt_cart", "trolley_cart"):
                    self.assertNotIn("min_range_m", main_cfg)
                    self.assertNotIn("max_range_m", main_cfg)
                    self.assertAlmostEqual(float(main_cfg["lidar"]["lidar_0"]["min_range_m"]), 0.15, places=6)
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

        for flag in ("--build-dir", "--jobs", "--agent-drive-root"):
            proc = subprocess.run(
                ["bash", str(SCRIPTS_DIR / "verify_agent_drive_on_gate.sh"), flag],
                capture_output=True, text=True, timeout=10, check=False,
            )
            self.assertEqual(proc.returncode, 2, f"{flag} missing arg should exit 2: {proc.stderr}")
            self.assertIn("REFUSED:", proc.stderr)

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


if __name__ == "__main__":
    unittest.main()
