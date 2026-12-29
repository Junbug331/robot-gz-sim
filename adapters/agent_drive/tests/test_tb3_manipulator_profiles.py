#!/usr/bin/env python3
"""Adapter conformance, staging, launch sensor param, and FIDELITY.md tests for
tb3_pi_omx, tb3_burger_omx, and tb3_pi_so101.
"""
from __future__ import annotations

import contextlib
import importlib.util
import re
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path

import yaml

SIM_ROOT = Path(__file__).resolve().parents[3]
ADAPTER_DIR = SIM_ROOT / "adapters" / "agent_drive"
ROBOTS_DIR = ADAPTER_DIR / "robots"
CONFIG_DIR = ADAPTER_DIR / "config"
MODELS_DIR = SIM_ROOT / "models"
STAGE_SCRIPT = ADAPTER_DIR / "scripts" / "stage_robot_profile.py"
LAUNCH_PATH = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch" / "generic_diff_drive_sim.launch.py"


class _StubAction:
    def __init__(self, *args, **kwargs):
        pass


@contextlib.contextmanager
def _load_launch_module():
    stub_names = (
        "ament_index_python",
        "ament_index_python.packages",
        "launch",
        "launch.actions",
        "launch.event_handlers",
        "launch.events",
        "launch.launch_description_sources",
        "launch.substitutions",
        "launch_ros",
        "launch_ros.actions",
        "launch_ros.parameter_descriptions",
    )
    saved = {name: sys.modules.get(name) for name in stub_names}
    try:
        for name in stub_names:
            mod = types.ModuleType(name)
            mod.__getattr__ = lambda _attr: _StubAction  # type: ignore[method-assign]
            sys.modules[name] = mod
        spec = importlib.util.spec_from_file_location("generic_diff_drive_sim_launch_tb3", str(LAUNCH_PATH))
        assert spec and spec.loader
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        mod.MODELS_ROOT = str(MODELS_DIR)
        yield mod
    finally:
        for name, orig in saved.items():
            if orig is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = orig


class Tb3ManipulatorProfilesTests(unittest.TestCase):
    ROBOTS = {
        "tb3_pi_omx": ("open_manipulator_x", "openmanip_x", 0.288, 7.88),
        "tb3_burger_omx": ("open_manipulator_x", "openmanip_x", 0.160, 6.67),
        "tb3_pi_so101": ("so_arm101", "so_arm101", 0.288, 7.88),
    }

    def test_launch_kinematics_preserves_d435_extrinsics_and_min_depth(self) -> None:
        with _load_launch_module() as launch_mod:
            for stem in self.ROBOTS:
                with self.subTest(robot=stem):
                    kin = launch_mod._load_robot_kinematics(stem)
                    self.assertTrue(kin["has_depth"])
                    fd = kin["front_depth"]
                    self.assertTrue(fd["present"])
                    self.assertEqual(fd["model"], "realsense_d435")
                    self.assertEqual(fd["ros_ns"], "wrist_d435")
                    self.assertAlmostEqual(float(fd["baseline_m"]), 0.050, places=6)
                    # D435 min_depth_m = 0.195 m must NOT be clamped up to D455's 0.35 m!
                    self.assertAlmostEqual(float(fd["min_depth_m"]), 0.195, places=6)
                    self.assertEqual(kin["front_depth_t_color_from_depth_opt_m"], [0.015, 0.0, 0.0])

            # Verify existing lifter_amr D455 extrinsics are untouched.
            lifter_kin = launch_mod._load_robot_kinematics("lifter_amr")
            self.assertEqual(lifter_kin["front_depth_t_color_from_depth_opt_m"], [-0.059, 0.0, 0.0])
            self.assertAlmostEqual(float(lifter_kin["front_depth"]["min_depth_m"]), 0.32, places=6)

    def test_configs_robots_and_fidelity_registers_are_consistent(self) -> None:
        valid_status = ("SAME", "GAP", "INTENDED", "UNKNOWN")
        valid_scope = ("GENERIC", "ROBOT")
        for stem, (arm_model, wire_id, wb, max_w) in self.ROBOTS.items():
            with self.subTest(robot=stem):
                ry = ROBOTS_DIR / f"{stem}.robot.yaml"
                fm = ROBOTS_DIR / stem / "FIDELITY.md"
                main_y = CONFIG_DIR / stem / "main.yaml"
                motor_y = CONFIG_DIR / stem / "motor.yaml"
                arm_y = CONFIG_DIR / stem / "tools" / "robot_manipulator" / "config.yaml"
                for p in (ry, fm, main_y, motor_y, arm_y):
                    self.assertTrue(p.is_file(), f"missing {p}")

                rdata = yaml.safe_load(ry.read_text(encoding="utf-8"))
                mdata = yaml.safe_load(main_y.read_text(encoding="utf-8"))
                motdata = yaml.safe_load(motor_y.read_text(encoding="utf-8"))
                adata = yaml.safe_load(arm_y.read_text(encoding="utf-8"))

                self.assertFalse(mdata["simulation_enabled"])
                self.assertEqual(mdata["robot"]["name"], stem)
                self.assertEqual(mdata["robot"]["description"], stem)
                self.assertAlmostEqual(float(mdata["wheel_base"]), wb, places=6)
                if "wheel_base_m" in motdata:
                    self.assertAlmostEqual(float(motdata["wheel_base_m"]), wb, places=6)
                self.assertAlmostEqual(float(motdata["gazebo"]["max_wheel_speed_rad_s"]), max_w, places=4)
                self.assertEqual(mdata["lidar"]["lidar_0"]["simulated_model"], "lds_02")
                self.assertEqual(adata["driver"], "gazebo")
                self.assertEqual(adata["model"], arm_model)
                self.assertEqual(adata["wire_model_id"], wire_id)
                self.assertEqual(adata["gripper_state_endpoint"], "tcp://127.0.0.1:26584")
                self.assertEqual(adata["gripper_command_endpoint"], "tcp://127.0.0.1:26585")
                self.assertEqual(rdata["arm"]["wire_model_id"], wire_id)

                # Verify FIDELITY.md rows follow strict vocabulary and B-L1 reflects lds_02.
                fm_text = fm.read_text(encoding="utf-8")
                rows = 0
                b_l1_line = ""
                for line in fm_text.splitlines():
                    if not re.match(r"^\|\s*[A-Z]-[A-Z0-9]+(?:-[0-9]+)?\s*\|", line):
                        continue
                    cols = [c.strip() for c in re.split(r"(?<!\\)\|", line.strip().strip("|"))]
                    self.assertEqual(len(cols), 8, f"bad row in {fm}: {line}")
                    if cols[0] == "B-L1":
                        b_l1_line = line
                    st_word = cols[6].split()[0].rstrip(":,;.")
                    sc_word = cols[7].split()[0].rstrip(":,;.")
                    self.assertIn(st_word, valid_status)
                    self.assertIn(sc_word, valid_scope)
                    rows += 1
                self.assertGreaterEqual(rows, 10)
                self.assertTrue(b_l1_line, f"missing B-L1 row in {fm}")
                self.assertIn("lds_02", b_l1_line)
                self.assertNotIn("stl27l", b_l1_line)

        index_text = (ADAPTER_DIR / "FIDELITY.md").read_text(encoding="utf-8")
        for stem in self.ROBOTS:
            self.assertIn(f"robots/{stem}.robot.yaml", index_text)
            self.assertIn(f"robots/{stem}/FIDELITY.md", index_text)

    def test_stage_robot_profile_stages_all_three_tb3_robots(self) -> None:
        for stem in self.ROBOTS:
            with self.subTest(robot=stem), tempfile.TemporaryDirectory(prefix=f"stage_{stem}_") as td:
                out_dir = Path(td) / "profile"
                proc = subprocess.run(
                    [
                        sys.executable, "-B", str(STAGE_SCRIPT),
                        "--gazebo-dir", str(ADAPTER_DIR),
                        "--sim-dir", str(SIM_ROOT),
                        "--profile", stem,
                        "--robot", stem,
                        "--out-dir", str(out_dir),
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                self.assertTrue((out_dir / "main.yaml").is_file())
                self.assertTrue((out_dir / "motor.yaml").is_file())
                self.assertTrue((out_dir / "model.stl").is_file())
                self.assertTrue((out_dir / "tools" / "robot_manipulator" / "config.yaml").is_file())

    def test_sim_time_wait_helpers_ignore_stale_frames_and_track_sim_clock(self) -> None:
        e2e_path = ADAPTER_DIR / "scripts" / "verify_tb3_manip_e2e.py"
        spec = importlib.util.spec_from_file_location("verify_tb3_manip_e2e_test_mod", str(e2e_path))
        assert spec and spec.loader
        mod = importlib.util.module_from_spec(spec)
        sys.modules["verify_tb3_manip_e2e_test_mod"] = mod
        spec.loader.exec_module(mod)

        class _FakeClient:
            def __init__(self, queued: list[dict], live: list[dict]):
                self._queued = list(queued)
                self._live = list(live)

            def drain_all(self):
                out = list(self._queued)
                self._queued.clear()
                return out

            def recv_message(self, _timeout: float = 0.1):
                if self._queued:
                    return self._queued.pop(0)
                if self._live:
                    return self._live.pop(0)
                return None

        # 1) _wait_sim_duration drains stale frames and waits until stamp_ns advances >= sim_dur_s
        #    even when frames arrive in slow simulation steps (e.g. 0.25s steps).
        fake_dur = _FakeClient(
            queued=[{"stamp_ns": 1_000_000_000}, {"stamp_ns": 5_000_000_000}],
            live=[
                {"stamp_ns": 10_000_000_000},
                {"stamp_ns": 10_250_000_000},
                {"stamp_ns": 10_750_000_000},
                {"stamp_ns": 11_000_000_000},
                {"stamp_ns": 11_500_000_000},
            ],
        )
        end_st = mod._wait_sim_duration(fake_dur, lambda x: x, 1.0, label="test_dwell", wall_timeout_s=2.0)
        self.assertEqual(end_st["stamp_ns"], 11_000_000_000)

        # 2) _wait_fresh_state ignores stale pre-command OBJECT_GRASPED (0x10) frames <= min_stamp_ns
        #    and waits for a fresh post-command latch.
        fake_fresh = _FakeClient(
            queued=[],
            live=[
                {"stamp_ns": 19_900_000_000, "status_bits": 0x12},  # stale pre-command latch!
                {"stamp_ns": 20_000_000_000, "status_bits": 0x12},  # equal to cmd_ns -> ignored!
                {"stamp_ns": 20_100_000_000, "status_bits": 0x02},  # fresh, not grasped yet
                {"stamp_ns": 20_400_000_000, "status_bits": 0x12},  # fresh post-command grasp!
            ],
        )
        latched = mod._wait_fresh_state(
            fake_fresh,
            lambda x: x,
            20_000_000_000,
            lambda s: bool(s["status_bits"] & 0x10),
            "test_grasp",
            sim_timeout_s=5.0,
            wall_timeout_s=2.0,
        )
        self.assertEqual(latched["stamp_ns"], 20_400_000_000)

    def test_tb3_pi_omx_surge_profile_preserves_default_and_encloses_stowed_geometry(self) -> None:
        # Shipped default tb3_pi_omx profile inherits real TurtleBot3-OMX limits (RGR default).
        default_main = yaml.safe_load((CONFIG_DIR / "tb3_pi_omx" / "main.yaml").read_text(encoding="utf-8"))
        self.assertEqual(default_main.get("nav_planner", "rgr"), "rgr")
        self.assertAlmostEqual(float(default_main["nav_params"]["rgr"]["max_v"]), 0.14, places=6)
        self.assertAlmostEqual(float(default_main["nav_params"]["rgr"]["max_w"]), 0.30, places=6)
        self.assertEqual(default_main["lidar"]["lidar_0"]["simulated_model"], "lds_02")

        # Separate simulation-only SURGE profile must exist with complete stowed-arm geometry.
        surge_dir = CONFIG_DIR / "tb3_pi_omx_surge"
        for rel in ("main.yaml", "motor.yaml", "surge.yaml", "model.stl", "tools/robot_manipulator/config.yaml"):
            self.assertTrue((surge_dir / rel).is_file(), f"missing tb3_pi_omx_surge/{rel}")

        main_cfg = yaml.safe_load((surge_dir / "main.yaml").read_text(encoding="utf-8"))
        motor_cfg = yaml.safe_load((surge_dir / "motor.yaml").read_text(encoding="utf-8"))
        surge_cfg = yaml.safe_load((surge_dir / "surge.yaml").read_text(encoding="utf-8"))

        self.assertFalse(main_cfg["simulation_enabled"])
        self.assertEqual(main_cfg["robot"]["name"], "tb3_pi_omx_surge")
        self.assertEqual(main_cfg["robot"]["description"], "tb3_pi_omx")
        self.assertEqual(main_cfg["nav_planner"], "surge")
        self.assertIs(main_cfg["surge_drive"], True)
        self.assertEqual(main_cfg["surge_config"], "surge.yaml")
        self.assertEqual(main_cfg["lidar"]["lidar_0"]["simulated_model"], "lds_02")
        self.assertAlmostEqual(float(motor_cfg["joystick"]["max_v"]), 0.14, places=6)
        self.assertAlmostEqual(float(motor_cfg["joystick"]["max_w"]), 0.30, places=6)
        self.assertAlmostEqual(float(surge_cfg["traj_opt"]["boundary"]["max_vel"]), 0.26, places=6)
        self.assertAlmostEqual(float(surge_cfg["traj_opt"]["boundary"]["max_omg"]), 1.82, places=6)
        self.assertAlmostEqual(float(surge_cfg["controller"]["max_vel"]), 0.26, places=6)
        self.assertAlmostEqual(float(surge_cfg["controller"]["max_omega"]), 1.82, places=6)

        # Full stowed-arm (0, -60, +45, +15 deg) + DART spherical wheel collider bounds:
        # arm_link3 rear x=-0.2000, gripper tips front x=+0.0786, wheel spheres y=+-0.1770, exact R=0.2377.
        fp = main_cfg["robot_footprint"]
        fp_xs = [float(v[0]) for v in fp]
        fp_ys = [float(v[1]) for v in fp]
        self.assertLessEqual(min(fp_xs), -0.2001)
        self.assertGreaterEqual(max(fp_xs), 0.0787)
        self.assertLessEqual(min(fp_ys), -0.1770)
        self.assertGreaterEqual(max(fp_ys), 0.1770)
        fp_corner_r = max((x * x + y * y) ** 0.5 for x, y in fp)
        surge_r = float(main_cfg["surge_robot_radius_m"])
        self.assertGreaterEqual(surge_r, fp_corner_r - 1e-6)
        self.assertGreaterEqual(surge_r, 0.2377)

        # Validate SurgeGeometry.h / SurgeClearanceRules.h / narrow_rules.h invariants.
        file_r = float(surge_cfg["surge_planner"]["robot_r"])
        self.assertGreaterEqual(file_r, surge_r - 1e-6)
        inf_res = float(surge_cfg["surge_map"]["inflation_resolution"])
        inf_step = int(surge_cfg["surge_map"]["inflation_step"])
        file_inf = inf_res * inf_step
        tol = float(surge_cfg["traj_opt"]["boundary"]["penna_pos_tolerance"])
        cmargin = float(surge_cfg["traj_opt"]["boundary"]["corridor_safety_margin"])
        self.assertLessEqual(max(0.0, tol - cmargin), file_inf - file_r + 1e-9)

        narrow = surge_cfg["navigator"]["narrow"]
        adaptive = surge_cfg["navigator"]["adaptive"]
        self.assertTrue(narrow["enable"])
        self.assertTrue(adaptive["enable"])
        for vx, vy in fp:
            self.assertGreaterEqual(float(vx), float(narrow["x_min"]) - 1e-6)
            self.assertLessEqual(float(vx), float(narrow["x_max"]) + 1e-6)
            self.assertGreaterEqual(float(vy), float(narrow["y_min"]) - 1e-6)
            self.assertLessEqual(float(vy), float(narrow["y_max"]) + 1e-6)
        half_w = max(-float(narrow["y_min"]), float(narrow["y_max"]))
        narrow_r = float(narrow["robot_r"])
        narrow_exp = float(narrow["expansion"])
        self.assertGreaterEqual(narrow_r, half_w - 1e-6)
        self.assertLess(narrow_r, file_r)
        self.assertLessEqual(tol, narrow_exp - narrow_r + 1e-9)
        self.assertGreaterEqual(file_inf, narrow_exp - 1e-9)

        # Stage profile and verify run_gazebo_robot.sh --dry-run resolves tb3_pi_omx_surge -> tb3_pi_omx.
        with tempfile.TemporaryDirectory(prefix="stage_tb3_surge_") as td:
            out_dir = Path(td) / "profile"
            proc = subprocess.run(
                [
                    sys.executable, "-B", str(STAGE_SCRIPT),
                    "--gazebo-dir", str(ADAPTER_DIR),
                    "--sim-dir", str(SIM_ROOT),
                    "--profile", "tb3_pi_omx_surge",
                    "--robot", "tb3_pi_omx_surge",
                    "--out-dir", str(out_dir),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertTrue((out_dir / "surge.yaml").is_file())
            staged_main = yaml.safe_load((out_dir / "main.yaml").read_text(encoding="utf-8"))
            self.assertEqual(staged_main["nav_planner"], "surge")
            self.assertEqual(staged_main["surge_config"], "surge.yaml")

        launcher = ADAPTER_DIR / "scripts" / "run_gazebo_robot.sh"
        dry = subprocess.run(
            [
                "bash", str(launcher),
                "--robot", "tb3_pi_omx_surge",
                "--world", "loaded_aisle_warehouse.sdf",
                "--headless", "--gpu", "cpu", "--sim-only", "--enable-arm", "--dry-run",
                "--", "--", "arm_init_pose:=stowed",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(dry.returncode, 0, dry.stderr)
        self.assertIn("DRY_RUN_ROBOT: PASS robot=tb3_pi_omx", dry.stdout)

    def test_tb3_depth_staging_does_not_inject_base_front_depth_and_keeps_profile_tools(self) -> None:
        import json

        # 1. Wrist-mounted TB3 depth camera must NOT be added as a fixed base front_depth CP sensor.
        for stem in self.ROBOTS:
            with self.subTest(robot=stem), tempfile.TemporaryDirectory(prefix=f"tb3_depth_{stem}_") as td:
                out_dir = Path(td) / "profile"
                proc = subprocess.run(
                    [
                        sys.executable, "-B", str(STAGE_SCRIPT),
                        "--gazebo-dir", str(ADAPTER_DIR),
                        "--sim-dir", str(SIM_ROOT),
                        "--profile", stem,
                        "--robot", stem,
                        "--out-dir", str(out_dir),
                        "--enable-arm",
                        "--enable-cameras",
                        "--enable-depth",
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                cp_path = out_dir / "collision_prevention.json"
                self.assertTrue(cp_path.is_file(), f"missing collision_prevention.json for {stem}")
                cp = json.loads(cp_path.read_text(encoding="utf-8"))
                depth_sensors = [s for s in cp.get("sensors", []) if s.get("kind") == "depth"]
                self.assertEqual(
                    depth_sensors,
                    [],
                    f"{stem}: wrist-mounted depth camera must not be injected as base CP sensor: {depth_sensors}",
                )
                # Real robot poses.json must stay beside main.yaml under profile/tools/robot_manipulator/.
                self.assertTrue(
                    (out_dir / "tools" / "robot_manipulator" / "poses.json").is_file(),
                    f"{stem}: missing profile/tools/robot_manipulator/poses.json",
                )

        # 2. staging.sh must NOT delete ${RUN_DIR}/profile/tools after copying to ${RUN_DIR}/tools/.
        staging_sh = (ADAPTER_DIR / "scripts" / "lib" / "staging.sh").read_text(encoding="utf-8")
        self.assertNotIn('rm -rf "${RUN_DIR}/profile/tools"', staging_sh)


if __name__ == "__main__":
    unittest.main()
