#!/usr/bin/env python3
"""Offline unit & contract tests for TB3 mobile manipulators and multi-cart Vision + LiDAR.

Covers:
  - All 3 TB3 manipulator profiles (`tb3_pi_omx`, `tb3_burger_omx`, `tb3_pi_so101`):
    opt-in `arm_realism_preset:=nominal|calibrated`, joint damping/backlash/noise/gripper stall
    xacro args, analytic self-collision guard geometry, FK grasp-and-lift reach, and
    `adapters/agent_drive/scripts/verify_tb3_manip_e2e.py --offline`.
  - Multi-cart Smart-Cart Vision + LiDAR:
    `worlds/warehouse/warehouse_multicart_vision_lidar.sdf` determinism & primitive collisions,
    `1920x1080` `camera_0` + `3.50 m` ceiling halo landmarks, 2-cart & 3-cart port/ROS-namespace
    isolation, 3-zone handoff geometry, and `adapters/agent_drive/scripts/verify_multicart_vision_lidar.py --offline`.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import stat
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_ROOT = SCRIPT_DIR.parents[2]
CHECKS_DIR = SIM_ROOT / "adapters" / "agent_drive" / "scripts"
if str(CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(CHECKS_DIR))

import verify_multicart_vision_lidar as vmc  # noqa: E402
import verify_tb3_manip_e2e as vtb3  # noqa: E402


def _eval_xacro_properties(xacro_path: Path, arg_overrides: dict[str, str]) -> dict[str, object]:
    """Evaluate `<xacro:arg>` defaults + `<xacro:property>` Python expressions in declaration order."""
    root = ET.parse(xacro_path).getroot()
    ns = "{http://www.ros.org/wiki/xacro}"
    args: dict[str, str] = {}
    for elem in root.findall(f"{ns}arg"):
        args[elem.attrib["name"]] = elem.attrib.get("default", "")
    args.update(arg_overrides)

    env: dict[str, object] = {
        "pi": math.pi,
        "str": str,
        "float": float,
        "int": int,
        "bool": bool,
        "max": max,
        "min": min,
        "abs": abs,
    }
    arg_pat = re.compile(r"\$\(arg\s+([A-Za-z0-9_]+)\)")
    for elem in root.findall(f"{ns}property"):
        name = elem.attrib["name"]
        raw = elem.attrib.get("value", "")
        if raw.startswith("${") and raw.endswith("}"):
            expr = raw[2:-1]
            expr = arg_pat.sub(lambda m: args[m.group(1)], expr)
            env[name] = eval(expr, {"__builtins__": {}}, env)  # noqa: S307
        else:
            env[name] = raw
    return env


class Tb3ManipAndMulticartContractTests(unittest.TestCase):
    TB3_PROFILES = ("tb3_pi_omx", "tb3_burger_omx", "tb3_pi_so101")

    def test_tb3_xacros_opt_in_realism_and_self_collision_args_preserve_nominal_defaults(self) -> None:
        for profile in self.TB3_PROFILES:
            spec = vtb3.TB3_PROFILE_SPECS[profile]
            xacro_path = SIM_ROOT / "models" / profile / f"{profile}.urdf.xacro"
            with self.subTest(profile=profile):
                ET.parse(xacro_path)
                txt = xacro_path.read_text(encoding="utf-8")
                for arg_name in vtb3.REQUIRED_REALISM_XACRO_ARGS:
                    self.assertIn(f'<xacro:arg name="{arg_name}"', txt)
                self.assertIn(f"<self_collision_profile>{profile}</self_collision_profile>", txt)
                self.assertIn("<implicitSpringDamper>true</implicitSpringDamper>", txt)

                # 1. Default nominal: _arm_custom_cfg is False (common macro runs untouched -> zero regression)
                nom = _eval_xacro_properties(xacro_path, {"enable_arm": "true", "enable_gripper": "true"})
                self.assertFalse(nom["_arm_custom_cfg"])
                self.assertFalse(nom["arm_calibrated"])
                self.assertFalse(nom["arm_sc_guard_on"])
                self.assertFalse(nom["arm_imp_damp_on"])
                self.assertAlmostEqual(float(nom["arm_backlash_rad"]), 0.0, places=9)
                self.assertAlmostEqual(float(nom["arm_pos_noise_rad"]), 0.0, places=9)
                self.assertAlmostEqual(float(nom["arm_vel_noise_rad_s"]), 0.0, places=9)

                # 2. Calibrated preset: activates realistic damping, backlash, encoder noise, and gripper stall torque
                cal = _eval_xacro_properties(
                    xacro_path,
                    {"enable_arm": "true", "enable_gripper": "true", "arm_realism_preset": "calibrated"},
                )
                self.assertTrue(cal["_arm_custom_cfg"])
                self.assertTrue(cal["arm_calibrated"])
                self.assertTrue(cal["arm_imp_damp_on"])
                self.assertAlmostEqual(float(cal["arm_backlash_rad"]), spec.expected_calibrated_backlash_rad, places=6)
                self.assertGreater(float(cal["arm_pos_noise_rad"]), 0.0)
                self.assertGreater(float(cal["arm_vel_noise_rad_s"]), 0.0)
                self.assertLess(float(cal["arm_kp_eff"]), 25.0)
                self.assertAlmostEqual(float(cal["grp_max_eff"]), spec.expected_calibrated_gripper_effort, places=4)
                self.assertGreater(float(cal["grp_stall_frac"]), 0.35)
                self.assertGreater(float(cal["grp_stall_deb"]), 0.08)

                # 3. Opt-in self-collision guard alone activates custom block while keeping backlash/noise at 0.0
                grd = _eval_xacro_properties(
                    xacro_path,
                    {"enable_arm": "true", "enable_self_collision_guard": "true", "self_collision_margin_m": "0.005"},
                )
                self.assertTrue(grd["_arm_custom_cfg"])
                self.assertTrue(grd["arm_sc_guard_on"])
                self.assertAlmostEqual(float(grd["arm_sc_margin"]), 0.005, places=6)
                self.assertAlmostEqual(float(grd["arm_backlash_rad"]), 0.0, places=9)

    def test_tb3_all_three_profiles_self_collision_geometry_and_fk_reach(self) -> None:
        for profile in self.TB3_PROFILES:
            spec = vtb3.TB3_PROFILE_SPECS[profile]
            with self.subTest(profile=profile):
                for pose_name, qdeg in (
                    ("ready", spec.ready_deg),
                    ("stowed", spec.stowed_deg),
                    ("reach", spec.reach_deg),
                    ("pre_grasp", spec.pre_grasp_deg),
                    ("grasp", spec.grasp_deg),
                    ("lift", spec.lift_deg),
                ):
                    res = vtb3.evaluate_tb3_self_collision(profile, [v * vtb3.DEG_TO_RAD for v in qdeg])
                    self.assertFalse(res["collision"], f"{profile}/{pose_name} collided: {res}")
                    self.assertGreaterEqual(res["min_clearance_m"], 0.002)

                col = vtb3.evaluate_tb3_self_collision(profile, [v * vtb3.DEG_TO_RAD for v in spec.self_colliding_deg])
                self.assertTrue(col["collision"])
                self.assertLess(col["min_clearance_m"], 0.0)

                path_res = vtb3.check_tb3_joint_path(
                    profile,
                    [v * vtb3.DEG_TO_RAD for v in spec.ready_deg],
                    [v * vtb3.DEG_TO_RAD for v in spec.self_colliding_deg],
                )
                self.assertTrue(path_res["collision"])

                nan_q = [float("nan")] + [0.0] * (spec.arm_dof - 1)
                self.assertTrue(vtb3.evaluate_tb3_self_collision(profile, nan_q)["collision"])

                base_pt_grasp = vtb3.tb3_end_effector_in_base(profile, [v * vtb3.DEG_TO_RAD for v in spec.grasp_deg])
                base_pt_lift = vtb3.tb3_end_effector_in_base(profile, [v * vtb3.DEG_TO_RAD for v in spec.lift_deg])
                self.assertGreaterEqual(base_pt_lift[2] - base_pt_grasp[2], 0.080)

    def test_verify_tb3_manip_e2e_offline_cli_and_refusal(self) -> None:
        script = CHECKS_DIR / "verify_tb3_manip_e2e.py"
        self.assertTrue(bool(script.stat().st_mode & stat.S_IXUSR), "verify_tb3_manip_e2e.py must be executable")
        with tempfile.TemporaryDirectory(prefix="tb3_e2e_test_") as td:
            out_json = Path(td) / "tb3_report.json"
            proc = subprocess.run(
                [sys.executable, "-B", str(script), "--offline", "--profiles", "all", "--json-out", str(out_json)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            report = json.loads(out_json.read_text(encoding="utf-8"))
            self.assertTrue(report["pass"])
            self.assertEqual([r["profile"] for r in report["results"]], list(self.TB3_PROFILES))

        bad_proc = subprocess.run(
            [sys.executable, "-B", str(script), "--offline", "--profiles", "nonexistent_tb3"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(bad_proc.returncode, 2)
        self.assertIn("REFUSED", bad_proc.stderr)

    def test_multicart_warehouse_world_deterministic_and_halo_valid(self) -> None:
        world_path = vmc.DEFAULT_WORLD_PATH
        self.assertTrue(world_path.is_file(), f"missing {world_path}")
        self.assertEqual(
            world_path.read_text(encoding="utf-8"),
            vmc.render_multicart_vision_lidar_world_sdf(),
            "warehouse_multicart_vision_lidar.sdf drifted from deterministic renderer",
        )
        res = vmc.verify_camera0_and_ceiling_halo(world_path)
        self.assertTrue(res["pass"])
        self.assertEqual(res["camera0_resolution"], [1920, 1080])
        self.assertAlmostEqual(res["ceiling_z_m"], 3.50, places=3)
        self.assertEqual(res["blob_counts"]["zone_c"], 0)
        self.assertEqual(res["halo_bloom_count"], res["blob_counts"]["total"])
        self.assertEqual(res["halo_glow_count"], res["blob_counts"]["total"])

    def test_multicart_port_namespace_isolation_and_three_zone_handoff(self) -> None:
        iso = vmc.verify_multicart_port_and_namespace_isolation(vmc.DEFAULT_WORLD_REL, cart_counts=(2, 3))
        self.assertTrue(iso["pass"])
        self.assertEqual(iso["checked_in_smart_cart_slots_verified"], 3)
        self.assertEqual(len(iso["allocations"]["2_cart"]["unique_namespaces"]), 2)
        self.assertEqual(len(iso["allocations"]["3_cart"]["unique_namespaces"]), 3)

        geo = vmc.verify_three_zone_handoff_geometry(vmc.DEFAULT_WORLD_PATH, cart_counts=(2, 3))
        self.assertTrue(geo["pass"])
        for key in ("2_cart", "3_cart"):
            stages = {s["stage"]: s for s in geo["convoys"][key]}
            self.assertTrue(all(v >= 3 for v in stages["zone_a_cluttered"]["visible_blobs_per_cart"]))
            self.assertTrue(all(v >= 3 for v in stages["zone_b_open_hall"]["visible_blobs_per_cart"]))
            self.assertTrue(all(v == 0 for v in stages["zone_c_dark_bay"]["visible_blobs_per_cart"]))
            self.assertTrue(all(v >= 3 for v in stages["zone_a_relock"]["visible_blobs_per_cart"]))

    def test_verify_multicart_vision_lidar_offline_cli(self) -> None:
        script = CHECKS_DIR / "verify_multicart_vision_lidar.py"
        self.assertTrue(bool(script.stat().st_mode & stat.S_IXUSR), "verify_multicart_vision_lidar.py must be executable")
        with tempfile.TemporaryDirectory(prefix="multicart_vl_test_") as td:
            out_json = Path(td) / "multicart_report.json"
            proc = subprocess.run(
                [sys.executable, "-B", str(script), "--offline", "--json-out", str(out_json)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            report = json.loads(out_json.read_text(encoding="utf-8"))
            self.assertTrue(report["pass"])
            self.assertEqual(len(report["checks"]), 3)


if __name__ == "__main__":
    unittest.main()
