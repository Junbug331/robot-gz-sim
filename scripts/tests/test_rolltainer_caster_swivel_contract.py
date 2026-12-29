#!/usr/bin/env python3
"""Pure-Python SDF and kinematics contract tests for rolltainer swivel caster physics.

Runs offline (no Docker / Gazebo runtime required) under CTest label `gazebo`.
Verifies every rolltainer world under worlds/rolltainer/, worlds/cp_on_cells/, and
worlds/warehouse/warehouse.sdf carries realistic 2-joint swivel + rolling caster mechanisms,
crowned polyurethane contact tread + recessed tire shoulder, <torsional> SDF metadata,
exact trailing offset kinematics across all swivel patterns, and zero primitive violations.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
CHECKS_DIR = SCRIPTS_ROOT / "checks"
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
RUNTIME_DIR = SCRIPTS_ROOT / "runtime"
MODULE_ROOT = SCRIPTS_ROOT.parent
ROLLTAINER_WORLDS_DIR = MODULE_ROOT / "worlds" / "rolltainer"
CP_WORLDS_DIR = MODULE_ROOT / "worlds" / "cp_on_cells"
WAREHOUSE_WORLD = MODULE_ROOT / "worlds" / "warehouse" / "warehouse.sdf"

for _p in (str(CHECKS_DIR), str(GENERATORS_DIR), str(RUNTIME_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import apply_caster_swivel_profile as acsp  # noqa: E402
import check_world_primitives  # noqa: E402
import rolltainer_catalog_presets as rcp  # noqa: E402
import rolltainer_real_rack_sdf as rr  # noqa: E402
import rolltainer_world_gen as rwg  # noqa: E402


def _parse_pose(elem: ET.Element) -> tuple[float, float, float, float, float, float]:
    txt = elem.findtext("./pose")
    if not txt:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    vals = [float(v) for v in txt.split()]
    return (vals[0], vals[1], vals[2], vals[3], vals[4], vals[5])


class RolltainerCasterSwivelContractTests(unittest.TestCase):
    def test_rolltainer_pick_matches_generator_and_is_dynamic_with_four_swivel_casters(self) -> None:
        pick_path = ROLLTAINER_WORLDS_DIR / "rolltainer_pick.sdf"
        self.assertTrue(pick_path.is_file(), f"missing {pick_path}")
        expected = rwg.render_rolltainer_world_sdf(rwg.get_cart_preset("reference"))
        self.assertEqual(pick_path.read_text(encoding="utf-8"), expected)

        count, violations = check_world_primitives.inspect_sdf_collisions(str(pick_path))
        self.assertGreaterEqual(count, 30)
        self.assertEqual(violations, [])

        root = ET.parse(pick_path).getroot()
        cart = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(cart)
        self.assertEqual(cart.findtext("./static").strip(), "false")

        for idx in range(4):
            sw_j = cart.find(f"./joint[@name='caster_{idx}_swivel_joint']")
            wh_j = cart.find(f"./joint[@name='caster_{idx}_wheel_joint']")
            self.assertIsNotNone(sw_j)
            self.assertIsNotNone(wh_j)
            self.assertEqual(sw_j.attrib["type"], "revolute")
            self.assertEqual(wh_j.attrib["type"], "revolute")
            self.assertEqual(sw_j.findtext("./parent").strip(), "rack_frame_link")
            self.assertEqual(sw_j.findtext("./child").strip(), f"caster_{idx}_swivel")
            self.assertEqual(wh_j.findtext("./parent").strip(), f"caster_{idx}_swivel")
            self.assertEqual(wh_j.findtext("./child").strip(), f"caster_{idx}_wheel")

    def test_all_rolltainer_models_across_repo_enforce_swivel_and_crowned_tire_contracts(self) -> None:
        world_paths = sorted(ROLLTAINER_WORLDS_DIR.glob("*.sdf")) + sorted(CP_WORLDS_DIR.glob("*.sdf")) + [WAREHOUSE_WORLD]
        self.assertGreaterEqual(len(world_paths), 21)

        checked_models = 0
        for wpath in world_paths:
            _, violations = check_world_primitives.inspect_sdf_collisions(str(wpath))
            self.assertEqual(violations, [], f"{wpath.name}: {violations}")

            root = ET.parse(wpath).getroot()
            models = [m for m in root.findall(".//world/model") if (m.attrib.get("name") or "").startswith("rolltainer_")]
            self.assertGreaterEqual(len(models), 1, f"expected rolltainer_* model in {wpath.name}")

            for model in models:
                checked_models += 1
                tag = f"{wpath.name}:{model.attrib['name']}"
                self.assertEqual(model.findtext("./static").strip(), "false", f"{tag} must be dynamic")

                links = {lk.attrib["name"]: lk for lk in model.findall("./link")}
                joints = {j.attrib["name"]: j for j in model.findall("./joint")}
                wheel_joints = [j for name, j in joints.items() if name.endswith("_wheel_joint")]
                swivel_joints = [j for name, j in joints.items() if name.endswith("_swivel_joint")]
                self.assertGreaterEqual(len(wheel_joints), 4, tag)
                self.assertGreaterEqual(len(swivel_joints), 2, f"{tag} must have at least 2 swivel casters")

                for j in swivel_joints:
                    jname = j.attrib["name"]
                    self.assertEqual(j.attrib["type"], "revolute", f"{tag}:{jname}")
                    axis_xyz = [float(v) for v in j.findtext("./axis/xyz").split()]
                    self.assertEqual(axis_xyz, [0.0, 0.0, 1.0], f"{tag}:{jname} swivel axis must be vertical Z")
                    low = float(j.findtext("./axis/limit/lower"))
                    high = float(j.findtext("./axis/limit/upper"))
                    self.assertLessEqual(low, -1e15, f"{tag}:{jname} must allow unlimited 360-deg yaw")
                    self.assertGreaterEqual(high, 1e15, f"{tag}:{jname} must allow unlimited 360-deg yaw")
                    damp = float(j.findtext("./axis/dynamics/damping"))
                    fric = float(j.findtext("./axis/dynamics/friction"))
                    self.assertAlmostEqual(damp, 0.040, places=6, msg=f"{tag}:{jname} default must stay 1cb7cee 0.040")
                    self.assertAlmostEqual(fric, 0.018, places=6, msg=f"{tag}:{jname} default must stay 1cb7cee 0.018")

                    # Verify positive trailing lead between swivel link and child wheel link.
                    sw_link = links[j.findtext("./child").strip()]
                    prefix = jname[: -len("_swivel_joint")]
                    wh_link = links[f"{prefix}_wheel"]
                    sx, sy, sz, _, _, syaw = _parse_pose(sw_link)
                    wx, wy, wz, _, _, wyaw = _parse_pose(wh_link)
                    lead = math.hypot(wx - sx, wy - sy)
                    self.assertGreaterEqual(lead, 0.030, f"{tag}:{prefix} missing swivel trail lead")
                    self.assertLessEqual(lead, 0.080, f"{tag}:{prefix} excessive swivel trail lead")
                    self.assertAlmostEqual(wx, sx - lead * math.cos(syaw), places=3, msg=f"{tag}:{prefix}")
                    self.assertAlmostEqual(wy, sy - lead * math.sin(syaw), places=3, msg=f"{tag}:{prefix}")
                    self.assertAlmostEqual(wyaw, syaw, places=4, msg=f"{tag}:{prefix}")
                    self.assertGreater(sz, wz, f"{tag}:{prefix} swivel kingpin must sit above wheel axle")

                for j in wheel_joints:
                    jname = j.attrib["name"]
                    self.assertEqual(j.attrib["type"], "revolute", f"{tag}:{jname}")
                    axis_xyz = [float(v) for v in j.findtext("./axis/xyz").split()]
                    self.assertEqual(axis_xyz, [0.0, 1.0, 0.0], f"{tag}:{jname} wheel axle must be local Y")
                    wh_link = links[j.findtext("./child").strip()]
                    _, _, wz, _, _, _ = _parse_pose(wh_link)
                    prefix = jname[: -len("_wheel_joint")]
                    wcol = wh_link.find(f"./collision[@name='{prefix}_wheel_col']")
                    scol = wh_link.find(f"./collision[@name='{prefix}_tire_shoulder_col']")
                    hcol = wh_link.find(f"./collision[@name='{prefix}_hub_col']")
                    self.assertIsNotNone(wcol, f"{tag}:{prefix} missing wheel_col")
                    self.assertIsNotNone(scol, f"{tag}:{prefix} missing tire_shoulder_col")
                    self.assertIsNotNone(hcol, f"{tag}:{prefix} missing hub_col (inner fork slit guard)")

                    r_crown = float(wcol.findtext("./geometry/cylinder/radius"))
                    len_crown = float(wcol.findtext("./geometry/cylinder/length"))
                    r_sh = float(scol.findtext("./geometry/cylinder/radius"))
                    len_sh = float(scol.findtext("./geometry/cylinder/length"))
                    r_hub = float(hcol.findtext("./geometry/cylinder/radius"))
                    len_hub = float(hcol.findtext("./geometry/cylinder/length"))
                    self.assertAlmostEqual(r_hub, round(r_crown * rr.WHEEL_HUB_RADIUS_RATIO, 4), places=4, msg=f"{tag}:{prefix}")
                    self.assertLess(r_hub, r_sh - 0.005, f"{tag}:{prefix} hub must stay well clear of floor")
                    self.assertGreater(len_hub, len_sh + 0.005, f"{tag}:{prefix} hub must close inner fork gap")

                    # Wheel contact crown touches z=0 exactly; tire shoulder clears floor by 1.0 mm.
                    self.assertAlmostEqual(wz, r_crown, places=4, msg=f"{tag}:{prefix} z != wheel radius")
                    self.assertAlmostEqual(r_crown - r_sh, rr.WHEEL_SHOULDER_CLEARANCE_M, places=4, msg=f"{tag}:{prefix}")
                    self.assertGreaterEqual(len_crown, 0.0030, f"{tag}:{prefix} crown too narrow")
                    self.assertLessEqual(len_crown, 0.0065, f"{tag}:{prefix} flat-cylinder edge-lock risk")
                    self.assertGreater(len_sh, len_crown * 4.0, f"{tag}:{prefix} shoulder width must preserve full tire")

                    # Contact surface + torsional metadata + 1 ms DART contact damping.
                    mu = float(wcol.findtext("./surface/friction/ode/mu"))
                    mu2 = float(wcol.findtext("./surface/friction/ode/mu2"))
                    t_coeff = float(wcol.findtext("./surface/friction/torsional/coefficient"))
                    t_patch = float(wcol.findtext("./surface/friction/torsional/patch_radius"))
                    kp = float(wcol.findtext("./surface/contact/ode/kp"))
                    kd = float(wcol.findtext("./surface/contact/ode/kd"))
                    self.assertGreaterEqual(mu, 0.5)
                    self.assertEqual(mu, mu2)
                    self.assertGreater(t_coeff, 0.0)
                    self.assertGreater(t_patch, 0.0)
                    self.assertGreaterEqual(kp, 1e5)
                    self.assertGreaterEqual(kd, 100.0)

        self.assertGreaterEqual(checked_models, 23)

    def test_swivel_pattern_trailing_kinematics_and_hertzian_breakout_bound(self) -> None:
        # Verify wheel axle trails along (-cos(a), -sin(a)) * 45 mm for all swivel patterns on real_rack & reference.
        for pattern in rr.SWIVEL_PATTERNS:
            for preset_name in ("real_rack", "reference"):
                preset = rwg.get_cart_preset(preset_name)
                expected_yaws = rr.resolve_swivel_yaws(
                    swivel_pattern=pattern,
                    length_nom_m=preset.length_nom_m,
                    width_m=preset.width_m,
                )
                sdf_text = rwg.render_rolltainer_world_sdf(preset, swivel_pattern=pattern)
                root = ET.fromstring(sdf_text)
                cart = root.find(".//world/model[@name='rolltainer_0']")
                self.assertIsNotNone(cart)
                for idx, syaw in enumerate(expected_yaws):
                    sw = cart.find(f"./link[@name='caster_{idx}_swivel']")
                    wh = cart.find(f"./link[@name='caster_{idx}_wheel']")
                    sx, sy, _, _, _, a_sw = _parse_pose(sw)
                    wx, wy, _, _, _, a_wh = _parse_pose(wh)
                    self.assertAlmostEqual(a_sw, syaw, places=4, msg=f"{preset_name}:{pattern}:{idx}")
                    self.assertAlmostEqual(a_wh, syaw, places=4, msg=f"{preset_name}:{pattern}:{idx}")
                    self.assertAlmostEqual(wx, sx - 0.045 * math.cos(syaw), places=4, msg=f"{preset_name}:{pattern}:{idx}")
                    self.assertAlmostEqual(wy, sy - 0.045 * math.sin(syaw), places=4, msg=f"{preset_name}:{pattern}:{idx}")

        # Verify Hertzian crowned contact breakout force on a 45 kg cart stays well below old 150 N edge-lock.
        fn_per_caster = (rr.DEFAULT_REAL_RACK.total_mass_kg * 9.81) / 4.0
        w_crown = rr.caster_crown_width_m(rr.DEFAULT_REAL_RACK.wheel_diam_m, rr.DEFAULT_REAL_RACK.wheel_tread_w_m)
        tau_patch = rr.WHEEL_CONTACT_MU * fn_per_caster * (w_crown * 0.5)
        f_breakout_4 = 4.0 * (tau_patch + rr.SWIVEL_FRICTION_NM) / rr.DEFAULT_REAL_RACK.swivel_offset_m
        self.assertGreaterEqual(f_breakout_4, 10.0)
        self.assertLessEqual(f_breakout_4, 30.0)

        # Verify crown width scales sensibly across all catalog wheel sizes.
        for name, spec in rcp.CATALOG_PRESETS.items():
            for c in spec.casters:
                wc = rr.caster_crown_width_m(c.wheel_diam_m, c.wheel_width_m)
                self.assertGreaterEqual(wc, 0.0035, name)
                self.assertLessEqual(wc, 0.0060, name)
                self.assertLess(wc, c.wheel_width_m * 0.25 + 1e-9, name)

    def test_opt_in_caster_swivel_profile_rewriter_contract(self) -> None:
        src = (ROLLTAINER_WORLDS_DIR / "rolltainer_real_rack.sdf").read_text(encoding="utf-8")
        same, n_same = acsp.apply_profile_to_sdf_text(src, "fitted_uniform")
        self.assertEqual(n_same, 0)
        self.assertEqual(same, src)

        loose, n_loose = acsp.apply_profile_to_sdf_text(src, "loose_spread_est")
        self.assertEqual(n_loose, 4)
        root = ET.fromstring(loose)
        cart = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(cart)
        expected_damps = (0.012, 0.020, 0.035, 0.045)
        expected_frics = (0.004, 0.006, 0.012, 0.018)
        for idx in range(4):
            j = cart.find(f"./joint[@name='caster_{idx}_swivel_joint']")
            self.assertAlmostEqual(float(j.findtext("./axis/dynamics/damping")), expected_damps[idx], places=6)
            self.assertAlmostEqual(float(j.findtext("./axis/dynamics/friction")), expected_frics[idx], places=6)

        fitted_c, n_fc = acsp.apply_profile_to_sdf_text(src, "fitted_c_1229")
        self.assertEqual(n_fc, 4)
        root_fc = ET.fromstring(fitted_c)
        cart_fc = root_fc.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(cart_fc)
        fc_damps = (0.00975, 0.00975, 0.080, 0.080)
        fc_frics = (0.00458, 0.00458, 0.080, 0.080)
        for idx in range(4):
            j = cart_fc.find(f"./joint[@name='caster_{idx}_swivel_joint']")
            self.assertAlmostEqual(float(j.findtext("./axis/dynamics/damping")), fc_damps[idx], places=6)
            self.assertAlmostEqual(float(j.findtext("./axis/dynamics/friction")), fc_frics[idx], places=6)
            ax = [float(v) for v in j.findtext("./axis/xyz").split()]
            self.assertAlmostEqual(math.sqrt(sum(v * v for v in ax)), 1.0, places=5)
            if idx < 2:
                self.assertGreater(math.hypot(ax[0], ax[1]), 0.008)
            else:
                self.assertEqual(ax, [0.0, 0.0, 1.0])

        with self.assertRaises(ValueError):
            acsp.apply_profile_to_sdf_text(src, "nonexistent_profile")


if __name__ == "__main__":
    unittest.main()
