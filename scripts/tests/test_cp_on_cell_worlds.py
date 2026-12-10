#!/usr/bin/env python3
"""Unit tests for the CP-ON simulated end-to-end cell worlds (long-side pick, carried turn, person beside caster)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
CHECKS_DIR = SCRIPTS_ROOT / "checks"
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
MODULE_ROOT = SCRIPTS_ROOT.parent
WORLDS_DIR = MODULE_ROOT / "worlds" / "cp_on_cells"
for _p in (str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import cp_on_cell_world_gen as gen  # noqa: E402
from rolltainer_real_rack_sdf import parse_world_pose_spec  # noqa: E402


class CpOnCellWorldsTests(unittest.TestCase):
    def test_generated_worlds_and_specs_match_generator_deterministically(self) -> None:
        expected = gen.build_all_cp_on_cells()
        self.assertEqual(len(expected), 4)
        for stem, (sdf_text, spec_dict) in expected.items():
            sdf_path = WORLDS_DIR / f"{stem}.sdf"
            spec_path = WORLDS_DIR / f"{stem}_spec.json"
            self.assertTrue(sdf_path.is_file(), f"missing {sdf_path}")
            self.assertTrue(spec_path.is_file(), f"missing {spec_path}")
            self.assertEqual(sdf_path.read_text(encoding="utf-8"), sdf_text)
            self.assertEqual(json.loads(spec_path.read_text(encoding="utf-8")), spec_dict)

    def test_all_cp_on_worlds_pass_primitive_and_mesh_guards(self) -> None:
        for stem in (
            "cp_on_long_side_pick",
            "cp_on_carried_turn",
            "cp_on_person_beside_caster",
            "cp_on_walking_person_inout",
        ):
            sdf_path = WORLDS_DIR / f"{stem}.sdf"
            count, violations = check_world_primitives.inspect_sdf_collisions(str(sdf_path))
            self.assertGreaterEqual(count, 25, f"expected rich primitive collisions in {stem}")
            self.assertEqual(violations, [], f"primitive violations in {stem}: {violations}")
        proc = subprocess.run(
            [
                sys.executable,
                "-B",
                str(CHECKS_DIR / "check_gazebo_sim_meshes.py"),
                "--module-root",
                str(MODULE_ROOT),
            ],
            capture_output=True,
            text=True,
            timeout=15.0,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("VERDICT: GREEN", proc.stdout)

    def test_long_side_pick_matches_rig93_depth_rail_range_and_swivel_casters(self) -> None:
        sdf_path = WORLDS_DIR / "cp_on_long_side_pick.sdf"
        text = sdf_path.read_text(encoding="utf-8")
        pose_spec = parse_world_pose_spec(text)
        self.assertIsNotNone(pose_spec)
        self.assertAlmostEqual(pose_spec["lift_height_m"], 0.0, places=4)

        root = ET.parse(sdf_path).getroot()
        cart = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(cart)
        self.assertEqual(cart.findtext("./static").strip(), "false")

        # All 4 swivel joints must be free revolute joints and all 4 wheels 125 mm diameter.
        swivel_joints = [j for j in cart.findall("./joint") if j.attrib["name"].endswith("_swivel_joint")]
        self.assertEqual(len(swivel_joints), 4)
        for j in swivel_joints:
            self.assertEqual(j.attrib["type"], "revolute")

        wheel_cols = [c for c in cart.findall(".//collision") if c.attrib["name"].endswith("_wheel_col")]
        self.assertEqual(len(wheel_cols), 4)
        for wc in wheel_cols:
            r = float(wc.findtext("./geometry/cylinder/radius"))
            self.assertAlmostEqual(2.0 * r, 0.125, places=4)

        # Near rail bolster face must sit 0.24-0.29 m ahead of robot front edge (x=0.680 m)
        # AND beyond the rig .93 CP depth minimum range (0.35 m from front lens at x=0.562 m)
        # AND inside the front depth height band [0.04, 2.0] m.
        frame_link = cart.find("./link[@name='rack_frame_link']")
        near_col = frame_link.find("./collision[@name='near_rail_bolster_col']")
        self.assertIsNotNone(near_col)
        near_pose = [float(v) for v in near_col.findtext("./pose").split()]
        near_size = [float(v) for v in near_col.findtext("./geometry/box/size").split()]
        # Cart has yaw=+pi/2, so cart +Y maps to world -X.
        cart_pose = [float(v) for v in cart.findtext("./pose").split()]
        near_face_world_x = cart_pose[0] - (near_pose[1] + 0.5 * near_size[1])
        ahead_of_robot_front = near_face_world_x - 0.680
        self.assertGreaterEqual(ahead_of_robot_front, 0.24)
        self.assertLessEqual(ahead_of_robot_front, 0.29)
        self.assertGreaterEqual(near_face_world_x - 0.562, 0.35)
        rail_z_min = near_pose[2] - 0.5 * near_size[2]
        rail_z_max = near_pose[2] + 0.5 * near_size[2]
        self.assertGreaterEqual(rail_z_min, 0.04)
        self.assertLessEqual(rail_z_max, 2.0)

        spec = json.loads((WORLDS_DIR / "cp_on_long_side_pick_spec.json").read_text(encoding="utf-8"))
        self.assertEqual(spec["depth_acceptance"]["front_depth"]["range_m"], [0.35, 3.0])
        self.assertEqual(spec["depth_acceptance"]["front_depth"]["height_m"], [0.04, 2.0])
        self.assertEqual(spec["depth_acceptance"]["back_depth"]["range_m"], [0.35, 2.0])
        self.assertEqual(spec["depth_acceptance"]["back_depth"]["height_m"], [0.05, 2.0])

    def test_carried_turn_starts_lifted_with_free_casters_and_shiftable_friction(self) -> None:
        sdf_path = WORLDS_DIR / "cp_on_carried_turn.sdf"
        text = sdf_path.read_text(encoding="utf-8")
        pose_spec = parse_world_pose_spec(text)
        self.assertIsNotNone(pose_spec)
        self.assertAlmostEqual(pose_spec["lift_height_m"], 0.100, places=4)

        root = ET.parse(sdf_path).getroot()
        cart = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(cart)
        cart_pose = [float(v) for v in cart.findtext("./pose").split()]
        # Casters lifted 0.075 m clear of the floor (underside 0.180 + 0.075 = 0.255 m raised deck top).
        self.assertAlmostEqual(cart_pose[2], 0.075, places=4)
        # All three deck-contacting frame/bolster collisions must carry identical shiftable friction (MUST-CP2-2).
        for col_name in ("frame_base_col", "near_rail_bolster_col", "far_rail_bolster_col"):
            col_el = cart.find(f"./link[@name='rack_frame_link']/collision[@name='{col_name}']")
            self.assertIsNotNone(col_el, f"missing {col_name}")
            mu = float(col_el.findtext("./surface/friction/ode/mu"))
            mu2 = float(col_el.findtext("./surface/friction/ode/mu2"))
            self.assertAlmostEqual(mu, gen.CARRY_DECK_CONTACT_MU, places=4)
            self.assertAlmostEqual(mu2, gen.CARRY_DECK_CONTACT_MU, places=4)

    def test_person_beside_caster_geometry_and_clearance(self) -> None:
        sdf_path = WORLDS_DIR / "cp_on_person_beside_caster.sdf"
        root = ET.parse(sdf_path).getroot()
        person = root.find(".//world/model[@name='person_beside_caster']")
        self.assertIsNotNone(person)
        px, py, pz, _, _, _ = [float(v) for v in person.findtext("./pose").split()]
        self.assertAlmostEqual(pz, 0.0, places=4)

        # Near-left caster pin sits at (1.113, +0.700); person stands 0.35 m outboard (outside 0.203 m
        # caster envelope, inside 0.469 m carry guard ring, clear of cart frame at y<=+0.930 m).
        dist_from_caster = math.hypot(px - 1.113, py - 0.700)
        self.assertGreater(dist_from_caster, 0.203)
        self.assertLess(dist_from_caster, 0.469)

        for leg_name in ("left_leg_col", "right_leg_col"):
            col = person.find(f"./link[@name='body']/collision[@name='{leg_name}']")
            self.assertIsNotNone(col)
            _, _, cz, _, _, _ = [float(v) for v in col.findtext("./pose").split()]
            length = float(col.findtext("./geometry/cylinder/length"))
            self.assertLess(cz - 0.5 * length, 0.10)
            self.assertGreater(cz + 0.5 * length, 0.30)

        # Explicit 3D world-frame AABB zero-overlap proof at spawn between person and rolltainer_0 (MUST-CP2-1).
        def _world_aabbs(model_el: ET.Element) -> list[tuple[str, tuple[float, float, float, float, float, float]]]:
            mx, my, mz, _, _, myaw = [float(v) for v in model_el.findtext("./pose").split()]
            cm, sm = math.cos(myaw), math.sin(myaw)
            out = []
            for link in model_el.findall("./link"):
                lpose_t = link.findtext("./pose")
                lx, ly, lz, _, _, lyaw = [float(v) for v in lpose_t.split()] if lpose_t else [0.0] * 6
                cl, sl = math.cos(lyaw), math.sin(lyaw)
                for col in link.findall("./collision"):
                    cpose_t = col.findtext("./pose")
                    cx, cy, cz, _, _, cyaw = [float(v) for v in cpose_t.split()] if cpose_t else [0.0] * 6
                    # Transform collision center into model frame, then world frame.
                    mx_c = lx + cl * cx - sl * cy
                    my_c = ly + sl * cx + cl * cy
                    mz_c = lz + cz
                    wx = mx + cm * mx_c - sm * my_c
                    wy = my + sm * mx_c + cm * my_c
                    wz = mz + mz_c
                    yaw_tot = myaw + lyaw + cyaw
                    geom = col.find("./geometry")
                    if geom.find("./box") is not None:
                        sx, sy, sz = [float(v) for v in geom.findtext("./box/size").split()]
                        hx = 0.5 * (abs(math.cos(yaw_tot)) * sx + abs(math.sin(yaw_tot)) * sy)
                        hy = 0.5 * (abs(math.sin(yaw_tot)) * sx + abs(math.cos(yaw_tot)) * sy)
                        hz = 0.5 * sz
                    elif geom.find("./cylinder") is not None:
                        r = float(geom.findtext("./cylinder/radius"))
                        l = float(geom.findtext("./cylinder/length"))
                        hx, hy, hz = r, r, 0.5 * l
                    elif geom.find("./sphere") is not None:
                        r = float(geom.findtext("./sphere/radius"))
                        hx, hy, hz = r, r, r
                    else:
                        continue
                    out.append((col.attrib["name"], (wx - hx, wx + hx, wy - hy, wy + hy, wz - hz, wz + hz)))
            return out

        cart = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(cart)
        person_boxes = _world_aabbs(person)
        cart_boxes = _world_aabbs(cart)
        self.assertGreaterEqual(len(person_boxes), 4)
        self.assertGreaterEqual(len(cart_boxes), 5)
        for pname, (px0, px1, py0, py1, pz0, pz1) in person_boxes:
            for cname, (cx0, cx1, cy0, cy1, cz0, cz1) in cart_boxes:
                ox = min(px1, cx1) - max(px0, cx0)
                oy = min(py1, cy1) - max(py0, cy0)
                oz = min(pz1, cz1) - max(pz0, cz0)
                self.assertFalse(
                    ox > 0.0 and oy > 0.0 and oz > 0.0,
                    f"spawn AABB overlap between person:{pname} and rolltainer_0:{cname}: "
                    f"ox={ox:.4f} oy={oy:.4f} oz={oz:.4f}",
                )

    def test_walking_person_inout_plugin_clearance_and_phase_timing(self) -> None:
        sdf_path = WORLDS_DIR / "cp_on_walking_person_inout.sdf"
        spec_path = WORLDS_DIR / "cp_on_walking_person_inout_spec.json"
        root = ET.parse(sdf_path).getroot()
        spec = json.loads(spec_path.read_text(encoding="utf-8"))

        walker = root.find(".//world/model[@name='walking_person_inout']")
        self.assertIsNotNone(walker)
        self.assertEqual(walker.findtext("./static").strip(), "false")

        plugin = walker.find("./plugin[@filename='libWalkingPersonPlugin.so']")
        self.assertIsNotNone(plugin)
        self.assertEqual(plugin.attrib["name"], "gazebo_sim::WalkingPersonPlugin")
        self.assertEqual(plugin.findtext("./loop").strip(), "false")
        speed_mps = float(plugin.findtext("./speed_mps"))
        self.assertGreater(speed_mps, 0.0)

        wps = [[float(v) for v in el.text.split()] for el in plugin.findall("./waypoint")]
        self.assertEqual(len(wps), 3)
        # Waypoint 0 starts cleanly outside CP zone & guard ring; Waypoint 1 enters active CP zone
        # beside the near-left caster; Waypoint 2 walks cleanly back outside for self-resume.
        caster_x, caster_y = 1.113, 0.700
        d_start = math.hypot(wps[0][0] - caster_x, wps[0][1] - caster_y)
        d_in = math.hypot(wps[1][0] - caster_x, wps[1][1] - caster_y)
        d_end = math.hypot(wps[2][0] - caster_x, wps[2][1] - caster_y)
        self.assertGreater(d_start, 1.50, "walker must start well outside CP zone")
        self.assertGreater(d_in, 0.203, "walker hold pose must stay outside caster envelope")
        self.assertLess(d_in, 0.469, "walker hold pose must enter active CP guard ring")
        self.assertGreater(d_end, 1.50, "walker must exit well outside CP zone for CP resume")
        self.assertGreaterEqual(wps[1][2], 2.0, "walker must hold inside CP zone long enough to prove stop")

        # Dual LiDAR-visible kinematic leg cylinders must span the 0.120 m LiDAR scan plane.
        for link_name, col_name in (("left_leg", "left_leg_col"), ("right_leg", "right_leg_col")):
            link = walker.find(f"./link[@name='{link_name}']")
            self.assertIsNotNone(link)
            self.assertEqual(link.findtext("./kinematic").strip(), "true")
            lz = float(link.findtext("./pose").split()[2])
            col = link.find(f"./collision[@name='{col_name}']")
            self.assertIsNotNone(col)
            cz = float(col.findtext("./pose").split()[2])
            length = float(col.findtext("./geometry/cylinder/length"))
            z_low = lz + cz - 0.5 * length
            z_high = lz + cz + 0.5 * length
            self.assertLess(z_low, 0.120)
            self.assertGreater(z_high, 0.300)

        # 3D world-frame AABB zero-overlap assertion at spawn against BOTH rolltainer_0 and robot envelope.
        def _world_aabbs(model_el: ET.Element, override_xy: tuple[float, float] | None = None):
            mx, my, mz, _, _, myaw = [float(v) for v in model_el.findtext("./pose").split()]
            if override_xy is not None:
                mx, my = override_xy
            cm, sm = math.cos(myaw), math.sin(myaw)
            out = []
            for link in model_el.findall("./link"):
                lpose_t = link.findtext("./pose")
                lx, ly, lz, _, _, lyaw = [float(v) for v in lpose_t.split()] if lpose_t else [0.0] * 6
                cl, sl = math.cos(lyaw), math.sin(lyaw)
                for col in link.findall("./collision"):
                    cpose_t = col.findtext("./pose")
                    cx, cy, cz, _, _, cyaw = [float(v) for v in cpose_t.split()] if cpose_t else [0.0] * 6
                    mx_c = lx + cl * cx - sl * cy
                    my_c = ly + sl * cx + cl * cy
                    mz_c = lz + cz
                    wx = mx + cm * mx_c - sm * my_c
                    wy = my + sm * mx_c + cm * my_c
                    wz = mz + mz_c
                    yaw_tot = myaw + lyaw + cyaw
                    geom = col.find("./geometry")
                    if geom.find("./box") is not None:
                        sx, sy, sz = [float(v) for v in geom.findtext("./box/size").split()]
                        hx = 0.5 * (abs(math.cos(yaw_tot)) * sx + abs(math.sin(yaw_tot)) * sy)
                        hy = 0.5 * (abs(math.sin(yaw_tot)) * sx + abs(math.cos(yaw_tot)) * sy)
                        hz = 0.5 * sz
                    elif geom.find("./cylinder") is not None:
                        r = float(geom.findtext("./cylinder/radius"))
                        l = float(geom.findtext("./cylinder/length"))
                        hx, hy, hz = r, r, 0.5 * l
                    elif geom.find("./sphere") is not None:
                        r = float(geom.findtext("./sphere/radius"))
                        hx, hy, hz = r, r, r
                    else:
                        continue
                    out.append((col.attrib["name"], (wx - hx, wx + hx, wy - hy, wy + hy, wz - hz, wz + hz)))
            return out

        cart = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(cart)
        cart_boxes = _world_aabbs(cart)
        robot_box = ("lifter_amr_hull", (-0.680, 0.680, -0.360, 0.360, 0.0, 0.285))

        for label, xy in (("spawn", None), ("in_zone_hold", (wps[1][0], wps[1][1]))):
            w_boxes = _world_aabbs(walker, override_xy=xy)
            self.assertGreaterEqual(len(w_boxes), 6)
            for wname, (wx0, wx1, wy0, wy1, wz0, wz1) in w_boxes:
                for cname, (cx0, cx1, cy0, cy1, cz0, cz1) in [*cart_boxes, robot_box]:
                    ox = min(wx1, cx1) - max(wx0, cx0)
                    oy = min(wy1, cy1) - max(wy0, cy0)
                    oz = min(wz1, cz1) - max(wz0, cz0)
                    self.assertFalse(
                        ox > 0.0 and oy > 0.0 and oz > 0.0,
                        f"{label} AABB overlap between walker:{wname} and {cname}: "
                        f"ox={ox:.4f} oy={oy:.4f} oz={oz:.4f}",
                    )

        # Verify companion route spec timing matches WalkingPersonTrajectory piecewise math.
        in_t = wps[0][2] + math.hypot(wps[1][0] - wps[0][0], wps[1][1] - wps[0][1]) / speed_mps
        hold_end_t = in_t + wps[1][2]
        exit_t = hold_end_t + math.hypot(wps[2][0] - wps[1][0], wps[2][1] - wps[1][1]) / speed_mps
        self.assertEqual(spec["expected_cp_on_verdict"], "STOP_THEN_RESUME")
        self.assertAlmostEqual(spec["walking_person"]["entry_arrival_s"], in_t, places=4)
        self.assertAlmostEqual(spec["walking_person"]["hold_end_s"], hold_end_t, places=4)
        self.assertAlmostEqual(spec["walking_person"]["exit_arrival_s"], exit_t, places=4)


if __name__ == "__main__":
    unittest.main()
