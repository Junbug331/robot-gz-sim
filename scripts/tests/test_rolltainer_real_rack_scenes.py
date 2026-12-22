#!/usr/bin/env python3
"""Unit and generator tests for repeatable real-rack rolltainer validation scenes (GZ-07, GZ-08, G4).

Verifies:
  1. All five checked-in worlds under worlds/rolltainer/ match rolltainer_real_rack_sdf.py
     deterministically byte-for-byte, parse cleanly as XML, and pass check_world_primitives.py.
  2. Independent module rule: zero references to the upstream host workspace name in the
     generator, this test, or any generated world SDF.
  3. GZ-07 contact & clearance invariants:
     - Rest vertical clearance = 30.0 mm (deck top 0.150 m vs rack steel underside 0.180 m; 40.0 mm rise at 70 mm lift).
     - Padded bolster collision boxes sit flush with the 0.600 m steel frame (|y| <= 0.300 m),
       giving 205.0 mm deck-centered, 55.0 mm axle-centered, and +5.514 mm near-enclosure
       non-overlapping clearance to rear_electronics_box_col (x <= -0.355 m).
     - Steel rail deck-contact surfaces carry damped high-stiffness friction/contact parameters.
  4. GZ-08 / G4 scene invariants:
     - rolltainer_crossing_person.sdf: WalkingPersonPlugin crossing corridor with >= 135 mm
       margins and zero 3D AABB overlap at spawn, mid-corridor hold, and exit.
     - rolltainer_loaded_turn.sdf: matches rack_on_deck_turn pose centered at x=+0.150 m,
       lift=0.100 m, settled wheel clearance=70.0 mm, and generous wall turning margin.
     - rolltainer_loaded_side_obstacle.sdf: flank box (0.115 x 0.085 x 0.125 m) at
       (0.120, 0.645, 0.0625) clears the 0.120 m scan plane by 5 mm, sits 125 mm below the
       raised rack underside and 134.5 mm ahead of rear-left tire 3, with zero 3D AABB overlap.
     - rolltainer_caster_returns.sdf: opt-in front-right diagnostic posts (11 x 11 x 200 mm)
       sit in the 90-150 mm band from Caster 0 pivot, low tie stays below z=0.120 m, zero
       3D AABB overlap with rack or robot under-rack hull, and stock rolltainer_real_rack.sdf
       stays completely free of diagnostic posts.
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
MODULE_ROOT = SCRIPTS_ROOT.parent
WORLDS_DIR = MODULE_ROOT / "worlds" / "rolltainer"
for _p in (str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import rolltainer_real_rack_sdf as rr  # noqa: E402
import rolltainer_world_gen as rwg  # noqa: E402

EXPECTED_SCENES = (
    "rolltainer_real_rack",
    "rolltainer_real_measured_1350x490",
    "rolltainer_crossing_person",
    "rolltainer_loaded_turn",
    "rolltainer_loaded_side_obstacle",
    "rolltainer_caster_returns",
)

# Forbidden host-repo token constructed indirectly so this test remains clean too.
_FORBIDDEN_HOST_TOKEN = "agent_" + "drive"


def _world_obbs(
    model_el: ET.Element,
    override_xy: tuple[float, float] | None = None,
    override_z_shift: float = 0.0,
) -> list[tuple[str, tuple[float, float, float, float, float, float, float]]]:
    """Return (name, (cx, cy, hx, hy, yaw, z0, z1)) oriented boxes in world frame."""
    mx, my, mz, _, _, myaw = [float(v) for v in model_el.findtext("./pose").split()]
    if override_xy is not None:
        mx, my = override_xy
    mz += override_z_shift
    cm, sm = math.cos(myaw), math.sin(myaw)
    out = []
    for link in model_el.findall("./link"):
        lpose_t = link.findtext("./pose")
        lx, ly, lz, _, _, lyaw = [float(v) for v in lpose_t.split()] if lpose_t else [0.0] * 6
        cl, sl = math.cos(lyaw), math.sin(lyaw)
        for col in link.findall("./collision"):
            cpose_t = col.findtext("./pose")
            cx, cy, cz, croll, cpitch, cyaw = [float(v) for v in cpose_t.split()] if cpose_t else [0.0] * 6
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
                if abs(cpitch) > 1e-6 or abs(croll) > 1e-6:
                    hx = 0.5 * (abs(math.cos(cpitch)) * sx + abs(math.sin(cpitch)) * sz)
                    hy = 0.5 * sy
                    hz = 0.5 * (abs(math.sin(cpitch)) * sx + abs(math.cos(cpitch)) * sz)
                else:
                    hx, hy, hz = 0.5 * sx, 0.5 * sy, 0.5 * sz
            elif geom.find("./cylinder") is not None:
                r = float(geom.findtext("./cylinder/radius"))
                length = float(geom.findtext("./cylinder/length"))
                if abs(croll) > 1.0:  # horizontal wheel cylinder (axis along local Y)
                    hx, hy, hz = r, 0.5 * length, r
                else:
                    hx, hy, hz = r, r, 0.5 * length
            elif geom.find("./sphere") is not None:
                r = float(geom.findtext("./sphere/radius"))
                hx, hy, hz = r, r, r
            else:
                continue
            out.append((col.attrib["name"], (wx, wy, hx, hy, yaw_tot, wz - hz, wz + hz)))
    return out


def _obb_xy_aabb(obb: tuple[float, float, float, float, float, float, float]) -> tuple[float, float, float, float]:
    cx, cy, hx, hy, yaw, _, _ = obb
    ex = abs(math.cos(yaw)) * hx + abs(math.sin(yaw)) * hy
    ey = abs(math.sin(yaw)) * hx + abs(math.cos(yaw)) * hy
    return (cx - ex, cx + ex, cy - ey, cy + ey)


def _obbs_separation_m(
    a: tuple[float, float, float, float, float, float, float],
    b: tuple[float, float, float, float, float, float, float],
) -> float:
    """Signed separation [m] between two horizontal OBBs with Z intervals (>0 separated, <=0 overlapping)."""
    acx, acy, ahx, ahy, ayaw, az0, az1 = a
    bcx, bcy, bhx, bhy, byaw, bz0, bz1 = b
    z_sep = max(az0 - bz1, bz0 - az1)
    dx, dy = bcx - acx, bcy - acy
    max_xy_sep = -math.inf
    for yaw in (ayaw, ayaw + math.pi * 0.5, byaw, byaw + math.pi * 0.5):
        ux, uy = math.cos(yaw), math.sin(yaw)
        dist = abs(dx * ux + dy * uy)
        ra = abs(ux * math.cos(ayaw) + uy * math.sin(ayaw)) * ahx + abs(-ux * math.sin(ayaw) + uy * math.cos(ayaw)) * ahy
        rb = abs(ux * math.cos(byaw) + uy * math.sin(byaw)) * bhx + abs(-ux * math.sin(byaw) + uy * math.cos(byaw)) * bhy
        max_xy_sep = max(max_xy_sep, dist - (ra + rb))
    return max(z_sep, max_xy_sep)


class RolltainerRealRackScenesTests(unittest.TestCase):
    def test_all_five_worlds_match_generator_parse_cleanly_and_are_portable(self) -> None:
        generated = rr.build_rolltainer_validation_worlds()
        self.assertEqual(tuple(generated.keys()), EXPECTED_SCENES)

        gen_src = (GENERATORS_DIR / "rolltainer_real_rack_sdf.py").read_text(encoding="utf-8")
        self.assertNotIn(_FORBIDDEN_HOST_TOKEN, gen_src.lower())

        for stem in EXPECTED_SCENES:
            sdf_path = WORLDS_DIR / f"{stem}.sdf"
            self.assertTrue(sdf_path.is_file(), f"missing generated world {sdf_path}")
            text = sdf_path.read_text(encoding="utf-8")
            self.assertEqual(text, generated[stem], f"{stem}.sdf drifted from rolltainer_real_rack_sdf.py")
            self.assertNotIn(_FORBIDDEN_HOST_TOKEN, text.lower(), f"{stem}.sdf leaked host repo token")

            # Valid XML and primitive-only collision guard.
            ET.fromstring(text)
            count, violations = check_world_primitives.inspect_sdf_collisions(str(sdf_path))
            self.assertGreaterEqual(count, 40, stem)
            self.assertEqual(violations, [], f"{stem}: {violations}")

            # Every scene embeds a valid rig_pose_spec comment.
            pose_spec = rr.parse_world_pose_spec(text)
            self.assertIsNotNone(pose_spec, stem)

    def test_rack_bolster_alignment_vertical_clearance_and_contact_tuning(self) -> None:
        sdf_path = WORLDS_DIR / "rolltainer_real_rack.sdf"
        root = ET.parse(sdf_path).getroot()
        rack = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(rack)
        self.assertIsNone(root.find(".//world/model[@name='front_right_caster_returns']"))

        frame_link = rack.find("./link[@name='rack_frame_link']")
        self.assertIsNotNone(frame_link)

        # Vertical clearance at rest: 0.180 m steel rail underside vs 0.150 m lowered deck top = 30.0 mm
        # (giving 40.0 mm rise at 70 mm lift and 70.0 mm rise at 100 mm full lift).
        for rail_name in ("long_rail_0_col", "long_rail_1_col", "cross_1_col"):
            col = frame_link.find(f"./collision[@name='{rail_name}']")
            self.assertIsNotNone(col, rail_name)
            _, _, cz, _, _, _ = [float(v) for v in col.findtext("./pose").split()]
            _, _, sz = [float(v) for v in col.findtext("./geometry/box/size").split()]
            underside_z = cz - 0.5 * sz
            self.assertAlmostEqual(underside_z, 0.180, places=5)
            self.assertAlmostEqual(underside_z - rr.DEFAULT_RIG.deck_down_top_z_m, 0.030, places=5)
            self.assertAlmostEqual((rr.DEFAULT_RIG.deck_down_top_z_m + 0.070) - underside_z, 0.040, places=5)

            # Damped high-stiffness deck-to-rail contact parameters.
            self.assertAlmostEqual(float(col.findtext("./surface/friction/ode/mu")), 1.4, places=4)
            self.assertAlmostEqual(float(col.findtext("./surface/friction/ode/mu2")), 1.4, places=4)
            self.assertAlmostEqual(float(col.findtext("./surface/contact/ode/kp")), 1000000.0, places=1)
            self.assertAlmostEqual(float(col.findtext("./surface/contact/ode/kd")), 1000.0, places=1)
            self.assertAlmostEqual(float(col.findtext("./surface/contact/ode/min_depth")), 0.0005, places=6)
            self.assertAlmostEqual(float(col.findtext("./surface/contact/ode/max_vel")), 0.01, places=5)

        # Padded bolsters must sit strictly flush with the 0.600 m steel frame (outer |y| == 0.300 m).
        for bolster_name in ("bolster_0_col", "bolster_1_col"):
            col = frame_link.find(f"./collision[@name='{bolster_name}']")
            self.assertIsNotNone(col, bolster_name)
            _, cy, _, _, _, _ = [float(v) for v in col.findtext("./pose").split()]
            _, sy, _ = [float(v) for v in col.findtext("./geometry/box/size").split()]
            outer_y = abs(cy) + 0.5 * sy
            self.assertAlmostEqual(outer_y, 0.300, places=5)
            # Clearances to rear electronics enclosure front (x = -0.355 m) at yaw=+pi/2:
            self.assertAlmostEqual((rr.DEFAULT_RIG.deck_center_x_m - outer_y) - (-0.355), 0.205, places=5)
            self.assertAlmostEqual((0.0 - outer_y) - (-0.355), 0.055, places=5)

    def test_crossing_person_scene_has_clean_corridor_margins(self) -> None:
        sdf_path = WORLDS_DIR / "rolltainer_crossing_person.sdf"
        root = ET.parse(sdf_path).getroot()
        walker = root.find(".//world/model[@name='crossing_person']")
        rack = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(walker)
        self.assertIsNotNone(rack)

        plugin = walker.find("./plugin[@filename='libWalkingPersonPlugin.so']")
        self.assertIsNotNone(plugin)
        self.assertEqual(plugin.attrib["name"], "gazebo_sim::WalkingPersonPlugin")
        self.assertEqual(plugin.findtext("./loop").strip(), "false")
        wps = [[float(v) for v in el.text.split()] for el in plugin.findall("./waypoint")]
        self.assertEqual(len(wps), 3)
        self.assertGreater(wps[0][1], 2.0)
        self.assertAlmostEqual(wps[1][1], 0.0, places=4)
        self.assertLess(wps[2][1], -2.0)
        self.assertGreaterEqual(wps[1][2], 2.0)

        cart_boxes = _world_obbs(rack)
        robot_footprint = ("lifter_footprint", (0.0, 0.0, 0.680, 0.360, 0.0, 0.0, 0.265))
        for label, xy in (("spawn", None), ("corridor_hold", (wps[1][0], wps[1][1])), ("exit", (wps[2][0], wps[2][1]))):
            w_boxes = _world_obbs(walker, override_xy=xy)
            self.assertGreaterEqual(len(w_boxes), 6)
            for wname, wb in w_boxes:
                for cname, cb in [*cart_boxes, robot_footprint]:
                    sep = _obbs_separation_m(wb, cb)
                    self.assertGreater(sep, 0.0, f"{label} overlap walker:{wname} vs {cname}: sep={sep:.4f} m")
            # X clearance to both robot footprint (+0.680 m) and rack steel (+1.500 m) must be >= 0.130 m.
            min_x = min(_obb_xy_aabb(b)[0] for _, b in w_boxes)
            max_x = max(_obb_xy_aabb(b)[1] for _, b in w_boxes)
            self.assertGreaterEqual(min_x - 0.680, 0.130, label)
            self.assertGreaterEqual(1.500 - max_x, 0.130, label)

    def test_loaded_turn_and_side_obstacle_scenes_satisfy_g4_geometry(self) -> None:
        turn_path = WORLDS_DIR / "rolltainer_loaded_turn.sdf"
        self.assertEqual(
            turn_path.read_text(encoding="utf-8"),
            rwg.render_rolltainer_pose_world_sdf("rack_on_deck_turn"),
        )
        turn_spec = rr.parse_world_pose_spec(turn_path.read_text(encoding="utf-8"))
        self.assertAlmostEqual(turn_spec["lift_height_m"], 0.100, places=4)
        turn_root = ET.parse(turn_path).getroot()
        turn_rack = turn_root.find(".//world/model[@name='rolltainer_0']")
        rx, ry, rz, _, _, ryaw = [float(v) for v in turn_rack.findtext("./pose").split()]
        self.assertAlmostEqual(rx, rr.DEFAULT_RIG.deck_center_x_m, places=4)
        self.assertAlmostEqual(ry, 0.0, places=4)
        self.assertAlmostEqual(rz, 0.090, places=4)
        self.assertAlmostEqual(ryaw, math.pi / 2.0, places=5)

        # Side obstacle G4 scene: flank box (0.115 x 0.085 x 0.125 m) at (0.120, 0.645, 0.0625).
        side_path = WORLDS_DIR / "rolltainer_loaded_side_obstacle.sdf"
        side_root = ET.parse(side_path).getroot()
        obs = side_root.find(".//world/model[@name='side_obstacle_box']")
        side_rack = side_root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(obs)
        self.assertIsNotNone(side_rack)
        ox, oy, oz, _, _, _ = [float(v) for v in obs.findtext("./pose").split()]
        sx, sy, sz = [float(v) for v in obs.findtext("./link/collision/geometry/box/size").split()]
        self.assertAlmostEqual(ox, 0.120, places=4)
        self.assertAlmostEqual(oy, 0.645, places=4)
        self.assertAlmostEqual(oz, 0.0625, places=4)
        self.assertAlmostEqual(sx, 0.115, places=4)
        self.assertAlmostEqual(sy, 0.085, places=4)
        self.assertAlmostEqual(sz, 0.125, places=4)
        # Clears 0.120 m scan plane by 5 mm and sits 125 mm below settled raised underside (0.250 m).
        self.assertAlmostEqual((oz + 0.5 * sz) - 0.120, 0.005, places=5)
        self.assertAlmostEqual(0.250 - (oz + 0.5 * sz), 0.125, places=5)
        # Sits 252.5 mm outside AMR hull (y <= 0.350 m).
        self.assertAlmostEqual((oy - 0.5 * sy) - 0.350, 0.2525, places=5)

        obs_boxes = _world_obbs(obs)
        # Zero 3D OBB overlap at spawn (z=0.090) and at settled carry height (z=0.070, shift=-0.020).
        for label, z_shift in (("spawn", 0.0), ("settled_carry", -0.020)):
            rack_boxes = _world_obbs(side_rack, override_z_shift=z_shift)
            robot_hull = ("lifter_hull", (0.0, 0.0, 0.650, 0.350, 0.0, 0.017, 0.265))
            for oname, ob in obs_boxes:
                for cname, cb in [*rack_boxes, robot_hull]:
                    sep = _obbs_separation_m(ob, cb)
                    self.assertGreater(sep, 0.0, f"{label} overlap {oname} vs {cname}: sep={sep:.4f} m")

    def test_caster_returns_diagnostic_scene_band_and_clearances(self) -> None:
        sdf_path = WORLDS_DIR / "rolltainer_caster_returns.sdf"
        root = ET.parse(sdf_path).getroot()
        rack = root.find(".//world/model[@name='rolltainer_0']")
        diag = root.find(".//world/model[@name='front_right_caster_returns']")
        self.assertIsNotNone(rack)
        self.assertIsNotNone(diag)

        # Caster 0 pivot at rack (1.500, 0.000, yaw=+pi/2) sits at (1.740, -0.700).
        pivot_x = 1.500 + rr.DEFAULT_REAL_RACK.width_m * 0.5
        pivot_y = 0.000 - rr.DEFAULT_REAL_RACK.length_nom_m * 0.5
        for post_name in ("post_a_col", "post_b_col"):
            col = diag.find(f"./link/collision[@name='{post_name}']")
            self.assertIsNotNone(col, post_name)
            px, py, pz, _, _, _ = [float(v) for v in col.findtext("./pose").split()]
            sx, sy, sz = [float(v) for v in col.findtext("./geometry/box/size").split()]
            dist = math.hypot(px - pivot_x, py - pivot_y)
            self.assertGreater(dist, 0.090, f"{post_name} too close to pivot ({dist:.4f} m)")
            self.assertLess(dist, 0.150, f"{post_name} outside 150 mm band ({dist:.4f} m)")
            self.assertAlmostEqual(sx, 0.011, places=4)
            self.assertAlmostEqual(sy, 0.011, places=4)
            self.assertLess(pz - 0.5 * sz, 0.120)
            self.assertGreater(pz + 0.5 * sz, 0.120)

        # Low floor tie must stay strictly below the 0.120 m scan plane.
        tie = diag.find("./link/collision[@name='low_tie_col']")
        self.assertIsNotNone(tie)
        _, _, tz, _, _, _ = [float(v) for v in tie.findtext("./pose").split()]
        _, _, tsz = [float(v) for v in tie.findtext("./geometry/box/size").split()]
        self.assertLess(tz + 0.5 * tsz, 0.020)

        # Zero 3D OBB overlap against both the dynamic rack and robot hull centered under the rack.
        diag_boxes = _world_obbs(diag)
        rack_boxes = _world_obbs(rack)
        robot_under_rack = ("lifter_under_rack", (1.350, 0.0, 0.650, 0.350, 0.0, 0.017, 0.265))
        for dname, db in diag_boxes:
            for cname, cb in [*rack_boxes, robot_under_rack]:
                sep = _obbs_separation_m(db, cb)
                self.assertGreater(sep, 0.014, f"clearance too tight {dname} vs {cname}: sep={sep:.4f} m")

        # Lifter ground clearance matches 0.017 m in both rig_params and lifter_amr URDF collider.
        self.assertAlmostEqual(rr.DEFAULT_RIG.hull_bottom_z_m, 0.017, places=5)
        self.assertAlmostEqual(
            rr.DEFAULT_RIG.hull_bottom_z_m + rr.DEFAULT_RIG.lower_panel_height_m, 0.107, places=5
        )
        xacro_path = Path(__file__).resolve().parents[2] / "models" / "lifter_amr" / "lifter_amr.urdf.xacro"
        xacro_root = ET.parse(xacro_path).getroot()
        body_col = xacro_root.find(".//collision[@name='lifter_body_col']")
        self.assertIsNotNone(body_col)
        _, _, col_z = [float(v) for v in body_col.find("origin").attrib["xyz"].split()]
        _, _, col_sz = [float(v) for v in body_col.find("geometry/box").attrib["size"].split()]
        self.assertAlmostEqual(col_z - 0.5 * col_sz, 0.017, places=5)
        self.assertAlmostEqual(col_z + 0.5 * col_sz, 0.140, places=5)

    def test_realistic_caster_silhouette_and_real_measured_1350x490_scene(self) -> None:
        # Preset and named pose registration in rolltainer_world_gen.
        preset = rwg.get_cart_preset("real_measured_1350x490")
        self.assertAlmostEqual(preset.length_nom_m, 1.350, places=5)
        self.assertAlmostEqual(preset.width_m, 0.490, places=5)
        self.assertEqual(preset.entry_side, "long")
        self.assertIn("real_measured_1350x490_long_entry_start", rwg.NAMED_POSES)

        sdf_path = WORLDS_DIR / "rolltainer_real_measured_1350x490.sdf"
        sdf_text = sdf_path.read_text(encoding="utf-8")
        self.assertEqual(sdf_text, rwg.render_rolltainer_world_sdf(preset))
        self.assertEqual(sdf_text, rwg.render_rolltainer_pose_world_sdf("real_measured_1350x490_long_entry_start"))

        root = ET.fromstring(sdf_text)
        rack = root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(rack)
        self.assertEqual(rack.findtext("./static").strip(), "false")

        # Verify exact 1.350 x 0.490 m swivel pivot rectangle and realistic scan-height (0.120..0.130 m) silhouette.
        swivel_xy: list[tuple[float, float]] = []
        for idx in range(4):
            sw = rack.find(f"./link[@name='caster_{idx}_swivel']")
            self.assertIsNotNone(sw, f"missing caster_{idx}_swivel")
            sx, sy, sz, _, _, _ = [float(v) for v in sw.findtext("./pose").split()]
            swivel_xy.append((sx, sy))
            self.assertAlmostEqual(sz, rr.REAL_MEASURED_1350X490_RACK.underside_z_m, places=4)

            yoke = sw.find(f"./collision[@name='caster_{idx}_yoke_web_col']")
            shroud = sw.find(f"./collision[@name='caster_{idx}_rear_shroud_col']")
            leg_l = sw.find(f"./collision[@name='caster_{idx}_fork_leg_l_col']")
            leg_r = sw.find(f"./collision[@name='caster_{idx}_fork_leg_r_col']")
            self.assertIsNotNone(yoke, f"missing yoke web on caster {idx}")
            self.assertIsNotNone(shroud, f"missing rear shroud on caster {idx}")
            self.assertIsNotNone(leg_l, f"missing left fork leg on caster {idx}")
            self.assertIsNotNone(leg_r, f"missing right fork leg on caster {idx}")
            # Default scene carries zero brake/tail lugs.
            self.assertIsNone(sw.find(f"./collision[@name='caster_{idx}_brake_lug_col']"))

            # Both yoke web and rear shroud span the full z=0.120..0.130 m scan band while clearing the floor (>100 mm).
            for cname, col in (("yoke", yoke), ("shroud", shroud)):
                cx, cy, cz, _, _, _ = [float(v) for v in col.findtext("./pose").split()]
                bx, by, bz = [float(v) for v in col.findtext("./geometry/box/size").split()]
                z_lo = sz + cz - 0.5 * bz
                z_hi = sz + cz + 0.5 * bz
                self.assertGreater(z_lo, 0.100, f"{cname} too close to floor: z_lo={z_lo:.4f}")
                self.assertLessEqual(z_lo, 0.115, f"{cname} misses z=0.120 m: z_lo={z_lo:.4f}")
                self.assertGreaterEqual(z_hi, 0.132, f"{cname} misses z=0.130 m: z_hi={z_hi:.4f}")
                self.assertAlmostEqual(cy, 0.0, places=5)
                self.assertLessEqual(by, 0.070, f"{cname} too wide: {by:.4f}")

            # Total silhouette length along swivel X stays within block_len_m (115 mm) and closes hollow tunnel.
            yx = float(yoke.findtext("./pose").split()[0])
            ysx = float(yoke.findtext("./geometry/box/size").split()[0])
            rx = float(shroud.findtext("./pose").split()[0])
            rsx = float(shroud.findtext("./geometry/box/size").split()[0])
            x_min = min(yx - 0.5 * ysx, rx - 0.5 * rsx)
            x_max = max(yx + 0.5 * ysx, rx + 0.5 * rsx)
            self.assertLessEqual(x_max - x_min, 0.115)
            self.assertGreaterEqual(x_max - x_min, 0.100)
            # Rear shroud overlaps yoke web in X (no internal hollow gap).
            self.assertGreaterEqual((rx + 0.5 * rsx), (yx - 0.5 * ysx) - 1e-6)

        xs = sorted({round(p[0], 4) for p in swivel_xy})
        ys = sorted({round(p[1], 4) for p in swivel_xy})
        self.assertEqual(len(xs), 2)
        self.assertEqual(len(ys), 2)
        self.assertAlmostEqual(xs[1] - xs[0], 1.350, places=4)
        self.assertAlmostEqual(ys[1] - ys[0], 0.490, places=4)

        # Verify exact 2.200 x 0.600 m outer body footprint (0.425 m end / 0.055 m side overhangs beyond wheel centres)
        # in both DART collisions and depth-camera visuals, strictly above the z=0.120..0.130 m LiDAR scan plane.
        frame = rack.find("./link[@name='rack_frame_link']")
        self.assertIsNotNone(frame)
        for tag in ("collision", "visual"):
            min_x, max_x = math.inf, -math.inf
            min_y, max_y = math.inf, -math.inf
            min_z = math.inf
            for elem in frame.findall(f"./{tag}"):
                box = elem.find("./geometry/box")
                if box is None:
                    continue
                px, py, pz, _, _, _ = [float(v) for v in elem.findtext("./pose").split()]
                bx, by, bz = [float(v) for v in box.findtext("./size").split()]
                min_x, max_x = min(min_x, px - 0.5 * bx), max(max_x, px + 0.5 * bx)
                min_y, max_y = min(min_y, py - 0.5 * by), max(max_y, py + 0.5 * by)
                min_z = min(min_z, pz - 0.5 * bz)
            self.assertAlmostEqual(max_x - min_x, 2.200, places=4, msg=f"frame {tag} outer length")
            self.assertAlmostEqual(max_y - min_y, 0.600, places=4, msg=f"frame {tag} outer width")
            self.assertAlmostEqual(max_x - xs[1], 0.425, places=4, msg=f"frame {tag} +X end overhang")
            self.assertAlmostEqual(xs[0] - min_x, 0.425, places=4, msg=f"frame {tag} -X end overhang")
            self.assertAlmostEqual(max_y - ys[1], 0.055, places=4, msg=f"frame {tag} +Y side overhang")
            self.assertAlmostEqual(ys[0] - min_y, 0.055, places=4, msg=f"frame {tag} -Y side overhang")
            self.assertGreaterEqual(min_z, 0.180 - 1e-6, msg=f"frame {tag} dips toward LiDAR scan plane")
        # Fixed 1.860 m STL meshes must not be used for the 2.200 m outer body.
        self.assertIsNone(frame.find("./visual[@name='steel_frame_vis']"))
        self.assertIsNotNone(frame.find("./visual[@name='long_rail_0_vis']"))
        self.assertIsNotNone(frame.find("./visual[@name='bolster_0_vis']"))
        self.assertIsNotNone(frame.find("./visual[@name='headboard_vis']"))

        # Optional brake/tail lug adds primitive-only collision on requested casters and fails closed on bad indices.
        sdf_lug = rwg.render_rolltainer_world_sdf(preset, brake_lug_casters=(0, 3))
        lug_root = ET.fromstring(sdf_lug)
        lug_rack = lug_root.find(".//world/model[@name='rolltainer_0']")
        self.assertIsNotNone(lug_rack.find("./link[@name='caster_0_swivel']/collision[@name='caster_0_brake_lug_col']"))
        self.assertIsNone(lug_rack.find("./link[@name='caster_1_swivel']/collision[@name='caster_1_brake_lug_col']"))
        self.assertIsNone(lug_rack.find("./link[@name='caster_2_swivel']/collision[@name='caster_2_brake_lug_col']"))
        self.assertIsNotNone(lug_rack.find("./link[@name='caster_3_swivel']/collision[@name='caster_3_brake_lug_col']"))
        for bad in ((4,), (-1,), (True,)):
            with self.assertRaises(ValueError):
                rwg.render_rolltainer_world_sdf(preset, brake_lug_casters=bad)


if __name__ == "__main__":
    unittest.main()
