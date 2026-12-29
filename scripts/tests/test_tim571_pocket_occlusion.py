#!/usr/bin/env python3
"""Geometry and SDF contract tests for dual-TiM571 pocket self-occlusion, continuous beam interp,
and dark-surface low-remission attenuation across all 5 dual-TiM571 robot models.

Verifies:
  1. All 5 dual-TiM571 xacros (lifter_amr, arm_amr, dual_lidar_amr, compact_amr_wb461,
     compact_amr_wb474) declare internal lidar_{0,1}_pocket_* box colliders strictly inside each
     robot's existing hull box collider (zero external DART contact change) and intersecting the
     scanner Z plane(s).
  2. Exact 2D OBB ray-box intersection matching PrimitiveRaycaster.h confirms:
     - lifter_amr (both default and rig93_calibrated_lidar_mounts), dual_lidar_amr,
       compact_amr_wb461, compact_amr_wb474, and arm_amr lidar_0 block 0 / 811 beams across the
       clear 270 deg outward sector [-45, +225] deg.
     - arm_amr lidar_1 blocks exactly 19 beams across [-45.0, -39.0] deg on lidar_1_pocket_column
       (strictly inside the 10 deg edge crop [-45, -35] deg) and 0 / 792 beams across
       [-38.67, +225.0] deg.
     - All 12 scanner mount configurations block inward blind-corner rays [+226.5, +313.5] deg
       inside < 0.05 m sensor min_range_m (blind-zone dropout).
  3. All 5 xacros wire <continuous_beam_interp>true</continuous_beam_interp>,
     <self_occlude_collision_pattern>lidar_{0,1}_pocket_</self_occlude_collision_pattern>,
     <low_remission_max_range_m>8.0</low_remission_max_range_m>,
     <low_remission_pattern>dark|black|rubber|tire|mat</low_remission_pattern>, and configurable
     <edge_veiling_prob> defaulting to 0.0.
"""
from __future__ import annotations

import math
import pathlib
import unittest
import xml.etree.ElementTree as ET

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
MODELS_DIR = REPO_ROOT / "models"
XACRO_NS = "{http://www.ros.org/wiki/xacro}"


def _ray_obb_2d(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    cx: float,
    cy: float,
    yaw: float,
    hx: float,
    hy: float,
) -> float | None:
    """Exact 2D ray-OBB intersection matching PrimitiveRaycaster.h rayIntersectBoxLocal."""
    c, s = math.cos(-yaw), math.sin(-yaw)
    rx, ry = ox - cx, oy - cy
    o_lx = c * rx - s * ry
    o_ly = s * rx + c * ry
    d_lx = c * dx - s * dy
    d_ly = s * dx + c * dy
    t0, t1 = 1e-4, 100.0
    for o, d, h in ((o_lx, d_lx, hx), (o_ly, d_ly, hy)):
        if abs(d) < 1e-12:
            if o < -h or o > h:
                return None
        else:
            ta, tb = (-h - o) / d, (h - o) / d
            if ta > tb:
                ta, tb = tb, ta
            t0 = max(t0, ta)
            t1 = min(t1, tb)
            if t0 > t1:
                return None
    return t0 if t0 >= 1e-4 else None


def _obb_world_aabb(
    cx: float, cy: float, cz: float, yaw: float, hx: float, hy: float, hz: float
) -> tuple[float, float, float, float, float, float]:
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    ex = c * hx + s * hy
    ey = s * hx + c * hy
    return (cx - ex, cx + ex, cy - ey, cy + ey, cz - hz, cz + hz)


def _parse_box_collision(
    col: ET.Element,
) -> tuple[float, float, float, float, float, float, float]:
    origin = col.find("origin")
    box = col.find("geometry/box")
    assert origin is not None and box is not None
    cx, cy, cz = (float(v) for v in origin.attrib["xyz"].split())
    rpy = [float(v) for v in origin.attrib.get("rpy", "0 0 0").split()]
    sx, sy, sz = (float(v) for v in box.attrib["size"].split())
    return (cx, cy, cz, rpy[2], 0.5 * sx, 0.5 * sy, 0.5 * sz)


def _collect_base_link_collisions(
    xacro_path: pathlib.Path, rig93_cal: bool = False
) -> dict[str, tuple[float, float, float, float, float, float, float]]:
    root = ET.fromstring(xacro_path.read_text(encoding="utf-8"))
    base_link = root.find(".//link[@name='base_link']")
    assert base_link is not None
    out: dict[str, tuple[float, float, float, float, float, float, float]] = {}

    def walk(node: ET.Element) -> None:
        for child in node:
            if child.tag == f"{XACRO_NS}if":
                cond = child.attrib.get("value", "")
                if "rig93_cal" in cond:
                    if rig93_cal:
                        walk(child)
                    continue
                walk(child)
            elif child.tag == f"{XACRO_NS}unless":
                cond = child.attrib.get("value", "")
                if "rig93_cal" in cond:
                    if not rig93_cal:
                        walk(child)
                    continue
                walk(child)
            elif child.tag == "collision":
                name = child.attrib.get("name", "")
                if name and child.find("geometry/box") is not None:
                    out[name] = _parse_box_collision(child)

    walk(base_link)
    return out


class Tim571PocketOcclusionTests(unittest.TestCase):
    ROBOT_SPECS = (
        (
            "lifter_amr",
            "lifter_body_col",
            False,
            False,
            (0.120, 0.130),
            (
                ("lidar_0", -0.592210, 0.313885, 0.783978, 0, None),
                ("lidar_1", 0.589487, -0.290578, -2.362682, 0, None),
            ),
        ),
        (
            "lifter_amr",
            "lifter_body_col",
            True,
            False,
            (0.120, 0.130),
            (
                ("lidar_0", -0.592210, 0.313885, 0.783978, 0, None),
                ("lidar_1", 0.589487, -0.290578, -2.362682, 0, None),
            ),
        ),
        (
            "arm_amr",
            "arm_amr_body_col",
            False,
            True,
            (0.211, 0.211),
            (
                ("lidar_0", -0.332722, -0.249546, -0.785670, 0, None),
                ("lidar_1", 0.336925, 0.224190, 2.366757, 19, (-45.0, -39.0)),
            ),
        ),
        (
            "dual_lidar_amr",
            "dual_lidar_amr_body_col",
            False,
            False,
            (0.211, 0.211),
            (
                ("lidar_0", -0.375396, -0.277527, 2.363027, 0, None),
                ("lidar_1", 0.367606, 0.271892, -0.780788, 0, None),
            ),
        ),
        (
            "compact_amr_wb461",
            "compact_amr_wb461_body_col",
            False,
            False,
            (0.211, 0.211),
            (
                ("lidar_0", -0.382335, 0.232542, 0.788392, 0, None),
                ("lidar_1", 0.359798, -0.227328, -2.356972, 0, None),
            ),
        ),
        (
            "compact_amr_wb474",
            "compact_amr_wb474_body_col",
            False,
            False,
            (0.211, 0.211),
            (
                ("lidar_0", -0.382227, 0.225045, 0.798967, 0, None),
                ("lidar_1", 0.385541, -0.230343, -2.351115, 0, None),
            ),
        ),
    )

    def test_pocket_colliders_inside_hull_and_raycast_contract(self) -> None:
        for robot, hull_col, rig93_cal, upside_down, z_band, lidars in self.ROBOT_SPECS:
            xacro_path = MODELS_DIR / robot / f"{robot}.urdf.xacro"
            cols = _collect_base_link_collisions(xacro_path, rig93_cal=rig93_cal)
            self.assertIn(hull_col, cols, f"{robot} missing {hull_col}")
            hull_aabb = _obb_world_aabb(*cols[hull_col])

            for lid, ox, oy, yaw, expected_270_hits, expected_graze_deg in lidars:
                tag = f"{robot}(rig93={rig93_cal})/{lid}"
                prefix = f"{lid}_pocket_"
                pockets = [(name, box) for name, box in cols.items() if name.startswith(prefix)]
                self.assertGreaterEqual(len(pockets), 1, f"{tag}: missing {prefix}* colliders")

                for pname, box in pockets:
                    paabb = _obb_world_aabb(*box)
                    # Strictly inside hull box collider -> zero external DART contact change.
                    self.assertGreaterEqual(paabb[0], hull_aabb[0] - 1e-6, f"{tag}/{pname} protrudes -X")
                    self.assertLessEqual(paabb[1], hull_aabb[1] + 1e-6, f"{tag}/{pname} protrudes +X")
                    self.assertGreaterEqual(paabb[2], hull_aabb[2] - 1e-6, f"{tag}/{pname} protrudes -Y")
                    self.assertLessEqual(paabb[3], hull_aabb[3] + 1e-6, f"{tag}/{pname} protrudes +Y")
                    self.assertGreaterEqual(paabb[4], hull_aabb[4] - 1e-6, f"{tag}/{pname} protrudes -Z")
                    self.assertLessEqual(paabb[5], hull_aabb[5] + 1e-6, f"{tag}/{pname} protrudes +Z")
                    # Covers full configured scan-plane Z band.
                    self.assertLess(paabb[4], z_band[0], f"{tag}/{pname} does not cover z_min={z_band[0]}")
                    self.assertGreater(paabb[5], z_band[1], f"{tag}/{pname} does not cover z_max={z_band[1]}")

                # Check all 811 beams across the 270 deg outward sector [-45, +225] deg.
                hits_270: list[tuple[float, float]] = []
                for i in range(811):
                    dev_deg = -45.0 + i * (270.0 / 810.0)
                    phys_rad = math.radians(-dev_deg if upside_down else dev_deg)
                    ang = yaw + phys_rad
                    dx, dy = math.cos(ang), math.sin(ang)
                    best_t: float | None = None
                    for _, (cx, cy, _, rot, hx, hy, _) in pockets:
                        t = _ray_obb_2d(ox, oy, dx, dy, cx, cy, rot, hx, hy)
                        if t is not None and (best_t is None or t < best_t):
                            best_t = t
                    if best_t is not None:
                        hits_270.append((dev_deg, best_t))

                self.assertEqual(
                    len(hits_270),
                    expected_270_hits,
                    f"{tag}: expected {expected_270_hits} hits in [-45,+225], got {len(hits_270)} ({hits_270[:5]})",
                )
                if expected_graze_deg is not None:
                    self.assertAlmostEqual(hits_270[0][0], expected_graze_deg[0], delta=0.05, msg=tag)
                    self.assertAlmostEqual(hits_270[-1][0], expected_graze_deg[1], delta=0.05, msg=tag)
                    # Graze stays strictly inside the 10 deg edge crop ([-45, -35] deg) and < 0.15 m min_range.
                    self.assertLess(hits_270[-1][0], -35.0, msg=tag)
                    self.assertLess(max(d for _, d in hits_270), 0.15, msg=tag)

                # Check inward blind-corner rays [+226.5, +313.5] deg hit inside < 0.05 m blind zone.
                dead_dists: list[float] = []
                for k in range(262):
                    dev_deg = 226.5 + k * (87.0 / 261.0)
                    phys_rad = math.radians(-dev_deg if upside_down else dev_deg)
                    ang = yaw + phys_rad
                    dx, dy = math.cos(ang), math.sin(ang)
                    best_t = None
                    for _, (cx, cy, _, rot, hx, hy, _) in pockets:
                        t = _ray_obb_2d(ox, oy, dx, dy, cx, cy, rot, hx, hy)
                        if t is not None and (best_t is None or t < best_t):
                            best_t = t
                    self.assertIsNotNone(best_t, f"{tag}: inward ray dev={dev_deg:.2f} deg leaked through pocket")
                    assert best_t is not None
                    dead_dists.append(best_t)
                self.assertGreater(min(dead_dists), 1e-4, msg=tag)
                self.assertLess(max(dead_dists), 0.050, f"{tag}: inward hit >= 0.05 m min_range_m")

    def test_all_five_tim571_xacros_wire_physics_plugin_tags(self) -> None:
        robots = (
            "lifter_amr",
            "arm_amr",
            "dual_lidar_amr",
            "compact_amr_wb461",
            "compact_amr_wb474",
        )
        for robot in robots:
            xacro_path = MODELS_DIR / robot / f"{robot}.urdf.xacro"
            text = xacro_path.read_text(encoding="utf-8")
            root = ET.fromstring(text)

            arg_el = root.find(f"./{XACRO_NS}arg[@name='lidar_edge_veiling_prob']")
            self.assertIsNotNone(arg_el, f"{robot}: missing lidar_edge_veiling_prob arg")
            assert arg_el is not None
            self.assertEqual(arg_el.attrib.get("default"), "0.0", f"{robot}: edge_veiling_prob must default to 0.0")

            plugins = [
                p
                for p in root.findall(".//plugin")
                if p.attrib.get("filename") == "libSweptLidarPlugin.so"
            ]
            self.assertEqual(len(plugins), 2, f"{robot}: expected 2 SweptLidarPlugin blocks")
            for idx, plugin in enumerate(plugins):
                self.assertEqual(plugin.findtext("sensor_id"), str(idx), f"{robot}: plugin {idx} sensor_id")
                self.assertEqual(
                    plugin.findtext("continuous_beam_interp"),
                    "true",
                    f"{robot}/lidar_{idx}: continuous_beam_interp must be true",
                )
                self.assertEqual(
                    plugin.findtext("self_occlude_collision_pattern"),
                    f"lidar_{idx}_pocket_",
                    f"{robot}/lidar_{idx}: wrong self_occlude_collision_pattern",
                )
                low_rem = plugin.findtext("low_remission_max_range_m")
                self.assertIn(
                    low_rem,
                    ("8.0", "$(arg lidar_low_remission_max_range_m)"),
                    f"{robot}/lidar_{idx}: TiM571 low_remission_max_range_m must be 8.0 or $(arg lidar_low_remission_max_range_m)",
                )
                # Commit 2473da1 removed 'tire' from lifter_amr so carried rolltainer tires are not attenuated.
                expected_low_rem = "dark|black|rubber|mat" if robot == "lifter_amr" else "dark|black|rubber|tire|mat"
                self.assertEqual(
                    plugin.findtext("low_remission_pattern"),
                    expected_low_rem,
                    f"{robot}/lidar_{idx}: low_remission_pattern mismatch",
                )
                self.assertEqual(
                    plugin.findtext("edge_veiling_prob"),
                    "$(arg lidar_edge_veiling_prob)",
                    f"{robot}/lidar_{idx}: edge_veiling_prob must be configurable",
                )
                # Ensure no duplicate <multipath_behind_prob> tags inside any SweptLidarPlugin block.
                self.assertEqual(
                    len(plugin.findall("multipath_behind_prob")),
                    1,
                    f"{robot}/lidar_{idx}: expected exactly 1 <multipath_behind_prob> tag",
                )


if __name__ == "__main__":
    unittest.main()
