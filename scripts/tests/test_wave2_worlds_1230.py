#!/usr/bin/env python3
"""Comprehensive verification tests for Wave-2 realism worlds and libraries (2026-12-30).

Validates:
  - scripts/generators/ceiling_blobs_lib.py (100% backward compatibility + glare panels + exclude_zones + dead zones)
  - scripts/generators/floor_surface_lib.py (primitive <box> ramps, cross-slopes, beveled expansion seams)
  - scripts/generators/wave2_realism_worlds_1230_gen.py
  - worlds/human_interaction/smart_cart_1230_glass_corridor.{sdf,_route.json}
  - worlds/warehouse/floor_slope_and_seams_1230.{sdf,_meta.json}
  - worlds/human_interaction/smart_cart_1230_glare_and_doorway_light.{sdf,_route.json}
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
REPO_ROOT = SCRIPTS_ROOT.parent
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
CHECKS_DIR = SCRIPTS_ROOT / "checks"
WORLDS_DIR = REPO_ROOT / "worlds"
MODELS_DIR = REPO_ROOT / "models"

for _p in (str(GENERATORS_DIR), str(CHECKS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import ceiling_blobs_lib as cbl  # noqa: E402
import check_world_primitives  # noqa: E402
import floor_surface_lib as fsl  # noqa: E402
import generate_world_map as gwm  # noqa: E402
import wave2_realism_worlds_1230_gen as gen  # noqa: E402

FILE_MODEL_URI_RE = re.compile(r"file:///opt/gazebo_sim/models/([^<\s\"']+)")
LOW_REMISSION_TOKENS = ("dark", "black", "rubber", "tire", "mat")
LIFTER_LOW_REMISSION_TOKENS = ("dark", "black", "rubber", "mat")


def _invert_rigid_4x4(m: list[float]) -> list[list[float]]:
    r = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]]
    t = [m[3], m[7], m[11]]
    rt = [[r[j][i] for j in range(3)] for i in range(3)]
    it = [-(rt[i][0] * t[0] + rt[i][1] * t[1] + rt[i][2] * t[2]) for i in range(3)]
    return [
        [rt[0][0], rt[0][1], rt[0][2], it[0]],
        [rt[1][0], rt[1][1], rt[1][2], it[1]],
        [rt[2][0], rt[2][1], rt[2][2], it[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _project_point_camera0(
    world_pt: tuple[float, float, float],
    robot_pose: tuple[float, float, float],
    c_T_b: list[list[float]],
    lens: dict,
) -> tuple[float, float, float] | None:
    rx, ry, yaw = robot_pose
    dx, dy, dz = world_pt[0] - rx, world_pt[1] - ry, world_pt[2]
    cy, sy = math.cos(yaw), math.sin(yaw)
    bx = cy * dx + sy * dy
    by = -sy * dx + cy * dy
    bz = dz
    xc = c_T_b[0][0] * bx + c_T_b[0][1] * by + c_T_b[0][2] * bz + c_T_b[0][3]
    yc = c_T_b[1][0] * bx + c_T_b[1][1] * by + c_T_b[1][2] * bz + c_T_b[1][3]
    zc = c_T_b[2][0] * bx + c_T_b[2][1] * by + c_T_b[2][2] * bz + c_T_b[2][3]
    if zc <= 0.1:
        return None
    xn, yn = xc / zc, yc / zc
    r2 = xn * xn + yn * yn
    k1, k2 = float(lens["dist"][0]), float(lens["dist"][1])
    radial = 1.0 + k1 * r2 + k2 * r2 * r2
    if radial <= 0.2:
        return None
    u = float(lens["fx"]) * xn * radial + float(lens["cx"])
    v = float(lens["fy"]) * yn * radial + float(lens["cy"])
    w, h = int(lens["width"]), int(lens["height"])
    if not (24.0 <= u <= w - 24.0 and 24.0 <= v <= h - 24.0):
        return None
    return (u, v, math.sqrt(xc * xc + yc * yc + zc * zc))


def _world_R_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[tuple[float, float, float], ...]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _transform_pt(
    t: tuple[float, float, float],
    rot: tuple[tuple[float, float, float], ...],
    p: tuple[float, float, float],
) -> tuple[float, float, float]:
    return (
        t[0] + rot[0][0] * p[0] + rot[0][1] * p[1] + rot[0][2] * p[2],
        t[1] + rot[1][0] * p[0] + rot[1][1] * p[1] + rot[1][2] * p[2],
        t[2] + rot[2][0] * p[0] + rot[2][1] * p[1] + rot[2][2] * p[2],
    )


def _parse_pose6(elem: ET.Element | None) -> tuple[float, float, float, float, float, float]:
    if elem is None:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    txt = (elem.findtext("./pose") or "").strip()
    if not txt:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    vals = [float(v) for v in txt.split()]
    return (vals[0], vals[1], vals[2], vals[3], vals[4], vals[5])


def _is_floor_collision_name_py(scoped: str) -> bool:
    """Exact Python mirror of ContactMonitorCore::isFloorCollisionName."""
    low = scoped.lower()
    if "ground_plane" in low:
        return True
    for seg in re.split(r"::|/", low):
        if seg in ("ground", "floor", "floor_plane"):
            return True
        if len(seg) > 5 and seg.startswith("floor") and (seg[5] == "_" or seg[5].isdigit()):
            return True
    return False


def _corridor_aisle_clearance_y(
    world_root: ET.Element,
    x_samples: list[float],
    *,
    y_limit_m: float = 5.0,
    z_band: tuple[float, float] = (0.05, 0.60),
) -> tuple[float, float]:
    """Compute minimum clear aisle width `[y_south_max, y_north_min]` across `x_samples` from static collisions."""
    # Gather axis-aligned bounds of static non-floor, non-ceiling collisions intersecting z_band.
    obs_boxes: list[tuple[float, float, float, float]] = []
    for mod in world_root.findall(".//world/model"):
        mname = mod.attrib.get("name", "")
        if (mod.findtext("./static") or "").strip().lower() != "true":
            continue
        if _is_floor_collision_name_py(mname) or mname in ("warehouse_ceiling", "warehouse_ceiling_blobs"):
            continue
        mx, my, mz, _, _, _ = _parse_pose6(mod)
        for link in mod.findall("./link"):
            lx, ly, lz, _, _, _ = _parse_pose6(link)
            for col in link.findall("./collision"):
                cx, cy, cz, _, _, yaw = _parse_pose6(col)
                wx, wy, wz = mx + lx + cx, my + ly + cy, mz + lz + cz
                box = col.find("./geometry/box/size")
                cyl = col.find("./geometry/cylinder")
                if box is not None and box.text:
                    sx, sy, sz = (float(v) for v in box.text.split())
                    if wz + 0.5 * sz < z_band[0] or wz - 0.5 * sz > z_band[1]:
                        continue
                    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
                    hx = 0.5 * (sx * c + sy * s)
                    hy = 0.5 * (sx * s + sy * c)
                    obs_boxes.append((wx - hx, wx + hx, wy - hy, wy + hy))
                elif cyl is not None:
                    r = float(cyl.findtext("./radius") or "0")
                    length = float(cyl.findtext("./length") or "0")
                    if wz + 0.5 * length < z_band[0] or wz - 0.5 * length > z_band[1]:
                        continue
                    obs_boxes.append((wx - r, wx + r, wy - r, wy + r))

    min_width = float("inf")
    worst_x = x_samples[0]
    for xs in x_samples:
        north_y = y_limit_m
        south_y = -y_limit_m
        for x0, x1, y0, y1 in obs_boxes:
            if not (x0 <= xs <= x1):
                continue
            if y0 >= 0.0:
                north_y = min(north_y, y0)
            elif y1 <= 0.0:
                south_y = max(south_y, y1)
            else:
                return 0.0, xs
        width = north_y - south_y
        if width < min_width:
            min_width = width
            worst_x = xs
    return min_width, worst_x


class Wave2RealismWorlds1230Tests(unittest.TestCase):
    GLASS_SDF = WORLDS_DIR / "human_interaction" / "smart_cart_1230_glass_corridor.sdf"
    GLASS_ROUTE = WORLDS_DIR / "human_interaction" / "smart_cart_1230_glass_corridor_route.json"
    SLOPE_SDF = WORLDS_DIR / "warehouse" / "floor_slope_and_seams_1230.sdf"
    SLOPE_META = WORLDS_DIR / "warehouse" / "floor_slope_and_seams_1230_meta.json"
    GLARE_SDF = WORLDS_DIR / "human_interaction" / "smart_cart_1230_glare_and_doorway_light.sdf"
    GLARE_ROUTE = WORLDS_DIR / "human_interaction" / "smart_cart_1230_glare_and_doorway_light_route.json"

    def _load_camera0_calib(self) -> tuple[dict, list[list[float]]]:
        matches = sorted((REPO_ROOT / "adapters").glob("*/config/smart_cart/camera0_calibration.json"))
        self.assertTrue(matches, "missing camera0_calibration.json under adapters/")
        calib = json.loads(matches[0].read_text(encoding="utf-8"))
        return calib["lens"], _invert_rigid_4x4(calib["mount"]["b_T_c"])

    def test_ceiling_blobs_lib_backward_compatibility_glare_panels_and_dead_zones(self) -> None:
        # 1. Existing default call with exclude_zones omitted must stay 100% deterministic and identical
        #    to pre-Wave-2 worker_follow.sdf ceiling blob coordinates.
        wf_blobs = [(round(x, 4), round(y, 4), round(z, 4)) for x, y, z, _ in gwm.extract_ceiling_blobs_from_world(
            str(WORLDS_DIR / "human_interaction" / "worker_follow.sdf")
        )]
        regen_wf = cbl.generate_sparse_ceiling_blobs(
            -3.0, 23.0, -7.0, 7.0, 3.85,
            seed=20261214,
            min_dist_m=0.95,
            margin_m=0.75,
            exclude_boxes=((6.2, 13.8, -0.8, 1.8),),
        )
        self.assertEqual(regen_wf, wf_blobs, "default generate_sparse_ceiling_blobs diverged from checked-in world")
        # Overlapping exclude_zones must compute exact union area without crashing or emitting inside zones.
        overlap_blobs = cbl.generate_sparse_ceiling_blobs(
            0.0, 10.0, -3.0, 3.0, 3.85,
            seed=42, min_dist_m=0.90, margin_m=0.30,
            exclude_boxes=((2.0, 5.0, -2.0, 2.0),),
            exclude_zones=((3.0, 6.0, -2.0, 2.0), (2.5, 5.5, -1.5, 1.5)),
        )
        self.assertGreaterEqual(len(overlap_blobs), 4)
        for bx, by, _ in overlap_blobs:
            self.assertFalse(2.0 <= bx <= 6.0 and -2.0 <= by <= 2.0)

        # 2. Glare panel XML & exclusion zones guarantee zero collisions and zero blob/panel overlaps.
        panels = [
            cbl.CeilingGlarePanel(2.0, 0.0, 1.20, 0.30, name="panel_a"),
            (6.0, 0.5, 1.20, 0.60, 0.35),
            (10.0, -0.4),
        ]
        ex_boxes = cbl.glare_panel_exclude_boxes(panels, clearance_m=0.25)
        self.assertEqual(len(ex_boxes), 3)
        blobs = cbl.generate_sparse_ceiling_blobs(
            -2.0, 14.0, -3.0, 3.0, 3.85, seed=991, min_dist_m=0.90, margin_m=0.40,
            exclude_zones=ex_boxes,
        )
        self.assertGreaterEqual(len(blobs), 12)
        for bx, by, _ in blobs:
            for x0, x1, y0, y1 in ex_boxes:
                self.assertFalse(x0 <= bx <= x1 and y0 <= by <= y1, f"blob {(bx, by)} overlaps glare panel box {(x0, x1, y0, y1)}")

        xml_str = cbl.render_ceiling_glare_panels_xml(panels, ceiling_z=3.85)
        mod = ET.fromstring(xml_str)
        self.assertEqual(mod.attrib.get("name"), "warehouse_ceiling_glare_panels")
        self.assertEqual(mod.findall(".//collision"), [], "glare panels must be visual-only (0 collisions)")
        diffusers = [v for v in mod.findall(".//visual") if v.attrib.get("name", "").endswith("_diffuser")]
        self.assertEqual(len(diffusers), 3)
        for vis in mod.findall(".//visual"):
            self.assertEqual((vis.findtext("./cast_shadows") or "").strip().lower(), "false")
        for vis in diffusers:
            em = [float(v) for v in (vis.findtext("./material/emissive") or "").split()[:3]]
            self.assertTrue(all(c >= 0.90 for c in em), f"expected bright white emissive, got {em}")

        # 3. Controlled sparse-marker dead-zone thinning.
        dz_box = (3.0, 9.0, -2.5, 2.5)
        thinned_0 = cbl.apply_sparse_marker_dead_zone(blobs, dz_box, max_markers_in_zone=0, seed=7)
        self.assertEqual(sum(1 for x, y, _ in thinned_0 if 3.0 <= x <= 9.0 and -2.5 <= y <= 2.5), 0)
        thinned_2 = cbl.apply_sparse_marker_dead_zone(blobs, dz_box, max_markers_in_zone=2, seed=7)
        self.assertLessEqual(sum(1 for x, y, _ in thinned_2 if 3.0 <= x <= 9.0 and -2.5 <= y <= 2.5), 2)

    def test_all_three_worlds_match_generator_and_pass_primitive_check(self) -> None:
        expected_pairs = [
            (self.GLASS_SDF, self.GLASS_ROUTE, gen.build_glass_corridor_world),
            (self.SLOPE_SDF, self.SLOPE_META, gen.build_floor_slope_and_seams_world),
            (self.GLARE_SDF, self.GLARE_ROUTE, gen.build_glare_and_doorway_light_world),
        ]
        for sdf_path, json_path, builder in expected_pairs:
            with self.subTest(world=sdf_path.name):
                self.assertTrue(sdf_path.is_file(), f"missing {sdf_path}")
                self.assertTrue(json_path.is_file(), f"missing {json_path}")
                exp_sdf, exp_meta = builder()
                raw_sdf = sdf_path.read_text(encoding="utf-8")
                self.assertEqual(raw_sdf, exp_sdf, f"{sdf_path.name} out of sync with generator")
                self.assertEqual(json.loads(json_path.read_text(encoding="utf-8")), exp_meta)

                col_count, violations = check_world_primitives.inspect_sdf_collisions(str(sdf_path))
                self.assertEqual(violations, [], f"primitive check failed: {violations}")
                self.assertGreaterEqual(col_count, 30)

                root = ET.fromstring(raw_sdf)
                self.assertEqual(root.findall(".//mesh"), [], f"{sdf_path.name} must contain zero <mesh> tags")
                for forbidden in ("http://", "https://", "fuel.gazebosim.org", "model://"):
                    self.assertNotIn(forbidden, raw_sdf)
                for rel in sorted(set(FILE_MODEL_URI_RE.findall(raw_sdf))):
                    asset = (MODELS_DIR / rel).resolve()
                    asset.relative_to(MODELS_DIR.resolve())
                    self.assertTrue(asset.is_file() and asset.stat().st_size > 0, f"missing offline asset {asset}")

    def test_glass_corridor_translucent_visual_only_mullions_low_remission_and_clearance(self) -> None:
        root = ET.parse(self.GLASS_SDF).getroot()
        route = json.loads(self.GLASS_ROUTE.read_text(encoding="utf-8"))
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}

        # 1. Translucent glass panes have solid `glass_pane` physics collisions (blocks robot & triggers
        #    ContactMonitor, while SweptLidar & generate_world_map skip them!) and alpha in [0.25, 0.35].
        glass_mod = models["glass_partitions_and_doors"]
        glass_cols = glass_mod.findall(".//collision")
        self.assertEqual(len(glass_cols), 8, "all 8 glass panes must have solid physics collisions")
        for col in glass_cols:
            cname = col.attrib.get("name", "")
            self.assertIn("glass_pane", cname.lower(), f"glass collision must carry glass_pane token: {cname}")
        glass_panes = [v for v in glass_mod.findall(".//visual") if "glass_pane_" in v.attrib.get("name", "")]
        self.assertEqual(len(glass_panes), 8)
        for pane in glass_panes:
            diff = [float(v) for v in (pane.findtext("./material/diffuse") or "").split()]
            self.assertEqual(len(diff), 4)
            self.assertGreaterEqual(diff[3], 0.25)
            self.assertLessEqual(diff[3], 0.35)
            self.assertEqual((pane.findtext("./cast_shadows") or "").strip().lower(), "false")

        # Verify generate_world_map 2D LiDAR slice excludes glass_pane colliders (glass span midpoint
        # between north mullions at x in [4.5, 5.5], y=2.0 has ZERO map points, while mullions & room behind do).
        with tempfile.TemporaryDirectory() as td:
            out_2d = Path(td) / "glass_2d.pcd"
            n2d = gwm.generate_map_pcd_from_world(str(self.GLASS_SDF), str(out_2d), slice_z_m=0.120, step_m=0.05)
            self.assertGreater(n2d, 500)
            pts_2d: list[tuple[float, float]] = []
            in_data = False
            for line in out_2d.read_text(encoding="ascii").splitlines():
                if in_data and line.strip():
                    parts = line.split()
                    pts_2d.append((float(parts[0]), float(parts[1])))
                elif line.strip().startswith("DATA "):
                    in_data = True
        glass_mid_hits = [p for p in pts_2d if 4.30 <= p[0] <= 5.70 and abs(p[1] - 2.00) <= 0.08]
        self.assertEqual(glass_mid_hits, [], f"2D LiDAR map must pass through glass_pane: {glass_mid_hits[:5]}")
        mullion_hits = [p for p in pts_2d if abs(p[0] - 6.00) <= 0.08 and abs(p[1] - 2.00) <= 0.08]
        self.assertGreater(len(mullion_hits), 0, "solid metal mullions MUST remain visible in 2D LiDAR map")

        # 2. Metal frames/mullions have solid 0.06..0.10 m box collisions at documented X stations.
        mullion_mod = models["glass_metal_mullions"]
        mullion_cols = [
            c for c in mullion_mod.findall(".//collision")
            if "mullion" in c.attrib.get("name", "") or "jamb" in c.attrib.get("name", "")
        ]
        self.assertEqual(len(mullion_cols), 9)
        for col in mullion_cols:
            sx, sy, _ = (float(v) for v in (col.findtext("./geometry/box/size") or "").split())
            self.assertGreaterEqual(sx, 0.06)
            self.assertLessEqual(sx, 0.10)
            self.assertGreaterEqual(sy, 0.06)
            self.assertLessEqual(sy, 0.10)

        # 3. Physical interior/lobby geometry behind glass has solid collisions at LiDAR height.
        for room_name in ("north_office_behind_glass", "south_lobby_behind_glass"):
            self.assertGreaterEqual(len(models[room_name].findall(".//collision")), 5, room_name)

        # 4. Dark/shiny low-remission wall panels & cabinets match SweptLidarRaycaster's low_remission_pattern.
        low_rem_mod = models["dark_low_remission_panels_and_cabinets"]
        low_cols = low_rem_mod.findall(".//collision")
        self.assertGreaterEqual(len(low_cols), 8)
        for col in low_cols:
            full_name = f"{low_rem_mod.attrib['name']}/{col.attrib['name']}".lower()
            self.assertTrue(
                any(tok in full_name for tok in LOW_REMISSION_TOKENS),
                f"low-remission collider '{full_name}' misses SweptLidarRaycaster pattern",
            )
            self.assertTrue(
                any(tok in full_name for tok in LIFTER_LOW_REMISSION_TOKENS),
                f"low-remission collider '{full_name}' misses Lifter pattern",
            )

        # 5. Clear aisle width >= 3.0 m (>= 2.5 m required) across full robot/worker travel corridor.
        xs = [0.0 + 0.25 * k for k in range(int(20.5 / 0.25) + 1)]
        min_w, worst_x = _corridor_aisle_clearance_y(root, xs)
        self.assertGreaterEqual(min_w, 3.0, f"corridor aisle width {min_w:.2f} m < 3.0 m at x={worst_x:.2f}")
        self.assertGreaterEqual(min_w, 2.5)

        # 6. Worker route & ceiling blobs valid.
        plugin = models["tracked_worker"].find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        self.assertIsNotNone(plugin)
        assert plugin is not None
        self.assertAlmostEqual(float(plugin.findtext("./speed_mps") or "0"), 1.20, places=2)
        blobs = gwm.extract_ceiling_blobs_from_world(str(self.GLASS_SDF))
        self.assertEqual(len(blobs), route["ceiling_blobs"])
        lens, c_T_b = self._load_camera0_calib()
        for rx in (0.0, 4.0, 8.0, 12.0, 16.0, 18.0):
            vis = [p for bx, by, bz, _ in blobs if (p := _project_point_camera0((bx, by, bz), (rx, 0.0, 0.0), c_T_b, lens)) is not None]
            self.assertGreaterEqual(len(vis), 4, f"glass corridor pose x={rx} sees only {len(vis)} ceiling blobs")

    def test_floor_slope_and_seams_continuity_angles_seams_and_spawns(self) -> None:
        root = ET.parse(self.SLOPE_SDF).getroot()
        meta = json.loads(self.SLOPE_META.read_text(encoding="utf-8"))
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}

        # 1. Floor models & collisions follow ContactMonitorCore::isFloorCollisionName.
        for floor_mod_name in ("floor_slope_slabs", "floor_expansion_seams"):
            self.assertIn(floor_mod_name, models)
            for col in models[floor_mod_name].findall(".//collision"):
                scoped = f"{floor_mod_name}::link::{col.attrib['name']}"
                self.assertTrue(_is_floor_collision_name_py(scoped), f"{scoped} not recognized as floor")

        # 2. Parse all <box> floor slabs from SDF XML and verify exact slope angles & analytical continuity.
        parsed_slabs: list[fsl.FloorSlabSpec] = []
        slab_mod = models["floor_slope_slabs"]
        found_ramp_up = False
        found_ramp_down = False
        found_cross_steady = False
        for col in slab_mod.findall(".//collision"):
            cname = col.attrib["name"]
            cx, cy, cz, roll, pitch, yaw = _parse_pose6(col)
            sx, sy, sz = (float(v) for v in (col.findtext("./geometry/box/size") or "").split())
            rot = _world_R_from_rpy(roll, pitch, yaw)
            top_corners = [
                _transform_pt((cx, cy, cz), rot, (sx_s * 0.5 * sx, sy_s * 0.5 * sy, 0.5 * sz))
                for sx_s in (-1.0, 1.0)
                for sy_s in (-1.0, 1.0)
            ]
            x_min = min(p[0] for p in top_corners)
            x_max = max(p[0] for p in top_corners)
            y_min = min(p[1] for p in top_corners)
            y_max = max(p[1] for p in top_corners)
            parsed_slabs.append(
                fsl.FloorSlabSpec(
                    name=cname,
                    world_cx_m=cx, world_cy_m=cy, world_cz_m=cz,
                    roll_rad=roll, pitch_rad=pitch, yaw_rad=yaw,
                    size_x_m=sx, size_y_m=sy, size_z_m=sz,
                    x_min_m=x_min, x_max_m=x_max, y_min_m=y_min, y_max_m=y_max,
                )
            )
            if "ramp_up" in cname:
                found_ramp_up = True
                deg = math.degrees(-pitch)
                self.assertGreaterEqual(deg, 0.3)
                self.assertLessEqual(deg, 1.0)
                self.assertAlmostEqual(deg, 0.50, places=3)
            elif "ramp_down" in cname:
                found_ramp_down = True
                deg = math.degrees(pitch)
                self.assertGreaterEqual(deg, 0.3)
                self.assertLessEqual(deg, 1.0)
                self.assertAlmostEqual(deg, 0.50, places=3)
            elif "cross_slope_0p8deg" in cname:
                found_cross_steady = True
                deg = math.degrees(roll)
                self.assertGreaterEqual(deg, 0.3)
                self.assertLessEqual(deg, 1.0)
                self.assertAlmostEqual(deg, 0.80, places=3)

        self.assertTrue(found_ramp_up and found_ramp_down and found_cross_steady)

        # 3. Verify snag-free vertical continuity (< 1.0 mm, strictly <= 2.0 mm) across ALL slab boundaries
        #    at 11 lateral stations spanning the full 5.0 m slab width, plus 0 <= z < 0.120 m everywhere!
        boundaries = sorted({round(s.x_min_m, 6) for s in parsed_slabs} | {round(s.x_max_m, 6) for s in parsed_slabs})
        y_stations = [-6.95 + k * (4.90 / 10.0) for k in range(11)]
        worst_step_m = 0.0
        min_z_m = float("inf")
        max_z_m = -float("inf")
        for yb in y_stations:
            for bx in boundaries:
                zl, _ = fsl.evaluate_floor_height_and_normal(parsed_slabs, bx - 1e-4, yb, eps_m=1e-7)
                zr, _ = fsl.evaluate_floor_height_and_normal(parsed_slabs, bx + 1e-4, yb, eps_m=1e-7)
                step_m = abs(zr - zl)
                if step_m > worst_step_m:
                    worst_step_m = step_m
                min_z_m = min(min_z_m, zl, zr)
                max_z_m = max(max_z_m, zl, zr)
        self.assertLess(worst_step_m, 0.0010, f"floor slab join step {worst_step_m * 1000:.3f} mm >= 1.0 mm")
        self.assertLessEqual(worst_step_m, 0.0020)
        self.assertGreaterEqual(min_z_m, 0.0, "sloped slab dipped below ground_plane z=0")
        self.assertLess(max_z_m, 0.120, f"max floor height {max_z_m:.4f} m >= 0.120 m 2D LiDAR slice")

        # 4. Verify 3 beveled expansion-joint seams (height 3..6 mm, width 4..8 cm, distinct friction, flush edges).
        seam_mod = models["floor_expansion_seams"]
        seam_links = seam_mod.findall("./link")
        self.assertEqual(len(seam_links), 3)
        deck_z = meta["floor_sections"]["flat_upper_deck"]["z_top_m"]
        for slink, smeta in zip(seam_links, meta["expansion_seams"]):
            lx, ly, lz, _, _, _ = _parse_pose6(slink)
            self.assertAlmostEqual(lz, deck_z, places=5)
            cols = {c.attrib["name"]: c for c in slink.findall("./collision")}
            self.assertEqual(len(cols), 3, "each beveled seam must have west bevel + crown + east bevel")
            crown_col = next(c for n, c in cols.items() if n.endswith("_crown_col"))
            _, _, ccz, _, _, _ = _parse_pose6(crown_col)
            _, _, csz = (float(v) for v in (crown_col.findtext("./geometry/box/size") or "").split())
            crown_height_m = ccz + 0.5 * csz
            self.assertGreaterEqual(crown_height_m, 0.003)
            self.assertLessEqual(crown_height_m, 0.006)
            self.assertAlmostEqual(crown_height_m, smeta["height_m"], places=5)
            mu = float(crown_col.findtext("./surface/friction/ode/mu") or "0")
            self.assertLess(mu, 0.90, "metal expansion seam must have distinct lower friction than concrete")
            # Verify west and east bevels touch z_local = 0.000 (outer) and crown_height_m (inner) flush!
            for tag, outer_s in (("_bevel_w_col", -1.0), ("_bevel_e_col", +1.0)):
                bcol = next(c for n, c in cols.items() if n.endswith(tag))
                bcx, bcy, bcz, broll, bpitch, byaw = _parse_pose6(bcol)
                bsx, _, bsz = (float(v) for v in (bcol.findtext("./geometry/box/size") or "").split())
                brot = _world_R_from_rpy(broll, bpitch, byaw)
                outer_pt = _transform_pt((bcx, bcy, bcz), brot, (outer_s * 0.5 * bsx, 0.0, 0.5 * bsz))
                inner_pt = _transform_pt((bcx, bcy, bcz), brot, (-outer_s * 0.5 * bsx, 0.0, 0.5 * bsz))
                self.assertAlmostEqual(outer_pt[2], 0.0, places=5, msg=f"{slink.attrib['name']} {tag} outer lip not flush")
                self.assertAlmostEqual(inner_pt[2], crown_height_m, places=5, msg=f"{slink.attrib['name']} {tag} inner lip not flush")

        # 5. Verify all documented spawn poses sit accurately on their exact floor height.
        all_spawns = [("spawn", meta["spawn"])] + list(meta["robot_spawns"].items())
        for label, sp in all_spawns:
            fz, _ = fsl.evaluate_floor_height_and_normal(parsed_slabs, sp["x"], sp["y"])
            self.assertAlmostEqual(sp["floor_z_m"], fz, places=5, msg=f"{label} floor_z_m mismatch")
            self.assertAlmostEqual(sp["z"], fz + 0.02, places=4, msg=f"{label} spawn z not 2 cm above floor")

    def test_glare_and_doorway_world_glare_dead_zone_sunlit_lighting_and_route(self) -> None:
        root = ET.parse(self.GLARE_SDF).getroot()
        route = json.loads(self.GLARE_ROUTE.read_text(encoding="utf-8"))
        world = root.find("./world")
        assert world is not None
        models = {m.attrib["name"]: m for m in world.findall("./model")}

        # 1. Overhead ceiling glare panels present, visual-only (0 collisions), disjoint from all blobs.
        glare_mod = models["warehouse_ceiling_glare_panels"]
        self.assertEqual(glare_mod.findall(".//collision"), [])
        diffusers = [v for v in glare_mod.findall(".//visual") if v.attrib.get("name", "").endswith("_diffuser")]
        self.assertEqual(len(diffusers), len(route["glare_panels"]))
        self.assertGreaterEqual(len(diffusers), 5)

        blobs = gwm.extract_ceiling_blobs_from_world(str(self.GLARE_SDF))
        self.assertEqual(len(blobs), route["ceiling_blobs"])
        for bx, by, _, _ in blobs:
            for gp in route["glare_panels"]:
                x0, x1, y0, y1 = gp["exclude_box_m"]
                self.assertFalse(
                    x0 <= bx <= x1 and y0 <= by <= y1,
                    f"ceiling blob {(bx, by)} overlaps glare panel {gp['name']} exclude box",
                )

        # 2. Exact camera_0 Brown-Conrady projection proves:
        #    - Start lock zone [0..4.5 m]: >= 4 blobs visible.
        #    - Sparse-marker dead zone [7.0..12.5 m] (5.5 m): strictly < 3 blobs visible AND glare panel >= 1000 px^2 in FOV!
        #    - Recovery zone [14.5..21.0 m]: >= 4 blobs visible.
        lens, c_T_b = self._load_camera0_calib()
        fx = float(lens["fx"])
        dz_x0, dz_x1 = route["sparse_marker_dead_zone"]["robot_aisle_x_range_m"]
        self.assertGreaterEqual(dz_x1 - dz_x0, 4.0)

        for rx in (0.0, 1.0, 2.0, 3.0, 4.0, 4.5):
            vis = [p for bx, by, bz, _ in blobs if (p := _project_point_camera0((bx, by, bz), (rx, 0.0, 0.0), c_T_b, lens)) is not None]
            self.assertGreaterEqual(len(vis), 4, f"start zone x={rx} sees only {len(vis)} blobs")

        steps = int(round((dz_x1 - dz_x0) / 0.25)) + 1
        for k in range(steps):
            rx = dz_x0 + 0.25 * k
            vis_blobs = [p for bx, by, bz, _ in blobs if (p := _project_point_camera0((bx, by, bz), (rx, 0.0, 0.0), c_T_b, lens)) is not None]
            self.assertLess(len(vis_blobs), 3, f"dead zone x={rx:.2f} sees {len(vis_blobs)} blobs (must be < 3)")
            # At least one glare troffer is visible in camera_0 FOV with large bloom area (>= 1,000 px^2 half-scale)
            max_panel_half_area_px2 = 0.0
            for gp in route["glare_panels"]:
                proj = _project_point_camera0((gp["cx_m"], gp["cy_m"], gp["ceiling_z_m"]), (rx, 0.0, 0.0), c_T_b, lens)
                if proj is not None:
                    rng = proj[2]
                    sin_elev = max(0.1, (gp["ceiling_z_m"] - 0.17) / rng)
                    full_area = (gp["length_x_m"] * fx / rng) * (gp["width_y_m"] * fx / rng) * sin_elev
                    half_area = 0.25 * full_area
                    max_panel_half_area_px2 = max(max_panel_half_area_px2, half_area)
            self.assertGreaterEqual(
                max_panel_half_area_px2,
                1000.0,
                f"dead zone x={rx:.2f} has no large glare panel in camera_0 FOV (max={max_panel_half_area_px2:.0f} px^2)",
            )

        for rx in (14.5, 16.0, 17.5, 19.0, 20.5):
            vis = [p for bx, by, bz, _ in blobs if (p := _project_point_camera0((bx, by, bz), (rx, 0.0, 0.0), c_T_b, lens)) is not None]
            self.assertGreaterEqual(len(vis), 4, f"recovery zone x={rx} sees only {len(vis)} blobs")

        # 3. Sunlit doorway/window contrast lighting & backdrop present.
        amb = [float(v) for v in (world.findtext("./scene/ambient") or "").split()[:3]]
        self.assertTrue(all(0.25 <= c <= 0.35 for c in amb), f"expected dim indoor ambient in [0.25, 0.35], got {amb}")
        lights = {lt.attrib["name"]: lt for lt in world.findall("./light")}
        for req_light in ("sun", "sunlit_doorway_spot", "sunlit_doorway_glare_pt", "sunlit_window_glare_pt"):
            self.assertIn(req_light, lights)
        sun_diff = [float(v) for v in (lights["sun"].findtext("./diffuse") or "").split()[:3]]
        self.assertGreaterEqual(max(sun_diff), 0.90)
        self.assertEqual(lights["sunlit_doorway_spot"].attrib.get("type"), "spot")
        self.assertIn("sunlit_doorway_and_window_visuals", models)
        self.assertEqual(models["sunlit_doorway_and_window_visuals"].findall(".//collision"), [])

        # 4. Floor expansion seams & clear corridor aisle >= 3.0 m & valid worker route.
        self.assertIn("floor_expansion_seams", models)
        self.assertEqual(len(models["floor_expansion_seams"].findall("./link")), 3)
        xs = [0.0 + 0.25 * k for k in range(int(23.5 / 0.25) + 1)]
        min_w, worst_x = _corridor_aisle_clearance_y(root, xs)
        self.assertGreaterEqual(min_w, 3.0, f"glare corridor width {min_w:.2f} m < 3.0 m at x={worst_x:.2f}")
        plugin = models["tracked_worker"].find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        self.assertIsNotNone(plugin)
        assert plugin is not None
        self.assertAlmostEqual(float(plugin.findtext("./speed_mps") or "0"), 1.20, places=2)


if __name__ == "__main__":
    unittest.main()
