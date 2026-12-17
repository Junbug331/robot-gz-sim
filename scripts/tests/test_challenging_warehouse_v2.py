#!/usr/bin/env python3
"""Unit, geometry, and static-PCD verification tests for challenging warehouse v2.

Validates:
- worlds/warehouse/warehouse_challenging_dynamic.sdf
- worlds/warehouse/warehouse_challenging_dynamic.pcd
- scripts/generators/generate_challenging_warehouse_v2.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
REPO_ROOT = SCRIPTS_ROOT.parent
CHECKS_DIR = SCRIPTS_ROOT / "checks"
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
WORLDS_WH_DIR = REPO_ROOT / "worlds" / "warehouse"
MODELS_DIR = REPO_ROOT / "models"

for _p in (str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import generate_challenging_warehouse_v2 as gen  # noqa: E402
import generate_world_map as gwm  # noqa: E402

FILE_MODEL_URI_RE = re.compile(r"file:///opt/gazebo_sim/models/([^<\s\"']+)")


def _world_R_local_from_rpy(
    roll_rad: float, pitch_rad: float, yaw_rad: float
) -> tuple[tuple[float, float, float], ...]:
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _transform_local_pt_to_world(
    world_t_box_m: tuple[float, float, float],
    world_R_box: tuple[tuple[float, float, float], ...],
    local_pt_m: tuple[float, float, float],
) -> tuple[float, float, float]:
    return (
        world_t_box_m[0]
        + world_R_box[0][0] * local_pt_m[0]
        + world_R_box[0][1] * local_pt_m[1]
        + world_R_box[0][2] * local_pt_m[2],
        world_t_box_m[1]
        + world_R_box[1][0] * local_pt_m[0]
        + world_R_box[1][1] * local_pt_m[1]
        + world_R_box[1][2] * local_pt_m[2],
        world_t_box_m[2]
        + world_R_box[2][0] * local_pt_m[0]
        + world_R_box[2][1] * local_pt_m[1]
        + world_R_box[2][2] * local_pt_m[2],
    )


def _parse_ascii_pcd_2d(pcd_path: Path) -> tuple[dict[str, str], list[tuple[float, float]]]:
    raw = pcd_path.read_text(encoding="ascii")
    lines = raw.splitlines()
    header: dict[str, str] = {}
    data_idx = -1
    for idx, line in enumerate(lines):
        if line.startswith("#") or not line.strip():
            continue
        toks = line.split(None, 1)
        header[toks[0]] = toks[1] if len(toks) > 1 else ""
        if toks[0] == "DATA":
            data_idx = idx + 1
            break
    if data_idx < 0:
        raise ValueError(f"missing DATA header in {pcd_path}")
    world_pts_2d: list[tuple[float, float]] = []
    for line in lines[data_idx:]:
        toks = line.split()
        if len(toks) >= 2:
            world_pts_2d.append((float(toks[0]), float(toks[1])))
    return header, world_pts_2d


def _point_near_aabb(world_pt_x_m: float, world_pt_y_m: float, box: gen.WorldAabb2D, tol_m: float) -> bool:
    return (
        (box.x_min_m - tol_m) <= world_pt_x_m <= (box.x_max_m + tol_m)
        and (box.y_min_m - tol_m) <= world_pt_y_m <= (box.y_max_m + tol_m)
    )


class ChallengingWarehouseV2Tests(unittest.TestCase):
    SDF_PATH = WORLDS_WH_DIR / "warehouse_challenging_dynamic.sdf"
    PCD_PATH = WORLDS_WH_DIR / "warehouse_challenging_dynamic.pcd"

    def test_sdf_matches_generator_and_contains_valid_metadata_and_plugins(self) -> None:
        self.assertTrue(self.SDF_PATH.is_file(), f"missing {self.SDF_PATH}")
        raw = self.SDF_PATH.read_text(encoding="utf-8")
        self.assertEqual(raw, gen.render_challenging_warehouse_v2_sdf())

        # Verify embedded metadata JSON in SDF header comment matches build_world_metadata().
        self.assertIn(gen.METADATA_JSON_BEGIN, raw)
        self.assertIn(gen.METADATA_JSON_END, raw)
        json_block = raw.split(gen.METADATA_JSON_BEGIN, 1)[1].split(gen.METADATA_JSON_END, 1)[0].strip()
        embedded_meta = json.loads(json_block)
        self.assertEqual(embedded_meta, gen.build_world_metadata())
        for zone_key in ("dock_plate", "expansion_seams", "glossy_epoxy_patch", "ramp_pad_2deg"):
            self.assertIn(zone_key, embedded_meta["floor_realism_zones"])

        # Verify XML structure, physics, and required Gazebo plugins.
        root = ET.fromstring(raw)
        self.assertEqual(root.tag, "sdf")
        world = root.find("./world")
        self.assertIsNotNone(world)
        assert world is not None
        self.assertEqual(world.attrib.get("name"), "warehouse_challenging_dynamic")

        phys = world.find("./physics")
        self.assertIsNotNone(phys)
        assert phys is not None
        self.assertEqual(phys.attrib.get("type"), "dart")

        plugin_names = {p.attrib.get("name", "") for p in world.findall("./plugin")}
        for required in (
            "gz::sim::systems::Physics",
            "gz::sim::systems::UserCommands",
            "gz::sim::systems::SceneBroadcaster",
            "gz::sim::systems::Imu",
            "gz::sim::systems::Sensors",
            "gz::sim::systems::Contact",
            "gazebo_sim::ContactMonitorPlugin",
        ):
            self.assertIn(required, plugin_names, f"missing world plugin {required}")

    def test_primitive_collisions_offline_assets_and_spawn_clearances(self) -> None:
        count, violations = check_world_primitives.inspect_sdf_collisions(str(self.SDF_PATH))
        self.assertEqual(violations, [], f"primitive collision violations: {violations}")
        self.assertGreaterEqual(count, 60)

        raw = self.SDF_PATH.read_text(encoding="utf-8")
        for forbidden_uri in ("http://", "https://", "fuel.gazebosim.org", "model://"):
            self.assertNotIn(forbidden_uri, raw)

        uris = sorted(set(FILE_MODEL_URI_RE.findall(raw)))
        self.assertGreaterEqual(len(uris), 10)
        for rel in uris:
            asset = (MODELS_DIR / rel).resolve()
            asset.relative_to(MODELS_DIR.resolve())
            self.assertTrue(asset.is_file() and asset.stat().st_size > 0, f"missing local asset {asset}")

        # Verify robot spawn at (0, 0) has generous clearance from all static obstacles and dynamic starts.
        world_rx_m, world_ry_m, _, _ = gen.WORLD_T_ROBOT_SPAWN
        self.assertAlmostEqual(world_rx_m, 0.0, places=6)
        self.assertAlmostEqual(world_ry_m, 0.0, places=6)
        self.assertEqual(gen.check_challenging_warehouse_v2_clearances(margin_m=0.25), [])

        for obs in gen.list_static_obstacle_aabbs_2d():
            dx_m = max(obs.x_min_m - world_rx_m, 0.0, world_rx_m - obs.x_max_m)
            dy_m = max(obs.y_min_m - world_ry_m, 0.0, world_ry_m - obs.y_max_m)
            self.assertGreaterEqual(
                math.hypot(dx_m, dy_m),
                2.00,
                f"robot spawn (0, 0) too close to static obstacle {obs.name}",
            )

    def test_three_distinct_pedestrians_and_moving_forklift_and_pallet_jack(self) -> None:
        root = ET.parse(self.SDF_PATH).getroot()
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}

        for expected in (
            "rolltainer_0",
            "worker_blind_stepout",
            "worker_crossing_aisle",
            "worker_return_corridor",
            "moving_forklift_1",
            "motorized_pallet_jack_1",
        ):
            self.assertIn(expected, models, f"missing dynamic model {expected}")
            mod = models[expected]
            self.assertEqual((mod.findtext("./static") or "").strip().lower(), "false", expected)
            self.assertTrue(gwm.is_movable_or_excluded_model(mod, expected), expected)

        # Verify all 5 scripted movers use WalkingPersonPlugin with yield_enabled=true.
        for mover_name in (
            "worker_blind_stepout",
            "worker_crossing_aisle",
            "worker_return_corridor",
            "moving_forklift_1",
            "motorized_pallet_jack_1",
        ):
            plugin = models[mover_name].find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
            self.assertIsNotNone(plugin, f"{mover_name} missing WalkingPersonPlugin")
            assert plugin is not None
            self.assertEqual(plugin.attrib.get("filename"), "libWalkingPersonPlugin.so")
            self.assertEqual((plugin.findtext("./yield_enabled") or "").strip().lower(), "true")
            wps = [tuple(float(v) for v in (el.text or "").split()) for el in plugin.findall("./waypoint")]
            self.assertGreaterEqual(len(wps), 2, mover_name)
            # Start position stays safely away from robot start (0, 0).
            self.assertGreaterEqual(math.hypot(wps[0][0], wps[0][1]), 4.0, mover_name)

        # Behavior (a): blind rack-corner emergence with proximity trigger > initial hold safety & sudden stop pause.
        blind_plugin = models["worker_blind_stepout"].find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        assert blind_plugin is not None
        trigger_m = float(blind_plugin.findtext("./trigger_robot_within_m") or "0")
        blind_wps = [tuple(float(v) for v in (el.text or "").split()) for el in blind_plugin.findall("./waypoint")]
        init_dist_m = math.hypot(blind_wps[0][0], blind_wps[0][1])
        self.assertGreater(trigger_m, 3.0)
        self.assertGreater(init_dist_m, trigger_m, "blind-corner worker must hold at spawn until robot approaches")
        self.assertEqual((blind_plugin.findtext("./loop") or "").strip().lower(), "false")
        self.assertTrue(
            any(abs(wp[1]) <= 2.0 and wp[2] >= 2.5 for wp in blind_wps),
            "blind-corner worker must have a sudden stop & pause (>= 2.5 s) upon emerging into the spine",
        )

        # Behavior (b): cross-aisle walker who pauses mid-aisle and reverses direction.
        cross_plugin = models["worker_crossing_aisle"].find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        assert cross_plugin is not None
        cross_wps = [tuple(float(v) for v in (el.text or "").split()) for el in cross_plugin.findall("./waypoint")]
        has_mid_pause_and_reverse = False
        for idx in range(1, len(cross_wps) - 1):
            world_dy_in_m = cross_wps[idx][1] - cross_wps[idx - 1][1]
            world_dy_out_m = cross_wps[idx + 1][1] - cross_wps[idx][1]
            pause_s = cross_wps[idx][2]
            if abs(cross_wps[idx][1]) <= 0.30 and pause_s >= 2.0 and (world_dy_in_m * world_dy_out_m) < 0.0:
                has_mid_pause_and_reverse = True
                break
        self.assertTrue(
            has_mid_pause_and_reverse,
            f"worker_crossing_aisle must pause mid-aisle and reverse direction: {cross_wps}",
        )

        # Behavior (c): aisle-sharing walker along east main spine.
        share_plugin = models["worker_return_corridor"].find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        assert share_plugin is not None
        share_wps = [tuple(float(v) for v in (el.text or "").split()) for el in share_plugin.findall("./waypoint")]
        x_span_m = max(wp[0] for wp in share_wps) - min(wp[0] for wp in share_wps)
        self.assertGreaterEqual(x_span_m, 8.0)
        self.assertTrue(all(0.5 <= abs(wp[1]) <= 1.5 for wp in share_wps))

        # Verify all 3 human workers have 2D LiDAR-visible leg cylinders + torso collider + synced visuals.
        for wname in ("worker_blind_stepout", "worker_crossing_aisle", "worker_return_corridor"):
            links = {el.attrib["name"]: el for el in models[wname].findall("./link")}
            self.assertIn("torso", links)
            self.assertIsNotNone(links["torso"].find("./collision[@name='torso_col']"))
            self.assertGreater(len(models[wname].findall(".//visual")), 0)
            for leg_name in ("left_leg", "right_leg"):
                world_lp = [float(v) for v in (links[leg_name].findtext("./pose") or "").split()]
                col = links[leg_name].find("./collision")
                assert col is not None
                local_cp = [float(v) for v in (col.findtext("./pose") or "").split()]
                cyl = col.find("./geometry/cylinder")
                assert cyl is not None
                length_m = float(cyl.findtext("./length") or "0")
                z_min_m = world_lp[2] + local_cp[2] - 0.5 * length_m
                z_max_m = world_lp[2] + local_cp[2] + 0.5 * length_m
                self.assertLess(z_min_m, 0.12)
                self.assertGreater(z_max_m, 0.25)

        # Moving forklift patrols north wide logistics highway far from spawn.
        fork_plugin = models["moving_forklift_1"].find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        assert fork_plugin is not None
        fork_wps = [tuple(float(v) for v in (el.text or "").split()) for el in fork_plugin.findall("./waypoint")]
        self.assertGreaterEqual(max(wp[0] for wp in fork_wps) - min(wp[0] for wp in fork_wps), 15.0)
        self.assertGreaterEqual(math.hypot(fork_wps[0][0], fork_wps[0][1]), 15.0)

        # Moving pallet jack patrols south-east logistics loop far from spawn.
        jack_plugin = models["motorized_pallet_jack_1"].find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        assert jack_plugin is not None
        jack_wps = [tuple(float(v) for v in (el.text or "").split()) for el in jack_plugin.findall("./waypoint")]
        self.assertGreaterEqual(len(jack_wps), 4)
        self.assertGreaterEqual(math.hypot(jack_wps[0][0], jack_wps[0][1]), 12.0)

    def test_floor_realism_zones_geometry_and_friction(self) -> None:
        root = ET.parse(self.SDF_PATH).getroot()
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}

        # 1. Dock plate (3 mm core + 4 bevelled lips flush at z = 0.000 m outside and z = 0.003 m inside).
        self.assertIn("floor_dock_plate_bay", models)
        dock_cols = {c.attrib["name"]: c for c in models["floor_dock_plate_bay"].findall(".//collision")}
        self.assertIn("dock_plate_core_col", dock_cols)
        core_sz = [float(v) for v in (dock_cols["dock_plate_core_col"].findtext("./geometry/box/size") or "").split()]
        self.assertAlmostEqual(core_sz[2], 0.003, places=5)
        for lip_name, outer_local_sign, axis_idx in (
            ("dock_plate_bevel_west_col", -1.0, 0),
            ("dock_plate_bevel_east_col", +1.0, 0),
            ("dock_plate_bevel_north_col", +1.0, 1),
            ("dock_plate_bevel_south_col", -1.0, 1),
        ):
            self.assertIn(lip_name, dock_cols)
            col = dock_cols[lip_name]
            world_T_lip = [float(v) for v in (col.findtext("./pose") or "").split()]
            s = [float(v) for v in (col.findtext("./geometry/box/size") or "").split()]
            world_t_lip_m = (world_T_lip[0], world_T_lip[1], world_T_lip[2])
            world_R_lip = _world_R_local_from_rpy(world_T_lip[3], world_T_lip[4], world_T_lip[5])
            local_outer_pt_m = [0.0, 0.0, 0.5 * s[2]]
            local_inner_pt_m = [0.0, 0.0, 0.5 * s[2]]
            local_outer_pt_m[axis_idx] = outer_local_sign * 0.5 * s[axis_idx]
            local_inner_pt_m[axis_idx] = -outer_local_sign * 0.5 * s[axis_idx]
            world_outer_pt_m = _transform_local_pt_to_world(world_t_lip_m, world_R_lip, tuple(local_outer_pt_m))
            world_inner_pt_m = _transform_local_pt_to_world(world_t_lip_m, world_R_lip, tuple(local_inner_pt_m))
            self.assertAlmostEqual(world_outer_pt_m[2], 0.000, places=4, msg=f"{lip_name} outer edge not flush")
            self.assertAlmostEqual(world_inner_pt_m[2], 0.003, places=4, msg=f"{lip_name} inner edge != 3 mm")

        # 2. Subtle expansion seam strips across main spine.
        self.assertIn("floor_expansion_seams", models)
        seam_cols = models["floor_expansion_seams"].findall(".//collision")
        self.assertGreaterEqual(len(seam_cols), 3)
        for scol in seam_cols:
            sx_m, sy_m, sz_m = (float(v) for v in (scol.findtext("./geometry/box/size") or "").split())
            self.assertLessEqual(sx_m, 0.05)
            self.assertGreaterEqual(sy_m, 4.0)
            self.assertLessEqual(sz_m, 0.003)

        # 3. Marked glossy low-friction epoxy patch (mu = 0.35, mu2 = 0.35).
        self.assertIn("floor_epoxy_slip_patch_markers", models)
        epoxy_col = models["floor_epoxy_slip_patch_markers"].find(".//collision[@name='glossy_epoxy_patch_col']")
        self.assertIsNotNone(epoxy_col)
        assert epoxy_col is not None
        mu = float(epoxy_col.findtext("./surface/friction/ode/mu") or "0")
        mu2 = float(epoxy_col.findtext("./surface/friction/ode/mu2") or "0")
        self.assertAlmostEqual(mu, 0.35, places=4)
        self.assertAlmostEqual(mu2, 0.35, places=4)
        epoxy_vis = models["floor_epoxy_slip_patch_markers"].find(".//visual[@name='glossy_epoxy_patch_vis']")
        self.assertIsNotNone(epoxy_vis)
        assert epoxy_vis is not None
        roughness = float(epoxy_vis.findtext("./material/pbr/metal/roughness") or "1")
        self.assertLessEqual(roughness, 0.20, "epoxy patch must look glossy (low roughness)")

        # 4. Gentle 2.0-degree ramp pad: verify exact slope angle and flush edges analytically.
        self.assertIn("floor_ramp_pad_2deg", models)
        ramp_cols = {c.attrib["name"]: c for c in models["floor_ramp_pad_2deg"].findall(".//collision")}
        up_col = ramp_cols["ramp_up_2deg_col"]
        flat_col = ramp_cols["ramp_plateau_col"]
        down_col = ramp_cols["ramp_down_2deg_col"]

        world_T_up = [float(v) for v in (up_col.findtext("./pose") or "").split()]
        up_s = [float(v) for v in (up_col.findtext("./geometry/box/size") or "").split()]
        world_T_flat = [float(v) for v in (flat_col.findtext("./pose") or "").split()]
        flat_s = [float(v) for v in (flat_col.findtext("./geometry/box/size") or "").split()]
        world_T_down = [float(v) for v in (down_col.findtext("./pose") or "").split()]
        down_s = [float(v) for v in (down_col.findtext("./geometry/box/size") or "").split()]

        self.assertAlmostEqual(math.degrees(-world_T_up[4]), 2.0, places=3)
        self.assertAlmostEqual(math.degrees(world_T_down[4]), 2.0, places=3)
        plateau_top_z_m = world_T_flat[2] + 0.5 * flat_s[2]
        self.assertLess(plateau_top_z_m, 0.120, "2-deg ramp plateau must stay below 2D LiDAR slice z=0.120 m")

        world_R_up = _world_R_local_from_rpy(world_T_up[3], world_T_up[4], world_T_up[5])
        world_up_start_pt = _transform_local_pt_to_world((world_T_up[0], world_T_up[1], world_T_up[2]), world_R_up, (-0.5 * up_s[0], 0.0, 0.5 * up_s[2]))
        world_up_end_pt = _transform_local_pt_to_world((world_T_up[0], world_T_up[1], world_T_up[2]), world_R_up, (+0.5 * up_s[0], 0.0, 0.5 * up_s[2]))
        self.assertAlmostEqual(world_up_start_pt[2], 0.000, places=4)
        self.assertAlmostEqual(world_up_end_pt[2], plateau_top_z_m, places=4)

        world_R_down = _world_R_local_from_rpy(world_T_down[3], world_T_down[4], world_T_down[5])
        world_down_start_pt = _transform_local_pt_to_world((world_T_down[0], world_T_down[1], world_T_down[2]), world_R_down, (-0.5 * down_s[0], 0.0, 0.5 * down_s[2]))
        world_down_end_pt = _transform_local_pt_to_world((world_T_down[0], world_T_down[1], world_T_down[2]), world_R_down, (+0.5 * down_s[0], 0.0, 0.5 * down_s[2]))
        self.assertAlmostEqual(world_down_start_pt[2], plateau_top_z_m, places=4)
        self.assertAlmostEqual(world_down_end_pt[2], 0.000, places=4)

    def test_varied_overhead_lighting_shadow_racks_textures_and_ceiling_blobs(self) -> None:
        root = ET.parse(self.SDF_PATH).getroot()
        world = root.find("./world")
        assert world is not None

        self.assertEqual((world.findtext("./scene/shadows") or "").strip().lower(), "true")

        lights = world.findall("./light")
        point_lights = [lt for lt in lights if lt.attrib.get("type") == "point"]
        self.assertGreaterEqual(len(point_lights), 8)

        warm_count = 0
        cool_count = 0
        shadow_lights = 0
        for lt in lights:
            if (lt.findtext("./cast_shadows") or "").strip().lower() == "true":
                shadow_lights += 1
            if lt.attrib.get("type") == "point":
                world_T_light = [float(v) for v in (lt.findtext("./pose") or "").split()]
                self.assertLess(world_T_light[2], gen.CEILING_Z_M, f"light {lt.attrib.get('name')} above ceiling")
                rgb = [float(v) for v in (lt.findtext("./diffuse") or "").split()[:3]]
                if rgb[0] - rgb[2] > 0.15:
                    warm_count += 1
                elif rgb[2] - rgb[0] > 0.10:
                    cool_count += 1
        self.assertGreaterEqual(warm_count, 3, "expected warm overhead bay lights")
        self.assertGreaterEqual(cool_count, 3, "expected cool overhead bay lights")
        self.assertGreaterEqual(shadow_lights, 2, "expected shadow-casting lights")

        models = {m.attrib["name"]: m for m in world.findall("./model")}
        for rb in gen.RACK_BLOCKS:
            rack_shadows = [
                el
                for el in models[rb.name].findall(".//visual/cast_shadows")
                if (el.text or "").strip().lower() == "true"
            ]
            self.assertGreater(len(rack_shadows), 0, f"{rb.name} missing shadow-casting visuals")

        raw = self.SDF_PATH.read_text(encoding="utf-8")
        for tex_name in (
            "concrete_slate_floor.png",
            "concrete_polished_floor.png",
            "hazard_yellow_black.png",
            "hazard_red_white.png",
            "bay_1.png",
            "rack_load_sign.png",
            "box_shipping_label.png",
        ):
            self.assertIn(tex_name, raw, f"missing offline texture {tex_name}")

        blobs = gwm.extract_ceiling_blobs_from_world(str(self.SDF_PATH))
        self.assertGreaterEqual(len(blobs), 100)

    def test_static_pcd_contains_only_walls_racks_columns_and_zero_dynamic_objects(self) -> None:
        """HARD ASSERTION (USER HARD RULE): zero dynamic/moving object footprints overlap PCD points."""
        self.assertTrue(self.PCD_PATH.is_file(), f"missing committed static PCD {self.PCD_PATH}")

        # 1. Verify committed PCD matches generate_world_map.py CLI output byte-for-byte.
        with tempfile.TemporaryDirectory(prefix="chal_wh_v2_pcd_") as tmp:
            regen_2d = Path(tmp) / "regen_2d.pcd"
            regen_3d = Path(tmp) / "regen_3d.pcd"
            subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(GENERATORS_DIR / "generate_world_map.py"),
                    "--world",
                    str(self.SDF_PATH),
                    "--write-map",
                    str(regen_2d),
                    "--out-3d-pcd",
                    str(regen_3d),
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            self.assertEqual(
                self.PCD_PATH.read_bytes(),
                regen_2d.read_bytes(),
                "committed warehouse_challenging_dynamic.pcd does not match generate_world_map.py output",
            )

            header, world_pts_2d = _parse_ascii_pcd_2d(self.PCD_PATH)
            self.assertEqual(header.get("VERSION"), "0.7")
            self.assertEqual(header.get("FIELDS"), "x y z")
            self.assertEqual(header.get("DATA"), "ascii")
            self.assertEqual(int(header["POINTS"]), len(world_pts_2d))
            self.assertEqual(int(header["WIDTH"]), len(world_pts_2d))
            self.assertGreater(len(world_pts_2d), 10000)

            # 2. POSITIVE COMPLETENESS CHECK: 100% of 2D PCD points lie strictly on walls, columns, or racks.
            permanent_arch = gen.list_permanent_architecture_aabbs_2d()
            stray_pts = [
                (px_m, py_m)
                for px_m, py_m in world_pts_2d
                if not any(_point_near_aabb(px_m, py_m, box, tol_m=0.02) for box in permanent_arch)
            ]
            self.assertEqual(
                stray_pts[:10],
                [],
                f"found {len(stray_pts)} non-architecture points in static PCD (walls/racks/columns only allowed)",
            )

            # 3. HARD NEGATIVE CHECK: ZERO points overlap ANY dynamic mover, clutter, rolltainer, or floor test zone.
            forbidden_zones: list[gen.WorldAabb2D] = [
                gen.WorldAabb2D("robot_spawn", 0.0, 0.0, 2.0 * gen.ROBOT_HALF_LENGTH_M, 2.0 * gen.ROBOT_HALF_WIDTH_M),
                gen.WorldAabb2D("rolltainer_0", gen.WORLD_T_ROLLTAINER0[0], gen.WORLD_T_ROLLTAINER0[1], 2.20, 0.60),
                gen.WorldAabb2D("staged_rolltainer_neighbor", gen.WORLD_T_BAY_NEIGHBOR_ROLLTAINER[0], gen.WORLD_T_BAY_NEIGHBOR_ROLLTAINER[1], 0.86, 1.16),
                gen.WorldAabb2D("parked_forklift", gen.WORLD_T_PARKED_FORKLIFT[0], gen.WORLD_T_PARKED_FORKLIFT[1], 3.44, 1.24),
                gen.WorldAabb2D("parked_pallet_jack_east", gen.WORLD_T_PARKED_PALLET_JACK_EAST[0], gen.WORLD_T_PARKED_PALLET_JACK_EAST[1], 0.64, 1.48),
                gen.WorldAabb2D("aisle_spill_zone", gen.WORLD_PT_SPILL_ZONE_CENTER[0], gen.WORLD_PT_SPILL_ZONE_CENTER[1], 1.70, 1.40),
                gen.WorldAabb2D(
                    "floor_dock_plate_bay",
                    gen.WORLD_T_DOCK_PLATE[0],
                    gen.WORLD_T_DOCK_PLATE[1],
                    gen.DOCK_PLATE_CORE_LEN_X_M + 2.0 * gen.DOCK_PLATE_BEVEL_WIDTH_M,
                    gen.DOCK_PLATE_CORE_LEN_Y_M + 2.0 * gen.DOCK_PLATE_BEVEL_WIDTH_M,
                ),
                gen.WorldAabb2D(
                    "floor_epoxy_slip_patch_markers",
                    gen.WORLD_T_EPOXY_PATCH[0],
                    gen.WORLD_T_EPOXY_PATCH[1],
                    gen.EPOXY_PATCH_LEN_X_M,
                    gen.EPOXY_PATCH_LEN_Y_M,
                ),
                gen.WorldAabb2D(
                    "floor_ramp_pad_2deg",
                    gen.WORLD_T_RAMP_PAD[0],
                    gen.WORLD_T_RAMP_PAD[1],
                    4.798,
                    gen.RAMP_WIDTH_Y_M,
                ),
            ]
            for world_sx_m in gen.EXPANSION_SEAM_XS_M:
                forbidden_zones.append(
                    gen.WorldAabb2D(f"expansion_seam_{world_sx_m:.2f}", world_sx_m, 0.0, 0.10, gen.EXPANSION_SEAM_Y_SPAN_M)
                )
            for name, cx_m, cy_m, sx_m, sy_m, _, yaw_rad, _ in gen.FLOOR_CLUTTER_BOXES:
                cc, ss = abs(math.cos(yaw_rad)), abs(math.sin(yaw_rad))
                forbidden_zones.append(gen.WorldAabb2D(name, cx_m, cy_m, sx_m * cc + sy_m * ss, sx_m * ss + sy_m * cc))
            for bname, bx_m, by_m in gen.BAY_BOLLARDS_WORLD_XY:
                forbidden_zones.append(gen.WorldAabb2D(bname, bx_m, by_m, 0.20, 0.20))

            # Include start footprint + exact per-segment swept corridors of EVERY dynamic mover!
            def _segment_corridor_aabbs(
                base_name: str,
                waypoints: tuple[tuple[float, float, float], ...],
                loop: bool,
                half_along_m: float,
                half_across_m: float,
            ) -> list[gen.WorldAabb2D]:
                boxes: list[gen.WorldAabb2D] = [
                    gen.WorldAabb2D(
                        f"{base_name}_start",
                        waypoints[0][0],
                        waypoints[0][1],
                        2.0 * half_along_m,
                        2.0 * half_across_m,
                    )
                ]
                seg_count = len(waypoints) if loop else len(waypoints) - 1
                for idx in range(seg_count):
                    world_x0_m, world_y0_m, _ = waypoints[idx]
                    world_x1_m, world_y1_m, _ = waypoints[(idx + 1) % len(waypoints)]
                    world_dx_m = world_x1_m - world_x0_m
                    world_dy_m = world_y1_m - world_y0_m
                    seg_yaw_rad = math.atan2(world_dy_m, world_dx_m) if math.hypot(world_dx_m, world_dy_m) > 1e-9 else 0.0
                    cc, ss = abs(math.cos(seg_yaw_rad)), abs(math.sin(seg_yaw_rad))
                    hx_m = half_along_m * cc + half_across_m * ss
                    hy_m = half_along_m * ss + half_across_m * cc
                    x_lo_m = min(world_x0_m, world_x1_m) - hx_m
                    x_hi_m = max(world_x0_m, world_x1_m) + hx_m
                    y_lo_m = min(world_y0_m, world_y1_m) - hy_m
                    y_hi_m = max(world_y0_m, world_y1_m) + hy_m
                    boxes.append(
                        gen.WorldAabb2D(
                            f"{base_name}_seg{idx}",
                            0.5 * (x_lo_m + x_hi_m),
                            0.5 * (y_lo_m + y_hi_m),
                            x_hi_m - x_lo_m,
                            y_hi_m - y_lo_m,
                        )
                    )
                return boxes

            dynamic_corridors: list[gen.WorldAabb2D] = []
            for worker in gen.YIELDING_WORKERS:
                dynamic_corridors.extend(
                    _segment_corridor_aabbs(
                        worker.name,
                        worker.waypoints,
                        worker.loop,
                        gen.WORKER_FOOTPRINT_RADIUS_M,
                        gen.WORKER_FOOTPRINT_RADIUS_M,
                    )
                )
            for veh in gen.DYNAMIC_VEHICLES:
                dynamic_corridors.extend(
                    _segment_corridor_aabbs(
                        veh.name,
                        veh.waypoints,
                        veh.loop,
                        veh.footprint_half_x_m,
                        veh.footprint_half_y_m,
                    )
                )

            all_forbidden_2d = forbidden_zones + dynamic_corridors
            leaks_2d: list[str] = []
            for fz in all_forbidden_2d:
                hits = sum(1 for px_m, py_m in world_pts_2d if _point_near_aabb(px_m, py_m, fz, tol_m=0.0))
                if hits > 0:
                    leaks_2d.append(f"{fz.name}: {hits} pts")
            self.assertEqual(leaks_2d, [], f"2D static PCD leaked dynamic/non-wall footprints: {leaks_2d}")

            # 4. Also verify 3D XYZI PCD (mid-height z in (0.08, 3.60)) has ZERO leaks for dynamic/movable objects.
            raw_3d = regen_3d.read_bytes()
            body_3d = raw_3d.split(b"DATA binary\n", 1)[1]
            world_pts_3d_mid = [
                (x, y)
                for x, y, z, _inten in struct.iter_unpack("<ffff", body_3d)
                if 0.08 < z < 3.60
            ]
            self.assertGreater(len(world_pts_3d_mid), 1000)
            leaks_3d: list[str] = []
            for fz in dynamic_corridors + [
                gen.WorldAabb2D("rolltainer_0", gen.WORLD_T_ROLLTAINER0[0], gen.WORLD_T_ROLLTAINER0[1], 2.20, 0.60),
                gen.WorldAabb2D("parked_forklift", gen.WORLD_T_PARKED_FORKLIFT[0], gen.WORLD_T_PARKED_FORKLIFT[1], 3.44, 1.24),
                gen.WorldAabb2D("parked_pallet_jack_east", gen.WORLD_T_PARKED_PALLET_JACK_EAST[0], gen.WORLD_T_PARKED_PALLET_JACK_EAST[1], 0.64, 1.48),
                gen.WorldAabb2D("aisle_spill_zone", gen.WORLD_PT_SPILL_ZONE_CENTER[0], gen.WORLD_PT_SPILL_ZONE_CENTER[1], 1.70, 1.40),
            ]:
                hits = sum(1 for px_m, py_m in world_pts_3d_mid if _point_near_aabb(px_m, py_m, fz, tol_m=0.0))
                if hits > 0:
                    leaks_3d.append(f"{fz.name}: {hits} pts")
            self.assertEqual(leaks_3d, [], f"3D static PCD leaked dynamic/movable footprints: {leaks_3d}")


if __name__ == "__main__":
    unittest.main()
