#!/usr/bin/env python3
"""Verification tests for worlds/warehouse/warehouse_challenging_dynamic.sdf."""

from __future__ import annotations

import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[1]
WORLDS_WH_DIR = REPO_ROOT / "worlds" / "warehouse"
SCRIPTS_DIR = REPO_ROOT / "scripts"
CHECKS_DIR = SCRIPTS_DIR / "checks"
GENERATORS_DIR = SCRIPTS_DIR / "generators"
MODELS_DIR = REPO_ROOT / "models"

for _p in (str(WORLDS_WH_DIR), str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import generate_challenging_warehouse as gen  # noqa: E402
import generate_world_map as gwm  # noqa: E402

FILE_MODEL_URI_RE = re.compile(r"file:///opt/gazebo_sim/models/([^<\s\"']+)")


class ChallengingDynamicWarehouseTests(unittest.TestCase):
    def test_sdf_matches_generator_byte_for_byte_and_parses_cleanly(self) -> None:
        sdf_path = WORLDS_WH_DIR / "warehouse_challenging_dynamic.sdf"
        self.assertTrue(sdf_path.is_file(), f"missing {sdf_path}")
        raw = sdf_path.read_text(encoding="utf-8")
        self.assertEqual(raw, gen.render_challenging_warehouse_sdf())

        root = ET.fromstring(raw)
        self.assertEqual(root.tag, "sdf")
        world = root.find("./world")
        self.assertIsNotNone(world)
        self.assertEqual(world.attrib.get("name"), "warehouse_challenging_dynamic")

        phys = world.find("./physics")
        self.assertIsNotNone(phys)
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

    def test_primitive_collisions_offline_assets_and_zero_overlaps(self) -> None:
        sdf_path = WORLDS_WH_DIR / "warehouse_challenging_dynamic.sdf"
        count, violations = check_world_primitives.inspect_sdf_collisions(str(sdf_path))
        self.assertEqual(violations, [], f"primitive violations: {violations}")
        self.assertGreaterEqual(count, 40)

        raw = sdf_path.read_text(encoding="utf-8")
        self.assertNotIn("http://", raw)
        self.assertNotIn("https://", raw)
        self.assertNotIn("fuel.gazebosim.org", raw)
        self.assertNotIn("model://", raw)

        for rel in sorted(set(FILE_MODEL_URI_RE.findall(raw))):
            asset = (MODELS_DIR / rel).resolve()
            asset.relative_to(MODELS_DIR.resolve())
            self.assertTrue(asset.is_file() and asset.stat().st_size > 0, f"missing local asset {asset}")

        # Zero static overlaps with robot spawn, rolltainer bay approach, and all dynamic routes.
        self.assertEqual(gen.check_challenging_warehouse_clearances(margin_m=0.25), [])

    def test_yielding_workers_stepout_trigger_and_motorized_pallet_jack(self) -> None:
        sdf_path = WORLDS_WH_DIR / "warehouse_challenging_dynamic.sdf"
        root = ET.parse(sdf_path).getroot()
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}

        for expected in (
            "rolltainer_0",
            "staged_rolltainer_neighbor",
            "movable_dark_rubber_bumper_obstacle",
            "worker_crossing_aisle",
            "worker_return_corridor",
            "worker_blind_stepout",
            "motorized_pallet_jack_1",
        ):
            self.assertIn(expected, models, f"missing model {expected}")

        # Verify dynamic rolltainer_0 is non-static and excluded from static maps.
        rt0 = models["rolltainer_0"]
        self.assertEqual((rt0.findtext("./static") or "").strip().lower(), "false")
        self.assertTrue(gwm.is_movable_or_excluded_model(rt0, "rolltainer_0"))

        # Verify all 3 yielding workers + motorized pallet jack carry WalkingPersonPlugin with yield_enabled=true.
        for mover_name in (
            "worker_crossing_aisle",
            "worker_return_corridor",
            "worker_blind_stepout",
            "motorized_pallet_jack_1",
        ):
            mod = models[mover_name]
            self.assertTrue(gwm.is_movable_or_excluded_model(mod, mover_name))
            plugin = mod.find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
            self.assertIsNotNone(plugin, f"{mover_name} missing WalkingPersonPlugin")
            self.assertEqual(plugin.attrib.get("filename"), "libWalkingPersonPlugin.so")
            self.assertEqual((plugin.findtext("./yield_enabled") or "").strip().lower(), "true", mover_name)
            stop_r = float(plugin.findtext("./yield_stop_radius_m") or "0")
            detour_o = float(plugin.findtext("./yield_detour_offset_m") or "0")
            wait_s = float(plugin.findtext("./yield_wait_before_detour_s") or "-1")
            self.assertGreater(stop_r, 0.8, mover_name)
            self.assertGreater(detour_o, 0.7, mover_name)
            self.assertGreater(wait_s, 0.0, mover_name)
            wps = plugin.findall("./waypoint")
            self.assertGreaterEqual(len(wps), 2, mover_name)

        # Verify proximity step-out trigger on blind-corner worker.
        stepout_plugin = models["worker_blind_stepout"].find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        assert stepout_plugin is not None
        trigger_m = float(stepout_plugin.findtext("./trigger_robot_within_m") or "0")
        self.assertGreater(trigger_m, 3.0)
        self.assertEqual((stepout_plugin.findtext("./loop") or "").strip().lower(), "false")

        # Verify all 3 human workers have 2D LiDAR-visible leg cylinders + torso depth collider + synced visuals.
        for wname in ("worker_crossing_aisle", "worker_return_corridor", "worker_blind_stepout"):
            links = {el.attrib["name"]: el for el in models[wname].findall("./link")}
            self.assertIn("torso", links)
            self.assertIsNotNone(links["torso"].find("./collision[@name='torso_col']"))
            self.assertGreater(len(models[wname].findall(".//visual")), 0, f"{wname} needs synced visuals")
            for leg_name in ("left_leg", "right_leg"):
                lp = [float(v) for v in (links[leg_name].findtext("./pose") or "").split()]
                col = links[leg_name].find("./collision")
                assert col is not None
                cp = [float(v) for v in (col.findtext("./pose") or "").split()]
                cyl = col.find("./geometry/cylinder")
                assert cyl is not None
                length = float(cyl.findtext("./length") or "0")
                z_min = lp[2] + cp[2] - 0.5 * length
                z_max = lp[2] + cp[2] + 0.5 * length
                self.assertLess(z_min, 0.12, f"{wname} {leg_name} misses 2D LiDAR plane")
                self.assertGreater(z_max, 0.25, f"{wname} {leg_name} too short")

    def test_ceiling_blobs_present_and_3d_slam_compatible(self) -> None:
        sdf_path = WORLDS_WH_DIR / "warehouse_challenging_dynamic.sdf"
        root = ET.parse(sdf_path).getroot()
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}
        self.assertIn("warehouse_ceiling", models)
        self.assertIn("warehouse_ceiling_blobs", models)
        self.assertEqual(models["warehouse_ceiling_blobs"].findall(".//collision"), [])

        blobs = gwm.extract_ceiling_blobs_from_world(str(sdf_path))
        self.assertGreaterEqual(len(blobs), 100)
        for _, _, bz, diam_m in blobs:
            self.assertAlmostEqual(bz, 3.85, places=3)
            self.assertLessEqual(bz, 4.0)
            self.assertAlmostEqual(diam_m, 0.020, places=4)

    def test_generated_2d_and_3d_pcd_maps_exclude_all_dynamic_and_movable_objects(self) -> None:
        sdf_path = WORLDS_WH_DIR / "warehouse_challenging_dynamic.sdf"
        root = ET.parse(sdf_path).getroot()

        # Only permanent architecture (shell + fixed steel racking) may enter static 2D map sampling.
        permanent_expected = {"warehouse_shell", "warehouse_ceiling", "warehouse_ceiling_blobs"} | {
            rb.name for rb in gen.RACK_BLOCKS
        }
        included_in_static_map: set[str] = set()
        for model in root.findall(".//world/model"):
            mname = model.attrib["name"]
            if not gwm.is_movable_or_excluded_model(model, mname):
                included_in_static_map.add(mname)
        self.assertEqual(
            included_in_static_map,
            permanent_expected,
            f"unexpected movable/dynamic models included in static map: {included_in_static_map - permanent_expected}",
        )

        # Build both 2D and 3D PCD files via generate_world_map.py and verify zero points fall in movable footprints.
        with tempfile.TemporaryDirectory(prefix="chal_wh_pcd_") as tmp:
            out_2d = Path(tmp) / "map_2d.pcd"
            out_3d = Path(tmp) / "map_3d.pcd"
            out_blobs = Path(tmp) / "markers.txt"
            subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(GENERATORS_DIR / "generate_world_map.py"),
                    "--world",
                    str(sdf_path),
                    "--write-map",
                    str(out_2d),
                    "--out-3d-pcd",
                    str(out_3d),
                    "--out-blobs-txt",
                    str(out_blobs),
                ],
                check=True,
                capture_output=True,
                text=True,
            )

            # Parse ASCII/binary 2D PCD points.
            raw_2d = out_2d.read_bytes()
            pts_2d: list[tuple[float, float]] = []
            if b"DATA ascii\n" in raw_2d:
                body_2d = raw_2d.split(b"DATA ascii\n", 1)[1].decode("ascii")
                for line in body_2d.splitlines():
                    toks = line.split()
                    if len(toks) >= 2:
                        pts_2d.append((float(toks[0]), float(toks[1])))
            else:
                body_2d = raw_2d.split(b"DATA binary\n", 1)[1]
                for x, y, _z in struct.iter_unpack("<fff", body_2d):
                    pts_2d.append((x, y))
            self.assertGreater(len(pts_2d), 1000, "2D map should contain permanent walls & racking")

            # Parse binary XYZI 3D PCD points (mid-height z in [0.05, 3.60] excludes floor & ceiling slabs).
            raw_3d = out_3d.read_bytes()
            body_3d = raw_3d.split(b"DATA binary\n", 1)[1]
            pts_3d_mid = [
                (x, y)
                for x, y, z, _i in struct.iter_unpack("<ffff", body_3d)
                if 0.05 < z < 3.60
            ]
            self.assertGreater(len(pts_3d_mid), 1000, "3D map should contain permanent walls & racking")

            # Collect 2D footprints of EVERY dynamic/movable object that must have ZERO map points.
            forbidden_boxes: list[tuple[str, float, float, float, float]] = [
                ("rolltainer_0", gen.WORLD_T_ROLLTAINER0[0] - 1.10, gen.WORLD_T_ROLLTAINER0[0] + 1.10,
                 gen.WORLD_T_ROLLTAINER0[1] - 0.30, gen.WORLD_T_ROLLTAINER0[1] + 0.30),
                ("staged_rolltainer_neighbor", gen.BAY_NEIGHBOR_ROLLTAINER[0] - 0.43, gen.BAY_NEIGHBOR_ROLLTAINER[0] + 0.43,
                 gen.BAY_NEIGHBOR_ROLLTAINER[1] - 0.58, gen.BAY_NEIGHBOR_ROLLTAINER[1] + 0.58),
                ("parked_forklift", gen.PARKED_FORKLIFT_WORLD[0] - 1.40, gen.PARKED_FORKLIFT_WORLD[0] + 1.40,
                 gen.PARKED_FORKLIFT_WORLD[1] - 0.70, gen.PARKED_FORKLIFT_WORLD[1] + 0.70),
                ("parked_pallet_jack_east", gen.PARKED_PALLET_JACK_EAST[0] - 0.32, gen.PARKED_PALLET_JACK_EAST[0] + 0.32,
                 gen.PARKED_PALLET_JACK_EAST[1] - 0.74, gen.PARKED_PALLET_JACK_EAST[1] + 0.74),
                ("aisle_spill_zone", gen.SPILL_ZONE_CENTER_XY[0] - 0.85, gen.SPILL_ZONE_CENTER_XY[0] + 0.85,
                 gen.SPILL_ZONE_CENTER_XY[1] - 0.70, gen.SPILL_ZONE_CENTER_XY[1] + 0.70),
            ]
            for name, cx, cy, sx, sy, _, yaw, _ in gen.FLOOR_CLUTTER_BOXES:
                cc, ss = abs(math.cos(yaw)), abs(math.sin(yaw))
                hx = 0.5 * (sx * cc + sy * ss)
                hy = 0.5 * (sx * ss + sy * cc)
                forbidden_boxes.append((name, cx - hx, cx + hx, cy - hy, cy + hy))
            for bname, bx, by in gen.BAY_BOLLARDS_XY:
                forbidden_boxes.append((bname, bx - 0.10, bx + 0.10, by - 0.10, by + 0.10))
            for worker in gen.YIELDING_WORKERS:
                wx0, wy0, _ = worker.waypoints[0]
                forbidden_boxes.append((worker.name, wx0 - 0.25, wx0 + 0.25, wy0 - 0.25, wy0 + 0.25))
            jx0, jy0, _ = gen.MOTORIZED_PALLET_JACK.waypoints[0]
            forbidden_boxes.append((gen.MOTORIZED_PALLET_JACK.name, jx0 - 0.74, jx0 + 0.74, jy0 - 0.36, jy0 + 0.36))

            for label, pts in (("2D PCD", pts_2d), ("3D PCD", pts_3d_mid)):
                leaks: list[str] = []
                for fname, x0, x1, y0, y1 in forbidden_boxes:
                    hit_count = sum(1 for px, py in pts if x0 <= px <= x1 and y0 <= py <= y1)
                    if hit_count > 0:
                        leaks.append(f"{fname}: {hit_count} pts")
                self.assertEqual(leaks, [], f"{label} leaked movable/dynamic objects: {leaks}")


if __name__ == "__main__":
    unittest.main()
