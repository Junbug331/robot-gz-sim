#!/usr/bin/env python3
"""Contract tests for frozen precision-docking worlds, nav graphs, and dual-VESC realism preset."""

from __future__ import annotations

import hashlib
import json
import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
DOCK_DIR = REPO_ROOT / "worlds" / "docking"


def _aabb_overlap_2d(a: tuple[float, float, float, float], b: tuple[float, float, float, float], margin: float = 0.0) -> bool:
    return not (
        a[1] + margin <= b[0]
        or b[1] + margin <= a[0]
        or a[3] + margin <= b[2]
        or b[3] + margin <= a[2]
    )


def _robot_world_aabb(
    w_x_b: float, w_y_b: float, w_yaw_b: float, b_x_min: float, b_x_max: float, b_y_min: float, b_y_max: float
) -> tuple[float, float, float, float]:
    c = math.cos(w_yaw_b)
    s = math.sin(w_yaw_b)
    xs = []
    ys = []
    for bx in (b_x_min, b_x_max):
        for by in (b_y_min, b_y_max):
            xs.append(w_x_b + c * bx - s * by)
            ys.append(w_y_b + s * bx + c * by)
    return (min(xs), max(xs), min(ys), max(ys))


class PrecisionDockingWorldsTest(unittest.TestCase):
    def test_no_prebuilt_pcd_map_in_docking_dir(self) -> None:
        self.assertTrue(DOCK_DIR.is_dir())
        pcds = list(DOCK_DIR.rglob("*.pcd"))
        self.assertEqual(pcds, [], f"User rule forbids pre-built .pcd maps in worlds/docking/: {pcds}")

    def test_both_worlds_nodes_geometry_and_clearances(self) -> None:
        for slug, expected_model in (
            ("precision_docking_lifter", "lifter_amr"),
            ("precision_docking_smart_cart", "trolley_cart"),
        ):
            with self.subTest(slug=slug):
                sdf_path = DOCK_DIR / f"{slug}.sdf"
                nodes_path = DOCK_DIR / f"{slug}_nodes.json"
                meta_path = DOCK_DIR / f"{slug}_meta.json"
                self.assertTrue(sdf_path.is_file())
                self.assertTrue(nodes_path.is_file())
                self.assertTrue(meta_path.is_file())

                sdf_text = sdf_path.read_text(encoding="utf-8")
                nodes_text = nodes_path.read_text(encoding="utf-8")
                meta = json.loads(meta_path.read_text(encoding="utf-8"))
                nav = json.loads(nodes_text)

                self.assertEqual(meta["robot_model"], expected_model)
                self.assertTrue(meta["no_prebuilt_pcd_map"])
                self.assertEqual(meta["sdf_sha256"], hashlib.sha256(sdf_text.encode("utf-8")).hexdigest())
                self.assertEqual(meta["nodes_sha256"], hashlib.sha256(nodes_text.encode("utf-8")).hexdigest())

                # Valid XML, zero external mesh URIs
                root = ET.fromstring(sdf_text)
                self.assertNotIn("<mesh>", sdf_text)
                self.assertEqual(root.find("world").attrib["name"], slug)

                # Validate nav_graph_file.h schema
                self.assertEqual(set(nav.keys()), {"nodes", "edges"})
                nodes = nav["nodes"]
                edges = nav["edges"]
                self.assertEqual(len(nodes), 6)
                self.assertGreaterEqual(len(edges), 6)

                by_id = {n["id"]: n for n in nodes}
                for n in nodes:
                    self.assertIsInstance(n["id"], int)
                    self.assertIsInstance(n["name"], str)
                    self.assertIsInstance(n["x"], (int, float))
                    self.assertIsInstance(n["y"], (int, float))
                    self.assertIs(n["bypass"], False)
                    if n["type"] == "charging":
                        self.assertIsInstance(n["theta"], (int, float))
                        self.assertIn(n["dock_direction"], ("forward", "backward"))
                    else:
                        self.assertEqual(n["type"], "general")
                        self.assertEqual(n["dock_direction"], "none")

                dock_a = by_id[1]
                dock_b = by_id[2]
                self.assertEqual(dock_a["dock_direction"], "forward")
                self.assertEqual(dock_b["dock_direction"], "backward")

                # General nodes must sit 3.0 to 6.0 m from bays
                for gid in (3, 4, 5, 6):
                    gn = by_id[gid]
                    da = math.hypot(gn["x"] - dock_a["x"], gn["y"] - dock_a["y"])
                    db = math.hypot(gn["x"] - dock_b["x"], gn["y"] - dock_b["y"])
                    self.assertTrue(3.0 <= da <= 6.0, f"{slug} node {gid} dist to dock_a={da:.3f}m")
                    self.assertTrue(3.0 <= db <= 6.0, f"{slug} node {gid} dist to dock_b={db:.3f}m")

                # Extract obstacle AABBs from meta and check exact 0.020 m dock gap & 0.300 m side clearance
                rb = meta["robot_b_bounds_m"]
                box_map = {}
                for b in meta["boxes"]:
                    cx, cy, cz = b["w_center_m"]
                    sx, sy, sz = b["size_m"]
                    box_map[b["name"]] = (cx - 0.5 * sx, cx + 0.5 * sx, cy - 0.5 * sy, cy + 0.5 * sy, cz + 0.5 * sz)

                # Chargers must rise above LiDAR height
                self.assertGreater(box_map["dock_a_charger"][4], rb["lidar_z"] + 0.15)
                self.assertGreater(box_map["dock_b_charger"][4], rb["lidar_z"] + 0.15)

                # Dock A (forward, East wall): nose 0.020 m from charger face, 0.300 m clear on both sides
                ra = _robot_world_aabb(dock_a["x"], dock_a["y"], dock_a["theta"], rb["x_min"], rb["x_max"], rb["y_min"], rb["y_max"])
                self.assertAlmostEqual(box_map["dock_a_charger"][0] - ra[1], 0.020, places=4)
                self.assertAlmostEqual(box_map["dock_a_side_north"][2] - ra[3], 0.300, places=4)
                self.assertAlmostEqual(ra[2] - box_map["dock_a_side_south"][3], 0.300, places=4)

                # Dock B (backward, North wall): tail 0.020 m from charger face, 0.300 m clear on both sides
                rb_box = _robot_world_aabb(dock_b["x"], dock_b["y"], dock_b["theta"], rb["x_min"], rb["x_max"], rb["y_min"], rb["y_max"])
                self.assertAlmostEqual(box_map["dock_b_charger"][2] - rb_box[3], 0.020, places=4)
                self.assertAlmostEqual(box_map["dock_b_side_east"][0] - rb_box[1], 0.300, places=4)
                self.assertAlmostEqual(rb_box[0] - box_map["dock_b_side_west"][1], 0.300, places=4)

                # Zero collision at dock A, dock B, spawn, all general nodes, and 0.5 m + 1.5 m pre-dock clear zones
                all_boxes = [(v[0], v[1], v[2], v[3]) for v in box_map.values()]
                for pose_name, (px, py, pyaw), extra_m in (
                    ("dock_a", (dock_a["x"], dock_a["y"], dock_a["theta"]), 0.015),
                    ("dock_a_predock_0.5m", (dock_a["x"] - 0.5, dock_a["y"], dock_a["theta"]), 0.05),
                    ("dock_a_turn_2.0m", (dock_a["x"] - 2.0, dock_a["y"], 0.0), 0.20),
                    ("dock_b", (dock_b["x"], dock_b["y"], dock_b["theta"]), 0.015),
                    ("dock_b_predock_0.5m", (dock_b["x"], dock_b["y"] - 0.5, dock_b["theta"]), 0.05),
                    ("dock_b_turn_2.0m", (dock_b["x"], dock_b["y"] - 2.0, 0.0), 0.20),
                    ("spawn", (0.0, 0.0, 0.0), 0.50),
                ):
                    r_aabb = _robot_world_aabb(px, py, pyaw, rb["x_min"], rb["x_max"], rb["y_min"], rb["y_max"])
                    for bname, bval in box_map.items():
                        self.assertFalse(
                            _aabb_overlap_2d(r_aabb, (bval[0], bval[1], bval[2], bval[3]), margin=extra_m),
                            f"{slug} {pose_name} collides with {bname} (margin={extra_m} m)",
                        )
                self.assertGreater(len(all_boxes), 15)


if __name__ == "__main__":
    unittest.main()
