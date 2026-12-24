#!/usr/bin/env python3
"""Unit tests for Smart-Cart Q2.01 / Q2.02 narrow-passage worlds and profile parity."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[2]
GEN_DIR = REPO_ROOT / "scripts" / "generators"
sys.path.insert(0, str(GEN_DIR))

import kt_tight_bend_world_gen as bend_gen  # noqa: E402
import worker_follow_world_gen as wf_gen  # noqa: E402


class TestKtNarrowWorlds(unittest.TestCase):
    def test_kt_tight_bend_walls_match_probe_geometry(self) -> None:
        sdf_text, meta = bend_gen.render_kt_tight_bend_sdf()
        self.assertEqual(meta["entry_width_m"], 0.88)
        self.assertEqual(meta["bend_width_m"], 0.84)
        self.assertEqual(meta["verification"]["intrusions"], 0)
        self.assertGreater(meta["verification"]["checked_free_samples"], 10000)

        root = ET.fromstring(sdf_text)
        world = root.find("world")
        self.assertIsNotNone(world)
        self.assertEqual(world.attrib["name"], "kt_tight_bend")
        # Must contain ceiling blobs and wall collision boxes only (no mesh URIs).
        self.assertNotIn("<mesh>", sdf_text)
        self.assertIn("warehouse_ceiling_blobs", sdf_text)

    def test_kt_vel_replan_aisle_walls_match_probe_geometry(self) -> None:
        sdf_text, meta = bend_gen.render_kt_vel_replan_aisle_sdf(0.80)
        self.assertEqual(meta["aisle_width_m"], 0.80)
        self.assertEqual(meta["verification"]["intrusions"], 0)
        self.assertGreater(meta["verification"]["checked_free_samples"], 20000)
        self.assertNotIn("<mesh>", sdf_text)
        self.assertIn("warehouse_ceiling_blobs", sdf_text)

    def test_realwalls_narrow_passage_companion_worlds_preserve_clearance_and_add_6_to_12cm_features(self) -> None:
        # 1. kt_tight_bend_realwalls: zero intrusion into kt_tight_bend_is_free + 6-12 cm outward recesses.
        bend_rw_sdf, bend_rw_meta = bend_gen.render_kt_tight_bend_realwalls_sdf()
        self.assertEqual(bend_rw_meta["companion_to"], "kt_tight_bend")
        self.assertEqual(bend_rw_meta["verification"]["intrusions"], 0)
        self.assertGreaterEqual(len(bend_rw_meta["wall_features"]), 5)
        for feat in bend_rw_meta["wall_features"]:
            self.assertGreaterEqual(feat["depth_m"], 0.06)
            self.assertLessEqual(feat["depth_m"], 0.12)
        self.assertNotIn("<mesh>", bend_rw_sdf)

        # 2. kt_vel_replan_aisle_realwalls: zero intrusion into 0.80 m narrow aisle + 6-12 cm outward recesses.
        aisle_rw_sdf, aisle_rw_meta = bend_gen.render_kt_vel_replan_aisle_realwalls_sdf(0.80)
        self.assertEqual(aisle_rw_meta["companion_to"], "kt_vel_replan_aisle")
        self.assertEqual(aisle_rw_meta["aisle_width_m"], 0.80)
        self.assertEqual(aisle_rw_meta["verification"]["intrusions"], 0)
        self.assertGreaterEqual(len(aisle_rw_meta["wall_features"]), 6)
        for feat in aisle_rw_meta["wall_features"]:
            self.assertGreaterEqual(feat["depth_m"], 0.06)
            self.assertLessEqual(feat["depth_m"], 0.12)
        self.assertNotIn("<mesh>", aisle_rw_sdf)

        # 3. Dedicated 30 m x 2.4 m corridor pair: smooth stress case + realwalls (~10% coverage, 6-12 cm deep).
        sm_sdf, sm_meta = bend_gen.render_narrow_corridor_smooth_sdf()
        self.assertEqual(sm_meta["corridor_length_m"], 30.0)
        self.assertEqual(sm_meta["corridor_width_m"], 2.4)
        self.assertEqual(sm_meta["verification"]["intrusions"], 0)
        self.assertNotIn("<mesh>", sm_sdf)

        rw_sdf, rw_meta = bend_gen.render_narrow_corridor_realwalls_sdf()
        self.assertEqual(rw_meta["companion_to"], "narrow_corridor_smooth")
        self.assertEqual(rw_meta["verification"]["intrusions"], 0)
        self.assertGreaterEqual(rw_meta["corridor_min_clear_width_m"], 2.20)
        for side in ("south", "north"):
            frac = rw_meta["feature_length_fraction"][side]
            self.assertGreaterEqual(frac, 0.07, f"{side} coverage {frac} < 7%")
            self.assertLessEqual(frac, 0.14, f"{side} coverage {frac} > 14%")
        for feat in rw_meta["wall_features"]:
            self.assertGreaterEqual(feat["depth_m"], 0.06)
            self.assertLessEqual(feat["depth_m"], 0.12)
        self.assertNotIn("<mesh>", rw_sdf)

    def test_worker_follow_tight_corner_geometry_and_stop_plugin(self) -> None:
        sdf_text = wf_gen.render_tight_corner_sdf(stop_y_m=-0.50, initial_pause_s=10.0, walk_speed_mps=1.0)
        root = ET.fromstring(sdf_text)
        world = root.find("world")
        self.assertIsNotNone(world)
        self.assertEqual(world.attrib["name"], "worker_follow_tight_corner")

        # Verify wall boxes never protrude into the 1.00 m Aisle A or Cross Aisle B.
        walls_model = next(m for m in world.findall("model") if m.attrib["name"] == "tight_corner_walls")
        walls: list[bend_gen.WallBox] = []
        for col in walls_model.findall("./link/collision"):
            pose = [float(v) for v in col.findtext("pose").split()]
            size = [float(v) for v in col.findtext("./geometry/box/size").split()]
            walls.append(bend_gen.WallBox(col.attrib["name"], pose[0], pose[1], size[0], size[1], pose[5]))
        check = bend_gen.verify_walls_against_predicate(
            walls, wf_gen.tight_corner_is_free, xmin=-2.0, xmax=7.5, ymin=-8.5, ymax=1.5
        )
        self.assertEqual(check["intrusions"], 0)

        # Verify WalkingPersonPlugin uses <loop>false</loop> and stops at y=-0.50;
        # <actor> keeps <loop>true</loop> with a long final stand trajectory to avoid
        # Gazebo Jetty OGRE2 startup stalls on <actor><script><loop>false</loop>.
        worker_model = next(m for m in world.findall("model") if m.attrib["name"] == "walking_worker")
        plugin = worker_model.find("plugin")
        self.assertIsNotNone(plugin)
        self.assertEqual(plugin.findtext("loop"), "false")
        self.assertEqual(plugin.findtext("speed_mps"), "1.00")
        wps = [el.text.strip() for el in plugin.findall("waypoint")]
        self.assertEqual(len(wps), 3)
        self.assertTrue(wps[-1].startswith("6.500 -0.500 "))

        actor = world.find("actor")
        self.assertIsNotNone(actor)
        self.assertEqual(actor.findtext("./script/loop"), "true")
        trajs = actor.findall("./script/trajectory")
        self.assertGreaterEqual(len(trajs), 3)
        self.assertEqual(trajs[-1].attrib.get("type"), "stand")

        # --no-worker omits walking_worker and actor cleanly.
        no_worker_sdf = wf_gen.render_tight_corner_sdf(include_worker=False)
        self.assertNotIn("walking_worker", no_worker_sdf)
        self.assertNotIn("<actor", no_worker_sdf)


if __name__ == "__main__":
    unittest.main()
