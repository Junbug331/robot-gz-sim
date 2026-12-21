#!/usr/bin/env python3
"""Unit tests for the 6 Smart-Cart worker-follow evaluation scenes."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
CHECKS_DIR = SCRIPTS_ROOT / "checks"
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
WORLDS_DIR = SCRIPTS_ROOT.parent / "worlds" / "human_interaction"
MODELS_DIR = SCRIPTS_ROOT.parent / "models"
for _p in (str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import worker_follow_suite_gen as suite  # noqa: E402


class WorkerFollowSuiteTests(unittest.TestCase):
    def test_all_six_scenes_match_generator_and_pass_primitive_guard(self) -> None:
        for key in suite.SCENES:
            expected_sdf, expected_meta = suite.build_scene(key)
            sdf_path = WORLDS_DIR / expected_meta["world"]
            json_path = WORLDS_DIR / expected_meta["world"].replace(".sdf", "_route.json")
            self.assertTrue(sdf_path.is_file(), f"missing {sdf_path}")
            self.assertTrue(json_path.is_file(), f"missing {json_path}")
            self.assertEqual(sdf_path.read_text(encoding="utf-8"), expected_sdf, key)
            self.assertEqual(json.loads(json_path.read_text(encoding="utf-8")), expected_meta, key)

            count, violations = check_world_primitives.inspect_sdf_collisions(str(sdf_path))
            self.assertGreaterEqual(count, 6, key)
            self.assertEqual(violations, [], f"{key} violations: {violations}")
            raw = sdf_path.read_text(encoding="utf-8")
            self.assertNotIn("http://", raw, key)
            self.assertNotIn("https://", raw, key)
            self.assertNotIn("fuel.gazebosim.org", raw, key)
            self.assertIn("ceiling_blobs", raw, f"{key} missing ceiling markers")
            self.assertIn("<publish_truth>true</publish_truth>", raw, f"{key} missing person truth")

    def test_speed_change_exact_15s_dwell_and_4s_fast_burst(self) -> None:
        sdf_path = WORLDS_DIR / "worker_follow_speed_change.sdf"
        root = ET.parse(sdf_path).getroot()
        actor = root.find(".//world/actor[@name='walking_worker_actor']")
        self.assertIsNotNone(actor)
        durs = []
        for traj in actor.findall("./script/trajectory"):
            ttype = traj.attrib["type"]
            times = [float(w.findtext("./time") or "0") for w in traj.findall("./waypoint")]
            durs.append((ttype, round(times[-1] - times[0], 3)))
        self.assertEqual(durs[:4], [("stand", 15.0), ("walk", 5.0), ("walk", 4.0), ("walk", 8.0)])

    def test_temp_blockage_enters_after_worker_passes_and_retracts_cleanly(self) -> None:
        meta = json.loads((WORLDS_DIR / "worker_follow_temp_blockage_route.json").read_text(encoding="utf-8"))
        tb = meta["temporary_blockage"]
        self.assertGreater(tb["enter_start_sim_s"], tb["worker_cross_x_sim_s"] + 0.5)
        self.assertLessEqual(tb["residual_gap_per_side_m"], 0.10)
        self.assertGreater(tb["fully_removed_sim_s"], tb["fully_blocked_sim_s"][1])

    def test_bend_90_inside_obstacle_geometry_and_onward_travel(self) -> None:
        meta = json.loads((WORLDS_DIR / "worker_follow_bend_90_inside_obstacle_route.json").read_text(encoding="utf-8"))
        self.assertAlmostEqual(meta["aisle_width_m"], 1.80, places=3)
        self.assertAlmostEqual(meta["bend_angle_deg"], 90.0, places=3)
        self.assertGreaterEqual(meta["onward_travel_m"], 6.0)
        obs = meta["inner_bend_obstacle"]
        self.assertEqual(obs["size_xyz_m"][:2], [0.60, 0.60])
        self.assertEqual(obs["flush_inner_corner_xy_m"], [7.10, -0.90])

    def test_crossing_bystander_has_distinct_clothing_asset_and_two_truth_ids(self) -> None:
        self.assertTrue((MODELS_DIR / "human_actor_bystander" / "MaleVisitor.png").is_file())
        self.assertTrue((MODELS_DIR / "human_actor_bystander" / "walk.dae").is_file())
        root = ET.parse(WORLDS_DIR / "worker_follow_crossing_bystander.sdf").getroot()
        actors = {a.attrib["name"]: (a.findtext("./skin/filename") or "").strip() for a in root.findall(".//world/actor")}
        self.assertIn("human_actor/walk.dae", actors["walking_worker_actor"])
        self.assertIn("human_actor_bystander/walk.dae", actors["bystander_crossing_actor"])
        self.assertNotEqual(actors["walking_worker_actor"], actors["bystander_crossing_actor"])
        truth_ids = [el.text.strip() for el in root.findall(".//plugin/truth_id") if el.text]
        self.assertEqual(sorted(truth_ids), ["bystander_1", "target_worker"])

    def test_pillar_occlusion_measured_duration_within_target_band(self) -> None:
        meta = json.loads((WORLDS_DIR / "worker_follow_pillar_occlusion_route.json").read_text(encoding="utf-8"))
        self.assertEqual(meta["pillar"]["size_xyz_m"][:2], [0.60, 0.60])
        self.assertTrue(meta["pillar"]["lidar_visible"])
        occ = meta["measured_geometric_occlusion"]
        for k, dur in occ.items():
            self.assertGreaterEqual(dur, 1.0, f"{k}={dur} < 1.0 s")
            self.assertLessEqual(dur, 1.5, f"{k}={dur} > 1.5 s")


if __name__ == "__main__":
    unittest.main()
