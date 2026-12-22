#!/usr/bin/env python3
"""Unit and geometry verification for the three deterministic D1 crossing scenes (A, B, C)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[2]
GEN_DIR = REPO / "scripts" / "generators"
WORLDS_DIR = REPO / "worlds" / "human_interaction"
sys.path.insert(0, str(GEN_DIR))
import d1_crossing_scenes_gen as gen  # noqa: E402


class D1CrossingScenesTests(unittest.TestCase):
    def test_all_three_scenes_exist_and_match_generator(self) -> None:
        for sid in gen.SCENE_SPECS:
            sdf_p = WORLDS_DIR / f"{sid}.sdf"
            meta_p = WORLDS_DIR / f"{sid}_route.json"
            self.assertTrue(sdf_p.is_file(), f"Missing {sdf_p}")
            self.assertTrue(meta_p.is_file(), f"Missing {meta_p}")
            self.assertEqual(sdf_p.read_text(encoding="utf-8"), gen.render_d1_scene_sdf(sid))
            self.assertEqual(
                json.loads(meta_p.read_text(encoding="utf-8")),
                gen.build_d1_scene_metadata(sid),
            )

    def test_shell_matches_worker_follow_and_passes_primitive_and_spawn_checks(self) -> None:
        base_root = ET.fromstring((WORLDS_DIR / "worker_follow.sdf").read_text(encoding="utf-8"))
        base_static = sorted(
            m.attrib["name"]
            for m in base_root.findall("./world/model")
            if m.attrib.get("name") != "walking_worker"
        )
        for sid in gen.SCENE_SPECS:
            sdf_p = WORLDS_DIR / f"{sid}.sdf"
            root = ET.fromstring(sdf_p.read_text(encoding="utf-8"))
            self.assertEqual(root.find("./world").attrib["name"], "worker_follow")
            cur_static = sorted(
                m.attrib["name"]
                for m in root.findall("./world/model")
                if m.attrib.get("name") not in ("walking_worker", "second_worker")
            )
            self.assertEqual(cur_static, base_static, f"Static map shell diverged in {sid}")

            # Verify scoring-only person_truth tag and stable identity
            txt = sdf_p.read_text(encoding="utf-8")
            self.assertIn("<publish_truth>true</publish_truth>", txt)
            self.assertIn("<truth_id>walking_worker</truth_id>", txt)

            # Primitive check
            p_prim = subprocess.run(
                [sys.executable, "-B", str(REPO / "scripts/checks/check_world_primitives.py"), str(sdf_p)],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_prim.returncode, 0, p_prim.stdout + p_prim.stderr)

            # Spawn-inside-outline clearance check for trolley_cart at (0, -4)
            p_clr = subprocess.run(
                [
                    sys.executable, "-B", str(REPO / "scripts/runtime/check_actor_spawn_clearance.py"),
                    "--world-sdf", str(sdf_p),
                    "--robot-model-yaml", str(REPO / "models/trolley_cart/model.yaml"),
                    "--spawn-x", "0.0", "--spawn-y", "-4.0", "--spawn-yaw", "0.0",
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(p_clr.returncode, 0, p_clr.stdout + p_clr.stderr)

    def test_scene_a_b_c_kinematics_and_blind_sector(self) -> None:
        # Scene A: crosses at x=7 from y=-5.8 to y=-4.0, pauses 8 s, resumes to y=-2.0
        meta_a = gen.build_d1_scene_metadata("d1_crossing_a_stop_resume")
        sch_a = meta_a["walking_worker"]["schedule"]
        self.assertEqual((sch_a[0]["x_m"], sch_a[0]["y_m"]), (7.0, -5.8))
        self.assertEqual((sch_a[1]["x_m"], sch_a[1]["y_m"], sch_a[1]["pause_s"]), (7.0, -4.0, 8.0))
        self.assertEqual((sch_a[2]["x_m"], sch_a[2]["y_m"]), (7.0, -2.0))

        # Scene B: event-triggered stationary pivot at x=7; starts 1.8 m outside sweep, walks >1.0 s into
        # swept outline (front edge at y=-4.475 < 0.488 m corner sweep / 0.51 m CP disk) with >=45 mm static
        # clearance to a braked south-facing nose (y=-4.43), then exits east without crossing (7,-4).
        meta_b = gen.build_d1_scene_metadata("d1_crossing_b_enter_turn_sweep")
        sch_b = meta_b["walking_worker"]["schedule_after_trigger"]
        trig_b = meta_b["walking_worker"]["event_trigger"]
        self.assertIsNotNone(trig_b)
        self.assertGreater(trig_b["trigger_robot_min_abs_yaw_rate_rad_s"], 0.0)
        self.assertGreater(trig_b["trigger_robot_max_speed_mps"], 0.0)
        self.assertGreater(trig_b["trigger_hold_s"], 0.0)
        self.assertGreater(abs(sch_b[0]["y_m"] - (-4.0)), 1.5)
        approach_s = sch_b[1]["arrive_sim_s"] - sch_b[0]["depart_sim_s"]
        self.assertGreater(approach_s, 1.0)
        front_edge_dist = abs((sch_b[1]["y_m"] + 0.175) - (-4.0))
        self.assertLess(front_edge_dist, 0.488)
        self.assertGreater(front_edge_dist, 0.45)  # >=20 mm clearance beyond 0.43 m south-facing nose
        self.assertGreater(sch_b[2]["x_m"], 8.0)   # exits east rather than walking through (7,-4)
        sdf_b_txt = (WORLDS_DIR / "d1_crossing_b_enter_turn_sweep.sdf").read_text(encoding="utf-8")
        self.assertIn("<trigger_robot_min_abs_yaw_rate_rad_s>", sdf_b_txt)
        self.assertNotIn("<actor name=\"walking_worker_actor\"", sdf_b_txt)
        self.assertIn("torso_vis", sdf_b_txt)

        # Scene C: event-triggered at robot_x >= 6.2; starts visible front-left at (8.0,-3.05),
        # moves into rear blind pause at (5.0,-4.0) (>=1.6 m behind front LiDAR), pauses 8 s, emerges.
        meta_c = gen.build_d1_scene_metadata("d1_crossing_c_rear_blind_pause")
        sch_c = meta_c["walking_worker"]["schedule_after_trigger"]
        trig_c = meta_c["walking_worker"]["event_trigger"]
        self.assertIsNotNone(trig_c)
        self.assertGreaterEqual(trig_c["trigger_robot_min_x_m"], 6.0)
        self.assertGreater(sch_c[0]["x_m"], 7.5)
        self.assertLessEqual(sch_c[2]["x_m"], 5.0)
        self.assertAlmostEqual(sch_c[2]["y_m"], -4.0, places=2)
        self.assertEqual(sch_c[2]["pause_s"], 8.0)
        # Bearing from robot at trigger min_x (6.2, -4.0, yaw=0) with LiDAR at +0.417 -> (6.617, -4.0) to pause (5.0, -4.0) is 180 deg (blind)
        ang_deg = math.degrees(math.atan2(sch_c[2]["y_m"] - (-4.0), sch_c[2]["x_m"] - 6.617))
        self.assertGreater(abs(ang_deg), 150.0)
        # And walker start (8.0, -3.05) is well inside the front 168.8 deg scanner when robot is at x=6.2
        start_ang_deg = math.degrees(math.atan2(sch_c[0]["y_m"] - (-4.0), sch_c[0]["x_m"] - 6.617))
        self.assertLess(abs(start_ang_deg), 60.0)
        sdf_c_txt = (WORLDS_DIR / "d1_crossing_c_rear_blind_pause.sdf").read_text(encoding="utf-8")
        self.assertIn("<trigger_robot_min_x_m>", sdf_c_txt)
        self.assertNotIn("<actor name=\"walking_worker_actor\"", sdf_c_txt)
        self.assertIn("torso_vis", sdf_c_txt)

    def test_scene_d_e_and_parameterized_cli_overrides(self) -> None:
        # Scene D: two distinct 3D pedestrians both publishing truth on shared worker_follow map shell.
        meta_d = gen.build_d1_scene_metadata("d1_crossing_d_two_people")
        self.assertIn("second_worker", meta_d)
        sdf_d_txt = (WORLDS_DIR / "d1_crossing_d_two_people.sdf").read_text(encoding="utf-8")
        self.assertIn("<truth_id>walking_worker</truth_id>", sdf_d_txt)
        self.assertIn("<truth_id>second_worker</truth_id>", sdf_d_txt)
        self.assertIn("human_actor_worker_hivis/walk.dae", sdf_d_txt)
        self.assertIn("human_actor_worker_blue/walk.dae", sdf_d_txt)

        # Scene E: pauses off-center at (7.0, -1.65) against north pallet rack (y = -1.0, 0.65 m rear gap).
        meta_e = gen.build_d1_scene_metadata("d1_crossing_e_wall_pause")
        sch_e = meta_e["walking_worker"]["schedule_after_trigger"]
        self.assertAlmostEqual(sch_e[1]["x_m"], 7.0, places=2)
        self.assertAlmostEqual(sch_e[1]["y_m"], -1.65, places=2)
        self.assertAlmostEqual(sch_e[1]["pause_s"], 6.0, places=2)

        # Parameterized pause_s, walk_speed_mps, and opt-in use_3d_actor overrides work cleanly.
        meta_custom = gen.build_d1_scene_metadata(
            "d1_crossing_a_stop_resume", start_delay_s=20.5, pause_s=3.2, walk_speed_mps=0.55
        )
        sch_custom = meta_custom["walking_worker"]["schedule"]
        self.assertAlmostEqual(sch_custom[0]["pause_s"], 20.5, places=3)
        self.assertAlmostEqual(sch_custom[1]["pause_s"], 3.2, places=3)
        self.assertAlmostEqual(meta_custom["walking_worker"]["speed_mps"], 0.55, places=3)
        sdf_b_3d = gen.render_d1_scene_sdf("d1_crossing_b_enter_turn_sweep", use_3d_actor=True)
        self.assertIn("<actor name=\"walking_worker_actor\"", sdf_b_3d)
        with self.assertRaises(ValueError):
            gen.render_d1_scene_sdf("d1_crossing_a_stop_resume", walk_speed_mps=0.0)
        with self.assertRaises(ValueError):
            gen.render_d1_scene_sdf("d1_crossing_a_stop_resume", pause_s=-1.0)


if __name__ == "__main__":
    unittest.main()
