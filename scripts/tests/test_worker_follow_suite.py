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
        self.assertTrue((MODELS_DIR / "human_actor_bystander" / "human_actor_bystander.png").is_file())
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

    def test_all_realistic_f_and_e_and_s6_scenes_match_generator_and_pass_guards(self) -> None:
        # Commit 85911e9 added E10 right, E11 center/offset, and E12 5s/10s (21 -> 25 scenes).
        self.assertEqual(len(suite.REALISTIC_SCENES), 25)
        for key in suite.REALISTIC_SCENES:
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
            self.assertIn("ceiling_blobs", raw, key)
            self.assertIn("libContactMonitorPlugin.so", raw, key)
            self.assertIn("<publish_truth>true</publish_truth>", raw, key)
            self.assertIn("<actor_nominal_walk_speed_mps>1.20</actor_nominal_walk_speed_mps>", raw, key)
            self.assertIn("<actor_z_offset_m>0.0000</actor_z_offset_m>", raw, key)
            # Realistic lit ceiling stays light-grey for color camera_4 (< 175 IR knee for camera_0).
            self.assertIn("0.60 0.62 0.65 1", raw, key)

    def test_e10_e11_e12_new_worker_follow_scenes_geometry(self) -> None:
        # E10: 5 m aisle, close pass on RIGHT side at exact y = -0.55 m (msg_8f2db6a880a4), never overlapping standing cart.
        meta = json.loads((WORLDS_DIR / "worker_follow_e10_close_pass_right_route.json").read_text(encoding="utf-8"))
        self.assertEqual(meta["aisle_width_m"], 5.0)
        self.assertAlmostEqual(meta["pass_centerline_offset_y_m"], -0.55, places=4)
        self.assertEqual(meta["turnaround_pause_s"], 2.0)
        self.assertIn("survey_way", meta)

        # E11: 3 m aisle, 16 m walk at 1.5 m/s, distinct blocker triggered on true cart X, 4 s stop, 0 / 0.40 m offset.
        for key, exp_y in (("e11_stop_ahead_center", 0.00), ("e11_stop_ahead_offset", 0.40)):
            meta = json.loads((WORLDS_DIR / f"worker_follow_{key}_route.json").read_text(encoding="utf-8"))
            self.assertEqual(meta["aisle_width_m"], 3.0)
            self.assertGreaterEqual(meta["straight_length_m"], 12.0)
            self.assertAlmostEqual(meta["blocker_stop_xy_m"][1], exp_y, places=4)
            self.assertEqual(meta["blocker_pause_s"], 4.0)
            self.assertIn("trigger_robot_min_x_m", meta["blocker_trigger"])
            actors = {p["actor"] for p in meta["people"]}
            self.assertEqual(len(actors), 2)

        # E12: 3 m aisle, solid 2.4 m tall occluder bay hides worker fully for 5 s / 10 s, then re-emerges.
        for key, exp_h in (("e12_long_loss_5s", 5.0), ("e12_long_loss_10s", 10.0)):
            meta = json.loads((WORLDS_DIR / f"worker_follow_{key}_route.json").read_text(encoding="utf-8"))
            self.assertEqual(meta["aisle_width_m"], 3.0)
            self.assertEqual(meta["target_hidden_s"], exp_h)
            self.assertGreaterEqual(meta["occluder_bay"]["height_m"], 2.4)
            self.assertIn("survey_way", meta)

    def test_six_diverse_human_actors_and_e7_non_twin_pairs(self) -> None:
        all_actor_dirs = (
            "human_actor",
            "human_actor_bystander",
            "human_actor_worker_hivis",
            "human_actor_worker_blue",
            "human_actor_worker_slate",
            "human_actor_worker_olive",
            "human_actor_uniform_a",
            "human_actor_uniform_b",
        )
        ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
        textures = {}
        meshes = {}
        tex_filenames: set[str] = set()
        mat_names: set[str] = set()
        eff_ids: set[str] = set()
        for d in all_actor_dirs:
            mdir = MODELS_DIR / d
            expected_png = "MaleVisitor.png" if d == "human_actor" else f"{d}.png"
            self.assertTrue((mdir / "walk.dae").is_file(), d)
            self.assertTrue((mdir / "stand.dae").is_file(), d)
            self.assertTrue((mdir / expected_png).is_file(), f"{d} missing {expected_png}")
            if d != "human_actor":
                self.assertFalse((mdir / "MaleVisitor.png").exists(), f"{d} must not keep duplicate MaleVisitor.png")
            textures[d] = (mdir / expected_png).read_bytes()
            meshes[d] = (mdir / "stand.dae").read_bytes()
            for dae_name in ("walk.dae", "stand.dae"):
                root = ET.parse(mdir / dae_name).getroot()
                init_from = root.find(".//c:library_images/c:image/c:init_from", ns)
                mat_el = root.find(".//c:library_materials/c:material", ns)
                eff_el = root.find(".//c:library_effects/c:effect", ns)
                poly_el = root.find(".//c:polylist", ns)
                im_el = root.find(".//c:instance_material", ns)
                self.assertIsNotNone(init_from, f"{d}/{dae_name}")
                self.assertEqual(init_from.text.strip(), expected_png, f"{d}/{dae_name}")
                self.assertIsNotNone(mat_el, f"{d}/{dae_name}")
                self.assertIsNotNone(eff_el, f"{d}/{dae_name}")
                self.assertEqual(poly_el.attrib.get("material"), mat_el.attrib.get("id"), f"{d}/{dae_name}")
                self.assertEqual(im_el.attrib.get("target"), f"#{mat_el.attrib.get('id')}", f"{d}/{dae_name}")
                if dae_name == "walk.dae":
                    tex_filenames.add(init_from.text.strip())
                    mat_names.add(mat_el.attrib.get("name", ""))
                    eff_ids.add(eff_el.attrib.get("id", ""))
        # All 8 actor folders must have unique texture filenames, material names, and effect IDs
        # so OGRE2 never reuses the first loaded actor's clothes on another actor in the same scene.
        self.assertEqual(len(tex_filenames), 8)
        self.assertEqual(len(mat_names), 8)
        self.assertEqual(len(eff_ids), 8)
        self.assertEqual(len(set(textures.values())), 8)
        self.assertNotEqual(meshes["human_actor_worker_blue"], meshes["human_actor_worker_slate"])
        self.assertNotEqual(meshes["human_actor_uniform_a"], meshes["human_actor_uniform_b"])

    def test_e2_e9_s6_event_triggers_keep_3d_actors(self) -> None:
        for fname, trig_tag in (
            ("worker_follow_e2_brief_passer.sdf", "trigger_robot_min_x_m"),
            ("worker_follow_e9_turn_stepin.sdf", "trigger_robot_min_abs_yaw_rate_rad_s"),
            ("worker_follow_s6_round_trip.sdf", "trigger_robot_min_y_m"),
        ):
            root = ET.parse(WORLDS_DIR / fname).getroot()
            self.assertIsNotNone(root.find(f".//plugin/{trig_tag}"), fname)
            actors = root.findall(".//world/actor")
            self.assertGreaterEqual(len(actors), 2, f"{fname} must keep 3D <actor> for triggered passers")


if __name__ == "__main__":
    unittest.main()
