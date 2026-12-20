#!/usr/bin/env python3
"""Offline geometry, SDF contract, continuous clearance, and verifier unit tests
for the 9 varied-shape passable worlds (3 robots x 3 geometries).
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[2]
GEN_DIR = REPO_ROOT / "scripts" / "generators"
CHECKS_DIR = REPO_ROOT / "scripts" / "checks"
WORLDS_DIR = REPO_ROOT / "worlds" / "passable_shapes"

for _p in (GEN_DIR, CHECKS_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

EXPECTED_ROBOTS = ("trolley_cart", "lifter_amr", "tb3_pi_omx")
EXPECTED_GEOMS = ("straight", "angled_box", "corner_90")


class TestPassableShapeWorlds(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        import generate_passable_shape_worlds as gen_mod  # noqa: E402
        import verify_passable_shape_worlds as ver_mod  # noqa: E402

        cls.gen = gen_mod
        cls.ver = ver_mod

    def test_robot_collision_projections_match_urdf_bounds(self) -> None:
        specs = {name: self.gen.build_robot_geometry_spec(name) for name in EXPECTED_ROBOTS}

        # trolley_cart: deck 0.750x0.450, front_module +0.440, handle +0.377, drive wheel spheres +-0.2295,
        # swivel casters (+-0.302, +-0.170) with trail 0.028 + radius 0.045 = 0.073 -> y_max = 0.243.
        tc = specs["trolley_cart"]
        self.assertAlmostEqual(tc.robot_x_min_m, -0.3750, places=4)
        self.assertAlmostEqual(tc.robot_x_max_m, 0.4400, places=4)
        self.assertAlmostEqual(tc.robot_y_min_m, -0.2430, places=4)
        self.assertAlmostEqual(tc.robot_y_max_m, 0.2430, places=4)
        self.assertAlmostEqual(tc.length_m, 0.8150, places=4)
        self.assertAlmostEqual(tc.width_m, 0.4860, places=4)
        self.assertAlmostEqual(tc.turn_radius_m, math.hypot(0.440, 0.095), places=4)

        # lifter_amr: 1.360 x 0.720 hull enclosing deck, rear box, drive wheels, and casters.
        la = specs["lifter_amr"]
        self.assertAlmostEqual(la.robot_x_min_m, -0.6800, places=4)
        self.assertAlmostEqual(la.robot_x_max_m, 0.6800, places=4)
        self.assertAlmostEqual(la.robot_y_min_m, -0.3600, places=4)
        self.assertAlmostEqual(la.robot_y_max_m, 0.3600, places=4)
        self.assertAlmostEqual(la.length_m, 1.3600, places=4)
        self.assertAlmostEqual(la.width_m, 0.7200, places=4)
        self.assertAlmostEqual(la.turn_radius_m, math.hypot(0.680, 0.360), places=4)

        # tb3_pi_omx: offset base [-0.197,+0.069], stowed OMX arm link3 (-0.20004) + open gripper (+0.07863),
        # drive wheel spheres at y=+-0.144 r=0.033 -> y=+-0.177.
        tb = specs["tb3_pi_omx"]
        self.assertLess(tb.robot_x_min_m, -0.1995)
        self.assertGreater(tb.robot_x_max_m, 0.0780)
        self.assertAlmostEqual(tb.robot_y_min_m, -0.1770, places=4)
        self.assertAlmostEqual(tb.robot_y_max_m, 0.1770, places=4)
        self.assertAlmostEqual(tb.width_m, 0.3540, places=4)
        self.assertAlmostEqual(tb.turn_radius_m, math.hypot(-0.197, 0.133), places=4)

    def test_all_nine_worlds_exist_match_manifest_and_pass_primitives_guard(self) -> None:
        manifest_path = WORLDS_DIR / "manifest.json"
        self.assertTrue(manifest_path.is_file(), f"missing manifest: {manifest_path}")
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        self.assertEqual(len(manifest["worlds"]), 9)

        seen_pairs: set[tuple[str, str]] = set()
        for entry in manifest["worlds"]:
            robot = entry["robot"]
            geom = entry["geometry"]
            seen_pairs.add((robot, geom))
            sdf_path = WORLDS_DIR / entry["sdf_filename"]
            meta_path = WORLDS_DIR / entry["meta_filename"]
            self.assertTrue(sdf_path.is_file(), f"missing SDF {sdf_path}")
            self.assertTrue(meta_path.is_file(), f"missing metadata {meta_path}")

            # Verify SHA-256 matches frozen manifest.
            actual_sha = hashlib.sha256(sdf_path.read_bytes()).hexdigest()
            self.assertEqual(actual_sha, entry["sdf_sha256"], f"SHA mismatch on {sdf_path.name}")

            # Verify XML parses cleanly, has ContactMonitorPlugin, wall heights >= 1.0 m, no mesh URIs.
            sdf_text = sdf_path.read_text(encoding="utf-8")
            self.assertIn("libContactMonitorPlugin.so", sdf_text)
            self.assertIn("gazebo_sim::ContactMonitorPlugin", sdf_text)
            self.assertIn("rig_pose_spec:", sdf_text)
            self.assertNotIn("<mesh>", sdf_text)

            root = ET.fromstring(sdf_text)
            world_el = root.find("world")
            self.assertIsNotNone(world_el)
            box_count = 0
            for col in world_el.findall(".//model/link/collision"):
                box_el = col.find("./geometry/box/size")
                if box_el is not None and box_el.text:
                    sx, sy, sz = [float(v) for v in box_el.text.split()]
                    self.assertGreater(sx, 0.0)
                    self.assertGreater(sy, 0.0)
                    self.assertGreaterEqual(sz, 1.0, f"wall height < 1.0 m in {sdf_path.name}")
                    box_count += 1
            self.assertGreaterEqual(box_count, 8)

            # Verify check_world_primitives.py accepts the SDF cleanly.
            proc = subprocess.run(
                [sys.executable, "-B", str(CHECKS_DIR / "check_world_primitives.py"), str(sdf_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, f"check_world_primitives failed on {sdf_path.name}: {proc.stderr}")

        expected_pairs = {(r, g) for r in EXPECTED_ROBOTS for g in EXPECTED_GEOMS}
        self.assertEqual(seen_pairs, expected_pairs)

    def test_all_nine_worlds_satisfy_geometric_spec_no_bypass_and_analytic_clearance(self) -> None:
        for robot_name in EXPECTED_ROBOTS:
            robot_spec = self.gen.build_robot_geometry_spec(robot_name)
            for geom_kind in EXPECTED_GEOMS:
                with self.subTest(robot=robot_name, geometry=geom_kind):
                    sdf_path = WORLDS_DIR / f"{robot_name}_{geom_kind}.sdf"
                    meta_path = WORLDS_DIR / f"{robot_name}_{geom_kind}_meta.json"
                    meta = json.loads(meta_path.read_text(encoding="utf-8"))
                    world_boxes = self.ver.parse_world_obstacle_boxes(sdf_path)

                    # Exact throat aperture W + 0.20 m and length >= max(2.0 m, 2*L).
                    self.assertAlmostEqual(meta["throat_width_m"], robot_spec.width_m + 0.20, places=4)
                    self.assertAlmostEqual(meta["throat_length_m"], max(2.0, 2.0 * robot_spec.length_m), places=4)

                    # Goal within 12.0 m of start (both Euclidean and reference path length).
                    sx = float(meta["start_pose"]["world_x_m"])
                    sy = float(meta["start_pose"]["world_y_m"])
                    gx = float(meta["goal_pose"]["world_x_m"])
                    gy = float(meta["goal_pose"]["world_y_m"])
                    euclid_m = math.hypot(gx - sx, gy - sy)
                    self.assertLessEqual(euclid_m, 12.0)
                    self.assertLessEqual(float(meta["reference_path_length_m"]), 12.0)

                    # Entry and exit full-body clearance >= L.
                    self.assertGreaterEqual(float(meta["entry_body_clearance_m"]), robot_spec.length_m - 1e-4)
                    self.assertGreaterEqual(float(meta["exit_body_clearance_m"]), robot_spec.length_m - 1e-4)

                    # Geometry-specific invariants.
                    if geom_kind == "corner_90":
                        bay_side = float(meta["turn_bay_side_m"])
                        self.assertGreaterEqual(bay_side, 2.0 * robot_spec.turn_radius_m + 0.20 - 1e-6)
                    if geom_kind == "angled_box":
                        self.assertAlmostEqual(float(meta["approach_angle_deg"]), 30.0, places=3)
                        # Verify direct straight line from start to throat hits the blocker box (no shortcut).
                        direct_hit = False
                        for step in range(1, 200):
                            frac = step / 200.0
                            px = sx + frac * (float(meta["throat_start_m"]) - sx)
                            if self.ver.compute_pose_surface_distance_m(
                                (px, 0.0), 0.0, robot_spec, world_boxes
                            ) <= 1e-6:
                                direct_hit = True
                                break
                        self.assertTrue(direct_hit, f"direct line not blocked in {sdf_path.name}")

                    # Verify outer perimeter is sealed (no bypass outside the room).
                    self.assertTrue(self.gen.verify_no_bypass(world_boxes, (sx, sy), (gx, gy)))

                    # Analytic reference trajectory must achieve >= 0.050 m continuous physical surface distance.
                    analytic_samples = self.gen.sample_reference_trajectory(meta, step_m=0.02, step_rad=0.03)
                    clearance = self.ver.compute_trajectory_surface_clearance(
                        analytic_samples, robot_spec, world_boxes
                    )
                    self.assertGreaterEqual(
                        clearance.min_continuous_surface_dist_m,
                        0.050,
                        f"{sdf_path.name} analytic min_continuous={clearance.min_continuous_surface_dist_m:.4f} m < 0.050 m",
                    )
                    # Complete body clears throat exit at final goal pose.
                    self.assertTrue(
                        self.ver.verify_complete_body_exit_clearance(
                            (gx, gy),
                            float(meta["goal_pose"]["world_yaw_rad"]),
                            robot_spec,
                            meta,
                        )
                    )

    def test_surface_distance_falsification_and_intersample_rotation_bound(self) -> None:
        robot_spec = self.gen.build_robot_geometry_spec("lifter_amr")
        sdf_path = WORLDS_DIR / "lifter_amr_straight.sdf"
        world_boxes = self.ver.parse_world_obstacle_boxes(sdf_path)

        # Centered inside 0.920 m throat with 0.720 m robot -> exact 0.100 m clearance.
        d_center = self.ver.compute_pose_surface_distance_m((3.0, 0.0), 0.0, robot_spec, world_boxes)
        self.assertAlmostEqual(d_center, 0.100, places=3)

        # Deliberately shifted into north throat wall (y = +0.15 m -> penetrates by 50 mm) -> 0.0 m.
        d_collide = self.ver.compute_pose_surface_distance_m((3.0, 0.15), 0.0, robot_spec, world_boxes)
        self.assertEqual(d_collide, 0.0)

        # Sparse samples with large rotation must tighten continuous lower bound strictly below discrete min.
        sparse_samples = [
            self.ver.TrajectorySample(0, 0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.5),
            self.ver.TrajectorySample(200_000_000, 200_000_000, 3.0, 0.0, 0.10, 0.0, 0.0, 0.5),
        ]
        res = self.ver.compute_trajectory_surface_clearance(sparse_samples, robot_spec, world_boxes)
        self.assertLess(res.min_continuous_surface_dist_m, res.min_discrete_surface_dist_m)

    def test_rtf_window_and_contact_fail_closed(self) -> None:
        # Healthy 1.0x RTF stream over 3 seconds.
        good_samples = [
            self.ver.TrajectorySample(i * 20_000_000, i * 20_000_000, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            for i in range(151)
        ]
        min_rtf, overall_rtf = self.ver.compute_min_1s_rtf(good_samples)
        self.assertAlmostEqual(min_rtf, 1.0, places=3)
        self.assertAlmostEqual(overall_rtf, 1.0, places=3)

        # Stream with a 1-second 0.80x dip must be caught by min_1s_rtf < 0.95 even if overall > 0.95.
        dip_samples = []
        sim_ns = 0
        wall_ns = 0
        for i in range(250):
            dip_samples.append(self.ver.TrajectorySample(sim_ns, wall_ns, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
            wall_ns += 20_000_000
            sim_ns += 16_000_000 if 50 <= i < 100 else 20_000_000
        min_rtf_dip, overall_rtf_dip = self.ver.compute_min_1s_rtf(dip_samples)
        self.assertLess(min_rtf_dip, 0.85)
        self.assertGreater(overall_rtf_dip, 0.95)

        # Missing contacts key must fail closed (contacts_available=False).
        missing_summary = self.ver.summarize_gt_contacts([{"sim_time_ns": 1000, "x": 0.0}], "trolley_cart")
        self.assertFalse(missing_summary["contacts_available"])

        # Real non-ground wall contact must be counted; ground/wheel contact filtered out.
        gt_frames = [
            {
                "sim_time_ns": 1000,
                "contact_seq": 1,
                "contact_count": 2,
                "contacts": [
                    {"self": "trolley_cart::left_wheel_link::collision", "other": "ground_plane::link::collision", "depth_m": 0.001},
                    {"self": "trolley_cart::base_link::deck_col", "other": "passable_walls::walls::wall_01_col", "depth_m": 0.004},
                ],
            }
        ]
        hit_summary = self.ver.summarize_gt_contacts(gt_frames, "trolley_cart")
        self.assertTrue(hit_summary["contacts_available"])
        self.assertEqual(hit_summary["non_ground_contacts"], 1)


if __name__ == "__main__":
    unittest.main()
