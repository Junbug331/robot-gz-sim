#!/usr/bin/env python3
"""Unit tests for the self-contained walking-person world (worker_follow.sdf)."""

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
for _p in (str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import worker_follow_world_gen as gen  # noqa: E402


class WorkerFollowWorldTests(unittest.TestCase):
    def test_generated_files_match_generator_deterministically(self) -> None:
        sdf_path = WORLDS_DIR / "worker_follow.sdf"
        json_path = WORLDS_DIR / "worker_follow_route.json"
        self.assertTrue(sdf_path.is_file(), f"missing {sdf_path}")
        self.assertTrue(json_path.is_file(), f"missing {json_path}")
        self.assertEqual(sdf_path.read_text(encoding="utf-8"), gen.render_worker_follow_sdf())
        self.assertEqual(
            json.loads(json_path.read_text(encoding="utf-8")),
            gen.build_route_metadata(),
        )

    def test_passes_world_primitives_guard_with_offline_human_actors_only(self) -> None:
        sdf_path = WORLDS_DIR / "worker_follow.sdf"
        count, violations = check_world_primitives.inspect_sdf_collisions(str(sdf_path))
        self.assertGreaterEqual(count, 20)
        self.assertEqual(violations, [], f"unexpected primitive violations: {violations}")
        raw = sdf_path.read_text(encoding="utf-8")
        self.assertNotIn("<uri>", raw)
        self.assertNotIn("<mesh>", raw)
        self.assertNotIn("http://", raw)
        self.assertNotIn("https://", raw)
        self.assertNotIn("fuel.gazebosim.org", raw)

        root = ET.parse(sdf_path).getroot()
        actors = {a.attrib["name"]: a for a in root.findall(".//world/actor")}
        self.assertIn("walking_worker_actor", actors)
        self.assertIn("bystander_worker_actor", actors)
        for aname, actor in actors.items():
            skin_fn = (actor.findtext("./skin/filename") or "").strip()
            self.assertEqual(skin_fn, gen.HUMAN_ACTOR_WALK_URI, aname)
            anims = [(el.attrib["name"], (el.findtext("./filename") or "").strip(), (el.findtext("./interpolate_x") or "").strip())
                     for el in actor.findall("./animation")]
            self.assertEqual(
                anims,
                [
                    ("walk", gen.HUMAN_ACTOR_WALK_URI, "false"),
                    ("stand", gen.HUMAN_ACTOR_STAND_URI, "false"),
                ],
                aname,
            )

        # Verify walking_worker_actor total scripted loop duration matches worker_follow_route.json,
        # and walk trajectories emit dense uniform linear waypoints (avoiding 2-point cubic spline drift).
        walk_actor = actors["walking_worker_actor"]
        total_s = 0.0
        for traj in walk_actor.findall("./script/trajectory"):
            wps = traj.findall("./waypoint")
            times = [float(wp.findtext("./time") or "0") for wp in wps]
            if traj.attrib.get("type") == "stand":
                self.assertEqual(len(times), 2)
            else:
                dur = times[-1] - times[0]
                if dur > gen.ACTOR_WALK_MAX_SUBSEGMENT_S:
                    self.assertGreaterEqual(len(times), 3)
                dts = [times[i + 1] - times[i] for i in range(len(times) - 1)]
                for dt in dts:
                    self.assertLessEqual(dt, gen.ACTOR_WALK_MAX_SUBSEGMENT_S + 1e-3)
                    self.assertAlmostEqual(dt, dts[0], places=2)
                xs = [float((wp.findtext("./pose") or "0").split()[0]) for wp in wps]
                ys = [float((wp.findtext("./pose") or "0").split()[1]) for wp in wps]
                step_dists = [math.hypot(xs[i + 1] - xs[i], ys[i + 1] - ys[i]) for i in range(len(xs) - 1)]
                for d in step_dists:
                    self.assertAlmostEqual(d, step_dists[0], places=2)
            total_s += times[-1] - times[0]
        route_period = gen.build_route_metadata()["walking_worker"]["total_period_s"]
        self.assertAlmostEqual(total_s, route_period, places=2)

    def test_walking_worker_legs_visible_to_2d_lidar_and_plugin_configured(self) -> None:
        sdf_path = WORLDS_DIR / "worker_follow.sdf"
        root = ET.parse(sdf_path).getroot()
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}
        self.assertIn("walking_worker", models)
        self.assertIn("bystander_worker", models)
        # Worker models are collision-only; realistic visuals come from paired <actor>s.
        self.assertEqual(models["walking_worker"].findall(".//visual"), [])
        self.assertEqual(models["bystander_worker"].findall(".//visual"), [])

        walker = models["walking_worker"]
        plugin = walker.find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        self.assertIsNotNone(plugin, "walking_worker missing WalkingPersonPlugin")
        self.assertEqual(plugin.attrib.get("filename"), "libWalkingPersonPlugin.so")
        waypoints = plugin.findall("./waypoint")
        self.assertEqual(len(waypoints), len(gen.WALK_WAYPOINTS))

        # Check both leg cylinders intersect all 2D LiDAR scan planes (0.12 m - 0.21 m) with clear lateral gap.
        links = {l.attrib["name"]: l for l in walker.findall("./link")}
        leg_ys = []
        for leg_name in ("left_leg", "right_leg"):
            link = links[leg_name]
            link_pose = [float(v) for v in link.findtext("./pose").split()]
            col = link.find("./collision")
            col_pose = [float(v) for v in col.findtext("./pose").split()]
            cyl = col.find("./geometry/cylinder")
            r = float(cyl.findtext("./radius"))
            length = float(cyl.findtext("./length"))
            z_center = link_pose[2] + col_pose[2]
            z_min = z_center - 0.5 * length
            z_max = z_center + 0.5 * length
            self.assertLess(z_min, 0.10, f"{leg_name} bottom too high for low 2D LiDAR")
            self.assertGreater(z_max, 0.30, f"{leg_name} top too low for 2D LiDAR")
            self.assertGreater(z_min, 0.0, f"{leg_name} clips ground plane")
            leg_ys.append((link_pose[1] + col_pose[1], r))
        gap_m = abs(leg_ys[0][0] - leg_ys[1][0]) - (leg_ys[0][1] + leg_ys[1][1])
        self.assertGreaterEqual(gap_m, 0.05, "legs must stay separated at 2D LiDAR height")

    def test_robot_start_path_and_bystander_clearances(self) -> None:
        rx, ry, _, _ = gen.ROBOT_START_POSE
        wx0, wy0, _ = gen.WALK_WAYPOINTS[0]
        init_dist = math.hypot(wx0 - rx, wy0 - ry)
        self.assertGreaterEqual(init_dist, 1.5)
        self.assertLessEqual(init_dist, 2.5)

        bx, by, _, _ = gen.BYSTANDER_POSE
        # Bystander sits clearly beside the south straightaway (y=-4.0), inside hall walls.
        self.assertGreater(bx, gen.HALL_X_MIN_M + 1.0)
        self.assertLess(bx, gen.HALL_X_MAX_M - 1.0)
        self.assertGreater(by, gen.HALL_Y_MIN_M + 1.0)
        self.assertGreaterEqual(abs(by - wy0), 1.2)

        # Every waypoint stays >= 1.5 m clear of outer walls and the central island.
        for wx, wy, _ in gen.WALK_WAYPOINTS:
            self.assertGreaterEqual(wx - gen.HALL_X_MIN_M, 1.5)
            self.assertGreaterEqual(gen.HALL_X_MAX_M - wx, 1.5)
            self.assertGreaterEqual(wy - gen.HALL_Y_MIN_M, 1.5)
            self.assertGreaterEqual(gen.HALL_Y_MAX_M - wy, 1.5)
            in_island_x = gen.ISLAND_X_MIN_M - 1.5 < wx < gen.ISLAND_X_MAX_M + 1.5
            in_island_y = gen.ISLAND_Y_MIN_M - 1.5 < wy < gen.ISLAND_Y_MAX_M + 1.5
            self.assertFalse(in_island_x and in_island_y, f"waypoint ({wx},{wy}) too close to central island")

    def test_warehouse_racking_and_all_static_colliders_clear_aisles(self) -> None:
        sdf_path = WORLDS_DIR / "worker_follow.sdf"
        root = ET.parse(sdf_path).getroot()
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}
        for expected in (
            "worker_hall_walls",
            "warehouse_floor_markings",
            "central_pallet_racking",
            "perimeter_warehouse_racking",
        ):
            self.assertIn(expected, models, f"missing warehouse model {expected}")

        # Collect 2D AABBs of every static box/cylinder collider across the warehouse models.
        colliders: list[tuple[str, float, float, float, float]] = []
        for mname in ("worker_hall_walls", "central_pallet_racking", "perimeter_warehouse_racking"):
            for col in models[mname].findall(".//collision"):
                cname = f"{mname}/{col.attrib['name']}"
                pose = [float(v) for v in (col.findtext("./pose") or "0 0 0 0 0 0").split()]
                cx, cy = pose[0], pose[1]
                box = col.find("./geometry/box/size")
                cyl = col.find("./geometry/cylinder/radius")
                if box is not None:
                    sx, sy, _ = (float(v) for v in box.text.split())
                    hx, hy = 0.5 * sx, 0.5 * sy
                elif cyl is not None:
                    r = float(cyl.text)
                    hx, hy = r, r
                else:
                    continue
                colliders.append((cname, cx - hx, cx + hx, cy - hy, cy + hy))

        self.assertGreaterEqual(len(colliders), 20)

        def _min_dist_to_aabb(px: float, py: float, x0: float, x1: float, y0: float, y1: float) -> float:
            dx = max(x0 - px, 0.0, px - x1)
            dy = max(y0 - py, 0.0, py - y1)
            return math.hypot(dx, dy)

        # Robot start pose must have >= 1.40 m clearance from every static obstacle.
        rx, ry, _, _ = gen.ROBOT_START_POSE
        for cname, x0, x1, y0, y1 in colliders:
            d = _min_dist_to_aabb(rx, ry, x0, x1, y0, y1)
            self.assertGreaterEqual(d, 1.40, f"robot start too close to {cname} ({d:.2f} m)")

        # Bystander pose must have >= 0.70 m clearance from every static obstacle.
        bx, by, _, _ = gen.BYSTANDER_POSE
        for cname, x0, x1, y0, y1 in colliders:
            d = _min_dist_to_aabb(bx, by, x0, x1, y0, y1)
            self.assertGreaterEqual(d, 0.70, f"bystander too close to {cname} ({d:.2f} m)")

        # Every sampled point along the closed walking_worker loop must stay >= 1.40 m clear.
        wps = gen.WALK_WAYPOINTS
        for i in range(len(wps)):
            ax, ay, _ = wps[i]
            bx2, by2, _ = wps[(i + 1) % len(wps)]
            steps = max(2, int(math.ceil(math.hypot(bx2 - ax, by2 - ay) / 0.25)))
            for k in range(steps + 1):
                t = k / float(steps)
                px = ax + (bx2 - ax) * t
                py = ay + (by2 - ay) * t
                for cname, x0, x1, y0, y1 in colliders:
                    d = _min_dist_to_aabb(px, py, x0, x1, y0, y1)
                    self.assertGreaterEqual(d, 1.40, f"worker path ({px:.2f},{py:.2f}) too close to {cname} ({d:.2f} m)")


if __name__ == "__main__":
    unittest.main()
