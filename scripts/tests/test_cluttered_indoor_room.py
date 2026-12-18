#!/usr/bin/env python3
"""Offline contract and geometry clearance tests for worlds/basic/cluttered_indoor_room.sdf."""
from __future__ import annotations

import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SIM_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SIM_ROOT / "scripts" / "generators"))

import cluttered_indoor_room_gen as gen  # noqa: E402


def _point_to_box_2d_dist(
    world_px: float,
    world_py: float,
    box: gen.BoxObstacle,
) -> float:
    dx = world_px - box.world_x_m
    dy = world_py - box.world_y_m
    c = math.cos(-box.world_yaw_rad)
    s = math.sin(-box.world_yaw_rad)
    local_x = c * dx - s * dy
    local_y = s * dx + c * dy
    ex = max(0.0, abs(local_x) - 0.5 * box.size_x_m)
    ey = max(0.0, abs(local_y) - 0.5 * box.size_y_m)
    return math.hypot(ex, ey)


def _min_clearance_at_point(
    world_px: float,
    world_py: float,
    boxes: list[gen.BoxObstacle],
    cyls: list[gen.CylinderObstacle],
    z_max_m: float = 0.70,
) -> tuple[float, str]:
    best = 1e9
    nearest = ""
    for b in boxes:
        if not b.collides:
            continue
        # Only obstacles below robot top (z <= z_max_m) restrict robot base motion.
        if (b.world_z_m - 0.5 * b.size_z_m) > z_max_m:
            continue
        d = _point_to_box_2d_dist(world_px, world_py, b)
        if d < best:
            best, nearest = d, b.name
    for cy in cyls:
        if not cy.collides:
            continue
        if (cy.world_z_m - 0.5 * cy.length_m) > z_max_m:
            continue
        d = max(0.0, math.hypot(world_px - cy.world_x_m, world_py - cy.world_y_m) - cy.radius_m)
        if d < best:
            best, nearest = d, cy.name
    return best, nearest


class ClutteredIndoorRoomTests(unittest.TestCase):
    def test_checked_in_files_match_generator(self) -> None:
        proc = subprocess.run(
            [sys.executable, str(SIM_ROOT / "scripts/generators/cluttered_indoor_room_gen.py"), "--check"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_primitive_audit_passes(self) -> None:
        proc = subprocess.run(
            [
                sys.executable,
                str(SIM_ROOT / "scripts/checks/check_world_primitives.py"),
                str(SIM_ROOT / "worlds/basic/cluttered_indoor_room.sdf"),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_multipass_route_and_spin_bay_clearance(self) -> None:
        boxes, cyls = gen.build_room_geometry()
        meta = gen.build_multipass_route()
        wps = meta["multipass_route"]
        self.assertGreaterEqual(len(wps), 12)

        # Spawn / central spin bay must allow full 360-deg rotation with wide margin (>= 0.80 m).
        d_spawn, near_spawn = _min_clearance_at_point(0.0, 0.0, boxes, cyls)
        self.assertGreaterEqual(d_spawn, 0.80, f"spawn clearance {d_spawn:.3f} m limited by {near_spawn}")

        # Every sampled point along every route segment must stay >= 0.70 m from all floor obstacles.
        worst = (1e9, "", 0.0, 0.0)
        for i in range(len(wps) - 1):
            x0, y0 = wps[i]["world_x_m"], wps[i]["world_y_m"]
            x1, y1 = wps[i + 1]["world_x_m"], wps[i + 1]["world_y_m"]
            steps = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / 0.05)))
            for k in range(steps + 1):
                a = k / float(steps)
                px = x0 + a * (x1 - x0)
                py = y0 + a * (y1 - y0)
                d, near = _min_clearance_at_point(px, py, boxes, cyls)
                if d < worst[0]:
                    worst = (d, near, px, py)
        self.assertGreaterEqual(
            worst[0],
            0.70,
            f"route clearance {worst[0]:.3f} m at ({worst[2]:.2f}, {worst[3]:.2f}) limited by {worst[1]}",
        )

    def test_dense_lidar_slice_and_world_discovery(self) -> None:
        boxes, cyls = gen.build_room_geometry()
        lidar_hits = sum(
            1 for b in boxes if b.collides and (b.world_z_m - 0.5 * b.size_z_m) <= 0.135 <= (b.world_z_m + 0.5 * b.size_z_m)
        ) + sum(
            1 for c in cyls if c.collides and (c.world_z_m - 0.5 * c.length_m) <= 0.135 <= (c.world_z_m + 0.5 * c.length_m)
        )
        self.assertGreaterEqual(lidar_hits, 50, f"expected dense indoor clutter (>=50 LiDAR objects), got {lidar_hits}")

        with tempfile.TemporaryDirectory() as td:
            out_pcd = Path(td) / "cluttered_room_2d.pcd"
            proc = subprocess.run(
                [
                    sys.executable,
                    str(SIM_ROOT / "scripts/generators/generate_world_map.py"),
                    "--world",
                    str(SIM_ROOT / "worlds/basic/cluttered_indoor_room.sdf"),
                    "--slice-z",
                    "0.135",
                    "--write-map",
                    str(out_pcd),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertTrue(out_pcd.is_file() and out_pcd.stat().st_size > 10000)

        res = subprocess.run(
            ["bash", str(SIM_ROOT / "scripts/run_gazebo_sim.sh"), "--resolve-world", "cluttered_indoor_room.sdf"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertTrue(res.stdout.strip().endswith("/worlds/basic/cluttered_indoor_room.sdf"), res.stdout)


if __name__ == "__main__":
    unittest.main()
