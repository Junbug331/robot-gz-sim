#!/usr/bin/env python3
"""Unit tests for client-agnostic scripts/generators/generate_fleet_config.py."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
import unittest

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_DIR = SCRIPT_DIR.parents[1]
GEN_SCRIPT = SIM_DIR / "scripts" / "generators" / "generate_fleet_config.py"
CHECKS_DIR = SIM_DIR / "scripts" / "checks"
if str(CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(CHECKS_DIR))

from check_fleet_config import load_fleet_file  # noqa: E402


def _run_gen(*args: str, cwd: str | Path = "/tmp") -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-IB", str(GEN_SCRIPT), *args],
        cwd=str(cwd),
        capture_output=True,
        text=True,
        timeout=20,
        check=False,
    )


class GenerateFleetConfigTests(unittest.TestCase):
    def test_script_executable_and_help_from_tmp(self) -> None:
        mode = GEN_SCRIPT.stat().st_mode
        self.assertTrue(bool(mode & stat.S_IXUSR), "generate_fleet_config.py must be executable (+x)")
        proc = _run_gen("--help", cwd="/tmp")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("usage:", proc.stdout.lower())

    def test_homogeneous_n1_n3_n5_valid_disjoint_and_collision_free(self) -> None:
        for count in (1, 3, 5):
            with self.subTest(count=count), tempfile.TemporaryDirectory(prefix=f"gen_hom_{count}_") as td:
                out_yaml = Path(td) / f"fleet_{count}.yaml"
                proc = _run_gen(
                    "--world", "calibration_room",
                    "--model", "trolley_cart",
                    "--count", str(count),
                    "--out", str(out_yaml),
                    "--json",
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                self.assertTrue(out_yaml.is_file())

                resolved = load_fleet_file(str(out_yaml), sim_dir=str(SIM_DIR), allow_single=(count == 1))
                self.assertEqual(len(resolved["robots"]), count)
                self.assertEqual(resolved["world_arg"], "basic/calibration_room.sdf")

                emitted_json = json.loads(proc.stdout)
                self.assertEqual(len(emitted_json["robots"]), count)

                expected_names = ["trolley_cart"] + [f"trolley_cart{k}" for k in range(2, count + 1)]
                self.assertEqual([r["name"] for r in resolved["robots"]], expected_names)

                seen_ports: set[int] = set()
                for idx, r in enumerate(resolved["robots"]):
                    self.assertEqual(r["port_base"], 26550 + idx * 100)
                    self.assertEqual(r["web_port"], 9091 + idx)
                    for p in r["active_ports"]:
                        self.assertNotIn(p, seen_ports)
                        seen_ports.add(p)

                # Verify pairwise spawn separation >= default 1.8 m.
                pts = [(r["spawn"]["x"], r["spawn"]["y"]) for r in resolved["robots"]]
                for i in range(len(pts)):
                    for j in range(i + 1, len(pts)):
                        dist = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
                        self.assertGreaterEqual(dist, 1.799, f"count={count} pair ({i},{j}) too close: {dist}")

                # N<=3 uses single row along Y (all x == 0); N=5 uses grid (multiple x rows).
                xs = {round(p[0], 4) for p in pts}
                if count <= 3:
                    self.assertEqual(xs, {0.0})
                else:
                    self.assertGreaterEqual(len(xs), 2)

    def test_heterogeneous_models_custom_names_origin_and_cameras(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gen_het_") as td:
            out_yaml = Path(td) / "mixed.yaml"
            proc = _run_gen(
                "--world", "vision_lidar_benchmark",
                "--models", "trolley_cart,trolley_cart,lifter_amr",
                "--names", "alpha,beta,gamma",
                "--origin", "1.0,-2.0,1.570796",
                "--spacing", "2.0",
                "--seed", "424242",
                "--out", str(out_yaml),
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            resolved = load_fleet_file(str(out_yaml), sim_dir=str(SIM_DIR))
            self.assertEqual(resolved["world_arg"], "vision_lidar/vision_lidar_benchmark.sdf")
            self.assertEqual(resolved["fleet_seed"], 424242)
            self.assertEqual([r["name"] for r in resolved["robots"]], ["alpha", "beta", "gamma"])
            self.assertEqual([r["model"] for r in resolved["robots"]], ["trolley_cart", "trolley_cart", "lifter_amr"])
            # Robot 0 starts at explicit --origin.
            self.assertAlmostEqual(resolved["robots"][0]["spawn"]["x"], 1.0, places=4)
            self.assertAlmostEqual(resolved["robots"][0]["spawn"]["y"], -2.0, places=4)
            self.assertAlmostEqual(resolved["robots"][0]["spawn"]["yaw"], 1.570796, places=4)

            # Camera options on camera-equipped models.
            cam_yaml = Path(td) / "cams.yaml"
            cam_proc = _run_gen(
                "--world", "vision_lidar/vision_lidar_benchmark.sdf",
                "--model", "trolley_cart",
                "--count", "3",
                "--enable-cameras",
                "--camera-width", "1280",
                "--camera-height", "720",
                "--camera-fps", "15",
                "--out", str(cam_yaml),
            )
            self.assertEqual(cam_proc.returncode, 0, cam_proc.stderr)
            cam_res = load_fleet_file(str(cam_yaml), sim_dir=str(SIM_DIR))
            for idx, r in enumerate(cam_res["robots"]):
                self.assertTrue(r["enable_cameras"])
                self.assertEqual((r["camera_width"], r["camera_height"], r["camera_fps"]), (1280, 720, 15))
                base = 26550 + idx * 100
                self.assertIn(base + 36, r["active_ports"])
                self.assertIn(base + 37, r["active_ports"])
                self.assertIn(base + 40, r["active_ports"])

    def test_explicit_poses_and_host_world_path(self) -> None:
        with tempfile.TemporaryDirectory(prefix="gen_pose_") as td:
            custom_world = Path(td) / "custom_floor.sdf"
            custom_world.write_text("<sdf version='1.9'><world name='custom'/></sdf>\n", encoding="utf-8")
            proc = _run_gen(
                "--world", str(custom_world),
                "--model", "trolley_cart",
                "--count", "2",
                "--poses", "-1.5,0.5,0.25;2.5,-0.5,-0.25",
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            raw = yaml.safe_load(proc.stdout)
            self.assertEqual(raw["world"], str(custom_world.resolve()))
            self.assertAlmostEqual(raw["robots"][0]["spawn"]["x"], -1.5, places=4)
            self.assertAlmostEqual(raw["robots"][1]["spawn"]["x"], 2.5, places=4)

    def test_refusals_for_invalid_inputs_poses_ports_and_models(self) -> None:
        bad_cases = (
            ("zero_count", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "0"]),
            ("too_many", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "33"]),
            ("unknown_world", ["--world", "no_such_world_xyz", "--model", "trolley_cart", "--count", "2"]),
            ("unknown_model", ["--world", "calibration_room", "--model", "no_such_model", "--count", "2"]),
            ("overlapping_poses", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "2", "--poses", "0,0,0;0.2,0,0"]),
            ("wrong_pose_count", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "3", "--poses", "0,0,0;2,0,0"]),
            ("small_spacing", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "2", "--spacing", "0.3"]),
            ("port_above_65535", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "2", "--port-base", "65500"]),
            ("port_above_ephemeral", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "2", "--port-base", "33000"]),
            ("port_below_1024", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "2", "--port-base", "500"]),
            ("small_stride", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "2", "--port-stride", "20"]),
            ("duplicate_names", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "2", "--names", "dup,dup"]),
            ("reserved_name", ["--world", "calibration_room", "--model", "trolley_cart", "--count", "2", "--names", "world,bot2"]),
            ("cameras_on_lifter", ["--world", "calibration_room", "--model", "lifter_amr", "--count", "2", "--enable-cameras"]),
            ("count_with_models", ["--world", "calibration_room", "--models", "trolley_cart,lifter_amr", "--count", "2"]),
        )
        for label, args in bad_cases:
            with self.subTest(case=label):
                proc = _run_gen(*args)
                self.assertEqual(proc.returncode, 2, f"{label}: stdout={proc.stdout} stderr={proc.stderr}")
                self.assertIn("REFUSED:", proc.stderr)
                self.assertNotIn("Traceback", proc.stderr)


if __name__ == "__main__":
    unittest.main()
