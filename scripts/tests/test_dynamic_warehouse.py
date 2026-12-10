#!/usr/bin/env python3
"""Unit tests for dynamic_logistics_warehouse.sdf and jetty_warehouse_dynamic.sdf."""

from __future__ import annotations

from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
CHECKS_DIR = SCRIPTS_ROOT / "checks"
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
WORLDS_DIR = SCRIPTS_ROOT.parent / "worlds" / "warehouse"
for _p in (str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import generate_dynamic_warehouse as gen  # noqa: E402


class DynamicWarehouseWorldTests(unittest.TestCase):
    def test_generated_worlds_match_generator_byte_for_byte(self) -> None:
        dyn_path = WORLDS_DIR / "dynamic_logistics_warehouse.sdf"
        jetty_path = WORLDS_DIR / "jetty_warehouse_dynamic.sdf"
        self.assertTrue(dyn_path.is_file(), f"missing {dyn_path}")
        self.assertTrue(jetty_path.is_file(), f"missing {jetty_path}")
        self.assertEqual(dyn_path.read_text(encoding="utf-8"), gen.render_dynamic_logistics_warehouse_sdf())
        self.assertEqual(jetty_path.read_text(encoding="utf-8"), gen.render_jetty_warehouse_dynamic_sdf())

    def test_dynamic_warehouse_passes_primitives_and_clearances_and_lidar_leg_geometry(self) -> None:
        dyn_path = WORLDS_DIR / "dynamic_logistics_warehouse.sdf"
        cnt, violations = check_world_primitives.inspect_sdf_collisions(str(dyn_path))
        self.assertGreaterEqual(cnt, 100)
        self.assertEqual(violations, [], f"primitive violations: {violations}")
        raw = dyn_path.read_text(encoding="utf-8")
        self.assertNotIn("<mesh>", raw)
        self.assertNotIn("<uri>", raw)

        # Zero AABB overlaps at robot spawn and along all worker waypoint paths.
        self.assertEqual(gen.check_dynamic_warehouse_clearances(margin_m=0.25), [])

        root = ET.parse(dyn_path).getroot()
        workers = [
            m for m in root.findall(".//world/model")
            if m.find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']") is not None
        ]
        self.assertGreaterEqual(len(workers), 6)
        self.assertEqual(len(workers), len(gen.DYNAMIC_WAREHOUSE_WORKERS))
        for worker in workers:
            plugin = worker.find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
            assert plugin is not None
            wps = plugin.findall("./waypoints/waypoint")
            self.assertGreaterEqual(len(wps), 4, worker.attrib["name"])
            for wp in wps:
                self.assertEqual(len((wp.text or "").split()), 4, worker.attrib["name"])
            links = {el.attrib["name"]: el for el in worker.findall("./link")}
            for leg_name in ("left_leg", "right_leg"):
                link = links[leg_name]
                lp = [float(v) for v in (link.findtext("./pose") or "").split()]
                col = link.find("./collision")
                assert col is not None
                cp = [float(v) for v in (col.findtext("./pose") or "").split()]
                cyl = col.find("./geometry/cylinder")
                assert cyl is not None
                length = float(cyl.findtext("./length") or "0")
                z_min = lp[2] + cp[2] - 0.5 * length
                z_max = lp[2] + cp[2] + 0.5 * length
                self.assertLess(z_min, 0.120, f"{worker.attrib['name']} {leg_name} misses 2D LiDAR plane")
                self.assertGreater(z_max, 0.250, f"{worker.attrib['name']} {leg_name} too short")
            torso_col = links["torso"].find("./collision[@name='torso_col']")
            self.assertIsNotNone(torso_col, f"{worker.attrib['name']} missing torso collider for depth camera")

    def test_jetty_warehouse_dynamic_references_offline_assets_and_workers_with_zero_fuel_urls(self) -> None:
        jetty_path = WORLDS_DIR / "jetty_warehouse_dynamic.sdf"
        raw = jetty_path.read_text(encoding="utf-8")
        self.assertNotIn("http://", raw)
        self.assertNotIn("https://", raw)
        self.assertNotIn("fuel.gazebosim.org", raw)
        root = ET.parse(jetty_path).getroot()
        includes = root.findall(".//world/include")
        self.assertGreaterEqual(len(includes), 100)
        for inc in includes:
            self.assertEqual(
                (inc.findtext("static") or "").strip().lower(),
                "true",
                f"jetty_demo include {inc.findtext('name')} must be <static>true</static>",
            )
        self.assertNotIn("gz-sim-sensors-system", raw)
        self.assertIn("gz-physics-bullet-featherstone-plugin", raw)
        uris = {(inc.findtext("uri") or "").strip() for inc in includes}
        for required in ("Distribution_Warehouse", "Pallet_Rack", "Pallet_Rack_Section", "Forklift", "Pallet_Jack"):
            self.assertIn(required, uris)
        workers = [
            m for m in root.findall(".//world/model")
            if m.find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']") is not None
        ]
        self.assertGreaterEqual(len(workers), 6)

    def test_nav2_occupancy_map_files_valid(self) -> None:
        pgm_path = WORLDS_DIR / "dynamic_logistics_warehouse.pgm"
        yaml_path = WORLDS_DIR / "dynamic_logistics_warehouse.yaml"
        self.assertTrue(pgm_path.is_file(), f"missing {pgm_path}")
        self.assertTrue(yaml_path.is_file(), f"missing {yaml_path}")
        data = pgm_path.read_bytes()
        header, rest = data.split(b"\n", 1)
        self.assertEqual(header, b"P5")
        dims_line, rest = rest.split(b"\n", 1)
        maxval_line, pixels = rest.split(b"\n", 1)
        width, height = (int(v) for v in dims_line.decode("ascii").split())
        self.assertEqual(maxval_line, b"255")
        self.assertEqual(len(pixels), width * height)
        self.assertGreater(pixels.count(254), 1000, "expected free cells in exported warehouse map")
        self.assertGreater(pixels.count(0), 200, "expected occupied wall/rack cells in exported warehouse map")
        yml = yaml_path.read_text(encoding="utf-8")
        self.assertIn("image: dynamic_logistics_warehouse.pgm", yml)
        self.assertIn("mode: trinary", yml)
        self.assertIn("resolution:", yml)
        self.assertIn("origin:", yml)

    def test_world_cli_accepts_category_path_and_short_name(self) -> None:
        import subprocess

        run_sim = SCRIPTS_ROOT / "runtime" / "run_gazebo_sim.sh"
        pairs = (
            ("basic/calibration_room.sdf", "calibration_room.sdf"),
            ("warehouse/dynamic_logistics_warehouse.sdf", "dynamic_logistics_warehouse.sdf"),
            ("warehouse/jetty_warehouse_dynamic.sdf", "jetty_warehouse_dynamic.sdf"),
            ("human_interaction/worker_follow.sdf", "worker_follow.sdf"),
            ("rolltainer/rolltainer_pick.sdf", "rolltainer_pick.sdf"),
            ("cp_on_cells/cp_on_long_side_pick.sdf", "cp_on_long_side_pick.sdf"),
        )
        for cat_name, short_name in pairs:
            p_cat = subprocess.check_output(["bash", str(run_sim), "--resolve-world", cat_name], text=True).strip()
            p_short = subprocess.check_output(["bash", str(run_sim), "--resolve-world", short_name], text=True).strip()
            self.assertEqual(p_cat, p_short, f"{cat_name} vs {short_name}")
            self.assertTrue(Path(p_cat).is_file(), p_cat)
            self.assertTrue(p_cat.endswith(f"/worlds/{cat_name}"), p_cat)
        for arg in ("warehouse/jetty_demo.sdf", "jetty_demo.sdf"):
            proc = subprocess.run(
                ["bash", str(run_sim), "--dry-run", "--gpu", "cpu", "--world", arg],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("/opt/gazebo_sim/worlds/warehouse/jetty_demo.sdf", proc.stdout)

    def test_docker_compose_layout_and_profiles(self) -> None:
        compose_path = SCRIPTS_ROOT.parent / "docker" / "docker-compose.yml"
        dockerfile_path = SCRIPTS_ROOT.parent / "docker" / "Dockerfile"
        self.assertTrue(compose_path.is_file(), f"missing {compose_path}")
        self.assertTrue(dockerfile_path.is_file(), f"missing {dockerfile_path}")
        raw = compose_path.read_text(encoding="utf-8")
        for needle in (
            "context: ..",
            "dockerfile: docker/Dockerfile",
            "privileged: true",
            "/tmp/.X11-unix:/tmp/.X11-unix:rw",
            "/dev:/dev",
            "..:/opt/robot-gz-sim",
            ":/workspace",
            'profiles: ["cpu"]',
            'profiles: ["gui-cpu"]',
            'profiles: ["nvidia"]',
            'profiles: ["gui-nvidia"]',
        ):
            self.assertIn(needle, raw)


if __name__ == "__main__":
    unittest.main()
