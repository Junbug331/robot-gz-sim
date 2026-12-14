#!/usr/bin/env python3
"""Unit tests for worlds/warehouse/jetty_demo_warehouse.sdf and its offline contract."""

from __future__ import annotations

import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
REPO_ROOT = SCRIPTS_ROOT.parent
CHECKS_DIR = SCRIPTS_ROOT / "checks"
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
WORLDS_DIR = REPO_ROOT / "worlds" / "warehouse"
for _p in (str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import generate_jetty_demo_warehouse as gen  # noqa: E402
import simplify_jetty_collisions as sjc  # noqa: E402

WORLD_PATH = WORLDS_DIR / "jetty_demo_warehouse.sdf"
NOTICE_PATH = WORLDS_DIR / "NOTICE_jetty_demo.txt"
PREVIEW_JPG = REPO_ROOT / "docs" / "images" / "world_jetty_demo.jpg"


class JettyDemoWarehouseTests(unittest.TestCase):
    def test_generated_world_matches_generator_and_local_assets_exist(self) -> None:
        self.assertTrue(WORLD_PATH.is_file(), f"missing {WORLD_PATH}")
        self.assertTrue(NOTICE_PATH.is_file(), f"missing {NOTICE_PATH}")
        self.assertTrue(PREVIEW_JPG.is_file(), f"missing {PREVIEW_JPG}")
        self.assertGreater(PREVIEW_JPG.stat().st_size, 5000)
        self.assertIn("Apache License, Version 2.0", NOTICE_PATH.read_text(encoding="utf-8"))
        self.assertEqual(
            WORLD_PATH.read_text(encoding="utf-8"),
            gen.render_jetty_demo_warehouse_sdf(),
        )

    def test_zero_remote_uris_and_all_official_warehouse_models_static(self) -> None:
        raw = WORLD_PATH.read_text(encoding="utf-8")
        for forbidden in (
            "fuel.gazebosim.org",
            "http://",
            "https://",
            "cordless_drill",
            "vehicle_with_wheel_slip",
            "gravel_platform",
            "sim_ifaces_demo",
            "gz-sim-sensors-system",
            "gz-physics-bullet-featherstone-plugin",
        ):
            self.assertNotIn(forbidden, raw, f"unexpected token {forbidden!r} in {WORLD_PATH}")

        root = ET.parse(WORLD_PATH).getroot()
        phys = root.find(".//world/physics")
        self.assertIsNotNone(phys)
        self.assertEqual(phys.attrib.get("type"), "dart")

        lights = {el.attrib["name"]: el for el in root.findall(".//world/light")}
        for spot_name in ("spot", "spot2", "spot3", "spot4", "spot5"):
            self.assertIn(spot_name, lights)
            self.assertEqual(lights[spot_name].attrib.get("type"), "spot")

        includes = root.findall(".//world/include")
        self.assertGreaterEqual(len(includes), 220)
        uris: set[str] = set()
        for inc in includes:
            self.assertEqual(
                (inc.findtext("static") or "").strip().lower(),
                "true",
                f"include {inc.findtext('name')} must be static",
            )
            uri = (inc.findtext("uri") or "").strip()
            self.assertTrue(uri.startswith("jetty_demo_dart/"), f"expected jetty_demo_dart/ URI, got {uri!r}")
            uris.add(uri)

        expected_models = {
            f"jetty_demo_dart/{m}"
            for m in (
                "Distribution_Warehouse",
                "Pallet_Rack",
                "Pallet_Rack_Section",
                "Picking_Shelves",
                "Packing_Station",
                "Forklift",
                "Pallet_Jack",
                "Hand_Cart",
                "Pallet_Standard",
                "55gal_Drum",
                "Generator",
                "Dumpster_Large",
                "Ladder",
                "Handtruck_01",
                "Handtruck_02",
                "Cable_Spool",
            )
        }
        self.assertEqual(uris, expected_models)
        self.assertEqual(sjc.JETTY_WAREHOUSE_MODELS, {u.split("/", 1)[1] for u in expected_models})

    def test_primitive_collisions_with_simplified_jetty_models(self) -> None:
        # Build synthetic primitive-only jetty_demo models for all 16 referenced models,
        # run simplify_jetty_collisions, and verify check_world_primitives passes with 0 violations.
        with tempfile.TemporaryDirectory() as td:
            src = Path(td) / "jetty_demo"
            dst = Path(td) / "jetty_demo_dart"
            for mname in sorted(sjc.JETTY_WAREHOUSE_MODELS):
                mdir = src / mname
                mdir.mkdir(parents=True)
                (mdir / "model.config").write_text(f"<model><name>{mname}</name></model>\n", encoding="utf-8")
                if mname in ("Pallet_Rack", "Pallet_Rack_Section"):
                    cols_xml = (
                        '  <collision name="post_0"><pose>-1.0 -0.5 1.5 0 0 0</pose>'
                        "<geometry><box><size>0.1 0.1 3.0</size></box></geometry></collision>\n"
                        '  <collision name="post_1"><pose>1.0 0.5 1.5 0 0 0</pose>'
                        "<geometry><box><size>0.1 0.1 3.0</size></box></geometry></collision>\n"
                        '  <collision name="beam"><pose>0 0 1.4 0 0 0</pose>'
                        "<geometry><box><size>2.0 1.0 0.1</size></box></geometry></collision>\n"
                    )
                elif mname in ("55gal_Drum", "Cable_Spool"):
                    cols_xml = (
                        '  <collision name="drum"><pose>0 0 0.45 0 0 0</pose>'
                        "<geometry><cylinder><radius>0.30</radius><length>0.90</length></cylinder></geometry></collision>\n"
                    )
                else:
                    cols_xml = (
                        '  <collision name="body_lo"><pose>0 0 0.50 0 0 0</pose>'
                        "<geometry><box><size>0.90 0.60 1.00</size></box></geometry></collision>\n"
                        '  <collision name="body_hi"><pose>0 0 1.20 0 0 0</pose>'
                        "<geometry><box><size>0.80 0.50 0.40</size></box></geometry></collision>\n"
                    )
                (mdir / "model.sdf").write_text(
                    f'<?xml version="1.0"?><sdf version="1.9"><model name="{mname}"><link name="link">\n'
                    f"{cols_xml}</link></model></sdf>\n",
                    encoding="utf-8",
                )

            report = sjc.simplify_jetty_models(src, dst)
            self.assertEqual(report["model_count"], len(sjc.JETTY_WAREHOUSE_MODELS))
            cnt, violations = check_world_primitives.inspect_sdf_collisions(
                str(WORLD_PATH), extra_search_dirs=[td]
            )
            self.assertEqual(violations, [], f"primitive violations: {violations}")
            self.assertGreaterEqual(cnt, 250)

    def test_robot_spawn_and_worker_clearances_and_actor_pairing(self) -> None:
        raw = WORLD_PATH.read_text(encoding="utf-8")
        m = re.search(r"<!--\s*rig_pose_spec:\s*(.*?)\s*-->", raw)
        self.assertIsNotNone(m, "missing rig_pose_spec comment")
        spec = dict(tok.split("=", 1) for tok in m.group(1).split())
        rx, ry = float(spec["spawn_x"]), float(spec["spawn_y"])
        self.assertAlmostEqual(rx, gen.ROBOT_SPAWN_POSE[0], places=3)
        self.assertAlmostEqual(ry, gen.ROBOT_SPAWN_POSE[1], places=3)

        root = ET.parse(WORLD_PATH).getroot()
        # Verify robot spawn is >= 2.0 m clear of every floor-level included prop center and main columns.
        columns = [(-7.57, -5.68, 0.50, 0.50), (13.67, -5.68, 0.50, 0.50)]
        for cx, cy, hx, hy in columns:
            d = math.hypot(max(cx - hx - rx, 0.0, rx - (cx + hx)), max(cy - hy - ry, 0.0, ry - (cy + hy)))
            self.assertGreaterEqual(d, 2.0, "robot spawn too close to structural column")

        for inc in root.findall(".//world/include"):
            uri = (inc.findtext("uri") or "").strip()
            if uri.endswith("Distribution_Warehouse"):
                continue
            vals = [float(v) for v in (inc.findtext("pose") or "0 0 0 0 0 0").split()]
            if vals[2] > 2.2:
                continue
            d = math.hypot(vals[0] - rx, vals[1] - ry)
            self.assertGreaterEqual(d, 2.5, f"robot spawn too close to {inc.findtext('name')} ({d:.2f} m)")

        workers = [
            mod for mod in root.findall(".//world/model")
            if mod.find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']") is not None
        ]
        actors = {a.attrib["name"]: a for a in root.findall(".//world/actor")}
        self.assertEqual(len(workers), len(gen.JETTY_DEMO_WORKERS))
        self.assertEqual(len(actors), len(workers))
        for worker in workers:
            wname = worker.attrib["name"]
            self.assertEqual(worker.findall(".//visual"), [], f"{wname} must be collision-only")
            self.assertIn(f"{wname}_actor", actors)
            wpose = [float(v) for v in (worker.findtext("./pose") or "0 0 0 0 0 0").split()]
            self.assertGreaterEqual(math.hypot(wpose[0] - rx, wpose[1] - ry), 2.5, f"{wname} spawns too close to robot")

        # Verify every worker segment stays clear of both central structural columns.
        for spec_w in gen.JETTY_DEMO_WORKERS:
            wps = spec_w.waypoints
            for i in range(len(wps)):
                ax, ay = wps[i][0], wps[i][1]
                bx, by = wps[(i + 1) % len(wps)][0], wps[(i + 1) % len(wps)][1]
                steps = max(2, int(math.ceil(math.hypot(bx - ax, by - ay) / 0.25)))
                for k in range(steps + 1):
                    t = k / float(steps)
                    px, py = ax + (bx - ax) * t, ay + (by - ay) * t
                    for cx, cy, hx, hy in columns:
                        d = math.hypot(
                            max(cx - hx - px, 0.0, px - (cx + hx)),
                            max(cy - hy - py, 0.0, py - (cy + hy)),
                        )
                        self.assertGreaterEqual(d, 0.80, f"{spec_w.name} clips structural column at ({px:.2f},{py:.2f})")

    def test_launcher_resolves_world_and_supports_local_assets_dry_run(self) -> None:
        run_sim = SCRIPTS_ROOT / "run_gazebo_sim.sh"
        p_cat = subprocess.check_output(
            ["bash", str(run_sim), "--resolve-world", "warehouse/jetty_demo_warehouse.sdf"],
            text=True,
        ).strip()
        p_short = subprocess.check_output(
            ["bash", str(run_sim), "--resolve-world", "jetty_demo_warehouse.sdf"],
            text=True,
        ).strip()
        self.assertEqual(p_cat, p_short)
        self.assertEqual(Path(p_cat).resolve(), WORLD_PATH.resolve())

        proc = subprocess.run(
            [
                "bash",
                str(run_sim),
                "--dry-run",
                "--gpu",
                "cpu",
                "--robot",
                "trolley_cart",
                "--world",
                "warehouse/jetty_demo_warehouse.sdf",
                "--local-assets",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("/opt/gazebo_sim/worlds/warehouse/jetty_demo_warehouse.sdf", proc.stdout)
        # Ensure --local-assets mounts individual local model dirs rather than shadowing /opt/gazebo_sim/models/jetty_demo*.
        self.assertNotIn(f"{REPO_ROOT}/models:/opt/gazebo_sim/models:ro", proc.stdout)
        self.assertIn(f"{REPO_ROOT}/models/trolley_cart:/opt/gazebo_sim/models/trolley_cart:ro", proc.stdout)
        self.assertIn(f"{REPO_ROOT}/worlds:/opt/gazebo_sim/worlds:ro", proc.stdout)


if __name__ == "__main__":
    unittest.main()
