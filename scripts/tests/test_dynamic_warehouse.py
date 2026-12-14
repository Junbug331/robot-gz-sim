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
        self.assertNotIn("http://", raw)
        self.assertNotIn("https://", raw)
        self.assertNotIn("fuel.gazebosim.org", raw)

        # Zero AABB overlaps at robot spawn and along all worker waypoint paths.
        self.assertEqual(gen.check_dynamic_warehouse_clearances(margin_m=0.25), [])

        root = ET.parse(dyn_path).getroot()
        actors = {a.attrib["name"]: a for a in root.findall(".//world/actor")}
        workers = [
            m for m in root.findall(".//world/model")
            if m.find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']") is not None
        ]
        self.assertGreaterEqual(len(workers), 6)
        self.assertEqual(len(workers), len(gen.DYNAMIC_WAREHOUSE_WORKERS))
        self.assertEqual(len(actors), len(gen.DYNAMIC_WAREHOUSE_WORKERS))
        for worker in workers:
            wname = worker.attrib["name"]
            self.assertEqual(worker.findall(".//visual"), [], f"{wname} must be collision-only")
            self.assertIn(f"{wname}_actor", actors, f"missing paired <actor> for {wname}")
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
        self.assertNotIn("gz-physics-bullet-featherstone-plugin", raw)
        phys = root.find(".//world/physics")
        self.assertIsNotNone(phys)
        self.assertEqual(phys.attrib.get("type"), "dart")
        uris = {(inc.findtext("uri") or "").strip() for inc in includes}
        for required in (
            "jetty_demo_dart/Distribution_Warehouse",
            "jetty_demo_dart/Pallet_Rack",
            "jetty_demo_dart/Pallet_Rack_Section",
            "jetty_demo_dart/Forklift",
            "jetty_demo_dart/Pallet_Jack",
        ):
            self.assertIn(required, uris)
        workers = [
            m for m in root.findall(".//world/model")
            if m.find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']") is not None
        ]
        actors = {a.attrib["name"]: a for a in root.findall(".//world/actor")}
        self.assertGreaterEqual(len(workers), 6)
        self.assertEqual(len(actors), len(workers))
        for worker in workers:
            wname = worker.attrib["name"]
            self.assertEqual(worker.findall(".//visual"), [], f"{wname} must be collision-only")
            self.assertIn(f"{wname}_actor", actors, f"missing paired <actor> for {wname}")

    def test_simplify_jetty_collisions_preserves_rack_posts_and_enforces_visual_tolerance(self) -> None:
        import tempfile
        import simplify_jetty_collisions as sjc

        with tempfile.TemporaryDirectory() as td:
            src = Path(td) / "jetty_demo"
            dst = Path(td) / "jetty_demo_dart"

            # Synthetic Pallet_Rack with 4 upright posts intersecting z=0.12 m plus 2 upper beams
            rack_dir = src / "Pallet_Rack"
            rack_dir.mkdir(parents=True)
            (rack_dir / "model.config").write_text("<model><name>Pallet_Rack</name></model>\n", encoding="utf-8")
            (rack_dir / "model.sdf").write_text(
                """<?xml version="1.0"?>
<sdf version="1.9"><model name="Pallet_Rack"><link name="link">
  <collision name="post_0"><pose>-1.25 -0.65 1.50 0 0 0</pose><geometry><box><size>0.08 0.08 3.00</size></box></geometry></collision>
  <collision name="post_1"><pose>1.25 -0.65 1.50 0 0 0</pose><geometry><box><size>0.08 0.08 3.00</size></box></geometry></collision>
  <collision name="post_2"><pose>-1.25 0.65 1.50 0 0 0</pose><geometry><box><size>0.08 0.08 3.00</size></box></geometry></collision>
  <collision name="post_3"><pose>1.25 0.65 1.50 0 0 0</pose><geometry><box><size>0.08 0.08 3.00</size></box></geometry></collision>
  <collision name="beam_lo"><pose>0 0 1.20 0 0 0</pose><geometry><box><size>2.50 1.30 0.10</size></box></geometry></collision>
  <collision name="beam_hi"><pose>0 0 2.40 0 0 0</pose><geometry><box><size>2.50 1.30 0.10</size></box></geometry></collision>
</link></model></sdf>
""",
                encoding="utf-8",
            )

            # Synthetic Picking_Shelves collapsed to 1 box
            shelf_dir = src / "Picking_Shelves"
            shelf_dir.mkdir(parents=True)
            (shelf_dir / "model.config").write_text("<model><name>Picking_Shelves</name></model>\n", encoding="utf-8")
            (shelf_dir / "model.sdf").write_text(
                """<?xml version="1.0"?>
<sdf version="1.9"><model name="Picking_Shelves"><link name="link">
  <collision name="leg_0"><pose>-0.43 -0.20 0.95 0 0 0</pose><geometry><box><size>0.05 0.05 1.90</size></box></geometry></collision>
  <collision name="leg_1"><pose>0.43 0.20 0.95 0 0 0</pose><geometry><box><size>0.05 0.05 1.90</size></box></geometry></collision>
  <collision name="shelf_0"><pose>0 0 0.50 0 0 0</pose><geometry><box><size>0.91 0.45 0.03</size></box></geometry></collision>
</link></model></sdf>
""",
                encoding="utf-8",
            )

            report = sjc.simplify_jetty_models(src, dst)
            by_name = {m["model"]: m for m in report["models"]}
            self.assertEqual(by_name["Pallet_Rack"]["rule"], "keep_lidar_posts")
            self.assertEqual(by_name["Pallet_Rack"]["new_collisions"], 4)
            self.assertEqual(by_name["Picking_Shelves"]["rule"], "collapse_single_box")
            self.assertEqual(by_name["Picking_Shelves"]["new_collisions"], 1)
            rack_out = ET.parse(dst / "Pallet_Rack" / "model.sdf").getroot()
            self.assertEqual(len(rack_out.findall(".//collision")), 4)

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

        run_sim = SCRIPTS_ROOT / "run_gazebo_sim.sh"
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
        joystick_overlay = SCRIPTS_ROOT.parent / "docker" / "docker-compose.joystick.yml"
        dockerfile_path = SCRIPTS_ROOT.parent / "docker" / "Dockerfile"
        self.assertTrue(compose_path.is_file(), f"missing {compose_path}")
        self.assertTrue(joystick_overlay.is_file(), f"missing {joystick_overlay}")
        self.assertTrue(dockerfile_path.is_file(), f"missing {dockerfile_path}")
        raw = compose_path.read_text(encoding="utf-8")
        for needle in (
            "context: ..",
            "dockerfile: docker/Dockerfile",
            "privileged: false",
            "no-new-privileges:true",
            "cap_drop:",
            "/tmp/.X11-unix:/tmp/.X11-unix:ro",
            "..:/opt/robot-gz-sim:ro",
            ":/workspace",
            'profiles: ["cpu"]',
            'profiles: ["gui-cpu"]',
            'profiles: ["nvidia"]',
            'profiles: ["gui-nvidia"]',
        ):
            self.assertIn(needle, raw)
        self.assertNotIn("privileged: true", raw)
        self.assertNotIn("/dev:/dev", raw)

    def test_no_stale_scripts_paths_in_tracked_files(self) -> None:
        import re
        import subprocess

        module_root = SCRIPTS_ROOT.parent
        dockerfile_text = (module_root / "docker" / "Dockerfile").read_text(encoding="utf-8")
        baked_container_scripts = set(
            re.findall(r"/opt/gazebo_sim/scripts/([A-Za-z0-9_.-]+)", dockerfile_text)
        )

        if (module_root / ".git").exists():
            rels = subprocess.check_output(
                ["git", "-C", str(module_root), "ls-files"], text=True
            ).splitlines()
        else:
            rels = [
                p.relative_to(module_root).as_posix()
                for p in sorted(module_root.rglob("*"))
                if p.is_file() and ".git" not in p.parts and "__pycache__" not in p.parts
            ]

        pat = re.compile(
            r"(?<![A-Za-z0-9_./-])"
            r"(?:(?:/opt/gazebo_sim|/opt/gazebo_sim_build|/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge|"
            r"ros2_ws/src/gazebo_sim_bridge|adapters/[A-Za-z0-9_-]+|" + r"sim/robot-gz-sim|sim/gazebo_sim)/)?"
            r"scripts/[A-Za-z0-9_./-]+"
        )
        binary_exts = {".pgm", ".png", ".stl", ".gpg", ".glb"}
        missing: list[str] = []
        for rel in rels:
            path = module_root / rel
            if path.suffix.lower() in binary_exts or not path.is_file():
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            for lineno, line in enumerate(text.splitlines(), 1):
                for m in pat.finditer(line):
                    tok = m.group(0).rstrip(".,:;)`'\"")
                    if any(ch in tok for ch in ("*", "<", ">", "{", "}", "$")):
                        continue
                    if tok.startswith("/opt/gazebo_sim/scripts/"):
                        name = tok[len("/opt/gazebo_sim/scripts/"):]
                        if name and name not in baked_container_scripts:
                            missing.append(f"{rel}:{lineno}: {tok} (not copied in docker/Dockerfile)")
                        continue
                    if tok.startswith("/opt/gazebo_sim_build/"):
                        target = module_root / tok[len("/opt/gazebo_sim_build/"):]
                    elif tok.startswith("/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/"):
                        sub = tok[len("/opt/gazebo_sim_ws/install/share/gazebo_sim_bridge/"):]
                        target = module_root / "ros2_ws" / "src" / "gazebo_sim_bridge" / sub
                    elif tok.startswith("ros2_ws/src/gazebo_sim_bridge/") or tok.startswith("adapters/"):
                        target = module_root / tok
                    elif tok.startswith("sim/robot-gz-sim/"):
                        target = module_root / tok[len("sim/robot-gz-sim/"):]
                    elif tok.startswith("sim/gazebo_sim/"):
                        target = module_root / tok[len("sim/gazebo_sim/"):]
                    else:
                        target = module_root / tok
                    if not target.exists():
                        missing.append(f"{rel}:{lineno}: {tok} -> missing {target.relative_to(module_root)}")

        self.assertEqual(missing, [], "Stale scripts/ paths found:\n  " + "\n  ".join(missing))


if __name__ == "__main__":
    unittest.main()
