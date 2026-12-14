#!/usr/bin/env python3
"""Unit tests for scripts/generators/generate_world_map.py (RGZ-1 include resolution & determinism)."""

from __future__ import annotations

import hashlib
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
WORLDS_DIR = SCRIPTS_ROOT.parent / "worlds"
if str(GENERATORS_DIR) not in sys.path:
    sys.path.insert(0, str(GENERATORS_DIR))

import generate_world_map as gwm  # noqa: E402


class GenerateWorldMapTests(unittest.TestCase):
    def test_include_resolution_pose_composition_worker_exclusion_and_determinism(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            models = root / "models"
            rack = models / "jetty_demo_dart" / "Pallet_Rack"
            rack.mkdir(parents=True)
            (rack / "model.sdf").write_text(
                """<?xml version="1.0"?>
<sdf version="1.9"><model name="Pallet_Rack"><link name="link">
  <collision name="post_a"><pose>1.0 0.0 1.0 0 0 0</pose><geometry><box><size>0.10 0.10 2.0</size></box></geometry></collision>
  <collision name="beam_hi"><pose>0.0 0.0 2.5 0 0 0</pose><geometry><box><size>2.0 1.0 0.1</size></box></geometry></collision>
</link></model></sdf>
""",
                encoding="utf-8",
            )
            world = root / "test_world.sdf"
            world.write_text(
                """<?xml version="1.0"?>
<sdf version="1.9"><world name="test_inc">
  <model name="ground_plane"><static>true</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry></collision></link></model>
  <include>
    <uri>jetty_demo_dart/Pallet_Rack</uri>
    <name>Rack_0</name>
    <pose>2.0 3.0 0 0 0 1.570796326795</pose>
    <static>true</static>
  </include>
  <model name="jetty_worker_test">
    <pose>10.0 10.0 0 0 0 0</pose>
    <link name="leg"><collision name="c"><pose>0 0 0.4 0 0 0</pose><geometry><cylinder><radius>0.1</radius><length>0.8</length></cylinder></geometry></collision></link>
    <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin"/>
  </model>
</world></sdf>
""",
                encoding="utf-8",
            )

            out1 = root / "map1.pcd"
            out2 = root / "map2.pcd"
            n1 = gwm.generate_map_pcd_from_world(str(world), str(out1), resource_path=str(models))
            n2 = gwm.generate_map_pcd_from_world(str(world), str(out2), resource_path=str(models))
            self.assertEqual(n1, n2)
            self.assertGreater(n1, 20)
            self.assertEqual(
                hashlib.sha256(out1.read_bytes()).hexdigest(),
                hashlib.sha256(out2.read_bytes()).hexdigest(),
            )
            # Local post at (1, 0) rotated +90 deg around Z and shifted by (2, 3) -> centered near (2.0, 4.0).
            # Worker at (10.0, 10.0) must be excluded.
            pts = []
            for line in out1.read_text(encoding="ascii").splitlines():
                if line.startswith("#") or line[0].isalpha():
                    continue
                x, y, _ = (float(v) for v in line.split())
                pts.append((x, y))
            self.assertTrue(any(abs(x - 2.0) < 0.1 and abs(y - 4.0) < 0.1 for x, y in pts))
            self.assertFalse(any(x > 8.0 or y > 8.0 for x, y in pts))

            # CLI stdout mode ("--write-map -") must produce byte-identical PCD content.
            proc = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(GENERATORS_DIR / "generate_world_map.py"),
                    "--world",
                    str(world),
                    "--resource-path",
                    str(models),
                    "--write-map",
                    "-",
                ],
                capture_output=True,
                check=True,
            )
            self.assertEqual(proc.stdout, out1.read_bytes())

            # Unresolved include fails closed by default.
            with self.assertRaises(ValueError):
                gwm.generate_map_pcd_from_world(str(world), str(root / "fail.pcd"), resource_path="")

    def test_calibration_room_deterministic_direct_model_unchanged(self) -> None:
        cal = WORLDS_DIR / "basic" / "calibration_room.sdf"
        with tempfile.TemporaryDirectory() as td:
            p1 = Path(td) / "c1.pcd"
            p2 = Path(td) / "c2.pcd"
            n1 = gwm.generate_map_pcd_from_world(str(cal), str(p1))
            n2 = gwm.generate_map_pcd_from_world(str(cal), str(p2))
            self.assertEqual(n1, n2)
            self.assertGreater(n1, 5000)
            self.assertEqual(p1.read_bytes(), p2.read_bytes())

    def test_box_size_trailing_tokens_match_libsdformat(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            world = root / "trailing.sdf"
            world.write_text(
                """<?xml version="1.0"?>
<sdf version="1.9"><world name="trailing">
  <model name="bracket"><static>true</static><link name="l">
    <collision name="c"><pose>1.0 0.0 0.5 0 0 0</pose>
      <geometry><box><size>0.2 0.4 1.0 0 0 0</size></box></geometry>
    </collision>
  </link></model>
</world></sdf>
""",
                encoding="utf-8",
            )
            out = root / "out.pcd"
            n = gwm.generate_map_pcd_from_world(str(world), str(out))
            self.assertGreater(n, 20)

            bad = root / "bad.sdf"
            bad.write_text(
                """<?xml version="1.0"?>
<sdf version="1.9"><world name="bad">
  <model name="m"><link name="l">
    <collision name="c"><pose>0 0 0.5 0 0 0</pose>
      <geometry><box><size>0.2 0.4</size></box></geometry>
    </collision>
  </link></model>
</world></sdf>
""",
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                gwm.generate_map_pcd_from_world(str(bad), str(root / "bad.pcd"))

    def test_movable_objects_excluded_from_static_map_as_live_obstacles(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            models = root / "models"
            for mname in ("Forklift", "Ladder", "Hand_Cart", "Handtruck_01", "Pallet_Jack", "55gal_Drum", "Pallet_Standard"):
                mdir = models / "jetty_demo_dart" / mname
                mdir.mkdir(parents=True)
                (mdir / "model.sdf").write_text(
                    f"""<?xml version="1.0"?>
<sdf version="1.9"><model name="{mname}"><link name="link">
  <collision name="body"><pose>0 0 0.5 0 0 0</pose><geometry><box><size>1.0 0.8 1.0</size></box></geometry></collision>
</link></model></sdf>
""",
                    encoding="utf-8",
                )
            world = root / "movable_world.sdf"
            world.write_text(
                """<?xml version="1.0"?>
<sdf version="1.9"><world name="movable_test">
  <model name="wall_box"><static>true</static><link name="l">
    <collision name="c"><pose>1.0 0.0 0.5 0 0 0</pose><geometry><box><size>0.2 2.0 1.0</size></box></geometry></collision>
  </link></model>
  <model name="pallet_rack_01"><static>true</static><link name="l">
    <collision name="c"><pose>2.0 0.0 0.5 0 0 0</pose><geometry><box><size>0.2 1.0 1.0</size></box></geometry></collision>
  </link></model>
  <include><uri>jetty_demo_dart/Forklift</uri><name>Forklift_0</name><pose>6.0 0.0 0 0 0 0</pose><static>true</static></include>
  <include><uri>jetty_demo_dart/Ladder</uri><name>Ladder_0</name><pose>7.0 0.0 0 0 0 0</pose><static>true</static></include>
  <include><uri>jetty_demo_dart/Hand_Cart</uri><name>Hand_Cart_0</name><pose>8.0 0.0 0 0 0 0</pose><static>true</static></include>
  <include><uri>jetty_demo_dart/Handtruck_01</uri><name>Handtruck_0</name><pose>9.0 0.0 0 0 0 0</pose><static>true</static></include>
  <include><uri>jetty_demo_dart/Pallet_Jack</uri><name>Pallet_Jack_0</name><pose>10.0 0.0 0 0 0 0</pose><static>true</static></include>
  <include><uri>jetty_demo_dart/55gal_Drum</uri><name>Drum_0</name><pose>11.0 0.0 0 0 0 0</pose><static>true</static></include>
  <include><uri>jetty_demo_dart/Pallet_Standard</uri><name>Pallet_0</name><pose>12.0 0.0 0 0 0 0</pose><static>true</static></include>
  <model name="staged_rolltainer_1"><static>true</static><link name="l">
    <collision name="c"><pose>-6.0 0.0 0.5 0 0 0</pose><geometry><box><size>1.0 0.8 1.0</size></box></geometry></collision>
  </link></model>
  <model name="aisle_spill_props"><static>true</static><link name="l">
    <collision name="c"><pose>-7.0 0.0 0.5 0 0 0</pose><geometry><box><size>0.6 0.6 0.6</size></box></geometry></collision>
  </link></model>
  <model name="bystander_worker"><static>true</static><link name="l">
    <collision name="c"><pose>-8.0 0.0 0.5 0 0 0</pose><geometry><cylinder><radius>0.2</radius><length>1.6</length></cylinder></geometry></collision>
  </link></model>
  <model name="arbitrary_dynamic_crate"><link name="l">
    <collision name="c"><pose>-9.0 0.0 0.5 0 0 0</pose><geometry><box><size>0.8 0.8 0.8</size></box></geometry></collision>
  </link></model>
</world></sdf>
""",
                encoding="utf-8",
            )
            out = root / "mv.pcd"
            n = gwm.generate_map_pcd_from_world(str(world), str(out), resource_path=str(models))
            self.assertGreater(n, 40)
            pts = [
                tuple(float(v) for v in ln.split()[:2])
                for ln in out.read_text(encoding="ascii").splitlines()
                if not ln.startswith("#") and not ln[0].isalpha()
            ]
            # Permanent wall (x=1) and pallet rack (x=2) MUST stay in the static map.
            self.assertTrue(any(abs(x - 1.0) < 0.2 for x, _ in pts))
            self.assertTrue(any(abs(x - 2.0) < 0.2 for x, _ in pts))
            # Every movable vehicle, ladder, cart, pallet jack, drum, spill prop, worker, and dynamic model MUST be excluded.
            self.assertFalse(any(abs(x) > 3.5 for x, _ in pts))


if __name__ == "__main__":
    unittest.main()
