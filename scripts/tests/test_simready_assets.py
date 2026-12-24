#!/usr/bin/env python3
"""Contract tests for NVIDIA SimReady CC-BY-4.0 warehouse props in models/simready/."""
from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SIMREADY_DIR = REPO_ROOT / "models" / "simready"
SHOWCASE_WORLD = REPO_ROOT / "worlds" / "warehouse" / "simready_warehouse_showcase.sdf"
CHECKS_DIR = REPO_ROOT / "scripts" / "checks"

EXPECTED_PACK_B_ASSETS = (
    "pallet_a01",
    "pallet_rackable_solid_top_blue_a02",
    "pallet_assembly_b01",
    "box_cardboard_a01",
    "box_cardboard_open_a01",
    "crate_plywood_a04",
    "crate_blue_a01",
    "drum_plastic_blue_a01",
    "drum_steel_a01",
    "rack_large_empty_a02",
    "equipment_robot_charger_a01",
    "barrier_gate_safetyDock_a02",
    "barrier_fence_metal_a02",
    "construction_trafficCone_29inch_a01",
    "sign_wetFloor_a01",
    "warehouse_dolly_a01",
    "palletJack_lowProfile_a01",
    "vehicle_forklift_orange_a01",
)

ALLOWED_PRIMITIVE_TAGS = frozenset({"box", "cylinder", "sphere"})
URI_PREFIX = "file:///opt/gazebo_sim/models/simready/"


def _local_tag(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


class TestSimReadyAssets(unittest.TestCase):
    def test_license_and_manifest_present(self) -> None:
        lic = SIMREADY_DIR / "LICENSE.txt"
        self.assertTrue(lic.is_file(), "missing models/simready/LICENSE.txt")
        lic_text = lic.read_text(encoding="utf-8")
        self.assertIn("Attribution 4.0 International", lic_text)
        self.assertIn("Creative Commons", lic_text)

        manifest_path = SIMREADY_DIR / "manifest.json"
        self.assertTrue(manifest_path.is_file(), "missing models/simready/manifest.json")
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        self.assertEqual(manifest.get("license"), "CC-BY-4.0")
        self.assertIn("nvidia/simready-assets", manifest.get("source_dataset", ""))
        asset_names = {entry["asset"] for entry in manifest.get("assets", [])}
        for name in EXPECTED_PACK_B_ASSETS:
            self.assertIn(name, asset_names, f"missing Pack B asset {name} in manifest.json")

    def test_each_model_is_static_primitive_collision_and_confined_uris(self) -> None:
        total_bytes = 0
        for p in SIMREADY_DIR.rglob("*"):
            if p.is_file():
                total_bytes += p.stat().st_size
        self.assertLessEqual(
            total_bytes,
            40 * 1024 * 1024,
            f"models/simready/ exceeds 40 MB budget ({total_bytes / (1024 * 1024):.2f} MB)",
        )

        for name in EXPECTED_PACK_B_ASSETS:
            mdir = SIMREADY_DIR / name
            self.assertTrue((mdir / "model.config").is_file(), f"missing model.config for {name}")
            sdf_path = mdir / "model.sdf"
            self.assertTrue(sdf_path.is_file(), f"missing model.sdf for {name}")

            root = ET.parse(sdf_path).getroot()
            model_el = root.find("model")
            self.assertIsNotNone(model_el, f"missing <model> in {sdf_path}")
            static_el = model_el.find("static")
            self.assertIsNotNone(static_el, f"missing <static> in {sdf_path}")
            self.assertEqual((static_el.text or "").strip().lower(), "true", f"{name} must default static=true")

            col_count = 0
            for col in model_el.iter():
                if _local_tag(col.tag) != "collision":
                    continue
                col_count += 1
                geom = col.find("geometry")
                self.assertIsNotNone(geom, f"{name} collision missing <geometry>")
                children = [_local_tag(c.tag) for c in geom]
                self.assertEqual(len(children), 1, f"{name} collision must have 1 geometry primitive")
                self.assertIn(children[0], ALLOWED_PRIMITIVE_TAGS, f"{name} uses disallowed collision {children[0]}")
            self.assertGreaterEqual(col_count, 1, f"{name} must have at least one primitive collision")

            uri_tags = {"uri", "albedo_map", "normal_map", "roughness_map", "metalness_map"}
            mesh_uri_count = 0
            for elem in model_el.iter():
                tag = _local_tag(elem.tag)
                if tag not in uri_tags or not (elem.text or "").strip():
                    continue
                uri = elem.text.strip()
                self.assertTrue(
                    uri.startswith(URI_PREFIX),
                    f"{name}: <{tag}> URI {uri!r} must start with {URI_PREFIX!r}",
                )
                rel = uri[len(URI_PREFIX) :]
                disk_path = (SIMREADY_DIR / rel).resolve()
                disk_path.relative_to(SIMREADY_DIR.resolve())
                self.assertTrue(disk_path.is_file(), f"{name}: referenced file missing: {disk_path}")
                self.assertGreater(disk_path.stat().st_size, 0, f"{name}: referenced file empty: {disk_path}")
                if tag == "uri" and disk_path.suffix.lower() == ".obj":
                    mesh_uri_count += 1
            self.assertGreaterEqual(mesh_uri_count, 1, f"{name} must reference at least one .obj visual mesh")

    def test_showcase_world_passes_primitive_guard_and_covers_pack_b(self) -> None:
        self.assertTrue(SHOWCASE_WORLD.is_file(), f"missing showcase world {SHOWCASE_WORLD}")
        text = SHOWCASE_WORLD.read_text(encoding="utf-8")
        for name in EXPECTED_PACK_B_ASSETS:
            self.assertIn(f"model://simready/{name}", text, f"showcase world missing {name}")

        proc = subprocess.run(
            [sys.executable, "-B", str(CHECKS_DIR / "check_world_primitives.py"), str(SHOWCASE_WORLD)],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, f"check_world_primitives failed:\n{proc.stdout}\n{proc.stderr}")

    def test_mesh_census_accepts_simready_obj_and_rejects_corrupt_obj(self) -> None:
        proc = subprocess.run(
            [
                sys.executable,
                "-B",
                str(CHECKS_DIR / "check_gazebo_sim_meshes.py"),
                "--module-root",
                str(REPO_ROOT),
                "--skip-determinism",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, f"check_gazebo_sim_meshes failed:\n{proc.stdout}\n{proc.stderr}")

        sys.path.insert(0, str(CHECKS_DIR))
        try:
            import check_gazebo_sim_meshes as mesh_check  # type: ignore[import-not-found]
        finally:
            sys.path.pop(0)

        with tempfile.TemporaryDirectory(prefix="bad_obj_test_") as tmp:
            root = Path(tmp)
            bad_oob = root / "oob.obj"
            bad_oob.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 99\n", encoding="utf-8")
            self.assertIsNotNone(mesh_check.verify_wavefront_obj(bad_oob, root))

            bad_nan = root / "nan.obj"
            bad_nan.write_text("v nan 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", encoding="utf-8")
            self.assertIsNotNone(mesh_check.verify_wavefront_obj(bad_nan, root))

            bad_empty = root / "empty.obj"
            bad_empty.write_text("# comment only\n", encoding="utf-8")
            self.assertIsNotNone(mesh_check.verify_wavefront_obj(bad_empty, root))

    def test_pbr_metalness_bounds_and_normal_vs_orm_guard(self) -> None:
        # Guard against "orm" substring matching "normal" (normal map B=1.0 turning plastic/wood black in OGRE2)
        # and ensure every .obj carries vertex normals (vn) required by OGRE2 PBR lighting.
        for name in EXPECTED_PACK_B_ASSETS:
            root = ET.parse(SIMREADY_DIR / name / "model.sdf").getroot()
            for m_el in root.iter():
                if _local_tag(m_el.tag) == "metalness" and (m_el.text or "").strip():
                    val = float(m_el.text.strip())
                    self.assertLessEqual(val, 0.66, f"{name}: metalness {val} exceeds non-IBL OGRE2 cap 0.65")
            for obj_path in sorted((SIMREADY_DIR / name / "meshes").glob("*.obj")):
                has_vn = any(ln.startswith("vn ") for ln in obj_path.read_text(encoding="utf-8").splitlines())
                self.assertTrue(has_vn, f"{name}/{obj_path.name} lacks 'vn' vertex normals required by OGRE2 PBR")


if __name__ == "__main__":
    unittest.main()
