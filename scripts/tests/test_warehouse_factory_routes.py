#!/usr/bin/env python3
"""Unit tests for loaded warehouse & factory workcells worlds and independent 6-route kinematic verification."""

from __future__ import annotations

import math
from pathlib import Path
import re
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

SCRIPT_DIR = Path(__file__).resolve().parent
SCRIPTS_ROOT = SCRIPT_DIR.parent
REPO_ROOT = SCRIPTS_ROOT.parent
CHECKS_DIR = SCRIPTS_ROOT / "checks"
GENERATORS_DIR = SCRIPTS_ROOT / "generators"
WORLDS_DIR = REPO_ROOT / "worlds"
MODELS_DIR = REPO_ROOT / "models"

for _p in (str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import verify_warehouse_factory_routes as verifier  # noqa: E402

FILE_MODEL_URI_RE = re.compile(r"file:///opt/gazebo_sim/models/([^<\s\"']+)")


class WarehouseAndFactoryRoutesTests(unittest.TestCase):
    def test_factory_workcells_world_matches_generator_and_is_offline_primitive_clean(self) -> None:
        import factory_workcells_gen as fac_gen  # noqa: E402

        fac_sdf = WORLDS_DIR / "factory" / "factory_workcells.sdf"
        self.assertTrue(fac_sdf.is_file(), f"missing {fac_sdf}")
        self.assertEqual(fac_sdf.read_text(encoding="utf-8"), fac_gen.render_factory_workcells_sdf())

        raw = fac_sdf.read_text(encoding="utf-8")
        self.assertNotIn("http://", raw)
        self.assertNotIn("https://", raw)
        self.assertNotIn("fuel.gazebosim.org", raw)
        self.assertNotIn("model://", raw)
        for rel in sorted(set(FILE_MODEL_URI_RE.findall(raw))):
            asset = (MODELS_DIR / rel).resolve()
            asset.relative_to(MODELS_DIR.resolve())
            self.assertTrue(asset.is_file() and asset.stat().st_size > 0, f"missing asset {asset}")

        count, violations = check_world_primitives.inspect_sdf_collisions(str(fac_sdf))
        self.assertEqual(violations, [], f"primitive violations: {violations}")
        self.assertGreaterEqual(count, 16)
        self.assertLessEqual(count, 60)

        root = ET.parse(fac_sdf).getroot()
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}
        for expected in (
            "factory_shell",
            "factory_floor_markings",
            "workcell_cnc_01",
            "workcell_asm_02",
            "workcell_cnc_03",
            "workcell_pack_04",
            "staged_material_cart_01",
            "material_pallet_north",
        ):
            self.assertIn(expected, models)

    def test_both_worlds_pass_collision_vs_visual_and_lidar_height_audit(self) -> None:
        worlds = (
            ("loaded_aisle_warehouse", WORLDS_DIR / "warehouse" / "loaded_aisle_warehouse.sdf"),
            ("factory_workcells", WORLDS_DIR / "factory" / "factory_workcells.sdf"),
        )
        for wname, sdf_path in worlds:
            with self.subTest(world=wname):
                self.assertTrue(sdf_path.is_file(), f"missing {sdf_path}")
                audit = verifier.audit_world_visual_collision_and_lidar(sdf_path)
                self.assertTrue(
                    audit["ok"],
                    f"{wname} audit failed: max_protrusion_m={audit['max_visual_protrusion_m']:.4f} "
                    f"lidar_gaps={audit['lidar_visibility_gaps']} details={audit['failures']}",
                )
                self.assertLessEqual(audit["max_visual_protrusion_m"], 0.001 + 1e-9)
                self.assertEqual(audit["lidar_visibility_gaps"], [])

    def test_tb3_stowed_fk_projection_matches_full_collision_envelope(self) -> None:
        geom = verifier.compute_tb3_pi_omx_stowed_geometry()
        self.assertLessEqual(geom["b_x_min_m"], -0.2000)
        self.assertGreaterEqual(geom["b_x_max_m"], 0.0786)
        self.assertAlmostEqual(geom["b_y_min_m"], -0.1770, places=4)
        self.assertAlmostEqual(geom["b_y_max_m"], 0.1770, places=4)
        self.assertAlmostEqual(geom["exact_body_radius_m"], 0.2377, places=3)
        self.assertGreaterEqual(geom["rect_circumradius_m"], 0.2670)

    def test_independent_kinematic_proof_passes_all_six_routes_and_rejects_collision(self) -> None:
        specs = verifier.default_route_specs(REPO_ROOT)
        self.assertEqual(len(specs), 6)
        for spec in specs:
            with self.subTest(route=spec.route_id):
                proof = verifier.verify_route_kinematic(spec)
                self.assertTrue(proof["ok"], f"{spec.route_id} kinematic proof failed: {proof}")
                self.assertGreaterEqual(proof["min_surface_clearance_m"], 0.050)
                self.assertGreaterEqual(proof["conservative_clearance_m"], 0.050)
                self.assertLessEqual(proof["goal_pos_err_m"], 1e-6)

        # Negative control: robot placed directly overlapping pallet_rack_03 must report negative clearance.
        wh_sdf = WORLDS_DIR / "warehouse" / "loaded_aisle_warehouse.sdf"
        colliders = verifier.parse_world_static_colliders_2d(wh_sdf)
        bad_clr, bad_obs = verifier.robot_surface_clearance_m(
            (7.50, 3.80, 0.0),
            verifier.ROBOT_SPECS["trolley_cart"].b_poly_verts_m,
            colliders,
        )
        self.assertLess(bad_clr, 0.0, f"expected negative clearance inside rack, got {bad_clr} ({bad_obs})")

    def test_verifier_cli_help_and_audit_mode(self) -> None:
        cli = CHECKS_DIR / "verify_warehouse_factory_routes.py"
        proc = subprocess.run(
            [sys.executable, "-IB", str(cli), "--help"],
            cwd="/tmp",
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("--mode", proc.stdout)

    def test_lateral_deviation_and_repeated_seed_spread_metrics(self) -> None:
        wps = ((0.0, 0.0), (4.0, 0.0), (4.0, 4.0))
        poses_a = [(0.0 + 0.2 * k, 0.02, 0.0) for k in range(21)] + [(4.0 + 0.02, 0.2 * k, math.pi / 2.0) for k in range(1, 21)]
        poses_b = [(0.0 + 0.2 * k, -0.01, 0.0) for k in range(21)] + [(4.0 - 0.01, 0.2 * k, math.pi / 2.0) for k in range(1, 21)]
        lat_a = verifier.compute_lateral_deviation_metrics(poses_a, wps)
        lat_b = verifier.compute_lateral_deviation_metrics(poses_b, wps)
        self.assertAlmostEqual(lat_a["cte_max_m"], 0.02, places=4)
        self.assertAlmostEqual(lat_b["cte_max_m"], 0.01, places=4)
        spread = verifier.compute_repeated_seed_lateral_spread(lat_a["profile_s_signed"], lat_b["profile_s_signed"])
        self.assertGreaterEqual(spread["matched_stations"], 35)
        self.assertAlmostEqual(spread["lateral_spread_max_m"], 0.03, places=4)


if __name__ == "__main__":
    unittest.main()
