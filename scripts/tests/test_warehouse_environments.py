#!/usr/bin/env python3
"""Unit tests for the large offline warehouse environments pack.

Covers:
  - worlds/warehouse/loaded_aisle_warehouse.sdf
  - worlds/warehouse/mega_distribution_center.sdf
  - models/warehouse_props/textures/*.png
"""

from __future__ import annotations

import math
from pathlib import Path
import re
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
MODELS_DIR = REPO_ROOT / "models"

for _p in (str(CHECKS_DIR), str(GENERATORS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import check_world_primitives  # noqa: E402
import generate_warehouse_textures as tex_gen  # noqa: E402
import loaded_aisle_warehouse_gen as loaded_gen  # noqa: E402
import mega_distribution_center_gen as mega_gen  # noqa: E402

FILE_MODEL_URI_RE = re.compile(r"file:///opt/gazebo_sim/models/([^<\s\"']+)")


def _collect_static_colliders_2d(
    root: ET.Element,
    *,
    skip_models: set[str] | None = None,
) -> list[tuple[str, float, float, float, float]]:
    """Collect world-frame 2D AABBs (name, xmin, xmax, ymin, ymax) for static box/cylinder colliders."""
    skip = skip_models or set()
    colliders: list[tuple[str, float, float, float, float]] = []
    for model in root.findall(".//world/model"):
        mname = model.attrib.get("name", "")
        if mname in skip or mname in ("ground_plane", "warehouse_ceiling"):
            continue
        if (model.findtext("./static") or "").strip().lower() != "true":
            continue
        mp = [float(v) for v in (model.findtext("./pose") or "0 0 0 0 0 0").split()]
        mx, my, myaw = mp[0], mp[1], mp[5]
        cm, sm = math.cos(myaw), math.sin(myaw)
        for col in model.findall(".//collision"):
            cname = f"{mname}/{col.attrib.get('name', '')}"
            cp = [float(v) for v in (col.findtext("./pose") or "0 0 0 0 0 0").split()]
            cx = mx + cm * cp[0] - sm * cp[1]
            cy = my + sm * cp[0] + cm * cp[1]
            cyaw = myaw + cp[5]
            box = col.find("./geometry/box/size")
            cyl = col.find("./geometry/cylinder/radius")
            if box is not None and box.text:
                sx, sy, _ = (float(v) for v in box.text.split())
                cc, ss = abs(math.cos(cyaw)), abs(math.sin(cyaw))
                hx = 0.5 * (sx * cc + sy * ss)
                hy = 0.5 * (sx * ss + sy * cc)
            elif cyl is not None and cyl.text:
                r = float(cyl.text)
                hx, hy = r, r
            else:
                continue
            colliders.append((cname, cx - hx, cx + hx, cy - hy, cy + hy))
    return colliders


def _min_dist_to_aabb(px: float, py: float, x0: float, x1: float, y0: float, y1: float) -> float:
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


class WarehouseEnvironmentsTests(unittest.TestCase):
    def test_generated_worlds_match_generators_deterministically(self) -> None:
        w1 = WORLDS_DIR / "loaded_aisle_warehouse.sdf"
        w2 = WORLDS_DIR / "mega_distribution_center.sdf"
        self.assertTrue(w1.is_file(), f"missing {w1}")
        self.assertTrue(w2.is_file(), f"missing {w2}")
        self.assertEqual(w1.read_text(encoding="utf-8"), loaded_gen.render_loaded_aisle_warehouse_sdf())
        self.assertEqual(w2.read_text(encoding="utf-8"), mega_gen.render_mega_distribution_center_sdf())

    def test_both_worlds_offline_and_all_local_assets_exist(self) -> None:
        for fname in ("loaded_aisle_warehouse.sdf", "mega_distribution_center.sdf"):
            sdf_path = WORLDS_DIR / fname
            raw = sdf_path.read_text(encoding="utf-8")
            self.assertNotIn("http://", raw, fname)
            self.assertNotIn("https://", raw, fname)
            self.assertNotIn("fuel.gazebosim.org", raw, fname)
            self.assertNotIn("model://", raw, fname)
            uris = sorted(set(FILE_MODEL_URI_RE.findall(raw)))
            self.assertGreater(len(uris), 0, f"{fname} should reference local textures/actors")
            for rel in uris:
                asset = (MODELS_DIR / rel).resolve()
                asset.relative_to(MODELS_DIR.resolve())
                self.assertTrue(asset.is_file() and asset.stat().st_size > 0, f"{fname} missing local asset {asset}")

    def test_texture_generator_produces_all_committed_textures(self) -> None:
        tex_dir = MODELS_DIR / "warehouse_props" / "textures"
        self.assertTrue(tex_dir.is_dir(), f"missing {tex_dir}")
        with tempfile.TemporaryDirectory(prefix="wh_tex_") as tmp:
            generated = tex_gen.generate_all(Path(tmp))
            gen_names = sorted(p.name for p in generated)
            cur_names = sorted(p.name for p in tex_dir.glob("*.png"))
            self.assertEqual(gen_names, cur_names)
            for name in gen_names:
                self.assertGreater((tex_dir / name).stat().st_size, 100, name)

    def test_both_worlds_pass_world_primitives_guard_with_lean_colliders(self) -> None:
        for fname, min_cols, max_cols in (
            ("loaded_aisle_warehouse.sdf", 20, 80),
            ("mega_distribution_center.sdf", 40, 120),
        ):
            sdf_path = WORLDS_DIR / fname
            count, violations = check_world_primitives.inspect_sdf_collisions(str(sdf_path))
            self.assertEqual(violations, [], f"{fname} primitive violations: {violations}")
            self.assertGreaterEqual(count, min_cols, fname)
            self.assertLessEqual(count, max_cols, f"{fname} collider count too high ({count}) for high GPU RTF")

    def test_loaded_aisle_warehouse_spawn_and_aisle_clearances(self) -> None:
        sdf_path = WORLDS_DIR / "loaded_aisle_warehouse.sdf"
        root = ET.parse(sdf_path).getroot()
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}
        for i in range(1, 7):
            self.assertIn(f"pallet_rack_{i:02d}", models)
        for expected in ("warehouse_shell", "warehouse_floor_markings", "aisle_spill_props", "staged_rolltainer_1"):
            self.assertIn(expected, models)
        self.assertNotIn("parked_forklift", models)

        colliders = _collect_static_colliders_2d(root)
        rx, ry, _, _ = loaded_gen.ROBOT_SPAWN_POSE
        for cname, x0, x1, y0, y1 in colliders:
            d = _min_dist_to_aabb(rx, ry, x0, x1, y0, y1)
            self.assertGreaterEqual(d, 2.50, f"spawn ({rx},{ry}) too close to {cname} ({d:.2f} m)")

        # Every adjacent pair of numbered pallet racks (01..06) must maintain >= 2.60 m clear drivable aisle.
        rack_y_spans = []
        for i in range(1, 7):
            col = models[f"pallet_rack_{i:02d}"].find(".//collision")
            pose = [float(v) for v in col.findtext("./pose").split()]
            _, sy, _ = (float(v) for v in col.findtext("./geometry/box/size").split())
            rack_y_spans.append((f"{i:02d}", pose[1] - 0.5 * sy, pose[1] + 0.5 * sy))
        for a, b in zip(rack_y_spans, rack_y_spans[1:]):
            # Rows are ordered descending in Y (01 at +13.0 .. 06 at -10.0).
            gap_m = a[1] - b[2]
            self.assertGreaterEqual(gap_m, 2.60, f"aisle gap between rack {a[0]} and {b[0]} is {gap_m:.2f} m < 2.60 m")

    def test_mega_distribution_center_spawn_highway_aisles_and_workers(self) -> None:
        sdf_path = WORLDS_DIR / "mega_distribution_center.sdf"
        root = ET.parse(sdf_path).getroot()
        models = {m.attrib["name"]: m for m in root.findall(".//world/model")}
        actors = {a.attrib["name"]: a for a in root.findall(".//world/actor")}

        for expected in (
            "mega_dc_shell",
            "mega_dc_floor_markings",
            "staged_freight_pallets",
            "staged_rolltainer_1",
            "dc_walking_worker",
            "dc_dock_worker",
        ):
            self.assertIn(expected, models)
        self.assertNotIn("dock_forklift", models)
        self.assertIn("dc_walking_worker_actor", actors)
        self.assertIn("dc_dock_worker_actor", actors)

        colliders = _collect_static_colliders_2d(root)
        rx, ry, _, _ = mega_gen.ROBOT_SPAWN_POSE
        for cname, x0, x1, y0, y1 in colliders:
            d = _min_dist_to_aabb(rx, ry, x0, x1, y0, y1)
            self.assertGreaterEqual(d, 3.50, f"spawn ({rx},{ry}) too close to {cname} ({d:.2f} m)")

        # Central cross-aisle highway width between south and north high-bay rack blocks >= 8.0 m.
        s_col = models["highbay_rack_s01"].find(".//collision")
        n_col = models["highbay_rack_n01"].find(".//collision")
        s_cy = float(s_col.findtext("./pose").split()[1])
        s_sy = float(s_col.findtext("./geometry/box/size").split()[1])
        n_cy = float(n_col.findtext("./pose").split()[1])
        n_sy = float(n_col.findtext("./geometry/box/size").split()[1])
        highway_w = (n_cy - 0.5 * n_sy) - (s_cy + 0.5 * s_sy)
        self.assertGreaterEqual(highway_w, 8.0, f"central highway too narrow: {highway_w:.2f} m")

        # Adjacent high-bay rack aisles along X must be >= 4.0 m wide.
        s_x_spans = []
        for i in range(1, len(mega_gen.SOUTH_RACK_XS) + 1):
            col = models[f"highbay_rack_s{i:02d}"].find(".//collision")
            cx = float(col.findtext("./pose").split()[0])
            sx = float(col.findtext("./geometry/box/size").split()[0])
            s_x_spans.append((i, cx - 0.5 * sx, cx + 0.5 * sx))
        for a, b in zip(s_x_spans, s_x_spans[1:]):
            gap = b[1] - a[2]
            self.assertGreaterEqual(gap, 4.0, f"high-bay aisle s{a[0]:02d}-s{b[0]:02d} gap={gap:.2f} m")

        # Walking worker path stays >= 1.0 m clear of all static colliders & plugin is configured.
        walker = models["dc_walking_worker"]
        plugin = walker.find("./plugin[@name='gazebo_sim::WalkingPersonPlugin']")
        self.assertIsNotNone(plugin)
        self.assertEqual(plugin.attrib.get("filename"), "libWalkingPersonPlugin.so")
        wps = mega_gen.WALKER_WAYPOINTS
        for i in range(len(wps)):
            ax, ay, _ = wps[i]
            bx, by, _ = wps[(i + 1) % len(wps)]
            steps = max(2, int(math.ceil(math.hypot(bx - ax, by - ay) / 0.5)))
            for k in range(steps + 1):
                t = k / float(steps)
                px = ax + (bx - ax) * t
                py = ay + (by - ay) * t
                for cname, x0, x1, y0, y1 in colliders:
                    d = _min_dist_to_aabb(px, py, x0, x1, y0, y1)
                    self.assertGreaterEqual(d, 1.00, f"worker path ({px:.2f},{py:.2f}) hits {cname} ({d:.2f} m)")


if __name__ == "__main__":
    unittest.main()
