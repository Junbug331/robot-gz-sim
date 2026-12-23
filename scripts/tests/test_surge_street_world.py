#!/usr/bin/env python3
"""Geometry and contract tests for SURGE surge_street benchmark worlds."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts" / "generators"))

import generate_surge_street as gen  # noqa: E402


def _parse_static_boxes(sdf_text: str) -> dict[str, tuple[float, float, float, float, float]]:
    """Return {name: (x0, x1, y0, y1, z1)} for every collision box in surge_street_static."""
    root = ET.fromstring(sdf_text)
    out: dict[str, tuple[float, float, float, float, float]] = {}
    for model in root.findall(".//model"):
        if model.attrib.get("name") != "surge_street_static":
            continue
        for col in model.findall(".//collision"):
            cname = col.attrib["name"]
            pose = [float(v) for v in col.findtext("pose", "0 0 0 0 0 0").split()]
            size = [float(v) for v in col.findtext("geometry/box/size", "0 0 0").split()]
            out[cname] = (
                pose[0] - 0.5 * size[0],
                pose[0] + 0.5 * size[0],
                pose[1] - 0.5 * size[1],
                pose[1] + 0.5 * size[1],
                pose[2] + 0.5 * size[2],
            )
    return out


class TestSurgeStreetWorld(unittest.TestCase):
    def test_all_required_station_dimensions_and_clearances(self) -> None:
        sdf, nblobs = gen.build_variant("surge_street")
        self.assertGreater(nblobs, 100)
        boxes = _parse_static_boxes(sdf)

        # 1. Three doorways: free widths 0.75, 0.80, 0.90 m, wall thickness 0.15 m, >= 2 m free both sides.
        s0, s1, s2, s3 = (boxes[f"door_wall_seg_{i}_col"] for i in range(4))
        for seg in (s0, s1, s2, s3):
            self.assertAlmostEqual(seg[3] - seg[2], 0.150, places=4)
            self.assertGreaterEqual(seg[4], 2.0)  # visible at LiDAR height
        self.assertAlmostEqual(s1[0] - s0[1], 0.750, places=4)
        self.assertAlmostEqual(s2[0] - s1[1], 0.800, places=4)
        self.assertAlmostEqual(s3[0] - s2[1], 0.900, places=4)

        # 2. Three 8 m aisles: free widths 1.40, 1.80, 2.50 m.
        c0, c1, c2, c3 = (boxes[f"aisle_wall_c{i}_col"] for i in range(4))
        for w in (c0, c1, c2, c3):
            self.assertAlmostEqual(w[1] - w[0], 8.000, places=4)
        self.assertAlmostEqual(c1[2] - c0[3], 1.400, places=4)
        self.assertAlmostEqual(c2[2] - c1[3], 1.800, places=4)
        self.assertAlmostEqual(c3[2] - c2[3], 2.500, places=4)

        # 3. Three 8 m shelf lanes: free widths 0.86, 1.06, 1.31 m (0.20, 0.30, 0.425 m per side for 0.46 m cart).
        d0, d1, d2, d3 = (boxes[f"shelf_lane_d{i}_col"] for i in range(4))
        for s in (d0, d1, d2, d3):
            self.assertAlmostEqual(s[1] - s[0], 8.000, places=4)
        self.assertAlmostEqual(d0[2] - d1[3], 0.860, places=4)
        self.assertAlmostEqual(d1[2] - d2[3], 1.060, places=4)
        self.assertAlmostEqual(d2[2] - d3[3], 1.310, places=4)

        # 4. One 4 m wide shelf front with >= 4 m clear floor before it (+Y).
        se = boxes["shelf_front_e_col"]
        self.assertAlmostEqual(se[1] - se[0], 4.000, places=4)
        for name, b in boxes.items():
            if name.startswith("outer_wall_") or name == "shelf_front_e_col":
                continue
            # Nothing within 4.0 m north of shelf front [31..35] x [-13..-9]
            x_ov = min(b[1], 35.0) - max(b[0], 31.0)
            y_ov = min(b[3], -9.0) - max(b[2], -13.0)
            self.assertFalse(x_ov > 1e-6 and y_ov > 1e-6, f"{name} intrudes in front of shelf_front_e")

        # 5. Free floor 10x10 m ([0..10] x [-5..5]) completely unobstructed.
        for name, b in boxes.items():
            x_ov = min(b[1], 10.0) - max(b[0], 0.0)
            y_ov = min(b[3], 5.0) - max(b[2], -5.0)
            self.assertFalse(x_ov > 1e-6 and y_ov > 1e-6, f"{name} intrudes into 10x10 free floor")

        # 6. Inter-station separation >= 5.0 m.
        self.assertGreaterEqual(s0[0] - 12.0, 5.0 - 1e-6)    # free floor -> doorways
        self.assertGreaterEqual(c0[0] - s3[1], 5.0 - 1e-6)   # doorways -> aisles
        self.assertGreaterEqual(se[0] - d0[1], 5.0 - 1e-6)   # shelf lanes -> shelf front
        f1 = boxes["shelf_end_f1_col"]
        self.assertGreaterEqual(f1[0] - se[1], 5.0 - 1e-6)   # shelf front -> shelf end
        a3s = boxes["aisle3m_wall_south_col"]
        a3n = boxes["aisle3m_wall_north_col"]
        self.assertAlmostEqual(a3n[2] - a3s[3], 3.000, places=4)
        self.assertGreaterEqual(a3s[0] - f1[1], 5.0 - 1e-6)  # shelf end -> 3 m aisle

    def test_static_hall_identical_across_all_variants(self) -> None:
        base_sdf, _ = gen.build_variant("surge_street")
        base_static = ET.tostring(
            next(m for m in ET.fromstring(base_sdf).findall(".//model") if m.attrib["name"] == "surge_street_static"),
            encoding="unicode",
        ).strip()
        for v in gen.ALL_VARIANTS:
            sdf, _ = gen.build_variant(v)
            v_static = ET.tostring(
                next(m for m in ET.fromstring(sdf).findall(".//model") if m.attrib["name"] == "surge_street_static"),
                encoding="unicode",
            ).strip()
            self.assertEqual(base_static, v_static, f"static hall drifted in {v}")

    def test_pallet_blocks_aisle_140_and_people_have_requested_body_and_triggers(self) -> None:
        pallet_sdf, _ = gen.build_variant("surge_street_pallet")
        root = ET.fromstring(pallet_sdf)
        pal = next(m for m in root.findall(".//model") if m.attrib["name"] == "aisle_140_pallet")
        pose = [float(v) for v in pal.findtext("pose", "").split()]
        self.assertAlmostEqual(pose[0], 44.0, places=3)
        self.assertAlmostEqual(pose[1], 6.10, places=3)

        for v in (
            "surge_street_m1_cross",
            "surge_street_m2_m3_aisle250",
            "surge_street_m4_shelf_stepout",
            "surge_street_m5_cross_stop",
            "surge_street_n7_door_cross",
        ):
            sdf, _ = gen.build_variant(v)
            r = ET.fromstring(sdf)
            plugins = r.findall(".//plugin[@name='gazebo_sim::WalkingPersonPlugin']")
            self.assertGreaterEqual(len(plugins), 1)
            for pl in plugins:
                self.assertEqual(pl.findtext("stop_on_robot_ahead"), "true")
                self.assertIsNotNone(pl.find("trigger_distance_m"))
                self.assertIsNotNone(pl.find("trigger_point_xy"))
                self.assertIsNone(pl.find("trigger_target_x_m"))
                self.assertIsNone(pl.find("trigger_target_y_m"))
            # Check 0.30 m leg center spacing and 0.50 m body width
            for model in r.findall(".//model"):
                if model.find("plugin[@name='gazebo_sim::WalkingPersonPlugin']") is None:
                    continue
                ll = model.find("link[@name='left_leg']/pose").text.split()
                rl = model.find("link[@name='right_leg']/pose").text.split()
                self.assertAlmostEqual(float(ll[1]) - float(rl[1]), 0.300, places=4)
                la = model.find("link[@name='left_arm']/pose").text.split()
                ra = model.find("link[@name='right_arm']/pose").text.split()
                r_arm = float(model.findtext("link[@name='left_arm']/collision/geometry/cylinder/radius"))
                self.assertAlmostEqual((float(la[1]) - float(ra[1])) + 2.0 * r_arm, 0.500, places=4)

        # M7 step-in variants (3.0 m and 2.5 m before cart true nose = base + 0.43 m)
        for v, expected_trig_d in (("surge_street_m7_step_in", 3.43), ("surge_street_m7_step_in_2p5", 2.93)):
            sdf, _ = gen.build_variant(v)
            r = ET.fromstring(sdf)
            plugins = r.findall(".//plugin[@name='gazebo_sim::WalkingPersonPlugin']")
            self.assertEqual(len(plugins), 1)
            pl = plugins[0]
            self.assertEqual(pl.findtext("stop_on_robot_ahead"), "true")
            self.assertAlmostEqual(float(pl.findtext("trigger_distance_m")), expected_trig_d, places=4)
            self.assertEqual(pl.findtext("trigger_line_is_segment"), "true")
            self.assertEqual(pl.findtext("trigger_line_xy"), "54.0000 -12.5000 54.0000 -9.5000")
            self.assertAlmostEqual(float(pl.findtext("accel_mps2")), 1.25, places=3)
            self.assertAlmostEqual(float(pl.findtext("speed_mps")), 1.00, places=3)

        # N8 single-person standing variants in open 3.0 m aisle (y_center = -11.00)
        for v, expected_y in (
            ("surge_street_n8_stand_0p5", -10.50),
            ("surge_street_n8_stand_0p2", -10.80),
            ("surge_street_n8_stand_0p0", -11.00),
        ):
            sdf, _ = gen.build_variant(v)
            r = ET.fromstring(sdf)
            people = [m for m in r.findall(".//model") if m.find("plugin[@name='gazebo_sim::WalkingPersonPlugin']") is not None]
            self.assertEqual(len(people), 1)
            pose = [float(x) for x in people[0].findtext("pose", "").split()]
            self.assertAlmostEqual(pose[0], 54.00, places=3)
            self.assertAlmostEqual(pose[1], expected_y, places=3)


if __name__ == "__main__":
    unittest.main()
