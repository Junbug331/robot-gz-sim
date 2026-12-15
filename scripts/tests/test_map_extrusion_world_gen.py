#!/usr/bin/env python3
"""Unit tests for scripts/generators/map_extrusion_world_gen.py."""

from __future__ import annotations

from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts" / "generators"))
import map_extrusion_world_gen as meg  # noqa: E402


def _write_ascii_pcd(path: Path, pts: list[tuple[float, float, float]]) -> None:
    lines = [
        "# .PCD v0.7",
        "VERSION 0.7",
        "FIELDS x y z",
        "SIZE 4 4 4",
        "TYPE F F F",
        "COUNT 1 1 1",
        f"WIDTH {len(pts)}",
        "HEIGHT 1",
        "VIEWPOINT 0 0 0 1 0 0 0",
        f"POINTS {len(pts)}",
        "DATA ascii",
    ]
    for x, y, z in pts:
        lines.append(f"{x:.4f} {y:.4f} {z:.4f}")
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def _write_binary_pcd(path: Path, pts: list[tuple[float, float, float]]) -> None:
    hdr = (
        "# .PCD v0.7\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {len(pts)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(pts)}\n"
        "DATA binary\n"
    ).encode("ascii")
    body = b"".join(struct.pack("<fff", x, y, z) for x, y, z in pts)
    path.write_bytes(hdr + body)


class TestMapExtrusionWorldGen(unittest.TestCase):
    def test_ascii_and_binary_loading_and_nan_filtering(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p_asc = Path(td) / "a.pcd"
            p_bin = Path(td) / "b.pcd"
            pts = [(0.0, 1.0, 0.0), (1.0, 1.0, 0.2), (float("nan"), 0.0, 0.0), (2.0, -1.0, 0.0)]
            _write_ascii_pcd(p_asc, pts)
            _write_binary_pcd(p_bin, pts)
            a = meg.load_pcd_xy(p_asc)
            b = meg.load_pcd_xy(p_bin)
            self.assertEqual(len(a), 3)
            self.assertEqual(len(b), 3)
            for (ax, ay), (bx, by) in zip(a, b):
                self.assertAlmostEqual(ax, bx, places=4)
                self.assertAlmostEqual(ay, by, places=4)

    def test_maximal_rectangle_merge_reduces_box_count(self) -> None:
        # 10x2 horizontal wall bar (20 occupied cells) should merge into 1 box.
        pts = [(0.05 + 0.10 * i, 1.05 + 0.10 * j) for i in range(10) for j in range(2)]
        boxes, bounds = meg.merge_occupied_grid_to_boxes(pts, cell_m=0.10)
        self.assertEqual(len(boxes), 1)
        self.assertAlmostEqual(boxes[0].sx, 1.00, places=4)
        self.assertAlmostEqual(boxes[0].sy, 0.20, places=4)
        self.assertAlmostEqual(bounds[0], 0.0, places=4)
        self.assertAlmostEqual(bounds[1], 1.0, places=4)

    def test_cli_generates_primitive_only_extruded_and_open_hall_worlds(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tdp = Path(td)
            pcd = tdp / "corridor.pcd"
            pts = []
            for i in range(40):
                x = -0.5 + 0.10 * i
                pts.append((x, 1.25, 0.0))
                pts.append((x, -1.25, 0.0))
            # Add one stray noise point right at a waypoint that keepout must remove.
            pts.append((0.16, 0.08, 0.0))
            _write_binary_pcd(pcd, pts)

            out_ext = tdp / "extruded.sdf"
            out_hall = tdp / "hall.sdf"
            rc = meg.main([
                "--pcd", str(pcd),
                "--out", str(out_ext),
                "--world-name", "test_office",
                "--open-hall-out", str(out_hall),
                "--open-hall-name", "test_hall",
                "--segment", "0.16", "0.08", "3.21", "0.26",
                "--segment-margin-m", "4.0",
                "--keepout", "0.16,0.08,0.50",
            ])
            self.assertEqual(rc, 0)
            self.assertTrue(out_ext.is_file())
            self.assertTrue(out_hall.is_file())

            # Verify valid XML and expected models
            root_ext = ET.fromstring(out_ext.read_text(encoding="utf-8"))
            self.assertEqual(root_ext.find("./world").attrib["name"], "test_office")
            models_ext = {m.attrib["name"] for m in root_ext.findall("./world/model")}
            self.assertIn("map_extrusion_walls", models_ext)
            self.assertIn("outer_walls", models_ext)

            root_hall = ET.fromstring(out_hall.read_text(encoding="utf-8"))
            models_hall = {m.attrib["name"] for m in root_hall.findall("./world/model")}
            self.assertNotIn("map_extrusion_walls", models_hall)
            self.assertIn("outer_walls", models_hall)

            # Verify check_world_primitives.py passes both generated worlds.
            for wf in (out_ext, out_hall):
                chk = subprocess.run(
                    [sys.executable, str(REPO_ROOT / "scripts" / "checks" / "check_world_primitives.py"), str(wf)],
                    capture_output=True, text=True, check=False,
                )
                self.assertEqual(chk.returncode, 0, msg=chk.stdout + chk.stderr)

    def test_missing_or_empty_pcd_fails_fast(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            with self.assertRaises(FileNotFoundError):
                meg.load_pcd_xy(Path(td) / "nope.pcd")
            empty = Path(td) / "empty.pcd"
            empty.write_text("", encoding="ascii")
            with self.assertRaises(ValueError):
                meg.load_pcd_xy(empty)


if __name__ == "__main__":
    unittest.main()
