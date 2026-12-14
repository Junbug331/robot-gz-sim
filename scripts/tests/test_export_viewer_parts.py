#!/usr/bin/env python3
"""Deterministic unit tests for tools/export_viewer_parts.py."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import unittest

SIM_ROOT = Path(__file__).resolve().parents[2]
EXPORT_TOOL = SIM_ROOT / "tools" / "export_viewer_parts.py"
RENDER_TOOL = SIM_ROOT / "tools" / "render_viewer_parts.py"

REQUIRED_MANIFEST_KEYS = {"units", "frame", "source_revision", "model", "parts"}
REQUIRED_PART_KEYS = {"name", "file", "rgba", "group"}
VALID_GROUPS = {"fixed", "lift"}


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _inspect_binary_stl(path: Path) -> tuple[int, list[float], list[float]]:
    data = path.read_bytes()
    if len(data) <= 84:
        raise AssertionError(f"STL too small ({len(data)} bytes): {path}")
    tri_count = struct.unpack_from("<I", data, 80)[0]
    expected_size = 84 + 50 * tri_count
    if tri_count == 0 or len(data) != expected_size:
        raise AssertionError(
            f"Invalid binary STL {path}: size={len(data)} expected={expected_size} tris={tri_count}"
        )
    mn = [math.inf, math.inf, math.inf]
    mx = [-math.inf, -math.inf, -math.inf]
    for idx in range(tri_count):
        vals = struct.unpack_from("<12fH", data, 84 + 50 * idx)
        for v in vals[:12]:
            if not math.isfinite(v):
                raise AssertionError(f"Non-finite float in {path} tri {idx}")
        for k in range(3):
            for axis in range(3):
                coord = vals[3 + 3 * k + axis]
                if coord < mn[axis]:
                    mn[axis] = coord
                if coord > mx[axis]:
                    mx[axis] = coord
    return tri_count, mn, mx


def _run_export(model: str, out_dir: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-IB", str(EXPORT_TOOL), model, "--out", str(out_dir)],
        cwd="/tmp",
        capture_output=True,
        text=True,
        check=False,
    )


class ExportViewerPartsTests(unittest.TestCase):
    def test_cli_help_and_list_models_from_tmp(self) -> None:
        for script in (EXPORT_TOOL, RENDER_TOOL):
            proc = subprocess.run(
                [sys.executable, "-IB", str(script), "--help"],
                cwd="/tmp",
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, f"--help failed for {script}:\n{proc.stderr}")
            self.assertTrue(proc.stdout.strip())

        ls_proc = subprocess.run(
            [sys.executable, "-IB", str(EXPORT_TOOL), "--list-models"],
            cwd="/tmp",
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(ls_proc.returncode, 0, ls_proc.stderr)
        models = [ln.strip() for ln in ls_proc.stdout.splitlines() if ln.strip()]
        self.assertIn("lifter_amr", models)
        self.assertIn("trolley_cart", models)

    def _verify_model_export(self, model: str, *, expect_lift: bool) -> None:
        with tempfile.TemporaryDirectory(prefix=f"viewer_export_{model}_") as td:
            out_a = Path(td) / "run_a"
            out_b = Path(td) / "run_b"

            res_a = _run_export(model, out_a)
            self.assertEqual(res_a.returncode, 0, f"run_a failed:\n{res_a.stdout}\n{res_a.stderr}")
            res_b = _run_export(model, out_b)
            self.assertEqual(res_b.returncode, 0, f"run_b failed:\n{res_b.stdout}\n{res_b.stderr}")

            files_a = sorted(p.name for p in out_a.iterdir() if p.is_file())
            files_b = sorted(p.name for p in out_b.iterdir() if p.is_file())
            self.assertEqual(files_a, files_b, "Export file lists differ across runs")

            for fname in files_a:
                self.assertEqual(
                    _sha256(out_a / fname),
                    _sha256(out_b / fname),
                    f"Non-deterministic bytes in {model}/{fname}",
                )

            manifest = json.loads((out_a / "manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(set(manifest.keys()), REQUIRED_MANIFEST_KEYS)
            self.assertEqual(manifest["units"], "m")
            self.assertEqual(
                manifest["frame"],
                "x forward, y left, z up, origin = the robot base point on the floor",
            )
            self.assertEqual(manifest["model"], model)
            self.assertRegex(manifest["source_revision"], r"^[0-9a-f]{40}$")

            parts = manifest["parts"]
            self.assertIsInstance(parts, list)
            self.assertGreater(len(parts), 0)

            listed_stls = sorted(p["file"] for p in parts)
            written_stls = sorted(p.name for p in out_a.glob("*.stl"))
            self.assertEqual(listed_stls, written_stls, "Manifest part files do not match written STLs")
            self.assertEqual(len(set(p["name"] for p in parts)), len(parts), "Duplicate part names")

            groups_seen: set[str] = set()
            min_z = math.inf
            for part in parts:
                self.assertEqual(set(part.keys()), REQUIRED_PART_KEYS)
                self.assertTrue(re.fullmatch(r"[a-z0-9_]+", part["name"]), f"Bad part name: {part['name']!r}")
                self.assertEqual(part["file"], f"{part['name']}.stl")
                self.assertIn(part["group"], VALID_GROUPS)
                groups_seen.add(part["group"])

                rgba = part["rgba"]
                self.assertIsInstance(rgba, list)
                self.assertEqual(len(rgba), 4)
                for c in rgba:
                    self.assertIsInstance(c, (int, float))
                    self.assertGreaterEqual(c, 0.0)
                    self.assertLessEqual(c, 1.0)

                tri_count, mn, _mx = _inspect_binary_stl(out_a / part["file"])
                self.assertGreater(tri_count, 0)
                if mn[2] < min_z:
                    min_z = mn[2]

            self.assertIn("fixed", groups_seen)
            if expect_lift:
                self.assertIn("lift", groups_seen)
            else:
                self.assertNotIn("lift", groups_seen)

            self.assertLessEqual(
                abs(min_z),
                0.005,
                f"{model} floor alignment min_z={min_z:.6f} m exceeds 5 mm tolerance",
            )

    def test_lifter_amr_deterministic_and_grouped(self) -> None:
        self._verify_model_export("lifter_amr", expect_lift=True)

    def test_trolley_cart_deterministic_and_grouped(self) -> None:
        self._verify_model_export("trolley_cart", expect_lift=False)


if __name__ == "__main__":
    unittest.main()
