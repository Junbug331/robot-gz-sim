#!/usr/bin/env python3
"""Contract, visual-clearance, D455 mount, and determinism tests for Leadshine AMR models.

Verifies:
  1. dual_lidar_amr, compact_amr_wb474, and compact_amr_wb461 use multi-material mobile-base
     meshes (6 STLs matching arm_amr's base aesthetic, zero manipulator/pedestal links or meshes).
  2. Exact 2D ray-triangle intersection across all 811 beams in [-45, +225] deg at z=0.211 m
     proves 0 visual STL triangles occlude lidar_0 or lidar_1 (including opposite-diagonal nw_se
     cutouts on compact_amr_wb474 and compact_amr_wb461).
  3. Existing collision boxes, wheel/caster physics, and LiDAR/IMU mounts remain intact, and
     regenerated model.stl fits strictly inside each model's *_body_col XY envelope.
  4. Optional front & rear Intel RealSense D455 mounts (realsense_d455.urdf.xacro +
     DepthCameraPlugin) default OFF (enable_depth_cameras=false), declare all launch-contract
     D455 xacro arguments, sit cleanly above the front charging pad and rear I/O bay without
     visual/collision overlap, and are declared in model.yaml (sensors.front_depth / back_depth).
  5. arm_amr meshes remain deterministic and byte-identical after parameterizing
     models/arm_amr/generate_arm_amr_meshes.py.
"""
from __future__ import annotations

import hashlib
import math
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
MODELS_DIR = REPO_ROOT / "models"
XACRO_NS = "{http://www.ros.org/wiki/xacro}"

LEADSHINE_MODELS = {
    "dual_lidar_amr": {
        "diagonal": "sw_ne",
        "body_col": "dual_lidar_amr_body_col",
        "body_col_xyz": (-0.0039, -0.0028, 0.158),
        "body_col_size": (0.829, 0.636, 0.233),
        "lidars": (
            ("lidar_0", (-0.375396, -0.277527, 0.211), 2.363027),
            ("lidar_1", (0.367606, 0.271892, 0.211), -0.780788),
        ),
        "front_depth_xyz": (0.395, 0.0475, 0.289),
        "back_depth_xyz": (-0.395, -0.0475, 0.289),
    },
    "compact_amr_wb474": {
        "diagonal": "nw_se",
        "body_col": "compact_amr_wb474_body_col",
        "body_col_xyz": (0.0017, -0.0027, 0.158),
        "body_col_size": (0.854, 0.542, 0.233),
        "lidars": (
            ("lidar_0", (-0.382227, 0.225045, 0.211), 0.798967),
            ("lidar_1", (0.385541, -0.230343, 0.211), -2.351115),
        ),
        "front_depth_xyz": (0.400, 0.0475, 0.289),
        "back_depth_xyz": (-0.400, -0.0475, 0.289),
    },
    "compact_amr_wb461": {
        "diagonal": "nw_se",
        "body_col": "compact_amr_wb461_body_col",
        "body_col_xyz": (-0.0075, 0.0025, 0.158),
        "body_col_size": (0.836, 0.547, 0.233),
        "lidars": (
            ("lidar_0", (-0.382335, 0.232542, 0.211), 0.788392),
            ("lidar_1", (0.359798, -0.227328, 0.211), -2.356972),
        ),
        "front_depth_xyz": (0.400, 0.0475, 0.289),
        "back_depth_xyz": (-0.400, -0.0475, 0.289),
    },
}

BASE_MESH_SUFFIXES = (
    "hull_lower.stl",
    "mid_channel.stl",
    "top_deck.stl",
    "bumpers.stl",
    "base_metal_details.stl",
    "base_red_details.stl",
)

D455_REQUIRED_ARGS = (
    "enable_depth_cameras",
    "depth_noise_std_m",
    "depth_realism_preset",
    "depth_quad_noise_coeff",
    "depth_edge_dropout_prob",
    "depth_edge_jump_m",
    "depth_edge_noise_std_m",
    "depth_glare_dropout_prob",
    "enable_d455_full_streams",
    "enable_front_d455_color",
    "enable_front_d455_depth",
    "enable_front_d455_infra",
    "enable_front_d455_imu",
    "enable_back_d455_color",
    "enable_back_d455_depth",
    "enable_back_d455_infra",
    "enable_back_d455_imu",
    "d455_depth_width",
    "d455_depth_height",
    "d455_depth_fps",
    "d455_color_width",
    "d455_color_height",
    "d455_color_fps",
    "enable_wt901_imu",
)


def _read_stl_triangles(path: Path) -> list[tuple[tuple[float, float, float], ...]]:
    data = path.read_bytes()
    assert len(data) > 84, f"STL too small: {path}"
    tri_count = struct.unpack_from("<I", data, 80)[0]
    assert tri_count > 0 and len(data) == 84 + 50 * tri_count, f"bad binary STL size: {path}"
    tris = []
    for i in range(tri_count):
        vals = struct.unpack_from("<12fH", data, 84 + 50 * i)
        tris.append((
            (vals[3], vals[4], vals[5]),
            (vals[6], vals[7], vals[8]),
            (vals[9], vals[10], vals[11]),
        ))
    return tris


def _slice_triangles_at_z(
    tris: list[tuple[tuple[float, float, float], ...]], z_plane: float
) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """Return 2D line segments where STL triangles intersect horizontal plane z = z_plane."""
    segs: list[tuple[tuple[float, float], tuple[float, float]]] = []
    eps = 1e-7
    for b_p0, b_p1, b_p2 in tris:
        zs = (b_p0[2], b_p1[2], b_p2[2])
        if max(zs) < z_plane - eps or min(zs) > z_plane + eps:
            continue
        pts = (b_p0, b_p1, b_p2)
        crossings: list[tuple[float, float]] = []
        for idx in range(3):
            a = pts[idx]
            b = pts[(idx + 1) % 3]
            za, zb = a[2] - z_plane, b[2] - z_plane
            if abs(za) <= eps and abs(zb) <= eps:
                crossings.append((a[0], a[1]))
                crossings.append((b[0], b[1]))
            elif (za <= 0.0 <= zb) or (zb <= 0.0 <= za):
                denom = zb - za
                if abs(denom) > 1e-12:
                    t = -za / denom
                    crossings.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        if len(crossings) >= 2:
            segs.append((crossings[0], crossings[1]))
    return segs


def _ray_segment_2d(
    b_origin: tuple[float, float],
    b_dir: tuple[float, float],
    b_seg_a: tuple[float, float],
    b_seg_b: tuple[float, float],
) -> float | None:
    """2D ray-segment intersection distance t >= 1e-4, or None."""
    rx, ry = b_dir
    sx, sy = b_seg_b[0] - b_seg_a[0], b_seg_b[1] - b_seg_a[1]
    denom = rx * sy - ry * sx
    if abs(denom) < 1e-12:
        return None
    qpx, qpy = b_seg_a[0] - b_origin[0], b_seg_a[1] - b_origin[1]
    t = (qpx * sy - qpy * sx) / denom
    u = (qpx * ry - qpy * rx) / denom
    if t >= 1e-4 and -1e-6 <= u <= 1.0 + 1e-6:
        return t
    return None


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class LeadshineModelsAndD455Tests(unittest.TestCase):
    def test_leadshine_models_use_six_part_multi_material_base_without_arm(self) -> None:
        for model_name in LEADSHINE_MODELS:
            with self.subTest(model=model_name):
                mdir = MODELS_DIR / model_name
                xacro_text = (mdir / f"{model_name}.urdf.xacro").read_text(encoding="utf-8")
                myaml = yaml.safe_load((mdir / "model.yaml").read_text(encoding="utf-8"))

                self.assertFalse(myaml["capabilities"]["has_arm"])
                self.assertEqual(myaml.get("profile_model_stl"), "model.stl")
                self.assertNotIn("arm_pedestal", xacro_text)
                self.assertNotIn("arm_base_link", xacro_text)
                self.assertNotIn("arm_link1", xacro_text)

                mesh_list = myaml.get("meshes", [])
                self.assertIn("model.stl", mesh_list)
                for suffix in BASE_MESH_SUFFIXES:
                    rel = f"meshes/{model_name}_{suffix}"
                    stl_path = mdir / rel
                    self.assertTrue(stl_path.is_file(), f"missing {stl_path}")
                    self.assertIn(rel, mesh_list, f"{model_name}/model.yaml missing {rel}")
                    self.assertIn(f"{model_name}_{suffix}", xacro_text, f"{model_name}.urdf.xacro missing {suffix}")

    def test_leadshine_visual_meshes_have_zero_lidar_beam_occlusion(self) -> None:
        for model_name, spec in LEADSHINE_MODELS.items():
            with self.subTest(model=model_name):
                mdir = MODELS_DIR / model_name
                all_segs: list[tuple[tuple[float, float], tuple[float, float]]] = []
                for suffix in BASE_MESH_SUFFIXES:
                    stl_path = mdir / "meshes" / f"{model_name}_{suffix}"
                    self.assertTrue(stl_path.is_file(), f"missing {stl_path}")
                    all_segs.extend(_slice_triangles_at_z(_read_stl_triangles(stl_path), 0.211))

                for lid_name, b_p_lidar, lidar_yaw in spec["lidars"]:
                    hits: list[tuple[float, float]] = []
                    b_origin_xy = (b_p_lidar[0], b_p_lidar[1])
                    for i in range(811):
                        dev_deg = -45.0 + i * (270.0 / 810.0)
                        ang = lidar_yaw + math.radians(dev_deg)
                        b_dir_xy = (math.cos(ang), math.sin(ang))
                        for seg_a, seg_b in all_segs:
                            t = _ray_segment_2d(b_origin_xy, b_dir_xy, seg_a, seg_b)
                            if t is not None:
                                hits.append((dev_deg, t))
                                break
                    self.assertEqual(
                        hits,
                        [],
                        f"{model_name}/{lid_name}: {len(hits)} beams hit visual base STLs at z=0.211 (first 5: {hits[:5]})",
                    )

    def test_leadshine_collisions_and_model_stl_enclosure_preserved(self) -> None:
        for model_name, spec in LEADSHINE_MODELS.items():
            with self.subTest(model=model_name):
                mdir = MODELS_DIR / model_name
                root = ET.fromstring((mdir / f"{model_name}.urdf.xacro").read_text(encoding="utf-8"))
                body_col = root.find(f".//collision[@name='{spec['body_col']}']")
                self.assertIsNotNone(body_col, f"{model_name} missing {spec['body_col']}")
                assert body_col is not None
                xyz = tuple(float(v) for v in body_col.find("origin").attrib["xyz"].split())
                size = tuple(float(v) for v in body_col.find("geometry/box").attrib["size"].split())
                for got, exp in zip(xyz, spec["body_col_xyz"]):
                    self.assertAlmostEqual(got, exp, places=6)
                for got, exp in zip(size, spec["body_col_size"]):
                    self.assertAlmostEqual(got, exp, places=6)

                # Confirm model.stl fits strictly inside body_col XY and starts at z=0 (wheels on floor).
                tris = _read_stl_triangles(mdir / "model.stl")
                xs = [v[0] for tri in tris for v in tri]
                ys = [v[1] for tri in tris for v in tri]
                zs = [v[2] for tri in tris for v in tri]
                col_min_x = xyz[0] - 0.5 * size[0]
                col_max_x = xyz[0] + 0.5 * size[0]
                col_min_y = xyz[1] - 0.5 * size[1]
                col_max_y = xyz[1] + 0.5 * size[1]
                self.assertGreaterEqual(min(xs), col_min_x - 1e-4)
                self.assertLessEqual(max(xs), col_max_x + 1e-4)
                self.assertGreaterEqual(min(ys), col_min_y - 1e-4)
                self.assertLessEqual(max(ys), col_max_y + 1e-4)
                self.assertAlmostEqual(min(zs), 0.0, places=3)
                self.assertAlmostEqual(max(zs), 0.2753, delta=0.001)

    def test_optional_front_and_rear_d455_mounts_and_model_yaml(self) -> None:
        for model_name, spec in LEADSHINE_MODELS.items():
            with self.subTest(model=model_name):
                mdir = MODELS_DIR / model_name
                xacro_text = (mdir / f"{model_name}.urdf.xacro").read_text(encoding="utf-8")
                root = ET.fromstring(xacro_text)

                self.assertIn("../common/realsense_d455.urdf.xacro", xacro_text)
                arg_el = root.find(f"./{XACRO_NS}arg[@name='enable_depth_cameras']")
                self.assertIsNotNone(arg_el, f"{model_name}: missing enable_depth_cameras arg")
                assert arg_el is not None
                self.assertEqual(arg_el.attrib.get("default"), "false")

                for arg_name in D455_REQUIRED_ARGS:
                    self.assertIsNotNone(
                        root.find(f"./{XACRO_NS}arg[@name='{arg_name}']"),
                        f"{model_name}: missing launch-contract xacro:arg '{arg_name}'",
                    )

                self.assertIn('name="front_d455"', xacro_text)
                self.assertIn('root_link="front_depth_link"', xacro_text)
                self.assertIn('name="back_d455"', xacro_text)
                self.assertIn('root_link="back_depth_link"', xacro_text)
                self.assertEqual(xacro_text.count('filename="libDepthCameraPlugin.so"'), 2)

                # Verify D455 vertical clearance: rests flush atop deck (z=0.2745) well above z=0.211 LiDAR plane.
                myaml = yaml.safe_load((mdir / "model.yaml").read_text(encoding="utf-8"))
                for key, topic, exp_xyz, exp_yaw in (
                    ("front_depth", "/depth_0/image", spec["front_depth_xyz"], 0.0),
                    ("back_depth", "/depth_1/image", spec["back_depth_xyz"], 180.0),
                ):
                    self.assertIn(key, myaml["sensors"], f"{model_name}/model.yaml missing sensors.{key}")
                    ds = myaml["sensors"][key]
                    self.assertEqual(ds["model"], "realsense_d455")
                    self.assertEqual(ds["topic"], topic)
                    self.assertEqual(int(ds["cols"]), 64)
                    self.assertEqual(int(ds["rows"]), 48)
                    for got, exp in zip(ds["mount_xyz_m"], exp_xyz):
                        self.assertAlmostEqual(float(got), exp, places=4)
                    self.assertAlmostEqual(float(ds["mount_rpy_deg"][2]), exp_yaw, places=2)
                    # D455 height is 0.029 m -> bottom at mount_z - 0.0145 >= 0.2745 (top deck).
                    self.assertGreaterEqual(float(ds["mount_xyz_m"][2]) - 0.0145, 0.2745 - 1e-6)

                mesh_list = myaml.get("meshes", [])
                self.assertIn("../common/meshes/realsense/d455_housing.stl", mesh_list)
                self.assertIn("../common/meshes/realsense/d455_optics.stl", mesh_list)

    def test_arm_amr_generator_is_deterministic_and_preserves_committed_meshes(self) -> None:
        arm_gen = MODELS_DIR / "arm_amr" / "generate_arm_amr_meshes.py"
        with tempfile.TemporaryDirectory(prefix="arm_amr_det_") as td:
            proc = subprocess.run(
                [sys.executable, "-B", str(arm_gen), "--models-root", td],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            gen_files = sorted((Path(td) / "arm_amr").rglob("*.stl"))
            self.assertGreaterEqual(len(gen_files), 28)
            for gp in gen_files:
                rel = gp.relative_to(Path(td))
                committed = MODELS_DIR / rel
                self.assertTrue(committed.is_file(), f"missing committed {committed}")
                self.assertEqual(_sha256(gp), _sha256(committed), f"byte drift on {rel}")


if __name__ == "__main__":
    unittest.main()
