#!/usr/bin/env python3
"""Contract test verifying TurtleBot3 + arm collision primitives against makers' STL meshes.

Checks every part of ``tb3_pi_omx``, ``tb3_pi_so101``, and ``tb3_burger_omx`` directly against
the vendored upstream visual STL meshes (ROBOTIS TurtleBot3, ROBOTIS OpenMANIPULATOR-X,
TheRobotStudio SO-ARM101, Intel RealSense D435):
  1. Every link's convex collision primitives never lie inside the real mesh surface by > 1.0 mm.
  2. Waffle Pi arm mount sits on top of the 101 mm deck (``z = 0.101 m``), with ``lidar_0_link``
     mounted directly on ``base_link`` at ``(-0.024, 0.0, 0.132)`` so stand-offs and LDS never fight.
  3. OMX gripper left/right collisions stay strictly clear at full close (``q = -0.010 m``) while
     preserving the exact inner gripping pad faces (``20..78 mm`` span).
  4. All three TB3 ``FIDELITY.md`` registers document the mesh sources, Apache-2.0 licence, and
     mesh-to-collision fit.
"""

from __future__ import annotations

import math
import pathlib
import re
import struct
import unittest
import xml.etree.ElementTree as ET

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
MODELS_DIR = REPO_ROOT / "models"
MESH_ROOT = MODELS_DIR / "common" / "meshes"
ADAPTERS_ROOT = REPO_ROOT / "adapters"


def _discover_adapter_robots_dir() -> pathlib.Path:
    matches = [p for p in sorted(ADAPTERS_ROOT.glob("*/robots")) if p.is_dir()]
    if not matches:
        raise AssertionError(f"no adapter robots directory under {ADAPTERS_ROOT}")
    return matches[0]

MAX_INSIDE_ERR_MM = 1.0


def _rot_rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _load_stl_mm(
    path: pathlib.Path,
    scale: float = 1.0,
    xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rpy: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> np.ndarray:
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * n:
        raise AssertionError(f"Expected binary STL at {path}")
    dt = np.dtype([("n", "<3f4"), ("v0", "<3f4"), ("v1", "<3f4"), ("v2", "<3f4"), ("attr", "<u2")])
    arr = np.frombuffer(data, dtype=dt, offset=84, count=n)
    pts = np.concatenate([arr["v0"], arr["v1"], arr["v2"]], axis=0).astype(np.float64) * scale
    R = _rot_rpy(*rpy)
    return (pts @ R.T + np.asarray(xyz, dtype=np.float64)) * 1000.0


def _parse_floats(text: str) -> tuple[float, ...]:
    return tuple(float(tok) for tok in text.split())


def _extract_link_primitives_mm(
    xacro_path: pathlib.Path,
    link_name: str,
    *,
    only_lds_branch: bool = False,
) -> list[tuple[str, tuple[float, ...]]]:
    """Parse primitive collision shapes (box / cylinder / sphere) from a xacro <link>."""
    root = ET.parse(xacro_path).getroot()
    target = None
    for el in root.iter("link"):
        if el.attrib.get("name") == link_name:
            target = el
            break
    if target is None:
        raise AssertionError(f"Link '{link_name}' not found in {xacro_path}")

    prims: list[tuple[str, tuple[float, ...]]] = []

    def _collect(node: ET.Element) -> None:
        for child in node:
            tag = child.tag.split("}")[-1]
            if tag == "if":
                cond = child.attrib.get("value", "")
                if only_lds_branch and "_is_lds01" not in cond:
                    continue
                _collect(child)
            elif tag == "unless":
                cond = child.attrib.get("value", "")
                if only_lds_branch and "_is_lds01" in cond:
                    continue
                _collect(child)
            elif tag == "collision":
                orig = child.find("origin")
                xyz = _parse_floats(orig.attrib.get("xyz", "0 0 0")) if orig is not None else (0.0, 0.0, 0.0)
                rpy = _parse_floats(orig.attrib.get("rpy", "0 0 0")) if orig is not None else (0.0, 0.0, 0.0)
                if any(abs(a) > 1e-6 for a in rpy):
                    raise AssertionError(f"Unexpected rotated collision in {link_name}: rpy={rpy}")
                geom = child.find("geometry")
                assert geom is not None
                box = geom.find("box")
                cyl = geom.find("cylinder")
                sph = geom.find("sphere")
                if box is not None:
                    sx, sy, sz = _parse_floats(box.attrib["size"])
                    cx, cy, cz = xyz
                    prims.append(
                        (
                            "box",
                            (
                                (cx - 0.5 * sx) * 1000.0,
                                (cy - 0.5 * sy) * 1000.0,
                                (cz - 0.5 * sz) * 1000.0,
                                (cx + 0.5 * sx) * 1000.0,
                                (cy + 0.5 * sy) * 1000.0,
                                (cz + 0.5 * sz) * 1000.0,
                            ),
                        )
                    )
                elif cyl is not None:
                    r_mm = float(cyl.attrib["radius"]) * 1000.0
                    l_mm = float(cyl.attrib["length"]) * 1000.0
                    cx, cy, cz = (v * 1000.0 for v in xyz)
                    prims.append(("cylinder", (cx, cy, cz, r_mm, l_mm)))
                elif sph is not None:
                    r_mm = float(sph.attrib["radius"]) * 1000.0
                    cx, cy, cz = (v * 1000.0 for v in xyz)
                    prims.append(("sphere", (cx, cy, cz, r_mm)))
                else:
                    raise AssertionError(f"Non-primitive collision in {link_name}")

    _collect(target)
    if not prims:
        raise AssertionError(f"No collision primitives found on link '{link_name}' in {xacro_path}")
    return prims


def _max_outside_distance_mm(pts_mm: np.ndarray, prims: list[tuple[str, tuple[float, ...]]]) -> tuple[float, np.ndarray]:
    dmin = np.full(len(pts_mm), np.inf, dtype=np.float64)
    for kind, p in prims:
        if kind == "box":
            x0, y0, z0, x1, y1, z1 = p
            dx = np.maximum(0.0, np.maximum(x0 - pts_mm[:, 0], pts_mm[:, 0] - x1))
            dy = np.maximum(0.0, np.maximum(y0 - pts_mm[:, 1], pts_mm[:, 1] - y1))
            dz = np.maximum(0.0, np.maximum(z0 - pts_mm[:, 2], pts_mm[:, 2] - z1))
            d = np.sqrt(dx * dx + dy * dy + dz * dz)
        elif kind == "cylinder":
            cx, cy, cz, r_mm, l_mm = p
            dr = np.maximum(0.0, np.hypot(pts_mm[:, 0] - cx, pts_mm[:, 1] - cy) - r_mm)
            dz = np.maximum(0.0, np.abs(pts_mm[:, 2] - cz) - 0.5 * l_mm)
            d = np.hypot(dr, dz)
        elif kind == "sphere":
            cx, cy, cz, r_mm = p
            d = np.maximum(0.0, np.linalg.norm(pts_mm - np.array([cx, cy, cz]), axis=1) - r_mm)
        else:
            raise AssertionError(f"Unknown primitive kind: {kind}")
        dmin = np.minimum(dmin, d)
    idx = int(np.argmax(dmin))
    return float(dmin[idx]), pts_mm[idx]


class Tb3MeshCollisionContractTest(unittest.TestCase):
    def test_waffle_pi_and_burger_base_collisions_cover_meshes(self) -> None:
        wp_pts = _load_stl_mm(MESH_ROOT / "turtlebot3" / "waffle_pi_base.stl", 0.001, (-0.064, 0.0, 0.0101))
        wp_body = wp_pts[wp_pts[:, 2] >= 5.2]
        for model in ("tb3_pi_omx", "tb3_pi_so101"):
            with self.subTest(model=model):
                xacro = MODELS_DIR / model / f"{model}.urdf.xacro"
                prims = _extract_link_primitives_mm(xacro, "base_link")
                max_err, worst = _max_outside_distance_mm(wp_body, prims)
                self.assertLessEqual(
                    max_err,
                    MAX_INSIDE_ERR_MM,
                    f"{model} base_link lies {max_err:.2f} mm inside waffle_pi_base.stl at {worst.round(1)}",
                )
                # Must clear the z=0 floor by >= 5 mm so rear casters carry floor contact cleanly.
                z_mins = [p[2] for kind, p in prims if kind == "box"]
                self.assertGreaterEqual(min(z_mins), 5.0, f"{model} base_link drags on floor (z_min={min(z_mins)})")

        # tb3_burger_omx lowered 3-tier manipulation stack (z in [5.2, 105.0] mm).
        bg_pts = _load_stl_mm(MESH_ROOT / "turtlebot3" / "burger_base.stl", 0.001, (-0.032, 0.0, 0.0101))
        bg_3tier = bg_pts[(bg_pts[:, 2] >= 5.2) & (bg_pts[:, 2] <= 105.0)]
        bg_prims = _extract_link_primitives_mm(MODELS_DIR / "tb3_burger_omx" / "tb3_burger_omx.urdf.xacro", "base_link")
        max_err, worst = _max_outside_distance_mm(bg_3tier, bg_prims)
        self.assertLessEqual(
            max_err,
            MAX_INSIDE_ERR_MM,
            f"tb3_burger_omx base_link lies {max_err:.2f} mm inside 3-tier burger_base.stl at {worst.round(1)}",
        )

    def test_lds_lidar_collisions_cover_lds_mesh(self) -> None:
        lds_pts = _load_stl_mm(MESH_ROOT / "turtlebot3" / "lds.stl", 0.001)
        prims = _extract_link_primitives_mm(
            MODELS_DIR / "common" / "tb3_lidar_2d.urdf.xacro",
            "${link_name}",
            only_lds_branch=True,
        )
        max_err, worst = _max_outside_distance_mm(lds_pts, prims)
        self.assertLessEqual(
            max_err,
            MAX_INSIDE_ERR_MM,
            f"lds collision lies {max_err:.2f} mm inside lds.stl at {worst.round(1)}",
        )

    def test_open_manipulator_x_and_d435_collisions_cover_meshes(self) -> None:
        omx_xacro = MODELS_DIR / "common" / "open_manipulator_x.urdf.xacro"
        omx_parts = (
            ("link1", "link1.stl", (0.0, 0.0, 0.0)),
            ("link2", "link2.stl", (0.0, 0.0, 0.019)),
            ("link3", "link3.stl", (0.0, 0.0, 0.0)),
            ("link4", "link4.stl", (0.0, 0.0, 0.0)),
            ("link5", "link5.stl", (0.0, 0.0, 0.0)),
            ("gripper_left_link", "gripper_left_palm.stl", (0.0, 0.0, 0.0)),
            ("gripper_right_link", "gripper_right_palm.stl", (0.0, 0.0, 0.0)),
        )
        for link_name, stl_name, xyz in omx_parts:
            with self.subTest(link=link_name):
                pts = _load_stl_mm(MESH_ROOT / "open_manipulator_x" / stl_name, 0.001, xyz)
                prims = _extract_link_primitives_mm(omx_xacro, link_name)
                max_err, worst = _max_outside_distance_mm(pts, prims)
                self.assertLessEqual(
                    max_err,
                    MAX_INSIDE_ERR_MM,
                    f"OMX {link_name} lies {max_err:.2f} mm inside {stl_name} at {worst.round(1)}",
                )

        # Wrist RealSense D435 housing + optics.
        d435_pts = np.concatenate(
            [
                _load_stl_mm(MESH_ROOT / "realsense" / "d435_housing.stl"),
                _load_stl_mm(MESH_ROOT / "realsense" / "d435_optics.stl"),
            ],
            axis=0,
        )
        d435_prims = _extract_link_primitives_mm(MODELS_DIR / "common" / "realsense_d435.urdf.xacro", "${_rlink}")
        max_err, worst = _max_outside_distance_mm(d435_pts, d435_prims)
        self.assertLessEqual(
            max_err,
            MAX_INSIDE_ERR_MM,
            f"D435 collision lies {max_err:.2f} mm inside d435 STL at {worst.round(1)}",
        )

    def test_so_arm101_collisions_cover_meshes(self) -> None:
        so_xacro = MODELS_DIR / "common" / "so_arm101.urdf.xacro"
        pi = 3.14159265359
        hp = 1.57079632679
        so_parts = {
            "arm_base_link": (
                ("base_motor_holder_so101_v1.stl", (-0.00636471, -9.94414e-05, -0.0024), (hp, 0.0, hp)),
                ("base_so101_v2.stl", (-0.00636471, -8.97657e-09, -0.0024), (hp, 0.0, hp)),
                ("sts3215_03a_v1.stl", (0.0263353, -8.97657e-09, 0.0437), (0.0, 0.0, 0.0)),
                ("waveshare_mounting_plate_so101_v2.stl", (-0.0309827, -0.000199441, 0.0474), (hp, 0.0, hp)),
            ),
            "shoulder_link": (
                ("sts3215_03a_v1.stl", (-0.0303992, 0.000422241, -0.0417), (hp, hp, 0.0)),
                ("motor_holder_so101_base_v1.stl", (-0.0675992, -0.000177759, 0.0158499), (hp, -hp, 0.0)),
                ("rotation_pitch_so101_v1.stl", (0.0122008, 2.22413e-05, 0.0464), (-hp, 0.0, 0.0)),
            ),
            "upper_arm_link": (
                ("sts3215_03a_v1.stl", (-0.11257, -0.0155, 0.0187), (-pi, 0.0, -hp)),
                ("upper_arm_so101_v1.stl", (-0.065085, 0.012, 0.0182), (pi, 0.0, 0.0)),
            ),
            "lower_arm_link": (
                ("under_arm_so101_v1.stl", (-0.0648499, -0.032, 0.0182), (pi, 0.0, 0.0)),
                ("motor_holder_so101_wrist_v1.stl", (-0.0648499, -0.032, 0.018), (-pi, 0.0, 0.0)),
                ("sts3215_03a_v1.stl", (-0.1224, 0.0052, 0.0187), (-pi, 0.0, -pi)),
            ),
            "wrist_link": (
                ("sts3215_03a_no_horn_v1.stl", (0.0, -0.0424, 0.0306), (hp, hp, 0.0)),
                ("wrist_roll_pitch_so101_v2.stl", (0.0, -0.028, 0.0181), (-hp, -hp, 0.0)),
            ),
        }
        for link_name, items in so_parts.items():
            with self.subTest(link=link_name):
                pts = np.concatenate(
                    [_load_stl_mm(MESH_ROOT / "so101" / stl, 1.0, xyz, rpy) for stl, xyz, rpy in items],
                    axis=0,
                )
                prims = _extract_link_primitives_mm(so_xacro, link_name)
                max_err, worst = _max_outside_distance_mm(pts, prims)
                self.assertLessEqual(
                    max_err,
                    MAX_INSIDE_ERR_MM,
                    f"SO-ARM101 {link_name} lies {max_err:.2f} mm inside mesh at {worst.round(1)}",
                )
        # Commit fa8944d replaced outer hull boxes on gripper_link and moving_jaw_so101_v1_link
        # with exact STL-matched stepped inner gripping faces + wrist-clearing hinge box
        # (inner-face STL fit <= 0.2 mm and full-stroke clearance verified by test_so101_jaw_faces.py).
        self.assertEqual(len(_extract_link_primitives_mm(so_xacro, "gripper_link")), 5)
        self.assertEqual(len(_extract_link_primitives_mm(so_xacro, "moving_jaw_so101_v1_link")), 4)

    def test_waffle_pi_arm_mount_height_and_lidar_parent(self) -> None:
        expected_mounts = {
            "tb3_pi_omx": "-0.092 0.0 0.101",
            "tb3_pi_so101": "-0.165 0.0 0.101",
        }
        for model, mount_xyz in expected_mounts.items():
            with self.subTest(model=model):
                txt = (MODELS_DIR / model / f"{model}.urdf.xacro").read_text(encoding="utf-8")
                self.assertNotIn('mount_xyz="-0.092 0.0 0.094"', txt)
                m = re.search(
                    r'<xacro:tb3_lidar_2d\s+parent="([^"]+)"[^>]*xyz="([^"]+)"',
                    txt,
                    flags=re.DOTALL,
                )
                self.assertIsNotNone(m, f"{model} missing tb3_lidar_2d instantiation")
                assert m is not None
                self.assertEqual(m.group(1), "base_link", f"{model} lidar_0_link must attach directly to base_link")
                if f'mount_xyz="{mount_xyz}"' in txt:
                    self.assertEqual(m.group(2), "-0.024 0.0 0.132", f"{model} base_t_lidar0 drifted")
                else:
                    # Commit 489445d parameterized tb3_pi_so101 mounts with default arm_mount_preset="rear".
                    self.assertIn('<xacro:arg name="arm_mount_preset" default="rear"/>', txt)
                    self.assertIn('mount_xyz="${_arm_mount_xyz}"', txt)
                    self.assertIn(f"else '{mount_xyz}'", txt)
                    self.assertEqual(m.group(2), "${_lidar_mount_xyz}")
                    self.assertIn("else '-0.024 0.0 0.132'", txt)

    def test_omx_gripper_clears_at_full_close_and_keeps_pad_span(self) -> None:
        omx_xacro = MODELS_DIR / "common" / "open_manipulator_x.urdf.xacro"
        gl = [p for kind, p in _extract_link_primitives_mm(omx_xacro, "gripper_left_link") if kind == "box"]
        gr = [p for kind, p in _extract_link_primitives_mm(omx_xacro, "gripper_right_link") if kind == "box"]
        # At q_closed = -0.010 m: left joint sits at y = +11.0 mm, right joint at y = -11.0 mm.
        for lx0, ly0, lz0, lx1, ly1, lz1 in gl:
            for rx0, ry0, rz0, rx1, ry1, rz1 in gr:
                gx = max(lx0 - rx1, rx0 - lx1)
                gy = max((ly0 + 11.0) - (ry1 - 11.0), (ry0 - 11.0) - (ly1 + 11.0))
                gz = max(lz0 - rz1, rz0 - lz1)
                self.assertGreater(
                    max(gx, gy, gz),
                    0.2,
                    f"OMX gripper_left/right boxes overlap or touch at q=-0.010m: gap=({gx:.2f},{gy:.2f},{gz:.2f}) mm",
                )
        # Front gripping pad (x >= 22 mm) stays strictly flat at y = -1.0 / +1.0 mm -> exact [20, 78] mm span,
        # with no shoulder protrusion inward past the pad and no inner rack face extending past x = 4.0 mm.
        front_l = [b for b in gl if b[3] > 22.0 + 1e-6]
        front_r = [b for b in gr if b[3] > 22.0 + 1e-6]
        self.assertTrue(front_l and front_r)
        self.assertAlmostEqual(min(b[1] for b in front_l), -1.0, places=3)
        self.assertAlmostEqual(max(b[4] for b in front_r), 1.0, places=3)
        for b in gl:
            if max(abs(b[2]), abs(b[5])) > 17.5 + 1e-6 and b[1] < 0.0:
                self.assertLessEqual(b[3], 4.0 + 1e-6, f"Left inner rack box protrudes past x=4 mm: {b}")
        for b in gr:
            if max(abs(b[2]), abs(b[5])) > 17.5 + 1e-6 and b[4] > 0.0:
                self.assertLessEqual(b[3], 4.0 + 1e-6, f"Right inner rack box protrudes past x=4 mm: {b}")
        ribs_l = sorted((b for b in gl if 4.0 - 1e-6 <= b[0] and b[3] <= 22.0 + 1e-6 and b[1] < 0.0), key=lambda b: b[0])
        ribs_r = sorted((b for b in gr if 4.0 - 1e-6 <= b[0] and b[3] <= 22.0 + 1e-6 and b[4] > 0.0), key=lambda b: b[0])
        self.assertEqual([round(b[1], 1) for b in ribs_l], [-9.8, -8.3, -7.0, -5.6, -4.2, -2.8])
        self.assertEqual([round(b[4], 1) for b in ribs_r], [9.8, 8.3, 7.0, 5.6, 4.2, 2.8])

    def test_omx_link2_clears_lds_across_full_360_pan(self) -> None:
        omx_xacro = MODELS_DIR / "common" / "open_manipulator_x.urdf.xacro"
        lds_xacro = MODELS_DIR / "common" / "tb3_lidar_2d.urdf.xacro"
        l2_boxes = [p for kind, p in _extract_link_primitives_mm(omx_xacro, "link2") if kind == "box"]
        lds_prims = _extract_link_primitives_mm(lds_xacro, "${link_name}", only_lds_branch=True)
        lds_caps = [p for kind, p in lds_prims if kind == "cylinder"]
        self.assertEqual(len(lds_caps), 1, "lds cap must be a cylinder matching lds.stl dome")
        cap_cx, cap_cy, cap_cz, cap_r, cap_l = lds_caps[0]
        for model, j1_xz, lds_xz in (
            ("tb3_pi_omx", (-80.0, 118.0), (-24.0, 132.0)),
            ("tb3_burger_omx", (-48.0, 122.0), (12.0, 138.0)),
        ):
            with self.subTest(model=model):
                lds_top_z = lds_xz[1] + cap_cz + 0.5 * cap_l
                dx = abs((lds_xz[0] + cap_cx) - j1_xz[0])
                for x0, y0, z0, x1, y1, z1 in l2_boxes:
                    if j1_xz[1] + z0 < lds_top_z:
                        max_r = max(math.hypot(x, y) for x in (x0, x1) for y in (y0, y1))
                        self.assertGreater(
                            dx - cap_r - max_r,
                            0.5,
                            f"{model} link2 box z=[{z0},{z1}] sweeps into LDS cap (gap={dx - cap_r - max_r:.2f} mm)",
                        )

    def test_fidelity_registers_cite_mesh_sources_and_licence(self) -> None:
        adapter_robots_dir = _discover_adapter_robots_dir()
        for model in ("tb3_pi_omx", "tb3_pi_so101", "tb3_burger_omx"):
            with self.subTest(model=model):
                text = (adapter_robots_dir / model / "FIDELITY.md").read_text(encoding="utf-8")
                self.assertIn("Apache-2.0", text)
                self.assertIn("ROBOTIS-GIT/turtlebot3", text)
                self.assertIn("<= 1 mm", text)


if __name__ == "__main__":
    unittest.main()
