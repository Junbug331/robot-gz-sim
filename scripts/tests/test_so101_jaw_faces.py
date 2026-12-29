#!/usr/bin/env python3
"""Verify SO-ARM101 stepped jaw collision boxes against STL meshes and full-range self-collision clearance."""

from __future__ import annotations

import math
import os
import struct
import unittest
import xml.etree.ElementTree as ET

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(TESTS_DIR, "..", ".."))
XACRO_PATH = os.path.join(SIM_DIR, "models", "common", "so_arm101.urdf.xacro")
MESH_DIR = os.path.join(SIM_DIR, "models", "common", "meshes", "so101")


def _load_stl_verts(path: str) -> list[tuple[float, float, float]]:
    with open(path, "rb") as fh:
        data = fh.read()
    n_tri = struct.unpack_from("<I", data, 80)[0]
    verts: list[tuple[float, float, float]] = []
    for i in range(n_tri):
        off = 84 + 50 * i + 12
        v = struct.unpack_from("<9f", data, off)
        verts.append((v[0], v[1], v[2]))
        verts.append((v[3], v[4], v[5]))
        verts.append((v[6], v[7], v[8]))
    return verts


def _mat_mul(A: list[list[float]], B: list[list[float]]) -> list[list[float]]:
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mat_vec(A: list[list[float]], v: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
        A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
        A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2],
    )


def _rpy_mat(r: float, p: float, y: float) -> list[list[float]]:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]
    Ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]
    Rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]]
    return _mat_mul(_mat_mul(Rz, Ry), Rx)


def _dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _obb_margin(
    cA: tuple[float, float, float],
    RA: list[list[float]],
    hA: tuple[float, float, float],
    cB: tuple[float, float, float],
    RB: list[list[float]],
    hB: tuple[float, float, float],
) -> float:
    d = (cB[0] - cA[0], cB[1] - cA[1], cB[2] - cA[2])
    colsA = [(RA[0][i], RA[1][i], RA[2][i]) for i in range(3)]
    colsB = [(RB[0][i], RB[1][i], RB[2][i]) for i in range(3)]
    axes = list(colsA) + list(colsB)
    for a in colsA:
        for b in colsB:
            cr = _cross(a, b)
            n = math.sqrt(_dot(cr, cr))
            if n > 1e-9:
                axes.append((cr[0] / n, cr[1] / n, cr[2] / n))
    best = -1e9
    for ax in axes:
        rA = sum(hA[k] * abs(_dot(colsA[k], ax)) for k in range(3))
        rB = sum(hB[k] * abs(_dot(colsB[k], ax)) for k in range(3))
        sep = abs(_dot(d, ax)) - (rA + rB)
        if sep > best:
            best = sep
    return best


def _extract_link_boxes(root: ET.Element, link_name: str) -> list[tuple[str, tuple[float, float, float], tuple[float, float, float]]]:
    out = []
    for link in root.iter("link"):
        if link.attrib.get("name") != link_name:
            continue
        for col in link.findall("collision"):
            org = col.find("origin")
            box = col.find("./geometry/box")
            if org is None or box is None:
                continue
            xyz = tuple(float(x) for x in org.attrib["xyz"].split())
            sz = tuple(float(x) for x in box.attrib["size"].split())
            out.append((col.attrib.get("name", ""), xyz, sz))
    return out


class TestSo101JawFaces(unittest.TestCase):
    def test_stepped_boxes_match_stl_meshes_and_clear_wrist_across_full_stroke(self) -> None:
        root = ET.parse(XACRO_PATH).getroot()
        gripper_boxes = _extract_link_boxes(root, "gripper_link")
        moving_boxes = _extract_link_boxes(root, "moving_jaw_so101_v1_link")
        wrist_boxes = _extract_link_boxes(root, "wrist_link")

        fixed_pads = [(c, s) for n, c, s in gripper_boxes if n != "so101_gripper_housing_col"]
        self.assertEqual(len(fixed_pads), 4, "expected 4 stepped fixed-finger boxes on gripper_link")
        self.assertEqual(len(moving_boxes), 4, "expected 3 stepped moving-jaw boxes + 1 hinge box")

        # 1. Verify fixed finger inner faces (+X face of each pad) match wrist_roll_follower_so101_v1.stl within 0.2 mm.
        vf = _load_stl_verts(os.path.join(MESH_DIR, "wrist_roll_follower_so101_v1.stl"))
        Rf = _rpy_mat(-math.pi, 0.0, 0.0)
        tf = (0.0, -0.000218214, 0.000949706)
        vf_g = [tuple(_mat_vec(Rf, v)[k] + tf[k] for k in range(3)) for v in vf]
        for (cx, cy, cz), (sx, sy, sz) in fixed_pads:
            z0, z1 = cz - sz / 2.0, cz + sz / 2.0
            face_x = cx + sx / 2.0
            sub = [v[0] for v in vf_g if (z0 + 0.0008 <= v[2] <= z1 - 0.0008 and abs(v[1]) <= 0.007)]
            self.assertTrue(sub, f"no mesh vertices in fixed pad z=[{z0:.4f},{z1:.4f}]")
            self.assertAlmostEqual(max(sub), face_x, delta=0.0002)

        # 2. Verify moving jaw inner faces (-X face of the 3 finger boxes) match moving_jaw_so101_v1.stl within 0.2 mm.
        vm = _load_stl_verts(os.path.join(MESH_DIR, "moving_jaw_so101_v1.stl"))
        vm_j = [(v[0], v[1], v[2] + 0.0189) for v in vm]
        moving_pads = [(c, s) for n, c, s in moving_boxes if n != "so101_moving_jaw_hinge_col"]
        self.assertEqual(len(moving_pads), 3)
        for (cx, cy, cz), (sx, sy, sz) in moving_pads:
            y0, y1 = cy - sy / 2.0, cy + sy / 2.0
            face_x = cx - sx / 2.0
            sub = [v[0] for v in vm_j if (y0 + 0.0008 <= v[1] <= y1 - 0.0008 and abs(v[2] - 0.0189) <= 0.008)]
            self.assertTrue(sub, f"no mesh vertices in moving pad y=[{y0:.4f},{y1:.4f}]")
            self.assertAlmostEqual(min(sub), face_x, delta=0.0002)

        # 3. Verify zero self-collision across full empty-jaw close sweep (1.7453 .. -0.1745 rad) & wrist roll.
        I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        t_gj = (0.0202, 0.0188, -0.0234)
        R_gj0 = _rpy_mat(math.pi / 2.0, 0.0, 0.0)
        t_wg = (0.0, -0.0611, 0.0181)
        R_wg0 = _rpy_mat(math.pi / 2.0, 0.0486795, math.pi)

        min_jf = 1e9
        min_jw = 1e9
        for i in range(49):
            q_jaw = -0.174533 + (1.74533 - (-0.174533)) * (i / 48.0)
            R_gj = _mat_mul(R_gj0, _rpy_mat(0.0, 0.0, q_jaw))
            for _, cm, sm in moving_boxes:
                hm = (sm[0] / 2.0, sm[1] / 2.0, sm[2] / 2.0)
                cm_g = tuple(_mat_vec(R_gj, cm)[k] + t_gj[k] for k in range(3))
                for cf, sf in fixed_pads:
                    hf = (sf[0] / 2.0, sf[1] / 2.0, sf[2] / 2.0)
                    min_jf = min(min_jf, _obb_margin(cm_g, R_gj, hm, cf, I3, hf))
            for j in range(13):
                q_wr = -2.85 + (2.95 - (-2.85)) * (j / 12.0)
                R_wg = _mat_mul(R_wg0, _rpy_mat(0.0, 0.0, q_wr))
                R_wj = _mat_mul(R_wg, R_gj)
                t_wj = tuple(_mat_vec(R_wg, t_gj)[k] + t_wg[k] for k in range(3))
                for _, cm, sm in moving_boxes:
                    hm = (sm[0] / 2.0, sm[1] / 2.0, sm[2] / 2.0)
                    cm_w = tuple(_mat_vec(R_wj, cm)[k] + t_wj[k] for k in range(3))
                    for _, cw, sw in wrist_boxes:
                        hw = (sw[0] / 2.0, sw[1] / 2.0, sw[2] / 2.0)
                        min_jw = min(min_jw, _obb_margin(cm_w, R_wj, hm, cw, I3, hw))

        self.assertGreater(min_jf, 0.001, f"moving jaw collides with fixed jaw: {min_jf*1000:.2f} mm")
        self.assertGreater(min_jw, 0.003, f"moving jaw collides with wrist_link: {min_jw*1000:.2f} mm")


if __name__ == "__main__":
    unittest.main()
