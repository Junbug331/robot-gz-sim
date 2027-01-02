#!/usr/bin/env python3
"""Contract tests for opt-in Smart-Cart camera_4_lens:=measured_1230 option.

Verifies:
  1. Default trolley_cart camera_4 stays bit-identical (450 px calibrated lens, 46.1 deg pitch,
     558 px circle + 644 px barrel rim).
  2. Opt-in camera_4_lens:=measured_1230 emits exact measured intrinsics (fx=fy=564.662,
     cx=1032.432, cy=579.88, k=[-0.056,0,0,0]), exact base_R_opt rotation (50.0 deg up,
     -1.96 deg yaw, -1.87 deg optical roll), 760 px picture circle centered at (1025, 579)
     with no barrel ring inside, and raw_cutoff_rad=1.66 covering the full shifted circle.
  3. 1.70 m standing person at 1.0, 2.0, 2.5 m projects to exact expected head/feet rows
     (HEAD old/new: 416/393, 612/639, 673/714; FEET old: 1067/997/986, new: outside >1080
     until ~3.4 m; lower rim elevation at middle column -3.2 deg).
  4. Launch & CLI forwarding (--camera-4-lens) + rejection of unknown values.
"""
from __future__ import annotations

import math
import shutil
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
LAUNCH_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "launch"
if str(LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(LAUNCH_DIR))

from launch_lib import model_loader, transport_nodes, xacro_spawn  # noqa: E402


def _rpy_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _project_kb(
    p_base: np.ndarray,
    t_cam: np.ndarray,
    R_base_opt: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    k: tuple[float, float, float, float],
) -> tuple[float, float]:
    p_opt = R_base_opt.T @ (p_base - t_cam)
    x, y, z = float(p_opt[0]), float(p_opt[1]), float(p_opt[2])
    r = math.hypot(x, y)
    theta = math.atan2(r, z)
    t2 = theta * theta
    td = theta * (1.0 + k[0] * t2 + k[1] * t2**2 + k[2] * t2**3 + k[3] * t2**4)
    scale = (td / r) if r > 1e-12 else 1.0
    return fx * x * scale + cx, fy * y * scale + cy


class TestCamera4LensMeasured1230(unittest.TestCase):
    def test_declared_in_xacro_launch_and_cli(self) -> None:
        xacro_path = REPO_ROOT / "models" / "trolley_cart" / "trolley_cart.urdf.xacro"
        self.assertTrue(model_loader.xacro_declares_arg(str(xacro_path), "camera_4_lens"))
        self.assertTrue(model_loader.xacro_declares_arg(str(xacro_path), "camera_4_tilt_deg"))
        self.assertIn("camera_4_lens", xacro_spawn.OPTIONAL_XACRO_ARGS)
        self.assertIn("camera_4_tilt_deg", xacro_spawn.OPTIONAL_XACRO_ARGS)

        declared = []

        class _FakeDecl:
            def __init__(self, name, **kwargs):
                declared.append(name)

        transport_nodes.declare_extra_launch_arguments("/tmp", DeclareLaunchArgument=_FakeDecl)
        self.assertIn("camera_4_lens", declared)
        self.assertIn("camera_4_tilt_deg", declared)

        # CLI accepts --camera-4-lens measured_1230 --camera-4-tilt-deg 36.0 and refuses invalid values.
        args_sh = REPO_ROOT / "scripts" / "lib" / "args.sh"
        good = subprocess.run(
            ["bash", "-c", f'source "{args_sh}" && init_sim_defaults && parse_sim_args --camera-4-lens measured_1230 --camera-4-tilt-deg 36.0 && validate_sim_args && echo "$CAMERA_4_LENS|$CAMERA_4_TILT_DEG"'],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(good.returncode, 0, good.stderr)
        self.assertEqual(good.stdout.strip(), "measured_1230|36.0")

        good1231 = subprocess.run(
            ["bash", "-c", f'source "{args_sh}" && init_sim_defaults && parse_sim_args --camera-4-lens measured_1231 && validate_sim_args && echo "$CAMERA_4_LENS"'],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(good1231.returncode, 0, good1231.stderr)
        self.assertEqual(good1231.stdout.strip(), "measured_1231")

        bad = subprocess.run(
            ["bash", "-c", f'source "{args_sh}" && init_sim_defaults && parse_sim_args --camera-4-lens bad_lens && validate_sim_args'],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertNotEqual(bad.returncode, 0)
        self.assertIn("unsupported --camera-4-lens", bad.stderr)

        bad_tilt = subprocess.run(
            ["bash", "-c", f'source "{args_sh}" && init_sim_defaults && parse_sim_args --camera-4-tilt-deg 99.0 && validate_sim_args'],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertNotEqual(bad_tilt.returncode, 0)
        self.assertIn("invalid --camera-4-tilt-deg", bad_tilt.stderr)

    def test_xacro_expansion_and_exact_row_predictions_when_xacro_installed(self) -> None:
        xacro_bin = shutil.which("xacro")
        if not xacro_bin:
            self.skipTest("xacro not installed on PATH")
        xacro_path = REPO_ROOT / "models" / "trolley_cart" / "trolley_cart.urdf.xacro"

        def expand(extra_args: list[str]) -> ET.Element:
            proc = subprocess.run(
                [xacro_bin, str(xacro_path), "enable_cameras:=true", *extra_args],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            return ET.fromstring(proc.stdout)

        def read_cam4(root: ET.Element) -> dict:
            j = root.find("./joint[@name='camera_4_joint']/origin")
            self.assertIsNotNone(j)
            assert j is not None
            plug = None
            for p in root.findall(".//plugin[@filename='libFisheyeCameraPlugin.so']"):
                if p.findtext("frame_id") == "camera_4_optical_frame":
                    plug = p
                    break
            self.assertIsNotNone(plug)
            assert plug is not None
            return {
                "xyz": tuple(float(v) for v in j.attrib["xyz"].split()),
                "rpy": tuple(float(v) for v in j.attrib["rpy"].split()),
                "fx": float(plug.findtext("fx") or "0"),
                "fy": float(plug.findtext("fy") or "0"),
                "cx": float(plug.findtext("cx") or "0"),
                "cy": float(plug.findtext("cy") or "0"),
                "k": tuple(float(plug.findtext(f"k{i}") or "0") for i in range(1, 5)),
                "raw_cutoff_rad": float(plug.findtext("raw_cutoff_rad") or "0"),
                "img_r": float(plug.findtext("image_circle_radius_px") or "0"),
                "img_cx": plug.findtext("image_circle_cx_px"),
                "img_cy": plug.findtext("image_circle_cy_px"),
                "rim_outer": float(plug.findtext("barrel_rim_outer_px") or "0"),
                "rim_gain": float(plug.findtext("barrel_rim_gain") or "0"),
            }

        c_def = read_cam4(expand([]))
        c_new = read_cam4(expand(["camera_4_lens:=measured_1230"]))

        # Default unchanged (no shifted circle tags emitted).
        self.assertAlmostEqual(c_def["fx"], 450.014993, places=5)
        self.assertAlmostEqual(c_def["img_r"], 558.0, places=3)
        self.assertIsNone(c_def["img_cx"])
        self.assertIsNone(c_def["img_cy"])
        self.assertAlmostEqual(c_def["rim_outer"], 644.0, places=3)

        # measured_1230 matches handoff values exactly.
        self.assertEqual(c_new["xyz"], c_def["xyz"])
        self.assertAlmostEqual(c_new["fx"], 564.662, places=3)
        self.assertAlmostEqual(c_new["fy"], 564.662, places=3)
        self.assertAlmostEqual(c_new["cx"], 1032.432, places=3)
        self.assertAlmostEqual(c_new["cy"], 579.88, places=3)
        self.assertEqual(c_new["k"], (-0.056, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(c_new["img_r"], 760.0, places=3)
        self.assertAlmostEqual(float(c_new["img_cx"]), 1025.0, places=3)
        self.assertAlmostEqual(float(c_new["img_cy"]), 579.0, places=3)
        self.assertAlmostEqual(c_new["rim_outer"], 0.0, places=3)
        self.assertAlmostEqual(c_new["rim_gain"], 0.0, places=3)
        self.assertGreaterEqual(c_new["raw_cutoff_rad"], 1.65)

        # Exact base_R_opt check against Smart-Cart's 3x3 matrix.
        R_link_opt = _rpy_mat(-math.pi / 2.0, 0.0, -math.pi / 2.0)
        R_def_opt = _rpy_mat(*c_def["rpy"]) @ R_link_opt
        R_new_opt = _rpy_mat(*c_new["rpy"]) @ R_link_opt
        R_want = np.array([
            [-0.009119, 0.766271, 0.642459],
            [-0.999738, 0.006499, -0.021941],
            [-0.020988, -0.642479, 0.766011],
        ])
        self.assertLess(float(np.max(np.abs(R_new_opt - R_want))), 2e-5)

        # Exact 1.70 m standing person head/feet pixel rows at 1.0, 2.0, 2.5 m (and 3.4 m entry).
        t_cam = np.array(c_new["xyz"])
        expected_head = {1.0: (416.0, 393.0), 2.0: (612.0, 639.0), 2.5: (673.0, 714.0)}
        expected_feet_old = {1.0: 1067.0, 2.0: 997.0, 2.5: 986.0}
        for dist in (1.0, 2.0, 2.5):
            _, vh_old = _project_kb(np.array([dist, 0.0, 1.70]), t_cam, R_def_opt, c_def["fx"], c_def["fy"], c_def["cx"], c_def["cy"], c_def["k"])
            _, vh_new = _project_kb(np.array([dist, 0.0, 1.70]), t_cam, R_new_opt, c_new["fx"], c_new["fy"], c_new["cx"], c_new["cy"], c_new["k"])
            _, vf_old = _project_kb(np.array([dist, 0.0, 0.00]), t_cam, R_def_opt, c_def["fx"], c_def["fy"], c_def["cx"], c_def["cy"], c_def["k"])
            _, vf_new = _project_kb(np.array([dist, 0.0, 0.00]), t_cam, R_new_opt, c_new["fx"], c_new["fy"], c_new["cx"], c_new["cy"], c_new["k"])
            self.assertAlmostEqual(vh_old, expected_head[dist][0], delta=2.0)
            self.assertAlmostEqual(vh_new, expected_head[dist][1], delta=2.0)
            self.assertAlmostEqual(vf_old, expected_feet_old[dist], delta=2.0)
            self.assertGreater(vf_new, 1080.0, f"feet must be outside picture at {dist} m in measured_1230")
        _, vf_34 = _project_kb(np.array([3.4, 0.0, 0.00]), t_cam, R_new_opt, c_new["fx"], c_new["fy"], c_new["cx"], c_new["cy"], c_new["k"])
        self.assertLess(vf_34, 1080.0)

        # measured_1230 + camera_4_tilt_deg:=36.0: exact Ry(+14 deg) about cart +Y axis,
        # same intrinsics/circle/xyz, lower rim ~-17.3 deg, head & feet inside at 1.0/2.0/4.0/6.0 m.
        c_t36 = read_cam4(expand(["camera_4_lens:=measured_1230", "camera_4_tilt_deg:=36.0"]))
        self.assertEqual(c_t36["xyz"], c_new["xyz"])
        self.assertAlmostEqual(c_t36["fx"], 564.662, places=3)
        self.assertAlmostEqual(c_t36["img_r"], 760.0, places=3)
        self.assertAlmostEqual(float(c_t36["img_cx"]), 1025.0, places=3)
        self.assertAlmostEqual(float(c_t36["img_cy"]), 579.0, places=3)
        dy = math.radians(14.0)
        Ry14 = np.array([
            [math.cos(dy), 0.0, math.sin(dy)],
            [0.0, 1.0, 0.0],
            [-math.sin(dy), 0.0, math.cos(dy)],
        ])
        R_t36_opt = _rpy_mat(*c_t36["rpy"]) @ R_link_opt
        self.assertLess(float(np.max(np.abs(R_t36_opt - (Ry14 @ R_new_opt)))), 1e-5)
        expected_t36 = {
            1.0: (260.4, 1066.1),
            2.0: (501.1, 981.2),
            4.0: (706.3, 951.3),
            6.0: (782.1, 942.6),
        }
        for dist, (exp_h, exp_f) in expected_t36.items():
            _, vh = _project_kb(np.array([dist, 0.0, 1.70]), t_cam, R_t36_opt, c_t36["fx"], c_t36["fy"], c_t36["cx"], c_t36["cy"], c_t36["k"])
            _, vf = _project_kb(np.array([dist, 0.0, 0.00]), t_cam, R_t36_opt, c_t36["fx"], c_t36["fy"], c_t36["cx"], c_t36["cy"], c_t36["k"])
            self.assertAlmostEqual(vh, exp_h, delta=1.5)
            self.assertAlmostEqual(vf, exp_f, delta=1.5)
            self.assertGreater(vh, 0.0)
            self.assertLess(vf, 1080.0)

        # measured_1231: 2026-12-31 calibrated 4-term fisheye lens + 49.09 deg up mount rotation
        # at the unobstructed physical front pod xyz, 760 px circle at (1025, 579), no barrel rim.
        c_1231 = read_cam4(expand(["camera_4_lens:=measured_1231"]))
        self.assertEqual(c_1231["xyz"], c_def["xyz"])
        self.assertAlmostEqual(c_1231["fx"], 560.677651, places=4)
        self.assertAlmostEqual(c_1231["fy"], 560.567131, places=4)
        self.assertAlmostEqual(c_1231["cx"], 1029.399085, places=4)
        self.assertAlmostEqual(c_1231["cy"], 578.130109, places=4)
        for got_k, exp_k in zip(c_1231["k"], (-0.04577724, 0.00890084, -0.01367271, 0.00444520)):
            self.assertAlmostEqual(got_k, exp_k, places=6)
        self.assertAlmostEqual(c_1231["img_r"], 760.0, places=3)
        self.assertAlmostEqual(float(c_1231["img_cx"]), 1025.0, places=3)
        self.assertAlmostEqual(float(c_1231["img_cy"]), 579.0, places=3)
        self.assertAlmostEqual(c_1231["rim_outer"], 0.0, places=3)
        self.assertAlmostEqual(c_1231["rim_gain"], 0.0, places=3)
        self.assertGreaterEqual(c_1231["raw_cutoff_rad"], 1.65)
        R_1231_opt = _rpy_mat(*c_1231["rpy"]) @ R_link_opt
        R_1231_want = np.array([
            [-0.02214975194116898,  0.755681943868799,    0.6545641207701641],
            [-0.99971707712438,    -0.011064344489887253, -0.02105578274239577],
            [-0.008669151909531467,-0.6548453099715092,   0.7557132166460286],
        ])
        self.assertLess(float(np.max(np.abs(R_1231_opt - R_1231_want))), 2e-6)
        proof_1231 = [
            ((1.0, 0.0, 0.5), (974.7, 766.4)),
            ((2.0, 0.0, 0.5), (997.6, 935.0)),
            ((3.0, 0.0, 0.5), (1004.3, 976.7)),
            ((1.0, 0.0, 1.7), (1003.3, 383.6)),
            ((2.0, 0.0, 1.7), (1004.6, 627.4)),
            ((3.0, 0.0, 1.7), (1006.8, 757.4)),
        ]
        for pt, (eu, ev) in proof_1231:
            u, v = _project_kb(
                np.array(pt), t_cam, R_1231_opt,
                c_1231["fx"], c_1231["fy"], c_1231["cx"], c_1231["cy"], c_1231["k"],
            )
            self.assertAlmostEqual(u, eu, delta=0.2, msg=f"u mismatch at {pt}")
            self.assertAlmostEqual(v, ev, delta=0.2, msg=f"v mismatch at {pt}")


if __name__ == "__main__":
    unittest.main()
