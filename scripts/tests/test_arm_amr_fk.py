#!/usr/bin/env python3
"""Pin arm_amr.urdf.xacro 6-DOF joint origins against 3 FK checkpoints (< 1e-4 m),
default enable_arm=false, gravity ON, and primitive-only arm collisions."""

import math
import os
import sys
import xml.etree.ElementTree as ET


def _rot_x(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_y(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(a: float):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mm3(A, B):
    return tuple(
        tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _se3(xyz, rpy):
    R = _mm3(_mm3(_rot_z(rpy[2]), _rot_y(rpy[1])), _rot_x(rpy[0]))
    return (
        (R[0][0], R[0][1], R[0][2], xyz[0]),
        (R[1][0], R[1][1], R[1][2], xyz[1]),
        (R[2][0], R[2][1], R[2][2], xyz[2]),
        (0.0, 0.0, 0.0, 1.0),
    )


def _mm4(A, B):
    return tuple(
        tuple(sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4))
        for i in range(4)
    )


def _parse_vec3(text: str):
    vals = [float(tok) for tok in text.strip().split()]
    if len(vals) != 3:
        raise AssertionError(f"expected 3 floats, got {text!r}")
    return tuple(vals)


def main() -> int:
    default_xacro = os.path.normpath(
        os.path.join(os.path.dirname(__file__), "..", "..", "models", "arm_amr", "arm_amr.urdf.xacro")
    )
    xacro_path = sys.argv[1] if len(sys.argv) > 1 else default_xacro
    root = ET.parse(xacro_path).getroot()

    # 1. enable_arm must default to false so base-only arm_amr runs are unchanged.
    enable_arm_defaults = [
        el.attrib.get("default")
        for el in root.iter()
        if el.tag.endswith("arg") and el.attrib.get("name") == "enable_arm"
    ]
    if enable_arm_defaults != ["false"]:
        raise AssertionError(f"expected enable_arm default='false', got {enable_arm_defaults}")

    # 2. Zero <collision><mesh> and zero <gravity>false</gravity> anywhere in arm_amr.urdf.xacro.
    for col in root.iter("collision"):
        for child in col.iter():
            if child.tag == "mesh":
                raise AssertionError("forbidden <collision><mesh> in arm_amr.urdf.xacro")
    for grav in root.iter("gravity"):
        if (grav.text or "").strip().lower() in ("false", "0"):
            raise AssertionError("forbidden <gravity>false</gravity> in arm_amr.urdf.xacro")

    # 3. Extract fixed joint transforms for arm_base_joint and arm_j1..arm_j6.
    joints = {}
    for j in root.iter("joint"):
        name = j.attrib.get("name", "")
        origin = j.find("origin")
        if name in ("arm_base_joint", "arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"):
            if origin is None:
                raise AssertionError(f"joint {name} missing <origin>")
            joints[name] = _se3(
                _parse_vec3(origin.attrib.get("xyz", "0 0 0")),
                _parse_vec3(origin.attrib.get("rpy", "0 0 0")),
            )

    expected_joints = ("arm_base_joint", "arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6")
    for name in expected_joints:
        if name not in joints:
            raise AssertionError(f"missing joint {name} in {xacro_path}")

    def fk_arm_base(q_deg):
        T = ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        for idx, deg in enumerate(q_deg, start=1):
            T = _mm4(T, joints[f"arm_j{idx}"])
            T = _mm4(T, _se3((0.0, 0.0, 0.0), (0.0, 0.0, math.radians(deg))))
        return (T[0][3], T[1][3], T[2][3])

    checkpoints = [
        ("zero", [0, 0, 0, 0, 0, 0], (-0.820000, -0.202000, 0.050000), 1e-4),
        ("ready", [0, -90, 90, -90, -90, 0], (-0.497000, -0.102000, 0.477000), 1e-4),
        ("home", [0, -90, 110, -110, -90, 0], (-0.473179, -0.102000, 0.341902), 1e-4),
        (
            "live_v3_8_36",
            [89.95018005371094, -60.747867584228516, -108.55232238769531, 5.470973968505859, 93.43230438232422, -88.23696899414062],
            (0.0962286148071289, 0.2478350372314453, 0.72190478515625),
            5e-5,
        ),
    ]
    for label, q_deg, want, tol in checkpoints:
        got = fk_arm_base(q_deg)
        err = math.sqrt(sum((got[i] - want[i]) ** 2 for i in range(3)))
        if err >= tol:
            raise AssertionError(f"FK mismatch for {label}: got={got}, want={want}, err={err:.6e} m")

    # Also verify home flange in base_link through arm_base_joint.
    T_home = joints["arm_base_joint"]
    for idx, deg in enumerate([0, -90, 110, -110, -90, 0], start=1):
        T_home = _mm4(T_home, joints[f"arm_j{idx}"])
        T_home = _mm4(T_home, _se3((0.0, 0.0, 0.0), (0.0, 0.0, math.radians(deg))))
    got_base = (T_home[0][3], T_home[1][3], T_home[2][3])
    want_base = (0.213179, 0.102000, 0.866402)
    err_base = math.sqrt(sum((got_base[i] - want_base[i]) ** 2 for i in range(3)))
    if err_base >= 1e-4:
        raise AssertionError(f"base_link home FK mismatch: got={got_base}, want={want_base}, err={err_base:.6e} m")

    print(f"ARM_AMR_FK_PIN: PASS (4/4 poses + base_link home matched on {xacro_path})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
