#!/usr/bin/env python3
"""Containerized & offline E2E verification harness for all 3 TB3 mobile manipulator profiles:
`tb3_pi_omx`, `tb3_burger_omx`, and `tb3_pi_so101`.

Modes:
  --offline   Zero-Docker pure-math FK, self-collision guard geometry, xacro realism-arg,
              and adapter/model contract verification across all 3 profiles.
  --sim-only  Standalone Gazebo + GZS1 bridge verification via `scripts/run_gazebo_sim.sh`
              (or attach to live loopback endpoints via `--attach`).
  (default)   Full `agent_drive_web_live` + Gazebo E2E via `run_gazebo_robot.sh`
              (or attach to an existing server via `--web-port`).

Checks per profile:
  (a) Base differential drive & odometry / IMU / LiDAR streams
  (b) Wrist RealSense D435 RGB (26586) + depth (26575) delivery & zero self-occlusion
  (c) Arm joint trajectory & gripper contact-stall grasp-and-lift (40 mm 50 g cube)
  (d) Arm self-collision guard refusal / protective stop on intentionally colliding posture
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import signal
import struct
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from typing import Any

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_ROOT = SCRIPT_DIR.parents[2]
CHECKS_DIR = SIM_ROOT / "scripts" / "checks"
BRIDGE_SCRIPTS = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
RUN_SIM = SIM_ROOT / "scripts" / "run_gazebo_sim.sh"

for _p in (str(SCRIPT_DIR), str(CHECKS_DIR), str(BRIDGE_SCRIPTS)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import gzs1_wire  # noqa: E402
from zmtp_parity_check import CannotRunError, ZmtpClient  # noqa: E402

DEG_TO_RAD = math.pi / 180.0
DEFAULT_SC_MARGIN_M = 0.002


@dataclass(frozen=True)
class Tb3ManipProfileSpec:
    """Pinned hardware, kinematic, grasp, and self-collision parameters for a TB3 manipulator."""

    name: str
    wire_model_id: str
    arm_dof: int
    gripper_kind: int  # 0=prismatic_parallel, 1=revolute_jaw
    wheel_base_m: float
    wheel_radius_m: float
    base_t_arm_mount_m: tuple[float, float, float]
    base_t_lidar0_m: tuple[float, float, float]
    base_pt_cube_m: tuple[float, float, float]
    ready_deg: tuple[float, ...]
    stowed_deg: tuple[float, ...]
    reach_deg: tuple[float, ...]
    pre_grasp_deg: tuple[float, ...]
    grasp_deg: tuple[float, ...]
    lift_deg: tuple[float, ...]
    self_colliding_deg: tuple[float, ...]
    expected_calibrated_backlash_rad: float
    expected_calibrated_gripper_effort: float


TB3_PROFILE_SPECS: dict[str, Tb3ManipProfileSpec] = {
    "tb3_pi_omx": Tb3ManipProfileSpec(
        name="tb3_pi_omx",
        wire_model_id="openmanip_x",
        arm_dof=4,
        gripper_kind=0,
        wheel_base_m=0.288,
        wheel_radius_m=0.033,
        base_t_arm_mount_m=(-0.092, 0.0, 0.094),
        base_t_lidar0_m=(-0.024, 0.0, 0.132),
        base_pt_cube_m=(0.244, 0.0, 0.209),
        ready_deg=(0.0, -25.8, 20.1, 5.7),
        stowed_deg=(0.0, -60.0, 45.0, 15.0),
        reach_deg=(0.0, 45.0, -40.0, -5.0),
        pre_grasp_deg=(0.0, 10.0, -25.0, 15.0),
        grasp_deg=(0.0, 35.0, -10.0, -25.0),
        lift_deg=(0.0, -5.0, -15.0, 20.0),
        self_colliding_deg=(0.0, 75.0, 45.0, 30.0),
        expected_calibrated_backlash_rad=0.0026,
        expected_calibrated_gripper_effort=9.5,
    ),
    "tb3_burger_omx": Tb3ManipProfileSpec(
        name="tb3_burger_omx",
        wire_model_id="openmanip_x",
        arm_dof=4,
        gripper_kind=0,
        wheel_base_m=0.160,
        wheel_radius_m=0.033,
        base_t_arm_mount_m=(-0.060, 0.0, 0.105),
        base_t_lidar0_m=(0.012, 0.0, 0.138),
        base_pt_cube_m=(0.276, 0.0, 0.220),
        ready_deg=(0.0, -25.8, 20.1, 5.7),
        stowed_deg=(0.0, -60.0, 45.0, 15.0),
        reach_deg=(0.0, 45.0, -40.0, -5.0),
        pre_grasp_deg=(0.0, 10.0, -25.0, 15.0),
        grasp_deg=(0.0, 35.0, -10.0, -25.0),
        lift_deg=(0.0, -5.0, -15.0, 20.0),
        self_colliding_deg=(0.0, 75.0, 45.0, 30.0),
        expected_calibrated_backlash_rad=0.0026,
        expected_calibrated_gripper_effort=9.5,
    ),
    "tb3_pi_so101": Tb3ManipProfileSpec(
        name="tb3_pi_so101",
        wire_model_id="so_arm101",
        arm_dof=5,
        gripper_kind=1,
        wheel_base_m=0.288,
        wheel_radius_m=0.033,
        base_t_arm_mount_m=(-0.092, 0.0, 0.094),
        base_t_lidar0_m=(-0.024, 0.0, 0.132),
        base_pt_cube_m=(0.312, 0.018, 0.260),
        ready_deg=(0.0, -35.0, 35.0, 0.0, 0.0),
        stowed_deg=(0.0, -55.0, 60.0, 30.0, 0.0),
        reach_deg=(0.0, 35.0, -35.0, 0.0, 0.0),
        pre_grasp_deg=(0.0, 10.0, -25.0, 15.0, 90.0),
        grasp_deg=(0.0, 25.0, -5.0, -20.0, 90.0),
        lift_deg=(0.0, -15.0, -5.0, 20.0, 90.0),
        self_colliding_deg=(0.0, 85.0, 60.0, 30.0, 0.0),
        expected_calibrated_backlash_rad=0.0044,
        expected_calibrated_gripper_effort=2.40,
    ),
}

REQUIRED_REALISM_XACRO_ARGS = (
    "arm_realism_preset",
    "enable_self_collision_guard",
    "self_collision_margin_m",
    "arm_joint_backlash_half_rad",
    "arm_joint_pos_noise_std_rad",
    "arm_joint_vel_noise_std_rad_s",
    "arm_joint_kp",
    "arm_joint_damping_implicit",
    "gripper_max_effort_phys",
    "gripper_stall_effort_fraction",
    "gripper_stall_debounce_s",
    "gripper_joint_kd",
)


# ---------------------------------------------------------------------------
# Explicit-frame SE(3) transforms & analytic self-collision guard
# (Python mirror of plugins/gazebo_arm/ArmSelfCollisionGuard.h)
# ---------------------------------------------------------------------------

def _se3_mul(a_T_b: list[list[float]], b_T_c: list[list[float]]) -> list[list[float]]:
    a_T_c = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            a_T_c[i][j] = sum(a_T_b[i][k] * b_T_c[k][j] for k in range(4))
    return a_T_c


def _se3_from_xyz_rpy(
    a_tx_b: float, a_ty_b: float, a_tz_b: float, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0
) -> list[list[float]]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, a_tx_b],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, a_ty_b],
        [-sp, cp * sr, cp * cr, a_tz_b],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _se3_rot_y(angle_rad: float) -> list[list[float]]:
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return [
        [c, 0.0, s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [-s, 0.0, c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _se3_rot_z(angle_rad: float) -> list[list[float]]:
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return [
        [c, -s, 0.0, 0.0],
        [s, c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _se3_transform_pt(a_T_b: list[list[float]], b_pt: tuple[float, float, float]) -> tuple[float, float, float]:
    bx, by, bz = b_pt
    return (
        a_T_b[0][0] * bx + a_T_b[0][1] * by + a_T_b[0][2] * bz + a_T_b[0][3],
        a_T_b[1][0] * bx + a_T_b[1][1] * by + a_T_b[1][2] * bz + a_T_b[1][3],
        a_T_b[2][0] * bx + a_T_b[2][1] * by + a_T_b[2][2] * bz + a_T_b[2][3],
    )


def _vec_sub(a_pt_1: tuple[float, float, float], a_pt_0: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a_pt_1[0] - a_pt_0[0], a_pt_1[1] - a_pt_0[1], a_pt_1[2] - a_pt_0[2])


def _vec_add(a_vec_0: tuple[float, float, float], a_vec_1: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a_vec_0[0] + a_vec_1[0], a_vec_0[1] + a_vec_1[1], a_vec_0[2] + a_vec_1[2])


def _vec_scale(a_vec: tuple[float, float, float], s: float) -> tuple[float, float, float]:
    return (a_vec[0] * s, a_vec[1] * s, a_vec[2] * s)


def _vec_dot(a_vec_0: tuple[float, float, float], a_vec_1: tuple[float, float, float]) -> float:
    return a_vec_0[0] * a_vec_1[0] + a_vec_0[1] * a_vec_1[1] + a_vec_0[2] * a_vec_1[2]


def _vec_norm(a_vec: tuple[float, float, float]) -> float:
    return math.sqrt(_vec_dot(a_vec, a_vec))


def _segment_to_segment_dist(
    base_pt_a0: tuple[float, float, float],
    base_pt_a1: tuple[float, float, float],
    base_pt_b0: tuple[float, float, float],
    base_pt_b1: tuple[float, float, float],
) -> float:
    base_vec_u = _vec_sub(base_pt_a1, base_pt_a0)
    base_vec_v = _vec_sub(base_pt_b1, base_pt_b0)
    base_vec_w = _vec_sub(base_pt_a0, base_pt_b0)
    a = _vec_dot(base_vec_u, base_vec_u)
    b = _vec_dot(base_vec_u, base_vec_v)
    c = _vec_dot(base_vec_v, base_vec_v)
    d = _vec_dot(base_vec_u, base_vec_w)
    e = _vec_dot(base_vec_v, base_vec_w)
    denom = a * c - b * b
    eps = 1e-12
    s_d = denom
    t_d = denom
    if denom < eps:
        s_n, s_d = 0.0, 1.0
        t_n, t_d = e, c
    else:
        s_n = b * e - c * d
        t_n = a * e - b * d
        if s_n < 0.0:
            s_n, t_n, t_d = 0.0, e, c
        elif s_n > s_d:
            s_n, t_n, t_d = s_d, e + b, c
    if t_n < 0.0:
        t_n = 0.0
        if -d < 0.0:
            s_n = 0.0
        elif -d > a:
            s_n = s_d
        else:
            s_n, s_d = -d, a
    elif t_n > t_d:
        t_n = t_d
        if (-d + b) < 0.0:
            s_n = 0.0
        elif (-d + b) > a:
            s_n = s_d
        else:
            s_n, s_d = -d + b, a
    sc = 0.0 if (abs(s_n) < eps or s_d < eps) else (s_n / s_d)
    tc = 0.0 if (abs(t_n) < eps or t_d < eps) else (t_n / t_d)
    base_vec_d = _vec_sub(_vec_add(base_vec_w, _vec_scale(base_vec_u, sc)), _vec_scale(base_vec_v, tc))
    return _vec_norm(base_vec_d)


def _point_to_aabb_dist(
    base_pt: tuple[float, float, float],
    base_pt_min: tuple[float, float, float],
    base_pt_max: tuple[float, float, float],
) -> float:
    dx = max(base_pt_min[0] - base_pt[0], 0.0, base_pt[0] - base_pt_max[0])
    dy = max(base_pt_min[1] - base_pt[1], 0.0, base_pt[1] - base_pt_max[1])
    dz = max(base_pt_min[2] - base_pt[2], 0.0, base_pt[2] - base_pt_max[2])
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _point_to_vertical_cyl_dist(
    base_pt: tuple[float, float, float],
    base_x_m: float,
    base_y_m: float,
    base_z_min_m: float,
    base_z_max_m: float,
    radius_m: float,
) -> float:
    dx = base_pt[0] - base_x_m
    dy = base_pt[1] - base_y_m
    d_r = max(0.0, math.hypot(dx, dy) - radius_m)
    d_z = max(base_z_min_m - base_pt[2], 0.0, base_pt[2] - base_z_max_m)
    return math.hypot(d_r, d_z)


def _min_on_segment(
    base_pt_s0: tuple[float, float, float],
    base_pt_s1: tuple[float, float, float],
    eval_fn,
) -> float:
    base_vec_dir = _vec_sub(base_pt_s1, base_pt_s0)

    def _eval(u: float) -> float:
        return eval_fn(_vec_add(base_pt_s0, _vec_scale(base_vec_dir, u)))

    best_d = min(_eval(0.0), _eval(1.0))
    best_k = 0 if _eval(0.0) <= _eval(1.0) else 8
    for k in range(1, 8):
        d = _eval(k / 8.0)
        if d < best_d:
            best_d = d
            best_k = k
    lo = max(0.0, (best_k - 1) / 8.0)
    hi = min(1.0, (best_k + 1) / 8.0)
    inv_phi = 0.6180339887498949
    c = hi - inv_phi * (hi - lo)
    d = lo + inv_phi * (hi - lo)
    fc, fd = _eval(c), _eval(d)
    for _ in range(24):
        if fc < fd:
            hi, d, fd = d, c, fc
            c = hi - inv_phi * (hi - lo)
            fc = _eval(c)
        else:
            lo, c, fc = c, d, fd
            d = lo + inv_phi * (hi - lo)
            fd = _eval(d)
    return min(best_d, fc, fd)


def tb3_end_effector_in_base(profile: str, q_rad: tuple[float, ...] | list[float]) -> tuple[float, float, float]:
    """Compute end-effector origin `base_pt_ee` in `base_link` frame for any TB3 manipulator profile."""
    spec = TB3_PROFILE_SPECS[profile]
    if len(q_rad) != spec.arm_dof:
        raise ValueError(f"{profile} expects {spec.arm_dof} joints, got {len(q_rad)}")
    mx, my, mz = spec.base_t_arm_mount_m
    if profile in ("tb3_pi_omx", "tb3_burger_omx"):
        base_T_link1 = _se3_from_xyz_rpy(mx, my, mz)
        base_T_link2 = _se3_mul(_se3_mul(base_T_link1, _se3_from_xyz_rpy(0.012, 0.0, 0.017)), _se3_rot_z(q_rad[0]))
        base_T_link3 = _se3_mul(_se3_mul(base_T_link2, _se3_from_xyz_rpy(0.0, 0.0, 0.0595)), _se3_rot_y(q_rad[1]))
        base_T_link4 = _se3_mul(_se3_mul(base_T_link3, _se3_from_xyz_rpy(0.024, 0.0, 0.128)), _se3_rot_y(q_rad[2]))
        base_T_link5 = _se3_mul(_se3_mul(base_T_link4, _se3_from_xyz_rpy(0.124, 0.0, 0.0)), _se3_rot_y(q_rad[3]))
        base_T_ee = _se3_mul(base_T_link5, _se3_from_xyz_rpy(0.126, 0.0, 0.0))
        return (base_T_ee[0][3], base_T_ee[1][3], base_T_ee[2][3])

    pi = math.pi
    half_pi = 0.5 * math.pi
    base_T_armbase = _se3_from_xyz_rpy(mx, my, mz)
    base_T_shoulder = _se3_mul(
        _se3_mul(base_T_armbase, _se3_from_xyz_rpy(0.0388353, -8.97657e-9, 0.0624, pi, 0.0, -pi)),
        _se3_rot_z(q_rad[0]),
    )
    base_T_upper = _se3_mul(
        _se3_mul(base_T_shoulder, _se3_from_xyz_rpy(-0.0303992, -0.0182778, -0.0542, -half_pi, -half_pi, 0.0)),
        _se3_rot_z(q_rad[1]),
    )
    base_T_lower = _se3_mul(
        _se3_mul(base_T_upper, _se3_from_xyz_rpy(-0.11257, -0.028, 0.0, 0.0, 0.0, half_pi)),
        _se3_rot_z(q_rad[2]),
    )
    base_T_wrist = _se3_mul(
        _se3_mul(base_T_lower, _se3_from_xyz_rpy(-0.1349, 0.0052, 0.0, 0.0, 0.0, -half_pi)),
        _se3_rot_z(q_rad[3]),
    )
    base_T_gripper = _se3_mul(
        _se3_mul(base_T_wrist, _se3_from_xyz_rpy(0.0, -0.0611, 0.0181, half_pi, 0.0486795, pi)),
        _se3_rot_z(q_rad[4]),
    )
    base_T_ee = _se3_mul(base_T_gripper, _se3_from_xyz_rpy(-0.0079, -0.000218121, -0.0981274, 0.0, pi, 0.0))
    return (base_T_ee[0][3], base_T_ee[1][3], base_T_ee[2][3])


def evaluate_tb3_self_collision(
    profile: str,
    q_rad: tuple[float, ...] | list[float],
    margin_m: float = DEFAULT_SC_MARGIN_M,
) -> dict[str, Any]:
    """Analytic self-collision check matching `ArmSelfCollisionGuard.h` for all 3 TB3 profiles."""
    if not all(math.isfinite(q) for q in q_rad):
        return {"collision": True, "min_clearance_m": float("-inf"), "link_a": "invalid_joint", "link_b": "nan"}
    spec = TB3_PROFILE_SPECS[profile]
    if len(q_rad) != spec.arm_dof:
        raise ValueError(f"{profile} expects {spec.arm_dof} joints, got {len(q_rad)}")

    if profile in ("tb3_pi_omx", "tb3_burger_omx"):
        is_burger = profile == "tb3_burger_omx"
        mx, my, mz = spec.base_t_arm_mount_m
        base_T_link1 = _se3_from_xyz_rpy(mx, my, mz)
        base_T_link2 = _se3_mul(_se3_mul(base_T_link1, _se3_from_xyz_rpy(0.012, 0.0, 0.017)), _se3_rot_z(q_rad[0]))
        base_T_link3 = _se3_mul(_se3_mul(base_T_link2, _se3_from_xyz_rpy(0.0, 0.0, 0.0595)), _se3_rot_y(q_rad[1]))
        base_T_link4 = _se3_mul(_se3_mul(base_T_link3, _se3_from_xyz_rpy(0.024, 0.0, 0.128)), _se3_rot_y(q_rad[2]))
        base_T_link5 = _se3_mul(_se3_mul(base_T_link4, _se3_from_xyz_rpy(0.124, 0.0, 0.0)), _se3_rot_y(q_rad[3]))

        static_aabbs = (
            [("base_link", (-0.102, -0.070, 0.008), (0.038, 0.070, 0.104))]
            if is_burger
            else [("base_link", (-0.197, -0.133, 0.008), (0.069, 0.133, 0.094))]
        )
        lx, ly, lz = spec.base_t_lidar0_m
        static_cyls = [("lidar_0_link", lx, ly, lz - 0.025, lz + 0.013, 0.036)]
        arm_capsules = [
            ("link3", 3, _se3_transform_pt(base_T_link3, (0.008, 0.0, 0.018)), _se3_transform_pt(base_T_link3, (0.008, 0.0, 0.118)), 0.016),
            ("link4", 4, _se3_transform_pt(base_T_link4, (0.016, 0.0, 0.0)), _se3_transform_pt(base_T_link4, (0.108, 0.0, 0.0)), 0.016),
            ("link5", 5, _se3_transform_pt(base_T_link5, (0.022, 0.0, 0.0)), _se3_transform_pt(base_T_link5, (0.088, 0.0, 0.0)), 0.020),
        ]
    else:
        pi = math.pi
        half_pi = 0.5 * math.pi
        base_T_armbase = _se3_from_xyz_rpy(-0.092, 0.0, 0.094)
        base_T_shoulder = _se3_mul(
            _se3_mul(base_T_armbase, _se3_from_xyz_rpy(0.0388353, -8.97657e-9, 0.0624, pi, 0.0, -pi)),
            _se3_rot_z(q_rad[0]),
        )
        base_T_upper = _se3_mul(
            _se3_mul(base_T_shoulder, _se3_from_xyz_rpy(-0.0303992, -0.0182778, -0.0542, -half_pi, -half_pi, 0.0)),
            _se3_rot_z(q_rad[1]),
        )
        base_T_lower = _se3_mul(
            _se3_mul(base_T_upper, _se3_from_xyz_rpy(-0.11257, -0.028, 0.0, 0.0, 0.0, half_pi)),
            _se3_rot_z(q_rad[2]),
        )
        base_T_wrist = _se3_mul(
            _se3_mul(base_T_lower, _se3_from_xyz_rpy(-0.1349, 0.0052, 0.0, 0.0, 0.0, -half_pi)),
            _se3_rot_z(q_rad[3]),
        )
        base_T_gripper = _se3_mul(
            _se3_mul(base_T_wrist, _se3_from_xyz_rpy(0.0, -0.0611, 0.0181, half_pi, 0.0486795, pi)),
            _se3_rot_z(q_rad[4]),
        )
        static_aabbs = [("base_link", (-0.197, -0.133, 0.008), (0.069, 0.133, 0.094))]
        static_cyls = [("lidar_0_link", -0.024, 0.0, 0.107, 0.145, 0.036)]
        arm_capsules = [
            ("upper_arm_link", 2, _se3_transform_pt(base_T_upper, (-0.020, -0.005, 0.018)), _se3_transform_pt(base_T_upper, (-0.108, -0.005, 0.018)), 0.018),
            ("lower_arm_link", 3, _se3_transform_pt(base_T_lower, (-0.022, 0.004, 0.018)), _se3_transform_pt(base_T_lower, (-0.122, 0.004, 0.018)), 0.018),
            ("wrist_link", 4, _se3_transform_pt(base_T_wrist, (0.0, -0.026, 0.024)), _se3_transform_pt(base_T_wrist, (0.0, -0.046, 0.024)), 0.020),
            ("gripper_link", 5, _se3_transform_pt(base_T_gripper, (-0.006, 0.0, -0.022)), _se3_transform_pt(base_T_gripper, (-0.012, 0.0, -0.088)), 0.016),
        ]

    min_clearance_m = float("inf")
    link_a = ""
    link_b = ""

    def _note(clearance_m: float, name_a: str, name_b: str) -> None:
        nonlocal min_clearance_m, link_a, link_b
        if clearance_m < min_clearance_m:
            min_clearance_m = clearance_m
            link_a = name_a
            link_b = name_b

    for cname, _idx, base_pt_s0, base_pt_s1, radius_m in arm_capsules:
        for bname, base_pt_min, base_pt_max in static_aabbs:
            dist = _min_on_segment(base_pt_s0, base_pt_s1, lambda base_pt: _point_to_aabb_dist(base_pt, base_pt_min, base_pt_max))
            _note(dist - radius_m, cname, bname)
        for cyname, cx, cy, zmin, zmax, cr in static_cyls:
            dist = _min_on_segment(base_pt_s0, base_pt_s1, lambda base_pt: _point_to_vertical_cyl_dist(base_pt, cx, cy, zmin, zmax, cr))
            _note(dist - radius_m, cname, cyname)

    for i in range(len(arm_capsules)):
        for j in range(i + 1, len(arm_capsules)):
            if abs(arm_capsules[i][1] - arm_capsules[j][1]) <= 1:
                continue
            dist = _segment_to_segment_dist(arm_capsules[i][2], arm_capsules[i][3], arm_capsules[j][2], arm_capsules[j][3])
            _note(dist - arm_capsules[i][4] - arm_capsules[j][4], arm_capsules[i][0], arm_capsules[j][0])

    return {
        "collision": min_clearance_m < margin_m,
        "min_clearance_m": min_clearance_m,
        "link_a": link_a,
        "link_b": link_b,
    }


def check_tb3_joint_path(
    profile: str,
    q_start_rad: tuple[float, ...] | list[float],
    q_target_rad: tuple[float, ...] | list[float],
    steps: int = 16,
    margin_m: float = DEFAULT_SC_MARGIN_M,
) -> dict[str, Any]:
    """Interpolate joint path in `steps` increments matching `Gzs1ArmPlugin::PreUpdate`."""
    worst = {"collision": False, "min_clearance_m": float("inf"), "link_a": "", "link_b": ""}
    count = max(1, int(steps))
    for k in range(1, count + 1):
        alpha = k / float(count)
        q_interp = [q0 + alpha * (q1 - q0) for q0, q1 in zip(q_start_rad, q_target_rad)]
        step_res = evaluate_tb3_self_collision(profile, q_interp, margin_m=margin_m)
        if step_res["min_clearance_m"] < worst["min_clearance_m"]:
            worst = step_res
        if step_res["collision"]:
            return worst
    return worst


# ---------------------------------------------------------------------------
# Offline contract verification (zero Docker / Gazebo)
# ---------------------------------------------------------------------------

def run_offline_profile_contract(profile: str) -> dict[str, Any]:
    """Verify xacro args, model/adapter YAMLs, FK grasp reach, and self-collision geometry."""
    spec = TB3_PROFILE_SPECS[profile]
    xacro_path = SIM_ROOT / "models" / profile / f"{profile}.urdf.xacro"
    model_yaml_path = SIM_ROOT / "models" / profile / "model.yaml"
    adapter_dir = SIM_ROOT / "adapters" / "agent_drive" / "config" / profile

    # 1. XML parse & xacro opt-in realism/guard argument declarations
    ET.parse(xacro_path)
    xacro_txt = xacro_path.read_text(encoding="utf-8")
    missing_args = [a for a in REQUIRED_REALISM_XACRO_ARGS if f'<xacro:arg name="{a}"' not in xacro_txt]
    if missing_args:
        raise AssertionError(f"{profile}: missing xacro args: {missing_args}")
    if '<xacro:arg name="arm_realism_preset" default="nominal"/>' not in xacro_txt:
        raise AssertionError(f"{profile}: arm_realism_preset must default to 'nominal'")
    if '<xacro:arg name="enable_self_collision_guard" default="false"/>' not in xacro_txt:
        raise AssertionError(f"{profile}: enable_self_collision_guard must default to 'false'")
    if f"<self_collision_profile>{profile}</self_collision_profile>" not in xacro_txt:
        raise AssertionError(f"{profile}: missing <self_collision_profile>{profile}</self_collision_profile>")

    # 2. model.yaml & adapter config parity
    model_doc = yaml.safe_load(model_yaml_path.read_text(encoding="utf-8"))
    if model_doc["arm"]["wire_model_id"] != spec.wire_model_id:
        raise AssertionError(f"{profile}: model.yaml wire_model_id mismatch")
    if int(model_doc["arm"]["dof"]) != spec.arm_dof:
        raise AssertionError(f"{profile}: model.yaml arm dof mismatch")

    main_cfg = yaml.safe_load((adapter_dir / "main.yaml").read_text(encoding="utf-8"))
    manip_cfg = yaml.safe_load((adapter_dir / "tools" / "robot_manipulator" / "config.yaml").read_text(encoding="utf-8"))
    if not (main_cfg.get("tool_capabilities") or {}).get("arm") or not (main_cfg.get("tool_capabilities") or {}).get("gripper"):
        raise AssertionError(f"{profile}: adapter main.yaml must enable arm & gripper tool_capabilities")
    if manip_cfg.get("wire_model_id") != spec.wire_model_id:
        raise AssertionError(f"{profile}: robot_manipulator/config.yaml wire_model_id mismatch")

    # 3. FK grasp alignment & >= 80 mm lift delta
    base_pt_ee_grasp = tb3_end_effector_in_base(profile, [v * DEG_TO_RAD for v in spec.grasp_deg])
    base_pt_ee_lift = tb3_end_effector_in_base(profile, [v * DEG_TO_RAD for v in spec.lift_deg])
    ee_cube_err_m = _vec_norm(_vec_sub(base_pt_ee_grasp, spec.base_pt_cube_m))
    lift_dz_m = base_pt_ee_lift[2] - base_pt_ee_grasp[2]
    if ee_cube_err_m > 0.045:
        raise AssertionError(f"{profile}: grasp FK error {ee_cube_err_m:.4f} m > 0.045 m")
    if lift_dz_m < 0.080:
        raise AssertionError(f"{profile}: lift dz {lift_dz_m:.4f} m < 0.080 m")

    # 4. Self-collision guard geometry: safe poses clear, colliding posture blocked
    safe_clearances_mm: dict[str, float] = {}
    for pname, qdeg in (
        ("ready", spec.ready_deg),
        ("stowed", spec.stowed_deg),
        ("reach", spec.reach_deg),
        ("pre_grasp", spec.pre_grasp_deg),
        ("grasp", spec.grasp_deg),
        ("lift", spec.lift_deg),
    ):
        res = evaluate_tb3_self_collision(profile, [v * DEG_TO_RAD for v in qdeg])
        if res["collision"]:
            raise AssertionError(
                f"{profile}/{pname} unexpectedly collided: {res['link_a']} <-> {res['link_b']} ({res['min_clearance_m']*1e3:.2f} mm)"
            )
        safe_clearances_mm[pname] = round(res["min_clearance_m"] * 1000.0, 2)

    col_static = evaluate_tb3_self_collision(profile, [v * DEG_TO_RAD for v in spec.self_colliding_deg])
    col_path = check_tb3_joint_path(
        profile,
        [v * DEG_TO_RAD for v in spec.ready_deg],
        [v * DEG_TO_RAD for v in spec.self_colliding_deg],
    )
    if not col_static["collision"] or col_static["min_clearance_m"] >= 0.0:
        raise AssertionError(f"{profile}: self-colliding posture was not detected: {col_static}")
    if not col_path["collision"]:
        raise AssertionError(f"{profile}: path sweep into self-colliding posture was not blocked: {col_path}")

    return {
        "profile": profile,
        "mode": "offline",
        "pass": True,
        "wire_model_id": spec.wire_model_id,
        "arm_dof": spec.arm_dof,
        "base_pt_ee_grasp_m": [round(v, 4) for v in base_pt_ee_grasp],
        "base_pt_cube_m": list(spec.base_pt_cube_m),
        "lift_dz_mm": round(lift_dz_m * 1000.0, 1),
        "safe_clearances_mm": safe_clearances_mm,
        "colliding_check": {
            "link_a": col_static["link_a"],
            "link_b": col_static["link_b"],
            "clearance_mm": round(col_static["min_clearance_m"] * 1000.0, 2),
            "path_blocked": col_path["collision"],
        },
    }


# ---------------------------------------------------------------------------
# Live Gazebo + bridge (`--sim-only`) & `agent_drive_web_live` E2E probes
# ---------------------------------------------------------------------------

def _quat_to_roll_pitch_deg(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float]:
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(0.5 * math.pi, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    return (math.degrees(roll), math.degrees(pitch))


def _wait_frame(client: ZmtpClient, decoder, label: str, timeout_s: float = 35.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = client.recv_message(min(0.25, max(0.02, deadline - time.monotonic())))
        if raw is not None:
            return decoder(raw)
    raise CannotRunError(f"timed out after {timeout_s:.1f}s waiting for {label} on {client.host}:{client.port}")


def _latest_frame(client: ZmtpClient, decoder):
    frames = client.drain_all()
    return decoder(frames[-1]) if frames else None


def _wait_sim_duration(
    client: ZmtpClient,
    decoder,
    sim_dur_s: float,
    *,
    label: str = "state",
    wall_timeout_s: float = 30.0,
) -> dict[str, Any]:
    """Advance at least `sim_dur_s` seconds in GZS1 `stamp_ns` simulation time."""
    client.drain_all()
    target_ns = max(0, int(round(sim_dur_s * 1e9)))
    start_ns: int | None = None
    last: dict[str, Any] | None = None
    deadline = time.monotonic() + wall_timeout_s
    while time.monotonic() < deadline:
        raw = client.recv_message(min(0.2, max(0.02, deadline - time.monotonic())))
        if raw is None:
            continue
        st = decoder(raw)
        last = st
        ts = int(st["stamp_ns"])
        if start_ns is None:
            start_ns = ts
        if ts - start_ns >= target_ns:
            return st
    raise TimeoutError(
        f"{label}: simulation duration {sim_dur_s:.2f}s did not elapse within {wall_timeout_s:.1f}s wall (last={last})"
    )


def _wait_fresh_state(
    client: ZmtpClient,
    decoder,
    min_stamp_ns: int,
    predicate,
    label: str,
    *,
    sim_timeout_s: float = 10.0,
    wall_timeout_s: float = 30.0,
) -> dict[str, Any]:
    """Wait for a post-command frame (`stamp_ns > min_stamp_ns`) satisfying `predicate`."""
    sim_limit_ns = int(round(sim_timeout_s * 1e9))
    first_fresh_ns: int | None = None
    last: dict[str, Any] | None = None
    deadline = time.monotonic() + wall_timeout_s
    while time.monotonic() < deadline:
        raw = client.recv_message(min(0.2, max(0.02, deadline - time.monotonic())))
        if raw is None:
            continue
        st = decoder(raw)
        ts = int(st["stamp_ns"])
        if ts <= min_stamp_ns:
            continue
        last = st
        if first_fresh_ns is None:
            first_fresh_ns = ts
        if predicate(st):
            return st
        if ts - first_fresh_ns >= sim_limit_ns:
            raise TimeoutError(
                f"{label}: condition not met within {sim_timeout_s:.1f}s sim time (last={last})"
            )
    raise TimeoutError(
        f"{label}: condition not met within {wall_timeout_s:.1f}s wall time (last={last})"
    )


def _wait_arm_settle(
    arm_sub: ZmtpClient,
    target_rad: list[float],
    timeout_s: float = 12.0,
    *,
    min_stamp_ns: int = 0,
    wall_timeout_s: float = 35.0,
) -> dict[str, Any]:
    sim_limit_ns = int(round(timeout_s * 1e9))
    first_fresh_ns: int | None = None
    deadline = time.monotonic() + max(wall_timeout_s, timeout_s)
    last = None
    while time.monotonic() < deadline:
        raw = arm_sub.recv_message(min(0.2, max(0.02, deadline - time.monotonic())))
        if raw is None:
            continue
        st = gzs1_wire.decode_arm_state(raw)
        ts = int(st["stamp_ns"])
        if ts <= min_stamp_ns:
            continue
        last = st
        if first_fresh_ns is None:
            first_fresh_ns = ts
        if st["status_bits"] & (0x08 | 0x40):
            raise AssertionError(f"arm fault/protective_stop during safe motion: status=0x{st['status_bits']:x}")
        err = max(abs(a - b) for a, b in zip(st["pos_rad"], target_rad))
        if err < 0.06 and (st["status_bits"] & 0x04) == 0:
            return st
        if ts - first_fresh_ns >= sim_limit_ns:
            raise TimeoutError(f"arm did not settle near {target_rad} within {timeout_s:.1f}s sim time; last={last}")
    raise TimeoutError(f"arm did not settle near {target_rad} within wall timeout; last={last}")


def _http_get_json(port: int, path: str, host: str = "127.0.0.1", timeout_s: float = 8.0) -> dict[str, Any]:
    req = urllib.request.Request(f"http://{host}:{port}{path}", method="GET")
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return json.loads(resp.read().decode("utf-8", errors="replace"))


def _probe_base_drive_and_streams(spec: Tb3ManipProfileSpec, host: str, port_base: int, web_port: int | None) -> dict[str, Any]:
    """Gate (a): Base differential drive + odometry / IMU / LiDAR streams."""
    ws_sub = ZmtpClient(host, port_base + 0, "SUB", timeout_s=25.0)
    wc_push = ZmtpClient(host, port_base + 1, "PUSH", timeout_s=15.0)
    lid_sub = ZmtpClient(host, port_base + 10, "SUB", timeout_s=25.0)
    imu_sub = ZmtpClient(host, port_base + 20, "SUB", timeout_s=25.0)
    try:
        ws0 = _wait_frame(ws_sub, gzs1_wire.decode_wheel_state, "wheel_state")
        scan0 = _wait_frame(lid_sub, gzs1_wire.decode_lidar_scan, "lidar_0")
        imu0 = _wait_frame(imu_sub, gzs1_wire.decode_imu, "IMU")

        if len(scan0["ranges"]) != 360:
            raise AssertionError(f"{spec.name}: expected 360 LiDAR beams, got {len(scan0['ranges'])}")
        if abs(scan0["range_min"] - 0.16) > 0.02 or abs(scan0["range_max"] - 8.0) > 0.1:
            raise AssertionError(f"{spec.name}: unexpected LiDAR range [{scan0['range_min']}, {scan0['range_max']}]")

        # Measure rest IMU tilt over 1.5 s
        max_roll_deg = 0.0
        max_pitch_deg = 0.0
        imu_samples = 0
        t_imu_end = time.monotonic() + 1.5
        while time.monotonic() < t_imu_end:
            raw = imu_sub.recv_message(0.1)
            if raw is None:
                continue
            sample = gzs1_wire.decode_imu(raw)
            r_deg, p_deg = _quat_to_roll_pitch_deg(*sample["quat"])
            max_roll_deg = max(max_roll_deg, abs(r_deg))
            max_pitch_deg = max(max_pitch_deg, abs(p_deg))
            imu_samples += 1
        if imu_samples < 30 or max_roll_deg >= 2.0 or max_pitch_deg >= 2.0:
            raise AssertionError(
                f"{spec.name}: IMU rest stability failed (samples={imu_samples}, roll={max_roll_deg:.2f}, pitch={max_pitch_deg:.2f})"
            )

        # Command forward drive (0.12 m/s for 1.2 s) then rotate (0.45 rad/s for 1.0 s) then stop
        seq = 1
        w_fwd = 0.12 / spec.wheel_radius_m
        t_fwd_end = time.monotonic() + 1.2
        while time.monotonic() < t_fwd_end:
            wc_push.send_message(gzs1_wire.encode_wheel_cmd(seq, True, w_fwd, w_fwd, watchdog_ms=400))
            seq += 1
            time.sleep(0.05)

        ws_fwd = _latest_frame(ws_sub, gzs1_wire.decode_wheel_state) or _wait_frame(ws_sub, gzs1_wire.decode_wheel_state, "wheel_state_fwd", 5.0)
        d_wheel_rad = 0.5 * ((ws_fwd["lp"] - ws0["lp"]) + (ws_fwd["rp"] - ws0["rp"]))
        travel_m = d_wheel_rad * spec.wheel_radius_m

        w_spin = (0.45 * 0.5 * spec.wheel_base_m) / spec.wheel_radius_m
        max_gyro_z = 0.0
        t_rot_end = time.monotonic() + 1.0
        while time.monotonic() < t_rot_end:
            wc_push.send_message(gzs1_wire.encode_wheel_cmd(seq, True, -w_spin, w_spin, watchdog_ms=400))
            seq += 1
            imu_latest = _latest_frame(imu_sub, gzs1_wire.decode_imu)
            if imu_latest is not None:
                max_gyro_z = max(max_gyro_z, abs(imu_latest["gyro"][2]))
            time.sleep(0.05)

        for _ in range(10):
            wc_push.send_message(gzs1_wire.encode_wheel_cmd(seq, True, 0.0, 0.0, watchdog_ms=400))
            seq += 1
            time.sleep(0.05)
        ws_stop = _latest_frame(ws_sub, gzs1_wire.decode_wheel_state) or ws_fwd

        web_status = None
        if web_port is not None:
            st = _http_get_json(web_port, "/api/status", host=host)
            if not (st.get("lidar_connected") and st.get("imu_connected") and st.get("motor_connected")):
                raise AssertionError(f"{spec.name}: agent_drive_web_live streams not connected: {st}")
            web_status = {
                "lidar_connected": bool(st.get("lidar_connected")),
                "imu_connected": bool(st.get("imu_connected")),
                "motor_connected": bool(st.get("motor_connected")),
            }

        if travel_m < 0.04:
            raise AssertionError(f"{spec.name}: forward wheel odometry too small ({travel_m:.4f} m)")
        if max_gyro_z < 0.15:
            raise AssertionError(f"{spec.name}: IMU yaw gyro response too small ({max_gyro_z:.3f} rad/s)")

        return {
            "pass": True,
            "imu_samples": imu_samples,
            "max_roll_deg": round(max_roll_deg, 3),
            "max_pitch_deg": round(max_pitch_deg, 3),
            "lidar_beams": len(scan0["ranges"]),
            "forward_odom_m": round(travel_m, 4),
            "peak_imu_gyro_z_rad_s": round(max_gyro_z, 3),
            "stopped_wheel_vel_rad_s": [round(ws_stop["lv"], 4), round(ws_stop["rv"], 4)],
            "web_status": web_status,
        }
    finally:
        for sock in (ws_sub, wc_push, lid_sub, imu_sub):
            sock.close()


def _probe_wrist_d435(spec: Tb3ManipProfileSpec, host: str, port_base: int) -> dict[str, Any]:
    """Gate (b): Wrist RealSense D435 RGB (base+36) + depth (base+25) delivery & zero self-occlusion."""
    rgb_sub = ZmtpClient(host, port_base + 36, "SUB", timeout_s=30.0)
    dep_sub = ZmtpClient(host, port_base + 25, "SUB", timeout_s=30.0)
    grp_push = ZmtpClient(host, port_base + 35, "PUSH", timeout_s=15.0)
    try:
        rgb_raw = _wait_frame(rgb_sub, lambda b: b, "wrist_d435_rgb", timeout_s=40.0)
        mtype, _sid, _seq, _st = gzs1_wire.decode_header(rgb_raw)
        if mtype != 6:
            raise AssertionError(f"{spec.name}: expected GZ_CAMERA_FRAME(6), got {mtype}")
        rw, rh, fourcc, jlen = struct.unpack_from("<IIII", rgb_raw, 32)
        jpeg = rgb_raw[48 : 48 + jlen]
        if rw != 640 or rh != 480 or fourcc != 0x47504A4D:
            raise AssertionError(f"{spec.name}: unexpected RGB format {rw}x{rh} fourcc=0x{fourcc:x}")
        if len(jpeg) <= 500 or jpeg[:2] != b"\xff\xd8" or jpeg[-2:] != b"\xff\xd9":
            raise AssertionError(f"{spec.name}: invalid JPEG payload ({len(jpeg)} B)")

        grp_push.send_message(gzs1_wire.encode_gripper_cmd(1, 1))
        _wait_sim_duration(
            dep_sub,
            lambda b: {"stamp_ns": gzs1_wire.decode_header(b)[3]},
            0.25,
            label="wrist_d435_enable_dwell",
        )
        out: dict[str, Any] = {"pass": True, "rgb_w": rw, "rgb_h": rh, "rgb_bytes": len(jpeg)}
        for state_name, norm, seq_id in (("open", 1.0, 2), ("closed", 0.0, 3)):
            grp_push.send_message(gzs1_wire.encode_gripper_cmd(seq_id, 4, target=norm, speed_fraction=1.0, effort_fraction=0.8))
            _wait_sim_duration(
                dep_sub,
                lambda b: {"stamp_ns": gzs1_wire.decode_header(b)[3]},
                1.0,
                label=f"wrist_d435_{state_name}_dwell",
            )
            dep_sub.drain_all()
            dep_raw = _wait_frame(dep_sub, lambda b: b, f"wrist_d435_depth_{state_name}", timeout_s=25.0)
            dtype, _, _, _ = gzs1_wire.decode_header(dep_raw)
            if dtype != 8:
                raise AssertionError(f"{spec.name}: expected GZ_DEPTH_FRAME(8), got {dtype}")
            dw, dh, enc_id, _ = struct.unpack_from("<IIII", dep_raw, 32)
            if dw != 640 or dh != 480 or enc_id != 2:
                raise AssertionError(f"{spec.name}: unexpected depth {dw}x{dh} enc={enc_id}")
            fx, fy, cx, cy, _cap_ns = struct.unpack_from("<ddddq", dep_raw, 48)
            if not all(math.isfinite(v) and v > 0.0 for v in (fx, fy, cx, cy)):
                raise AssertionError(f"{spec.name}: invalid depth intrinsics {(fx, fy, cx, cy)}")
            mm = struct.unpack_from(f"<{dw * dh}H", dep_raw, 88)
            valid_mm = [v for v in mm if v > 0]
            occ_lt_120 = sum(1 for v in valid_mm if v < 120)
            min_mm = min(valid_mm) if valid_mm else 0
            if len(valid_mm) <= 1000 or occ_lt_120 != 0 or min_mm < 195:
                raise AssertionError(
                    f"{spec.name}/{state_name}: depth check failed (valid={len(valid_mm)}, occ_lt_120={occ_lt_120}, min_mm={min_mm})"
                )
            out[state_name] = {"fx": round(fx, 2), "fy": round(fy, 2), "valid_px": len(valid_mm), "min_mm": min_mm, "occ_lt_120": occ_lt_120}
        return out
    finally:
        for sock in (rgb_sub, dep_sub, grp_push):
            sock.close()


def _spawn_pedestal_and_cube(container: str, world_name: str, world_pt_cube: tuple[float, float, float]) -> None:
    cx, cy, cz = world_pt_cube
    ped_h = cz - 0.020
    ped_sdf = (
        f'<?xml version="1.0"?><sdf version="1.9"><model name="grasp_pedestal"><static>true</static>'
        f"<pose>{cx:.4f} {cy:.4f} {ped_h * 0.5:.4f} 0 0 0</pose>"
        f'<link name="l"><collision name="c"><geometry><box><size>0.055 0.055 {ped_h:.4f}</size></box></geometry>'
        f"<surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface></collision>"
        f'<visual name="v"><geometry><box><size>0.055 0.055 {ped_h:.4f}</size></box></geometry></visual></link></model></sdf>\n'
    )
    cube_sdf = (
        f'<?xml version="1.0"?><sdf version="1.9"><model name="target_cube"><static>false</static>'
        f"<pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>"
        f'<link name="l"><inertial><mass>0.050</mass>'
        f"<inertia><ixx>0.0000133</ixx><iyy>0.0000133</iyy><izz>0.0000133</izz></inertia></inertial>"
        f'<collision name="c"><geometry><box><size>0.040 0.040 0.040</size></box></geometry>'
        f"<surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction>"
        f"<contact><ode><kp>50000</kp><kd>100</kd></ode></contact></surface></collision>"
        f'<visual name="v"><geometry><box><size>0.040 0.040 0.040</size></box></geometry></visual></link></model></sdf>\n'
    )
    for name, xml in (("grasp_pedestal", ped_sdf), ("target_cube", cube_sdf)):
        sdf_path = f"/tmp/{name}.sdf"
        subprocess.run(["docker", "exec", "-i", container, "bash", "-lc", f"cat > {sdf_path}"], input=xml, text=True, check=True)
        proc = subprocess.run(
            [
                "docker", "exec", container, "bash", "-lc",
                f'source /opt/ros/lyrical/setup.bash && gz service -s /world/{world_name}/create '
                f'--reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 '
                f'--req \'sdf_filename: "{sdf_path}"\'',
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0 or "data: true" not in proc.stdout:
            raise RuntimeError(f"failed to spawn {name}: rc={proc.returncode} out={proc.stdout} err={proc.stderr}")


def _read_cube_z(container: str, world_name: str) -> float:
    for _ in range(5):
        proc = subprocess.run(
            [
                "docker", "exec", container, "bash", "-lc",
                f"source /opt/ros/lyrical/setup.bash && gz topic -e -n 1 -t /world/{world_name}/pose/info",
            ],
            capture_output=True,
            text=True,
            timeout=15,
            check=True,
        )
        for blk in proc.stdout.split("pose {"):
            if 'name: "target_cube"' in blk:
                m = re.search(r"position\s*\{[^}]*z:\s*([-+0-9.eE]+)", blk, re.DOTALL)
                if m:
                    return float(m.group(1))
        time.sleep(0.2)
    raise RuntimeError(f"target_cube not found in /world/{world_name}/pose/info")


def _probe_arm_grasp_and_self_collision(
    spec: Tb3ManipProfileSpec,
    host: str,
    port_base: int,
    container: str | None,
    world_name: str,
) -> dict[str, Any]:
    """Gates (c) & (d): Arm trajectory + gripper contact-stall grasp, plus self-collision refusal."""
    arm_sub = ZmtpClient(host, port_base + 32, "SUB", timeout_s=25.0)
    arm_push = ZmtpClient(host, port_base + 33, "PUSH", timeout_s=15.0)
    grp_sub = ZmtpClient(host, port_base + 34, "SUB", timeout_s=25.0)
    grp_push = ZmtpClient(host, port_base + 35, "PUSH", timeout_s=15.0)
    gt_sub = ZmtpClient(host, port_base + 45, "SUB", timeout_s=15.0)
    try:
        arm0 = _wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state")
        grp0 = _wait_frame(grp_sub, gzs1_wire.decode_gripper_state, "gripper_state")
        if arm0["model_id"] != spec.wire_model_id or len(arm0["pos_rad"]) != spec.arm_dof:
            raise AssertionError(f"{spec.name}: unexpected arm_state header {arm0}")
        if grp0["kind"] != spec.gripper_kind:
            raise AssertionError(f"{spec.name}: unexpected gripper kind {grp0['kind']} != {spec.gripper_kind}")

        seq_a = 1
        seq_g = 1
        arm_sub.drain_all()
        grp_sub.drain_all()
        arm_en_ns = int(_wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state_pre_en")["stamp_ns"])
        grp_en_ns = int(_wait_frame(grp_sub, gzs1_wire.decode_gripper_state, "gripper_state_pre_en")["stamp_ns"])
        arm_push.send_message(gzs1_wire.encode_arm_cmd(seq_a, 1))
        seq_a += 1
        grp_push.send_message(gzs1_wire.encode_gripper_cmd(seq_g, 1))
        seq_g += 1
        _wait_fresh_state(
            arm_sub,
            gzs1_wire.decode_arm_state,
            arm_en_ns,
            lambda s: bool(s["status_bits"] & 0x02),
            f"{spec.name}_arm_enable",
            sim_timeout_s=5.0,
        )
        _wait_fresh_state(
            grp_sub,
            gzs1_wire.decode_gripper_state,
            grp_en_ns,
            lambda s: bool(s["status_bits"] & 0x02),
            f"{spec.name}_gripper_enable",
            sim_timeout_s=5.0,
        )

        # Gate (c): Open gripper (and verify jaws are actually open before descending onto cube),
        # move to pre_grasp, spawn cube at current world_T_base * base_pt_cube, grasp & lift.
        grp_sub.drain_all()
        open_cmd_ns = int(_wait_frame(grp_sub, gzs1_wire.decode_gripper_state, "gripper_pre_open")["stamp_ns"])
        grp_push.send_message(gzs1_wire.encode_gripper_cmd(seq_g, 4, target=1.0, speed_fraction=1.0, effort_fraction=0.8))
        seq_g += 1
        pre_rad = [v * DEG_TO_RAD for v in spec.pre_grasp_deg]
        arm_sub.drain_all()
        pre_cmd_ns = int(_wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state_pre_move")["stamp_ns"])
        arm_push.send_message(gzs1_wire.encode_arm_cmd(seq_a, 4, scalar=0.5, target_rad=pre_rad))
        seq_a += 1
        _wait_arm_settle(arm_sub, pre_rad, min_stamp_ns=pre_cmd_ns)
        try:
            _wait_fresh_state(
                grp_sub,
                gzs1_wire.decode_gripper_state,
                open_cmd_ns,
                lambda s: s["position_norm"] >= 0.85 and (s["status_bits"] & 0x04) == 0,
                f"{spec.name}_gripper_open",
                sim_timeout_s=5.0,
            )
        except TimeoutError:
            # Retry OPEN once in case the first PUSH frame raced the fresh ZMTP handshake.
            grp_sub.drain_all()
            open_cmd_ns = int(_wait_frame(grp_sub, gzs1_wire.decode_gripper_state, "gripper_retry_open")["stamp_ns"])
            grp_push.send_message(gzs1_wire.encode_gripper_cmd(seq_g, 4, target=1.0, speed_fraction=1.0, effort_fraction=0.8))
            seq_g += 1
            _wait_fresh_state(
                grp_sub,
                gzs1_wire.decode_gripper_state,
                open_cmd_ns,
                lambda s: s["position_norm"] >= 0.85 and (s["status_bits"] & 0x04) == 0,
                f"{spec.name}_gripper_open_retry",
                sim_timeout_s=5.0,
            )

        gt_sub.drain_all()
        gt_raw = _wait_frame(gt_sub, lambda b: json.loads(b.decode("utf-8", errors="replace")), "ground_truth", 10.0)
        gt_ents = gt_raw.get("entities") if isinstance(gt_raw.get("entities"), dict) else {}
        gt_pose = gt_ents.get(spec.name) or (next(iter(gt_ents.values())) if gt_ents else gt_raw)
        world_T_base = _se3_from_xyz_rpy(
            float(gt_pose.get("x", 0.0)),
            float(gt_pose.get("y", 0.0)),
            0.0,
            0.0,
            0.0,
            float(gt_pose.get("yaw", gt_pose.get("theta", 0.0))),
        )
        world_pt_cube = _se3_transform_pt(world_T_base, spec.base_pt_cube_m)

        z_before = None
        if container is not None:
            _spawn_pedestal_and_cube(container, world_name, world_pt_cube)
            _wait_sim_duration(arm_sub, gzs1_wire.decode_arm_state, 0.6, label=f"{spec.name}_cube_settle")
            z_before = _read_cube_z(container, world_name)

        grasp_rad = [v * DEG_TO_RAD for v in spec.grasp_deg]
        arm_sub.drain_all()
        grasp_move_ns = int(_wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state_grasp_move")["stamp_ns"])
        arm_push.send_message(gzs1_wire.encode_arm_cmd(seq_a, 4, scalar=0.4, target_rad=grasp_rad))
        seq_a += 1
        _wait_arm_settle(arm_sub, grasp_rad, min_stamp_ns=grasp_move_ns)
        _wait_sim_duration(arm_sub, gzs1_wire.decode_arm_state, 0.25, label=f"{spec.name}_grasp_dwell")

        grp_sub.drain_all()
        close_cmd_ns = int(_wait_frame(grp_sub, gzs1_wire.decode_gripper_state, "gripper_pre_close")["stamp_ns"])
        grp_push.send_message(gzs1_wire.encode_gripper_cmd(seq_g, 4, target=0.0, speed_fraction=0.7, effort_fraction=0.85))
        seq_g += 1
        grasped = None
        if container is not None:
            try:
                grasped = _wait_fresh_state(
                    grp_sub,
                    gzs1_wire.decode_gripper_state,
                    close_cmd_ns,
                    lambda s: bool(s["status_bits"] & 0x10),
                    f"{spec.name}_object_grasped",
                    sim_timeout_s=8.0,
                    wall_timeout_s=30.0,
                )
            except TimeoutError as exc:
                raise AssertionError(f"{spec.name}: gripper never latched OBJECT_GRASPED (0x10): {exc}") from exc
            # Allow gripper contact friction and clamping force to stabilize in sim time before lifting.
            _wait_sim_duration(grp_sub, gzs1_wire.decode_gripper_state, 0.25, label=f"{spec.name}_grasp_stabilize")
        else:
            _wait_sim_duration(grp_sub, gzs1_wire.decode_gripper_state, 1.5, label=f"{spec.name}_close_no_cube")

        lift_rad = [v * DEG_TO_RAD for v in spec.lift_deg]
        arm_sub.drain_all()
        lift_cmd_ns = int(_wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state_pre_lift")["stamp_ns"])
        arm_push.send_message(gzs1_wire.encode_arm_cmd(seq_a, 4, scalar=0.35, target_rad=lift_rad))
        seq_a += 1
        _wait_arm_settle(arm_sub, lift_rad, min_stamp_ns=lift_cmd_ns)

        dz_lift_m = None
        z_lifted = None
        z_after = None
        if container is not None and z_before is not None:
            _wait_sim_duration(arm_sub, gzs1_wire.decode_arm_state, 1.5, label=f"{spec.name}_lift_hold")
            z_lifted = _read_cube_z(container, world_name)
            dz_lift_m = z_lifted - z_before
            if dz_lift_m < 0.080:
                raise AssertionError(f"{spec.name}: cube lift dz={dz_lift_m:.4f} m < 0.080 m")
            grp_sub.drain_all()
            stop_cmd_ns = int(_wait_frame(grp_sub, gzs1_wire.decode_gripper_state, "gripper_pre_stop")["stamp_ns"])
            grp_push.send_message(gzs1_wire.encode_gripper_cmd(seq_g, 3))  # STOP
            seq_g += 1
            try:
                _wait_fresh_state(
                    grp_sub,
                    gzs1_wire.decode_gripper_state,
                    stop_cmd_ns,
                    lambda s: s["effort_phys"] < 0.05 and (s["status_bits"] & 0x12) == 0,
                    f"{spec.name}_gripper_stop",
                    sim_timeout_s=4.0,
                    wall_timeout_s=20.0,
                )
            except TimeoutError as exc:
                raise AssertionError(f"{spec.name}: gripper STOP failed: {exc}") from exc
            grp_sub.drain_all()
            re_en_ns = int(_wait_frame(grp_sub, gzs1_wire.decode_gripper_state, "gripper_pre_reenable")["stamp_ns"])
            grp_push.send_message(gzs1_wire.encode_gripper_cmd(seq_g, 1))
            seq_g += 1
            _wait_fresh_state(
                grp_sub,
                gzs1_wire.decode_gripper_state,
                re_en_ns,
                lambda s: bool(s["status_bits"] & 0x02),
                f"{spec.name}_gripper_reenable",
                sim_timeout_s=4.0,
            )
            grp_push.send_message(gzs1_wire.encode_gripper_cmd(seq_g, 4, target=1.0, speed_fraction=1.0, effort_fraction=0.8))
            seq_g += 1
            _wait_sim_duration(arm_sub, gzs1_wire.decode_arm_state, 1.0, label=f"{spec.name}_release_drop")
            z_after = _read_cube_z(container, world_name)
            if z_after >= z_lifted - 0.040:
                raise AssertionError(f"{spec.name}: cube did not drop on release ({z_lifted:.4f} -> {z_after:.4f})")

        # Gate (d): Return to safe ready pose, then command intentionally self-colliding posture.
        ready_rad = [v * DEG_TO_RAD for v in spec.ready_deg]
        arm_sub.drain_all()
        ready_cmd_ns = int(_wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state_pre_ready")["stamp_ns"])
        arm_push.send_message(gzs1_wire.encode_arm_cmd(seq_a, 4, scalar=0.5, target_rad=ready_rad))
        seq_a += 1
        _wait_arm_settle(arm_sub, ready_rad, min_stamp_ns=ready_cmd_ns)

        col_rad = [v * DEG_TO_RAD for v in spec.self_colliding_deg]
        arm_sub.drain_all()
        col_cmd_ns = int(_wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state_pre_col")["stamp_ns"])
        arm_push.send_message(gzs1_wire.encode_arm_cmd(seq_a, 4, scalar=0.45, target_rad=col_rad))
        seq_a += 1

        protective_stop_seen = False
        last_arm = None
        col_first_ns: int | None = None
        t_col_end = time.monotonic() + 25.0
        while time.monotonic() < t_col_end:
            raw = arm_sub.recv_message(0.15)
            if raw is None:
                continue
            st = gzs1_wire.decode_arm_state(raw)
            ts = int(st["stamp_ns"])
            if ts <= col_cmd_ns:
                continue
            last_arm = st
            if col_first_ns is None:
                col_first_ns = ts
            if st["status_bits"] & 0x40:
                protective_stop_seen = True
                break
            if ts - col_first_ns >= int(3.0 * 1e9):
                break
        if last_arm is None:
            raise AssertionError(f"{spec.name}: lost arm_state during self-collision check")
        err_to_col = max(abs(a - b) for a, b in zip(last_arm["pos_rad"], col_rad))
        err_to_ready = max(abs(a - b) for a, b in zip(last_arm["pos_rad"], ready_rad))
        pre_motion_refused = (err_to_ready < 0.08) and (err_to_col > 0.15)
        blocked_ok = pre_motion_refused or (protective_stop_seen and err_to_col > 0.15)
        if not blocked_ok:
            raise AssertionError(
                f"{spec.name}: self-colliding target was NOT blocked "
                f"(protective_stop={protective_stop_seen}, err_to_col={err_to_col:.3f}, err_to_ready={err_to_ready:.3f})"
            )

        # Clear any latched fault and return to safe ready pose (kPluginArmCmdClearFault = 5)
        arm_sub.drain_all()
        clr_ns = int(_wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state_pre_clear")["stamp_ns"])
        arm_push.send_message(gzs1_wire.encode_arm_cmd(seq_a, 5))  # CLEAR_FAULT
        seq_a += 1
        _wait_fresh_state(
            arm_sub,
            gzs1_wire.decode_arm_state,
            clr_ns,
            lambda s: (s["status_bits"] & 0x48) == 0,
            f"{spec.name}_clear_fault",
            sim_timeout_s=4.0,
        )
        arm_sub.drain_all()
        reen_ns = int(_wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state_pre_reen")["stamp_ns"])
        arm_push.send_message(gzs1_wire.encode_arm_cmd(seq_a, 1))
        seq_a += 1
        _wait_fresh_state(
            arm_sub,
            gzs1_wire.decode_arm_state,
            reen_ns,
            lambda s: bool(s["status_bits"] & 0x02),
            f"{spec.name}_arm_reenable",
            sim_timeout_s=4.0,
        )
        arm_sub.drain_all()
        ret_ns = int(_wait_frame(arm_sub, gzs1_wire.decode_arm_state, "arm_state_pre_ret")["stamp_ns"])
        arm_push.send_message(gzs1_wire.encode_arm_cmd(seq_a, 4, scalar=0.4, target_rad=ready_rad))
        seq_a += 1
        _wait_arm_settle(arm_sub, ready_rad, timeout_s=12.0, min_stamp_ns=ret_ns)

        return {
            "grasp": {
                "pass": True,
                "model_id": arm0["model_id"],
                "object_grasped_latched": grasped is not None,
                "dz_lift_mm": round(dz_lift_m * 1000.0, 1) if dz_lift_m is not None else None,
            },
            "self_collision_guard": {
                "pass": True,
                "pre_motion_refused": pre_motion_refused,
                "protective_stop_latched": protective_stop_seen,
                "err_to_colliding_rad": round(err_to_col, 4),
            },
        }
    finally:
        for sock in (arm_sub, arm_push, grp_sub, grp_push, gt_sub):
            sock.close()


class _SimProcRunner:
    """Process-group context manager for `run_gazebo_sim.sh` or `run_gazebo_robot.sh`."""

    def __init__(self, cmd: list[str], ready_tokens: tuple[str, ...]) -> None:
        self.cmd = cmd
        self.ready_tokens = ready_tokens
        self.proc: subprocess.Popen[str] | None = None
        self.container_name: str | None = None
        self.log_lines: list[str] = []

    def __enter__(self) -> "_SimProcRunner":
        self.proc = subprocess.Popen(
            self.cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        assert self.proc.stdout is not None
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                self.log_lines.append(self.proc.stdout.read() or "")
                raise CannotRunError(
                    f"launcher exited early rc={self.proc.returncode}:\n{''.join(self.log_lines[-30:])}"
                )
            line = self.proc.stdout.readline()
            if not line:
                time.sleep(0.05)
                continue
            self.log_lines.append(line)
            m = re.search(r"\b(gazebo_sim_[0-9]+_[0-9]+)\b", line)
            if m:
                self.container_name = m.group(1)
            if any(tok in line for tok in self.ready_tokens):
                break
        return self

    def find_container(self) -> str | None:
        if self.container_name:
            return self.container_name
        proc = subprocess.run(["docker", "ps", "--format", "{{.Names}}"], capture_output=True, text=True, check=False)
        if proc.returncode != 0:
            return None
        for name in proc.stdout.splitlines():
            if name.startswith("gazebo_sim_"):
                self.container_name = name.strip()
                return self.container_name
        return None

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.proc is not None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.proc.wait(timeout=5)
        if self.container_name:
            subprocess.run(["docker", "rm", "-f", self.container_name], capture_output=True, check=False)


def _discover_robot_launcher() -> Path:
    matches = sorted((SIM_ROOT / "adapters").glob("*/scripts/run_gazebo_robot.sh"))
    if not matches:
        raise CannotRunError("no adapter run_gazebo_robot.sh found under adapters/")
    return matches[0]


def run_live_profile_e2e(profile: str, args: argparse.Namespace) -> dict[str, Any]:
    """Run all 4 live E2E gates (a)-(d) for one TB3 manipulator profile."""
    spec = TB3_PROFILE_SPECS[profile]
    world_name = Path(args.world).stem

    if args.attach or args.web_port > 0:
        web_p = args.web_port if args.web_port > 0 else None
        gate_a = _probe_base_drive_and_streams(spec, args.host, args.port_base, web_p)
        gate_b = _probe_wrist_d435(spec, args.host, args.port_base)
        gate_cd = _probe_arm_grasp_and_self_collision(spec, args.host, args.port_base, args.container, world_name)
        return {
            "profile": profile,
            "mode": "attach",
            "pass": True,
            "gate_a_base_streams": gate_a,
            "gate_b_wrist_d435": gate_b,
            "gate_c_grasp": gate_cd["grasp"],
            "gate_d_self_collision": gate_cd["self_collision_guard"],
        }

    if args.sim_only:
        cmd = [
            "bash", str(RUN_SIM),
            "--headless",
            "--gpu", args.gpu,
            "--local-assets",
            "--image", args.image,
            "--robot", profile,
            "--world", args.world,
            "--seed", str(args.seed),
            "--expose-ground-truth",
            "--enable-arm", "--enable-gripper", "--enable-cameras", "--enable-gpu-depth",
            "--",
            "depth_source:=realsense",
            "d455_depth_width:=640", "d455_depth_height:=480",
            "d455_color_width:=640", "d455_color_height:=480",
            "camera_width:=640", "camera_height:=480",
        ]
        ready_tokens = ("container=", "READY", "GazeboSimLinkBridge", "Gzs1")
        web_p = None
    else:
        launcher = _discover_robot_launcher()
        cmd = [
            "bash", str(launcher),
            "--robot", profile,
            "--world", args.world,
            "--headless",
            "--gpu", args.gpu,
            "--image", args.image,
            "--enable-arm",
            "--enable-gripper",
            "--enable-cameras",
            "--enable-depth",
        ]
        if args.binary:
            cmd.extend(["--binary", args.binary])
        ready_tokens = ("READY", "web_live", "http://127.0.0.1:")
        web_p = 8080

    with _SimProcRunner(cmd, ready_tokens) as runner:
        container = runner.find_container()
        gate_a = _probe_base_drive_and_streams(spec, args.host, args.port_base, web_p)
        gate_b = _probe_wrist_d435(spec, args.host, args.port_base)
        gate_cd = _probe_arm_grasp_and_self_collision(spec, args.host, args.port_base, container, world_name)

    return {
        "profile": profile,
        "mode": "sim_only" if args.sim_only else "web_live",
        "pass": True,
        "gate_a_base_streams": gate_a,
        "gate_b_wrist_d435": gate_b,
        "gate_c_grasp": gate_cd["grasp"],
        "gate_d_self_collision": gate_cd["self_collision_guard"],
    }


def _parse_profiles(raw: str) -> list[str]:
    if raw.strip().lower() == "all":
        return list(TB3_PROFILE_SPECS.keys())
    out = [p.strip() for p in raw.split(",") if p.strip()]
    unknown = [p for p in out if p not in TB3_PROFILE_SPECS]
    if not out or unknown:
        raise ValueError(f"unsupported profile(s) {unknown}; allowed: {', '.join(TB3_PROFILE_SPECS)}")
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--profiles", default="all", help="Comma-separated profiles or 'all'")
    parser.add_argument("--offline", action="store_true", help="Run pure-math & static contract checks (no Docker/Gazebo)")
    parser.add_argument("--sim-only", action="store_true", help="Launch standalone Gazebo + GZS1 bridge via run_gazebo_sim.sh")
    parser.add_argument("--attach", action="store_true", help="Attach to already-running GZS1 loopback ports")
    parser.add_argument("--host", default="127.0.0.1", help="Loopback GZS1/HTTP host (default: 127.0.0.1)")
    parser.add_argument("--port-base", type=int, default=26550, help="GZS1 port base (default: 26550)")
    parser.add_argument("--web-port", type=int, default=0, help="Attach to existing agent_drive_web_live HTTP port")
    parser.add_argument("--container", default=None, help="Existing gazebo_sim container name (for cube spawn in --attach)")
    parser.add_argument("--image", default="gazebo_sim:local", help="Simulator Docker image tag")
    parser.add_argument("--binary", default=None, help="Optional agent_drive_web_live binary path")
    parser.add_argument("--gpu", default="nvidia", choices=("nvidia", "cpu"), help="GPU mode for Gazebo")
    parser.add_argument("--world", default="basic/calibration_room.sdf", help="World SDF for live verification")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic RNG seed")
    parser.add_argument("--json-out", default=None, help="Optional path to write JSON report")
    args = parser.parse_args(argv)

    try:
        profiles = _parse_profiles(args.profiles)
    except ValueError as exc:
        print(f"[verify_tb3_manip_e2e] REFUSED: {exc}", file=sys.stderr)
        return 2

    results: list[dict[str, Any]] = []
    try:
        for prof in profiles:
            res = run_offline_profile_contract(prof) if args.offline else run_live_profile_e2e(prof, args)
            results.append(res)
            print(f"[verify_tb3_manip_e2e] {prof:16s} ({res['mode']}) -> PASS", flush=True)
    except CannotRunError as exc:
        print(f"[verify_tb3_manip_e2e] CANNOT_RUN: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:
        print(f"[verify_tb3_manip_e2e] FAIL: {exc}", file=sys.stderr)
        return 1

    report = {"suite": "tb3_manip_e2e", "pass": all(r["pass"] for r in results), "results": results}
    if args.json_out:
        out_p = Path(args.json_out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
