#!/usr/bin/env python3
"""Audit and verify loaded warehouse & factory workcells worlds and 6 physical robot routes.

Provides three modes:
  - audit:            Visual-vs-collision parity (<= 1 mm) + LiDAR scan-plane / robot Z-envelope audit.
  - kinematic:        Independent continuous swept-polygon clearance proof with intersample error bound.
  - live:             Physically driven Gazebo traversal over GZS1 WHEEL_CMD + GZ_GROUND_TRUTH + contacts.
  - positive-contact: Dedicated intentional-contact control proving the contact stream fires on obstacle touch.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from typing import Any
import xml.etree.ElementTree as ET

try:
    import zmq  # type: ignore[import-not-found]
except ImportError:
    zmq = None

CHECKS_DIR = Path(__file__).resolve().parent
SCRIPTS_DIR = CHECKS_DIR.parent
REPO_ROOT = SCRIPTS_DIR.parent
RUNTIME_DIR = SCRIPTS_DIR / "runtime"
BRIDGE_SCRIPTS_DIR = REPO_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"
RUN_SIM_SH = SCRIPTS_DIR / "run_gazebo_sim.sh"

for _p in (str(RUNTIME_DIR), str(BRIDGE_SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import gzs1_wire  # noqa: E402
import record_contacts  # noqa: E402


# ---------------------------------------------------------------------------
# Coordinate-explicit 2D/3D frame helpers (frames: w=world, b=base_link, m=model, g=geom, l=link)
# ---------------------------------------------------------------------------

def _rot_z_3x3(angle_rad: float) -> tuple[tuple[float, float, float], ...]:
    ca, sa = math.cos(angle_rad), math.sin(angle_rad)
    return ((ca, -sa, 0.0), (sa, ca, 0.0), (0.0, 0.0, 1.0))


def _rot_y_3x3(angle_rad: float) -> tuple[tuple[float, float, float], ...]:
    ca, sa = math.cos(angle_rad), math.sin(angle_rad)
    return ((ca, 0.0, sa), (0.0, 1.0, 0.0), (-sa, 0.0, ca))


def _rpy_to_rot_3x3(roll_rad: float, pitch_rad: float, yaw_rad: float) -> tuple[tuple[float, float, float], ...]:
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _mul_3x3(
    a_R_b: tuple[tuple[float, float, float], ...],
    b_R_c: tuple[tuple[float, float, float], ...],
) -> tuple[tuple[float, float, float], ...]:
    return tuple(
        tuple(sum(a_R_b[i][k] * b_R_c[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def _mul_rot_vec(
    a_R_b: tuple[tuple[float, float, float], ...],
    b_vec: tuple[float, float, float],
) -> tuple[float, float, float]:
    return (
        a_R_b[0][0] * b_vec[0] + a_R_b[0][1] * b_vec[1] + a_R_b[0][2] * b_vec[2],
        a_R_b[1][0] * b_vec[0] + a_R_b[1][1] * b_vec[1] + a_R_b[1][2] * b_vec[2],
        a_R_b[2][0] * b_vec[0] + a_R_b[2][1] * b_vec[1] + a_R_b[2][2] * b_vec[2],
    )


def _compose_tf(
    a_T_b: tuple[tuple[tuple[float, float, float], ...], tuple[float, float, float]],
    b_T_c: tuple[tuple[tuple[float, float, float], ...], tuple[float, float, float]],
) -> tuple[tuple[tuple[float, float, float], ...], tuple[float, float, float]]:
    a_R_b, a_t_b = a_T_b
    b_R_c, b_t_c = b_T_c
    a_R_c = _mul_3x3(a_R_b, b_R_c)
    a_off = _mul_rot_vec(a_R_b, b_t_c)
    return (a_R_c, (a_t_b[0] + a_off[0], a_t_b[1] + a_off[1], a_t_b[2] + a_off[2]))


def _wrap_angle_rad(delta_rad: float) -> float:
    return math.atan2(math.sin(delta_rad), math.cos(delta_rad))


# ---------------------------------------------------------------------------
# Exact TB3 Waffle Pi + OpenMANIPULATOR-X stowed-arm FK collision projection
# ---------------------------------------------------------------------------

def compute_tb3_pi_omx_stowed_geometry(
    q_deg: tuple[float, float, float, float] = (0.0, -60.0, 45.0, 15.0),
    gripper_q_m: float = 0.019,
) -> dict[str, Any]:
    """Compute exact 3D FK collision envelope of tb3_pi_omx in stowed-arm pose (in base_link frame b)."""
    eye3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    q_rad = tuple(math.radians(a) for a in q_deg)

    b_T_base = (eye3, (0.0, 0.0, 0.0))
    b_T_lwheel = (eye3, (0.0, 0.144, 0.033))
    b_T_rwheel = (eye3, (0.0, -0.144, 0.033))
    b_T_cbl = (eye3, (-0.177, 0.064, 0.005))
    b_T_cbr = (eye3, (-0.177, -0.064, 0.005))
    b_T_link1 = (eye3, (-0.092, 0.0, 0.094))
    b_T_lidar = _compose_tf(b_T_link1, (eye3, (0.068, 0.0, 0.038)))
    b_T_link2 = _compose_tf(b_T_link1, (_rot_z_3x3(q_rad[0]), (0.012, 0.0, 0.017)))
    b_T_link3 = _compose_tf(b_T_link2, (_rot_y_3x3(q_rad[1]), (0.0, 0.0, 0.0595)))
    b_T_link4 = _compose_tf(b_T_link3, (_rot_y_3x3(q_rad[2]), (0.024, 0.0, 0.128)))
    b_T_link5 = _compose_tf(b_T_link4, (_rot_y_3x3(q_rad[3]), (0.124, 0.0, 0.0)))
    b_T_gl = _compose_tf(b_T_link5, (eye3, (0.0817, 0.021 + gripper_q_m, 0.0)))
    b_T_gr = _compose_tf(b_T_link5, (eye3, (0.0817, -0.021 - gripper_q_m, 0.0)))
    b_T_d435 = _compose_tf(b_T_link5, (eye3, (0.065, 0.0, 0.052)))

    def _box_b_pts(
        b_T_l: tuple[tuple[tuple[float, float, float], ...], tuple[float, float, float]],
        l_center: tuple[float, float, float],
        size_xyz: tuple[float, float, float],
    ) -> list[tuple[float, float, float]]:
        b_R_l, b_t_l = b_T_l
        hx, hy, hz = 0.5 * size_xyz[0], 0.5 * size_xyz[1], 0.5 * size_xyz[2]
        out: list[tuple[float, float, float]] = []
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                for sz in (-1.0, 1.0):
                    l_pt = (l_center[0] + sx * hx, l_center[1] + sy * hy, l_center[2] + sz * hz)
                    b_off = _mul_rot_vec(b_R_l, l_pt)
                    out.append((b_t_l[0] + b_off[0], b_t_l[1] + b_off[1], b_t_l[2] + b_off[2]))
        return out

    def _cyl_b_pts(
        b_T_l: tuple[tuple[tuple[float, float, float], ...], tuple[float, float, float]],
        l_center: tuple[float, float, float],
        radius_m: float,
        length_m: float,
    ) -> list[tuple[float, float, float]]:
        b_R_l, b_t_l = b_T_l
        out: list[tuple[float, float, float]] = []
        for dz in (-0.5 * length_m, 0.5 * length_m):
            for k in range(36):
                ang = 2.0 * math.pi * k / 36.0
                l_pt = (l_center[0] + radius_m * math.cos(ang), l_center[1] + radius_m * math.sin(ang), l_center[2] + dz)
                b_off = _mul_rot_vec(b_R_l, l_pt)
                out.append((b_t_l[0] + b_off[0], b_t_l[1] + b_off[1], b_t_l[2] + b_off[2]))
        return out

    def _sphere_b_pts(
        b_T_l: tuple[tuple[tuple[float, float, float], ...], tuple[float, float, float]],
        radius_m: float,
    ) -> list[tuple[float, float, float]]:
        _, b_t_l = b_T_l
        out: list[tuple[float, float, float]] = []
        for k in range(36):
            ang = 2.0 * math.pi * k / 36.0
            out.append((b_t_l[0] + radius_m * math.cos(ang), b_t_l[1] + radius_m * math.sin(ang), b_t_l[2]))
        out.append((b_t_l[0], b_t_l[1], b_t_l[2] - radius_m))
        out.append((b_t_l[0], b_t_l[1], b_t_l[2] + radius_m))
        return out

    bodies: dict[str, list[tuple[float, float, float]]] = {
        "tb3_base_col": _box_b_pts(b_T_base, (-0.064, 0.0, 0.051), (0.266, 0.266, 0.086)),
        "left_wheel_col": _sphere_b_pts(b_T_lwheel, 0.033),
        "right_wheel_col": _sphere_b_pts(b_T_rwheel, 0.033),
        "caster_back_left": _sphere_b_pts(b_T_cbl, 0.005),
        "caster_back_right": _sphere_b_pts(b_T_cbr, 0.005),
        "lidar_0_col": _cyl_b_pts(b_T_lidar, (0.0, 0.0, -0.006), 0.036, 0.038),
        "arm_link1_col": _box_b_pts(b_T_link1, (0.0, 0.0, 0.0085), (0.064, 0.052, 0.017)),
        "arm_link2_col": _cyl_b_pts(b_T_link2, (0.0, 0.0, 0.038), 0.0175, 0.068),
        "arm_link3_col": _box_b_pts(b_T_link3, (0.008, 0.0, 0.068), (0.032, 0.034, 0.132)),
        "arm_link4_col": _box_b_pts(b_T_link4, (0.062, 0.0, 0.0), (0.124, 0.034, 0.030)),
        "arm_link5_col": _box_b_pts(b_T_link5, (0.044, 0.0, 0.0), (0.080, 0.046, 0.036)),
        "gripper_left_col": _box_b_pts(b_T_gl, (0.028, 0.004, 0.0), (0.056, 0.010, 0.022)),
        "gripper_right_col": _box_b_pts(b_T_gr, (0.028, -0.004, 0.0), (0.056, 0.010, 0.022)),
        "wrist_d435_col": _box_b_pts(b_T_d435, (-0.0082, -0.0175, 0.0), (0.02505, 0.090, 0.025)),
    }
    all_b_pts = [b_pt for pts in bodies.values() for b_pt in pts]
    b_x_min = min(b_pt[0] for b_pt in all_b_pts)
    b_x_max = max(b_pt[0] for b_pt in all_b_pts)
    b_y_min = min(b_pt[1] for b_pt in all_b_pts)
    b_y_max = max(b_pt[1] for b_pt in all_b_pts)
    b_z_min = min(b_pt[2] for b_pt in all_b_pts)
    b_z_max = max(b_pt[2] for b_pt in all_b_pts)
    exact_r = max(math.hypot(b_pt[0], b_pt[1]) for b_pt in all_b_pts)
    rect_r = max(math.hypot(x, y) for x in (b_x_min, b_x_max) for y in (b_y_min, b_y_max))
    return {
        "q_deg": list(q_deg),
        "gripper_q_m": gripper_q_m,
        "b_x_min_m": b_x_min,
        "b_x_max_m": b_x_max,
        "b_y_min_m": b_y_min,
        "b_y_max_m": b_y_max,
        "b_z_min_m": b_z_min,
        "b_z_max_m": b_z_max,
        "length_m": b_x_max - b_x_min,
        "width_m": b_y_max - b_y_min,
        "exact_body_radius_m": exact_r,
        "rect_circumradius_m": rect_r,
        "planning_rect_b_verts_m": [
            [0.079, 0.177],
            [-0.201, 0.177],
            [-0.201, -0.177],
            [0.079, -0.177],
        ],
    }


# ---------------------------------------------------------------------------
# Robot specifications (full collision envelopes in base_link frame b)
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class RobotSpec:
    sim_model: str
    display_name: str
    b_poly_verts_m: tuple[tuple[float, float], ...]
    b_z_max_m: float
    b_lidar_z_m: float
    wheel_radius_m: float
    wheel_base_m: float
    max_wheel_speed_rad_s: float
    max_v_mps: float
    max_w_rad_s: float
    cruise_v_mps: float
    cruise_w_rad_s: float
    wheel_accel_rad_s2: float
    wheel_decel_rad_s2: float
    extra_sim_flags: tuple[str, ...] = ()
    extra_launch_args: tuple[str, ...] = ()

    @property
    def b_enclosing_radius_m(self) -> float:
        return max(math.hypot(vx, vy) for vx, vy in self.b_poly_verts_m)


ROBOT_SPECS: dict[str, RobotSpec] = {
    "trolley_cart": RobotSpec(
        sim_model="trolley_cart",
        display_name="smart_cart (trolley_cart)",
        # Encloses deck_col [-0.375..+0.375], front_module_col [+0.375..+0.440], wheel spheres y=+-0.230,
        # and corner swivel casters worst-case lateral swing y=+-0.243.
        b_poly_verts_m=((0.440, 0.243), (-0.375, 0.243), (-0.375, -0.243), (0.440, -0.243)),
        b_z_max_m=0.760,
        b_lidar_z_m=0.135,
        wheel_radius_m=0.0855,
        wheel_base_m=0.288,
        max_wheel_speed_rad_s=37.638,
        max_v_mps=1.50,
        max_w_rad_s=1.00,
        cruise_v_mps=0.75,
        cruise_w_rad_s=0.75,
        wheel_accel_rad_s2=25.0,
        wheel_decel_rad_s2=30.0,
    ),
    "lifter_amr": RobotSpec(
        sim_model="lifter_amr",
        display_name="ulamr_a600_vesc (lifter_amr)",
        # Encloses lifter_body_col 1.360 x 0.720 m, rear box, lowered lift deck, drive wheels, swivel casters.
        b_poly_verts_m=((0.680, 0.360), (-0.680, 0.360), (-0.680, -0.360), (0.680, -0.360)),
        b_z_max_m=0.273,
        b_lidar_z_m=0.120,
        wheel_radius_m=0.050,
        wheel_base_m=0.605,
        max_wheel_speed_rad_s=40.0,
        max_v_mps=1.50,
        max_w_rad_s=0.60,
        cruise_v_mps=0.65,
        cruise_w_rad_s=0.50,
        wheel_accel_rad_s2=14.0,
        wheel_decel_rad_s2=10.0,
    ),
    "tb3_pi_omx": RobotSpec(
        sim_model="tb3_pi_omx",
        display_name="tb3_pi_omx (stowed arm)",
        # Encloses all 14 collision bodies in stowed pose (0, -60, 45, 15 deg) + DART spherical wheel colliders.
        b_poly_verts_m=((0.079, 0.177), (-0.201, 0.177), (-0.201, -0.177), (0.079, -0.177)),
        b_z_max_m=0.352,
        b_lidar_z_m=0.132,
        wheel_radius_m=0.033,
        wheel_base_m=0.288,
        max_wheel_speed_rad_s=7.88,
        max_v_mps=0.26,
        max_w_rad_s=1.82,
        cruise_v_mps=0.24,
        cruise_w_rad_s=1.10,
        wheel_accel_rad_s2=16.0,
        wheel_decel_rad_s2=20.0,
        extra_sim_flags=("--enable-arm",),
        extra_launch_args=("arm_init_pose:=stowed",),
    ),
}


@dataclass(frozen=True)
class RouteSpec:
    route_id: str
    world_name: str
    world_rel_path: str
    sim_model: str
    start_w_pose_b: tuple[float, float, float]
    waypoints_w_xy: tuple[tuple[float, float], ...]
    goal_w_pose_b: tuple[float, float, float]
    description: str


def default_route_specs(repo_root: Path = REPO_ROOT) -> list[RouteSpec]:
    """Return the 6 common-layout routes (3 robots x 2 worlds: loaded warehouse & factory workcells)."""
    wh_rel = "worlds/warehouse/loaded_aisle_warehouse.sdf"
    fac_rel = "worlds/factory/factory_workcells.sdf"

    # Loaded warehouse common fixed layout:
    # Start between loaded pallet_rack_02 & pallet_rack_03 (y=6.10, x=8.50 facing -X),
    # exit aisle past front rack-end guards (x=5.685), turn south around rack_03 into front cross-aisle (x=3.265),
    # traverse cross-aisle past rack_04 and through the 1.73 m choke between staged_cross_aisle_pallet (x<=2.40)
    # and aisle_spill_props (x>=4.130), exiting cleanly south at (3.265, -5.20).
    wh_start = (8.50, 6.10, math.pi)
    wh_wps = ((8.50, 6.10), (3.265, 6.10), (3.265, -5.20))
    wh_goal = (3.265, -5.20, -0.5 * math.pi)

    # Factory workcells common fixed layout:
    # Start in central aisle between guarded workcell_cnc_01 & workcell_cnc_03 (x=5.00, y=0.00 facing +X),
    # drive east into the 2.60 m cross-aisle (x=9.90), turn north around workcell_cnc_01 corner guarding post,
    # traverse north between workcell_cnc_01 (x<=8.60) & workcell_asm_02 (x>=11.20),
    # pass through the 1.90 m exit choke between material_pallet_north (x<=8.95) & staged_material_cart_01 (x>=10.85),
    # exiting cleanly at (9.90, 8.60).
    fac_start = (5.00, 0.00, 0.0)
    fac_wps = ((5.00, 0.00), (9.90, 0.00), (9.90, 8.60))
    fac_goal = (9.90, 8.60, 0.5 * math.pi)

    specs: list[RouteSpec] = []
    for sim_model in ("trolley_cart", "lifter_amr", "tb3_pi_omx"):
        specs.append(
            RouteSpec(
                route_id=f"warehouse_{sim_model}",
                world_name="loaded_aisle_warehouse",
                world_rel_path=wh_rel,
                sim_model=sim_model,
                start_w_pose_b=wh_start,
                waypoints_w_xy=wh_wps,
                goal_w_pose_b=wh_goal,
                description="Loaded aisle 02-03 -> rack-03 end turn -> cross-aisle exit past staged pallet & spill zone",
            )
        )
    for sim_model in ("trolley_cart", "lifter_amr", "tb3_pi_omx"):
        specs.append(
            RouteSpec(
                route_id=f"factory_{sim_model}",
                world_name="factory_workcells",
                world_rel_path=fac_rel,
                sim_model=sim_model,
                start_w_pose_b=fac_start,
                waypoints_w_xy=fac_wps,
                goal_w_pose_b=fac_goal,
                description="Guarded CNC/turn aisle -> corner turn into cross-aisle -> exit past staged material cart & pallet",
            )
        )
    return specs


# ---------------------------------------------------------------------------
# SDF Parsing, Collision-vs-Visual Audit & LiDAR Height Audit
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class StaticCollider2D:
    name: str
    model_name: str
    kind: str  # "box" or "cylinder"
    w_cx_m: float
    w_cy_m: float
    w_z_min_m: float
    w_z_max_m: float
    w_poly_verts_m: tuple[tuple[float, float], ...]  # 4 corners for box; empty for cylinder
    radius_m: float  # >0 for cylinder; 0 for box


def _parse_pose6(text: str | None) -> tuple[float, float, float, float, float, float]:
    vals = [float(v) for v in (text or "0 0 0 0 0 0").split()]
    if len(vals) != 6:
        raise ValueError(f"expected 6 pose numbers, got {vals}")
    return (vals[0], vals[1], vals[2], vals[3], vals[4], vals[5])


def _geom_world_aabb_and_2d(
    w_T_m: tuple[tuple[tuple[float, float, float], ...], tuple[float, float, float]],
    m_pose_g: tuple[float, float, float, float, float, float],
    geom_elem: ET.Element,
) -> tuple[tuple[float, float, float, float, float, float], str, float, float, tuple[tuple[float, float], ...], float] | None:
    m_R_g = _rpy_to_rot_3x3(m_pose_g[3], m_pose_g[4], m_pose_g[5])
    m_T_g = (m_R_g, (m_pose_g[0], m_pose_g[1], m_pose_g[2]))
    w_R_g, w_t_g = _compose_tf(w_T_m, m_T_g)
    w_cx, w_cy, w_cz = w_t_g

    box_size = geom_elem.find("./geometry/box/size")
    if box_size is not None and box_size.text:
        sx, sy, sz = (float(v) for v in box_size.text.split())
        hx = 0.5 * (abs(w_R_g[0][0]) * sx + abs(w_R_g[0][1]) * sy + abs(w_R_g[0][2]) * sz)
        hy = 0.5 * (abs(w_R_g[1][0]) * sx + abs(w_R_g[1][1]) * sy + abs(w_R_g[1][2]) * sz)
        hz = 0.5 * (abs(w_R_g[2][0]) * sx + abs(w_R_g[2][1]) * sy + abs(w_R_g[2][2]) * sz)
        w_aabb = (w_cx - hx, w_cx + hx, w_cy - hy, w_cy + hy, w_cz - hz, w_cz + hz)
        # Project all 8 corners and take 2D convex hull (exact for any yaw; conservative for tilted boxes).
        corners_2d: list[tuple[float, float]] = []
        for dx in (-0.5 * sx, 0.5 * sx):
            for dy in (-0.5 * sy, 0.5 * sy):
                for dz in (-0.5 * sz, 0.5 * sz):
                    w_off = _mul_rot_vec(w_R_g, (dx, dy, dz))
                    corners_2d.append((w_cx + w_off[0], w_cy + w_off[1]))
        w_hull = _convex_hull_2d(corners_2d)
        return (w_aabb, "box", w_cx, w_cy, w_hull, 0.0)

    cyl_elem = geom_elem.find("./geometry/cylinder")
    if cyl_elem is not None:
        r = float(cyl_elem.findtext("radius") or "0.0")
        length = float(cyl_elem.findtext("length") or "0.0")
        ax_x, ax_y, ax_z = w_R_g[0][2], w_R_g[1][2], w_R_g[2][2]
        hx = 0.5 * length * abs(ax_x) + r * math.sqrt(max(0.0, 1.0 - ax_x * ax_x))
        hy = 0.5 * length * abs(ax_y) + r * math.sqrt(max(0.0, 1.0 - ax_y * ax_y))
        hz = 0.5 * length * abs(ax_z) + r * math.sqrt(max(0.0, 1.0 - ax_z * ax_z))
        w_aabb = (w_cx - hx, w_cx + hx, w_cy - hy, w_cy + hy, w_cz - hz, w_cz + hz)
        return (w_aabb, "cylinder", w_cx, w_cy, (), max(hx, hy))

    return None


def _convex_hull_2d(pts: list[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
    uniq = sorted(set((round(p[0], 7), round(p[1], 7)) for p in pts))
    if len(uniq) <= 2:
        return tuple(uniq)

    def _cross(o: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[tuple[float, float]] = []
    for p in uniq:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 1e-12:
            lower.pop()
        lower.append(p)
    upper: list[tuple[float, float]] = []
    for p in reversed(uniq):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 1e-12:
            upper.pop()
        upper.append(p)
    return tuple(lower[:-1] + upper[:-1])


def parse_world_static_colliders_2d(sdf_path: Path) -> list[StaticCollider2D]:
    """Parse all static non-ground/non-ceiling colliders from an SDF into world-frame 2D shapes."""
    root = ET.parse(sdf_path).getroot()
    colliders: list[StaticCollider2D] = []
    for model in root.findall(".//world/model"):
        mname = model.attrib.get("name", "")
        if mname in ("ground_plane", "warehouse_ceiling", "warehouse_ceiling_blobs"):
            continue
        if (model.findtext("./static") or "").strip().lower() != "true":
            continue
        mp = _parse_pose6(model.findtext("./pose"))
        w_T_m = (_rpy_to_rot_3x3(mp[3], mp[4], mp[5]), (mp[0], mp[1], mp[2]))
        for link in model.findall("./link"):
            lp = _parse_pose6(link.findtext("./pose"))
            m_T_l = (_rpy_to_rot_3x3(lp[3], lp[4], lp[5]), (lp[0], lp[1], lp[2]))
            w_T_l = _compose_tf(w_T_m, m_T_l)
            for col in link.findall("./collision"):
                cname = f"{mname}/{col.attrib.get('name', '')}"
                gp = _parse_pose6(col.findtext("./pose"))
                parsed = _geom_world_aabb_and_2d(w_T_l, gp, col)
                if parsed is None:
                    continue
                w_aabb, kind, w_cx, w_cy, w_hull, rad = parsed
                colliders.append(
                    StaticCollider2D(
                        name=cname,
                        model_name=mname,
                        kind=kind,
                        w_cx_m=w_cx,
                        w_cy_m=w_cy,
                        w_z_min_m=w_aabb[4],
                        w_z_max_m=w_aabb[5],
                        w_poly_verts_m=w_hull,
                        radius_m=rad,
                    )
                )
    return colliders


def audit_world_visual_collision_and_lidar(
    sdf_path: Path,
    *,
    max_protrusion_tol_m: float = 0.001,
    robot_z_max_m: float = 0.760,
    lidar_heights_m: tuple[float, ...] = (0.120, 0.132, 0.135),
) -> dict[str, Any]:
    """Audit every static obstacle model for visual-vs-collision parity (<= 1 mm) and LiDAR plane visibility.

    For every static obstacle model (excluding ground, ceiling, ceiling blobs, and flat floor markings):
      1. Every visual geometry intersecting z in [0.005, robot_z_max_m] must be enclosed in XY by the
         union of that model's colliders within `max_protrusion_tol_m` (<= 1 mm).
      2. Every collider intersecting z in [0.005, robot_z_max_m] must also intersect EVERY robot LiDAR
         plane in `lidar_heights_m` (no invisible overhangs above LiDAR height, no low curbs below it).
    """
    root = ET.parse(sdf_path).getroot()
    skip_models = {
        "ground_plane",
        "warehouse_ceiling",
        "warehouse_ceiling_blobs",
        "warehouse_floor_markings",
        "factory_floor_markings",
    }

    max_protrusion_m = 0.0
    lidar_gaps: list[dict[str, Any]] = []
    failures: list[dict[str, Any]] = []
    model_rows: list[dict[str, Any]] = []

    for model in root.findall(".//world/model"):
        mname = model.attrib.get("name", "")
        if mname in skip_models:
            continue
        if (model.findtext("./static") or "").strip().lower() != "true":
            continue
        mp = _parse_pose6(model.findtext("./pose"))
        w_T_m = (_rpy_to_rot_3x3(mp[3], mp[4], mp[5]), (mp[0], mp[1], mp[2]))

        col_boxes: list[tuple[str, tuple[float, float, float, float, float, float]]] = []
        vis_low: list[tuple[str, tuple[float, float, float, float, float, float]]] = []
        for link in model.findall("./link"):
            lp = _parse_pose6(link.findtext("./pose"))
            w_T_l = _compose_tf(w_T_m, (_rpy_to_rot_3x3(lp[3], lp[4], lp[5]), (lp[0], lp[1], lp[2])))
            for col in link.findall("./collision"):
                gp = _parse_pose6(col.findtext("./pose"))
                parsed = _geom_world_aabb_and_2d(w_T_l, gp, col)
                if parsed is not None:
                    col_boxes.append((col.attrib.get("name", ""), parsed[0]))
            for vis in link.findall("./visual"):
                gp = _parse_pose6(vis.findtext("./pose"))
                parsed = _geom_world_aabb_and_2d(w_T_l, gp, vis)
                if parsed is not None:
                    w_aabb = parsed[0]
                    # Check visuals intersecting the robot height envelope (above floor paint 5 mm).
                    if w_aabb[5] > 0.005 and w_aabb[4] < robot_z_max_m:
                        vis_low.append((vis.attrib.get("name", ""), w_aabb))

        if not col_boxes and not vis_low:
            continue

        model_max_prot = 0.0
        worst_vis = ""
        for vname, va in vis_low:
            if not col_boxes:
                prot = max(va[1] - va[0], va[3] - va[2])
                model_max_prot = max(model_max_prot, prot)
                worst_vis = vname
                failures.append({"model": mname, "visual": vname, "reason": "no_collision_in_model", "protrusion_m": prot})
                continue
            # Check all 4 XY corners of visual AABB against union of model colliders (also check vertical overlap).
            vis_prot = 0.0
            for vx in (va[0], va[1]):
                for vy in (va[2], va[3]):
                    best_corner_dist = math.inf
                    for _cname, ca in col_boxes:
                        if ca[5] < 0.005 or ca[4] > robot_z_max_m:
                            continue
                        dx = max(ca[0] - vx, 0.0, vx - ca[1])
                        dy = max(ca[2] - vy, 0.0, vy - ca[3])
                        d = math.hypot(dx, dy)
                        if d < best_corner_dist:
                            best_corner_dist = d
                    vis_prot = max(vis_prot, best_corner_dist)
            if vis_prot > model_max_prot:
                model_max_prot = vis_prot
                worst_vis = vname
            if vis_prot > max_protrusion_tol_m + 1e-9:
                failures.append({
                    "model": mname,
                    "visual": vname,
                    "reason": "visual_protrudes_past_collision",
                    "protrusion_m": round(vis_prot, 6),
                })

        max_protrusion_m = max(max_protrusion_m, model_max_prot)

        # LiDAR visibility audit for every collider in the robot height envelope.
        model_lidar_ok = True
        for cname, ca in col_boxes:
            if ca[5] <= 0.005 or ca[4] >= robot_z_max_m:
                continue
            for lz in lidar_heights_m:
                if not (ca[4] <= lz <= ca[5]):
                    model_lidar_ok = False
                    gap = {
                        "model": mname,
                        "collision": cname,
                        "w_z_span_m": [round(ca[4], 4), round(ca[5], 4)],
                        "missed_lidar_z_m": lz,
                    }
                    lidar_gaps.append(gap)
                    failures.append({"reason": "lidar_plane_miss", **gap})

        model_rows.append({
            "model": mname,
            "collision_count": len(col_boxes),
            "low_visual_count": len(vis_low),
            "max_visual_protrusion_mm": round(model_max_prot * 1000.0, 3),
            "worst_visual": worst_vis,
            "all_lidar_planes_visible": model_lidar_ok,
        })

    return {
        "world_sdf": str(sdf_path),
        "ok": len(failures) == 0,
        "max_visual_protrusion_m": max_protrusion_m,
        "max_visual_protrusion_mm": round(max_protrusion_m * 1000.0, 3),
        "lidar_heights_checked_m": list(lidar_heights_m),
        "robot_z_envelope_max_m": robot_z_max_m,
        "lidar_visibility_gaps": lidar_gaps,
        "failures": failures,
        "models": model_rows,
    }


# ---------------------------------------------------------------------------
# Exact 2D Convex Polygon-to-Obstacle Surface Clearance
# ---------------------------------------------------------------------------

def _transform_b_poly_to_w(
    w_pose_b: tuple[float, float, float],
    b_poly_verts_m: tuple[tuple[float, float], ...],
) -> tuple[tuple[float, float], ...]:
    w_x_b, w_y_b, w_yaw_b = w_pose_b
    cy, sy = math.cos(w_yaw_b), math.sin(w_yaw_b)
    return tuple(
        (w_x_b + cy * b_vx - sy * b_vy, w_y_b + sy * b_vx + cy * b_vy)
        for b_vx, b_vy in b_poly_verts_m
    )


def _point_to_segment_dist_sq(
    p: tuple[float, float],
    a: tuple[float, float],
    b: tuple[float, float],
) -> float:
    abx, aby = b[0] - a[0], b[1] - a[1]
    denom = abx * abx + aby * aby
    if denom <= 1e-18:
        return (p[0] - a[0]) ** 2 + (p[1] - a[1]) ** 2
    t = max(0.0, min(1.0, ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / denom))
    qx, qy = a[0] + t * abx, a[1] + t * aby
    return (p[0] - qx) ** 2 + (p[1] - qy) ** 2


def _convex_poly_min_distance(
    poly_a: tuple[tuple[float, float], ...],
    poly_b: tuple[tuple[float, float], ...],
) -> float:
    """Exact signed minimum distance between two 2D convex polygons (negative when overlapping)."""
    # Separating Axis Theorem test for overlap (with penetration depth when overlapping).
    min_pen = math.inf
    separated = False
    for poly in (poly_a, poly_b):
        n = len(poly)
        for i in range(n):
            p0 = poly[i]
            p1 = poly[(i + 1) % n]
            ex, ey = p1[0] - p0[0], p1[1] - p0[1]
            elen = math.hypot(ex, ey)
            if elen <= 1e-12:
                continue
            nx, ny = -ey / elen, ex / elen
            proj_a = [v[0] * nx + v[1] * ny for v in poly_a]
            proj_b = [v[0] * nx + v[1] * ny for v in poly_b]
            overlap = min(max(proj_a), max(proj_b)) - max(min(proj_a), min(proj_b))
            if overlap <= 0.0:
                separated = True
                break
            if overlap < min_pen:
                min_pen = overlap
        if separated:
            break
    if not separated:
        return -min_pen

    best_sq = math.inf
    na, nb = len(poly_a), len(poly_b)
    for v in poly_a:
        for j in range(nb):
            d2 = _point_to_segment_dist_sq(v, poly_b[j], poly_b[(j + 1) % nb])
            if d2 < best_sq:
                best_sq = d2
    for v in poly_b:
        for i in range(na):
            d2 = _point_to_segment_dist_sq(v, poly_a[i], poly_a[(i + 1) % na])
            if d2 < best_sq:
                best_sq = d2
    return math.sqrt(best_sq)


def _point_in_convex_poly(pt: tuple[float, float], poly: tuple[tuple[float, float], ...]) -> bool:
    sign = 0
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        cross = (b[0] - a[0]) * (pt[1] - a[1]) - (b[1] - a[1]) * (pt[0] - a[0])
        if abs(cross) <= 1e-12:
            continue
        s = 1 if cross > 0 else -1
        if sign == 0:
            sign = s
        elif sign != s:
            return False
    return True


def _poly_to_circle_distance(
    poly: tuple[tuple[float, float], ...],
    w_center: tuple[float, float],
    radius_m: float,
) -> float:
    best_sq = math.inf
    n = len(poly)
    for i in range(n):
        d2 = _point_to_segment_dist_sq(w_center, poly[i], poly[(i + 1) % n])
        if d2 < best_sq:
            best_sq = d2
    dist_edge = math.sqrt(best_sq)
    if _point_in_convex_poly(w_center, poly):
        return -(dist_edge + radius_m)
    return dist_edge - radius_m


def robot_surface_clearance_m(
    w_pose_b: tuple[float, float, float],
    b_poly_verts_m: tuple[tuple[float, float], ...],
    colliders: list[StaticCollider2D],
) -> tuple[float, str]:
    """Return exact minimum 2D surface clearance [m] from robot collision polygon to all static colliders."""
    w_poly_verts = _transform_b_poly_to_w(w_pose_b, b_poly_verts_m)
    best_dist = math.inf
    nearest_name = ""
    for col in colliders:
        if col.kind == "box" and len(col.w_poly_verts_m) >= 3:
            d = _convex_poly_min_distance(w_poly_verts, col.w_poly_verts_m)
        else:
            d = _poly_to_circle_distance(w_poly_verts, (col.w_cx_m, col.w_cy_m), col.radius_m)
        if d < best_dist:
            best_dist = d
            nearest_name = col.name
    return best_dist, nearest_name


def evaluate_pose_sequence_clearance(
    w_poses_b: list[tuple[float, float, float]],
    robot_spec: RobotSpec,
    colliders: list[StaticCollider2D],
) -> dict[str, Any]:
    """Compute exact min surface clearance and intersample sweep error bound over a pose sequence."""
    min_clr = math.inf
    min_obs = ""
    min_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
    max_step_bound = 0.0
    b_r_enclosing = robot_spec.b_enclosing_radius_m

    for idx, w_pose_b in enumerate(w_poses_b):
        clr, obs = robot_surface_clearance_m(w_pose_b, robot_spec.b_poly_verts_m, colliders)
        if clr < min_clr:
            min_clr = clr
            min_obs = obs
            min_pose = w_pose_b
        if idx > 0:
            prev = w_poses_b[idx - 1]
            ds = math.hypot(w_pose_b[0] - prev[0], w_pose_b[1] - prev[1])
            dtheta = abs(_wrap_angle_rad(w_pose_b[2] - prev[2]))
            bound = 0.5 * ds + 0.5 * b_r_enclosing * dtheta
            if bound > max_step_bound:
                max_step_bound = bound

    return {
        "samples": len(w_poses_b),
        "min_surface_clearance_m": min_clr,
        "intersample_bound_m": max_step_bound,
        "conservative_clearance_m": min_clr - max_step_bound,
        "nearest_obstacle": min_obs,
        "worst_w_pose_b": [round(min_pose[0], 4), round(min_pose[1], 4), round(min_pose[2], 4)],
    }


def _percentile(sorted_vals: list[float], pct: float) -> float:
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    rank = (pct / 100.0) * (len(sorted_vals) - 1)
    lo = int(math.floor(rank))
    hi = min(len(sorted_vals) - 1, lo + 1)
    frac = rank - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def _project_w_xy_onto_centerline(
    w_xy_b: tuple[float, float],
    waypoints_w_xy: tuple[tuple[float, float], ...],
) -> tuple[float, float, float]:
    """Project world point w_xy_b onto centerline polyline -> (s_progress_m, cte_signed_m, cte_abs_m)."""
    best_d2 = math.inf
    best_s = 0.0
    best_signed = 0.0
    s_accum = 0.0
    for idx in range(len(waypoints_w_xy) - 1):
        a = waypoints_w_xy[idx]
        b = waypoints_w_xy[idx + 1]
        abx, aby = b[0] - a[0], b[1] - a[1]
        seg_len = math.hypot(abx, aby)
        if seg_len <= 1e-12:
            continue
        t = max(0.0, min(1.0, ((w_xy_b[0] - a[0]) * abx + (w_xy_b[1] - a[1]) * aby) / (seg_len * seg_len)))
        qx, qy = a[0] + t * abx, a[1] + t * aby
        rx, ry = w_xy_b[0] - qx, w_xy_b[1] - qy
        d2 = rx * rx + ry * ry
        if d2 < best_d2:
            best_d2 = d2
            best_s = s_accum + t * seg_len
            # Left-hand unit normal n_hat = (-t_y, t_x)
            nx, ny = -aby / seg_len, abx / seg_len
            best_signed = rx * nx + ry * ny
        s_accum += seg_len
    return best_s, best_signed, math.sqrt(best_d2)


def compute_lateral_deviation_metrics(
    w_poses_b: list[tuple[float, float, float]],
    waypoints_w_xy: tuple[tuple[float, float], ...],
) -> dict[str, Any]:
    """Compute cross-track lateral deviation statistics (max, p95, std) relative to the reference centerline."""
    if not w_poses_b:
        return {
            "samples": 0,
            "cte_max_m": 0.0,
            "cte_p95_m": 0.0,
            "cte_mean_abs_m": 0.0,
            "cte_signed_std_m": 0.0,
            "cte_abs_std_m": 0.0,
            "profile_s_signed": [],
        }
    profile_s_signed: list[tuple[float, float]] = []
    abs_errs: list[float] = []
    signed_errs: list[float] = []
    for w_x_b, w_y_b, _ in w_poses_b:
        s_m, cte_signed_m, cte_abs_m = _project_w_xy_onto_centerline((w_x_b, w_y_b), waypoints_w_xy)
        profile_s_signed.append((s_m, cte_signed_m))
        abs_errs.append(cte_abs_m)
        signed_errs.append(cte_signed_m)

    n = float(len(abs_errs))
    mean_abs = sum(abs_errs) / n
    mean_signed = sum(signed_errs) / n
    std_signed = math.sqrt(sum((e - mean_signed) ** 2 for e in signed_errs) / n)
    std_abs = math.sqrt(sum((e - mean_abs) ** 2 for e in abs_errs) / n)
    abs_sorted = sorted(abs_errs)
    return {
        "samples": len(abs_errs),
        "cte_max_m": round(abs_sorted[-1], 5),
        "cte_p95_m": round(_percentile(abs_sorted, 95.0), 5),
        "cte_mean_abs_m": round(mean_abs, 5),
        "cte_signed_std_m": round(std_signed, 5),
        "cte_abs_std_m": round(std_abs, 5),
        "profile_s_signed": profile_s_signed,
    }


def compute_repeated_seed_lateral_spread(
    profile_a: list[tuple[float, float]],
    profile_b: list[tuple[float, float]],
    *,
    station_step_m: float = 0.05,
) -> dict[str, Any]:
    """Compare signed lateral deviation across two repeated runs aligned on common arc-length stations."""
    if not profile_a or not profile_b:
        return {
            "matched_stations": 0,
            "lateral_spread_max_m": 0.0,
            "lateral_spread_p95_m": 0.0,
            "lateral_spread_rms_m": 0.0,
            "lateral_spread_mean_m": 0.0,
        }

    def _bin_by_station(prof: list[tuple[float, float]]) -> dict[int, float]:
        buckets: dict[int, list[float]] = {}
        for s_m, e_m in prof:
            idx = int(round(s_m / station_step_m))
            buckets.setdefault(idx, []).append(e_m)
        return {k: sum(vs) / float(len(vs)) for k, vs in buckets.items()}

    bins_a = _bin_by_station(profile_a)
    bins_b = _bin_by_station(profile_b)
    common = sorted(set(bins_a).intersection(bins_b))
    if not common:
        return {
            "matched_stations": 0,
            "lateral_spread_max_m": 0.0,
            "lateral_spread_p95_m": 0.0,
            "lateral_spread_rms_m": 0.0,
            "lateral_spread_mean_m": 0.0,
        }
    diffs = sorted(abs(bins_a[k] - bins_b[k]) for k in common)
    n = float(len(diffs))
    rms = math.sqrt(sum(d * d for d in diffs) / n)
    return {
        "matched_stations": len(common),
        "station_step_m": station_step_m,
        "lateral_spread_max_m": round(diffs[-1], 5),
        "lateral_spread_p95_m": round(_percentile(diffs, 95.0), 5),
        "lateral_spread_rms_m": round(rms, 5),
        "lateral_spread_mean_m": round(sum(diffs) / n, 5),
    }


def verify_route_kinematic(
    spec: RouteSpec,
    *,
    repo_root: Path = REPO_ROOT,
    ds_m: float = 0.02,
    dtheta_rad: float = 0.02,
    min_clearance_req_m: float = 0.050,
) -> dict[str, Any]:
    """Independent continuous kinematic swept-polygon proof for a route (zero teleport, explicit bound)."""
    sdf_path = repo_root / spec.world_rel_path
    colliders = parse_world_static_colliders_2d(sdf_path)
    robot_spec = ROBOT_SPECS[spec.sim_model]

    w_poses_b: list[tuple[float, float, float]] = [spec.start_w_pose_b]
    cur_x, cur_y, cur_yaw = spec.start_w_pose_b

    for idx in range(1, len(spec.waypoints_w_xy)):
        tx, ty = spec.waypoints_w_xy[idx]
        seg_dx, seg_dy = tx - cur_x, ty - cur_y
        seg_len = math.hypot(seg_dx, seg_dy)
        if seg_len < 1e-9:
            continue
        seg_yaw = math.atan2(seg_dy, seg_dx)
        # Rotate in place to align with segment heading.
        dyaw = _wrap_angle_rad(seg_yaw - cur_yaw)
        n_rot = max(1, int(math.ceil(abs(dyaw) / dtheta_rad)))
        for k in range(1, n_rot + 1):
            w_poses_b.append((cur_x, cur_y, _wrap_angle_rad(cur_yaw + dyaw * (k / float(n_rot)))))
        cur_yaw = seg_yaw
        # Translate along segment.
        n_tr = max(1, int(math.ceil(seg_len / ds_m)))
        for k in range(1, n_tr + 1):
            frac = k / float(n_tr)
            w_poses_b.append((cur_x + seg_dx * frac, cur_y + seg_dy * frac, cur_yaw))
        cur_x, cur_y = tx, ty

    # Final heading alignment to goal_w_pose_b.
    dyaw_g = _wrap_angle_rad(spec.goal_w_pose_b[2] - cur_yaw)
    n_rot_g = max(1, int(math.ceil(abs(dyaw_g) / dtheta_rad)))
    for k in range(1, n_rot_g + 1):
        w_poses_b.append((cur_x, cur_y, _wrap_angle_rad(cur_yaw + dyaw_g * (k / float(n_rot_g)))))

    stats = evaluate_pose_sequence_clearance(w_poses_b, robot_spec, colliders)
    goal_pos_err = math.hypot(w_poses_b[-1][0] - spec.goal_w_pose_b[0], w_poses_b[-1][1] - spec.goal_w_pose_b[1])
    ok = (stats["conservative_clearance_m"] >= min_clearance_req_m) and (goal_pos_err <= 1e-4)
    return {
        "route_id": spec.route_id,
        "world_name": spec.world_name,
        "sim_model": spec.sim_model,
        "ok": ok,
        "goal_pos_err_m": goal_pos_err,
        **stats,
    }


# ---------------------------------------------------------------------------
# Live Physically Driven Gazebo Traversal + Authoritative Contact Control
# ---------------------------------------------------------------------------

def _file_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class OwnedSimSession:
    """Launch run_gazebo_sim.sh with owned container ID cleanup (zero wildcards)."""

    def __init__(
        self,
        *,
        image: str,
        gpu: str,
        slot: int,
        run_id: str,
        sim_model: str,
        world_sdf: Path,
        spawn_w_pose_b: tuple[float, float, float],
        seed: int = 42,
        extra_sim_flags: tuple[str, ...] = (),
        extra_launch_args: tuple[str, ...] = (),
        timeout_s: float = 45.0,
    ) -> None:
        self.image = image
        self.gpu = gpu
        self.slot = slot
        self.run_id = run_id
        self.sim_model = sim_model
        self.world_sdf = world_sdf
        self.spawn_w_pose_b = spawn_w_pose_b
        self.seed = int(seed)
        self.extra_sim_flags = extra_sim_flags
        self.extra_launch_args = extra_launch_args
        self.timeout_s = timeout_s
        self.proc: subprocess.Popen[str] | None = None
        self.container_id: str = ""
        self.ready_file: Path | None = None
        self.meta_file: Path | None = None
        self.log_file: Path | None = None

    def __enter__(self) -> "OwnedSimSession":
        tmp_dir = Path(f"/tmp/gz_w5_run_{self.run_id}_{os.getpid()}")
        tmp_dir.mkdir(parents=True, exist_ok=True)
        self.ready_file = tmp_dir / "sim.ready"
        self.meta_file = tmp_dir / "sim.meta"
        self.log_file = tmp_dir / "sim.log"

        cmd = [
            "bash",
            str(RUN_SIM_SH),
            "--headless",
            "--gpu", self.gpu,
            "--image", self.image,
            "--local-assets",
            "--slot", str(self.slot),
            "--run-id", self.run_id,
            "--expose-ground-truth",
            "--robot", self.sim_model,
            "--world", str(self.world_sdf),
            "--seed", str(self.seed),
            "--timeout-s", str(int(self.timeout_s)),
            "--ready-file", str(self.ready_file),
            "--run-meta-file", str(self.meta_file),
            "--container-log", str(tmp_dir / "container.log"),
            *self.extra_sim_flags,
            "--",
            f"spawn_x:={self.spawn_w_pose_b[0]:.4f}",
            f"spawn_y:={self.spawn_w_pose_b[1]:.4f}",
            "spawn_z:=0.02",
            f"spawn_yaw:={self.spawn_w_pose_b[2]:.6f}",
            *self.extra_launch_args,
        ]
        log_fh = self.log_file.open("w", encoding="utf-8")
        self.proc = subprocess.Popen(
            cmd,
            stdout=log_fh,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        log_fh.close()

        deadline = time.monotonic() + self.timeout_s + 15.0
        while time.monotonic() < deadline:
            if self.meta_file.is_file() and not self.container_id:
                for line in self.meta_file.read_text(encoding="utf-8", errors="replace").splitlines():
                    if line.startswith("container_id="):
                        self.container_id = line.split("=", 1)[1].strip()
            if self.ready_file.is_file():
                return self
            if self.proc.poll() is not None:
                tail = self.log_file.read_text(encoding="utf-8", errors="replace")[-2000:]
                raise RuntimeError(f"run_gazebo_sim.sh exited early rc={self.proc.returncode}:\n{tail}")
            time.sleep(0.15)
        tail = self.log_file.read_text(encoding="utf-8", errors="replace")[-2000:]
        raise TimeoutError(f"Gazebo did not become READY in {self.timeout_s}s:\n{tail}")

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        if self.meta_file and self.meta_file.is_file() and not self.container_id:
            for line in self.meta_file.read_text(encoding="utf-8", errors="replace").splitlines():
                if line.startswith("container_id="):
                    self.container_id = line.split("=", 1)[1].strip()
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
        if self.container_id and re.fullmatch(r"[0-9a-f]{12,64}", self.container_id):
            subprocess.run(["docker", "rm", "-f", self.container_id], capture_output=True, check=False)
        if self.ready_file and self.ready_file.parent.is_dir():
            import shutil
            shutil.rmtree(self.ready_file.parent, ignore_errors=True)


def _drive_physically_in_gazebo(
    *,
    spec: RouteSpec,
    robot_spec: RobotSpec,
    colliders: list[StaticCollider2D],
    slot: int,
    out_dir: Path,
    max_sim_duration_s: float = 160.0,
    goal_tol_m: float = 0.12,
) -> dict[str, Any]:
    """Closed-loop physical differential-drive traversal via GZS1 WHEEL_CMD + GZ_GROUND_TRUTH."""
    if zmq is None:
        raise RuntimeError("pyzmq is required for live Gazebo physical driving")

    out_dir.mkdir(parents=True, exist_ok=True)
    cmd_port = 26551 + slot * 100
    gt_port = 26595 + slot * 100

    ctx = zmq.Context()
    cmd_sock = ctx.socket(zmq.PUSH)
    cmd_sock.setsockopt(zmq.LINGER, 0)
    cmd_sock.connect(f"tcp://127.0.0.1:{cmd_port}")

    gt_sock = ctx.socket(zmq.SUB)
    gt_sock.setsockopt(zmq.LINGER, 0)
    gt_sock.setsockopt(zmq.SUBSCRIBE, b"")
    gt_sock.setsockopt(zmq.RCVTIMEO, 200)
    gt_sock.connect(f"tcp://127.0.0.1:{gt_port}")

    raw_gt_lines: list[str] = []
    pose_records: list[dict[str, Any]] = []
    w_poses_b: list[tuple[float, float, float]] = []
    seq = 1

    def _send_vw(v_mps: float, w_rad_s: float, enable: bool = True) -> None:
        nonlocal seq
        v_clamped = max(-robot_spec.max_v_mps, min(robot_spec.max_v_mps, v_mps))
        w_clamped = max(-robot_spec.max_w_rad_s, min(robot_spec.max_w_rad_s, w_rad_s))
        left_rad_s = (v_clamped - 0.5 * robot_spec.wheel_base_m * w_clamped) / robot_spec.wheel_radius_m
        right_rad_s = (v_clamped + 0.5 * robot_spec.wheel_base_m * w_clamped) / robot_spec.wheel_radius_m
        peak_rad_s = max(abs(left_rad_s), abs(right_rad_s))
        wheel_cap = robot_spec.max_wheel_speed_rad_s * 0.98
        if peak_rad_s > wheel_cap and peak_rad_s > 1e-9:
            scale = wheel_cap / peak_rad_s
            left_rad_s *= scale
            right_rad_s *= scale
        frame = gzs1_wire.encode_wheel_cmd(
            seq,
            enable,
            left_rad_s,
            right_rad_s,
            watchdog_ms=400,
            accel=robot_spec.wheel_accel_rad_s2,
            decel=robot_spec.wheel_decel_rad_s2,
        )
        seq += 1
        cmd_sock.send(frame)

    def _drain_gt() -> dict[str, Any] | None:
        latest: dict[str, Any] | None = None
        while True:
            try:
                raw = gt_sock.recv(flags=zmq.NOBLOCK).decode("utf-8", errors="ignore")
            except zmq.Again:
                break
            raw_gt_lines.append(raw)
            try:
                obj = json.loads(raw)
            except json.JSONDecodeError:
                continue
            if not isinstance(obj, dict) or "x" not in obj or "y" not in obj:
                continue
            sim_ns = int(obj.get("sim_time_ns", obj.get("sim_ns", 0)))
            w_pose_b = (float(obj["x"]), float(obj["y"]), float(obj.get("yaw", 0.0)))
            w_poses_b.append(w_pose_b)
            pose_records.append({
                "sim_time_ns": sim_ns,
                "wall_s": time.monotonic(),
                "w_x_b": w_pose_b[0],
                "w_y_b": w_pose_b[1],
                "w_yaw_b": w_pose_b[2],
            })
            latest = obj
        return latest

    try:
        # Wait for first valid ground truth frame.
        first_obj: dict[str, Any] | None = None
        wait_deadline = time.monotonic() + 25.0
        while time.monotonic() < wait_deadline:
            _send_vw(0.0, 0.0, enable=True)
            try:
                raw = gt_sock.recv().decode("utf-8", errors="ignore")
            except zmq.Again:
                continue
            raw_gt_lines.append(raw)
            try:
                obj = json.loads(raw)
            except json.JSONDecodeError:
                continue
            if isinstance(obj, dict) and "x" in obj and "y" in obj:
                sim_ns = int(obj.get("sim_time_ns", obj.get("sim_ns", 0)))
                w_pose_b = (float(obj["x"]), float(obj["y"]), float(obj.get("yaw", 0.0)))
                w_poses_b.append(w_pose_b)
                pose_records.append({
                    "sim_time_ns": sim_ns,
                    "wall_s": time.monotonic(),
                    "w_x_b": w_pose_b[0],
                    "w_y_b": w_pose_b[1],
                    "w_yaw_b": w_pose_b[2],
                })
                first_obj = obj
                break
        if first_obj is None:
            raise TimeoutError(f"no GZ_GROUND_TRUTH received on port {gt_port}")

        t0_wall = pose_records[0]["wall_s"]
        t0_sim_ns = pose_records[0]["sim_time_ns"]
        cur_obj = first_obj
        wp_idx = 1
        reached = False
        last_progress_wall = time.monotonic()

        while True:
            latest = _drain_gt()
            if latest is not None:
                cur_obj = latest
                last_progress_wall = time.monotonic()
            elif time.monotonic() - last_progress_wall > 5.0:
                raise TimeoutError("GZ_GROUND_TRUTH stalled for > 5.0 s")

            cur_sim_s = (int(cur_obj.get("sim_time_ns", cur_obj.get("sim_ns", 0))) - t0_sim_ns) * 1e-9
            if cur_sim_s > max_sim_duration_s:
                break

            w_x_b = float(cur_obj["x"])
            w_y_b = float(cur_obj["y"])
            w_yaw_b = float(cur_obj.get("yaw", 0.0))

            if wp_idx >= len(spec.waypoints_w_xy):
                # Align to goal yaw then stop.
                yaw_err = _wrap_angle_rad(spec.goal_w_pose_b[2] - w_yaw_b)
                if abs(yaw_err) <= 0.12:
                    reached = True
                    break
                w_cmd = max(-robot_spec.cruise_w_rad_s, min(robot_spec.cruise_w_rad_s, 1.8 * yaw_err))
                _send_vw(0.0, w_cmd, enable=True)
                time.sleep(0.04)
                continue

            tx, ty = spec.waypoints_w_xy[wp_idx]
            dx, dy = tx - w_x_b, ty - w_y_b
            dist = math.hypot(dx, dy)
            tol = goal_tol_m if wp_idx == len(spec.waypoints_w_xy) - 1 else 0.10
            if dist <= tol:
                wp_idx += 1
                _send_vw(0.0, 0.0, enable=True)
                time.sleep(0.04)
                continue

            desired_yaw = math.atan2(dy, dx)
            yaw_err = _wrap_angle_rad(desired_yaw - w_yaw_b)

            if abs(yaw_err) > 0.25:
                # Clean rotate-in-place before driving forward to keep turns tight around rack/workcell corners.
                v_cmd = 0.0
                w_cmd = max(-robot_spec.cruise_w_rad_s, min(robot_spec.cruise_w_rad_s, 2.0 * yaw_err))
                if abs(w_cmd) < 0.15:
                    w_cmd = math.copysign(0.15, yaw_err)
            else:
                v_scale = max(0.25, min(1.0, dist / 0.60)) * max(0.4, math.cos(yaw_err))
                v_cmd = robot_spec.cruise_v_mps * v_scale
                w_cmd = max(-robot_spec.cruise_w_rad_s, min(robot_spec.cruise_w_rad_s, 2.2 * yaw_err))

            _send_vw(v_cmd, w_cmd, enable=True)
            time.sleep(0.04)

        # Clean stop dwell (0.5 s) so brake completion is captured.
        stop_end = time.monotonic() + 0.5
        while time.monotonic() < stop_end:
            _send_vw(0.0, 0.0, enable=True)
            _drain_gt()
            time.sleep(0.04)
        _send_vw(0.0, 0.0, enable=False)

    finally:
        cmd_sock.close()
        gt_sock.close()
        ctx.term()

    # Save true_poses.jsonl and authoritative filtered contacts.jsonl.
    poses_path = out_dir / "true_poses.jsonl"
    poses_path.write_text("".join(json.dumps(r) + "\n" for r in pose_records), encoding="utf-8")
    contacts_jsonl = out_dir / "contacts.jsonl"
    contacts_summary_path = out_dir / "contacts_summary.json"
    contacts_summary = record_contacts.record_contacts_from_lines(
        raw_gt_lines,
        contacts_jsonl,
        summary_path=contacts_summary_path,
        robot_prefix=robot_spec.sim_model,
        stream_name=record_contacts.GROUND_TRUTH_CONTACT_STREAM,
    )

    clr_stats = evaluate_pose_sequence_clearance(w_poses_b, robot_spec, colliders)
    d_sim_s = (pose_records[-1]["sim_time_ns"] - pose_records[0]["sim_time_ns"]) * 1e-9
    d_wall_s = max(1e-6, pose_records[-1]["wall_s"] - pose_records[0]["wall_s"])
    rtf = d_sim_s / d_wall_s
    final_pose = w_poses_b[-1]
    goal_pos_err_m = math.hypot(final_pose[0] - spec.goal_w_pose_b[0], final_pose[1] - spec.goal_w_pose_b[1])
    goal_yaw_err_rad = abs(_wrap_angle_rad(final_pose[2] - spec.goal_w_pose_b[2]))

    ok = (
        reached
        and goal_pos_err_m <= 0.20
        and clr_stats["conservative_clearance_m"] >= 0.050
        and contacts_summary["contacts_available"] is True
        and contacts_summary["filtered_contact_events"] == 0
        and rtf >= 0.95
    )

    summary = {
        "route_id": spec.route_id,
        "world_name": spec.world_name,
        "sim_model": spec.sim_model,
        "display_name": robot_spec.display_name,
        "ok": ok,
        "reached_goal": reached,
        "goal_pos_err_m": round(goal_pos_err_m, 4),
        "goal_yaw_err_rad": round(goal_yaw_err_rad, 4),
        "sim_duration_s": round(d_sim_s, 3),
        "wall_duration_s": round(d_wall_s, 3),
        "rtf": round(rtf, 4),
        "min_surface_clearance_m": round(clr_stats["min_surface_clearance_m"], 4),
        "intersample_bound_m": round(clr_stats["intersample_bound_m"], 4),
        "conservative_clearance_m": round(clr_stats["conservative_clearance_m"], 4),
        "nearest_obstacle": clr_stats["nearest_obstacle"],
        "worst_w_pose_b": clr_stats["worst_w_pose_b"],
        "pose_samples": clr_stats["samples"],
        "contacts_available": contacts_summary["contacts_available"],
        "non_ground_contact_events": contacts_summary["filtered_contact_events"],
        "contact_pairs": contacts_summary["unique_pairs"],
        "evidence_dir": str(out_dir),
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def _run_drive_client(
    *,
    image: str,
    spec: RouteSpec,
    robot_spec: RobotSpec,
    colliders: list[StaticCollider2D],
    slot: int,
    out_dir: Path,
    seed: int,
    repo_root: Path = REPO_ROOT,
) -> dict[str, Any]:
    """Run physical ZMQ drive loop locally when pyzmq is present, else inside a short-lived --network=host helper."""
    if zmq is not None:
        return _drive_physically_in_gazebo(
            spec=spec,
            robot_spec=robot_spec,
            colliders=colliders,
            slot=slot,
            out_dir=out_dir,
        )
    out_dir.mkdir(parents=True, exist_ok=True)
    helper_name = f"w5_zmq_drive_{spec.route_id}_s{slot}_{os.getpid()}"
    cmd = [
        "docker", "run", "--rm", "--name", helper_name,
        "--network=host",
        "--user", f"{os.getuid()}:{os.getgid()}",
        "-v", f"{repo_root}:{repo_root}:ro",
        "-v", f"{out_dir}:{out_dir}",
        "--entrypoint", "python3",
        image,
        "-B", str(Path(__file__).resolve()),
        "--mode", "_zmq-drive",
        "--routes", spec.route_id,
        "--slot", str(slot),
        "--seed", str(seed),
        "--out-dir", str(out_dir),
    ]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, check=False, timeout=220)
    finally:
        subprocess.run(["docker", "rm", "-f", helper_name], capture_output=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"ZMQ drive helper failed rc={proc.returncode}:\n{proc.stdout}\n{proc.stderr}")
    return json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))


def _run_positive_contact_client(
    *,
    image: str,
    slot: int,
    out_dir: Path,
    repo_root: Path = REPO_ROOT,
) -> dict[str, Any]:
    """Run positive contact ZMQ probe locally or via short-lived --network=host helper."""
    if zmq is not None:
        return _positive_contact_zmq_loop(slot=slot, out_dir=out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    helper_name = f"w5_zmq_pos_s{slot}_{os.getpid()}"
    cmd = [
        "docker", "run", "--rm", "--name", helper_name,
        "--network=host",
        "--user", f"{os.getuid()}:{os.getgid()}",
        "-v", f"{repo_root}:{repo_root}:ro",
        "-v", f"{out_dir}:{out_dir}",
        "--entrypoint", "python3",
        image,
        "-B", str(Path(__file__).resolve()),
        "--mode", "_zmq-pos-contact",
        "--slot", str(slot),
        "--out-dir", str(out_dir),
    ]
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, check=False, timeout=45)
    finally:
        subprocess.run(["docker", "rm", "-f", helper_name], capture_output=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"ZMQ positive contact helper failed rc={proc.returncode}:\n{proc.stdout}\n{proc.stderr}")
    return json.loads((out_dir / "positive_contact_control.json").read_text(encoding="utf-8"))


def _positive_contact_zmq_loop(*, slot: int, out_dir: Path) -> dict[str, Any]:
    if zmq is None:
        raise RuntimeError("pyzmq is required for positive contact control")
    out_dir.mkdir(parents=True, exist_ok=True)
    robot_spec = ROBOT_SPECS["trolley_cart"]
    spawn_w_pose_b = (0.20, -3.20, 0.0)
    raw_gt_lines: list[str] = []
    ctx = zmq.Context()
    cmd_sock = ctx.socket(zmq.PUSH)
    cmd_sock.setsockopt(zmq.LINGER, 0)
    cmd_sock.connect(f"tcp://127.0.0.1:{26551 + slot * 100}")
    gt_sock = ctx.socket(zmq.SUB)
    gt_sock.setsockopt(zmq.LINGER, 0)
    gt_sock.setsockopt(zmq.SUBSCRIBE, b"")
    gt_sock.setsockopt(zmq.RCVTIMEO, 200)
    gt_sock.connect(f"tcp://127.0.0.1:{26595 + slot * 100}")
    try:
        seq = 1
        deadline = time.monotonic() + 12.0
        hit_seen = False
        while time.monotonic() < deadline:
            w_rad = 0.35 / robot_spec.wheel_radius_m
            cmd_sock.send(gzs1_wire.encode_wheel_cmd(seq, True, w_rad, w_rad, watchdog_ms=400, accel=20.0, decel=20.0))
            seq += 1
            while True:
                try:
                    raw = gt_sock.recv(flags=zmq.NOBLOCK).decode("utf-8", errors="ignore")
                except zmq.Again:
                    break
                raw_gt_lines.append(raw)
                env = record_contacts.parse_contact_message(raw)
                if env:
                    for entry in env["contacts"]:
                        keep, _ = record_contacts.filter_contact_entry(entry, robot_prefix="trolley_cart")
                        if keep:
                            hit_seen = True
            if hit_seen:
                break
            time.sleep(0.05)
        cmd_sock.send(gzs1_wire.encode_wheel_cmd(seq, False, 0.0, 0.0, watchdog_ms=400))
    finally:
        cmd_sock.close()
        gt_sock.close()
        ctx.term()

    summary = record_contacts.record_contacts_from_lines(
        raw_gt_lines,
        out_dir / "positive_contact_contacts.jsonl",
        summary_path=out_dir / "positive_contact_summary.json",
        robot_prefix="trolley_cart",
        stream_name=record_contacts.GROUND_TRUTH_CONTACT_STREAM,
    )
    result = {
        "ok": bool(summary["contacts_available"] and summary["filtered_contact_events"] >= 1),
        "world_name": "loaded_aisle_warehouse",
        "sim_model": "trolley_cart",
        "spawn_w_pose_b": list(spawn_w_pose_b),
        "contacts_available": summary["contacts_available"],
        "non_ground_contact_events": summary["filtered_contact_events"],
        "contact_pairs": summary["unique_pairs"],
    }
    (out_dir / "positive_contact_control.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def run_positive_contact_control(
    *,
    image: str,
    gpu: str,
    slot: int,
    out_dir: Path,
    repo_root: Path = REPO_ROOT,
) -> dict[str, Any]:
    """Intentional obstacle touch proving GZ_GROUND_TRUTH / /gazebo_sim/contacts detects non-ground contact."""
    out_dir.mkdir(parents=True, exist_ok=True)
    world_sdf = repo_root / "worlds" / "warehouse" / "loaded_aisle_warehouse.sdf"
    spawn_w_pose_b = (0.20, -3.20, 0.0)
    run_id = f"w5_pos_contact_s{slot}_{os.getpid()}"

    with OwnedSimSession(
        image=image,
        gpu=gpu,
        slot=slot,
        run_id=run_id,
        sim_model="trolley_cart",
        world_sdf=world_sdf,
        spawn_w_pose_b=spawn_w_pose_b,
        seed=42,
    ):
        return _run_positive_contact_client(
            image=image,
            slot=slot,
            out_dir=out_dir,
            repo_root=repo_root,
        )


# ---------------------------------------------------------------------------
# CLI Entry Point
# ---------------------------------------------------------------------------

def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--mode",
        choices=("audit", "kinematic", "live", "positive-contact", "_zmq-drive", "_zmq-pos-contact"),
        default="audit",
    )
    parser.add_argument("--routes", default="all", help="Comma-separated route_ids or 'all'")
    parser.add_argument("--image", default="rovifylab/gazebo_sim:latest")
    parser.add_argument("--gpu", default="auto")
    parser.add_argument("--slot", type=int, default=1)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out-dir", type=Path, default=Path("/tmp/warehouse_factory_sim_out"))
    args = parser.parse_args(argv)

    if args.mode == "_zmq-pos-contact":
        res = _positive_contact_zmq_loop(slot=args.slot, out_dir=args.out_dir)
        print(json.dumps(res, indent=2))
        return 0 if res["ok"] else 1

    all_specs = default_route_specs(REPO_ROOT)
    if args.routes != "all":
        wanted = {tok.strip() for tok in args.routes.split(",") if tok.strip()}
        specs = [s for s in all_specs if s.route_id in wanted]
        if not specs:
            print(f"[verify_warehouse_factory_routes] REFUSED: no routes match {args.routes!r}", file=sys.stderr)
            return 2
    else:
        specs = all_specs

    if args.mode == "_zmq-drive":
        spec = specs[0]
        sdf_path = REPO_ROOT / spec.world_rel_path
        robot_spec = ROBOT_SPECS[spec.sim_model]
        colliders = parse_world_static_colliders_2d(sdf_path)
        res = _drive_physically_in_gazebo(
            spec=spec,
            robot_spec=robot_spec,
            colliders=colliders,
            slot=args.slot,
            out_dir=args.out_dir,
        )
        res["seed"] = args.seed
        (args.out_dir / "summary.json").write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(res, indent=2))
        return 0 if res["ok"] else 1

    if args.mode == "audit":
        audits = {}
        ok_all = True
        for wname, rel in (
            ("loaded_aisle_warehouse", "worlds/warehouse/loaded_aisle_warehouse.sdf"),
            ("factory_workcells", "worlds/factory/factory_workcells.sdf"),
        ):
            res = audit_world_visual_collision_and_lidar(REPO_ROOT / rel)
            audits[wname] = res
            ok_all = ok_all and res["ok"]
        print(json.dumps(audits, indent=2))
        return 0 if ok_all else 1

    if args.mode == "kinematic":
        results = [verify_route_kinematic(s, repo_root=REPO_ROOT) for s in specs]
        print(json.dumps(results, indent=2))
        return 0 if all(r["ok"] for r in results) else 1

    if args.mode == "positive-contact":
        res = run_positive_contact_control(
            image=args.image,
            gpu=args.gpu,
            slot=args.slot,
            out_dir=args.out_dir,
            repo_root=REPO_ROOT,
        )
        print(json.dumps(res, indent=2))
        return 0 if res["ok"] else 1

    # mode == "live"
    args.out_dir.mkdir(parents=True, exist_ok=True)
    manifests: list[dict[str, Any]] = []
    live_results: list[dict[str, Any]] = []
    for spec in specs:
        sdf_path = REPO_ROOT / spec.world_rel_path
        robot_spec = ROBOT_SPECS[spec.sim_model]
        colliders = parse_world_static_colliders_2d(sdf_path)
        run_id = f"w5_{spec.route_id}_sd{args.seed}_s{args.slot}_{os.getpid()}"
        route_dir = args.out_dir / spec.route_id
        manifests.append({
            **asdict(spec),
            "world_sha256": _file_sha256(sdf_path),
            "seed": args.seed,
            "robot_b_poly_verts_m": [list(v) for v in robot_spec.b_poly_verts_m],
            "robot_b_enclosing_radius_m": round(robot_spec.b_enclosing_radius_m, 4),
            "robot_b_lidar_z_m": robot_spec.b_lidar_z_m,
            "robot_b_z_max_m": robot_spec.b_z_max_m,
        })
        print(f"[verify_warehouse_factory_routes] Running live route {spec.route_id} (seed={args.seed}) on slot {args.slot}...", flush=True)
        with OwnedSimSession(
            image=args.image,
            gpu=args.gpu,
            slot=args.slot,
            run_id=run_id,
            sim_model=spec.sim_model,
            world_sdf=sdf_path,
            spawn_w_pose_b=spec.start_w_pose_b,
            seed=args.seed,
            extra_sim_flags=robot_spec.extra_sim_flags,
            extra_launch_args=robot_spec.extra_launch_args,
        ):
            res = _run_drive_client(
                image=args.image,
                spec=spec,
                robot_spec=robot_spec,
                colliders=colliders,
                slot=args.slot,
                out_dir=route_dir,
                seed=args.seed,
                repo_root=REPO_ROOT,
            )
            res["seed"] = args.seed
            (route_dir / "summary.json").write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
            live_results.append(res)
            print(f"[verify_warehouse_factory_routes] {spec.route_id}: ok={res['ok']} clr={res['conservative_clearance_m']}m contacts={res['non_ground_contact_events']} rtf={res['rtf']}", flush=True)

    (args.out_dir / "route_manifests.json").write_text(json.dumps(manifests, indent=2) + "\n", encoding="utf-8")
    (args.out_dir / "live_results.json").write_text(json.dumps(live_results, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(live_results, indent=2))
    return 0 if all(r["ok"] for r in live_results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
