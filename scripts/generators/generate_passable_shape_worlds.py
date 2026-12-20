#!/usr/bin/env python3
"""Generate 9 varied-robot-shape passable Gazebo Jetty SDF worlds (3 robots x 3 geometries).

Robots (full 2D collision projections in base_link frame around kinematic turn pivot (0, 0)):
  - trolley_cart : Smart-Cart with deck, front STL-27L module, handle, drive-wheel spheres,
                   and 360-deg corner swivel-caster sweep envelopes.
  - lifter_amr   : Large rectangular lifter AMR (1.360 x 0.720 m hull enclosing deck/wheels/casters).
  - tb3_pi_omx   : TurtleBot3 Waffle Pi with offset drive-wheel spheres and stowed OpenMANIPULATOR-X
                   arm ([0, -60, 45, 15] deg) + open gripper + wrist D435 projected via 3D FK.

Geometries per robot (pure primitive DART colliders, ContactMonitorPlugin, zero bypass):
  - straight     : W + 0.20 m clear throat of length max(2.0 m, 2*L), entry/exit body clearance >= L.
  - angled_box   : 30 deg angled approach around a LiDAR-visible blocker box sealed to the south
                   wall (blocks direct shortcut and south bypass), aligning into the W + 0.20 m throat.
  - corner_90    : Straight approach into a >= (2*R + 0.20 m) square turn bay, 90 deg left turn,
                   then W + 0.20 m exit throat of length max(2.0 m, 2*L) and >= L exit clearance.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import sys
from typing import Any, Sequence

WALL_HEIGHT_M = 2.00
WALL_THICK_M = 0.20
THROAT_CLEARANCE_ADD_M = 0.20
TURN_BAY_EXTRA_MARGIN_M = 0.02  # +20 mm above 2*R + 0.20 m for closed-loop pivot drift headroom
DEFAULT_OUT_DIR = Path(__file__).resolve().parents[2] / "worlds" / "passable_shapes"


@dataclass(frozen=True)
class RobotBox2D:
    name: str
    robot_cx_m: float
    robot_cy_m: float
    half_x_m: float
    half_y_m: float
    robot_yaw_rad: float = 0.0


@dataclass(frozen=True)
class RobotDisk2D:
    name: str
    robot_cx_m: float
    robot_cy_m: float
    radius_m: float


@dataclass(frozen=True)
class RobotGeometrySpec:
    robot: str
    description: str
    wheel_base_m: float
    wheel_radius_m: float
    max_wheel_speed_rad_s: float
    accel_limit_rad_s2: float
    decel_limit_rad_s2: float
    ref_max_v_mps: float
    ref_max_w_rad_s: float
    ref_accel_rad_s2: float
    ref_decel_rad_s2: float
    extra_cli_flags: tuple[str, ...]
    extra_launch_args: tuple[str, ...]
    robot_x_min_m: float
    robot_x_max_m: float
    robot_y_min_m: float
    robot_y_max_m: float
    length_m: float
    width_m: float
    robot_y_center_m: float
    turn_radius_m: float
    boxes: tuple[RobotBox2D, ...]
    disks: tuple[RobotDisk2D, ...]

    def to_meta_dict(self) -> dict[str, Any]:
        return {
            "robot": self.robot,
            "description": self.description,
            "wheel_base_m": self.wheel_base_m,
            "wheel_radius_m": self.wheel_radius_m,
            "max_wheel_speed_rad_s": self.max_wheel_speed_rad_s,
            "accel_limit_rad_s2": self.accel_limit_rad_s2,
            "decel_limit_rad_s2": self.decel_limit_rad_s2,
            "ref_max_v_mps": self.ref_max_v_mps,
            "ref_max_w_rad_s": self.ref_max_w_rad_s,
            "ref_accel_rad_s2": self.ref_accel_rad_s2,
            "ref_decel_rad_s2": self.ref_decel_rad_s2,
            "extra_cli_flags": list(self.extra_cli_flags),
            "extra_launch_args": list(self.extra_launch_args),
            "robot_x_min_m": round(self.robot_x_min_m, 6),
            "robot_x_max_m": round(self.robot_x_max_m, 6),
            "robot_y_min_m": round(self.robot_y_min_m, 6),
            "robot_y_max_m": round(self.robot_y_max_m, 6),
            "length_m": round(self.length_m, 6),
            "width_m": round(self.width_m, 6),
            "robot_y_center_m": round(self.robot_y_center_m, 6),
            "turn_radius_m": round(self.turn_radius_m, 6),
            "boxes": [asdict(b) for b in self.boxes],
            "disks": [asdict(d) for d in self.disks],
        }


@dataclass(frozen=True)
class WorldBox2D:
    name: str
    world_cx_m: float
    world_cy_m: float
    size_x_m: float
    size_y_m: float
    world_yaw_rad: float = 0.0
    height_m: float = WALL_HEIGHT_M
    model_name: str = "passable_walls"
    rgba: str = "0.58 0.60 0.64 1"


@dataclass(frozen=True)
class WaypointPose:
    world_x_m: float
    world_y_m: float
    world_yaw_rad: float
    label: str


def _mat4_mul(a_T_b: list[list[float]], b_T_c: list[list[float]]) -> list[list[float]]:
    return [
        [sum(a_T_b[i][k] * b_T_c[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def _tf_xyz_rpy(
    tx_m: float,
    ty_m: float,
    tz_m: float,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    yaw_rad: float = 0.0,
) -> list[list[float]]:
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, tx_m],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, ty_m],
        [-sp, cp * sr, cp * cr, tz_m],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot_y(angle_rad: float) -> list[list[float]]:
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return [[c, 0.0, s, 0.0], [0.0, 1.0, 0.0, 0.0], [-s, 0.0, c, 0.0], [0.0, 0.0, 0.0, 1.0]]


def _rot_z(angle_rad: float) -> list[list[float]]:
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def _transform_pt3(a_T_b: list[list[float]], b_pt: tuple[float, float, float]) -> tuple[float, float, float]:
    bx, by, bz = b_pt
    return (
        a_T_b[0][0] * bx + a_T_b[0][1] * by + a_T_b[0][2] * bz + a_T_b[0][3],
        a_T_b[1][0] * bx + a_T_b[1][1] * by + a_T_b[1][2] * bz + a_T_b[1][3],
        a_T_b[2][0] * bx + a_T_b[2][1] * by + a_T_b[2][2] * bz + a_T_b[2][3],
    )


def _project_3d_box_to_robot_aabb(
    name: str,
    robot_T_link: list[list[float]],
    link_t_col: tuple[float, float, float],
    size_xyz: tuple[float, float, float],
) -> RobotBox2D:
    """Project a pitched/translated 3D collision box (zero yaw in XY) onto the robot base_link XY plane."""
    robot_T_col = _mat4_mul(robot_T_link, _tf_xyz_rpy(*link_t_col))
    hx, hy, hz = 0.5 * size_xyz[0], 0.5 * size_xyz[1], 0.5 * size_xyz[2]
    xs: list[float] = []
    ys: list[float] = []
    for sx in (-hx, hx):
        for sy in (-hy, hy):
            for sz in (-hz, hz):
                rx, ry, _ = _transform_pt3(robot_T_col, (sx, sy, sz))
                xs.append(rx)
                ys.append(ry)
    x_lo, x_hi = min(xs), max(xs)
    y_lo, y_hi = min(ys), max(ys)
    return RobotBox2D(
        name=name,
        robot_cx_m=0.5 * (x_lo + x_hi),
        robot_cy_m=0.5 * (y_lo + y_hi),
        half_x_m=0.5 * (x_hi - x_lo),
        half_y_m=0.5 * (y_hi - y_lo),
        robot_yaw_rad=0.0,
    )


def _compute_union_bounds_and_turn_radius(
    boxes: Sequence[RobotBox2D],
    disks: Sequence[RobotDisk2D],
) -> tuple[float, float, float, float, float]:
    """Compute exact (x_min, x_max, y_min, y_max, max_radius_from_origin) of 2D collision union."""
    x_min = math.inf
    x_max = -math.inf
    y_min = math.inf
    y_max = -math.inf
    max_r = 0.0

    for box in boxes:
        c = math.cos(box.robot_yaw_rad)
        s = math.sin(box.robot_yaw_rad)
        for sx in (-box.half_x_m, box.half_x_m):
            for sy in (-box.half_y_m, box.half_y_m):
                rx = box.robot_cx_m + c * sx - s * sy
                ry = box.robot_cy_m + s * sx + c * sy
                x_min = min(x_min, rx)
                x_max = max(x_max, rx)
                y_min = min(y_min, ry)
                y_max = max(y_max, ry)
                max_r = max(max_r, math.hypot(rx, ry))

    for disk in disks:
        x_min = min(x_min, disk.robot_cx_m - disk.radius_m)
        x_max = max(x_max, disk.robot_cx_m + disk.radius_m)
        y_min = min(y_min, disk.robot_cy_m - disk.radius_m)
        y_max = max(y_max, disk.robot_cy_m + disk.radius_m)
        max_r = max(max_r, math.hypot(disk.robot_cx_m, disk.robot_cy_m) + disk.radius_m)

    return x_min, x_max, y_min, y_max, max_r


def build_robot_geometry_spec(robot: str) -> RobotGeometrySpec:
    """Derive exact 2D collision union and kinematics from the robot's URDF/xacro colliders."""
    if robot == "trolley_cart":
        boxes = (
            RobotBox2D("deck_col", 0.0, 0.0, 0.375, 0.225),
            RobotBox2D("front_module_col", 0.4075, 0.0, 0.0325, 0.095),
            RobotBox2D("handle_frame_col", 0.352, 0.0, 0.025, 0.2075),
        )
        # Drive-wheel sphere collisions (r=0.0855 at y=+-0.144) + 360-deg swivel caster sweep disks
        # (kingpins at (+-0.302, +-0.170), trail_offset=0.028 + wheel_radius=0.045 = 0.073).
        disks = (
            RobotDisk2D("left_wheel_col", 0.0, 0.144, 0.0855),
            RobotDisk2D("right_wheel_col", 0.0, -0.144, 0.0855),
            RobotDisk2D("front_left_caster_sweep", 0.302, 0.170, 0.073),
            RobotDisk2D("front_right_caster_sweep", 0.302, -0.170, 0.073),
            RobotDisk2D("rear_left_caster_sweep", -0.302, 0.170, 0.073),
            RobotDisk2D("rear_right_caster_sweep", -0.302, -0.170, 0.073),
        )
        x_min, x_max, y_min, y_max, r_max = _compute_union_bounds_and_turn_radius(boxes, disks)
        return RobotGeometrySpec(
            robot="trolley_cart",
            description="Smart-Cart with front STL-27L module, handle, drive-wheel spheres, and swivel casters",
            wheel_base_m=0.288,
            wheel_radius_m=0.0855,
            max_wheel_speed_rad_s=37.638,
            accel_limit_rad_s2=59.064,
            decel_limit_rad_s2=59.064,
            ref_max_v_mps=0.40,
            ref_max_w_rad_s=0.50,
            ref_accel_rad_s2=12.0,
            ref_decel_rad_s2=18.0,
            extra_cli_flags=(),
            extra_launch_args=(),
            robot_x_min_m=x_min,
            robot_x_max_m=x_max,
            robot_y_min_m=y_min,
            robot_y_max_m=y_max,
            length_m=x_max - x_min,
            width_m=y_max - y_min,
            robot_y_center_m=0.5 * (y_min + y_max),
            turn_radius_m=r_max,
            boxes=boxes,
            disks=disks,
        )

    if robot == "lifter_amr":
        # lifter_body_col (1.360 x 0.720 m) strictly encloses rear_electronics_box_col, lift_deck_link,
        # drive-wheel spheres (|y| <= 0.3525), and 4 swivel casters (|x| <= 0.568, |y| <= 0.288).
        boxes = (RobotBox2D("lifter_body_col", 0.0, 0.0, 0.680, 0.360),)
        disks = ()
        x_min, x_max, y_min, y_max, r_max = _compute_union_bounds_and_turn_radius(boxes, disks)
        return RobotGeometrySpec(
            robot="lifter_amr",
            description="Large rectangular lifter AMR (1.360 x 0.720 m full hull)",
            wheel_base_m=0.605,
            wheel_radius_m=0.050,
            max_wheel_speed_rad_s=40.0,
            accel_limit_rad_s2=18.0,
            decel_limit_rad_s2=10.0,
            ref_max_v_mps=0.40,
            ref_max_w_rad_s=0.40,
            ref_accel_rad_s2=10.0,
            ref_decel_rad_s2=10.0,
            extra_cli_flags=(),
            extra_launch_args=(),
            robot_x_min_m=x_min,
            robot_x_max_m=x_max,
            robot_y_min_m=y_min,
            robot_y_max_m=y_max,
            length_m=x_max - x_min,
            width_m=y_max - y_min,
            robot_y_center_m=0.5 * (y_min + y_max),
            turn_radius_m=r_max,
            boxes=boxes,
            disks=disks,
        )

    if robot == "tb3_pi_omx":
        # Exact 3D FK for tb3_pi_omx in stowed pose (arm_init_pose=stowed -> [0, -60, 45, 15] deg,
        # open gripper q_g = +0.019 m) matching tb3_pi_omx.urdf.xacro + open_manipulator_x.urdf.xacro.
        q_rad = [math.radians(deg) for deg in (0.0, -60.0, 45.0, 15.0)]
        robot_T_base = _tf_xyz_rpy(0.0, 0.0, 0.0)
        robot_T_link1 = _mat4_mul(robot_T_base, _tf_xyz_rpy(-0.092, 0.0, 0.094))
        robot_T_link2 = _mat4_mul(_mat4_mul(robot_T_link1, _tf_xyz_rpy(0.012, 0.0, 0.017)), _rot_z(q_rad[0]))
        robot_T_link3 = _mat4_mul(_mat4_mul(robot_T_link2, _tf_xyz_rpy(0.0, 0.0, 0.0595)), _rot_y(q_rad[1]))
        robot_T_link4 = _mat4_mul(_mat4_mul(robot_T_link3, _tf_xyz_rpy(0.024, 0.0, 0.128)), _rot_y(q_rad[2]))
        robot_T_link5 = _mat4_mul(_mat4_mul(robot_T_link4, _tf_xyz_rpy(0.124, 0.0, 0.0)), _rot_y(q_rad[3]))
        q_grip_open = 0.019
        robot_T_grip_l = _mat4_mul(robot_T_link5, _tf_xyz_rpy(0.0817, 0.021 + q_grip_open, 0.0))
        robot_T_grip_r = _mat4_mul(robot_T_link5, _tf_xyz_rpy(0.0817, -(0.021 + q_grip_open), 0.0))
        robot_T_d435 = _mat4_mul(robot_T_link5, _tf_xyz_rpy(0.065, 0.0, 0.052))

        boxes = (
            RobotBox2D("tb3_base_col", -0.064, 0.0, 0.133, 0.133),
            _project_3d_box_to_robot_aabb("arm_link1_col", robot_T_link1, (0.0, 0.0, 0.0085), (0.064, 0.052, 0.017)),
            _project_3d_box_to_robot_aabb("arm_link3_col", robot_T_link3, (0.008, 0.0, 0.068), (0.032, 0.034, 0.132)),
            _project_3d_box_to_robot_aabb("arm_link4_col", robot_T_link4, (0.062, 0.0, 0.0), (0.124, 0.034, 0.030)),
            _project_3d_box_to_robot_aabb("arm_link5_col", robot_T_link5, (0.044, 0.0, 0.0), (0.080, 0.046, 0.036)),
            _project_3d_box_to_robot_aabb(
                "gripper_left_open_col", robot_T_grip_l, (0.028, 0.004, 0.0), (0.056, 0.010, 0.022)
            ),
            _project_3d_box_to_robot_aabb(
                "gripper_right_open_col", robot_T_grip_r, (0.028, -0.004, 0.0), (0.056, 0.010, 0.022)
            ),
            _project_3d_box_to_robot_aabb(
                "wrist_d435_col", robot_T_d435, (-0.0082, -0.0175, 0.0), (0.02505, 0.090, 0.025)
            ),
        )
        link2_pt = _transform_pt3(robot_T_link2, (0.0, 0.0, 0.038))
        disks = (
            RobotDisk2D("left_wheel_col", 0.0, 0.144, 0.033),
            RobotDisk2D("right_wheel_col", 0.0, -0.144, 0.033),
            RobotDisk2D("arm_link2_col", link2_pt[0], link2_pt[1], 0.0175),
            RobotDisk2D("lidar_0_col", -0.024, 0.0, 0.036),
        )
        x_min, x_max, y_min, y_max, r_max = _compute_union_bounds_and_turn_radius(boxes, disks)
        return RobotGeometrySpec(
            robot="tb3_pi_omx",
            description="TurtleBot3 Waffle Pi with offset wheel spheres and stowed OpenMANIPULATOR-X arm",
            wheel_base_m=0.288,
            wheel_radius_m=0.033,
            max_wheel_speed_rad_s=7.88,
            accel_limit_rad_s2=20.0,
            decel_limit_rad_s2=25.0,
            ref_max_v_mps=0.22,
            ref_max_w_rad_s=0.55,
            ref_accel_rad_s2=12.0,
            ref_decel_rad_s2=18.0,
            extra_cli_flags=("--enable-arm", "--enable-gripper"),
            extra_launch_args=("arm_init_pose:=stowed",),
            robot_x_min_m=x_min,
            robot_x_max_m=x_max,
            robot_y_min_m=y_min,
            robot_y_max_m=y_max,
            length_m=x_max - x_min,
            width_m=y_max - y_min,
            robot_y_center_m=0.5 * (y_min + y_max),
            turn_radius_m=r_max,
            boxes=boxes,
            disks=disks,
        )

    raise ValueError(f"unsupported robot '{robot}' (expected trolley_cart | lifter_amr | tb3_pi_omx)")


def _ceil_5mm(val_m: float) -> float:
    return math.ceil(val_m * 200.0 - 1e-9) / 200.0


def _wall_from_segment(
    name: str,
    world_x0: float,
    world_y0: float,
    world_x1: float,
    world_y1: float,
    *,
    thick_m: float = WALL_THICK_M,
    pad_start_m: float = 0.0,
    pad_end_m: float = 0.0,
) -> WorldBox2D:
    """Build an exterior wall box along CCW free-space boundary segment (x0,y0)->(x1,y1)."""
    dx = world_x1 - world_x0
    dy = world_y1 - world_y0
    seg_len = math.hypot(dx, dy)
    if seg_len < 1e-6:
        raise ValueError(f"degenerate wall segment {name}")
    tx = dx / seg_len
    ty = dy / seg_len
    # Free space is to the LEFT of CCW segment; solid wall lies to the RIGHT.
    nx_out = ty
    ny_out = -tx
    mid_shift = 0.5 * (pad_end_m - pad_start_m)
    world_cx = 0.5 * (world_x0 + world_x1) + tx * mid_shift + nx_out * (0.5 * thick_m)
    world_cy = 0.5 * (world_y0 + world_y1) + ty * mid_shift + ny_out * (0.5 * thick_m)
    return WorldBox2D(
        name=name,
        world_cx_m=world_cx,
        world_cy_m=world_cy,
        size_x_m=seg_len + pad_start_m + pad_end_m,
        size_y_m=thick_m,
        world_yaw_rad=math.atan2(dy, dx),
    )


def _walls_from_ccw_polygon(
    prefix: str,
    world_verts: Sequence[tuple[float, float]],
    thick_m: float = WALL_THICK_M,
) -> list[WorldBox2D]:
    """Convert an orthogonal/convex-reflex CCW free-space polygon into sealed exterior wall boxes."""
    n = len(world_verts)
    tangents: list[tuple[float, float]] = []
    lengths: list[float] = []
    for i in range(n):
        x0, y0 = world_verts[i]
        x1, y1 = world_verts[(i + 1) % n]
        seg_len = math.hypot(x1 - x0, y1 - y0)
        tangents.append(((x1 - x0) / seg_len, (y1 - y0) / seg_len))
        lengths.append(seg_len)

    is_convex: list[bool] = []
    for i in range(n):
        t_prev = tangents[(i - 1) % n]
        t_next = tangents[i]
        cross = t_prev[0] * t_next[1] - t_prev[1] * t_next[0]
        is_convex.append(cross > 0.0)

    walls: list[WorldBox2D] = []
    for i in range(n):
        x0, y0 = world_verts[i]
        x1, y1 = world_verts[(i + 1) % n]
        pad_s = thick_m if is_convex[i] else 0.0
        pad_e = thick_m if is_convex[(i + 1) % n] else 0.0
        walls.append(
            _wall_from_segment(
                f"{prefix}_{i:02d}",
                x0,
                y0,
                x1,
                y1,
                thick_m=thick_m,
                pad_start_m=pad_s,
                pad_end_m=pad_e,
            )
        )
    return walls


def build_world_layout(robot_spec: RobotGeometrySpec, geometry_kind: str) -> tuple[list[WorldBox2D], dict[str, Any]]:
    """Build exact wall boxes and metadata for one (robot, geometry_kind) scene."""
    L = robot_spec.length_m
    W = robot_spec.width_m
    R = robot_spec.turn_radius_m
    y_c = robot_spec.robot_y_center_m
    throat_w = round(W + THROAT_CLEARANCE_ADD_M, 4)
    throat_half = 0.5 * throat_w
    throat_len = round(max(2.0, 2.0 * L), 4)
    approach_clear = round(max(0.60, L), 4)
    rear_pad = round(max(0.70, abs(robot_spec.robot_x_min_m) + 0.45), 4)
    exit_end_pad = round(max(0.70, robot_spec.robot_x_max_m + 0.55), 4)

    if geometry_kind == "straight":
        hall_half_y = round(max(1.20, R + 0.65), 4)
        x_th_start = round(robot_spec.robot_x_max_m + approach_clear, 4)
        x_th_end = round(x_th_start + throat_len, 4)
        x_goal = round(x_th_end + approach_clear + abs(robot_spec.robot_x_min_m), 4)
        x_room_min = -rear_pad
        x_room_max = round(x_goal + exit_end_pad, 4)

        poly = [
            (x_room_min, y_c - hall_half_y),
            (x_th_start, y_c - hall_half_y),
            (x_th_start, y_c - throat_half),
            (x_th_end, y_c - throat_half),
            (x_th_end, y_c - hall_half_y),
            (x_room_max, y_c - hall_half_y),
            (x_room_max, y_c + hall_half_y),
            (x_th_end, y_c + hall_half_y),
            (x_th_end, y_c + throat_half),
            (x_th_start, y_c + throat_half),
            (x_th_start, y_c + hall_half_y),
            (x_room_min, y_c + hall_half_y),
        ]
        walls = _walls_from_ccw_polygon("wall", poly)
        waypoints = [
            WaypointPose(0.0, 0.0, 0.0, "start"),
            WaypointPose(x_th_start, 0.0, 0.0, "throat_entry"),
            WaypointPose(x_th_end, 0.0, 0.0, "throat_exit"),
            WaypointPose(x_goal, 0.0, 0.0, "goal"),
        ]
        meta_extra: dict[str, Any] = {
            "throat_axis": "x",
            "throat_start_m": x_th_start,
            "throat_end_m": x_th_end,
            "throat_center_perp_m": y_c,
            "entry_body_clearance_m": round(x_th_start - robot_spec.robot_x_max_m, 4),
            "exit_body_clearance_m": round((x_goal + robot_spec.robot_x_min_m) - x_th_end, 4),
            "camera_pose": f"{0.5 * x_goal:.2f} -5.50 5.50 0 0.85 1.57",
        }

    elif geometry_kind == "angled_box":
        approach_angle_deg = 30.0
        approach_angle_rad = math.radians(approach_angle_deg)
        hall_south_y = round(max(0.80, R + 0.25), 4)
        y_box_top = round(y_c + 0.5 * W + 0.16, 4)
        y_apex = round(y_box_top + R + 0.22, 4)
        dx_leg = round(y_apex / math.tan(approach_angle_rad), 4)
        x_apex = dx_leg
        x_align = round(2.0 * dx_leg, 4)
        align_clear_x = round(R + 0.20, 4)
        x_th_start = round(x_align + align_clear_x, 4)
        x_th_end = round(x_th_start + throat_len, 4)
        x_goal = round(x_th_end + approach_clear + abs(robot_spec.robot_x_min_m), 4)
        x_room_min = -rear_pad
        x_room_max = round(x_goal + exit_end_pad, 4)
        hall_north_y = round(y_apex + R + 0.35, 4)
        exit_half_y = round(max(1.20, R + 0.65), 4)

        poly = [
            (x_room_min, y_c - hall_south_y),
            (x_th_start, y_c - hall_south_y),
            (x_th_start, y_c - throat_half),
            (x_th_end, y_c - throat_half),
            (x_th_end, y_c - exit_half_y),
            (x_room_max, y_c - exit_half_y),
            (x_room_max, y_c + exit_half_y),
            (x_th_end, y_c + exit_half_y),
            (x_th_end, y_c + throat_half),
            (x_th_start, y_c + throat_half),
            (x_th_start, hall_north_y),
            (x_room_min, hall_north_y),
        ]
        walls = _walls_from_ccw_polygon("wall", poly)

        # LiDAR-visible blocker box sealed flush against south outer wall (blocks direct path & south bypass).
        box_half_x = 0.18 if robot_spec.robot == "tb3_pi_omx" else 0.25
        box_y_min = y_c - hall_south_y
        box_size_y = y_box_top - box_y_min
        blocker = WorldBox2D(
            name="blocker_box_col",
            world_cx_m=x_apex,
            world_cy_m=0.5 * (box_y_min + y_box_top),
            size_x_m=2.0 * box_half_x,
            size_y_m=box_size_y,
            world_yaw_rad=0.0,
            height_m=WALL_HEIGHT_M,
            model_name="blocker_box",
            rgba="0.82 0.45 0.14 1",
        )
        walls.append(blocker)

        waypoints = [
            WaypointPose(0.0, 0.0, 0.0, "start"),
            WaypointPose(0.0, 0.0, approach_angle_rad, "climb_align"),
            WaypointPose(x_apex, y_apex, approach_angle_rad, "box_apex"),
            WaypointPose(x_apex, y_apex, -approach_angle_rad, "descent_align"),
            WaypointPose(x_align, 0.0, -approach_angle_rad, "throat_pre_align"),
            WaypointPose(x_align, 0.0, 0.0, "throat_aligned"),
            WaypointPose(x_th_start, 0.0, 0.0, "throat_entry"),
            WaypointPose(x_th_end, 0.0, 0.0, "throat_exit"),
            WaypointPose(x_goal, 0.0, 0.0, "goal"),
        ]
        meta_extra = {
            "throat_axis": "x",
            "throat_start_m": x_th_start,
            "throat_end_m": x_th_end,
            "throat_center_perp_m": y_c,
            "approach_angle_deg": approach_angle_deg,
            "blocker_box": {
                "world_cx_m": blocker.world_cx_m,
                "world_cy_m": blocker.world_cy_m,
                "size_x_m": round(blocker.size_x_m, 4),
                "size_y_m": round(blocker.size_y_m, 4),
                "world_y_top_m": y_box_top,
            },
            "entry_body_clearance_m": round(x_th_start - robot_spec.robot_x_max_m, 4),
            "exit_body_clearance_m": round((x_goal + robot_spec.robot_x_min_m) - x_th_end, 4),
            "camera_pose": f"{0.5 * x_goal:.2f} -6.50 7.50 0 0.85 1.57",
        }

    elif geometry_kind == "corner_90":
        bay_side = _ceil_5mm(2.0 * R + THROAT_CLEARANCE_ADD_M + TURN_BAY_EXTRA_MARGIN_M)
        bay_half = round(0.5 * bay_side, 4)
        x_bay_c = round(max(1.40, robot_spec.robot_x_max_m + bay_half + 0.60), 4)
        y_th_start = bay_half
        y_th_end = round(y_th_start + throat_len, 4)
        y_goal = round(y_th_end + approach_clear + abs(robot_spec.robot_x_min_m), 4)
        x_room_min = -rear_pad
        y_room_max = round(y_goal + exit_end_pad, 4)
        exit_half_x = round(max(1.00, bay_half + 0.20), 4)

        # Robot turns +90 deg at (x_bay_c, 0.0) so its local +Y axis aligns with world -X.
        # Exit throat center in X is x_bay_c - y_c (equals x_bay_c when y_c == 0).
        x_th_c = round(x_bay_c - y_c, 4)
        poly = [
            (x_room_min, y_c - bay_half),
            (x_bay_c + bay_half, y_c - bay_half),
            (x_bay_c + bay_half, y_th_start),
            (x_th_c + throat_half, y_th_start),
            (x_th_c + throat_half, y_th_end),
            (x_bay_c + exit_half_x, y_th_end),
            (x_bay_c + exit_half_x, y_room_max),
            (x_bay_c - exit_half_x, y_room_max),
            (x_bay_c - exit_half_x, y_th_end),
            (x_th_c - throat_half, y_th_end),
            (x_th_c - throat_half, y_th_start),
            (x_room_min, y_th_start),
        ]
        walls = _walls_from_ccw_polygon("wall", poly)
        waypoints = [
            WaypointPose(0.0, 0.0, 0.0, "start"),
            WaypointPose(x_bay_c, 0.0, 0.0, "turn_bay_enter"),
            WaypointPose(x_bay_c, 0.0, 0.5 * math.pi, "turn_bay_rotated"),
            WaypointPose(x_bay_c, y_th_start, 0.5 * math.pi, "throat_entry"),
            WaypointPose(x_bay_c, y_th_end, 0.5 * math.pi, "throat_exit"),
            WaypointPose(x_bay_c, y_goal, 0.5 * math.pi, "goal"),
        ]
        meta_extra = {
            "throat_axis": "y",
            "throat_start_m": y_th_start,
            "throat_end_m": y_th_end,
            "throat_center_perp_m": x_th_c,
            "turn_bay_side_m": bay_side,
            "turn_bay_center_xy_m": [x_bay_c, 0.0],
            "entry_body_clearance_m": round(x_bay_c - bay_half - robot_spec.robot_x_max_m + bay_side, 4),
            "exit_body_clearance_m": round((y_goal + robot_spec.robot_x_min_m) - y_th_end, 4),
            "camera_pose": f"{0.5 * x_bay_c:.2f} -4.50 6.50 0 0.85 1.35",
        }
    else:
        raise ValueError(f"unsupported geometry_kind '{geometry_kind}'")

    path_len = 0.0
    for i in range(len(waypoints) - 1):
        path_len += math.hypot(
            waypoints[i + 1].world_x_m - waypoints[i].world_x_m,
            waypoints[i + 1].world_y_m - waypoints[i].world_y_m,
        )

    start_wp = waypoints[0]
    goal_wp = waypoints[-1]
    meta: dict[str, Any] = {
        "schema_version": 1,
        "world_name": f"{robot_spec.robot}_{geometry_kind}",
        "robot": robot_spec.robot,
        "geometry": geometry_kind,
        "wall_height_m": WALL_HEIGHT_M,
        "wall_thick_m": WALL_THICK_M,
        "throat_width_m": throat_w,
        "throat_length_m": throat_len,
        "start_pose": {
            "world_x_m": round(start_wp.world_x_m, 4),
            "world_y_m": round(start_wp.world_y_m, 4),
            "world_z_m": 0.02,
            "world_yaw_rad": round(start_wp.world_yaw_rad, 6),
        },
        "goal_pose": {
            "world_x_m": round(goal_wp.world_x_m, 4),
            "world_y_m": round(goal_wp.world_y_m, 4),
            "world_yaw_rad": round(goal_wp.world_yaw_rad, 6),
        },
        "goal_euclidean_m": round(
            math.hypot(goal_wp.world_x_m - start_wp.world_x_m, goal_wp.world_y_m - start_wp.world_y_m), 4
        ),
        "reference_path_length_m": round(path_len, 4),
        "reference_waypoints": [asdict(w) for w in waypoints],
        "robot_geometry": robot_spec.to_meta_dict(),
        "wall_count": len(walls),
    }
    meta.update(meta_extra)
    return walls, meta


def _point_in_world_box(world_pt_x: float, world_pt_y: float, box: WorldBox2D, pad_m: float = 0.0) -> bool:
    dx = world_pt_x - box.world_cx_m
    dy = world_pt_y - box.world_cy_m
    c = math.cos(-box.world_yaw_rad)
    s = math.sin(-box.world_yaw_rad)
    box_pt_x = c * dx - s * dy
    box_pt_y = s * dx + c * dy
    return abs(box_pt_x) <= 0.5 * box.size_x_m + pad_m and abs(box_pt_y) <= 0.5 * box.size_y_m + pad_m


def verify_no_bypass(
    world_boxes: Sequence[WorldBox2D],
    world_start_xy: tuple[float, float],
    world_goal_xy: tuple[float, float],
    step_m: float = 0.05,
) -> bool:
    """Prove outer wall perimeter is sealed: exterior flood-fill cannot reach start or goal."""
    xs: list[float] = [world_start_xy[0], world_goal_xy[0]]
    ys: list[float] = [world_start_xy[1], world_goal_xy[1]]
    for b in world_boxes:
        r = 0.5 * math.hypot(b.size_x_m, b.size_y_m)
        xs.extend([b.world_cx_m - r, b.world_cx_m + r])
        ys.extend([b.world_cy_m - r, b.world_cy_m + r])

    x_min = min(xs) - 0.60
    x_max = max(xs) + 0.60
    y_min = min(ys) - 0.60
    y_max = max(ys) + 0.60
    nx = int(math.ceil((x_max - x_min) / step_m)) + 1
    ny = int(math.ceil((y_max - y_min) / step_m)) + 1

    def to_cell(wx: float, wy: float) -> tuple[int, int]:
        return (int(round((wx - x_min) / step_m)), int(round((wy - y_min) / step_m)))

    blocked = [[False] * ny for _ in range(nx)]
    for ix in range(nx):
        wx = x_min + ix * step_m
        for iy in range(ny):
            wy = y_min + iy * step_m
            if any(_point_in_world_box(wx, wy, b, pad_m=1e-4) for b in world_boxes):
                blocked[ix][iy] = True

    start_cell = to_cell(*world_start_xy)
    goal_cell = to_cell(*world_goal_xy)
    if blocked[start_cell[0]][start_cell[1]] or blocked[goal_cell[0]][goal_cell[1]]:
        return False

    # Flood fill from exterior boundary cell (0, 0); must never reach start or goal.
    visited = [[False] * ny for _ in range(nx)]
    queue: deque[tuple[int, int]] = deque([(0, 0)])
    visited[0][0] = True
    while queue:
        cx, cy = queue.popleft()
        if (cx, cy) == start_cell or (cx, cy) == goal_cell:
            return False
        for ddx, ddy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx_i, ny_i = cx + ddx, cy + ddy
            if 0 <= nx_i < nx and 0 <= ny_i < ny and not visited[nx_i][ny_i] and not blocked[nx_i][ny_i]:
                visited[nx_i][ny_i] = True
                queue.append((nx_i, ny_i))
    return True


def sample_reference_trajectory(
    meta: dict[str, Any],
    *,
    step_m: float = 0.02,
    step_rad: float = 0.03,
) -> list[Any]:
    """Generate dense analytic TrajectorySamples along the world's reference waypoints."""
    checks_dir = Path(__file__).resolve().parents[1] / "checks"
    if str(checks_dir) not in sys.path:
        sys.path.insert(0, str(checks_dir))
    from verify_passable_shape_worlds import TrajectorySample  # noqa: E402

    wps = meta["reference_waypoints"]
    samples: list[TrajectorySample] = []
    sim_ns = 0
    dt_ns = 20_000_000  # 50 Hz nominal

    for idx in range(len(wps) - 1):
        a = wps[idx]
        b = wps[idx + 1]
        dx = float(b["world_x_m"]) - float(a["world_x_m"])
        dy = float(b["world_y_m"]) - float(a["world_y_m"])
        dist = math.hypot(dx, dy)
        dyaw = math.atan2(
            math.sin(float(b["world_yaw_rad"]) - float(a["world_yaw_rad"])),
            math.cos(float(b["world_yaw_rad"]) - float(a["world_yaw_rad"])),
        )
        n_steps = max(1, int(math.ceil(max(dist / step_m, abs(dyaw) / step_rad))))
        for k in range(n_steps):
            frac = k / float(n_steps)
            wx = float(a["world_x_m"]) + frac * dx
            wy = float(a["world_y_m"]) + frac * dy
            wyaw = float(a["world_yaw_rad"]) + frac * dyaw
            vx = (dx / n_steps) / 0.02 if dist > 1e-6 else 0.0
            vy = (dy / n_steps) / 0.02 if dist > 1e-6 else 0.0
            wz = (dyaw / n_steps) / 0.02 if abs(dyaw) > 1e-6 else 0.0
            samples.append(TrajectorySample(sim_ns, sim_ns, wx, wy, wyaw, vx, vy, wz))
            sim_ns += dt_ns

    last = wps[-1]
    samples.append(
        TrajectorySample(
            sim_ns,
            sim_ns,
            float(last["world_x_m"]),
            float(last["world_y_m"]),
            float(last["world_yaw_rad"]),
            0.0,
            0.0,
            0.0,
        )
    )
    return samples


def _render_box_models_xml(walls: Sequence[WorldBox2D]) -> str:
    by_model: dict[str, list[WorldBox2D]] = {}
    for w in walls:
        by_model.setdefault(w.model_name, []).append(w)

    model_blocks: list[str] = []
    for model_name, items in by_model.items():
        parts: list[str] = []
        for b in items:
            cz = 0.5 * b.height_m
            parts.append(
                f'        <collision name="{b.name}">'
                f"<pose>{b.world_cx_m:.5f} {b.world_cy_m:.5f} {cz:.3f} 0 0 {b.world_yaw_rad:.6f}</pose>"
                f"<geometry><box><size>{b.size_x_m:.5f} {b.size_y_m:.5f} {b.height_m:.3f}</size></box></geometry>"
                f"</collision>"
            )
            parts.append(
                f'        <visual name="{b.name}_vis">'
                f"<pose>{b.world_cx_m:.5f} {b.world_cy_m:.5f} {cz:.3f} 0 0 {b.world_yaw_rad:.6f}</pose>"
                f"<geometry><box><size>{b.size_x_m:.5f} {b.size_y_m:.5f} {b.height_m:.3f}</size></box></geometry>"
                f"<material><ambient>{b.rgba}</ambient><diffuse>{b.rgba}</diffuse></material>"
                f"</visual>"
            )
        body = "\n".join(parts)
        model_blocks.append(
            f'    <model name="{model_name}">\n'
            f"      <static>true</static>\n"
            f'      <link name="walls">\n'
            f"{body}\n"
            f"      </link>\n"
            f"    </model>"
        )
    return "\n\n".join(model_blocks)


def render_world_sdf(walls: Sequence[WorldBox2D], meta: dict[str, Any]) -> str:
    sp = meta["start_pose"]
    world_name = meta["world_name"]
    camera_pose = meta["camera_pose"]
    models_xml = _render_box_models_xml(walls)
    pose_comment = (
        f"<!-- rig_pose_spec: spawn_x={sp['world_x_m']:.4f} spawn_y={sp['world_y_m']:.4f} "
        f"spawn_z={sp['world_z_m']:.4f} spawn_yaw={sp['world_yaw_rad']:.6f} -->"
    )
    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/generate_passable_shape_worlds.py; edit the generator, not this file. -->
{pose_comment}
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="libContactMonitorPlugin.so" name="gazebo_sim::ContactMonitorPlugin"/>

    <scene>
      <ambient>0.55 0.56 0.58 1</ambient>
      <background>0.26 0.29 0.33 1</background>
      <grid>false</grid>
    </scene>

    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.55 0.56 0.58</ambient_light>
        <background_color>0.26 0.29 0.33</background_color>
        <camera_pose>{camera_pose}</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="WorldControl" name="World control">
        <play_pause>true</play_pause>
        <step>true</step>
      </plugin>
      <plugin filename="WorldStats" name="World stats"/>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>4 -1 14 0 0 0</pose>
      <diffuse>0.82 0.82 0.80 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material>
            <ambient>0.36 0.38 0.40 1</ambient>
            <diffuse>0.39 0.41 0.43 1</diffuse>
            <specular>0.08 0.08 0.08 1</specular>
          </material>
        </visual>
      </link>
    </model>

{models_xml}
  </world>
</sdf>
"""


def write_all_worlds(out_dir: Path = DEFAULT_OUT_DIR) -> dict[str, Any]:
    """Generate and write all 9 SDF worlds, metadata JSONs, manifest.json, and README.md."""
    out_dir.mkdir(parents=True, exist_ok=True)
    robots = ("trolley_cart", "lifter_amr", "tb3_pi_omx")
    geoms = ("straight", "angled_box", "corner_90")

    manifest_entries: list[dict[str, Any]] = []
    readme_rows: list[str] = []

    for robot_name in robots:
        robot_spec = build_robot_geometry_spec(robot_name)
        for geom_kind in geoms:
            walls, meta = build_world_layout(robot_spec, geom_kind)
            sp = meta["start_pose"]
            gp = meta["goal_pose"]
            if not verify_no_bypass(walls, (sp["world_x_m"], sp["world_y_m"]), (gp["world_x_m"], gp["world_y_m"])):
                raise RuntimeError(f"perimeter bypass check failed for {robot_name}_{geom_kind}")

            sdf_text = render_world_sdf(walls, meta)
            sdf_filename = f"{robot_name}_{geom_kind}.sdf"
            meta_filename = f"{robot_name}_{geom_kind}_meta.json"
            sdf_path = out_dir / sdf_filename
            meta_path = out_dir / meta_filename
            sdf_bytes = sdf_text.encode("utf-8")
            sdf_sha = hashlib.sha256(sdf_bytes).hexdigest()

            meta["sdf_filename"] = sdf_filename
            meta["sdf_sha256"] = sdf_sha
            sdf_path.write_bytes(sdf_bytes)
            meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

            manifest_entries.append(
                {
                    "world_name": meta["world_name"],
                    "robot": robot_name,
                    "geometry": geom_kind,
                    "sdf_filename": sdf_filename,
                    "meta_filename": meta_filename,
                    "sdf_sha256": sdf_sha,
                    "robot_width_m": round(robot_spec.width_m, 4),
                    "robot_length_m": round(robot_spec.length_m, 4),
                    "robot_turn_radius_m": round(robot_spec.turn_radius_m, 4),
                    "throat_width_m": meta["throat_width_m"],
                    "throat_length_m": meta["throat_length_m"],
                    "goal_euclidean_m": meta["goal_euclidean_m"],
                    "reference_path_length_m": meta["reference_path_length_m"],
                }
            )
            readme_rows.append(
                f"| `{sdf_filename}` | `{robot_name}` | `{geom_kind}` | "
                f"{robot_spec.width_m:.3f} x {robot_spec.length_m:.3f} (R={robot_spec.turn_radius_m:.3f}) | "
                f"{meta['throat_width_m']:.3f} x {meta['throat_length_m']:.3f} | "
                f"{meta['goal_euclidean_m']:.3f} / {meta['reference_path_length_m']:.3f} | `{sdf_sha[:12]}` |"
            )

    manifest = {
        "schema_version": 1,
        "generator": "scripts/generators/generate_passable_shape_worlds.py",
        "worlds": manifest_entries,
    }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    readme = (
        "# Passable Varied-Shape Benchmark Worlds\n\n"
        "Generated by `scripts/generators/generate_passable_shape_worlds.py`. "
        "All 9 worlds use pure primitive DART `<box>` walls (height `2.00 m`), "
        "include `ContactMonitorPlugin`, seal all bypass routes, and match exact URDF full-collision projections.\n\n"
        "| World SDF | Robot | Geometry | Body W x L (R) [m] | Throat W x Len [m] | Goal Euclid / Path [m] | SHA-256 (12) |\n"
        "|---|---|---|---:|---:|---:|---|\n"
        + "\n".join(readme_rows)
        + "\n\n"
        "For `tb3_pi_omx`, pass `--enable-arm --enable-gripper -- arm_init_pose:=stowed` so the "
        "OpenMANIPULATOR-X arm stays locked in the stowed pose `[0, -60, 45, 15]` deg.\n"
    )
    (out_dir / "README.md").write_text(readme, encoding="utf-8")
    return manifest


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate 9 varied-shape passable Gazebo worlds.")
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR, help="Output worlds directory")
    args = parser.parse_args(argv)
    manifest = write_all_worlds(args.out_dir)
    print(f"[generate_passable_shape_worlds] wrote {len(manifest['worlds'])} worlds to {args.out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
