#!/usr/bin/env python3
"""Deterministic generator for the SURGE single-hall benchmark world (`surge_street`).

Builds ONE static warehouse hall (`worlds/surge/surge_street.sdf`) containing all six
stations requested in SURGE SIM_REQUEST.md so ONE SLAM map built by the Smart-Cart
serves every N, R, and M test, plus byte-identical-static-hall variants with:
  - optional blocking pallet in the 1.40 m aisle (`surge_street_pallet.sdf`, N5)
  - cart-pose-triggered scripted people (`stop_on_robot_ahead=true`, 0.50 m body width,
    0.30 m leg center spacing at LiDAR height):
      * `surge_street_m1_cross.sdf`       (M1: 1.0 and 1.4 m/s crossers left/right)
      * `surge_street_m2_m3_aisle250.sdf` (M2/M3: oncoming & walking ahead 0.8 m/s in 2.5 m aisle)
      * `surge_street_m4_shelf_stepout.sdf` (M4: shelf-end step-out visible 2.5 m ahead)
      * `surge_street_m5_cross_stop.sdf`  (M5: cross + 5 s stop 0.5 m before or on centerline)
      * `surge_street_n7_door_cross.sdf`  (N7: person crossing 0.90 m doorway)
      * `surge_street_n8_standing.sdf`    (N8: standing people 0.6, 0.7, 0.9, 1.2 m aside in 3.0 m aisle)

Zero external dependencies (Python stdlib only).
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from ceiling_blobs_lib import (  # noqa: E402
    DEFAULT_BLOB_DIAMETER_M,
    REALISTIC_LIT_CEILING_AMBIENT,
    REALISTIC_LIT_CEILING_DIFFUSE,
    generate_sparse_ceiling_blobs,
    render_ceiling_blobs_xml,
    render_warehouse_ceiling_xml,
)
from generate_human_actors import ACTOR_VARIANT_BY_DIR  # noqa: E402
import worker_follow_world_gen as base  # noqa: E402

# Hall outer free interior: x in [-2.0, 62.0] (64 m), y in [-15.0, +15.0] (30 m).
HALL_X0 = -2.0
HALL_X1 = 62.0
HALL_Y0 = -15.0
HALL_Y1 = 15.0
OUTER_WALL_T = 0.20
OUTER_WALL_H = 3.60
CEILING_Z_M = base.CEILING_Z_M
CEILING_SEED = 2026122401

SHELF_H = 2.20
SHELF_GOODS_RECESS_M = 0.05
SHELF_POST_WIDTH_M = 0.08
SHELF_BAY_M = 2.00
# Companion realwalls variant: 9 cm deep shelf recesses and 0.20 m structural pilasters
# (~10% of each 2.0 m bay, matching real corridor rough.py 7-14% > 5 cm) with exact same post-to-post clearances.
REALWALLS_GOODS_RECESS_M = 0.09
REALWALLS_POST_WIDTH_M = 0.20
WALL_COLUMN_W_M = 0.40
WALL_COLUMN_D_M = 0.30
WALL_COLUMN_H_M = 3.80
POST_COLUMN_RGBA = "0.75 0.35 0.10 1"
DOOR_WALL_H = 2.60
DOOR_WALL_T = 0.15

# Person geometry per SURGE SIM_REQUEST.md:
# "Body .5 m wide, two legs .30 m apart at LiDAR height."
SURGE_HIP_HALF_SEP_Y_M = 0.150       # 0.300 m leg center-to-center spacing at LiDAR height
SURGE_LEG_RADIUS_M = 0.065
SURGE_LEG_LENGTH_M = 0.840
SURGE_HIP_Z_M = 0.860
SURGE_TORSO_RADIUS_M = 0.180
SURGE_TORSO_LENGTH_M = 0.600
SURGE_TORSO_CENTER_Z_M = 1.160
SURGE_HEAD_RADIUS_M = 0.110
SURGE_HEAD_CENTER_Z_M = 1.590
SURGE_ARM_RADIUS_M = 0.045
SURGE_ARM_LENGTH_M = 0.580
SURGE_SHOULDER_Z_M = 1.420
SURGE_SHOULDER_HALF_SEP_Y_M = 0.205  # outer width = 2 * (0.205 + 0.045) = 0.500 m
FINAL_DWELL_S = 600.0

# Static structure catalog: (name, x0, x1, y0, y1, height_m, rgba)
def _static_boxes() -> list[tuple[str, float, float, float, float, float, str]]:
    wall_rgba = "0.68 0.70 0.73 1"
    door_rgba = "0.55 0.59 0.64 1"
    shelf_rgba = "0.38 0.45 0.54 1"
    aisle_rgba = "0.48 0.52 0.56 1"

    boxes: list[tuple[str, float, float, float, float, float, str]] = [
        # Outer hall perimeter walls
        ("outer_wall_west", HALL_X0 - OUTER_WALL_T, HALL_X0, HALL_Y0 - OUTER_WALL_T, HALL_Y1 + OUTER_WALL_T, OUTER_WALL_H, wall_rgba),
        ("outer_wall_east", HALL_X1, HALL_X1 + OUTER_WALL_T, HALL_Y0 - OUTER_WALL_T, HALL_Y1 + OUTER_WALL_T, OUTER_WALL_H, wall_rgba),
        ("outer_wall_south", HALL_X0, HALL_X1, HALL_Y0 - OUTER_WALL_T, HALL_Y0, OUTER_WALL_H, wall_rgba),
        ("outer_wall_north", HALL_X0, HALL_X1, HALL_Y1, HALL_Y1 + OUTER_WALL_T, OUTER_WALL_H, wall_rgba),
    ]

    # Zone B: Three doorways along y = 7.50 (wall y in [7.425, 7.575], thickness 0.150 m)
    # Free widths: 0.750 m @ x=20.0, 0.800 m @ x=26.0, 0.900 m @ x=32.0
    dy0, dy1 = 7.50 - 0.5 * DOOR_WALL_T, 7.50 + 0.5 * DOOR_WALL_T
    boxes.extend([
        ("door_wall_seg_0", 17.000, 19.625, dy0, dy1, DOOR_WALL_H, door_rgba),
        ("door_wall_seg_1", 20.375, 25.600, dy0, dy1, DOOR_WALL_H, door_rgba),
        ("door_wall_seg_2", 26.400, 31.550, dy0, dy1, DOOR_WALL_H, door_rgba),
        ("door_wall_seg_3", 32.450, 35.000, dy0, dy1, DOOR_WALL_H, door_rgba),
    ])

    # Zone C: Three 8.0 m long aisles at x in [40.0, 48.0]
    # Free widths: 1.40 m (y in [5.40, 6.80]), 1.80 m (y in [7.20, 9.00]), 2.50 m (y in [9.40, 11.90])
    boxes.extend([
        ("aisle_wall_c0", 40.000, 48.000, 5.000, 5.400, SHELF_H, aisle_rgba),
        ("aisle_wall_c1", 40.000, 48.000, 6.800, 7.200, SHELF_H, aisle_rgba),
        ("aisle_wall_c2", 40.000, 48.000, 9.000, 9.400, SHELF_H, aisle_rgba),
        ("aisle_wall_c3", 40.000, 48.000, 11.900, 12.300, SHELF_H, aisle_rgba),
    ])

    # Zone D: Three 8.0 m long shelf lanes at x in [17.0, 25.0]
    # Free widths for 0.46 m cart (0.20, 0.30, 0.425 m per side): 0.86, 1.06, 1.31 m
    boxes.extend([
        ("shelf_lane_d0", 17.000, 25.000, -5.600, -5.000, SHELF_H, shelf_rgba),
        ("shelf_lane_d1", 17.000, 25.000, -7.060, -6.460, SHELF_H, shelf_rgba),
        ("shelf_lane_d2", 17.000, 25.000, -8.720, -8.120, SHELF_H, shelf_rgba),
        ("shelf_lane_d3", 17.000, 25.000, -10.630, -10.030, SHELF_H, shelf_rgba),
    ])

    # Zone E: One 4.0 m wide shelf front at x in [31.0, 35.0], front face at y = -13.00 facing +Y
    boxes.append(("shelf_front_e", 31.000, 35.000, -13.800, -13.000, SHELF_H, shelf_rgba))

    # Zone F1: Shelf end for person step-out (M4) at x in [41.0, 45.0], y in [-7.80, -7.00]
    boxes.append(("shelf_end_f1", 41.000, 45.000, -7.800, -7.000, SHELF_H, shelf_rgba))

    # Zone F2: 3.0 m wide x 8.0 m long open aisle (N8 standing offsets) at x in [50.0, 58.0], y in [-12.50, -9.50]
    boxes.extend([
        ("aisle3m_wall_south", 50.000, 58.000, -12.900, -12.500, SHELF_H, aisle_rgba),
        ("aisle3m_wall_north", 50.000, 58.000, -9.500, -9.100, SHELF_H, aisle_rgba),
    ])
    return boxes


def _col_box_4f(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float) -> str:
    return (
        f'        <collision name="{name}">\n'
        f'          <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>\n'
        f'          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>\n'
        f'        </collision>'
    )


def _vis_box_4f(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, rgba: str) -> str:
    return (
        f'        <visual name="{name}">\n'
        f'          <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>\n'
        f'          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>\n'
        f'          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>'
        f'<specular>0.06 0.06 0.06 1</specular></material>\n'
        f'        </visual>'
    )


def _render_static_hall_xml(
    *,
    goods_recess_m: float = SHELF_GOODS_RECESS_M,
    post_width_m: float = SHELF_POST_WIDTH_M,
) -> str:
    parts: list[str] = []
    post_rows: list[tuple[str, float, float, float, float, float, float]] = []
    for name, x0, x1, y0, y1, h, rgba in _static_boxes():
        cx = 0.5 * (x0 + x1)
        cy = 0.5 * (y0 + y1)
        sx = x1 - x0
        sy = y1 - y0
        cz = 0.5 * h
        is_rack = name.startswith("shelf") or name.startswith("aisle")
        goods_sy = sy - 2.0 * goods_recess_m if is_rack else sy
        parts.append(_col_box_4f(f"{name}_col", cx, cy, cz, sx, goods_sy, h))
        parts.append(_vis_box_4f(f"{name}_vis", cx, cy, cz, sx, goods_sy, h, rgba))
        if is_rack:
            post_rows.append((name, cx, cy, cz, sx, sy, h))

    # Rack posts every 2.0 m bay spanning the full original shelf depth (keeping every free width unchanged).
    for name, cx, cy, cz, sx, sy, h in post_rows:
        n_bays = round(sx / SHELF_BAY_M)
        for k in range(n_bays + 1):
            px = cx - 0.5 * sx + 0.5 * post_width_m + k * (sx - post_width_m) / n_bays
            pname = f"post_{name}_{k}"
            parts.append(_col_box_4f(f"{pname}_col", px, cy, cz, post_width_m, sy, h))
            parts.append(_vis_box_4f(f"{pname}_vis", px, cy, cz, post_width_m, sy, h, POST_COLUMN_RGBA))

    # Outer perimeter wall columns (0.40 m wide, 0.30 m deep, every 8 m N/S and y=-8,0,+8 W/E)
    # so 2D LiDAR scan matching has longitudinal geometric anchors everywhere along the hall.
    col_cz = 0.5 * WALL_COLUMN_H_M
    for k, x in enumerate(range(6, 60, 8)):
        for side, cy in (("n", HALL_Y1 - 0.5 * WALL_COLUMN_D_M), ("s", HALL_Y0 + 0.5 * WALL_COLUMN_D_M)):
            cname = f"column_{side}_{k}"
            parts.append(_col_box_4f(f"{cname}_col", float(x), cy, col_cz, WALL_COLUMN_W_M, WALL_COLUMN_D_M, WALL_COLUMN_H_M))
            parts.append(_vis_box_4f(f"{cname}_vis", float(x), cy, col_cz, WALL_COLUMN_W_M, WALL_COLUMN_D_M, WALL_COLUMN_H_M, POST_COLUMN_RGBA))
    for k, y in enumerate((-8, 0, 8)):
        for side, cx in (("w", HALL_X0 + 0.5 * WALL_COLUMN_D_M), ("e", HALL_X1 - 0.5 * WALL_COLUMN_D_M)):
            cname = f"column_{side}_{k}"
            parts.append(_col_box_4f(f"{cname}_col", cx, float(y), col_cz, WALL_COLUMN_D_M, WALL_COLUMN_W_M, WALL_COLUMN_H_M))
            parts.append(_vis_box_4f(f"{cname}_vis", cx, float(y), col_cz, WALL_COLUMN_D_M, WALL_COLUMN_W_M, WALL_COLUMN_H_M, POST_COLUMN_RGBA))

    return f"""    <model name="surge_street_static">
      <static>true</static>
      <link name="structures">
{chr(10).join(parts)}
      </link>
    </model>"""


def _render_aisle_pallet_xml(cx: float = 44.000, cy: float = 6.100) -> str:
    """1.20 x 0.80 x 0.50 m solid Euro-style pallet blocking the 1.40 m aisle (N5)."""
    sx, sy, sz = 1.200, 0.800, 0.500
    return f"""    <model name="aisle_140_pallet">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} 0.000 0 0 0</pose>
      <link name="body">
        {base._col_box_xml("pallet_col", 0.0, 0.0, 0.5 * sz, sx, sy, sz)}
        {base._vis_box_xml("pallet_base", 0.0, 0.0, 0.075, sx, sy, 0.150, "0.62 0.45 0.25 1")}
        {base._vis_box_xml("pallet_load", 0.0, 0.0, 0.325, sx - 0.06, sy - 0.06, 0.350, "0.74 0.58 0.36 1")}
      </link>
    </model>"""


def _render_surge_person_xml(
    model_name: str,
    pose_xyz_yaw: tuple[float, float, float, float],
    waypoints: tuple[tuple, ...],
    *,
    actor_model_dir: str,
    speed_mps: float,
    truth_id: str,
    truth_role: str = "bystander",
    trigger_config: dict[str, object] | None = None,
    stop_on_robot_ahead: bool = True,
    stop_ahead_distance_m: float = 0.40,
    accel_mps2: float = 2.0,
    decel_mps2: float = 2.0,
) -> str:
    """Render a SURGE benchmark person (0.50 m body width, 0.30 m leg spacing at LiDAR height)."""
    spec = ACTOR_VARIANT_BY_DIR.get(actor_model_dir)
    scale = spec.sdf_scale if spec is not None else 1.0
    z_off = spec.actor_z_offset_m if spec is not None else base.HUMAN_ACTOR_Z_OFFSET_M

    x0, y0, z0, yaw0 = pose_xyz_yaw
    wp_lines = []
    for wp in waypoints:
        if len(wp) == 3:
            wp_lines.append(f"        <waypoint>{wp[0]:.3f} {wp[1]:.3f} {wp[2]:.2f}</waypoint>")
        elif len(wp) == 4:
            wp_lines.append(f"        <waypoint>{wp[0]:.3f} {wp[1]:.3f} {wp[2]:.4f} {wp[3]:.2f}</waypoint>")
        elif len(wp) == 5:
            wp_lines.append(f"        <waypoint>{wp[0]:.3f} {wp[1]:.3f} {wp[2]:.4f} {wp[3]:.2f} {wp[4]:.3f}</waypoint>")
        else:
            raise ValueError(f"Invalid waypoint {wp}")
    trig_parts: list[str] = []
    if trigger_config:
        if "trigger_distance_m" in trigger_config:
            trig_parts.append(f"\n        <trigger_distance_m>{float(trigger_config['trigger_distance_m']):.4f}</trigger_distance_m>")
        if "trigger_target_x_m" in trigger_config and "trigger_target_y_m" in trigger_config:
            tx = float(trigger_config["trigger_target_x_m"])
            ty = float(trigger_config["trigger_target_y_m"])
            trig_parts.append(f"\n        <trigger_point_xy>{tx:.4f} {ty:.4f}</trigger_point_xy>")
        if "trigger_line_xy" in trigger_config:
            x1, y1, x2, y2 = trigger_config["trigger_line_xy"]  # type: ignore[misc]
            trig_parts.append(f"\n        <trigger_line_xy>{float(x1):.4f} {float(y1):.4f} {float(x2):.4f} {float(y2):.4f}</trigger_line_xy>")
        if "trigger_line_is_segment" in trigger_config:
            val = "true" if bool(trigger_config["trigger_line_is_segment"]) else "false"
            trig_parts.append(f"\n        <trigger_line_is_segment>{val}</trigger_line_is_segment>")
        for k, v in trigger_config.items():
            if k in ("trigger_distance_m", "trigger_target_x_m", "trigger_target_y_m", "trigger_line_xy", "trigger_line_is_segment"):
                continue
            trig_parts.append(f"\n        <{k}>{float(v):.4f}</{k}>")
    trig_lines = "".join(trig_parts)
    stop_lines = ""
    if stop_on_robot_ahead:
        stop_lines = (
            "\n        <stop_on_robot_ahead>true</stop_on_robot_ahead>"
            f"\n        <stop_ahead_distance_m>{stop_ahead_distance_m:.3f}</stop_ahead_distance_m>"
        )

    left_leg = base._limb_link_xml("left_leg", SURGE_HIP_HALF_SEP_Y_M, SURGE_HIP_Z_M, SURGE_LEG_RADIUS_M, SURGE_LEG_LENGTH_M, base.TRACKED_WORKER_LOOK.pants_rgba, 11.0, include_visual=False)
    right_leg = base._limb_link_xml("right_leg", -SURGE_HIP_HALF_SEP_Y_M, SURGE_HIP_Z_M, SURGE_LEG_RADIUS_M, SURGE_LEG_LENGTH_M, base.TRACKED_WORKER_LOOK.pants_rgba, 11.0, include_visual=False)
    left_arm = base._limb_link_xml("left_arm", SURGE_SHOULDER_HALF_SEP_Y_M, SURGE_SHOULDER_Z_M, SURGE_ARM_RADIUS_M, SURGE_ARM_LENGTH_M, base.TRACKED_WORKER_LOOK.shirt_rgba, 4.0, include_visual=False)
    right_arm = base._limb_link_xml("right_arm", -SURGE_SHOULDER_HALF_SEP_Y_M, SURGE_SHOULDER_Z_M, SURGE_ARM_RADIUS_M, SURGE_ARM_LENGTH_M, base.TRACKED_WORKER_LOOK.shirt_rgba, 4.0, include_visual=False)
    joints = "\n".join([
        base._revolute_joint_xml("left_hip_joint", "left_leg", 0.70),
        base._revolute_joint_xml("right_hip_joint", "right_leg", 0.70),
        base._revolute_joint_xml("left_shoulder_joint", "left_arm", 0.70),
        base._revolute_joint_xml("right_shoulder_joint", "right_arm", 0.70),
    ])

    walk_uri = f"file:///opt/gazebo_sim/models/{actor_model_dir}/walk.dae"
    stand_uri = f"file:///opt/gazebo_sim/models/{actor_model_dir}/stand.dae"
    actor_z = z0 + z_off
    actor_xml = f"""    <actor name="{model_name}_actor">
      <skin>
        <filename>{walk_uri}</filename>
        <scale>{scale:.4f}</scale>
      </skin>
      <animation name="walk">
        <filename>{walk_uri}</filename>
        <scale>{scale:.4f}</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <animation name="stand">
        <filename>{stand_uri}</filename>
        <scale>{scale:.4f}</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <script>
        <loop>true</loop>
        <delay_start>0.000</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="stand">
          <waypoint><time>0.000</time><pose>{x0:.3f} {y0:.3f} {actor_z:.4f} 0 0 {yaw0:.4f}</pose></waypoint>
          <waypoint><time>900.000</time><pose>{x0:.3f} {y0:.3f} {actor_z:.4f} 0 0 {yaw0:.4f}</pose></waypoint>
        </trajectory>
      </script>
    </actor>"""

    return f"""    <model name="{model_name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x0:.3f} {y0:.3f} {z0:.3f} 0 0 {yaw0:.4f}</pose>
      <link name="torso">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 {SURGE_TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <mass>40.00</mass>
          <inertia><ixx>1.6000</ixx><iyy>1.6000</iyy><izz>0.6500</izz></inertia>
        </inertial>
        <collision name="torso_col">
          <pose>0 0 {SURGE_TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{SURGE_TORSO_RADIUS_M:.3f}</radius><length>{SURGE_TORSO_LENGTH_M:.3f}</length></cylinder></geometry>
        </collision>
        <collision name="head_col">
          <pose>0 0 {SURGE_HEAD_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{SURGE_HEAD_RADIUS_M:.3f}</radius></sphere></geometry>
        </collision>
      </link>
{left_leg}
{right_leg}
{left_arm}
{right_arm}
{joints}
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{speed_mps:.3f}</speed_mps>
        <stride_length_m>{base.STRIDE_LENGTH_M:.2f}</stride_length_m>
        <max_leg_swing_rad>{base.MAX_LEG_SWING_RAD:.2f}</max_leg_swing_rad>
        <max_arm_swing_rad>{base.MAX_ARM_SWING_RAD:.2f}</max_arm_swing_rad>
        <accel_mps2>{accel_mps2:.3f}</accel_mps2>
        <decel_mps2>{decel_mps2:.3f}</decel_mps2>
        <update_rate_hz>50.0</update_rate_hz>
        <truth_rate_hz>50.0</truth_rate_hz>
        <actor_z_offset_m>0.0000</actor_z_offset_m>
        <actor_nominal_walk_speed_mps>1.20</actor_nominal_walk_speed_mps>
        <z_m>0.00</z_m>
        <loop>false</loop>
        <publish_truth>true</publish_truth>
        <truth_id>{truth_id}</truth_id>
        <truth_role>{truth_role}</truth_role>{stop_lines}{trig_lines}
{chr(10).join(wp_lines)}
      </plugin>
    </model>

{actor_xml}"""


def _render_static_standing_person_xml(
    model_name: str,
    pose_xyz_yaw: tuple[float, float, float, float],
    *,
    actor_model_dir: str,
    truth_id: str,
) -> str:
    """Render a standing person with identical 0.50 m body / 0.30 m leg LiDAR colliders and GT truth."""
    x0, y0, z0, yaw0 = pose_xyz_yaw
    return _render_surge_person_xml(
        model_name,
        pose_xyz_yaw,
        ((x0, y0, yaw0, FINAL_DWELL_S, 0.80), (x0 + 0.001 * math.cos(yaw0), y0 + 0.001 * math.sin(yaw0), yaw0, FINAL_DWELL_S, 0.80)),
        actor_model_dir=actor_model_dir,
        speed_mps=0.80,
        truth_id=truth_id,
        truth_role="standing",
        stop_on_robot_ahead=False,
    )


def _wrap_surge_world(
    world_name: str,
    extra_blocks: list[str],
    *,
    goods_recess_m: float = SHELF_GOODS_RECESS_M,
    post_width_m: float = SHELF_POST_WIDTH_M,
) -> tuple[str, int]:
    ceiling_xml = render_warehouse_ceiling_xml(
        HALL_X0 - 0.5, HALL_X1 + 0.5, HALL_Y0 - 0.5, HALL_Y1 + 0.5, CEILING_Z_M,
        ambient_rgba=REALISTIC_LIT_CEILING_AMBIENT,
        diffuse_rgba=REALISTIC_LIT_CEILING_DIFFUSE,
    )
    blobs = generate_sparse_ceiling_blobs(
        HALL_X0 + 0.5, HALL_X1 - 0.5, HALL_Y0 + 0.5, HALL_Y1 - 0.5, CEILING_Z_M,
        min_dist_m=1.40, margin_m=0.80, seed=CEILING_SEED,
    )
    blobs_xml = render_ceiling_blobs_xml(blobs)
    lights_xy = ((8.0, 0.0), (24.0, 0.0), (40.0, 0.0), (54.0, 0.0), (26.0, 10.0), (26.0, -10.0), (48.0, 10.0), (48.0, -10.0))
    lights_xml = "\n".join(
        f"""    <light type="point" name="hall_light_{i}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {ly:.2f} 3.65 0 0 0</pose>
      <diffuse>0.46 0.47 0.49 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>28</range><constant>0.45</constant><linear>0.03</linear><quadratic>0.0015</quadratic></attenuation>
    </light>"""
        for i, (lx, ly) in enumerate(lights_xy, start=1)
    )
    body_blocks = [_render_static_hall_xml(goods_recess_m=goods_recess_m, post_width_m=post_width_m), *extra_blocks]
    joined = "\n\n".join(b for b in body_blocks if b)
    sdf = f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/generate_surge_street.py ({world_name}); edit the generator, not this file. -->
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
      <background>0.42 0.45 0.48 1</background>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>30 0 18 0 0 0</pose>
      <diffuse>0.80 0.80 0.78 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>
{lights_xml}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>140 140</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>140 140</size></plane></geometry>
          <material><ambient>0.38 0.40 0.42 1</ambient><diffuse>0.42 0.44 0.46 1</diffuse><specular>0.08 0.08 0.08 1</specular></material>
        </visual>
      </link>
    </model>

{ceiling_xml}

{blobs_xml}

{joined}
  </world>
</sdf>
"""
    return sdf, len(blobs)


def build_stations_manifest(nblobs: int) -> dict:
    return {
        "schema_version": 1,
        "world": "surge_street.sdf",
        "hall_interior_xy_m": {"x": [HALL_X0, HALL_X1], "y": [HALL_Y0, HALL_Y1]},
        "robot_default_start_pose": {"x_m": 2.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0},
        "ground_truth_channel": "tcp://127.0.0.1:(26595+100*slot) (--expose-ground-truth), 50 Hz, cart pose/vel + people[] + contacts[] with self_collider & other_collider",
        "person_geometry": {
            "body_width_m": round(2.0 * (SURGE_SHOULDER_HALF_SEP_Y_M + SURGE_ARM_RADIUS_M), 3),
            "leg_center_spacing_m": round(2.0 * SURGE_HIP_HALF_SEP_Y_M, 3),
            "leg_radius_m": SURGE_LEG_RADIUS_M,
            "stop_on_robot_ahead": True,
        },
        "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M},
        "stations": {
            "free_floor_10x10": {
                "tests": ["N1", "N2", "N6", "N9", "R1", "M1", "M5"],
                "x_range_m": [0.0, 12.0],
                "y_range_m": [-6.0, 6.0],
                "center_xy_m": [6.0, 0.0],
            },
            "doorways": {
                "tests": ["R3", "N7"],
                "wall_y_m": 7.50,
                "wall_thickness_m": DOOR_WALL_T,
                "free_south_m": 3.925,
                "free_north_m": 7.425,
                "openings": [
                    {"name": "door_075", "x_center_m": 20.0, "free_width_m": 0.75, "x_range_m": [19.625, 20.375]},
                    {"name": "door_080", "x_center_m": 26.0, "free_width_m": 0.80, "x_range_m": [25.600, 26.400]},
                    {"name": "door_090", "x_center_m": 32.0, "free_width_m": 0.90, "x_range_m": [31.550, 32.450]},
                ],
            },
            "aisles_8m": {
                "tests": ["R5", "N5", "M2", "M3"],
                "x_range_m": [40.0, 48.0],
                "length_m": 8.0,
                "lanes": [
                    {"name": "aisle_140", "y_center_m": 6.10, "free_width_m": 1.40, "y_range_m": [5.40, 6.80], "pallet_center_xy_m": [44.0, 6.10]},
                    {"name": "aisle_180", "y_center_m": 8.10, "free_width_m": 1.80, "y_range_m": [7.20, 9.00]},
                    {"name": "aisle_250", "y_center_m": 10.65, "free_width_m": 2.50, "y_range_m": [9.40, 11.90]},
                ],
            },
            "shelf_lanes_8m": {
                "tests": ["N3", "R7"],
                "x_range_m": [17.0, 25.0],
                "length_m": 8.0,
                "cart_width_ref_m": 0.46,
                "lanes": [
                    {"name": "lane_086", "y_center_m": -6.03, "free_width_m": 0.86, "side_clearance_m": 0.200, "y_range_m": [-6.46, -5.60]},
                    {"name": "lane_106", "y_center_m": -7.59, "free_width_m": 1.06, "side_clearance_m": 0.300, "y_range_m": [-8.12, -7.06]},
                    {"name": "lane_131", "y_center_m": -9.375, "free_width_m": 1.31, "side_clearance_m": 0.425, "y_range_m": [-10.03, -8.72]},
                ],
            },
            "shelf_front_4m": {
                "tests": ["R2"],
                "x_range_m": [31.0, 35.0],
                "width_m": 4.0,
                "front_face_y_m": -13.00,
                "approach_heading_rad": round(-0.5 * math.pi, 4),
                "free_floor_before_m": 18.0,
                "nose_starts_y_m": {"0.10m": -12.90, "0.20m": -12.80, "0.30m": -12.70},
            },
            "shelf_end_stepout": {
                "tests": ["M4"],
                "shelf_x_range_m": [41.0, 45.0],
                "shelf_y_range_m": [-7.80, -7.00],
                "cart_drive_y_m": -5.50,
                "cart_heading_rad": 0.0,
                "person_stepout_x_m": 45.55,
                "first_visible_ahead_of_nose_m": 2.50,
            },
            "open_aisle_3m": {
                "tests": ["N8", "M7"],
                "x_range_m": [50.0, 58.0],
                "y_range_m": [-12.50, -9.50],
                "y_center_m": -11.00,
                "free_width_m": 3.00,
                "standing_offsets_m": [0.60, 0.70, 0.90, 1.20],
                "single_standing_x_m": 54.00,
                "single_standing_offsets_m": [0.50, 0.20, 0.00],
                "m7_step_in": {
                    "person_x_m": 54.00,
                    "start_y_m": -10.10,
                    "end_y_m": -11.00,
                    "cart_nose_offset_m": 0.43,
                    "trigger_nose_dist_m": {"surge_street_m7_step_in.sdf": 3.00, "surge_street_m7_step_in_2p5.sdf": 2.50},
                    "speed_mps": 1.00,
                    "accel_mps2": 1.25,
                    "half_speed_time_s": 0.40,
                },
            },
        },
        "variants": {
            "surge_street.sdf": "Static hall only (build ONE map here; serves all static N/R tests and localizes all variants).",
            "surge_street_pallet.sdf": "Identical static hall + 1.20x0.80x0.50 m pallet at (44.0, 6.10) blocking aisle_140 (N5).",
            "surge_street_m1_cross.sdf": "2 triggered crossers on free floor: cross_1p0_left (1.0 m/s, x=6.0) and cross_1p4_right (1.4 m/s, x=10.0).",
            "surge_street_m2_m3_aisle250.sdf": "2 triggered people in aisle_250 (y=10.65): oncoming_1p0 (1.0 m/s) and ahead_0p8 (0.8 m/s).",
            "surge_street_m4_shelf_stepout.sdf": "1 triggered person stepping out at shelf_end_f1 corner (x=45.55) visible 2.5 m before cart nose.",
            "surge_street_m5_cross_stop.sdf": "2 triggered crossers on free floor: stop_before_line (stops 0.5 m before y=0 for 5 s) and stop_on_line (stops at y=0 for 5 s).",
            "surge_street_m7_step_in.sdf": "1 person standing at (54.0, -10.10) (0.9 m beside y=-11.0) steps onto (54.0, -11.0) at 1.0 m/s (accel 1.25 m/s^2, half-speed at 0.40 s) when cart true nose is 3.0 m before x=54.0, then stands there.",
            "surge_street_m7_step_in_2p5.sdf": "Same M7 step-in triggered when cart true nose is 2.5 m before x=54.0.",
            "surge_street_n7_door_cross.sdf": "1 triggered person crossing door_090 (x=32.0, y=7.50) at 1.0 m/s when cart is within 3.0 m.",
            "surge_street_n8_standing.sdf": "4 standing people (0.6, 0.7, 0.9, 1.2 m offsets) along 3.0 m aisle_300 & north free corridor (spaced >= 5 m apart).",
            "surge_street_n8_stand_0p5.sdf": "1 standing person alone in open 3.0 m aisle at (54.0, -10.50) (+0.50 m beside centerline).",
            "surge_street_n8_stand_0p2.sdf": "1 standing person alone in open 3.0 m aisle at (54.0, -10.80) (+0.20 m inside lane).",
            "surge_street_n8_stand_0p0.sdf": "1 standing person alone in open 3.0 m aisle at (54.0, -11.00) (0.00 m on centerline).",
        },
    }


def build_variant(variant: str) -> tuple[str, int]:
    if variant == "surge_street":
        return _wrap_surge_world("surge_street", [])

    if variant == "surge_street_realwalls":
        return _wrap_surge_world(
            "surge_street_realwalls",
            [],
            goods_recess_m=REALWALLS_GOODS_RECESS_M,
            post_width_m=REALWALLS_POST_WIDTH_M,
        )

    if variant == "surge_street_pallet":
        return _wrap_surge_world("surge_street_pallet", [_render_aisle_pallet_xml()])

    if variant == "surge_street_m1_cross":
        # Cart drives +X along y=0.0 across free floor (x in [0..12]).
        # Person 1 crosses from left (+Y -> -Y) at 1.0 m/s along x=6.0, triggered when cart is 3.5 m before (6.0, 0.0).
        # Person 2 crosses from right (-Y -> +Y) at 1.4 m/s along x=10.0, triggered when cart is 3.5 m before (10.0, 0.0).
        p1 = _render_surge_person_xml(
            "m1_cross_1p0_left", (6.0, 2.50, 0.0, -0.5 * math.pi),
            ((6.0, 2.50, -0.5 * math.pi, 0.0, 1.00), (6.0, -2.50, -0.5 * math.pi, FINAL_DWELL_S, 1.00)),
            actor_model_dir="human_actor_worker_blue", speed_mps=1.00, truth_id="cross_1p0_left",
            trigger_config={"trigger_distance_m": 3.50, "trigger_target_x_m": 6.0, "trigger_target_y_m": 0.0},
        )
        p2 = _render_surge_person_xml(
            "m1_cross_1p4_right", (10.0, -3.20, 0.0, 0.5 * math.pi),
            ((10.0, -3.20, 0.5 * math.pi, 0.0, 1.40), (10.0, 3.20, 0.5 * math.pi, FINAL_DWELL_S, 1.40)),
            actor_model_dir="human_actor_worker_olive", speed_mps=1.40, truth_id="cross_1p4_right",
            trigger_config={"trigger_distance_m": 3.50, "trigger_target_x_m": 10.0, "trigger_target_y_m": 0.0},
        )
        return _wrap_surge_world("surge_street_m1_cross", [p1, p2])

    if variant == "surge_street_m2_m3_aisle250":
        # aisle_250: x in [40.0, 48.0], y in [9.40, 11.90], center y = 10.65.
        # M2 oncoming: starts at (47.5, 11.20) facing -X, walks at 1.0 m/s when cart is within 7.5 m of (47.5, 10.65).
        # M3 ahead: starts at (42.5, 10.20) facing +X, walks at 0.8 m/s when cart is within 3.5 m of (42.5, 10.65).
        p_oncoming = _render_surge_person_xml(
            "m2_oncoming_aisle250", (47.50, 11.20, 0.0, math.pi),
            ((47.50, 11.20, math.pi, 0.0, 1.00), (39.00, 11.20, math.pi, FINAL_DWELL_S, 1.00)),
            actor_model_dir="human_actor_worker_slate", speed_mps=1.00, truth_id="m2_oncoming",
            trigger_config={"trigger_distance_m": 7.50, "trigger_target_x_m": 47.50, "trigger_target_y_m": 10.65},
        )
        p_ahead = _render_surge_person_xml(
            "m3_ahead_aisle250", (42.50, 10.20, 0.0, 0.0),
            ((42.50, 10.20, 0.0, 0.0, 0.80), (49.50, 10.20, 0.0, FINAL_DWELL_S, 0.80)),
            actor_model_dir="human_actor_worker_hivis", speed_mps=0.80, truth_id="m3_ahead",
            trigger_config={"trigger_distance_m": 3.50, "trigger_target_x_m": 42.50, "trigger_target_y_m": 10.65},
        )
        return _wrap_surge_world("surge_street_m2_m3_aisle250", [p_oncoming, p_ahead])

    if variant == "surge_street_m4_shelf_stepout":
        # shelf_end_f1: x in [41.0, 45.0], y in [-7.80, -7.00].
        # Cart drives +X along y = -5.50. Person hides behind shelf at (45.55, -8.35) and steps out +Y at 1.2 m/s,
        # triggered when cart center reaches within 3.30 m of (45.55, -5.50) -> emerges past y=-7.00 ~2.5 m ahead of nose.
        p_step = _render_surge_person_xml(
            "m4_shelf_stepout", (45.55, -8.35, 0.0, 0.5 * math.pi),
            ((45.55, -8.35, 0.5 * math.pi, 0.0, 1.20), (45.55, -4.00, 0.5 * math.pi, FINAL_DWELL_S, 1.20)),
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20, truth_id="m4_stepout",
            trigger_config={"trigger_distance_m": 3.30, "trigger_target_x_m": 45.55, "trigger_target_y_m": -5.50},
        )
        return _wrap_surge_world("surge_street_m4_shelf_stepout", [p_step])

    if variant == "surge_street_m5_cross_stop":
        # Cart drives +X along y = 0.0 (free floor) or y = 0.0 from x = 0.0 to 12.0.
        # Person A (x=5.5): crosses from y=+2.4, stops at y=+0.50 (0.5 m before cart centerline) for 5.0 s, then walks on.
        # Person B (x=10.0): crosses from y=-2.4, stops at y=0.00 (on cart centerline) for 5.0 s, then walks on.
        p_before = _render_surge_person_xml(
            "m5_stop_before_line", (5.50, 2.40, 0.0, -0.5 * math.pi),
            (
                (5.50, 2.40, -0.5 * math.pi, 0.0, 1.00),
                (5.50, 0.50, -0.5 * math.pi, 5.0, 1.00),
                (5.50, -2.40, -0.5 * math.pi, FINAL_DWELL_S, 1.00),
            ),
            actor_model_dir="human_actor_worker_blue", speed_mps=1.00, truth_id="m5_stop_before_0p5",
            trigger_config={"trigger_distance_m": 4.00, "trigger_target_x_m": 5.50, "trigger_target_y_m": 0.0},
        )
        p_on = _render_surge_person_xml(
            "m5_stop_on_line", (10.00, -2.40, 0.0, 0.5 * math.pi),
            (
                (10.00, -2.40, 0.5 * math.pi, 0.0, 1.00),
                (10.00, 0.00, 0.5 * math.pi, 5.0, 1.00),
                (10.00, 2.40, 0.5 * math.pi, FINAL_DWELL_S, 1.00),
            ),
            actor_model_dir="human_actor_worker_olive", speed_mps=1.00, truth_id="m5_stop_on_line",
            trigger_config={"trigger_distance_m": 4.50, "trigger_target_x_m": 10.00, "trigger_target_y_m": 0.0},
        )
        return _wrap_surge_world("surge_street_m5_cross_stop", [p_before, p_on])

    if variant == "surge_street_n7_door_cross":
        # Cart drives +Y through door_090 at x=32.0, y=7.50.
        # Person crosses across doorway just north of threshold (y=8.10) at 1.0 m/s when cart is within 3.0 m of (32.0, 7.50).
        p_door = _render_surge_person_xml(
            "n7_door_crosser", (30.20, 8.10, 0.0, 0.0),
            ((30.20, 8.10, 0.0, 0.0, 1.00), (33.80, 8.10, 0.0, FINAL_DWELL_S, 1.00)),
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.00, truth_id="n7_door_crosser",
            trigger_config={"trigger_distance_m": 3.00, "trigger_target_x_m": 32.0, "trigger_target_y_m": 7.50},
        )
        return _wrap_surge_world("surge_street_n7_door_cross", [p_door])

    if variant == "surge_street_n8_standing":
        # 4 standing people at 0.60, 0.70, 0.90, 1.20 m beside the centerline in the 3.0 m aisle (y_center=-11.00)
        # and spacious spine so each offset can be tested cleanly without mutual interference.
        # In aisle_300 (x in [50..58], y in [-12.50, -9.50], center y = -11.00):
        #   n8_stand_0p6 @ (52.50, -11.00 + 0.60 = -10.40)
        #   n8_stand_0p7 @ (56.50, -11.00 - 0.70 = -11.70)
        # And in the wide spine (y_center = 0.0, clear corridor):
        #   n8_stand_0p9 @ (20.00, +0.90)
        #   n8_stand_1p2 @ (26.00, -1.20)
        people = [
            _render_static_standing_person_xml("n8_stand_0p6", (52.50, -10.40, 0.0, math.pi), actor_model_dir="human_actor_worker_hivis", truth_id="n8_stand_0p6"),
            _render_static_standing_person_xml("n8_stand_0p7", (56.50, -11.70, 0.0, math.pi), actor_model_dir="human_actor_worker_blue", truth_id="n8_stand_0p7"),
            _render_static_standing_person_xml("n8_stand_0p9", (20.00, 0.90, 0.0, math.pi), actor_model_dir="human_actor_worker_olive", truth_id="n8_stand_0p9"),
            _render_static_standing_person_xml("n8_stand_1p2", (26.00, -1.20, 0.0, math.pi), actor_model_dir="human_actor_worker_slate", truth_id="n8_stand_1p2"),
        ]
        return _wrap_surge_world("surge_street_n8_standing", people)

    if variant in ("surge_street_m7_step_in", "surge_street_m7_step_in_2p5"):
        # Open 3.0 m aisle: x in [50..58], y in [-12.50, -9.50], center line y = -11.00.
        # Person stands at (54.0, -10.10) (0.90 m beside line) facing across aisle (-Y).
        # Triggered when cart's true nose (base_link + 0.43 m) is 3.0 m (or 2.5 m) before x=54.0,
        # using vertical segment across the aisle at x=54.0 so lateral cart offset does not shift trigger x.
        # accel_mps2=1.25 reaches half speed (0.5 m/s) at 0.40 s (within real 0.3..0.5 s ramp).
        nose_dist_m = 3.00 if variant == "surge_street_m7_step_in" else 2.50
        trig_dist_m = nose_dist_m + 0.43
        p_m7 = _render_surge_person_xml(
            "m7_step_in_person",
            (54.00, -10.10, 0.0, -0.5 * math.pi),
            (
                (54.00, -10.10, -0.5 * math.pi, 0.0, 1.00),
                (54.00, -11.00, -0.5 * math.pi, FINAL_DWELL_S, 1.00),
            ),
            actor_model_dir="human_actor_worker_blue",
            speed_mps=1.00,
            accel_mps2=1.25,
            decel_mps2=2.00,
            truth_id="m7_step_in",
            trigger_config={
                "trigger_distance_m": trig_dist_m,
                "trigger_line_xy": (54.00, -12.50, 54.00, -9.50),
                "trigger_line_is_segment": True,
            },
        )
        return _wrap_surge_world(variant, [p_m7])

    if variant in ("surge_street_n8_stand_0p5", "surge_street_n8_stand_0p2", "surge_street_n8_stand_0p0"):
        offset_map = {
            "surge_street_n8_stand_0p5": (0.50, "n8_stand_0p5", "human_actor_worker_hivis"),
            "surge_street_n8_stand_0p2": (0.20, "n8_stand_0p2", "human_actor_worker_blue"),
            "surge_street_n8_stand_0p0": (0.00, "n8_stand_0p0", "human_actor_worker_olive"),
        }
        off_y, tid, look = offset_map[variant]
        p_stand = _render_static_standing_person_xml(
            tid, (54.00, -11.00 + off_y, 0.0, math.pi), actor_model_dir=look, truth_id=tid,
        )
        return _wrap_surge_world(variant, [p_stand])

    raise ValueError(f"Unknown surge_street variant: {variant}")


ALL_VARIANTS: tuple[str, ...] = (
    "surge_street",
    "surge_street_pallet",
    "surge_street_m1_cross",
    "surge_street_m2_m3_aisle250",
    "surge_street_m4_shelf_stepout",
    "surge_street_m5_cross_stop",
    "surge_street_m7_step_in",
    "surge_street_m7_step_in_2p5",
    "surge_street_n7_door_cross",
    "surge_street_n8_standing",
    "surge_street_n8_stand_0p5",
    "surge_street_n8_stand_0p2",
    "surge_street_n8_stand_0p0",
)


COMPANION_VARIANTS: tuple[str, ...] = (
    "surge_street_realwalls",
)


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate SURGE single-hall benchmark worlds (surge_street*.sdf).")
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "surge"
    parser.add_argument("--out-dir", type=Path, default=default_out)
    parser.add_argument("--variant", choices=("all",) + ALL_VARIANTS + COMPANION_VARIANTS, default="all")
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    targets = (ALL_VARIANTS + COMPANION_VARIANTS) if args.variant == "all" else (args.variant,)
    nblobs_ref = 0
    for v in targets:
        sdf, nblobs = build_variant(v)
        if v == "surge_street":
            nblobs_ref = nblobs
        out_path = args.out_dir / f"{v}.sdf"
        out_path.write_text(sdf, encoding="utf-8")
        print(f"Wrote {out_path.name} ({len(sdf)} bytes)")

    if args.variant in ("all", "surge_street"):
        manifest = build_stations_manifest(nblobs_ref)
        mpath = args.out_dir / "surge_street_stations.json"
        mpath.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        print(f"Wrote {mpath.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
