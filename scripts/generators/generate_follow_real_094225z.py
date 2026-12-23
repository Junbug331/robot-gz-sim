#!/usr/bin/env python3
"""Generate realistic 094225Z Smart-Cart camera-follow corridor worlds at 3 walking speeds.

Derived from the real recording sensor_recording_20261223T094225Z_follow_camera_back_and_forth
and Smart-Cart's extracted person_path.csv:
  - worker_follow_real_094225z_slow_0p8.sdf   (0.80 m/s slow walk + slow turns, exact recording pace)
  - worker_follow_real_094225z_normal_1p2.sdf (1.20 m/s normal walk + smooth human ~2.1-2.5 s 180 deg turns)
  - worker_follow_real_094225z_brisk_1p6.sdf  (1.60 m/s brisk walk + quick human ~2.1 s 180 deg turns)

Key realism elements (zero changes to any existing world or actor):
  1. Dark near-gray worker actor (human_actor_worker_dark_gray: 1.76 m, standard width, dark sweater + jeans)
     whose low-saturation fabric exhibits real AWB hue sensitivity when bright overhead LED panels uncover.
  2. Corridor ceiling at z = 3.25 m with a lamp-free west stretch (x < 6.5 m, steady warm room balance)
     and bright emissive ceiling LED troffer panels at x = 8.40 m and x = 11.60 m (y = -0.10 m, z = 3.24 m),
     matching the exact 3D line-of-sight uncovering geometry above the worker's head at Stop 1 (x_cart ~ 5.1 m)
     and Stop 2 (x_cart ~ 5.3 m). Driven purely by scene pixels via FisheyeCameraPlugin's CameraAutoExposureAwb
     (opt-in launch arg camera_4_ae_awb_config:=/opt/gazebo_sim/models/trolley_cart/camera4_ae_awb.yaml).
  3. Ankle/shoe LiDAR leg colliders sized to real STL-27L recordings (leg radius 0.085 m -> ~0.17 m cluster,
     hip half-separation 0.165 m -> 0.33-0.38 m two-leg stride spacing) scoped exclusively to these worlds.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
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
import worker_follow_realistic_scenes as realistic  # noqa: E402
import worker_follow_world_gen as base  # noqa: E402

HALL_BOUNDS_XY = (-6.5, 13.5, -2.6, 2.6)
CORRIDOR_CEILING_Z_M = 3.25
WALL_H_M = 3.25
LOCK_DWELL_S = 15.0
FINAL_DWELL_S = 600.0

# Real STL-27L leg returns at z = 0.135 m: single leg median 0.176 m, two-leg spacing median 0.376 m.
REAL_LEG_RADIUS_M = 0.085
REAL_HIP_HALF_SEP_Y_M = 0.165

# Recessed bright office ceiling LED troffer panels (600x1400 mm class) at z = 3.24 m.
# West bay (x < 6.5 m) intentionally has no bright overhead troffers so the west stretch stays steady.
CEILING_LED_PANELS: tuple[tuple[str, float, float, float, float], ...] = (
    ("ceiling_led_panel_east_1", 8.40, -0.10, 1.40, 0.70),
    ("ceiling_led_panel_east_2", 11.60, -0.10, 1.40, 0.70),
)


@dataclass(frozen=True)
class SpeedPreset:
    key: str
    world_name: str
    walk_speed_mps: float
    turn_speed_mps: float
    corner_radius_m: float
    accel_mps2: float
    decel_mps2: float
    start_dwell_s: float
    note: str


SPEED_PRESETS: tuple[SpeedPreset, ...] = (
    SpeedPreset(
        key="slow_0p8",
        world_name="worker_follow_real_094225z_slow_0p8",
        walk_speed_mps=0.80,
        turn_speed_mps=0.65,
        corner_radius_m=0.45,
        accel_mps2=1.4,
        decel_mps2=1.6,
        start_dwell_s=LOCK_DWELL_S,
        note="Exact 094225Z slow pace (0.80 m/s straight, 0.65 m/s slow 180-deg arcs around cart).",
    ),
    SpeedPreset(
        key="normal_1p2",
        world_name="worker_follow_real_094225z_normal_1p2",
        walk_speed_mps=1.20,
        turn_speed_mps=1.15,
        corner_radius_m=0.55,
        accel_mps2=2.0,
        decel_mps2=2.0,
        start_dwell_s=LOCK_DWELL_S,
        note="Normal human walking pace (1.20 m/s straight, ~2.5 s smooth 180-deg arcs).",
    ),
    SpeedPreset(
        key="brisk_1p6",
        world_name="worker_follow_real_094225z_brisk_1p6",
        walk_speed_mps=1.60,
        turn_speed_mps=1.45,
        corner_radius_m=0.60,
        accel_mps2=2.4,
        decel_mps2=2.4,
        start_dwell_s=LOCK_DWELL_S,
        note="Brisk human walking pace (1.60 m/s straight, ~2.1 s quick 180-deg arcs).",
    ),
)


def _build_094225z_waypoints(preset: SpeedPreset) -> tuple[tuple[float, float, float, float, float], ...]:
    """Return 5-tuple (x, y, yaw_rad, dwell_s, seg_speed_mps) matching the 5-turn 094225Z corridor walk."""
    v = preset.walk_speed_mps
    vt = preset.turn_speed_mps
    # Format: (x, y, dwell_s, seg_speed_mps) — segment yaw computed from consecutive points.
    raw: list[tuple[float, float, float, float]] = [
        (1.25, -0.09, preset.start_dwell_s, v),
        # Leg 1: east through warm west stretch (x < 4.5) into bright ceiling lamp (x = 8.4)
        (11.10, -0.25, 0.0, v),
        # Turn 1: 180-deg left arc around cart (~x = 9.5)
        (10.65, 0.70, 0.0, vt),
        (9.50, 1.12, 0.0, vt),
        (8.40, 0.70, 0.0, vt),
        (7.55, 0.12, 0.0, vt),
        # Leg 2: west back into warm west stretch
        (-1.90, 0.22, 0.0, v),
        # Turn 2: 180-deg left arc around cart (~x = -0.5)
        (-1.40, -0.65, 0.0, vt),
        (-0.45, -1.12, 0.0, vt),
        (0.55, -0.75, 0.0, vt),
        (1.45, -0.14, 0.0, vt),
        # Leg 3: east second pass into the SAME bright ceiling lamp (Stop 2 location)
        (7.80, -0.24, 0.0, v),
        # Turn 3: 180-deg left arc around cart (~x = 5.7)
        (7.00, 0.55, 0.0, vt),
        (5.85, 0.88, 0.0, vt),
        (4.80, 0.55, 0.0, vt),
        (3.85, 0.16, 0.0, vt),
        # Leg 4: west
        (-1.65, 0.35, 0.0, v),
        # Turn 4: 180-deg left arc around cart (~x = -0.1)
        (-1.25, -0.55, 0.0, vt),
        (-0.15, -1.02, 0.0, vt),
        (0.95, -0.65, 0.0, vt),
        (1.85, -0.22, 0.0, vt),
        # Leg 5: east third pass toward ceiling lamp
        (6.55, -0.14, 0.0, v),
        # Turn 5: 180-deg left arc around cart (~x = 5.0)
        (5.95, 0.55, 0.0, vt),
        (4.90, 0.90, 0.0, vt),
        (4.05, 0.45, 0.0, vt),
        (3.45, 0.08, 0.0, vt),
        # Leg 6: final west leg to end stand
        (-4.15, -0.09, FINAL_DWELL_S, v),
    ]
    out: list[tuple[float, float, float, float, float]] = []
    for idx, (x, y, dwell, spd) in enumerate(raw):
        if idx + 1 < len(raw):
            nx, ny = raw[idx + 1][0], raw[idx + 1][1]
            yaw = math.atan2(ny - y, nx - x)
        else:
            px, py = raw[idx - 1][0], raw[idx - 1][1]
            yaw = math.atan2(y - py, x - px)
        out.append((x, y, yaw, dwell, spd))
    return tuple(out)


def _render_ceiling_led_panels_xml() -> str:
    vis_parts: list[str] = []
    for name, cx, cy, sx, sy in CEILING_LED_PANELS:
        # Flush recessed ceiling LED troffer (pure bright white emissive surface + thin aluminum frame).
        vis_parts.append(
            f'        <visual name="{name}_frame"><pose>{cx:.3f} {cy:.3f} {CORRIDOR_CEILING_Z_M - 0.008:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{sx + 0.06:.3f} {sy + 0.06:.3f} 0.016</size></box></geometry>'
            f'<material><ambient>0.72 0.74 0.76 1</ambient><diffuse>0.76 0.78 0.80 1</diffuse></material></visual>'
        )
        vis_parts.append(
            f'        <visual name="{name}_diffuser"><pose>{cx:.3f} {cy:.3f} {CORRIDOR_CEILING_Z_M - 0.014:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} 0.010</size></box></geometry>'
            f'<material><ambient>1.0 1.0 1.0 1</ambient><diffuse>1.0 1.0 1.0 1</diffuse>'
            f'<emissive>1.0 1.0 1.0 1</emissive><specular>0.0 0.0 0.0 1</specular></material></visual>'
        )
    return f"""    <model name="corridor_ceiling_led_panels">
      <static>true</static>
      <link name="panels">
{chr(10).join(vis_parts)}
      </link>
    </model>"""


def _render_094225z_person_xml(
    preset: SpeedPreset,
    waypoints: tuple[tuple[float, float, float, float, float], ...],
) -> str:
    actor_dir = "human_actor_worker_dark_gray"
    spec = ACTOR_VARIANT_BY_DIR[actor_dir]
    scale = spec.sdf_scale
    z_off = spec.actor_z_offset_m

    x0, y0, yaw0, _, _ = waypoints[0]
    z0 = 0.0
    wp_lines = [
        f"        <waypoint>{wp[0]:.3f} {wp[1]:.3f} {wp[2]:.4f} {wp[3]:.2f} {wp[4]:.3f}</waypoint>"
        for wp in waypoints
    ]

    left_leg = base._limb_link_xml(
        "left_leg", REAL_HIP_HALF_SEP_Y_M, base.HIP_Z_M,
        REAL_LEG_RADIUS_M, base.LEG_LENGTH_M, base.TRACKED_WORKER_LOOK.pants_rgba, 11.0,
        include_visual=False,
    )
    right_leg = base._limb_link_xml(
        "right_leg", -REAL_HIP_HALF_SEP_Y_M, base.HIP_Z_M,
        REAL_LEG_RADIUS_M, base.LEG_LENGTH_M, base.TRACKED_WORKER_LOOK.pants_rgba, 11.0,
        include_visual=False,
    )
    left_arm = base._limb_link_xml(
        "left_arm", base.SHOULDER_HALF_SEP_Y_M, base.SHOULDER_Z_M,
        base.ARM_RADIUS_M, base.ARM_LENGTH_M, base.TRACKED_WORKER_LOOK.shirt_rgba, 4.0,
        include_visual=False,
    )
    right_arm = base._limb_link_xml(
        "right_arm", -base.SHOULDER_HALF_SEP_Y_M, base.SHOULDER_Z_M,
        base.ARM_RADIUS_M, base.ARM_LENGTH_M, base.TRACKED_WORKER_LOOK.shirt_rgba, 4.0,
        include_visual=False,
    )
    joints = "\n".join([
        base._revolute_joint_xml("left_hip_joint", "left_leg", 0.70),
        base._revolute_joint_xml("right_hip_joint", "right_leg", 0.70),
        base._revolute_joint_xml("left_shoulder_joint", "left_arm", 0.70),
        base._revolute_joint_xml("right_shoulder_joint", "right_arm", 0.70),
    ])

    walk_uri = f"file:///opt/gazebo_sim/models/{actor_dir}/walk.dae"
    stand_uri = f"file:///opt/gazebo_sim/models/{actor_dir}/stand.dae"
    actor_z = z0 + z_off
    actor_xml = f"""    <actor name="walking_worker_actor">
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

    return f"""    <model name="walking_worker">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x0:.3f} {y0:.3f} {z0:.3f} 0 0 {yaw0:.4f}</pose>
      <link name="torso">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 {base.TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <mass>40.00</mass>
          <inertia><ixx>1.6000</ixx><iyy>1.6000</iyy><izz>0.6500</izz></inertia>
        </inertial>
        <collision name="torso_col">
          <pose>0 0 {base.TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{base.TORSO_RADIUS_M:.3f}</radius><length>{base.TORSO_LENGTH_M:.3f}</length></cylinder></geometry>
        </collision>
        <collision name="head_col">
          <pose>0 0 {base.HEAD_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{base.HEAD_RADIUS_M:.3f}</radius></sphere></geometry>
        </collision>
      </link>
{left_leg}
{right_leg}
{left_arm}
{right_arm}
{joints}
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{preset.walk_speed_mps:.3f}</speed_mps>
        <stride_length_m>{base.STRIDE_LENGTH_M:.2f}</stride_length_m>
        <max_leg_swing_rad>{base.MAX_LEG_SWING_RAD:.2f}</max_leg_swing_rad>
        <max_arm_swing_rad>{base.MAX_ARM_SWING_RAD:.2f}</max_arm_swing_rad>
        <corner_radius_m>{preset.corner_radius_m:.3f}</corner_radius_m>
        <accel_mps2>{preset.accel_mps2:.3f}</accel_mps2>
        <decel_mps2>{preset.decel_mps2:.3f}</decel_mps2>
        <update_rate_hz>100.0</update_rate_hz>
        <actor_z_offset_m>0.0000</actor_z_offset_m>
        <actor_nominal_walk_speed_mps>1.20</actor_nominal_walk_speed_mps>
        <z_m>0.00</z_m>
        <loop>false</loop>
        <publish_truth>true</publish_truth>
        <truth_id>target_worker</truth_id>
        <truth_role>target</truth_role>
{chr(10).join(wp_lines)}
      </plugin>
    </model>

{actor_xml}"""


def _corridor_walls_xml() -> str:
    x0, x1, y0, y1 = HALL_BOUNDS_XY
    verts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    dado_h, stripe_h = 1.35, 0.08
    upper_h = WALL_H_M - dado_h - stripe_h
    upper_cz = dado_h + stripe_h + 0.5 * upper_h
    dado_rgba = "0.46 0.48 0.50 1"
    stripe_rgba = "0.22 0.34 0.48 1"
    upper_rgba = "0.62 0.64 0.66 1"
    parts: list[str] = []
    wt = base.WALL_THICK_M
    for i in range(4):
        ax, ay = verts[i]
        bx, by = verts[(i + 1) % 4]
        dx, dy = bx - ax, by - ay
        length = math.hypot(dx, dy)
        tx, ty = dx / length, dy / length
        nx_out, ny_out = ty, -tx
        wcx = 0.5 * (ax + bx) + nx_out * (0.5 * wt)
        wcy = 0.5 * (ay + by) + ny_out * (0.5 * wt)
        yaw = math.atan2(dy, dx)
        sx = length + 2.0 * wt
        parts.append(base._col_box_xml(f"wall_{i:02d}_col", wcx, wcy, 0.5 * WALL_H_M, sx, wt, WALL_H_M, yaw=yaw))
        parts.append(base._vis_box_xml(f"wall_{i:02d}_dado", wcx, wcy, 0.5 * dado_h, sx, wt, dado_h, dado_rgba, yaw=yaw))
        parts.append(base._vis_box_xml(f"wall_{i:02d}_stripe", wcx, wcy, dado_h + 0.5 * stripe_h, sx, wt, stripe_h, stripe_rgba, yaw=yaw))
        parts.append(base._vis_box_xml(f"wall_{i:02d}_upper", wcx, wcy, upper_cz, sx, wt, upper_h, upper_rgba, yaw=yaw))
    return f"""    <model name="corridor_094225z_walls">
      <static>true</static>
      <link name="walls">
{chr(10).join(parts)}
      </link>
    </model>"""


def build_world(preset: SpeedPreset) -> tuple[str, dict]:
    x0, x1, y0, y1 = HALL_BOUNDS_XY
    waypoints = _build_094225z_waypoints(preset)
    ceiling_xml = render_warehouse_ceiling_xml(
        x0 - 0.5, x1 + 0.5, y0 - 0.5, y1 + 0.5, CORRIDOR_CEILING_Z_M,
        ambient_rgba=REALISTIC_LIT_CEILING_AMBIENT,
        diffuse_rgba=REALISTIC_LIT_CEILING_DIFFUSE,
    )
    blobs = generate_sparse_ceiling_blobs(
        x0 + 0.2, x1 - 0.2, y0 + 0.2, y1 - 0.2, CORRIDOR_CEILING_Z_M,
        min_dist_m=1.05, margin_m=0.50, seed=2026122301,
        exclude_boxes=((7.4, 9.4, -0.8, 0.6), (10.6, 12.6, -0.8, 0.6)),
    )
    blobs_xml = render_ceiling_blobs_xml(blobs)
    led_panels_xml = _render_ceiling_led_panels_xml()
    walls_xml = _corridor_walls_xml()
    person_xml = _render_094225z_person_xml(preset, waypoints)

    # Matte indoor corridor lighting: walls/ceiling/floor stay around RGB 110..175 in raw render
    # (never clipping >= 235), so ONLY the emissive ceiling LED panels drive pixel-based AE/AWB jumps.
    lights_xml = """    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>4 0 12 0 0 0</pose>
      <diffuse>0.34 0.34 0.32 1</diffuse>
      <specular>0.04 0.04 0.04 1</specular>
      <direction>-0.20 0.18 -0.96</direction>
    </light>
    <light type="point" name="west_corridor_light">
      <cast_shadows>false</cast_shadows>
      <pose>1.00 0.00 3.05 0 0 0</pose>
      <diffuse>0.30 0.29 0.27 1</diffuse>
      <specular>0.03 0.03 0.03 1</specular>
      <attenuation><range>18</range><constant>0.60</constant><linear>0.05</linear><quadratic>0.003</quadratic></attenuation>
    </light>
    <light type="point" name="east_led_panel_1_light">
      <cast_shadows>false</cast_shadows>
      <pose>8.40 -0.10 3.05 0 0 0</pose>
      <diffuse>0.42 0.45 0.48 1</diffuse>
      <specular>0.06 0.06 0.06 1</specular>
      <attenuation><range>16</range><constant>0.45</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>
    <light type="point" name="east_led_panel_2_light">
      <cast_shadows>false</cast_shadows>
      <pose>11.60 -0.10 3.05 0 0 0</pose>
      <diffuse>0.40 0.43 0.46 1</diffuse>
      <specular>0.06 0.06 0.06 1</specular>
      <attenuation><range>16</range><constant>0.48</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""

    sdf = f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/generate_follow_real_094225z.py ({preset.world_name}); edit the generator, not this file. -->
<sdf version="1.9">
  <world name="{preset.world_name}">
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
      <ambient>0.40 0.40 0.40 1</ambient>
      <background>0.38 0.40 0.42 1</background>
      <grid>false</grid>
    </scene>

{lights_xml}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          <material><ambient>0.42 0.43 0.45 1</ambient><diffuse>0.46 0.47 0.49 1</diffuse><specular>0.06 0.06 0.06 1</specular></material>
        </visual>
      </link>
    </model>

{ceiling_xml}

{blobs_xml}

{led_panels_xml}

{walls_xml}

{person_xml}
  </world>
</sdf>
"""

    meta = {
        "schema_version": 2,
        "scene": f"real_094225z_{preset.key}",
        "world": f"{preset.world_name}.sdf",
        "source_recording": "sensor_recording_20261223T094225Z_follow_camera_back_and_forth",
        "note": preset.note,
        "robot_start_pose": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0},
        "recommended_launch_args": {
            "enable_cameras": "true",
            "camera_width": 1920,
            "camera_height": 1080,
            "camera_fps": 30,
            "camera_4_ae_awb_config": "/opt/gazebo_sim/models/trolley_cart/camera4_ae_awb.yaml",
            "camera_4_image_circle_radius_px": 920.0,
            "camera_4_barrel_rim_outer_px": 0.0,
            "camera_4_barrel_rim_gain": 0.0,
            "camera_4_natural_vignette_strength": 0.04,
            "lidar_stray_min_range_m": 3.0,
        },
        "corridor": {
            "bounds_xy_m": list(HALL_BOUNDS_XY),
            "ceiling_z_m": CORRIDOR_CEILING_Z_M,
            "west_lamp_free_x_max_m": 6.5,
            "ceiling_led_panels": [
                {"name": n, "x_m": x, "y_m": y, "z_m": CORRIDOR_CEILING_Z_M - 0.014, "size_x_m": sx, "size_y_m": sy}
                for n, x, y, sx, sy in CEILING_LED_PANELS
            ],
        },
        "speed_mps": preset.walk_speed_mps,
        "turn_speed_mps": preset.turn_speed_mps,
        "corner_radius_m": preset.corner_radius_m,
        "people": [
            {
                "id": "target_worker",
                "role": "target",
                "actor": "human_actor_worker_dark_gray",
                "height_m": 1.76,
                "leg_collider_radius_m": REAL_LEG_RADIUS_M,
                "hip_half_sep_y_m": REAL_HIP_HALF_SEP_Y_M,
            }
        ],
        "truth_channel": realistic.TRUTH_NOTE,
        "ceiling": {
            "z_m": CORRIDOR_CEILING_Z_M,
            "blob_count": len(blobs),
            "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M,
            "lit_ceiling": True,
        },
    }
    return sdf, meta


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate 094225Z camera-follow realism worlds (3 speeds).")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path(__file__).resolve().parents[2] / "worlds" / "human_interaction",
        help="Output directory for generated .sdf and _route.json files.",
    )
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    for preset in SPEED_PRESETS:
        sdf, meta = build_world(preset)
        sdf_path = args.out_dir / f"{preset.world_name}.sdf"
        meta_path = args.out_dir / f"{preset.world_name}_route.json"
        sdf_path.write_text(sdf, encoding="utf-8")
        meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
        print(
            f"Generated {sdf_path.name} ({len(sdf)} bytes, speed={preset.walk_speed_mps:.2f} m/s, "
            f"turn={preset.turn_speed_mps:.2f} m/s, blobs={meta['ceiling']['blob_count']})"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
