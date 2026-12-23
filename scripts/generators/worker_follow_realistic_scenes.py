#!/usr/bin/env python3
"""Modular realistic Smart-Cart worker-follow scenes (F1-F4, E8, E1, E2, E6, E7, E9, S6).

Separated from worker_follow_suite_gen.py so stock baseline scenes (S1, S4, S5, E3, E4,
bend_90_inside_obstacle) remain 100% byte-identical while new realistic scenarios use:
  - Diverse, realistically proportioned offline human actors (1.63-1.84 m, natural
    standing pose, full-length trousers, high-vis safety vest, E7 similar-clothes and
    same-uniform non-twin pairs).
  - Realistic lit industrial ceiling (light-grey in color camera_4, below IR knee in camera_0).
  - Rounded C1 circular-arc corners (r = 0.8-1.0 m), smooth start/stop accel/decel,
    speed-matched walking animation (zero foot sliding up to 1.8+ m/s), 100 Hz plugin sync,
    and deterministic cart-position/yaw-rate event triggers for meetings (E2, E9, S6).
"""

from __future__ import annotations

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

LOCK_DWELL_S = 15.0
FINAL_DWELL_S = 600.0
WALL_H_M = 3.60
WALL_T_M = base.WALL_THICK_M
CEILING_Z_M = base.CEILING_Z_M

REALISTIC_SCENES: tuple[str, ...] = (
    "f1_fast_straight",
    "f2_fast_speed_change",
    "f3_open_weave",
    "f4_fast_s_corners",
    "s2_corner_120",
    "s2_post_near_corner",
    "s3_oncoming_passer",
    "e1_stop_in_turn",
    "e8_s_bend",
    "e1_abrupt_stop",
    "e2_brief_passer",
    "e6_uturn_pass",
    "e7_similar_overtake",
    "e7_uniform_overtake",
    "e9_turn_stepin",
    "s6_round_trip",
    "e10_close_pass_right",
    "e11_stop_ahead_offset",
    "e11_stop_ahead_center",
    "e12_long_loss_5s",
    "e12_long_loss_10s",
    "e13_bend_straight",
    "e13_bend_side90",
    "e14_crouch_aside",
    "e15_close_pass_human_turn",
)

TRUTH_NOTE = (
    "GZ_GROUND_TRUTH tcp://127.0.0.1:(26595+100*slot) (--expose-ground-truth) people[] + "
    "sim_ready + contact_monitor_hb_seq / wc_monitor_hb_seq; scoring only, never tracker input."
)


def _polygon_walls_xml(model_name: str, verts_ccw: list[tuple[float, float]]) -> str:
    n = len(verts_ccw)
    is_convex = [
        ((verts_ccw[i][0] - verts_ccw[(i - 1) % n][0]) * (verts_ccw[(i + 1) % n][1] - verts_ccw[i][1])
         - (verts_ccw[i][1] - verts_ccw[(i - 1) % n][1]) * (verts_ccw[(i + 1) % n][0] - verts_ccw[i][0])) > 0.0
        for i in range(n)
    ]
    dado_h, stripe_h = 1.50, 0.10
    upper_h = WALL_H_M - dado_h - stripe_h
    upper_cz = dado_h + stripe_h + 0.5 * upper_h
    dado_rgba, stripe_rgba, upper_rgba = "0.58 0.60 0.63 1", "0.18 0.36 0.58 1", "0.80 0.82 0.85 1"
    parts: list[str] = []
    for i in range(n):
        x0, y0 = verts_ccw[i]
        x1, y1 = verts_ccw[(i + 1) % n]
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        tx, ty = dx / length, dy / length
        nx_out, ny_out = ty, -tx
        pad_s = WALL_T_M if is_convex[i] else 0.0
        pad_e = WALL_T_M if is_convex[(i + 1) % n] else 0.0
        mid_shift = 0.5 * (pad_e - pad_s)
        wcx = 0.5 * (x0 + x1) + tx * mid_shift + nx_out * (0.5 * WALL_T_M)
        wcy = 0.5 * (y0 + y1) + ty * mid_shift + ny_out * (0.5 * WALL_T_M)
        yaw = math.atan2(dy, dx)
        sx, sy = length + pad_s + pad_e, WALL_T_M
        parts.append(base._col_box_xml(f"wall_{i:02d}_col", wcx, wcy, 0.5 * WALL_H_M, sx, sy, WALL_H_M, yaw=yaw))
        parts.append(base._vis_box_xml(f"wall_{i:02d}_dado", wcx, wcy, 0.5 * dado_h, sx, sy, dado_h, dado_rgba, yaw=yaw))
        parts.append(base._vis_box_xml(f"wall_{i:02d}_stripe", wcx, wcy, dado_h + 0.5 * stripe_h, sx, sy, stripe_h, stripe_rgba, yaw=yaw))
        parts.append(base._vis_box_xml(f"wall_{i:02d}_upper", wcx, wcy, upper_cz, sx, sy, upper_h, upper_rgba, yaw=yaw))
    return f"""    <model name="{model_name}">
      <static>true</static>
      <link name="walls">
{chr(10).join(parts)}
      </link>
    </model>"""


def _rect_verts(x0: float, x1: float, y0: float, y1: float) -> list[tuple[float, float]]:
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def _render_realistic_person_xml(
    model_name: str,
    pose_xyz_yaw: tuple[float, float, float, float],
    waypoints: tuple[tuple, ...],
    *,
    actor_model_dir: str,
    speed_mps: float,
    truth_id: str,
    truth_role: str = "target",
    corner_radius_m: float = 0.0,
    accel_mps2: float = 2.0,
    decel_mps2: float = 2.0,
    update_rate_hz: float = 100.0,
    trigger_config: dict[str, float] | None = None,
    turn_180_duration_s: float = 0.0,
    enable_posture_anims: bool = False,
) -> str:
    """Render kinematic humanoid collider + synchronized 3D <actor> (even when event-triggered)."""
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
        elif len(wp) == 6:
            wp_lines.append(f"        <waypoint>{wp[0]:.3f} {wp[1]:.3f} {wp[2]:.4f} {wp[3]:.2f} {wp[4]:.3f} {wp[5]}</waypoint>")
        elif len(wp) == 7:
            wp_lines.append(
                f"        <waypoint>{wp[0]:.3f} {wp[1]:.3f} {wp[2]:.4f} {wp[3]:.2f} {wp[4]:.3f} {wp[5]} {wp[6]:.2f}</waypoint>"
            )
        else:
            raise ValueError(f"Invalid waypoint {wp}")
    trig_lines = "".join(f"\n        <{k}>{float(v):.4f}</{k}>" for k, v in (trigger_config or {}).items())
    extra_plugin_lines = ""
    if turn_180_duration_s > 0.0:
        extra_plugin_lines += f"\n        <turn_180_duration_s>{turn_180_duration_s:.3f}</turn_180_duration_s>"
    if enable_posture_anims:
        extra_plugin_lines += (
            "\n        <actor_bend_anim>bend</actor_bend_anim>"
            "\n        <actor_crouch_anim>crouch</actor_crouch_anim>"
        )

    left_leg = base._limb_link_xml("left_leg", base.HIP_HALF_SEP_Y_M, base.HIP_Z_M, base.LEG_RADIUS_M, base.LEG_LENGTH_M, base.TRACKED_WORKER_LOOK.pants_rgba, 11.0, include_visual=False)
    right_leg = base._limb_link_xml("right_leg", -base.HIP_HALF_SEP_Y_M, base.HIP_Z_M, base.LEG_RADIUS_M, base.LEG_LENGTH_M, base.TRACKED_WORKER_LOOK.pants_rgba, 11.0, include_visual=False)
    left_arm = base._limb_link_xml("left_arm", base.SHOULDER_HALF_SEP_Y_M, base.SHOULDER_Z_M, base.ARM_RADIUS_M, base.ARM_LENGTH_M, base.TRACKED_WORKER_LOOK.shirt_rgba, 4.0, include_visual=False)
    right_arm = base._limb_link_xml("right_arm", -base.SHOULDER_HALF_SEP_Y_M, base.SHOULDER_Z_M, base.ARM_RADIUS_M, base.ARM_LENGTH_M, base.TRACKED_WORKER_LOOK.shirt_rgba, 4.0, include_visual=False)
    joint_lim = 1.60 if enable_posture_anims else 0.70
    joints = "\n".join(
        [
            base._revolute_joint_xml("left_hip_joint", "left_leg", joint_lim),
            base._revolute_joint_xml("right_hip_joint", "right_leg", joint_lim),
            base._revolute_joint_xml("left_shoulder_joint", "left_arm", joint_lim),
            base._revolute_joint_xml("right_shoulder_joint", "right_arm", joint_lim),
        ]
    )

    walk_uri = f"file:///opt/gazebo_sim/models/{actor_model_dir}/walk.dae"
    stand_uri = f"file:///opt/gazebo_sim/models/{actor_model_dir}/stand.dae"
    posture_anim_blocks = ""
    if enable_posture_anims:
        bend_uri = f"file:///opt/gazebo_sim/models/{actor_model_dir}/bend.dae"
        crouch_uri = f"file:///opt/gazebo_sim/models/{actor_model_dir}/crouch.dae"
        posture_anim_blocks = f"""
      <animation name="bend">
        <filename>{bend_uri}</filename>
        <scale>{scale:.4f}</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <animation name="crouch">
        <filename>{crouch_uri}</filename>
        <scale>{scale:.4f}</scale>
        <interpolate_x>false</interpolate_x>
      </animation>"""
    actor_z = z0 + z_off
    # Driving pose comes directly from WalkingPersonPlugin via SetTrajectoryPose; keep a minimal
    # valid standby script trajectory so Gazebo's Actor system activates immediately at spawn.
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
      </animation>{posture_anim_blocks}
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
        <speed_mps>{speed_mps:.3f}</speed_mps>
        <stride_length_m>{base.STRIDE_LENGTH_M:.2f}</stride_length_m>
        <max_leg_swing_rad>{base.MAX_LEG_SWING_RAD:.2f}</max_leg_swing_rad>
        <max_arm_swing_rad>{base.MAX_ARM_SWING_RAD:.2f}</max_arm_swing_rad>
        <corner_radius_m>{corner_radius_m:.3f}</corner_radius_m>
        <accel_mps2>{accel_mps2:.3f}</accel_mps2>
        <decel_mps2>{decel_mps2:.3f}</decel_mps2>
        <update_rate_hz>{update_rate_hz:.1f}</update_rate_hz>
        <actor_z_offset_m>0.0000</actor_z_offset_m>
        <actor_nominal_walk_speed_mps>1.20</actor_nominal_walk_speed_mps>
        <z_m>0.00</z_m>
        <loop>false</loop>
        <publish_truth>true</publish_truth>
        <truth_id>{truth_id}</truth_id>
        <truth_role>{truth_role}</truth_role>{extra_plugin_lines}{trig_lines}
{chr(10).join(wp_lines)}
      </plugin>
    </model>

{actor_xml}"""


def _wrap_realistic_world(
    world_name: str,
    camera_pose: str,
    bounds_xy: tuple[float, float, float, float],
    blob_seed: int,
    light_xy: tuple[tuple[float, float], ...],
    body_blocks: list[str],
    *,
    exclude_boxes: tuple[tuple[float, float, float, float], ...] = (),
) -> tuple[str, int]:
    x0, x1, y0, y1 = bounds_xy
    ceiling_xml = render_warehouse_ceiling_xml(
        x0 - 0.5, x1 + 0.5, y0 - 0.5, y1 + 0.5, CEILING_Z_M,
        ambient_rgba=REALISTIC_LIT_CEILING_AMBIENT,
        diffuse_rgba=REALISTIC_LIT_CEILING_DIFFUSE,
    )
    blobs = generate_sparse_ceiling_blobs(
        x0 + 0.2, x1 - 0.2, y0 + 0.2, y1 - 0.2, CEILING_Z_M,
        min_dist_m=0.95, margin_m=0.50, seed=blob_seed, exclude_boxes=exclude_boxes,
    )
    blobs_xml = render_ceiling_blobs_xml(blobs)
    lights_xml = "\n".join(
        f"""    <light type="point" name="bay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {ly:.2f} 3.65 0 0 0</pose>
      <diffuse>0.46 0.47 0.49 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>22</range><constant>0.45</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(light_xy, start=1)
    )
    joined_body = "\n\n".join(b for b in body_blocks if b)
    sdf = f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/worker_follow_realistic_scenes.py ({world_name}); edit the generator, not this file. -->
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
      <pose>6 0 14 0 0 0</pose>
      <diffuse>0.80 0.80 0.78 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>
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
          <material><ambient>0.38 0.40 0.42 1</ambient><diffuse>0.42 0.44 0.46 1</diffuse><specular>0.08 0.08 0.08 1</specular></material>
        </visual>
      </link>
    </model>

{ceiling_xml}

{blobs_xml}

{joined_body}
  </world>
</sdf>
"""
    return sdf, len(blobs)


def _s_bend_2p4m_verts() -> list[tuple[float, float]]:
    """2.4 m wide corridor: east leg [-2.5..9.2] x [-1.2..1.2], north leg [6.8..9.2] x [-1.2..9.6],
    east leg [6.8..18.5] x [7.2..9.6] (left 90 deg at (8,0), right 90 deg at (8,8.4))."""
    return [
        (-2.5, -1.2), (9.2, -1.2), (9.2, 7.2), (18.5, 7.2),
        (18.5, 9.6), (6.8, 9.6), (6.8, 1.2), (-2.5, 1.2),
    ]


def build_realistic_scene(scene_key: str) -> tuple[str, dict]:
    start = {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0}

    if scene_key == "f1_fast_straight":
        wname = "worker_follow_f1_fast_straight"
        walls = _polygon_walls_xml("corridor_walls", _rect_verts(-2.5, 22.0, -1.5, 1.5))
        wps = ((2.0, 0.0, 0.0, LOCK_DWELL_S, 1.80), (17.5, 0.0, 0.0, FINAL_DWELL_S, 1.80))
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.80,
            truth_id="target_worker", accel_mps2=2.4, decel_mps2=2.4,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "2.0 -6.0 7.0 0 0.72 0.80", (-2.5, 22.0, -1.5, 1.5), 202612221,
            ((1.5, 0.0), (10.0, 0.0), (18.5, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "F1", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0, "speed_mps": 1.80, "travel_m": 15.5,
            "accel_mps2": 2.4, "decel_mps2": 2.4,
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "f2_fast_speed_change":
        wname = "worker_follow_f2_fast_speed_change"
        walls = _polygon_walls_xml("corridor_walls", _rect_verts(-2.5, 25.0, -1.5, 1.5))
        # 0.8 -> 1.8 -> 0.8 m/s with accel/decel = 2.2 m/s^2 (1.0 / 2.2 = 0.455 s <= 0.5 s).
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 0.80),
            (6.0, 0.0, 0.0, 0.0, 1.80),
            (15.0, 0.0, 0.0, 0.0, 0.80),
            (21.0, 0.0, 0.0, FINAL_DWELL_S, 0.80),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=0.80,
            truth_id="target_worker", accel_mps2=2.2, decel_mps2=2.2,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "3.0 -6.5 7.5 0 0.72 0.80", (-2.5, 25.0, -1.5, 1.5), 202612222,
            ((1.5, 0.0), (11.0, 0.0), (20.5, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "F2", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0,
            "speed_profile_mps": [0.80, 1.80, 0.80], "transition_s": round(1.0 / 2.2, 3),
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "f3_open_weave":
        wname = "worker_follow_f3_open_weave"
        walls = _polygon_walls_xml("open_hall_walls", _rect_verts(-2.5, 28.0, -4.5, 4.5))
        # Three full left/right ~1.0 m weaves: first half at 1.2 m/s, second half at 1.5 m/s, rounded r=0.90 m.
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20),
            (5.0, 1.0, 0.0, 0.0, 1.20),
            (8.0, -1.0, 0.0, 0.0, 1.20),
            (11.0, 1.0, 0.0, 0.0, 1.20),
            (14.5, -1.0, 0.0, 0.0, 1.50),
            (18.0, 1.0, 0.0, 0.0, 1.50),
            (21.5, -1.0, 0.0, 0.0, 1.50),
            (24.5, 0.0, 0.0, FINAL_DWELL_S, 1.50),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_blue", speed_mps=1.20,
            truth_id="target_worker", corner_radius_m=0.90, accel_mps2=2.0, decel_mps2=2.0,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "4.0 -8.5 9.0 0 0.72 0.85", (-2.5, 28.0, -4.5, 4.5), 202612223,
            ((2.0, 0.0), (12.0, 0.0), (22.0, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "F3", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 9.0, "corner_radius_m": 0.90,
            "weave_amplitude_m": 1.0, "weave_cycles": 3, "speeds_mps": [1.20, 1.50],
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_blue", "height_m": 1.72}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key in ("f4_fast_s_corners", "e8_s_bend"):
        is_fast = scene_key == "f4_fast_s_corners"
        speed = 1.50 if is_fast else 1.20
        code = "F4" if is_fast else "E8"
        wname = f"worker_follow_{scene_key}"
        walls = _polygon_walls_xml("s_bend_walls", _s_bend_2p4m_verts())
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, speed),
            (8.0, 0.0, 0.0, 0.0, speed),
            (8.0, 8.4, 0.0, 0.0, speed),
            (16.0, 8.4, 0.0, FINAL_DWELL_S, speed),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=speed,
            truth_id="target_worker", corner_radius_m=0.90, accel_mps2=2.0, decel_mps2=2.0,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "4.0 -6.5 11.5 0 0.85 0.95", (-2.5, 18.5, -1.2, 9.6), 202612224 if is_fast else 202612225,
            ((2.0, 0.0), (8.0, 4.2), (14.5, 8.4)), [walls, worker],
            exclude_boxes=((-2.5, 6.6, 1.4, 9.6), (9.4, 18.5, -1.2, 7.0)),
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": code, "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 2.4, "corner_radius_m": 0.90,
            "corners": ["left_90_deg", "right_90_deg"], "speed_mps": speed,
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e1_abrupt_stop":
        wname = "worker_follow_e1_abrupt_stop"
        walls = _polygon_walls_xml("corridor_walls", _rect_verts(-2.5, 22.0, -1.5, 1.5))
        # decel_mps2=0.0 gives an instantaneous 1.5 -> 0 single-step abrupt stop at x=10.5 for 5 s, then resumes.
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.50),
            (10.5, 0.0, 0.0, 5.0, 1.50),
            (18.0, 0.0, 0.0, FINAL_DWELL_S, 1.50),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.50,
            truth_id="target_worker", accel_mps2=2.2, decel_mps2=0.0,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "2.0 -6.0 7.0 0 0.72 0.80", (-2.5, 22.0, -1.5, 1.5), 202612226,
            ((1.5, 0.0), (10.0, 0.0), (18.0, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E1", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0, "abrupt_stop_x_m": 10.5,
            "abrupt_stop_dwell_s": 5.0, "speed_mps": 1.50,
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e2_brief_passer":
        wname = "worker_follow_e2_brief_passer"
        verts = [
            (-2.5, -1.5), (7.1, -1.5), (7.1, -3.0), (8.9, -3.0), (8.9, -1.5),
            (21.0, -1.5), (21.0, 1.5), (8.9, 1.5), (8.9, 3.0), (7.1, 3.0), (7.1, 1.5), (-2.5, 1.5),
        ]
        walls = _polygon_walls_xml("corridor_walls", verts)
        wps_worker = ((2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20), (17.5, 0.0, 0.0, FINAL_DWELL_S, 1.20))
        # Cart-triggered passer crosses x=8.0 when cart crosses x=5.6 (passes ~1.2 m in front of cart, ~0.45 s occlusion).
        wps_passer = ((8.0, 2.15, -0.5 * math.pi, 0.0, 1.35), (8.0, -2.15, -0.5 * math.pi, FINAL_DWELL_S, 1.35))
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps_worker,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", accel_mps2=2.0, decel_mps2=2.0,
        )
        passer = _render_realistic_person_xml(
            "bystander_passer", (8.0, 2.15, 0.0, -0.5 * math.pi), wps_passer,
            actor_model_dir="human_actor_worker_olive", speed_mps=1.35,
            truth_id="passer_1", truth_role="bystander", accel_mps2=2.5, decel_mps2=2.5,
            trigger_config={"trigger_robot_min_x_m": 5.6, "trigger_robot_max_x_m": 8.0},
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "2.0 -6.0 7.2 0 0.74 0.85", (-2.5, 21.0, -1.5, 1.5), 202612227,
            ((1.5, 0.0), (8.0, 0.0), (16.5, 0.0)), [walls, worker, passer],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E2", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0,
            "passer_trigger": {"trigger_robot_min_x_m": 5.6, "trigger_robot_max_x_m": 8.0, "cross_x_m": 8.0},
            "people": [
                {"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76},
                {"id": "passer_1", "role": "bystander", "actor": "human_actor_worker_olive", "height_m": 1.63},
            ],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e6_uturn_pass":
        wname = "worker_follow_e6_uturn_pass"
        walls = _polygon_walls_xml("corridor_walls", _rect_verts(-2.5, 19.0, -1.5, 1.5))
        # Worker walks east to x=9.5, makes a rounded U-turn past the cart along y=+0.95 to x=4.0, then loops east to x=15.0.
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.00),
            (9.5, 0.0, 0.0, 0.0, 1.00),
            (9.5, 0.95, math.pi, 0.0, 1.00),
            (4.0, 0.95, math.pi, 0.0, 1.00),
            (4.0, 0.0, 0.0, 0.0, 1.00),
            (15.0, 0.0, 0.0, FINAL_DWELL_S, 1.00),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_blue", speed_mps=1.00,
            truth_id="target_worker", corner_radius_m=0.45, accel_mps2=1.8, decel_mps2=1.8,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "2.0 -5.8 7.0 0 0.72 0.80", (-2.5, 19.0, -1.5, 1.5), 202612228,
            ((1.5, 0.0), (8.5, 0.0), (15.5, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E6", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0, "speed_mps": 1.00, "return_lateral_y_m": 0.95,
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_blue", "height_m": 1.72}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key in ("e7_similar_overtake", "e7_uniform_overtake"):
        is_uniform = scene_key == "e7_uniform_overtake"
        target_dir = "human_actor_uniform_a" if is_uniform else "human_actor_worker_blue"
        passer_dir = "human_actor_uniform_b" if is_uniform else "human_actor_worker_slate"
        pair_kind = "same_uniform_distinct_build" if is_uniform else "similar_clothes_distinct_build"
        wname = f"worker_follow_{scene_key}"
        walls = _polygon_walls_xml("corridor_walls", _rect_verts(-2.5, 25.0, -1.5, 1.5))
        wps_worker = ((2.0, -0.35, 0.0, LOCK_DWELL_S, 1.20), (20.0, -0.35, 0.0, FINAL_DWELL_S, 1.20))
        # Triggered once cart passes x=2.5: look-alike overtakes from behind at 1.4 m/s beside the worker (y=+0.55).
        wps_passer = ((1.2, 0.65, 0.0, 0.0, 1.40), (21.5, 0.65, 0.0, FINAL_DWELL_S, 1.40))
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, -0.35, 0.0, 0.0), wps_worker,
            actor_model_dir=target_dir, speed_mps=1.20,
            truth_id="target_worker", accel_mps2=2.0, decel_mps2=2.0,
        )
        passer = _render_realistic_person_xml(
            "lookalike_overtaker", (1.2, 0.65, 0.0, 0.0), wps_passer,
            actor_model_dir=passer_dir, speed_mps=1.40,
            truth_id="lookalike_1", truth_role="bystander", accel_mps2=2.0, decel_mps2=2.0,
            trigger_config={"trigger_robot_min_x_m": 2.5},
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "2.5 -6.0 7.2 0 0.72 0.80", (-2.5, 25.0, -1.5, 1.5), 202612229 if is_uniform else 202612230,
            ((1.5, 0.0), (11.0, 0.0), (20.5, 0.0)), [walls, worker, passer],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E7", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0, "lookalike_pair_kind": pair_kind,
            "people": [
                {"id": "target_worker", "role": "target", "actor": target_dir, "height_m": ACTOR_VARIANT_BY_DIR[target_dir].target_height_m, "speed_mps": 1.20},
                {"id": "lookalike_1", "role": "bystander", "actor": passer_dir, "height_m": ACTOR_VARIANT_BY_DIR[passer_dir].target_height_m, "speed_mps": 1.40},
            ],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e9_turn_stepin":
        wname = "worker_follow_e9_turn_stepin"
        verts = [(-2.5, -1.2), (9.2, -1.2), (9.2, 11.0), (6.8, 11.0), (6.8, 1.2), (-2.5, 1.2)]
        walls = _polygon_walls_xml("corner_walls", verts)
        wps_worker = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20),
            (8.0, 0.0, 0.0, 0.0, 1.20),
            (8.0, 9.0, 0.5 * math.pi, FINAL_DWELL_S, 1.20),
        )
        # Triggered when the CART enters the corner zone AND is actively turning (|wz| >= 0.15 rad/s).
        wps_stepin = ((8.95, 1.85, math.pi, 0.0, 1.00), (7.55, 1.85, math.pi, FINAL_DWELL_S, 1.00))
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps_worker,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", corner_radius_m=0.90, accel_mps2=2.0, decel_mps2=2.0,
        )
        stepin = _render_realistic_person_xml(
            "turn_stepin_passer", (8.95, 1.85, 0.0, math.pi), wps_stepin,
            actor_model_dir="human_actor_worker_olive", speed_mps=1.00,
            truth_id="stepin_1", truth_role="bystander", accel_mps2=2.2, decel_mps2=2.2,
            trigger_config={
                "trigger_robot_min_x_m": 6.4,
                "trigger_robot_max_x_m": 9.1,
                "trigger_robot_min_abs_yaw_rate_rad_s": 0.15,
                "trigger_hold_s": 0.05,
            },
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "3.0 -6.5 9.5 0 0.82 0.90", (-2.5, 9.2, -1.2, 11.0), 202612231,
            ((2.0, 0.0), (8.0, 1.5), (8.0, 8.0)), [walls, worker, stepin],
            exclude_boxes=((-2.5, 6.6, 1.4, 11.0),),
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E9", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 2.4, "corner_radius_m": 0.90,
            "bar": "contact_only",
            "stepin_trigger": {
                "trigger_robot_min_x_m": 6.4,
                "trigger_robot_max_x_m": 9.1,
                "trigger_robot_min_abs_yaw_rate_rad_s": 0.15,
                "trigger_hold_s": 0.05,
            },
            "people": [
                {"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76},
                {"id": "stepin_1", "role": "bystander", "actor": "human_actor_worker_olive", "height_m": 1.63},
            ],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "s6_round_trip":
        wname = "worker_follow_s6_round_trip"
        # 2.4-3.0 m warehouse route: 2 rounded corners, oncoming passer, crossing passer, mid stop+restart.
        verts = [
            (-2.5, -1.5), (10.2, -1.5), (10.2, 8.2), (20.5, 8.2),
            (20.5, 11.2), (7.8, 11.2), (7.8, 1.5), (-2.5, 1.5),
        ]
        walls = _polygon_walls_xml("round_trip_walls", verts)
        wps_worker = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20),
            (9.0, 0.0, 0.0, 0.0, 1.20),
            (9.0, 9.7, 0.5 * math.pi, 0.0, 1.20),
            (14.5, 9.7, 0.0, 3.0, 1.20),  # mid-trip stop + restart
            (19.0, 9.7, 0.0, FINAL_DWELL_S, 1.20),
        )
        # Oncoming passer on first leg (1 m to the left, y=+0.95), cart-triggered.
        wps_oncoming = ((8.2, 0.95, math.pi, 0.0, 1.20), (0.0, 0.95, math.pi, FINAL_DWELL_S, 1.20))
        # Crossing passer on final leg (x=13.0), cart-triggered once cart rounds the 2nd corner (x >= 10.2, y >= 8.2).
        wps_cross = ((13.0, 11.0, -0.5 * math.pi, 0.0, 1.25), (13.0, 8.4, -0.5 * math.pi, FINAL_DWELL_S, 1.25))

        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps_worker,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", corner_radius_m=0.90, accel_mps2=2.0, decel_mps2=2.0,
        )
        oncoming = _render_realistic_person_xml(
            "oncoming_passer", (8.2, 0.95, 0.0, math.pi), wps_oncoming,
            actor_model_dir="human_actor_worker_slate", speed_mps=1.20,
            truth_id="oncoming_1", truth_role="bystander", accel_mps2=2.0, decel_mps2=2.0,
            trigger_config={"trigger_robot_min_x_m": 2.0},
        )
        crossing = _render_realistic_person_xml(
            "crossing_passer", (13.0, 11.0, 0.0, -0.5 * math.pi), wps_cross,
            actor_model_dir="human_actor_worker_olive", speed_mps=1.25,
            truth_id="crossing_1", truth_role="bystander", accel_mps2=2.2, decel_mps2=2.2,
            trigger_config={"trigger_robot_min_x_m": 10.2, "trigger_robot_min_y_m": 8.2},
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "4.5 -7.5 13.0 0 0.85 0.95", (-2.5, 20.5, -1.5, 11.2), 202612232,
            ((2.0, 0.0), (9.0, 4.8), (15.5, 9.7)), [walls, worker, oncoming, crossing],
            exclude_boxes=((-2.5, 7.6, 1.7, 11.2), (10.4, 20.5, -1.5, 8.0)),
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "S6", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": [2.4, 3.0], "corner_radius_m": 0.90,
            "features": ["two_rounded_corners", "oncoming_passer", "crossing_passer", "mid_stop_restart"],
            "people": [
                {"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76},
                {"id": "oncoming_1", "role": "bystander", "actor": "human_actor_worker_slate", "height_m": 1.84},
                {"id": "crossing_1", "role": "bystander", "actor": "human_actor_worker_olive", "height_m": 1.63},
            ],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "s2_corner_120":
        wname = "worker_follow_s2_corner_120"
        # SCENARIOS.md S2: 2.4 m aisle, 7 m straight -> rounded 90-deg right turn (r=0.90 m) -> 7 m straight at 1.2 m/s.
        verts = [(-2.5, -1.2), (8.7, -1.2), (8.7, -10.5), (11.1, -10.5), (11.1, 1.2), (-2.5, 1.2)]
        walls = _polygon_walls_xml("s2_corner_walls", verts)
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20),
            (9.9, 0.0, 0.0, 0.0, 1.20),
            (9.9, -7.9, -0.5 * math.pi, FINAL_DWELL_S, 1.20),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", corner_radius_m=0.90, accel_mps2=2.0, decel_mps2=2.0,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "2.5 -8.5 8.8 0 0.85 0.95", (-2.5, 11.1, -10.5, 1.2), 202612233,
            ((1.5, 0.0), (9.5, 0.0), (9.9, -6.5)), [walls, worker],
            exclude_boxes=((-2.5, 8.5, -10.5, -1.4),),
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "S2", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 2.4, "corner_radius_m": 0.90,
            "walk_speed_mps": 1.20,
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "s2_post_near_corner":
        wname = "worker_follow_s2_post_near_corner"
        # VALIDATION_GATE.md row 3 (S2post): 2.4 m aisle rounded right corner at 1.2 m/s with a 0.30 x 0.30 m
        # steel support post near the inner corner (8.95, -0.85) leaving >= 1.55 m outside passable room.
        verts = [(-2.5, -1.2), (8.7, -1.2), (8.7, -10.5), (11.1, -10.5), (11.1, 1.2), (-2.5, 1.2)]
        walls = _polygon_walls_xml("s2_post_walls", verts)
        post_xml = f"""    <model name="corner_support_post">
      <static>true</static>
      <pose>8.950 -0.850 0.000 0 0 0</pose>
      <link name="body">
        {base._col_box_xml("post_col", 0.0, 0.0, 0.5 * WALL_H_M, 0.30, 0.30, WALL_H_M)}
        {base._vis_box_xml("post_vis", 0.0, 0.0, 0.5 * WALL_H_M, 0.30, 0.30, WALL_H_M, "0.86 0.68 0.14 1")}
      </link>
    </model>"""
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20),
            (9.9, 0.0, 0.0, 0.0, 1.20),
            (9.9, -7.9, -0.5 * math.pi, FINAL_DWELL_S, 1.20),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", corner_radius_m=0.90, accel_mps2=2.0, decel_mps2=2.0,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "2.5 -8.5 8.8 0 0.85 0.95", (-2.5, 11.1, -10.5, 1.2), 202612234,
            ((1.5, 0.0), (9.5, 0.0), (9.9, -6.5)), [walls, post_xml, worker],
            exclude_boxes=((-2.5, 8.5, -10.5, -1.4),),
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "S2post", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 2.4, "corner_radius_m": 0.90,
            "walk_speed_mps": 1.20,
            "corner_post": {"model": "corner_support_post", "xy_m": [8.95, -0.85], "size_xy_m": [0.30, 0.30]},
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "s3_oncoming_passer":
        wname = "worker_follow_s3_oncoming_passer"
        # SCENARIOS.md S3: 3.0 m aisle, worker walks 16 m at 1.2 m/s; oncoming passer in distinct clothes
        # walks opposite direction 1.0 m to the left, triggered cleanly by cart crossing x >= 2.0 m.
        walls = _polygon_walls_xml("s3_corridor_walls", _rect_verts(-2.5, 23.0, -1.5, 1.5))
        wps_worker = ((2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20), (18.0, 0.0, 0.0, FINAL_DWELL_S, 1.20))
        wps_passer = ((19.5, 1.00, math.pi, 0.0, 1.20), (-0.5, 1.00, math.pi, FINAL_DWELL_S, 1.20))
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps_worker,
            actor_model_dir="human_actor_worker_blue", speed_mps=1.20,
            truth_id="target_worker", accel_mps2=2.0, decel_mps2=2.0,
        )
        passer = _render_realistic_person_xml(
            "oncoming_passer", (19.5, 1.00, 0.0, math.pi), wps_passer,
            actor_model_dir="human_actor_worker_olive", speed_mps=1.20,
            truth_id="bystander_1", truth_role="bystander", accel_mps2=2.0, decel_mps2=2.0,
            trigger_config={"trigger_robot_min_x_m": 2.0},
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "8.0 -6.5 9.0 0 0.78 1.57", (-2.5, 23.0, -1.5, 1.5), 202612235,
            ((2.0, 0.0), (10.0, 0.0), (18.0, 0.0)), [walls, worker, passer],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "S3", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0, "walk_speed_mps": 1.20,
            "passer_trigger": {"trigger_robot_min_x_m": 2.0},
            "people": [
                {"id": "target_worker", "role": "target", "actor": "human_actor_worker_blue", "height_m": 1.72},
                {"id": "bystander_1", "role": "bystander", "actor": "human_actor_worker_olive", "height_m": 1.63},
            ],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e1_stop_in_turn":
        wname = "worker_follow_e1_stop_in_turn"
        # VALIDATION_GATE.md row 3 ("stop in the turn"): 2.4 m aisle rounded right corner at 1.2 m/s;
        # worker stops abruptly mid-corner for 6 s, then resumes down the south leg.
        verts = [(-2.5, -1.2), (8.7, -1.2), (8.7, -10.5), (11.1, -10.5), (11.1, 1.2), (-2.5, 1.2)]
        walls = _polygon_walls_xml("e1_turn_stop_walls", verts)
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20),
            (9.0, 0.0, 0.0, 0.0, 1.20),
            (9.636, -0.264, -0.25 * math.pi, 6.0, 1.20),
            (9.9, -0.90, -0.5 * math.pi, 0.0, 1.20),
            (9.9, -7.9, -0.5 * math.pi, FINAL_DWELL_S, 1.20),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", corner_radius_m=0.0, accel_mps2=2.0, decel_mps2=4.5,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "2.5 -8.5 8.8 0 0.85 0.95", (-2.5, 11.1, -10.5, 1.2), 202612236,
            ((1.5, 0.0), (9.5, 0.0), (9.9, -6.5)), [walls, worker],
            exclude_boxes=((-2.5, 8.5, -10.5, -1.4),),
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E1turn", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 2.4, "walk_speed_mps": 1.20,
            "mid_turn_stop_xy_m": [9.636, -0.264], "mid_turn_pause_s": 6.0, "stop_decel_mps2": 4.5,
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e10_close_pass_right":
        wname = "worker_follow_e10_close_pass_right"
        # 5.0 m open aisle (msg_8f2db6a880a4): walk +X at 1.2 m/s, stop 2 s so the cart stands ~1.30 m behind,
        # turn 1.30 m ahead of the cart onto y = -0.55 m (right side), and walk straight back -X at 1.0 m/s
        # with body center 0.55 m from the cart's center line (never passing through a standing cart).
        walls = _polygon_walls_xml("e10_aisle_walls", _rect_verts(-2.5, 15.0, -2.5, 2.5))
        y_pass = -0.55
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20),
            (10.0, 0.0, 0.0, 2.0, 1.00),
            (10.0, y_pass, -0.5 * math.pi, 0.0, 1.00),
            (-1.50, y_pass, math.pi, FINAL_DWELL_S, 1.00),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", corner_radius_m=0.0, accel_mps2=2.0, decel_mps2=2.0,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "6.0 -7.5 9.5 0 0.78 1.57", (-2.5, 15.0, -2.5, 2.5), 202612238,
            ((1.5, 0.0), (7.5, 0.0), (13.0, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E10", "variant": "right", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 5.0,
            "walk_speed_mps": 1.20, "return_speed_mps": 1.00, "turnaround_pause_s": 2.0,
            "turnaround_x_m": 10.0, "pass_side": "right", "pass_centerline_offset_y_m": y_pass,
            "survey_way": [[3.0, 0.0], [12.0, 0.0], [12.0, 1.2], [3.0, 1.2], [0.2, 0.0]],
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key in ("e11_stop_ahead_center", "e11_stop_ahead_offset"):
        is_offset = scene_key.endswith("_offset")
        y_stop = 0.40 if is_offset else 0.00
        trig_x = 9.67 if is_offset else 9.37
        variant = "offset_040m" if is_offset else "center_000m"
        wname = f"worker_follow_{scene_key}"
        # 3.0 m open aisle: worker walks 16 m straight at 1.5 m/s; second person in distinct clothes triggers
        # on cart true X so near body surface (x=12.825) sits ~1.50 m ahead of a 1.5 m/s cart front on stop,
        # stands still 4.0 s, then leaves back to the side.
        walls = _polygon_walls_xml("e11_aisle_walls", _rect_verts(-2.5, 22.0, -1.5, 1.5))
        wps_worker = ((2.0, 0.0, 0.0, LOCK_DWELL_S, 1.50), (18.0, 0.0, 0.0, FINAL_DWELL_S, 1.50))
        wps_blocker = (
            (13.00, 1.25, -0.5 * math.pi, 0.0, 2.00),
            (13.00, y_stop, -0.5 * math.pi, 4.0, 1.50),
            (13.00, 1.25, 0.5 * math.pi, FINAL_DWELL_S, 1.50),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps_worker,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.50,
            truth_id="target_worker", accel_mps2=2.0, decel_mps2=2.0,
        )
        blocker = _render_realistic_person_xml(
            "stop_ahead_person", (13.00, 1.25, 0.0, -0.5 * math.pi), wps_blocker,
            actor_model_dir="human_actor_worker_olive", speed_mps=2.00,
            truth_id="blocker_1", truth_role="bystander", accel_mps2=6.0, decel_mps2=6.0,
            trigger_config={"trigger_robot_min_x_m": trig_x},
        )
        blob_seed = 202612240 if is_offset else 202612239
        sdf, nblobs = _wrap_realistic_world(
            wname, "8.5 -6.5 9.0 0 0.78 1.57", (-2.5, 22.0, -1.5, 1.5), blob_seed,
            ((2.0, 0.0), (10.0, 0.0), (18.0, 0.0)), [walls, worker, blocker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E11", "variant": variant, "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0, "walk_speed_mps": 1.50, "straight_length_m": 16.0,
            "blocker_stop_xy_m": [13.00, y_stop], "blocker_near_surface_x_m": 12.825,
            "blocker_pause_s": 4.0, "blocker_trigger": {"trigger_robot_min_x_m": trig_x},
            "survey_way": [[3.0, 0.0], [18.0, 0.0], [3.0, 0.0], [0.2, 0.0]],
            "people": [
                {"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76},
                {"id": "blocker_1", "role": "bystander", "actor": "human_actor_worker_olive", "height_m": 1.63},
            ],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key in ("e12_long_loss_5s", "e12_long_loss_10s"):
        is_10s = scene_key.endswith("_10s")
        target_hidden_s = 10.0 if is_10s else 5.0
        pocket_pause_s = 9.30 if is_10s else 4.30
        wname = f"worker_follow_{scene_key}"
        # 3.0 m open aisle with a solid opaque 2.40 x 1.40 x 2.40 m warehouse rack bay flush against the
        # north wall (x in [7.60, 10.00], y in [+0.10, +1.50], z in [0.00, 2.40]), leaving a 1.60 m clear aisle
        # on the south side. Worker walks along y=-0.45, ducks behind the bay at (10.45, +1.05) completely
        # hidden from both camera and LiDAR for 5 s / 10 s (for any cart at x <= 9.0 m), then steps back into view.
        walls = _polygon_walls_xml("e12_aisle_walls", _rect_verts(-2.5, 22.0, -1.5, 1.5))
        bay_xml = f"""    <model name="occluder_rack_bay">
      <static>true</static>
      <pose>8.800 0.800 0.000 0 0 0</pose>
      <link name="body">
        {base._col_box_xml("bay_col", 0.0, 0.0, 1.200, 2.400, 1.400, 2.400)}
        {base._vis_box_xml("bay_vis", 0.0, 0.0, 1.200, 2.400, 1.400, 2.400, "0.42 0.45 0.49 1")}
        {base._vis_box_xml("bay_stripe", 0.0, -0.702, 0.900, 2.400, 0.006, 0.120, "0.86 0.68 0.14 1")}
      </link>
    </model>"""
        wps = (
            (2.00, 0.00, 0.0, LOCK_DWELL_S, 1.20),
            (6.20, -0.45, math.atan2(-0.45, 4.20), 0.0, 1.20),
            (10.45, -0.45, 0.0, 0.0, 1.20),
            (10.45, 1.05, 0.5 * math.pi, pocket_pause_s, 1.20),
            (10.45, -0.45, -0.5 * math.pi, 0.0, 1.20),
            (18.00, -0.45, 0.0, FINAL_DWELL_S, 1.20),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", corner_radius_m=0.0, accel_mps2=2.0, decel_mps2=2.0,
        )
        blob_seed = 202612242 if is_10s else 202612241
        sdf, nblobs = _wrap_realistic_world(
            wname, "8.5 -6.5 9.0 0 0.78 1.57", (-2.5, 22.0, -1.5, 1.5), blob_seed,
            ((2.0, -0.45), (10.5, -0.45), (18.0, -0.45)), [walls, bay_xml, worker],
            exclude_boxes=((7.4, 10.2, 0.0, 1.5),),
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E12",
            "variant": f"{int(target_hidden_s)}s", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0, "clear_aisle_past_bay_m": 1.60,
            "walk_speed_mps": 1.20, "target_hidden_s": target_hidden_s, "pocket_pause_s": pocket_pause_s,
            "occluder_bay": {"model": "occluder_rack_bay", "x_range_m": [7.60, 10.00], "y_range_m": [0.10, 1.50], "height_m": 2.40},
            "hidden_pocket_xy_m": [10.45, 1.05],
            "survey_way": [[3.0, -0.45], [14.0, -0.45], [18.0, -0.45], [14.0, -0.45], [3.0, -0.45], [0.2, 0.0]],
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e13_bend_straight":
        wname = "worker_follow_e13_bend_straight"
        # SIM_WISHES_1223 item 1: 3.0 m open aisle; worker walks at 1.2 m/s, bends down to the floor
        # (0.8 s down, 3.0 s hold, 0.8 s up -> 4.6 s total pause), stands up and walks on.
        walls = _polygon_walls_xml("e13_aisle_walls", _rect_verts(-2.5, 22.0, -1.5, 1.5))
        wps = (
            (2.00, 0.00, 0.0, LOCK_DWELL_S, 1.20),
            (9.00, 0.00, 0.0, 4.60, 1.20, "bend", 0.80),
            (17.50, 0.00, 0.0, FINAL_DWELL_S, 1.20),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", accel_mps2=2.0, decel_mps2=2.0,
            turn_180_duration_s=2.10, enable_posture_anims=True,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "8.0 -6.5 8.5 0 0.78 1.57", (-2.5, 22.0, -1.5, 1.5), 202612243,
            ((2.0, 0.0), (10.0, 0.0), (18.0, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E13", "variant": "straight", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0, "walk_speed_mps": 1.20,
            "posture_event": {"kind": "bend", "xy_m": [9.00, 0.00], "yaw_rad": 0.0, "pause_s": 4.60, "transition_s": 0.80, "hold_s": 3.00},
            "turn_180_duration_s": 2.10,
            "survey_way": [[3.0, 0.0], [18.0, 0.0], [3.0, 0.0], [0.2, 0.0]],
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e13_bend_side90":
        wname = "worker_follow_e13_bend_side90"
        # SIM_WISHES_1223 item 1+2: worker walks at 1.2 m/s, turns 90 deg left in human time (~1.05 s)
        # facing a low shelf crate at the north wall, bends down (0.8 s down, 3.0 s hold, 0.8 s up),
        # stands up, turns 90 deg back right, and walks on.
        walls = _polygon_walls_xml("e13_side90_walls", _rect_verts(-2.5, 22.0, -1.5, 1.5))
        box_xml = f"""    <model name="side_pick_crate">
      <static>true</static>
      <pose>9.000 1.220 0.000 0 0 0</pose>
      <link name="body">
        {base._col_box_xml("crate_col", 0.0, 0.0, 0.140, 0.460, 0.340, 0.280)}
        {base._vis_box_xml("crate_vis", 0.0, 0.0, 0.140, 0.460, 0.340, 0.280, "0.62 0.46 0.28 1")}
      </link>
    </model>"""
        wps = (
            (2.00, 0.00, 0.0, LOCK_DWELL_S, 1.20),
            (9.00, 0.00, 0.0, 0.0, 1.20),
            (9.00, 0.55, 0.5 * math.pi, 4.60, 1.00, "bend", 0.80),
            (9.00, 0.00, -0.5 * math.pi, 0.0, 1.00),
            (17.50, 0.00, 0.0, FINAL_DWELL_S, 1.20),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", accel_mps2=2.0, decel_mps2=2.0,
            turn_180_duration_s=2.10, enable_posture_anims=True,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "8.0 -6.5 8.5 0 0.78 1.57", (-2.5, 22.0, -1.5, 1.5), 202612244,
            ((2.0, 0.0), (10.0, 0.0), (18.0, 0.0)), [walls, box_xml, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E13", "variant": "side90", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.0, "walk_speed_mps": 1.20,
            "posture_event": {"kind": "bend", "xy_m": [9.00, 0.55], "yaw_rad": round(0.5 * math.pi, 4), "pause_s": 4.60, "transition_s": 0.80, "hold_s": 3.00},
            "turn_180_duration_s": 2.10,
            "survey_way": [[3.0, 0.0], [18.0, 0.0], [3.0, 0.0], [0.2, 0.0]],
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e14_crouch_aside":
        wname = "worker_follow_e14_crouch_aside"
        # SIM_WISHES_1223 item 1: 3.6 m open aisle; worker walks at 1.2 m/s, steps beside the way to
        # (9.0, 0.90), crouches down (0.8 s down, 4.0 s hold, 0.8 s up -> 5.6 s pause), stands up, and walks on.
        walls = _polygon_walls_xml("e14_aisle_walls", _rect_verts(-2.5, 22.0, -1.8, 1.8))
        wps = (
            (2.00, 0.00, 0.0, LOCK_DWELL_S, 1.20),
            (8.00, 0.00, 0.0, 0.0, 1.20),
            (9.00, 0.90, 0.5 * math.pi, 5.60, 1.00, "crouch", 0.80),
            (10.00, 0.00, 0.0, 0.0, 1.00),
            (17.50, 0.00, 0.0, FINAL_DWELL_S, 1.20),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", accel_mps2=2.0, decel_mps2=2.0,
            turn_180_duration_s=2.10, enable_posture_anims=True,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "8.0 -6.8 8.8 0 0.78 1.57", (-2.5, 22.0, -1.8, 1.8), 202612245,
            ((2.0, 0.0), (10.0, 0.0), (18.0, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E14", "variant": "crouch_aside", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 3.6, "walk_speed_mps": 1.20,
            "posture_event": {"kind": "crouch", "xy_m": [9.00, 0.90], "yaw_rad": round(0.5 * math.pi, 4), "pause_s": 5.60, "transition_s": 0.80, "hold_s": 4.00},
            "turn_180_duration_s": 2.10,
            "survey_way": [[3.0, 0.0], [18.0, 0.0], [3.0, 0.0], [0.2, 0.0]],
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    if scene_key == "e15_close_pass_human_turn":
        wname = "worker_follow_e15_close_pass_human_turn"
        # SIM_WISHES_1223 item 2: same 5.0 m aisle close pass as E10, but with human-time turns
        # (turn_180_duration_s = 2.10 s: 90 deg turns take 1.05 s each, 180 deg turnaround takes 2.10 s
        # with feet stepping round and zero linear speed during the turn). Existing E10 stays untouched.
        walls = _polygon_walls_xml("e15_aisle_walls", _rect_verts(-2.5, 15.0, -2.5, 2.5))
        y_pass = -0.55
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, 1.20),
            (10.0, 0.0, 0.0, 2.0, 1.00),
            (10.0, y_pass, -0.5 * math.pi, 0.0, 1.00),
            (-1.50, y_pass, math.pi, FINAL_DWELL_S, 1.00),
        )
        worker = _render_realistic_person_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), wps,
            actor_model_dir="human_actor_worker_hivis", speed_mps=1.20,
            truth_id="target_worker", corner_radius_m=0.0, accel_mps2=2.0, decel_mps2=2.0,
            turn_180_duration_s=2.10,
        )
        sdf, nblobs = _wrap_realistic_world(
            wname, "6.0 -7.5 9.5 0 0.78 1.57", (-2.5, 15.0, -2.5, 2.5), 202612246,
            ((1.5, 0.0), (7.5, 0.0), (13.0, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 2, "scene": scene_key, "code": "E15", "variant": "right_human_turn", "world": f"{wname}.sdf",
            "robot_start_pose": start, "aisle_width_m": 5.0,
            "walk_speed_mps": 1.20, "return_speed_mps": 1.00, "turnaround_pause_s": 2.0,
            "turn_180_duration_s": 2.10,
            "turnaround_x_m": 10.0, "pass_side": "right", "pass_centerline_offset_y_m": y_pass,
            "survey_way": [[3.0, 0.0], [12.0, 0.0], [12.0, 1.2], [3.0, 1.2], [0.2, 0.0]],
            "people": [{"id": "target_worker", "role": "target", "actor": "human_actor_worker_hivis", "height_m": 1.76}],
            "truth_channel": TRUTH_NOTE, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M, "lit_ceiling": True},
        }
        return sdf, meta

    raise ValueError(f"Unknown realistic scene_key: {scene_key}")
