#!/usr/bin/env python3
"""Deterministic generator for the 6 Smart-Cart worker-follow evaluation scenes.

Zero external dependencies (Python stdlib only). Reuses the offline human actor
and primitive-collision helpers from worker_follow_world_gen.py while preserving
worker_follow.sdf and worker_follow_tight_corner.sdf unchanged.

Generated worlds under worlds/human_interaction/:
  1. worker_follow_passable_obstacle.sdf      (static passable obstacle on route)
  2. worker_follow_temp_blockage.sdf          (temporary full-aisle blockage + removal)
  3. worker_follow_speed_change.sdf           (0.8 -> 1.55 m/s x 4 s -> 0.8 m/s)
  4. worker_follow_bend_90_inside_obstacle.sdf (1.8 m aisle, 90 deg bend, 0.6 m inner box, 6 m onward)
  5. worker_follow_crossing_bystander.sdf     (independent moving bystander, distinct clothing)
  6. worker_follow_pillar_occlusion.sdf       (0.6 m LiDAR-visible pillar, ~1.27 s full occlusion)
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
    generate_sparse_ceiling_blobs,
    render_ceiling_blobs_xml,
    render_warehouse_ceiling_xml,
)
import worker_follow_realistic_scenes as realistic  # noqa: E402
import worker_follow_world_gen as base  # noqa: E402

LOCK_DWELL_S = 15.0
FINAL_DWELL_S = 600.0
BASE_WALK_SPEED_MPS = 0.80
FAST_WALK_SPEED_MPS = 1.55
WALL_H_M = 3.60
WALL_T_M = base.WALL_THICK_M
CEILING_Z_M = base.CEILING_Z_M

SCENES: tuple[str, ...] = (
    "passable_obstacle",
    "temp_blockage",
    "speed_change",
    "bend_90_inside_obstacle",
    "crossing_bystander",
    "pillar_occlusion",
)
REALISTIC_SCENES: tuple[str, ...] = realistic.REALISTIC_SCENES
ALL_SCENES: tuple[str, ...] = SCENES + REALISTIC_SCENES


def _polygon_walls_xml(model_name: str, verts_ccw: list[tuple[float, float]]) -> str:
    n = len(verts_ccw)
    is_convex: list[bool] = []
    for i in range(n):
        ax, ay = verts_ccw[(i - 1) % n]
        bx, by = verts_ccw[i]
        cx, cy = verts_ccw[(i + 1) % n]
        is_convex.append(((bx - ax) * (cy - by) - (by - ay) * (cx - bx)) > 0.0)

    dado_h, stripe_h = 1.50, 0.10
    upper_h = WALL_H_M - dado_h - stripe_h
    upper_cz = dado_h + stripe_h + 0.5 * upper_h
    dado_rgba, stripe_rgba, upper_rgba = "0.56 0.58 0.61 1", "0.18 0.36 0.58 1", "0.78 0.80 0.83 1"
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


def _static_box_model_xml(
    model_name: str,
    cx: float,
    cy: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: str,
    accent_rgba: str = "0.18 0.20 0.24 1",
) -> str:
    cz = 0.5 * sz
    band_z = min(0.22, sz * 0.25)
    return f"""    <model name="{model_name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} 0.000 0 0 0</pose>
      <link name="body">
        <collision name="box_col">
          <pose>0 0 {cz:.3f} 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        </collision>
        <visual name="box_vis">
          <pose>0 0 {cz:.3f} 0 0 0</pose>
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
        <visual name="box_band_vis">
          <pose>0 0 {band_z:.3f} 0 0 0</pose>
          <geometry><box><size>{sx + 0.006:.3f} {sy + 0.006:.3f} 0.100</size></box></geometry>
          <material><ambient>{accent_rgba}</ambient><diffuse>{accent_rgba}</diffuse></material>
        </visual>
      </link>
    </model>"""


def _kinematic_blockage_model_xml(
    model_name: str,
    pose_xyz_yaw: tuple[float, float, float, float],
    sx_along_motion: float,
    sy_across_motion: float,
    sz: float,
    waypoints_5: tuple[tuple[float, float, float, float, float], ...],
    *,
    speed_mps: float = 1.50,
) -> str:
    x0, y0, z0, yaw0 = pose_xyz_yaw
    cz = 0.5 * sz
    wp_lines = "\n".join(
        f"        <waypoint>{wx:.3f} {wy:.3f} {wyaw:.4f} {wp:.2f} {sv:.3f}</waypoint>"
        for wx, wy, wyaw, wp, sv in waypoints_5
    )
    return f"""    <model name="{model_name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x0:.3f} {y0:.3f} {z0:.3f} 0 0 {yaw0:.4f}</pose>
      <link name="barrier_body">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 {cz:.3f} 0 0 0</pose>
          <mass>80.00</mass>
          <inertia><ixx>10.0</ixx><iyy>10.0</iyy><izz>10.0</izz></inertia>
        </inertial>
        <collision name="barrier_col">
          <pose>0 0 {cz:.3f} 0 0 0</pose>
          <geometry><box><size>{sx_along_motion:.3f} {sy_across_motion:.3f} {sz:.3f}</size></box></geometry>
        </collision>
        <visual name="barrier_vis">
          <pose>0 0 {cz:.3f} 0 0 0</pose>
          <geometry><box><size>{sx_along_motion:.3f} {sy_across_motion:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>0.92 0.68 0.08 1</ambient><diffuse>0.94 0.72 0.10 1</diffuse></material>
        </visual>
        <visual name="barrier_stripe_low">
          <pose>0 0 0.250 0 0 0</pose>
          <geometry><box><size>{sx_along_motion + 0.006:.3f} {sy_across_motion + 0.006:.3f} 0.140</size></box></geometry>
          <material><ambient>0.12 0.12 0.14 1</ambient><diffuse>0.12 0.12 0.14 1</diffuse></material>
        </visual>
        <visual name="barrier_stripe_high">
          <pose>0 0 0.800 0 0 0</pose>
          <geometry><box><size>{sx_along_motion + 0.006:.3f} {sy_across_motion + 0.006:.3f} 0.140</size></box></geometry>
          <material><ambient>0.12 0.12 0.14 1</ambient><diffuse>0.12 0.12 0.14 1</diffuse></material>
        </visual>
      </link>
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{speed_mps:.2f}</speed_mps>
        <stride_length_m>1.30</stride_length_m>
        <max_leg_swing_rad>0.00</max_leg_swing_rad>
        <max_arm_swing_rad>0.00</max_arm_swing_rad>
        <z_m>0.00</z_m>
        <loop>false</loop>
        <publish_truth>true</publish_truth>
        <truth_id>{model_name}</truth_id>
        <truth_role>obstacle</truth_role>
{wp_lines}
      </plugin>
    </model>"""


def _wrap_world_sdf(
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
    ceiling_xml = render_warehouse_ceiling_xml(x0 - 0.5, x1 + 0.5, y0 - 0.5, y1 + 0.5, CEILING_Z_M)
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
      <attenuation><range>20</range><constant>0.45</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(light_xy, start=1)
    )
    joined_body = "\n\n".join(b for b in body_blocks if b)
    sdf = f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/worker_follow_suite_gen.py ({world_name}); edit the generator, not this file. -->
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

    <scene>
      <ambient>0.50 0.51 0.53 1</ambient>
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
        <ambient_light>0.52 0.53 0.55</ambient_light>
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
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.36 0.38 0.40 1</ambient><diffuse>0.39 0.41 0.43 1</diffuse><specular>0.08 0.08 0.08 1</specular></material>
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


def _wps_to_meta(wps: tuple[tuple, ...], default_speed: float) -> list[dict]:
    out = []
    for wp in wps:
        if len(wp) == 3:
            out.append({"x_m": wp[0], "y_m": wp[1], "pause_s": wp[2], "speed_mps": default_speed})
        elif len(wp) == 4:
            out.append({"x_m": wp[0], "y_m": wp[1], "dwell_yaw_rad": wp[2], "pause_s": wp[3], "speed_mps": default_speed})
        else:
            out.append({"x_m": wp[0], "y_m": wp[1], "dwell_yaw_rad": wp[2], "pause_s": wp[3], "speed_mps": wp[4]})
    return out


def compute_pillar_occlusion_summary(
    wps: tuple[tuple, ...],
    speed_mps: float,
    pillar_aabb: tuple[float, float, float, float],
) -> dict[str, float]:
    """Compute exact 2D geometric full-body (torso radius 0.17 m) occlusion duration."""
    pts_xy = [(w[0], w[1]) for w in wps]
    dwell = wps[0][2] if len(wps[0]) == 3 else wps[0][3]

    def sample_xy(t: float) -> tuple[float, float]:
        if t <= dwell:
            return pts_xy[0]
        rem = (t - dwell) * speed_mps
        for i in range(len(pts_xy) - 1):
            ax, ay = pts_xy[i]
            bx, by = pts_xy[i + 1]
            d = math.hypot(bx - ax, by - ay)
            if rem <= d:
                u = rem / d if d > 0.0 else 0.0
                return ax + (bx - ax) * u, ay + (by - ay) * u
            rem -= d
        return pts_xy[-1]

    def seg_hits(x0: float, y0: float, x1: float, y1: float) -> bool:
        xmin, xmax, ymin, ymax = pillar_aabb
        dx, dy = x1 - x0, y1 - y0
        t0, t1 = 0.0, 1.0
        for p, q in ((-dx, x0 - xmin), (dx, xmax - x0), (-dy, y0 - ymin), (dy, ymax - y0)):
            if abs(p) < 1e-12:
                if q < 0.0:
                    return False
            else:
                r = q / p
                if p < 0.0:
                    if r > t1:
                        return False
                    if r > t0:
                        t0 = r
                else:
                    if r < t0:
                        return False
                    if r < t1:
                        t1 = r
        return t0 <= t1

    out: dict[str, float] = {}
    for key, rfn in (
        ("full_occlusion_s_static_6p5m", lambda w: (6.5, 0.0)),
        ("full_occlusion_s_follow_2p0m", lambda w: (max(0.0, w[0] - 2.0), 0.0)),
        ("full_occlusion_s_follow_2p3m", lambda w: (max(0.0, w[0] - 2.3), 0.0)),
        ("full_occlusion_s_follow_2p6m", lambda w: (max(0.0, w[0] - 2.6), 0.0)),
    ):
        ft: list[float] = []
        for k in range(int(dwell * 100), int((dwell + 25.0) * 100)):
            t = k * 0.01
            wx, wy = sample_xy(t)
            rx, ry = rfn((wx, wy))
            ang = math.atan2(wy - ry, wx - rx) + 0.5 * math.pi
            body_pts = [(wx + s * math.cos(ang), wy + s * math.sin(ang)) for s in (-base.TORSO_RADIUS_M, 0.0, base.TORSO_RADIUS_M)]
            if all(seg_hits(rx, ry, bx, by) for bx, by in body_pts):
                ft.append(t)
        out[key] = round(ft[-1] - ft[0], 2) if len(ft) >= 2 else 0.0
    return out


def build_scene(scene_key: str) -> tuple[str, dict]:
    robot_start = (0.0, 0.0, 0.02, 0.0)
    truth_note = "GZ_GROUND_TRUTH tcp://127.0.0.1:(26595+100*slot) (--expose-ground-truth) people[] field; scoring only, never tracker input."

    if scene_key == "passable_obstacle":
        wname = "worker_follow_passable_obstacle"
        walls = _polygon_walls_xml("corridor_walls", _rect_verts(-2.5, 20.0, -1.5, 1.5))
        crate = _static_box_model_xml("passable_route_obstacle", 8.0, -0.55, 0.70, 0.70, 1.00, "0.78 0.45 0.14 1")
        wps = (
            (2.0, 0.0, LOCK_DWELL_S),
            (6.2, 0.0, 0.0),
            (7.1, 0.65, 0.0),
            (8.9, 0.65, 0.0),
            (9.8, 0.0, 0.0),
            (16.5, 0.0, FINAL_DWELL_S),
        )
        worker = base._render_person_model_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), base.TRACKED_WORKER_LOOK, False, wps,
            loop=False, speed_mps=BASE_WALK_SPEED_MPS, publish_truth=True, truth_id="target_worker", truth_role="target",
        )
        sdf, nblobs = _wrap_world_sdf(
            wname, "-1.5 -5.5 6.8 0 0.72 0.70", (-2.5, 20.0, -1.5, 1.5), 202612211,
            ((1.0, 0.0), (8.0, 0.0), (15.5, 0.0)), [walls, crate, worker],
        )
        meta = {
            "schema_version": 1, "scene": scene_key, "world": f"{wname}.sdf",
            "robot_start_pose": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0},
            "aisle_width_m": 3.0,
            "obstacle": {"model_name": "passable_route_obstacle", "center_xy_m": [8.0, -0.55], "size_xyz_m": [0.70, 0.70, 1.00], "clear_pass_lane_m": 1.70},
            "people": [{"id": "target_worker", "model_name": "walking_worker", "role": "target", "actor": "human_actor", "lock_dwell_s": LOCK_DWELL_S, "waypoints": _wps_to_meta(wps, BASE_WALK_SPEED_MPS)}],
            "truth_channel": truth_note, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M},
        }
        return sdf, meta

    if scene_key == "temp_blockage":
        wname = "worker_follow_temp_blockage"
        # 2.2 m wide corridor with south alcove pocket at x in [6.30, 7.30], y in [-3.40, -1.10] for the removable barrier.
        verts = [
            (-2.5, -1.1), (6.3, -1.1), (6.3, -3.4), (7.3, -3.4), (7.3, -1.1),
            (20.0, -1.1), (20.0, 1.1), (-2.5, 1.1),
        ]
        walls = _polygon_walls_xml("corridor_walls", verts)
        wps_worker = ((2.0, 0.0, LOCK_DWELL_S), (16.0, 0.0, FINAL_DWELL_S))
        worker = base._render_person_model_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), base.TRACKED_WORKER_LOOK, False, wps_worker,
            loop=False, speed_mps=BASE_WALK_SPEED_MPS, publish_truth=True, truth_id="target_worker", truth_role="target",
        )
        # Worker passes x=6.80 at t=21.0 s (clears x=7.30 at t=21.625 s).
        # Barrier enters at t=22.0 s, reaches full blockage y=0.0 at t=23.5 s, holds 8.0 s until t=31.5 s, clears completely at t=33.0 s.
        # Local box sx=2.04 (along Y at yaw=pi/2), sy=0.60 (along X) => 0.60 m thick x 2.04 m wide in 2.20 m aisle!
        half_pi = 0.5 * math.pi
        wps_bar = (
            (6.80, -2.25, half_pi, 22.00, 1.50),
            (6.80, 0.00, half_pi, 8.00, 1.50),
            (6.80, -2.25, half_pi, FINAL_DWELL_S, 1.50),
        )
        barrier = _kinematic_blockage_model_xml(
            "temp_blockage_obstacle", (6.80, -2.25, 0.0, half_pi), 2.04, 0.60, 1.10, wps_bar, speed_mps=1.50,
        )
        sdf, nblobs = _wrap_world_sdf(
            wname, "1.0 -6.2 7.2 0 0.78 0.85", (-2.5, 20.0, -1.1, 1.1), 202612212,
            ((1.0, 0.0), (7.5, 0.0), (15.5, 0.0)), [walls, worker, barrier],
        )
        meta = {
            "schema_version": 1, "scene": scene_key, "world": f"{wname}.sdf",
            "robot_start_pose": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0},
            "aisle_width_m": 2.2,
            "temporary_blockage": {
                "model_name": "temp_blockage_obstacle",
                "world_size_xyz_m": [0.60, 2.04, 1.10],
                "corridor_x_m": 6.80,
                "worker_cross_x_sim_s": 21.0,
                "enter_start_sim_s": 22.0,
                "fully_blocked_sim_s": [23.5, 31.5],
                "fully_removed_sim_s": 33.0,
                "residual_gap_per_side_m": 0.08,
            },
            "people": [{"id": "target_worker", "model_name": "walking_worker", "role": "target", "actor": "human_actor", "lock_dwell_s": LOCK_DWELL_S, "waypoints": _wps_to_meta(wps_worker, BASE_WALK_SPEED_MPS)}],
            "truth_channel": truth_note, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M},
        }
        return sdf, meta

    if scene_key == "speed_change":
        wname = "worker_follow_speed_change"
        walls = _polygon_walls_xml("corridor_walls", _rect_verts(-2.5, 22.0, -1.5, 1.5))
        # 15 s lock dwell -> 0.80 m/s for 5 s (4.0 m) -> 1.55 m/s for 4.0 s (6.20 m) -> 0.80 m/s for 8.0 s (6.40 m)
        wps = (
            (2.0, 0.0, 0.0, LOCK_DWELL_S, BASE_WALK_SPEED_MPS),
            (6.0, 0.0, 0.0, 0.0, FAST_WALK_SPEED_MPS),
            (12.2, 0.0, 0.0, 0.0, BASE_WALK_SPEED_MPS),
            (18.6, 0.0, 0.0, FINAL_DWELL_S, BASE_WALK_SPEED_MPS),
        )
        worker = base._render_person_model_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), base.TRACKED_WORKER_LOOK, False, wps,
            loop=False, speed_mps=BASE_WALK_SPEED_MPS, publish_truth=True, truth_id="target_worker", truth_role="target",
        )
        sdf, nblobs = _wrap_world_sdf(
            wname, "1.5 -6.0 7.0 0 0.72 0.78", (-2.5, 22.0, -1.5, 1.5), 202612213,
            ((1.0, 0.0), (9.5, 0.0), (18.0, 0.0)), [walls, worker],
        )
        meta = {
            "schema_version": 1, "scene": scene_key, "world": f"{wname}.sdf",
            "robot_start_pose": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0},
            "aisle_width_m": 3.0,
            "speed_profile": [
                {"phase": "lock_dwell", "t_sim_s": [0.0, 15.0], "speed_mps": 0.0},
                {"phase": "base_walk_1", "t_sim_s": [15.0, 20.0], "speed_mps": BASE_WALK_SPEED_MPS},
                {"phase": "fast_burst", "t_sim_s": [20.0, 24.0], "speed_mps": FAST_WALK_SPEED_MPS},
                {"phase": "base_walk_2", "t_sim_s": [24.0, 32.0], "speed_mps": BASE_WALK_SPEED_MPS},
            ],
            "people": [{"id": "target_worker", "model_name": "walking_worker", "role": "target", "actor": "human_actor", "lock_dwell_s": LOCK_DWELL_S, "waypoints": _wps_to_meta(wps, BASE_WALK_SPEED_MPS)}],
            "truth_channel": truth_note, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M},
        }
        return sdf, meta

    if scene_key == "bend_90_inside_obstacle":
        wname = "worker_follow_bend_90_inside_obstacle"
        # 1.80 m clear aisle width (half_w = 0.90 m); bend center (8.00, 0.00); onward leg south to y = -8.50 (>= 6 m travel).
        verts = [
            (-2.0, -0.9), (7.1, -0.9), (7.1, -8.5), (8.9, -8.5), (8.9, 0.9), (-2.0, 0.9),
        ]
        walls = _polygon_walls_xml("bend_walls", verts)
        # 0.60 m square inside obstruction flush with the inner bend corner (7.10, -0.90): x in [7.10, 7.70], y in [-0.90, -0.30]
        inner_box = _static_box_model_xml("inner_bend_obstacle", 7.40, -0.60, 0.60, 0.60, 1.20, "0.76 0.34 0.14 1")
        wps = (
            (2.0, 0.0, LOCK_DWELL_S),
            (6.5, 0.0, 0.0),
            (8.30, 0.25, 0.0),
            (8.30, -1.50, 0.0),
            (8.00, -6.00, FINAL_DWELL_S),
        )
        worker = base._render_person_model_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), base.TRACKED_WORKER_LOOK, False, wps,
            loop=False, speed_mps=BASE_WALK_SPEED_MPS, publish_truth=True, truth_id="target_worker", truth_role="target",
        )
        sdf, nblobs = _wrap_world_sdf(
            wname, "2.5 -7.5 8.8 0 0.85 0.95", (-2.0, 8.9, -8.5, 0.9), 202612214,
            ((1.0, 0.0), (7.8, 0.0), (8.0, -5.5)), [walls, inner_box, worker],
            exclude_boxes=((-2.0, 7.0, -8.5, -1.0),),
        )
        meta = {
            "schema_version": 1, "scene": scene_key, "world": f"{wname}.sdf",
            "robot_start_pose": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0},
            "aisle_width_m": 1.80, "bend_angle_deg": 90.0, "onward_travel_m": 6.0,
            "inner_bend_obstacle": {"model_name": "inner_bend_obstacle", "center_xy_m": [7.40, -0.60], "size_xyz_m": [0.60, 0.60, 1.20], "flush_inner_corner_xy_m": [7.10, -0.90], "outer_clear_width_m": 1.20},
            "people": [{"id": "target_worker", "model_name": "walking_worker", "role": "target", "actor": "human_actor", "lock_dwell_s": LOCK_DWELL_S, "waypoints": _wps_to_meta(wps, BASE_WALK_SPEED_MPS)}],
            "truth_channel": truth_note, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M},
        }
        return sdf, meta

    if scene_key == "crossing_bystander":
        wname = "worker_follow_crossing_bystander"
        verts = [
            (-2.5, -2.0), (6.5, -2.0), (6.5, -3.4), (8.5, -3.4), (8.5, -2.0),
            (20.0, -2.0), (20.0, 2.0), (8.5, 2.0), (8.5, 3.4), (6.5, 3.4), (6.5, 2.0), (-2.5, 2.0),
        ]
        walls = _polygon_walls_xml("hall_walls", verts)
        wps_target = ((2.0, 0.0, LOCK_DWELL_S), (16.5, 0.0, FINAL_DWELL_S))
        # Target passes x=7.50 at t=21.875 s. Bystander crosses (7.50, 0.0) at t=22.94 s (0.85 m behind target, in front of robot!).
        wps_bystander = ((7.5, 2.60, -0.5 * math.pi, 20.20, 0.95), (7.5, -2.60, -0.5 * math.pi, FINAL_DWELL_S, 0.95))
        worker = base._render_person_model_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), base.TRACKED_WORKER_LOOK, False, wps_target,
            loop=False, speed_mps=BASE_WALK_SPEED_MPS, actor_model_dir="human_actor",
            publish_truth=True, truth_id="target_worker", truth_role="target",
        )
        bystander = base._render_person_model_xml(
            "bystander_crossing", (7.5, 2.60, 0.0, -0.5 * math.pi), base.BYSTANDER_LOOK, False, wps_bystander,
            loop=False, speed_mps=0.95, actor_model_dir="human_actor_bystander",
            publish_truth=True, truth_id="bystander_1", truth_role="bystander",
        )
        sdf, nblobs = _wrap_world_sdf(
            wname, "1.5 -6.5 7.5 0 0.78 0.85", (-2.5, 20.0, -2.0, 2.0), 202612215,
            ((1.0, 0.0), (7.5, 0.0), (15.5, 0.0)), [walls, worker, bystander],
        )
        meta = {
            "schema_version": 1, "scene": scene_key, "world": f"{wname}.sdf",
            "robot_start_pose": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0},
            "aisle_width_m": 4.0,
            "crossing_event": {"x_m": 7.5, "target_cross_sim_s": 21.875, "bystander_cross_sim_s": 22.937},
            "people": [
                {"id": "target_worker", "model_name": "walking_worker", "role": "target", "actor": "human_actor", "clothing": "purple_shirt_tan_shorts", "lock_dwell_s": LOCK_DWELL_S, "waypoints": _wps_to_meta(wps_target, BASE_WALK_SPEED_MPS)},
                {"id": "bystander_1", "model_name": "bystander_crossing", "role": "bystander", "actor": "human_actor_bystander", "clothing": "red_shirt_navy_shorts", "waypoints": _wps_to_meta(wps_bystander, 0.95)},
            ],
            "truth_channel": truth_note, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M},
        }
        return sdf, meta

    if scene_key == "pillar_occlusion":
        wname = "worker_follow_pillar_occlusion"
        walls = _polygon_walls_xml("hall_walls", _rect_verts(-2.5, 20.0, -1.8, 2.2))
        pillar = _static_box_model_xml("occlusion_pillar", 8.50, 0.70, 0.60, 0.60, 3.20, "0.52 0.55 0.60 1", "0.85 0.62 0.10 1")
        wps = (
            (2.0, 0.0, LOCK_DWELL_S),
            (6.5, 0.0, 0.0),
            (7.6, 1.45, 0.0),
            (9.5, 1.45, 0.0),
            (10.6, 0.0, 0.0),
            (16.5, 0.0, FINAL_DWELL_S),
        )
        occ = compute_pillar_occlusion_summary(wps, BASE_WALK_SPEED_MPS, (8.20, 8.80, 0.40, 1.00))
        worker = base._render_person_model_xml(
            "walking_worker", (2.0, 0.0, 0.0, 0.0), base.TRACKED_WORKER_LOOK, False, wps,
            loop=False, speed_mps=BASE_WALK_SPEED_MPS, publish_truth=True, truth_id="target_worker", truth_role="target",
        )
        sdf, nblobs = _wrap_world_sdf(
            wname, "1.5 -6.0 7.2 0 0.75 0.85", (-2.5, 20.0, -1.8, 2.2), 202612216,
            ((1.0, 0.0), (8.5, -0.5), (15.5, 0.0)), [walls, pillar, worker],
            exclude_boxes=((8.0, 9.0, 0.2, 1.2),),
        )
        meta = {
            "schema_version": 1, "scene": scene_key, "world": f"{wname}.sdf",
            "robot_start_pose": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0},
            "aisle_width_m": 4.0,
            "pillar": {"model_name": "occlusion_pillar", "center_xy_m": [8.50, 0.70], "size_xyz_m": [0.60, 0.60, 3.20], "lidar_visible": True},
            "measured_geometric_occlusion": occ,
            "people": [{"id": "target_worker", "model_name": "walking_worker", "role": "target", "actor": "human_actor", "lock_dwell_s": LOCK_DWELL_S, "waypoints": _wps_to_meta(wps, BASE_WALK_SPEED_MPS)}],
            "truth_channel": truth_note, "ceiling": {"z_m": CEILING_Z_M, "blob_count": nblobs, "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M},
        }
        return sdf, meta

    if scene_key in REALISTIC_SCENES:
        return realistic.build_realistic_scene(scene_key)

    raise ValueError(f"Unknown scene_key: {scene_key}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_worlds = Path(__file__).resolve().parents[2] / "worlds" / "human_interaction"
    parser.add_argument("--scene", choices=("all", "stock", "realistic") + ALL_SCENES, default="all")
    parser.add_argument("--out-dir", type=Path, default=default_worlds)
    args = parser.parse_args()

    if args.scene == "all":
        keys = ALL_SCENES
    elif args.scene == "stock":
        keys = SCENES
    elif args.scene == "realistic":
        keys = REALISTIC_SCENES
    else:
        keys = (args.scene,)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    for key in keys:
        sdf, meta = build_scene(key)
        sdf_path = args.out_dir / meta["world"]
        json_path = args.out_dir / meta["world"].replace(".sdf", "_route.json")
        sdf_path.write_text(sdf, encoding="utf-8")
        json_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
        print(f"Wrote {sdf_path.name} and {json_path.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
