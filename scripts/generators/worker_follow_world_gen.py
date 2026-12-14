#!/usr/bin/env python3
"""Gazebo Jetty walking-person scene generator for worker following.

Zero external dependencies (Python stdlib only). Builds a 26 m x 14 m warehouse
corridor loop with an animated 3D human walking actor paired with a synchronized
collision-only kinematic model (driven by WalkingPersonPlugin) and a standing
bystander beside the straightaway. Every collision shape is a <box>, <cylinder>,
<sphere>, or ground_plane <plane> so SweptLidarPlugin ray-traces both legs at
2D LiDAR height (0.12-0.21 m) and check_world_primitives.py passes with zero
network/Fuel URIs.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path

HALL_X_MIN_M = -3.0
HALL_X_MAX_M = 23.0
HALL_Y_MIN_M = -7.0
HALL_Y_MAX_M = 7.0
WALL_HEIGHT_M = 3.0
WALL_THICK_M = 0.20

ISLAND_X_MIN_M = 6.0
ISLAND_X_MAX_M = 14.0
ISLAND_Y_MIN_M = -1.0
ISLAND_Y_MAX_M = 2.0
ISLAND_HEIGHT_M = 2.2

ROBOT_START_POSE = (0.0, -4.0, 0.02, 0.0)
BYSTANDER_POSE = (9.5, -5.6, 0.0, math.pi / 2.0)

# Humanoid dimensions (metres, adult ~1.72 m tall; legs span z in [0.02, 0.86] m).
LEG_RADIUS_M = 0.065
LEG_LENGTH_M = 0.84
HIP_Z_M = 0.86
HIP_HALF_SEP_Y_M = 0.11
TORSO_RADIUS_M = 0.17
TORSO_LENGTH_M = 0.60
TORSO_CENTER_Z_M = 1.16
HEAD_RADIUS_M = 0.11
HEAD_CENTER_Z_M = 1.59
ARM_RADIUS_M = 0.045
ARM_LENGTH_M = 0.58
SHOULDER_Z_M = 1.42
SHOULDER_HALF_SEP_Y_M = 0.23

WALKING_SPEED_MPS = 1.00
STRIDE_LENGTH_M = 1.30
MAX_LEG_SWING_RAD = 0.35
MAX_ARM_SWING_RAD = 0.25

HUMAN_ACTOR_WALK_URI = "file:///opt/gazebo_sim/models/human_actor/walk.dae"
HUMAN_ACTOR_STAND_URI = "file:///opt/gazebo_sim/models/human_actor/stand.dae"
# Gazebo SceneManager zeroes the skeleton root joint's translation during skeletal animation;
# Spine1 sits at z=0.898 m in bind pose, so lifting actor trajectory z by 0.900 m places shoes on z=0.
HUMAN_ACTOR_Z_OFFSET_M = 0.900

# Waypoints (x_m, y_m, pause_s): 2.0 m ahead of robot -> straightaway -> stop -> loop.
WALK_WAYPOINTS: tuple[tuple[float, float, float], ...] = (
    (2.0, -4.0, 2.0),
    (17.5, -4.0, 2.0),
    (17.5, 4.5, 1.0),
    (2.0, 4.5, 1.5),
)

LANDMARK_POSTS_XY: tuple[tuple[float, float], ...] = (
    (2.0, -6.75),
    (10.0, -6.75),
    (18.0, -6.75),
    (2.0, 6.75),
    (10.0, 6.75),
    (18.0, 6.75),
)


@dataclass(frozen=True)
class WorkerAppearance:
    vest_rgba: str
    band_rgba: str
    pants_rgba: str
    shirt_rgba: str
    skin_rgba: str
    helmet_rgba: str


TRACKED_WORKER_LOOK = WorkerAppearance(
    vest_rgba="0.85 0.92 0.10 1",
    band_rgba="0.95 0.42 0.05 1",
    pants_rgba="0.16 0.18 0.22 1",
    shirt_rgba="0.22 0.26 0.32 1",
    skin_rgba="0.88 0.72 0.58 1",
    helmet_rgba="0.95 0.80 0.08 1",
)

BYSTANDER_LOOK = WorkerAppearance(
    vest_rgba="0.18 0.25 0.40 1",
    band_rgba="0.30 0.36 0.48 1",
    pants_rgba="0.22 0.22 0.24 1",
    shirt_rgba="0.18 0.25 0.40 1",
    skin_rgba="0.85 0.69 0.56 1",
    helmet_rgba="0.85 0.87 0.90 1",
)


def _box_link_xml(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, rgba: str) -> str:
    return (
        f'        <collision name="{name}_col"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
        f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>\n'
        f'        <visual name="{name}_vis"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
        f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>\n'
        f'          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>'
    )


def _limb_link_xml(
    name: str,
    pivot_y: float,
    pivot_z: float,
    radius: float,
    length: float,
    rgba: str,
    mass_kg: float,
    *,
    include_visual: bool = False,
) -> str:
    half_len = length * 0.5
    ixx = mass_kg * (3.0 * radius * radius + length * length) / 12.0
    izz = 0.5 * mass_kg * radius * radius
    vis_block = (
        f"""
        <visual name="{name}_vis">
          <pose>0 0 {-half_len:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>"""
        if include_visual
        else ""
    )
    return f"""      <link name="{name}">
        <pose>0.000 {pivot_y:.3f} {pivot_z:.3f} 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 {-half_len:.3f} 0 0 0</pose>
          <mass>{mass_kg:.2f}</mass>
          <inertia><ixx>{ixx:.4f}</ixx><iyy>{ixx:.4f}</iyy><izz>{izz:.4f}</izz></inertia>
        </inertial>
        <collision name="{name}_col">
          <pose>0 0 {-half_len:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>
        </collision>{vis_block}
      </link>"""


def render_human_actor_xml(
    actor_name: str,
    pose_xyz_yaw: tuple[float, float, float, float],
    *,
    speed_mps: float = WALKING_SPEED_MPS,
    waypoints: tuple[tuple[float, float, float | None, float], ...] | None = None,
    loop: bool = True,
) -> str:
    """Render an offline animated 3D human <actor> synchronized to WalkingPersonTrajectory.

    Every actor declares `walk` then `stand` in identical order so Gazebo's shared
    skeleton animation registry maps animation indices consistently across all actors
    in a world. `interpolate_x` is false because `walk.dae` is an in-place walk cycle.
    """
    x0, y0, z0, yaw0 = pose_xyz_yaw
    actor_z = z0 + HUMAN_ACTOR_Z_OFFSET_M
    trajectories: list[str] = []
    if not waypoints:
        trajectories.append(
            f"""        <trajectory id="0" type="stand">
          <waypoint>
            <time>0.000</time>
            <pose>{x0:.3f} {y0:.3f} {actor_z:.3f} 0 0 {yaw0:.4f}</pose>
          </waypoint>
          <waypoint>
            <time>2.000</time>
            <pose>{x0:.3f} {y0:.3f} {actor_z:.3f} 0 0 {yaw0:.4f}</pose>
          </waypoint>
        </trajectory>"""
        )
    else:
        n = len(waypoints)
        seg_count = n if loop else (n - 1)
        current_yaw = yaw0
        for i in range(seg_count):
            ax, ay, _, _ = waypoints[i]
            bx, by, _, _ = waypoints[(i + 1) % n]
            if math.hypot(bx - ax, by - ay) > 1e-9:
                current_yaw = math.atan2(by - ay, bx - ax)
                break
        traj_id = 0
        for i in range(seg_count):
            ax, ay, dwell_yaw, pause_s = waypoints[i]
            bx, by, _, _ = waypoints[(i + 1) % n]
            dist = math.hypot(bx - ax, by - ay)
            seg_yaw = math.atan2(by - ay, bx - ax) if dist > 1e-9 else current_yaw
            if pause_s > 0.0:
                pause_yaw = dwell_yaw if dwell_yaw is not None else (seg_yaw if i == 0 else current_yaw)
                trajectories.append(
                    f"""        <trajectory id="{traj_id}" type="stand">
          <waypoint>
            <time>0.000</time>
            <pose>{ax:.3f} {ay:.3f} {actor_z:.3f} 0 0 {pause_yaw:.4f}</pose>
          </waypoint>
          <waypoint>
            <time>{pause_s:.3f}</time>
            <pose>{ax:.3f} {ay:.3f} {actor_z:.3f} 0 0 {pause_yaw:.4f}</pose>
          </waypoint>
        </trajectory>"""
                )
                traj_id += 1
            if dist > 1e-9:
                dur = dist / speed_mps
                trajectories.append(
                    f"""        <trajectory id="{traj_id}" type="walk">
          <waypoint>
            <time>0.000</time>
            <pose>{ax:.3f} {ay:.3f} {actor_z:.3f} 0 0 {seg_yaw:.4f}</pose>
          </waypoint>
          <waypoint>
            <time>{dur:.3f}</time>
            <pose>{bx:.3f} {by:.3f} {actor_z:.3f} 0 0 {seg_yaw:.4f}</pose>
          </waypoint>
        </trajectory>"""
                )
                traj_id += 1
                current_yaw = seg_yaw
        if not loop and waypoints[-1][3] > 0.0:
            lx, ly, ldwell, lpause = waypoints[-1]
            lyaw = ldwell if ldwell is not None else current_yaw
            trajectories.append(
                f"""        <trajectory id="{traj_id}" type="stand">
          <waypoint>
            <time>0.000</time>
            <pose>{lx:.3f} {ly:.3f} {actor_z:.3f} 0 0 {lyaw:.4f}</pose>
          </waypoint>
          <waypoint>
            <time>{lpause:.3f}</time>
            <pose>{lx:.3f} {ly:.3f} {actor_z:.3f} 0 0 {lyaw:.4f}</pose>
          </waypoint>
        </trajectory>"""
            )
    traj_xml = "\n".join(trajectories)
    loop_str = "true" if (loop or not waypoints) else "false"
    return f"""    <actor name="{actor_name}">
      <skin>
        <filename>{HUMAN_ACTOR_WALK_URI}</filename>
        <scale>1.0</scale>
      </skin>
      <animation name="walk">
        <filename>{HUMAN_ACTOR_WALK_URI}</filename>
        <scale>1.0</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <animation name="stand">
        <filename>{HUMAN_ACTOR_STAND_URI}</filename>
        <scale>1.0</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <script>
        <loop>{loop_str}</loop>
        <delay_start>0.000</delay_start>
        <auto_start>true</auto_start>
{traj_xml}
      </script>
    </actor>"""


def _revolute_joint_xml(name: str, child: str, limit_rad: float) -> str:
    return f"""      <joint name="{name}" type="revolute">
        <parent>torso</parent>
        <child>{child}</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>{-limit_rad:.3f}</lower><upper>{limit_rad:.3f}</upper></limit>
        </axis>
      </joint>"""


def _render_person_model_xml(
    model_name: str,
    pose_xyz_yaw: tuple[float, float, float, float],
    look: WorkerAppearance,
    static_model: bool,
    waypoints: tuple[tuple[float, float, float], ...] | None = None,
) -> str:
    x, y, z, yaw = pose_xyz_yaw
    if static_model:
        leg_cz = HIP_Z_M - LEG_LENGTH_M * 0.5
        arm_cz = SHOULDER_Z_M - ARM_LENGTH_M * 0.5
        actor_xml = render_human_actor_xml(f"{model_name}_actor", pose_xyz_yaw)
        return f"""    <model name="{model_name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="body">
        <collision name="left_leg_col">
          <pose>0 {HIP_HALF_SEP_Y_M:.3f} {leg_cz:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{LEG_RADIUS_M:.3f}</radius><length>{LEG_LENGTH_M:.3f}</length></cylinder></geometry>
        </collision>
        <collision name="right_leg_col">
          <pose>0 {-HIP_HALF_SEP_Y_M:.3f} {leg_cz:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{LEG_RADIUS_M:.3f}</radius><length>{LEG_LENGTH_M:.3f}</length></cylinder></geometry>
        </collision>
        <collision name="torso_col">
          <pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{TORSO_RADIUS_M:.3f}</radius><length>{TORSO_LENGTH_M:.3f}</length></cylinder></geometry>
        </collision>
        <collision name="head_col">
          <pose>0 0 {HEAD_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{HEAD_RADIUS_M:.3f}</radius></sphere></geometry>
        </collision>
        <collision name="left_arm_col">
          <pose>0 {SHOULDER_HALF_SEP_Y_M:.3f} {arm_cz:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{ARM_RADIUS_M:.3f}</radius><length>{ARM_LENGTH_M:.3f}</length></cylinder></geometry>
        </collision>
        <collision name="right_arm_col">
          <pose>0 {-SHOULDER_HALF_SEP_Y_M:.3f} {arm_cz:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{ARM_RADIUS_M:.3f}</radius><length>{ARM_LENGTH_M:.3f}</length></cylinder></geometry>
        </collision>
      </link>
    </model>

{actor_xml}"""

    wp_lines = "\n".join(f"        <waypoint>{wx:.3f} {wy:.3f} {wp:.2f}</waypoint>" for wx, wy, wp in (waypoints or ()))
    left_leg = _limb_link_xml("left_leg", HIP_HALF_SEP_Y_M, HIP_Z_M, LEG_RADIUS_M, LEG_LENGTH_M, look.pants_rgba, 11.0, include_visual=False)
    right_leg = _limb_link_xml("right_leg", -HIP_HALF_SEP_Y_M, HIP_Z_M, LEG_RADIUS_M, LEG_LENGTH_M, look.pants_rgba, 11.0, include_visual=False)
    left_arm = _limb_link_xml("left_arm", SHOULDER_HALF_SEP_Y_M, SHOULDER_Z_M, ARM_RADIUS_M, ARM_LENGTH_M, look.shirt_rgba, 4.0, include_visual=False)
    right_arm = _limb_link_xml("right_arm", -SHOULDER_HALF_SEP_Y_M, SHOULDER_Z_M, ARM_RADIUS_M, ARM_LENGTH_M, look.shirt_rgba, 4.0, include_visual=False)
    joints = "\n".join(
        [
            _revolute_joint_xml("left_hip_joint", "left_leg", 0.70),
            _revolute_joint_xml("right_hip_joint", "right_leg", 0.70),
            _revolute_joint_xml("left_shoulder_joint", "left_arm", 0.70),
            _revolute_joint_xml("right_shoulder_joint", "right_arm", 0.70),
        ]
    )
    waypoints_4 = tuple((wx, wy, None, wp) for wx, wy, wp in (waypoints or ()))
    actor_xml = render_human_actor_xml(
        f"{model_name}_actor",
        pose_xyz_yaw,
        speed_mps=WALKING_SPEED_MPS,
        waypoints=waypoints_4,
        loop=True,
    )
    return f"""    <model name="{model_name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="torso">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <mass>40.00</mass>
          <inertia><ixx>1.6000</ixx><iyy>1.6000</iyy><izz>0.6500</izz></inertia>
        </inertial>
        <collision name="torso_col">
          <pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{TORSO_RADIUS_M:.3f}</radius><length>{TORSO_LENGTH_M:.3f}</length></cylinder></geometry>
        </collision>
        <collision name="head_col">
          <pose>0 0 {HEAD_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{HEAD_RADIUS_M:.3f}</radius></sphere></geometry>
        </collision>
      </link>
{left_leg}
{right_leg}
{left_arm}
{right_arm}
{joints}
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{WALKING_SPEED_MPS:.2f}</speed_mps>
        <stride_length_m>{STRIDE_LENGTH_M:.2f}</stride_length_m>
        <max_leg_swing_rad>{MAX_LEG_SWING_RAD:.2f}</max_leg_swing_rad>
        <max_arm_swing_rad>{MAX_ARM_SWING_RAD:.2f}</max_arm_swing_rad>
        <z_m>0.00</z_m>
        <loop>true</loop>
{wp_lines}
      </plugin>
    </model>

{actor_xml}"""


def render_worker_follow_sdf() -> str:
    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M
    wall_cz = 0.5 * WALL_HEIGHT_M
    wall_rgba = "0.78 0.80 0.82 1"
    island_rgba = "0.52 0.56 0.62 1"
    post_rgba = "0.15 0.35 0.72 1"

    wall_blocks = [
        _box_link_xml("south_wall", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, wall_cz, hall_lx + 2 * WALL_THICK_M, WALL_THICK_M, WALL_HEIGHT_M, wall_rgba),
        _box_link_xml("north_wall", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, wall_cz, hall_lx + 2 * WALL_THICK_M, WALL_THICK_M, WALL_HEIGHT_M, wall_rgba),
        _box_link_xml("west_wall", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly, WALL_HEIGHT_M, wall_rgba),
        _box_link_xml("east_wall", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly, WALL_HEIGHT_M, wall_rgba),
        _box_link_xml(
            "central_island",
            0.5 * (ISLAND_X_MIN_M + ISLAND_X_MAX_M),
            0.5 * (ISLAND_Y_MIN_M + ISLAND_Y_MAX_M),
            0.5 * ISLAND_HEIGHT_M,
            ISLAND_X_MAX_M - ISLAND_X_MIN_M,
            ISLAND_Y_MAX_M - ISLAND_Y_MIN_M,
            ISLAND_HEIGHT_M,
            island_rgba,
        ),
    ]
    for idx, (px, py) in enumerate(LANDMARK_POSTS_XY, start=1):
        wall_blocks.append(_box_link_xml(f"landmark_post_{idx}", px, py, 1.1, 0.10, 0.10, 2.2, post_rgba))

    walls_xml = "\n".join(wall_blocks)
    wx0, wy0, _ = WALK_WAYPOINTS[0]
    walking_worker_xml = _render_person_model_xml(
        model_name="walking_worker",
        pose_xyz_yaw=(wx0, wy0, 0.0, 0.0),
        look=TRACKED_WORKER_LOOK,
        static_model=False,
        waypoints=WALK_WAYPOINTS,
    )
    bystander_xml = _render_person_model_xml(
        model_name="bystander_worker",
        pose_xyz_yaw=BYSTANDER_POSE,
        look=BYSTANDER_LOOK,
        static_model=True,
    )

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/worker_follow_world_gen.py; edit the generator, not this file. -->
<sdf version="1.9">
  <world name="worker_follow">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.55 0.55 0.55</ambient_light>
        <background_color>0.85 0.88 0.92</background_color>
        <camera_pose>-4.0 -10.5 7.5 0 0.55 0.50</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="WorldControl" name="World control">
        <play_pause>true</play_pause>
        <step>true</step>
      </plugin>
      <plugin filename="WorldStats" name="World stats"/>
      <plugin filename="MarkerManager" name="Marker manager">
        <gz-gui>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">floating</property>
        </gz-gui>
      </plugin>
      <plugin filename="VisualizeLidar" name="Visualize Lidar">
        <gz-gui><property type="string" key="state">docked</property></gz-gui>
      </plugin>
      <plugin filename="Screenshot" name="Screenshot">
        <gz-gui>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">floating</property>
        </gz-gui>
      </plugin>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>10 0 14 0 0 0</pose>
      <diffuse>0.88 0.88 0.88 1</diffuse>
      <specular>0.20 0.20 0.20 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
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
          <material><ambient>0.70 0.72 0.74 1</ambient><diffuse>0.70 0.72 0.74 1</diffuse></material>
        </visual>
      </link>
    </model>

    <model name="worker_hall_walls">
      <static>true</static>
      <link name="walls">
{walls_xml}
      </link>
    </model>

{walking_worker_xml}

{bystander_xml}
  </world>
</sdf>
"""


def build_route_metadata() -> dict:
    perimeter_m = 0.0
    n = len(WALK_WAYPOINTS)
    for i in range(n):
        x0, y0, _ = WALK_WAYPOINTS[i]
        x1, y1, _ = WALK_WAYPOINTS[(i + 1) % n]
        perimeter_m += math.hypot(x1 - x0, y1 - y0)
    pause_total_s = sum(wp[2] for wp in WALK_WAYPOINTS)
    return {
        "schema_version": 1,
        "world": "worker_follow.sdf",
        "robot_start_pose": {
            "x_m": ROBOT_START_POSE[0],
            "y_m": ROBOT_START_POSE[1],
            "z_m": ROBOT_START_POSE[2],
            "yaw_rad": ROBOT_START_POSE[3],
        },
        "walking_worker": {
            "model_name": "walking_worker",
            "speed_mps": WALKING_SPEED_MPS,
            "stride_length_m": STRIDE_LENGTH_M,
            "loop": True,
            "perimeter_m": round(perimeter_m, 3),
            "total_period_s": round(perimeter_m / WALKING_SPEED_MPS + pause_total_s, 3),
            "leg_cylinder_radius_m": LEG_RADIUS_M,
            "leg_center_to_center_m": round(2.0 * HIP_HALF_SEP_Y_M, 3),
            "leg_z_range_m": [round(HIP_Z_M - LEG_LENGTH_M, 3), round(HIP_Z_M, 3)],
            "waypoints": [
                {"x_m": wx, "y_m": wy, "pause_s": wp} for wx, wy, wp in WALK_WAYPOINTS
            ],
        },
        "bystander_worker": {
            "model_name": "bystander_worker",
            "x_m": BYSTANDER_POSE[0],
            "y_m": BYSTANDER_POSE[1],
            "z_m": BYSTANDER_POSE[2],
            "yaw_rad": round(BYSTANDER_POSE[3], 4),
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_worlds = Path(__file__).resolve().parents[2] / "worlds" / "human_interaction"
    parser.add_argument("--out-sdf", type=Path, default=default_worlds / "worker_follow.sdf")
    parser.add_argument("--out-json", type=Path, default=default_worlds / "worker_follow_route.json")
    args = parser.parse_args()

    args.out_sdf.parent.mkdir(parents=True, exist_ok=True)
    args.out_sdf.write_text(render_worker_follow_sdf(), encoding="utf-8")
    args.out_json.write_text(json.dumps(build_route_metadata(), indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {args.out_sdf} and {args.out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
