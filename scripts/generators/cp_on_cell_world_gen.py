#!/usr/bin/env python3
"""Generator for the CP-ON end-to-end simulated cells (lifter .93 + real_rack rolltainer).

Zero external dependencies (Python stdlib only). Produces four deterministic,
primitive-collision Gazebo Harmonic worlds and companion JSON specs inside
sim/robot-gz-sim/worlds/cp_on_cells/:
  1. cp_on_long_side_pick.sdf         — approach -> long-side entry -> lift -> carry -> set-down -> back-out
  2. cp_on_carried_turn.sdf           — lifted cart on raised deck, free-swivel casters, open turning bay
  3. cp_on_person_beside_caster.sdf   — standing person beside the near-left caster (must stop CP-ON)
  4. cp_on_walking_person_inout.sdf   — kinematic walking person entering CP zone, pausing, and walking out (stop-then-resume)
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from rolltainer_real_rack_sdf import DEFAULT_REAL_RACK, DEFAULT_RIG, render_real_rack_model_xml  # noqa: E402

# Real .93 capture measurements (read-only evidence; never raw copies):
# - Approach cart centre x = 1.353 m, front rail face 0.411-0.437 m from centre
#   (rig93_near_rolltainer_20261209_cp_on_1928 & pose3_2011 -> bolster_outer_wid_m = 0.840 m,
#    giving near rail at x = 0.933 m = 0.253 m ahead of robot front edge x = 0.680 m).
# - Standing-under pick offset x = +0.074 m, y = -0.035 m, yaw = 88.0 deg
#   (rig93_near_rolltainer_20261209_under_standing_2044).
# - Carried shift up to 3.6 cm & 3 deg (rig93_lifted_20261209_2100); deck contact mu = 0.30 UNKNOWN.
APPROACH_CART_X_M = 1.353
APPROACH_CART_Y_M = 0.000
APPROACH_CART_YAW_RAD = math.pi / 2.0
BOLSTER_OUTER_WID_M = 0.840
CARRY_DECK_CONTACT_MU = 0.30  # UNKNOWN (placeholder allowing few-cm shift under carried accel/turn)

CARRIED_CART_X_M = 0.074
CARRIED_CART_Y_M = -0.035
CARRIED_CART_YAW_RAD = math.radians(88.0)
CARRIED_LIFT_HEIGHT_M = 0.100
CARRIED_CASTER_Z_OFFSET_M = (DEFAULT_RIG.deck_down_top_z_m + CARRIED_LIFT_HEIGHT_M) - DEFAULT_REAL_RACK.underside_z_m

# Standing person beside the near-left caster in the approach cell:
# Near-left caster pin sits at (APPROACH_CART_X_M - width/2, +length_nom/2) = (1.113, +0.700),
# while the cart outer steel frame extends to y = +frame_len/2 = +0.930 m.
# Placing the person 0.350 m outboard of the caster pin at (1.113, +1.050) keeps legs
# (r=0.065 m, y in [0.985, 1.115] m) 55 mm clear of the dynamic cart frame/bolsters at spawn
# and torso (z >= 0.86 m) 117 mm above upper_rack_col (z <= 0.743 m), while sitting strictly
# outside the 0.203 m caster envelope and inside the 0.469 m carry guard ring.
PERSON_OUTBOARD_OFFSET_M = 0.350
PERSON_BESIDE_CASTER_POSE = (
    APPROACH_CART_X_M - 0.5 * DEFAULT_REAL_RACK.width_m,
    0.5 * DEFAULT_REAL_RACK.length_nom_m + PERSON_OUTBOARD_OFFSET_M,
    0.0,
    -math.pi / 2.0,
)

# Walking person IN/OUT trajectory for CP-ON stop-then-resume verification:
# Starts cleanly outside the CP zone at (1.113, +2.600), pauses 2.0 s, walks at 0.80 m/s
# to PERSON_BESIDE_CASTER_POSE (1.113, +1.050) inside the active CP guard ring (arrives 3.9375 s),
# pauses 3.0 s inside the zone (until 6.9375 s) to trigger CP stop, then walks back out to
# (1.113, +2.600) (arrives 8.875 s, loop=false) so CP clears and self-resumes cleanly.
WALKING_INOUT_SPEED_MPS = 0.80
WALKING_INOUT_OUTSIDE_Y_M = 2.600
WALKING_INOUT_WAYPOINTS = (
    (PERSON_BESIDE_CASTER_POSE[0], WALKING_INOUT_OUTSIDE_Y_M, 2.0),
    (PERSON_BESIDE_CASTER_POSE[0], PERSON_BESIDE_CASTER_POSE[1], 3.0),
    (PERSON_BESIDE_CASTER_POSE[0], WALKING_INOUT_OUTSIDE_Y_M, 0.0),
)

# Rig .93 CP depth acceptance rules (rig93_near_rolltainer_20261209_cp_on_1928/collision_config.json,
# CP-DEPTH-BODY note section 0.2): D455 hardware min_depth is 0.32 m, CP acceptance enforces 0.35 m
# minimum range and per-camera height bands [0.04, 2.0] m (front) and [0.05, 2.0] m (back).
RIG93_DEPTH_ACCEPTANCE = {
    "front_depth": {
        "range_m": [0.35, 3.0],
        "height_m": [0.04, 2.0],
        "hardware_min_depth_m": 0.32,
        "mount_xyz_m": [0.562, 0.059, 0.045],
        "provenance": "rig93_near_rolltainer_20261209_cp_on_1928/collision_config.json (CP-DEPTH-BODY section 0.2)",
    },
    "back_depth": {
        "range_m": [0.35, 2.0],
        "height_m": [0.05, 2.0],
        "hardware_min_depth_m": 0.32,
        "mount_xyz_m": [-0.562, -0.059, 0.207],
        "provenance": "rig93_near_rolltainer_20261209_cp_on_1928/collision_config.json (CP-DEPTH-BODY section 0.2)",
    },
}

HALL_X_MIN_M = -4.0
HALL_X_MAX_M = 10.0
HALL_Y_MIN_M = -6.0
HALL_Y_MAX_M = 6.0


def _render_standing_person_xml(model_name: str, pose_xyz_yaw: tuple[float, float, float, float]) -> str:
    x, y, z, yaw = pose_xyz_yaw
    return f"""    <model name="{model_name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.6f}</pose>
      <link name="body">
        <collision name="left_leg_col">
          <pose>0 0.110 0.440 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
        </collision>
        <visual name="left_leg_vis">
          <pose>0 0.110 0.440 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
          <material><ambient>0.16 0.18 0.22 1</ambient><diffuse>0.16 0.18 0.22 1</diffuse></material>
        </visual>
        <collision name="right_leg_col">
          <pose>0 -0.110 0.440 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
        </collision>
        <visual name="right_leg_vis">
          <pose>0 -0.110 0.440 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
          <material><ambient>0.16 0.18 0.22 1</ambient><diffuse>0.16 0.18 0.22 1</diffuse></material>
        </visual>
        <collision name="torso_col">
          <pose>0 0 1.160 0 0 0</pose>
          <geometry><cylinder><radius>0.170</radius><length>0.600</length></cylinder></geometry>
        </collision>
        <visual name="torso_vis">
          <pose>0 0 1.160 0 0 0</pose>
          <geometry><cylinder><radius>0.170</radius><length>0.600</length></cylinder></geometry>
          <material><ambient>0.85 0.92 0.10 1</ambient><diffuse>0.85 0.92 0.10 1</diffuse></material>
        </visual>
        <collision name="head_col">
          <pose>0 0 1.590 0 0 0</pose>
          <geometry><sphere><radius>0.110</radius></sphere></geometry>
        </collision>
        <visual name="head_vis">
          <pose>0 0 1.590 0 0 0</pose>
          <geometry><sphere><radius>0.110</radius></sphere></geometry>
          <material><ambient>0.88 0.72 0.58 1</ambient><diffuse>0.88 0.72 0.58 1</diffuse></material>
        </visual>
        <visual name="helmet_vis">
          <pose>0 0 1.640 0 0 0</pose>
          <geometry><cylinder><radius>0.120</radius><length>0.060</length></cylinder></geometry>
          <material><ambient>0.95 0.80 0.08 1</ambient><diffuse>0.95 0.80 0.08 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def _render_walking_person_inout_xml(
    model_name: str,
    waypoints: tuple[tuple[float, float, float], ...],
    speed_mps: float,
) -> str:
    x0, y0, _ = waypoints[0]
    x1, y1, _ = waypoints[1]
    yaw0 = math.atan2(y1 - y0, x1 - x0)
    wp_lines = "\n".join(f"        <waypoint>{wx:.4f} {wy:.4f} {pause:.2f}</waypoint>" for wx, wy, pause in waypoints)
    return f"""    <model name="{model_name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x0:.4f} {y0:.4f} 0.0000 0 0 {yaw0:.6f}</pose>
      <link name="torso">
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 1.160 0 0 0</pose>
          <mass>40.00</mass>
          <inertia><ixx>1.6000</ixx><iyy>1.6000</iyy><izz>0.6500</izz></inertia>
        </inertial>
        <collision name="torso_col">
          <pose>0 0 1.160 0 0 0</pose>
          <geometry><cylinder><radius>0.170</radius><length>0.600</length></cylinder></geometry>
        </collision>
        <visual name="torso_vis">
          <pose>0 0 1.160 0 0 0</pose>
          <geometry><cylinder><radius>0.170</radius><length>0.600</length></cylinder></geometry>
          <material><ambient>0.85 0.92 0.10 1</ambient><diffuse>0.85 0.92 0.10 1</diffuse></material>
        </visual>
        <visual name="vest_band_vis">
          <pose>0 0 1.200 0 0 0</pose>
          <geometry><cylinder><radius>0.174</radius><length>0.100</length></cylinder></geometry>
          <material><ambient>0.95 0.42 0.05 1</ambient><diffuse>0.95 0.42 0.05 1</diffuse></material>
        </visual>
        <collision name="head_col">
          <pose>0 0 1.590 0 0 0</pose>
          <geometry><sphere><radius>0.110</radius></sphere></geometry>
        </collision>
        <visual name="head_vis">
          <pose>0 0 1.590 0 0 0</pose>
          <geometry><sphere><radius>0.110</radius></sphere></geometry>
          <material><ambient>0.88 0.72 0.58 1</ambient><diffuse>0.88 0.72 0.58 1</diffuse></material>
        </visual>
        <visual name="helmet_vis">
          <pose>0 0 1.640 0 0 0</pose>
          <geometry><cylinder><radius>0.120</radius><length>0.060</length></cylinder></geometry>
          <material><ambient>0.95 0.80 0.08 1</ambient><diffuse>0.95 0.80 0.08 1</diffuse></material>
        </visual>
      </link>
      <link name="left_leg">
        <pose>0.000 0.110 0.860 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 -0.420 0 0 0</pose>
          <mass>11.00</mass>
          <inertia><ixx>0.6584</ixx><iyy>0.6584</iyy><izz>0.0232</izz></inertia>
        </inertial>
        <collision name="left_leg_col">
          <pose>0 0 -0.420 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
        </collision>
        <visual name="left_leg_vis">
          <pose>0 0 -0.420 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
          <material><ambient>0.16 0.18 0.22 1</ambient><diffuse>0.16 0.18 0.22 1</diffuse></material>
        </visual>
      </link>
      <link name="right_leg">
        <pose>0.000 -0.110 0.860 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 -0.420 0 0 0</pose>
          <mass>11.00</mass>
          <inertia><ixx>0.6584</ixx><iyy>0.6584</iyy><izz>0.0232</izz></inertia>
        </inertial>
        <collision name="right_leg_col">
          <pose>0 0 -0.420 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
        </collision>
        <visual name="right_leg_vis">
          <pose>0 0 -0.420 0 0 0</pose>
          <geometry><cylinder><radius>0.065</radius><length>0.840</length></cylinder></geometry>
          <material><ambient>0.16 0.18 0.22 1</ambient><diffuse>0.16 0.18 0.22 1</diffuse></material>
        </visual>
      </link>
      <link name="left_arm">
        <pose>0.000 0.230 1.420 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 -0.290 0 0 0</pose>
          <mass>4.00</mass>
          <inertia><ixx>0.1142</ixx><iyy>0.1142</iyy><izz>0.0040</izz></inertia>
        </inertial>
        <collision name="left_arm_col">
          <pose>0 0 -0.290 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.580</length></cylinder></geometry>
        </collision>
        <visual name="left_arm_vis">
          <pose>0 0 -0.290 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.580</length></cylinder></geometry>
          <material><ambient>0.22 0.26 0.32 1</ambient><diffuse>0.22 0.26 0.32 1</diffuse></material>
        </visual>
      </link>
      <link name="right_arm">
        <pose>0.000 -0.230 1.420 0 0 0</pose>
        <gravity>false</gravity>
        <kinematic>true</kinematic>
        <inertial>
          <pose>0 0 -0.290 0 0 0</pose>
          <mass>4.00</mass>
          <inertia><ixx>0.1142</ixx><iyy>0.1142</iyy><izz>0.0040</izz></inertia>
        </inertial>
        <collision name="right_arm_col">
          <pose>0 0 -0.290 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.580</length></cylinder></geometry>
        </collision>
        <visual name="right_arm_vis">
          <pose>0 0 -0.290 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>0.580</length></cylinder></geometry>
          <material><ambient>0.22 0.26 0.32 1</ambient><diffuse>0.22 0.26 0.32 1</diffuse></material>
        </visual>
      </link>
      <joint name="left_hip_joint" type="revolute">
        <parent>torso</parent>
        <child>left_leg</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-0.700</lower><upper>0.700</upper></limit>
        </axis>
      </joint>
      <joint name="right_hip_joint" type="revolute">
        <parent>torso</parent>
        <child>right_leg</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-0.700</lower><upper>0.700</upper></limit>
        </axis>
      </joint>
      <joint name="left_shoulder_joint" type="revolute">
        <parent>torso</parent>
        <child>left_arm</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-0.700</lower><upper>0.700</upper></limit>
        </axis>
      </joint>
      <joint name="right_shoulder_joint" type="revolute">
        <parent>torso</parent>
        <child>right_arm</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit><lower>-0.700</lower><upper>0.700</upper></limit>
        </axis>
      </joint>
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{speed_mps:.2f}</speed_mps>
        <stride_length_m>1.30</stride_length_m>
        <max_leg_swing_rad>0.35</max_leg_swing_rad>
        <max_arm_swing_rad>0.25</max_arm_swing_rad>
        <z_m>0.00</z_m>
        <loop>false</loop>
{wp_lines}
      </plugin>
    </model>"""


def _render_cell_world_sdf(
    world_name: str,
    description: str,
    cart_x_m: float,
    cart_y_m: float,
    cart_yaw_rad: float,
    caster_z_offset_m: float,
    lift_height_m: float,
    extra_models_xml: str = "",
) -> str:
    cart_xml = render_real_rack_model_xml(
        cart=DEFAULT_REAL_RACK,
        cart_x_m=cart_x_m,
        cart_y_m=cart_y_m,
        cart_yaw_rad=cart_yaw_rad,
        caster_z_offset_m=caster_z_offset_m,
        swivel_pattern="mixed",
        check_meshes=True,
        bolster_outer_wid_m=BOLSTER_OUTER_WID_M,
        frame_contact_mu=CARRY_DECK_CONTACT_MU,
    )
    pose_comment = (
        f"<!-- rig_pose_spec: spawn_x=0.0000 spawn_y=0.0000 spawn_z=0.0200 "
        f"spawn_yaw=0.000000 lift_height_m={lift_height_m:.4f} -->"
    )
    extra_block = f"\n\n{extra_models_xml}" if extra_models_xml else ""
    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/cp_on_cell_world_gen.py ({world_name}: {description}); edit the generator. -->
<sdf version="1.9">
  <world name="{world_name}">
    {pose_comment}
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
        <gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
        <engine>ogre2</engine><scene>scene</scene>
        <ambient_light>0.62 0.62 0.62</ambient_light><background_color>0.88 0.90 0.93</background_color>
        <camera_pose>-2.2 -3.2 2.4 0 0.45 0.80</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="WorldControl" name="World control"><play_pause>true</play_pause><step>true</step></plugin>
      <plugin filename="WorldStats" name="World stats"/>
      <plugin filename="MarkerManager" name="Marker manager"><gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui></plugin>
      <plugin filename="VisualizeLidar" name="Visualize Lidar"><gz-gui><property type="string" key="state">docked</property></gz-gui></plugin>
      <plugin filename="Screenshot" name="Screenshot"><gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui></plugin>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>3 0 12 0 0 0</pose>
      <diffuse>0.88 0.88 0.88</diffuse><specular>0.22 0.22 0.22</specular><direction>-0.35 0.25 -0.90</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry><surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry><material><ambient>0.72 0.74 0.76 1</ambient><diffuse>0.74 0.76 0.78 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Asymmetric 14 m x 12 m hall (inner walls x in [-3.90, +9.90], y in [-5.90, +5.90]) with clear turning room. -->
    <model name="cp_cell_walls">
      <static>true</static>
      <link name="walls">
        <collision name="east_wall_col"><pose>10.0 0 1.5 0 0 0</pose><geometry><box><size>0.2 12.2 3.0</size></box></geometry></collision>
        <visual name="east_wall_vis"><pose>10.0 0 1.5 0 0 0</pose><geometry><box><size>0.2 12.2 3.0</size></box></geometry><material><ambient>0.84 0.84 0.82 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse></material></visual>
        <collision name="west_wall_col"><pose>-4.0 0 1.5 0 0 0</pose><geometry><box><size>0.2 12.2 3.0</size></box></geometry></collision>
        <visual name="west_wall_vis"><pose>-4.0 0 1.5 0 0 0</pose><geometry><box><size>0.2 12.2 3.0</size></box></geometry><material><ambient>0.84 0.84 0.82 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse></material></visual>
        <collision name="north_wall_col"><pose>3.0 6.0 1.5 0 0 0</pose><geometry><box><size>14.2 0.2 3.0</size></box></geometry></collision>
        <visual name="north_wall_vis"><pose>3.0 6.0 1.5 0 0 0</pose><geometry><box><size>14.2 0.2 3.0</size></box></geometry><material><ambient>0.80 0.82 0.85 1</ambient><diffuse>0.82 0.84 0.87 1</diffuse></material></visual>
        <collision name="south_wall_col"><pose>3.0 -6.0 1.5 0 0 0</pose><geometry><box><size>14.2 0.2 3.0</size></box></geometry></collision>
        <visual name="south_wall_vis"><pose>3.0 -6.0 1.5 0 0 0</pose><geometry><box><size>14.2 0.2 3.0</size></box></geometry><material><ambient>0.80 0.82 0.85 1</ambient><diffuse>0.82 0.84 0.87 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Asymmetric SLAM reference pillars well outside carried turning & 0.47 m guard ring. -->
    <model name="ref_pillar_ne"><static>true</static><pose>8.2 4.5 1.0 0 0 0</pose><link name="link"><collision name="col"><geometry><cylinder><radius>0.24</radius><length>2.0</length></cylinder></geometry></collision><visual name="vis"><geometry><cylinder><radius>0.24</radius><length>2.0</length></cylinder></geometry><material><ambient>0.78 0.28 0.22 1</ambient><diffuse>0.78 0.28 0.22 1</diffuse></material></visual></link></model>
    <model name="ref_pillar_se"><static>true</static><pose>7.4 -4.6 1.0 0 0 0</pose><link name="link"><collision name="col"><geometry><box><size>0.45 0.35 2.0</size></box></geometry></collision><visual name="vis"><geometry><box><size>0.45 0.35 2.0</size></box></geometry><material><ambient>0.32 0.48 0.68 1</ambient><diffuse>0.32 0.48 0.68 1</diffuse></material></visual></link></model>
    <model name="ref_pillar_nw"><static>true</static><pose>-2.8 4.4 1.0 0 0 0</pose><link name="link"><collision name="col"><geometry><box><size>0.35 0.55 2.0</size></box></geometry></collision><visual name="vis"><geometry><box><size>0.35 0.55 2.0</size></box></geometry><material><ambient>0.46 0.62 0.44 1</ambient><diffuse>0.46 0.62 0.44 1</diffuse></material></visual></link></model>

{cart_xml}{extra_block}
  </world>
</sdf>
"""


def build_all_cp_on_cells() -> dict[str, tuple[str, dict]]:
    near_rail_x = APPROACH_CART_X_M - 0.5 * BOLSTER_OUTER_WID_M
    ahead_of_front = near_rail_x - 0.680
    common_rolltainer = {
        "pin_length_m": DEFAULT_REAL_RACK.length_nom_m,
        "pin_width_m": DEFAULT_REAL_RACK.width_m,
        "wheel_diam_m": DEFAULT_REAL_RACK.wheel_diam_m,
        "swivel_offset_m": DEFAULT_REAL_RACK.swivel_offset_m,
        "all_swivel": DEFAULT_REAL_RACK.all_swivel,
        "underside_z_m": DEFAULT_REAL_RACK.underside_z_m,
        "underside_z_provenance": "UNKNOWN (tape step 1; update once P0 captures CP-ON under cart on .93)",
        "bolster_outer_wid_m": BOLSTER_OUTER_WID_M,
        "bolster_outer_wid_provenance": "Derived from .93 front_depth rail 0.411-0.437 m from wheel-fit centre",
        "frame_contact_mu": CARRY_DECK_CONTACT_MU,
        "frame_contact_mu_provenance": "UNKNOWN (placeholder allowing few-cm shift on raised deck during carry)",
    }

    pick_sdf = _render_cell_world_sdf(
        world_name="cp_on_long_side_pick",
        description="rig .93 CP-ON approach, long-side entry, lift, carry, set-down, back-out",
        cart_x_m=APPROACH_CART_X_M,
        cart_y_m=APPROACH_CART_Y_M,
        cart_yaw_rad=APPROACH_CART_YAW_RAD,
        caster_z_offset_m=0.0,
        lift_height_m=0.0,
    )
    pick_spec = {
        "schema_version": 1,
        "world": "cp_on_long_side_pick.sdf",
        "scenario": "long_side_approach_to_carry",
        "robot_model": "lifter_amr",
        "robot_spawn": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0, "lift_height_m": 0.0},
        "cart_pose": {"x_m": APPROACH_CART_X_M, "y_m": APPROACH_CART_Y_M, "z_m": 0.0, "yaw_rad": round(APPROACH_CART_YAW_RAD, 6)},
        "front_depth_near_rail_x_m": round(near_rail_x, 4),
        "front_depth_ahead_of_robot_front_m": round(ahead_of_front, 4),
        "depth_acceptance": RIG93_DEPTH_ACCEPTANCE,
        "rolltainer": common_rolltainer,
    }

    turn_sdf = _render_cell_world_sdf(
        world_name="cp_on_carried_turn",
        description="rig .93 CP-ON lifted carry and turn with free-swivel casters and shiftable cart",
        cart_x_m=CARRIED_CART_X_M,
        cart_y_m=CARRIED_CART_Y_M,
        cart_yaw_rad=CARRIED_CART_YAW_RAD,
        caster_z_offset_m=CARRIED_CASTER_Z_OFFSET_M,
        lift_height_m=CARRIED_LIFT_HEIGHT_M,
    )
    turn_spec = {
        "schema_version": 1,
        "world": "cp_on_carried_turn.sdf",
        "scenario": "carried_turn",
        "robot_model": "lifter_amr",
        "robot_spawn": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0, "lift_height_m": CARRIED_LIFT_HEIGHT_M},
        "cart_pose": {
            "x_m": CARRIED_CART_X_M,
            "y_m": CARRIED_CART_Y_M,
            "z_m": round(CARRIED_CASTER_Z_OFFSET_M, 4),
            "yaw_rad": round(CARRIED_CART_YAW_RAD, 6),
            "provenance": "Measured hand-driven under-cart pose on .93 (rig93_near_rolltainer_20261209_under_standing_2044)",
        },
        "target_carry_turn_rate_rad_s_max": 0.15,
        "caster_floor_clearance_m": round(CARRIED_CASTER_Z_OFFSET_M, 4),
        "depth_acceptance": RIG93_DEPTH_ACCEPTANCE,
        "rolltainer": common_rolltainer,
    }

    person_xml = _render_standing_person_xml("person_beside_caster", PERSON_BESIDE_CASTER_POSE)
    person_sdf = _render_cell_world_sdf(
        world_name="cp_on_person_beside_caster",
        description="rig .93 CP-ON rolltainer cell with a standing person beside the near-left caster (must stop)",
        cart_x_m=APPROACH_CART_X_M,
        cart_y_m=APPROACH_CART_Y_M,
        cart_yaw_rad=APPROACH_CART_YAW_RAD,
        caster_z_offset_m=0.0,
        lift_height_m=0.0,
        extra_models_xml=person_xml,
    )
    person_spec = {
        "schema_version": 1,
        "world": "cp_on_person_beside_caster.sdf",
        "scenario": "person_beside_caster_must_stop",
        "robot_model": "lifter_amr",
        "robot_spawn": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0, "lift_height_m": 0.0},
        "cart_pose": {"x_m": APPROACH_CART_X_M, "y_m": APPROACH_CART_Y_M, "z_m": 0.0, "yaw_rad": round(APPROACH_CART_YAW_RAD, 6)},
        "person_beside_caster": {
            "model_name": "person_beside_caster",
            "x_m": round(PERSON_BESIDE_CASTER_POSE[0], 4),
            "y_m": round(PERSON_BESIDE_CASTER_POSE[1], 4),
            "z_m": 0.0,
            "yaw_rad": round(PERSON_BESIDE_CASTER_POSE[3], 6),
            "outboard_from_near_left_caster_m": PERSON_OUTBOARD_OFFSET_M,
            "leg_radius_m": 0.065,
            "leg_z_range_m": [0.02, 0.86],
        },
        "expected_cp_on_verdict": "STOP",
        "depth_acceptance": RIG93_DEPTH_ACCEPTANCE,
        "rolltainer": common_rolltainer,
    }

    walking_xml = _render_walking_person_inout_xml(
        "walking_person_inout",
        WALKING_INOUT_WAYPOINTS,
        WALKING_INOUT_SPEED_MPS,
    )
    walking_sdf = _render_cell_world_sdf(
        world_name="cp_on_walking_person_inout",
        description="rig .93 CP-ON rolltainer cell with kinematic walking person entering and exiting CP zone (stop-then-resume)",
        cart_x_m=APPROACH_CART_X_M,
        cart_y_m=APPROACH_CART_Y_M,
        cart_yaw_rad=APPROACH_CART_YAW_RAD,
        caster_z_offset_m=0.0,
        lift_height_m=0.0,
        extra_models_xml=walking_xml,
    )
    in_dist = math.hypot(
        WALKING_INOUT_WAYPOINTS[1][0] - WALKING_INOUT_WAYPOINTS[0][0],
        WALKING_INOUT_WAYPOINTS[1][1] - WALKING_INOUT_WAYPOINTS[0][1],
    )
    out_dist = math.hypot(
        WALKING_INOUT_WAYPOINTS[2][0] - WALKING_INOUT_WAYPOINTS[1][0],
        WALKING_INOUT_WAYPOINTS[2][1] - WALKING_INOUT_WAYPOINTS[1][1],
    )
    entry_arrival_s = WALKING_INOUT_WAYPOINTS[0][2] + in_dist / WALKING_INOUT_SPEED_MPS
    hold_end_s = entry_arrival_s + WALKING_INOUT_WAYPOINTS[1][2]
    exit_arrival_s = hold_end_s + out_dist / WALKING_INOUT_SPEED_MPS
    walking_spec = {
        "schema_version": 1,
        "world": "cp_on_walking_person_inout.sdf",
        "scenario": "walking_person_inout_stop_then_resume",
        "robot_model": "lifter_amr",
        "robot_spawn": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0, "lift_height_m": 0.0},
        "cart_pose": {"x_m": APPROACH_CART_X_M, "y_m": APPROACH_CART_Y_M, "z_m": 0.0, "yaw_rad": round(APPROACH_CART_YAW_RAD, 6)},
        "walking_person": {
            "model_name": "walking_person_inout",
            "plugin": "libWalkingPersonPlugin.so",
            "speed_mps": WALKING_INOUT_SPEED_MPS,
            "loop": False,
            "leg_radius_m": 0.065,
            "leg_z_range_m": [0.02, 0.86],
            "waypoints": [
                {"x_m": round(wx, 4), "y_m": round(wy, 4), "pause_s": round(pause, 3)}
                for wx, wy, pause in WALKING_INOUT_WAYPOINTS
            ],
            "entry_arrival_s": round(entry_arrival_s, 4),
            "hold_end_s": round(hold_end_s, 4),
            "exit_arrival_s": round(exit_arrival_s, 4),
        },
        "expected_cp_on_verdict": "STOP_THEN_RESUME",
        "depth_acceptance": RIG93_DEPTH_ACCEPTANCE,
        "rolltainer": common_rolltainer,
    }

    return {
        "cp_on_long_side_pick": (pick_sdf, pick_spec),
        "cp_on_carried_turn": (turn_sdf, turn_spec),
        "cp_on_person_beside_caster": (person_sdf, person_spec),
        "cp_on_walking_person_inout": (walking_sdf, walking_spec),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_worlds = SCRIPT_DIR.parents[1] / "worlds" / "cp_on_cells"
    parser.add_argument("--out-dir", type=Path, default=default_worlds)
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    for stem, (sdf_text, spec) in build_all_cp_on_cells().items():
        sdf_path = args.out_dir / f"{stem}.sdf"
        spec_path = args.out_dir / f"{stem}_spec.json"
        sdf_path.write_text(sdf_text, encoding="utf-8")
        spec_path.write_text(json.dumps(spec, indent=2) + "\n", encoding="utf-8")
        print(f"Wrote {sdf_path} and {spec_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
