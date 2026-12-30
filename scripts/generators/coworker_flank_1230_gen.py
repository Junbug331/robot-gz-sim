#!/usr/bin/env python3
"""Generate the ordinary left/right standing-coworker flank-pass world pair (2026-12-30).

Matches the exact symmetric flank-pass geometry (`path_m` standard):
  - 3.2 m clear aisle (asymmetric 0.2 m recessed wall bays so SLAM cannot alias along X),
  - Robot spawns at (0.0, 0.0, 0.02, yaw=0),
  - Standing coworker (`bystander_inside`, olive vest) at (8.3, 0.0) with symmetric left/right legs (+-0.11 m),
  - Target worker (`walking_worker`, hi-vis) starts at (1.3, 0.0), departs at 29.88 s at 1.2 m/s,
    swings +-0.80 m around the standing coworker (x = 8.02..8.57), and turns back to y = 0 (x = 10.28..17.30).

Outputs two exact y -> -y mirror worlds (including walls, lights, sun direction, and worker waypoints)
so any left-vs-right clearance difference comes strictly from the cart itself (e.g. the 24 deg front-left LiDAR cut):
  - worlds/human_interaction/smart_cart_1230_coworker_flank_right.{sdf,_route.json}
      Worker swings to +y -> coworker passes along the cart's RIGHT flank (exact path_m).
  - worlds/human_interaction/smart_cart_1230_coworker_flank_left.{sdf,_route.json}
      Exact y -> -y mirror: worker swings to -y -> coworker passes along the cart's LEFT flank.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = REPO_ROOT / "worlds" / "human_interaction"

# Exact aisle wall segments from path_m: (name, x_m, y_m, sx_m, sy_m)
WALLS: list[tuple[str, float, float, float, float]] = [
    ("wall_00", 0.95, -1.7, 5.3, 0.2),
    ("wall_01", 3.9, -1.9, 0.6, 0.2),
    ("wall_02", 7.5, -1.7, 6.6, 0.2),
    ("wall_03", 11.1, -1.9, 0.6, 0.2),
    ("wall_04", 12.4, -1.7, 2.0, 0.2),
    ("wall_05", 13.7, -1.9, 0.6, 0.2),
    ("wall_06", 15.95, -1.7, 3.9, 0.2),
    ("wall_07", 18.2, -1.9, 0.6, 0.2),
    ("wall_08", 19.8, -1.7, 2.6, 0.2),
    ("wall_09", 21.4, -1.9, 0.6, 0.2),
    ("wall_10", 23.5, -1.7, 3.6, 0.2),
    ("wall_11", 0.1, 1.7, 3.6, 0.2),
    ("wall_12", 2.2, 1.9, 0.6, 0.2),
    ("wall_13", 3.8, 1.7, 2.6, 0.2),
    ("wall_14", 5.4, 1.9, 0.6, 0.2),
    ("wall_15", 8.7, 1.7, 6.0, 0.2),
    ("wall_16", 12.0, 1.9, 0.6, 0.2),
    ("wall_17", 14.1, 1.7, 3.6, 0.2),
    ("wall_18", 16.2, 1.9, 0.6, 0.2),
    ("wall_19", 17.9, 1.7, 2.8, 0.2),
    ("wall_20", 19.6, 1.9, 0.6, 0.2),
    ("wall_21", 21.05, 1.7, 2.3, 0.2),
    ("wall_22", 22.5, 1.9, 0.6, 0.2),
    ("wall_23", 24.05, 1.7, 2.5, 0.2),
    ("wall_24", 25.4, 0.0, 0.2, 3.6),
]

BAY_LIGHTS: list[tuple[str, float, float, float]] = [
    ("bay_light_1", 1.50, 0.00, 3.65),
    ("bay_light_2", 9.50, 0.00, 3.65),
    ("bay_light_3", 9.90, -6.50, 3.65),
]

# Exact walking_worker waypoints from path_m: (x, y, yaw, pause_s, speed_mps)
WORKER_WAYPOINTS: list[tuple[float, float, float, float, float]] = [
    (1.30000, 0.00000, 0.00000, 29.8800, 0.319355),
    (1.32555, 0.00000, 0.00000, 0.0000, 0.600000),
    (1.37355, 0.00000, 0.00000, 0.0000, 0.909677),
    (1.44632, 0.00000, 0.00000, 0.0000, 1.199230),
    (6.57902, 0.00322, 0.00063, 0.0000, 1.153975),
    (6.69220, 0.02577, 0.19664, 0.0000, 1.153975),
    (6.79887, 0.06978, 0.39136, 0.0000, 1.198126),
    (7.79922, 0.72918, 0.58279, 0.0000, 1.154386),
    (7.90577, 0.77360, 0.39494, 0.0000, 1.153579),
    (8.01883, 0.79654, 0.20022, 0.0000, 1.196536),
    (8.56923, 0.79794, 0.00254, 0.0000, 1.163800),
    (8.70671, 0.77340, -0.17664, 0.0000, 1.168465),
    (8.83685, 0.72120, -0.38144, 0.0000, 1.198988),
    (10.00491, 0.05869, -0.51595, 0.0000, 1.161566),
    (10.13745, 0.01554, -0.31473, 0.0000, 1.172841),
    (10.27734, 0.00004, -0.11031, 0.0000, 1.199384),
    (17.16180, 0.00000, -0.00001, 0.0000, 0.879587),
    (17.23217, 0.00000, 0.00000, 0.0000, 0.569910),
    (17.27776, 0.00000, 0.00000, 0.0000, 0.260232),
    (17.29858, 0.00000, 0.00000, 900.0000, 1.000000),
]


def _z(v: float) -> float:
    return 0.0 if abs(v) < 1e-12 else v


def _person_links_xml() -> str:
    return """      <link name="torso">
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
        <collision name="head_col">
          <pose>0 0 1.590 0 0 0</pose>
          <geometry><sphere><radius>0.110</radius></sphere></geometry>
        </collision>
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
      </joint>"""


def build_scene(world_name: str, mirror_y: bool) -> tuple[str, dict]:
    sign = -1.0 if mirror_y else 1.0
    coworker_side = "left" if mirror_y else "right"

    lights_xml = []
    for lname, lx, ly, lz in BAY_LIGHTS:
        lights_xml.append(
            f"""    <light type="point" name="{lname}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {_z(sign * ly):.2f} {lz:.2f} 0 0 0</pose>
      <diffuse>0.46 0.47 0.49 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>22</range><constant>0.45</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        )

    walls_xml = []
    for wname, wx, wy, sx, sy in WALLS:
        my = _z(sign * wy)
        walls_xml.append(
            f"""        <collision name="{wname}_col"><pose>{wx:.4f} {my:.4f} 1.800 0 0 0</pose><geometry><box><size>{sx:.4f} {sy:.4f} 3.600</size></box></geometry></collision>
        <visual name="{wname}_dado_vis"><pose>{wx:.4f} {my:.4f} 0.7500 0 0 0</pose><geometry><box><size>{sx:.4f} {sy:.4f} 1.5000</size></box></geometry><material><ambient>0.58 0.60 0.63 1</ambient><diffuse>0.58 0.60 0.63 1</diffuse></material></visual>
        <visual name="{wname}_stripe_vis"><pose>{wx:.4f} {my:.4f} 1.5500 0 0 0</pose><geometry><box><size>{sx:.4f} {sy:.4f} 0.1000</size></box></geometry><material><ambient>0.18 0.36 0.58 1</ambient><diffuse>0.18 0.36 0.58 1</diffuse></material></visual>
        <visual name="{wname}_upper_vis"><pose>{wx:.4f} {my:.4f} 2.6000 0 0 0</pose><geometry><box><size>{sx:.4f} {sy:.4f} 2.0000</size></box></geometry><material><ambient>0.80 0.82 0.85 1</ambient><diffuse>0.80 0.82 0.85 1</diffuse></material></visual>"""
        )

    wps_xml = []
    timeline = [{"kind": "stand", "t0": 0.0, "t1": WORKER_WAYPOINTS[0][3], "speed_mps": 0.0}]
    t_cur = WORKER_WAYPOINTS[0][3]
    for i, (wx, wy, wyaw, pause_s, spd) in enumerate(WORKER_WAYPOINTS):
        my = _z(sign * wy)
        myaw = _z(sign * wyaw)
        wps_xml.append(f"        <waypoint>{wx:.5f} {my:.5f} {myaw:.5f} {pause_s:.4f} {spd:.6f}</waypoint>")
        if i + 1 < len(WORKER_WAYPOINTS):
            nx, ny, _, _, _ = WORKER_WAYPOINTS[i + 1]
            mny = _z(sign * ny)
            dist = math.hypot(nx - wx, mny - my)
            dur = dist / max(1e-6, spd)
            timeline.append(
                {
                    "kind": "straight",
                    "t0": round(t_cur, 4),
                    "t1": round(t_cur + dur, 4),
                    "speed_mps": spd,
                    "heading_rad": round(math.atan2(mny - my, nx - wx), 6),
                    "from_m": [round(wx, 5), round(my, 5)],
                    "to_m": [round(nx, 5), round(mny, 5)],
                }
            )
            t_cur += dur

    sun_dy = _z(sign * 0.25)
    sdf = f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/coworker_flank_1230_gen.py ({world_name}); edit the generator, not this file. -->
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
      <direction>-0.30 {sun_dy:.2f} -0.92</direction>
    </light>
{chr(10).join(lights_xml)}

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

    <model name="aisle_walls">
      <static>true</static>
      <link name="walls">
{chr(10).join(walls_xml)}
      </link>
    </model>

    <model name="walking_worker">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>1.300 0.000 0.000 0 0 0.0000</pose>
{_person_links_xml()}
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>1.200</speed_mps>
        <stride_length_m>1.30</stride_length_m>
        <max_leg_swing_rad>0.35</max_leg_swing_rad>
        <max_arm_swing_rad>0.25</max_arm_swing_rad>
        <corner_radius_m>0</corner_radius_m>
        <accel_mps2>0</accel_mps2>
        <decel_mps2>0</decel_mps2>
        <update_rate_hz>100.0</update_rate_hz>
        <actor_z_offset_m>0.0000</actor_z_offset_m>
        <actor_nominal_walk_speed_mps>1.20</actor_nominal_walk_speed_mps>
        <z_m>0.00</z_m>
        <loop>false</loop>
        <publish_truth>true</publish_truth>
        <truth_rate_hz>50</truth_rate_hz>
        <truth_id>target_worker</truth_id>
        <truth_role>target</truth_role>
{chr(10).join(wps_xml)}
      </plugin>
    </model>

    <actor name="walking_worker_actor">
      <skin>
        <filename>file:///opt/gazebo_sim/models/human_actor_worker_hivis/walk.dae</filename><scale>0.9927</scale>
      </skin>
      <animation name="walk">
        <filename>file:///opt/gazebo_sim/models/human_actor_worker_hivis/walk.dae</filename><scale>0.9927</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <animation name="stand">
        <filename>file:///opt/gazebo_sim/models/human_actor_worker_hivis/stand.dae</filename><scale>0.9927</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <script>
        <loop>true</loop>
        <delay_start>0.000</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="stand">
          <waypoint><time>0.000</time><pose>1.300 0.000 0.8934 0 0 0.0000</pose></waypoint>
          <waypoint><time>900.000</time><pose>1.300 0.000 0.8934 0 0 0.0000</pose></waypoint>
        </trajectory>
      </script>
    </actor>

    <model name="bystander_inside">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>8.3000 0.0000 0.000 0 0 0.0</pose>
{_person_links_xml()}
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>1.20</speed_mps>
        <stride_length_m>1.30</stride_length_m>
        <max_leg_swing_rad>0.35</max_leg_swing_rad>
        <max_arm_swing_rad>0.25</max_arm_swing_rad>
        <gait_taper_m>0.0</gait_taper_m>
        <z_m>0.00</z_m>
        <loop>false</loop>
        <publish_truth>true</publish_truth>
        <truth_id>bystander_1</truth_id>
        <truth_role>bystander</truth_role>
        <waypoint>8.3000 0.0000 0.0 900.00 0.300</waypoint>
        <waypoint>8.3100 0.0000 0.0 900.00 0.300</waypoint>
      </plugin>
    </model>

    <actor name="bystander_inside_actor">
      <skin>
        <filename>file:///opt/gazebo_sim/models/human_actor_worker_olive/walk.dae</filename><scale>0.9193</scale>
      </skin>
      <animation name="walk">
        <filename>file:///opt/gazebo_sim/models/human_actor_worker_olive/walk.dae</filename><scale>0.9193</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <animation name="stand">
        <filename>file:///opt/gazebo_sim/models/human_actor_worker_olive/stand.dae</filename><scale>0.9193</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <script>
        <loop>true</loop>
        <delay_start>0.000</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="stand">
          <waypoint><time>0.000</time><pose>8.3000 0.0000 0.8274 0 0 0.0</pose></waypoint>
          <waypoint><time>900.000</time><pose>8.3000 0.0000 0.8274 0 0 0.0</pose></waypoint>
        </trajectory>
      </script>
    </actor>
  </world>
</sdf>
"""

    route = {
        "schema_version": 2,
        "scene": world_name,
        "world": f"{world_name}.sdf",
        "pass_mark": True,
        "ordinary_scene": True,
        "coworker_flank_side": coworker_side,
        "provenance": "EXACT_PATH_M (mirror_y=" + str(mirror_y).lower() + ")",
        "robot_start_pose": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.02, "yaw_rad": 0.0},
        "aisle_width_m": 3.2,
        "walk_speed_mps": 1.2,
        "depart_sim_s": 29.88,
        "worker_stop_sim_s": round(t_cur, 2),
        "end_sim_s": 55.71,
        "rule_from_s": 28.5,
        "people": [
            {
                "id": "target_worker",
                "role": "target",
                "actor": "human_actor_worker_hivis",
                "height_m": 1.76,
                "model_name": "walking_worker",
                "timeline": timeline,
            },
            {
                "id": "bystander_1",
                "role": "bystander",
                "model_name": "bystander_inside",
                "actor": "human_actor_worker_olive",
                "height_m": 1.76,
                "at_m": [8.3, 0.0],
                "timeline": [{"kind": "stand", "t0": 0.0, "t1": 900.0, "speed_mps": 0.0}],
            },
        ],
    }
    return sdf, route


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for stem, mirror_y in [
        ("smart_cart_1230_coworker_flank_right", False),
        ("smart_cart_1230_coworker_flank_left", True),
    ]:
        sdf, route = build_scene(stem, mirror_y)
        (OUT_DIR / f"{stem}.sdf").write_text(sdf, encoding="utf-8")
        (OUT_DIR / f"{stem}_route.json").write_text(json.dumps(route, indent=2) + "\n", encoding="utf-8")
        print(f"WROTE {stem}.sdf (mirror_y={mirror_y}, coworker_side={route['coworker_flank_side']})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
