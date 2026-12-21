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

HALL_X_MIN_M = -3.0
HALL_X_MAX_M = 23.0
HALL_Y_MIN_M = -7.0
HALL_Y_MAX_M = 7.0
WALL_HEIGHT_M = 5.4
WALL_THICK_M = 0.20
CEILING_Z_M = 3.85
CEILING_BLOBS_SEED = 20261214
CEILING_BLOB_MIN_DIST_M = 0.95
CEILING_BLOB_MARGIN_M = 0.75

ISLAND_X_MIN_M = 6.0
ISLAND_X_MAX_M = 14.0
ISLAND_Y_MIN_M = -1.0
ISLAND_Y_MAX_M = 2.0
ISLAND_HEIGHT_M = 3.6
CEILING_BLOB_EXCLUDE_BOXES: tuple[tuple[float, float, float, float], ...] = (
    (ISLAND_X_MIN_M + 0.2, ISLAND_X_MAX_M - 0.2, ISLAND_Y_MIN_M + 0.2, ISLAND_Y_MAX_M - 0.2),
)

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

WALKING_SPEED_MPS = 1.05
STRIDE_LENGTH_M = 1.30
MAX_LEG_SWING_RAD = 0.35
MAX_ARM_SWING_RAD = 0.25

HUMAN_ACTOR_WALK_URI = "file:///opt/gazebo_sim/models/human_actor/walk.dae"
HUMAN_ACTOR_STAND_URI = "file:///opt/gazebo_sim/models/human_actor/stand.dae"
# Gazebo SceneManager zeroes the skeleton root joint's translation during skeletal animation;
# Spine1 sits at z=0.898 m in bind pose, so lifting actor trajectory z by 0.900 m places shoes on z=0.
HUMAN_ACTOR_Z_OFFSET_M = 0.900

# Waypoints (x_m, y_m, pause_s): wait briefly in front of the robot at the beginning, then
# walk continuously (zero stops) in a wide chamfered loop around the central pallet-rack island
# ([6..14] x [-1..2]) so a briskly following robot keeps unbroken line-of-sight around all 4 turns.
WALK_WAYPOINTS: tuple[tuple[float, float, float], ...] = (
    (2.0, -4.0, 15.0),
    (9.5, -3.8, 0.0),
    (16.5, -3.8, 0.0),
    (18.2, -2.0, 0.0),
    (18.2, 2.8, 0.0),
    (16.5, 4.4, 0.0),
    (10.0, 4.4, 0.0),
    (3.5, 4.4, 0.0),
    (1.8, 2.8, 0.0),
    (1.8, -2.0, 0.0),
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


# Subdivide walk trajectories so even standalone SDF playback without WalkingPersonPlugin
# keeps interior velocity exact under Gazebo's Catmull-Rom spline interpolation.
ACTOR_WALK_MAX_SUBSEGMENT_S = 0.20


def _render_linear_walk_waypoints_xml(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    actor_z: float,
    seg_yaw: float,
    dur_s: float,
    max_subsegment_s: float = ACTOR_WALK_MAX_SUBSEGMENT_S,
) -> str:
    steps = max(1, int(math.ceil(dur_s / max_subsegment_s)))
    lines: list[str] = []
    for k in range(steps + 1):
        frac = k / steps
        t = dur_s * frac
        wx = ax + (bx - ax) * frac
        wy = ay + (by - ay) * frac
        lines.append(
            f"""          <waypoint>
            <time>{t:.3f}</time>
            <pose>{wx:.3f} {wy:.3f} {actor_z:.3f} 0 0 {seg_yaw:.4f}</pose>
          </waypoint>"""
        )
    return "\n".join(lines)


def render_human_actor_xml(
    actor_name: str,
    pose_xyz_yaw: tuple[float, float, float, float],
    *,
    speed_mps: float = WALKING_SPEED_MPS,
    waypoints: tuple[tuple, ...] | None = None,
    loop: bool = True,
    actor_model_dir: str = "human_actor",
) -> str:
    """Render an offline animated 3D human <actor> synchronized to WalkingPersonTrajectory.

    Every actor declares `walk` then `stand` in identical order so Gazebo's shared
    skeleton animation registry maps animation indices consistently across all actors
    in a world. `interpolate_x` is false because `walk.dae` is an in-place walk cycle.
    """
    walk_uri = f"file:///opt/gazebo_sim/models/{actor_model_dir}/walk.dae"
    stand_uri = f"file:///opt/gazebo_sim/models/{actor_model_dir}/stand.dae"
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
            ax, ay = waypoints[i][0], waypoints[i][1]
            bx, by = waypoints[(i + 1) % n][0], waypoints[(i + 1) % n][1]
            if math.hypot(bx - ax, by - ay) > 1e-9:
                current_yaw = math.atan2(by - ay, bx - ax)
                break
        traj_id = 0
        for i in range(seg_count):
            wp_i = waypoints[i]
            ax, ay, dwell_yaw, pause_s = wp_i[0], wp_i[1], wp_i[2], wp_i[3]
            seg_speed = wp_i[4] if (len(wp_i) >= 5 and wp_i[4] is not None and wp_i[4] > 0.0) else speed_mps
            bx, by = waypoints[(i + 1) % n][0], waypoints[(i + 1) % n][1]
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
                dur = dist / seg_speed
                wp_block = _render_linear_walk_waypoints_xml(
                    ax, ay, bx, by, actor_z, seg_yaw, dur
                )
                trajectories.append(
                    f"""        <trajectory id="{traj_id}" type="walk">
{wp_block}
        </trajectory>"""
                )
                traj_id += 1
                current_yaw = seg_yaw
        if not loop and waypoints[-1][3] > 0.0:
            last_wp = waypoints[-1]
            lx, ly, ldwell, lpause = last_wp[0], last_wp[1], last_wp[2], last_wp[3]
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
    # Gazebo Jetty OGRE2 stalls startup on <actor><script><loop>false</loop> when cameras are active.
    # Non-looping routes keep <loop>false</loop> on WalkingPersonPlugin and hold the actor at its final
    # stand trajectory for final_dwell_s while leaving <actor><script><loop>true</loop>.
    loop_str = "true"
    return f"""    <actor name="{actor_name}">
      <skin>
        <filename>{walk_uri}</filename>
        <scale>1.0</scale>
      </skin>
      <animation name="walk">
        <filename>{walk_uri}</filename>
        <scale>1.0</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <animation name="stand">
        <filename>{stand_uri}</filename>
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
    waypoints: tuple[tuple, ...] | None = None,
    *,
    loop: bool = True,
    speed_mps: float = WALKING_SPEED_MPS,
    actor_model_dir: str = "human_actor",
    publish_truth: bool = False,
    truth_id: str | None = None,
    truth_role: str = "person",
    trigger_config: dict[str, float] | None = None,
) -> str:
    x, y, z, yaw = pose_xyz_yaw
    if static_model:
        leg_cz = HIP_Z_M - LEG_LENGTH_M * 0.5
        arm_cz = SHOULDER_Z_M - ARM_LENGTH_M * 0.5
        actor_xml = render_human_actor_xml(
            f"{model_name}_actor", pose_xyz_yaw, actor_model_dir=actor_model_dir
        )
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

    wp_xml_list: list[str] = []
    actor_wps: list[tuple] = []
    for wp in (waypoints or ()):
        if len(wp) == 3:
            wx, wy, wp_s = wp
            wp_xml_list.append(f"        <waypoint>{wx:.3f} {wy:.3f} {wp_s:.2f}</waypoint>")
            actor_wps.append((wx, wy, None, wp_s))
        elif len(wp) == 4:
            wx, wy, dyaw, wp_s = wp
            wp_xml_list.append(f"        <waypoint>{wx:.3f} {wy:.3f} {dyaw:.4f} {wp_s:.2f}</waypoint>")
            actor_wps.append((wx, wy, dyaw, wp_s))
        elif len(wp) == 5:
            wx, wy, dyaw, wp_s, seg_v = wp
            wp_xml_list.append(f"        <waypoint>{wx:.3f} {wy:.3f} {dyaw:.4f} {wp_s:.2f} {seg_v:.3f}</waypoint>")
            actor_wps.append((wx, wy, dyaw, wp_s, seg_v))
        else:
            raise ValueError(f"Unsupported waypoint tuple length {len(wp)}")
    wp_lines = "\n".join(wp_xml_list)
    truth_block = ""
    if publish_truth:
        tid = truth_id or model_name
        truth_block = (
            f"\n        <publish_truth>true</publish_truth>"
            f"\n        <truth_id>{tid}</truth_id>"
            f"\n        <truth_role>{truth_role}</truth_role>"
        )
    trigger_block = ""
    if trigger_config:
        for k, v in trigger_config.items():
            trigger_block += f"\n        <{k}>{float(v):.4f}</{k}>"
    use_kinematic_visuals = bool(trigger_config)
    left_leg = _limb_link_xml("left_leg", HIP_HALF_SEP_Y_M, HIP_Z_M, LEG_RADIUS_M, LEG_LENGTH_M, look.pants_rgba, 11.0, include_visual=use_kinematic_visuals)
    right_leg = _limb_link_xml("right_leg", -HIP_HALF_SEP_Y_M, HIP_Z_M, LEG_RADIUS_M, LEG_LENGTH_M, look.pants_rgba, 11.0, include_visual=use_kinematic_visuals)
    left_arm = _limb_link_xml("left_arm", SHOULDER_HALF_SEP_Y_M, SHOULDER_Z_M, ARM_RADIUS_M, ARM_LENGTH_M, look.shirt_rgba, 4.0, include_visual=use_kinematic_visuals)
    right_arm = _limb_link_xml("right_arm", -SHOULDER_HALF_SEP_Y_M, SHOULDER_Z_M, ARM_RADIUS_M, ARM_LENGTH_M, look.shirt_rgba, 4.0, include_visual=use_kinematic_visuals)
    joints = "\n".join(
        [
            _revolute_joint_xml("left_hip_joint", "left_leg", 0.70),
            _revolute_joint_xml("right_hip_joint", "right_leg", 0.70),
            _revolute_joint_xml("left_shoulder_joint", "left_arm", 0.70),
            _revolute_joint_xml("right_shoulder_joint", "right_arm", 0.70),
        ]
    )
    torso_vis_block = ""
    if use_kinematic_visuals:
        torso_vis_block = f"""
        <visual name="torso_vis">
          <pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{TORSO_RADIUS_M:.3f}</radius><length>{TORSO_LENGTH_M:.3f}</length></cylinder></geometry>
          <material><ambient>{look.vest_rgba}</ambient><diffuse>{look.vest_rgba}</diffuse></material>
        </visual>
        <visual name="vest_band_vis">
          <pose>0 0 {TORSO_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{TORSO_RADIUS_M + 0.005:.3f}</radius><length>0.120</length></cylinder></geometry>
          <material><ambient>{look.band_rgba}</ambient><diffuse>{look.band_rgba}</diffuse></material>
        </visual>
        <visual name="head_vis">
          <pose>0 0 {HEAD_CENTER_Z_M:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{HEAD_RADIUS_M:.3f}</radius></sphere></geometry>
          <material><ambient>{look.skin_rgba}</ambient><diffuse>{look.skin_rgba}</diffuse></material>
        </visual>
        <visual name="helmet_vis">
          <pose>0 0 {HEAD_CENTER_Z_M + 0.045:.3f} 0 0 0</pose>
          <geometry><sphere><radius>{HEAD_RADIUS_M + 0.012:.3f}</radius></sphere></geometry>
          <material><ambient>{look.helmet_rgba}</ambient><diffuse>{look.helmet_rgba}</diffuse></material>
        </visual>"""
    actor_section = ""
    if not use_kinematic_visuals:
        actor_xml = render_human_actor_xml(
            f"{model_name}_actor",
            pose_xyz_yaw,
            speed_mps=speed_mps,
            waypoints=tuple(actor_wps),
            loop=loop,
            actor_model_dir=actor_model_dir,
        )
        actor_section = f"\n\n{actor_xml}"
    loop_str = "true" if loop else "false"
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
        </collision>{torso_vis_block}
      </link>
{left_leg}
{right_leg}
{left_arm}
{right_arm}
{joints}
      <plugin filename="libWalkingPersonPlugin.so" name="gazebo_sim::WalkingPersonPlugin">
        <speed_mps>{speed_mps:.2f}</speed_mps>
        <stride_length_m>{STRIDE_LENGTH_M:.2f}</stride_length_m>
        <max_leg_swing_rad>{MAX_LEG_SWING_RAD:.2f}</max_leg_swing_rad>
        <max_arm_swing_rad>{MAX_ARM_SWING_RAD:.2f}</max_arm_swing_rad>
        <z_m>0.00</z_m>
        <loop>{loop_str}</loop>{truth_block}{trigger_block}
{wp_lines}
      </plugin>
    </model>{actor_section}"""


def _mat_xml(rgba: str, spec: str = "0.14 0.14 0.14 1", emissive: str | None = None) -> str:
    em = f"<emissive>{emissive}</emissive>" if emissive else ""
    return f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse><specular>{spec}</specular>{em}</material>"


def _col_box_xml(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, yaw: float = 0.0) -> str:
    return (
        f'        <collision name="{name}"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 {yaw:.4f}</pose>'
        f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>"
    )


def _vis_box_xml(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: str,
    *,
    yaw: float = 0.0,
    spec: str = "0.14 0.14 0.14 1",
    emissive: str | None = None,
) -> str:
    return (
        f'        <visual name="{name}"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 {yaw:.4f}</pose>'
        f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
        f"{_mat_xml(rgba, spec, emissive)}</visual>"
    )


def _col_cyl_xml(name: str, cx: float, cy: float, cz: float, radius: float, length: float) -> str:
    return (
        f'        <collision name="{name}"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
        f"<geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry></collision>"
    )


def _vis_cyl_xml(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    radius: float,
    length: float,
    rgba: str,
    *,
    spec: str = "0.16 0.16 0.16 1",
) -> str:
    return (
        f'        <visual name="{name}"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
        f"<geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>"
        f"{_mat_xml(rgba, spec)}</visual>"
    )


def _render_steel_column_xml(prefix: str, cx: float, cy: float, height_m: float, *, add_collision: bool = True) -> list[str]:
    """Structural steel I-beam column with yellow/black striped safety base guard."""
    steel = "0.26 0.30 0.36 1"
    yellow = "0.94 0.74 0.08 1"
    black = "0.14 0.15 0.17 1"
    parts: list[str] = []
    if add_collision:
        parts.append(_col_box_xml(f"{prefix}_col", cx, cy, 0.5 * height_m, 0.28, 0.28, height_m))
    # Steel H-column flanges and center web.
    parts.append(_vis_box_xml(f"{prefix}_flange_n", cx, cy + 0.10, 0.5 * height_m, 0.24, 0.04, height_m, steel, spec="0.28 0.28 0.30 1"))
    parts.append(_vis_box_xml(f"{prefix}_flange_s", cx, cy - 0.10, 0.5 * height_m, 0.24, 0.04, height_m, steel, spec="0.28 0.28 0.30 1"))
    parts.append(_vis_box_xml(f"{prefix}_web", cx, cy, 0.5 * height_m, 0.06, 0.18, height_m, steel, spec="0.22 0.22 0.24 1"))
    # Yellow/black safety base guard bands (z = 0.0 to 1.10 m).
    band_h = 0.22
    for idx in range(5):
        rgba = yellow if (idx % 2 == 0) else black
        parts.append(_vis_box_xml(f"{prefix}_guard_{idx}", cx, cy, (idx + 0.5) * band_h, 0.30, 0.30, band_h, rgba))
    return parts


def _render_dock_door_xml(prefix: str, wall_x: float, cy: float, *, active_green: bool) -> list[str]:
    """Industrial ribbed steel roller shutter loading-dock door + bollards on the east wall."""
    frame_rgba = "0.22 0.25 0.29 1"
    slat_a = "0.62 0.65 0.69 1"
    slat_b = "0.53 0.56 0.60 1"
    seal_rgba = "0.15 0.16 0.18 1"
    glass_rgba = "0.24 0.30 0.38 1"
    sign_bg = "0.18 0.22 0.27 1"
    yellow = "0.94 0.74 0.08 1"
    lamp_rgba = "0.15 0.88 0.28 1" if active_green else "0.95 0.62 0.10 1"
    lamp_em = "0.12 0.78 0.24 1" if active_green else "0.85 0.50 0.06 1"

    door_w = 3.20
    door_h = 3.40
    parts: list[str] = [
        # Perimeter jambs & roller drum box proud of the inner east wall face.
        _vis_box_xml(f"{prefix}_jamb_s", wall_x - 0.05, cy - 0.5 * door_w - 0.09, 0.5 * door_h, 0.14, 0.18, door_h, frame_rgba),
        _vis_box_xml(f"{prefix}_jamb_n", wall_x - 0.05, cy + 0.5 * door_w + 0.09, 0.5 * door_h, 0.14, 0.18, door_h, frame_rgba),
        _vis_box_xml(f"{prefix}_drum", wall_x - 0.14, cy, door_h + 0.18, 0.30, door_w + 0.36, 0.36, frame_rgba),
        # Bottom weather seal.
        _vis_box_xml(f"{prefix}_seal", wall_x - 0.03, cy, 0.06, 0.08, door_w, 0.12, seal_rgba),
        # Overhead bay header plaque + safety stripe + dock status lamp.
        _vis_box_xml(f"{prefix}_sign", wall_x - 0.05, cy, door_h + 0.68, 0.08, 1.50, 0.42, sign_bg),
        _vis_box_xml(f"{prefix}_sign_bar", wall_x - 0.08, cy, door_h + 0.52, 0.04, 1.44, 0.08, yellow),
        _vis_box_xml(f"{prefix}_lamp", wall_x - 0.09, cy - 0.5 * door_w - 0.09, door_h + 0.55, 0.08, 0.14, 0.14, lamp_rgba, emissive=lamp_em),
    ]
    # 10 horizontal ribbed roller slats.
    slat_count = 10
    slat_h = (door_h - 0.12) / slat_count
    for i in range(slat_count):
        sz = 0.12 + (i + 0.5) * slat_h
        rgba = slat_a if (i % 2 == 0) else slat_b
        depth = 0.07 if (i % 2 == 0) else 0.05
        parts.append(_vis_box_xml(f"{prefix}_slat_{i}", wall_x - 0.025, cy, sz, depth, door_w, slat_h - 0.015, rgba, spec="0.25 0.25 0.27 1"))
    # Three eye-level vision window panes set into the shutter.
    for w_idx, dy in enumerate((-0.85, 0.0, 0.85)):
        parts.append(_vis_box_xml(f"{prefix}_win_{w_idx}", wall_x - 0.065, cy + dy, 1.78, 0.03, 0.54, 0.26, glass_rgba, spec="0.40 0.44 0.50 1"))
    # Yellow/black steel dock guard bollards flanking the opening.
    for side, dy in (("s", -0.5 * door_w - 0.26), ("n", 0.5 * door_w + 0.26)):
        bx = wall_x - 0.36
        by = cy + dy
        parts.append(_col_cyl_xml(f"{prefix}_bol_{side}_col", bx, by, 0.52, 0.085, 1.04))
        parts.append(_vis_cyl_xml(f"{prefix}_bol_{side}_body", bx, by, 0.52, 0.085, 1.04, yellow))
        parts.append(_vis_cyl_xml(f"{prefix}_bol_{side}_band", bx, by, 0.78, 0.088, 0.16, seal_rgba))
        parts.append(_vis_cyl_xml(f"{prefix}_bol_{side}_cap", bx, by, 1.04, 0.088, 0.05, seal_rgba))
    return parts


def _render_warehouse_envelope_xml() -> str:
    """Perimeter warehouse walls (concrete dado + metal cladding), columns, roof trusses, lights & loading docks."""
    hall_cx = 0.5 * (HALL_X_MIN_M + HALL_X_MAX_M)
    hall_cy = 0.5 * (HALL_Y_MIN_M + HALL_Y_MAX_M)
    hall_lx = HALL_X_MAX_M - HALL_X_MIN_M
    hall_ly = HALL_Y_MAX_M - HALL_Y_MIN_M
    wall_cz = 0.5 * WALL_HEIGHT_M

    dado_h = 1.85
    stripe_h = 0.12
    upper_h = WALL_HEIGHT_M - dado_h - stripe_h
    upper_cz = dado_h + stripe_h + 0.5 * upper_h

    curb_rgba = "0.34 0.36 0.39 1"
    dado_rgba = "0.58 0.60 0.63 1"
    stripe_rgba = "0.20 0.35 0.56 1"
    upper_rgba = "0.78 0.80 0.83 1"
    rib_rgba = "0.68 0.70 0.74 1"
    truss_rgba = "0.26 0.29 0.34 1"
    lamp_body = "0.22 0.24 0.28 1"
    lamp_glow = "0.94 0.96 0.99 1"
    clerestory_rgba = "0.86 0.91 0.96 1"

    parts: list[str] = [
        # 4 full-height perimeter collision walls.
        _col_box_xml("south_wall_col", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, wall_cz, hall_lx + 2 * WALL_THICK_M, WALL_THICK_M, WALL_HEIGHT_M),
        _col_box_xml("north_wall_col", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, wall_cz, hall_lx + 2 * WALL_THICK_M, WALL_THICK_M, WALL_HEIGHT_M),
        _col_box_xml("west_wall_col", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly, WALL_HEIGHT_M),
        _col_box_xml("east_wall_col", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, wall_cz, WALL_THICK_M, hall_ly, WALL_HEIGHT_M),
    ]

    # Two-tone industrial walls (concrete lower dado + slate accent band + light steel upper cladding).
    wall_defs = (
        ("south", hall_cx, HALL_Y_MIN_M - 0.5 * WALL_THICK_M, hall_lx + 2 * WALL_THICK_M, WALL_THICK_M, 0.0, +1.0),
        ("north", hall_cx, HALL_Y_MAX_M + 0.5 * WALL_THICK_M, hall_lx + 2 * WALL_THICK_M, WALL_THICK_M, 0.0, -1.0),
        ("west", HALL_X_MIN_M - 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly, +1.0, 0.0),
        ("east", HALL_X_MAX_M + 0.5 * WALL_THICK_M, hall_cy, WALL_THICK_M, hall_ly, -1.0, 0.0),
    )
    for wname, wx, wy, lx, ly, in_x, in_y in wall_defs:
        parts.append(_vis_box_xml(f"{wname}_dado_vis", wx, wy, 0.5 * dado_h, lx, ly, dado_h, dado_rgba))
        parts.append(_vis_box_xml(f"{wname}_stripe_vis", wx, wy, dado_h + 0.5 * stripe_h, lx, ly, stripe_h, stripe_rgba))
        parts.append(_vis_box_xml(f"{wname}_upper_vis", wx, wy, upper_cz, lx, ly, upper_h, upper_rgba))
        # Dark concrete baseboard kick curb protruding 0.02 m into hall.
        curb_x = wx + in_x * (0.5 * WALL_THICK_M + 0.01)
        curb_y = wy + in_y * (0.5 * WALL_THICK_M + 0.01)
        curb_sx = lx if in_x == 0.0 else 0.04
        curb_sy = ly if in_y == 0.0 else 0.04
        parts.append(_vis_box_xml(f"{wname}_curb_vis", curb_x, curb_y, 0.08, curb_sx, curb_sy, 0.16, curb_rgba))

    # Architectural vertical wall panel ribs and upper clerestory strip windows on North/South walls.
    for rx in (-0.5, 6.0, 14.0, 20.5):
        parts.append(_vis_box_xml(f"south_rib_{rx:.1f}", rx, HALL_Y_MIN_M + 0.025, upper_cz, 0.12, 0.05, upper_h, rib_rgba))
        parts.append(_vis_box_xml(f"north_rib_{rx:.1f}", rx, HALL_Y_MAX_M - 0.025, upper_cz, 0.12, 0.05, upper_h, rib_rgba))
    for wy_side, wy_pos in (("s", HALL_Y_MIN_M + 0.025), ("n", HALL_Y_MAX_M - 0.025)):
        for idx, wx_win in enumerate((0.0, 6.0, 14.0, 20.0)):
            parts.append(_vis_box_xml(f"win_{wy_side}_{idx}_frame", wx_win, wy_pos, 4.55, 3.20, 0.05, 0.68, truss_rgba))
            parts.append(_vis_box_xml(f"win_{wy_side}_{idx}_pane", wx_win, wy_pos + (0.015 if wy_side == "s" else -0.015), 4.55, 3.04, 0.03, 0.54, clerestory_rgba, emissive="0.18 0.20 0.23 1"))

    # 6 structural steel I-beam columns at LANDMARK_POSTS_XY + 4 corner columns.
    for idx, (px, py) in enumerate(LANDMARK_POSTS_XY, start=1):
        parts.extend(_render_steel_column_xml(f"landmark_post_{idx}", px, py, WALL_HEIGHT_M, add_collision=True))
    for idx, (px, py) in enumerate(((-2.75, -6.75), (-2.75, 6.75), (22.75, -6.75), (22.75, 6.75)), start=1):
        parts.extend(_render_steel_column_xml(f"corner_col_{idx}", px, py, WALL_HEIGHT_M, add_collision=True))

    # Overhead structural steel roof trusses and longitudinal purlins (open ceiling between bays).
    for idx, tx in enumerate((2.0, 10.0, 18.0), start=1):
        parts.append(_vis_box_xml(f"roof_truss_bot_{idx}", tx, hall_cy, 5.02, 0.14, hall_ly, 0.10, truss_rgba))
        parts.append(_vis_box_xml(f"roof_truss_top_{idx}", tx, hall_cy, 5.34, 0.14, hall_ly, 0.10, truss_rgba))
        for w_i, wy in enumerate((-5.0, -2.5, 0.0, 2.5, 5.0)):
            parts.append(_vis_box_xml(f"roof_truss_post_{idx}_{w_i}", tx, wy, 5.18, 0.08, 0.08, 0.26, truss_rgba))
    for idx, py in enumerate((-4.2, 0.0, 4.2), start=1):
        parts.append(_vis_box_xml(f"roof_purlin_{idx}", hall_cx, py, 5.36, hall_lx, 0.08, 0.08, truss_rgba))

    # Suspended industrial high-bay LED luminaire fixtures.
    for idx, (lx, ly) in enumerate(((4.0, -4.0), (12.0, -4.0), (19.5, -3.5), (4.0, 4.0), (12.0, 4.0), (19.5, 3.5)), start=1):
        parts.append(_vis_box_xml(f"highbay_body_{idx}", lx, ly, 4.94, 1.35, 0.42, 0.08, lamp_body))
        parts.append(_vis_box_xml(f"highbay_lens_{idx}", lx, ly, 4.89, 1.25, 0.34, 0.03, lamp_glow, emissive="0.90 0.93 0.98 1"))

    # Two industrial loading-dock roller shutter doors on the east wall (far wall seen down the aisle).
    parts.extend(_render_dock_door_xml("dock_door_1", HALL_X_MAX_M, -3.20, active_green=True))
    parts.extend(_render_dock_door_xml("dock_door_2", HALL_X_MAX_M, 2.80, active_green=False))

    # South wall warehouse safety/dispatch notice board behind bystander zone (x=9.5, y=-6.96).
    parts.append(_vis_box_xml("notice_board_frame", 9.50, HALL_Y_MIN_M + 0.04, 1.72, 1.90, 0.06, 1.15, "0.22 0.26 0.31 1"))
    parts.append(_vis_box_xml("notice_board_face", 9.50, HALL_Y_MIN_M + 0.065, 1.70, 1.76, 0.02, 0.96, "0.90 0.91 0.92 1"))
    parts.append(_vis_box_xml("notice_board_hdr", 9.50, HALL_Y_MIN_M + 0.072, 2.10, 1.76, 0.02, 0.16, "0.14 0.36 0.64 1"))
    parts.append(_vis_box_xml("notice_card_1", 9.05, HALL_Y_MIN_M + 0.078, 1.72, 0.42, 0.01, 0.48, "0.94 0.80 0.24 1"))
    parts.append(_vis_box_xml("notice_card_2", 9.56, HALL_Y_MIN_M + 0.078, 1.74, 0.42, 0.01, 0.44, "0.78 0.88 0.96 1"))
    parts.append(_vis_box_xml("notice_card_3", 10.02, HALL_Y_MIN_M + 0.078, 1.68, 0.36, 0.01, 0.52, "0.86 0.94 0.84 1"))

    # West wall electrical / charging control cabinet (visual only, flush on wall at y=-1.6).
    parts.append(_vis_box_xml("west_elec_panel", HALL_X_MIN_M + 0.12, -1.60, 1.35, 0.22, 0.85, 1.10, "0.46 0.50 0.55 1"))
    parts.append(_vis_box_xml("west_elec_badge", HALL_X_MIN_M + 0.235, -1.60, 1.62, 0.02, 0.28, 0.18, "0.94 0.74 0.08 1"))

    body = "\n".join(parts)
    return f"""    <model name="worker_hall_walls">
      <static>true</static>
      <link name="walls">
{body}
      </link>
    </model>"""


def _render_floor_markings_xml() -> str:
    """Visual-only concrete slab expansion joints, yellow aisle lanes, crosswalks & dock aprons."""
    joint_rgba = "0.28 0.30 0.32 1"
    lane_yellow = "0.92 0.74 0.10 1"
    stripe_white = "0.88 0.89 0.88 1"
    apron_rgba = "0.31 0.33 0.36 1"
    bay_green = "0.20 0.64 0.36 1"

    parts: list[str] = []
    # Concrete floor expansion joint grid.
    for idx, gx in enumerate((1.0, 5.0, 9.0, 13.0, 17.0, 21.0), start=1):
        parts.append(_vis_box_xml(f"floor_joint_x_{idx}", gx, 0.0, 0.0008, 0.025, 13.8, 0.0016, joint_rgba, spec="0.05 0.05 0.05 1"))
    for idx, gy in enumerate((-3.5, 0.0, 3.5), start=1):
        parts.append(_vis_box_xml(f"floor_joint_y_{idx}", 10.0, gy, 0.0008, 25.8, 0.025, 0.0016, joint_rgba, spec="0.05 0.05 0.05 1"))

    # Safety-yellow driving loop boundary lines (enclosing robot staging bay and all 4 aisles).
    parts.extend([
        _vis_box_xml("lane_south_outer", 9.35, -5.55, 0.0016, 20.80, 0.09, 0.002, lane_yellow),
        _vis_box_xml("lane_north_outer", 9.35, 5.75, 0.0016, 20.80, 0.09, 0.002, lane_yellow),
        _vis_box_xml("lane_west_outer", -1.05, 0.10, 0.0016, 0.09, 11.38, 0.002, lane_yellow),
        _vis_box_xml("lane_east_outer", 19.75, 0.10, 0.0016, 0.09, 11.38, 0.002, lane_yellow),
        # Central pallet rack safety perimeter border.
        _vis_box_xml("island_border_s", 10.0, -1.25, 0.0016, 8.60, 0.09, 0.002, lane_yellow),
        _vis_box_xml("island_border_n", 10.0, 2.25, 0.0016, 8.60, 0.09, 0.002, lane_yellow),
        _vis_box_xml("island_border_w", 5.70, 0.50, 0.0016, 0.09, 3.58, 0.002, lane_yellow),
        _vis_box_xml("island_border_e", 14.30, 0.50, 0.0016, 0.09, 3.58, 0.002, lane_yellow),
    ])

    # Subtle dashed center guide along the south and north aisles.
    for idx, dx in enumerate((3.5, 6.0, 8.5, 11.0, 13.5, 16.0), start=1):
        parts.append(_vis_box_xml(f"south_dash_{idx}", dx, -4.00, 0.0015, 1.10, 0.06, 0.002, stripe_white))
        parts.append(_vis_box_xml(f"north_dash_{idx}", dx, 4.50, 0.0015, 1.10, 0.06, 0.002, stripe_white))

    # Zebra pedestrian crosswalk stripes at the west and east junctions of the south aisle.
    for j_name, jx in (("west_xwalk", 4.65), ("east_xwalk", 15.35)):
        for s_idx, sy in enumerate((-4.85, -4.42, -4.00, -3.58, -3.15)):
            parts.append(_vis_box_xml(f"{j_name}_{s_idx}", jx, sy, 0.0018, 0.72, 0.18, 0.002, stripe_white))

    # East loading-dock concrete aprons + yellow staging outlines.
    for idx, dy in enumerate((-3.20, 2.80), start=1):
        parts.append(_vis_box_xml(f"dock_apron_{idx}", 21.45, dy, 0.0012, 2.85, 3.40, 0.002, apron_rgba, spec="0.06 0.06 0.06 1"))
        parts.append(_vis_box_xml(f"dock_apron_{idx}_line_s", 21.45, dy - 1.72, 0.0017, 2.90, 0.07, 0.002, lane_yellow))
        parts.append(_vis_box_xml(f"dock_apron_{idx}_line_n", 21.45, dy + 1.72, 0.0017, 2.90, 0.07, 0.002, lane_yellow))

    # Robot start / home staging bay markings around (0.0, -4.0).
    parts.extend([
        _vis_box_xml("robot_bay_n", 0.0, -3.30, 0.0017, 1.45, 0.06, 0.002, bay_green),
        _vis_box_xml("robot_bay_s", 0.0, -4.70, 0.0017, 1.45, 0.06, 0.002, bay_green),
        _vis_box_xml("robot_bay_w", -0.72, -4.00, 0.0017, 0.06, 1.46, 0.002, bay_green),
    ])

    body = "\n".join(parts)
    return f"""    <model name="warehouse_floor_markings">
      <static>true</static>
      <link name="markings">
{body}
      </link>
    </model>"""


def _render_pallet_with_cargo_xml(
    prefix: str,
    px: float,
    py: float,
    base_z: float,
    len_u: float,
    len_v: float,
    variant: int,
    *,
    rotate_90: bool = False,
) -> list[str]:
    """Wooden Euro-pallet (stringers + deck) loaded with varied realistic cardboard boxes/totes."""
    wood_deck = "0.68 0.52 0.30 1"
    wood_runner = "0.52 0.38 0.21 1"
    kraft_1 = "0.75 0.59 0.39 1"
    kraft_2 = "0.66 0.50 0.32 1"
    kraft_3 = "0.80 0.66 0.46 1"
    tote_navy = "0.16 0.34 0.58 1"
    tote_lid = "0.74 0.77 0.80 1"
    wrap_white = "0.84 0.85 0.83 1"
    label_white = "0.92 0.91 0.88 1"
    tape_tan = "0.58 0.43 0.25 1"

    def _box(
        suffix: str, du: float, dv: float, cz: float, su: float, sv: float, sz: float, rgba: str,
        *, spec: str = "0.14 0.14 0.14 1",
    ) -> str:
        cx, cy = (px - dv, py + du) if rotate_90 else (px + du, py + dv)
        sx, sy = (sv, su) if rotate_90 else (su, sv)
        return _vis_box_xml(f"{prefix}_{suffix}", cx, cy, cz, sx, sy, sz, rgba, spec=spec)

    runner_h = 0.08
    deck_h = 0.045
    top_z = base_z + runner_h + deck_h
    parts: list[str] = [
        _box("deck", 0.0, 0.0, base_z + runner_h + 0.5 * deck_h, len_u, len_v, deck_h, wood_deck),
    ]
    for r_i, rv_frac in enumerate((-0.42, 0.0, 0.42)):
        parts.append(
            _box(f"run_{r_i}", 0.0, rv_frac * len_v, base_z + 0.5 * runner_h, len_u, 0.085, runner_h, wood_runner)
        )

    # Curated deterministic cargo layouts so every bay looks organic and stays strictly within the pallet deck.
    v = variant % 6
    if v == 0:
        h1, h2 = 0.52, 0.36
        parts.append(_box("b0", -0.15 * len_u, 0.0, top_z + 0.5 * h1, 0.52 * len_u, 0.86 * len_v, h1, kraft_1))
        parts.append(_box("b1", +0.26 * len_u, 0.02 * len_v, top_z + 0.28, 0.34 * len_u, 0.78 * len_v, 0.56, kraft_2))
        parts.append(_box("b2", -0.13 * len_u, -0.02 * len_v, top_z + h1 + 0.5 * h2, 0.42 * len_u, 0.70 * len_v, h2, kraft_3))
        parts.append(_box("lbl", -0.15 * len_u, -0.435 * len_v, top_z + 0.34, 0.16, 0.01, 0.11, label_white))
    elif v == 1:
        h_wrap = 0.74
        parts.append(_box("b0", 0.0, 0.0, top_z + 0.5 * h_wrap, 0.88 * len_u, 0.86 * len_v, h_wrap, wrap_white, spec="0.28 0.28 0.30 1"))
        parts.append(_box("lbl", 0.10 * len_u, -0.435 * len_v, top_z + 0.46, 0.18, 0.01, 0.12, "0.94 0.74 0.08 1"))
    elif v == 2:
        th = 0.28
        for ti, du in enumerate((-0.22 * len_u, +0.22 * len_u)):
            for lvl in range(2):
                cz = top_z + lvl * (th + 0.025)
                parts.append(_box(f"t{ti}_{lvl}", du, 0.0, cz + 0.5 * th, 0.40 * len_u, 0.76 * len_v, th, tote_navy, spec="0.26 0.28 0.32 1"))
                parts.append(_box(f"tl{ti}_{lvl}", du, 0.0, cz + th + 0.012, 0.42 * len_u, 0.79 * len_v, 0.024, tote_lid))
    elif v == 3:
        parts.append(_box("b0", -0.20 * len_u, -0.02 * len_v, top_z + 0.34, 0.45 * len_u, 0.84 * len_v, 0.68, kraft_2))
        parts.append(_box("b1", +0.21 * len_u, 0.02 * len_v, top_z + 0.24, 0.39 * len_u, 0.80 * len_v, 0.48, kraft_3))
        parts.append(_box("b2", +0.21 * len_u, 0.0, top_z + 0.48 + 0.16, 0.32 * len_u, 0.68 * len_v, 0.32, kraft_1))
        parts.append(_box("tape", -0.20 * len_u, -0.02 * len_v, top_z + 0.682, 0.45 * len_u, 0.06, 0.006, tape_tan))
    elif v == 4:
        parts.append(_box("b0", 0.0, 0.0, top_z + 0.20, 0.88 * len_u, 0.84 * len_v, 0.40, kraft_1))
        parts.append(_box("b1", -0.19 * len_u, 0.0, top_z + 0.40 + 0.20, 0.38 * len_u, 0.72 * len_v, 0.40, kraft_3))
        parts.append(_box("b2", +0.20 * len_u, 0.0, top_z + 0.40 + 0.15, 0.34 * len_u, 0.68 * len_v, 0.30, tote_navy))
    else:
        parts.append(_box("b0", -0.16 * len_u, 0.02 * len_v, top_z + 0.27, 0.50 * len_u, 0.80 * len_v, 0.54, kraft_2))
    return parts


def _render_rack_row_xml(
    prefix: str,
    cx: float,
    cy: float,
    *,
    num_bays: int,
    bay_len_m: float,
    depth_m: float,
    height_m: float,
    rotate_90: bool = False,
    seed_offset: int = 0,
    tier_zs: tuple[float, ...] = (1.25, 2.45),
) -> list[str]:
    """Selective industrial pallet rack bank (blue uprights, orange beams, steel decks, loaded pallets).

    Uses ONE clean bounding collision box per rack bank so physics stays fast while visuals stay rich.
    """
    steel_blue = "0.10 0.27 0.56 1"
    beam_orange = "0.90 0.36 0.06 1"
    deck_grey = "0.52 0.55 0.59 1"
    guard_yellow = "0.94 0.74 0.08 1"

    total_len = num_bays * bay_len_m
    post_w = 0.09
    half_d = 0.5 * (depth_m - post_w)

    def _pt(u: float, v: float) -> tuple[float, float]:
        return (cx - v, cy + u) if rotate_90 else (cx + u, cy + v)

    def _sz(su: float, sv: float) -> tuple[float, float]:
        return (sv, su) if rotate_90 else (su, sv)

    parts: list[str] = []
    col_sx, col_sy = _sz(total_len + post_w, depth_m)
    parts.append(_col_box_xml(f"{prefix}_col", cx, cy, 0.5 * height_m, col_sx, col_sy, height_m))

    # Upright frames + yellow base guards + cross-bracing bars.
    for f_idx in range(num_bays + 1):
        u = -0.5 * total_len + f_idx * bay_len_m
        for s_tag, v in (("f", -half_d), ("b", +half_d)):
            px, py = _pt(u, v)
            parts.append(_vis_box_xml(f"{prefix}_up_{f_idx}_{s_tag}", px, py, 0.5 * height_m, post_w, post_w, height_m, steel_blue, spec="0.24 0.26 0.30 1"))
            parts.append(_vis_box_xml(f"{prefix}_ug_{f_idx}_{s_tag}", px, py, 0.17, post_w + 0.04, post_w + 0.04, 0.34, guard_yellow))
        # Horizontal end-frame cross braces at each tier + top.
        bx, by = _pt(u, 0.0)
        bsx, bsy = _sz(0.05, depth_m - post_w)
        for b_i, bz in enumerate((0.45, 1.25, 2.05, 2.85, height_m - 0.06)):
            parts.append(_vis_box_xml(f"{prefix}_br_{f_idx}_{b_i}", bx, by, bz, bsx, bsy, 0.05, steel_blue))

    # Safety-orange front/back horizontal load beams + galvanized steel deck plates.
    beam_sx, beam_sy = _sz(total_len, 0.065)
    deck_sx, deck_sy = _sz(total_len - 0.06, depth_m - 0.14)
    for t_idx, tz in enumerate(tier_zs):
        for s_tag, v in (("f", -half_d), ("b", +half_d)):
            bx, by = _pt(0.0, v)
            parts.append(_vis_box_xml(f"{prefix}_beam_{t_idx}_{s_tag}", bx, by, tz, beam_sx, beam_sy, 0.11, beam_orange, spec="0.22 0.20 0.18 1"))
        parts.append(_vis_box_xml(f"{prefix}_deck_{t_idx}", cx, cy, tz + 0.045, deck_sx, deck_sy, 0.025, deck_grey))

    # Loaded wooden pallets & shipping cartons on Floor + every beam tier (2 pallets per bay).
    pallet_u = min(1.08, 0.44 * bay_len_m)
    pallet_v = max(0.76, depth_m - 0.14)
    level_bases = (0.0,) + tuple(tz + 0.058 for tz in tier_zs)
    for b_idx in range(num_bays):
        bay_u = -0.5 * total_len + (b_idx + 0.5) * bay_len_m
        for slot, du in enumerate((-0.24 * bay_len_m, +0.24 * bay_len_m)):
            px, py = _pt(bay_u + du, 0.0)
            for l_idx, base_z in enumerate(level_bases):
                variant = seed_offset + b_idx * 3 + slot * 2 + l_idx * 5
                # Leave 1 upper slot lightly open on top tier for authentic working warehouse feel.
                if l_idx == len(level_bases) - 1 and (variant % 7 == 0):
                    continue
                parts.extend(
                    _render_pallet_with_cargo_xml(
                        f"{prefix}_b{b_idx}_s{slot}_l{l_idx}",
                        px, py, base_z, pallet_u, pallet_v, variant, rotate_90=rotate_90,
                    )
                )
    return parts


def _render_central_pallet_racking_xml() -> str:
    """Back-to-back selective pallet racking filling the central island [6..14] x [-1..2]."""
    parts: list[str] = []
    # South row: y in [-0.90, 0.20], x in [6.05, 13.95]; North row: y in [0.80, 1.90], x in [6.05, 13.95].
    parts.extend(
        _render_rack_row_xml(
            "central_rack_south", 10.0, -0.35,
            num_bays=3, bay_len_m=2.60, depth_m=1.10, height_m=ISLAND_HEIGHT_M, seed_offset=0,
        )
    )
    parts.extend(
        _render_rack_row_xml(
            "central_rack_north", 10.0, 1.35,
            num_bays=3, bay_len_m=2.60, depth_m=1.10, height_m=ISLAND_HEIGHT_M, seed_offset=4,
        )
    )
    # Row-spacer tie bars linking back-to-back frames across the 0.60 m flue gap.
    for f_idx, rx in enumerate((6.10, 8.70, 11.30, 13.90)):
        for tz in (1.25, 2.45):
            parts.append(_vis_box_xml(f"central_tie_{f_idx}_{tz:.2f}", rx, 0.50, tz, 0.06, 0.64, 0.06, "0.10 0.27 0.56 1"))
    # Yellow/black rack-end safety corner bollards at the 4 corners of the central island.
    for b_idx, (bx, by) in enumerate(((5.80, -0.96), (14.20, -0.96), (5.80, 1.96), (14.20, 1.96)), start=1):
        parts.append(_col_cyl_xml(f"central_bol_{b_idx}_col", bx, by, 0.44, 0.065, 0.88))
        parts.append(_vis_cyl_xml(f"central_bol_{b_idx}_vis", bx, by, 0.44, 0.065, 0.88, "0.94 0.74 0.08 1"))
        parts.append(_vis_cyl_xml(f"central_bol_{b_idx}_cap", bx, by, 0.86, 0.068, 0.08, "0.14 0.15 0.17 1"))

    body = "\n".join(parts)
    return f"""    <model name="central_pallet_racking">
      <static>true</static>
      <link name="racks">
{body}
      </link>
    </model>"""


def _render_perimeter_racking_and_props_xml() -> str:
    """Peripheral wall pallet racks, east loading-bay staged pallets, and parked pallet jack."""
    parts: list[str] = []
    # North wall rack banks (y in [6.05, 6.95] -> >= 1.55 m clear of north worker lane y=4.5).
    parts.extend(
        _render_rack_row_xml(
            "north_rack_w", 6.00, 6.50,
            num_bays=3, bay_len_m=2.35, depth_m=0.90, height_m=3.60, seed_offset=2,
        )
    )
    parts.extend(
        _render_rack_row_xml(
            "north_rack_e", 14.00, 6.50,
            num_bays=3, bay_len_m=2.35, depth_m=0.90, height_m=3.60, seed_offset=5,
        )
    )
    # South wall rack banks (y in [-6.95, -6.05] -> >= 2.05 m clear of south lane y=-4.0, leaving bystander zone x=[7.8..11.4] open).
    parts.extend(
        _render_rack_row_xml(
            "south_rack_w", 5.00, -6.50,
            num_bays=2, bay_len_m=2.40, depth_m=0.90, height_m=3.60, seed_offset=1,
        )
    )
    parts.extend(
        _render_rack_row_xml(
            "south_rack_e", 14.60, -6.50,
            num_bays=2, bay_len_m=2.60, depth_m=0.90, height_m=3.60, seed_offset=3,
        )
    )
    # West-north wall rack bank (x in [-2.88, -1.98], y in [0.40, 5.20] -> leaves west camera/robot spawn open).
    parts.extend(
        _render_rack_row_xml(
            "west_rack_n", -2.43, 2.80,
            num_bays=2, bay_len_m=2.40, depth_m=0.90, height_m=3.60, rotate_90=True, seed_offset=2,
        )
    )

    # Staged inbound/outbound pallets near East loading docks (x=21.4 -> >= 3.3 m east of worker lane x=17.5).
    for idx, (px, py, variant) in enumerate(((21.40, -5.50, 0), (21.40, -0.15, 1), (21.40, 5.45, 2)), start=1):
        parts.append(_col_box_xml(f"east_stage_pallet_{idx}_col", px, py, 0.50, 1.20, 1.00, 1.00))
        parts.extend(_render_pallet_with_cargo_xml(f"east_stage_pallet_{idx}", px, py, 0.0, 1.20, 1.00, variant))

    # Parked manual safety-yellow pallet jack near the central east staging pallet (x=20.45, y=-1.15).
    jx, jy = 20.45, -1.15
    jack_yellow = "0.94 0.72 0.08 1"
    jack_dark = "0.20 0.22 0.25 1"
    parts.append(_col_box_xml("pallet_jack_col", jx, jy, 0.56, 1.40, 0.56, 1.12))
    parts.append(_vis_box_xml("pallet_jack_fork_l", jx + 0.14, jy + 0.19, 0.05, 1.12, 0.16, 0.09, jack_yellow))
    parts.append(_vis_box_xml("pallet_jack_fork_r", jx + 0.14, jy - 0.19, 0.05, 1.12, 0.16, 0.09, jack_yellow))
    parts.append(_vis_box_xml("pallet_jack_pump", jx - 0.52, jy, 0.25, 0.34, 0.52, 0.48, jack_yellow))
    parts.append(_vis_box_xml("pallet_jack_tiller", jx - 0.62, jy, 0.80, 0.05, 0.05, 0.66, jack_dark))
    parts.append(_vis_box_xml("pallet_jack_handle", jx - 0.62, jy, 1.14, 0.05, 0.34, 0.05, jack_dark))

    body = "\n".join(parts)
    return f"""    <model name="perimeter_warehouse_racking">
      <static>true</static>
      <link name="racking_and_props">
{body}
      </link>
    </model>"""


def generate_worker_follow_ceiling_blobs() -> list[tuple[float, float, float]]:
    return generate_sparse_ceiling_blobs(
        HALL_X_MIN_M,
        HALL_X_MAX_M,
        HALL_Y_MIN_M,
        HALL_Y_MAX_M,
        CEILING_Z_M,
        seed=CEILING_BLOBS_SEED,
        min_dist_m=CEILING_BLOB_MIN_DIST_M,
        margin_m=CEILING_BLOB_MARGIN_M,
        exclude_boxes=CEILING_BLOB_EXCLUDE_BOXES,
    )


def render_worker_follow_sdf() -> str:
    envelope_xml = _render_warehouse_envelope_xml()
    ceiling_xml = render_warehouse_ceiling_xml(
        HALL_X_MIN_M, HALL_X_MAX_M, HALL_Y_MIN_M, HALL_Y_MAX_M, CEILING_Z_M
    )
    ceiling_blobs_xml = render_ceiling_blobs_xml(generate_worker_follow_ceiling_blobs())
    floor_markings_xml = _render_floor_markings_xml()
    central_racking_xml = _render_central_pallet_racking_xml()
    perimeter_racking_xml = _render_perimeter_racking_and_props_xml()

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

    overhead_lights_xml = "\n".join(
        f"""    <light type="point" name="warehouse_bay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.1f} {ly:.1f} 3.72 0 0 0</pose>
      <diffuse>0.40 0.41 0.42 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>22</range><constant>0.45</constant><linear>0.03</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(((4.0, -4.0), (12.0, -4.0), (4.0, 4.0), (12.0, 4.0)), start=1)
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

    <scene>
      <ambient>0.48 0.49 0.51 1</ambient>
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
        <ambient_light>0.50 0.51 0.53</ambient_light>
        <background_color>0.26 0.29 0.33</background_color>
        <camera_pose>-2.15 -5.25 1.55 0 0.22 0.28</camera_pose>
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
      <pose>10 0 16 0 0 0</pose>
      <diffuse>0.82 0.81 0.79 1</diffuse>
      <specular>0.18 0.18 0.18 1</specular>
      <direction>-0.35 0.25 -0.90</direction>
    </light>
{overhead_lights_xml}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.34 0.36 0.38 1</ambient><diffuse>0.37 0.39 0.41 1</diffuse><specular>0.09 0.09 0.09 1</specular></material>
        </visual>
      </link>
    </model>

{envelope_xml}

{ceiling_xml}

{ceiling_blobs_xml}

{floor_markings_xml}

{central_racking_xml}

{perimeter_racking_xml}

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
        "ceiling": {
            "z_m": CEILING_Z_M,
            "blob_count": len(generate_worker_follow_ceiling_blobs()),
            "blob_diameter_m": DEFAULT_BLOB_DIAMETER_M,
            "seed": CEILING_BLOBS_SEED,
        },
    }


# Tight 1.0 m L-corner scene constants (two perpendicular 1.00 m aisles meeting at x=6.50 m).
TIGHT_CORNER_AISLE_WIDTH_M = 1.00
TIGHT_CORNER_X_M = 6.50
TIGHT_CORNER_START_HALL = (-1.50, 1.50, -1.20, 1.20)
TIGHT_CORNER_CROSS_Y_MIN_M = -8.00
TIGHT_CORNER_ROBOT_START = (1.00, 0.00, 0.02, 0.0)
TIGHT_CORNER_WORKER_START_X_M = 3.50
TIGHT_CORNER_DEFAULT_STOP_Y_M = -0.50
TIGHT_CORNER_WALK_SPEED_MPS = 1.00
TIGHT_CORNER_DEFAULT_INIT_PAUSE_S = 10.0
TIGHT_CORNER_DEFAULT_FINAL_DWELL_S = 600.0
TIGHT_CORNER_BLOBS_SEED = 202612153


def tight_corner_polygon_ccw() -> list[tuple[float, float]]:
    """CCW boundary of the start hall + two 1.00 m aisles meeting at a 90 deg right L-corner."""
    hx0, hx1, hy0, hy1 = TIGHT_CORNER_START_HALL
    half_w = 0.5 * TIGHT_CORNER_AISLE_WIDTH_M
    cx = TIGHT_CORNER_X_M
    return [
        (hx0, hy0),
        (hx1, hy0),
        (hx1, -half_w),
        (cx - half_w, -half_w),
        (cx - half_w, TIGHT_CORNER_CROSS_Y_MIN_M),
        (cx + half_w, TIGHT_CORNER_CROSS_Y_MIN_M),
        (cx + half_w, half_w),
        (hx1, half_w),
        (hx1, hy1),
        (hx0, hy1),
    ]


def tight_corner_is_free(x: float, y: float) -> bool:
    hx0, hx1, hy0, hy1 = TIGHT_CORNER_START_HALL
    half_w = 0.5 * TIGHT_CORNER_AISLE_WIDTH_M
    cx = TIGHT_CORNER_X_M
    if hx0 <= x <= hx1 and hy0 <= y <= hy1:
        return True
    if hx1 <= x <= cx + half_w and -half_w <= y <= half_w:
        return True
    if cx - half_w <= x <= cx + half_w and TIGHT_CORNER_CROSS_Y_MIN_M <= y <= half_w:
        return True
    return False


def _tight_corner_walls_xml() -> str:
    verts = tight_corner_polygon_ccw()
    n = len(verts)
    is_convex: list[bool] = []
    for i in range(n):
        ax, ay = verts[(i - 1) % n]
        bx, by = verts[i]
        cx, cy = verts[(i + 1) % n]
        is_convex.append(((bx - ax) * (cy - by) - (by - ay) * (cx - bx)) > 0.0)

    wall_h = 3.60
    wall_cz = 0.5 * wall_h
    dado_h = 1.50
    stripe_h = 0.10
    upper_h = wall_h - dado_h - stripe_h
    upper_cz = dado_h + stripe_h + 0.5 * upper_h
    dado_rgba = "0.56 0.58 0.61 1"
    stripe_rgba = "0.18 0.36 0.58 1"
    upper_rgba = "0.78 0.80 0.83 1"

    parts: list[str] = []
    for i in range(n):
        x0, y0 = verts[i]
        x1, y1 = verts[(i + 1) % n]
        dx = x1 - x0
        dy = y1 - y0
        length = math.hypot(dx, dy)
        tx, ty = dx / length, dy / length
        nx_out, ny_out = ty, -tx
        pad_s = WALL_THICK_M if is_convex[i] else 0.0
        pad_e = WALL_THICK_M if is_convex[(i + 1) % n] else 0.0
        mid_shift = 0.5 * (pad_e - pad_s)
        wcx = 0.5 * (x0 + x1) + tx * mid_shift + nx_out * (0.5 * WALL_THICK_M)
        wcy = 0.5 * (y0 + y1) + ty * mid_shift + ny_out * (0.5 * WALL_THICK_M)
        yaw = math.atan2(dy, dx)
        sx = length + pad_s + pad_e
        sy = WALL_THICK_M
        parts.append(_col_box_xml(f"corner_wall_{i:02d}_col", wcx, wcy, wall_cz, sx, sy, wall_h, yaw=yaw))
        parts.append(_vis_box_xml(f"corner_wall_{i:02d}_dado", wcx, wcy, 0.5 * dado_h, sx, sy, dado_h, dado_rgba, yaw=yaw))
        parts.append(
            _vis_box_xml(f"corner_wall_{i:02d}_stripe", wcx, wcy, dado_h + 0.5 * stripe_h, sx, sy, stripe_h, stripe_rgba, yaw=yaw)
        )
        parts.append(_vis_box_xml(f"corner_wall_{i:02d}_upper", wcx, wcy, upper_cz, sx, sy, upper_h, upper_rgba, yaw=yaw))

    body = "\n".join(parts)
    return f"""    <model name="tight_corner_walls">
      <static>true</static>
      <link name="walls">
{body}
      </link>
    </model>"""


def tight_corner_waypoints(
    *,
    stop_y_m: float = TIGHT_CORNER_DEFAULT_STOP_Y_M,
    initial_pause_s: float = TIGHT_CORNER_DEFAULT_INIT_PAUSE_S,
    final_dwell_s: float = TIGHT_CORNER_DEFAULT_FINAL_DWELL_S,
) -> tuple[tuple[float, float, float], ...]:
    if not (TIGHT_CORNER_CROSS_Y_MIN_M + 0.4 <= stop_y_m <= 0.0):
        raise ValueError(f"stop_y_m={stop_y_m} must lie in [{TIGHT_CORNER_CROSS_Y_MIN_M + 0.4}, 0.0]")
    return (
        (TIGHT_CORNER_WORKER_START_X_M, 0.0, initial_pause_s),
        (TIGHT_CORNER_X_M, 0.0, 0.0),
        (TIGHT_CORNER_X_M, stop_y_m, final_dwell_s),
    )


def render_tight_corner_sdf(
    *,
    stop_y_m: float = TIGHT_CORNER_DEFAULT_STOP_Y_M,
    initial_pause_s: float = TIGHT_CORNER_DEFAULT_INIT_PAUSE_S,
    walk_speed_mps: float = TIGHT_CORNER_WALK_SPEED_MPS,
    final_dwell_s: float = TIGHT_CORNER_DEFAULT_FINAL_DWELL_S,
    include_worker: bool = True,
) -> str:
    walls_xml = _tight_corner_walls_xml()
    ceiling_xml = render_warehouse_ceiling_xml(
        -2.0,
        7.5,
        TIGHT_CORNER_CROSS_Y_MIN_M - 0.5,
        1.7,
        CEILING_Z_M,
    )
    blobs = generate_sparse_ceiling_blobs(
        -1.6,
        7.1,
        TIGHT_CORNER_CROSS_Y_MIN_M + 0.2,
        1.3,
        CEILING_Z_M,
        min_dist_m=0.95,
        margin_m=0.55,
        seed=TIGHT_CORNER_BLOBS_SEED,
    )
    blobs_xml = render_ceiling_blobs_xml(blobs)

    worker_xml = ""
    if include_worker:
        wps = tight_corner_waypoints(
            stop_y_m=stop_y_m,
            initial_pause_s=initial_pause_s,
            final_dwell_s=final_dwell_s,
        )
        worker_xml = _render_person_model_xml(
            "walking_worker",
            (TIGHT_CORNER_WORKER_START_X_M, 0.0, 0.0, 0.0),
            TRACKED_WORKER_LOOK,
            static_model=False,
            waypoints=wps,
            loop=False,
            speed_mps=walk_speed_mps,
        )

    lights_xml = "\n".join(
        f"""    <light type="point" name="corner_bay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {ly:.2f} 3.65 0 0 0</pose>
      <diffuse>0.46 0.47 0.49 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>18</range><constant>0.45</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(((0.5, 0.0), (4.5, 0.0), (6.5, -2.5), (6.5, -6.0)), start=1)
    )

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/worker_follow_world_gen.py (tight-corner); edit the generator, not this file. -->
<sdf version="1.9">
  <world name="worker_follow_tight_corner">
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
        <camera_pose>2.5 -5.5 7.2 0 0.85 1.10</camera_pose>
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
      <pose>3 -2 14 0 0 0</pose>
      <diffuse>0.80 0.80 0.78 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>
{lights_xml}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material><ambient>0.36 0.38 0.40 1</ambient><diffuse>0.39 0.41 0.43 1</diffuse><specular>0.08 0.08 0.08 1</specular></material>
        </visual>
      </link>
    </model>

{walls_xml}

{ceiling_xml}

{blobs_xml}

{worker_xml}
  </world>
</sdf>
"""


def build_tight_corner_metadata(
    *,
    stop_y_m: float = TIGHT_CORNER_DEFAULT_STOP_Y_M,
    initial_pause_s: float = TIGHT_CORNER_DEFAULT_INIT_PAUSE_S,
    walk_speed_mps: float = TIGHT_CORNER_WALK_SPEED_MPS,
    final_dwell_s: float = TIGHT_CORNER_DEFAULT_FINAL_DWELL_S,
    include_worker: bool = True,
) -> dict:
    wps = tight_corner_waypoints(
        stop_y_m=stop_y_m,
        initial_pause_s=initial_pause_s,
        final_dwell_s=final_dwell_s,
    )
    walk_dist = (TIGHT_CORNER_X_M - TIGHT_CORNER_WORKER_START_X_M) + abs(stop_y_m)
    return {
        "schema_version": 1,
        "scene": "tight-corner",
        "world": "worker_follow_tight_corner.sdf",
        "source_rig": "surge2_follow_corner_rig.h::twoAisles",
        "aisle_width_m": TIGHT_CORNER_AISLE_WIDTH_M,
        "corner_x_m": TIGHT_CORNER_X_M,
        "robot_start_pose": {
            "x_m": TIGHT_CORNER_ROBOT_START[0],
            "y_m": TIGHT_CORNER_ROBOT_START[1],
            "z_m": TIGHT_CORNER_ROBOT_START[2],
            "yaw_rad": TIGHT_CORNER_ROBOT_START[3],
        },
        "walking_worker": {
            "enabled": include_worker,
            "model_name": "walking_worker",
            "speed_mps": walk_speed_mps,
            "loop": False,
            "stop_y_m": stop_y_m,
            "walk_distance_m": round(walk_dist, 3),
            "walk_arrive_sim_s": round(initial_pause_s + walk_dist / walk_speed_mps, 3),
            "waypoints": [{"x_m": wx, "y_m": wy, "pause_s": wp} for wx, wy, wp in wps],
        },
        "ceiling_z_m": CEILING_Z_M,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_worlds = Path(__file__).resolve().parents[2] / "worlds" / "human_interaction"
    parser.add_argument("--scene", choices=("warehouse", "tight-corner"), default="warehouse")
    parser.add_argument("--out-sdf", type=Path, default=None)
    parser.add_argument("--out-json", type=Path, default=None)
    parser.add_argument("--stop-y", type=float, default=TIGHT_CORNER_DEFAULT_STOP_Y_M)
    parser.add_argument("--initial-pause-s", type=float, default=TIGHT_CORNER_DEFAULT_INIT_PAUSE_S)
    parser.add_argument("--walk-speed-mps", type=float, default=TIGHT_CORNER_WALK_SPEED_MPS)
    parser.add_argument("--final-dwell-s", type=float, default=TIGHT_CORNER_DEFAULT_FINAL_DWELL_S)
    parser.add_argument("--no-worker", action="store_true", help="Omit walking_worker (for direct SURGE goal runs)")
    args = parser.parse_args()

    if args.scene == "tight-corner":
        out_sdf = args.out_sdf or (default_worlds / "worker_follow_tight_corner.sdf")
        out_json = args.out_json or (default_worlds / "worker_follow_tight_corner_route.json")
        out_sdf.parent.mkdir(parents=True, exist_ok=True)
        out_sdf.write_text(
            render_tight_corner_sdf(
                stop_y_m=args.stop_y,
                initial_pause_s=args.initial_pause_s,
                walk_speed_mps=args.walk_speed_mps,
                final_dwell_s=args.final_dwell_s,
                include_worker=not args.no_worker,
            ),
            encoding="utf-8",
        )
        out_json.write_text(
            json.dumps(
                build_tight_corner_metadata(
                    stop_y_m=args.stop_y,
                    initial_pause_s=args.initial_pause_s,
                    walk_speed_mps=args.walk_speed_mps,
                    final_dwell_s=args.final_dwell_s,
                    include_worker=not args.no_worker,
                ),
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
        print(f"Wrote {out_sdf} and {out_json}")
        return 0

    out_sdf = args.out_sdf or (default_worlds / "worker_follow.sdf")
    out_json = args.out_json or (default_worlds / "worker_follow_route.json")
    out_sdf.parent.mkdir(parents=True, exist_ok=True)
    out_sdf.write_text(render_worker_follow_sdf(), encoding="utf-8")
    out_json.write_text(json.dumps(build_route_metadata(), indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {out_sdf} and {out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
