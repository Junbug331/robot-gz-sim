#!/usr/bin/env python3
"""Deterministic generators for the modernized dynamic warehouse worlds.

Generates two Gazebo Jetty SDF worlds (Python stdlib only):
  1. worlds/warehouse/dynamic_logistics_warehouse.sdf — 100% clean-room primitive-collision
     multi-aisle logistics warehouse (racks, pallets, stacked boxes, pallet jacks,
     packing desks, bins, overhead lights, and 7 multi-waypoint walking workers)
     passing check_world_primitives.py with zero external meshes or Fuel URIs.
  2. worlds/warehouse/jetty_warehouse_dynamic.sdf — combines official Apache-2.0
     gazebosim/jetty_demo Distribution_Warehouse + racks + shelves + forklift +
     pallet jacks (resolved from /opt/gazebo_sim/models/jetty_demo/) with 7
     multi-waypoint WalkingPersonPlugin dynamic workers and zero Fuel URIs.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from ceiling_blobs_lib import (  # noqa: E402
    generate_sparse_ceiling_blobs,
    render_ceiling_blobs_xml,
    render_warehouse_ceiling_xml,
)
from worker_follow_world_gen import (
    ARM_LENGTH_M,
    ARM_RADIUS_M,
    HEAD_CENTER_Z_M,
    HEAD_RADIUS_M,
    HIP_HALF_SEP_Y_M,
    HIP_Z_M,
    LEG_LENGTH_M,
    LEG_RADIUS_M,
    MAX_ARM_SWING_RAD,
    MAX_LEG_SWING_RAD,
    SHOULDER_HALF_SEP_Y_M,
    SHOULDER_Z_M,
    STRIDE_LENGTH_M,
    TORSO_CENTER_Z_M,
    TORSO_LENGTH_M,
    TORSO_RADIUS_M,
    WorkerAppearance,
    _box_link_xml,
    _limb_link_xml,
    _revolute_joint_xml,
    render_human_actor_xml,
)

HALL_HALF_X_M = 17.0
HALL_HALF_Y_M = 12.0
WALL_HEIGHT_M = 4.5
WALL_THICK_M = 0.20
CEILING_Z_M = 3.85
CEILING_BLOBS_SEED = 20261215
CEILING_BLOB_MIN_DIST_M = 1.05
CEILING_BLOB_MARGIN_M = 0.75
# Measured from Distribution_Warehouse: interior [-30.48, 30.48]^2, rafters z=[11.18, 12.17] m,
# Light_LP fixtures z=[11.00, 11.15] m, NW mezzanine [-30.52, -15.61] x [4.68, 31.21].
JETTY_CEILING_BLOB_Z_M = 10.95
JETTY_CEILING_BLOBS_SEED = 20261221
JETTY_CEILING_BLOB_MIN_DIST_M = 2.00
JETTY_CEILING_BLOB_MARGIN_M = 1.00
JETTY_MEZZANINE_EXCLUDE_BOXES: tuple[tuple[float, float, float, float], ...] = (
    (-30.5, -15.5, 4.5, 30.5),
)

ROBOT_SPAWN_POSE = (0.0, 0.0, 0.02, 0.0)
JETTY_ROBOT_SPAWN_POSE = (0.0, -4.0, 0.02, 0.0)
ROBOT_FOOTPRINT_HALF_X_M = 0.45
ROBOT_FOOTPRINT_HALF_Y_M = 0.35
WORKER_RADIUS_M = 0.28


@dataclass(frozen=True)
class Aabb2D:
    name: str
    cx: float
    cy: float
    lx: float
    ly: float

    @property
    def x_min(self) -> float:
        return self.cx - 0.5 * self.lx

    @property
    def x_max(self) -> float:
        return self.cx + 0.5 * self.lx

    @property
    def y_min(self) -> float:
        return self.cy - 0.5 * self.ly

    @property
    def y_max(self) -> float:
        return self.cy + 0.5 * self.ly


@dataclass(frozen=True)
class WorkerSpec:
    name: str
    speed_mps: float
    look: WorkerAppearance
    # (x_m, y_m, dwell_yaw_rad, dwell_s)
    waypoints: tuple[tuple[float, float, float, float], ...]
    loop: bool = True


_LOOKS: tuple[WorkerAppearance, ...] = (
    WorkerAppearance("0.88 0.92 0.12 1", "0.95 0.42 0.05 1", "0.16 0.18 0.22 1", "0.22 0.26 0.32 1", "0.88 0.72 0.58 1", "0.95 0.80 0.08 1"),
    WorkerAppearance("0.96 0.46 0.08 1", "0.94 0.94 0.22 1", "0.18 0.20 0.26 1", "0.24 0.28 0.34 1", "0.84 0.68 0.54 1", "0.94 0.94 0.94 1"),
    WorkerAppearance("0.18 0.68 0.42 1", "0.92 0.92 0.18 1", "0.17 0.19 0.24 1", "0.20 0.24 0.30 1", "0.86 0.70 0.56 1", "0.15 0.45 0.82 1"),
    WorkerAppearance("0.22 0.52 0.82 1", "0.94 0.76 0.12 1", "0.16 0.18 0.22 1", "0.24 0.26 0.30 1", "0.82 0.66 0.52 1", "0.95 0.80 0.08 1"),
)

DYNAMIC_WAREHOUSE_WORKERS: tuple[WorkerSpec, ...] = (
    WorkerSpec("worker_spine_ew", 1.10, _LOOKS[0], (
        (3.4, 1.1, 0.0, 0.6), (13.0, 1.1, -1.5708, 1.5), (13.0, -1.1, 3.1416, 1.0),
        (-13.0, -1.1, 1.5708, 1.5), (-13.0, 1.1, 0.0, 1.0),
    )),
    WorkerSpec("worker_center_cross", 0.95, _LOOKS[1], (
        (1.1, -5.2, 1.5708, 0.8), (1.1, 5.2, 3.1416, 1.2),
        (-1.1, 5.2, -1.5708, 0.8), (-1.1, -5.2, 0.0, 1.2),
    )),
    WorkerSpec("worker_south_rack", 1.05, _LOOKS[2], (
        (-13.0, -6.0, 0.0, 1.5), (-1.6, -6.0, 0.0, 0.8), (13.0, -6.0, -1.5708, 1.8),
        (13.0, -10.6, 3.1416, 1.2), (-13.0, -10.6, 1.5708, 1.5),
    )),
    WorkerSpec("worker_north_rack", 1.00, _LOOKS[3], (
        (13.0, 6.0, 3.1416, 1.5), (1.6, 6.0, 3.1416, 0.8), (-13.0, 6.0, 1.5708, 1.8),
        (-13.0, 10.6, 0.0, 1.2), (13.0, 10.6, -1.5708, 1.5),
    )),
    WorkerSpec("worker_west_receiving", 0.90, _LOOKS[0], (
        (-13.6, -8.5, 1.5708, 1.5), (-13.6, -2.2, 0.0, 1.2), (-13.6, 2.2, 1.5708, 1.2),
        (-13.6, 8.5, 0.0, 1.8), (-12.6, 8.5, -1.5708, 0.6), (-12.6, -8.5, 3.1416, 0.6),
    )),
    WorkerSpec("worker_east_packing", 0.95, _LOOKS[1], (
        (13.6, 8.0, -1.5708, 1.8), (13.6, 2.0, 0.0, 1.2), (13.6, -2.0, -1.5708, 1.2),
        (13.6, -8.0, 3.1416, 1.8), (12.6, -8.0, 1.5708, 0.6), (12.6, 8.0, 0.0, 0.6),
    )),
    WorkerSpec("worker_se_picker", 0.92, _LOOKS[2], (
        (2.0, -6.4, 0.0, 1.2), (12.4, -6.4, 1.5708, 1.0),
        (12.4, -1.7, 3.1416, 1.2), (2.0, -1.7, -1.5708, 1.0),
    )),
)

JETTY_WAREHOUSE_WORKERS: tuple[WorkerSpec, ...] = (
    WorkerSpec("jetty_worker_cross_aisle", 1.05, _LOOKS[0], (
        (-9.5, -2.8, 0.0, 1.2), (19.5, -2.8, -1.5708, 1.5),
        (19.5, -5.6, 3.1416, 1.0), (-9.5, -5.6, 1.5708, 1.5),
    )),
    WorkerSpec("jetty_worker_picking_west", 0.95, _LOOKS[1], (
        (-5.75, -1.8, 1.5708, 1.0), (-5.75, 8.8, 0.0, 1.5),
        (-2.25, 8.8, -1.5708, 1.0), (-2.25, -1.8, 3.1416, 1.5),
    )),
    WorkerSpec("jetty_worker_picking_center", 1.00, _LOOKS[2], (
        (4.75, -1.8, 1.5708, 1.2), (4.75, 8.8, 0.0, 1.5),
        (8.25, 8.8, -1.5708, 1.2), (8.25, -1.8, 3.1416, 1.5),
    )),
    WorkerSpec("jetty_worker_picking_east", 0.95, _LOOKS[3], (
        (11.75, -1.8, 1.5708, 1.0), (11.75, 8.8, 0.0, 1.5),
        (15.25, 8.8, -1.5708, 1.0), (15.25, -1.8, 3.1416, 1.5),
    )),
    WorkerSpec("jetty_worker_south_rack", 1.05, _LOOKS[0], (
        (-12.0, -22.85, 0.0, 1.5), (20.5, -22.85, 1.5708, 1.5),
        (20.5, -6.2, 3.1416, 1.0), (-12.0, -6.2, -1.5708, 1.5),
    )),
    WorkerSpec("jetty_worker_north_packing", 0.92, _LOOKS[1], (
        (-8.0, 9.8, 0.0, 1.5), (18.5, 9.8, 1.5708, 1.8),
        (18.5, 11.0, 3.1416, 1.0), (-8.0, 11.0, -1.5708, 1.5),
    )),
    WorkerSpec("jetty_worker_north_staging", 0.90, _LOOKS[2], (
        (4.5, 16.5, 0.0, 1.5), (13.5, 16.5, 1.5708, 1.5),
        (13.5, 22.0, 3.1416, 1.5), (4.5, 22.0, -1.5708, 1.5),
    )),
)

_RACK_BANKS: tuple[tuple[str, float, float], ...] = (
    ("rack_sw_inner", -6.6, -3.4),
    ("rack_sw_outer", -6.6, -8.6),
    ("rack_nw_inner", -6.6, 3.4),
    ("rack_nw_outer", -6.6, 8.6),
    ("rack_se_inner", 6.6, -3.4),
    ("rack_se_outer", 6.6, -8.6),
    ("rack_ne_inner", 6.6, 3.4),
    ("rack_ne_outer", 6.6, 8.6),
)
_RACK_LEN_X_M = 7.6
_RACK_DEPTH_Y_M = 1.2
_RACK_HEIGHT_Z_M = 3.4

_PACKING_DESKS_Y = (-6.0, 0.0, 6.0)
_EAST_BINS_Y = (-9.2, -3.0, 3.0, 9.2)
_WEST_PALLETS_Y = (-8.2, -4.4, 4.4, 8.2)
_WEST_BINS_Y = (-1.8, 1.8)
_PALLET_JACKS_XY = ((-11.2, -3.4), (11.2, 3.4), (-11.2, 8.6))
_CORNER_PILLARS_XY = ((-16.2, -11.2), (16.2, -11.2), (-16.2, 11.2), (16.2, 11.2))


def list_static_obstacle_aabbs_2d() -> list[Aabb2D]:
    """Return 2D bounding boxes of every static wall, rack, desk, bin, pallet, jack, and pillar."""
    obs: list[Aabb2D] = [
        Aabb2D("south_wall", 0.0, -(HALL_HALF_Y_M + 0.5 * WALL_THICK_M), 2.0 * HALL_HALF_X_M + 2.0 * WALL_THICK_M, WALL_THICK_M),
        Aabb2D("north_wall", 0.0, +(HALL_HALF_Y_M + 0.5 * WALL_THICK_M), 2.0 * HALL_HALF_X_M + 2.0 * WALL_THICK_M, WALL_THICK_M),
        Aabb2D("west_wall", -(HALL_HALF_X_M + 0.5 * WALL_THICK_M), 0.0, WALL_THICK_M, 2.0 * HALL_HALF_Y_M),
        Aabb2D("east_wall", +(HALL_HALF_X_M + 0.5 * WALL_THICK_M), 0.0, WALL_THICK_M, 2.0 * HALL_HALF_Y_M),
    ]
    for name, cx, cy in _RACK_BANKS:
        obs.append(Aabb2D(name, cx, cy, _RACK_LEN_X_M, _RACK_DEPTH_Y_M))
    for idx, py in enumerate(_PACKING_DESKS_Y, start=1):
        obs.append(Aabb2D(f"packing_desk_{idx}", 15.7, py, 1.4, 2.0))
    for idx, py in enumerate(_EAST_BINS_Y, start=1):
        obs.append(Aabb2D(f"east_bin_{idx}", 15.8, py, 0.8, 0.8))
    for idx, py in enumerate(_WEST_PALLETS_Y, start=1):
        obs.append(Aabb2D(f"west_pallet_{idx}", -15.7, py, 1.2, 1.2))
    for idx, py in enumerate(_WEST_BINS_Y, start=1):
        obs.append(Aabb2D(f"west_bin_{idx}", -15.8, py, 0.8, 0.8))
    for idx, (px, py) in enumerate(_PALLET_JACKS_XY, start=1):
        obs.append(Aabb2D(f"pallet_jack_{idx}", px, py, 1.2, 0.8))
    for idx, (px, py) in enumerate(_CORNER_PILLARS_XY, start=1):
        obs.append(Aabb2D(f"corner_pillar_{idx}", px, py, 0.36, 0.36))
    return obs


def aabbs_overlap(a: Aabb2D, b: Aabb2D, pad_m: float = 0.0) -> bool:
    return (
        (a.x_min - pad_m) < b.x_max
        and (a.x_max + pad_m) > b.x_min
        and (a.y_min - pad_m) < b.y_max
        and (a.y_max + pad_m) > b.y_min
    )


def check_dynamic_warehouse_clearances(margin_m: float = 0.25) -> list[str]:
    """Verify zero AABB overlaps for robot spawn and every worker waypoint/segment."""
    obstacles = list_static_obstacle_aabbs_2d()
    issues: list[str] = []

    rx, ry, _, _ = ROBOT_SPAWN_POSE
    robot_box = Aabb2D("robot_spawn", rx, ry, 2.0 * ROBOT_FOOTPRINT_HALF_X_M, 2.0 * ROBOT_FOOTPRINT_HALF_Y_M)
    for obs in obstacles:
        if aabbs_overlap(robot_box, obs, pad_m=margin_m):
            issues.append(f"robot spawn overlaps {obs.name}")

    starts: list[tuple[str, float, float]] = []
    for worker in DYNAMIC_WAREHOUSE_WORKERS:
        wps = worker.waypoints
        starts.append((worker.name, wps[0][0], wps[0][1]))
        if math.hypot(wps[0][0] - rx, wps[0][1] - ry) < 1.5:
            issues.append(f"{worker.name} starts too close to robot spawn")
        seg_count = len(wps) if worker.loop else len(wps) - 1
        for i in range(seg_count):
            x0, y0, _, _ = wps[i]
            x1, y1, _, _ = wps[(i + 1) % len(wps)]
            dist = math.hypot(x1 - x0, y1 - y0)
            steps = max(2, int(math.ceil(dist / 0.15)))
            for k in range(steps + 1):
                t = k / float(steps)
                px = x0 + (x1 - x0) * t
                py = y0 + (y1 - y0) * t
                probe = Aabb2D(worker.name, px, py, 2.0 * WORKER_RADIUS_M, 2.0 * WORKER_RADIUS_M)
                for obs in obstacles:
                    if aabbs_overlap(probe, obs, pad_m=margin_m):
                        issues.append(f"{worker.name} seg {i} ({px:.2f},{py:.2f}) overlaps {obs.name}")
                        break

    for i in range(len(starts)):
        for j in range(i + 1, len(starts)):
            d = math.hypot(starts[i][1] - starts[j][1], starts[i][2] - starts[j][2])
            if d < 1.0:
                issues.append(f"workers {starts[i][0]} and {starts[j][0]} spawn too close ({d:.2f} m)")
    return issues


def render_walking_worker_xml(spec: WorkerSpec) -> str:
    """Render a collision-only WalkingPersonPlugin model paired with a synced 3D human <actor>."""
    x0, y0, yaw0, _ = spec.waypoints[0]
    wp_lines = "\n".join(
        f"          <waypoint>{wx:.3f} {wy:.3f} {wyaw:.4f} {wd:.2f}</waypoint>"
        for wx, wy, wyaw, wd in spec.waypoints
    )
    left_leg = _limb_link_xml("left_leg", HIP_HALF_SEP_Y_M, HIP_Z_M, LEG_RADIUS_M, LEG_LENGTH_M, spec.look.pants_rgba, 11.0, include_visual=False)
    right_leg = _limb_link_xml("right_leg", -HIP_HALF_SEP_Y_M, HIP_Z_M, LEG_RADIUS_M, LEG_LENGTH_M, spec.look.pants_rgba, 11.0, include_visual=False)
    left_arm = _limb_link_xml("left_arm", SHOULDER_HALF_SEP_Y_M, SHOULDER_Z_M, ARM_RADIUS_M, ARM_LENGTH_M, spec.look.shirt_rgba, 4.0, include_visual=False)
    right_arm = _limb_link_xml("right_arm", -SHOULDER_HALF_SEP_Y_M, SHOULDER_Z_M, ARM_RADIUS_M, ARM_LENGTH_M, spec.look.shirt_rgba, 4.0, include_visual=False)
    joints = "\n".join(
        [
            _revolute_joint_xml("left_hip_joint", "left_leg", 0.70),
            _revolute_joint_xml("right_hip_joint", "right_leg", 0.70),
            _revolute_joint_xml("left_shoulder_joint", "left_arm", 0.70),
            _revolute_joint_xml("right_shoulder_joint", "right_arm", 0.70),
        ]
    )
    loop_str = "true" if spec.loop else "false"
    actor_xml = render_human_actor_xml(
        f"{spec.name}_actor",
        (x0, y0, 0.0, yaw0),
        speed_mps=spec.speed_mps,
        waypoints=spec.waypoints,
        loop=spec.loop,
    )
    return f"""    <model name="{spec.name}">
      <static>false</static>
      <self_collide>false</self_collide>
      <pose>{x0:.3f} {y0:.3f} 0.000 0 0 {yaw0:.4f}</pose>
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
        <speed_mps>{spec.speed_mps:.2f}</speed_mps>
        <stride_length_m>{STRIDE_LENGTH_M:.2f}</stride_length_m>
        <max_leg_swing_rad>{MAX_LEG_SWING_RAD:.2f}</max_leg_swing_rad>
        <max_arm_swing_rad>{MAX_ARM_SWING_RAD:.2f}</max_arm_swing_rad>
        <z_m>0.00</z_m>
        <loop>{loop_str}</loop>
        <waypoints>
{wp_lines}
        </waypoints>
      </plugin>
    </model>

{actor_xml}"""


def _render_gui_xml(camera_pose: str) -> str:
    return f"""    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.55 0.55 0.55</ambient_light>
        <background_color>0.84 0.87 0.90</background_color>
        <camera_pose>{camera_pose}</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="WorldControl" name="World control">
        <play_pause>true</play_pause>
        <step>true</step>
      </plugin>
      <plugin filename="WorldStats" name="World stats"/>
      <plugin filename="VisualizeLidar" name="Visualize Lidar">
        <gz-gui><property type="string" key="state">docked</property></gz-gui>
      </plugin>
      <plugin filename="Screenshot" name="Screenshot">
        <gz-gui>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">floating</property>
        </gz-gui>
      </plugin>
    </gui>"""


def _rack_row_blocks(name: str, cx: float, cy: float) -> list[str]:
    steel_blue = "0.14 0.30 0.56 1"
    beam_orange = "0.88 0.38 0.08 1"
    wood_pallet = "0.66 0.50 0.30 1"
    box_tan = "0.74 0.60 0.40 1"
    box_dark = "0.62 0.48 0.32 1"
    blocks: list[str] = []
    # 4 upright frames along X (3 bays of 2.5 m).
    for idx, dx in enumerate((-3.75, -1.25, 1.25, 3.75)):
        for side, dy in (("s", -0.55), ("n", 0.55)):
            blocks.append(
                _box_link_xml(
                    f"{name}_post_{idx}_{side}",
                    cx + dx, cy + dy, 0.5 * _RACK_HEIGHT_Z_M,
                    0.10, 0.10, _RACK_HEIGHT_Z_M, steel_blue,
                )
            )
    # 3 shelf deck levels.
    for lvl, sz in enumerate((0.12, 1.28, 2.42), start=1):
        blocks.append(
            _box_link_xml(
                f"{name}_shelf_{lvl}",
                cx, cy, sz, _RACK_LEN_X_M, _RACK_DEPTH_Y_M, 0.08, beam_orange,
            )
        )
    # Pallets and stacked cargo cartons on each bay (lower + mid levels).
    for bay, dx in enumerate((-2.50, 0.00, 2.50)):
        blocks.append(_box_link_xml(f"{name}_pallet_b{bay}", cx + dx, cy, 0.24, 1.20, 1.00, 0.14, wood_pallet))
        blocks.append(_box_link_xml(f"{name}_cargo_lo_b{bay}", cx + dx - 0.12, cy, 0.66, 0.92, 0.86, 0.70, box_tan))
        blocks.append(_box_link_xml(f"{name}_cargo_hi_b{bay}", cx + dx + 0.10, cy, 1.72, 1.05, 0.88, 0.78, box_dark))
    return blocks


def render_dynamic_logistics_warehouse_sdf() -> str:
    """Render self-contained primitive-only worlds/warehouse/dynamic_logistics_warehouse.sdf."""
    wall_rgba = "0.78 0.80 0.83 1"
    desk_rgba = "0.42 0.46 0.52 1"
    bin_rgba = "0.18 0.42 0.72 1"
    wood_rgba = "0.66 0.50 0.30 1"
    box_rgba = "0.74 0.60 0.40 1"
    jack_rgba = "0.92 0.68 0.08 1"
    pillar_rgba = "0.86 0.68 0.10 1"

    static_blocks: list[str] = [
        _box_link_xml("south_wall", 0.0, -(HALL_HALF_Y_M + 0.5 * WALL_THICK_M), 0.5 * WALL_HEIGHT_M, 2.0 * HALL_HALF_X_M + 2.0 * WALL_THICK_M, WALL_THICK_M, WALL_HEIGHT_M, wall_rgba),
        _box_link_xml("north_wall", 0.0, +(HALL_HALF_Y_M + 0.5 * WALL_THICK_M), 0.5 * WALL_HEIGHT_M, 2.0 * HALL_HALF_X_M + 2.0 * WALL_THICK_M, WALL_THICK_M, WALL_HEIGHT_M, wall_rgba),
        _box_link_xml("west_wall", -(HALL_HALF_X_M + 0.5 * WALL_THICK_M), 0.0, 0.5 * WALL_HEIGHT_M, WALL_THICK_M, 2.0 * HALL_HALF_Y_M, WALL_HEIGHT_M, wall_rgba),
        _box_link_xml("east_wall", +(HALL_HALF_X_M + 0.5 * WALL_THICK_M), 0.0, 0.5 * WALL_HEIGHT_M, WALL_THICK_M, 2.0 * HALL_HALF_Y_M, WALL_HEIGHT_M, wall_rgba),
    ]
    for name, cx, cy in _RACK_BANKS:
        static_blocks.extend(_rack_row_blocks(name, cx, cy))
    for idx, py in enumerate(_PACKING_DESKS_Y, start=1):
        static_blocks.append(_box_link_xml(f"packing_desk_{idx}", 15.7, py, 0.45, 1.40, 2.00, 0.90, desk_rgba))
    for idx, py in enumerate(_EAST_BINS_Y, start=1):
        static_blocks.append(_box_link_xml(f"east_bin_{idx}", 15.8, py, 0.40, 0.80, 0.80, 0.80, bin_rgba))
    for idx, py in enumerate(_WEST_PALLETS_Y, start=1):
        static_blocks.append(_box_link_xml(f"west_pallet_{idx}", -15.7, py, 0.08, 1.20, 1.20, 0.16, wood_rgba))
        static_blocks.append(_box_link_xml(f"west_stack_{idx}", -15.7, py, 0.56, 0.96, 0.96, 0.80, box_rgba))
    for idx, py in enumerate(_WEST_BINS_Y, start=1):
        static_blocks.append(_box_link_xml(f"west_bin_{idx}", -15.8, py, 0.40, 0.80, 0.80, 0.80, bin_rgba))
    for idx, (px, py) in enumerate(_PALLET_JACKS_XY, start=1):
        static_blocks.append(_box_link_xml(f"pallet_jack_{idx}_forks", px, py, 0.08, 1.15, 0.56, 0.14, jack_rgba))
        static_blocks.append(_box_link_xml(f"pallet_jack_{idx}_mast", px + (0.45 if px < 0 else -0.45), py, 0.55, 0.24, 0.48, 1.05, jack_rgba))
    for idx, (px, py) in enumerate(_CORNER_PILLARS_XY, start=1):
        static_blocks.append(_box_link_xml(f"corner_pillar_{idx}", px, py, 0.5 * WALL_HEIGHT_M, 0.36, 0.36, WALL_HEIGHT_M, pillar_rgba))

    lights_xml = "\n".join(
        f"""    <light type="point" name="overhead_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.1f} {ly:.1f} 3.72 0 0 0</pose>
      <diffuse>0.75 0.75 0.74 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <attenuation><range>22</range><constant>0.4</constant><linear>0.03</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        for idx, (lx, ly) in enumerate(((-8.0, -6.0), (8.0, -6.0), (-8.0, 6.0), (8.0, 6.0)), start=1)
    )
    ceiling_xml = render_warehouse_ceiling_xml(
        -HALL_HALF_X_M, HALL_HALF_X_M, -HALL_HALF_Y_M, HALL_HALF_Y_M, CEILING_Z_M
    )
    ceiling_blobs = generate_sparse_ceiling_blobs(
        -HALL_HALF_X_M,
        HALL_HALF_X_M,
        -HALL_HALF_Y_M,
        HALL_HALF_Y_M,
        CEILING_Z_M,
        seed=CEILING_BLOBS_SEED,
        min_dist_m=CEILING_BLOB_MIN_DIST_M,
        margin_m=CEILING_BLOB_MARGIN_M,
    )
    ceiling_blobs_xml = render_ceiling_blobs_xml(ceiling_blobs)
    workers_xml = "\n\n".join(render_walking_worker_xml(w) for w in DYNAMIC_WAREHOUSE_WORKERS)
    static_xml = "\n".join(static_blocks)

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/generate_dynamic_warehouse.py; edit the generator, not this file. -->
<sdf version="1.9">
  <world name="dynamic_logistics_warehouse">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

{_render_gui_xml("-18.0 -14.0 11.5 0 0.55 0.65")}

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 18 0 0 0</pose>
      <diffuse>0.82 0.82 0.82 1</diffuse>
      <specular>0.18 0.18 0.18 1</specular>
      <direction>-0.2 0.15 -0.95</direction>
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
          <material><ambient>0.68 0.70 0.72 1</ambient><diffuse>0.68 0.70 0.72 1</diffuse></material>
        </visual>
      </link>
    </model>

    <model name="warehouse_structure">
      <static>true</static>
      <link name="structure">
{static_xml}
      </link>
    </model>

{ceiling_xml}

{ceiling_blobs_xml}

{workers_xml}
  </world>
</sdf>
"""


def _jetty_include_xml(uri: str, name: str, pose: str, *, static: bool = True) -> str:
    static_line = "      <static>true</static>\n" if static else ""
    scoped_uri = uri if "/" in uri else f"jetty_demo_dart/{uri}"
    return (
        f"    <include>\n"
        f"      <uri>{scoped_uri}</uri>\n"
        f"      <name>{name}</name>\n"
        f"      <pose>{pose}</pose>\n"
        f"{static_line}"
        f"    </include>"
    )


def render_jetty_warehouse_dynamic_sdf() -> str:
    """Render worlds/warehouse/jetty_warehouse_dynamic.sdf combining jetty_demo models + dynamic workers."""
    includes: list[str] = [
        _jetty_include_xml("Distribution_Warehouse", "Distribution_Warehouse", "0 0 0 0 0 0"),
    ]
    rack_ys = (-7.7840, -12.6391, -14.2059, -18.8788, -20.4456, -25.2694)
    for row_idx, ry in enumerate(rack_ys):
        includes.append(_jetty_include_xml("Pallet_Rack", f"Pallet_Rack_{row_idx}", f"-7.0000 {ry:.4f} 0 0 0 0"))
        for col_idx in range(10):
            rx = -4.4823 + col_idx * 2.5140
            includes.append(
                _jetty_include_xml(
                    "Pallet_Rack_Section",
                    f"Pallet_Rack_Section_{row_idx}_{col_idx}",
                    f"{rx:.4f} {ry:.4f} 0 0 0 0",
                )
            )

    shelf_xs = (-7.2612, -4.2612, -3.7612, -0.7612, -0.2612, 2.7388, 3.2388, 6.2388, 6.7388, 9.7388, 10.2388, 13.2388, 13.7388, 16.7388)
    for sx_idx, sx in enumerate(shelf_xs):
        for sy_idx in range(7):
            sy = -0.0508 + sy_idx * 1.0
            includes.append(
                _jetty_include_xml(
                    "Picking_Shelves",
                    f"Picking_Shelves_{sx_idx}_{sy_idx}",
                    f"{sx:.4f} {sy:.4f} 0 0 0 1.5708",
                )
            )

    for k in range(5):
        xa = -4.066 + 5.0 * k
        xb = -0.091 + 5.0 * k
        includes.append(_jetty_include_xml("Packing_Station", f"Packing_Station_a_{k}", f"{xa:.3f} 13.084 0 0 0 0"))
        includes.append(_jetty_include_xml("Packing_Station", f"Packing_Station_b_{k}", f"{xb:.3f} 13.084 0 0 0 -3.1416"))

    equipment: tuple[tuple[str, str, str], ...] = (
        ("Forklift", "Forklift_0", "0.040 -10.052 0 0 0 -1.831"),
        ("Pallet_Jack", "Pallet_Jack_0", "16.900 -10.057 0 0 0 1.831"),
        ("Pallet_Jack", "Pallet_Jack_1", "5.551 -16.599 0 0 0 -0.452"),
        ("Pallet_Jack", "Pallet_Jack_2", "-1.199 21.556 0 0 0 0.974"),
        ("Pallet_Jack", "Pallet_Jack_3", "0.443 17.925 0 0 0 1.644"),
        ("Hand_Cart", "Hand_Cart_0", "21.720 13.220 0 0 0 0"),
        ("Hand_Cart", "Hand_Cart_1", "-10.280 -0.820 0 0 0 0"),
        ("Pallet_Standard", "Pallet_Standard_0", "16.350 18.820 0 0 0 0"),
        ("Pallet_Standard", "Pallet_Standard_1", "1.160 17.980 0 0 0 0"),
        ("Pallet_Standard", "Pallet_Standard_2", "-21.290 -12.450 0 0 0 0"),
        ("55gal_Drum", "Drum_0", "24.200 -2.400 0 0 0 0"),
        ("55gal_Drum", "Drum_1", "24.200 -3.200 0 0 0 0"),
    )
    for uri, name, pose in equipment:
        includes.append(_jetty_include_xml(uri, name, pose))

    includes_xml = "\n".join(includes)
    jetty_blobs = generate_sparse_ceiling_blobs(
        -30.48,
        30.48,
        -30.48,
        30.48,
        JETTY_CEILING_BLOB_Z_M,
        seed=JETTY_CEILING_BLOBS_SEED,
        min_dist_m=JETTY_CEILING_BLOB_MIN_DIST_M,
        margin_m=JETTY_CEILING_BLOB_MARGIN_M,
        exclude_boxes=JETTY_MEZZANINE_EXCLUDE_BOXES,
    )
    jetty_blobs_xml = render_ceiling_blobs_xml(jetty_blobs)
    workers_xml = "\n\n".join(render_walking_worker_xml(w) for w in JETTY_WAREHOUSE_WORKERS)

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/generate_dynamic_warehouse.py; edit the generator, not this file. -->
<!-- Requires /opt/gazebo_sim/models/jetty_demo_dart in GZ_SIM_RESOURCE_PATH (baked in Dockerfile). -->
<sdf version="1.9">
  <world name="jetty_warehouse_dynamic">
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
      <ambient>0.45 0.45 0.45 1</ambient>
      <grid>false</grid>
    </scene>

{_render_gui_xml("-14.0 -14.0 10.0 0 0.45 0.65")}

    <light type="directional" name="warehouse_sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 18 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.20 0.20 0.20 1</specular>
      <direction>-0.15 0.1 -0.95</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>

{includes_xml}

{jetty_blobs_xml}

{workers_xml}
  </world>
</sdf>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_worlds = Path(__file__).resolve().parents[2] / "worlds" / "warehouse"
    parser.add_argument("--out-dynamic", type=Path, default=default_worlds / "dynamic_logistics_warehouse.sdf")
    parser.add_argument("--out-jetty", type=Path, default=default_worlds / "jetty_warehouse_dynamic.sdf")
    args = parser.parse_args()

    issues = check_dynamic_warehouse_clearances()
    if issues:
        raise SystemExit("CLEARANCE REFUSAL:\n  " + "\n  ".join(issues))

    args.out_dynamic.parent.mkdir(parents=True, exist_ok=True)
    args.out_jetty.parent.mkdir(parents=True, exist_ok=True)
    args.out_dynamic.write_text(render_dynamic_logistics_warehouse_sdf(), encoding="utf-8")
    args.out_jetty.write_text(render_jetty_warehouse_dynamic_sdf(), encoding="utf-8")
    print(f"Wrote {args.out_dynamic} and {args.out_jetty}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
