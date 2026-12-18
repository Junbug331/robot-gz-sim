#!/usr/bin/env python3
"""Deterministic generator for worlds/basic/cluttered_indoor_room.sdf and metadata.

Builds a tight, cluttered 7.0 m x 10.0 m indoor lab/office room (plus a 2.5 m x 3.4 m East
doorway alcove) modeled after real Smart-Cart indoor mapping sessions:
  - Two central workbench / rack islands creating a multi-loop figure-8 corridor network
    with >= 1.50 m clear aisles and a 1.70 m spawn/spin bay at (0, 0).
  - Dense wall-hugging shelves, cabinets, stepped alcoves, thin table/chair legs (3-6 cm),
    cylindrical bins/stools, and angled cardboard boxes at both 2D LiDAR height (z=0.135 m)
    and depth-camera height (z=0.10..1.80 m).
  - Pure SDF primitives (box, cylinder) only so SweptLidarPlugin, OGRE2 gpu_lidar,
    DepthCameraPlugin, and generate_world_map.py stay 100% consistent at >= 0.99 RTF.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence


@dataclass(frozen=True)
class BoxObstacle:
    name: str
    world_x_m: float
    world_y_m: float
    world_z_m: float
    size_x_m: float
    size_y_m: float
    size_z_m: float
    world_yaw_rad: float = 0.0
    rgba: tuple[float, float, float, float] = (0.68, 0.56, 0.42, 1.0)
    collides: bool = True


@dataclass(frozen=True)
class CylinderObstacle:
    name: str
    world_x_m: float
    world_y_m: float
    world_z_m: float
    radius_m: float
    length_m: float
    rgba: tuple[float, float, float, float] = (0.38, 0.42, 0.48, 1.0)
    collides: bool = True


WALL_RGBA = (0.83, 0.83, 0.80, 1.0)
WALL_ALT_RGBA = (0.78, 0.80, 0.84, 1.0)
CABINET_RGBA = (0.55, 0.58, 0.62, 1.0)
WOOD_RGBA = (0.72, 0.56, 0.38, 1.0)
DARK_STEEL_RGBA = (0.28, 0.30, 0.34, 1.0)
BOX_RGBA = (0.76, 0.62, 0.44, 1.0)
BOX_ALT_RGBA = (0.66, 0.52, 0.36, 1.0)
TOTE_RGBA = (0.26, 0.44, 0.68, 1.0)
BIN_RGBA = (0.32, 0.36, 0.40, 1.0)


def _table_with_legs(
    prefix: str,
    world_cx_m: float,
    world_cy_m: float,
    width_x_m: float,
    depth_y_m: float,
    height_m: float = 0.75,
    leg_size_m: float = 0.055,
    inset_m: float = 0.06,
    world_yaw_rad: float = 0.0,
) -> list[BoxObstacle]:
    """Build a tabletop + 4 floor-reaching square legs (legs visible at 2D LiDAR height)."""
    out: list[BoxObstacle] = []
    top_thick = 0.04
    out.append(
        BoxObstacle(
            f"{prefix}_top",
            world_cx_m,
            world_cy_m,
            height_m - 0.5 * top_thick,
            width_x_m,
            depth_y_m,
            top_thick,
            world_yaw_rad,
            WOOD_RGBA,
        )
    )
    leg_h = height_m - top_thick
    hx = 0.5 * width_x_m - inset_m
    hy = 0.5 * depth_y_m - inset_m
    c = math.cos(world_yaw_rad)
    s = math.sin(world_yaw_rad)
    for tag, lx, ly in (("fl", hx, hy), ("fr", hx, -hy), ("rl", -hx, hy), ("rr", -hx, -hy)):
        wx = world_cx_m + c * lx - s * ly
        wy = world_cy_m + s * lx + c * ly
        out.append(
            BoxObstacle(
                f"{prefix}_leg_{tag}",
                wx,
                wy,
                0.5 * leg_h,
                leg_size_m,
                leg_size_m,
                leg_h,
                world_yaw_rad,
                DARK_STEEL_RGBA,
            )
        )
    return out


def build_room_geometry() -> tuple[list[BoxObstacle], list[CylinderObstacle]]:
    """Return all static box and cylinder obstacles in the cluttered indoor room."""
    boxes: list[BoxObstacle] = []
    cyls: list[CylinderObstacle] = []

    # --- 1. Outer room walls (inner clear envelope: x in [-3.50, +3.50], y in [-5.00, +5.00]) ---
    # East wall leaves a 1.80 m open doorway at y in [-4.40, -2.60] into the East alcove.
    boxes.extend(
        [
            BoxObstacle("wall_west", -3.60, 0.00, 1.25, 0.20, 10.40, 2.50, 0.0, WALL_RGBA),
            BoxObstacle("wall_north", 0.00, 5.10, 1.25, 7.40, 0.20, 2.50, 0.0, WALL_ALT_RGBA),
            BoxObstacle("wall_south", 0.00, -5.10, 1.25, 7.40, 0.20, 2.50, 0.0, WALL_ALT_RGBA),
            BoxObstacle("wall_east_upper", 3.60, 1.30, 1.25, 0.20, 7.80, 2.50, 0.0, WALL_RGBA),
            BoxObstacle("wall_east_lower_stub", 3.60, -4.80, 1.25, 0.20, 0.80, 2.50, 0.0, WALL_RGBA),
            # East side alcove (x in [3.50, 6.00], y in [-4.80, -1.40])
            BoxObstacle("alcove_wall_north", 4.85, -1.30, 1.25, 2.70, 0.20, 2.50, 0.0, WALL_ALT_RGBA),
            BoxObstacle("alcove_wall_south", 4.85, -4.90, 1.25, 2.70, 0.20, 2.50, 0.0, WALL_ALT_RGBA),
            BoxObstacle("alcove_wall_east", 6.10, -3.10, 1.25, 0.20, 3.80, 2.50, 0.0, WALL_RGBA),
            BoxObstacle("alcove_baffle", 4.95, -2.25, 0.90, 0.14, 1.30, 1.80, 0.0, CABINET_RGBA),
            BoxObstacle("alcove_shelf", 5.68, -4.15, 0.70, 0.56, 1.15, 1.40, 0.0, CABINET_RGBA),
        ]
    )
    cyls.append(CylinderObstacle("alcove_bin", 4.35, -1.85, 0.30, 0.17, 0.60, BIN_RGBA))

    # --- 2. North Central Workbench Island (strictly inside x in [-0.70, +0.70], y in [+0.95, +2.55]) ---
    boxes.extend(_table_with_legs("island_n_bench", -0.05, 1.75, 1.25, 1.45, height_m=0.76))
    boxes.extend(
        [
            BoxObstacle("island_n_crate_a", -0.32, 1.35, 0.22, 0.42, 0.34, 0.44, 0.04, BOX_RGBA),
            BoxObstacle("island_n_crate_b", 0.22, 1.42, 0.19, 0.40, 0.36, 0.38, 0.24, TOTE_RGBA),
            BoxObstacle("island_n_rack_box", 0.08, 2.18, 0.30, 0.56, 0.44, 0.60, -0.08, CABINET_RGBA),
            BoxObstacle("island_n_side_carton", -0.44, 2.15, 0.18, 0.32, 0.36, 0.36, 0.31, BOX_ALT_RGBA),
        ]
    )
    cyls.extend(
        [
            CylinderObstacle("island_n_stool_post", 0.50, 1.92, 0.26, 0.045, 0.52, DARK_STEEL_RGBA),
            CylinderObstacle("island_n_stool_base", 0.50, 1.92, 0.07, 0.17, 0.14, DARK_STEEL_RGBA),
        ]
    )

    # --- 3. South Central Lab Rack Island (strictly inside x in [-0.70, +0.70], y in [-2.55, -0.95]) ---
    boxes.extend(_table_with_legs("island_s_rack", 0.04, -1.75, 1.24, 1.46, height_m=0.82))
    boxes.extend(
        [
            BoxObstacle("island_s_cabinet_l1", -0.26, -1.32, 0.36, 0.62, 0.48, 0.72, 0.0, CABINET_RGBA),
            BoxObstacle("island_s_cabinet_l2", 0.30, -1.48, 0.26, 0.42, 0.46, 0.52, 0.0, CABINET_RGBA),
            BoxObstacle("island_s_box_angled", -0.20, -2.14, 0.20, 0.44, 0.36, 0.40, 0.38, BOX_RGBA),
            BoxObstacle("island_s_tote", 0.34, -2.18, 0.17, 0.34, 0.40, 0.34, -0.15, TOTE_RGBA),
        ]
    )
    cyls.append(CylinderObstacle("island_s_drum", -0.50, -1.80, 0.28, 0.16, 0.56, BIN_RGBA))

    # --- 4. West Wall Clutter Strip (strictly x <= -2.40) ---
    boxes.extend(
        [
            BoxObstacle("west_shelf_nw", -3.12, 3.85, 0.85, 0.72, 1.65, 1.70, 0.0, CABINET_RGBA),
            BoxObstacle("west_box_nw_ang", -2.65, 2.75, 0.22, 0.42, 0.44, 0.44, 0.28, BOX_RGBA),
            BoxObstacle("west_cabinet_mid", -3.02, 1.55, 0.65, 0.92, 1.40, 1.30, 0.0, CABINET_RGBA),
            BoxObstacle("west_recess_crate", -3.18, 0.28, 0.20, 0.56, 0.68, 0.40, -0.10, BOX_ALT_RGBA),
            BoxObstacle("west_protrude_tote", -2.68, -0.45, 0.18, 0.46, 0.52, 0.36, 0.16, TOTE_RGBA),
            BoxObstacle("west_shelf_sw", -3.08, -2.15, 0.80, 0.80, 1.75, 1.60, 0.0, CABINET_RGBA),
            BoxObstacle("west_box_sw_a", -2.66, -3.35, 0.21, 0.40, 0.46, 0.42, -0.22, BOX_RGBA),
            BoxObstacle("west_corner_cab", -3.10, -4.35, 0.60, 0.76, 1.15, 1.20, 0.0, CABINET_RGBA),
        ]
    )
    boxes.extend(_table_with_legs("west_desk", -2.96, -0.95, 0.88, 1.05, height_m=0.74))
    cyls.extend(
        [
            CylinderObstacle("west_cooler", -2.72, 0.62, 0.48, 0.19, 0.96, WALL_ALT_RGBA),
            CylinderObstacle("west_stand_leg_1", -2.54, 2.15, 0.45, 0.035, 0.90, DARK_STEEL_RGBA),
            CylinderObstacle("west_stand_leg_2", -2.54, -1.62, 0.45, 0.035, 0.90, DARK_STEEL_RGBA),
        ]
    )

    # --- 5. East Wall Clutter Strip (strictly x >= +2.40, y >= -2.40 so doorway stays open) ---
    boxes.extend(
        [
            BoxObstacle("east_server_rack", 3.06, 3.85, 0.95, 0.84, 1.55, 1.90, 0.0, DARK_STEEL_RGBA),
            BoxObstacle("east_step_cabinet", 3.16, 2.35, 0.55, 0.64, 1.10, 1.10, 0.0, CABINET_RGBA),
            BoxObstacle("east_box_mid_ang", 2.66, 1.48, 0.20, 0.42, 0.38, 0.40, -0.32, BOX_RGBA),
            BoxObstacle("east_tote_stack", 3.12, 0.45, 0.32, 0.70, 0.92, 0.64, 0.05, TOTE_RGBA),
            BoxObstacle("east_low_case", 2.72, -1.85, 0.19, 0.48, 0.56, 0.38, 0.18, BOX_ALT_RGBA),
            BoxObstacle("east_door_jamb_box", 3.18, -2.28, 0.25, 0.56, 0.40, 0.50, 0.0, CABINET_RGBA),
        ]
    )
    boxes.extend(_table_with_legs("east_bench", 2.98, -0.78, 0.88, 1.32, height_m=0.76))
    cyls.extend(
        [
            CylinderObstacle("east_bin_ne", 2.66, 2.92, 0.26, 0.16, 0.52, BIN_RGBA),
            CylinderObstacle("east_pillar_mid", 2.62, 0.15, 0.60, 0.11, 1.20, DARK_STEEL_RGBA),
        ]
    )

    # --- 6. North Wall Clutter Strip (strictly y >= +4.20) ---
    boxes.extend(
        [
            BoxObstacle("north_file_cab_w", -1.85, 4.66, 0.68, 1.25, 0.64, 1.36, 0.0, CABINET_RGBA),
            BoxObstacle("north_crate_center", -0.55, 4.54, 0.22, 0.56, 0.48, 0.44, 0.21, BOX_RGBA),
            BoxObstacle("north_bench_cab", 0.72, 4.68, 0.55, 1.35, 0.60, 1.10, 0.0, WOOD_RGBA),
            BoxObstacle("north_tote_e", 1.95, 4.56, 0.19, 0.54, 0.46, 0.38, -0.14, TOTE_RGBA),
        ]
    )
    cyls.extend(
        [
            CylinderObstacle("north_tripod_a", -1.10, 4.35, 0.50, 0.035, 1.00, DARK_STEEL_RGBA),
            CylinderObstacle("north_tripod_b", 1.52, 4.34, 0.50, 0.035, 1.00, DARK_STEEL_RGBA),
        ]
    )

    # --- 7. South Wall Clutter Strip (strictly y <= -4.20) ---
    boxes.extend(
        [
            BoxObstacle("south_case_w", -1.80, -4.60, 0.24, 1.10, 0.68, 0.48, 0.0, BOX_ALT_RGBA),
            BoxObstacle("south_rack_mid", -0.35, -4.64, 0.70, 1.15, 0.68, 1.40, 0.0, CABINET_RGBA),
            BoxObstacle("south_angled_box", 0.78, -4.52, 0.20, 0.48, 0.42, 0.40, -0.27, BOX_RGBA),
            BoxObstacle("south_cabinet_e", 2.05, -4.66, 0.60, 1.10, 0.62, 1.20, 0.0, CABINET_RGBA),
        ]
    )
    cyls.append(CylinderObstacle("south_bin", 1.28, -4.46, 0.26, 0.15, 0.52, BIN_RGBA))

    return boxes, cyls


def build_multipass_route() -> dict:
    """Return verified collision-free multi-pass figure-8 + outer-loop + spin-bay waypoints."""
    # All points stay on the 5 guaranteed-clear corridors (x=+-1.55, y=+-3.40, y=0.00).
    waypoints = [
        {"name": "spawn_center_bay", "world_x_m": 0.00, "world_y_m": 0.00, "spin_deg": 360.0},
        {"name": "east_mid_1", "world_x_m": 1.55, "world_y_m": 0.00, "spin_deg": 0.0},
        {"name": "ne_corner_1", "world_x_m": 1.55, "world_y_m": 3.40, "spin_deg": 0.0},
        {"name": "nw_corner_1", "world_x_m": -1.55, "world_y_m": 3.40, "spin_deg": 0.0},
        {"name": "west_mid_1", "world_x_m": -1.55, "world_y_m": 0.00, "spin_deg": 0.0},
        {"name": "center_cross_1", "world_x_m": 0.00, "world_y_m": 0.00, "spin_deg": -360.0},
        {"name": "east_mid_2", "world_x_m": 1.55, "world_y_m": 0.00, "spin_deg": 0.0},
        {"name": "se_doorway_bay", "world_x_m": 1.55, "world_y_m": -3.40, "spin_deg": 0.0},
        {"name": "sw_corner_1", "world_x_m": -1.55, "world_y_m": -3.40, "spin_deg": 0.0},
        {"name": "west_mid_2", "world_x_m": -1.55, "world_y_m": 0.00, "spin_deg": 0.0},
        {"name": "nw_corner_2", "world_x_m": -1.55, "world_y_m": 3.40, "spin_deg": 0.0},
        {"name": "ne_corner_2", "world_x_m": 1.55, "world_y_m": 3.40, "spin_deg": 0.0},
        {"name": "se_doorway_bay_2", "world_x_m": 1.55, "world_y_m": -3.40, "spin_deg": 0.0},
        {"name": "sw_corner_2", "world_x_m": -1.55, "world_y_m": -3.40, "spin_deg": 0.0},
        {"name": "west_mid_3", "world_x_m": -1.55, "world_y_m": 0.00, "spin_deg": 0.0},
        {"name": "return_center_bay", "world_x_m": 0.00, "world_y_m": 0.00, "spin_deg": 360.0},
    ]
    return {
        "world_name": "cluttered_indoor_room",
        "world_rel_path": "worlds/basic/cluttered_indoor_room.sdf",
        "room_inner_bounds_m": {"x_min": -3.50, "x_max": 3.50, "y_min": -5.00, "y_max": 5.00},
        "alcove_bounds_m": {"x_min": 3.50, "x_max": 6.00, "y_min": -4.80, "y_max": -1.40},
        "spawn_pose_world": {"world_x_m": 0.0, "world_y_m": 0.0, "world_yaw_rad": 0.0},
        "min_corridor_half_width_m": 0.72,
        "multipass_route": waypoints,
    }


def _fmt_rgba(rgba: tuple[float, float, float, float]) -> str:
    return f"{rgba[0]:.2f} {rgba[1]:.2f} {rgba[2]:.2f} {rgba[3]:.2f}"


def _render_box_model(obs: BoxObstacle) -> str:
    amb = _fmt_rgba(obs.rgba)
    col_xml = ""
    if obs.collides:
        col_xml = (
            f'        <collision name="col"><geometry><box>'
            f"<size>{obs.size_x_m:.3f} {obs.size_y_m:.3f} {obs.size_z_m:.3f}</size>"
            f"</box></geometry></collision>\n"
        )
    return (
        f'    <model name="{obs.name}">\n'
        f"      <static>true</static>\n"
        f"      <pose>{obs.world_x_m:.3f} {obs.world_y_m:.3f} {obs.world_z_m:.3f} 0 0 {obs.world_yaw_rad:.4f}</pose>\n"
        f'      <link name="link">\n'
        f"{col_xml}"
        f'        <visual name="vis"><geometry><box>'
        f"<size>{obs.size_x_m:.3f} {obs.size_y_m:.3f} {obs.size_z_m:.3f}</size></box></geometry>\n"
        f"          <material><ambient>{amb}</ambient><diffuse>{amb}</diffuse></material></visual>\n"
        f"      </link>\n"
        f"    </model>\n"
    )


def _render_cyl_model(obs: CylinderObstacle) -> str:
    amb = _fmt_rgba(obs.rgba)
    col_xml = ""
    if obs.collides:
        col_xml = (
            f'        <collision name="col"><geometry><cylinder>'
            f"<radius>{obs.radius_m:.3f}</radius><length>{obs.length_m:.3f}</length>"
            f"</cylinder></geometry></collision>\n"
        )
    return (
        f'    <model name="{obs.name}">\n'
        f"      <static>true</static>\n"
        f"      <pose>{obs.world_x_m:.3f} {obs.world_y_m:.3f} {obs.world_z_m:.3f} 0 0 0</pose>\n"
        f'      <link name="link">\n'
        f"{col_xml}"
        f'        <visual name="vis"><geometry><cylinder>'
        f"<radius>{obs.radius_m:.3f}</radius><length>{obs.length_m:.3f}</length></cylinder></geometry>\n"
        f"          <material><ambient>{amb}</ambient><diffuse>{amb}</diffuse></material></visual>\n"
        f"      </link>\n"
        f"    </model>\n"
    )


def render_cluttered_indoor_room_sdf() -> str:
    """Render deterministic SDF v1.9 XML for worlds/basic/cluttered_indoor_room.sdf."""
    boxes, cyls = build_room_geometry()
    header = """<?xml version="1.0"?>
<!-- Generated by scripts/generators/cluttered_indoor_room_gen.py. Do not edit by hand. -->
<sdf version="1.9">
  <world name="cluttered_indoor_room">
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
        <ambient_light>0.58 0.58 0.58</ambient_light>
        <background_color>0.85 0.88 0.92</background_color>
        <camera_pose>-5.8 -6.5 8.8 0 0.85 0.72</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"/>
      <plugin filename="InteractiveViewControl" name="Interactive view control"/>
      <plugin filename="CameraTracking" name="Camera Tracking">
        <gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui>
      </plugin>
      <plugin filename="WorldControl" name="World control">
        <play_pause>true</play_pause>
        <step>true</step>
      </plugin>
      <plugin filename="WorldStats" name="World stats"/>
      <plugin filename="MarkerManager" name="Marker manager">
        <gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui>
      </plugin>
      <plugin filename="VisualizeLidar" name="Visualize Lidar">
        <gz-gui><property type="string" key="state">docked</property></gz-gui>
      </plugin>
      <plugin filename="Screenshot" name="Screenshot">
        <gz-gui><property type="bool" key="showTitleBar">false</property><property type="string" key="state">floating</property></gz-gui>
      </plugin>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.88 0.88 0.88 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.25 0.20 -0.92</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.74 0.76 0.78 1</ambient><diffuse>0.74 0.76 0.78 1</diffuse></material>
        </visual>
      </link>
    </model>

"""
    body_parts = [_render_box_model(b) for b in boxes] + [_render_cyl_model(c) for c in cyls]
    return header + "".join(body_parts) + "  </world>\n</sdf>\n"


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "basic"
    ap.add_argument("--out-dir", type=Path, default=default_out)
    ap.add_argument("--check", action="store_true", help="Fail if checked-in files drift from generator.")
    args = ap.parse_args(argv)

    sdf_path = args.out_dir / "cluttered_indoor_room.sdf"
    meta_path = args.out_dir / "cluttered_indoor_room_meta.json"
    sdf_text = render_cluttered_indoor_room_sdf()
    meta_text = json.dumps(build_multipass_route(), indent=2) + "\n"

    if args.check:
        if not sdf_path.is_file() or sdf_path.read_text(encoding="utf-8") != sdf_text:
            raise SystemExit(f"DRIFT: {sdf_path} does not match generator")
        if not meta_path.is_file() or meta_path.read_text(encoding="utf-8") != meta_text:
            raise SystemExit(f"DRIFT: {meta_path} does not match generator")
        print(f"OK: {sdf_path.name} and {meta_path.name} match generator.")
        return 0

    args.out_dir.mkdir(parents=True, exist_ok=True)
    sdf_path.write_text(sdf_text, encoding="utf-8")
    meta_path.write_text(meta_text, encoding="utf-8")
    boxes, cyls = build_room_geometry()
    print(f"WROTE {sdf_path} ({len(boxes)} boxes, {len(cyls)} cylinders) and {meta_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
