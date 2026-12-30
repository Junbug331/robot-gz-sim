#!/usr/bin/env python3
"""Generator for the 2026-12-30 lifter/rolltainer 5-node demo room worlds (SIM_ISSUES_1230.md).

Produces primitive-only Gazebo SDF worlds (pass check_world_primitives.py), matching node
graphs (*_nodes.json), and provenance metadata (*_meta.json) for:
  - straight: user's post-10:18 KST 5-node layout, straight rolltainer at (-4.952, 21.716),
    and north wall placed exactly 2.40 m behind the near-right wheel edge as viewed by lidar_1
    from (-3.86, 21.70, 177 deg) for the TiM571 1.5*P edge-beam gate.
  - tilted16: user's pre-10:18 KST 5-node layout with rolltainer on node 5 (-5.51, 21.81)
    tilted +16 deg (194 deg approach heading, carry_to_node/FACTS.md).
  - Custom placement/tilt via CLI (--rolltainer-xy X Y --rolltainer-tilt-deg DEG).

Zero external dependencies (Python stdlib only).
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

_SCRIPT_DIR = Path(__file__).resolve().parent
_SIM_ROOT = _SCRIPT_DIR.parents[1]
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))
_PARAMS_DIR = _SIM_ROOT / "models" / "lifter_amr"
if str(_PARAMS_DIR) not in sys.path:
    sys.path.insert(0, str(_PARAMS_DIR))

from rig_params import RealRackParams  # noqa: E402
from rolltainer_real_rack_sdf import (  # noqa: E402
    CASTER_SWIVEL_PROFILE_DEFAULT,
    render_real_rack_model_xml,
)

# Measured rolltainer wheel centres (SIM_ISSUES_1230.md): 1.43 x 0.49 m, ~5 cm wheel radius at scan height.
DEMO_1230_RACK = RealRackParams(
    length_nom_m=1.430,
    width_m=0.490,
    wheel_diam_m=0.125,
    wheel_tread_w_m=0.036,
    frame_len_m=1.860,
    frame_wid_m=0.600,
    underside_z_m=0.180,
)

# Measured node sets from SIM_ISSUES_1230.md and carry_to_node/FACTS.md (heading ~178 deg).
NODE_HEADING_RAD = math.radians(178.0)

PRESETS: dict[str, dict] = {
    "straight": {
        "world_name": "rolltainer_demo_1230_straight",
        "description": (
            "User 5-node demo room (since 10:18 KST, SIM_ISSUES_1230.md issues #1 and #3): "
            "straight rolltainer at (-4.952, 21.716), tight 1.06 m dock-to-load gap (4->5), "
            "and north wall placed 2.40 m behind near-right wheel edge from (-3.86, 21.70, 177 deg)."
        ),
        "nodes": [
            {"id": 1, "name": "1", "x": -0.942, "y": 20.543, "theta": NODE_HEADING_RAD, "type": "general", "dock_direction": "none"},
            {"id": 2, "name": "2", "x": -2.559, "y": 20.592, "theta": NODE_HEADING_RAD, "type": "general", "dock_direction": "none"},
            {"id": 3, "name": "3", "x": -3.691, "y": 21.665, "theta": NODE_HEADING_RAD, "type": "general", "dock_direction": "none"},
            {"id": 4, "name": "4", "x": -3.952, "y": 21.674, "theta": NODE_HEADING_RAD, "type": "general", "dock_direction": "none"},
            {"id": 5, "name": "5", "x": -5.010, "y": 21.710, "theta": NODE_HEADING_RAD, "type": "pickup", "dock_direction": "forward", "dock_node_id": 4},
        ],
        "rolltainer_xy": (-4.952, 21.716),
        "rolltainer_tilt_deg": 0.0,
        "spawn_xy": (-0.942, 20.543),
        "spawn_yaw_rad": NODE_HEADING_RAD,
        "edge_gate_robot_pose": {"x": -3.86, "y": 21.70, "yaw_deg": 177.0},
    },
    "tilted16": {
        "world_name": "rolltainer_demo_1230_tilted16",
        "description": (
            "User 5-node demo room (before 10:18 KST, SIM_ISSUES_1230.md issue #4 / carry_to_node/FACTS.md): "
            "rolltainer at node 5 (-5.510, 21.810) tilted +16.0 deg (194 deg approach axis)."
        ),
        "nodes": [
            {"id": 1, "name": "1", "x": -1.541, "y": 21.158, "theta": NODE_HEADING_RAD, "type": "general", "dock_direction": "none"},
            {"id": 2, "name": "2", "x": -2.808, "y": 21.248, "theta": NODE_HEADING_RAD, "type": "general", "dock_direction": "none"},
            {"id": 3, "name": "3", "x": -3.096, "y": 21.693, "theta": NODE_HEADING_RAD, "type": "general", "dock_direction": "none"},
            {"id": 4, "name": "4", "x": -4.248, "y": 21.778, "theta": NODE_HEADING_RAD, "type": "general", "dock_direction": "none"},
            {"id": 5, "name": "5", "x": -5.510, "y": 21.810, "theta": NODE_HEADING_RAD, "type": "pickup", "dock_direction": "forward", "dock_node_id": 4},
        ],
        "rolltainer_xy": (-5.510, 21.810),
        "rolltainer_tilt_deg": 16.0,
        "spawn_xy": (-1.541, 21.158),
        "spawn_yaw_rad": NODE_HEADING_RAD,
        "edge_gate_robot_pose": {"x": -4.248, "y": 21.778, "yaw_deg": 178.0},
    },
}


def compute_north_wall_y_for_edge_gap(
    robot_x: float = -3.86,
    robot_y: float = 21.70,
    robot_yaw_deg: float = 177.0,
    cart_x: float = -4.952,
    cart_y: float = 21.716,
    cart_yaw_rad: float = math.radians(88.0),
    target_gap_m: float = 2.40,
) -> tuple[float, dict[str, float]]:
    """Compute inner face Y of the north wall so lidar_1 -> near-right wheel -> north wall gap == target_gap_m."""
    ryaw = math.radians(robot_yaw_deg)
    # lidar_1_link mount on lifter_amr (rig_params.py: x=+0.589487, y=-0.290578).
    l1x = robot_x + 0.589487 * math.cos(ryaw) - (-0.290578) * math.sin(ryaw)
    l1y = robot_y + 0.589487 * math.sin(ryaw) + (-0.290578) * math.cos(ryaw)
    # Near-right wheel pivot in cart local frame: (+hl, -hw) when cart_yaw ~ +88 deg sits at (+X_near, +Y_north).
    hl = DEMO_1230_RACK.length_nom_m * 0.5
    hw = DEMO_1230_RACK.width_m * 0.5
    wx = cart_x + hl * math.cos(cart_yaw_rad) - (-hw) * math.sin(cart_yaw_rad)
    wy = cart_y + hl * math.sin(cart_yaw_rad) + (-hw) * math.cos(cart_yaw_rad)
    dx = wx - l1x
    dy = wy - l1y
    dist_l1_wheel = math.hypot(dx, dy)
    ux = dx / dist_l1_wheel
    uy = dy / dist_l1_wheel
    # Wall inner face sits at target_gap_m beyond the wheel along unit ray (ux, uy).
    y_wall_inner = wy + target_gap_m * uy
    x_wall_hit = wx + target_gap_m * ux
    return y_wall_inner, {
        "lidar1_world_x": round(l1x, 4),
        "lidar1_world_y": round(l1y, 4),
        "near_wheel_world_x": round(wx, 4),
        "near_wheel_world_y": round(wy, 4),
        "dist_lidar1_to_wheel_m": round(dist_l1_wheel, 4),
        "wall_hit_x": round(x_wall_hit, 4),
        "north_wall_inner_y": round(y_wall_inner, 4),
        "wheel_to_wall_gap_m": round(target_gap_m, 4),
    }


def render_demo_1230_world(
    preset_name: str = "straight",
    rolltainer_xy: tuple[float, float] | None = None,
    rolltainer_tilt_deg: float | None = None,
    world_name: str | None = None,
    swivel_seed: int = 1230,
    caster_swivel_profile: str = CASTER_SWIVEL_PROFILE_DEFAULT,
    check_meshes: bool = True,
) -> tuple[str, dict, dict]:
    if preset_name not in PRESETS:
        raise ValueError(f"unknown preset {preset_name!r}; expected {', '.join(PRESETS)}")
    spec = PRESETS[preset_name]
    wname = world_name or spec["world_name"]
    cx, cy = rolltainer_xy if rolltainer_xy is not None else spec["rolltainer_xy"]
    tilt_deg = float(rolltainer_tilt_deg if rolltainer_tilt_deg is not None else spec["rolltainer_tilt_deg"])
    # Approach along 178 deg enters under the 1.43 m long side (cart long axis = 178 - 90 + tilt = 88 + tilt deg).
    cart_yaw_rad = math.radians(88.0 + tilt_deg)
    sx, sy = spec["spawn_xy"]
    syaw = float(spec["spawn_yaw_rad"])

    # North wall inner face positioned from the straight 10:18 edge-beam geometry so the room stays
    # fixed while the rolltainer can be moved/tilted inside it.
    north_inner_y, edge_geom = compute_north_wall_y_for_edge_gap()
    south_inner_y = 18.00
    east_inner_x = 1.60
    west_inner_x = -8.00
    wall_t = 0.20
    wall_h = 2.60
    mid_x = 0.5 * (east_inner_x + west_inner_x)
    mid_y = 0.5 * (north_inner_y + south_inner_y)
    span_x = (east_inner_x - west_inner_x) + 2.0 * wall_t
    span_y = (north_inner_y - south_inner_y) + 2.0 * wall_t

    rack_xml = render_real_rack_model_xml(
        cart=DEMO_1230_RACK,
        cart_x_m=cx,
        cart_y_m=cy,
        cart_yaw_rad=cart_yaw_rad,
        swivel_seed=swivel_seed,
        check_meshes=check_meshes,
        caster_profile="legacy",
        caster_swivel_profile=caster_swivel_profile,
    )

    sdf = f"""<?xml version="1.0"?>
<!-- Primitive-collision 2026-12-30 lifter/rolltainer 5-node demo room (preset={preset_name}).
     MEASURED (SIM_ISSUES_1230.md / carry_to_node/FACTS.md): 5 node positions & headings, rolltainer
     1.43 x 0.49 m wheels (~5 cm radius at scan height), rolltainer pose ({cx:.3f}, {cy:.3f}, tilt {tilt_deg:+.1f} deg),
     and north wall inner face y={north_inner_y:.4f} m placing a 2.40 m gap behind the near-right wheel edge
     as seen by lidar_1 from (-3.86, 21.70, 177 deg).
     ASSUMED: outer south/east/west wall extents and 3 asymmetric SLAM reference pillars outside the travel corridor. -->
<sdf version="1.9">
  <world name="{wname}">
    <!-- rig_pose_spec: spawn_x={sx:.4f} spawn_y={sy:.4f} spawn_z=0.0200 spawn_yaw={syaw:.6f} lift_height_m=0.0000 -->
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>{mid_x:.2f} {mid_y:.2f} 10 0 0 0</pose>
      <diffuse>0.88 0.88 0.88</diffuse><specular>0.22 0.22 0.22</specular><direction>-0.35 0.25 -0.90</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <pose>{mid_x:.2f} {mid_y:.2f} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry><surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry><material><ambient>0.72 0.74 0.76 1</ambient><diffuse>0.74 0.76 0.78 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Room walls: inner clear x in [{west_inner_x:.2f}, {east_inner_x:.2f}], y in [{south_inner_y:.2f}, {north_inner_y:.4f}]. -->
    <model name="room_walls">
      <static>true</static>
      <link name="walls">
        <collision name="north_col"><pose>{mid_x:.4f} {north_inner_y + wall_t * 0.5:.4f} {wall_h * 0.5:.2f} 0 0 0</pose><geometry><box><size>{span_x:.4f} {wall_t:.2f} {wall_h:.2f}</size></box></geometry></collision>
        <visual name="north_vis"><pose>{mid_x:.4f} {north_inner_y + wall_t * 0.5:.4f} {wall_h * 0.5:.2f} 0 0 0</pose><geometry><box><size>{span_x:.4f} {wall_t:.2f} {wall_h:.2f}</size></box></geometry><material><ambient>0.84 0.84 0.82 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse></material></visual>
        <collision name="south_col"><pose>{mid_x:.4f} {south_inner_y - wall_t * 0.5:.4f} {wall_h * 0.5:.2f} 0 0 0</pose><geometry><box><size>{span_x:.4f} {wall_t:.2f} {wall_h:.2f}</size></box></geometry></collision>
        <visual name="south_vis"><pose>{mid_x:.4f} {south_inner_y - wall_t * 0.5:.4f} {wall_h * 0.5:.2f} 0 0 0</pose><geometry><box><size>{span_x:.4f} {wall_t:.2f} {wall_h:.2f}</size></box></geometry><material><ambient>0.84 0.84 0.82 1</ambient><diffuse>0.86 0.86 0.84 1</diffuse></material></visual>
        <collision name="east_col"><pose>{east_inner_x + wall_t * 0.5:.4f} {mid_y:.4f} {wall_h * 0.5:.2f} 0 0 0</pose><geometry><box><size>{wall_t:.2f} {span_y:.4f} {wall_h:.2f}</size></box></geometry></collision>
        <visual name="east_vis"><pose>{east_inner_x + wall_t * 0.5:.4f} {mid_y:.4f} {wall_h * 0.5:.2f} 0 0 0</pose><geometry><box><size>{wall_t:.2f} {span_y:.4f} {wall_h:.2f}</size></box></geometry><material><ambient>0.80 0.82 0.85 1</ambient><diffuse>0.82 0.84 0.87 1</diffuse></material></visual>
        <collision name="west_col"><pose>{west_inner_x - wall_t * 0.5:.4f} {mid_y:.4f} {wall_h * 0.5:.2f} 0 0 0</pose><geometry><box><size>{wall_t:.2f} {span_y:.4f} {wall_h:.2f}</size></box></geometry></collision>
        <visual name="west_vis"><pose>{west_inner_x - wall_t * 0.5:.4f} {mid_y:.4f} {wall_h * 0.5:.2f} 0 0 0</pose><geometry><box><size>{wall_t:.2f} {span_y:.4f} {wall_h:.2f}</size></box></geometry><material><ambient>0.80 0.82 0.85 1</ambient><diffuse>0.82 0.84 0.87 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Asymmetric SLAM reference pillars well outside the 5-node travel corridor (ASSUMED). -->
    <model name="ref_pillar_ne"><static>true</static><pose>0.55 23.45 0.8 0 0 0</pose><link name="link"><collision name="col"><geometry><cylinder><radius>0.22</radius><length>1.6</length></cylinder></geometry></collision><visual name="vis"><geometry><cylinder><radius>0.22</radius><length>1.6</length></cylinder></geometry><material><ambient>0.78 0.28 0.22 1</ambient><diffuse>0.78 0.28 0.22 1</diffuse></material></visual></link></model>
    <model name="ref_pillar_se"><static>true</static><pose>0.70 18.90 0.8 0 0 0</pose><link name="link"><collision name="col"><geometry><box><size>0.42 0.34 1.6</size></box></geometry></collision><visual name="vis"><geometry><box><size>0.42 0.34 1.6</size></box></geometry><material><ambient>0.32 0.48 0.68 1</ambient><diffuse>0.32 0.48 0.68 1</diffuse></material></visual></link></model>
    <model name="ref_pillar_sw"><static>true</static><pose>-6.95 19.05 0.8 0 0 0</pose><link name="link"><collision name="col"><geometry><box><size>0.36 0.52 1.6</size></box></geometry></collision><visual name="vis"><geometry><box><size>0.36 0.52 1.6</size></box></geometry><material><ambient>0.46 0.62 0.44 1</ambient><diffuse>0.46 0.62 0.44 1</diffuse></material></visual></link></model>

    <!-- Dynamic real divider rack rolltainer (1.43 x 0.49 m wheels; excluded from static map.pcd). -->
{rack_xml}
  </world>
</sdf>
"""

    nodes_doc = {
        "nodes": spec["nodes"],
        "edges": [
            {"id": 1, "from_id": 1, "to_id": 2, "type": "straight"},
            {"id": 2, "from_id": 2, "to_id": 3, "type": "straight"},
            {"id": 3, "from_id": 3, "to_id": 4, "type": "straight"},
            {"id": 4, "from_id": 4, "to_id": 5, "type": "straight"},
        ],
    }
    meta_doc = {
        "world_name": wname,
        "preset": preset_name,
        "description": spec["description"],
        "provenance": {
            "measured": [
                "5-node coordinates and ~178 deg heading (SIM_ISSUES_1230.md / carry_to_node/FACTS.md)",
                "rolltainer wheel centres 1.43 x 0.49 m, ~5 cm wheel radius at scan height",
                "rolltainer center & tilt angle, and 2.40 m wheel-to-north-wall gap from (-3.86, 21.70, 177 deg)",
            ],
            "assumed": [
                "south/east/west outer wall positions outside the 5-node corridor",
                "3 asymmetric SLAM reference pillars (ref_pillar_ne, ref_pillar_se, ref_pillar_sw)",
            ],
        },
        "spawn": {"x": sx, "y": sy, "z": 0.02, "yaw_rad": round(syaw, 6)},
        "rolltainer": {
            "x": cx,
            "y": cy,
            "tilt_deg": tilt_deg,
            "yaw_rad": round(cart_yaw_rad, 6),
            "length_nom_m": DEMO_1230_RACK.length_nom_m,
            "width_m": DEMO_1230_RACK.width_m,
            "wheel_diam_m": DEMO_1230_RACK.wheel_diam_m,
        },
        "edge_beam_gate": {
            "robot_pose": spec["edge_gate_robot_pose"],
            **edge_geom,
        },
        "room_inner_bounds": {
            "west_x": west_inner_x,
            "east_x": east_inner_x,
            "south_y": south_inner_y,
            "north_y": round(north_inner_y, 4),
        },
    }
    return sdf, nodes_doc, meta_doc


def write_preset_files(out_dir: Path, preset_name: str, **kwargs) -> tuple[Path, Path, Path]:
    sdf, nodes_doc, meta_doc = render_demo_1230_world(preset_name=preset_name, **kwargs)
    stem = meta_doc["world_name"]
    out_dir.mkdir(parents=True, exist_ok=True)
    sdf_path = out_dir / f"{stem}.sdf"
    nodes_path = out_dir / f"{stem}_nodes.json"
    meta_path = out_dir / f"{stem}_meta.json"
    sdf_path.write_text(sdf, encoding="utf-8")
    nodes_path.write_text(json.dumps(nodes_doc, indent=2) + "\n", encoding="utf-8")
    meta_path.write_text(json.dumps(meta_doc, indent=2) + "\n", encoding="utf-8")
    return sdf_path, nodes_path, meta_path


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Generate 2026-12-30 lifter 5-node demo room SDF + nodes + metadata.")
    ap.add_argument("--preset", choices=("straight", "tilted16", "all"), default="all")
    ap.add_argument("--out-dir", type=Path, default=_SIM_ROOT / "worlds" / "rolltainer")
    ap.add_argument("--rolltainer-xy", type=float, nargs=2, default=None, metavar=("X", "Y"))
    ap.add_argument("--rolltainer-tilt-deg", type=float, default=None)
    ap.add_argument("--world-name", default=None)
    ap.add_argument("--swivel-seed", type=int, default=1230)
    ap.add_argument("--skip-mesh-check", action="store_true")
    args = ap.parse_args(argv)

    targets = ("straight", "tilted16") if args.preset == "all" else (args.preset,)
    for p in targets:
        sdf_p, nodes_p, meta_p = write_preset_files(
            args.out_dir,
            p,
            rolltainer_xy=tuple(args.rolltainer_xy) if args.rolltainer_xy is not None else None,
            rolltainer_tilt_deg=args.rolltainer_tilt_deg,
            world_name=args.world_name if len(targets) == 1 else None,
            swivel_seed=args.swivel_seed,
            check_meshes=not args.skip_mesh_check,
        )
        print(f"wrote {sdf_p.name}, {nodes_p.name}, {meta_p.name}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
