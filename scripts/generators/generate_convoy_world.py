#!/usr/bin/env python3
"""Generate Smart-Cart 3-cart convoy warehouse worlds and route metadata.

Scenes generated (all share the 3-cart single-file spawn: cart_0 (0,0), cart_1 (-1.15,0), cart_2 (-2.30,0)):
  - turn (smart_cart_convoy_3_turn.sdf): L-turn + mid-aisle pause at 0.85/0.75 m/s
  - g1   (smart_cart_convoy_g1_straight25.sdf): 25 m straight at 1.2 m/s, worker stops (also used for G5 blackout)
  - g2   (smart_cart_convoy_g2_corner90.sdf): one 90-deg left corner between racks at 1.2/0.95 m/s
  - g3   (smart_cart_convoy_g3_three_stops.sdf): straight at 1.2 m/s with three 3 s stops
  - g4   (smart_cart_convoy_g4_cutin.sdf): straight at 1.2 m/s with 5.3 m open gap (cart_1 at -6.15, cart_2 at -7.30);
         visible second person triggered by cart_1 (nose 3.4 m before x=4.20) steps in at 1.2 m/s, stands 3 s, walks on
  - g4_closed12 (smart_cart_convoy_g4_cutin_closed12.sdf): informational closed-line 1.2 m/s variant (cart_0 trigger)
  - g6   (smart_cart_convoy_g6_three_turns60.sdf): ~60 m corridor with three 90-deg turns (left, right, left)
  - g7a  (smart_cart_convoy_g7a_turnback_wide.sdf): 3.0 m clear aisle; worker walks 12 m at 1.2 m/s, turns left on the spot (~1.5 s), walks back 0.70 m beside own track to 4 m behind cart_2
  - g7b  (smart_cart_convoy_g7b_turnback_narrow.sdf): narrow aisle (1.50 m clear default, least practical width for our walking_worker; override via --g7b-aisle-width); worker squeezes past centered carts on north side
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from typing import Any

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import worker_follow_realistic_scenes as wfrs  # noqa: E402


WORLD_NAME = "smart_cart_convoy_3_turn"
OUT_DIR = os.path.join(SIM_DIR, "worlds", "human_interaction")
OUT_SDF = os.path.join(OUT_DIR, f"{WORLD_NAME}.sdf")
OUT_ROUTE_JSON = os.path.join(OUT_DIR, f"{WORLD_NAME}_route.json")

CONVOY_SPAWNS = (
    {"name": "cart_0", "role": "lead", "x": 0.00, "y": 0.00, "z": 0.02, "yaw": 0.0},
    {"name": "cart_1", "role": "follower", "x": -1.15, "y": 0.00, "z": 0.02, "yaw": 0.0},
    {"name": "cart_2", "role": "follower", "x": -2.30, "y": 0.00, "z": 0.02, "yaw": 0.0},
)

OUTER_WALL_VERTS_CCW = [
    (-4.50, -2.00),
    (12.20, -2.00),
    (12.20, 15.50),
    (7.80, 15.50),
    (7.80, 2.00),
    (-4.50, 2.00),
]


def _box_model_xml(
    name: str,
    x: float,
    y: float,
    z: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: tuple[float, float, float, float],
    yaw: float = 0.0,
) -> str:
    r, g, b, a = rgba
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="body">
        <collision name="col">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        </collision>
        <visual name="vis">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material>
            <ambient>{r:.2f} {g:.2f} {b:.2f} {a:.2f}</ambient>
            <diffuse>{r:.2f} {g:.2f} {b:.2f} {a:.2f}</diffuse>
            <specular>0.12 0.12 0.12 1</specular>
          </material>
        </visual>
      </link>
    </model>"""


def _rack_bay_xml(name: str, x: float, y: float, sx: float, sy: float, height: float = 2.20) -> str:
    """Multi-tier industrial rack bay with crisp 2D LiDAR uprights and solid pallet base."""
    ux = max(0.08, sx / 2.0 - 0.05)
    uy = max(0.08, sy / 2.0 - 0.05)
    parts = []
    for idx, (dx, dy) in enumerate(((-ux, -uy), (ux, -uy), (ux, uy), (-ux, uy))):
        parts.append(
            f'        <collision name="post_{idx}_col"><pose>{dx:.3f} {dy:.3f} {height / 2.0:.3f} 0 0 0</pose>'
            f'<geometry><box><size>0.090 0.090 {height:.3f}</size></box></geometry></collision>\n'
            f'        <visual name="post_{idx}_vis"><pose>{dx:.3f} {dy:.3f} {height / 2.0:.3f} 0 0 0</pose>'
            f'<geometry><box><size>0.090 0.090 {height:.3f}</size></box></geometry>'
            '<material><ambient>0.16 0.34 0.56 1</ambient><diffuse>0.16 0.34 0.56 1</diffuse></material></visual>'
        )
    parts.append(
        f'        <collision name="cargo_low_col"><pose>0 0 0.380 0 0 0</pose>'
        f'<geometry><box><size>{sx - 0.10:.3f} {sy - 0.10:.3f} 0.760</size></box></geometry></collision>\n'
        f'        <visual name="cargo_low_vis"><pose>0 0 0.380 0 0 0</pose>'
        f'<geometry><box><size>{sx - 0.10:.3f} {sy - 0.10:.3f} 0.760</size></box></geometry>'
        '<material><ambient>0.64 0.48 0.30 1</ambient><diffuse>0.64 0.48 0.30 1</diffuse></material></visual>'
    )
    for tier_z in (1.15, 1.85):
        parts.append(
            f'        <visual name="beam_{int(tier_z*100)}"><pose>0 0 {tier_z:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} 0.060</size></box></geometry>'
            '<material><ambient>0.82 0.38 0.10 1</ambient><diffuse>0.82 0.38 0.10 1</diffuse></material></visual>\n'
            f'        <visual name="box_{int(tier_z*100)}"><pose>0 0 {tier_z + 0.24:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{sx - 0.16:.3f} {sy - 0.14:.3f} 0.420</size></box></geometry>'
            '<material><ambient>0.72 0.56 0.38 1</ambient><diffuse>0.72 0.56 0.38 1</diffuse></material></visual>'
        )
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0.000 0 0 0</pose>
      <link name="rack">
{chr(10).join(parts)}
      </link>
    </model>"""


def _arc_waypoints(
    cx: float,
    cy: float,
    radius: float,
    theta_start: float,
    theta_end: float,
    speed_mps: float,
    steps: int = 8,
) -> list[tuple[float, float, float, float, float]]:
    """Sample circular arc waypoints (excluding start, including end)."""
    out: list[tuple[float, float, float, float, float]] = []
    ccw = theta_end > theta_start
    for k in range(1, steps + 1):
        th = theta_start + (theta_end - theta_start) * (k / steps)
        wx = cx + radius * math.cos(th)
        wy = cy + radius * math.sin(th)
        wyaw = th + (math.pi / 2.0 if ccw else -math.pi / 2.0)
        wyaw = math.atan2(math.sin(wyaw), math.cos(wyaw))
        out.append((round(wx, 4), round(wy, 4), round(wyaw, 4), 0.00, speed_mps))
    return out


def _inject_plugin_tags(person_xml: str, extra_tags: list[str]) -> str:
    if not extra_tags:
        return person_xml
    anchor = "      </plugin>"
    idx = person_xml.find(anchor)
    if idx < 0:
        raise RuntimeError("missing </plugin> anchor in rendered person XML")
    block = "".join(f"        {t}\n" for t in extra_tags)
    return person_xml[:idx] + block + person_xml[idx:]


def _wrap_convoy_world(
    *,
    world_name: str,
    outer_verts_ccw: list[tuple[float, float]],
    ceiling_slabs: list[tuple[str, float, float, float, float]],
    light_xy: list[tuple[float, float]],
    blob_xy: list[tuple[float, float]],
    props_xml: list[str],
    people_xml: list[str],
    ground_size: float = 120.0,
) -> str:
    walls_xml = wfrs._polygon_walls_xml("convoy_warehouse_walls", outer_verts_ccw)
    lights = []
    for idx, (lx, ly) in enumerate(light_xy, start=1):
        lights.append(
            f"""    <light type="point" name="bay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {ly:.2f} 3.65 0 0 0</pose>
      <diffuse>0.46 0.47 0.49 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>24</range><constant>0.45</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        )
    slab_lines = []
    for sname, sx, sy, wx, wy in ceiling_slabs:
        slab_lines.append(
            f"""        <visual name="{sname}">
          <pose>{sx:.3f} {sy:.3f} 3.910 0 0 0</pose>
          <geometry><box><size>{wx:.3f} {wy:.3f} 0.120</size></box></geometry>
          <material><ambient>0.52 0.54 0.57 1</ambient><diffuse>0.60 0.62 0.65 1</diffuse></material>
        </visual>"""
        )
    blob_lines = []
    for idx, (bx, by) in enumerate(blob_xy):
        blob_lines.append(
            f'        <visual name="ceiling_blob_{idx:03d}"><pose>{bx:.3f} {by:.3f} 3.848 0 0 0</pose>'
            '<geometry><cylinder><radius>0.012</radius><length>0.004</length></cylinder></geometry>'
            '<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><emissive>1 1 1 1</emissive></material></visual>'
        )

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/generate_convoy_world.py ({world_name}); edit the generator, not this file. -->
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
      <pose>10 8 16 0 0 0</pose>
      <diffuse>0.80 0.80 0.78 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>
{chr(10).join(lights)}

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{ground_size:.0f} {ground_size:.0f}</size></plane></geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{ground_size:.0f} {ground_size:.0f}</size></plane></geometry>
          <material><ambient>0.38 0.40 0.42 1</ambient><diffuse>0.42 0.44 0.46 1</diffuse><specular>0.08 0.08 0.08 1</specular></material>
        </visual>
      </link>
    </model>

    <model name="warehouse_ceiling">
      <static>true</static>
      <link name="ceiling">
{chr(10).join(slab_lines)}
      </link>
    </model>

    <model name="warehouse_ceiling_blobs">
      <static>true</static>
      <link name="blobs">
{chr(10).join(blob_lines)}
      </link>
    </model>

{walls_xml}

{chr(10).join(props_xml)}

{chr(10).join(people_xml)}
  </world>
</sdf>
"""


def _straight_corridor_racks(
    x_positions: list[float],
    y_abs: float,
    *,
    skip_south_range: tuple[float, float] | None = None,
    skip_north_range: tuple[float, float] | None = None,
) -> tuple[list[str], list[dict[str, Any]]]:
    """Generate asymmetric SLAM-friendly side racks and pillars along a straight +X aisle."""
    props: list[str] = []
    obs_meta: list[dict[str, Any]] = []
    for idx, rx in enumerate(x_positions):
        sx_s = 2.10 if (idx % 2 == 0) else 1.55
        sx_n = 1.65 if (idx % 2 == 0) else 2.25
        if not (skip_south_range and skip_south_range[0] <= rx <= skip_south_range[1]):
            name = f"south_rack_{idx:02d}"
            props.append(_rack_bay_xml(name, rx, -y_abs, sx_s, 0.65, 2.20))
            obs_meta.append({"name": name, "center_xy": [rx, -y_abs], "size_xy": [sx_s, 0.65]})
        if not (skip_north_range and skip_north_range[0] <= rx <= skip_north_range[1]):
            name = f"north_rack_{idx:02d}"
            props.append(_rack_bay_xml(name, rx + 0.45, y_abs, sx_n, 0.65, 2.20))
            obs_meta.append({"name": name, "center_xy": [round(rx + 0.45, 3), y_abs], "size_xy": [sx_n, 0.65]})
        if idx % 2 == 1:
            px = rx + 1.85
            if not (skip_south_range and skip_south_range[0] <= px <= skip_south_range[1]):
                pname = f"pillar_s_{idx:02d}"
                props.append(_box_model_xml(pname, px, -(y_abs + 0.12), 1.40, 0.36, 0.36, 2.80, (0.85, 0.65, 0.12, 1.0)))
                obs_meta.append({"name": pname, "center_xy": [px, round(-(y_abs + 0.12), 3)], "size_xy": [0.36, 0.36]})
    return props, obs_meta


def build_worker_waypoints() -> list[tuple[float, float, float, float, float]]:
    """Original 3-cart convoy turn trajectory (0.85 / 0.75 m/s)."""
    wps: list[tuple[float, float, float, float, float]] = [
        (1.55, 0.00, 0.0, 4.00, 0.85),
        (8.00, 0.00, 0.0, 0.00, 0.85),
    ]
    wps.extend(_arc_waypoints(8.00, 2.00, 2.00, -math.pi / 2.0, 0.0, 0.75, steps=8))
    wps.append((10.00, 6.00, round(math.pi / 2.0, 4), 3.00, 0.85))
    wps.append((10.00, 12.50, round(math.pi / 2.0, 4), 600.00, 0.85))
    return wps


def generate_convoy_world() -> tuple[str, dict]:
    """Generate the default smart_cart_convoy_3_turn world."""
    wps = build_worker_waypoints()
    props = [
        _rack_bay_xml("inner_corner_rack", 7.55, 1.55, 1.10, 0.65, 2.10),
        _rack_bay_xml("aisle1_south_rack_a", 0.50, -1.55, 2.20, 0.65, 2.20),
        _rack_bay_xml("aisle1_south_rack_b", 4.50, -1.55, 2.20, 0.65, 2.20),
        _rack_bay_xml("aisle1_north_rack_a", 0.50, 1.55, 2.20, 0.65, 2.20),
        _rack_bay_xml("aisle1_north_rack_b", 4.50, 1.55, 2.20, 0.65, 2.20),
        _box_model_xml("outer_corner_pillar", 11.85, -1.65, 1.40, 0.45, 0.45, 2.80, (0.85, 0.65, 0.12, 1.0)),
        _rack_bay_xml("aisle2_west_rack_a", 8.20, 5.20, 0.65, 2.20, 2.20),
        _rack_bay_xml("aisle2_west_rack_b", 8.20, 9.60, 0.65, 2.20, 2.20),
        _rack_bay_xml("aisle2_east_rack_a", 11.75, 4.20, 0.65, 2.20, 2.20),
        _rack_bay_xml("aisle2_east_rack_b", 11.75, 8.60, 0.65, 2.20, 2.20),
        _rack_bay_xml("aisle2_east_rack_c", 11.75, 12.60, 0.65, 2.20, 2.20),
    ]
    person_xml = wfrs._render_realistic_person_xml(
        "walking_worker",
        (wps[0][0], wps[0][1], 0.0, wps[0][2]),
        tuple(wps),
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=0.85,
        truth_id="convoy_worker",
        truth_role="target",
        corner_radius_m=0.0,
        accel_mps2=1.5,
        decel_mps2=1.8,
        update_rate_hz=100.0,
    )
    sdf = _wrap_convoy_world(
        world_name=WORLD_NAME,
        outer_verts_ccw=OUTER_WALL_VERTS_CCW,
        ceiling_slabs=[("ceiling_leg1_vis", 3.85, 0.0, 16.9, 4.2), ("ceiling_leg2_vis", 10.0, 8.75, 4.6, 13.7)],
        light_xy=[(0.0, 0.0), (6.5, 0.0), (10.0, 2.0), (10.0, 8.5), (10.0, 13.5)],
        blob_xy=[
            (-2.0, -0.5), (-0.5, 0.6), (1.2, -0.4), (3.0, 0.5), (4.8, -0.6), (6.6, 0.4), (8.4, -0.5), (10.2, 0.4),
            (9.4, 2.6), (10.6, 4.4), (9.3, 6.2), (10.7, 8.0), (9.4, 9.8), (10.6, 11.6), (9.5, 13.4),
        ],
        props_xml=props,
        people_xml=[person_xml],
        ground_size=80.0,
    )
    route_meta = {
        "world": f"human_interaction/{WORLD_NAME}.sdf",
        "description": "3-cart Smart-Cart convoy L-turn warehouse scene with walking worker and inner-corner rack.",
        "convoy_spawns": list(CONVOY_SPAWNS),
        "bumper_gap_m": 0.345,
        "center_spacing_m": 1.15,
        "worker": {
            "model": "walking_worker",
            "truth_id": "convoy_worker",
            "start_hold_s": 4.0,
            "turn_center_xy": [8.0, 2.0],
            "turn_radius_m": 2.0,
            "mid_aisle_pause_xy": [10.0, 6.0],
            "mid_aisle_pause_s": 3.0,
            "waypoints": [
                {"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in wps
            ],
        },
        "outer_wall_verts_ccw": [list(v) for v in OUTER_WALL_VERTS_CCW],
        "inner_corner_rack": {"center_xy": [7.55, 1.55], "size_xy": [1.10, 0.65]},
        "obstacles": [{"name": "inner_corner_rack", "center_xy": [7.55, 1.55], "size_xy": [1.10, 0.65]}],
    }
    return sdf, route_meta


def generate_g1_straight25() -> tuple[str, dict]:
    """G1 (and G5 with HTTP blackout): 25 m straight aisle at 1.2 m/s, worker stops cleanly."""
    wname = "smart_cart_convoy_g1_straight25"
    verts = [(-4.50, -2.20), (31.50, -2.20), (31.50, 2.20), (-4.50, 2.20)]
    wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (26.55, 0.00, 0.0, 600.00, 1.20),
    ]
    props, obs = _straight_corridor_racks([0.5, 4.5, 8.5, 12.5, 16.5, 20.5, 24.5, 28.5], y_abs=1.72)
    person_xml = wfrs._render_realistic_person_xml(
        "walking_worker",
        (1.55, 0.00, 0.0, 0.0),
        tuple(wps),
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="convoy_worker",
        truth_role="target",
        accel_mps2=1.8,
        decel_mps2=2.0,
        update_rate_hz=100.0,
    )
    sdf = _wrap_convoy_world(
        world_name=wname,
        outer_verts_ccw=verts,
        ceiling_slabs=[("ceiling_main_vis", 13.50, 0.0, 36.2, 4.6)],
        light_xy=[(x, 0.0) for x in (-1.0, 6.0, 13.0, 20.0, 27.0)],
        blob_xy=[(x, -0.5 if i % 2 == 0 else 0.5) for i, x in enumerate(range(-2, 30, 2))],
        props_xml=props,
        people_xml=[person_xml],
    )
    meta = {
        "gate": "G1",
        "also_used_for": ["G5_with_d2d_blackout_5s"],
        "world": f"human_interaction/{wname}.sdf",
        "description": "G1/G5: 25 m straight warehouse aisle, worker walks at 1.2 m/s and stops cleanly.",
        "convoy_spawns": list(CONVOY_SPAWNS),
        "worker": {
            "model": "walking_worker",
            "truth_id": "convoy_worker",
            "straight_speed_mps": 1.20,
            "path_length_m": 25.0,
            "waypoints": [{"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in wps],
        },
        "outer_wall_verts_ccw": [list(v) for v in verts],
        "obstacles": obs,
    }
    return sdf, meta


def generate_g2_corner90() -> tuple[str, dict]:
    """G2: one 90-degree left corner between racks, worker at 1.2 m/s on straights."""
    wname = "smart_cart_convoy_g2_corner90"
    verts = [
        (-4.50, -2.20),
        (14.20, -2.20),
        (14.20, 18.50),
        (9.80, 18.50),
        (9.80, 2.20),
        (-4.50, 2.20),
    ]
    wps: list[tuple[float, float, float, float, float]] = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (10.00, 0.00, 0.0, 0.00, 1.20),
    ]
    wps.extend(_arc_waypoints(10.00, 2.00, 2.00, -math.pi / 2.0, 0.0, 0.95, steps=8))
    wps.append((12.00, 15.00, round(math.pi / 2.0, 4), 600.00, 1.20))

    props = [
        # Inner corner rack (closest corner at (9.90, 1.425), 1.22 m clear of R=2.0 m arc)
        _rack_bay_xml("inner_corner_rack", 9.35, 1.75, 1.10, 0.65, 2.20),
        # Outer corner racks flanking the 90-deg turn
        _rack_bay_xml("outer_corner_south_rack", 12.20, -1.72, 2.20, 0.65, 2.20),
        _rack_bay_xml("outer_corner_east_rack", 13.72, 0.90, 0.65, 2.20, 2.20),
        # Leg 1 (+X) racks
        _rack_bay_xml("leg1_south_a", 0.50, -1.72, 2.10, 0.65, 2.20),
        _rack_bay_xml("leg1_south_b", 4.50, -1.72, 1.65, 0.65, 2.20),
        _rack_bay_xml("leg1_south_c", 8.20, -1.72, 2.00, 0.65, 2.20),
        _rack_bay_xml("leg1_north_a", 0.80, 1.72, 1.70, 0.65, 2.20),
        _rack_bay_xml("leg1_north_b", 5.00, 1.72, 2.20, 0.65, 2.20),
        # Leg 2 (+Y) racks
        _rack_bay_xml("leg2_west_a", 10.28, 5.20, 0.65, 2.10, 2.20),
        _rack_bay_xml("leg2_west_b", 10.28, 9.60, 0.65, 1.70, 2.20),
        _rack_bay_xml("leg2_west_c", 10.28, 14.00, 0.65, 2.20, 2.20),
        _rack_bay_xml("leg2_east_a", 13.72, 4.80, 0.65, 1.80, 2.20),
        _rack_bay_xml("leg2_east_b", 13.72, 9.20, 0.65, 2.20, 2.20),
        _rack_bay_xml("leg2_east_c", 13.72, 13.80, 0.65, 1.90, 2.20),
    ]
    obs = [
        {"name": "inner_corner_rack", "center_xy": [9.35, 1.75], "size_xy": [1.10, 0.65]},
        {"name": "outer_corner_south_rack", "center_xy": [12.20, -1.72], "size_xy": [2.20, 0.65]},
        {"name": "outer_corner_east_rack", "center_xy": [13.72, 0.90], "size_xy": [0.65, 2.20]},
        {"name": "leg1_south_a", "center_xy": [0.50, -1.72], "size_xy": [2.10, 0.65]},
        {"name": "leg1_south_b", "center_xy": [4.50, -1.72], "size_xy": [1.65, 0.65]},
        {"name": "leg1_south_c", "center_xy": [8.20, -1.72], "size_xy": [2.00, 0.65]},
        {"name": "leg1_north_a", "center_xy": [0.80, 1.72], "size_xy": [1.70, 0.65]},
        {"name": "leg1_north_b", "center_xy": [5.00, 1.72], "size_xy": [2.20, 0.65]},
        {"name": "leg2_west_a", "center_xy": [10.28, 5.20], "size_xy": [0.65, 2.10]},
        {"name": "leg2_west_b", "center_xy": [10.28, 9.60], "size_xy": [0.65, 1.70]},
        {"name": "leg2_west_c", "center_xy": [10.28, 14.00], "size_xy": [0.65, 2.20]},
        {"name": "leg2_east_a", "center_xy": [13.72, 4.80], "size_xy": [0.65, 1.80]},
        {"name": "leg2_east_b", "center_xy": [13.72, 9.20], "size_xy": [0.65, 2.20]},
        {"name": "leg2_east_c", "center_xy": [13.72, 13.80], "size_xy": [0.65, 1.90]},
    ]
    person_xml = wfrs._render_realistic_person_xml(
        "walking_worker",
        (1.55, 0.00, 0.0, 0.0),
        tuple(wps),
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="convoy_worker",
        truth_role="target",
        accel_mps2=1.8,
        decel_mps2=2.0,
        update_rate_hz=100.0,
    )
    sdf = _wrap_convoy_world(
        world_name=wname,
        outer_verts_ccw=verts,
        ceiling_slabs=[("ceiling_leg1_vis", 4.85, 0.0, 18.9, 4.6), ("ceiling_leg2_vis", 12.0, 10.35, 4.6, 16.5)],
        light_xy=[(0.0, 0.0), (6.5, 0.0), (12.0, 2.0), (12.0, 9.0), (12.0, 15.5)],
        blob_xy=[(-2.0, -0.5), (1.0, 0.5), (4.0, -0.5), (7.0, 0.5), (10.5, -0.4), (11.5, 3.0), (12.5, 6.5), (11.5, 10.0), (12.5, 13.5), (11.5, 16.5)],
        props_xml=props,
        people_xml=[person_xml],
    )
    meta = {
        "gate": "G2",
        "world": f"human_interaction/{wname}.sdf",
        "description": "G2: 90-degree left corner between inner and outer warehouse racks at 1.2 m/s straight / 0.95 m/s arc.",
        "convoy_spawns": list(CONVOY_SPAWNS),
        "worker": {
            "model": "walking_worker",
            "truth_id": "convoy_worker",
            "straight_speed_mps": 1.20,
            "turn_speed_mps": 0.95,
            "turn_radius_m": 2.0,
            "waypoints": [{"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in wps],
        },
        "outer_wall_verts_ccw": [list(v) for v in verts],
        "obstacles": obs,
    }
    return sdf, meta


def generate_g3_three_stops() -> tuple[str, dict]:
    """G3: straight aisle at 1.2 m/s with three 3.0 s worker stops."""
    wname = "smart_cart_convoy_g3_three_stops"
    verts = [(-4.50, -2.20), (33.50, -2.20), (33.50, 2.20), (-4.50, 2.20)]
    wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (8.55, 0.00, 0.0, 3.00, 1.20),
        (16.55, 0.00, 0.0, 3.00, 1.20),
        (24.55, 0.00, 0.0, 3.00, 1.20),
        (29.55, 0.00, 0.0, 600.00, 1.20),
    ]
    props, obs = _straight_corridor_racks([0.5, 4.5, 8.5, 12.5, 16.5, 20.5, 24.5, 28.5, 31.5], y_abs=1.72)
    person_xml = wfrs._render_realistic_person_xml(
        "walking_worker",
        (1.55, 0.00, 0.0, 0.0),
        tuple(wps),
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="convoy_worker",
        truth_role="target",
        accel_mps2=1.8,
        decel_mps2=2.0,
        update_rate_hz=100.0,
    )
    sdf = _wrap_convoy_world(
        world_name=wname,
        outer_verts_ccw=verts,
        ceiling_slabs=[("ceiling_main_vis", 14.50, 0.0, 38.2, 4.6)],
        light_xy=[(x, 0.0) for x in (-1.0, 6.5, 14.0, 21.5, 29.0)],
        blob_xy=[(x, -0.5 if i % 2 == 0 else 0.5) for i, x in enumerate(range(-2, 32, 2))],
        props_xml=props,
        people_xml=[person_xml],
    )
    meta = {
        "gate": "G3",
        "world": f"human_interaction/{wname}.sdf",
        "description": "G3: straight aisle at 1.2 m/s with three 3.0 s worker stops (at x=8.55, 16.55, 24.55).",
        "convoy_spawns": list(CONVOY_SPAWNS),
        "worker": {
            "model": "walking_worker",
            "truth_id": "convoy_worker",
            "straight_speed_mps": 1.20,
            "stop_xs": [8.55, 16.55, 24.55],
            "stop_duration_s": 3.0,
            "waypoints": [{"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in wps],
        },
        "outer_wall_verts_ccw": [list(v) for v in verts],
        "obstacles": obs,
    }
    return sdf, meta


def generate_g4_cutin() -> tuple[str, dict]:
    """G4: straight aisle at 1.2 m/s; open ~5.3 m gap behind cart_0; crossing_person triggered by cart_1."""
    wname = "smart_cart_convoy_g4_cutin"
    g4_spawns = (
        {"name": "cart_0", "role": "lead", "x": 0.00, "y": 0.00, "z": 0.02, "yaw": 0.0},
        {"name": "cart_1", "role": "follower", "x": -6.15, "y": 0.00, "z": 0.02, "yaw": 0.0},
        {"name": "cart_2", "role": "follower", "x": -7.30, "y": 0.00, "z": 0.02, "yaw": 0.0},
    )
    verts = [(-10.00, -2.60), (32.50, -2.60), (32.50, 2.60), (-10.00, 2.60)]
    worker_wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (27.55, 0.00, 0.0, 600.00, 1.20),
    ]
    # Crossing person waits visibly at (4.20, -1.00) (0.59 m body clearance outside cart_0 side -0.23).
    # Triggered when cart_1 crosses x=+0.37 (cart_1 nose at +0.80 m, exact 3.40 m before x=4.20).
    # Walks in at 1.20 m/s (2.5 m/s^2 accel): body enters strip (y_center=-0.38) in 0.757 s,
    # leaving cart_1 >= 2.04 m at 1.8 m/s (2.49 m at 1.2 m/s) while cart_0 rear is >= +0.68 m past x=4.20.
    bystander_wps = [
        (4.20, -1.00, round(math.pi / 2.0, 4), 0.00, 1.20),
        (4.20, 0.00, round(math.pi / 2.0, 4), 3.00, 1.20),
        (4.20, 1.85, round(math.pi / 2.0, 4), 600.00, 1.20),
    ]
    # Keep a wide open alcove around x in [2.0, 6.4] so crossing_person starts and finishes in open space.
    props, obs = _straight_corridor_racks(
        [-7.5, -3.5, 0.2, 8.2, 12.2, 16.2, 20.2, 24.2, 28.2],
        y_abs=2.12,
        skip_south_range=(2.0, 6.4),
        skip_north_range=(2.0, 6.4),
    )
    worker_xml = wfrs._render_realistic_person_xml(
        "walking_worker",
        (1.55, 0.00, 0.0, 0.0),
        tuple(worker_wps),
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="convoy_worker",
        truth_role="target",
        accel_mps2=1.8,
        decel_mps2=2.0,
        update_rate_hz=100.0,
    )
    bystander_xml = wfrs._render_realistic_person_xml(
        "crossing_person",
        (4.20, -1.00, 0.0, round(math.pi / 2.0, 4)),
        tuple(bystander_wps),
        actor_model_dir="human_actor_worker_blue",
        speed_mps=1.20,
        truth_id="convoy_cutin_bystander",
        truth_role="bystander",
        accel_mps2=2.5,
        decel_mps2=2.5,
        update_rate_hz=100.0,
    )
    bystander_xml = _inject_plugin_tags(
        bystander_xml,
        [
            "<trigger_robot_model>cart_1</trigger_robot_model>",
            "<trigger_line_xy>0.37 2.50 0.37 -2.50</trigger_line_xy>",
            "<trigger_line_crossing>true</trigger_line_crossing>",
            "<trigger_line_side>positive</trigger_line_side>",
            "<trigger_min_sim_s>1.0</trigger_min_sim_s>",
        ],
    )
    sdf = _wrap_convoy_world(
        world_name=wname,
        outer_verts_ccw=verts,
        ceiling_slabs=[("ceiling_main_vis", 11.25, 0.0, 42.7, 5.4)],
        light_xy=[(x, 0.0) for x in (-6.5, 0.0, 6.5, 13.5, 20.5, 27.5)],
        blob_xy=[(x, -0.6 if i % 2 == 0 else 0.6) for i, x in enumerate(range(-8, 31, 2))],
        props_xml=props,
        people_xml=[worker_xml, bystander_xml],
    )
    meta = {
        "gate": "G4",
        "world": f"human_interaction/{wname}.sdf",
        "description": (
            "G4: straight aisle at 1.2 m/s with 5.345 m open gap behind cart_0 (cart_1 at -6.15, cart_2 at -7.30); "
            "visible crossing_person at x=4.20 triggered by cart_1 (nose 3.40 m before x=4.20), stands 3 s, walks on."
        ),
        "convoy_spawns": list(g4_spawns),
        "open_gap_behind_cart0_m": 5.345,
        "worker": {
            "model": "walking_worker",
            "truth_id": "convoy_worker",
            "straight_speed_mps": 1.20,
            "waypoints": [{"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in worker_wps],
        },
        "crossing_person": {
            "model": "crossing_person",
            "truth_id": "convoy_cutin_bystander",
            "actor": "human_actor_worker_blue",
            "trigger_robot_model": "cart_1",
            "trigger_line_x_m": 0.37,
            "trigger_cart1_nose_x_m": 0.80,
            "trigger_lead_distance_m": 3.40,
            "cross_x_m": 4.20,
            "start_y_m": -1.00,
            "stand_s": 3.0,
            "end_y_m": 1.85,
            "speed_mps": 1.20,
            "waypoints": [{"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in bystander_wps],
        },
        "outer_wall_verts_ccw": [list(v) for v in verts],
        "obstacles": obs,
    }
    return sdf, meta


def generate_g4_cutin_closed12() -> tuple[str, dict]:
    """Informational closed-line 1.2 m/s cut-in variant (previous G4 layout, cart_0 trigger)."""
    wname = "smart_cart_convoy_g4_cutin_closed12"
    verts = [(-4.50, -2.60), (32.50, -2.60), (32.50, 2.60), (-4.50, 2.60)]
    worker_wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (27.55, 0.00, 0.0, 600.00, 1.20),
    ]
    bystander_wps = [
        (11.80, -1.35, round(math.pi / 2.0, 4), 0.00, 1.40),
        (11.80, 0.00, round(math.pi / 2.0, 4), 3.00, 1.40),
        (11.80, 1.85, round(math.pi / 2.0, 4), 600.00, 1.20),
    ]
    props, obs = _straight_corridor_racks(
        [0.5, 4.5, 8.2, 15.5, 19.5, 23.5, 27.5],
        y_abs=2.12,
        skip_south_range=(9.8, 13.8),
        skip_north_range=(9.8, 13.8),
    )
    worker_xml = wfrs._render_realistic_person_xml(
        "walking_worker",
        (1.55, 0.00, 0.0, 0.0),
        tuple(worker_wps),
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="convoy_worker",
        truth_role="target",
        accel_mps2=1.8,
        decel_mps2=2.0,
        update_rate_hz=100.0,
    )
    bystander_xml = wfrs._render_realistic_person_xml(
        "crossing_person",
        (11.80, -1.35, 0.0, round(math.pi / 2.0, 4)),
        tuple(bystander_wps),
        actor_model_dir="human_actor_worker_blue",
        speed_mps=1.40,
        truth_id="convoy_cutin_bystander",
        truth_role="bystander",
        accel_mps2=2.5,
        decel_mps2=2.5,
        update_rate_hz=100.0,
    )
    bystander_xml = _inject_plugin_tags(
        bystander_xml,
        [
            "<trigger_robot_model>cart_0</trigger_robot_model>",
            "<trigger_line_xy>11.50 2.50 11.50 -2.50</trigger_line_xy>",
            "<trigger_line_crossing>true</trigger_line_crossing>",
            "<trigger_line_side>positive</trigger_line_side>",
            "<trigger_min_sim_s>5.0</trigger_min_sim_s>",
        ],
    )
    sdf = _wrap_convoy_world(
        world_name=wname,
        outer_verts_ccw=verts,
        ceiling_slabs=[("ceiling_main_vis", 14.00, 0.0, 37.2, 5.4)],
        light_xy=[(x, 0.0) for x in (-1.0, 6.0, 12.0, 19.0, 26.5)],
        blob_xy=[(x, -0.6 if i % 2 == 0 else 0.6) for i, x in enumerate(range(-2, 31, 2))],
        props_xml=props,
        people_xml=[worker_xml, bystander_xml],
    )
    meta = {
        "gate": "G4_CLOSED12_INFO",
        "world": f"human_interaction/{wname}.sdf",
        "description": "Informational closed-line 1.2 m/s cut-in variant (previous G4 layout, cart_0 trigger).",
        "convoy_spawns": list(CONVOY_SPAWNS),
        "worker": {
            "model": "walking_worker",
            "truth_id": "convoy_worker",
            "straight_speed_mps": 1.20,
            "waypoints": [{"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in worker_wps],
        },
        "crossing_person": {
            "model": "crossing_person",
            "truth_id": "convoy_cutin_bystander",
            "actor": "human_actor_worker_blue",
            "trigger_robot_model": "cart_0",
            "trigger_line_x_m": 11.50,
            "cross_x_m": 11.80,
            "start_y_m": -1.35,
            "stand_s": 3.0,
            "end_y_m": 1.85,
            "speed_mps": 1.40,
            "waypoints": [{"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in bystander_wps],
        },
        "outer_wall_verts_ccw": [list(v) for v in verts],
        "obstacles": obs,
    }
    return sdf, meta


def generate_g6_three_turns60() -> tuple[str, dict]:
    """G6: ~60 m corridor with three 90-degree turns (left, right, left) flanked by walls and racks."""
    wname = "smart_cart_convoy_g6_three_turns60"
    verts = [
        (-4.50, -2.20),
        (20.75, -2.20),
        (20.75, 13.80),
        (36.75, 13.80),
        (36.75, 33.50),
        (32.35, 33.50),
        (32.35, 18.20),
        (16.35, 18.20),
        (16.35, 2.20),
        (-4.50, 2.20),
    ]
    wps: list[tuple[float, float, float, float, float]] = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (16.55, 0.00, 0.0, 0.00, 1.20),
    ]
    # Corner 1: 90-deg LEFT, center (16.55, 2.00), R=2.0 -> (18.55, 2.00, +pi/2)
    wps.extend(_arc_waypoints(16.55, 2.00, 2.00, -math.pi / 2.0, 0.0, 0.95, steps=8))
    # Leg 2 (+Y)
    wps.append((18.55, 14.00, round(math.pi / 2.0, 4), 0.00, 1.20))
    # Corner 2: 90-deg RIGHT, center (20.55, 14.00), R=2.0 -> (20.55, 16.00, 0.0)
    wps.extend(_arc_waypoints(20.55, 14.00, 2.00, math.pi, math.pi / 2.0, 0.95, steps=8))
    # Leg 3 (+X)
    wps.append((32.55, 16.00, 0.0, 0.00, 1.20))
    # Corner 3: 90-deg LEFT, center (32.55, 18.00), R=2.0 -> (34.55, 18.00, +pi/2)
    wps.extend(_arc_waypoints(32.55, 18.00, 2.00, -math.pi / 2.0, 0.0, 0.95, steps=8))
    # Leg 4 (+Y)
    wps.append((34.55, 30.00, round(math.pi / 2.0, 4), 600.00, 1.20))

    racks_spec = [
        # Leg 1 (+X, y in [-2.2, 2.2])
        ("l1_s0", 0.50, -1.72, 2.10, 0.65),
        ("l1_s1", 4.80, -1.72, 1.65, 0.65),
        ("l1_s2", 9.20, -1.72, 2.20, 0.65),
        ("l1_s3", 13.60, -1.72, 1.80, 0.65),
        ("l1_n0", 1.00, 1.72, 1.70, 0.65),
        ("l1_n1", 5.50, 1.72, 2.20, 0.65),
        ("l1_n2", 10.20, 1.72, 1.80, 0.65),
        ("c1_inner", 15.90, 1.75, 1.10, 0.65),
        # Leg 2 (+Y, x in [16.35, 20.75])
        ("l2_w0", 16.83, 5.20, 0.65, 2.10),
        ("l2_w1", 16.83, 9.80, 0.65, 1.75),
        ("l2_w2", 16.83, 14.50, 0.65, 2.10),
        ("l2_e0", 20.27, 4.40, 0.65, 1.85),
        ("l2_e1", 20.27, 8.80, 0.65, 2.20),
        ("c2_inner", 21.20, 14.25, 1.10, 0.65),
        # Leg 3 (+X, y in [13.80, 18.20])
        ("l3_s0", 24.80, 14.28, 2.10, 0.65),
        ("l3_s1", 29.20, 14.28, 1.75, 0.65),
        ("l3_n0", 23.20, 17.72, 1.85, 0.65),
        ("l3_n1", 27.80, 17.72, 2.20, 0.65),
        ("c3_inner", 31.90, 17.75, 1.10, 0.65),
        # Leg 4 (+Y, x in [32.35, 36.75])
        ("l4_w0", 32.83, 21.40, 0.65, 2.10),
        ("l4_w1", 32.83, 26.00, 0.65, 1.75),
        ("l4_w2", 32.83, 30.40, 0.65, 2.00),
        ("l4_e0", 36.27, 20.50, 0.65, 1.85),
        ("l4_e1", 36.27, 25.00, 0.65, 2.20),
        ("l4_e2", 36.27, 29.60, 0.65, 1.80),
    ]
    props = [_rack_bay_xml(n, x, y, sx, sy, 2.20) for n, x, y, sx, sy in racks_spec]
    obs = [{"name": n, "center_xy": [x, y], "size_xy": [sx, sy]} for n, x, y, sx, sy in racks_spec]

    person_xml = wfrs._render_realistic_person_xml(
        "walking_worker",
        (1.55, 0.00, 0.0, 0.0),
        tuple(wps),
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="convoy_worker",
        truth_role="target",
        accel_mps2=1.8,
        decel_mps2=2.0,
        update_rate_hz=100.0,
    )
    sdf = _wrap_convoy_world(
        world_name=wname,
        outer_verts_ccw=verts,
        ceiling_slabs=[
            ("ceiling_l1_vis", 8.125, 0.0, 25.4, 4.6),
            ("ceiling_l2_vis", 18.55, 8.0, 4.6, 20.6),
            ("ceiling_l3_vis", 26.55, 16.0, 20.6, 4.6),
            ("ceiling_l4_vis", 34.55, 23.65, 4.6, 19.9),
        ],
        light_xy=[
            (0.0, 0.0), (8.0, 0.0), (16.5, 0.0),
            (18.55, 7.0), (18.55, 14.5),
            (26.0, 16.0), (33.5, 16.0),
            (34.55, 23.0), (34.55, 30.0),
        ],
        blob_xy=[
            (-1.0, -0.5), (3.0, 0.5), (7.0, -0.5), (11.0, 0.5), (15.0, -0.5),
            (18.0, 3.0), (19.1, 7.0), (18.0, 11.0), (19.1, 15.0),
            (23.0, 15.5), (27.0, 16.5), (31.0, 15.5),
            (34.0, 19.5), (35.1, 23.5), (34.0, 27.5), (35.1, 31.0),
        ],
        props_xml=props,
        people_xml=[person_xml],
        ground_size=140.0,
    )
    path_len = sum(math.hypot(wps[i][0] - wps[i - 1][0], wps[i][1] - wps[i - 1][1]) for i in range(1, len(wps)))
    meta = {
        "gate": "G6",
        "world": f"human_interaction/{wname}.sdf",
        "description": "G6: ~60 m corridor with three 90-deg turns (left, right, left) at 1.2 m/s straight / 0.95 m/s arc.",
        "convoy_spawns": list(CONVOY_SPAWNS),
        "worker": {
            "model": "walking_worker",
            "truth_id": "convoy_worker",
            "straight_speed_mps": 1.20,
            "turn_speed_mps": 0.95,
            "path_length_m": round(path_len, 2),
            "turns": ["left_90", "right_90", "left_90"],
            "waypoints": [{"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in wps],
        },
        "outer_wall_verts_ccw": [list(v) for v in verts],
        "obstacles": obs,
    }
    return sdf, meta


def _build_turnback_scene(
    *,
    gate: str,
    world_name: str,
    aisle_clear_m: float,
    y_ret_override: float | None = None,
) -> tuple[str, dict]:
    """Build G7a (wide) or G7b (narrow) aisle turnaround scene with same 3 spawns as G1."""
    if aisle_clear_m < 1.38:
        raise ValueError(f"aisle_clear_m={aisle_clear_m:.3f} < 1.38 m leaves zero 3D fit for walking_worker beside centered carts")
    half_aisle = aisle_clear_m * 0.5
    rack_depth = 0.65
    y_abs = round(half_aisle + rack_depth * 0.5, 4)
    wall_y = round(half_aisle + rack_depth + 0.15, 4)
    verts = [(-9.00, -wall_y), (16.50, -wall_y), (16.50, wall_y), (-9.00, wall_y)]

    # Humanoid collision envelopes (from worker_follow_world_gen.py):
    #   legs: |y| <= 0.175 m (z in [0.02, 0.86] m)
    #   arms: |y| <= 0.275 m (z in [0.84, 1.42] m -> 92 mm above trolley_cart handle top 0.748 m)
    # Centered trolley_cart collision outer |y| = 0.2295 m (drive wheels; agent_drive footprint 0.230 m).
    if y_ret_override is not None:
        y_ret = float(y_ret_override)
    else:
        y_min_cart = 0.230 + 0.175  # 0.405 m zero-margin leg vs cart
        y_max_rack = half_aisle - 0.275  # zero-margin arm vs rack visual face
        if y_max_rack - y_min_cart >= 0.040:
            y_ret = min(0.700, round(y_max_rack - 0.020, 4))
        else:
            y_ret = round(0.5 * (y_min_cart + y_max_rack), 4)

    turn_yaw = round(3.0 * math.pi / 4.0, 4)
    ret_yaw = round(math.pi, 4)
    corner_r = round(min(0.40, max(0.20, 0.75 * y_ret)), 3)
    # 12.00 m outbound walk (1.55 -> 13.55), on-the-spot left (+CCW) pivot (0 -> +135 deg in 1.35 s,
    # followed by smooth +45 deg left fillet onto y = +y_ret, total reversal ~1.6 s), walk back to
    # x = -6.70 m (4.025 m behind cart_2 rear edge -2.675 m, 4.40 m behind cart_2 center -2.30 m).
    wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (13.55, 0.00, turn_yaw, 0.05, 1.20),
        (round(13.55 - y_ret, 4), round(y_ret, 4), ret_yaw, 0.00, 1.20),
        (-6.70, round(y_ret, 4), ret_yaw, 600.00, 1.20),
    ]
    props, obs = _straight_corridor_racks([-7.5, -3.5, 0.5, 4.5, 8.5, 12.5], y_abs=y_abs)
    person_xml = wfrs._render_realistic_person_xml(
        "walking_worker",
        (1.55, 0.00, 0.0, 0.0),
        tuple(wps),
        actor_model_dir="human_actor_worker_hivis",
        speed_mps=1.20,
        truth_id="convoy_worker",
        truth_role="target",
        corner_radius_m=corner_r,
        accel_mps2=1.8,
        decel_mps2=2.0,
        update_rate_hz=100.0,
    )
    person_xml = _inject_plugin_tags(person_xml, ["<turn_180_duration_s>1.80</turn_180_duration_s>"])

    blob_y = min(0.50, round(half_aisle * 0.45, 3))
    sdf = _wrap_convoy_world(
        world_name=world_name,
        outer_verts_ccw=verts,
        ceiling_slabs=[("ceiling_main_vis", 3.75, 0.0, 25.7, round(wall_y * 2.0 + 0.2, 3))],
        light_xy=[(x, 0.0) for x in (-6.0, 0.0, 6.0, 12.0)],
        blob_xy=[(x, -blob_y if i % 2 == 0 else blob_y) for i, x in enumerate(range(-7, 16, 2))],
        props_xml=props,
        people_xml=[person_xml],
    )
    leg_cart_wheel_clear_m = round((y_ret - 0.175) - 0.2295, 4)
    leg_cart_deck_clear_m = round((y_ret - 0.175) - 0.2250, 4)
    arm_rack_visual_clear_m = round(half_aisle - (y_ret + 0.275), 4)
    arm_rack_post_clear_m = round((half_aisle + 0.005) - (y_ret + 0.275), 4)
    meta = {
        "gate": gate,
        "world": f"human_interaction/{world_name}.sdf",
        "description": (
            f"{gate}: {aisle_clear_m:.2f} m clear aisle between racks; worker walks 12 m at 1.2 m/s, "
            f"turns left on the spot (~1.5 s), walks back along y=+{y_ret:.3f} m to x=-6.70 m (4.025 m behind cart_2 rear)."
        ),
        "convoy_spawns": list(CONVOY_SPAWNS),
        "aisle_clear_between_racks_m": round(aisle_clear_m, 4),
        "aisle_clear_between_rack_posts_m": round(aisle_clear_m + 0.010, 4),
        "worker_return_clearances_m": {
            "return_lane_y_m": round(y_ret, 4),
            "leg_to_centered_cart_wheel_m": leg_cart_wheel_clear_m,
            "leg_to_centered_cart_deck_m": leg_cart_deck_clear_m,
            "arm_to_north_rack_visual_m": arm_rack_visual_clear_m,
            "arm_to_north_rack_post_col_m": arm_rack_post_clear_m,
            "arm_bottom_above_cart_handle_z_m": 0.092,
        },
        "worker": {
            "model": "walking_worker",
            "truth_id": "convoy_worker",
            "straight_speed_mps": 1.20,
            "outbound_distance_m": 12.0,
            "turn_direction": "left_ccw",
            "turn_on_spot_deg": 135.0,
            "turn_on_spot_s": 1.35,
            "return_lane_y_m": round(y_ret, 4),
            "stop_x_m": -6.70,
            "behind_cart2_rear_m": 4.025,
            "waypoints": [{"x": w[0], "y": w[1], "yaw": w[2], "hold_s": w[3], "speed_mps": w[4]} for w in wps],
        },
        "outer_wall_verts_ccw": [list(v) for v in verts],
        "obstacles": obs,
    }
    return sdf, meta


def generate_g7a_turnback_wide() -> tuple[str, dict]:
    """G7a: 3.0 m clear aisle; worker walks 12 m, turns left on the spot, walks back at y=+0.70 m."""
    return _build_turnback_scene(
        gate="G7a",
        world_name="smart_cart_convoy_g7a_turnback_wide",
        aisle_clear_m=3.00,
        y_ret_override=0.700,
    )


def generate_g7b_turnback_narrow(aisle_clear_m: float = 1.50) -> tuple[str, dict]:
    """G7b: narrow aisle (1.50 m default clear between racks) where worker squeezes past centered carts."""
    return _build_turnback_scene(
        gate="G7b",
        world_name="smart_cart_convoy_g7b_turnback_narrow",
        aisle_clear_m=aisle_clear_m,
    )


SCENE_BUILDERS = {
    "turn": ("smart_cart_convoy_3_turn", generate_convoy_world),
    "g1": ("smart_cart_convoy_g1_straight25", generate_g1_straight25),
    "g2": ("smart_cart_convoy_g2_corner90", generate_g2_corner90),
    "g3": ("smart_cart_convoy_g3_three_stops", generate_g3_three_stops),
    "g4": ("smart_cart_convoy_g4_cutin", generate_g4_cutin),
    "g4_closed12": ("smart_cart_convoy_g4_cutin_closed12", generate_g4_cutin_closed12),
    "g6": ("smart_cart_convoy_g6_three_turns60", generate_g6_three_turns60),
    "g7a": ("smart_cart_convoy_g7a_turnback_wide", generate_g7a_turnback_wide),
    "g7b": ("smart_cart_convoy_g7b_turnback_narrow", generate_g7b_turnback_narrow),
}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene", choices=("all", *SCENE_BUILDERS.keys()), default="all")
    p.add_argument("--out-dir", default=OUT_DIR)
    p.add_argument("--out-sdf", default="")
    p.add_argument("--out-route", default="")
    p.add_argument("--g7b-aisle-width", type=float, default=1.50, help="Clear aisle width [m] between racks for G7b (default 1.50)")
    args = p.parse_args(argv)

    os.makedirs(args.out_dir, exist_ok=True)
    keys = list(SCENE_BUILDERS.keys()) if args.scene == "all" else [args.scene]
    for key in keys:
        stem, fn = SCENE_BUILDERS[key]
        sdf, meta = fn(args.g7b_aisle_width) if key == "g7b" else fn()
        out_sdf = args.out_sdf if (len(keys) == 1 and args.out_sdf) else os.path.join(args.out_dir, f"{stem}.sdf")
        out_route = args.out_route if (len(keys) == 1 and args.out_route) else os.path.join(args.out_dir, f"{stem}_route.json")
        with open(out_sdf, "w", encoding="utf-8") as fh:
            fh.write(sdf)
        with open(out_route, "w", encoding="utf-8") as fh:
            json.dump(meta, fh, indent=2)
            fh.write("\n")
        print(f"Wrote {out_sdf} and {out_route}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
