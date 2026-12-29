#!/usr/bin/env python3
"""Generate the 3-cart Smart-Cart convoy 90-degree turn warehouse world and route metadata.

Matches the multi-cart ECO-Cart convoy scenario:
  - 3 Smart-Carts (cart_0 lead, cart_1 middle, cart_2 rear) spawned in tight single-file
    convoy formation (1.15 m center-to-center -> 34.5 cm bumper-to-bumper gap).
  - Walking worker starts 1.12 m ahead of cart_0, holds 4.0 s for SLAM/D2D init, walks
    straight +X, makes a smooth R=2.0 m 90-degree left turn around an inner-corner rack
    (testing train-like path following without cutting corners), pauses 3.0 s (testing
    accordion braking over D2D), and continues down the +Y aisle.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import worker_follow_realistic_scenes as wfrs  # noqa: E402


WORLD_NAME = "smart_cart_convoy_3_turn"
OUT_SDF = os.path.join(SIM_DIR, "worlds", "human_interaction", f"{WORLD_NAME}.sdf")
OUT_ROUTE_JSON = os.path.join(SIM_DIR, "worlds", "human_interaction", f"{WORLD_NAME}_route.json")

CONVOY_SPAWNS = (
    {"name": "cart_0", "role": "lead", "x": 0.00, "y": 0.00, "z": 0.02, "yaw": 0.0},
    {"name": "cart_1", "role": "follower", "x": -1.15, "y": 0.00, "z": 0.02, "yaw": 0.0},
    {"name": "cart_2", "role": "follower", "x": -2.30, "y": 0.00, "z": 0.02, "yaw": 0.0},
)

# L-shaped warehouse aisle (CCW polygon):
#   Leg 1 (+X): x in [-4.5, 12.2], y in [-2.0, 2.0]  (4.0 m wide)
#   Leg 2 (+Y): x in [ 7.8, 12.2], y in [ 2.0, 15.5] (4.4 m wide)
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
    """Simple multi-tier industrial rack bay with crisp 2D LiDAR uprights and colored shelf boxes."""
    ux = max(0.08, sx / 2.0 - 0.05)
    uy = max(0.08, sy / 2.0 - 0.05)
    parts = []
    # 4 corner steel uprights (visible to 2D LiDAR at scan height ~0.25-0.35 m)
    for idx, (dx, dy) in enumerate(((-ux, -uy), (ux, -uy), (ux, uy), (-ux, uy))):
        parts.append(
            f'        <collision name="post_{idx}_col"><pose>{dx:.3f} {dy:.3f} {height / 2.0:.3f} 0 0 0</pose>'
            f'<geometry><box><size>0.090 0.090 {height:.3f}</size></box></geometry></collision>\n'
            f'        <visual name="post_{idx}_vis"><pose>{dx:.3f} {dy:.3f} {height / 2.0:.3f} 0 0 0</pose>'
            f'<geometry><box><size>0.090 0.090 {height:.3f}</size></box></geometry>'
            '<material><ambient>0.16 0.34 0.56 1</ambient><diffuse>0.16 0.34 0.56 1</diffuse></material></visual>'
        )
    # Palletized lower cargo block (solid at LiDAR height + visual shelf)
    parts.append(
        f'        <collision name="cargo_low_col"><pose>0 0 0.380 0 0 0</pose>'
        f'<geometry><box><size>{sx - 0.10:.3f} {sy - 0.10:.3f} 0.760</size></box></geometry></collision>\n'
        f'        <visual name="cargo_low_vis"><pose>0 0 0.380 0 0 0</pose>'
        f'<geometry><box><size>{sx - 0.10:.3f} {sy - 0.10:.3f} 0.760</size></box></geometry>'
        '<material><ambient>0.64 0.48 0.30 1</ambient><diffuse>0.64 0.48 0.30 1</diffuse></material></visual>'
    )
    # Upper shelf beam & boxes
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


def build_worker_waypoints() -> list[tuple[float, float, float, float, float]]:
    """Build smooth L-turn trajectory with 4.0 s start hold and 3.0 s mid-aisle brake pause."""
    wps: list[tuple[float, float, float, float, float]] = [
        (1.55, 0.00, 0.0, 4.00, 0.85),
        (8.00, 0.00, 0.0, 0.00, 0.85),
    ]
    # Smooth 90-degree left arc: center (8.00, 2.00), R = 2.00 m, theta from -pi/2 to 0.
    cx, cy, radius = 8.00, 2.00, 2.00
    steps = 8
    for k in range(1, steps + 1):
        theta = -math.pi / 2.0 + (math.pi / 2.0) * (k / steps)
        wx = cx + radius * math.cos(theta)
        wy = cy + radius * math.sin(theta)
        wyaw = theta + math.pi / 2.0
        wps.append((round(wx, 4), round(wy, 4), round(wyaw, 4), 0.00, 0.75))
    # Straight +Y with a 3.0 s accordion-brake stop at y=6.00, then finish at y=12.50.
    wps.append((10.00, 6.00, round(math.pi / 2.0, 4), 3.00, 0.85))
    wps.append((10.00, 12.50, round(math.pi / 2.0, 4), 600.00, 0.85))
    return wps


def generate_convoy_world() -> tuple[str, dict]:
    wps = build_worker_waypoints()
    walls_xml = wfrs._polygon_walls_xml("convoy_warehouse_walls", OUTER_WALL_VERTS_CCW)

    # Props: inner-corner guard pillar/rack + aisle racks & pillars for crisp SLAM localization.
    props = [
        # Inner corner guard rack (closest face at x=8.25, y=1.65 -> 1.25 m clear of R=2.0 m arc,
        # catches naive corner-cutting straight-line shortcuts!)
        _rack_bay_xml("inner_corner_rack", 7.55, 1.55, 1.10, 0.65, 2.10),
        # Leg 1 (+X) side racks (keep y in [-1.25, +1.25] completely clear -> 2.50 m navigable lane)
        _rack_bay_xml("aisle1_south_rack_a", 0.50, -1.55, 2.20, 0.65, 2.20),
        _rack_bay_xml("aisle1_south_rack_b", 4.50, -1.55, 2.20, 0.65, 2.20),
        _rack_bay_xml("aisle1_north_rack_a", 0.50, 1.55, 2.20, 0.65, 2.20),
        _rack_bay_xml("aisle1_north_rack_b", 4.50, 1.55, 2.20, 0.65, 2.20),
        # Outer corner safety bollards / pillars for unmistakable LiDAR corner registration
        _box_model_xml("outer_corner_pillar", 11.85, -1.65, 1.40, 0.45, 0.45, 2.80, (0.85, 0.65, 0.12, 1.0)),
        # Leg 2 (+Y) side racks (keep x in [8.70, 11.30] completely clear -> 2.60 m navigable lane)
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

    # Overhead lights covering both legs of the L-aisle.
    lights = []
    for idx, (lx, ly) in enumerate(((0.0, 0.0), (6.5, 0.0), (10.0, 2.0), (10.0, 8.5), (10.0, 13.5)), start=1):
        lights.append(
            f"""    <light type="point" name="bay_light_{idx}">
      <cast_shadows>false</cast_shadows>
      <pose>{lx:.2f} {ly:.2f} 3.65 0 0 0</pose>
      <diffuse>0.46 0.47 0.49 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation><range>22</range><constant>0.45</constant><linear>0.04</linear><quadratic>0.002</quadratic></attenuation>
    </light>"""
        )

    # Ceiling slabs over both aisles + emissive ceiling blobs for IR camera / vision localization.
    blob_coords = [
        (-2.0, -0.5), (-0.5, 0.6), (1.2, -0.4), (3.0, 0.5), (4.8, -0.6), (6.6, 0.4), (8.4, -0.5), (10.2, 0.4),
        (9.4, 2.6), (10.6, 4.4), (9.3, 6.2), (10.7, 8.0), (9.4, 9.8), (10.6, 11.6), (9.5, 13.4),
    ]
    blob_lines = []
    for idx, (bx, by) in enumerate(blob_coords):
        blob_lines.append(
            f'        <visual name="ceiling_blob_{idx:03d}"><pose>{bx:.3f} {by:.3f} 3.848 0 0 0</pose>'
            '<geometry><cylinder><radius>0.012</radius><length>0.004</length></cylinder></geometry>'
            '<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><emissive>1 1 1 1</emissive></material></visual>'
        )

    sdf = f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/generate_convoy_world.py ({WORLD_NAME}); edit the generator, not this file. -->
<sdf version="1.9">
  <world name="{WORLD_NAME}">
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
      <pose>6 4 14 0 0 0</pose>
      <diffuse>0.80 0.80 0.78 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.30 0.25 -0.92</direction>
    </light>
{chr(10).join(lights)}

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

    <model name="warehouse_ceiling">
      <static>true</static>
      <link name="ceiling">
        <visual name="ceiling_leg1_vis">
          <pose>3.850 0.000 3.910 0 0 0</pose>
          <geometry><box><size>16.900 4.200 0.120</size></box></geometry>
          <material><ambient>0.52 0.54 0.57 1</ambient><diffuse>0.60 0.62 0.65 1</diffuse></material>
        </visual>
        <visual name="ceiling_leg2_vis">
          <pose>10.000 8.750 3.910 0 0 0</pose>
          <geometry><box><size>4.600 13.700 0.120</size></box></geometry>
          <material><ambient>0.52 0.54 0.57 1</ambient><diffuse>0.60 0.62 0.65 1</diffuse></material>
        </visual>
      </link>
    </model>

    <model name="warehouse_ceiling_blobs">
      <static>true</static>
      <link name="blobs">
{chr(10).join(blob_lines)}
      </link>
    </model>

{walls_xml}

{chr(10).join(props)}

{person_xml}
  </world>
</sdf>
"""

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
    }
    return sdf, route_meta


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out-sdf", default=OUT_SDF)
    p.add_argument("--out-route", default=OUT_ROUTE_JSON)
    args = p.parse_args(argv)
    sdf, meta = generate_convoy_world()
    os.makedirs(os.path.dirname(os.path.abspath(args.out_sdf)), exist_ok=True)
    with open(args.out_sdf, "w", encoding="utf-8") as fh:
        fh.write(sdf)
    with open(args.out_route, "w", encoding="utf-8") as fh:
        json.dump(meta, fh, indent=2)
        fh.write("\n")
    print(f"Wrote {args.out_sdf} and {args.out_route}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
