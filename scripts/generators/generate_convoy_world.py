#!/usr/bin/env python3
"""Generate Smart-Cart 3-cart convoy warehouse worlds and route metadata.

Scenes generated (all share the 3-cart single-file spawn: cart_0 (0,0), cart_1 (-1.15,0), cart_2 (-2.30,0)):
  - turn (smart_cart_convoy_3_turn.sdf): L-turn + mid-aisle pause at 0.85/0.75 m/s
  - g1   (smart_cart_convoy_g1_straight25.sdf): 25 m straight at 1.2 m/s, worker stops (also used for G5 blackout)
  - g2   (smart_cart_convoy_g2_corner90.sdf): one 90-deg left corner between racks at 1.2/0.95 m/s
  - g3   (smart_cart_convoy_g3_three_stops.sdf): straight at 1.2 m/s with three 3 s stops
  - g4   (smart_cart_convoy_g4_cutin.sdf): straight at 1.2 m/s with 5.3 m open gap (cart_1 at -6.15, cart_2 at -7.30);
         visible second person triggered by cart_1 (nose 3.6 m before x=4.20) steps in at 1.2 m/s, stands 3 s, walks on
  - g4_closed12 (smart_cart_convoy_g4_cutin_closed12.sdf): informational closed-line 1.2 m/s variant (cart_0 trigger)
  - g6   (smart_cart_convoy_g6_three_turns60.sdf): ~60 m corridor with three 90-deg turns (left, right, left)
  - g7a  (smart_cart_convoy_g7a_turnback_wide.sdf): 3.0 m clear aisle; worker walks 12 m at 1.2 m/s, turns left on the spot (~1.5 s), walks back 0.70 m beside own track to 4 m behind cart_2
  - g7b  (smart_cart_convoy_g7b_turnback_narrow.sdf): narrow aisle (1.50 m clear default, least practical width for our walking_worker; override via --g7b-aisle-width); worker squeezes past centered carts on north side
  - g1_repeating .. g7b_repeating (smart_cart_convoy_*_repeating.sdf): preserved 8 m periodic halls for SLAM tests
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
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


def _pallet_stack_xml(
    name: str,
    x: float,
    y: float,
    sx: float,
    sy: float,
    height: float = 0.86,
    yaw: float = 0.0,
) -> str:
    """Wall-side euro-pallet base + stacked crate with crisp 2D LiDAR footprint at z=0.135 m."""
    base_h = 0.16
    cargo_h = max(0.24, height - base_h)
    cargo_z = base_h + 0.5 * cargo_h
    csx = max(0.20, sx - 0.06)
    csy = max(0.20, sy - 0.06)
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0.000 0 0 {yaw:.4f}</pose>
      <link name="pallet">
        <collision name="base_col"><pose>0 0 {0.5 * base_h:.3f} 0 0 0</pose><geometry><box><size>{sx:.3f} {sy:.3f} {base_h:.3f}</size></box></geometry></collision>
        <visual name="base_vis"><pose>0 0 {0.5 * base_h:.3f} 0 0 0</pose><geometry><box><size>{sx:.3f} {sy:.3f} {base_h:.3f}</size></box></geometry><material><ambient>0.54 0.39 0.22 1</ambient><diffuse>0.58 0.42 0.24 1</diffuse></material></visual>
        <collision name="cargo_col"><pose>0 0 {cargo_z:.3f} 0 0 0</pose><geometry><box><size>{csx:.3f} {csy:.3f} {cargo_h:.3f}</size></box></geometry></collision>
        <visual name="cargo_vis"><pose>0 0 {cargo_z:.3f} 0 0 0</pose><geometry><box><size>{csx:.3f} {csy:.3f} {cargo_h:.3f}</size></box></geometry><material><ambient>0.68 0.54 0.36 1</ambient><diffuse>0.72 0.58 0.40 1</diffuse></material></visual>
      </link>
    </model>"""


def _rack_bay_xml(
    name: str,
    x: float,
    y: float,
    sx: float,
    sy: float,
    height: float = 2.20,
    yaw: float = 0.0,
) -> str:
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
      <pose>{x:.3f} {y:.3f} 0.000 0 0 {yaw:.4f}</pose>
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
    """Original 8 m repeating side racks and pillars (kept for *_repeating SLAM halls)."""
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


# ---------------------------------------------------------------------------
# Non-repeating warehouse aisle builder (walls + door niches + varied racks,
# wall-side pallets, and distinct pillars; strictly preserves clear aisle).
# ---------------------------------------------------------------------------


def _build_stepped_wall_zones(
    s_start: float,
    s_end: float,
    *,
    seed_id: int,
    end_flat_pad: float = 0.60,
    max_extra: float = 1.65,
) -> list[tuple[float, float, float]]:
    """Partition [s_start, s_end] into non-repeating outward wall setbacks (>= 0.0).

    Produces a realistic warehouse perimeter with recessed door niches, loading bays,
    and staggered bay depths while never encroaching inward past extra=0.0.
    """
    rng = random.Random(seed_id)
    if s_end - s_start <= 2.0 * end_flat_pad + 1.2:
        return [(round(s_start, 3), round(s_end, 3), 0.0)]

    zones: list[tuple[float, float, float]] = []
    cur = s_start
    if end_flat_pad > 0.0:
        zones.append((round(cur, 3), round(cur + end_flat_pad, 3), 0.0))
        cur += end_flat_pad

    limit = s_end - end_flat_pad
    depth_levels = [0.00, 0.42, 0.86, 1.32, min(max_extra, 1.78), 0.62, 1.08, min(max_extra, 1.54)]
    prev_extra = 0.0
    step_idx = 0
    while cur < limit - 0.05:
        rem = limit - cur
        if rem <= 2.15:
            seg_len = rem
        else:
            # Keep every flat wall run <= ~2.2 m so no shift > 1 m self-overlaps a long flat wall;
            # mix recessed door niches (1.25-1.85 m) with short/medium stepped wall bays (1.45-2.20 m).
            if step_idx % 3 == 1:
                seg_len = rng.uniform(1.25, 1.85)
            else:
                seg_len = rng.uniform(1.45, 2.20)
            if rem - seg_len < 1.15:
                seg_len = rem
        candidates = [d for d in depth_levels if abs(d - prev_extra) >= 0.36 and d <= max_extra + 1e-6]
        if step_idx % 3 == 1:
            # Door niche: strongly recessed alcove.
            deep = [d for d in candidates if d >= 1.05]
            extra = rng.choice(deep) if deep else rng.choice(candidates)
        else:
            extra = rng.choice(candidates)
        nxt = min(limit, cur + seg_len)
        zones.append((round(cur, 3), round(nxt, 3), round(extra, 3)))
        prev_extra = extra
        cur = nxt
        step_idx += 1

    if end_flat_pad > 0.0:
        zones.append((round(limit, 3), round(s_end, 3), 0.0))

    # Merge any consecutive zones that ended up with identical extra depth.
    merged: list[tuple[float, float, float]] = []
    for a, b, e in zones:
        if b - a < 1e-4:
            continue
        if merged and abs(merged[-1][2] - e) < 1e-4:
            merged[-1] = (merged[-1][0], b, e)
        else:
            merged.append((a, b, e))
    return merged


def _wall_chain_from_zones(
    zones: list[tuple[float, float, float]],
    *,
    axis: str,
    center_c: float,
    wall_base: float,
    side: int,
    reverse: bool = False,
) -> list[tuple[float, float]]:
    """Convert outward wall zones into ordered 2D polygon vertices along one side."""
    ordered = list(reversed(zones)) if reverse else list(zones)
    pts: list[tuple[float, float]] = []
    for a, b, extra in ordered:
        s0, s1 = (b, a) if reverse else (a, b)
        lat = round(center_c + side * (wall_base + extra), 4)
        for s in (s0, s1):
            pt = (round(s, 4), lat) if axis == "x" else (lat, round(s, 4))
            if not pts or math.hypot(pt[0] - pts[-1][0], pt[1] - pts[-1][1]) > 1e-4:
                pts.append(pt)
    return pts


def _append_poly_verts(poly: list[tuple[float, float]], pts: list[tuple[float, float]]) -> None:
    for pt in pts:
        if not poly or math.hypot(pt[0] - poly[-1][0], pt[1] - poly[-1][1]) > 1e-4:
            poly.append(pt)


def _min_wall_extra_over(zones: list[tuple[float, float, float]], s0: float, s1: float) -> float:
    extras = [e for a, b, e in zones if b > s0 + 1e-4 and a < s1 - 1e-4]
    return min(extras) if extras else 0.0


def _overlaps_any_range(s0: float, s1: float, ranges: tuple[tuple[float, float], ...]) -> bool:
    for r0, r1 in ranges:
        if s1 > r0 - 1e-4 and s0 < r1 + 1e-4:
            return True
    return False


def _populate_nonrepeating_side(
    *,
    tag: str,
    axis: str,
    center_c: float,
    side: int,
    s_min: float,
    s_max: float,
    half_clear: float,
    wall_base: float,
    wall_zones: list[tuple[float, float, float]],
    seed_id: int,
    skip_ranges: tuple[tuple[float, float], ...] = (),
    force_flush_anchors: tuple[tuple[float, float], ...] = (),
) -> tuple[list[str], list[dict[str, Any]]]:
    """Place non-repeating racks, wall-side pallets, and pillars strictly outside half_clear.

    Every placed collision box stays >= half_clear from center_c and inside the stepped
    outer wall, breaking longitudinal periodicity at LiDAR height z=0.135 m.
    """
    rng = random.Random(seed_id)
    props: list[str] = []
    obs_meta: list[dict[str, Any]] = []
    occupied: list[tuple[float, float]] = []

    def _emit_item(
        kind: str,
        idx: int,
        sc: float,
        len_along: float,
        dep_across: float,
        setback: float,
        yaw_local: float = 0.0,
    ) -> bool:
        c, s = abs(math.cos(yaw_local)), abs(math.sin(yaw_local))
        aabb_along = len_along * c + dep_across * s
        aabb_across = len_along * s + dep_across * c
        s0 = sc - 0.5 * aabb_along
        s1 = sc + 0.5 * aabb_along
        if s0 < s_min + 0.10 or s1 > s_max - 0.10:
            return False
        if _overlaps_any_range(s0, s1, skip_ranges):
            return False
        if _overlaps_any_range(s0 - 0.18, s1 + 0.18, tuple(occupied)):
            return False

        local_extra = _min_wall_extra_over(wall_zones, s0, s1)
        wall_lim = wall_base + local_extra - 0.08
        avail_band = wall_lim - half_clear
        if aabb_across > avail_band - 1e-4:
            return False
        eff_setback = max(0.0, min(setback, avail_band - aabb_across))
        aabb_along_r = round(aabb_along, 4)
        aabb_across_r = math.ceil(aabb_across * 10000.0) / 10000.0
        # Round outward so abs(lat_center - center_c) - 0.5 * aabb_across_r >= half_clear holds strictly.
        lat_mag = math.ceil((half_clear + eff_setback + 0.5 * aabb_across_r) * 10000.0) / 10000.0
        lat_center = round(center_c + side * lat_mag, 4)
        sc_r = round(sc, 4)

        if axis == "x":
            wx, wy = sc_r, lat_center
            sx, sy = len_along, dep_across
            aabb_x, aabb_y = aabb_along_r, aabb_across_r
            world_yaw = yaw_local
        else:
            wx, wy = lat_center, sc_r
            sx, sy = dep_across, len_along
            aabb_x, aabb_y = aabb_across_r, aabb_along_r
            world_yaw = yaw_local

        name = f"{tag}_{kind}_{idx:02d}"
        if kind == "rack":
            props.append(_rack_bay_xml(name, wx, wy, sx, sy, 2.20, yaw=world_yaw))
        elif kind == "pallet":
            h_pal = round(rng.uniform(0.68, 1.15), 2)
            props.append(_pallet_stack_xml(name, wx, wy, sx, sy, height=h_pal, yaw=world_yaw))
        elif kind == "pillar":
            props.append(
                _box_model_xml(name, wx, wy, 1.40, sx, sy, 2.80, (0.85, 0.65, 0.12, 1.0), yaw=world_yaw)
            )
        else:
            raise ValueError(f"unknown item kind: {kind}")

        obs_meta.append(
            {
                "name": name,
                "kind": kind,
                "center_xy": [round(wx, 4), round(wy, 4)],
                "size_xy": [round(aabb_x, 4), round(aabb_y, 4)],
                "yaw_rad": round(world_yaw, 4),
            }
        )
        occupied.append((s0, s1))
        return True

    idx = 0
    # 1. Optional exact-width flush rack anchors (e.g., G7a 3.00 m / G7b 1.50 m pinch bays).
    for anchor_s, anchor_len in force_flush_anchors:
        if _emit_item("rack", idx, anchor_s, anchor_len, 0.65, setback=0.0, yaw_local=0.0):
            idx += 1

    # 2. Fill remaining length with non-periodic racks, angled/orthogonal wall-side pallets,
    #    and distinct structural pillars at varied outward setbacks.
    rack_lengths = [1.05, 1.75, 1.35, 1.90, 1.15, 1.60, 1.45, 1.85, 1.25, 1.68]
    rack_depths = [0.56, 0.72, 0.62, 0.86, 0.58, 0.78]
    pillar_sizes = [(0.34, 0.34), (0.54, 0.38), (0.38, 0.62), (0.46, 0.44), (0.32, 0.52)]
    pallet_specs = [
        (1.08, 0.74, 0.26),
        (0.92, 0.70, -0.34),
        (1.12, 0.74, 0.0),
        (0.84, 0.84, 0.44),
        (1.02, 0.66, -0.40),
        (0.88, 0.72, 0.30),
    ]
    kind_cycle = ["rack", "pallet", "pillar", "rack", "pallet", "rack", "pillar", "pallet"]
    rng.shuffle(rack_lengths)
    rng.shuffle(pallet_specs)
    rng.shuffle(pillar_sizes)

    cur = s_min + rng.uniform(0.30, 0.85)
    k_ptr = rng.randrange(len(kind_cycle))
    prev_setback = -1.0
    while cur < s_max - 0.55:
        kind = kind_cycle[k_ptr % len(kind_cycle)]
        k_ptr += 1

        placed = False
        if kind == "rack":
            length = rack_lengths[(idx + k_ptr) % len(rack_lengths)] * rng.uniform(0.92, 1.06)
            depth = rack_depths[(idx + k_ptr) % len(rack_depths)]
            # Vary setback strongly across bays so consecutive rack fronts differ by >=0.28 m.
            local_extra = _min_wall_extra_over(wall_zones, cur, cur + length)
            max_sb = max(0.0, (wall_base + local_extra - 0.08 - half_clear) - depth)
            sb_choices = [round(max_sb * f, 3) for f in (0.0, 0.24, 0.48, 0.72, 0.94)]
            distinct_sb = [sb for sb in sb_choices if abs(sb - prev_setback) >= 0.24]
            setback = rng.choice(distinct_sb if distinct_sb else sb_choices)
            # Occasional modest yaw tilt on recessed bays further breaks longitudinal symmetry.
            yaw_rad = 0.0
            if max_sb >= 0.35 and rng.random() < 0.35:
                yaw_rad = rng.choice([-0.18, 0.18, -0.24, 0.24])
            if _emit_item("rack", idx, cur + 0.5 * length, round(length, 3), round(depth, 3), setback, yaw_rad):
                prev_setback = setback
                idx += 1
                cur += length + rng.uniform(0.55, 1.75)
                placed = True
        elif kind == "pallet":
            px, py, pyaw = pallet_specs[(idx + k_ptr) % len(pallet_specs)]
            local_extra = _min_wall_extra_over(wall_zones, cur, cur + px + 0.3)
            c, s = abs(math.cos(pyaw)), abs(math.sin(pyaw))
            aabb_a = px * c + py * s
            aabb_c = px * s + py * c
            max_sb = max(0.0, (wall_base + local_extra - 0.08 - half_clear) - aabb_c)
            setback = round(max_sb * rng.uniform(0.08, 0.94), 3)
            if _emit_item("pallet", idx, cur + 0.5 * aabb_a, px, py, setback, pyaw):
                prev_setback = setback
                idx += 1
                cur += aabb_a + rng.uniform(0.45, 1.45)
                placed = True
            elif _emit_item("pallet", idx, cur + 0.5 * px, px, min(py, 0.60), 0.0, 0.0):
                prev_setback = 0.0
                idx += 1
                cur += px + rng.uniform(0.45, 1.35)
                placed = True
        else:
            pl, pd = pillar_sizes[(idx + k_ptr) % len(pillar_sizes)]
            local_extra = _min_wall_extra_over(wall_zones, cur, cur + pl)
            max_sb = max(0.0, (wall_base + local_extra - 0.08 - half_clear) - pd)
            setback = round(max_sb * rng.choice([0.0, 0.34, 0.68, 0.96]), 3)
            if _emit_item("pillar", idx, cur + 0.5 * pl, pl, pd, setback, 0.0):
                prev_setback = setback
                idx += 1
                cur += pl + rng.uniform(0.55, 1.55)
                placed = True

        if not placed:
            cur += 0.55

    # 3. Guarantee at least one recessed wall-side pallet inside the deepest door niche.
    deep_zones = sorted(wall_zones, key=lambda z: z[2], reverse=True)
    for z0, z1, ze in deep_zones[:2]:
        if ze >= 0.95 and (z1 - z0) >= 1.45:
            zc = 0.5 * (z0 + z1)
            if not _overlaps_any_range(zc - 0.65, zc + 0.65, skip_ranges):
                if _emit_item("pallet", idx, zc, 0.92, 0.68, setback=max(0.25, ze * 0.55), yaw_local=0.28 * side):
                    idx += 1
                    break

    return props, obs_meta


def _build_nonrepeating_straight_hall(
    *,
    x_min: float,
    x_max: float,
    half_clear: float,
    wall_base: float,
    seed_base: int,
    skip_south_ranges: tuple[tuple[float, float], ...] = (),
    skip_north_ranges: tuple[tuple[float, float], ...] = (),
    force_flush_south: tuple[tuple[float, float], ...] = (),
    force_flush_north: tuple[tuple[float, float], ...] = (),
    max_wall_extra: float = 1.65,
) -> tuple[list[tuple[float, float]], list[str], list[dict[str, Any]], float]:
    """Build stepped CCW outer walls and non-repeating south/north warehouse sides."""
    s_zones = _build_stepped_wall_zones(x_min, x_max, seed_id=seed_base + 11, max_extra=max_wall_extra)
    n_zones = _build_stepped_wall_zones(x_min, x_max, seed_id=seed_base + 29, max_extra=max_wall_extra)

    verts: list[tuple[float, float]] = []
    _append_poly_verts(
        verts, _wall_chain_from_zones(s_zones, axis="x", center_c=0.0, wall_base=wall_base, side=-1, reverse=False)
    )
    _append_poly_verts(
        verts, _wall_chain_from_zones(n_zones, axis="x", center_c=0.0, wall_base=wall_base, side=+1, reverse=True)
    )

    props_s, obs_s = _populate_nonrepeating_side(
        tag="south",
        axis="x",
        center_c=0.0,
        side=-1,
        s_min=x_min,
        s_max=x_max,
        half_clear=half_clear,
        wall_base=wall_base,
        wall_zones=s_zones,
        seed_id=seed_base + 101,
        skip_ranges=skip_south_ranges,
        force_flush_anchors=force_flush_south,
    )
    props_n, obs_n = _populate_nonrepeating_side(
        tag="north",
        axis="x",
        center_c=0.0,
        side=+1,
        s_min=x_min,
        s_max=x_max,
        half_clear=half_clear,
        wall_base=wall_base,
        wall_zones=n_zones,
        seed_id=seed_base + 211,
        skip_ranges=skip_north_ranges,
        force_flush_anchors=force_flush_north,
    )
    max_y_extent = max(abs(v[1]) for v in verts)
    return verts, props_s + props_n, obs_s + obs_n, max_y_extent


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


# ---------------------------------------------------------------------------
# G1 .. G7b non-repeating convoy gate worlds (plus *_repeating variants)
# ---------------------------------------------------------------------------


def _generate_g1(repeating: bool = False) -> tuple[str, dict]:
    """G1 (and G5 with HTTP blackout): 25 m straight aisle at 1.2 m/s, worker stops cleanly."""
    wname = "smart_cart_convoy_g1_straight25_repeating" if repeating else "smart_cart_convoy_g1_straight25"
    wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (26.55, 0.00, 0.0, 600.00, 1.20),
    ]
    if repeating:
        verts = [(-4.50, -2.20), (31.50, -2.20), (31.50, 2.20), (-4.50, 2.20)]
        props, obs = _straight_corridor_racks([0.5, 4.5, 8.5, 12.5, 16.5, 20.5, 24.5, 28.5], y_abs=1.72)
        ceil_wy = 4.6
    else:
        verts, props, obs, max_y = _build_nonrepeating_straight_hall(
            x_min=-4.50, x_max=31.50, half_clear=1.395, wall_base=2.20, seed_base=1100
        )
        ceil_wy = round(2.0 * max_y + 0.4, 2)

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
        ceiling_slabs=[("ceiling_main_vis", 13.50, 0.0, 36.2, ceil_wy)],
        light_xy=[(x, 0.0) for x in (-1.0, 6.0, 13.0, 20.0, 27.0)],
        blob_xy=[(x, -0.5 if i % 2 == 0 else 0.5) for i, x in enumerate(range(-2, 30, 2))],
        props_xml=props,
        people_xml=[person_xml],
    )
    meta = {
        "gate": "G1_REPEATING" if repeating else "G1",
        "hall_layout": "repeating_8m" if repeating else "nonrepeating",
        "also_used_for": ["G5_with_d2d_blackout_5s"] if not repeating else ["SLAM_repeating_corridor"],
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


def generate_g1_straight25() -> tuple[str, dict]:
    return _generate_g1(repeating=False)


def generate_g1_straight25_repeating() -> tuple[str, dict]:
    return _generate_g1(repeating=True)


def _generate_g2(repeating: bool = False) -> tuple[str, dict]:
    """G2: one 90-degree left corner between racks, worker at 1.2 m/s on straights."""
    wname = "smart_cart_convoy_g2_corner90_repeating" if repeating else "smart_cart_convoy_g2_corner90"
    wps: list[tuple[float, float, float, float, float]] = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (10.00, 0.00, 0.0, 0.00, 1.20),
    ]
    wps.extend(_arc_waypoints(10.00, 2.00, 2.00, -math.pi / 2.0, 0.0, 0.95, steps=8))
    wps.append((12.00, 15.00, round(math.pi / 2.0, 4), 600.00, 1.20))

    if repeating:
        verts = [
            (-4.50, -2.20),
            (14.20, -2.20),
            (14.20, 18.50),
            (9.80, 18.50),
            (9.80, 2.20),
            (-4.50, 2.20),
        ]
        props = [
            _rack_bay_xml("inner_corner_rack", 9.35, 1.75, 1.10, 0.65, 2.20),
            _rack_bay_xml("outer_corner_south_rack", 12.20, -1.72, 2.20, 0.65, 2.20),
            _rack_bay_xml("outer_corner_east_rack", 13.72, 0.90, 0.65, 2.20, 2.20),
            _rack_bay_xml("leg1_south_a", 0.50, -1.72, 2.10, 0.65, 2.20),
            _rack_bay_xml("leg1_south_b", 4.50, -1.72, 1.65, 0.65, 2.20),
            _rack_bay_xml("leg1_south_c", 8.20, -1.72, 2.00, 0.65, 2.20),
            _rack_bay_xml("leg1_north_a", 0.80, 1.72, 1.70, 0.65, 2.20),
            _rack_bay_xml("leg1_north_b", 5.00, 1.72, 2.20, 0.65, 2.20),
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
        slabs = [("ceiling_leg1_vis", 4.85, 0.0, 18.9, 4.6), ("ceiling_leg2_vis", 12.0, 10.35, 4.6, 16.5)]
    else:
        # Non-repeating stepped perimeter along Leg 1 (south/north) and Leg 2 (east/west).
        l1_s_z = _build_stepped_wall_zones(-4.50, 14.20, seed_id=2201, end_flat_pad=0.80, max_extra=1.55)
        l2_e_z = _build_stepped_wall_zones(-2.20, 18.50, seed_id=2207, end_flat_pad=0.80, max_extra=1.55)
        l2_w_z = _build_stepped_wall_zones(2.20, 18.50, seed_id=2213, end_flat_pad=0.80, max_extra=1.45)
        l1_n_z = _build_stepped_wall_zones(-4.50, 9.80, seed_id=2219, end_flat_pad=0.80, max_extra=1.45)

        verts = []
        _append_poly_verts(verts, _wall_chain_from_zones(l1_s_z, axis="x", center_c=0.0, wall_base=2.20, side=-1))
        _append_poly_verts(verts, _wall_chain_from_zones(l2_e_z, axis="y", center_c=12.0, wall_base=2.20, side=+1))
        _append_poly_verts(
            verts, _wall_chain_from_zones(l2_w_z, axis="y", center_c=12.0, wall_base=2.20, side=-1, reverse=True)
        )
        _append_poly_verts(
            verts, _wall_chain_from_zones(l1_n_z, axis="x", center_c=0.0, wall_base=2.20, side=+1, reverse=True)
        )

        props = [_rack_bay_xml("inner_corner_rack", 9.35, 1.75, 1.10, 0.65, 2.20)]
        obs = [{"name": "inner_corner_rack", "center_xy": [9.35, 1.75], "size_xy": [1.10, 0.65]}]
        for p_list, o_list in (
            _populate_nonrepeating_side(
                tag="l1_s", axis="x", center_c=0.0, side=-1, s_min=-4.30, s_max=13.50,
                half_clear=1.395, wall_base=2.20, wall_zones=l1_s_z, seed_id=2301,
            ),
            _populate_nonrepeating_side(
                tag="l1_n", axis="x", center_c=0.0, side=+1, s_min=-4.30, s_max=8.60,
                half_clear=1.395, wall_base=2.20, wall_zones=l1_n_z, seed_id=2311,
            ),
            _populate_nonrepeating_side(
                tag="l2_e", axis="y", center_c=12.0, side=+1, s_min=-1.20, s_max=18.20,
                half_clear=1.395, wall_base=2.20, wall_zones=l2_e_z, seed_id=2321,
            ),
            _populate_nonrepeating_side(
                tag="l2_w", axis="y", center_c=12.0, side=-1, s_min=2.60, s_max=18.20,
                half_clear=1.395, wall_base=2.20, wall_zones=l2_w_z, seed_id=2331,
            ),
        ):
            props.extend(p_list)
            obs.extend(o_list)
        slabs = [("ceiling_leg1_vis", 5.20, 0.0, 20.6, 8.2), ("ceiling_leg2_vis", 12.0, 10.35, 8.2, 17.0)]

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
        ceiling_slabs=slabs,
        light_xy=[(0.0, 0.0), (6.5, 0.0), (12.0, 2.0), (12.0, 9.0), (12.0, 15.5)],
        blob_xy=[(-2.0, -0.5), (1.0, 0.5), (4.0, -0.5), (7.0, 0.5), (10.5, -0.4), (11.5, 3.0), (12.5, 6.5), (11.5, 10.0), (12.5, 13.5), (11.5, 16.5)],
        props_xml=props,
        people_xml=[person_xml],
    )
    meta = {
        "gate": "G2_REPEATING" if repeating else "G2",
        "hall_layout": "repeating_8m" if repeating else "nonrepeating",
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


def generate_g2_corner90() -> tuple[str, dict]:
    return _generate_g2(repeating=False)


def generate_g2_corner90_repeating() -> tuple[str, dict]:
    return _generate_g2(repeating=True)


def _generate_g3(repeating: bool = False) -> tuple[str, dict]:
    """G3: straight aisle at 1.2 m/s with three 3.0 s worker stops."""
    wname = "smart_cart_convoy_g3_three_stops_repeating" if repeating else "smart_cart_convoy_g3_three_stops"
    wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (8.55, 0.00, 0.0, 3.00, 1.20),
        (16.55, 0.00, 0.0, 3.00, 1.20),
        (24.55, 0.00, 0.0, 3.00, 1.20),
        (29.55, 0.00, 0.0, 600.00, 1.20),
    ]
    if repeating:
        verts = [(-4.50, -2.20), (33.50, -2.20), (33.50, 2.20), (-4.50, 2.20)]
        props, obs = _straight_corridor_racks([0.5, 4.5, 8.5, 12.5, 16.5, 20.5, 24.5, 28.5, 31.5], y_abs=1.72)
        ceil_wy = 4.6
    else:
        verts, props, obs, max_y = _build_nonrepeating_straight_hall(
            x_min=-4.50, x_max=33.50, half_clear=1.395, wall_base=2.20, seed_base=3100
        )
        ceil_wy = round(2.0 * max_y + 0.4, 2)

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
        ceiling_slabs=[("ceiling_main_vis", 14.50, 0.0, 38.2, ceil_wy)],
        light_xy=[(x, 0.0) for x in (-1.0, 6.5, 14.0, 21.5, 29.0)],
        blob_xy=[(x, -0.5 if i % 2 == 0 else 0.5) for i, x in enumerate(range(-2, 32, 2))],
        props_xml=props,
        people_xml=[person_xml],
    )
    meta = {
        "gate": "G3_REPEATING" if repeating else "G3",
        "hall_layout": "repeating_8m" if repeating else "nonrepeating",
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


def generate_g3_three_stops() -> tuple[str, dict]:
    return _generate_g3(repeating=False)


def generate_g3_three_stops_repeating() -> tuple[str, dict]:
    return _generate_g3(repeating=True)


def _generate_g4(repeating: bool = False) -> tuple[str, dict]:
    """G4: straight aisle at 1.2 m/s; open ~5.3 m gap behind cart_0; crossing_person triggered by cart_1."""
    wname = "smart_cart_convoy_g4_cutin_repeating" if repeating else "smart_cart_convoy_g4_cutin"
    g4_spawns = (
        {"name": "cart_0", "role": "lead", "x": 0.00, "y": 0.00, "z": 0.02, "yaw": 0.0},
        {"name": "cart_1", "role": "follower", "x": -6.15, "y": 0.00, "z": 0.02, "yaw": 0.0},
        {"name": "cart_2", "role": "follower", "x": -7.30, "y": 0.00, "z": 0.02, "yaw": 0.0},
    )
    worker_wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (27.55, 0.00, 0.0, 600.00, 1.20),
    ]
    bystander_wps = [
        (4.20, -1.00, round(math.pi / 2.0, 4), 0.00, 1.20),
        (4.20, 0.00, round(math.pi / 2.0, 4), 3.00, 1.20),
        (4.20, 1.85, round(math.pi / 2.0, 4), 600.00, 1.20),
    ]
    if repeating:
        verts = [(-10.00, -2.60), (32.50, -2.60), (32.50, 2.60), (-10.00, 2.60)]
        props, obs = _straight_corridor_racks(
            [-7.5, -3.5, 0.2, 8.2, 12.2, 16.2, 20.2, 24.2, 28.2],
            y_abs=2.12,
            skip_south_range=(2.0, 6.4),
            skip_north_range=(2.0, 6.4),
        )
        ceil_wy = 5.4
    else:
        # Keep wide open alcove around crossing_person x=4.20 ([2.2, 6.2] clear >=1.5 m from every waypoint).
        verts, props, obs, max_y = _build_nonrepeating_straight_hall(
            x_min=-10.00,
            x_max=32.50,
            half_clear=1.795,
            wall_base=2.60,
            seed_base=4127,
            skip_south_ranges=((2.35, 6.05),),
            skip_north_ranges=((2.35, 6.05),),
        )
        ceil_wy = round(2.0 * max_y + 0.4, 2)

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
            "<trigger_line_xy>0.17 2.50 0.17 -2.50</trigger_line_xy>",
            "<trigger_line_crossing>true</trigger_line_crossing>",
            "<trigger_line_side>positive</trigger_line_side>",
            "<trigger_min_sim_s>1.0</trigger_min_sim_s>",
        ],
    )
    sdf = _wrap_convoy_world(
        world_name=wname,
        outer_verts_ccw=verts,
        ceiling_slabs=[("ceiling_main_vis", 11.25, 0.0, 42.7, ceil_wy)],
        light_xy=[(x, 0.0) for x in (-6.5, 0.0, 6.5, 13.5, 20.5, 27.5)],
        blob_xy=[(x, -0.6 if i % 2 == 0 else 0.6) for i, x in enumerate(range(-8, 31, 2))],
        props_xml=props,
        people_xml=[worker_xml, bystander_xml],
    )
    meta = {
        "gate": "G4_REPEATING" if repeating else "G4",
        "hall_layout": "repeating_8m" if repeating else "nonrepeating",
        "world": f"human_interaction/{wname}.sdf",
        "description": (
            "G4: straight aisle at 1.2 m/s with 5.345 m open gap behind cart_0 (cart_1 at -6.15, cart_2 at -7.30); "
            "visible crossing_person at x=4.20 triggered by cart_1 (nose 3.60 m before x=4.20), stands 3 s, walks on."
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
            "trigger_line_x_m": 0.17,
            "trigger_cart1_nose_x_m": 0.60,
            "trigger_lead_distance_m": 3.60,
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


def generate_g4_cutin() -> tuple[str, dict]:
    return _generate_g4(repeating=False)


def generate_g4_cutin_repeating() -> tuple[str, dict]:
    return _generate_g4(repeating=True)


def generate_g4_cutin_closed12() -> tuple[str, dict]:
    """Informational closed-line 1.2 m/s cut-in variant (previous G4 layout, cart_0 trigger)."""
    wname = "smart_cart_convoy_g4_cutin_closed12"
    worker_wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (27.55, 0.00, 0.0, 600.00, 1.20),
    ]
    bystander_wps = [
        (11.80, -1.35, round(math.pi / 2.0, 4), 0.00, 1.40),
        (11.80, 0.00, round(math.pi / 2.0, 4), 3.00, 1.40),
        (11.80, 1.85, round(math.pi / 2.0, 4), 600.00, 1.20),
    ]
    verts, props, obs, max_y = _build_nonrepeating_straight_hall(
        x_min=-4.50,
        x_max=32.50,
        half_clear=1.795,
        wall_base=2.60,
        seed_base=4600,
        skip_south_ranges=((9.95, 13.65),),
        skip_north_ranges=((9.95, 13.65),),
    )
    ceil_wy = round(2.0 * max_y + 0.4, 2)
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
        ceiling_slabs=[("ceiling_main_vis", 14.00, 0.0, 37.2, ceil_wy)],
        light_xy=[(x, 0.0) for x in (-1.0, 6.0, 12.0, 19.0, 26.5)],
        blob_xy=[(x, -0.6 if i % 2 == 0 else 0.6) for i, x in enumerate(range(-2, 31, 2))],
        props_xml=props,
        people_xml=[worker_xml, bystander_xml],
    )
    meta = {
        "gate": "G4_CLOSED12_INFO",
        "hall_layout": "nonrepeating",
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


def _generate_g6(repeating: bool = False) -> tuple[str, dict]:
    """G6: ~60 m corridor with three 90-degree turns (left, right, left) flanked by walls and racks."""
    wname = "smart_cart_convoy_g6_three_turns60_repeating" if repeating else "smart_cart_convoy_g6_three_turns60"
    wps: list[tuple[float, float, float, float, float]] = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (16.55, 0.00, 0.0, 0.00, 1.20),
    ]
    wps.extend(_arc_waypoints(16.55, 2.00, 2.00, -math.pi / 2.0, 0.0, 0.95, steps=8))
    wps.append((18.55, 14.00, round(math.pi / 2.0, 4), 0.00, 1.20))
    wps.extend(_arc_waypoints(20.55, 14.00, 2.00, math.pi, math.pi / 2.0, 0.95, steps=8))
    wps.append((32.55, 16.00, 0.0, 0.00, 1.20))
    wps.extend(_arc_waypoints(32.55, 18.00, 2.00, -math.pi / 2.0, 0.0, 0.95, steps=8))
    wps.append((34.55, 30.00, round(math.pi / 2.0, 4), 600.00, 1.20))

    if repeating:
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
        racks_spec = [
            ("l1_s0", 0.50, -1.72, 2.10, 0.65),
            ("l1_s1", 4.80, -1.72, 1.65, 0.65),
            ("l1_s2", 9.20, -1.72, 2.20, 0.65),
            ("l1_s3", 13.60, -1.72, 1.80, 0.65),
            ("l1_n0", 1.00, 1.72, 1.70, 0.65),
            ("l1_n1", 5.50, 1.72, 2.20, 0.65),
            ("l1_n2", 10.20, 1.72, 1.80, 0.65),
            ("c1_inner", 15.90, 1.75, 1.10, 0.65),
            ("l2_w0", 16.83, 5.20, 0.65, 2.10),
            ("l2_w1", 16.83, 9.80, 0.65, 1.75),
            ("l2_w2", 16.83, 14.50, 0.65, 2.10),
            ("l2_e0", 20.27, 4.40, 0.65, 1.85),
            ("l2_e1", 20.27, 8.80, 0.65, 2.20),
            ("c2_inner", 21.20, 14.25, 1.10, 0.65),
            ("l3_s0", 24.80, 14.28, 2.10, 0.65),
            ("l3_s1", 29.20, 14.28, 1.75, 0.65),
            ("l3_n0", 23.20, 17.72, 1.85, 0.65),
            ("l3_n1", 27.80, 17.72, 2.20, 0.65),
            ("c3_inner", 31.90, 17.75, 1.10, 0.65),
            ("l4_w0", 32.83, 21.40, 0.65, 2.10),
            ("l4_w1", 32.83, 26.00, 0.65, 1.75),
            ("l4_w2", 32.83, 30.40, 0.65, 2.00),
            ("l4_e0", 36.27, 20.50, 0.65, 1.85),
            ("l4_e1", 36.27, 25.00, 0.65, 2.20),
            ("l4_e2", 36.27, 29.60, 0.65, 1.80),
        ]
        props = [_rack_bay_xml(n, x, y, sx, sy, 2.20) for n, x, y, sx, sy in racks_spec]
        obs = [{"name": n, "center_xy": [x, y], "size_xy": [sx, sy]} for n, x, y, sx, sy in racks_spec]
        slabs = [
            ("ceiling_l1_vis", 8.125, 0.0, 25.4, 4.6),
            ("ceiling_l2_vis", 18.55, 8.0, 4.6, 20.6),
            ("ceiling_l3_vis", 26.55, 16.0, 20.6, 4.6),
            ("ceiling_l4_vis", 34.55, 23.65, 4.6, 19.9),
        ]
    else:
        # 8 distinct non-repeating outer wall chains along all 4 legs (outward-only, flat corner pads).
        l1_s_z = _build_stepped_wall_zones(-4.50, 20.75, seed_id=6199, end_flat_pad=0.90, max_extra=1.55)
        l2_e_z = _build_stepped_wall_zones(-2.20, 13.80, seed_id=6107, end_flat_pad=1.10, max_extra=1.45)
        l3_s_z = _build_stepped_wall_zones(20.75, 36.75, seed_id=6113, end_flat_pad=1.10, max_extra=1.45)
        l4_e_z = _build_stepped_wall_zones(13.80, 33.50, seed_id=6119, end_flat_pad=0.90, max_extra=1.55)
        l4_w_z = _build_stepped_wall_zones(18.20, 33.50, seed_id=6125, end_flat_pad=1.10, max_extra=1.45)
        l3_n_z = _build_stepped_wall_zones(16.35, 32.35, seed_id=6131, end_flat_pad=1.10, max_extra=1.45)
        l2_w_z = _build_stepped_wall_zones(2.20, 18.20, seed_id=6137, end_flat_pad=1.10, max_extra=1.45)
        l1_n_z = _build_stepped_wall_zones(-4.50, 16.35, seed_id=6241, end_flat_pad=1.10, max_extra=1.45)

        verts = []
        _append_poly_verts(verts, _wall_chain_from_zones(l1_s_z, axis="x", center_c=0.0, wall_base=2.20, side=-1))
        _append_poly_verts(verts, _wall_chain_from_zones(l2_e_z, axis="y", center_c=18.55, wall_base=2.20, side=+1))
        _append_poly_verts(verts, _wall_chain_from_zones(l3_s_z, axis="x", center_c=16.0, wall_base=2.20, side=-1))
        _append_poly_verts(verts, _wall_chain_from_zones(l4_e_z, axis="y", center_c=34.55, wall_base=2.20, side=+1))
        _append_poly_verts(
            verts, _wall_chain_from_zones(l4_w_z, axis="y", center_c=34.55, wall_base=2.20, side=-1, reverse=True)
        )
        _append_poly_verts(
            verts, _wall_chain_from_zones(l3_n_z, axis="x", center_c=16.0, wall_base=2.20, side=+1, reverse=True)
        )
        _append_poly_verts(
            verts, _wall_chain_from_zones(l2_w_z, axis="y", center_c=18.55, wall_base=2.20, side=-1, reverse=True)
        )
        _append_poly_verts(
            verts, _wall_chain_from_zones(l1_n_z, axis="x", center_c=0.0, wall_base=2.20, side=+1, reverse=True)
        )

        inner_corners = [
            ("c1_inner", 15.90, 1.75, 1.10, 0.65),
            ("c2_inner", 21.20, 14.25, 1.10, 0.65),
            ("c3_inner", 31.90, 17.75, 1.10, 0.65),
        ]
        props = [_rack_bay_xml(n, x, y, sx, sy, 2.20) for n, x, y, sx, sy in inner_corners]
        obs = [{"name": n, "center_xy": [x, y], "size_xy": [sx, sy]} for n, x, y, sx, sy in inner_corners]

        for p_list, o_list in (
            _populate_nonrepeating_side(
                tag="l1_s", axis="x", center_c=0.0, side=-1, s_min=-4.30, s_max=19.80,
                half_clear=1.395, wall_base=2.20, wall_zones=l1_s_z, seed_id=6299,
            ),
            _populate_nonrepeating_side(
                tag="l1_n", axis="x", center_c=0.0, side=+1, s_min=-4.30, s_max=15.00,
                half_clear=1.395, wall_base=2.20, wall_zones=l1_n_z, seed_id=6309,
            ),
            _populate_nonrepeating_side(
                tag="l2_e", axis="y", center_c=18.55, side=+1, s_min=-1.20, s_max=12.60,
                half_clear=1.395, wall_base=2.20, wall_zones=l2_e_z, seed_id=6221,
            ),
            _populate_nonrepeating_side(
                tag="l2_w", axis="y", center_c=18.55, side=-1, s_min=2.60, s_max=17.40,
                half_clear=1.395, wall_base=2.20, wall_zones=l2_w_z, seed_id=6231,
            ),
            _populate_nonrepeating_side(
                tag="l3_s", axis="x", center_c=16.0, side=-1, s_min=22.10, s_max=35.80,
                half_clear=1.395, wall_base=2.20, wall_zones=l3_s_z, seed_id=6241,
            ),
            _populate_nonrepeating_side(
                tag="l3_n", axis="x", center_c=16.0, side=+1, s_min=17.40, s_max=31.00,
                half_clear=1.395, wall_base=2.20, wall_zones=l3_n_z, seed_id=6251,
            ),
            _populate_nonrepeating_side(
                tag="l4_e", axis="y", center_c=34.55, side=+1, s_min=14.80, s_max=33.20,
                half_clear=1.395, wall_base=2.20, wall_zones=l4_e_z, seed_id=6261,
            ),
            _populate_nonrepeating_side(
                tag="l4_w", axis="y", center_c=34.55, side=-1, s_min=18.60, s_max=33.20,
                half_clear=1.395, wall_base=2.20, wall_zones=l4_w_z, seed_id=6271,
            ),
        ):
            props.extend(p_list)
            obs.extend(o_list)
        slabs = [
            ("ceiling_l1_vis", 8.125, 0.0, 26.8, 8.2),
            ("ceiling_l2_vis", 18.55, 8.0, 8.2, 22.0),
            ("ceiling_l3_vis", 26.55, 16.0, 22.0, 8.2),
            ("ceiling_l4_vis", 34.55, 23.65, 8.2, 21.4),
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
        ceiling_slabs=slabs,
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
        "gate": "G6_REPEATING" if repeating else "G6",
        "hall_layout": "repeating_8m" if repeating else "nonrepeating",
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


def generate_g6_three_turns60() -> tuple[str, dict]:
    return _generate_g6(repeating=False)


def generate_g6_three_turns60_repeating() -> tuple[str, dict]:
    return _generate_g6(repeating=True)


def _build_turnback_scene(
    *,
    gate: str,
    world_name: str,
    aisle_clear_m: float,
    y_ret_override: float | None = None,
    repeating: bool = False,
    seed_base: int = 7100,
) -> tuple[str, dict]:
    """Build G7a (wide) or G7b (narrow) aisle turnaround scene with same 3 spawns as G1."""
    if aisle_clear_m < 1.38:
        raise ValueError(f"aisle_clear_m={aisle_clear_m:.3f} < 1.38 m leaves zero 3D fit for walking_worker beside centered carts")
    half_aisle = aisle_clear_m * 0.5
    rack_depth = 0.65
    y_abs = round(half_aisle + rack_depth * 0.5, 4)
    wall_y = round(half_aisle + rack_depth + 0.15, 4)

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
    wps = [
        (1.55, 0.00, 0.0, 4.00, 1.20),
        (13.55, 0.00, turn_yaw, 0.05, 1.20),
        (round(13.55 - y_ret, 4), round(y_ret, 4), ret_yaw, 0.00, 1.20),
        (-6.70, round(y_ret, 4), ret_yaw, 600.00, 1.20),
    ]
    if repeating:
        verts = [(-9.00, -wall_y), (16.50, -wall_y), (16.50, wall_y), (-9.00, wall_y)]
        props, obs = _straight_corridor_racks([-7.5, -3.5, 0.5, 4.5, 8.5, 12.5], y_abs=y_abs)
        ceil_wy = round(wall_y * 2.0 + 0.2, 3)
    else:
        # Keep exact minimum clear width == aisle_clear_m via two short flush anchor bays on each side
        # beside the carts/turnaround corridor, while varying every other bay, niche, and pallet outward.
        verts, props, obs, max_y = _build_nonrepeating_straight_hall(
            x_min=-9.00,
            x_max=16.50,
            half_clear=half_aisle,
            wall_base=wall_y,
            seed_base=seed_base,
            force_flush_south=((-1.30, 1.05), (7.60, 1.00)),
            force_flush_north=((-0.20, 1.00), (9.40, 1.05)),
            max_wall_extra=2.10,
        )
        ceil_wy = round(max_y * 2.0 + 0.4, 3)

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
        ceiling_slabs=[("ceiling_main_vis", 3.75, 0.0, 25.7, ceil_wy)],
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
        "gate": f"{gate}_REPEATING" if repeating else gate,
        "hall_layout": "repeating_8m" if repeating else "nonrepeating",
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
        repeating=False,
        seed_base=7100,
    )


def generate_g7a_turnback_wide_repeating() -> tuple[str, dict]:
    return _build_turnback_scene(
        gate="G7a",
        world_name="smart_cart_convoy_g7a_turnback_wide_repeating",
        aisle_clear_m=3.00,
        y_ret_override=0.700,
        repeating=True,
    )


def generate_g7b_turnback_narrow(aisle_clear_m: float = 1.50) -> tuple[str, dict]:
    """G7b: narrow aisle (1.50 m default clear between racks) where worker squeezes past centered carts."""
    return _build_turnback_scene(
        gate="G7b",
        world_name="smart_cart_convoy_g7b_turnback_narrow",
        aisle_clear_m=aisle_clear_m,
        repeating=False,
        seed_base=7919,
    )


def generate_g7b_turnback_narrow_repeating(aisle_clear_m: float = 1.50) -> tuple[str, dict]:
    return _build_turnback_scene(
        gate="G7b",
        world_name="smart_cart_convoy_g7b_turnback_narrow_repeating",
        aisle_clear_m=aisle_clear_m,
        repeating=True,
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
    "g1_repeating": ("smart_cart_convoy_g1_straight25_repeating", generate_g1_straight25_repeating),
    "g2_repeating": ("smart_cart_convoy_g2_corner90_repeating", generate_g2_corner90_repeating),
    "g3_repeating": ("smart_cart_convoy_g3_three_stops_repeating", generate_g3_three_stops_repeating),
    "g4_repeating": ("smart_cart_convoy_g4_cutin_repeating", generate_g4_cutin_repeating),
    "g6_repeating": ("smart_cart_convoy_g6_three_turns60_repeating", generate_g6_three_turns60_repeating),
    "g7a_repeating": ("smart_cart_convoy_g7a_turnback_wide_repeating", generate_g7a_turnback_wide_repeating),
    "g7b_repeating": ("smart_cart_convoy_g7b_turnback_narrow_repeating", generate_g7b_turnback_narrow_repeating),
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
        sdf, meta = fn(args.g7b_aisle_width) if key in ("g7b", "g7b_repeating") else fn()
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
