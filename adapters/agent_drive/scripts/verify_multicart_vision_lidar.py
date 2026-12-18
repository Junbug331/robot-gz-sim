#!/usr/bin/env python3
"""Multi-cart Smart-Cart Vision + LiDAR E2E & contract verifier (2-cart / 3-cart convoys).

Modes:
  --offline      Zero-Docker verification of:
                   1. 1920x1080 `camera_0` calibration & `3.50 m` ceiling halo landmarks
                   2. 2-cart and 3-cart port & ROS namespace isolation (zero collisions)
                   3. 3-zone Vision + LiDAR handoff geometry across convoy waypoints
  --write-world  Deterministically regenerate `worlds/warehouse/warehouse_multicart_vision_lidar.sdf`
  --sim-only     Live Gazebo GZS1 stream verification across N carts (`port_base + i * stride`)
  --live         Live Gazebo + `agent_drive_web_live` multi-cart verification (`--web-ports`)
"""

from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path
import struct
import sys
import time
import urllib.request
import xml.etree.ElementTree as ET
from typing import Any

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SIM_ROOT = SCRIPT_DIR.parents[2]
CHECKS_DIR = SIM_ROOT / "scripts" / "checks"
GENERATORS_DIR = SIM_ROOT / "scripts" / "generators"
RUNTIME_DIR = SIM_ROOT / "scripts" / "runtime"
BRIDGE_SCRIPTS = SIM_ROOT / "ros2_ws" / "src" / "gazebo_sim_bridge" / "scripts"

for _p in (str(SCRIPT_DIR), str(CHECKS_DIR), str(GENERATORS_DIR), str(RUNTIME_DIR), str(BRIDGE_SCRIPTS)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import ceiling_blobs_lib as cbl  # noqa: E402
import check_fleet_config as cfc  # noqa: E402
import check_world_primitives  # noqa: E402
import fleet_allocator as fa  # noqa: E402
import generate_world_map as gwm  # noqa: E402
import gzs1_wire  # noqa: E402
from zmtp_parity_check import CannotRunError, ZmtpClient  # noqa: E402

DEFAULT_WORLD_REL = "warehouse/warehouse_multicart_vision_lidar.sdf"
DEFAULT_WORLD_PATH = SIM_ROOT / "worlds" / DEFAULT_WORLD_REL

CEILING_Z_M = 3.50
WALL_H_M = 3.50
WALL_T_M = 0.20

# 3-zone warehouse bounds sized for 2-cart / 3-cart convoys with 6.0 m central portals (y in [-3.0, +3.0]).
ZONE_A_BOUNDS = (-8.0, 8.0, -7.0, 7.0)
ZONE_B_BOUNDS = (8.0, 30.0, -12.0, 12.0)
ZONE_C_BOUNDS = (-20.0, -8.0, -7.0, 7.0)

EXPECTED_CAM0_WIDTH = 1920
EXPECTED_CAM0_HEIGHT = 1080
EXPECTED_CAM0_FPS = 30


# ---------------------------------------------------------------------------
# Deterministic 3-zone multi-cart warehouse SDF generator
# ---------------------------------------------------------------------------

def _box_link_parts(
    name: str,
    world_cx: float,
    world_cy: float,
    world_cz: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: tuple[float, float, float],
    yaw: float = 0.0,
) -> str:
    r, g, b = rgba
    return (
        f'        <collision name="{name}_col">\n'
        f"          <pose>{world_cx:.3f} {world_cy:.3f} {world_cz:.3f} 0 0 {yaw:.4f}</pose>\n"
        f"          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>\n"
        f"        </collision>\n"
        f'        <visual name="{name}_vis">\n'
        f"          <pose>{world_cx:.3f} {world_cy:.3f} {world_cz:.3f} 0 0 {yaw:.4f}</pose>\n"
        f"          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>\n"
        f"          <material><ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>"
        f"<diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>\n"
        f"        </visual>"
    )


def _cyl_link_parts(
    name: str,
    world_cx: float,
    world_cy: float,
    world_cz: float,
    radius: float,
    length: float,
    rgba: tuple[float, float, float],
) -> str:
    r, g, b = rgba
    return (
        f'        <collision name="{name}_col">\n'
        f"          <pose>{world_cx:.3f} {world_cy:.3f} {world_cz:.3f} 0 0 0</pose>\n"
        f"          <geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>\n"
        f"        </collision>\n"
        f'        <visual name="{name}_vis">\n'
        f"          <pose>{world_cx:.3f} {world_cy:.3f} {world_cz:.3f} 0 0 0</pose>\n"
        f"          <geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>\n"
        f"          <material><ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>"
        f"<diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>\n"
        f"        </visual>"
    )


def generate_multicart_ceiling_blobs() -> list[tuple[float, float, float]]:
    """Generate deterministic 3.50 m irregular ceiling blobs in Zone A & Zone B (strictly 0 in Zone C)."""
    blobs_a = cbl.generate_sparse_ceiling_blobs(
        ZONE_A_BOUNDS[0],
        ZONE_A_BOUNDS[1],
        ZONE_A_BOUNDS[2],
        ZONE_A_BOUNDS[3],
        CEILING_Z_M,
        seed=202612171,
        min_dist_m=0.85,
        margin_m=0.55,
        fill_ratio=0.48,
    )
    blobs_b = cbl.generate_sparse_ceiling_blobs(
        ZONE_B_BOUNDS[0],
        ZONE_B_BOUNDS[1],
        ZONE_B_BOUNDS[2],
        ZONE_B_BOUNDS[3],
        CEILING_Z_M,
        seed=202612172,
        min_dist_m=1.00,
        margin_m=0.80,
        fill_ratio=0.42,
    )
    combined = sorted(blobs_a + blobs_b, key=lambda world_pt: (world_pt[0], world_pt[1]))
    filtered: list[tuple[float, float, float]] = []
    for world_bx, world_by, world_bz in combined:
        if all((world_bx - fx) ** 2 + (world_by - fy) ** 2 >= 0.80 * 0.80 for fx, fy, _ in filtered):
            filtered.append((world_bx, world_by, world_bz))
    return filtered


def render_multicart_vision_lidar_world_sdf() -> str:
    """Render deterministic 3-zone multi-cart Vision + LiDAR warehouse SDF (100% primitive collisions)."""
    wall_c = (0.58, 0.60, 0.63)
    rack_c = (0.18, 0.34, 0.56)
    crate_c = (0.64, 0.50, 0.32)
    pillar_c = (0.45, 0.47, 0.50)

    hz = 0.5 * WALL_H_M
    wall_parts = [
        # Zone C + Zone A north & south walls (x in [-20, 8], y = +-7.0)
        _box_link_parts("ac_north_wall", -6.0, 7.0, hz, 28.2, WALL_T_M, WALL_H_M, wall_c),
        _box_link_parts("ac_south_wall", -6.0, -7.0, hz, 28.2, WALL_T_M, WALL_H_M, wall_c),
        # Zone C west outer wall (x = -20, y in [-7, 7])
        _box_link_parts("c_west_wall", -20.0, 0.0, hz, WALL_T_M, 14.2, WALL_H_M, wall_c),
        # Zone C / Zone A partition wall (x = -8.0) with 6.0 m central convoy portal (y in [-3.0, +3.0])
        _box_link_parts("ca_part_north", -8.0, 5.0, hz, WALL_T_M, 4.0, WALL_H_M, wall_c),
        _box_link_parts("ca_part_south", -8.0, -5.0, hz, WALL_T_M, 4.0, WALL_H_M, wall_c),
        # Zone A / Zone B partition wall (x = +8.0) with 6.0 m central convoy portal (y in [-3.0, +3.0])
        _box_link_parts("ab_part_north", 8.0, 7.5, hz, WALL_T_M, 9.0, WALL_H_M, wall_c),
        _box_link_parts("ab_part_south", 8.0, -7.5, hz, WALL_T_M, 9.0, WALL_H_M, wall_c),
        # Zone B outer perimeter walls (x in [8, 30], y in [-12, 12])
        _box_link_parts("b_north_wall", 19.0, 12.0, hz, 22.2, WALL_T_M, WALL_H_M, wall_c),
        _box_link_parts("b_south_wall", 19.0, -12.0, hz, 22.2, WALL_T_M, WALL_H_M, wall_c),
        _box_link_parts("b_east_wall", 30.0, 0.0, hz, WALL_T_M, 24.2, WALL_H_M, wall_c),
    ]

    # Asymmetric LiDAR-rich racks, crates, and pillars in Zone A & Zone C (central lane y in [-3.0, +3.0] stays clear).
    fixture_parts = [
        # Zone A fixtures
        _box_link_parts("za_rack_nw", -4.4, 5.2, 1.10, 3.2, 0.95, 2.20, rack_c),
        _box_link_parts("za_rack_ne", 2.6, 5.3, 1.10, 2.8, 0.90, 2.20, rack_c),
        _box_link_parts("za_crate_ne", 6.1, 4.6, 0.55, 1.2, 1.00, 1.10, crate_c, yaw=0.16),
        _box_link_parts("za_rack_sw", -3.6, -5.3, 1.10, 3.0, 0.95, 2.20, rack_c),
        _box_link_parts("za_crate_se", 3.0, -5.1, 0.60, 1.8, 1.00, 1.20, crate_c, yaw=-0.14),
        _box_link_parts("za_buttress_n", -0.6, 6.60, 1.00, 0.80, 0.55, 2.00, pillar_c),
        _box_link_parts("za_buttress_s", 5.2, -6.60, 1.00, 0.80, 0.55, 2.00, pillar_c),
        _cyl_link_parts("za_pillar_nw", -6.2, 3.8, 1.75, 0.22, WALL_H_M, pillar_c),
        _cyl_link_parts("za_pillar_se", 6.0, -3.8, 1.75, 0.22, WALL_H_M, pillar_c),
        # Zone C (Dark Bay) fixtures — strong LiDAR structure, ZERO ceiling blobs
        _box_link_parts("zc_rack_nw", -16.4, 5.1, 1.10, 3.4, 0.95, 2.20, rack_c),
        _box_link_parts("zc_crate_ne", -11.2, 4.9, 0.60, 1.6, 1.00, 1.20, crate_c, yaw=0.20),
        _box_link_parts("zc_rack_sw", -16.0, -5.0, 1.10, 3.2, 0.95, 2.20, rack_c),
        _box_link_parts("zc_crate_se", -11.4, -5.2, 0.55, 1.5, 0.95, 1.10, crate_c, yaw=-0.18),
        _box_link_parts("zc_buttress_w", -19.55, 1.8, 1.00, 0.70, 0.90, 2.00, pillar_c),
        _cyl_link_parts("zc_pillar_n", -13.6, 3.8, 1.75, 0.22, WALL_H_M, pillar_c),
        _cyl_link_parts("zc_pillar_s", -14.0, -3.7, 1.75, 0.22, WALL_H_M, pillar_c),
    ]

    ceiling_xml = cbl.render_warehouse_ceiling_xml(
        -20.2,
        30.2,
        -12.2,
        12.2,
        CEILING_Z_M,
        thickness_m=0.14,
        model_name="warehouse_ceiling",
        include_collision=True,
    )
    blobs = generate_multicart_ceiling_blobs()
    blobs_xml = cbl.render_ceiling_blobs_xml(blobs, model_name="warehouse_ceiling_blobs")

    walls_body = "\n".join(wall_parts)
    fixtures_body = "\n".join(fixture_parts)

    return f"""<?xml version="1.0" ?>
<!-- Generated by verify_multicart_vision_lidar.py (write-world). Do not edit by hand. -->
<!-- rig_pose_spec: spawn_x=0.0 spawn_y=0.0 spawn_z=0.02 spawn_yaw=0.0 -->
<!-- 3-zone Multi-Cart Vision+LiDAR Warehouse (H=3.50 m, {len(blobs)} ceiling halo blobs, 6.0 m convoy portals):
     Zone A [-8..8, -7..7] Cluttered Staging Bay + 3.50 m halo blobs (3-cart convoy spawn lane);
     Zone B [8..30, -12..12] Featureless Open Logistics Hall + 3.50 m halo blobs (vision-dominant);
     Zone C [-20..-8, -7..7] Dark Shelving Bay (LiDAR-rich, strictly 0 ceiling blobs). -->
<sdf version="1.9">
  <world name="warehouse_multicart_vision_lidar">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.40 0.40 0.42 1</ambient>
      <background>0.12 0.13 0.15 1</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="overhead_sun">
      <cast_shadows>false</cast_shadows>
      <pose>6 0 12 0 0 0</pose>
      <diffuse>0.65 0.65 0.65 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.1 0.05 -0.99</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>70 40</size></plane></geometry>
          <surface>
            <friction>
              <ode><mu>1.2</mu><mu2>1.2</mu2></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>70 40</size></plane></geometry>
          <material>
            <ambient>0.36 0.37 0.39 1</ambient>
            <diffuse>0.46 0.47 0.49 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <model name="multicart_walls">
      <static>true</static>
      <link name="walls">
{walls_body}
      </link>
    </model>

    <model name="multicart_fixtures">
      <static>true</static>
      <link name="fixtures">
{fixtures_body}
      </link>
    </model>

{ceiling_xml}

{blobs_xml}

  </world>
</sdf>
"""


# ---------------------------------------------------------------------------
# Explicit-frame camera_0 projection & IR bloom geometry
# ---------------------------------------------------------------------------

def _invert_rigid_4x4(a_T_b_flat: list[float]) -> list[list[float]]:
    """Invert rigid transform `a_T_b` (flat 16-float row-major) into `b_T_a` (4x4)."""
    a_R_b = [
        [float(a_T_b_flat[0]), float(a_T_b_flat[1]), float(a_T_b_flat[2])],
        [float(a_T_b_flat[4]), float(a_T_b_flat[5]), float(a_T_b_flat[6])],
        [float(a_T_b_flat[8]), float(a_T_b_flat[9]), float(a_T_b_flat[10])],
    ]
    a_t_b = [float(a_T_b_flat[3]), float(a_T_b_flat[7]), float(a_T_b_flat[11])]
    b_R_a = [[a_R_b[j][i] for j in range(3)] for i in range(3)]
    b_t_a = [-(b_R_a[i][0] * a_t_b[0] + b_R_a[i][1] * a_t_b[1] + b_R_a[i][2] * a_t_b[2]) for i in range(3)]
    return [
        [b_R_a[0][0], b_R_a[0][1], b_R_a[0][2], b_t_a[0]],
        [b_R_a[1][0], b_R_a[1][1], b_R_a[1][2], b_t_a[1]],
        [b_R_a[2][0], b_R_a[2][1], b_R_a[2][2], b_t_a[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _check_orthonormal_rigid(base_T_cam0_flat: list[float]) -> tuple[float, float]:
    """Return `(orthogonality_err, det_R)` for 4x4 row-major `base_T_cam0`."""
    base_R_cam0 = [
        [float(base_T_cam0_flat[0]), float(base_T_cam0_flat[1]), float(base_T_cam0_flat[2])],
        [float(base_T_cam0_flat[4]), float(base_T_cam0_flat[5]), float(base_T_cam0_flat[6])],
        [float(base_T_cam0_flat[8]), float(base_T_cam0_flat[9]), float(base_T_cam0_flat[10])],
    ]
    max_err = 0.0
    for i in range(3):
        for j in range(3):
            dot = sum(base_R_cam0[k][i] * base_R_cam0[k][j] for k in range(3))
            max_err = max(max_err, abs(dot - (1.0 if i == j else 0.0)))
    det_r = (
        base_R_cam0[0][0] * (base_R_cam0[1][1] * base_R_cam0[2][2] - base_R_cam0[1][2] * base_R_cam0[2][1])
        - base_R_cam0[0][1] * (base_R_cam0[1][0] * base_R_cam0[2][2] - base_R_cam0[1][2] * base_R_cam0[2][0])
        + base_R_cam0[0][2] * (base_R_cam0[1][0] * base_R_cam0[2][1] - base_R_cam0[1][1] * base_R_cam0[2][0])
    )
    return max_err, det_r


def project_world_blob_to_cam0(
    world_pt_blob: tuple[float, float, float],
    world_t_base_xy: tuple[float, float],
    world_yaw_base: float,
    cam0_T_base: list[list[float]],
    lens: dict[str, Any],
) -> tuple[float, float, float] | None:
    """Project `world_pt_blob` into `1920x1080` `camera_0` pixel coordinates `(u_px, v_px, cam0_z_m)`."""
    dx = world_pt_blob[0] - world_t_base_xy[0]
    dy = world_pt_blob[1] - world_t_base_xy[1]
    dz = world_pt_blob[2]
    cy, sy = math.cos(world_yaw_base), math.sin(world_yaw_base)
    base_pt_blob = (cy * dx + sy * dy, -sy * dx + cy * dy, dz)

    cam0_x = cam0_T_base[0][0] * base_pt_blob[0] + cam0_T_base[0][1] * base_pt_blob[1] + cam0_T_base[0][2] * base_pt_blob[2] + cam0_T_base[0][3]
    cam0_y = cam0_T_base[1][0] * base_pt_blob[0] + cam0_T_base[1][1] * base_pt_blob[1] + cam0_T_base[1][2] * base_pt_blob[2] + cam0_T_base[1][3]
    cam0_z = cam0_T_base[2][0] * base_pt_blob[0] + cam0_T_base[2][1] * base_pt_blob[1] + cam0_T_base[2][2] * base_pt_blob[2] + cam0_T_base[2][3]
    if cam0_z <= 0.1:
        return None
    xn = cam0_x / cam0_z
    yn = cam0_y / cam0_z
    r2 = xn * xn + yn * yn
    dist = lens["dist"]
    radial = 1.0 + float(dist[0]) * r2 + float(dist[1]) * r2 * r2
    if radial <= 0.2:
        return None
    u_px = float(lens["fx"]) * (xn * radial) + float(lens["cx"])
    v_px = float(lens["fy"]) * (yn * radial) + float(lens["cy"])
    w = int(lens["width"])
    h = int(lens["height"])
    if 12.0 <= u_px <= (w - 12.0) and 12.0 <= v_px <= (h - 12.0):
        return (u_px, v_px, cam0_z)
    return None


def _collect_static_colliders_2d(world_sdf: Path) -> list[tuple[str, float, float, float, float]]:
    """Collect world-frame 2D AABBs `(name, xmin, xmax, ymin, ymax)` for static box/cylinder colliders."""
    root = ET.parse(world_sdf).getroot()
    out: list[tuple[str, float, float, float, float]] = []
    for model in root.findall(".//world/model"):
        mname = model.attrib.get("name", "")
        if mname in ("ground_plane", "warehouse_ceiling", "warehouse_ceiling_blobs"):
            continue
        if (model.findtext("./static") or "").strip().lower() != "true":
            continue
        for col in model.findall(".//collision"):
            cname = f"{mname}/{col.attrib.get('name', '')}"
            cp = [float(v) for v in (col.findtext("./pose") or "0 0 0 0 0 0").split()]
            cx, cy, cyaw = cp[0], cp[1], cp[5]
            box = col.find("./geometry/box/size")
            cyl = col.find("./geometry/cylinder/radius")
            if box is not None and box.text:
                sx, sy, _ = (float(v) for v in box.text.split())
                cc, ss = abs(math.cos(cyaw)), abs(math.sin(cyaw))
                hx = 0.5 * (sx * cc + sy * ss)
                hy = 0.5 * (sx * ss + sy * cc)
            elif cyl is not None and cyl.text:
                rad = float(cyl.text)
                hx, hy = rad, rad
            else:
                continue
            out.append((cname, cx - hx, cx + hx, cy - hy, cy + hy))
    return out


def _min_dist_to_aabb_2d(world_x: float, world_y: float, x0: float, x1: float, y0: float, y1: float) -> float:
    dx = max(x0 - world_x, 0.0, world_x - x1)
    dy = max(y0 - world_y, 0.0, world_y - y1)
    return math.hypot(dx, dy)


def _ir_lut(luma: float, knee: float = 175.0, bg_gain: float = 0.06, gamma: float = 0.75) -> float:
    if luma <= knee:
        return luma * bg_gain
    t = max(0.0, min(1.0, (luma - knee) / (255.0 - knee)))
    bg_k = knee * bg_gain
    return bg_k + (255.0 - bg_k) * (t ** gamma)


def _estimate_halfscale_halo_area_px2(range_m: float, sin_elev: float, fx: float) -> tuple[int, float]:
    """Estimate half-scale (960x540) bright spot area in px^2 and peak contrast at `range_m`."""
    fx_half = 0.5 * fx
    r_core_px = 0.5 * cbl.DEFAULT_BLOB_DIAMETER_M * fx_half / range_m
    r_bloom_px = 0.5 * cbl.DEFAULT_BLOOM_DIAMETER_M * fx_half / range_m
    r_glow_px = 0.5 * cbl.DEFAULT_OUTER_GLOW_DIAMETER_M * fx_half / range_m
    core_luma = _ir_lut(255.0)
    bloom_luma = _ir_lut(255.0 * cbl.DEFAULT_BLOOM_EMISSIVE)
    glow_luma = _ir_lut(255.0 * cbl.DEFAULT_OUTER_GLOW_EMISSIVE)
    bg_luma = _ir_lut(60.0)
    thresh = bg_luma + 80.0
    # Ellipse foreshortening along vertical image axis by sin_elev.
    rad = int(math.ceil(r_glow_px)) + 2
    area = 0
    for dy in range(-rad, rad + 1):
        for dx in range(-rad, rad + 1):
            d_eff = math.hypot(dx, dy / max(0.25, sin_elev))
            if d_eff <= r_core_px:
                val = core_luma
            elif d_eff <= r_bloom_px:
                val = bloom_luma
            elif d_eff <= r_glow_px:
                val = glow_luma
            else:
                val = bg_luma
            if val >= thresh:
                area += 1
    return area, core_luma - bg_luma


# ---------------------------------------------------------------------------
# Offline Contract Verification (Checks 1, 2, 3)
# ---------------------------------------------------------------------------

def verify_camera0_and_ceiling_halo(world_sdf: Path = DEFAULT_WORLD_PATH) -> dict[str, Any]:
    """Check 1: 1920x1080 `camera_0` stream spec + `3.50 m` ceiling halo landmarks."""
    if not world_sdf.is_file():
        raise AssertionError(f"multi-cart world SDF missing: {world_sdf}")

    # 1a. Verify trolley_cart model & xacro pin 1920x1080 camera_0
    trolley_model = yaml.safe_load((SIM_ROOT / "models" / "trolley_cart" / "model.yaml").read_text(encoding="utf-8"))
    cam0_spec = trolley_model["sensors"]["camera_0"]
    if list(cam0_spec["calib_resolution"]) != [EXPECTED_CAM0_WIDTH, EXPECTED_CAM0_HEIGHT]:
        raise AssertionError(f"trolley_cart camera_0 calib_resolution != 1920x1080: {cam0_spec['calib_resolution']}")
    trolley_xacro = (SIM_ROOT / "models" / "trolley_cart" / "trolley_cart.urdf.xacro").read_text(encoding="utf-8")
    if '<xacro:arg name="camera_width" default="1920"/>' not in trolley_xacro:
        raise AssertionError("trolley_cart.urdf.xacro missing default camera_width=1920")
    if '<xacro:arg name="camera_height" default="1080"/>' not in trolley_xacro:
        raise AssertionError("trolley_cart.urdf.xacro missing default camera_height=1080")

    # 1b. Verify smart_cart, smart_cart2, smart_cart3 camera0_calibration.json parity & rigid b_T_c
    ref_calib = None
    for slot in ("smart_cart", "smart_cart2", "smart_cart3"):
        cpath = SIM_ROOT / "adapters" / "agent_drive" / "config" / slot / "camera0_calibration.json"
        doc = json.loads(cpath.read_text(encoding="utf-8"))
        lens = doc["lens"]
        if (int(lens["width"]), int(lens["height"])) != (EXPECTED_CAM0_WIDTH, EXPECTED_CAM0_HEIGHT):
            raise AssertionError(f"{slot}/camera0_calibration.json resolution != 1920x1080")
        base_T_cam0_flat = doc["mount"]["b_T_c"]
        if len(base_T_cam0_flat) != 16:
            raise AssertionError(f"{slot}: b_T_c must have 16 elements")
        ortho_err, det_r = _check_orthonormal_rigid(base_T_cam0_flat)
        if ortho_err > 1e-5 or abs(det_r - 1.0) > 1e-5:
            raise AssertionError(f"{slot}: non-orthonormal b_T_c (ortho_err={ortho_err}, det={det_r})")
        if ref_calib is None:
            ref_calib = doc
        elif doc["lens"] != ref_calib["lens"] or doc["mount"]["b_T_c"] != ref_calib["mount"]["b_T_c"]:
            raise AssertionError(f"{slot}/camera0_calibration.json drifted from smart_cart reference")
    assert ref_calib is not None

    # 1c. Verify world primitives, zero external URIs, 3.50 m ceiling, and bloom+glow halo discs
    raw_sdf = world_sdf.read_text(encoding="utf-8")
    for bad_uri in ("http://", "https://", "fuel.gazebosim.org", "model://"):
        if bad_uri in raw_sdf:
            raise AssertionError(f"{world_sdf.name} contains forbidden external URI '{bad_uri}'")
    _, violations = check_world_primitives.inspect_sdf_collisions(str(world_sdf))
    if violations:
        raise AssertionError(f"{world_sdf.name} has non-primitive collision violations: {violations}")

    blobs = gwm.extract_ceiling_blobs_from_world(str(world_sdf))
    zone_a = [b for b in blobs if ZONE_A_BOUNDS[0] <= b[0] <= ZONE_A_BOUNDS[1]]
    zone_b = [b for b in blobs if ZONE_B_BOUNDS[0] < b[0] <= ZONE_B_BOUNDS[1]]
    zone_c = [b for b in blobs if b[0] < ZONE_A_BOUNDS[0]]
    if len(zone_a) < 40 or len(zone_b) < 65 or len(zone_c) != 0:
        raise AssertionError(f"unexpected zone blob counts: A={len(zone_a)}, B={len(zone_b)}, C={len(zone_c)}")
    for _bx, _by, bz, diam in blobs:
        if abs(bz - CEILING_Z_M) > 0.002 or abs(diam - cbl.DEFAULT_BLOB_DIAMETER_M) > 1e-4:
            raise AssertionError(f"ceiling blob z={bz} diam={diam} out of spec")
    bloom_count = raw_sdf.count("_bloom\">")
    glow_count = raw_sdf.count("_glow\">")
    if bloom_count != len(blobs) or glow_count != len(blobs):
        raise AssertionError(f"halo disc count mismatch: blobs={len(blobs)}, bloom={bloom_count}, glow={glow_count}")

    sin_elev = math.sin(math.radians(47.034))
    cam_range_m = (CEILING_Z_M - float(ref_calib["mount"]["b_T_c"][11])) / sin_elev
    area_px2, peak_contrast = _estimate_halfscale_halo_area_px2(cam_range_m, sin_elev, float(ref_calib["lens"]["fx"]))
    if not (15 <= area_px2 <= 55) or peak_contrast <= 150.0:
        raise AssertionError(f"halo spot visibility out of range: area={area_px2} px^2, peak={peak_contrast:.1f}")

    return {
        "check": "camera0_and_ceiling_halo",
        "pass": True,
        "camera0_resolution": [EXPECTED_CAM0_WIDTH, EXPECTED_CAM0_HEIGHT],
        "ceiling_z_m": CEILING_Z_M,
        "blob_counts": {"total": len(blobs), "zone_a": len(zone_a), "zone_b": len(zone_b), "zone_c": len(zone_c)},
        "halo_bloom_count": bloom_count,
        "halo_glow_count": glow_count,
        "halfscale_spot_area_px2": area_px2,
        "peak_ir_contrast": round(peak_contrast, 1),
    }


def verify_multicart_port_and_namespace_isolation(
    world_rel: str = DEFAULT_WORLD_REL,
    cart_counts: tuple[int, ...] = (2, 3),
) -> dict[str, Any]:
    """Check 2: 2-cart / 3-cart port & ROS namespace isolation across all endpoints."""
    allocations: dict[str, Any] = {}
    for count in cart_counts:
        reqs = [
            fa.RobotRequest(
                model="trolley_cart",
                name=f"cart_{i}",
                profile="smart_cart" if i == 0 else f"smart_cart{i + 1}",
                world_t_robot=(-2.0 + 2.0 * i, 0.0, 0.02),
                world_yaw_robot=0.0,
                enable_cameras=True,
                enable_blob_tracker=True,
                fusion_mode="vision_lidar",
                camera_width=EXPECTED_CAM0_WIDTH,
                camera_height=EXPECTED_CAM0_HEIGHT,
                camera_fps=EXPECTED_CAM0_FPS,
            )
            for i in range(count)
        ]
        manifest, fleet_yaml = fa.allocate_fleet(reqs, sim_dir=SIM_ROOT, world=world_rel)
        resolved = cfc.validate_and_resolve_fleet(fleet_yaml, sim_dir=str(SIM_ROOT))

        seen_ports: dict[int, str] = {}
        seen_namespaces: set[str] = set()
        seen_topics: set[str] = set()
        seen_vcans: set[str] = set()
        seen_seeds: set[int] = set()
        cart_summary: list[dict[str, Any]] = []

        for idx, (mrob, rrob) in enumerate(zip(manifest["robots"], resolved["robots"])):
            ns = mrob["namespace"]
            if ns in seen_namespaces or ns != f"/cart_{idx}":
                raise AssertionError(f"N={count}: bad or duplicate namespace '{ns}'")
            seen_namespaces.add(ns)

            if mrob["vcan_iface"] in seen_vcans:
                raise AssertionError(f"N={count}: duplicate vcan '{mrob['vcan_iface']}'")
            seen_vcans.add(mrob["vcan_iface"])

            if idx > 0 and int(rrob["lidar_phase_offset_ns"]) <= 0:
                raise AssertionError(f"N={count}: cart_{idx} missing staggered LiDAR phase offset")
            if (rrob["camera_width"], rrob["camera_height"], rrob["camera_fps"]) != (
                EXPECTED_CAM0_WIDTH,
                EXPECTED_CAM0_HEIGHT,
                EXPECTED_CAM0_FPS,
            ):
                raise AssertionError(f"N={count}: cart_{idx} camera resolution mismatch")

            # Verify every single GZS1 & auxiliary port is globally disjoint across carts
            all_robot_ports: dict[str, int] = dict(mrob["gzs1_ports"])
            for aux_k in ("web_port", "fms_tcp_port", "node_link_port", "gripper_remote_port", "d2d_pub_port", "d2d_sub_port"):
                all_robot_ports[aux_k] = int(mrob[aux_k])
            for pname, pval in all_robot_ports.items():
                if pval in seen_ports:
                    raise AssertionError(f"N={count}: port collision {pval} between {seen_ports[pval]} and {mrob['name']}.{pname}")
                seen_ports[pval] = f"{mrob['name']}.{pname}"

            for tname, tval in mrob["topics"].items():
                if not tval.startswith(f"/{mrob['name']}/"):
                    raise AssertionError(f"N={count}: topic '{tval}' not under /{mrob['name']}/")
                if tval in seen_topics:
                    raise AssertionError(f"N={count}: duplicate topic '{tval}'")
                seen_topics.add(tval)

            for stag, sval in mrob["sensor_seeds"].items():
                if sval in seen_seeds:
                    raise AssertionError(f"N={count}: duplicate sensor seed {sval} ({mrob['name']}.{stag})")
                seen_seeds.add(sval)

            cart_summary.append({
                "name": mrob["name"],
                "namespace": ns,
                "port_base": mrob["port_base"],
                "lidar_0_port": mrob["gzs1_ports"]["lidar_0"],
                "imu_port": mrob["gzs1_ports"]["imu"],
                "camera_0_port": mrob["gzs1_ports"]["camera_0"],
                "wheel_state_port": mrob["gzs1_ports"]["wheel_state"],
                "web_port": mrob["web_port"],
            })

        # Verify fail-closed refusal on colliding port_base or duplicate namespace
        bad_port_yaml = copy.deepcopy(fleet_yaml)
        bad_port_yaml["robots"][1]["port_base"] = bad_port_yaml["robots"][0]["port_base"] + 20
        try:
            cfc.validate_and_resolve_fleet(bad_port_yaml, sim_dir=str(SIM_ROOT))
            raise AssertionError(f"N={count}: overlapping port_base was not refused")
        except ValueError:
            pass

        bad_ns_yaml = copy.deepcopy(fleet_yaml)
        bad_ns_yaml["robots"][1]["name"] = bad_ns_yaml["robots"][0]["name"]
        try:
            cfc.validate_and_resolve_fleet(bad_ns_yaml, sim_dir=str(SIM_ROOT))
            raise AssertionError(f"N={count}: duplicate namespace was not refused")
        except ValueError:
            pass

        allocations[f"{count}_cart"] = {
            "total_unique_ports": len(seen_ports),
            "unique_namespaces": sorted(seen_namespaces),
            "carts": cart_summary,
        }

    # Verify checked-in smart_cart / smart_cart2 / smart_cart3 config port parity (26550 / 26650 / 26750)
    checked_in_ports: set[int] = set()
    for idx, slot in enumerate(("smart_cart", "smart_cart2", "smart_cart3")):
        base = 26550 + idx * 100
        cdir = SIM_ROOT / "adapters" / "agent_drive" / "config" / slot
        mcfg = yaml.safe_load((cdir / "main.yaml").read_text(encoding="utf-8"))
        mot = yaml.safe_load((cdir / "motor.yaml").read_text(encoding="utf-8"))
        l0_port = int(mcfg["lidar"]["lidar_0"]["lidar_port"])
        imu_ep = str(mcfg["imu"]["gazebo"]["endpoint"])
        ws_ep = str(mot["gazebo"]["state_endpoint"])
        wc_ep = str(mot["gazebo"]["command_endpoint"])
        if l0_port != base + 10 or imu_ep != f"tcp://127.0.0.1:{base + 20}":
            raise AssertionError(f"{slot}: LiDAR/IMU port mismatch (got {l0_port}, {imu_ep})")
        if ws_ep != f"tcp://127.0.0.1:{base}" or wc_ep != f"tcp://127.0.0.1:{base + 1}":
            raise AssertionError(f"{slot}: wheel port mismatch (got {ws_ep}, {wc_ep})")
        for p in (base, base + 1, base + 10, base + 20):
            if p in checked_in_ports:
                raise AssertionError(f"checked-in config port collision {p}")
            checked_in_ports.add(p)

    return {
        "check": "port_and_namespace_isolation",
        "pass": True,
        "allocations": allocations,
        "checked_in_smart_cart_slots_verified": 3,
    }


def verify_three_zone_handoff_geometry(
    world_sdf: Path = DEFAULT_WORLD_PATH,
    cart_counts: tuple[int, ...] = (2, 3),
) -> dict[str, Any]:
    """Check 3: 3-zone Vision + LiDAR handoff geometry for 2-cart & 3-cart convoys."""
    calib = json.loads((SIM_ROOT / "adapters" / "agent_drive" / "config" / "smart_cart" / "camera0_calibration.json").read_text(encoding="utf-8"))
    cam0_T_base = _invert_rigid_4x4(calib["mount"]["b_T_c"])
    lens = calib["lens"]

    blobs_raw = gwm.extract_ceiling_blobs_from_world(str(world_sdf))
    world_blobs = [(b[0], b[1], b[2]) for b in blobs_raw]
    colliders_2d = _collect_static_colliders_2d(world_sdf)

    # Convoy lead poses across all 4 handoff stages; followers trail by 2.0 m along -heading.
    stages = (
        ("zone_a_cluttered", (2.0, 0.0, 0.0), "lidar+camera", 3, True),
        ("zone_b_open_hall", (20.0, 0.0, 0.0), "camera_rescue", 3, False),
        ("zone_c_dark_bay", (-12.5, 0.0, math.pi), "lidar_fallback", 0, True),
        ("zone_a_relock", (1.5, 0.0, 0.0), "lidar+camera", 3, True),
    )

    convoy_results: dict[str, Any] = {}
    for count in cart_counts:
        stage_reports: list[dict[str, Any]] = []
        for sname, (lead_x, lead_y, lead_yaw), expected_carrier, min_blobs, expect_near_lidar in stages:
            # Place carts along the central aisle separated by 2.0 m behind lead_x (heading-aligned)
            step_x = -2.0 if math.cos(lead_yaw) >= 0.0 else 2.0
            cart_poses = [(lead_x + i * step_x, lead_y, lead_yaw) for i in range(count)]

            # Inter-cart spacing >= 1.5 m & collider clearance >= 0.45 m
            for i in range(count):
                for j in range(i + 1, count):
                    sep = math.hypot(cart_poses[i][0] - cart_poses[j][0], cart_poses[i][1] - cart_poses[j][1])
                    if sep < 1.5:
                        raise AssertionError(f"N={count}/{sname}: inter-cart spacing {sep:.2f} m < 1.5 m")

            vis_counts: list[int] = []
            min_collider_clearances: list[float] = []
            for idx, (cx, cy, cyaw) in enumerate(cart_poses):
                min_d = min(_min_dist_to_aabb_2d(cx, cy, x0, x1, y0, y1) for _, x0, x1, y0, y1 in colliders_2d)
                min_collider_clearances.append(round(min_d, 3))
                if min_d < 0.45:
                    raise AssertionError(f"N={count}/{sname}/cart_{idx}: too close to static obstacle ({min_d:.3f} m)")
                if expect_near_lidar and min_d > 8.0:
                    raise AssertionError(f"N={count}/{sname}/cart_{idx}: expected rich LiDAR structure (< 8.0 m), got {min_d:.2f} m")

                visible = 0
                for world_pt_blob in world_blobs:
                    if project_world_blob_to_cam0(world_pt_blob, (cx, cy), cyaw, cam0_T_base, lens) is not None:
                        visible += 1
                vis_counts.append(visible)
                if min_blobs == 0:
                    if visible != 0:
                        raise AssertionError(f"N={count}/{sname}/cart_{idx}: Dark Bay saw {visible} blobs (expected 0)")
                else:
                    if visible < min_blobs:
                        raise AssertionError(
                            f"N={count}/{sname}/cart_{idx} at ({cx:.1f},{cy:.1f}): only {visible} visible blobs (< {min_blobs})"
                        )

            stage_reports.append({
                "stage": sname,
                "expected_carrier": expected_carrier,
                "visible_blobs_per_cart": vis_counts,
                "min_obstacle_clearance_m": min(min_collider_clearances),
            })
        convoy_results[f"{count}_cart"] = stage_reports

    return {
        "check": "three_zone_handoff_geometry",
        "pass": True,
        "convoys": convoy_results,
    }


# ---------------------------------------------------------------------------
# Live Multi-Cart Verification (`--sim-only` or `--live`)
# ---------------------------------------------------------------------------

def _wait_frame(client: ZmtpClient, decoder, label: str, timeout_s: float = 35.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = client.recv_message(min(0.25, max(0.02, deadline - time.monotonic())))
        if raw is not None:
            return decoder(raw)
    raise CannotRunError(f"timed out waiting {timeout_s:.1f}s for {label} on {client.host}:{client.port}")


def verify_live_multicart_streams(
    host: str,
    cart_count: int,
    port_base: int,
    port_stride: int,
    web_ports: list[int],
) -> dict[str, Any]:
    """Probe live GZS1 1920x1080 `camera_0`, `lidar_0`, `IMU`, `wheel_state`, and optional HTTP status per cart."""
    cart_reports: list[dict[str, Any]] = []
    for i in range(cart_count):
        base = port_base + i * port_stride
        ws_sub = ZmtpClient(host, base + 0, "SUB", timeout_s=20.0)
        lid_sub = ZmtpClient(host, base + 10, "SUB", timeout_s=20.0)
        imu_sub = ZmtpClient(host, base + 20, "SUB", timeout_s=20.0)
        cam_sub = ZmtpClient(host, base + 36, "SUB", timeout_s=25.0)
        gt_sub = ZmtpClient(host, base + 45, "SUB", timeout_s=20.0)
        try:
            ws = _wait_frame(ws_sub, gzs1_wire.decode_wheel_state, f"cart_{i}.wheel_state")
            scan = _wait_frame(lid_sub, gzs1_wire.decode_lidar_scan, f"cart_{i}.lidar_0")
            imu = _wait_frame(imu_sub, gzs1_wire.decode_imu, f"cart_{i}.IMU")
            cam_raw = _wait_frame(cam_sub, lambda b: b, f"cart_{i}.camera_0")
            gt = _wait_frame(gt_sub, lambda b: json.loads(b.decode("utf-8", errors="replace")), f"cart_{i}.ground_truth")

            mtype, _, _, _ = gzs1_wire.decode_header(cam_raw)
            if mtype != 6:
                raise AssertionError(f"cart_{i}: expected GZ_CAMERA_FRAME(6), got {mtype}")
            cw, ch, fourcc, jlen = struct.unpack_from("<IIII", cam_raw, 32)
            jpeg = cam_raw[48 : 48 + jlen]
            if (cw, ch) != (EXPECTED_CAM0_WIDTH, EXPECTED_CAM0_HEIGHT) or fourcc != 0x47504A4D:
                raise AssertionError(f"cart_{i}: camera_0 expected 1920x1080 MJPG, got {cw}x{ch} 0x{fourcc:x}")
            if len(jpeg) <= 2000 or jpeg[:2] != b"\xff\xd8" or jpeg[-2:] != b"\xff\xd9":
                raise AssertionError(f"cart_{i}: invalid camera_0 JPEG ({len(jpeg)} B)")
            if len(scan["ranges"]) < 360:
                raise AssertionError(f"cart_{i}: unexpectedly few LiDAR beams ({len(scan['ranges'])})")
            if not all(math.isfinite(v) for v in (*imu["accel"], *imu["gyro"], *imu["quat"])):
                raise AssertionError(f"cart_{i}: non-finite IMU values")

            web_info = None
            if i < len(web_ports):
                with urllib.request.urlopen(f"http://{host}:{web_ports[i]}/api/status", timeout=8.0) as resp:
                    st = json.loads(resp.read().decode("utf-8", errors="replace"))
                if not (st.get("lidar_connected") and st.get("imu_connected") and st.get("motor_connected")):
                    raise AssertionError(f"cart_{i}: web_live streams disconnected on :{web_ports[i]}: {st}")
                web_info = {
                    "web_port": web_ports[i],
                    "carried_by": (st.get("blob_fusion") or {}).get("carried_by"),
                    "match_count": (st.get("blob_fusion") or {}).get("match_count"),
                }

            cart_reports.append({
                "cart": f"cart_{i}",
                "port_base": base,
                "camera_0": {"width": cw, "height": ch, "jpeg_bytes": len(jpeg)},
                "lidar_beams": len(scan["ranges"]),
                "wheel_vbus_v": round(ws["vbus"], 2),
                "world_t_base_xy": [round(float(gt.get("x", 0.0)), 3), round(float(gt.get("y", 0.0)), 3)],
                "web_status": web_info,
            })
        finally:
            for sock in (ws_sub, lid_sub, imu_sub, cam_sub, gt_sub):
                sock.close()

    return {"check": "live_multicart_streams", "pass": True, "carts": cart_reports}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--world", default=str(DEFAULT_WORLD_PATH), help="Multi-cart 3-zone world SDF path")
    parser.add_argument("--write-world", action="store_true", help="Write deterministic multi-cart warehouse SDF and exit")
    parser.add_argument("--offline", action="store_true", help="Run zero-Docker contract & pure-math checks")
    parser.add_argument("--sim-only", action="store_true", help="Verify live Gazebo GZS1 streams across N carts")
    parser.add_argument("--live", action="store_true", help="Verify live Gazebo + agent_drive_web_live streams")
    parser.add_argument("--cart-count", type=int, default=3, choices=(2, 3), help="Cart count for live mode (2 or 3)")
    parser.add_argument("--host", default="127.0.0.1", help="Loopback GZS1/HTTP host (default: 127.0.0.1)")
    parser.add_argument("--port-base", type=int, default=26550, help="Fleet base GZS1 port (default: 26550)")
    parser.add_argument("--port-stride", type=int, default=100, help="Per-cart GZS1 port stride (default: 100)")
    parser.add_argument("--web-ports", default="", help="Comma-separated agent_drive_web_live HTTP ports (for --live)")
    parser.add_argument("--json-out", default=None, help="Optional path to write JSON report")
    args = parser.parse_args(argv)

    world_path = Path(args.world)
    if args.write_world:
        world_path.parent.mkdir(parents=True, exist_ok=True)
        sdf_text = render_multicart_vision_lidar_world_sdf()
        world_path.write_text(sdf_text, encoding="utf-8")
        blobs = generate_multicart_ceiling_blobs()
        print(f"GENERATED: {world_path} (blobs={len(blobs)}, ceiling_z={CEILING_Z_M:.2f}m)")
        return 0

    try:
        checks = [
            verify_camera0_and_ceiling_halo(world_path),
            verify_multicart_port_and_namespace_isolation(DEFAULT_WORLD_REL, cart_counts=(2, 3)),
            verify_three_zone_handoff_geometry(world_path, cart_counts=(2, 3)),
        ]
        if args.sim_only or args.live:
            web_ports = [int(p.strip()) for p in args.web_ports.split(",") if p.strip()]
            checks.append(
                verify_live_multicart_streams(
                    args.host,
                    args.cart_count,
                    args.port_base,
                    args.port_stride,
                    web_ports,
                )
            )
    except CannotRunError as exc:
        print(f"[verify_multicart_vision_lidar] CANNOT_RUN: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:
        print(f"[verify_multicart_vision_lidar] FAIL: {exc}", file=sys.stderr)
        return 1

    for c in checks:
        print(f"[verify_multicart_vision_lidar] {c['check']:32s} -> PASS", flush=True)

    report = {"suite": "multicart_vision_lidar", "pass": all(c["pass"] for c in checks), "checks": checks}
    if args.json_out:
        out_p = Path(args.json_out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
