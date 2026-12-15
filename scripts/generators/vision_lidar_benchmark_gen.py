#!/usr/bin/env python3
"""Deterministic generator for worlds/vision_lidar/vision_lidar_benchmark.sdf.

Zero external dependencies (Python stdlib only). Produces a compact, fast-RTF,
100% primitive-collision 3-zone warehouse benchmark with a uniform 3.50 m ceiling
(<= 4.0 m so BlobDbGen accepts 100% of ceiling blobs):

  - Zone A (Cluttered Warehouse Bay, x in [-6, 6], y in [-6, 6]):
      LiDAR-rich walls, racks, pillars + dense irregular ceiling blobs.
      Spawn at (0, 0, 0.02, 0). Supports Extract Markers, Build Blob DB,
      Vis2Robot Calib, and baseline LiDAR / Vision / Vision+LiDAR tracking.
  - Zone B (Featureless Open Hall, x in [6, 28], y in [-11, 11]):
      Wide obstacle-free hall with distant outer walls + dense irregular ceiling blobs.
      Proves vision_only tracking and vision_lidar degenerate-LiDAR vision boost.
  - Zone C (Dark Bay, x in [-16, -6], y in [-6, 6]):
      LiDAR-rich walls, racks, and pillars with ZERO ceiling blobs.
      Proves vision_lidar seamless LiDAR fallback and vision_only blind hold + JCBB re-lock.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import ceiling_blobs_lib as cbl  # noqa: E402

CEILING_Z_M = 3.50
WALL_H_M = 3.50
WALL_T_M = 0.20

ZONE_A_BOUNDS = (-6.0, 6.0, -6.0, 6.0)
ZONE_B_BOUNDS = (6.0, 28.0, -11.0, 11.0)
ZONE_C_BOUNDS = (-16.0, -6.0, -6.0, 6.0)


def _box_link_parts(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    rgba: tuple[float, float, float],
    yaw: float = 0.0,
) -> str:
    r, g, b = rgba
    return (
        f'        <collision name="{name}_col">\n'
        f"          <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 {yaw:.4f}</pose>\n"
        f"          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>\n"
        f"        </collision>\n"
        f'        <visual name="{name}_vis">\n'
        f"          <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 {yaw:.4f}</pose>\n"
        f"          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>\n"
        f"          <material><ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>"
        f"<diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>\n"
        f"        </visual>"
    )


def _cyl_link_parts(
    name: str,
    cx: float,
    cy: float,
    cz: float,
    radius: float,
    length: float,
    rgba: tuple[float, float, float],
) -> str:
    r, g, b = rgba
    return (
        f'        <collision name="{name}_col">\n'
        f"          <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>\n"
        f"          <geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>\n"
        f"        </collision>\n"
        f'        <visual name="{name}_vis">\n'
        f"          <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>\n"
        f"          <geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>\n"
        f"          <material><ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>"
        f"<diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>\n"
        f"        </visual>"
    )


def generate_benchmark_blobs() -> list[tuple[float, float, float]]:
    """Generate irregular ceiling blobs in Zone A and Zone B only (strictly ZERO in Zone C)."""
    blobs_a = cbl.generate_sparse_ceiling_blobs(
        ZONE_A_BOUNDS[0],
        ZONE_A_BOUNDS[1],
        ZONE_A_BOUNDS[2],
        ZONE_A_BOUNDS[3],
        CEILING_Z_M,
        seed=202612151,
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
        seed=202612152,
        min_dist_m=1.05,
        margin_m=0.85,
        fill_ratio=0.38,
    )
    combined = sorted(blobs_a + blobs_b, key=lambda p: (p[0], p[1]))
    # Enforce >= 0.80 m pairwise separation across the Zone A / Zone B seam.
    filtered: list[tuple[float, float, float]] = []
    for bx, by, bz in combined:
        if all((bx - fx) ** 2 + (by - fy) ** 2 >= 0.80 * 0.80 for fx, fy, _ in filtered):
            filtered.append((bx, by, bz))
    return filtered


def render_vision_lidar_benchmark_sdf() -> str:
    """Render the complete 3-zone Vision + LiDAR benchmark SDF."""
    wall_c = (0.58, 0.60, 0.63)
    rack_c = (0.18, 0.34, 0.56)
    crate_c = (0.64, 0.50, 0.32)
    pillar_c = (0.45, 0.47, 0.50)

    hz = 0.5 * WALL_H_M
    wall_parts = [
        # Zone C + Zone A north and south walls (x in [-16, 6], y = +-6)
        _box_link_parts("ac_north_wall", -5.0, 6.0, hz, 22.2, WALL_T_M, WALL_H_M, wall_c),
        _box_link_parts("ac_south_wall", -5.0, -6.0, hz, 22.2, WALL_T_M, WALL_H_M, wall_c),
        # Zone C west outer wall (x = -16, y in [-6, 6])
        _box_link_parts("c_west_wall", -16.0, 0.0, hz, WALL_T_M, 12.2, WALL_H_M, wall_c),
        # Zone C / Zone A partition wall (x = -6) with 4.0 m central doorway (y in [-2.0, +2.0])
        _box_link_parts("ca_part_north", -6.0, 4.0, hz, WALL_T_M, 4.0, WALL_H_M, wall_c),
        _box_link_parts("ca_part_south", -6.0, -4.0, hz, WALL_T_M, 4.0, WALL_H_M, wall_c),
        # Zone A / Zone B partition wall (x = +6) with 4.0 m central doorway (y in [-2.0, +2.0])
        # Extends to y = +-11 to close Zone B's west wall cleanly.
        _box_link_parts("ab_part_north", 6.0, 6.5, hz, WALL_T_M, 9.0, WALL_H_M, wall_c),
        _box_link_parts("ab_part_south", 6.0, -6.5, hz, WALL_T_M, 9.0, WALL_H_M, wall_c),
        # Zone B outer perimeter walls (x in [6, 28], y in [-11, 11])
        _box_link_parts("b_north_wall", 17.0, 11.0, hz, 22.2, WALL_T_M, WALL_H_M, wall_c),
        _box_link_parts("b_south_wall", 17.0, -11.0, hz, 22.2, WALL_T_M, WALL_H_M, wall_c),
        _box_link_parts("b_east_wall", 28.0, 0.0, hz, WALL_T_M, 22.2, WALL_H_M, wall_c),
    ]

    # Asymmetric LiDAR-rich racks, crates, and pillars in Zone A and Zone C (central y in [-2.2, 2.2] stays open).
    fixture_parts = [
        # Zone A fixtures
        _box_link_parts("za_rack_nw", -3.2, 4.3, 1.10, 2.6, 0.90, 2.20, rack_c),
        _box_link_parts("za_rack_ne", 2.0, 4.4, 1.10, 2.4, 0.85, 2.20, rack_c),
        _box_link_parts("za_crate_ne", 4.6, 3.7, 0.55, 1.1, 1.00, 1.10, crate_c, yaw=0.18),
        _box_link_parts("za_rack_sw", -2.6, -4.4, 1.10, 2.5, 0.90, 2.20, rack_c),
        _box_link_parts("za_crate_se", 2.3, -4.2, 0.60, 1.6, 1.00, 1.20, crate_c, yaw=-0.12),
        _box_link_parts("za_buttress_n", -0.3, 5.65, 1.00, 0.70, 0.50, 2.00, pillar_c),
        _box_link_parts("za_buttress_s", 4.1, -5.65, 1.00, 0.75, 0.50, 2.00, pillar_c),
        _cyl_link_parts("za_pillar_nw", -4.7, 2.9, 1.75, 0.22, WALL_H_M, pillar_c),
        _cyl_link_parts("za_pillar_se", 4.6, -2.9, 1.75, 0.22, WALL_H_M, pillar_c),
        # Zone C (Dark Bay) fixtures — strong LiDAR structure, ZERO ceiling blobs
        _box_link_parts("zc_rack_nw", -13.2, 4.2, 1.10, 2.8, 0.90, 2.20, rack_c),
        _box_link_parts("zc_crate_ne", -8.8, 4.0, 0.60, 1.5, 1.00, 1.20, crate_c, yaw=0.22),
        _box_link_parts("zc_rack_sw", -13.0, -4.1, 1.10, 2.6, 0.90, 2.20, rack_c),
        _box_link_parts("zc_crate_se", -8.9, -4.3, 0.55, 1.4, 0.95, 1.10, crate_c, yaw=-0.20),
        _box_link_parts("zc_buttress_w", -15.55, 1.4, 1.00, 0.70, 0.80, 2.00, pillar_c),
        _cyl_link_parts("zc_pillar_n", -10.8, 2.9, 1.75, 0.22, WALL_H_M, pillar_c),
        _cyl_link_parts("zc_pillar_s", -11.2, -2.8, 1.75, 0.22, WALL_H_M, pillar_c),
    ]

    ceiling_xml = cbl.render_warehouse_ceiling_xml(
        -16.2,
        28.2,
        -11.2,
        11.2,
        CEILING_Z_M,
        thickness_m=0.14,
        model_name="warehouse_ceiling",
        include_collision=True,
    )
    blobs = generate_benchmark_blobs()
    blobs_xml = cbl.render_ceiling_blobs_xml(blobs, model_name="warehouse_ceiling_blobs")

    walls_body = "\n".join(wall_parts)
    fixtures_body = "\n".join(fixture_parts)

    return f"""<?xml version="1.0" ?>
<!-- Generated by scripts/generators/vision_lidar_benchmark_gen.py. Do not edit by hand. -->
<!-- rig_pose_spec: spawn_x=0.0 spawn_y=0.0 spawn_z=0.02 spawn_yaw=0.0 -->
<!-- 3-zone Vision+LiDAR benchmark (H=3.50 m, {len(blobs)} ceiling blobs):
     Zone A [-6..6, -6..6] Cluttered Bay + blobs;
     Zone B [6..28, -11..11] Featureless Open Hall + blobs;
     Zone C [-16..-6, -6..6] Dark Bay (LiDAR-rich, 0 blobs). -->
<sdf version="1.9">
  <world name="vision_lidar_benchmark">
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
          <geometry><plane><normal>0 0 1</normal><size>60 40</size></plane></geometry>
          <surface>
            <friction>
              <ode><mu>1.2</mu><mu2>1.2</mu2></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 40</size></plane></geometry>
          <material>
            <ambient>0.36 0.37 0.39 1</ambient>
            <diffuse>0.46 0.47 0.49 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <model name="benchmark_walls">
      <static>true</static>
      <link name="walls">
{walls_body}
      </link>
    </model>

    <model name="benchmark_fixtures">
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


def main(argv: list[str] | None = None) -> int:
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "vision_lidar" / "vision_lidar_benchmark.sdf"
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", default=str(default_out), help="Output SDF path.")
    args = parser.parse_args(argv)
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    sdf_text = render_vision_lidar_benchmark_sdf()
    out_path.write_text(sdf_text, encoding="utf-8")
    blobs = generate_benchmark_blobs()
    print(f"GENERATED: {out_path} (blobs={len(blobs)}, ceiling_z={CEILING_Z_M:.2f}m)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
