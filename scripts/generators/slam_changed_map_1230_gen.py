#!/usr/bin/env python3
"""Generate paired baseline vs changed-map warehouse worlds for SLAM/planner map-mismatch testing.

Both worlds share identical permanent perimeter walls, structural columns, and a 3.2 m main
drive corridor so a robot can build its SLAM map in `warehouse_map_baseline_1230.sdf` and then
localize and plan in `warehouse_map_changed_1230.sdf`, where ~35% of movable pallet racks and
floor crates have been added, removed, or shifted (while keeping the main aisle clear).

Primitive-only SDF (box/cylinder), zero mesh colliders.
Provenance: ASSUMED 35% movable-obstacle churn for SLAM/planner robustness testing (2026-12-30).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

WORLD_HALF_X = 12.0
WORLD_HALF_Y = 8.0
WALL_H = 3.6
WALL_T = 0.25


def _box_model(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, rgba: str, yaw: float = 0.0) -> str:
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="col">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>
        <visual name="vis">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
      </link>
    </model>"""


def build_world_sdf(changed: bool) -> tuple[str, dict]:
    models: list[str] = []
    # Permanent perimeter walls with asymmetric door niche on east wall (anti-aliasing for SLAM)
    models.append(_box_model("wall_north", 0.0, WORLD_HALF_Y + 0.5 * WALL_T, 0.5 * WALL_H, 2 * WORLD_HALF_X + WALL_T, WALL_T, WALL_H, "0.72 0.74 0.76 1"))
    models.append(_box_model("wall_south", 0.0, -WORLD_HALF_Y - 0.5 * WALL_T, 0.5 * WALL_H, 2 * WORLD_HALF_X + WALL_T, WALL_T, WALL_H, "0.72 0.74 0.76 1"))
    models.append(_box_model("wall_west", -WORLD_HALF_X - 0.5 * WALL_T, 0.0, 0.5 * WALL_H, WALL_T, 2 * WORLD_HALF_Y + WALL_T, WALL_H, "0.68 0.70 0.73 1"))
    models.append(_box_model("wall_east_n", WORLD_HALF_X + 0.5 * WALL_T, 4.5, 0.5 * WALL_H, WALL_T, 7.0, WALL_H, "0.68 0.70 0.73 1"))
    models.append(_box_model("wall_east_s", WORLD_HALF_X + 0.5 * WALL_T, -4.5, 0.5 * WALL_H, WALL_T, 7.0, WALL_H, "0.68 0.70 0.73 1"))
    models.append(_box_model("wall_east_niche_back", WORLD_HALF_X + 1.2 + 0.5 * WALL_T, 0.0, 0.5 * WALL_H, WALL_T, 2.2, WALL_H, "0.60 0.62 0.66 1"))
    models.append(_box_model("wall_east_niche_n", WORLD_HALF_X + 0.6, 1.0, 0.5 * WALL_H, 1.2, WALL_T, WALL_H, "0.60 0.62 0.66 1"))
    models.append(_box_model("wall_east_niche_s", WORLD_HALF_X + 0.6, -1.0, 0.5 * WALL_H, 1.2, WALL_T, WALL_H, "0.60 0.62 0.66 1"))

    # Permanent structural pillars (non-repeating spacing along X)
    for idx, (px, py) in enumerate([(-7.5, 4.2), (-2.0, 4.2), (4.8, 4.2), (-6.2, -4.2), (1.3, -4.2), (7.4, -4.2)]):
        models.append(_box_model(f"pillar_{idx}", px, py, 0.5 * WALL_H, 0.45, 0.45, WALL_H, "0.42 0.45 0.48 1"))

    # Permanent shelves (always present in both baseline and changed worlds)
    permanent_racks = [
        ("rack_perm_nw", -8.8, 6.2, 3.2, 1.1, 2.2),
        ("rack_perm_ne", 6.5, 6.2, 4.0, 1.1, 2.2),
        ("rack_perm_sw", -8.2, -6.2, 3.8, 1.1, 2.2),
        ("rack_perm_se", 7.0, -6.2, 3.5, 1.1, 2.2),
        ("rack_perm_mid_n", -3.0, 6.2, 2.6, 1.1, 2.2),
        ("rack_perm_mid_s", 1.8, -6.2, 2.8, 1.1, 2.2),
    ]
    for name, rx, ry, sx, sy, sz in permanent_racks:
        models.append(_box_model(name, rx, ry, 0.5 * sz, sx, sy, sz, "0.26 0.42 0.58 1"))

    # Movable pallets/crates (~35% churn between baseline and changed; keeps y in [-2.0, +2.0] main aisle clear)
    baseline_movable = [
        ("crate_base_1", -5.0, 2.8, 1.2, 1.0, 1.1),
        ("crate_base_2", 0.5, 2.9, 1.4, 1.0, 1.2),
        ("crate_base_3", 5.5, 2.8, 1.2, 1.0, 1.1),
        ("crate_base_4", -4.0, -2.9, 1.3, 1.0, 1.1),
        ("crate_base_5", 3.5, -2.8, 1.2, 1.0, 1.2),
    ]
    changed_movable = [
        # crate_base_1 shifted 1.4 m east; crate_base_2 removed; crate_base_3 kept;
        # crate_base_4 removed; crate_base_5 shifted 1.1 m west; 3 new pallets/carts added along sides
        ("crate_shifted_1", -3.6, 2.8, 1.2, 1.0, 1.1),
        ("crate_kept_3", 5.5, 2.8, 1.2, 1.0, 1.1),
        ("crate_shifted_5", 2.4, -2.8, 1.2, 1.0, 1.2),
        ("pallet_new_n1", 2.2, 3.0, 1.6, 1.1, 1.4),
        ("pallet_new_s1", -1.2, -3.0, 1.5, 1.1, 1.3),
        ("pallet_new_s2", 8.2, -2.9, 1.4, 1.0, 1.2),
    ]
    active_movable = changed_movable if changed else baseline_movable
    for name, mx, my, sx, sy, sz in active_movable:
        models.append(_box_model(name, mx, my, 0.5 * sz, sx, sy, sz, "0.62 0.46 0.28 1"))

    world_name = "warehouse_map_changed_1230" if changed else "warehouse_map_baseline_1230"
    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.10">
  <world name="default">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <scene>
      <ambient>0.65 0.65 0.65 1</ambient>
      <background>0.82 0.84 0.86 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.78 0.78 0.78 1</ambient><diffuse>0.78 0.78 0.78 1</diffuse></material>
        </visual>
      </link>
    </model>
{chr(10).join(models)}
  </world>
</sdf>
"""
    meta = {
        "world": world_name,
        "changed_variant": changed,
        "provenance": "ASSUMED (~35% movable pallet/crate churn vs identical permanent walls/pillars)",
        "spawn": {"x": -9.0, "y": 0.0, "z": 0.02, "yaw": 0.0},
        "clear_corridor_y_m": [-2.0, 2.0],
        "movable_objects": [m[0] for m in active_movable],
    }
    return sdf, meta


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path(__file__).resolve().parents[2] / "worlds" / "warehouse",
    )
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    for changed, stem in [(False, "warehouse_map_baseline_1230"), (True, "warehouse_map_changed_1230")]:
        sdf, meta = build_world_sdf(changed)
        (args.out_dir / f"{stem}.sdf").write_text(sdf, encoding="utf-8")
        (args.out_dir / f"{stem}_meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    print(f"[slam_changed_map_1230_gen] wrote baseline & changed worlds to {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
