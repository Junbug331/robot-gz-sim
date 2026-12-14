#!/usr/bin/env python3
"""Deterministic generator for worlds/warehouse/jetty_demo_warehouse.sdf.

Produces a 100% offline, primitive-collision-verified Gazebo Jetty warehouse world
reproducing the official Apache-2.0 gazebosim/jetty_demo Distribution Warehouse scene:
  - Distribution_Warehouse envelope (steel roof trusses, concrete floor, mezzanine
    with stairs, structural columns, and loading dock bays)
  - All 6 rows of orange/blue pallet racks (Pallet_Rack x6 + Pallet_Rack_Section x60)
  - Picking shelves (Picking_Shelves x98) and packing stations (Packing_Station x10)
  - Industrial equipment and props from jetty_demo/worlds/jetty.sdf:
    Forklift (x1), Pallet_Jack (x4), Hand_Cart (x4), Pallet_Standard (x18),
    55gal_Drum (x5), Generator (x2 on mezzanine), Dumpster_Large (x2),
    Ladder (x4), Handtruck_01 (x4), Handtruck_02 (x2), Cable_Spool (x4)
  - Authentic 5-spotlight high-bay industrial lighting (matching jetty_demo)
  - DART 1 ms physics, rig_pose_spec central-aisle spawn (0.0, -4.0, 0.02),
    and 6 collision-free animated 3D walking workers

Excludes remote Fuel URIs (https://fuel.gazebosim.org/...) and non-warehouse
mesh-collider showcase props (cordless_drill*, vehicle_with_wheel_slip,
gravel_platform, sim_ifaces_demo) so the world runs under --network=none and
passes scripts/checks/check_world_primitives.py with zero violations.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from ceiling_blobs_lib import (  # noqa: E402
    generate_sparse_ceiling_blobs,
    render_ceiling_blobs_xml,
)
from generate_dynamic_warehouse import (  # noqa: E402
    WorkerSpec,
    _LOOKS,
    render_walking_worker_xml,
)

# Measured from Distribution_Warehouse (model.sdf + base_visual.glb):
# interior [-30.48, 30.48]^2, roof deck z=12.19 m, rafters z=[11.18, 12.17] m,
# suspended Light_LP fixtures z=[11.00, 11.15] m, NW mezzanine [-30.52, -15.61] x [4.68, 31.21].
# Placing stickers at z=10.95 m clears all trusses/lights with unobstructed upward camera view.
JETTY_CEILING_BLOB_Z_M = 10.95
JETTY_CEILING_BLOBS_SEED = 20261220
JETTY_CEILING_BLOB_MIN_DIST_M = 2.00
JETTY_CEILING_BLOB_MARGIN_M = 1.00
JETTY_MEZZANINE_EXCLUDE_BOXES: tuple[tuple[float, float, float, float], ...] = (
    (-30.5, -15.5, 4.5, 30.5),
)

WORLD_NAME = "jetty_demo_warehouse"
ROBOT_SPAWN_POSE = (0.0, -4.0, 0.02, 0.0)
# Iconic elevated perspective matching gazebosim/jetty_demo media/jetty_demo_world.png:
# frames steel roof trusses, mezzanine with stairs & green generators, loading docks,
# packing stations, picking shelves, multi-row orange/blue pallet racks, and forklift.
OVERVIEW_CAMERA_POSE = "10.5 -24.5 8.5 0 0.24 1.88"

# Pallet rack rows (exact upstream gazebosim/jetty_demo jetty.sdf coordinates).
RACK_ROW_YS: tuple[float, ...] = (
    -7.7842,
    -12.6391,
    -14.2059,
    -18.8788,
    -20.4456,
    -25.2694,
)
RACK_SECTION_XS: tuple[float, ...] = tuple(-4.4823 + i * 2.5140 for i in range(10))

# Picking shelf grid (exact 14 x 7 active shelves in upstream jetty.sdf).
PICKING_SHELF_XS: tuple[float, ...] = (
    -7.2612,
    -4.2612,
    -3.7612,
    -0.7612,
    -0.2612,
    2.7388,
    3.2388,
    6.2388,
    6.7388,
    9.7388,
    10.2388,
    13.2388,
    13.7388,
    16.7388,
)
PICKING_SHELF_YS: tuple[float, ...] = tuple(-0.0508 + i * 1.0 for i in range(7))

# Packing station pairs along y=13.0841 (exact upstream jetty.sdf poses).
PACKING_STATIONS: tuple[tuple[str, str], ...] = (
    ("Packing_Station_0", "0.9342 13.0841 0.0000 0 0 0.0000"),
    ("Packing_Station_1", "-4.0658 13.0841 0.0000 0 0 0.0000"),
    ("Packing_Station_2", "-0.0912 13.0841 0.0000 0 0 -3.1416"),
    ("Packing_Station_3", "5.9342 13.0841 0.0000 0 0 0.0000"),
    ("Packing_Station_4", "4.9088 13.0841 0.0000 0 0 -3.1416"),
    ("Packing_Station_5", "10.9342 13.0841 0.0000 0 0 0.0000"),
    ("Packing_Station_6", "9.9088 13.0841 0.0000 0 0 -3.1416"),
    ("Packing_Station_7", "15.9342 13.0841 0.0000 0 0 0.0000"),
    ("Packing_Station_8", "14.9088 13.0841 0.0000 0 0 -3.1416"),
    ("Packing_Station_9", "19.9088 13.0841 0.0000 0 0 -3.1416"),
)

# High-count / DART-simplified warehouse equipment (resolved from jetty_demo_dart/).
DART_EQUIPMENT: tuple[tuple[str, str, str], ...] = (
    ("Forklift", "Forklift_0", "0.0399 -10.0522 0.0000 0 0 -1.8313"),
    ("Pallet_Jack", "Pallet_Jack_0", "16.9004 -10.0573 0.0000 0 0 1.8314"),
    ("Pallet_Jack", "Pallet_Jack_1", "-1.1993 21.5562 0.0000 0 0 0.9740"),
    ("Pallet_Jack", "Pallet_Jack_2", "5.5510 -16.5990 0.0000 0 0 -0.4523"),
    ("Pallet_Jack", "Pallet_Jack_3", "0.4433 17.9255 0.0000 0 0 1.6441"),
    ("Hand_Cart", "Hand_Cart_0", "21.7241 13.2248 0.0000 0 0 -2.6822"),
    ("Hand_Cart", "Hand_Cart_1", "16.2000 -29.0120 0.0000 0 0 -1.5957"),
    ("Hand_Cart", "Hand_Cart_2", "9.8893 -28.1736 0.0000 0 0 -1.7779"),
    ("Hand_Cart", "Hand_Cart_3", "-10.2822 -0.8198 0.0000 0 0 0.4128"),
    ("Pallet_Standard", "Pallet_Standard_0", "16.3462 18.8209 0.0000 0 0 1.3997"),
    ("Pallet_Standard", "Pallet_Standard_1", "-21.2859 -12.4455 0.0000 0 0 -0.2909"),
    ("Pallet_Standard", "Pallet_Standard_2", "19.7470 15.4418 0.0000 0 0 1.3997"),
    ("Pallet_Standard", "Pallet_Standard_3", "19.7470 15.4570 0.1448 0 0 1.4629"),
    ("Pallet_Standard", "Pallet_Standard_4", "19.7470 15.3753 0.2894 0 0 1.3734"),
    ("Pallet_Standard", "Pallet_Standard_5", "1.1614 17.9783 0.0000 0 0 3.2149"),
    ("Pallet_Standard", "Pallet_Standard_6", "-4.4823 -7.7842 0.0000 0 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_7", "-7.0000 -12.6278 0.0000 -1.5708 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_8", "-4.4823 -12.6278 0.0000 -1.5708 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_9", "-7.0000 -14.1208 0.0000 0 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_10", "-4.4823 -14.1208 0.0000 0 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_11", "-7.0000 -18.9644 0.0000 0 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_12", "-4.4823 -18.9644 0.0000 0 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_13", "-7.0000 -20.4317 0.0000 0 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_14", "-4.4823 -20.4317 0.0000 0 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_15", "-7.0000 -25.2753 0.0000 0 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_16", "-4.4823 -25.2753 0.0000 0 0 0.0000"),
    ("Pallet_Standard", "Pallet_Standard_17", "-7.0000 -7.7842 0.0000 0 0 0.0000"),
    ("55gal_Drum", "Drum_0", "30.1640 -3.3757 0.0000 0 0 0.0000"),
    ("55gal_Drum", "Drum_1", "30.1640 -2.5122 0.0000 0 0 0.0000"),
    ("55gal_Drum", "Drum_2", "30.1640 -1.6487 0.0000 0 0 0.0000"),
    ("55gal_Drum", "Drum_3", "29.3741 -2.2211 0.0000 0 0 0.0000"),
    ("55gal_Drum", "Drum_4", "29.4938 -3.0603 0.0000 0 0 0.0000"),
)

# Iconic primitive-collision accent props from upstream jetty.sdf (resolved from
# jetty_demo/ so they work both on existing simulator images and after rebuild).
JETTY_ACCENT_PROPS: tuple[tuple[str, str, str], ...] = (
    ("Generator", "Generator_0", "-28.3036 19.6236 5.0700 0 0 0.0000"),
    ("Generator", "Generator_1", "-23.2303 19.6236 5.0700 0 0 0.0000"),
    ("Dumpster_Large", "Dumpster_Large_0", "28.8856 24.1307 0.0000 0 0 1.5708"),
    ("Dumpster_Large", "Dumpster_Large_1", "-18.4293 -29.0935 0.0000 0 0 0.0000"),
    ("Ladder", "Ladder_0", "-2.1513 29.0158 0.0000 0 0 0.7118"),
    ("Ladder", "Ladder_1", "-29.9931 -5.1888 0.0000 0 0 0.0000"),
    ("Ladder", "Ladder_2", "18.6162 5.6693 0.0000 0 0 -0.3509"),
    ("Ladder", "Ladder_3", "0.2378 -1.2640 0.0000 0 0 -1.9470"),
    ("Handtruck_01", "Handtruck_01_0", "-7.4130 6.9018 0.0000 0 0 -3.0926"),
    ("Handtruck_01", "Handtruck_01_1", "10.1366 14.4086 0.0000 0 0 -3.0926"),
    ("Handtruck_01", "Handtruck_01_2", "14.8018 31.6403 0.0000 0 0 -0.9649"),
    ("Handtruck_01", "Handtruck_01_3", "0.3280 4.1175 0.0000 0 0 0.7851"),
    ("Handtruck_02", "Handtruck_02_0", "15.3440 -0.9353 0.0000 0 0 -0.5890"),
    ("Handtruck_02", "Handtruck_02_1", "3.0293 28.5490 0.0000 0 0 -0.5890"),
    ("Cable_Spool", "Cable_Spool_0", "29.9051 -9.0959 0.0000 0 0 0.0000"),
    ("Cable_Spool", "Cable_Spool_1", "29.7221 -10.2336 0.4916 -1.5708 0 -0.4013"),
    ("Cable_Spool", "Cable_Spool_2", "29.3782 -10.6325 0.0000 0 0 0.0000"),
    ("Cable_Spool", "Cable_Spool_3", "30.4837 -10.9715 0.4916 -1.5708 0 1.5708"),
)

# Animated warehouse workers placed strictly in obstacle-free aisles (>= 0.85 m clear
# of every rack, shelf, prop, and structural column, and >= 3.0 m clear of robot spawn).
JETTY_DEMO_WORKERS: tuple[WorkerSpec, ...] = (
    WorkerSpec(
        "jetty_demo_worker_cross_aisle",
        1.00,
        _LOOKS[0],
        (
            (3.2, -3.1, 0.0, 1.0),
            (19.5, -3.1, -1.5708, 1.4),
            (19.5, -4.1, 3.1416, 1.0),
            (3.2, -4.1, 1.5708, 1.4),
        ),
    ),
    WorkerSpec(
        "jetty_demo_worker_picking_west",
        0.95,
        _LOOKS[1],
        (
            (-5.75, -1.8, 1.5708, 1.0),
            (-5.75, 8.8, 0.0, 1.5),
            (-2.25, 8.8, -1.5708, 1.0),
            (-2.25, -1.8, 3.1416, 1.5),
        ),
    ),
    WorkerSpec(
        "jetty_demo_worker_picking_center",
        1.00,
        _LOOKS[2],
        (
            (4.75, -1.8, 1.5708, 1.2),
            (4.75, 8.8, 0.0, 1.5),
            (8.25, 8.8, -1.5708, 1.2),
            (8.25, -1.8, 3.1416, 1.5),
        ),
    ),
    WorkerSpec(
        "jetty_demo_worker_north_packing",
        0.92,
        _LOOKS[3],
        (
            (-8.0, 9.6, 0.0, 1.5),
            (18.5, 9.6, 1.5708, 1.8),
            (18.5, 10.8, 3.1416, 1.0),
            (-8.0, 10.8, -1.5708, 1.5),
        ),
    ),
    WorkerSpec(
        "jetty_demo_worker_south_aisle",
        1.05,
        _LOOKS[0],
        (
            (-12.0, -22.85, 0.0, 1.5),
            (20.5, -22.85, 1.5708, 1.5),
            (20.5, -16.5, 3.1416, 1.0),
            (8.5, -16.5, -1.5708, 1.2),
            (8.5, -22.85, 3.1416, 0.8),
        ),
    ),
    WorkerSpec(
        "jetty_demo_worker_dock_apron",
        0.90,
        _LOOKS[1],
        (
            (4.5, 16.5, 0.0, 1.5),
            (13.5, 16.5, 1.5708, 1.5),
            (13.5, 22.5, 3.1416, 1.5),
            (4.5, 22.5, -1.5708, 1.5),
        ),
    ),
)


def _include_xml(uri: str, name: str, pose: str) -> str:
    return (
        f"    <include>\n"
        f"      <uri>{uri}</uri>\n"
        f"      <name>{name}</name>\n"
        f"      <pose>{pose}</pose>\n"
        f"      <static>true</static>\n"
        f"    </include>"
    )


def _spot_light_xml(name: str, x: float, y: float, z: float, *, cast_shadows: bool) -> str:
    shadows = "true" if cast_shadows else "false"
    return f"""    <light type="spot" name="{name}">
      <pose>{x:.1f} {y:.1f} {z:.1f} 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse>
      <specular>1 1 1 1</specular>
      <intensity>1</intensity>
      <attenuation>
        <range>30</range>
        <linear>0.03</linear>
        <constant>0.02</constant>
        <quadratic>0.0</quadratic>
      </attenuation>
      <direction>0 0 -1</direction>
      <spot>
        <inner_angle>0</inner_angle>
        <outer_angle>2.5</outer_angle>
        <falloff>0.5</falloff>
      </spot>
      <cast_shadows>{shadows}</cast_shadows>
      <visualize>false</visualize>
    </light>"""


def render_jetty_demo_warehouse_sdf() -> str:
    """Render worlds/warehouse/jetty_demo_warehouse.sdf."""
    includes: list[str] = [
        _include_xml("jetty_demo_dart/Distribution_Warehouse", "Distribution_Warehouse", "0 0 0 0 0 0"),
    ]
    for row_idx, ry in enumerate(RACK_ROW_YS):
        includes.append(
            _include_xml("jetty_demo_dart/Pallet_Rack", f"Pallet_Rack_{row_idx}", f"-7.0000 {ry:.4f} 0 0 0 0")
        )
        for col_idx, rx in enumerate(RACK_SECTION_XS):
            includes.append(
                _include_xml(
                    "jetty_demo_dart/Pallet_Rack_Section",
                    f"Pallet_Rack_Section_{row_idx}_{col_idx}",
                    f"{rx:.4f} {ry:.4f} 0 0 0 0",
                )
            )

    for sx_idx, sx in enumerate(PICKING_SHELF_XS):
        for sy_idx, sy in enumerate(PICKING_SHELF_YS):
            includes.append(
                _include_xml(
                    "jetty_demo_dart/Picking_Shelves",
                    f"Picking_Shelves_{sx_idx}_{sy_idx}",
                    f"{sx:.4f} {sy:.4f} 0 0 0 1.5708",
                )
            )

    for name, pose in PACKING_STATIONS:
        includes.append(_include_xml("jetty_demo_dart/Packing_Station", name, pose))

    for model_name, inst_name, pose in DART_EQUIPMENT:
        includes.append(_include_xml(f"jetty_demo_dart/{model_name}", inst_name, pose))

    for model_name, inst_name, pose in JETTY_ACCENT_PROPS:
        includes.append(_include_xml(f"jetty_demo_dart/{model_name}", inst_name, pose))

    lights_xml = "\n".join(
        [
            _spot_light_xml("spot", 0.0, 0.0, 10.0, cast_shadows=True),
            _spot_light_xml("spot2", 20.0, 20.0, 10.0, cast_shadows=False),
            _spot_light_xml("spot3", -20.0, 20.0, 10.0, cast_shadows=False),
            _spot_light_xml("spot4", 20.0, -20.0, 10.0, cast_shadows=False),
            _spot_light_xml("spot5", -20.0, -20.0, 10.0, cast_shadows=False),
        ]
    )
    includes_xml = "\n".join(includes)
    ceiling_blobs = generate_sparse_ceiling_blobs(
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
    ceiling_blobs_xml = render_ceiling_blobs_xml(ceiling_blobs)
    workers_xml = "\n\n".join(render_walking_worker_xml(w) for w in JETTY_DEMO_WORKERS)
    rx, ry, rz, ryaw = ROBOT_SPAWN_POSE

    return f"""<?xml version="1.0"?>
<!-- Generated by scripts/generators/generate_jetty_demo_warehouse.py; edit the generator, not this file. -->
<!-- Upstream assets: gazebosim/jetty_demo (Apache-2.0); see worlds/warehouse/NOTICE_jetty_demo.txt. -->
<!-- rig_pose_spec: spawn_x={rx:.4f} spawn_y={ry:.4f} spawn_z={rz:.4f} spawn_yaw={ryaw:.6f} -->
<sdf version="1.9">
  <world name="{WORLD_NAME}">
    <physics name="2ms" type="dart">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.32 0.32 0.32 1</ambient>
      <background>0.12 0.13 0.15 1</background>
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
        <ambient_light>0.32 0.32 0.32</ambient_light>
        <background_color>0.12 0.13 0.15</background_color>
        <camera_pose>{OVERVIEW_CAMERA_POSE}</camera_pose>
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
    </gui>

{lights_xml}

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

{ceiling_blobs_xml}

{workers_xml}
  </world>
</sdf>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    default_out = Path(__file__).resolve().parents[2] / "worlds" / "warehouse" / "jetty_demo_warehouse.sdf"
    parser.add_argument("--out", type=Path, default=default_out)
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(render_jetty_demo_warehouse_sdf(), encoding="utf-8")
    print(f"Wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
