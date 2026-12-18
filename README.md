# robot-gz-sim

Standalone 3D robot simulator built on Gazebo Sim (`10.7.0`) and ROS 2 Lyrical.
Supports GPU-accelerated sensors, realistic sensor noise, motion-distorted LiDAR, dynamic warehouses, and multi-robot fleets.

---

## Quick Start

Start the interactive terminal menu to pick a robot, world, and mode:

```bash
./sim.sh
```

Pull the pre-built Docker image once (auto-pulled if missing):

```bash
docker pull rovifylab/gazebo_sim:latest
```

---

## Common Commands

```bash
# Interactive 3D GUI launch
./sim.sh --robot trolley --world jetty_demo
./sim.sh --robot lifter --world pick

# Standalone simulator only (no client stack)
./sim.sh --sim-only --robot dual --world warehouse

# Headless run with realistic sensor noise (LiDAR, IMU, depth, wheels)
./sim.sh --sim-only --headless --robot trolley --world cluttered_indoor_room --realism realistic

# GPU-accelerated 2D LiDAR + GPU depth camera
./sim.sh --sim-only --headless --gpu nvidia --robot lifter --world warehouse --lidar-backend gpu_lidar --enable-gpu-depth --realism realistic

# Standard ROS 2 topics (Nav2 / slam_toolbox / RViz2)
./sim.sh --sim-only --ros2 --robot generic --world calib

# Multi-robot fleet
./sim.sh --fleet fleets/trolley_cart_convoy_2.fleet.yaml
```

List built-in robots, worlds, and fleets:

```bash
./sim.sh --list-robots
./sim.sh --list-worlds
./sim.sh --list-fleets
```

---

## Robots

| `lifter_amr` | `trolley_cart` | `arm_amr` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_lifter_amr.jpg" width="250" alt="lifter_amr" /> | <img src="docs/images/robot_trolley_cart.jpg" width="250" alt="trolley_cart" /> | <img src="docs/images/robot_arm_amr.jpg" width="250" alt="arm_amr" /> |
| Lift AMR with dual corner LiDARs, dual D455 depth cameras, IMU, and CAN lift deck. | Motorized cart with 360° LiDAR, IMU, and wide-angle/fisheye cameras. | Mobile base with dual LiDARs, IMU, and 6-DOF arm with gripper. |

| `dual_lidar_amr` | `compact_amr_wb474` / `wb461` | `rolltainer` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_dual_lidar_amr.jpg" width="250" alt="dual_lidar_amr" /> | <img src="docs/images/robot_compact_amr.jpg" width="250" alt="compact_amr" /> | <img src="docs/images/object_rolltainer.jpg" width="250" alt="rolltainer" /> |
| Dual-LiDAR warehouse AMR with IMU. | Compact AMR bases with corner LiDAR pockets and IMU. | Rolling rack payload with 4 swivel casters. |

Additional built-in robot models:

- `tb3_pi_omx` / `tb3_burger_omx`: Compact mobile base with OpenMANIPULATOR-X arm, LiDAR, and IMU.
- `tb3_pi_so101`: Compact mobile base with SO-ARM101 arm, LiDAR, and IMU.
- `generic_diff_drive`: Configurable baseline differential-drive robot.

---

## Worlds

| Jetty Warehouse (`warehouse/jetty_demo_warehouse.sdf`) | Dynamic Warehouse (`warehouse/jetty_warehouse_dynamic.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_jetty_demo.jpg" width="330" alt="Jetty warehouse" /> | <img src="docs/images/world_warehouse.jpg" width="330" alt="Dynamic warehouse" /> |
| High-bay warehouse with racks, docks, forklift, and walking workers. | Multi-aisle warehouse with racks, forklifts, and walking workers. |

| Rolltainer Pick (`rolltainer/rolltainer_real_rack.sdf`) | Worker Follow (`human_interaction/worker_follow.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_rolltainer_pick.jpg" width="330" alt="Rolltainer pick" /> | <img src="docs/images/world_worker_follow.jpg" width="330" alt="Worker follow" /> |
| Docking and lifting test scene with a rolling rack. | Warehouse loop with a walking worker to follow. |

All main worlds:

- `basic/calibration_room.sdf` (`calib`): Clean 10 m × 10 m room with reference pillar and checkerboard.
- `basic/cluttered_indoor_room.sdf`: Tight 7 m × 10 m cluttered indoor room with shelves, table legs, boxes, and doorway alcove for multi-pass mapping.
- `basic/corridor_corner.sdf` (`corridor`): L-shaped corner turn corridor.
- `warehouse/warehouse.sdf` (`warehouse`): Standard static warehouse.
- `warehouse/warehouse_challenging_dynamic.sdf`: Dense racking, narrow aisles, cluttered pick bay, and yielding workers.
- `warehouse/loaded_aisle_warehouse.sdf`: 44 m × 34 m 6-aisle warehouse with mixed cargo and rolltainers.
- `warehouse/mega_distribution_center.sdf`: 64 m × 44 m high-bay distribution center.
- `rolltainer/rolltainer_pick.sdf` (`pick`): Rolltainer pick and alignment scene.

---

## Useful Options

```bash
# Use local models, worlds, and launch files with an existing image
./sim.sh --sim-only --local-assets --robot lifter --world rolltainer/rolltainer_real_rack.sdf

# Check the resolved command without starting Gazebo
./scripts/run_gazebo_sim.sh --dry-run --robot trolley --world cluttered_indoor_room.sdf

# Enable host USB joystick passthrough (non-privileged)
./sim.sh --joystick --robot trolley --world warehouse

# Run parallel simulations on separate slots and CPU cores
./scripts/run_gazebo_sim.sh --headless --slot 0 --cpuset-cpus 0-7 --robot dual --world warehouse
./scripts/run_gazebo_sim.sh --headless --slot 1 --cpuset-cpus 8-15 --robot dual --world warehouse
```

---

## Build Locally & Release

```bash
# Build the local Docker image
./scripts/build_simulator.sh

# Fast two-layer release build (optional: --push, --rollout "host1,host2")
./scripts/release_image.sh --jobs 8
```

---

## Project Structure

```text
robot-gz-sim/
├── sim.sh                  # Interactive launcher entrypoint
├── models/                 # Built-in robot and payload URDF/xacro + model.yaml specs
├── worlds/                 # SDF worlds (basic, warehouse, rolltainer, human_interaction, ...)
├── fleets/                 # Multi-robot fleet YAML presets
├── plugins/                # Gazebo Sim C++ sensor, drive, lift, and pedestrian plugins
├── policy/                 # Pure header-only C++ physics and noise policy models
├── cpp/                    # C++ wire client library and unit tests
├── ros2_ws/                # ROS 2 bridge nodes, GPU LiDAR composer, launch files, realism YAML
├── ros2_adapters/          # Optional GZS1-to-ROS 2 adapter package
├── ros2_examples/          # Nav2 and slam_toolbox bringup examples
├── adapters/               # Client-specific profiles, launchers, and adapter tests
├── scripts/
│   ├── run_gazebo_sim.sh   # Core CLI launcher
│   ├── build_simulator.sh  # Local Docker image builder
│   ├── release_image.sh    # Two-layer release builder and rollout script
│   ├── lib/                # Shared shell/Python launcher helpers and realism loader
│   ├── runtime/            # Host/container relays, fleet control, fault & sensor switches
│   ├── generators/         # Deterministic world, mesh, slip-map, and 2D/3D map generators
│   ├── checks/             # Fidelity, primitive, GPU, and hardware verification scripts
│   └── tests/              # Offline Python unit and contract tests
├── tools/                  # 3D mesh export and viewer rendering helpers
├── examples/               # Minimal C++ GZS1 and ROS 2 probe examples
├── docker/                 # Dockerfile, entrypoint, and Compose definitions
└── docs/                   # Design docs, sensor models, and preview images
```

---

## Documentation

- [CONTRACT.md](CONTRACT.md) — Module boundaries, stability rules, and test contracts.
- [PROTOCOL.md](PROTOCOL.md) — GZS1 binary wire protocol and loopback port map.
- [ROS2_QUICKSTART.md](ROS2_QUICKSTART.md) — Running Nav2, `slam_toolbox`, and RViz2 against the simulator.
- [docs/GPU_SENSORS_AND_NOISE.md](docs/GPU_SENSORS_AND_NOISE.md) — GPU LiDAR, GPU depth, and sensor realism presets.
- [docs/DYNAMIC_WAREHOUSE_AND_PEDESTRIAN_YIELD.md](docs/DYNAMIC_WAREHOUSE_AND_PEDESTRIAN_YIELD.md) — Dynamic warehouse and yielding worker design.
- [docs/SINGLE_CLOCK_DESIGN.md](docs/SINGLE_CLOCK_DESIGN.md) — Simulation-time and host-clock rate scaling.
- [docs/FISHEYE_CAMERA_MODEL.md](docs/FISHEYE_CAMERA_MODEL.md) — Fisheye and wide-angle camera model.
- [docs/ORGO30_CAN_PROTOCOL.md](docs/ORGO30_CAN_PROTOCOL.md) — Simulated CAN lift-deck protocol.
- [models/IMU_FIDELITY.md](models/IMU_FIDELITY.md) & [models/MANIPULATOR_FIDELITY.md](models/MANIPULATOR_FIDELITY.md) — Hardware-calibrated IMU and arm fidelity tables.
