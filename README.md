# robot-gz-sim

3D robot simulator on Gazebo Sim (`10.7.0`) and ROS 2 Lyrical.

---

## Quick Start

```bash
# Pull the pre-built image first (launchers enforce --pull=never; or build locally with ./scripts/build_simulator.sh)
docker pull rovifylab/gazebo_sim:latest

# Launch the interactive menu
./sim.sh
```

---

## Common Commands

```bash
# 3D GUI launch
./sim.sh --robot trolley --world cluttered_indoor_room
./sim.sh --robot lifter --world pick

# TB3 Waffle Pi + arm + gripper + mounted D435 camera
./sim.sh --sim-only --gui --robot tb3_pi_omx --world calib --enable-arm --enable-gripper --enable-depth --enable-cameras
./sim.sh --sim-only --gui --robot tb3_pi_so101 --world calib --enable-arm --enable-gripper --enable-depth --enable-cameras

# Headless with realistic sensor noise (GPU LiDAR + GPU depth)
./sim.sh --sim-only --headless --gpu nvidia --robot lifter --world warehouse --lidar-backend gpu_lidar --enable-gpu-depth --realism realistic

# Two-shell manual mode (Host Gazebo + Separate client container)
./sim.sh manual --robot trolley --world cluttered_indoor_room --realism realistic

# Standard ROS 2 topics (Nav2 / slam_toolbox / RViz2)
./sim.sh --sim-only --ros2 --robot generic --world calib

# Multi-robot fleet
./sim.sh --fleet fleets/trolley_cart_convoy_2.fleet.yaml
```

List models, worlds, and fleets:

```bash
./sim.sh --list-robots
./sim.sh --list-worlds
./sim.sh --list-fleets
```

---

## Robots

| `tb3_pi_omx` | `tb3_pi_so101` | `lifter_amr` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_tb3_pi_omx.jpg" width="260" alt="tb3_pi_omx" /> | <img src="docs/images/robot_tb3_pi_so101.jpg" width="260" alt="tb3_pi_so101" /> | <img src="docs/images/robot_lifter_amr.jpg" width="260" alt="lifter_amr" /> |
| TB3 Waffle Pi + OpenMANIPULATOR-X + gripper + D435 + LiDAR + IMU | TB3 Waffle Pi + SO-ARM101 + gripper + D435 + LiDAR + IMU | Lift AMR + 2× LiDAR + 2× D455 + IMU + CAN lift |

| `trolley_cart` | `arm_amr` | `dual_lidar_amr` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_trolley_cart.jpg" width="260" alt="trolley_cart" /> | <img src="docs/images/robot_arm_amr.jpg" width="260" alt="arm_amr" /> | <img src="docs/images/robot_dual_lidar_amr.jpg" width="260" alt="dual_lidar_amr" /> |
| Motorized cart + 360° LiDAR + IMU + cameras | Mobile base + 6-DOF arm + gripper + 2× LiDAR + IMU | Dual-LiDAR warehouse AMR + IMU |

| `compact_amr_wb474` / `wb461` | `rolltainer` |
| :---: | :---: |
| <img src="docs/images/robot_compact_amr.jpg" width="260" alt="compact_amr" /> | <img src="docs/images/object_rolltainer.jpg" width="260" alt="rolltainer" /> |
| Compact AMR bases + corner LiDARs + IMU | Rolling rack payload + 4 swivel casters |

Also included: `tb3_burger_omx`, `generic_diff_drive`.

---

## Worlds

| Cluttered Indoor Room (`basic/cluttered_indoor_room.sdf`) | Jetty Warehouse (`warehouse/jetty_demo_warehouse.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_cluttered_indoor_room.jpg" width="340" alt="Cluttered indoor room" /> | <img src="docs/images/world_jetty_demo.jpg" width="340" alt="Jetty warehouse" /> |

| Loaded Aisle (`warehouse/loaded_aisle_warehouse.sdf`) | Mega Distribution (`warehouse/mega_distribution_center.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_loaded_aisle_warehouse.jpg" width="340" alt="Loaded aisle warehouse" /> | <img src="docs/images/world_mega_distribution_center.jpg" width="340" alt="Mega distribution center" /> |

| Rolltainer Pick (`rolltainer/rolltainer_real_rack.sdf`) | Worker Follow (`human_interaction/worker_follow.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_rolltainer_pick.jpg" width="340" alt="Rolltainer pick" /> | <img src="docs/images/world_worker_follow.jpg" width="340" alt="Worker follow" /> |

Also included: `basic/calibration_room.sdf`, `basic/corridor_corner.sdf`, `warehouse/warehouse.sdf`, `warehouse/jetty_warehouse_dynamic.sdf`, `warehouse/warehouse_challenging_dynamic.sdf`, `rolltainer/rolltainer_pick.sdf`.

---

## Build & Multi-Slot

```bash
# Build local Docker image
./scripts/build_simulator.sh

# Fast release build (optional: --push, --rollout "host1,host2")
./scripts/release_image.sh --jobs 8

# Run 2 simulations in parallel
./scripts/run_gazebo_sim.sh --headless --slot 0 --cpuset-cpus 0-7 --robot dual --world warehouse
./scripts/run_gazebo_sim.sh --headless --slot 1 --cpuset-cpus 8-15 --robot dual --world warehouse
```

---

## Project Layout

```text
robot-gz-sim/
├── sim.sh              # Main CLI launcher
├── models/             # Robot & payload URDF/xacro + model.yaml
├── worlds/             # SDF worlds (basic, warehouse, rolltainer, human_interaction)
├── fleets/             # Multi-robot fleet configs
├── plugins/            # Gazebo C++ plugins (drive, LiDAR, IMU, depth, arm, gripper, lift)
├── policy/             # Header-only C++ physics & noise models
├── ros2_ws/            # ROS 2 bridge, GPU LiDAR composer, launch files, realism YAML
├── adapters/           # Client adapters & two-shell manual tutorial
├── scripts/            # Core CLI (run_gazebo_sim.sh, build_simulator.sh, release_image.sh) + lib/runtime/generators/checks/tests
├── tools/              # 3D mesh export & studio renderer
├── docker/             # Dockerfile & Compose files
└── docs/               # Sensor/protocol docs & preview images
```

---

## Docs

- [adapters/README.md](adapters/README.md) — Two-shell manual tutorial (Host Gazebo + separate client container)
- [CONTRACT.md](CONTRACT.md) — Module boundaries & stability rules
- [PROTOCOL.md](PROTOCOL.md) — GZS1 binary protocol & port map
- [ROS2_QUICKSTART.md](ROS2_QUICKSTART.md) — Nav2, `slam_toolbox`, and RViz2 guide
- [docs/GPU_SENSORS_AND_NOISE.md](docs/GPU_SENSORS_AND_NOISE.md) — GPU LiDAR, GPU depth & noise presets
- [models/IMU_FIDELITY.md](models/IMU_FIDELITY.md) · [models/MANIPULATOR_FIDELITY.md](models/MANIPULATOR_FIDELITY.md) — Calibrated IMU & arm tables
