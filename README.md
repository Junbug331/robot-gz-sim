# robot-gz-sim

Standalone 3D simulation environment built on Gazebo Sim (`10.7.0`) with automatic GPU acceleration, realistic sensor suites, dynamic warehouse worlds, and multi-robot fleet support.

---

## Quick Start

Launch the interactive launcher to select your robot, world, and mode from a simple terminal menu:

```bash
./sim.sh
```

---

## Direct Launch

```bash
# Launch a robot in a dynamic warehouse (3D GUI + Web UI)
./sim.sh --robot lifter --world jetty
./sim.sh --robot trolley --world dynamic
./sim.sh --robot dual --world warehouse

# Standalone 3D simulator only (no client stack)
./sim.sh --sim-only --robot arm --world calib

# Headless mode (runs in background without opening a 3D window)
./sim.sh --headless --robot dual --world dynamic

# Multi-robot fleet convoy
./sim.sh --fleet fleets/trolley_cart_convoy_2.fleet.yaml
```

---

## Stationary lifter with a rolltainer

```bash
./sim.sh --sim-only --headless --gpu cpu --robot lifter --world rolltainer/rolltainer_real_rack.sdf --local-assets --enable-depth --enable-sim-clock
```

`--local-assets` mounts the checkout's models, worlds and launch files read-only.
The selected image still supplies the compiled plugins and bridge. Use a compatible
Jetty image. The two optional [depth and clock streams](PROTOCOL.md#optional-depth-and-simulation-time-streams)
use loopback. Append `--dry-run` to check the command without starting Gazebo.

## Discover Available Resources

```bash
# List all 3D robot models and sensors
./sim.sh --list-robots

# List all simulation worlds (warehouses, docking stations, calibration rooms)
./sim.sh --list-worlds

# List multi-robot fleet configurations
./sim.sh --list-fleets
```

---

## 3D Robot Models

| Model Stem | Common Aliases | Sensors & Features |
|---|---|---|
| `dual_lidar_amr` | `dual` | Dual SICK TiM571 LiDARs, Yost IMU |
| `compact_amr_wb474` | `wb474` | Opposite-diagonal TiM571 LiDARs, Yost IMU |
| `compact_amr_wb461` | `wb461` | Opposite-diagonal TiM571 LiDARs, Yost IMU |
| `lifter_amr` | `lifter` | Dual LiDARs, dual RealSense D455 depth, CAN lift |
| `trolley_cart` | `trolley` | Dual LiDARs, dual wideangle/fisheye cameras |
| `arm_amr` | `arm` | Dual LiDARs, inverted WT901 IMU, 6-DOF arm |
| `generic_diff_drive` | `generic`, `diff` | Configurable baseline differential-drive rig |

A keyword is any unique part of a model stem. The robot profile names of the selected client adapter (`--adapter`) work too.

---

## Simulation Worlds

- **`dynamic`** (`warehouse/dynamic_logistics_warehouse.sdf`): 234 colliders + 7 walking workers.
- **`jetty`** (`warehouse/jetty_warehouse_dynamic.sdf`): Distribution warehouse with pallet racks and workers.
- **`warehouse`** (`warehouse/warehouse.sdf`): Standard static warehouse.
- **`pick`** (`rolltainer/rolltainer_pick.sdf`): Rolltainer docking station and cart alignment.
- **`calib`** (`basic/calibration_room.sdf`): Clean rectangular calibration room.
- **`corridor`** (`basic/corridor_corner.sdf`): L-shaped corner corridor for turns.

---

## Docker Image

Pre-built Docker image is available on GitHub Container Registry:

```bash
# Pull and tag for instant local use
docker pull ghcr.io/junbug331/gazebo_sim:latest
docker tag ghcr.io/junbug331/gazebo_sim:latest gazebo_sim:local
```

Or build locally:
```bash
docker build -f docker/Dockerfile -t gazebo_sim:local .
```

---

## Specifications

- [`CONTRACT.md`](CONTRACT.md) — Module interface agreement.
- [`PROTOCOL.md`](PROTOCOL.md) — GZS1 binary wire protocol.
- [`ROS2_QUICKSTART.md`](ROS2_QUICKSTART.md) — Native ROS 2 Jazzy integration.
