# robot-gz-sim

Standalone 3D simulation environment built on Gazebo Sim (`10.7.0`) with automatic GPU acceleration, realistic sensor suites, dynamic warehouse worlds, and multi-robot fleet support.

---

## Quick Start

Launch the interactive launcher to select your robot, world, and mode from a simple terminal menu:

```bash
./sim.sh
```

---

## 3D Robots & Worlds

### Robots & Payloads

| `lifter_amr` | `trolley_cart` | `arm_amr` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_lifter_amr.jpg" width="260" alt="lifter_amr 3D model" /> | <img src="docs/images/robot_trolley_cart.jpg" width="260" alt="trolley_cart 3D model" /> | <img src="docs/images/robot_arm_amr.jpg" width="260" alt="arm_amr 3D model" /> |
| Low-profile lift robot with corner LiDARs, depth cameras, and a motorized lift deck. | Motorized utility cart with push handle, LiDAR, and front cameras. | Mobile robot base with rear cabinet and 6-joint robotic arm with gripper. |

| `dual_lidar_amr` | `compact_amr_wb474` / `wb461` | `rolltainer` |
| :---: | :---: | :---: |
| <img src="docs/images/robot_dual_lidar_amr.jpg" width="260" alt="dual_lidar_amr 3D model" /> | <img src="docs/images/robot_compact_amr.jpg" width="260" alt="compact_amr 3D model" /> | <img src="docs/images/object_rolltainer.jpg" width="260" alt="rolltainer rack 3D model" /> |
| Standard warehouse base with dual corner LiDARs and IMU. | Compact wheelbase base with opposite-corner LiDAR pockets. | Rolling storage rack with four swivel caster wheels for lift and carry tests. |

### Simulation Worlds

| Jetty Demo Warehouse (`warehouse/jetty_demo_warehouse.sdf`) | Distribution Warehouse (`warehouse/jetty_warehouse_dynamic.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_jetty_demo.jpg" width="340" alt="Jetty Demo industrial warehouse world" /> | <img src="docs/images/world_warehouse.jpg" width="340" alt="Distribution warehouse world" /> |
| Full `gazebosim/jetty_demo` high-bay warehouse with steel roof trusses, mezzanine & generators, loading docks, pallet racks, packing stations, forklift, and walking workers. | Multi-aisle warehouse with tall pallet racks, forklifts, and walking workers. |

| Rolltainer Pick (`rolltainer/rolltainer_real_rack.sdf`) | Worker Follow (`human_interaction/worker_follow.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_rolltainer_pick.jpg" width="340" alt="Rolltainer pick world" /> | <img src="docs/images/world_worker_follow.jpg" width="340" alt="Worker follow world" /> |
| Docking and lifting test room with a `lifter_amr` facing a rolling rack. | Industrial warehouse aisle loop with a `trolley_cart` trailing a walking worker around central pallet racking. |

| Calibration Room (`basic/calibration_room.sdf`) | |
| :---: | :---: |
| <img src="docs/images/world_calibration_room.jpg" width="340" alt="Calibration room world" /> | |
| Clean test room with a wall checkerboard target and reference pillar. | |

| Loaded Aisle Warehouse (`warehouse/loaded_aisle_warehouse.sdf`) | Mega Distribution Center (`warehouse/mega_distribution_center.sdf`) |
| :---: | :---: |
| <img src="docs/images/world_loaded_aisle_warehouse.jpg" width="340" alt="Loaded aisle warehouse world" /> | <img src="docs/images/world_mega_distribution_center.jpg" width="340" alt="Mega distribution center world" /> |
| 44 m × 34 m industrial pallet-rack warehouse with 6 numbered aisles (`01`–`06`), heavy mixed cargo, cones, and staged rolltainers. | 64 m × 44 m high-bay distribution center with 4-tier blue/red racks, central AMR highway, 4 loading dock bays, and animated workers. |

---

## Direct Launch

```bash
# Launch a robot in a dynamic warehouse (3D GUI + Web UI)
./sim.sh --robot trolley --world jetty_demo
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

> **Note (`jetty_demo` / `jetty` worlds):** `warehouse/jetty_demo_warehouse.sdf` and `warehouse/jetty_warehouse_dynamic.sdf` reference image-baked Apache-2.0 `gazebosim/jetty_demo` models (100% offline under `--network=none`) from the built or pulled simulator Docker image (`gazebo_sim:local` or `rovifylab/gazebo_sim:latest`), and also work with `--local-assets`. For purely repo-local worlds with no image-baked models, use `dynamic`, `warehouse`, `worker_follow`, `calib`, `corridor`, or `pick`.

---

## Client Adapters

`robot-gz-sim` is a standalone simulator module. Client-specific robot profiles, launchers, and offline map builders live strictly under `adapters/<name>/` rather than in the core simulator tree. Select an adapter with `./sim.sh --adapter <name>` or `GAZEBO_SIM_ADAPTER=<name>` (or pass `--sim-only` to run the standalone 3D simulator with no client stack). See the README inside each `adapters/<name>/` folder for client-specific workflows.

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
./scripts/run_gazebo_sim.sh --list-robots    # alias for --list-models

# List all simulation worlds (warehouses, docking stations, calibration rooms)
./sim.sh --list-worlds
./scripts/run_gazebo_sim.sh --list-worlds --json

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

- **`jetty_demo`** (`warehouse/jetty_demo_warehouse.sdf`): Full offline `gazebosim/jetty_demo` high-bay industrial warehouse (roof trusses, mezzanine & generators, loading docks, 6 pallet rack rows, 98 picking shelves, 10 packing stations, forklift, pallet jacks, dumpster, ladders, handtrucks, overhead spotlights, and 6 animated walking workers).
- **`warehouse/loaded_aisle_warehouse.sdf`**: Large 44 m × 34 m densely loaded 6-aisle (`01`–`06`) industrial warehouse with heavy mixed cargo, wet-floor spill zone, and staged rolltainers (100% offline).
- **`warehouse/mega_distribution_center.sdf`**: 64 m × 44 m high-bay distribution center with 13 4-tier rack rows, wide central AMR highway, 4 loading dock bays, rolltainer yard, and 2 animated workers (100% offline).
- **`dynamic`** (`warehouse/dynamic_logistics_warehouse.sdf`): 234 colliders + 7 walking workers.
- **`jetty`** (`warehouse/jetty_warehouse_dynamic.sdf`): Distribution warehouse with pallet racks and workers (uses image-baked `jetty_demo` models).
- **`warehouse`** (`warehouse/warehouse.sdf`): Standard static warehouse.
- **`pick`** (`rolltainer/rolltainer_pick.sdf`): Rolltainer docking station and cart alignment.
- **`calib`** (`basic/calibration_room.sdf`): Clean rectangular calibration room.
- **`corridor`** (`basic/corridor_corner.sdf`): L-shaped corner corridor for turns.

---

## Docker Image

Pull the pre-built Docker image (used automatically if `gazebo_sim:local` is absent locally, or select explicitly with `GAZEBO_SIM_IMAGE` / `--image`):

```bash
docker pull rovifylab/gazebo_sim:latest
# Optional: tag as the default local tag
docker tag rovifylab/gazebo_sim:latest gazebo_sim:local
```

Or build locally from the repository root (uses `http://packages.ros.org/ros2/ubuntu` by default; override with `--build-arg ROS_APT_BASE_URL=...` if using a mirror):
```bash
docker build -f docker/Dockerfile -t gazebo_sim:local .
```

### Opt-in Host Joystick Passthrough & USB Hotplug

Both `scripts/run_gazebo_sim.sh` and `docker/docker-compose.yml` default to least-privilege isolation (`--network=none`, `--cap-drop ALL`, `--security-opt no-new-privileges:true`, non-root `--user`, no `/dev` mount). To expose host `/dev/input/js*` with USB replug support without `--privileged`:

```bash
# Launcher (single robot or standalone)
./sim.sh --sim-only --robot generic_diff_drive --world calib --joystick --joystick-device /dev/input/js0

# Docker Compose overlay
GAZEBO_SIM_UID=$(id -u) GAZEBO_SIM_GID=$(id -g) \
GAZEBO_SIM_INPUT_GID=$(getent group input | cut -d: -f3) \
docker compose -f docker/docker-compose.yml -f docker/docker-compose.joystick.yml \
  --profile gui-nvidia run --rm gazebo_sim_gui_nvidia
```

Host requirements and security note for non-root USB hotplug/replug:
- Pre-create `${GAZEBO_SIM_SOCKET_DIR:-/tmp/gazebo_sim_bridge}` owned by your UID:GID before running Docker Compose.
- Kernel `joydev`/input subsystem exposes `/dev/input/js*` under char major `13` (scoped by cgroup rule `c 13:* rw` and read-only `/dev/input:ro` bind mount; `/dev/uinput` is intentionally excluded).
- Host udev assigns group `input` (`0660`/`0664`) to `/dev/input/js*` on plug/replug (e.g., `SUBSYSTEM=="input", KERNEL=="js*", GROUP="input", MODE="0660"`), and `GAZEBO_SIM_INPUT_GID` must be set to the host numeric `input` GID (resolved automatically by the launchers).
- **Security notice:** Enabling opt-in `/dev/input` + `c 13:* rw` with group `input` also allows the container to read other host `/dev/input/event*` devices owned by group `input` (including host keyboards/mice). Enable only on trusted local workstations.

---

## Runtime Sensor Unplug / Replug Switch

Simulate pulling and replugging a single sensor or drive cable while the simulator and connected client stay running (zero restarts):

```bash
# Show current state (imu, lidar_0, lidar_1, depth_0, depth_1, camera_0, camera_1, wheels, arm)
python3 scripts/runtime/sensor_switch.py status

# Unplug a sensor indefinitely, or for a timed window
python3 scripts/runtime/sensor_switch.py unplug imu
python3 scripts/runtime/sensor_switch.py unplug lidar_0 --duration 5

# Replug one sensor or all sensors
python3 scripts/runtime/sensor_switch.py replug imu
python3 scripts/runtime/sensor_switch.py replug --all
```

Works from the host (auto-detecting the running `gazebo_sim` container) or inside the container; pass `--robot <name>` for multi-robot fleets or `--container <name>` when multiple containers are running.

---

## Specifications

- [`CONTRACT.md`](CONTRACT.md) — Module interface agreement.
- [`PROTOCOL.md`](PROTOCOL.md) — GZS1 binary wire protocol.
- [`ROS2_QUICKSTART.md`](ROS2_QUICKSTART.md) — Native ROS 2 Lyrical integration.
