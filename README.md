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

## Rolltainer room for localization and SURGE

From the standalone checkout on a host with the agent_drive dev image and the offline SURGE builder, run
`adapters/agent_drive/scripts/build_rolltainer_map.sh`. This creates a new
`../agent_drive/maps/gz_rolltainer/` folder. An optional first argument selects a fresh destination.
Set `AGENT_DRIVE_ROOT` if the product lives elsewhere. The builder refuses an existing destination.

Choose `maps/gz_rolltainer/gz_rolltainer_2d.pcd` for localization. The product's
`p2d_extract_map` reads the 3D PCD and cuts a slab 120 ± 50 mm above the fitted floor,
flattened to z=0. Set `P2D_EXTRACT_MAP` to override the binary in the product build tree.
The direct slice stays in scratch for comparison. The companion binary `gz_rolltainer.pcd` includes floor points and obstacle surfaces.
SURGE uses the generated tiles and topology in the same folder. Both clouds use world XY in meters,
with no leveling or origin shift. Initialize the robot at the SDF spawn pose (0, 0, 0 yaw).
The cart and robot are dynamic and stay out of the static maps. This small room tests local navigation.

For an isolated adapter run, pass `--world worlds/rolltainer/rolltainer_real_rack.sdf` and
`--map-folder ../agent_drive/maps/gz_rolltainer` to `adapters/agent_drive/scripts/run_gazebo_robot.sh`.
The adapter checks the SDF and map hashes before staging the whole folder. Without this option
the existing 2D-only flow remains available.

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

## Specifications

- [`CONTRACT.md`](CONTRACT.md) — Module interface agreement.
- [`PROTOCOL.md`](PROTOCOL.md) — GZS1 binary wire protocol.
- [`ROS2_QUICKSTART.md`](ROS2_QUICKSTART.md) — Native ROS 2 Jazzy integration.
