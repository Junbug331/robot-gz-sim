# robot-gz-sim

Standalone Gazebo Jetty (`10.7.0`) + ROS 2 Lyrical simulator container, plugins, worlds, and ROS-free C++ GZS1 client SDK. See [`CONTRACT.md`](CONTRACT.md), [`PROTOCOL.md`](PROTOCOL.md), and [`ROS2_QUICKSTART.md`](ROS2_QUICKSTART.md).

## 1. Build the Container Image

Build `gazebo_sim:local` from the repo root using `docker/docker-compose.yml` (`context: ..`, `dockerfile: docker/Dockerfile`):

```bash
docker compose -f docker/docker-compose.yml --profile cpu build
```

## 2. Run with Docker Compose

Compose runs with `network_mode: none`, `privileged: true`, `/tmp/.X11-unix:/tmp/.X11-unix:rw`, `/dev:/dev` (joystick hot-plug), `..:/opt/robot-gz-sim`, and `${ROBOT_GZ_SIM_WORKSPACE_DIR:-..}:/workspace`:

```bash
# Headless CPU
mkdir -p /tmp/gz_sock
GAZEBO_SIM_SOCKET_DIR=/tmp/gz_sock ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" \
  docker compose -f docker/docker-compose.yml --profile cpu run --rm gazebo_sim_cpu

# GUI CPU (allow local X11 first)
xhost +local:docker
GAZEBO_SIM_SOCKET_DIR=/tmp/gz_sock ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" DISPLAY="$DISPLAY" \
  docker compose -f docker/docker-compose.yml --profile gui-cpu run --rm gazebo_sim_gui_cpu

# Headless NVIDIA GPU
GAZEBO_SIM_SOCKET_DIR=/tmp/gz_sock ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" \
  docker compose -f docker/docker-compose.yml --profile nvidia run --rm gazebo_sim_nvidia

# GUI NVIDIA GPU
xhost +local:docker
GAZEBO_SIM_SOCKET_DIR=/tmp/gz_sock ROBOT_GZ_SIM_WORKSPACE_DIR="$PWD" DISPLAY="$DISPLAY" \
  docker compose -f docker/docker-compose.yml --profile gui-nvidia run --rm gazebo_sim_gui_nvidia
```

## 3. Select Worlds (`category/name.sdf` or Short Name)

Pass `--world` (or `GAZEBO_SIM_WORLD`) as either `category/name.sdf` or the old short name; `jetty_warehouse_dynamic.sdf` uses `bullet-featherstone` (`1 ms`) while the other worlds use `DART` (`1 ms`) (plus `walking_person_kinematic_contacts.sdf` on `bullet-featherstone`):

```bash
# Basic calibration room (short name or category path)
scripts/run_gazebo_sim.sh --headless --world basic/calibration_room.sdf
scripts/run_gazebo_sim.sh --headless --world calibration_room.sdf

# Dynamic logistics warehouse (DART 1 ms, pre-exported Nav2 map in worlds/warehouse/)
scripts/run_gazebo_sim.sh --headless --world warehouse/dynamic_logistics_warehouse.sdf

# Official gazebosim/jetty_demo warehouse + 7 walking workers (bullet-featherstone 1 ms, offline)
scripts/run_gazebo_sim.sh --headless --world warehouse/jetty_warehouse_dynamic.sdf

# Upstream gazebosim/jetty_demo showcase world (baked into image)
scripts/run_gazebo_sim.sh --headless --world warehouse/jetty_demo.sdf
```

## 4. Check Joystick Devices Inside Compose

With `privileged: true` and `/dev:/dev`, hot-plugged `/dev/input/js*` pads appear live inside a running container:

```bash
docker exec -it <container_name> ls -l /dev/input/js*
```

## 5. Export a Nav2 Occupancy Map

Export a P5 `.pgm` + `.yaml` map from any world offline under `--network=none`:

```bash
docker run --rm --network=none --pull=never -v "$PWD/out:/out" gazebo_sim:local \
  python3 -B /opt/gazebo_sim/scripts/export_occupancy_grid.py \
    --world /opt/gazebo_sim/worlds/warehouse/dynamic_logistics_warehouse.sdf \
    --out-prefix /out/map --width 360 --height 260 --resolution 0.10
```

## 6. Build and Test Standalone C++ SDK

Build and run all ROS-free C++ and Python unit tests without a parent repo:

```bash
cmake -G Ninja -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DGAZEBO_SIM_BUILD_TESTS=ON -DGAZEBO_SIM_BUILD_EXAMPLES=ON
cmake --build build
ctest --test-dir build --output-on-failure --no-tests=error
```

## 7. Repository Layout

- `docker/` — `Dockerfile`, `docker-compose.yml`, `entrypoint.sh`, `container_launch.sh`, `package_versions.env`, `patches/`, `zenoh/`
- `scripts/` — `run_gazebo_sim.sh` and `build_simulator.sh` (top-level CLI), plus `runtime/` (helpers, relay, map export), `checks/` (guards, parity, GPU checks), `generators/` (world/map generators), `tests/` (unit/contract tests)
- `worlds/` — `basic/`, `warehouse/`, `human_interaction/`, `rolltainer/`, `cp_on_cells/`
