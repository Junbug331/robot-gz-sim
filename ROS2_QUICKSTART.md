# Conventional ROS 2 Lyrical Quickstart (`robot-gz-sim`)

Use `robot-gz-sim` directly with standard ROS 2 Lyrical stacks (**Nav2**, **`slam_toolbox`**, **RViz2**, **`robot_localization`**, or custom ROS 2 planners) without needing any non-ROS client or ZeroMQ bridge.

The same Gazebo Jetty physics, swept LiDAR, wheel-odometry drift, IMU noise, and depth-camera plugins power both standard ROS 2 mode (`transport_mode:=ros2`) and GZS1 mode (`transport_mode:=gzs1`).

## 1. Standard ROS 2 Topic & TF Contract (`ros2_standard_sim.launch.py`)

| Topic / TF | ROS 2 Type | Direction | Notes |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Sim -> ROS 2 | Always set `use_sim_time:=true` in downstream nodes. |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS 2 -> Sim | Curvature-preserving diff-drive IK into `DiffDriveFidelityPlugin` (respects per-robot wheel speed ceiling and watchdog). |
| `/odom` | `nav_msgs/msg/Odometry` | Sim -> ROS 2 | Midpoint RK2 wheel odometry (`odom` -> `base_link`, includes simulated wheel slip/scrub when `zero_slip:=false`). |
| `/tf` | `tf2_msgs/msg/TFMessage` | Sim -> ROS 2 | Dynamic `odom -> base_link` transform (set `publish_odom_tf:=false` when an external EKF publishes `odom -> base_link`). |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Sim -> ROS 2 | Static URDF sensor mounts (`lidar_0_link`, `lidar_1_link`, `imu_link`, `front_depth_link`, `back_depth_link`). |
| `/joint_states` | `sensor_msgs/msg/JointState` | Sim -> ROS 2 | `left_wheel_joint`, `right_wheel_joint` (plus `arm_j1..arm_j6` when `enable_arm:=true`). |
| `/scan` | `sensor_msgs/msg/LaserScan` | Sim -> ROS 2 | Primary swept LiDAR (`lidar_0_link`, up to `25.0 m`). |
| `/scan_1` | `sensor_msgs/msg/LaserScan` | Sim -> ROS 2 | Secondary swept LiDAR (`lidar_1_link`) when `enable_lidar_1:=true` (default on `lifter_amr`). |
| `/imu` | `sensor_msgs/msg/Imu` | Sim -> ROS 2 | Noisy, delayed IMU (`imu_link`) from `ImuNoiseDelayNode`. |
| `/depth_0/image`, `/depth_1/image` | `sensor_msgs/msg/Image` | Sim -> ROS 2 | Depth images (`16UC1` mm) when enabled on the robot (e.g. `lifter_amr`). |

## 2. Option A: Native ROS 2 Lyrical Workspace (No Docker)

Prerequisites on Ubuntu 26.04 + ROS 2 Lyrical + Gazebo Jetty (`gz-sim10`, `ros-lyrical-ros-gz-bridge`, `ros-lyrical-robot-state-publisher`, `ros-lyrical-xacro`):

```bash
source /opt/ros/lyrical/setup.bash

# 1. Build and install the ROS-free policy headers and Gazebo Jetty plugins (from the repository root)
cmake -G Ninja -S policy -B /tmp/gz_policy_build -DCMAKE_INSTALL_PREFIX=/tmp/gz_install
cmake --install /tmp/gz_policy_build
CMAKE_PREFIX_PATH="/tmp/gz_install:${CMAKE_PREFIX_PATH:-}" \
  cmake -G Ninja -S plugins -B /tmp/gz_plugins_build -DCMAKE_INSTALL_PREFIX=/tmp/gz_install
cmake --build /tmp/gz_plugins_build -j
cmake --install /tmp/gz_plugins_build

# 2. Build the ROS 2 bridge workspace
export CMAKE_PREFIX_PATH="/tmp/gz_install:${CMAKE_PREFIX_PATH:-}"
(cd ros2_ws && colcon build --merge-install --install-base /tmp/gz_ros2_install)

# 3. Launch the simulator in standard ROS 2 mode
source /tmp/gz_ros2_install/setup.bash
export GAZEBO_SIM_MODELS_ROOT="$(pwd)/models"
export GAZEBO_SIM_WORLDS_ROOT="$(pwd)/worlds"
export GZ_SIM_SYSTEM_PLUGIN_PATH="/tmp/gz_install/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$(scripts/run_gazebo_sim.sh --print-resource-path)"
ros2 launch gazebo_sim_bridge ros2_standard_sim.launch.py \
  robot:=generic_diff_drive \
  world:="${GAZEBO_SIM_WORLDS_ROOT}/warehouse/warehouse.sdf" \
  headless:=false
```

## 3. Option B: One-Line Launcher (`./sim.sh --ros2`) or Raw Docker

From any copy or renamed folder of `robot-gz-sim` (zero hardcoded paths):

```bash
# Check Docker, simulator image, GPU, models, worlds, and ready-to-run commands
./sim.sh --doctor

# Terminal 1: start ANY robot in ANY world in standard ROS 2 mode (GUI or --headless)
./sim.sh --ros2 --robot generic --world warehouse --headless
# Or with realistic 50 Hz wheel telemetry, battery discharge, dock hold, and dark-surface LiDAR drop:
./sim.sh --ros2 --robot lifter --world rolltainer_cluttered_aisle --realism standard --headless

# Terminal 2 (host with ROS 2 Lyrical): verify topics on domain 77 (--ros-domain-id is pinned to 77 by localhost confinement policy)
export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic list
```

Raw Docker equivalent (no wrapper script):

```bash
docker build -f docker/Dockerfile -t gazebo_sim:local .

docker run --rm --network=host \
  -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  gazebo_sim:local \
  ros2 launch gazebo_sim_bridge ros2_standard_sim.launch.py \
    robot:=generic_diff_drive \
    world:=/opt/gazebo_sim/worlds/warehouse/warehouse.sdf \
    headless:=true
```

## 4. Running `slam_toolbox` (Online Async Mapping)

Install `ros-lyrical-slam-toolbox` on your ROS 2 host (or container), then launch against the running simulator:

```bash
export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch ros2_examples/slam_toolbox_bringup.launch.py \
  use_sim_time:=true
```

Drive the robot with `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true` (publishes `/cmd_vel`), and save the finished map with `ros2 run nav2_map_server map_saver_cli -f warehouse_map`.

## 5. Running Nav2 (Planning, Control & Localization)

Install `ros-lyrical-navigation2` and `ros-lyrical-nav2-bringup` on your ROS 2 host (or container):

```bash
export ROS_DOMAIN_ID=77
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Generic diff-drive (0.60 x 0.45 m, single 360-deg LiDAR /scan) with online SLAM:
ros2 launch ros2_examples/nav2_bringup.launch.py \
  robot:=generic_diff_drive \
  slam:=true

# Lifter AMR (1.30 x 0.70 m, dual diagonal LiDARs /scan + /scan_1) on a saved map:
ros2 launch ros2_examples/nav2_bringup.launch.py \
  robot:=lifter_amr \
  slam:=false \
  map:=/path/to/warehouse_map.yaml
```

## 6. Using an External EKF (`robot_localization`) or Dual Mode (`both`)

- **External EKF (`odom -> base_link` owned by `ekf_node`):** pass `publish_odom_tf:=false` to `ros2_standard_sim.launch.py`, then fuse `/odom` and `/imu` in `robot_localization`.
- **Dual transport (`transport_mode:=both`):** runs both `ros2_standard_adapter_node` and `gazebo_sim_link_bridge_node` together so ROS 2 visualization/inspection tools can observe a GZS1 session simultaneously (note: in `both` mode the IMU remains on `/gazebo_sim/imu` for `gazebo_sim_link_bridge_node`, whereas `transport_mode:=ros2` remaps it to `/imu`).
