# gzs1_ros2_adapter (Apache-2.0)

Thin, Gazebo-free ROS 2 adapter package that connects any ROS 2 Humble (Ubuntu 22.04),
Jazzy (Ubuntu 24.04), or Lyrical (Ubuntu 26.04) consumer workspace to a running
Gazebo Jetty simulator over the binary GZS1 ZeroMQ wire protocol (`127.0.0.1:26549..26583`)
with **zero cross-distro DDS** and **zero Gazebo/`ros_gz`/`sdformat` dependencies**.

## Dependencies

- ROS 2 packages: `ament_cmake`, `rclcpp`, `rosgraph_msgs`, `sensor_msgs`, `geometry_msgs`,
  `nav_msgs`, `tf2_msgs`, `trajectory_msgs`, `std_srvs`, `robot_state_publisher`, `xacro`.
- System library: `libzmq3-dev` (`pkg-config libzmq` / `<zmq.h>` — no `cppzmq` required).

## Build (Humble 22.04 or Jazzy 24.04)

```bash
source /opt/ros/<humble|jazzy>/setup.bash
colcon build --paths sim/robot-gz-sim/ros2_adapters/gzs1_ros2_adapter \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Run

1. Start the Gazebo Jetty simulator with `transport_mode:=gzs1 enable_sim_clock:=true`
   (and `enable_depth:=true` if depth topics are needed). When running under `--network=none`,
   relay the shared bridge UDS directory (`26549..26583`) into loopback inside the consumer
   container using `sim/robot-gz-sim/scripts/runtime/tcp_uds_relay.py --mode tcp-to-uds`.
2. Launch the adapter inside your Humble or Jazzy ROS 2 workspace:

```bash
ros2 launch gzs1_ros2_adapter gzs1_ros2_adapter.launch.py \
    robot:=generic_diff_drive \
    models_root:=/path/to/sim/robot-gz-sim/models \
    connect_host:=127.0.0.1 \
    enable_sim_clock:=true
```

## Exposed ROS 2 Topics

| Topic | Type | Direction | Source |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Pub | GZS1 `SimClock` (type 9, port `26549`) |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Sub | `twistToWheelSpeeds` -> GZS1 `WheelCmd` (port `26551`) |
| `/odom` | `nav_msgs/msg/Odometry` | Pub | GZS1 `WheelState` (port `26550`) -> `Ros2WheelOdomIntegrator` |
| `/tf` | `tf2_msgs/msg/TFMessage` | Pub (opt) | `odom -> base_link` (`publish_odom_tf:=true`) |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Pub | Local `robot_state_publisher` when `models_root` is set |
| `/joint_states` | `sensor_msgs/msg/JointState` | Pub | Merged `WheelState` + optional `ArmState` (port `26582`) |
| `/scan` (+ `/scan_1`) | `sensor_msgs/msg/LaserScan` | Pub | GZS1 `LidarScan` (ports `26560`/`26561`, `0.0 -> +inf`) |
| `/imu` | `sensor_msgs/msg/Imu` | Pub (`RELIABLE`) | GZS1 `ImuSample` (port `26570`) |
| `/depth_{0,1}/{image,camera_info}` | `sensor_msgs/msg/{Image,CameraInfo}` | Pub (opt) | GZS1 `DepthFrame` (type 8, ports `26575`/`26576`) |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Sub (opt) | `buildArmMoveFromJointTrajectory` -> GZS1 `ArmCmd` (`26583`) |
