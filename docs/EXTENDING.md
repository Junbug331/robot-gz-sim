# Extending `robot-gz-sim`

Add a new **world**, **robot model**, **sensor**, **plugin**, or **client adapter** without modifying core launcher code.

---

## 1. Add a World (Zero Script Edits)

Drop a `.sdf` file under any folder in `worlds/<category>/` (new folders are discovered automatically on `GZ_SIM_RESOURCE_PATH` and by `./sim.sh --list-worlds`):

```bash
mkdir -p worlds/my_site
cp worlds/basic/calibration_room.sdf worlds/my_site/hall_a.sdf
./sim.sh --list-worlds | grep hall_a
./sim.sh --sim-only --headless --robot generic_diff_drive --world my_site/hall_a.sdf --dry-run
```

> Keep all collision shapes as `<box>`, `<cylinder>`, `<sphere>`, or horizontal `ground_plane` so CPU swept LiDAR and fast DART physics stay accurate (`scripts/checks/check_world_primitives.py`).

---

## 2. Add a Robot Model (Zero Launch-Script Edits)

Create `models/<my_robot>/` with three files:

```text
models/<my_robot>/
├── model.yaml              # schema_version: 1, capabilities, geometry, limits, sensors, meshes
├── <my_robot>.urdf.xacro   # robot URDF including shared macros from ../common/
└── launch_defaults.yaml    # default spawn, IMU/LiDAR noise, and optional arm/lift flags
```

Declare capabilities in `model.yaml` (`can_lift_deck`, `has_arm`, `has_gripper`, `gpu_only_depth`) and per-sensor specs (`fov_deg`, `beams`, `sweep_direction`, `min_range_m`, `front_depth`). Launch scripts read those capabilities automatically.

```bash
./sim.sh --list-robots | grep my_robot
./sim.sh --sim-only --headless --robot my_robot --world calib --dry-run
```

---

## 3. Add a Sensor (One Registry + One Macro)

1. Register its specs, display name, and CLI aliases in `models/common/sensor_registry.yaml` (`depth_cameras:` or `lidars_2d:`).
2. Add its reusable macro under `models/common/<my_sensor>.urdf.xacro` (with fast primitive collision geometry and opt-in sensor flags defaulting to `false`).
3. If it is a swappable wrist RGB-D camera (`swappable_wrist: true`), add one branch in `models/common/wrist_rgbd_camera.urdf.xacro`. All robot arms inherit it automatically.
4. For RGB-D launch options, use the vendor-neutral arguments (`depth_source:=rgbd`, `enable_front_rgbd_color:=true`, `enable_front_rgbd_imu:=true`, `rgbd_depth_width:=...`).

```bash
python3 -m unittest scripts/tests/test_sensor_registry.py
python3 -B scripts/checks/check_gazebo_sim_meshes.py --module-root .
```

---

## 4. Add a Gazebo Plugin (One Folder + One CMake Block)

1. Put pure math/policy logic in a header under `policy/include/gazebo_sim_policy/` with a GoogleTest under `plugins/tests/`.
2. Create `plugins/<my_plugin>/<MyPlugin>.cpp` registering the Gazebo system plugin.
3. Add one `gazebo_sim_add_plugin(...)` block in `plugins/CMakeLists.txt`:

```cmake
gazebo_sim_add_plugin(MyCustomPlugin
    SOURCES my_plugin/MyCustomPlugin.cpp
    INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/my_plugin
    LIBS
        gazebo_sim_policy::gazebo_sim_policy
        gz-sim::gz-sim gz-plugin::register gz-transport::gz-transport
        gz-msgs::gz-msgs sdformat::sdformat
)
```

4. Rebuild and verify inside the container:

```bash
./scripts/build_simulator.sh
./scripts/checks/run_full_verification.sh
```

---

## 5. Connect a Client Stack (`adapters/`)

Keep all client-specific configuration and bridge scripts inside `adapters/<your_client>/` (never in core folders; see [CONTRACT.md](../CONTRACT.md)). Connect via either:
- **GZS1 binary protocol** over loopback ZeroMQ ([PROTOCOL.md](../PROTOCOL.md)), or
- **Standard ROS 2 topics** (`./sim.sh --sim-only --ros2 ...`; see [ROS2_QUICKSTART.md](../ROS2_QUICKSTART.md)).
