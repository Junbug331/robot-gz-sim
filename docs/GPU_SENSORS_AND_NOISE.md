# GPU Sensors, Motion Distortion, Noise & Drift Reference

This document describes all Gazebo Jetty (`gz-sim 10` / `gz-sensors 9/10`) GPU and physics sensors supported in `robot-gz-sim`, how GPU acceleration is invoked, how to switch between the default CPU rolling-sweep LiDAR and GPU-accelerated LiDAR with rolling-shutter motion distortion, and the physically grounded noise and bias/drift models applied across every sensor.

---

## 1. Supported Gazebo `gz-sensors` Suite

| Sensor | Gazebo `<sensor type>` | Gazebo System Plugin | Render Backend | Reusable Macro / Module | Opt-In / Default |
|---|---|---|---|---|---|
| 2D Rolling-Sweep LiDAR (default) | Custom `SweptLidarPlugin` | `libSweptLidarPlugin.so` | CPU primitive raygrid | All robot `.urdf.xacro` | **Default** (`lidar_backend:=swept`) |
| 2D GPU LiDAR (rolling-shutter) | `gpu_lidar` | `gz-sim-sensors-system` | OGRE2 GPU | `models/common/gpu_lidar.urdf.xacro` (`gpu_lidar_2d`) + `gpu_lidar_swept_composer.py` | Opt-in (`--lidar-backend gpu_lidar`) |
| 3D Multi-Layer GPU LiDAR (16/32-ch) | `gpu_lidar` | `gz-sim-sensors-system` | OGRE2 GPU | `models/common/gpu_lidar.urdf.xacro` (`gpu_lidar_3d`) | Reusable macro |
| RGB / IR Cameras | `camera` | `gz-sim-sensors-system` | OGRE2 GPU | `models/common/realsense_d455.urdf.xacro`, `models/trolley_cart/` | Opt-in (`enable_cameras`, `enable_*_d455_color/infra`) |
| Wide-Angle / Fisheye Camera | `wideanglecamera` | `gz-sim-sensors-system` | OGRE2 GPU | `models/trolley_cart/trolley_cart.urdf.xacro` | Opt-in (`--enable-cameras`) |
| Depth Camera (RealSense D455) | `depth_camera` | `gz-sim-sensors-system` | OGRE2 GPU + `D455DepthProcessorNode` | `models/common/realsense_d455.urdf.xacro` | Opt-in (`--enable-depth`, `depth_source:=d455`, `enable_*_d455_depth`) |
| 6-Axis IMU | `imu` | `gz-sim-imu-system` | Physics | `models/common/wt901_imu.urdf.xacro` + `ImuNoiseDelayNode`, `realsense_d455` BMI055 | **Default ON** (primary IMU); D455 IMU opt-in |
| Bumper Contact Sensor | `contact` | `gz-sim-contact-system` | Physics (DART) | `models/common/bumper_contact.urdf.xacro` (`bumper_contact`) | Opt-in (`--enable-bumper-contact`) |

---

## 2. GPU Acceleration Invocation (`ogre2` + NVIDIA Runtime)

1. **System plugin auto-injection:** `generic_diff_drive_sim.launch.py` automatically injects
   `<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>`
   into the world SDF whenever any GPU sensor (`gpu_lidar`, `depth_camera`, `camera`, `wideanglecamera`) is active, and injects
   `gz-sim-contact-system` when `enable_bumper_contact:=true`. Worlds remain clean and incur zero GPU overhead when GPU sensors are off.
2. **Container GPU preflight & runtime:** `scripts/run_gazebo_sim.sh` runs `sim_gpu_preflight.sh` (`--gpu auto|nvidia|cpu`) and passes
   `--runtime=nvidia`, `NVIDIA_VISIBLE_DEVICES=all`, `NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute`,
   `__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json`, and `OGRE_RTT_MODE=Copy` into the `--network=none` container.
3. **Fail-closed CPU guard:** Under `--gpu auto`, enabling GPU sensors (`--lidar-backend gpu_lidar`, `--enable-cameras`, or world GPU sensors) refuses CPU software rendering (`llvmpipe`) so timing claims are never silently degraded.

---

## 3. LiDAR Backends, Motion Distortion & Deskew Contract

### Switching Backends

```bash
# Default CPU rolling-sweep LiDAR (bit-for-bit preserved for existing gates)
bash scripts/run_gazebo_sim.sh --headless --robot lifter_amr --world calibration_room.sdf

# GPU-accelerated OGRE2 LiDAR with rolling-shutter ego-motion distortion, noise & drift
bash scripts/run_gazebo_sim.sh --headless --gpu auto --robot lifter_amr \
  --world calibration_room.sdf --lidar-backend gpu_lidar

# ROS 2 launch argument equivalent (also works with ros2_standard_sim.launch.py)
ros2 launch gazebo_sim_bridge generic_diff_drive_sim.launch.py \
  robot:=lifter_amr lidar_backend:=gpu_lidar gpu_lidar_sub_sweeps:=10
```

### How GPU LiDAR Motion Distortion Works

A native Gazebo `<sensor type="gpu_lidar">` renders an instantaneous snapshot (`dt = 0` across all beams). To produce realistic spinning-LiDAR motion skew while keeping OGRE2 GPU raycasting against full 3D visual/collision geometry:

1. `gpu_lidar_2d` renders high-rate GPU sub-sweeps at `update_rate = scan_rate_hz * gpu_lidar_sub_sweeps` (default `10` sub-sweeps/rev: `150 Hz` for `15 Hz` scanners, `100 Hz` for `10 Hz` scanners) onto `/lidar_0/gpu_raw` (and `/lidar_1/gpu_raw`).
2. `gpu_lidar_swept_composer.py` stitches consecutive GPU sub-sweeps across each active sweep duration using **midpoint-aligned angular sectors**:
   - Sector `0` is centered on beam `0` (timestamp `t_start`),
   - Interior sector `m` is centered on beam `m * (N - 1) / (K - 1)` (timestamp `t_m`),
   - Final sector `K - 1` is centered on beam `N - 1` (timestamp `t_end`).
   - Partial-FOV scanners (e.g., `270 deg` SICK TiM571 at `15 Hz`) span `50.0 ms` active sweep followed by `16.67 ms` dead-time, preserving exact `15.0 Hz` revolution cadence.
   - Full-circle `360 deg` scanners reuse the revolution boundary capture so the active sweep spans the full `100.0 ms` period at `10.0 Hz`.
3. Every beam's device ordering (`sweep_direction = +1` CCW or `-1` CW, `upside_down`, and optional `sim_view_deg` mask) matches `SweptLidarPlugin` identically.

### Exact Per-Beam Timing & Deskewing Contract

Both `SweptLidarPlugin` (`swept`) and `gpu_lidar_swept_composer.py` (`gpu_lidar`) uphold the exact same downstream deskewing contract:

| Field | ROS 2 `sensor_msgs/LaserScan` (`/lidar_X/scan`, `/scan`) | GZS1 `GZ_LIDAR_SCAN` (ports `26560` / `26561`) |
|---|---|---|
| Scan timestamp anchor | `header.stamp` = Gazebo sim time of **beam 0** (`sim_start_ns`) | `header.stamp_mono_ns` = `scan_end_ns` = host `CLOCK_MONOTONIC` of **last beam** |
| Sweep duration | `time_increment = (sim_end_ns - sim_start_ns) * 1e-9 / (N - 1)` (> 0) | `scan_start_ns = scan_end_ns - (sim_end_ns - sim_start_ns)` |
| Per-beam offsets | Linear `t(i) = header.stamp + i * time_increment` | Exact `beam_time_offset_us[i]` (monotonic `0 .. dur_us`) |
| Revolution cadence | `scan_time = 1.0 / scan_rate_hz` | Derived from `time_increment * (2*pi / angle_increment_rad)` |
| Angular ordering | `angle_increment = sweep_direction * abs(dtheta)` | `angle_increment_rad >= 0`, `sweep_direction` in `{+1, -1}` |
| Clock sync with IMU & wheels | Shared Gazebo `/clock` (`use_sim_time:=true`) | Shared container kernel `CLOCK_MONOTONIC` (`steady_clock`) |

Midpoint-aligned sectors guarantee zero systematic phase lag whether a consumer deskews using per-beam `beam_time_offset_us[i]` or linear scalar `time_increment`.

---

## 4. Mounting a 3D Multi-Layer GPU LiDAR

Include `models/common/gpu_lidar.urdf.xacro` and instantiate `gpu_lidar_3d` (16-channel default; 32-channel example below):

```xml
<xacro:include filename="../common/gpu_lidar.urdf.xacro"/>

<!-- 16-channel 3D spinning GPU LiDAR (VLP-16 / OS1-16 class) -->
<xacro:gpu_lidar_3d
    name="lidar_3d"
    parent="base_link"
    xyz="0.0 0.0 0.35"
    topic="/lidar_3d/scan"
    horizontal_samples="1024"
    vertical_samples="16"
    vertical_min_angle="-0.2617993878"
    vertical_max_angle="0.2617993878"
    range_min="0.30"
    range_max="100.0"
    update_rate="10.0"
    range_noise_stddev="0.015"
    range_bias_mean="0.0"/>
```

Gazebo publishes `gz.msgs.LaserScan` on `/lidar_3d/scan` and `gz.msgs.PointCloudPacked` on `/lidar_3d/scan/points` directly on OGRE2 GPU. For rolling-shutter 3D motion distortion, `gpu_lidar_swept_composer.stitch_3d_pointcloud_sectors()` partitions `K` consecutive high-rate 3D GPU sub-sweeps into azimuth sectors with per-point `time_s` timestamps.

---

## 5. Opt-In Bumper Contact Sensor

Enable on any built-in robot model via CLI or launch argument:

```bash
bash scripts/run_gazebo_sim.sh --headless --robot lifter_amr \
  --world calibration_room.sdf --enable-bumper-contact
```

When disabled (default), `bumper_contact.urdf.xacro` emits zero links or collisions, preserving existing chassis collision geometry bit-for-bit. When enabled, a thin front bumper strip publishes `gz.msgs.Contacts` on `/bumper/contacts` via `gz-sim-contact-system`.

---

## 6. Noise, Bias & Drift Parameters (Real-Sensor Grounding)

| Sensor Class | White Noise (`stddev`) | Static / Turn-On Bias | Dynamic Bias / Drift | Artifacts / Notes | Real-Sensor Basis |
|---|---|---|---|---|---|
| **2D LiDAR (TiM571 class)** | `0.003 m` + `0.0004 m/m` | `range_bias_mean` configurable | OU thermal drift `0.0005–0.001 m/sqrt(s)`, `tau = 120 s` (composer / SweptLidar) | Heavy-tail `p=0.005` (`0.012 m`), burst dropout `p=0.001` (`<=4` beams) | SICK TiM571 datasheet & static wall measurements |
| **2D LiDAR (STL-27L class)** | `0.0014 m` + `0.0010 m/m` | `range_bias_mean` configurable | OU thermal drift `0.0005 m/sqrt(s)`, `tau = 120 s` (composer / SweptLidar) | Full 360 deg, 2160 beams @ 10 Hz, CW (`-1`), `0.03–25 m`, `0.18%` dropout; rear arc physically occluded inside `< 0.03 m` blind zone by 3D shroud (`[7.1, 175.8] deg` clear window) | LDROBOT STL-27L datasheet (`SEN0589`) & static wall captures |
| **3D GPU LiDAR (16/32-ch)** | `0.015 m` | `range_bias_mean = 0.0 m` | OU thermal drift via `stitch_3d_pointcloud_sectors()` | Range `0.3–100 m`, `1024 x 16` (or `32`) rings | Velodyne VLP-16 / Ouster OS1-16 datasheet (`±1.5–3 cm`) |
| **Primary IMU (WT901 class)** | Gyro `0.000527 rad/s`, Accel `0.00516 m/s^2` | Gyro turn-on `0.00004 rad/s`, scale `0.9930` / `1.0353` | Bias RW: Gyro `0.0002 rad/s/sqrt(s)`, Accel `0.001 m/s^2/sqrt(s)` | Latency `11–16 ms` + jitter `0.2–1.0 ms` in `ImuNoiseDelayNode` (no double-noise; optional native `enable_gz_imu_noise:=true`) | WitMotion WT901C static & spin captures (`models/IMU_FIDELITY.md`) |
| **Primary IMU (Yost class)** | Gyro `0.0015 rad/s`, Accel `0.010 m/s^2` | Gyro turn-on `0.0002 rad/s` | Bias RW: Gyro `0.00015 rad/s/sqrt(s)`, Accel `0.0005 m/s^2/sqrt(s)` | Latency `11 ms`, jitter `1.0 ms` in `ImuNoiseDelayNode` | Yost 3-Space datasheet (`models/IMU_FIDELITY.md`) |
| **D455 Internal IMU (BMI055)** | Gyro `0.00244 rad/s`, Accel `0.01471 m/s^2` (200 Hz) | Gyro `0.001 rad/s`, Accel `0.01 m/s^2` | Gyro `0.00005 rad/s` (`tau=1000 s`, ~10 deg/h); Accel `0.002 m/s^2` (`tau=300 s`) | Native `gz-sensors` Gauss-Markov `<dynamic_bias_*>` | Bosch BMI055 datasheet (`0.014 deg/s/sqrt(Hz)`, `150 ug/sqrt(Hz)`) |
| **D455 Stereo Depth** | `sigma_z(Z) = (Z^2 / (f * B)) * sigma_d` (`sigma_d = 0.08 px`, `B = 95 mm`), floor `0.5 mm` | Quantized to `1 mm` (`16UC1`) | Stereo disparity model in `D455DepthProcessorNode` | Raw `gz_depth_raw` stays clean so stereo `Z^2` noise is never double-injected | Intel RealSense D455 datasheet (`< 2%` Z-error at `4 m`) |
| **Orbbec Gemini 336 (`G40155-180`) RGB-D + IMU** | Depth `sigma_d = 0.06 px` (`B = 50 mm`, `H 90° × V 65°`, `0.10–20 m`, up to `1280×800 @ 30 fps`); RGB `stddev = 0.005` (`H 86° × V 55°`, up to `1920×1080 @ 30 fps`); IR `stddev = 0.006` | Depth quantized to `1 mm` (`16UC1`); IMU 6-DoF (`50–1000 Hz`, default `200 Hz`, opt-in) | Stereo disparity model in `D455DepthProcessorNode` (`t_color_from_depth_opt_m = [-0.014005, +0.000005, -0.001663]`) + `gz-sensors` IMU `<dynamic_bias_*>` | Swappable TB3 wrist camera (`--wrist-camera orbbec_gemini_336`) and reusable `orbbec_gemini_336.urdf.xacro` using official Apache-2.0 `OrbbecSDK_ROS2` housing mesh | Orbbec Gemini 336 (`G40155-180`) datasheet (`<= 1.5%` spatial precision @ `2 m`) & `orbbec/OrbbecSDK_ROS2` (`v2-main`) |
| **D455 RGB & IR Cameras** | RGB `stddev = 0.005`, IR `stddev = 0.007` (normalized 0..1) | `mean = 0.0` | Global shutter CMOS read noise | `~1.3–1.8 DN` (8-bit) read noise | Intel RealSense D455 OV9782 / AR0234 CMOS sensors |
| **Front RGB / Wide-Angle Cameras** | `stddev = 0.005` (normalized 0..1) | `mean = 0.0` | Calibrated radial/equidistant lens distortion | Preserves calibration accuracy | Measured camera calibration profiles |

---

## 7. Live GPU Verification Summary

Verified inside the offline (`--network=none`) `gazebo_sim` container with NVIDIA GPU (`ogre2`, GeForce RTX 4060 Laptop GPU) in `worlds/basic/calibration_room.sdf`:

| Verification Check | Measured Result |
|---|---|
| **All 7 Robot Xacros (`gpu_lidar` + `bumper_contact`)** | All 7 expand cleanly with zero SDFormat warnings (`gpu_lidar_2d` + `bumper_contact` verified). |
| **2D GPU LiDAR (`lifter_amr`, 2x 811 beams, 12 sub-sweeps/rev @ 180 Hz)** | `14.80 Hz` scan rate, `811` beams, `time_increment = 61.73 us` (`50.0 ms / 810`), `scan_time = 66.67 ms`. |
| **2D GPU LiDAR Range Noise & Drift (stationary wall)** | White range noise `std = 3.65 mm`, OU thermal bias drift `std = 0.33 mm`, stationary wall RMS = `4.49 mm` (median `2.96 mm`). |
| **Live Motion Distortion & Deskewing (`omega_gt = 1.0000 rad/s`, `omega_imu = 0.9936 rad/s`)** | Raw undeskewed wall RMS = **`36.62 mm`** (`p90 = 66.38 mm`); deskewed with live WT901 IMU + linear `time_increment` = **`5.87 mm`** (6.2x reduction); deskewed with live WT901 IMU + exact `beam_time_offset_us` = **`4.23 mm`** (8.7x reduction, matching stationary floor); best-fit `omega = 1.000 rad/s`. |
| **IMU Noise & Drift (concurrent)** | WT901 (`GZS1`): `gz_std = 0.000569 rad/s`, `az_std = 0.00542 m/s^2`, `gz_drift = -0.000029 rad/s`. D455 BMI055 (native `gz-sensors` `<dynamic_bias_*>`): `gz_std = 0.00246 rad/s`, `az_std = 0.01525 m/s^2`. |
| **GPU RTF (`gpu_lidar` x2 + D455 depth + D455 color + IMUs vs `swept` baseline)** | `gpu_lidar`: `steady_rtf = 0.843` vs `swept`: `steady_rtf = 1.000` (both running full D455 depth + color on OGRE2 GPU). |
| **3D Multi-Layer GPU LiDAR (`gpu_lidar_3d`, 16 ch x 1024)** | Live `gz.msgs.PointCloudPacked` on GPU: `16,384` points/frame (`height = 16`, `width = 1024`), `z_span = [-0.617, +1.855] m`, median radial distance `5.015 m`. |
| **Bumper Contact Sensor (`enable_bumper_contact:=true`)** | Stationary `8.9 cm` from wall: `0` false contacts (`pre_hit=False`). Driving into `+X` wall (`x = 4.90 m`): immediate `gz.msgs.Contacts` on `/bumper/contacts` naming `lifter_amr::front_bumper_link::front_bumper_link_collision` vs `room_walls::walls::north_col` at `x = 4.9001 m`, normal `(-1, 0, 0)`. |
