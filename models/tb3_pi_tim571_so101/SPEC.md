# Model Spec — `tb3_pi_tim571_so101`

Standalone TurtleBot3 Waffle Pi mobile manipulator with an upright front SICK TiM571 2D LiDAR, a rear light-grey 3D-printed arm pedestal, a matte-black SO-ARM101 5-DOF follower arm with 1-DOF revolute jaw gripper, a matte-black Orbbec Gemini 336 wrist RGB-D camera on a side-arm gripper bracket (`gemini336_side_arm`), and the stock OpenCR 1.0 ICM-20648 IMU.

`tb3_pi_so101` (low mount, LDS-02, optional riser) remains untouched beside this model.

## Base & Drive
- **Base:** ROBOTIS Waffle Pi (`0.288 m` track, `0.033 m` wheel radius, 2× XM430-W210-T, `4096` ticks/rev, `7.88 rad/s` max, `wheel_kp=0.20`, `wheel_ki=3.7`, top Waffle Plate at `z = 0.101 m`, two rear ball casters at `(-0.177, ±0.064, 0.005) m`).
- **IMU:** OpenCR 1.0 onboard ICM-20648 (`48.3 Hz`, `stamp_latency_s = 0.010 s`, mounted at `(0.0, 0.0, 0.078) m`).
- **Vendor CAD Assets (all Apache-2.0):**
  - TurtleBot3 Waffle Pi chassis & tires: `ROBOTIS-GIT/turtlebot3` (`waffle_pi_base.stl`, `left_tire.stl`, `right_tire.stl`)
  - SICK TiM571 LiDAR: `SICKAG/sick_scan_xd` (`sick_tim_5xx.stl`)
  - SO-ARM101 arm, Feetech STS3215 servos, gripper & Waveshare board: `TheRobotStudio/SO-ARM100` (13 CAD STLs)
  - Orbbec Gemini 336 RGB-D camera: `orbbec/OrbbecSDK_ROS2` (`gemini_336_housing.stl`)
  - Custom 3D-printed rear pedestal and `gemini336_side_arm` gripper bracket: parametric primitives (swap-ready if custom STLs are supplied).

## Sensors & Arm (Overridable NOMINAL Parameters)

Every dimension not yet caliper-measured on the physical prototype is marked **NOMINAL** and exposed as a top-level `<xacro:arg>` forwarded through launch arguments:

| Parameter | Default (NOMINAL) | Meaning |
|---|---|---|
| `pedestal_height_m` | `0.080` m | Light-grey 3D-printed pedestal height above the `0.101 m` Waffle Plate deck. Scales both `arm_pedestal_link` and default `arm_mount_xyz.z = 0.101 + pedestal_height_m`. |
| `arm_mount_xyz` | `-0.135 0.0 0.181` m | `arm_base_link` origin in `base_link` (empty = auto from `pedestal_height_m`). Places `shoulder_pan` (Joint 1) at `(-0.0962, 0.0, 0.2434)` m from the wheel axle; Waveshare board faces rear (`-X`). |
| `lidar_mount_xyz` | `0.042 0.0 0.166` m | SICK TiM571 optical scan center in `base_link` (front edge of top plate, M12 plugs rearward over wheel axle, scan plane `62.4 mm` + bracket above `0.101 m` deck). |
| `lidar_mount_yaw_rad` | `-1.57079632679` rad (`-90°`) | Rotates SICK TiM571 native `[-45°, +225°]` scan (centered on `+Y_lidar`, front SICK badge) so the `270°` scan covers `[-135°, +135°]` centered on `+X_base`, putting the rear pedestal (`|bearing| >= 149°`) strictly inside the `90°` rear blind zone. |
| `wrist_camera_model` | `orbbec_gemini_336` | Swappable wrist RGB-D sensor (`orbbec_gemini_336` default, or `realsense_d435`). |
| `wrist_camera_mount` | `gemini336_side_arm` | Matte-black 3D-printed side-offset bracket bolted to `+Y_gripper` side of `gripper_link` (distinct from `gemini336_riser`). |
| `wrist_cam_offset_xyz` | `-0.0310 0.0966 -0.0174` m | `wrist_d435_link` (`left_ir`) origin in `gripper_link` (places Gemini 336 housing center at `(-0.006, +0.106, -0.012)` m atop the bottom-mounted L-cradle at the end of the ~27° side-arm stalk). |
| `wrist_cam_rpy` | `-3.14159265359 0.52359877560 -1.57079632679` rad | Camera orientation in `gripper_link`: looks inward toward the gripper jaws at `60°` from `-Z_gripper` (optical axis hits `y_gripper = 0` at `z_gripper = -73.2 mm`, middle of the jaws, so when reaching at `wrist_roll = -90°` the camera looks down `60°` at the gripper and grasp zone), 90 mm stereo baseline along `X_gripper` (`+Y_cam = -X_gripper`). |
| `gripper_joint_closed_rad` | `-0.174533` rad | Revolute moving-jaw closed stop. |
| `gripper_joint_open_rad` | `1.74533` rad | Revolute moving-jaw open stop. |
| `gripper_finger_length_m` | `0.0981274` m | Distance along `-Z_gripper` to `gripper_frame_link` tip frame. |
| `arm_init_pose` | `photo_upright` | Default compact Z-folded upright pose matching prototype photos (`0 -86 86 -82 0`, closed jaws `-0.10 rad`); also supports `ready`, `stowed`, `reach`, `gemini_ready`. |
| `color_distortion_k1..p2`, `ir_distortion_k1..p2` | `0.0` | Opt-in Gazebo Brown-Conrady lens distortion coefficients for the Gemini 336 color and IR streams (defaults to `0.0` until read from the physical unit's EEPROM via `gemini336_device_check`). |

## SICK TiM571 Contract
- Upright, `270°` FOV (`fov_min_deg = -45.0`, `fov_max_deg = +225.0`), `811` beams (`0.3333°`), `15.0 Hz`, `0.05..25.0 m`, `sweep_direction = +1`, `range_noise_std_m = 0.003 m`, `range_noise_per_m = 0.0004`.
- Supports both `lidar_backend:=swept` (full `lifter_amr` TiM571 edge-spot, phasor-edge, and short-echo realism parameters + own-arm occlusion) and `lidar_backend:=gpu_lidar`.

## Quick Launch
```bash
./sim.sh --sim-only --gui --robot tb3_pi_tim571_so101 --world calib \
  --enable-arm --enable-gripper --enable-depth --enable-cameras --realism standard
```
