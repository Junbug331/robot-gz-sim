# Model Spec — `tb3_pi_tim571_so101`

Standalone TurtleBot3 Waffle Pi mobile manipulator with an upright front SICK TiM571 2D LiDAR, a rear light-grey 3D-printed arm pedestal, a matte-black SO-ARM101 5-DOF follower arm with 1-DOF revolute jaw gripper, a matte-black Orbbec Gemini 336 wrist RGB-D camera on a side-arm gripper bracket (`gemini336_side_arm`), and the stock OpenCR 1.0 ICM-20648 IMU.

`tb3_pi_so101` (low mount, LDS-02, optional riser) remains untouched beside this model.

## Base & Drive
- **Base:** ROBOTIS Waffle Pi (`1.80 kg` base assembly mass, `0.288 m` track, `0.033 m` wheel radius, 2× XM430-W210-T, `4096` ticks/rev, `7.6814 rad/s` max matching `0.2535 m/s` at `gear_ratio = 1.0257`, `11.85 V` nominal bus, `wheel_kp=0.20`, `wheel_ki=3.7`, top Waffle Plate at `z = 0.101 m`, two rear ball casters at `(-0.177, ±0.064, 0.005) m`).
- **IMU:** OpenCR 1.0 onboard ICM-20648 (`45.5 Hz` measured delivery rate, `stamp_latency_s = 0.010 s`, mounted at `(0.0, 0.0, 0.078) m`).
- **Vendor CAD Assets (all Apache-2.0):**
  - TurtleBot3 Waffle Pi chassis & tires: `ROBOTIS-GIT/turtlebot3` (`waffle_pi_base.stl`, `left_tire.stl`, `right_tire.stl`)
  - SICK TiM571 LiDAR: `SICKAG/sick_scan_xd` (`sick_tim_5xx.stl`)
  - SO-ARM101 arm, Feetech STS3215 servos, gripper & Waveshare board: `TheRobotStudio/SO-ARM100` (13 CAD STLs)
  - Orbbec Gemini 336 RGB-D camera: `orbbec/OrbbecSDK_ROS2` (`gemini_336_housing.stl`)
  - Custom 3D-printed rear pedestal and `gemini336_side_arm` gripper bracket: parametric primitives (swap-ready if custom STLs are supplied).

## Sensors & Arm (Overridable Hardware Parameters)

Every dimension below is grounded in physical measurements / hand-eye calibration and remains exposed as a top-level `<xacro:arg>` forwarded through launch arguments:

| Parameter | Default | Meaning |
|---|---|---|
| `pedestal_height_m` | `0.085` m | Light-grey 3D-printed pedestal height above the `0.101 m` Waffle Plate deck. Scales both `arm_pedestal_link` and default `arm_mount_xyz.z = 0.101 + pedestal_height_m`. |
| `arm_mount_xyz` | `-0.144 0.0 0.186` m | `arm_base_link` origin in `base_link` (empty = auto from `pedestal_height_m`). Places `shoulder_pan` (Joint 1) at `(-0.1052, 0.0, 0.2484)` m from the wheel axle; Waveshare board faces rear (`-X`). |
| `lidar_mount_xyz` | `0.040 0.0 0.1635` m | SICK TiM571 optical scan center in `base_link` (front edge of top plate, M12 plugs rearward over wheel axle, scan plane `62.5 mm` above `0.101 m` deck). |
| `lidar_mount_yaw_rad` | `-1.57079632679` rad (`-90°`) | Rotates SICK TiM571 native `[-45°, +225°]` scan (centered on `+Y_lidar`, front SICK badge) so the `270°` scan covers `[-135°, +135°]` centered on `+X_base`, putting the rear pedestal (`|bearing| >= 151°`) strictly inside the `90°` rear blind zone. |
| `wrist_camera_model` | `orbbec_gemini_336` | Swappable wrist RGB-D sensor (`orbbec_gemini_336` default, or `realsense_d435`). |
| `wrist_camera_mount` | `gemini336_side_arm` | Matte-black 3D-printed side-offset bracket bolted to `+Y_gripper` side of `gripper_link` (distinct from `gemini336_riser`; `0.146 kg` combined camera + bracket + cable mass). |
| `wrist_color_hfov_deg` | `auto` | Aspect-preserving 55.0° vertical-FOV sensor crop (`69.53°` HFOV -> `fx = 460.9 px` at 4:3 `640x480`; `86.0°` at 16:9 `1920x1080` / `1280x720`). |
| `wrist_cam_offset_xyz` | `-0.0270 0.1069 -0.0081` m | `wrist_d435_link` (`left_ir`) origin in `gripper_link` (places Gemini 336 housing center at `(-0.002, +0.114, 0.000)` m and color optical center at `(-0.013, +0.106, -0.009)` m; USB-C plug exits the `-X_gripper` / `+Y_camera` end). |
| `wrist_cam_rpy` | `-3.14159265359 0.8517206748 -1.57079632679` rad | Camera orientation in `gripper_link`: looks inward toward the gripper fingertips at `41.2°` from `-Z_gripper` (optical axis hits `y_gripper = 0` at `z_gripper = -130.3 mm` just past the `-98.1 mm` tips, placing both jaws in lower-center of 640×480), 90 mm stereo baseline along `X_gripper` (`+Y_cam = -X_gripper`). |
| `camera_cable` | `none` | Opt-in 5 mm black wrist-camera USB-C cable (`none` default, `loose` no-contact hanging catenary visible to TiM571 and camera, `loose_contact` passive physical hanging chain that can push a 30 g bottle, or `clipped` routed along the arm links and rear pedestal to the rear-left SBC port). |
| `gripper_joint_closed_rad` | `-0.174533` rad | Revolute moving-jaw closed stop. |
| `gripper_joint_open_rad` | `1.74533` rad | Revolute moving-jaw open stop. |
| `gripper_finger_length_m` | `0.0981274` m | Distance along `-Z_gripper` to `gripper_frame_link` tip frame. |
| `arm_init_pose` | `photo_upright` | Default compact Z-folded upright pose matching prototype photos (`0 -86 86 -82 0`, closed jaws `-0.10 rad`); also supports `fold` (`0 -85 0 70 0`), `ready` (`0 -85 30 70 0`), `carry_loaded` (`0 -90 0 70 0`), `stowed`, `reach`, `gemini_ready`. |
| `arm_joint_1_zero_offset_deg`, `arm_joint_zero_offset_deg` | `0.0` / `""` | Opt-in wire zero-offset (`q_wire = q_phys + offset`, `q_phys = q_wire - offset`; physical pedestal stays square and physical limits/self-collision guard stay in physical joint space). Passing `arm_joint_1_zero_offset_deg:=24.2` shifts `shoulder_pan` so `q_wire=0` stands rotated `+24.2°` CCW about `+Z_base` (`q_phys=-24.2°`) while `ARM_STATE` reports `0.0°`. |
| `color_distortion_k1..p2`, `ir_distortion_k1..p2` | `0.0` (`ideal`); measured Gemini 336 values under `standard`/`high` | Brown-Conrady lens distortion coefficients for the Gemini 336 color and IR streams (`standard`/`high` apply factory unit calibration `k1=0.00871729, k2=-0.04967361, k3=0.03339719, p1=0.00049548, p2=0.00053866, center="0.504331 0.501393"`). |

## Known Remaining Hardware Differences (Not Modeled in `standard`)
- Physical STS3215 servos exhibit `~0.8..2.7 deg` gravity sag under load (`joint_sag_deg` ~ `[0, 2.4, 0.8, 2.7, -0.5] deg`) and physical base-joint stop at `±94 deg` (URDF limits remain `±110 deg` per vendor model; `standard` uses PID `torque_ki > 0` for repeatable pick benchmarks).
- Physical OpenCR board carries small mounting tilt (`~1.2 deg`) and bunched USB arrival jitter (`15..44 ms`).

## SICK TiM571 Contract
- Upright, `270°` FOV (`fov_min_deg = -45.0`, `fov_max_deg = +225.0`), `811` beams (`0.3333°`), `15.0 Hz`, `0.05..25.0 m`, `sweep_direction = +1`, `range_noise_std_m = 0.003 m`, `range_noise_per_m = 0.0004`.
- Supports both `lidar_backend:=swept` (full `lifter_amr` TiM571 edge-spot, phasor-edge, and short-echo realism parameters + own-arm occlusion) and `lidar_backend:=gpu_lidar`.

## Quick Launch
```bash
./sim.sh --sim-only --gui --robot tb3_pi_tim571_so101 --world calib \
  --enable-arm --enable-gripper --enable-depth --enable-cameras --realism standard
```
