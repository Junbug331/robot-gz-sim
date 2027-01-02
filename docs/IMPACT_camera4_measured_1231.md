# Impact Analysis: Opt-In Smart-Cart `camera_4_lens:=measured_1231`

## 1. Scope & Motivation
- **Goal:** Add an opt-in `--camera-4-lens measured_1231` profile for `trolley_cart` (`camera_4`) matching the 2026-12-31 calibrated fisheye lens and mount rotation at the physical front sensor pod position `(0.413114, -0.049176, 0.165668)` in `base_link`, while keeping `default` and `measured_1230` (with and without `camera_4_tilt_deg`) byte-for-byte identical.
- **Exact optical parameters (`measured_1231`):**
  - Position in `base_link`: `xyz="0.413114 -0.049176 0.165668"` (unchanged; clear of deck, front pod, and push handle).
  - Rotation (`camera_4_link` in `base_link`): `rpy="0.013238 -0.856742 -0.032157"` -> optical axis `R[:,2] = (+0.654564, -0.021056, +0.755713)` (`+49.09 deg` upward elevation, `-1.84 deg` heading; `max|R_link*R_link_opt - b_R_c| = 3.59e-7`).
  - Kannala-Brandt 4-term fisheye intrinsics (1920x1080): `fx=560.677651`, `fy=560.567131`, `cx=1029.399085`, `cy=578.130109`, `k=(-0.04577724, 0.00890084, -0.01367271, 0.00444520)`.
  - Image circle & cutoff: `image_circle_radius_px=760.0` centered at `(1025.0, 579.0)`, `barrel_rim_outer_px=0.0`, `barrel_rim_gain=0.0`, `raw_cutoff_rad=1.66` (covers the 760 px circle `1.5155 rad` plus 26 px feather `1.5661 rad`).
  - Compatible with optional `--camera-4-tilt-deg` rotation about cart `+Y` axis (base elevation `degrees(-p0) = 49.0877 deg`).

## 2. Recursive Call Tree
- **Modified files:**
  - `models/trolley_cart/trolley_cart.urdf.xacro` (adds `_c4_is_m1231` branch in `camera_4` xacro properties only; `default` and `measured_1230` branches emit identical strings).
  - `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/xacro_spawn.py` (allowlist `measured_1231` beside `default` and `measured_1230`).
  - `ros2_ws/src/gazebo_sim_bridge/launch/fleet_sim.launch.py` (allowlist `measured_1231` beside `default` and `measured_1230`).
  - `scripts/lib/args.sh` (allowlist `measured_1231` in `--camera-4-lens` validator and usage text).
  - `adapters/agent_drive/scripts/lib/args.sh` (update `--camera-4-lens` usage text; already forwards value to `run_gazebo_sim.sh`).
  - `scripts/tests/test_camera4_lens_measured_1230.py` (add `measured_1231` CLI/launch/xacro/rotation/6-point projection & `default`/`measured_1230` parity tests).
- **Downstream consumers (in):**
  - `models/common/fisheye_camera.urdf.xacro` -> `plugins/fisheye_camera/FisheyeCameraPlugin.cpp` (unchanged; already builds exact 4-term Kannala-Brandt LUT with independent `fx`, `fy`, `cx`, `cy`, `k1..k4`, shifted image circle, and zero barrel rim).
  - `ros2_ws/src/gazebo_sim_bridge/launch/generic_diff_drive_sim.launch.py` & `ros2_standard_sim.launch.py` (already declare and forward `camera_4_lens`).
  - `scripts/lib/docker_run.sh` & `adapters/agent_drive/scripts/lib/staging.sh` (already forward `CAMERA_4_LENS`).
- **Build / binary impact:**
  - Zero C++ or plugin code changes; xacro, Python launch validators, shell arg parser, and unit test only.
- **Not read / out of scope:**
  - `camera_0` (IR ceiling camera), `lifter_amr`, `tb3_*`, `realism_presets.yaml`, all SDF worlds, and `agent_drive` repository.

## 3. Threads, Locks & Runtime Safety
- **Locks / blocking I/O:** None added or altered. `trolley_cart.urdf.xacro` is expanded once at launch before Gazebo starts; `FisheyeCameraPlugin` builds its pixel LUT once in `Configure()` and remaps frames on its existing worker thread without changing any mutex or sensor timing.
- **Pause, stop, restart, missing/old data, concurrent callers:**
  - Pause/stop/restart: unchanged (static fixed joint `camera_4_joint` + immutable LUT).
  - Missing or default `--camera-4-lens`: expands to `default`, byte-for-byte identical to `aa312d4`.
  - Unknown `--camera-4-lens`: still refused cleanly by `scripts/lib/args.sh`, `xacro_spawn.py`, and `fleet_sim.launch.py`.
  - Concurrent multi-robot fleet runs: each robot reads its own `camera_4_lens` key in `fleet_sim.launch.py`; zero shared mutable state.

## 4. What Could Break & Verification Tests
- **Risk 1:** Accidental change to `default`, `measured_1230`, or `measured_1230 + camera_4_tilt_deg` URDF output.
  - **Proof:** SHA-256 URDF parity test comparing `trolley_cart.urdf.xacro` expansion against `aa312d4` for `default`, `measured_1230`, and `measured_1230 + camera_4_tilt_deg:=36.0`, plus full `test_camera4_lens_measured_1230.py` suite.
- **Risk 2:** Sign or frame mismatch between `camera_4_link` RPY, `camera_4_optical_frame`, `FisheyeCameraPlugin` LUT, and the real calibration file.
  - **Proof:** Both analytic projection test in `test_camera4_lens_measured_1230.py` (`<= 0.1 px`) AND live GPU rendering in Gazebo (`trolley_cart`, `--enable-cameras --camera-4-lens measured_1231`) of 6 physical markers at `(1/2/3 m, 0, 0.5/1.7 m)` verifying measured image centroids land within `<= 2.0 px` of the calibration file's projection with zero body occlusion.
