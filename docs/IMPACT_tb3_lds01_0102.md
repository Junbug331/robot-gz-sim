# Recursive Impact Analysis — Opt-In TB3 LDS-01 Clockwise Sweep Preset (`tb3_lds01_0102`, 2027-01-02)

Follow-up to Lead message `msg_eb72325f7d1a` (04:43) on `robot-gz-sim main @ cde3422`.

## 1. Goal & Measured "Before" Baseline

| Metric | Real TB3 LDS-01 (`20261221T065459Z` & `070127Z`, `481` / `464` scans, `lds01.cpp`) | Simulated `tb3_pi_so101` (`standard`, `cde3422`) | Opt-In `tb3_lds01_0102` Target |
|---|---|---|---|
| Sweep direction & order | Clockwise (`sweep_direction = -1`, `step = -1.0 deg`), `upside_down = false`, `360` beams, `4.982 Hz` (spec `5.0 Hz`), `0.12..3.5 m` | Counter-clockwise (`sweep_direction = +1`, `step = +1.0 deg`), `upside_down = false`, `360` beams, `5.0 Hz`, `0.16..8.0 m` (`lds_02` default) | Clockwise (`sweep_direction = -1`, `step = -1.0 deg`), `upside_down = false`, `360` beams, `5.0 Hz`, `0.12..3.5 m` (`lds_01`) |
| Start / end angle | Starts at `-1.0 deg` (`beam 0`), passes `-179/+180 deg` (`beams 178/179`), ends at `0.0 deg` forward (`beam 359`) | Starts at `-180.0 deg` (`beam 0`), ends at `+179.0 deg` (`beam 359`) — both sit inside the rear SO-ARM101 occlusion (`±160..180 deg`) | Starts at `-1.0 deg` (`beam 0`, `scan_start_device_deg = 1.0`), ends at `0.0 deg` forward (`beam 359`), exact `Lds01::begin()`/`finish()` match |
| Newest kept return age (`r >= 0.12 m`) | `0.12–0.16 ms` at callback (`0.00 ms` before stamp, `@0.0 deg`, `cb_lag = 0.07 ms`) | `12.07 ms` at callback (`@160.0 deg`, `318/360` kept due to rear arm occlusion across `-180..180 deg`) | `0.00 ms` before stamp (`~1.0–1.5 ms` at `type: gazebo` callback, `@0.0 deg`) |
| Oldest kept return age (`r >= 0.12 m`) | `200.03–200.04 ms` at callback (`199.96 ms` before stamp, `@-1.0 deg`) | `190.69 ms` at callback (`@-160.0 deg`) | `199.44 ms` before stamp (`~200.5–201.0 ms` at `type: gazebo` callback, `@-1.0 deg`) |

## 2. Recursive CALL TREE

- **Down (what we edit — ZERO C++ product code edits required):**
  1. `models/common/tb3_lidar_2d.urdf.xacro`:
     - Add optional macro parameters `lidar_sweep_direction:=1` and `lidar_0_turn_seam_deg:=''`.
     - Emit `<sweep_direction>${lidar_sweep_direction}</sweep_direction>` (default `1` -> 0-byte diff).
     - Emit `<scan_start_device_deg>${lidar_0_turn_seam_deg}</scan_start_device_deg>` ONLY when non-empty (default empty -> 0-byte diff).
  2. `models/tb3_pi_so101/tb3_pi_so101.urdf.xacro`, `models/tb3_pi_omx/tb3_pi_omx.urdf.xacro`, `models/tb3_burger_omx/tb3_burger_omx.urdf.xacro`:
     - Declare `<xacro:arg name="lidar_sweep_direction" default="1"/>` and `<xacro:arg name="lidar_0_turn_seam_deg" default=""/>` and forward to `tb3_lidar_2d`.
  3. `ros2_ws/src/gazebo_sim_bridge/config/realism_presets.yaml`:
     - Add opt-in preset `tb3_lds01_0102` extending `tb3_lds01_loss_1225` with `lidar_model: "lds_01"`, `lidar_sweep_direction: "-1"`, `lidar_0_turn_seam_deg: "1.0"` for `tb3_pi_so101`, `tb3_pi_omx`, and `tb3_burger_omx`. All existing presets stay untouched.
  4. `ros2_ws/src/gazebo_sim_bridge/launch/launch_lib/xacro_spawn.py`, `transport_nodes.py`, `sensor_nodes.py`, `fleet_sim.launch.py`:
     - Add `lidar_sweep_direction` to `OPTIONAL_XACRO_ARGS` and `declare_extra_launch_arguments` (validated fail-closed as `1` or `-1`).
     - In `xacro_spawn.py` and `fleet_sim.launch.py`, read `upside_down` and `beams` from robot kinematics (default cuts `24.0/0.0` only for `trolley_cart`, `0.0/0.0` otherwise; default label `default(180.00deg)` for `trolley_cart` and `default` otherwise).
     - In `sensor_nodes.py` (`build_gpu_lidar_actions`), resolve `lidar_model` and `lidar_sweep_direction` through `_lval(...)` so `--lidar-backend gpu_lidar` mirrors `SweptLidarPlugin` under `tb3_lds01_0102`.
  5. `scripts/lib/args.sh`, `scripts/runtime/sim_launcher.py`, `adapters/agent_drive/scripts/lib/args.sh`, `adapters/agent_drive/scripts/run_gazebo_fleet.sh`:
     - Register `tb3_lds01_0102` in CLI `--realism` allowlists (plus `lifter_rig_0102`/`smart_cart_0102` in `sim_launcher.py`).
- **Out (downstream consumers — verified safe):**
  - `SweptLidarPlugin::Configure()` (UNCHANGED): `full_circle_ = true`, `sweep_direction_ = -1`, `scan_start_device_deg_ = 1.0`, `upside_down_ = false` -> sets `angle_min_rad_ = -1.0 deg`, `phys_bearing(i) = -1.0 - i * 1.0 deg` (`i=0 -> -1 deg`, `i=179 -> -180 deg`, `i=359 -> -360 deg ≡ 0 deg` forward).
  - `buildSweptLaserScanMsg()` (UNCHANGED): emits `angle_min = -1.0 deg`, `angle_step = -1.0 deg`, `angle_max = -360.0 deg`.
  - `agent_drive` `GazeboLidarDriver::scanDataFromMessage()` (UNCHANGED): `clockwise_revolution = true` (`signed_step < 0` and `360 * 1 deg == 360 deg`), wraps `angles_rad[i]` via `std::remainder(..., 2*M_PI)` into `(-pi, +pi]` (`-1, -2, ..., -179, +180, +179, ..., +1, 0 deg`), sets `start_angle_rad = -1 deg`, `angular_step_rad = -1 deg`, `angle_min_rad = -179 deg`, `angle_max_rad = +180 deg` — exact match to `Lds01::begin()`/`finish()` in `drivers/lidar_driver/lds/src/lds01.cpp`.
- **In (tests):**
  - `plugins/tests/test_swept_lidar_cache.cpp`: new `Lds01ClockwiseStart1DegEndsAtForwardZero` C++ unit test.
  - `scripts/tests/test_stl27l_turn_seam_0102.py`: new TB3 `tb3_lds01_0102` preset, xacro, parity, and `RollingShutterLidarComposer` unit tests.
- **Build:** `libSweptLidarPlugin.so` untouched; test binary rebuild + Docker image `ghcr.io/junbug331/gazebo_sim:<sha>`.
- **Not read / out of scope:** `agent_drive/*` (read-only), `trolley_cart` / `lifter_amr` / `tb3_pi_tim571_so101` models (untouched).

## 3. Threading, Locks & Runtime Safety
- Pure configuration/xacro wiring; zero changes to any runtime thread, lock, or physics loop.
- Pause, stop, restart, fast-forward clock (`1×`/`2×`), and missing/occluded rear beams behave identically to `cde3422`.

## 4. Edge Cases & Parity
1. **Rear SO-ARM101 / OMX pedestal occlusion (`±160..180 deg`):** Under CW from `-1 deg` to `0 deg`, the rear arm sits in the middle of the turn (`i ≈ 160..199`), leaving both beam `0` (`-1 deg`) and beam `359` (`0 deg`) unoccluded straight ahead.
2. **Invalid `lidar_sweep_direction`:** Launch fails closed on values other than `1` or `-1`.
3. **Untouched baseline parity:** `tb3_pi_so101`, `tb3_pi_omx`, `tb3_burger_omx` under `ideal`, `standard`, `tb3_lds01_loss_1225`, plus `trolley_cart` (`standard`, `smart_cart_0102`, `smart_cart_1231`) and `lifter_amr` (`lifter_rig_1230`, `lifter_rig_1231`, `lifter_rig_0102`) remain **0-byte URDF identical** to `cde3422`.

## 5. Verified Proof Results (Measured Before Land on `jun-laptop`)

- **C++ & ROS 2 tests (inside Docker build):** 43/43 C++ `ctest` targets PASS (including `SweptLidarSharedCache.Lds01ClockwiseStart1DegEndsAtForwardZero`), all `colcon test` + `gzs1_wire.py` golden frame checks PASS.
- **Python + xacro unit tests (inside container):** 27/27 PASS (`test_stl27l_turn_seam_0102`, `test_ff_and_hw_fidelity_0102`, `test_realism_presets`, `test_wave2_realism_1230`, `test_module_boundaries`, `test_clock_mode_adapter_0102`).
- **Zero-bind-mount 0-byte URDF parity vs `ghcr.io/junbug331/gazebo_sim:cde3422`:** 9/9 PASS (`tb3_pi_so101`, `tb3_pi_omx`, `tb3_burger_omx` under `standard` & `tb3_lds01_loss_1225`, plus `trolley_cart/standard`, `trolley_cart/smart_cart_0102`, `lifter_amr/lifter_rig_0102`).
- **Live E2E `agent_drive` `GazeboLidarDriver` callback proof (`basic/corridor_corner.sdf`, `spawn_yaw=pi`, `r >= 0.12 m`, `n=25` scans each, all `SIM_RUN_HEALTH: OK`, `achieved_rtf=1.000`):**

| Robot / Mode | Direction / Step | First -> Last Beam | Bounds | Newest Kept Age (before stamp / at cb p50, p95) | Oldest Kept Age (before stamp / at cb p50, p95) |
|---|---|---|---|---:|---:|
| Real TB3 LDS-01 (`20261221T065459Z`) | CW (`-1.00°`) | `-1.0° -> 0.0°` | `[-179.0°..180.0°]` | `0.00 / 0.16 ms` (`p95 6.78`, `@0.0°`) | `199.96 / 200.03 ms` (`p95 200.37`, `@-1.0°`) |
| Real TB3 LDS-01 (`20261221T070127Z`) | CW (`-1.00°`) | `-1.0° -> 0.0°` | `[-179.0°..180.0°]` | `0.00 / 0.12 ms` (`p95 11.20`, `@0.0°`) | `199.97 / 200.04 ms` (`p95 200.45`, `@-1.0°`) |
| Sim `tb3_pi_so101` `standard` (default untouched) | CCW (`+1.00°`) | `-180.0° -> 179.0°` | `[-180.0°..179.0°]` | `10.63 / 12.05 ms` (`p95 12.39`, `@160.0°`) | `189.56 / 190.52 ms` (`p95 191.50`, `@-160.0°`) |
| Sim `tb3_pi_so101` `tb3_lds01_0102` (opt-in) | CW (`-1.00°`) | `-1.0° -> 0.0°` | `[-179.0°..180.0°]` | `0.00 / 1.43 ms` (`p95 2.08`, `@0.0°`) | `200.56 / 201.94 ms` (`p95 202.60`, `@-1.0°`) |
| Sim `tb3_pi_omx` `tb3_lds01_0102` (opt-in) | CW (`-1.00°`) | `-1.0° -> 0.0°` | `[-179.0°..180.0°]` | `0.00 / 1.39 ms` (`p95 2.03`, `@0.0°`) | `200.50 / 201.89 ms` (`p95 202.63`, `@-1.0°`) |
| Sim `tb3_burger_omx` `tb3_lds01_0102` (opt-in) | CW (`-1.00°`) | `-1.0° -> 0.0°` | `[-179.0°..180.0°]` | `0.00 / 1.31 ms` (`p95 1.63`, `@0.0°`) | `200.78 / 201.96 ms` (`p95 202.59`, `@-1.0°`) |

