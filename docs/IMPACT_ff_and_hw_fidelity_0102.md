# Task Card & Recursive Impact Analysis: Fast-Forward Clock Everywhere + All-Recordings Hardware Fidelity (`2027-01-02`)

**Branch / Base:** `feat/ff-and-hw-fidelity-0102` branched from `robot-gz-sim main @ 683151d` (published `ghcr.io/junbug331/gazebo_sim:683151d`).
**User Directive (2027-01-02 00:47 KST):**
> "Make sure planner and slam algorithm can be reliably tested in our robot-gz-sim with close resemblence to the hardware and real setup. Use all recording data and hardware logs to better improve our sensor simulation. Make sure fast-foward time clock works for all simulation functionalities."

---

## 1. Measured BEFORE Numbers & Quantitative PASS Gates

| Workstream / Item | Measured BEFORE (`683151d`) | Target / PASS Gate |
|---|---|---|
| **FF-1: `CameraRelay` sim-clock wait (`cart-camera` 2×)** | `SensorRelay.cpp:365` forces `current_sim_rate_=1.0` under `use_sim_time_clock_`; `CameraRelay.cpp:166` sleeps on wall clock `(target - elapsed)/1.0`; `CameraRelay.cpp:222` checked `run_health_.onCameraFrame` against `frame_sim_ns` after intentional realism latency sleep (causing false `VOID` under `smart_cart_1230/1231`). | Wait directly on `sim_clock_step_cv_` until `latest_sim_ns_ >= frame_sim_ns + target_delay_ns`; pass `expected_ready_sim_ns = frame_sim_ns + max(0, target_delay_ns)` to `run_health_.onCameraFrame` so intentional realism latency is separated from pipeline overload (byte-identical when `target_delay_ns == 0`). Add opt-in `camera_4_fps` (default `""` -> `camera_fps`; `20` in `smart_cart_0102` matching `camera1_rate_max_hz=19.0`). `BaselineJpegEncoder` reuses thread-local `jpeg_compress_struct` (bit-identical JPEG bytes). |
| **FF-2: `fleet_sim.launch.py` fast-forward + realism** | 6 broken paths: (1) missing `GAZEBO_SIM_USE_SIM_TIME_CLOCK=1` & `GAZEBO_SIM_LOCKSTEP=1` env (wheel/arm/gripper plugins reject sim-stamped cmds), (2) `imu_params` missing `use_sim_time_clock`, (3) `gpu_lidar_swept_composer.py` missing `--use-sim-time-clock`, (4) `build_ros2_adapter_params` missing `use_sim_time_clock`, (5) `link_params` missing `lidar_nominal_period_s` & `step_dt_ns`, (6) `realism` arg declared but never applied. | All 6 wired cleanly; default (`clock_mode:=wall`, `realism:=""`) stays 100% bit-identical. Live 2-robot Smart-Cart fleet at 2× passes `SIM_RUN_HEALTH: OK`, 0 dropped wheel cmds, live D2D + IMU + LiDAR. |
| **FF-3: `DepthRelay` analytic & rendered depth under fast-forward** | `DepthRelay::onGzDepthImage` compares wall `capture_steady_ns > steadyNowNs()` even under `use_sim_time_clock_` and never calls `run_health_.onDepthFrame(...)`. `camera` (D455/Gemini depth) gate in `modes.json` is `"open"`. | Skip wall-clock `stamp > now` rejection in `use_sim_time_clock_` mode, record `run_health_.onDepthFrame(...)`, and prove live 1× vs 2× D455 (`lifter_amr`) & Gemini 336 (`tb3_pi_tim571_so101`) rendered GPU depth pass `SIM_RUN_HEALTH: OK` with bounded age. |
| **FF-4: Runtime helper scripts sim-clock support** | `d2d_link_impair.py`, `sensor_switch.py`, `drive_fault_switch.py`, `record_contacts.py` use `time.monotonic()`/`time.sleep()` only. `run_gazebo_fleet.sh` never switches `d2d_mesh_sim.py` to sim-clock when `--clock-mode != wall`. | Shared stdlib `scripts/runtime/sim_clock_client.py` + opt-in `--sim-clock-endpoint` (and `--sim-time-duration` on `record_contacts.py`); default wall-clock behavior unchanged. Unit-tested at 2×/5× synthetic sim clock. |
| **FF-5: `run_gazebo_robot.sh` CLI parity** | Client adapter `lib/args.sh:246` rejects newer presets (`lifter_rig_1229/1230/1231`, `smart_cart_1230/1231`, `smart_cart_nov_15hz`, `lifter_rig_0102`, `smart_cart_0102`) and lacks first-class `--clock-mode`, `--sim-speed`, `--max-proven-speed`, `--wait-for-unpause`. | Dynamically validate `--realism` against `realism_presets.yaml` (matching `run_gazebo_sim.sh`) and accept/forward all 4 clock flags cleanly. |
| **H1: Lifter empty & loaded braking (`lifter_rig_0102`, opt-in)** | Audit across 23 real lifter recordings (51 turn stops, 33 straight stops): real empty turn **`0.760 rad/s²`** (FIT, n=20), loaded turn **`0.470 rad/s²`** (HOLDOUT, n=14), empty straight **`0.522 m/s²`** (FIT, n=30), loaded straight **`0.333 m/s²`** (HOLDOUT, n=1), zero wheel slip. Current `lifter_amr.urdf.xacro` hardcodes `decel_limit_rad_s2=10.0` (`1.62 rad/s²` turn) and omits `max_brake_torque_nm` (`35 N·m` ceiling) -> turns brake 2× too fast empty and 3.5× too fast loaded. | Wire opt-in xacro args `max_brake_torque_nm` (default `0.0` -> unchanged) and `decel_limit_rad_s2` (default `10.0` -> unchanged) on `lifter_amr.urdf.xacro`, and add opt-in preset **`lifter_rig_0102`** (extending `lifter_rig_1231`) with a single physical VESC brake torque ceiling (`max_brake_torque_nm` calibrated in Gazebo so Newton's 2nd law alone produces `~0.51 m/s²` empty straight, `~0.33 m/s²` loaded straight, `~0.76 rad/s²` empty turn, and `~0.47 rad/s²` loaded turn — zero load hacks!). |
| **H2: Smart-Cart glossy-floor sudden-stop slide (`smart_cart_0102`, opt-in)** | Real cart across 15 recordings (`wheels_short_1230/FINDING.md`): sudden `0` order stops wheels in **`0.06–0.16 s`** (`4.0–8.2 m/s²`), body slides at **`2.0–2.3 m/s²`** for **`16–19 cm`** from `1.0 m/s` (`7–12 cm` from `0.7–0.9 m/s`). Current `smart_cart_1231` (`drive_wheel_mu1=0.42`) brakes body at **`2.4–2.9 m/s²`** (median `2.5`) and stops wheels in `0.14–0.52 s`. | Add opt-in preset **`smart_cart_0102`** (extending `smart_cart_1231`) with calibrated glossy-floor `drive_wheel_mu1` (and `max_brake_torque_nm` if needed) verified in live Gazebo sudden stops to yield body decel **`2.0–2.3 m/s²`**, slide **`15–20 cm`** from `1.0 m/s`, wheel stop **`<= 0.16 s`**, while holding `1.5 m/s²` follow accel/brake without slip. |
| **H3: TB3 SO-ARM101 (`tb3_pi_tim571_so101`) joint-1 limit frame & zero-flicker rest encoder** | Manipulator 12-31 findings (190 real captures): (a) with `arm_joint_1_zero_offset_deg:=24.2`, soft & DART limits stayed about physical 0 (`-85.8..+134.2°` reported), latching FAULT on real calibration pose `-89.8°`; (b) `pos_noise_std_rad=0.0008` flickered 2–4 encoder steps (`0.18–0.35°`) at rest vs real `< 0.05°` (0 steps), failing auto-calibration rest checks; (c) joint limits duplicated in `common/so_arm101.urdf.xacro` and `tb3_pi_tim571_so101.urdf.xacro`. | (a) Add opt-in `<joint_limits_in_reported_frame>` (default `false`, preserving existing `test_arm_self_collision.cpp`) in `Gzs1ArmPlugin.cpp` + shift DART revolute `<limit>` in `so_arm101.urdf.xacro` + expose `arm_mount_rpy` (default `"0 0 0"`) + enable reported-frame limits on `tb3_pi_tim571_so101` when zero offset is set; (b) add `stationary_vel_eps_rad_s` (default `0.0`) to `ArmJointSensorConfig` (zero-flicker quantized hold when `|v| <= eps` and `|q - last| < 0.5*step`, set `0.005 rad/s` in `calibrated`); (c) unify `min_deg`/`max_deg` single source of truth via xacro properties. |
| **Parity Guard** | Existing presets (`ideal`, `standard`, `high`, `lifter_rig_1224/1229/1230/1231`, `smart_cart_1230/1231/nov_15hz`, `tb3_lds01_loss_1225`, `cart_wall_texture_1228`, `trolley_cart_corridor_1228`) | **100% byte-for-byte identical** override dicts, URDF expansion (when new args omitted), and recorded scan series parity. |

---

## 2. Recursive CALL TREE (Down, Out, In, Build, Not Read)

### 2.1 `CameraRelay.cpp` + `GazeboSimLinkBridge.h/.cpp` + `SensorRelay.cpp` + `BaselineJpegEncoder.h`
- **Down (callees):** `BaselineJpegEncoder::encodeInto` -> `encodeIntoLibjpeg` -> thread-local `LibjpegSession` (`jpeg_start_compress`, `jpeg_write_scanlines`, `jpeg_finish_compress`); `CameraDeliveryPolicy::shouldAcceptFrame` & `sampleTotalLatencyNs`; `SimRunHealthTracker::onCameraFrame`; `encodeCameraFrameInto`; `zmq_send(..., ZMQ_DONTWAIT)`; `sim_clock_step_cv_.wait_for(...)`.
- **Out (side effects / shared state):**
  - `CameraMailbox::frame_gen` (`std::atomic<uint64_t>`): incremented in `onGzCameraImage` under `box.mtx`, followed by `box.cv.notify_one()` AND (only when `use_sim_time_clock_`) `sim_clock_step_cv_.notify_all()` OUTSIDE `box.mtx`.
  - `onGzWorldStats`: stores `world_paused_` and notifies `sim_clock_step_cv_.notify_all()` when paused toggles true so any sleeping camera wait wakes immediately.
  - `~GazeboSimLinkBridge()`: sets `shutting_down_`, `camera_encode_stop_`, notifies `sim_clock_step_cv_.notify_all()` and `camera_mailboxes_[i].cv.notify_all()` before joining `camera_encode_threads_[i]`.
- **In (callers):** `gz-transport` thread -> `onGzCameraImage`, `onGzClock`, `onGzWorldStats`; worker threads `camera_encode_threads_[0..1]` -> `runCameraEncodeLoop`; downstream camera receiver reads GZS1 camera frames on TCP `26586/26587`.
- **Build:** colcon target `gazebo_sim_bridge` (executables `gazebo_sim_link_bridge_node`, unit tests `test_gzs1_camera_codec`, `test_transport_and_timing`, `test_gzs1_golden_parity`).
- **Not read:** downstream camera receiver internals (wire protocol `GZS1` unchanged).

### 2.2 `DepthRelay.cpp`
- **Down:** `captureStamp`, `parseAnalyticPinhole`, `SimRunHealthTracker::onDepthFrame`, `encodeDepthFrame16UC1MmPinholeExtInto`, `zmq_send`.
- **Out:** `run_health_` (locked briefly via `health_mtx_`, same pattern as rendered depth line 354), `depth0_pub_`/`depth1_pub_` (under `depth{0,1}_pub_mtx_`).
- **In:** `gz-transport` thread -> `onGzDepthImage` (analytic depth) and ROS 2 executor depth callback groups (rendered depth).
- **Build:** colcon target `gazebo_sim_bridge`.

### 2.3 `fleet_sim.launch.py` + `launch_lib/xacro_spawn.py` + `launch_lib/sensor_nodes.py`
- **Down:** `_resolve_realism_spec` (from `launch_lib/sensor_nodes.py`), `xacro_declares_arg` (from `launch_lib/model_loader.py`), `build_ros2_adapter_params` (from `launch_lib/transport_nodes.py`), `SetEnvironmentVariable`.
- **Out:** Sets `GAZEBO_SIM_USE_SIM_TIME_CLOCK=1` (when `use_sim_time_clock`) and `GAZEBO_SIM_LOCKSTEP=1` (when `clock_mode == "lockstep"`) for child processes (`gz sim`, plugins); passes `use_sim_time_clock`, `lidar_nominal_period_s`, `step_dt_ns`, and realism overrides to per-robot xacro, `imu_params`, `gpu_lidar_swept_composer.py`, `link_params`, and `ros2_adapter`.
- **In:** `scripts/run_gazebo_sim.sh --fleet`, client adapter `run_gazebo_fleet.sh`, `scripts/tests/test_fleet_suite.py`, `test_clock_mode_cli.py`, `test_launch_sensor_params.py`.
- **Build:** installed share files via colcon `gazebo_sim_bridge` (and read directly via `--local-assets`).

### 2.4 `Gzs1ArmPlugin.cpp` + `ArmKinematicsAndEncoderModel.h` + `common/so_arm101.urdf.xacro` + `tb3_pi_tim571_so101.urdf.xacro`
- **Down:** `ArmJointSensorModel::configure` / `measure` / `reset`; `ArmController::configure` / `applyCommand` / `step`; `parseStrictDegList`.
- **Out:** Soft limits `cfg_.min_rad`/`cfg_.max_rad` shifted by `-joint_zero_offset_rad_` ONLY when `<joint_limits_in_reported_frame>true</joint_limits_in_reported_frame>` is present; URDF `<limit>` on `shoulder_pan` shifted by `-_so_zero_off_deg[0]` ONLY when `arm_limits_in_reported_frame` is true and offset != 0; encoder stationary hold active ONLY when `stationary_vel_eps_rad_s > 0.0`.
- **In:** Gazebo `PreUpdate`/`PostUpdate`/`Reset`; `tb3_pi_so101.urdf.xacro` & `tb3_pi_tim571_so101.urdf.xacro`; `plugins/tests/test_arm_self_collision.cpp`, `scripts/tests/test_tb3_pi_tim571_so101.py`, `test_tb3_manipulators_xacro_and_fk.py`.
- **Build:** CMake `plugins` (`libGzs1ArmPlugin.so`, `test_arm_self_collision`) + `policy` tests.

### 2.5 `models/lifter_amr/lifter_amr.urdf.xacro` + `models/trolley_cart/trolley_cart.urdf.xacro` + `realism_presets.yaml` + `launch_lib/{xacro_spawn,transport_nodes}.py`
- **Down:** `DiffDriveFidelityPlugin` -> `loadDiffDriveFidelityConfig` -> `WheelSpeedTorqueController` (ALREADY implements `max_brake_torque_nm` and `decel_limit_rad_s2` — zero plugin C++ changes needed for H1/H2!).
- **Out:** New opt-in xacro args `max_brake_torque_nm` (default `0.0`) & `decel_limit_rad_s2` (default `10.0`) on `lifter_amr.urdf.xacro`; forwarded in `transport_nodes.py` + `xacro_spawn.py`; two new opt-in presets `lifter_rig_0102` and `smart_cart_0102` in `realism_presets.yaml`.
- **In:** `scripts/lib/realism_presets.py`, `launch_lib/sensor_nodes.py`, `scripts/lib/args.sh`, client adapter `lib/{args.sh,staging.sh}` & `run_gazebo_fleet.sh`, all realism contract tests.
- **Build:** Docker image copies `models/`, `config/`, `ros2_ws/`, `scripts/`, `adapters/`.

### 2.6 `scripts/runtime/{sim_clock_client.py, d2d_link_impair.py, sensor_switch.py, drive_fault_switch.py, record_contacts.py}` + client adapter `lib/{args.sh,staging.sh}` & `run_gazebo_fleet.sh`
- **Down:** `gzs1_edge_relay.parse_sim_clock_payload` (existing stdlib parser), ZMTP SUB loopback socket (`127.0.0.1:<port>`).
- **In:** CLI helpers, `sim.sh`, `scripts/tests/test_{sensor_switch,drive_fault_switch,contacts_and_spawn_guard,d2d_mesh_sim,clock_mode_cli,fleet_suite}.py`.
- **Not read:** External user scripts outside `robot-gz-sim`.

---

## 3. Threading & Lock Ordering Audit (Zero Deadlocks, Zero Slow Work Under Locks)

| Lock | Threads Acquiring It | Operations Inside Lock | Nested Locks? | Blocking / Slow I/O Under Lock? |
|---|---|---|---|---|
| `CameraMailbox::mtx` | `gz-transport` (`onGzCameraImage`), `camera_encode_threads_[i]` (`runCameraEncodeLoop`), destructor | Swap mailbox index, update `has_frame`/`recv_mono_ns`, increment atomic `frame_gen` (`O(1)`, `< 1 us`) | **NONE** (`sim_clock_step_cv_.notify_all()` called AFTER releasing `box.mtx`) | **NONE** (raw RGB copy happens outside `box.mtx`, JPEG encode + ZMQ send happen outside `box.mtx`) |
| `sim_clock_step_mtx_` | `gz-transport` (`onGzClock`), `clock_sync_thread_` (`handleSimStepRequest`), `camera_encode_threads_[i]` (`runCameraEncodeLoop` wait) | Store `latest_sim_ns_`, predicate check on `latest_sim_ns_` / atomic `frame_gen` / atomic flags (`O(1)`, `< 1 us`) | **NONE** (never acquires `box.mtx`, `health_mtx_`, or any `*_pub_mtx_`) | **NONE** (`cv.wait_for` releases mutex while waiting; 50 ms bounded wake prevents hang if `/clock` stops) |
| `health_mtx_` | `onGzClock`, `onGzSweptLidar`, `runCameraEncodeLoop`, `DepthRelay` callbacks, destructor | Update scalar counters in `SimRunHealthTracker` (`O(1)`) | **NONE** | **NONE** |
| `BaselineJpegEncoder` `thread_local LibjpegSession` | `camera_encode_threads_[0..1]` (one independent instance per thread) | libjpeg-turbo compress into caller-owned `std::vector<uint8_t>` | **NONE** (no shared state across threads) | **NONE** (no lock held at all) |

---

## 4. Edge-Case Table (Checked Before Implementation)

| Edge Case | Behavior & Proof |
|---|---|
| **Pause (`world_paused_ == true` / `wait_for_unpause`)** | `onGzWorldStats` sets `world_paused_=true` and notifies `sim_clock_step_cv_`; `runCameraEncodeLoop` wakes immediately without sleeping. `Gzs1ArmPlugin` and `DiffDriveFidelityPlugin` ignore/clear commands when paused (unless lockstep). `SimClockMonitor.sleep_s` does not advance while `paused=True` (bounded wall safety timeout prevents infinite hang on crash). |
| **Stop / Shutdown (`~GazeboSimLinkBridge`)** | `shutting_down_` & `camera_encode_stop_` set, `sim_clock_step_cv_.notify_all()` and `box.cv.notify_all()` called BEFORE joining `camera_encode_threads_`. Destructor finishes in `< 5 ms`, emits `SIM_RUN_HEALTH:` line cleanly. |
| **Restart / World Reset (backward `sim_ns`)** | In `runCameraEncodeLoop`: `latest_sim_ns_ < frame_sim_ns` satisfies wait predicate immediately (zero stuck wait across world reset!). `Gzs1ArmPlugin::Reset` resets `sensor_model_` (clearing stationary-hold latch) and restores physical `init_pos_rad`. |
| **Missing / NaN / Stale Data** | `CameraRelay`: `frame_sim_ns <= 0` skips sim-clock delay wait (no deadlock on unstamped frame). `DepthRelay`: `stamp < 0` or invalid pinhole still rejected; `frame_sim_ns <= 0` skips `run_health_.onDepthFrame`. `ArmJointSensorModel`: non-finite `phys_pos`/`phys_vel` bypasses stationary hold safely (never latches NaN). `sim_clock_client.py`: if clock endpoint unreachable or silent, falls back cleanly to wall-clock timeout without hanging. |
| **Two Callers At Once (Multi-Camera / Multi-Robot Fleet / Multi-Slot)** | `camera_0` and `camera_1` encode on separate threads with independent `thread_local LibjpegSession` and independent `CameraMailbox`; both wake cleanly on `sim_clock_step_cv_.notify_all()`. Fleet robots run in isolated namespaces with independent `GazeboSimLinkBridge` nodes and port blocks; all receive `GAZEBO_SIM_USE_SIM_TIME_CLOCK=1`. |
| **Untouched Presets / Default CLI Parity** | `ideal`, `standard`, `high`, `lifter_rig_1224/1229/1230/1231`, `smart_cart_1230/1231/nov_15hz`, `tb3_lds01_loss_1225`, `cart_wall_texture_1228`, `trolley_cart_corridor_1228` are untouched. `lifter_amr` defaults (`max_brake_torque_nm=0.0`, `decel_limit_rad_s2=10.0`), `ArmJointSensorConfig::stationary_vel_eps_rad_s=0.0`, and `Gzs1ArmPlugin` `<joint_limits_in_reported_frame>=false` preserve 100% backward compatibility. |
| **Could Break Something That Worked Before** | (1) `BaselineJpegEncoder` `setjmp` error recovery: if libjpeg calls `error_exit`, destroy & recreate `thread_local` `cinfo` so subsequent frames are never corrupted — proven by error-recovery + byte-identity unit test. (2) `lifter_amr` `max_brake_torque_nm`: must NOT degrade dock holding (`hold_at_dock_torque_nm=6 N·m`), motoring acceleration, or `lifter_rig_1230/1231` — proven by xacro diff parity + live Gazebo empty/loaded straight & turn stop tests. (3) `test_cpp_file_size_budget.py`: every modified C++ file stays `<= 1000` lines. |
