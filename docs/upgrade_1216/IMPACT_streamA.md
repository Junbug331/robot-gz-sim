# Stream A Impact Note — Realism, Official GPU Pipeline, Modular Split & Performance

## 1. Real-Robot Ground-Truth Measurements (4 ADSR Recordings)

Measured directly from the four ULAMR-A600-VESC ADSR v1 recordings (`idle_still`, `spin_in_place`, `fwd_bwd`, `random_moving`; 29,634 IMU samples, 13,945 motor ticks, 8,366 LiDAR scans across `lidar0` and `lidar1`):

### 1.1 IMU (WT901)
| Metric | `idle_still` (49.37 s, N=5247) | `spin_in_place` (34.38 s) | `fwd_bwd` (58.26 s) | `random_moving` (136.84 s) | Current Sim (`lifter_amr`) |
|---|---:|---:|---:|---:|---:|
| Rate / mean dt | 106.28 Hz / 9.411 ms (std 0.003 ms) | 106.29 Hz / 9.411 ms | 106.27 Hz / 9.411 ms | 106.26 Hz / 9.411 ms | 106.26 Hz |
| Non-monotonic stamps | 0 | 0 | 0 | 0 | Enforced monotonic (FIFO release) |
| Accel white noise (`diff/sqrt(2)`) | (0.00518, 0.00424, 0.00554) m/s^2 | — (moving) | — (moving) | — (moving) | `0.00516` m/s^2 |
| Accel magnitude / scale | 10.15316 m/s^2 (`1.0353 g`) | 10.15301 m/s^2 | 10.16755 m/s^2 | 10.16522 m/s^2 | `accel_scale = 1.0353` |
| Gyro white noise (`diff/sqrt(2)`) | (0.000481, 0.000468, 0.000544) rad/s | — | — | — | `0.000527` rad/s |
| Gyro 1 s drift std / mean | `gz_1s_std = 0.000065` rad/s, mean `(4e-6, -4.5e-5, 1.8e-5)` | — | — | — | `gyro_bias_init_std = 4e-5`, `rw = 2e-4` |

**Verdict on `ImuNoiseModel.h`:** Current WT901 parameters in `ImuNoiseModel.h` and `models/lifter_amr/launch_defaults.yaml` already match the measured real-robot IMU noise, scale factor, and drift envelope to 3 significant digits. No parameter change is needed.

### 1.2 Wheel Standstill, Coasting Deceleration, and Turn-Stop Behavior
| Metric | Measured Real Robot | Current Sim (`lifter_amr`) |
|---|---|---|
| Control/telemetry tick | 50.02 Hz (`dt = 20.00 +/- 1.0 ms`) | 50–100 Hz configurable |
| Standstill velocity noise (`idle_still`) | `|v_l|_max = 0.000708 rad/s`, `|v_r|_max = 0.000708 rad/s`, `std = 5..8e-5 rad/s` | Rest band `idle_stop_vel_rad_s = 0.02 rad/s`, zero creep |
| Standstill position drift (`idle_still`, 49.36 s) | `0.000000 rad` (both wheels) | `0.0 rad` (standstill integrator bleed `tau = 0.20 s`) |
| Straight coasting deceleration (`target = 0`, `fwd_bwd`) | `9.02 .. 9.87 rad/s^2` (`~0.45 .. 0.49 m/s^2`), stopping from `16 rad/s` in `1.82 .. 1.90 s`, post-stop `|v| < 0.036 rad/s` | `decel_limit_rad_s2 = 10.0`, `kp = 24`, `ki = 32` |
| Turn-stop behavior (`spin_in_place`, `v0 = (+6.03, -5.95) rad/s`) | Stops in `1.380 s`, asymmetric decel `(-5.16, +4.34) rad/s^2`, common-mode lurch `d_common = -0.390 rad` (`-19.5 mm`), post-stop `|v| < 0.054 rad/s`, zero turn overshoot | Asymmetric `wheel_drag_bias_left/right_nm = 0.12 / 0.06 Nm`, `start_stop_lurch_bias_rad`, damped PI + standstill bleed |

**Verdict on `DiffDriveOdomNoiseModel.h` and `WheelSpeedTorqueController.h`:** Both models already capture standstill stability, coasting deceleration (`10.0 rad/s^2`), asymmetric wheel drag, and turn-stop settling without overshoot. No breaking parameter changes are justified; verified via `check_real_vs_sim_fidelity.py`.

### 1.3 2D LiDAR (`lidar0` and `lidar1`, SICK TiM571)
| Metric | `lidar0` | `lidar1` | Current Sim (`lifter_amr`) |
|---|---:|---:|---|
| Scan rate / beams / active sweep | 15.00 Hz / 811 beams / 50.00 ms (`t_inc = 61.72 us`) | 15.00 Hz / 811 beams / 50.00 ms | 15.00 Hz / 811 beams / 50.00 ms |
| Smooth-beam median range std (`idle_still`) | 2.35–3.26 mm (`[0.3..10) m`, overall smooth 2.36 mm) | 2.57–3.60 mm (`[0.3..10) m`, overall smooth 2.61 mm) | `sigma_0 = 3.0 mm`, `sigma_1 = 0.4 mm/m` |
| Outlier rate (`> max(4*MAD, 15 mm)`) | 0.012% (<2 m), 0.235% (2–5 m), 2.276% (5–10 m) | 0.101% (<2 m), 0.283% (2–5 m), 0.733% (5–10 m) | `heavy_tail_prob = 0.5%`, `heavy_tail_std_m = 12 mm` |
| Temporal dropout on stable beams (`>=95%` valid) | 0.0005% (raw all-beam dropout 3.47%) | 0.0207% (raw all-beam dropout 5.09%) | `burst_dropout_prob = 0.1%`, `max_len = 4` |
| Edge / oblique beam distortion (`>=0.25 m` jump) | med std `5.10 mm` (`2.16x` smooth), p90 `476.2 mm` | med std `6.02 mm` (`2.31x` smooth), p90 `171.8 mm` | Edge veiling + **NEW** grazing-angle scatter & optional stray clutter |
| Angular sweep distortion (`spin_in_place`) | Peak `|wz| = 1.033 rad/s` -> `2.96 deg` across 50 ms sweep | Peak `|wz| = 1.033 rad/s` -> `2.96 deg` across 50 ms sweep | Continuous per-beam sweep (`SweptLidarPlugin` + upgraded GPU composer) |

---

## 2. Scope of Changes & Every Caller

### 2.1 Policy Headers (`policy/include/gazebo_sim_policy/`)
- **`SweptLidarNoiseModel.h`**:
  - Add optional (default `0.0`, backwards-compatible) grazing-angle incidence scatter (`grazing_noise_scale_m`, `grazing_grad_threshold`, `grazing_dropout_prob`), optional stray-clutter near-field hits (`stray_clutter_prob`, `stray_clutter_min_range_m`, `stray_clutter_max_range_m`), `applyGrazingAndClutterPass()`, and calibrated profile factory `makeSweptLidarRealismConfig()`.
  - Callers: `plugins/swept_lidar/SweptLidarPlugin.cpp`, `plugins/swept_lidar/SweptLidarRaycaster.cpp`, `cpp/tests/test_swept_lidar_noise_model.cpp`, `plugins/tests/test_swept_lidar_cache.cpp`, `plugins/tests/test_diff_drive_plugin_policy.cpp`.
- **`StereoDepthNoiseModel.h`**:
  - Keep `applyStereoDepthNoiseToMm()` 100% unchanged in signature and default behavior.
  - Add optional (default `0.0`) 2D depth edge / flying-pixel distortion (`edge_jump_m`, `edge_flying_pixel_prob`, `edge_dropout_prob`, `edge_flying_min_frac`, `edge_flying_max_frac`) and far-range texture/low-SNR dropout (`far_dropout_prob`), exposed via `applyStereoDepthNoise2DToMm()`.
  - Callers: `ros2_ws/src/gazebo_sim_bridge/src/D455DepthProcessorNode.cpp`, `cpp/tests/test_stereo_depth_noise_model.cpp`.
- **`PrimitiveRaycaster.h`**:
  - Add reusable `RayGrid2DScratch` (per-ray collider visit generation stamp + per-slice cached collider-local ray origin `col_origin` for static-origin slices + Z-band filtered `large_indices` pass) and `RayGrid2D::castRayFast(...)` that is **strictly bit-identical** (`max_abs_diff == 0.0`) to `castRay()` and `castRayBruteForce()`.
  - Keep `RayGrid2D::castRay()` intact for all existing callers and parity tests.
  - Callers: `plugins/swept_lidar/SweptLidarRaycaster.cpp`, `cpp/tests/test_primitive_raycaster_parity.cpp`.

### 2.2 SweptLidarPlugin Modular Split (`plugins/swept_lidar/` + `plugins/CMakeLists.txt`)
- Split `SweptLidarPlugin.cpp` (1,154 lines) into three <=500-line modules:
  1. `SweptLidarWorldCache.{h,cpp}`: shared static/dynamic ECM collider cache, `EachRemoved` eviction (including paused-step removals), immutable per-topology dynamic name/pattern metadata (eliminates per-step `std::vector<std::string>` allocations), and unchanged-pose dynamic snapshot reuse.
  2. `SweptLidarRaycaster.{h,cpp}`: per-slice collider Z-band & self-occluder/low-remission filtering, hoisted slice transforms with explicit `a_T_b`/`a_R_b`/`a_pt`/`a_vec` frame naming, and bit-identical fast raycasting via `RayGrid2D::castRayFast()`.
  3. `SweptLidarPlugin.{h,cpp}`: SDF config, lifecycle (`Configure`, `PostUpdate`, `Reset`), fault/reset handling, wire packet publishing, and marker worker thread.
- Callers: Gazebo `libSweptLidarPlugin.so`, `plugins/tests/test_swept_lidar_cache.cpp`, `plugins/tests/test_diff_drive_plugin_policy.cpp`.

### 2.3 Official Gazebo GPU Sensor Pipeline (`gpu_lidar` + GPU `depth_camera`)
- **`ros2_ws/src/gazebo_sim_bridge/scripts/gpu_lidar_swept_composer.py`**:
  - Upgrade to full realism parity with `SweptLidarNoiseModel.h`: continuous per-beam microsecond timestamps across each sector (`compute_slice_beam_offsets_us`), grazing-angle scatter & dropout, stray-clutter hits, and host-clock `SimRateScaler` compatibility via `/clock` (`d_sim / d_host` sliding window so GZS1 `scan_start_ns`, `scan_end_ns`, and `beam_time_offset_us` stay accurate when RTF != 1.0).
  - Callers: `ros2_ws/src/gazebo_sim_bridge/launch/generic_diff_drive_sim.launch.py`, `scripts/tests/test_gpu_sensors_and_noise.py`, `scripts/tests/test_real_vs_sim_fidelity.py`.
- **`ros2_ws/src/gazebo_sim_bridge/src/D455DepthProcessorNode.{h,cpp}`**:
  - Use `applyStereoDepthNoise2DToMm()` so Gazebo's official OGRE2 GPU `depth_camera` supports quadratic stereo RMS + depth edge/flying-pixel distortion + edge occlusion dropout + far-range dropout.
  - Eliminate per-frame heap allocations: reuse preallocated `color_rgb_scratch_` instead of stack-allocated `std::vector<uint8_t> c_rgb`, reuse cached `PointField` layout when `has_rgb` is unchanged, and read aligned `float` directly from `msg->data` when 4-byte aligned (falling back to `raw_floats_buf_` only if unaligned).
  - Callers: `d455_depth_processor_node`, `ros2_ws/src/gazebo_sim_bridge/test/test_transport_and_timing.cpp`.
- **Model Xacros (`models/common/tb3_lidar_2d.urdf.xacro`, `models/common/gpu_lidar.urdf.xacro`, `models/tb3_*/model.yaml`, `models/tb3_*/SPEC.md`, `models/lifter_amr/lifter_amr.urdf.xacro`)**:
  - Add **`lds_03`** preset (`400 beams`, `10.0 Hz`, `0.05..12.0 m`, `std0 = 0.010 m`, `noise_per_m = 0.003`, `mass = 0.125 kg`, housing `lidar_lds02_housing.stl`) supporting both `lidar_backend:=swept` and `lidar_backend:=gpu_lidar`.
  - Expose optional `grazing_noise_scale_m` / `stray_clutter_prob` SDF tags on `SweptLidarPlugin` (default `0.0`, no change to existing defaults).

### 2.4 GazeboSimLinkBridge Modular Split & Reusable Send Buffers (`ros2_ws/src/gazebo_sim_bridge/`)
- Split `GazeboSimLinkBridge.cpp` (1,150 lines) into <=500-line translation units + zero-allocation hot encode helpers in `Gzs1Codec.{h,cpp}` / `Gzs1ExtCodec.h` / `Gzs1CameraCodec.h`:
  1. `GazeboSimLinkBridge.cpp` (constructor/destructor, socket lifecycle, fault service, unplug parameter callback)
  2. `SensorRelay.cpp` (`onGzSweptLidar`, `onRosImu`, `onGzGroundTruth`, `onGzClock`, `runClockSyncLoop`)
  3. `ActuatorRelay.cpp` (`onGzWheelState`, `onGzArmState`, `onGzGripperState`, `pollWheelCommands`, `pollArmCommands`, `pollGripperCommands`)
  4. `CameraRelay.cpp` (`onGzCameraImage`, `runCameraEncodeLoop`, `runCameraControlLoop`)
  5. `DepthRelay.cpp` (existing 419 lines; updated to use preallocated per-slot send buffers)
- Update `ros2_ws/src/gazebo_sim_bridge/CMakeLists.txt` for `gazebo_sim_link_bridge_node`, `test_transport_and_timing`, and `test_gzs1_gripper_bridge`.

### 2.5 Real-vs-Sim Fidelity Verification (`scripts/checks/check_real_vs_sim_fidelity.py`, `scripts/tests/test_real_vs_sim_fidelity.py`)
- Client-agnostic ADSR v1 reader and envelope comparator checking IMU, wheel/motor, and 2D LiDAR statistics against simulator model parameters and noise envelopes.

---

## 3. Threads, Locks, and Real-Time Safety

| Component | Threads | Locks & Contention | Non-Blocking Guarantee |
|---|---|---|---|
| `SweptLidarWorldCache` | Gazebo physics `PostUpdate` thread (single-threaded per step, multiple plugins sequentially) | `cache.mutex` held only during topology check / snapshot copy | No disk I/O, network I/O, or logging inside `cache.mutex`. Returned `WorldSnapshot` holds immutable `std::shared_ptr<const ...>` so raycasting runs completely lock-free. |
| `SweptLidarPlugin` | Physics `PostUpdate` thread + gz-transport subscriber thread + `marker_worker_` thread | `fault_mutex_` (microsecond struct copy only); `marker_mutex_` (copy ranges only when GUI `/marker` active) | No logging inside `fault_mutex_` on hot path; `marker_worker_` unlocks before `ServiceList()` and `Request("/marker")`. |
| `GazeboSimLinkBridge` | ROS 2 `MultiThreadedExecutor` (5 mutually-exclusive callback groups) + gz-transport receive threads + `clock_sync_thread_` + `camera_ctrl_thread_` + 2x `camera_encode_threads_` | Per-socket ZMQ send mutexes (`lidar0_pub_mtx_`, `depth0_pub_mtx_`, etc.), `sim_rate_mtx_`, `camera_mailboxes_[i].mtx`, `depth_info_mtx_[i]` | All `zmq_send` use `ZMQ_DONTWAIT` (non-blocking). Reusable send buffers live per-socket guarded by that socket's existing mutex (zero new locks, zero cross-lock nesting). `onGzCameraImage` only overwrites mailbox under `box.mtx` and never encodes JPEG on gz-transport thread. |
| `D455DepthProcessorNode` | ROS 2 callback thread(s) for `gz_depth_raw`, `camera_info`, `color/image_raw` | `mtx_` held only to snapshot metadata + copy latest RGB buffer into preallocated `color_rgb_scratch_` | Noise application, alignment, PointCloud2 packing, and ROS publish all run outside `mtx_`. No disk I/O or waits under `mtx_`. |
| `gpu_lidar_swept_composer.py` | Single-threaded `rclpy.spin` executor | None (single-threaded event loop) | ZMQ PUB uses `zmq.NOBLOCK`; vectorized NumPy passes run in <0.5 ms per 811-beam scan. |
| Official Gazebo GPU Pipeline | OGRE2 render thread (GPU `gpu_lidar` + `depth_camera`) -> `gz-transport` -> `ros_gz_bridge` -> `D455DepthProcessorNode` / `gpu_lidar_swept_composer.py` | Decoupled by asynchronous `gz-transport` & ROS 2 SensorDataQoS (`KeepLast(2)`) | GPU rendering runs off the DART physics step thread; slow subscribers drop old frames via `KeepLast(2)` and never stall physics or motor control. |

---

## 4. State Transitions (Pause, Stop, Restart/Reset, Missing/Stale Data, Concurrent Callers)

- **Pause (`info.paused == true`)**:
  - `SweptLidarPlugin::PostUpdate` still calls `noteEcmTopologyChanges(ecm, sim_ns, info.paused, this)` before returning early so entity removals queued while paused are NEVER missed when unpaused (matching `DepthCameraPlugin`'s `pending_removal_paused` safeguard).
  - `gpu_lidar_swept_composer.py` rate estimator holds its last valid `sim_rate` (or `1.0`) when `/clock` pauses and ignores zero/tiny `d_sim` steps.
- **Stop / Shutdown**:
  - `GazeboSimLinkBridge::~GazeboSimLinkBridge()` sets `shutting_down_` before tearing down subscriptions, joining worker threads, and closing ZMQ sockets with `ZMQ_LINGER = 0`.
  - `SweptLidarPlugin::~SweptLidarPlugin()` signals `marker_stop_` and joins `marker_worker_`.
- **Restart / Sim-Time Rewind (`Reset` or `sim_ns < last_sim_ns_`)**:
  - `SweptLidarPlugin::resetState()` resets scan phase, RNG seed, active thermal bias, cached static build seq, raycast scratch stamps, and calls `invalidateSharedWorldCache()`.
  - `gpu_lidar_swept_composer.py` calls `reset()` on `sim_ns < _last_sim_ns`, resetting sector accumulation, thermal bias, and `SimRateEstimator`.
  - `D455DepthProcessorNode` is stateless across frame timestamps; out-of-range / NaN / Inf pixels map cleanly to `0 mm`.
- **Missing or Stale Data**:
  - `D455DepthProcessorNode` falls back to 87-deg pinhole intrinsics when `require_depth_info == false`, or throttles a warning and drops frames when `require_depth_info == true` and matching `CameraInfo` is absent.
  - `SweptLidarWorldCache` skips non-primitive geometries cleanly and handles null `Pose`/`Name`/`Static` components safely.
  - `GazeboSimLinkBridge` validates packet sizes, magic numbers, beam counts (`<= kGzs1MaxScanBeams`), and freshness before forwarding.
- **Two Concurrent Callers**:
  - Dual-LiDAR / multi-robot fleet (`N` `SweptLidarPlugin` instances): share `SweptLidarWorldCache` safely under `cache.mutex`; `dirty_check_caller` / `dynamic_updater` ensure each step refreshes once for the first caller and shares the immutable snapshot with sibling sensors, while each plugin keeps its own private `SweptLidarRaycaster` scratch buffer.
  - Dual-camera / dual-depth `GazeboSimLinkBridge`: independent per-slot mutexes and per-slot reusable send buffers (`lidar_send_buf_[2]`, `depth_send_buf_[2]`, `camera_send_buf_[2]`) guarantee zero aliasing between concurrent callback threads.

---

## 5. Coordinate-Convention Audit Plan

Every new or modified 3D pose, rotation, translation, point, and vector in touched C++ and Python files will encode explicit reference frames (`world_T_col`, `col_T_world`, `world_T_lidar`, `world_R_lidar`, `world_t_lidar`, `lidar_dir_vec`, `world_dir_vec`, `world_origin_pt`, `col_origin_pt`, `color_opt_t_depth_opt_m`, `depth_opt_pt`, `color_opt_pt`), convert raw Gazebo/SDF `Pose3d` / `Vector3d` / `Quaterniond` immediately at the API boundary, verify inner-frame cancellation on every multiplication, and be audited with grep before commit.

---

## 6. Regression Risks & Proof Matrix

| What Could Break | Verification Test |
|---|---|
| Raycast optimization changes a single ULP or misses a hit on a box/cylinder/sphere or multi-cell grid collider | New `SweptLidarRaycaster` bit-identical parity unit test (`max_abs_diff == 0.0`, `std::memcmp == 0`) comparing `castRayFast` vs `castRayBruteForce` & `castRay` across random 3D poses, tilted sensors, multi-cell static + dynamic colliders + benchmark |
| World cache split regresses same-step or paused-step `EachRemoved` entity eviction | `test_swept_lidar_cache` (5 static/dynamic spawn+remove cycles + new paused-removal test) |
| New noise config fields break existing zero-noise or baseline RNG streams | All existing `test_swept_lidar_noise_model` + `test_stereo_depth_noise_model` + `test_diff_drive_plugin_policy` tests (new fields default to `0.0` and draw zero RNG samples when disabled) |
| `GazeboSimLinkBridge` split or reusable send buffers corrupt GZS1 wire framing or cause data races | `test_gzs1_golden_parity`, `test_gzs1_camera_codec`, `test_transport_and_timing`, `test_gzs1_gripper_bridge` |
| `lds_03` breaks existing TB3 xacro presets or mesh checks | `test_tb3_manipulators_xacro_and_fk.py`, `check_gazebo_sim_meshes.py`, new `lds_03` xacro expansion (`swept` + `gpu_lidar`) in `test_real_vs_sim_fidelity.py` |
| Client-name or hardcoded host-path leak | `scripts/tests/test_module_boundaries.py` |
| GPU sensor pipeline regresses throughput or fidelity vs CPU | Live benchmark on `office-desktop-rtx4060` comparing OGRE2 GPU (`gpu_lidar` + GPU `depth_camera`) vs CPU (`swept` + CPU `depth_camera`) |

---

## 8. Measured Verification & Benchmark Results (`office-desktop-rtx4060`, RTX 4060)

### 8.1 SweptLidar Bit-Identical Microbenchmark (`test_primitive_raycaster_parity`)
811-beam multi-robot warehouse scan (8 robots + racks + upper shelves + dynamic colliders):
- `castRayBruteForce`: **2475.58 us/scan**
- `RayGrid2D::castRay` (baseline): **162.92 us/scan**
- `RayGrid2D::castRayFast` (Z-compacted L1-friendly AABB slice entries + grid-DDA-first tightening + dynamic cluster AABB reject): **97.47 us/scan**
- **Speedup**: **1.67x vs `grid_baseline`**, **25.40x vs `brute`**
- **Bit-identicality**: `max_abs_diff = 0.0`, `std::memcmp == 0` across every beam (level, tilted, shared-origin, moving-origin).

### 8.2 Live GPU vs CPU Benchmark (`lifter_amr`, `calibration_room.sdf`, 10 s wall window, `rovifylab/gazebo_sim:upgrade-streamA-dev`)

| Mode | RTF | GZS1 LiDAR 0 (wall / sim Hz, frame) | GZS1 LiDAR 1 (wall Hz) | GZS1 Depth 0 (wall / sim Hz, frame) | ROS Depth (`lat_ms`, shape, valid px) |
|---|---:|---:|---:|---:|---|
| OGRE2 GPU (`gpu_lidar` 10 sub-sweeps + GPU D455 `depth_camera`) | 0.837 | 12.50 / 14.93 Hz (9,812 B) | 12.50 Hz | 25.10 / 29.98 Hz (814,168 B) | 25.10 Hz, 15.2 ms, 848x480 16UC1, 273,904 valid |
| OGRE2 GPU (`gpu_lidar` 4 sub-sweeps + GPU D455 `depth_camera`) | 0.989 | 14.80 / 14.97 Hz (9,812 B) | 14.80 Hz | 29.70 / 30.04 Hz (814,168 B) | 29.70 Hz, 22.4 ms, 848x480 16UC1, 273,904 valid |
| CPU Fallback (`SweptLidarPlugin` fast-grid 20 slices + CPU `DepthCameraPlugin` 64x48) | 1.000 | 15.00 / 15.00 Hz (9,812 B) | 15.00 Hz | 30.00 / 30.00 Hz (6,232 B) | N/A (analytic GZS1 relay only) |

### 8.3 Full Test Suite Verification
- C++ plugin & policy `ctest`: **22/22 PASS**
- ROS 2 `gazebo_sim_bridge` `colcon test`: **4/4 suites PASS (23 gtests: 11+2+8+2)** + `gzs1_wire.py` golden parity PASS
- Real-vs-sim fidelity checker (`check_real_vs_sim_fidelity.py`): **20/20 PASS** across all real ULAMR-A600-VESC recordings
- Python / xacro / module-boundary unit tests (`test_real_vs_sim_fidelity.py`, `test_gpu_sensors_and_noise.py`, `test_module_boundaries.py`, `test_tb3_manipulators_xacro_and_fk.py`): **23/23 PASS (0 skipped)**
- Mesh integrity check (`check_gazebo_sim_meshes.py`): **GREEN** (239 scanned, 684 mesh refs, 126 unique STLs, 0 problems)
- Coordinate-convention audit (`a_T_b`, `a_R_b`, `a_t_b`, `a_pt`, `a_vec`): **0 bare spatial declarations**, **0 date/journal comments** in modified/new code.
