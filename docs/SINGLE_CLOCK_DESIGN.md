# Single Unified Simulator Clock Design & Timestamp Audit

This document audits every timestamp emitted by `robot-gz-sim` across Gazebo plugins, ROS 2 bridge nodes, and GZS1 wire streams, documents the simulator-side consistency fixes, and specifies the client-side unified clock contract required to eliminate real-time-factor (`RTF`) time-scale drift.

---

## 1. Complete Timestamp Audit (`robot-gz-sim`)

| Producer / Seam | Source File | Clock Domain Today | Details & Known Seams |
|---|---|---|---|
| Gazebo world clock (`/clock`) | Gazebo Jetty + `ros_gz_bridge` | **Sim time** (`gz.msgs.Clock.sim`) | Monotonic simulation clock advancing by physics `dt` while unpaused; pauses emission when paused. |
| `DiffDriveFidelityPlugin` wheel state | `plugins/diff_drive_fidelity/DiffDriveFidelityPlugin.cpp` | **Sim time** (`info.simTime`, `info.dt`) | Encoder integration, publish cadence, fault expiry (`expire_sim_ns`), and `PluginWheelStatePacket::sim_ns` are pure sim time. Velocities (`left_vel_rad_s`, `right_vel_rad_s`) are in **rad / sim-second**. |
| `DiffDriveFidelityPlugin` wheel cmd watchdog | `plugins/diff_drive_fidelity/DiffDriveFidelityPlugin.cpp` | **Mixed** (wire freshness = host `CLOCK_MONOTONIC`; expiry = sim time) | `onWheelCmd` / `PreUpdate` checks `pkt.stamp_mono_ns` against `steadyNowNs()`, then sets `last_cmd_sim_ns_ = sim_ns - freshness.age_ns`. Expiry `sim_ns - last_cmd_sim_ns_ > wd.effective_ms` runs in sim time. |
| `DiffDriveFidelityPlugin` ground truth | `plugins/diff_drive_fidelity/DiffDriveFidelityPlugin.cpp` | **Sim time** (`sim_time_ns`, `dt_s`) | Ground-truth JSON on port `26595` emits pure `sim_time_ns` and `dt_s`. |
| `SweptLidarPlugin` | `plugins/swept_lidar/SweptLidarPlugin.cpp` | **Sim time** (`info.simTime`) | Slice schedule, `scan_start_sim_ns_`, `scan_end_sim_ns`, `offsets_us_buf_` (beam offsets in sim microseconds), and ROS `LaserScan` stamp are all pure sim time. |
| `DepthCameraPlugin` (analytic CPU) | `plugins/depth_camera/DepthCameraPlugin.cpp` | **Dual** (`header.stamp` = sim time; `capture_steady_ns` = host `CLOCK_MONOTONIC`) | Emits both `info.simTime` in `gz.msgs.Image.header.stamp` and host `steady_clock::now()` in `header.data["capture_steady_ns"]`. |
| `Gzs1ArmPlugin` | `plugins/gazebo_arm/Gzs1ArmPlugin.cpp` | **Mixed** (state `sim_ns` = sim time; cmd freshness = host `CLOCK_MONOTONIC`) | `PluginArmStatePacket::sim_ns` is sim time; `onArmCmd` checks `stamp_mono_ns` against `steadyNowNs()`. |
| `D455DepthProcessorNode` (GPU stereo) | `ros2_ws/src/gazebo_sim_bridge/src/D455DepthProcessorNode.cpp` | **Sim time** (pass-through) | Preserves incoming Gazebo OGRE2 `/gz_depth_raw` `header.stamp` on `depth/image_rect_raw`, `depth/camera_info`, `aligned_depth_to_color`, and `PointCloud2`. |
| `Ros2StandardAdapterNode` | `ros2_ws/src/gazebo_sim_bridge/src/Ros2StandardAdapterNode.cpp` | **Pure sim time** (`pkt.sim_ns`) | Integrates `/odom`, `/tf`, `/joint_states` from encoder positions using `pkt.sim_ns`; **zero `1/RTF - 1` drift** in ROS 2 transport mode. |
| `ImuNoiseDelayNode` | `ros2_ws/src/gazebo_sim_bridge/src/ImuNoiseDelayNode.cpp` | **Sim `dt_s` for physics/noise; host `CLOCK_MONOTONIC` for GZS1 stamp & release queue** | **Fixed in this pass:** `dt_s` for bias random walk and yaw-drift integration now uses incoming `msg->header.stamp` (sim time, falling back to host monotonic when unset in unit tests) instead of host `steady_clock` delta. Output `header.stamp` and `TimedReleaseQueue` remain host `CLOCK_MONOTONIC` for GZS1 wire compatibility. |
| `GazeboSimLinkBridge::onGzClock` (`GZ_SIM_CLOCK`, port `26549`) | `ros2_ws/src/gazebo_sim_bridge/src/GazeboSimLinkBridge.cpp` | **Anchor pair** (`header.stamp_mono_ns` = host `CLOCK_MONOTONIC`; payload `sim_time_ns` = Gazebo sim time) | Throttled to `sim_clock_rate_hz` (default `100 Hz`), opt-in via `--enable-sim-clock`. `paused` field is currently always `false` (Gazebo `/clock` stops ticking while paused). Also maintains live `sim_to_mono_offset_ns_` for depth and camera exposure mapping. |
| `GazeboSimLinkBridge::runClockSyncLoop` (`GZCS`, port `26594`) | `ros2_ws/src/gazebo_sim_bridge/src/GazeboSimLinkBridge.cpp` | **Host `CLOCK_MONOTONIC`** (`t2_ns`, `t3_ns`) | Bound inside container when `enable_sim_clock=true` for Cristian RTT probe; note that single-robot `run_gazebo_sim.sh` currently relays port `26549` only (not `26594`), which is sufficient for loopback single-host setups where simulator and client share kernel `CLOCK_MONOTONIC`. |
| `GazeboSimLinkBridge::onGzWheelState` (`GZ_WHEEL_STATE`, port `26550`) | `ros2_ws/src/gazebo_sim_bridge/src/GazeboSimLinkBridge.cpp` | **Host `CLOCK_MONOTONIC`** (drops `raw.sim_ns`) | `WheelStateForwarder::forward(raw, steadyNowNs())` stamps header with host monotonic receipt time. GZS1 v1 64-byte payload has no `sim_time_ns` field; wheel velocities remain rad / sim-second. |
| `GazeboSimLinkBridge::onGzSweptLidar` (`GZ_LIDAR_SCAN`, ports `26560`/`26561`) | `ros2_ws/src/gazebo_sim_bridge/src/GazeboSimLinkBridge.cpp` | **Mixed** (`scan_end_ns` = host `CLOCK_MONOTONIC`; `dur_ns` & `beam_time_offset_us` = sim duration) | Sets `scan_end_ns = steadyNowNs()` and `scan_start_ns = end_mono_ns - (sim_end_ns - sim_start_ns)`. Same in `gpu_lidar_swept_composer.py`. At `RTF < 1.0`, wall-time deskew spans `RTF` of the true wall-time sweep interval unless client deskews in sim time. |
| `GazeboSimLinkBridge::onRosImu` (`GZ_IMU_SAMPLE`, port `26570`) | `ros2_ws/src/gazebo_sim_bridge/src/GazeboSimLinkBridge.cpp` | **Host `CLOCK_MONOTONIC`** | Forwards `ImuNoiseDelayNode`'s `CLOCK_MONOTONIC` capture stamp into `origin.stamp_mono_ns`. |
| `GazeboSimLinkBridge::onGzCameraImage` (`GZ_CAMERA_FRAME`, ports `26586`/`26587`) | `ros2_ws/src/gazebo_sim_bridge/src/GazeboSimLinkBridge.cpp` | **Sim-mapped `CLOCK_MONOTONIC`** | **Fixed in this pass:** `/clock` is now subscribed whenever `enable_cameras` is active; callback captures `recv_mono_ns` before JPEG encoding and maps `msg.header().stamp()` via `sim_to_mono_offset_ns_` (bounded to `[recv - 5 s, recv]`), eliminating JPEG-encode latency jitter and matching `DepthRelay`. |
| `DepthRelay` (`GZ_DEPTH_FRAME`, ports `26575`/`26576`) | `ros2_ws/src/gazebo_sim_bridge/src/DepthRelay.cpp` | **Sim-mapped `CLOCK_MONOTONIC`** (`d455`) / **Host capture `CLOCK_MONOTONIC`** (`analytic`) | **Fixed in this pass:** D455 path guards mapped `capture_ns` against `/clock` arrival jitter producing a non-advancing stamp when `frame_sim_ns` advances (keeping `0 < prev < capture_ns <= now`), preventing spurious client clock-step frame drops. |
| `GazeboSimLinkBridge::onGzArmState` (`GZ_ARM_STATE`, port `26582`) | `ros2_ws/src/gazebo_sim_bridge/src/GazeboSimLinkBridge.cpp` | **Host `CLOCK_MONOTONIC`** (drops `raw.sim_ns`) | Stamps header with `steadyNowNs()`. |

---

## 2. What `robot-gz-sim` Publishes on `/clock` and GZS1 Today

1. **Gazebo / ROS 2 `/clock`**: Full-rate `rosgraph_msgs/msg/Clock` bridged directly from Gazebo's `gz.msgs.Clock` on every simulation step.
2. **GZS1 `GZ_SIM_CLOCK` (`ExtMessageType::SimClock = 9`, port `26549`)**:
   - Enabled with `--enable-sim-clock` (`enable_sim_clock:=true`), relayed on `127.0.0.1:26549` in single-robot mode and per-fleet in fleet mode.
   - Standard 32-byte GZS1 header (`type = 9`, `stamp_mono_ns = steadyNowNs()` at `/clock` receipt) + 16-byte little-endian payload:
     - `int64_t sim_time_ns` (`>= 0`, Gazebo `simTime` in nanoseconds)
     - `uint32_t paused` (`0` or `1`; currently `0` whenever `/clock` ticks)
     - `uint32_t reserved` (`0`)
   - Default publish cadence: `100 Hz` in sim time (`sim_clock_rate_hz`, clamped to `1..1000 Hz`).
3. **Ground Truth (port `26595`, `--expose-ground-truth`)**:
   - JSON line stream containing exact `sim_time_ns`, `dt_s`, world pose `(x, y, z, yaw)`, and twist `(vx, vy, wz)`.

---

## 3. Root Cause of `1/RTF - 1` Odometry Drift

Because `DiffDriveFidelityPlugin` reports wheel angular velocity $\omega_{\text{sim}}$ in **rad per simulated second**, any client control loop that integrates odometry using host wall-clock elapsed time $\Delta t_{\text{wall}} = t_{\text{steady},k} - t_{\text{steady},k-1}$ computes:

$$\Delta s_{\text{odom}} = v_{\text{sim}} \cdot \Delta t_{\text{wall}} = v_{\text{sim}} \cdot \frac{\Delta t_{\text{sim}}}{\text{RTF}} = \frac{\Delta s_{\text{true}}}{\text{RTF}}$$

The resulting relative distance error is identically:

$$\varepsilon_{\text{odom}} = \frac{\Delta s_{\text{odom}} - \Delta s_{\text{true}}}{\Delta s_{\text{true}}} = \frac{1}{\text{RTF}} - 1$$

| Effective RTF | Wall-clock velocity-integrated error (`1/RTF - 1`) | Sim-clock integrated error |
|---|---|---|
| `1.00` | `0.00%` | `< 0.05%` (encoder quantization only) |
| `0.95` | `+5.26%` | `< 0.05%` |
| `0.80` | `+25.0%` | `< 0.05%` |
| `0.50` | `+100.0%` | `< 0.05%` |

Under the same dual-clock mismatch at `RTF < 1.0`:
- Host wall-clock staleness timers (wheel feedback stale check, bus-loss timer, sensor freshness gates) measure elapsed wall time instead of elapsed sim time, causing false timeouts whenever `RTF` drops transiently.
- Swept LiDAR `beam_time_offset_us` (sim time) and wheel/IMU poses (wall time) disagree in time scale by factor `RTF`, introducing residual motion-deskew distortion proportional to `(1 - RTF) * omega * T_scan`.

---

## 4. Unified Single-Clock Client Architecture

To eliminate `1/RTF - 1` drift without breaking GZS1 v1 wire compatibility:

1. **Single Clock Source (`SimClock` subscriber on port `26549`)**:
   - Client subscribes to `GZ_SIM_CLOCK` (`tcp://127.0.0.1:26549`) and maintains the latest `(sim_time_ns, stamp_mono_ns)` pair plus smoothed instantaneous `rtf_est = d(sim_time_ns) / d(stamp_mono_ns)`.
   - Between `100 Hz` clock frames (`10 ms` sim interval), `simClock.now()` returns:
     $$t_{\text{sim}}(t_{\text{mono}}) = t_{\text{sim,last}} + \text{clamp}\!\left(\text{rtf\_est} \cdot (t_{\text{mono}} - t_{\text{mono,last}}),\; 0,\; \Delta t_{\max}\right)$$
     with monotonic non-decreasing enforcement (`t_sim >= prev_t_sim`) and automatic pause clamping when no clock tick arrives within `100 ms` wall time.
   - Any incoming GZS1 frame stamped with host `stamp_mono_ns` can be converted to the exact unified sim-clock timeline via the same piecewise-linear mapping `monoToSim(stamp_mono_ns)` (using a small ring buffer of recent `(mono_ns, sim_ns)` anchors so slightly delayed frames map at their true historical `RTF`).

2. **Odometry Integration**:
   - **Preferred (exact, zero clock-jitter sensitivity):** integrate differential-drive odometry from wheel encoder position deltas $(\Delta\theta_L, \Delta\theta_R)$ rather than $\omega \cdot \Delta t$, matching `Ros2StandardAdapterNode`.
   - **When velocity integration `update_from_velocity(wl, wr, dt_s)` is retained:** compute `dt_s` strictly from the injected `SimClock` (`simClock.now() - t_prev_sim`), never from `std::chrono::steady_clock::now()`.

3. **Control-Loop Timers, Staleness Gates, and Watchdog**:
   - All feedback staleness checks, bus-loss timers, and collision-prevention age windows compare `simClock.now() - sample_sim_stamp`.
   - Outbound `GZ_WHEEL_CMD` / `GZ_ARM_CMD` headers continue to carry host `CLOCK_MONOTONIC` (`steady_clock::now()`) so `DiffDriveFidelityPlugin`'s wire freshness check stays 100% compatible without a wire-version bump. (A future GZS1 v2 or opt-in header flag can carry `sim_time_ns` directly once all consumers adopt `SimClock`.)

4. **Future Additive Simulator Enhancements (Non-Breaking)**:
   - Publish explicit `paused = true` heartbeats on `GZ_SIM_CLOCK` via a lightweight Gazebo `/world/<name>/stats` subscription or wall-timer fallback when `/clock` stops advancing for `> 100 ms`.
   - Optionally relay port `26594` (`GZCS`) in single-robot `run_gazebo_sim.sh` when multi-host clock synchronization is needed.

---

## 5. Acceptance Test Specification (`< 0.1%` Odometry Error at `RTF = 0.50`)

To verify the single-clock invariant end-to-end:

1. **Setup**:
   - Launch Gazebo Jetty in headless mode with `--enable-sim-clock --expose-ground-truth`, `zero_slip:=true`, and an explicit `<physics><real_time_factor>0.50</real_time_factor></physics>` world (or SDF override capping RTF to `0.50`).
   - Verify observed RTF from `/clock` vs wall clock is `0.50 +/- 0.03`.
2. **Profile**:
   - Segment A (straight): command `v = 0.50 m/s, w = 0.0 rad/s` for `10.0 s` of **sim time** (`20.0 s` of wall time; nominal travel `5.00 m`).
   - Segment B (arc): command `v = 0.30 m/s, w = 0.40 rad/s` for `5.0 s` of **sim time** (`10.0 s` of wall time; nominal yaw `2.00 rad`).
   - Segment C (deceleration to rest): command `v = 0.0, w = 0.0` for `2.0 s` of **sim time**.
3. **Pass Criteria**:
   - Linear distance error vs ground-truth port `26595`:
     $$\frac{|s_{\text{odom}} - s_{\text{gt}}|}{s_{\text{gt}}} < 0.001 \quad (< 0.1\%)$$
   - Heading error vs ground-truth port `26595`:
     $$|\Delta\psi_{\text{odom}} - \Delta\psi_{\text{gt}}| < 0.002\;\text{rad}$$
   - Zero spurious watchdog trips, zero bus-loss trips, and zero sensor-stale / collision-prevention drops throughout the `34 s` wall-time run.
   - Contrast baseline (wall clock without `SimClock`): reproduces `~ +100%` error at `RTF = 0.50`, confirming the test falsifies the old defect.
