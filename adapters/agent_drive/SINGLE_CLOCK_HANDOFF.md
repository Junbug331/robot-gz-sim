# Single Unified Simulator Clock — `agent_drive` Adapter Handoff

Companion to [../../docs/SINGLE_CLOCK_DESIGN.md](../../docs/SINGLE_CLOCK_DESIGN.md). This handoff pinpoints the exact `agent_drive` and `adapters/agent_drive/` wall-clock readers that must switch to an injected `Gzs1SimClock` to fundamentally eliminate `C-CLK-1` / `C-CLK-2` (`1/RTF - 1` odometry drift and low-RTF false staleness trips).

---

## 1. Current `agent_drive` Infrastructure That Already Helps

`agent_drive` already has a clean process-wide clock port in `app/time/ProtocolClock.h`:

- `agent_drive::time::ProtocolClock` (`now()`, `sleepFor()`, `sleepForOrStop()`, `join()`, `leave()`)
- `agent_drive::time::installProtocolClock(ProtocolClock &)` / `time::now()`
- `app/motor/CollisionGovernedVelocity.cpp:37`: `collisionNow()` already delegates to `time::now()`.
- `app/collision/DepthInbox.cpp:31,161` and `adapters/agent_drive/src/GazeboDepthSdkCamera.cpp:170,212` already read `time::now()`.

In hardware mode (`simulation_enabled: false`), `installedClock()` stays at `WallClock` (`std::chrono::steady_clock::now()`). Installing a `Gzs1SimClock : public agent_drive::time::ProtocolClock` driven by GZS1 `GZ_SIM_CLOCK` (`tcp://127.0.0.1:26549`) immediately puts every `time::now()` consumer onto the simulator clock.

---

## 2. Exact Remaining Host Wall-Clock Readers to Switch

### A. Wheel Odometry `dt` Integration (Primary Source of `1/RTF - 1` Drift)

1. **`app/motor/ControlLoop.cpp:231,286-288,620,684`**:
   - Reads `now = std::chrono::steady_clock::now()`, computes `dt = (now - t_prev)`, and calls `dd_->update(dt)`.
   - `drivers/motor_driver/motor_abstract/src/diff_drive.cpp:203` integrates `odom_.update_from_velocity(s * l.velocity_rad_s, s * r.velocity_rad_s, dt_s)`.
   - Because `GazeboActuator::read()` returns Gazebo's rad/sim-second velocity while `dt` is host wall-clock seconds, odometry scales by `1 / RTF` (`+100%` error at `RTF = 0.50`).
   - **Fix:** Replace `std::chrono::steady_clock::now()` in `ControlLoop.cpp` (`t_prev`, `now`, `dt`, `t_run0`, `last_activation_time`, `stuck_last_check`, `fault_since`, `busLossTripped`) with `time::now()`, OR (and ideally in addition) allow `DiffDrive::update()` to integrate encoder position deltas when reliable accumulated wheel positions are available.

2. **`adapters/agent_drive/src/GazeboActuator.cpp:144-145,248,264`**:
   - Staleness gates check `std::chrono::steady_clock::now() - newest->stamp > *law_.stale_after` (e.g., `300 ms` ZLAC / VESC feedback stale threshold).
   - At `RTF = 0.50`, a `150 ms` sim pause looks like `300 ms` wall time and trips `kBusUnhealthyFault`.
   - **Fix:** Compare `time::now() - newest->stamp` where `newest->stamp` is mapped onto `SimClock` (see item B below).

### B. GZS1 Adapter Drivers (`adapters/agent_drive/src/`)

| File & Lines | Current Clock Read | Required Change for Unified `SimClock` |
|---|---|---|
| `GazeboWheelLink.cpp:99,117,157,164,191-192,216-231` | Decodes `header.stamp_mono_ns` as host steady time (`steadyFromMonotonicNs`), compares against `arrival` (`steady_clock::now()`). Sends `GZ_WHEEL_CMD` with `steady_clock::now()`. | Map inbound `sample.stamp` and `sample.arrival` through `Gzs1SimClock::monoToSim(...)` when `Gzs1SimClock` is installed. **Keep outbound `GZ_WHEEL_CMD` header `stamp_mono_ns` as host `steady_clock::now()`** so `DiffDriveFidelityPlugin`'s wire freshness check stays 100% compatible. |
| `GazeboLidarDriver.cpp:121-127,214-215` | Uses `scan.header.stamp_mono_ns` (host monotonic) and `arrival_us` (`steady_clock::now()`), while `beam_time_offset_us` and `time_increment_s` are **sim-time** durations. | Map `stamp_mono_ns` and `arrival_us` via `Gzs1SimClock::monoToSim(...)` so `rx_steady_us`, `receive_earliest_us`, `receive_latest_us`, and `beam_time_offset_us` share the exact same sim-time scale for motion deskew. |
| `GazeboImuSource.cpp:138,162,180-189,207-214` | `SAMPLE_CLOCK` path emits `arrival` (`steady_clock::now()`); `DEVICE_CLOCK` path emits `stamp_mono_ns` (host monotonic). | Map `arrival` and `stamp` through `Gzs1SimClock::monoToSim(...)` and use `time::now()` in `emitHealthIfDue()`. |
| `GazeboDepthSdkCamera.cpp:170,212-213,263-308` | Calls `time::now()` for `received`, then compares `payload.capture_mono_ns` (host `CLOCK_MONOTONIC`) directly against `received_ns = monotonicNsFromSteady(received)`! | **Critical seam:** once `ProtocolClock` is switched from `WallClock` to `Gzs1SimClock`, `received` is in sim time while wire `capture_mono_ns` and `bridge_ns` are still in host `CLOCK_MONOTONIC`! `GazeboDepthSdkCamera::onFrame()` MUST map `capture_ns` and `bridge_ns` via `Gzs1SimClock::monoToSim(...)` (or check wire invariants against `steady_clock::now()` before converting `captured`/`received` to `time::TimePoint` on `SimClock`). |
| `GazeboCamera.cpp:90,102,105,131,150-185` | Compares wire `stamp_mono_ns` against `arrival` (`steady_clock::now()`). | Keep wire-lag check in host `CLOCK_MONOTONIC` (comparing bridge render stamp to socket arrival); stamp the downstream `FrameBus` frame with `time::now()` (already done by `CameraLoop` once migrated to `time::now()`). |

### C. Watchdog, Session Mint (`bridge_.monoNowUs()`), and Collision Prevention

1. **Session clock (`bridge_.monoNowUs()`)**:
   - Used by `ControlLoop.cpp:221,719`, `ControlLoopStop.cpp:117-119`, `FrameCollector.cpp:289`, `MotionPriorComposer.h:428`, and `RobotRecovery.cpp:378`.
   - Ensure `bridge_.monoNowUs()` reads `time::now()` (the installed `ProtocolClock`), not `std::chrono::steady_clock::now()`, so wheel odometry `t_us`, LiDAR `rx_steady_us`, IMU stamps, and collision frames share a single monotonic microsecond epoch.
2. **Collision Prevention (`app/collision/`)**:
   - `CollisionGovernedVelocity.cpp:37` (`collisionNow()`) and `DepthInbox.cpp:31,161` already use `time::now()`.
   - Verify no remaining `std::chrono::steady_clock::now()` calls exist inside `CollisionEngine`, `DepthTapHealth`, `LidarWindowFilter`, or `Governor` so depth/LiDAR staleness windows scale cleanly with `SimClock` at `RTF = 0.50`.
3. **Motor Control Loop Watchdog & Recovery Timers (`app/motor/ControlLoop.cpp`)**:
   - `ControlLoop.cpp:52,117,195-197,222-233,248,646,734-736,951`: `busLossTripped`, `stuckCheckSuppressed`, `idle_coast`, and `fault_recovery_s` all read `steady_clock::now()`.
   - Switch domain timers (`t_prev`, `now`, `runSecs`, `busLossTripped`, `stuck_last_check`, `last_activation_time`, `idle_coast`) to `time::now()`, while keeping OS thread sleep pacing (`waitUntilRunning`) bounded in wall time so the control thread still feeds `DiffDriveFidelityPlugin`'s wire watchdog at `>= 10 Hz` wall rate even when `RTF = 0.50`.

---

## 3. Proposed `Gzs1SimClock` Implementation Outline

Add `adapters/agent_drive/{include/gazebo_sim/Gzs1SimClock.h,src/Gzs1SimClock.cpp}` (in the follow-up `agent_drive` single-clock lane):

- Inherits `agent_drive::time::ProtocolClock`.
- Background ZMQ `SUB` thread on `tcp://127.0.0.1:26549` decoding `gazebo_sim_link::decodeSimClock(...)`.
- Maintains an atomic/mutex-guarded ring buffer (e.g., 64 entries) of `(int64_t mono_ns, int64_t sim_ns)` anchors + smoothed `rtf_est`.
- Methods:
  - `TimePoint now() override`: interpolates `sim_ns` from latest anchor (`clamp(rtf_est * (steady_now - mono_last), 0, 100ms)`), strictly monotonic (`>= last_returned_ns`).
  - `TimePoint monoToSim(int64_t wire_mono_ns) const`: finds bracketing anchors in the ring buffer and piecewise-linearly maps any GZS1 `stamp_mono_ns` / `capture_mono_ns` to `SimClock` `TimePoint`.
  - `void sleepFor(nanoseconds d)` / `sleepForOrStop(...)`: wakes when `now() >= target` or `stopped()` (using condition variable notified on each incoming `GZ_SIM_CLOCK` tick).
- Activated only when the staged profile declares `sim_clock.endpoint: "tcp://127.0.0.1:26549"` (staged automatically by `run_gazebo_robot.sh --enable-sim-clock`). Zero impact on physical robots (`WallClock` stays installed).

---

## 4. Acceptance Test (`< 0.1%` Odometry Error at `RTF = 0.50`)

1. **Unit test (`adapters/agent_drive/tests/gazebo_sim_clock_tests.cpp`)**:
   - In-process fake GZS1 `GZ_SIM_CLOCK` + `GZ_WHEEL_STATE` publisher ticking at `RTF = 0.50` (`sim_dt = 10 ms` every `20 ms` wall time) with constant wheel speed `wl = wr = 6.0 rad/s` (`r = 0.08 m`, `v = 0.48 m/s`) for `10.0 s` sim time (`20.0 s` wall time).
   - Run `ControlLoop` / `DiffDrive::update(dt_sim)` driven by `Gzs1SimClock`.
   - Assert integrated distance `|x_odom - 4.800| / 4.800 < 0.001` (`< 0.1%`) and zero `kBusUnhealthyFault` / stale reads.
   - Negative control with `WallClock`: assert `|x_odom - 4.800| / 4.800 > 0.50` (proving the test catches `C-CLK-1`).
2. **End-to-end Gazebo test (throttled `RTF = 0.50` world, `zero_slip:=true`)**:
   - Launch `run_gazebo_robot.sh --headless --robot ulamr_a600_vesc --enable-sim-clock --enable-depth --depth-mode cpu -- --expose-ground-truth zero_slip:=true` against an `RTF = 0.50` calibration world.
   - Drive `5.0 m` straight (`v = 0.5 m/s` for `10 s` sim time) + `90 deg` turn; compare `agent_drive` `/api/status` wheel odometry against ground-truth port `26595`.
   - Assert distance error `< 0.1%`, heading error `< 0.002 rad`, zero watchdog trips, zero bus-loss trips, and zero collision-prevention depth/LiDAR stale warnings.
