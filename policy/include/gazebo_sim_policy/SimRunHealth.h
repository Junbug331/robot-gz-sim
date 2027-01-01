#pragma once

// Pure C++17, ROS-free and Gazebo-free simulator run-health tracker.
// Tracks clock monotonicity, steady-state real-time factor vs asked target,
// unpaused wall-clock stalls (separating startup Ogre2 warmup from steady-state stalls),
// LiDAR dropped scans, backward sensor stamps, and camera/depth delivery age,
// emitting a single deterministic "SIM_RUN_HEALTH: OK|VOID ..." verdict line at shutdown.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

namespace gazebo_sim
{

struct SimRunHealthConfig
{
    double   target_rtf                  = 1.0;    // 0.0 = unthrottled max speed (no wall RTF floor check)
    bool     sim_clock_mode              = false;  // false = 1x wall clock (0.90 floor applies); true = fast_forward/lockstep (under-target reported, never void)
    double   min_rtf_ratio               = 0.90;   // wall-clock mode only: VOID if steady_rtf < min_rtf_ratio * target_rtf
    double   max_allowed_rtf             = 0.0;    // 0.0 = unset; > 0.0 -> VOID (rtf_above_proven) if target > max_allowed or steady_rtf > max_rtf_ratio * max_allowed
    double   max_rtf_ratio               = 1.05;   // tolerance on achieved_rtf vs max_allowed_rtf
    double   warmup_sim_s                = 1.0;    // skip initial sim second for steady-state RTF
    double   stall_warmup_sim_s          = 2.0;    // separate startup shader stall from steady-state stall
    double   max_steady_stall_wall_s     = 0.50;   // VOID if steady-state unpaused wall gap > threshold
    double   lidar_drop_factor           = 2.2;    // VOID if gap between scans > factor * nominal_period
    double   max_imu_gap_s               = 0.10;   // VOID if IMU is silent > threshold outside startup warmup
    bool     expect_imu                  = false;  // when true, VOID if zero IMU samples arrive past warmup + max_imu_gap_s
    double   max_wheel_gap_s             = 0.10;   // VOID if wheel state is silent > threshold outside startup warmup
    bool     expect_wheels               = false;  // when true, VOID if zero wheel samples arrive past warmup + max_wheel_gap_s
    double   max_camera_age_sim_ms       = 120.0;  // VOID if camera frame age > threshold (sim-clock mode)
    double   max_depth_age_sim_ms        = 150.0;  // VOID if depth frame age > threshold (sim-clock mode)
    double   min_eval_sim_span_s         = 2.0;    // require at least this much sim span before RTF checks
};

struct SimRunHealthReport
{
    bool        ok                       = true;
    double      target_rtf               = 1.0;
    double      achieved_rtf             = 0.0;
    double      max_allowed_rtf          = 0.0;
    double      sim_span_s               = 0.0;
    double      startup_max_wall_stall_s = 0.0;
    double      steady_max_wall_stall_s  = 0.0;
    double      startup_max_imu_gap_s    = 0.0;
    double      steady_max_imu_gap_s     = 0.0;
    double      startup_max_wheel_gap_s  = 0.0;
    double      steady_max_wheel_gap_s   = 0.0;
    uint64_t    backward_clock_jumps     = 0u;
    uint64_t    backward_sensor_stamps   = 0u;
    uint64_t    lidar_dropped_scans      = 0u;
    uint64_t    imu_dropped_gaps         = 0u;
    uint64_t    wheel_dropped_gaps       = 0u;
    uint64_t    late_camera_frames       = 0u;
    uint64_t    late_depth_frames        = 0u;
    std::string reasons;

    std::string formatLine() const
    {
        char max_buf[48]{};
        if (max_allowed_rtf > 0.0)
        {
            std::snprintf(max_buf, sizeof(max_buf), " max_proven_rtf=%.2f", max_allowed_rtf);
        }
        char buf[768];
        const int n = std::snprintf(
            buf, sizeof(buf),
            "SIM_RUN_HEALTH: %s target_rtf=%.2f achieved_rtf=%.3f%s sim_span_s=%.2f "
            "steady_stall_s=%.3f startup_stall_s=%.3f clk_back=%llu sensor_back=%llu "
            "lidar_drop=%llu imu_drop=%llu imu_max_gap_s=%.3f wheel_drop=%llu wheel_max_gap_s=%.3f "
            "late_cam=%llu late_depth=%llu%s%s",
            ok ? "OK" : "VOID",
            target_rtf, achieved_rtf, max_buf, sim_span_s,
            steady_max_wall_stall_s, startup_max_wall_stall_s,
            static_cast<unsigned long long>(backward_clock_jumps),
            static_cast<unsigned long long>(backward_sensor_stamps),
            static_cast<unsigned long long>(lidar_dropped_scans),
            static_cast<unsigned long long>(imu_dropped_gaps),
            steady_max_imu_gap_s,
            static_cast<unsigned long long>(wheel_dropped_gaps),
            steady_max_wheel_gap_s,
            static_cast<unsigned long long>(late_camera_frames),
            static_cast<unsigned long long>(late_depth_frames),
            reasons.empty() ? "" : " reasons=",
            reasons.c_str());
        if (n <= 0) return ok ? "SIM_RUN_HEALTH: OK" : "SIM_RUN_HEALTH: VOID";
        return std::string(buf, std::min<std::size_t>(static_cast<std::size_t>(n), sizeof(buf) - 1u));
    }
};

class SimRunHealthTracker
{
public:
    explicit SimRunHealthTracker(const SimRunHealthConfig &cfg = SimRunHealthConfig{}) noexcept
        : cfg_(cfg)
    {}

    void configure(const SimRunHealthConfig &cfg) noexcept
    {
        cfg_ = cfg;
        reset();
    }

    void reset() noexcept
    {
        frozen_                     = false;
        has_first_clk_              = false;
        first_sim_ns_               = 0;
        last_sim_ns_                = 0;
        last_wall_ns_               = 0;
        paused_since_last_clk_      = false;
        pause_start_wall_ns_        = 0;
        has_steady_anchor_          = false;
        steady_sim0_ns_             = 0;
        steady_wall0_ns_            = 0;
        steady_paused_wall_ns_      = 0;
        startup_max_wall_stall_s_   = 0.0;
        steady_max_wall_stall_s_    = 0.0;
        startup_max_imu_gap_s_        = 0.0;
        steady_max_imu_gap_s_         = 0.0;
        startup_max_wheel_gap_s_      = 0.0;
        steady_max_wheel_gap_s_       = 0.0;
        backward_clock_jumps_         = 0u;
        backward_sensor_stamps_       = 0u;
        lidar_dropped_scans_          = 0u;
        imu_dropped_gaps_             = 0u;
        wheel_dropped_gaps_           = 0u;
        late_camera_frames_           = 0u;
        late_depth_frames_            = 0u;
        last_lidar_ns_[0]             = 0;
        last_lidar_ns_[1]             = 0;
        last_lidar_period_ns_[0]      = 0;
        last_lidar_period_ns_[1]      = 0;
        has_imu_                      = false;
        last_imu_stamp_ns_            = 0;
        last_imu_recv_ns_             = 0;
        paused_since_last_imu_        = false;
        reset_imu_stamp_after_pause_  = false;
        imu_silent_tail_              = false;
        has_wheel_                    = false;
        last_wheel_stamp_ns_          = 0;
        last_wheel_recv_ns_           = 0;
        paused_since_last_wheel_      = false;
        reset_wheel_stamp_after_pause_ = false;
        wheel_silent_tail_            = false;
    }

    // Freeze further metric updates once clean process shutdown begins so teardown order
    // between embedded sensor nodes and Gazebo /clock cannot create false trailing silence.
    void freeze() noexcept { frozen_ = true; }

    // Call when a paused=1 heartbeat is emitted (or explicit pause RPC executes) so paused wall time
    // is never counted as an unpaused simulator stall, IMU silence, or RTF shortfall.
    void onPaused(int64_t wall_ns) noexcept
    {
        if (frozen_) return;
        if (!paused_since_last_clk_ && wall_ns > 0)
        {
            pause_start_wall_ns_ = wall_ns;
        }
        paused_since_last_clk_ = true;
        if (imu_silent_tail_)
        {
            ++imu_dropped_gaps_;
            imu_silent_tail_ = false;
        }
        paused_since_last_imu_       = true;
        reset_imu_stamp_after_pause_ = true;
        if (wheel_silent_tail_)
        {
            ++wheel_dropped_gaps_;
            wheel_silent_tail_ = false;
        }
        paused_since_last_wheel_       = true;
        reset_wheel_stamp_after_pause_ = true;
    }

    void onClockTick(int64_t sim_ns, int64_t wall_ns) noexcept
    {
        if (frozen_ || sim_ns <= 0 || wall_ns <= 0) return;
        if (!has_first_clk_)
        {
            has_first_clk_         = true;
            first_sim_ns_          = sim_ns;
            last_sim_ns_           = sim_ns;
            last_wall_ns_          = wall_ns;
            paused_since_last_clk_ = false;
            return;
        }
        if (sim_ns < last_sim_ns_)
        {
            ++backward_clock_jumps_;
            last_sim_ns_           = sim_ns;
            last_wall_ns_          = wall_ns;
            paused_since_last_clk_ = false;
            return;
        }
        if (sim_ns == last_sim_ns_)
        {
            return;
        }

        const double rel_sim_s = static_cast<double>(sim_ns - first_sim_ns_) * 1e-9;
        const bool   resumed_from_pause = paused_since_last_clk_;
        if (paused_since_last_clk_)
        {
            if (has_steady_anchor_ && pause_start_wall_ns_ > 0 && wall_ns > pause_start_wall_ns_)
            {
                steady_paused_wall_ns_ += (wall_ns - pause_start_wall_ns_);
            }
            paused_since_last_clk_ = false;
            pause_start_wall_ns_   = 0;
        }
        else if (wall_ns > last_wall_ns_)
        {
            const double gap_s = static_cast<double>(wall_ns - last_wall_ns_) * 1e-9;
            if (rel_sim_s < cfg_.stall_warmup_sim_s)
            {
                if (gap_s > startup_max_wall_stall_s_) startup_max_wall_stall_s_ = gap_s;
            }
            else
            {
                if (gap_s > steady_max_wall_stall_s_) steady_max_wall_stall_s_ = gap_s;
            }
        }

        if (!has_steady_anchor_ && rel_sim_s >= cfg_.warmup_sim_s)
        {
            has_steady_anchor_     = true;
            steady_sim0_ns_        = sim_ns;
            steady_wall0_ns_       = wall_ns;
            steady_paused_wall_ns_ = 0;
        }
        last_sim_ns_  = sim_ns;
        last_wall_ns_ = wall_ns;

        if (resumed_from_pause && has_imu_ && paused_since_last_imu_)
        {
            // Re-anchor unpaused IMU liveness deadline at resume so post-pause silence is caught.
            paused_since_last_imu_       = false;
            reset_imu_stamp_after_pause_ = true;
            last_imu_recv_ns_            = cfg_.sim_clock_mode ? sim_ns : wall_ns;
        }
        else if (has_imu_ && !paused_since_last_imu_ && rel_sim_s >= cfg_.stall_warmup_sim_s)
        {
            const int64_t now_ref_ns = cfg_.sim_clock_mode ? sim_ns : wall_ns;
            if (now_ref_ns > last_imu_recv_ns_)
            {
                const double trail_s = static_cast<double>(now_ref_ns - last_imu_recv_ns_) * 1e-9;
                if (trail_s > steady_max_imu_gap_s_) steady_max_imu_gap_s_ = trail_s;
                if (cfg_.max_imu_gap_s > 0.0 && trail_s > cfg_.max_imu_gap_s)
                {
                    imu_silent_tail_ = true;
                }
            }
        }
        if (resumed_from_pause && has_wheel_ && paused_since_last_wheel_)
        {
            // Re-anchor unpaused wheel-state liveness deadline at resume so post-pause silence is caught.
            paused_since_last_wheel_       = false;
            reset_wheel_stamp_after_pause_ = true;
            last_wheel_recv_ns_            = cfg_.sim_clock_mode ? sim_ns : wall_ns;
        }
        else if (has_wheel_ && !paused_since_last_wheel_ && rel_sim_s >= cfg_.stall_warmup_sim_s)
        {
            const int64_t now_ref_ns = cfg_.sim_clock_mode ? sim_ns : wall_ns;
            if (now_ref_ns > last_wheel_recv_ns_)
            {
                const double trail_s = static_cast<double>(now_ref_ns - last_wheel_recv_ns_) * 1e-9;
                if (trail_s > steady_max_wheel_gap_s_) steady_max_wheel_gap_s_ = trail_s;
                if (cfg_.max_wheel_gap_s > 0.0 && trail_s > cfg_.max_wheel_gap_s)
                {
                    wheel_silent_tail_ = true;
                }
            }
        }
    }

    // Record an IMU sample leaving the bridge.
    // stamp_ns: outgoing sample timestamp (sim_ns in sim_clock_mode, monotonic capture ns in wall mode).
    // recv_clock_ns: bridge publish clock (latest_sim_ns in sim_clock_mode, steadyNowNs in wall mode).
    void onImuSample(int64_t stamp_ns, int64_t recv_clock_ns) noexcept
    {
        if (frozen_ || stamp_ns <= 0 || recv_clock_ns <= 0) return;
        if (!has_imu_)
        {
            has_imu_                     = true;
            last_imu_stamp_ns_           = stamp_ns;
            last_imu_recv_ns_            = recv_clock_ns;
            paused_since_last_imu_       = false;
            reset_imu_stamp_after_pause_ = false;
            imu_silent_tail_             = false;
            return;
        }
        if (stamp_ns < last_imu_stamp_ns_)
        {
            ++backward_sensor_stamps_;
        }
        if (paused_since_last_imu_)
        {
            last_imu_stamp_ns_           = stamp_ns;
            last_imu_recv_ns_            = recv_clock_ns;
            paused_since_last_imu_       = false;
            reset_imu_stamp_after_pause_ = false;
            imu_silent_tail_             = false;
            return;
        }

        const double dt_stamp_s = (!reset_imu_stamp_after_pause_ && stamp_ns > last_imu_stamp_ns_)
                                      ? static_cast<double>(stamp_ns - last_imu_stamp_ns_) * 1e-9
                                      : 0.0;
        const double dt_recv_s  = (recv_clock_ns > last_imu_recv_ns_)
                                      ? static_cast<double>(recv_clock_ns - last_imu_recv_ns_) * 1e-9
                                      : 0.0;
        const double gap_s      = std::max(dt_stamp_s, dt_recv_s);
        const bool   in_steady =
            has_first_clk_ && (static_cast<double>(last_sim_ns_ - first_sim_ns_) * 1e-9 >= cfg_.stall_warmup_sim_s);
        if (!in_steady)
        {
            if (gap_s > startup_max_imu_gap_s_) startup_max_imu_gap_s_ = gap_s;
        }
        else
        {
            if (gap_s > steady_max_imu_gap_s_) steady_max_imu_gap_s_ = gap_s;
            if (cfg_.max_imu_gap_s > 0.0 && gap_s > cfg_.max_imu_gap_s)
            {
                ++imu_dropped_gaps_;
            }
        }
        imu_silent_tail_             = false;
        reset_imu_stamp_after_pause_ = false;
        last_imu_stamp_ns_           = stamp_ns;
        last_imu_recv_ns_            = recv_clock_ns;
    }

    // Record a wheel-state sample leaving the bridge.
    // stamp_ns: outgoing sample timestamp (sim_ns in sim_clock_mode, steadyNowNs in wall mode).
    // recv_clock_ns: bridge publish clock (latest_sim_ns in sim_clock_mode, steadyNowNs in wall mode).
    void onWheelSample(int64_t stamp_ns, int64_t recv_clock_ns) noexcept
    {
        if (frozen_ || stamp_ns <= 0 || recv_clock_ns <= 0) return;
        if (!has_wheel_)
        {
            has_wheel_                     = true;
            last_wheel_stamp_ns_           = stamp_ns;
            last_wheel_recv_ns_            = recv_clock_ns;
            paused_since_last_wheel_       = false;
            reset_wheel_stamp_after_pause_ = false;
            wheel_silent_tail_             = false;
            return;
        }
        if (stamp_ns < last_wheel_stamp_ns_)
        {
            ++backward_sensor_stamps_;
        }
        if (paused_since_last_wheel_)
        {
            last_wheel_stamp_ns_           = stamp_ns;
            last_wheel_recv_ns_            = recv_clock_ns;
            paused_since_last_wheel_       = false;
            reset_wheel_stamp_after_pause_ = false;
            wheel_silent_tail_             = false;
            return;
        }

        const double dt_stamp_s = (!reset_wheel_stamp_after_pause_ && stamp_ns > last_wheel_stamp_ns_)
                                      ? static_cast<double>(stamp_ns - last_wheel_stamp_ns_) * 1e-9
                                      : 0.0;
        const double dt_recv_s  = (recv_clock_ns > last_wheel_recv_ns_)
                                      ? static_cast<double>(recv_clock_ns - last_wheel_recv_ns_) * 1e-9
                                      : 0.0;
        const double gap_s      = std::max(dt_stamp_s, dt_recv_s);
        const bool   in_steady =
            has_first_clk_ && (static_cast<double>(last_sim_ns_ - first_sim_ns_) * 1e-9 >= cfg_.stall_warmup_sim_s);
        if (!in_steady)
        {
            if (gap_s > startup_max_wheel_gap_s_) startup_max_wheel_gap_s_ = gap_s;
        }
        else
        {
            if (gap_s > steady_max_wheel_gap_s_) steady_max_wheel_gap_s_ = gap_s;
            if (cfg_.max_wheel_gap_s > 0.0 && gap_s > cfg_.max_wheel_gap_s)
            {
                ++wheel_dropped_gaps_;
            }
        }
        wheel_silent_tail_             = false;
        reset_wheel_stamp_after_pause_ = false;
        last_wheel_stamp_ns_           = stamp_ns;
        last_wheel_recv_ns_            = recv_clock_ns;
    }

    void onLidarScan(uint16_t sensor_id, int64_t stamp_ns, double nominal_period_s) noexcept
    {
        if (frozen_ || sensor_id >= 2u || stamp_ns <= 0) return;
        const int64_t prev = last_lidar_ns_[sensor_id];
        if (prev > 0)
        {
            if (stamp_ns < prev)
            {
                ++backward_sensor_stamps_;
            }
            else if (nominal_period_s > 0.0 && std::isfinite(nominal_period_s))
            {
                const double dt_s = static_cast<double>(stamp_ns - prev) * 1e-9;
                if (dt_s > cfg_.lidar_drop_factor * nominal_period_s)
                {
                    ++lidar_dropped_scans_;
                }
            }
        }
        last_lidar_ns_[sensor_id] = stamp_ns;
    }

    void onSensorStamp(int64_t stamp_ns, int64_t prev_stamp_ns) noexcept
    {
        if (frozen_) return;
        if (stamp_ns > 0 && prev_stamp_ns > 0 && stamp_ns < prev_stamp_ns)
        {
            ++backward_sensor_stamps_;
        }
    }

    void onCameraFrame(int64_t sim_now_ns, int64_t frame_sim_ns, bool sim_clock_mode) noexcept
    {
        if (frozen_ || !sim_clock_mode || sim_now_ns <= 0 || frame_sim_ns <= 0) return;
        const double age_ms = static_cast<double>(sim_now_ns - frame_sim_ns) * 1e-6;
        if (age_ms > cfg_.max_camera_age_sim_ms)
        {
            ++late_camera_frames_;
        }
    }

    void onDepthFrame(int64_t sim_now_ns, int64_t frame_sim_ns, bool sim_clock_mode) noexcept
    {
        if (frozen_ || !sim_clock_mode || sim_now_ns <= 0 || frame_sim_ns <= 0) return;
        const double age_ms = static_cast<double>(sim_now_ns - frame_sim_ns) * 1e-6;
        if (age_ms > cfg_.max_depth_age_sim_ms)
        {
            ++late_depth_frames_;
        }
    }

    SimRunHealthReport evaluate() const
    {
        SimRunHealthReport r{};
        r.target_rtf               = cfg_.target_rtf;
        r.max_allowed_rtf          = cfg_.max_allowed_rtf;
        r.startup_max_wall_stall_s = startup_max_wall_stall_s_;
        r.steady_max_wall_stall_s  = steady_max_wall_stall_s_;
        r.startup_max_imu_gap_s    = startup_max_imu_gap_s_;
        r.steady_max_imu_gap_s     = steady_max_imu_gap_s_;
        r.startup_max_wheel_gap_s  = startup_max_wheel_gap_s_;
        r.steady_max_wheel_gap_s   = steady_max_wheel_gap_s_;
        r.backward_clock_jumps     = backward_clock_jumps_;
        r.backward_sensor_stamps   = backward_sensor_stamps_;
        r.lidar_dropped_scans      = lidar_dropped_scans_;
        r.late_camera_frames       = late_camera_frames_;
        r.late_depth_frames        = late_depth_frames_;
        if (has_first_clk_ && last_sim_ns_ > first_sim_ns_)
        {
            r.sim_span_s = static_cast<double>(last_sim_ns_ - first_sim_ns_) * 1e-9;
        }
        const bool expect_imu_missing =
            cfg_.expect_imu && !has_imu_ && cfg_.max_imu_gap_s > 0.0 &&
            (r.sim_span_s >= cfg_.stall_warmup_sim_s + cfg_.max_imu_gap_s);
        if (expect_imu_missing)
        {
            const double missing_span_s = std::max(0.0, r.sim_span_s - cfg_.stall_warmup_sim_s);
            if (missing_span_s > r.steady_max_imu_gap_s) r.steady_max_imu_gap_s = missing_span_s;
        }
        r.imu_dropped_gaps = imu_dropped_gaps_ + ((imu_silent_tail_ || expect_imu_missing) ? 1u : 0u);
        const bool expect_wheels_missing =
            cfg_.expect_wheels && !has_wheel_ && cfg_.max_wheel_gap_s > 0.0 &&
            (r.sim_span_s >= cfg_.stall_warmup_sim_s + cfg_.max_wheel_gap_s);
        if (expect_wheels_missing)
        {
            const double missing_span_s = std::max(0.0, r.sim_span_s - cfg_.stall_warmup_sim_s);
            if (missing_span_s > r.steady_max_wheel_gap_s) r.steady_max_wheel_gap_s = missing_span_s;
        }
        r.wheel_dropped_gaps = wheel_dropped_gaps_ + ((wheel_silent_tail_ || expect_wheels_missing) ? 1u : 0u);
        if (has_steady_anchor_ && last_sim_ns_ > steady_sim0_ns_ && last_wall_ns_ > steady_wall0_ns_)
        {
            const int64_t active_wall_ns =
                std::max<int64_t>(1LL, (last_wall_ns_ - steady_wall0_ns_) - steady_paused_wall_ns_);
            r.achieved_rtf = static_cast<double>(last_sim_ns_ - steady_sim0_ns_) / static_cast<double>(active_wall_ns);
        }

        auto addReason = [&](const std::string &why) {
            if (!r.reasons.empty()) r.reasons.push_back(',');
            r.reasons.append(why);
            r.ok = false;
        };
        if (r.backward_clock_jumps > 0u) addReason("backward_clock");
        if (r.backward_sensor_stamps > 0u) addReason("backward_sensor");
        if (r.lidar_dropped_scans > 0u) addReason("lidar_dropped");
        if (r.imu_dropped_gaps > 0u) addReason("imu_dropped");
        if (r.wheel_dropped_gaps > 0u) addReason("wheel_dropped");
        if (r.steady_max_wall_stall_s > cfg_.max_steady_stall_wall_s) addReason("steady_clock_stall");
        if (r.late_camera_frames > 0u) addReason("late_camera");
        if (r.late_depth_frames > 0u) addReason("late_depth");
        if (!cfg_.sim_clock_mode && cfg_.target_rtf > 0.0 && r.sim_span_s >= cfg_.min_eval_sim_span_s &&
            r.achieved_rtf > 0.0 && r.achieved_rtf < cfg_.min_rtf_ratio * cfg_.target_rtf)
        {
            addReason("rtf_below_target");
        }
        if (cfg_.max_allowed_rtf > 0.0)
        {
            const bool target_over = (cfg_.target_rtf > cfg_.max_allowed_rtf + 1e-6);
            const bool achieved_over = (r.sim_span_s >= cfg_.min_eval_sim_span_s &&
                                        r.achieved_rtf > cfg_.max_allowed_rtf * cfg_.max_rtf_ratio);
            if (target_over || achieved_over)
            {
                addReason("rtf_above_proven");
            }
        }
        return r;
    }

private:
    SimRunHealthConfig cfg_{};
    bool               frozen_                      = false;
    bool               has_first_clk_               = false;
    int64_t            first_sim_ns_                = 0;
    int64_t            last_sim_ns_                 = 0;
    int64_t            last_wall_ns_                = 0;
    bool               paused_since_last_clk_       = false;
    int64_t            pause_start_wall_ns_         = 0;
    bool               has_steady_anchor_           = false;
    int64_t            steady_sim0_ns_              = 0;
    int64_t            steady_wall0_ns_             = 0;
    int64_t            steady_paused_wall_ns_       = 0;
    double             startup_max_wall_stall_s_    = 0.0;
    double             steady_max_wall_stall_s_     = 0.0;
    double             startup_max_imu_gap_s_         = 0.0;
    double             steady_max_imu_gap_s_          = 0.0;
    double             startup_max_wheel_gap_s_       = 0.0;
    double             steady_max_wheel_gap_s_        = 0.0;
    uint64_t           backward_clock_jumps_          = 0u;
    uint64_t           backward_sensor_stamps_        = 0u;
    uint64_t           lidar_dropped_scans_           = 0u;
    uint64_t           imu_dropped_gaps_              = 0u;
    uint64_t           wheel_dropped_gaps_            = 0u;
    uint64_t           late_camera_frames_            = 0u;
    uint64_t           late_depth_frames_             = 0u;
    int64_t            last_lidar_ns_[2]{0, 0};
    int64_t            last_lidar_period_ns_[2]{0, 0};
    bool               has_imu_                       = false;
    int64_t            last_imu_stamp_ns_             = 0;
    int64_t            last_imu_recv_ns_              = 0;
    bool               paused_since_last_imu_         = false;
    bool               reset_imu_stamp_after_pause_   = false;
    bool               imu_silent_tail_               = false;
    bool               has_wheel_                     = false;
    int64_t            last_wheel_stamp_ns_           = 0;
    int64_t            last_wheel_recv_ns_            = 0;
    bool               paused_since_last_wheel_       = false;
    bool               reset_wheel_stamp_after_pause_ = false;
    bool               wheel_silent_tail_             = false;
};

}  // namespace gazebo_sim
