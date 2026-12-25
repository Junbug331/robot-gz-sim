#pragma once

// Pure-math, ROS-free and Gazebo-free simulator-to-host rate estimator and sensor rate scaler.
// Keeps every wire timestamp on host CLOCK_MONOTONIC while scaling simulated sensor rates
// (gyro, wheel velocity, linear acceleration, LiDAR sweep offsets) by r = d_sim / d_host so
// host-clock integration in downstream consumers agrees with simulated physics truth.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace gazebo_sim
{

struct SimRateConfig
{
    int64_t window_ns   = 100000000LL;  // Sliding smoothing window in host nanoseconds (~100 ms).
    int64_t min_span_ns = 20000000LL;   // Minimum host span before updating ratio (20 ms).
    double  min_rate    = 0.3;          // Lower bound for r = d_sim / d_host.
    double  max_rate    = 1.2;          // Upper bound for r = d_sim / d_host.
    double  gravity_mps2 = 9.80665;     // Standard gravity magnitude [m/s^2] preserved in accel scaling.
};

enum class SimRateAnomaly : uint8_t
{
    None = 0,
    Paused,
    ClockReset,
    NonMonotonicHost,
};

struct SimRateUpdate
{
    double         rate         = 1.0;
    SimRateAnomaly anomaly      = SimRateAnomaly::None;
    bool           should_log   = false;  // True once per distinct anomaly episode.
    std::string    log_message;
};

class SimRateEstimator
{
public:
    SimRateEstimator() = default;
    explicit SimRateEstimator(const SimRateConfig &cfg) : cfg_(cfg) {}

    void reset()
    {
        window_.clear();
        has_last_      = false;
        last_sim_ns_   = 0;
        last_host_ns_  = 0;
        last_good_r_   = 1.0;
        paused_logged_ = false;
    }

    double rate() const { return last_good_r_; }
    bool   hasSamples() const { return has_last_; }

    SimRateUpdate update(int64_t sim_ns, int64_t host_ns)
    {
        SimRateUpdate res;
        res.rate = last_good_r_;

        if (sim_ns < 0 || host_ns <= 0)
        {
            res.anomaly     = SimRateAnomaly::NonMonotonicHost;
            res.should_log  = true;
            res.log_message = "invalid clock sample (sim_ns=" + std::to_string(sim_ns) +
                              ", host_ns=" + std::to_string(host_ns) + "); holding r=" +
                              std::to_string(last_good_r_);
            return res;
        }

        if (!has_last_)
        {
            has_last_      = true;
            last_sim_ns_   = sim_ns;
            last_host_ns_  = host_ns;
            paused_logged_ = false;
            window_.push_back({sim_ns, host_ns});
            return res;
        }

        if (host_ns <= last_host_ns_)
        {
            res.anomaly     = SimRateAnomaly::NonMonotonicHost;
            res.should_log  = true;
            res.log_message = "host clock did not advance; holding r=" + std::to_string(last_good_r_);
            return res;
        }

        if (sim_ns < last_sim_ns_)
        {
            // World reset or backward clock jump: clear history, hold last good r, log once.
            window_.clear();
            last_sim_ns_    = sim_ns;
            last_host_ns_   = host_ns;
            paused_logged_  = false;
            window_.push_back({sim_ns, host_ns});
            res.anomaly     = SimRateAnomaly::ClockReset;
            res.should_log  = true;
            res.log_message = "sim clock stepped backward (world reset); resetting window and holding r=" +
                              std::to_string(last_good_r_);
            return res;
        }

        if (sim_ns == last_sim_ns_)
        {
            // Simulator paused: hold last good r, log once per pause episode, reset window so resume is clean.
            window_.clear();
            last_host_ns_  = host_ns;
            window_.push_back({sim_ns, host_ns});
            res.anomaly    = SimRateAnomaly::Paused;
            if (!paused_logged_)
            {
                paused_logged_  = true;
                res.should_log  = true;
                res.log_message = "sim clock paused (d_sim=0); holding r=" + std::to_string(last_good_r_);
            }
            return res;
        }

        paused_logged_ = false;
        last_sim_ns_   = sim_ns;
        last_host_ns_  = host_ns;
        window_.push_back({sim_ns, host_ns});

        // Keep one sample at or just before (host_ns - window_ns) so the window span is ~window_ns.
        const int64_t cutoff = host_ns - std::max<int64_t>(1, cfg_.window_ns);
        while (window_.size() >= 2u && window_[1].host_ns <= cutoff)
        {
            window_.pop_front();
        }

        const int64_t d_host = host_ns - window_.front().host_ns;
        const int64_t d_sim  = sim_ns - window_.front().sim_ns;
        if (d_host >= cfg_.min_span_ns && d_sim > 0)
        {
            const double raw_r = static_cast<double>(d_sim) / static_cast<double>(d_host);
            if (std::isfinite(raw_r))
            {
                const double clamped = std::clamp(raw_r, cfg_.min_rate, cfg_.max_rate);
                // Preserve exact 1.0 when sim and host advance identically.
                last_good_r_ = (std::abs(clamped - 1.0) <= 1e-9) ? 1.0 : clamped;
            }
        }
        res.rate = last_good_r_;
        return res;
    }

private:
    struct Sample
    {
        int64_t sim_ns  = 0;
        int64_t host_ns = 0;
    };

    SimRateConfig      cfg_{};
    std::deque<Sample> window_;
    bool               has_last_      = false;
    int64_t            last_sim_ns_   = 0;
    int64_t            last_host_ns_  = 0;
    double             last_good_r_   = 1.0;
    bool               paused_logged_ = false;
};

inline double sanitizeSimRate(double r, double min_r = 0.3, double max_r = 1.2)
{
    if (!std::isfinite(r) || r <= 0.0) return 1.0;
    const double c = std::clamp(r, min_r, max_r);
    return (std::abs(c - 1.0) <= 1e-9) ? 1.0 : c;
}

inline std::array<double, 3> scaleGyroForHostClock(const std::array<double, 3> &gyro_rad_s, double rate)
{
    const double r = sanitizeSimRate(rate);
    if (r == 1.0) return gyro_rad_s;
    return {gyro_rad_s[0] * r, gyro_rad_s[1] * r, gyro_rad_s[2] * r};
}

inline double scaleWheelVelForHostClock(double vel_rad_s, double rate)
{
    const double r = sanitizeSimRate(rate);
    if (r == 1.0) return vel_rad_s;
    return vel_rad_s * r;
}

inline std::array<double, 3> rotateVecByUnitQuat(const std::array<double, 4> &q_xyzw,
                                                 const std::array<double, 3> &v)
{
    const double qx = q_xyzw[0];
    const double qy = q_xyzw[1];
    const double qz = q_xyzw[2];
    const double qw = q_xyzw[3];
    const double tx = 2.0 * (qy * v[2] - qz * v[1]);
    const double ty = 2.0 * (qz * v[0] - qx * v[2]);
    const double tz = 2.0 * (qx * v[1] - qy * v[0]);
    return {
        v[0] + qw * tx + (qy * tz - qz * ty),
        v[1] + qw * ty + (qz * tx - qx * tz),
        v[2] + qw * tz + (qx * ty - qy * tx),
    };
}

struct RefGravityLockState
{
    bool                  locked           = false;
    std::array<double, 3> ref_gravity_mps2 = {0.0, 0.0, 9.80665};
    bool                  window_active    = false;
    int64_t               window_start_ns  = 0;
    int64_t               last_sample_ns   = 0;
    uint32_t              sample_count     = 0u;
    std::array<double, 3> sum_ref_a        = {0.0, 0.0, 0.0};
    std::array<double, 3> min_ref_a        = {0.0, 0.0, 0.0};
    std::array<double, 3> max_ref_a        = {0.0, 0.0, 0.0};

    void clearWindow()
    {
        window_active   = false;
        window_start_ns = 0;
        last_sample_ns  = 0;
        sample_count    = 0u;
        sum_ref_a       = {0.0, 0.0, 0.0};
        min_ref_a       = {0.0, 0.0, 0.0};
        max_ref_a       = {0.0, 0.0, 0.0};
    }

    void reset(double gravity_mps2 = 9.80665)
    {
        locked           = false;
        ref_gravity_mps2 = {0.0, 0.0, gravity_mps2};
        clearWindow();
    }
};

// Resolves the constant gravity specific-force vector expressed in the IMU sensor's orientation
// reference frame (`ref`). Supports both world-referenced (ENU) and Gazebo spawn-relative
// (`ref = imu_spawn`) orientations on arbitrarily mounted (inverted/tilted) IMUs.
// Locks only after a sustained rest window (>= 0.5 s simulated time, >= 5 samples, |gyro| < 0.05 rad/s,
// | ||a|| - g | < 0.15 m/s^2, and every axis within 0.05 m/s^2 across the window) so single-sample
// spawn-settling impulses cannot permanently corrupt the locked gravity direction.
inline std::array<double, 3> resolveRefGravityForRateScale(const std::array<double, 3> &imu_accel_vec,
                                                           const std::array<double, 3> &imu_gyro_vec,
                                                           const std::array<double, 4> &ref_q_imu,
                                                           bool                         orientation_valid,
                                                           int64_t                      sample_time_ns,
                                                           RefGravityLockState         &state,
                                                           double                       gravity_mps2 = 9.80665)
{
    if (state.locked) return state.ref_gravity_mps2;
    const std::array<double, 3> default_g{0.0, 0.0, gravity_mps2};
    if (!orientation_valid)
    {
        state.clearWindow();
        return default_g;
    }

    const double n2 = ref_q_imu[0] * ref_q_imu[0] + ref_q_imu[1] * ref_q_imu[1] +
                      ref_q_imu[2] * ref_q_imu[2] + ref_q_imu[3] * ref_q_imu[3];
    if (!std::isfinite(n2) || n2 <= 1e-9)
    {
        state.clearWindow();
        return default_g;
    }
    const double                inv_n = 1.0 / std::sqrt(n2);
    const std::array<double, 4> q_unit{
        ref_q_imu[0] * inv_n, ref_q_imu[1] * inv_n, ref_q_imu[2] * inv_n, ref_q_imu[3] * inv_n};

    const double a_norm = std::sqrt(imu_accel_vec[0] * imu_accel_vec[0] +
                                    imu_accel_vec[1] * imu_accel_vec[1] +
                                    imu_accel_vec[2] * imu_accel_vec[2]);
    const double g_norm = std::sqrt(imu_gyro_vec[0] * imu_gyro_vec[0] +
                                    imu_gyro_vec[1] * imu_gyro_vec[1] +
                                    imu_gyro_vec[2] * imu_gyro_vec[2]);
    if (!std::isfinite(a_norm) || a_norm <= 1e-6)
    {
        state.clearWindow();
        return default_g;
    }

    const std::array<double, 3> ref_a_vec = rotateVecByUnitQuat(q_unit, imu_accel_vec);
    const bool                  is_stationary =
        sample_time_ns > 0 && std::isfinite(g_norm) && g_norm < 0.05 && std::abs(a_norm - gravity_mps2) < 0.15;

    constexpr int64_t  kMinRestDurationNs = 500000000LL;  // 0.5 s sustained rest required before locking.
    constexpr int64_t  kMaxSampleGapNs    = 250000000LL;  // Restart window if samples gap > 0.25 s.
    constexpr uint32_t kMinRestSamples    = 5u;
    constexpr double   kMaxAxisSpreadMps2 = 0.05;

    if (!is_stationary)
    {
        state.clearWindow();
    }
    else
    {
        auto start_window = [&]() {
            state.window_active   = true;
            state.window_start_ns = sample_time_ns;
            state.last_sample_ns  = sample_time_ns;
            state.sample_count    = 1u;
            state.sum_ref_a       = ref_a_vec;
            state.min_ref_a       = ref_a_vec;
            state.max_ref_a       = ref_a_vec;
        };

        if (!state.window_active || sample_time_ns <= state.last_sample_ns ||
            (sample_time_ns - state.last_sample_ns) > kMaxSampleGapNs)
        {
            start_window();
        }
        else
        {
            const std::array<double, 3> cand_min{
                std::min(state.min_ref_a[0], ref_a_vec[0]),
                std::min(state.min_ref_a[1], ref_a_vec[1]),
                std::min(state.min_ref_a[2], ref_a_vec[2]),
            };
            const std::array<double, 3> cand_max{
                std::max(state.max_ref_a[0], ref_a_vec[0]),
                std::max(state.max_ref_a[1], ref_a_vec[1]),
                std::max(state.max_ref_a[2], ref_a_vec[2]),
            };
            const bool within_spread = (cand_max[0] - cand_min[0]) <= kMaxAxisSpreadMps2 &&
                                       (cand_max[1] - cand_min[1]) <= kMaxAxisSpreadMps2 &&
                                       (cand_max[2] - cand_min[2]) <= kMaxAxisSpreadMps2;
            if (!within_spread)
            {
                start_window();
            }
            else
            {
                state.min_ref_a      = cand_min;
                state.max_ref_a      = cand_max;
                state.sum_ref_a[0]  += ref_a_vec[0];
                state.sum_ref_a[1]  += ref_a_vec[1];
                state.sum_ref_a[2]  += ref_a_vec[2];
                state.sample_count  += 1u;
                state.last_sample_ns = sample_time_ns;

                if (state.sample_count >= kMinRestSamples &&
                    (sample_time_ns - state.window_start_ns) >= kMinRestDurationNs)
                {
                    const double                inv_cnt = 1.0 / static_cast<double>(state.sample_count);
                    const std::array<double, 3> mean_ref_a{
                        state.sum_ref_a[0] * inv_cnt,
                        state.sum_ref_a[1] * inv_cnt,
                        state.sum_ref_a[2] * inv_cnt,
                    };
                    const double mean_norm = std::sqrt(mean_ref_a[0] * mean_ref_a[0] +
                                                       mean_ref_a[1] * mean_ref_a[1] +
                                                       mean_ref_a[2] * mean_ref_a[2]);
                    if (std::isfinite(mean_norm) && mean_norm > 1e-6)
                    {
                        const double scale     = gravity_mps2 / mean_norm;
                        state.ref_gravity_mps2 = {
                            mean_ref_a[0] * scale,
                            mean_ref_a[1] * scale,
                            mean_ref_a[2] * scale,
                        };
                        state.locked = true;
                        state.clearWindow();
                        return state.ref_gravity_mps2;
                    }
                    state.clearWindow();
                }
            }
        }
    }

    // Unlocked sample (during initial rest window or motion): if rotated accel already aligns
    // with +Z_world, use world +Z without locking linear acceleration into gravity; otherwise
    // (inverted/steeply tilted mount) use the instantaneous direction without locking it.
    const double cos_up = ref_a_vec[2] / a_norm;
    if (cos_up > 0.90) return default_g;
    const double scale = gravity_mps2 / a_norm;
    return {ref_a_vec[0] * scale, ref_a_vec[1] * scale, ref_a_vec[2] * scale};
}

// Preserve static gravity (ref_gravity_mps2 rotated into IMU frame via ref_q_imu^T) unchanged,
// and scale the dynamic linear-acceleration part by r^2 so dv = a_lin * dt_host^2 matches physics.
// When orientation_valid is false (e.g. raw 6-axis inverted/tilted IMU), return imu_accel_vec
// unchanged instead of assuming an upright +Z gravity vector.
inline std::array<double, 3> scaleAccelForHostClockWithRefGravity(const std::array<double, 3> &imu_accel_vec,
                                                                  const std::array<double, 4> &ref_q_imu,
                                                                  bool                         orientation_valid,
                                                                  double                       rate,
                                                                  const std::array<double, 3> &ref_gravity_mps2)
{
    const double r = sanitizeSimRate(rate);
    if (r == 1.0 || !orientation_valid) return imu_accel_vec;

    const double qx = ref_q_imu[0];
    const double qy = ref_q_imu[1];
    const double qz = ref_q_imu[2];
    const double qw = ref_q_imu[3];
    const double n2 = qx * qx + qy * qy + qz * qz + qw * qw;
    if (!std::isfinite(n2) || n2 <= 1e-9) return imu_accel_vec;

    const double                inv_n = 1.0 / std::sqrt(n2);
    const std::array<double, 4> q_inv{-qx * inv_n, -qy * inv_n, -qz * inv_n, qw * inv_n};
    const std::array<double, 3> imu_g_vec = rotateVecByUnitQuat(q_inv, ref_gravity_mps2);

    const double r2 = r * r;
    return {
        imu_g_vec[0] + (imu_accel_vec[0] - imu_g_vec[0]) * r2,
        imu_g_vec[1] + (imu_accel_vec[1] - imu_g_vec[1]) * r2,
        imu_g_vec[2] + (imu_accel_vec[2] - imu_g_vec[2]) * r2,
    };
}

inline std::array<double, 3> scaleAccelForHostClock(const std::array<double, 3> &imu_accel_vec,
                                                    const std::array<double, 4> &world_q_imu,
                                                    bool                         orientation_valid,
                                                    double                       rate,
                                                    double                       gravity_mps2 = 9.80665)
{
    return scaleAccelForHostClockWithRefGravity(
        imu_accel_vec, world_q_imu, orientation_valid, rate, {0.0, 0.0, gravity_mps2});
}

inline int64_t scaleScanDurationNsForHostClock(int64_t sim_dur_ns, double rate)
{
    if (sim_dur_ns <= 0) return 0;
    const double r = sanitizeSimRate(rate);
    if (r == 1.0) return sim_dur_ns;
    return static_cast<int64_t>(std::llround(static_cast<double>(sim_dur_ns) / r));
}

inline void scaleBeamTimeOffsetsUsForHostClock(std::vector<int32_t> &offsets_us, double rate)
{
    const double r = sanitizeSimRate(rate);
    if (r == 1.0) return;
    for (int32_t &off : offsets_us)
    {
        off = static_cast<int32_t>(std::llround(static_cast<double>(off) / r));
    }
}

}  // namespace gazebo_sim
