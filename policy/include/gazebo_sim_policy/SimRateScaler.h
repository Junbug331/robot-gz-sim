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

// Preserve static gravity (+g along +z_world rotated into IMU frame via world_q_imu) unchanged,
// and scale the dynamic linear-acceleration part by r^2 so dv = a_lin * dt_host^2 matches physics.
// When orientation_valid is false (e.g. raw 6-axis inverted/tilted IMU), return imu_accel_vec
// unchanged instead of assuming an upright +Z gravity vector.
inline std::array<double, 3> scaleAccelForHostClock(const std::array<double, 3> &imu_accel_vec,
                                                    const std::array<double, 4> &world_q_imu,
                                                    bool                         orientation_valid,
                                                    double                       rate,
                                                    double                       gravity_mps2 = 9.80665)
{
    const double r = sanitizeSimRate(rate);
    if (r == 1.0 || !orientation_valid) return imu_accel_vec;

    const double qx = world_q_imu[0];
    const double qy = world_q_imu[1];
    const double qz = world_q_imu[2];
    const double qw = world_q_imu[3];
    const double n2 = qx * qx + qy * qy + qz * qz + qw * qw;
    if (!std::isfinite(n2) || n2 <= 1e-9) return imu_accel_vec;

    const double inv = 1.0 / n2;
    // imu_g_vec = world_R_imu^T * (0, 0, +g)^T:
    //   r20 = 2*(qx*qz - qw*qy), r21 = 2*(qy*qz + qw*qx), r22 = 1 - 2*(qx*qx + qy*qy).
    const std::array<double, 3> imu_g_vec{
        2.0 * (qx * qz - qw * qy) * inv * gravity_mps2,
        2.0 * (qy * qz + qw * qx) * inv * gravity_mps2,
        (1.0 - 2.0 * (qx * qx + qy * qy) * inv) * gravity_mps2,
    };

    const double r2 = r * r;
    return {
        imu_g_vec[0] + (imu_accel_vec[0] - imu_g_vec[0]) * r2,
        imu_g_vec[1] + (imu_accel_vec[1] - imu_g_vec[1]) * r2,
        imu_g_vec[2] + (imu_accel_vec[2] - imu_g_vec[2]) * r2,
    };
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
