#pragma once

// Pure C++17, ROS-free and Gazebo-free camera delivery pacing policy for CameraRelay.
// Models two opt-in physical camera pipeline effects observed on real Smart-Cart (2026-12-30):
//   1. Variable effective FPS throttling in simulated time (e.g. 11..15 Hz real detector camera cadence),
//   2. Time-varying extra capture-to-delivery latency (e.g. +20..50 ms USB/ISP/buffer jitter).
// Default (all zeros) is a 100% pass-through preserving legacy behavior bit-identically.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace gazebo_sim
{

struct CameraDeliveryConfig
{
    double   rate_min_hz         = 0.0;  ///< 0 = disabled (pass all frames); otherwise min emitted FPS
    double   rate_max_hz         = 0.0;  ///< 0 = disabled; otherwise max emitted FPS (>= rate_min_hz)
    double   extra_latency_min_s = 0.0;  ///< Extra random delivery latency lower bound [s], >= 0
    double   extra_latency_max_s = 0.0;  ///< Extra random delivery latency upper bound [s], >= min
    uint32_t seed                = 0u;   ///< Deterministic PRNG seed (0 -> fixed default stream)
};

inline bool validateCameraDeliveryConfig(const CameraDeliveryConfig &cfg, std::string &why)
{
    why.clear();
    if (!std::isfinite(cfg.rate_min_hz) || !std::isfinite(cfg.rate_max_hz) ||
        cfg.rate_min_hz < 0.0 || cfg.rate_max_hz < 0.0)
    {
        why = "camera rate_min_hz/rate_max_hz must be finite and >= 0";
        return false;
    }
    if ((cfg.rate_min_hz > 0.0) != (cfg.rate_max_hz > 0.0))
    {
        why = "camera rate_min_hz and rate_max_hz must either both be 0 or both > 0";
        return false;
    }
    if (cfg.rate_min_hz > 0.0 && (cfg.rate_max_hz < cfg.rate_min_hz || cfg.rate_min_hz < 0.5 || cfg.rate_max_hz > 240.0))
    {
        why = "camera [rate_min_hz, rate_max_hz] must satisfy 0.5 <= min <= max <= 240";
        return false;
    }
    if (!std::isfinite(cfg.extra_latency_min_s) || !std::isfinite(cfg.extra_latency_max_s) ||
        cfg.extra_latency_min_s < 0.0 || cfg.extra_latency_max_s < cfg.extra_latency_min_s ||
        cfg.extra_latency_max_s > 0.25)
    {
        why = "camera extra_latency_[min,max]_s must satisfy 0 <= min <= max <= 0.25";
        return false;
    }
    return true;
}

class CameraDeliveryPolicy
{
public:
    bool configure(const CameraDeliveryConfig &cfg, uint16_t sensor_id, std::string &why)
    {
        if (!validateCameraDeliveryConfig(cfg, why)) return false;
        cfg_       = cfg;
        sensor_id_ = sensor_id;
        reset();
        return true;
    }

    void reset() noexcept
    {
        const uint64_t base_seed = (cfg_.seed != 0u) ? static_cast<uint64_t>(cfg_.seed) : 0x51A7C4A7ULL;
        rng_state_ = splitmix64(base_seed ^ (static_cast<uint64_t>(sensor_id_ + 1u) * 0x9E3779B97F4A7C15ULL));
        if (rng_state_ == 0u) rng_state_ = 0x6D2B79F5B5AD4ECDuLL;
        lat_rng_state_ = splitmix64(rng_state_ ^ 0xD1B54A32D192ED03ULL);
        if (lat_rng_state_ == 0u) lat_rng_state_ = 0x94D049BB133111EBuLL;
        has_prev_sim_    = false;
        prev_sim_ns_     = 0;
        phase_           = 0.0;
        ou_z_            = 0.0;
        dropped_frames_  = 0u;
        accepted_frames_ = 0u;
    }

    bool rateThrottleEnabled() const noexcept { return cfg_.rate_min_hz > 0.0 && cfg_.rate_max_hz >= cfg_.rate_min_hz; }
    bool extraLatencyEnabled() const noexcept { return cfg_.extra_latency_max_s > 0.0; }
    uint64_t droppedFrames() const noexcept { return dropped_frames_; }
    uint64_t acceptedFrames() const noexcept { return accepted_frames_; }

    // Decide whether a rendered frame at frame_sim_ns should be emitted under the continuous-time
    // phase-accumulator (NCO) rate gate:
    //   - When rate_min == rate_max: exact constant-rate even Bresenham spacing (zero tick bias).
    //   - When rate_max > rate_min: correlated OU-mapped uniform rate in [rate_min, rate_max]
    //     (tau = 1.5 s) integrated in simulated time so E[FPS] == median == (min + max) / 2
    //     with realistic multi-second slow windows (e.g. [6, 19] -> 12.5 Hz middle, 8.0 Hz p10).
    bool shouldAcceptFrame(int64_t frame_sim_ns) noexcept
    {
        if (!rateThrottleEnabled() || frame_sim_ns <= 0)
        {
            ++accepted_frames_;
            return true;
        }
        // Reset cleanly if simulation time jumped backward (world reset).
        if (has_prev_sim_ && frame_sim_ns < prev_sim_ns_)
        {
            has_prev_sim_ = false;
            phase_        = 0.0;
            ou_z_         = 0.0;
        }
        if (!has_prev_sim_)
        {
            has_prev_sim_ = true;
            prev_sim_ns_  = frame_sim_ns;
            phase_        = 0.0;
            ++accepted_frames_;
            return true;
        }

        // Clamp large pause gaps so resuming never triggers a catch-up burst.
        const double raw_dt_s = static_cast<double>(frame_sim_ns - prev_sim_ns_) * 1e-9;
        prev_sim_ns_          = frame_sim_ns;
        const double dt_s     = std::clamp(raw_dt_s, 0.0, 0.25);

        double rate_hz = cfg_.rate_min_hz;
        if (cfg_.rate_max_hz > cfg_.rate_min_hz + 1e-9 && dt_s > 0.0)
        {
            constexpr double kCorrTauS = 0.6;
            const double     a         = std::exp(-dt_s / kCorrTauS);
            const double     innov_sd  = std::sqrt(std::max(0.0, 1.0 - a * a));
            ou_z_                      = a * ou_z_ + innov_sd * nextNormal01();
            const double u             = 0.5 * (1.0 + std::erf(ou_z_ * 0.7071067811865475244));
            rate_hz                    = cfg_.rate_min_hz + u * (cfg_.rate_max_hz - cfg_.rate_min_hz);
        }

        phase_ += rate_hz * dt_s;
        if (phase_ + 1e-9 < 1.0)
        {
            ++dropped_frames_;
            return false;
        }
        phase_ -= 1.0;
        if (phase_ >= 1.0) phase_ = std::fmod(phase_, 1.0);
        if (phase_ < 0.0) phase_ = 0.0;
        ++accepted_frames_;
        return true;
    }

    // Return total target capture-to-delivery latency [ns] for the current accepted frame.
    int64_t sampleTotalLatencyNs(int64_t base_latency_ns) noexcept
    {
        const int64_t base = std::max<int64_t>(0LL, base_latency_ns);
        if (!extraLatencyEnabled()) return base;
        const double u = nextUniform01(lat_rng_state_);
        const double extra_s =
            cfg_.extra_latency_min_s + u * (cfg_.extra_latency_max_s - cfg_.extra_latency_min_s);
        const int64_t extra_ns = static_cast<int64_t>(std::llround(extra_s * 1e9));
        return std::min<int64_t>(base + std::max<int64_t>(0LL, extra_ns), 400000000LL);
    }

private:
    static uint64_t splitmix64(uint64_t x) noexcept
    {
        x += 0x9E3779B97F4A7C15ULL;
        x = (x ^ (x >> 30u)) * 0xBF58476D1CE4E5B9ULL;
        x = (x ^ (x >> 27u)) * 0x94D049BB133111EBULL;
        return x ^ (x >> 31u);
    }

    static double nextUniform01(uint64_t &state) noexcept
    {
        uint64_t x = state;
        x ^= x >> 12u;
        x ^= x << 25u;
        x ^= x >> 27u;
        state            = x;
        const uint64_t r = x * 0x2545F4914F6CDD1DULL;
        return static_cast<double>(r >> 11u) * (1.0 / 9007199254740992.0);
    }

    double nextNormal01() noexcept
    {
        constexpr double kTwoPi = 6.28318530717958647692;
        const double     u1     = std::max(1e-12, nextUniform01(rng_state_));
        const double     u2     = nextUniform01(rng_state_);
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
    }

    CameraDeliveryConfig cfg_{};
    uint16_t             sensor_id_       = 0u;
    uint64_t             rng_state_       = 0x6D2B79F5B5AD4ECDULL;
    uint64_t             lat_rng_state_   = 0x94D049BB133111EBULL;
    bool                 has_prev_sim_    = false;
    int64_t              prev_sim_ns_     = 0;
    double               phase_           = 0.0;
    double               ou_z_            = 0.0;
    uint64_t             dropped_frames_  = 0u;
    uint64_t             accepted_frames_ = 0u;
};

}  // namespace gazebo_sim
