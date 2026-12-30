#pragma once

// Pure C++17, ROS-free and Gazebo-free sporadic sensor readout hiccup / dropout model.
// Models brief Poisson-arrival transport or serial read stalls with bounded uniform duration
// in [min_duration_s, max_duration_s]. When rate_hz <= 0.0, takes an O(1) fast path with
// zero RNG draws and zero state mutation.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>

namespace gazebo_sim
{

struct SporadicDropoutConfig
{
    double   rate_hz        = 0.0;          // Poisson arrival rate [Hz] (<= 0 disables)
    double   min_duration_s = 0.15;         // Minimum dropout duration [s]
    double   max_duration_s = 0.27;         // Maximum dropout duration [s]
    uint32_t seed           = 0x53445250u;  // Deterministic RNG seed
};

inline bool validateSporadicDropoutConfig(const SporadicDropoutConfig &cfg, std::string &why)
{
    if (!std::isfinite(cfg.rate_hz) || cfg.rate_hz < 0.0 || cfg.rate_hz > 100.0)
    {
        why = "rate_hz must be finite in [0.0, 100.0]";
        return false;
    }
    if (!std::isfinite(cfg.min_duration_s) || cfg.min_duration_s < 0.0 || cfg.min_duration_s > 60.0)
    {
        why = "min_duration_s must be finite in [0.0, 60.0]";
        return false;
    }
    if (!std::isfinite(cfg.max_duration_s) || cfg.max_duration_s < cfg.min_duration_s || cfg.max_duration_s > 60.0)
    {
        why = "max_duration_s must be finite in [min_duration_s, 60.0]";
        return false;
    }
    if (cfg.rate_hz > 0.0 && cfg.max_duration_s <= 0.0)
    {
        why = "max_duration_s must be > 0 when rate_hz > 0";
        return false;
    }
    return true;
}

class SporadicDropoutModel
{
public:
    static constexpr double kMaxStepDiscontinuityS = 5.0;

    SporadicDropoutModel() = default;

    bool configure(const SporadicDropoutConfig &cfg, std::string &why)
    {
        if (!validateSporadicDropoutConfig(cfg, why)) return false;
        cfg_ = cfg;
        reset();
        return true;
    }

    void reset() noexcept
    {
        active_         = false;
        remaining_s_    = 0.0;
        has_last_t_     = false;
        last_t_s_       = 0.0;
        rng_draw_count_ = 0u;
        event_count_    = 0u;
        rng_.seed(cfg_.seed);
    }

    bool                         enabled() const noexcept { return cfg_.rate_hz > 0.0; }
    bool                         active() const noexcept { return active_; }
    double                       remainingS() const noexcept { return remaining_s_; }
    uint64_t                     rngDrawCount() const noexcept { return rng_draw_count_; }
    uint64_t                     eventCount() const noexcept { return event_count_; }
    const SporadicDropoutConfig &config() const noexcept { return cfg_; }

    // Advance by a positive time step dt_s [s]. Returns true while a dropout hiccup is active.
    // Clears any active hiccup cleanly on negative/non-finite/large-discontinuity dt_s.
    bool stepDt(double dt_s) noexcept
    {
        if (cfg_.rate_hz <= 0.0) return false;
        if (!std::isfinite(dt_s) || dt_s < 0.0 || dt_s > kMaxStepDiscontinuityS)
        {
            active_      = false;
            remaining_s_ = 0.0;
            return false;
        }
        if (dt_s == 0.0) return active_;

        if (active_)
        {
            remaining_s_ -= dt_s;
            if (remaining_s_ > 0.0) return true;
            active_      = false;
            remaining_s_ = 0.0;
            return false;
        }

        const double p = -std::expm1(-cfg_.rate_hz * dt_s);
        if (drawUniform01() < p)
        {
            double dur = cfg_.min_duration_s;
            if (cfg_.max_duration_s > cfg_.min_duration_s)
            {
                dur += drawUniform01() * (cfg_.max_duration_s - cfg_.min_duration_s);
            }
            if (dur > 0.0)
            {
                active_      = true;
                remaining_s_ = dur;
                ++event_count_;
                return true;
            }
        }
        return false;
    }

    // Advance using absolute simulation timestamp [s]; detects backward jumps and large discontinuities.
    bool stepAtTime(double sim_time_s) noexcept
    {
        if (cfg_.rate_hz <= 0.0) return false;
        if (!std::isfinite(sim_time_s) || sim_time_s < 0.0)
        {
            active_      = false;
            remaining_s_ = 0.0;
            has_last_t_  = false;
            return false;
        }
        if (!has_last_t_)
        {
            last_t_s_   = sim_time_s;
            has_last_t_ = true;
            return false;
        }
        const double dt_s = sim_time_s - last_t_s_;
        last_t_s_         = sim_time_s;
        return stepDt(dt_s);
    }

    bool stepSimNs(int64_t sim_ns) noexcept
    {
        if (cfg_.rate_hz <= 0.0) return false;
        if (sim_ns < 0)
        {
            active_      = false;
            remaining_s_ = 0.0;
            has_last_t_  = false;
            return false;
        }
        return stepAtTime(static_cast<double>(sim_ns) * 1e-9);
    }

private:
    double drawUniform01() noexcept
    {
        ++rng_draw_count_;
        constexpr double kInvSpan = 1.0 / (static_cast<double>(std::mt19937::max() - std::mt19937::min()) + 1.0);
        return static_cast<double>(rng_() - std::mt19937::min()) * kInvSpan;
    }

    SporadicDropoutConfig cfg_{};
    std::mt19937          rng_{0x53445250u};
    bool                  active_         = false;
    double                remaining_s_    = 0.0;
    bool                  has_last_t_     = false;
    double                last_t_s_       = 0.0;
    uint64_t              rng_draw_count_ = 0u;
    uint64_t              event_count_    = 0u;
};

}  // namespace gazebo_sim
