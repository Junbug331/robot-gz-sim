#pragma once

// Opt-in independent per-wheel telemetry broadcast clock model (e.g. dual VESC controllers
// broadcasting STATUS_1 / STATUS_5 at 50 Hz on separate crystals). When dual_clock_hz <= 0,
// async latching is disabled and publish values pass through bit-for-bit unchanged.

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace gazebo_sim
{

struct AsyncWheelClockConfig
{
    double dual_clock_hz   = 0.0;    // <= 0 disables (paired-tick zero-skew passthrough)
    double right_phase_s   = -1.0;   // < 0: deterministic seed-derived phase in [0.2*T, 0.8*T]
    double clock_drift_ppm = 100.0;  // relative quartz frequency offset between L and R clocks
};

class AsyncWheelClockModel
{
public:
    void reset(const AsyncWheelClockConfig &cfg, uint32_t seed)
    {
        cfg_                 = cfg;
        initialized_         = false;
        enabled_             = std::isfinite(cfg.dual_clock_hz) && (cfg.dual_clock_hz > 0.0);
        left_period_ns_      = 0;
        right_period_ns_     = 0;
        right_phase_ns_      = 0;
        next_left_ns_        = 0;
        next_right_ns_       = 0;
        acc_d_left_rad_      = 0.0;
        acc_dt_left_s_       = 0.0;
        acc_d_right_rad_     = 0.0;
        acc_dt_right_s_      = 0.0;
        latched_left_pos_    = 0.0;
        latched_right_pos_   = 0.0;
        latched_left_vel_    = 0.0;
        latched_right_vel_   = 0.0;
        left_latch_count_    = 0u;
        right_latch_count_   = 0u;
        last_left_latch_ns_  = 0;
        last_right_latch_ns_ = 0;

        if (!enabled_) return;

        const double clamped_hz = std::clamp(cfg.dual_clock_hz, 5.0, 250.0);
        const double period_s   = 1.0 / clamped_hz;
        const double drift_ppm =
            std::isfinite(cfg.clock_drift_ppm) ? std::clamp(cfg.clock_drift_ppm, 0.0, 2000.0) : 0.0;

        // Deterministic splitmix32 hash from noise seed for initial phase and drift sign.
        uint32_t h = seed ^ 0x9E3779B9u;
        h ^= h >> 16;
        h *= 0x85EBCA6Bu;
        h ^= h >> 13;
        h *= 0xC2B2AE35u;
        h ^= h >> 16;

        const double drift_sign = ((h & 1u) == 0u) ? 1.0 : -1.0;
        left_period_ns_         = std::max<int64_t>(1000000LL, static_cast<int64_t>(std::llround(period_s * 1e9)));
        const double right_period_s = period_s * (1.0 + drift_sign * drift_ppm * 1e-6);
        right_period_ns_ = std::max<int64_t>(1000000LL, static_cast<int64_t>(std::llround(right_period_s * 1e9)));

        if (std::isfinite(cfg.right_phase_s) && cfg.right_phase_s >= 0.0)
        {
            double wrapped_s = std::fmod(cfg.right_phase_s, period_s);
            if (wrapped_s < 0.0) wrapped_s += period_s;
            right_phase_ns_ = static_cast<int64_t>(std::llround(wrapped_s * 1e9));
        }
        else
        {
            const double u  = static_cast<double>((h >> 1) & 0x7FFFFFFFu) / static_cast<double>(0x7FFFFFFFu);
            const double ph = (0.20 + 0.60 * u) * period_s;
            right_phase_ns_ = static_cast<int64_t>(std::llround(ph * 1e9));
        }
        if (right_phase_ns_ >= right_period_ns_) right_phase_ns_ = right_phase_ns_ % right_period_ns_;
    }

    void step(int64_t sim_ns, double dt_s, double enc_left_rad, double enc_right_rad,
              double d_enc_left_rad, double d_enc_right_rad, bool encoder_dropout)
    {
        if (!enabled_ || sim_ns <= 0 || dt_s <= 0.0) return;

        if (!initialized_)
        {
            initialized_         = true;
            latched_left_pos_    = enc_left_rad;
            latched_right_pos_   = enc_right_rad;
            latched_left_vel_    = 0.0;
            latched_right_vel_   = 0.0;
            last_left_latch_ns_  = sim_ns;
            last_right_latch_ns_ = sim_ns;
            next_left_ns_        = sim_ns + left_period_ns_;
            next_right_ns_       = sim_ns + (right_phase_ns_ > 0 ? right_phase_ns_ : right_period_ns_);
            return;
        }

        acc_dt_left_s_ += dt_s;
        acc_dt_right_s_ += dt_s;
        if (!encoder_dropout)
        {
            acc_d_left_rad_ += d_enc_left_rad;
            acc_d_right_rad_ += d_enc_right_rad;
        }

        if (sim_ns >= next_left_ns_)
        {
            latched_left_pos_   = enc_left_rad;
            latched_left_vel_   = (encoder_dropout || acc_dt_left_s_ <= 0.0) ? 0.0 : (acc_d_left_rad_ / acc_dt_left_s_);
            acc_d_left_rad_     = 0.0;
            acc_dt_left_s_      = 0.0;
            last_left_latch_ns_ = sim_ns;
            ++left_latch_count_;
            const int64_t steps = ((sim_ns - next_left_ns_) / left_period_ns_) + 1;
            next_left_ns_ += steps * left_period_ns_;
        }

        if (sim_ns >= next_right_ns_)
        {
            latched_right_pos_ = enc_right_rad;
            latched_right_vel_ =
                (encoder_dropout || acc_dt_right_s_ <= 0.0) ? 0.0 : (acc_d_right_rad_ / acc_dt_right_s_);
            acc_d_right_rad_     = 0.0;
            acc_dt_right_s_      = 0.0;
            last_right_latch_ns_ = sim_ns;
            ++right_latch_count_;
            const int64_t steps = ((sim_ns - next_right_ns_) / right_period_ns_) + 1;
            next_right_ns_ += steps * right_period_ns_;
        }
    }

    void applyToPublish(double &pos_left_rad, double &pos_right_rad,
                        double &vel_left_rad_s, double &vel_right_rad_s) const
    {
        if (!enabled_ || !initialized_) return;
        pos_left_rad    = latched_left_pos_;
        pos_right_rad   = latched_right_pos_;
        vel_left_rad_s  = latched_left_vel_;
        vel_right_rad_s = latched_right_vel_;
    }

    bool     enabled() const { return enabled_; }
    bool     initialized() const { return initialized_; }
    int64_t  leftPeriodNs() const { return left_period_ns_; }
    int64_t  rightPeriodNs() const { return right_period_ns_; }
    int64_t  rightPhaseNs() const { return right_phase_ns_; }
    int64_t  lastLeftLatchNs() const { return last_left_latch_ns_; }
    int64_t  lastRightLatchNs() const { return last_right_latch_ns_; }
    uint64_t leftLatchCount() const { return left_latch_count_; }
    uint64_t rightLatchCount() const { return right_latch_count_; }

private:
    AsyncWheelClockConfig cfg_{};
    bool                  enabled_             = false;
    bool                  initialized_         = false;
    int64_t               left_period_ns_      = 0;
    int64_t               right_period_ns_     = 0;
    int64_t               right_phase_ns_      = 0;
    int64_t               next_left_ns_        = 0;
    int64_t               next_right_ns_       = 0;
    double                acc_d_left_rad_      = 0.0;
    double                acc_dt_left_s_       = 0.0;
    double                acc_d_right_rad_     = 0.0;
    double                acc_dt_right_s_      = 0.0;
    double                latched_left_pos_    = 0.0;
    double                latched_right_pos_   = 0.0;
    double                latched_left_vel_    = 0.0;
    double                latched_right_vel_   = 0.0;
    uint64_t              left_latch_count_    = 0u;
    uint64_t              right_latch_count_   = 0u;
    int64_t               last_left_latch_ns_  = 0;
    int64_t               last_right_latch_ns_ = 0;
};

}  // namespace gazebo_sim
