#pragma once

// Pure-math, Gazebo-free dynamic deck payload load estimator for OrgoDeckPlugin.
// Smoothly filters contacted dynamic payload weight with short contact-bounce hysteresis
// and falls back cleanly to the static SDF payload_mass_kg when unloaded.

#include <algorithm>
#include <cmath>

namespace gazebo_sim
{

class OrgoDeckLoadEstimator
{
public:
    static constexpr double kGravityMps2 = 9.80665;

    struct Config
    {
        double static_fallback_mass_kg = 0.0;   // Static SDF payload fallback when no live contact [kg].
        double filter_tau_s            = 0.08;  // First-order exponential filter time constant [s] (0 = immediate).
        double contact_hold_s          = 0.10;  // Contact-bounce hysteresis hold duration [s].
    };

    OrgoDeckLoadEstimator() = default;

    explicit OrgoDeckLoadEstimator(const Config &cfg)
        : cfg_(sanitize(cfg)),
          filtered_force_n_(cfg_.static_fallback_mass_kg * kGravityMps2)
    {
    }

    void reset()
    {
        filtered_force_n_     = cfg_.static_fallback_mass_kg * kGravityMps2;
        last_contact_force_n_ = 0.0;
        hold_remaining_s_     = 0.0;
    }

    void reset(const Config &cfg)
    {
        cfg_ = sanitize(cfg);
        reset();
    }

    double step(double sensed_force_n, bool has_contact, double dt_s)
    {
        const double valid_dt_s = (std::isfinite(dt_s) && dt_s > 0.0) ? dt_s : 0.0;
        const double valid_f_n  = (std::isfinite(sensed_force_n) && sensed_force_n > 0.0) ? sensed_force_n : 0.0;

        double target_force_n = cfg_.static_fallback_mass_kg * kGravityMps2;
        if (has_contact && valid_f_n > 0.0)
        {
            last_contact_force_n_ = valid_f_n;
            hold_remaining_s_     = cfg_.contact_hold_s;
            target_force_n        = valid_f_n;
        }
        else if (hold_remaining_s_ > 0.0)
        {
            hold_remaining_s_ = std::max(0.0, hold_remaining_s_ - valid_dt_s);
            target_force_n    = last_contact_force_n_;
        }

        if (valid_dt_s <= 0.0)
        {
            return filtered_force_n_;
        }

        if (cfg_.filter_tau_s <= 1e-6)
        {
            filtered_force_n_ = target_force_n;
        }
        else
        {
            const double alpha = 1.0 - std::exp(-valid_dt_s / cfg_.filter_tau_s);
            filtered_force_n_ += alpha * (target_force_n - filtered_force_n_);
            if (target_force_n == 0.0 && filtered_force_n_ < 1e-3)
            {
                filtered_force_n_ = 0.0;
            }
        }
        return filtered_force_n_;
    }

    double filteredForceN() const { return filtered_force_n_; }
    double filteredMassKg() const { return filtered_force_n_ / kGravityMps2; }
    const Config &config() const { return cfg_; }

private:
    static Config sanitize(const Config &in)
    {
        Config out{};
        out.static_fallback_mass_kg =
            (std::isfinite(in.static_fallback_mass_kg) && in.static_fallback_mass_kg > 0.0)
                ? in.static_fallback_mass_kg
                : 0.0;
        out.filter_tau_s =
            (std::isfinite(in.filter_tau_s) && in.filter_tau_s >= 0.0) ? in.filter_tau_s : 0.08;
        out.contact_hold_s =
            (std::isfinite(in.contact_hold_s) && in.contact_hold_s >= 0.0) ? in.contact_hold_s : 0.10;
        return out;
    }

    Config cfg_{};
    double filtered_force_n_     = 0.0;
    double last_contact_force_n_ = 0.0;
    double hold_remaining_s_     = 0.0;
};

}  // namespace gazebo_sim
