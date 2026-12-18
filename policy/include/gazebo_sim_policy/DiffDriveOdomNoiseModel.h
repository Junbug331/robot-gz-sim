#pragma once

// Pure-math, ROS-free and Gazebo-free differential-drive wheel odometry noise and drift model.
// Models tire radius asymmetry, effective wheelbase scrub, white proportional slip noise,
// Ornstein-Uhlenbeck correlated floor-patch slip bias drift, optional uneven-braking spin-stop
// lurch impulses, encoder tick quantization, and midpoint RK2 2D pose integration.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>

namespace gazebo_sim
{

struct DiffDriveOdomNoiseConfig
{
    double   delta_r_left               = 0.0;   // Fractional left tire radius mismatch: r_L = r_nom * (1 + delta_r_left).
    double   delta_r_right              = 0.0;   // Fractional right tire radius mismatch: r_R = r_nom * (1 + delta_r_right).
    double   effective_wheelbase_scale  = 1.0;   // Effective wheelbase scrub ratio (>1 over-reports turn angle).
    double   slip_noise_lon_std         = 0.0;   // White longitudinal slip noise [rad / sqrt(rad)].
    double   slip_noise_yaw_std         = 0.0;   // White yaw slip noise [rad / sqrt(rad)].
    double   slip_bias_lon_rw_std       = 0.0;   // OU correlated longitudinal slip bias diffusion [1 / sqrt(rad)].
    double   slip_bias_yaw_rw_std       = 0.0;   // OU correlated yaw slip bias diffusion [1 / sqrt(rad)].
    double   slip_bias_corr_len_rad     = 20.0;  // OU correlation length in wheel radians (> 0).
    double   start_stop_lurch_bias_rad  = 0.0;   // Common-mode wheel angle impulse on abrupt spin-to-stop [rad].
    double   yaw_rate_slip_onset_rad_s  = 0.35;  // Body |yaw_rate| threshold above which tire scrub slip rises [rad/s].
    double   yaw_rate_slip_quad         = 0.0;   // Quadratic excess yaw scrub coefficient [(rad/s)^-2] (0 = disabled).
    uint32_t encoder_ticks_per_rev      = 0u;    // 0 disables tick quantization.
};

struct DiffDriveEncoderStepResult
{
    double d_enc_left_rad  = 0.0;
    double d_enc_right_rad = 0.0;
    double slip_bias_lon   = 0.0;
    double slip_bias_yaw   = 0.0;
};

struct DiffDriveOdomPose2D
{
    double x_m     = 0.0;
    double y_m     = 0.0;
    double yaw_rad = 0.0;
};

inline bool validateDiffDriveOdomNoiseConfig(const DiffDriveOdomNoiseConfig &cfg, std::string &why)
{
    auto finite = [](double v) { return std::isfinite(v); };
    if (!finite(cfg.delta_r_left) || std::abs(cfg.delta_r_left) >= 0.5)
    {
        why = "delta_r_left must be finite with |delta_r_left| < 0.5";
        return false;
    }
    if (!finite(cfg.delta_r_right) || std::abs(cfg.delta_r_right) >= 0.5)
    {
        why = "delta_r_right must be finite with |delta_r_right| < 0.5";
        return false;
    }
    if (!finite(cfg.effective_wheelbase_scale) || cfg.effective_wheelbase_scale < 0.5)
    {
        why = "effective_wheelbase_scale must be finite and >= 0.5";
        return false;
    }
    if (!finite(cfg.slip_noise_lon_std) || cfg.slip_noise_lon_std < 0.0)
    {
        why = "slip_noise_lon_std must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.slip_noise_yaw_std) || cfg.slip_noise_yaw_std < 0.0)
    {
        why = "slip_noise_yaw_std must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.slip_bias_lon_rw_std) || cfg.slip_bias_lon_rw_std < 0.0)
    {
        why = "slip_bias_lon_rw_std must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.slip_bias_yaw_rw_std) || cfg.slip_bias_yaw_rw_std < 0.0)
    {
        why = "slip_bias_yaw_rw_std must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.slip_bias_corr_len_rad) || cfg.slip_bias_corr_len_rad <= 0.0)
    {
        why = "slip_bias_corr_len_rad must be finite and > 0";
        return false;
    }
    if (!finite(cfg.start_stop_lurch_bias_rad))
    {
        why = "start_stop_lurch_bias_rad must be finite";
        return false;
    }
    if (!finite(cfg.yaw_rate_slip_onset_rad_s) || cfg.yaw_rate_slip_onset_rad_s < 0.0)
    {
        why = "yaw_rate_slip_onset_rad_s must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.yaw_rate_slip_quad) || cfg.yaw_rate_slip_quad < 0.0)
    {
        why = "yaw_rate_slip_quad must be finite and >= 0";
        return false;
    }
    return true;
}

inline double quantizeEncoderRad(uint32_t ticks_per_rev, double pos_rad)
{
    constexpr double kTwoPi = 6.28318530717958647692;
    if (ticks_per_rev == 0u) return pos_rad;
    const double step = kTwoPi / static_cast<double>(ticks_per_rev);
    return std::round(pos_rad / step) * step;
}

// Midpoint RK2 dead-reckoning integration from nominal wheel increments [rad] to SE(2) pose.
inline void integrateDiffDriveOdom2D(DiffDriveOdomPose2D &pose, double d_enc_left_rad, double d_enc_right_rad,
                                     double wheel_radius_m, double wheel_base_m)
{
    const double ds_l = wheel_radius_m * d_enc_left_rad;
    const double ds_r = wheel_radius_m * d_enc_right_rad;
    const double ds   = 0.5 * (ds_l + ds_r);
    const double dth  = (ds_r - ds_l) / wheel_base_m;
    const double mid  = pose.yaw_rad + 0.5 * dth;
    pose.x_m += ds * std::cos(mid);
    pose.y_m += ds * std::sin(mid);
    pose.yaw_rad += dth;
}

class DiffDriveOdomNoiseModel
{
public:
    explicit DiffDriveOdomNoiseModel(uint32_t seed = 0x44445256u) : rng_(seed) {}

    void reset(uint32_t seed = 0x44445256u)
    {
        rng_.seed(seed);
        normal_.reset();
        slip_bias_lon_ = 0.0;
        slip_bias_yaw_ = 0.0;
    }

    // Advance one physical wheel increment pair (d_phys_left_rad, d_phys_right_rad).
    // Math:
    //   d_common = 0.5 * (d_L + d_R),  d_diff = 0.5 * (d_R - d_L),  ds = |d_common| + |d_diff|.
    //   Correlated floor-patch slip bias evolves via exact discrete Ornstein-Uhlenbeck over ds:
    //     alpha = exp(-ds / L_c),  b_{k+1} = alpha * b_k + sigma_b * sqrt(0.5 * L_c * (1 - alpha^2)) * z.
    //   When slip_bias_*_rw_std == 0, bias stays 0 and no extra RNG draws are consumed, keeping
    //   exact bit-for-bit parity with the baseline white-slip model.
    DiffDriveEncoderStepResult step(const DiffDriveOdomNoiseConfig &cfg, double d_phys_left_rad,
                                    double d_phys_right_rad, double slip_multiplier = 1.0,
                                    bool spin_stop_event = false, double abs_body_yaw_rate_rad_s = 0.0)
    {
        const double d_common = 0.5 * (d_phys_left_rad + d_phys_right_rad);
        const double d_diff   = 0.5 * (d_phys_right_rad - d_phys_left_rad);
        const double ds_rad   = std::abs(d_common) + std::abs(d_diff);

        if (ds_rad > 0.0 && cfg.slip_bias_corr_len_rad > 0.0 &&
            (cfg.slip_bias_lon_rw_std > 0.0 || cfg.slip_bias_yaw_rw_std > 0.0))
        {
            const double alpha   = std::exp(-ds_rad / cfg.slip_bias_corr_len_rad);
            const double ou_gain = std::sqrt(std::max(0.0, 0.5 * cfg.slip_bias_corr_len_rad * (1.0 - alpha * alpha)));
            if (cfg.slip_bias_lon_rw_std > 0.0)
            {
                slip_bias_lon_ = alpha * slip_bias_lon_ + cfg.slip_bias_lon_rw_std * ou_gain * normal_(rng_);
            }
            if (cfg.slip_bias_yaw_rw_std > 0.0)
            {
                slip_bias_yaw_ = alpha * slip_bias_yaw_ + cfg.slip_bias_yaw_rw_std * ou_gain * normal_(rng_);
            }
        }

        double extra_yaw_scrub = 0.0;
        if (cfg.yaw_rate_slip_quad > 0.0 && std::isfinite(abs_body_yaw_rate_rad_s))
        {
            const double excess_w = std::max(0.0, std::abs(abs_body_yaw_rate_rad_s) - cfg.yaw_rate_slip_onset_rad_s);
            extra_yaw_scrub       = std::clamp(cfg.yaw_rate_slip_quad * excess_w * excess_w, 0.0, 0.50);
        }

        const double scrub =
            ((cfg.effective_wheelbase_scale - 1.0) + extra_yaw_scrub + slip_bias_yaw_) * d_diff * slip_multiplier;
        const double n_lon =
            cfg.slip_noise_lon_std * slip_multiplier * std::sqrt(std::abs(d_common)) * normal_(rng_) +
            slip_bias_lon_ * d_common * slip_multiplier;
        const double n_yaw =
            cfg.slip_noise_yaw_std * slip_multiplier * std::sqrt(std::abs(d_diff)) * normal_(rng_);
        const double d_lurch = spin_stop_event ? cfg.start_stop_lurch_bias_rad : 0.0;

        DiffDriveEncoderStepResult res;
        res.d_enc_left_rad  = (d_phys_left_rad / (1.0 + cfg.delta_r_left)) - scrub + n_lon - n_yaw + d_lurch;
        res.d_enc_right_rad = (d_phys_right_rad / (1.0 + cfg.delta_r_right)) + scrub + n_lon + n_yaw + d_lurch;
        res.slip_bias_lon   = slip_bias_lon_;
        res.slip_bias_yaw   = slip_bias_yaw_;
        return res;
    }

    double slipBiasLon() const { return slip_bias_lon_; }
    double slipBiasYaw() const { return slip_bias_yaw_; }

private:
    std::mt19937                     rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
    double                           slip_bias_lon_ = 0.0;
    double                           slip_bias_yaw_ = 0.0;
};

}  // namespace gazebo_sim
