#pragma once

// Pure C++17, ROS-free and Gazebo-free SICK TiM571 1.61 m short-echo ghost model.
//
// Calibrated on real dual-TiM571 jetson-lifter-rig recordings (FIT: 2026-12-24, 12-29
// 054558Z/055529Z/104505Z; HOLDOUT: 12-29 060149Z/105915Z/110333Z). A single correlated
// N(0, 1) Gaussian threshold field Z(beam, scan) driven by smooth range and incidence
// probability reproduces both observed hardware regimes without ad-hoc branches:
//   1. Off-normal bright walls (r >= ~2.75 m, theta_inc < ~35 deg): isolated 1-2 beam,
//      1-3 scan flickering echoes at r_wall - 1.61 m (unmarked intensity ~1.075 * I_wall).
//   2. Normal-incidence bright walls (r in ~3.8..6.2 m, theta_inc <= ~1.1 deg): steady
//      5-9 beam contiguous blocks at r_wall - 1.61 m.
// Consumes zero RNG draws when disabled (!cfg.shortEchoEnabled()).

#include "gazebo_sim_policy/SweptLidarTiming.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

namespace gazebo_sim
{

inline constexpr uint64_t kLidarShortEchoSeedSalt = 0x53484543ULL;  // "SHEC"

struct ShortEchoHit
{
    uint32_t beam_idx      = 0u;
    double   true_range_m  = 0.0;
    double   ghost_range_m = 0.0;
};

struct ShortEchoState
{
    std::vector<double> z_field;
    bool                unit_offset_initialized = false;
    double              unit_offset_m           = 0.0;

    void reset()
    {
        z_field.clear();
        unit_offset_initialized = false;
        unit_offset_m           = 0.0;
    }
};

inline void applyShortEchoPass(const SweptLidarNoiseConfig &cfg,
                               std::vector<float> &ranges_m,
                               ShortEchoState &state,
                               std::mt19937 &rng,
                               std::vector<float> *intensities = nullptr,
                               const std::vector<float> *cos_incidences = nullptr,
                               const std::vector<uint8_t> *low_remission = nullptr,
                               double linear_speed_mps = 0.0,
                               double angular_speed_radps = 0.0,
                               std::vector<ShortEchoHit> *hits_out = nullptr)
{
    if (hits_out) hits_out->clear();
    if (!cfg.shortEchoEnabled() || ranges_m.empty()) return;

    const std::size_t n        = ranges_m.size();
    const bool        sync_int = intensities != nullptr && intensities->size() == n;
    const bool        has_cos  = cos_incidences != nullptr && cos_incidences->size() == n;
    const bool        has_low  = low_remission != nullptr && low_remission->size() == n;

    std::normal_distribution<double> norm(0.0, 1.0);
    if (!state.unit_offset_initialized)
    {
        state.unit_offset_m = (cfg.short_echo_unit_offset_std_m > 0.0)
                                  ? std::clamp(norm(rng) * cfg.short_echo_unit_offset_std_m, -0.020, 0.020)
                                  : 0.0;
        state.unit_offset_initialized = true;
    }

    const double rho_s   = std::clamp(cfg.short_echo_spatial_corr, 0.0, 0.99);
    const double s_innov = std::sqrt(std::max(0.0, 1.0 - rho_s * rho_s));
    const double v_mag   = (std::isfinite(linear_speed_mps) && linear_speed_mps > 0.0) ? linear_speed_mps : 0.0;
    const double w_mag   = (std::isfinite(angular_speed_radps) && angular_speed_radps > 0.0) ? angular_speed_radps : 0.0;
    const double rho_t0  = std::clamp(cfg.short_echo_temporal_corr, 0.0, 0.999);
    const double rho_t   = rho_t0 * std::exp(-(v_mag / 0.40 + w_mag / 0.25));
    const double t_innov = std::sqrt(std::max(0.0, 1.0 - rho_t * rho_t));

    const bool first_scan = (state.z_field.size() != n);
    if (first_scan) state.z_field.assign(n, 0.0);

    constexpr double kInvSqrt2   = 0.70710678118654752440;
    constexpr double kRadToDeg   = 180.0 / 3.14159265358979323846;
    const double     base_offset = cfg.short_echo_offset_m + state.unit_offset_m;
    const float      int_scale   = static_cast<float>(cfg.short_echo_intensity_scale);

    double eps_prev = 0.0;
    for (std::size_t i = 0; i < n; ++i)
    {
        const double eps = (i == 0u) ? norm(rng) : (rho_s * eps_prev + s_innov * norm(rng));
        eps_prev         = eps;
        state.z_field[i] = first_scan ? eps : (rho_t * state.z_field[i] + t_innov * eps);

        const double r = static_cast<double>(ranges_m[i]);
        if (!std::isfinite(r) || r <= cfg.short_echo_min_range_m) continue;
        if (sync_int && (*intensities)[i] >= 32768.0f) continue;
        if (has_low && (*low_remission)[i] != 0u) continue;

        // Without true surface incidence geometry, default to 60 deg (cos=0.5) so specular
        // normal-incidence blocks never fire spuriously.
        const double cos_inc =
            (has_cos && std::isfinite((*cos_incidences)[i]) && (*cos_incidences)[i] >= 0.0f)
                ? std::clamp(static_cast<double>((*cos_incidences)[i]), 0.0, 1.0)
                : 0.5;
        const double theta_deg = std::acos(cos_inc) * kRadToDeg;

        double p_d = 0.0;
        if (cfg.short_echo_diffuse_prob > 0.0 && cos_inc > 0.82)
        {
            const double r_ramp   = std::clamp((r - cfg.short_echo_min_range_m) / 0.35, 0.0, 1.0);
            const double r_decay  = std::exp(-std::max(r - 6.5, 0.0) / 4.0);
            const double diff_ang = std::clamp((cos_inc - 0.82) / 0.18, 0.0, 1.0);
            p_d                   = cfg.short_echo_diffuse_prob * r_ramp * r_decay * diff_ang;
        }

        double p_s = 0.0;
        if (cfg.short_echo_specular_prob > 0.0 && r > cfg.short_echo_specular_min_range_m &&
            r < cfg.short_echo_specular_max_range_m)
        {
            const double r_lo = std::clamp((r - cfg.short_echo_specular_min_range_m) / 0.25, 0.0, 1.0);
            const double r_hi = std::clamp((cfg.short_echo_specular_max_range_m - r) / 0.50, 0.0, 1.0);
            const double arg  = std::clamp(
                (theta_deg - cfg.short_echo_specular_half_deg) / cfg.short_echo_specular_slope_deg, -20.0, 20.0);
            const double spec_ang = 1.0 / (1.0 + std::exp(arg));
            p_s                   = cfg.short_echo_specular_prob * r_lo * r_hi * spec_ang;
        }

        const double p_tot = std::clamp(1.0 - (1.0 - p_d) * (1.0 - p_s), 0.0, 0.995);
        if (p_tot <= 0.0) continue;

        const double u_tail = 0.5 * std::erfc(state.z_field[i] * kInvSqrt2);
        if (u_tail >= p_tot) continue;

        const double jitter = (cfg.short_echo_offset_std_m > 0.0) ? (norm(rng) * cfg.short_echo_offset_std_m) : 0.0;
        const double delta  = base_offset + jitter;
        const double r_gh   = r - delta;
        if (!std::isfinite(r_gh) || r_gh < cfg.min_range_m || r_gh >= r) continue;

        ranges_m[i] = static_cast<float>(r_gh);
        if (sync_int)
        {
            const float base_i = ((*intensities)[i] > 0.0f) ? (*intensities)[i] : cfg.normal_intensity;
            // Real TiM571 short echoes are unmarked (RSSI < 32000) and slightly brighter than the wall.
            (*intensities)[i] = std::min(31999.0f, base_i * int_scale);
        }
        if (hits_out)
        {
            hits_out->push_back(ShortEchoHit{static_cast<uint32_t>(i), r, r_gh});
        }
    }
}

}  // namespace gazebo_sim
