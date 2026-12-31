#pragma once

// Unified symmetric-spot CW-AM two-echo phasor + coarse-turn unwrap pass for 2D LiDAR edge mixing.
// Included by SweptLidarNoiseModel.h and dispatched only when opt-in
// cfg.edge_spot_phasor_period_m > 0 && cfg.edge_spot_phasor_coarse_overlap_m > 0.
// Pure C++17, zero heap allocations, zero locks/I/O.

#include "gazebo_sim_policy/SweptLidarTiming.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>
#include <vector>

namespace gazebo_sim
{

// Stationary unit-variance spatial AR(1) draw along beam index j using caller-owned scratch buffer.
// Zero heap allocations once scratch has capacity >= n.
inline void sampleSpatialAr1BeamNoise(std::size_t n,
                                      double rho_s,
                                      std::mt19937 &rng,
                                      std::vector<double> &scratch)
{
    scratch.resize(n);
    if (n == 0u) return;
    std::normal_distribution<double> norm(0.0, 1.0);
    if (rho_s <= 0.0)
    {
        for (std::size_t j = 0; j < n; ++j) scratch[j] = norm(rng);
        return;
    }
    const double rho = std::clamp(rho_s, 0.0, 0.999);
    const double s   = std::sqrt(std::max(0.0, 1.0 - rho * rho));
    double       cur = norm(rng);
    scratch[0]       = cur;
    for (std::size_t j = 1; j < n; ++j)
    {
        cur        = rho * cur + s * norm(rng);
        scratch[j] = cur;
    }
}

// Advance latent finite-spot beam fields (exact legacy white-noise RNG order when spatial corr == 0,
// or opt-in stationary spatial AR(1) along beam index j when spatial corr > 0).
inline void advanceFiniteSpotBeamFields(const SweptLidarNoiseConfig &cfg,
                                        std::size_t n,
                                        double s_rhof,
                                        double s_1mrhof,
                                        double s_rhov,
                                        double s_1mrhov,
                                        double a_beam,
                                        double s_beam,
                                        bool init_needed,
                                        std::vector<float> &z_fire,
                                        std::vector<float> &z_val,
                                        std::vector<float> &u_beam_fire,
                                        std::vector<float> &u_beam_val,
                                        std::vector<float> &e_fire,
                                        std::vector<float> &e_val,
                                        std::vector<double> &fire_scratch,
                                        std::vector<double> &val_scratch,
                                        std::mt19937 &rng)
{
    const bool use_spatial =
        (cfg.edge_spot_beam_spatial_corr > 0.0 || cfg.edge_spot_val_beam_spatial_corr > 0.0);
    std::normal_distribution<double> norm(0.0, 1.0);

    if (!use_spatial)
    {
        if (init_needed)
        {
            z_fire.resize(n);
            z_val.resize(n);
            u_beam_fire.resize(n);
            u_beam_val.resize(n);
            e_fire.resize(n);
            e_val.resize(n);
            for (std::size_t j = 0; j < n; ++j)
            {
                const double uf = norm(rng);
                const double uv = norm(rng);
                const double ef = norm(rng);
                const double ev = norm(rng);
                u_beam_fire[j]  = static_cast<float>(uf);
                u_beam_val[j]   = static_cast<float>(uv);
                e_fire[j]       = static_cast<float>(ef);
                e_val[j]        = static_cast<float>(ev);
                z_fire[j]       = static_cast<float>(s_rhof * uf + s_1mrhof * ef);
                z_val[j]        = static_cast<float>(s_rhov * uv + s_1mrhov * ev);
            }
            return;
        }
        const double rf = cfg.edge_spot_temporal_corr;
        const double rv = cfg.edge_spot_val_temporal_corr;
        const double sf = std::sqrt(std::max(0.0, 1.0 - rf * rf));
        const double sv = std::sqrt(std::max(0.0, 1.0 - rv * rv));
        for (std::size_t j = 0; j < n; ++j)
        {
            double uf = static_cast<double>(u_beam_fire[j]);
            double uv = static_cast<double>(u_beam_val[j]);
            if (a_beam < 1.0)
            {
                uf             = a_beam * uf + s_beam * norm(rng);
                uv             = a_beam * uv + s_beam * norm(rng);
                u_beam_fire[j] = static_cast<float>(uf);
                u_beam_val[j]  = static_cast<float>(uv);
            }
            const double ef = rf * static_cast<double>(e_fire[j]) + sf * norm(rng);
            const double ev = rv * static_cast<double>(e_val[j]) + sv * norm(rng);
            e_fire[j]       = static_cast<float>(ef);
            e_val[j]        = static_cast<float>(ev);
            z_fire[j]       = static_cast<float>(s_rhof * uf + s_1mrhof * ef);
            z_val[j]        = static_cast<float>(s_rhov * uv + s_1mrhov * ev);
        }
        return;
    }

    const double rho_sf = std::clamp(cfg.edge_spot_beam_spatial_corr, 0.0, 0.999);
    const double rho_sv = (cfg.edge_spot_val_beam_spatial_corr >= 0.0)
                              ? std::clamp(cfg.edge_spot_val_beam_spatial_corr, 0.0, 0.999)
                              : rho_sf;

    if (init_needed)
    {
        z_fire.resize(n);
        z_val.resize(n);
        u_beam_fire.resize(n);
        u_beam_val.resize(n);
        e_fire.resize(n);
        e_val.resize(n);
        sampleSpatialAr1BeamNoise(n, rho_sf, rng, fire_scratch);
        sampleSpatialAr1BeamNoise(n, rho_sv, rng, val_scratch);
        for (std::size_t j = 0; j < n; ++j)
        {
            const double uf = fire_scratch[j];
            const double uv = val_scratch[j];
            const double ef = norm(rng);
            const double ev = norm(rng);
            u_beam_fire[j]  = static_cast<float>(uf);
            u_beam_val[j]   = static_cast<float>(uv);
            e_fire[j]       = static_cast<float>(ef);
            e_val[j]        = static_cast<float>(ev);
            z_fire[j]       = static_cast<float>(s_rhof * uf + s_1mrhof * ef);
            z_val[j]        = static_cast<float>(s_rhov * uv + s_1mrhov * ev);
        }
        return;
    }

    if (a_beam < 1.0)
    {
        sampleSpatialAr1BeamNoise(n, rho_sf, rng, fire_scratch);
        sampleSpatialAr1BeamNoise(n, rho_sv, rng, val_scratch);
    }
    const double rf = cfg.edge_spot_temporal_corr;
    const double rv = cfg.edge_spot_val_temporal_corr;
    const double sf = std::sqrt(std::max(0.0, 1.0 - rf * rf));
    const double sv = std::sqrt(std::max(0.0, 1.0 - rv * rv));
    for (std::size_t j = 0; j < n; ++j)
    {
        double uf = static_cast<double>(u_beam_fire[j]);
        double uv = static_cast<double>(u_beam_val[j]);
        if (a_beam < 1.0)
        {
            uf             = a_beam * uf + s_beam * fire_scratch[j];
            uv             = a_beam * uv + s_beam * val_scratch[j];
            u_beam_fire[j] = static_cast<float>(uf);
            u_beam_val[j]  = static_cast<float>(uv);
        }
        const double ef = rf * static_cast<double>(e_fire[j]) + sf * norm(rng);
        const double ev = rv * static_cast<double>(e_val[j]) + sv * norm(rng);
        e_fire[j]       = static_cast<float>(ef);
        e_val[j]        = static_cast<float>(ev);
        z_fire[j]       = static_cast<float>(s_rhof * uf + s_1mrhof * ef);
        z_val[j]        = static_cast<float>(s_rhov * uv + s_1mrhov * ev);
    }
}

inline double sweptLidarTriangularSpotFarFraction(double x_sp) noexcept
{
    if (x_sp <= -1.0) return 0.0;
    if (x_sp < 0.0)
    {
        const double t = 1.0 + x_sp;
        return 0.5 * t * t;
    }
    if (x_sp < 1.0)
    {
        const double t = 1.0 - x_sp;
        return 1.0 - 0.5 * t * t;
    }
    return 1.0;
}

inline void applyUnifiedPhasorEdgePass(const SweptLidarNoiseConfig &cfg,
                                       double dtheta,
                                       std::vector<float> &ranges_m,
                                       const std::vector<float> &orig,
                                       const std::vector<float> &z_fire,
                                       const std::vector<float> &z_val,
                                       const std::vector<float> &u_beam_fire,
                                       const std::vector<float> &e_fire,
                                       double rho_beam,
                                       std::mt19937 &rng,
                                       std::vector<float> *intensities,
                                       bool sync_int)
{
    const std::size_t n = ranges_m.size();
    if (n < 2u || cfg.edge_spot_phasor_period_m <= 0.0 || cfg.edge_spot_phasor_coarse_overlap_m <= 0.0) return;

    constexpr double kInvSqrt2 = 0.70710678118654752440;
    constexpr double kTwoPi    = 6.28318530717958647692;
    const double     iq_sigma  = std::clamp(cfg.edge_spot_phasor_iq_sigma, 0.0, 0.25);
    const double     P         = cfg.edge_spot_phasor_period_m;
    const double     ov_mid    = cfg.edge_spot_phasor_coarse_overlap_m;
    const double     ov_w      = std::max(cfg.edge_spot_phasor_coarse_width_m, 1e-3);
    const double     fg_near   = cfg.edge_spot_phasor_fg_near_lock;
    const double     fg_far    = cfg.edge_spot_phasor_fg_far_lock;
    const double     drop_amp  = cfg.edge_spot_phasor_cancel_drop_amp;
    const double     p_exp     = cfg.edge_spot_range_power;
    const bool       use_ratio_mod =
        (rho_beam > 0.0 && cfg.edge_spot_beam_corr_ratio_mid > 0.0 && cfg.edge_spot_beam_corr_ratio_width > 0.0 &&
         u_beam_fire.size() == n && e_fire.size() == n);

    std::normal_distribution<double> norm(0.0, 1.0);

    for (std::size_t i = 0; i < n; ++i)
    {
        const double rn = static_cast<double>(orig[i]);
        if (!std::isfinite(rn) || rn <= 0.0) continue;

        const double half_spot =
            cfg.edge_spot_half_div_rad + cfg.edge_spot_half_aperture_m / std::max(rn, cfg.min_range_m);
        const int max_st = std::min(6, std::max(1, static_cast<int>(std::ceil(half_spot / dtheta))));

        for (int dir_out : {-1, 1})
        {
            const std::ptrdiff_t j1_s = static_cast<std::ptrdiff_t>(i) + dir_out;
            if (j1_s < 0 || j1_s >= static_cast<std::ptrdiff_t>(n)) continue;
            const std::size_t j1  = static_cast<std::size_t>(j1_s);
            const double      rf1 = static_cast<double>(orig[j1]);
            if (!std::isfinite(rf1) || rf1 < rn + cfg.edge_spot_jump_m) continue;

            // Shared sub-beam edge offset and reflectivity draw anchored to this physical edge (j1).
            double z_fire_edge = static_cast<double>(z_fire[j1]);
            if (use_ratio_mod)
            {
                const double ratio   = rf1 / std::max(rn, cfg.min_range_m);
                const double arg     = std::clamp((ratio - cfg.edge_spot_beam_corr_ratio_mid) /
                                                      cfg.edge_spot_beam_corr_ratio_width,
                                                  -40.0, 40.0);
                const double rho_eff = rho_beam / (1.0 + std::exp(arg));
                z_fire_edge = std::sqrt(rho_eff) * static_cast<double>(u_beam_fire[j1]) +
                              std::sqrt(std::max(0.0, 1.0 - rho_eff)) * static_cast<double>(e_fire[j1]);
            }
            const double e_sub = std::clamp(0.5 * std::erfc(-z_fire_edge * kInvSqrt2), 0.0, 1.0);
            const double z_val_edge = static_cast<double>(z_val[j1]);
            const double beta =
                std::exp(cfg.edge_spot_refl_log_mean + cfg.edge_spot_refl_log_std * std::clamp(z_val_edge, -3.0, 3.0));

            // Guard thin 1-beam poles so st <= 0 only mixes when the near surface spans >= 2 beams.
            const std::ptrdiff_t j_in_s = static_cast<std::ptrdiff_t>(i) - dir_out;
            const bool near_wide_enough =
                (j_in_s >= 0 && j_in_s < static_cast<std::ptrdiff_t>(n) &&
                 std::isfinite(orig[static_cast<std::size_t>(j_in_s)]) &&
                 std::abs(static_cast<double>(orig[static_cast<std::size_t>(j_in_s)]) - rn) <= 0.10);
            const int st_min = near_wide_enough ? -(max_st - 1) : 1;

            for (int st = st_min; st <= max_st; ++st)
            {
                const std::ptrdiff_t j_s = static_cast<std::ptrdiff_t>(i) + static_cast<std::ptrdiff_t>(dir_out * st);
                if (j_s < 0 || j_s >= static_cast<std::ptrdiff_t>(n)) continue;
                const std::size_t j  = static_cast<std::size_t>(j_s);
                const double      rj = static_cast<double>(orig[j]);
                if (!std::isfinite(rj) || rj <= 0.0) continue;

                double rf = rf1;
                if (st <= 0)
                {
                    if (std::abs(rj - rn) > 0.10) continue;
                }
                else
                {
                    if (rj < rn + cfg.edge_spot_jump_m) break;
                    rf = rj;
                }

                const double x_sp   = ((static_cast<double>(st) - e_sub) * dtheta) / std::max(half_spot, 1e-6);
                const double f_far  = sweptLidarTriangularSpotFarFraction(x_sp);
                const double f_near = 1.0 - f_far;
                if (f_near <= 1e-4 || f_far <= 1e-4) continue;

                const double w_fg = (p_exp == 2.0) ? (beta * f_near / (rn * rn))
                                                   : (beta * f_near * std::pow(rn, -p_exp));
                const double w_bg = (p_exp == 2.0) ? (f_far / (rf * rf)) : (f_far * std::pow(rf, -p_exp));
                const double w_sum   = std::max(w_fg + w_bg, 1e-12);
                const double fg_frac = w_fg / w_sum;

                const double gap  = rf - rn;
                const double w_ov = 1.0 / (1.0 + std::exp(std::clamp((gap - ov_mid) / ov_w, -40.0, 40.0)));

                // Separated-pulse dominant-echo lock: once two echoes separate into distinct pulses
                // and the weaker echo is below trigger threshold, the receiver locks cleanly to the
                // dominant surface without artificial mixing.
                if ((1.0 - w_ov) > 0.5)
                {
                    if (fg_frac < fg_far)
                    {
                        if (st <= 0 && ranges_m[j] == orig[j])
                        {
                            ranges_m[j] = static_cast<float>(std::clamp(rf, cfg.min_range_m, cfg.max_range_m));
                        }
                        continue;
                    }
                    if (fg_frac > (1.0 - fg_far))
                    {
                        if (st >= 1)
                        {
                            const float r_snap = static_cast<float>(std::clamp(rn, cfg.min_range_m, cfg.max_range_m));
                            if (ranges_m[j] == orig[j] || (ranges_m[j] > 0.0f && r_snap < ranges_m[j]))
                            {
                                ranges_m[j] = r_snap;
                            }
                        }
                        continue;
                    }
                }

                const double dphi      = (kTwoPi / P) * gap + cfg.edge_spot_phasor_phase_offset_rad;
                const double re        = w_fg + w_bg * std::cos(dphi) + iq_sigma * w_sum * norm(rng);
                const double im        = w_bg * std::sin(dphi) + iq_sigma * w_sum * norm(rng);
                const double amp_ratio = std::hypot(re, im) / w_sum;

                // Deep destructive cancellation drops the beam cleanly (0.0f range and intensity).
                if (amp_ratio < drop_amp)
                {
                    if (ranges_m[j] == orig[j])
                    {
                        ranges_m[j] = 0.0f;
                        if (sync_int) (*intensities)[j] = 0.0f;
                    }
                    continue;
                }

                const double    r_fine   = rn + (P / kTwoPi) * std::atan2(im, re);
                const double    r_mean   = fg_frac * rn + (1.0 - fg_frac) * rf;
                const double    r_lead   = (fg_frac >= fg_near)
                                               ? rn
                                               : (cfg.edge_spot_phasor_coarse_centroid_fallback ? r_mean : rf);
                const double    r_coarse = w_ov * r_lead + (1.0 - w_ov) * r_mean;
                const long long k_turn   = std::max<long long>(0LL, std::llround((r_coarse - r_fine) / P));
                const double    cand_r =
                    std::clamp(r_fine + static_cast<double>(k_turn) * P, cfg.min_range_m, cfg.max_range_m);
                const float r_new_f = static_cast<float>(cand_r);

                if (ranges_m[j] == orig[j] || (ranges_m[j] > 0.0f && r_new_f < ranges_m[j]))
                {
                    ranges_m[j] = r_new_f;
                    if (sync_int)
                    {
                        const bool in_1p5_band = (gap >= 1.32 * P && gap <= 1.65 * P);
                        const bool is_short    = (cand_r < rn - 0.06);
                        const bool is_between  = (cand_r > rn + 0.06 && cand_r < rf - 0.06);
                        const bool set_mark =
                            (is_short && in_1p5_band && amp_ratio < 0.45) ||
                            (is_between && ((in_1p5_band && amp_ratio < 0.85) ||
                                            (gap >= 0.50 * P && amp_ratio < 0.32)));
                        if (set_mark)
                        {
                            const double below_mark = std::clamp(
                                cfg.edge_spot_phasor_mark_rssi_mean +
                                    cfg.edge_spot_phasor_mark_rssi_std * std::clamp(z_val_edge, -2.5, 2.5),
                                7800.0, 15200.0);
                            (*intensities)[j] = static_cast<float>(32768.0 + below_mark);
                        }
                        else
                        {
                            const double str_scale = std::sqrt(0.63 * amp_ratio * amp_ratio + 0.37);
                            const double base_i =
                                ((*intensities)[j] > 0.0f && (*intensities)[j] < 32768.0f)
                                    ? static_cast<double>((*intensities)[j])
                                    : static_cast<double>(cfg.normal_intensity);
                            (*intensities)[j] = static_cast<float>(std::clamp(base_i * str_scale, 1500.0, 15000.0));
                        }
                    }
                }
            }
        }
    }
}

}  // namespace gazebo_sim
