#pragma once

// Distance-dependent range noise, remission, edge veiling/stray, grazing, multipath,
// and bearing-bias noise passes for SweptLidarPlugin (includes SweptLidarTiming.h).

#include "gazebo_sim_policy/SweptLidarTiming.h"

namespace gazebo_sim
{

inline float computeScaledRemissionIntensity(const SweptLidarNoiseConfig &cfg,
                                             double range_m,
                                             double cos_incidence,
                                             bool is_low_remission)
{
    if (!std::isfinite(range_m) || range_m <= 0.0) return 0.0f;
    const float base = is_low_remission ? cfg.low_remission_intensity : cfg.normal_intensity;
    if (!cfg.physical_intensity_scaling || base <= 0.0f) return base;
    const double raw_c  = (std::isfinite(cos_incidence) && cos_incidence >= 0.0) ? cos_incidence : 1.0;
    const double c_eff  = std::clamp(raw_c, cfg.intensity_cos_floor, 1.0);
    const double atten  = 1.0 / (1.0 + cfg.intensity_range_atten_k * range_m * range_m);
    const float  scaled = static_cast<float>(static_cast<double>(base) * c_eff * atten);
    return std::max(scaled, std::min(base, 1.0f));
}

inline double applyLowRemissionRangeLimit(const SweptLidarNoiseConfig &cfg,
                                          double true_range_m,
                                          bool is_low_remission)
{
    if (!std::isfinite(true_range_m) || true_range_m <= 0.0) return 0.0;
    if (is_low_remission && cfg.low_remission_max_range_m > 0.0 && true_range_m > cfg.low_remission_max_range_m)
    {
        return 0.0;
    }
    return true_range_m;
}

inline double applyLowRemissionDropout(const SweptLidarNoiseConfig &cfg,
                                       double range_m,
                                       bool is_low_remission,
                                       double u01_draw)
{
    if (!std::isfinite(range_m) || range_m <= 0.0) return 0.0;
    if (is_low_remission && cfg.low_remission_dropout_prob > 0.0 && u01_draw < cfg.low_remission_dropout_prob)
    {
        return 0.0;
    }
    return range_m;
}

// Drop valid beams independently at cfg.baseline_dropout_prob; consumes zero RNG draws when disabled.
inline void applyBaselineDropoutPass(const SweptLidarNoiseConfig &cfg,
                                     std::vector<float> &ranges_m,
                                     std::mt19937 &rng,
                                     std::vector<float> *intensities = nullptr)
{
    if (cfg.baseline_dropout_prob <= 0.0 || ranges_m.empty()) return;
    const bool                             sync_int = intensities != nullptr && intensities->size() == ranges_m.size();
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    for (std::size_t i = 0; i < ranges_m.size(); ++i)
    {
        if (ranges_m[i] <= 0.0f) continue;
        if (u01(rng) < cfg.baseline_dropout_prob)
        {
            ranges_m[i] = 0.0f;
            if (sync_int) (*intensities)[i] = 0.0f;
        }
    }
}

inline double rangeScatterHumpSigma(const SweptLidarNoiseConfig &cfg, double true_range_m, double g_beam = 0.0)
{
    if (!std::isfinite(true_range_m) || true_range_m <= 0.0) return 0.0;
    const double peak_r  = std::max(1e-6, cfg.range_scatter_hump_peak_range_m);
    const double log_w   = std::max(1e-6, cfg.range_scatter_hump_log_width);
    const double log_d   = std::log(true_range_m / peak_r) / log_w;
    const double hump    = cfg.range_scatter_hump_peak_std_m * std::exp(-0.5 * log_d * log_d);
    const double r2      = cfg.range_scatter_hump_r2_coeff * true_range_m * true_range_m;
    const double g_eff   = std::clamp(std::isfinite(g_beam) ? g_beam : 0.0, -2.2, 2.2);
    const double amp     = std::exp(g_eff);
    const double floor_s = cfg.range_scatter_hump_floor_std_m;
    return std::sqrt(floor_s * floor_s + (r2 * r2 + hump * hump) * amp * amp);
}

inline double rangeNoiseSigma(const SweptLidarNoiseConfig &cfg, double true_range_m)
{
    if (!std::isfinite(true_range_m) || true_range_m <= 0.0) return 0.0;
    if (cfg.range_scatter_hump_enabled) return rangeScatterHumpSigma(cfg, true_range_m, 0.0);
    const double s0 = cfg.range_noise_std_m;
    const double s1 = cfg.range_noise_per_m * true_range_m;
    return std::sqrt(s0 * s0 + s1 * s1);
}

// Advance bounded Ornstein-Uhlenbeck thermal range bias drift over dt_s.
// When range_bias_corr_time_s <= 0, reduces to a pure random walk b_{k+1} = b_k + sigma_rw * sqrt(dt) * z.
inline double stepRangeBiasDrift(double current_bias_m,
                                 const SweptLidarNoiseConfig &cfg,
                                 double dt_s,
                                 double z_standard_normal)
{
    if (!std::isfinite(current_bias_m)) current_bias_m = 0.0;
    if (cfg.range_bias_rw_std <= 0.0 || !std::isfinite(dt_s) || dt_s <= 0.0) return current_bias_m;
    const double z = std::isfinite(z_standard_normal) ? z_standard_normal : 0.0;
    if (cfg.range_bias_corr_time_s > 0.0)
    {
        const double tau   = cfg.range_bias_corr_time_s;
        const double decay = std::exp(-dt_s / tau);
        const double step_std = cfg.range_bias_rw_std * std::sqrt(0.5 * tau * std::max(0.0, 1.0 - decay * decay));
        return current_bias_m * decay + step_std * z;
    }
    return current_bias_m + cfg.range_bias_rw_std * std::sqrt(dt_s) * z;
}

inline double applyRangeNoise(const SweptLidarNoiseConfig &cfg,
                              double true_range_m,
                              double z_standard_normal,
                              double active_range_bias_m = 0.0)
{
    if (!std::isfinite(true_range_m) || true_range_m <= 0.0) return 0.0;
    const double bias = cfg.range_bias_m + (std::isfinite(active_range_bias_m) ? active_range_bias_m : 0.0);
    const double noise_term =
        cfg.range_scatter_hump_enabled
            ? 0.0
            : (std::isfinite(z_standard_normal) ? z_standard_normal * rangeNoiseSigma(cfg, true_range_m) : 0.0);
    const double noisy = true_range_m + bias + noise_term;
    if (!std::isfinite(noisy) || noisy < cfg.min_range_m || noisy > cfg.max_range_m)
    {
        return 0.0;
    }
    return noisy;
}

// Persistent per-beam spatially correlated log-amplitude field for distance-dependent surface scatter.
// Preallocates scratch buffers on first enabled scan so steady-state scans allocate zero memory.
struct RangeScatterHumpState
{
    std::vector<float> g_beam;
    bool               initialized = false;

    void reset()
    {
        g_beam.clear();
        initialized = false;
    }
};

// Opt-in distance-dependent surface range scatter pass (triangulation floor + r^2 + log-Gaussian hump,
// modulated by a spatially correlated per-beam log-normal patch field that stays fixed at standstill and
// decorrelates smoothly with robot motion). Consumes zero RNG draws when !cfg.range_scatter_hump_enabled.
inline void applyRangeScatterHumpPass(const SweptLidarNoiseConfig &cfg,
                                      std::vector<float> &ranges_m,
                                      RangeScatterHumpState &state,
                                      std::mt19937 &rng,
                                      std::vector<float> *intensities = nullptr,
                                      double linear_speed_mps = 0.0,
                                      double angular_speed_radps = 0.0,
                                      double dt_s = 0.0)
{
    if (!cfg.range_scatter_hump_enabled || ranges_m.empty()) return;
    const std::size_t n        = ranges_m.size();
    const bool        sync_int = intensities != nullptr && intensities->size() == n;
    const double      s_log    = std::max(0.0, cfg.range_scatter_hump_patch_log_std);
    const double      rho      = std::clamp(cfg.range_scatter_hump_spatial_corr, 0.0, 0.999);
    const double      innov_s  = s_log * std::sqrt(std::max(0.0, 1.0 - rho * rho));
    std::normal_distribution<double> zdist(0.0, 1.0);

    if (!state.initialized || state.g_beam.size() != n)
    {
        state.g_beam.assign(n, 0.0f);
        if (s_log > 0.0)
        {
            double cur = s_log * zdist(rng);
            for (int w = 0; w < 32; ++w) cur = rho * cur + innov_s * zdist(rng);
            for (std::size_t i = 0; i < n; ++i)
            {
                cur             = rho * cur + innov_s * zdist(rng);
                state.g_beam[i] = static_cast<float>(cur);
            }
        }
        state.initialized = true;
    }
    else if (s_log > 0.0 && std::isfinite(dt_s) && dt_s > 0.0)
    {
        const double v_eff  = (std::isfinite(linear_speed_mps) && linear_speed_mps > 0.0) ? linear_speed_mps : 0.0;
        const double w_eff  = (std::isfinite(angular_speed_radps) && angular_speed_radps > 0.0) ? angular_speed_radps : 0.0;
        const double u_move = (v_eff * dt_s) / 0.25 + (w_eff * dt_s) / 0.25;
        if (u_move > 1e-6)
        {
            const double alpha = std::exp(-u_move);
            const double beta  = std::sqrt(std::max(0.0, 1.0 - alpha * alpha));
            double       cur   = s_log * zdist(rng);
            for (int w = 0; w < 32; ++w) cur = rho * cur + innov_s * zdist(rng);
            for (std::size_t i = 0; i < n; ++i)
            {
                cur             = rho * cur + innov_s * zdist(rng);
                state.g_beam[i] = static_cast<float>(alpha * static_cast<double>(state.g_beam[i]) + beta * cur);
            }
        }
    }

    for (std::size_t i = 0; i < n; ++i)
    {
        const double r = static_cast<double>(ranges_m[i]);
        if (!std::isfinite(r) || r <= 0.0) continue;
        const double sigma = rangeScatterHumpSigma(cfg, r, static_cast<double>(state.g_beam[i]));
        const double noisy = r + zdist(rng) * sigma;
        if (!std::isfinite(noisy) || noisy < cfg.min_range_m || noisy > cfg.max_range_m)
        {
            ranges_m[i] = 0.0f;
            if (sync_int) (*intensities)[i] = 0.0f;
        }
        else
        {
            ranges_m[i] = static_cast<float>(noisy);
        }
    }
}

struct EdgeVeilingHit
{
    uint32_t beam_idx         = 0u;
    double   orig_range_m     = 0.0;
    double   far_range_m      = 0.0;
    double   mixed_range_m    = 0.0;
};

inline void applyEdgeVeilingPass(const SweptLidarNoiseConfig &cfg,
                                 std::vector<float> &ranges_m,
                                 std::mt19937 &rng,
                                 std::vector<EdgeVeilingHit> *hits_out = nullptr,
                                 std::vector<float> *intensities = nullptr,
                                 std::vector<float> *orig_scratch = nullptr)
{
    if (cfg.edge_veiling_prob <= 0.0 || ranges_m.size() < 2u) return;
    const bool sync_int = intensities != nullptr && intensities->size() == ranges_m.size();
    std::vector<float> local_orig;
    std::vector<float> &orig = orig_scratch ? *orig_scratch : local_orig;
    orig.assign(ranges_m.begin(), ranges_m.end());
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::uniform_real_distribution<double> ufrac(cfg.edge_veiling_min_frac, cfg.edge_veiling_max_frac);

    for (std::size_t i = 0; i < orig.size(); ++i)
    {
        const double r = static_cast<double>(orig[i]);
        if (r <= 0.0) continue;

        double best_far = 0.0;
        if (i > 0 && orig[i - 1] > 0.0 && static_cast<double>(orig[i - 1]) - r >= cfg.edge_jump_m)
        {
            best_far = std::max(best_far, static_cast<double>(orig[i - 1]));
        }
        if (i + 1 < orig.size() && orig[i + 1] > 0.0 && static_cast<double>(orig[i + 1]) - r >= cfg.edge_jump_m)
        {
            best_far = std::max(best_far, static_cast<double>(orig[i + 1]));
        }
        if (best_far <= 0.0) continue;
        if (u01(rng) >= cfg.edge_veiling_prob) continue;

        const double mixed = r + ufrac(rng) * (best_far - r);
        if (mixed >= cfg.min_range_m && mixed <= cfg.max_range_m &&
            (cfg.stray_min_range_m <= 0.0 || mixed >= cfg.stray_min_range_m))
        {
            ranges_m[i] = static_cast<float>(mixed);
            if (sync_int && (*intensities)[i] <= 0.0f) (*intensities)[i] = cfg.normal_intensity;
            if (hits_out)
            {
                hits_out->push_back({static_cast<uint32_t>(i), r, best_far, mixed});
            }
        }
    }
}

// Perturb depth-discontinuity edge beams by a bounded offset in [edge_stray_offset_min_m, edge_stray_offset_max_m].
// Consumes zero RNG draws when edge_stray_prob <= 0.
inline void applyEdgeStrayPass(const SweptLidarNoiseConfig &cfg,
                               std::vector<float> &ranges_m,
                               std::mt19937 &rng,
                               std::vector<float> *intensities = nullptr,
                               std::vector<float> *orig_scratch = nullptr)
{
    if (cfg.edge_stray_prob <= 0.0 || ranges_m.size() < 2u) return;
    const bool sync_int = intensities != nullptr && intensities->size() == ranges_m.size();
    std::vector<float> local_orig;
    std::vector<float> &orig = orig_scratch ? *orig_scratch : local_orig;
    orig.assign(ranges_m.begin(), ranges_m.end());
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::uniform_real_distribution<double> uoff(cfg.edge_stray_offset_min_m, cfg.edge_stray_offset_max_m);

    for (std::size_t i = 0; i < orig.size(); ++i)
    {
        const double r = static_cast<double>(orig[i]);
        if (r <= 0.0) continue;

        bool has_far_jump  = false;
        bool has_near_jump = false;
        if (i > 0 && orig[i - 1] > 0.0)
        {
            const double diff = static_cast<double>(orig[i - 1]) - r;
            if (diff >= cfg.edge_stray_jump_m) has_far_jump = true;
            if (-diff >= cfg.edge_stray_jump_m) has_near_jump = true;
        }
        if (i + 1 < orig.size() && orig[i + 1] > 0.0)
        {
            const double diff = static_cast<double>(orig[i + 1]) - r;
            if (diff >= cfg.edge_stray_jump_m) has_far_jump = true;
            if (-diff >= cfg.edge_stray_jump_m) has_near_jump = true;
        }
        if (!has_far_jump && !has_near_jump) continue;
        if (u01(rng) >= cfg.edge_stray_prob) continue;

        const double delta     = uoff(rng);
        const double perturbed = has_far_jump ? (r + delta) : (r - delta);
        if (perturbed >= cfg.min_range_m && perturbed <= cfg.max_range_m &&
            (cfg.stray_min_range_m <= 0.0 || perturbed >= cfg.stray_min_range_m))
        {
            ranges_m[i] = static_cast<float>(perturbed);
            if (sync_int && (*intensities)[i] <= 0.0f) (*intensities)[i] = cfg.normal_intensity;
        }
    }
}

// Persistent per-beam latent AR(1) state for finite-spot edge artifacts.
// Preallocates scratch buffers on first enabled scan so steady-state scans allocate zero memory.
struct FiniteSpotEdgeState
{
    std::vector<float> z_fire;
    std::vector<float> z_val;
    std::vector<float> u_beam_fire;
    std::vector<float> u_beam_val;
    std::vector<float> e_fire;
    std::vector<float> e_val;
    std::vector<float> orig_ranges;
    bool               initialized = false;

    void reset()
    {
        z_fire.clear();
        z_val.clear();
        u_beam_fire.clear();
        u_beam_val.clear();
        e_fire.clear();
        e_val.clear();
        orig_ranges.clear();
        initialized = false;
    }
};

// Finite-spot 2D LiDAR edge artifact pass (mixed-pixel inverse-square optical return + near-field
// leading-edge walk). Consumes zero RNG draws and leaves buffers bit-identical when !cfg.edge_spot_enabled.
// When edge_spot_short_motion_{v_mps,w_radps} > 0, SHORT returns are gated to 0 at standstill and
// ramp linearly to full rate above the reference motion speed, while edge_spot_peak_prob scales by
// edge_spot_stationary_prob_scale at standstill.
inline void applyFiniteSpotEdgePass(const SweptLidarNoiseConfig &cfg,
                                    double angle_inc_rad,
                                    std::vector<float> &ranges_m,
                                    FiniteSpotEdgeState &state,
                                    std::mt19937 &rng,
                                    std::vector<float> *intensities = nullptr,
                                    double linear_speed_mps = 0.0,
                                    double angular_speed_radps = 0.0)
{
    if (!cfg.edge_spot_enabled || ranges_m.size() < 2u) return;
    const double dtheta = std::abs(angle_inc_rad);
    if (!std::isfinite(dtheta) || dtheta <= 1e-9 || cfg.edge_spot_peak_prob <= 0.0) return;

    const bool motion_gated =
        (cfg.edge_spot_short_motion_v_mps > 0.0 || cfg.edge_spot_short_motion_w_radps > 0.0);
    const double rho_beam = (std::isfinite(cfg.edge_spot_beam_corr) && cfg.edge_spot_beam_corr > 0.0)
                                ? std::clamp(cfg.edge_spot_beam_corr, 0.0, 0.999)
                                : 0.0;
    double motion_scale = 1.0;
    if (motion_gated || rho_beam > 0.0)
    {
        const double v     = (std::isfinite(linear_speed_mps) && linear_speed_mps > 0.0) ? linear_speed_mps : 0.0;
        const double w     = (std::isfinite(angular_speed_radps) && angular_speed_radps > 0.0) ? angular_speed_radps : 0.0;
        const double v_ref = motion_gated ? cfg.edge_spot_short_motion_v_mps : 0.05;
        const double w_ref = motion_gated ? cfg.edge_spot_short_motion_w_radps : 0.15;
        double       m     = 0.0;
        if (v_ref > 0.0) m = std::max(m, v / v_ref);
        if (w_ref > 0.0) m = std::max(m, w / w_ref);
        constexpr double kStandstillDeadband = 0.05;
        motion_scale = (m <= kStandstillDeadband)
                           ? 0.0
                           : std::clamp((m - kStandstillDeadband) / (1.0 - kStandstillDeadband), 0.0, 1.0);
    }
    const double prob_scale =
        motion_gated
            ? (cfg.edge_spot_stationary_prob_scale + (1.0 - cfg.edge_spot_stationary_prob_scale) * motion_scale)
            : 1.0;

    const std::size_t n        = ranges_m.size();
    const bool        sync_int = intensities != nullptr && intensities->size() == n;
    std::normal_distribution<double> norm(0.0, 1.0);

    if (rho_beam > 0.0)
    {
        const double rho_val = (std::isfinite(cfg.edge_spot_val_beam_corr) && cfg.edge_spot_val_beam_corr >= 0.0)
                                   ? std::clamp(cfg.edge_spot_val_beam_corr, 0.0, 0.99999)
                                   : rho_beam;
        const double s_rhof   = std::sqrt(rho_beam);
        const double s_1mrhof = std::sqrt(std::max(0.0, 1.0 - rho_beam));
        const double s_rhov   = std::sqrt(rho_val);
        const double s_1mrhov = std::sqrt(std::max(0.0, 1.0 - rho_val));
        if (!state.initialized || state.z_fire.size() != n || state.z_val.size() != n ||
            state.u_beam_fire.size() != n || state.u_beam_val.size() != n || state.e_fire.size() != n ||
            state.e_val.size() != n)
        {
            state.z_fire.resize(n);
            state.z_val.resize(n);
            state.u_beam_fire.resize(n);
            state.u_beam_val.resize(n);
            state.e_fire.resize(n);
            state.e_val.resize(n);
            for (std::size_t j = 0; j < n; ++j)
            {
                const double uf      = norm(rng);
                const double uv      = norm(rng);
                const double ef      = norm(rng);
                const double ev      = norm(rng);
                state.u_beam_fire[j] = static_cast<float>(uf);
                state.u_beam_val[j]  = static_cast<float>(uv);
                state.e_fire[j]      = static_cast<float>(ef);
                state.e_val[j]       = static_cast<float>(ev);
                state.z_fire[j]      = static_cast<float>(s_rhof * uf + s_1mrhof * ef);
                state.z_val[j]       = static_cast<float>(s_rhov * uv + s_1mrhov * ev);
            }
            state.initialized = true;
        }
        else
        {
            // One continuous law: beam-tied latent (u_beam_*) stays locked at standstill (a_beam = 1)
            // and decays smoothly to fresh draws (a_beam = 0) as robot motion rises.
            const double a_beam = std::clamp(1.0 - motion_scale, 0.0, 1.0);
            const double s_beam = std::sqrt(std::max(0.0, 1.0 - a_beam * a_beam));
            const double rf     = cfg.edge_spot_temporal_corr;
            const double rv     = cfg.edge_spot_val_temporal_corr;
            const double sf     = std::sqrt(std::max(0.0, 1.0 - rf * rf));
            const double sv     = std::sqrt(std::max(0.0, 1.0 - rv * rv));
            for (std::size_t j = 0; j < n; ++j)
            {
                double uf = static_cast<double>(state.u_beam_fire[j]);
                double uv = static_cast<double>(state.u_beam_val[j]);
                if (a_beam < 1.0)
                {
                    uf                   = a_beam * uf + s_beam * norm(rng);
                    uv                   = a_beam * uv + s_beam * norm(rng);
                    state.u_beam_fire[j] = static_cast<float>(uf);
                    state.u_beam_val[j]  = static_cast<float>(uv);
                }
                const double ef = rf * static_cast<double>(state.e_fire[j]) + sf * norm(rng);
                const double ev = rv * static_cast<double>(state.e_val[j]) + sv * norm(rng);
                state.e_fire[j] = static_cast<float>(ef);
                state.e_val[j]  = static_cast<float>(ev);
                state.z_fire[j] = static_cast<float>(s_rhof * uf + s_1mrhof * ef);
                state.z_val[j]  = static_cast<float>(s_rhov * uv + s_1mrhov * ev);
            }
        }
    }
    else if (!state.initialized || state.z_fire.size() != n || state.z_val.size() != n)
    {
        state.z_fire.resize(n);
        state.z_val.resize(n);
        for (std::size_t j = 0; j < n; ++j)
        {
            state.z_fire[j] = static_cast<float>(norm(rng));
            state.z_val[j]  = static_cast<float>(norm(rng));
        }
        state.initialized = true;
    }
    else
    {
        const double rf = cfg.edge_spot_temporal_corr;
        const double rv = cfg.edge_spot_val_temporal_corr;
        const double sf = std::sqrt(std::max(0.0, 1.0 - rf * rf));
        const double sv = std::sqrt(std::max(0.0, 1.0 - rv * rv));
        for (std::size_t j = 0; j < n; ++j)
        {
            state.z_fire[j] = static_cast<float>(rf * static_cast<double>(state.z_fire[j]) + sf * norm(rng));
            state.z_val[j]  = static_cast<float>(rv * static_cast<double>(state.z_val[j]) + sv * norm(rng));
        }
    }

    state.orig_ranges.assign(ranges_m.begin(), ranges_m.end());
    const auto  &orig      = state.orig_ranges;
    const double inv_sqrt2 = 0.70710678118654752440;
    const double sc        = cfg.edge_spot_spatial_val_corr;
    const double sc_comp   = std::sqrt(std::max(0.0, 1.0 - sc * sc));
    const double inv_sig_u = 1.0 / cfg.edge_spot_sigma_u;

    for (std::size_t i = 0; i < n; ++i)
    {
        const double rn = static_cast<double>(orig[i]);
        if (!std::isfinite(rn) || rn <= 0.0) continue;

        const double half_spot =
            cfg.edge_spot_half_div_rad + cfg.edge_spot_half_aperture_m / std::max(rn, cfg.min_range_m);
        const int max_steps =
            std::min(8, static_cast<int>(std::floor(cfg.edge_spot_u_cutoff * half_spot / dtheta)));
        if (max_steps < 1) continue;

        for (int dir_out : {-1, 1})
        {
            const std::ptrdiff_t j1 = static_cast<std::ptrdiff_t>(i) + dir_out;
            if (j1 < 0 || j1 >= static_cast<std::ptrdiff_t>(n)) continue;
            const double rf1 = static_cast<double>(orig[static_cast<std::size_t>(j1)]);
            if (!std::isfinite(rf1) || rf1 < rn + cfg.edge_spot_jump_m) continue;

            double z_edge_val = 0.0;
            for (int st = 1; st <= max_steps; ++st)
            {
                const std::ptrdiff_t j_signed = static_cast<std::ptrdiff_t>(i) + static_cast<std::ptrdiff_t>(dir_out * st);
                if (j_signed < 0 || j_signed >= static_cast<std::ptrdiff_t>(n)) break;
                const std::size_t j  = static_cast<std::size_t>(j_signed);
                const double      rf = static_cast<double>(orig[j]);
                if (!std::isfinite(rf) || rf < rn + cfg.edge_spot_jump_m) break;

                const double u = (static_cast<double>(st) * dtheta) / half_spot;
                if (u > cfg.edge_spot_u_cutoff) break;

                const double p_fire =
                    prob_scale * cfg.edge_spot_peak_prob * std::exp(-0.5 * (u * inv_sig_u) * (u * inv_sig_u));
                double z_fire_j = static_cast<double>(state.z_fire[j]);
                if (rho_beam > 0.0 && cfg.edge_spot_beam_corr_ratio_mid > 0.0 &&
                    cfg.edge_spot_beam_corr_ratio_width > 0.0)
                {
                    const double ratio   = rf / std::max(rn, cfg.min_range_m);
                    const double arg     = std::clamp((ratio - cfg.edge_spot_beam_corr_ratio_mid) /
                                                      cfg.edge_spot_beam_corr_ratio_width,
                                                      -40.0, 40.0);
                    const double rho_eff = rho_beam / (1.0 + std::exp(arg));
                    z_fire_j = std::sqrt(rho_eff) * static_cast<double>(state.u_beam_fire[j]) +
                               std::sqrt(std::max(0.0, 1.0 - rho_eff)) * static_cast<double>(state.e_fire[j]);
                }
                const double u_fire = 0.5 * std::erfc(-z_fire_j * inv_sqrt2);
                if (u_fire >= p_fire) break;

                const double z_raw = static_cast<double>(state.z_val[j]);
                const double z_eff = (st == 1) ? z_raw : (sc * z_edge_val + sc_comp * z_raw);
                if (st == 1) z_edge_val = z_eff;

                const double q = 0.5 * std::erfc(-z_eff * inv_sqrt2);
                double       p_sh =
                    cfg.edge_spot_short_prob_near *
                    std::exp(-std::max(0.0, rn - 0.35) / cfg.edge_spot_short_decay_r_m);
                if (cfg.edge_spot_short_step_peak_m > 0.0 && cfg.edge_spot_short_step_sigma_m > 0.0)
                {
                    const double z_step =
                        ((rf - rn) - cfg.edge_spot_short_step_peak_m) / cfg.edge_spot_short_step_sigma_m;
                    p_sh *= std::exp(-0.5 * z_step * z_step);
                }

                double r_new = rf;
                if (p_sh > 0.0 && q < p_sh)
                {
                    const double v = q / std::max(p_sh, 1e-6);
                    const double dr_walk =
                        cfg.edge_spot_short_walk_min_m +
                        (cfg.edge_spot_short_walk_max_m - cfg.edge_spot_short_walk_min_m) * v;
                    r_new = std::max(cfg.min_range_m, rn - dr_walk);
                }
                else
                {
                    const double alpha    = 0.5 * std::erfc(u * inv_sqrt2);
                    const double v        = (q - p_sh) / std::max(1.0 - p_sh, 1e-6);
                    const double log_beta = cfg.edge_spot_refl_log_mean + cfg.edge_spot_refl_log_std * (1.0 - 2.0 * v);
                    const double beta     = std::exp(log_beta);
                    const double p_exp    = cfg.edge_spot_range_power;
                    const double w_fg     = (p_exp == 2.0) ? (beta * alpha / (rn * rn)) : (beta * alpha * std::pow(rn, -p_exp));
                    const double w_bg     = (p_exp == 2.0) ? ((1.0 - alpha) / (rf * rf)) : ((1.0 - alpha) * std::pow(rf, -p_exp));
                    r_new                 = (w_fg * rn + w_bg * rf) / (w_fg + w_bg);
                }
                r_new = std::clamp(r_new, cfg.min_range_m, cfg.max_range_m);

                const float r_new_f = static_cast<float>(r_new);
                if (ranges_m[j] == orig[j] || r_new_f < ranges_m[j])
                {
                    ranges_m[j] = r_new_f;
                    if (sync_int && (*intensities)[j] <= 0.0f) (*intensities)[j] = cfg.normal_intensity;
                }
            }
        }
    }
}

// Applies SICK TiM571 heavy-tail range perturbations and 1..N beam contiguous burst dropouts.
inline void applyHeavyTailAndBurstDropoutPass(const SweptLidarNoiseConfig &cfg,
                                              std::vector<float> &ranges_m,
                                              std::mt19937 &rng,
                                              std::vector<float> *intensities = nullptr)
{
    if (ranges_m.empty()) return;
    if (cfg.heavy_tail_prob <= 0.0 && cfg.burst_dropout_prob <= 0.0) return;
    const bool sync_int = intensities != nullptr && intensities->size() == ranges_m.size();

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::normal_distribution<double>       norm(0.0, 1.0);
    const uint32_t                         max_len = std::max<uint32_t>(1u, cfg.burst_dropout_max_len);
    std::uniform_int_distribution<uint32_t> burst_len_dist(1u, max_len);

    std::size_t i = 0;
    while (i < ranges_m.size())
    {
        const double r = static_cast<double>(ranges_m[i]);
        if (r <= 0.0)
        {
            ++i;
            continue;
        }
        if (cfg.burst_dropout_prob > 0.0 && u01(rng) < cfg.burst_dropout_prob)
        {
            const uint32_t len = burst_len_dist(rng);
            for (uint32_t k = 0; k < len && (i + k) < ranges_m.size(); ++k)
            {
                ranges_m[i + k] = 0.0f;
                if (sync_int) (*intensities)[i + k] = 0.0f;
            }
            i += len;
            continue;
        }
        if (cfg.heavy_tail_prob > 0.0 && cfg.heavy_tail_std_m > 0.0 && u01(rng) < cfg.heavy_tail_prob)
        {
            const double base_sigma = rangeNoiseSigma(cfg, r);
            const double extra_var  = cfg.heavy_tail_std_m * cfg.heavy_tail_std_m - base_sigma * base_sigma;
            const double extra_std  = extra_var > 0.0 ? std::sqrt(extra_var) : cfg.heavy_tail_std_m;
            const double perturbed  = r + extra_std * norm(rng);
            if (std::isfinite(perturbed) && perturbed >= cfg.min_range_m && perturbed <= cfg.max_range_m)
            {
                ranges_m[i] = static_cast<float>(perturbed);
            }
            else
            {
                ranges_m[i] = 0.0f;
                if (sync_int) (*intensities)[i] = 0.0f;
            }
        }
        ++i;
    }
}

// Applies incidence/grazing-angle range scatter & dropout and optional stray near-field clutter hits.
// Uses exact analytic cos_incidences[i] when provided (>= 0), falling back to neighbor-slope estimation.
// When grazing_noise_scale_m == 0, grazing_dropout_prob == 0, and stray_clutter_prob == 0, consumes zero RNG draws.
inline void applyGrazingAndClutterPass(const SweptLidarNoiseConfig &cfg,
                                       double angle_increment_rad,
                                       std::vector<float> &ranges_m,
                                       std::mt19937 &rng,
                                       std::vector<float> *intensities = nullptr,
                                       const std::vector<float> *cos_incidences = nullptr,
                                       std::vector<float> *orig_scratch = nullptr)
{
    if (ranges_m.empty()) return;
    const bool has_cos = cos_incidences != nullptr && cos_incidences->size() == ranges_m.size();
    const bool do_grazing =
        (cfg.grazing_noise_scale_m > 0.0 || cfg.grazing_dropout_prob > 0.0) &&
        (has_cos || (std::isfinite(angle_increment_rad) && std::abs(angle_increment_rad) > 1e-9 && ranges_m.size() >= 2u));
    const bool do_clutter = cfg.stray_clutter_prob > 0.0;
    if (!do_grazing && !do_clutter) return;
    const bool sync_int = intensities != nullptr && intensities->size() == ranges_m.size();

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::normal_distribution<double>       norm(0.0, 1.0);

    if (do_grazing)
    {
        const double        dtheta = std::abs(angle_increment_rad);
        std::vector<float>  local_orig;
        std::vector<float> &orig = orig_scratch ? *orig_scratch : local_orig;
        orig.assign(ranges_m.begin(), ranges_m.end());
        for (std::size_t i = 0; i < orig.size(); ++i)
        {
            const double r = static_cast<double>(orig[i]);
            if (r <= 0.0) continue;

            double tan_inc = -1.0;
            if (has_cos && std::isfinite((*cos_incidences)[i]) && (*cos_incidences)[i] >= 0.0f)
            {
                const double c = std::clamp(static_cast<double>((*cos_incidences)[i]), 1e-3, 1.0);
                tan_inc        = std::sqrt(std::max(0.0, 1.0 - c * c)) / c;
            }
            else if (std::isfinite(dtheta) && dtheta > 1e-9 && orig.size() >= 2u)
            {
                // Fallback: estimate local slope |dr / (r * dtheta)| = |tan(theta_inc)| via smoother valid neighbor.
                double best_dr = -1.0;
                if (i > 0 && orig[i - 1] > 0.0)
                {
                    const double dr = std::abs(r - static_cast<double>(orig[i - 1]));
                    if (dr < cfg.edge_jump_m) best_dr = dr;
                }
                if (i + 1 < orig.size() && orig[i + 1] > 0.0)
                {
                    const double dr = std::abs(static_cast<double>(orig[i + 1]) - r);
                    if (dr < cfg.edge_jump_m) best_dr = (best_dr < 0.0) ? dr : std::min(best_dr, dr);
                }
                if (best_dr >= 0.0) tan_inc = best_dr / std::max(r * dtheta, 1e-4);
            }
            if (tan_inc <= cfg.grazing_grad_threshold) continue;
            const double excess = std::min(tan_inc - cfg.grazing_grad_threshold, 10.0);

            if (cfg.grazing_dropout_prob > 0.0)
            {
                const double drop_p = std::clamp(cfg.grazing_dropout_prob * std::min(1.0, excess * 0.5), 0.0, 1.0);
                if (u01(rng) < drop_p)
                {
                    ranges_m[i] = 0.0f;
                    if (sync_int) (*intensities)[i] = 0.0f;
                    continue;
                }
            }
            if (cfg.grazing_noise_scale_m > 0.0)
            {
                const double noisy = r + cfg.grazing_noise_scale_m * excess * norm(rng);
                if (std::isfinite(noisy) && noisy >= cfg.min_range_m && noisy <= cfg.max_range_m)
                {
                    ranges_m[i] = static_cast<float>(noisy);
                }
                else
                {
                    ranges_m[i] = 0.0f;
                    if (sync_int) (*intensities)[i] = 0.0f;
                }
            }
        }
    }

    if (do_clutter)
    {
        const double lo = std::max(cfg.min_range_m, cfg.stray_clutter_min_range_m);
        const double hi = std::min(cfg.max_range_m, cfg.stray_clutter_max_range_m);
        if (hi > lo)
        {
            std::uniform_real_distribution<double> uclutter(lo, hi);
            for (std::size_t i = 0; i < ranges_m.size(); ++i)
            {
                if (u01(rng) >= cfg.stray_clutter_prob) continue;
                const double c_r = uclutter(rng);
                if (ranges_m[i] <= 0.0f || c_r < static_cast<double>(ranges_m[i]))
                {
                    ranges_m[i] = static_cast<float>(c_r);
                    if (sync_int) (*intensities)[i] = cfg.normal_intensity;
                }
            }
        }
    }
}

// Persistent per-beam Gaussian latent state for the unified signal-margin dropout law.
struct SignalMarginDropoutState
{
    std::vector<double> z_drop;

    void reset() { z_drop.clear(); }
};

// Unified optical signal-margin dropout pass replacing independent baseline/burst/low-remission/grazing
// dropout passes on calibrated LiDARs. Uses received link-budget margin
//   S_i = rho_rel_i * clamp(cos_inc_i, 0.25, 1.0) / (1 + (r_i / r_sat)^2),
//   p_drop(S_i) = 1 / (1 + (S_i / S_0)^slope)
// driven by a stationary N(0, 1) spatially- and motion-coupled temporally-correlated Gaussian field.
// Consumes zero RNG draws when cfg.signal_dropout_s0 <= 0.0.
inline void applySignalMarginDropoutPass(const SweptLidarNoiseConfig &cfg,
                                         std::vector<float> &ranges_m,
                                         SignalMarginDropoutState &state,
                                         std::mt19937 &rng,
                                         std::vector<float> *intensities = nullptr,
                                         const std::vector<float> *cos_incidences = nullptr,
                                         const std::vector<uint8_t> *low_remission = nullptr,
                                         double linear_speed_mps = 0.0,
                                         double angular_speed_radps = 0.0)
{
    if (cfg.signal_dropout_s0 <= 0.0 || ranges_m.empty()) return;
    const std::size_t n = ranges_m.size();
    const bool        sync_int = intensities != nullptr && intensities->size() == n;
    const bool        has_cos  = cos_incidences != nullptr && cos_incidences->size() == n;
    const bool        has_low  = low_remission != nullptr && low_remission->size() == n;

    const double rho_s    = std::clamp(cfg.signal_dropout_spatial_corr, 0.0, 0.99);
    const double s_innov  = std::sqrt(std::max(0.0, 1.0 - rho_s * rho_s));
    const double v_mag    = (std::isfinite(linear_speed_mps) && linear_speed_mps > 0.0) ? linear_speed_mps : 0.0;
    const double w_mag    = (std::isfinite(angular_speed_radps) && angular_speed_radps > 0.0) ? angular_speed_radps : 0.0;
    const double rho_rest = std::clamp(cfg.signal_dropout_rest_corr, 0.0, 0.999);
    const double rho_t    = rho_rest * std::exp(-(v_mag / 0.08 + w_mag / 0.08));
    const double t_innov  = std::sqrt(std::max(0.0, 1.0 - rho_t * rho_t));

    std::normal_distribution<double> norm(0.0, 1.0);
    const bool                       first_scan = (state.z_drop.size() != n);
    if (first_scan) state.z_drop.assign(n, 0.0);

    const double inv_sqrt2 = 0.70710678118654752440;
    const double r_sat     = std::max(cfg.signal_dropout_r_sat_m, 0.1);
    const double low_ratio =
        (cfg.normal_intensity > 0.0f)
            ? std::clamp(static_cast<double>(cfg.low_remission_intensity) / static_cast<double>(cfg.normal_intensity),
                         0.01, 1.0)
            : 0.22;

    double eps_prev = 0.0;
    for (std::size_t i = 0; i < n; ++i)
    {
        const double eps = (i == 0u) ? norm(rng) : (rho_s * eps_prev + s_innov * norm(rng));
        eps_prev         = eps;
        state.z_drop[i]  = first_scan ? eps : (rho_t * state.z_drop[i] + t_innov * eps);

        const double r = static_cast<double>(ranges_m[i]);
        if (!std::isfinite(r) || r <= 0.0) continue;

        const double cos_eff =
            (has_cos && std::isfinite((*cos_incidences)[i]) && (*cos_incidences)[i] >= 0.0f)
                ? std::clamp(static_cast<double>((*cos_incidences)[i]), 0.25, 1.0)
                : 1.0;
        const double rho_rel = (has_low && (*low_remission)[i] != 0u) ? low_ratio : 1.0;
        const double rr      = r / r_sat;
        const double s_marg  = (rho_rel * cos_eff) / (1.0 + rr * rr);
        const double ratio   = std::max(s_marg, 1e-9) / cfg.signal_dropout_s0;
        const double p_drop  = 1.0 / (1.0 + std::pow(ratio, cfg.signal_dropout_slope));
        const double u_cdf   = 0.5 * std::erfc(-state.z_drop[i] * inv_sqrt2);
        if (u_cdf < p_drop)
        {
            ranges_m[i] = 0.0f;
            if (sync_int) (*intensities)[i] = 0.0f;
        }
    }
}

// Parse 'range_m:prob,...' knot table into strictly ascending MultipathRangeKnot entries.
inline bool parseMultipathRangeTable(const std::string &spec,
                                     std::vector<MultipathRangeKnot> &out,
                                     std::string *error = nullptr)
{
    out.clear();
    std::size_t pos = 0;
    while (pos < spec.size())
    {
        while (pos < spec.size() &&
               (spec[pos] == ' ' || spec[pos] == '\t' || spec[pos] == '\r' || spec[pos] == '\n' || spec[pos] == ','))
        {
            ++pos;
        }
        if (pos >= spec.size()) break;
        std::size_t end = pos;
        while (end < spec.size() &&
               spec[end] != ' ' && spec[end] != '\t' && spec[end] != '\r' && spec[end] != '\n' && spec[end] != ',')
        {
            ++end;
        }
        const std::string tok   = spec.substr(pos, end - pos);
        const std::size_t colon = tok.find(':');
        if (colon == std::string::npos || colon == 0 || colon + 1 >= tok.size())
        {
            if (error) *error = "invalid multipath_behind_range_table token '" + tok + "' (expected range_m:prob)";
            out.clear();
            return false;
        }
        const std::string r_str = tok.substr(0, colon);
        const std::string p_str = tok.substr(colon + 1);
        char             *r_end = nullptr;
        char             *p_end = nullptr;
        const double      rm    = std::strtod(r_str.c_str(), &r_end);
        const double      pr    = std::strtod(p_str.c_str(), &p_end);
        if (r_end != r_str.c_str() + r_str.size() || p_end != p_str.c_str() + p_str.size() ||
            !std::isfinite(rm) || rm < 0.0 || !std::isfinite(pr) || pr < 0.0 || pr > 1.0)
        {
            if (error) *error = "out-of-range multipath_behind_range_table knot '" + tok + "'";
            out.clear();
            return false;
        }
        out.push_back({rm, pr});
        pos = end;
    }
    std::sort(out.begin(), out.end(), [](const MultipathRangeKnot &a, const MultipathRangeKnot &b) {
        return a.range_m < b.range_m;
    });
    for (std::size_t i = 1; i < out.size(); ++i)
    {
        if (std::abs(out[i].range_m - out[i - 1].range_m) <= 1e-9)
        {
            if (error) *error = "duplicate multipath_behind_range_table knot range";
            out.clear();
            return false;
        }
    }
    return true;
}

inline double evaluateMultipathBehindProb(const SweptLidarNoiseConfig &cfg, double range_m)
{
    const auto &tbl = cfg.multipath_behind_range_table;
    if (tbl.empty()) return cfg.multipath_behind_prob;
    if (range_m <= tbl.front().range_m) return tbl.front().prob;
    if (range_m >= tbl.back().range_m) return tbl.back().prob;
    for (std::size_t k = 1; k < tbl.size(); ++k)
    {
        if (range_m <= tbl[k].range_m)
        {
            const double span = tbl[k].range_m - tbl[k - 1].range_m;
            const double t    = (span > 1e-9) ? ((range_m - tbl[k - 1].range_m) / span) : 0.0;
            return tbl[k - 1].prob + t * (tbl[k].prob - tbl[k - 1].prob);
        }
    }
    return tbl.back().prob;
}

// Applies behind-obstacle secondary-bounce multipath echoes: r_mp = r + Uniform(min_m, max_m)
// with attenuated remission intensity. Zero RNG draws when disabled (prob <= 0 and table empty).
inline void applyMultipathBehindPass(const SweptLidarNoiseConfig &cfg,
                                     std::vector<float> &ranges_m,
                                     std::mt19937 &rng,
                                     std::vector<float> *intensities = nullptr)
{
    const bool has_table = !cfg.multipath_behind_range_table.empty();
    if (ranges_m.empty() || (!has_table && cfg.multipath_behind_prob <= 0.0)) return;
    const double lo = std::max(0.0, cfg.multipath_behind_min_m);
    const double hi = std::max(lo, cfg.multipath_behind_max_m);
    if (!std::isfinite(lo) || !std::isfinite(hi) || hi <= 0.0) return;
    const bool  sync_int  = intensities != nullptr && intensities->size() == ranges_m.size();
    const float int_scale = static_cast<float>(std::clamp(cfg.multipath_intensity_scale, 0.01, 1.0));

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::uniform_real_distribution<double> udelta(lo, hi);

    for (std::size_t i = 0; i < ranges_m.size(); ++i)
    {
        const double r = static_cast<double>(ranges_m[i]);
        if (!std::isfinite(r) || r <= 0.0) continue;
        const double p_eff = has_table ? evaluateMultipathBehindProb(cfg, r) : cfg.multipath_behind_prob;
        if (p_eff <= 0.0 || u01(rng) >= p_eff) continue;
        const double r_mp = r + udelta(rng);
        if (std::isfinite(r_mp) && r_mp >= cfg.min_range_m && r_mp <= cfg.max_range_m &&
            (cfg.stray_min_range_m <= 0.0 || r_mp >= cfg.stray_min_range_m))
        {
            ranges_m[i] = static_cast<float>(r_mp);
            if (sync_int)
            {
                const float base_i = ((*intensities)[i] > 0.0f) ? (*intensities)[i] : cfg.normal_intensity;
                (*intensities)[i]  = base_i * int_scale;
            }
        }
    }
}

// Parse 'angle_deg:bias_deg,...' knot table into strictly ascending BearingBiasKnot entries.
inline bool parseBeamBearingBiasKnots(const std::string &spec,
                                      std::vector<BearingBiasKnot> &out,
                                      std::string *error = nullptr)
{
    out.clear();
    std::size_t pos = 0;
    while (pos < spec.size())
    {
        while (pos < spec.size() &&
               (spec[pos] == ' ' || spec[pos] == '\t' || spec[pos] == '\r' || spec[pos] == '\n' || spec[pos] == ','))
        {
            ++pos;
        }
        if (pos >= spec.size()) break;
        std::size_t end = pos;
        while (end < spec.size() &&
               spec[end] != ' ' && spec[end] != '\t' && spec[end] != '\r' && spec[end] != '\n' && spec[end] != ',')
        {
            ++end;
        }
        const std::string tok   = spec.substr(pos, end - pos);
        const std::size_t colon = tok.find(':');
        if (colon == std::string::npos || colon == 0 || colon + 1 >= tok.size())
        {
            if (error) *error = "invalid beam_bearing_bias_deg token '" + tok + "' (expected angle_deg:bias_deg)";
            out.clear();
            return false;
        }
        const std::string a_str = tok.substr(0, colon);
        const std::string b_str = tok.substr(colon + 1);
        char             *a_end = nullptr;
        char             *b_end = nullptr;
        const double      ang   = std::strtod(a_str.c_str(), &a_end);
        const double      bias  = std::strtod(b_str.c_str(), &b_end);
        if (a_end != a_str.c_str() + a_str.size() || b_end != b_str.c_str() + b_str.size() ||
            !std::isfinite(ang) || !std::isfinite(bias) || std::abs(bias) > 10.0)
        {
            if (error) *error = "out-of-range beam_bearing_bias_deg knot '" + tok + "'";
            out.clear();
            return false;
        }
        out.push_back({ang, bias});
        pos = end;
    }
    std::sort(out.begin(), out.end(), [](const BearingBiasKnot &a, const BearingBiasKnot &b) {
        return a.angle_deg < b.angle_deg;
    });
    for (std::size_t i = 1; i < out.size(); ++i)
    {
        if (std::abs(out[i].angle_deg - out[i - 1].angle_deg) <= 1e-9)
        {
            if (error) *error = "duplicate beam_bearing_bias_deg knot angle";
            out.clear();
            return false;
        }
    }
    return true;
}

// Evaluate systematic per-beam bearing distortion [rad] from bearing_scale_error and optional knot table.
// Returns exact 0.0 when bearing_scale_error == 0.0 and beam_bearing_bias_knots is empty.
inline double evaluateBeamBearingBiasRad(const SweptLidarNoiseConfig &cfg,
                                         double dev_bearing_rad,
                                         double angle_min_rad)
{
    if (cfg.bearing_scale_error == 0.0 && cfg.beam_bearing_bias_knots.empty()) return 0.0;
    constexpr double kPi       = 3.14159265358979323846;
    constexpr double kDegToRad = kPi / 180.0;
    constexpr double kRadToDeg = 180.0 / kPi;

    double delta_rad = 0.0;
    if (cfg.bearing_scale_error != 0.0)
    {
        delta_rad += cfg.bearing_scale_error * (dev_bearing_rad - angle_min_rad);
    }
    if (!cfg.beam_bearing_bias_knots.empty())
    {
        const auto  &knots   = cfg.beam_bearing_bias_knots;
        const double dev_deg = dev_bearing_rad * kRadToDeg;
        double       bias_deg = 0.0;
        if (dev_deg <= knots.front().angle_deg)
        {
            bias_deg = knots.front().bias_deg;
        }
        else if (dev_deg >= knots.back().angle_deg)
        {
            bias_deg = knots.back().bias_deg;
        }
        else
        {
            const auto it = std::upper_bound(
                knots.begin(), knots.end(), dev_deg,
                [](double val, const BearingBiasKnot &k) { return val < k.angle_deg; });
            const auto &hi = *it;
            const auto &lo = *(it - 1);
            const double t = (dev_deg - lo.angle_deg) / (hi.angle_deg - lo.angle_deg);
            bias_deg       = lo.bias_deg + t * (hi.bias_deg - lo.bias_deg);
        }
        delta_rad += bias_deg * kDegToRad;
    }
    return delta_rad;
}

inline SweptLidarNoiseConfig makeSweptLidarRealismConfig(const std::string &profile)
{
    SweptLidarNoiseConfig cfg{};
    if (profile == "tim571_calibrated")
    {
        cfg.min_range_m                = 0.05;
        cfg.max_range_m                = 25.0;
        cfg.range_noise_std_m          = 0.003;
        cfg.range_noise_per_m          = 0.0004;
        cfg.range_bias_rw_std          = 0.000018;
        cfg.range_bias_corr_time_s     = 1200.0;
        cfg.edge_veiling_prob          = 0.15;
        cfg.edge_jump_m                = 0.25;
        cfg.edge_stray_prob            = 0.015;
        cfg.edge_stray_jump_m          = 0.25;
        cfg.edge_stray_offset_min_m    = 0.13;
        cfg.edge_stray_offset_max_m    = 0.45;
        cfg.heavy_tail_prob            = 0.005;
        cfg.heavy_tail_std_m           = 0.012;
        cfg.burst_dropout_prob         = 0.001;
        cfg.burst_dropout_max_len      = 4u;
        cfg.baseline_dropout_prob      = 0.0003;
        cfg.low_remission_max_range_m  = 8.0;
        cfg.low_remission_dropout_prob = 0.02;
        cfg.grazing_noise_scale_m      = 0.002;
        cfg.grazing_grad_threshold     = 0.04;
        cfg.grazing_dropout_prob       = 0.05;
        cfg.stray_clutter_prob         = 0.0005;
        cfg.multipath_behind_prob      = 0.005;
        cfg.multipath_behind_min_m     = 0.60;
        cfg.multipath_behind_max_m     = 2.60;
        cfg.multipath_intensity_scale  = 0.72;
        cfg.period_jitter_std_s        = 0.00015;
    }
    else if (profile == "stl27l_calibrated")
    {
        cfg.min_range_m                = 0.03;
        cfg.max_range_m                = 25.0;
        cfg.range_noise_std_m          = 0.002;
        cfg.range_noise_per_m          = 0.0006;
        cfg.edge_veiling_prob          = 0.10;
        cfg.edge_jump_m                = 0.25;
        cfg.edge_stray_prob            = 0.02;
        cfg.edge_stray_jump_m          = 0.25;
        cfg.edge_stray_offset_min_m    = 0.13;
        cfg.edge_stray_offset_max_m    = 0.45;
        cfg.baseline_dropout_prob      = 0.005;
        cfg.low_remission_max_range_m  = 10.0;
        cfg.low_remission_dropout_prob = 0.03;
        cfg.grazing_noise_scale_m      = 0.003;
        cfg.grazing_grad_threshold     = 0.04;
        cfg.grazing_dropout_prob       = 0.05;
        cfg.period_jitter_std_s        = 0.00040;
    }
    else if (profile == "lds03_calibrated")
    {
        cfg.min_range_m               = 0.05;
        cfg.max_range_m               = 12.0;
        cfg.range_noise_std_m         = 0.010;
        cfg.range_noise_per_m         = 0.003;
        cfg.edge_veiling_prob         = 0.10;
        cfg.grazing_noise_scale_m     = 0.003;
        cfg.grazing_grad_threshold    = 0.05;
        cfg.grazing_dropout_prob      = 0.04;
    }
    return cfg;
}

}  // namespace gazebo_sim
