#pragma once

// Distance-dependent range noise, remission, edge veiling/stray, grazing, multipath,
// and bearing-bias noise passes for SweptLidarPlugin (includes SweptLidarTiming.h).

#include "gazebo_sim_policy/SweptLidarTiming.h"
#include "gazebo_sim_policy/SweptLidarPhasorEdge.h"

#include <string_view>

namespace gazebo_sim
{

// Returns true for collision names tagged as physically solid but optically transparent to
// 2D/3D LiDAR rays (clear glass panes: robots physically collide and ContactMonitor triggers,
// while SweptLidar rays pass straight through to solid mullions/columns/rooms behind the glass).
// Matches case-insensitive tokens "glass_pane" or "lidar_transparent"; intentionally does NOT
// match solid metal framing collisions such as "glass_mullion_*" or "glass_jamb_*".
inline bool isLidarTransparentCollisionName(std::string_view scoped_name) noexcept
{
    if (scoped_name.empty()) return false;
    auto contains_ci = [&](std::string_view needle) noexcept -> bool {
        if (needle.empty() || scoped_name.size() < needle.size()) return false;
        const std::size_t last = scoped_name.size() - needle.size();
        for (std::size_t i = 0u; i <= last; ++i)
        {
            bool match = true;
            for (std::size_t j = 0u; j < needle.size(); ++j)
            {
                unsigned char a = static_cast<unsigned char>(scoped_name[i + j]);
                if (a >= 'A' && a <= 'Z') a = static_cast<unsigned char>(a + ('a' - 'A'));
                if (static_cast<char>(a) != needle[j])
                {
                    match = false;
                    break;
                }
            }
            if (match) return true;
        }
        return false;
    };
    return contains_ci("glass_pane") || contains_ci("lidar_transparent");
}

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
                                ? std::clamp(cfg.edge_spot_beam_corr, 0.0, 0.9999)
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
            const double a_raw  = std::clamp(1.0 - motion_scale, 0.0, 1.0);
            const double s_beam = cfg.edge_spot_motion_linear_s ? std::clamp(motion_scale, 0.0, 1.0)
                                                                : std::sqrt(std::max(0.0, 1.0 - a_raw * a_raw));
            const double a_beam = cfg.edge_spot_motion_linear_s ? std::sqrt(std::max(0.0, 1.0 - s_beam * s_beam)) : a_raw;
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
    if (cfg.edge_spot_phasor_period_m > 0.0 && cfg.edge_spot_phasor_coarse_overlap_m > 0.0) {
        applyUnifiedPhasorEdgePass(cfg, dtheta, ranges_m, orig, state.z_fire, state.z_val, state.u_beam_fire,
                                   state.e_fire, rho_beam, rng, intensities, sync_int);
        return;
    }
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
        const bool phasor_mode = (cfg.edge_spot_phasor_period_m > 0.0);
        const int  raw_steps   = static_cast<int>(std::floor(cfg.edge_spot_u_cutoff * half_spot / dtheta));
        const int  max_steps   = std::min(8, phasor_mode ? std::max(1, raw_steps) : raw_steps);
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
                if (!phasor_mode && u > cfg.edge_spot_u_cutoff) break;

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

                const double z_raw = static_cast<double>(state.z_val[j]);
                const double z_eff = (st == 1) ? z_raw : (sc * z_edge_val + sc_comp * z_raw);
                if (st == 1) z_edge_val = z_eff;
                const double q = 0.5 * std::erfc(-z_eff * inv_sqrt2);

                double r_new              = rf;
                bool   set_phasor_mark    = false;
                bool   set_unmarked_short = false;
                double phasor_str_scale   = 1.0;
                if (phasor_mode)
                {
                    // Physical CW-AM two-echo arrow-sum law on modulation circle P (TiM571: P=1.605 m,
                    // triangular light spot WAIST=4 mm + SPREAD=9 mrad/m, 1/r^2 return attenuation,
                    // strength^2 = 0.63 * |Z|^2 + 0.37 * (w_fg + w_bg)^2).
                    // Sub-beam edge offset e_sub in [0, 1] is held by u_fire (locked at rest via beam_corr,
                    // uniform across independent moving edges).
                    const double P   = cfg.edge_spot_phasor_period_m;
                    const double gap = rf - rn;
                    // Past 1 cycle, only st == 1 grazes the edge (0 adjacent marked pairs).
                    if (gap > P && st > 1) break;

                    const double e_sub = std::clamp(u_fire, 0.0, 1.0);
                    const double x_sp  = ((static_cast<double>(st) - e_sub) * dtheta) / std::max(half_spot, 1e-6);
                    double       f_far = 1.0;
                    if (x_sp <= -1.0) f_far = 0.0;
                    else if (x_sp < 0.0) { const double t = 1.0 + x_sp; f_far = 0.5 * t * t; }
                    else if (x_sp < 1.0) { const double t = 1.0 - x_sp; f_far = 1.0 - 0.5 * t * t; }
                    const double f_near = 1.0 - f_far;
                    if (f_near <= 1e-4 || f_far <= 1e-4) continue;

                    constexpr double kTwoPi    = 6.28318530717958647692;
                    const double     z_clamped = std::clamp(z_eff, -3.0, 3.0);
                    const double     beta      = std::exp(cfg.edge_spot_refl_log_mean +
                                                          cfg.edge_spot_refl_log_std * z_clamped);
                    const double     p_exp     = cfg.edge_spot_range_power;
                    const double     w_fg      = (p_exp == 2.0) ? (beta * f_near / (rn * rn))
                                                                : (beta * f_near * std::pow(rn, -p_exp));
                    const double     w_bg      = (p_exp == 2.0) ? (f_far / (rf * rf))
                                                                : (f_far * std::pow(rf, -p_exp));
                    const double     w_sum     = std::max(w_fg + w_bg, 1e-12);
                    const double     fg_frac   = w_fg / w_sum;
                    const double     dphi      = (kTwoPi / P) * gap + cfg.edge_spot_phasor_phase_offset_rad;
                    // Small physical multi-pulse electronic I/Q shot noise (~1.2% of sum amplitude -> ~3 mm on full echo).
                    constexpr double kIqSigma  = 0.012;
                    const double     re        = w_fg + w_bg * std::cos(dphi) + kIqSigma * w_sum * norm(rng);
                    const double     im        = w_bg * std::sin(dphi) + kIqSigma * w_sum * norm(rng);
                    const double     amp_ratio = std::hypot(re, im) / w_sum;
                    const double     delta_phi = std::atan2(im, re);
                    const double     cand_r    = rn + (P / kTwoPi) * delta_phi;
                    const double     short_by  = rn - cand_r;
                    phasor_str_scale           = std::sqrt(0.63 * amp_ratio * amp_ratio + 0.37);

                    const bool in_1p5_band = (gap >= 1.32 * P && gap <= 1.65 * P);
                    if (gap <= 1.00 * P)
                    {
                        // Within 1 modulation cycle: coarse turn stays on rn; gap < 0.5*P mixes behind rn,
                        // gap in (0.5*P, P) pulls unmarked short before rn when near echo anchors the turn.
                        if (short_by >= 0.08)
                        {
                            if (fg_frac < 0.50) continue;
                            r_new              = cand_r;
                            set_unmarked_short = true;
                        }
                        else
                        {
                            r_new = cand_r;
                        }
                    }
                    else if (in_1p5_band)
                    {
                        // 1.5*P destructive-interference band (2.12..2.65 m): opposing arrows cancel sharply,
                        // flagging bit 15 when amp_ratio < 0.265 (with narrow unmarked shoulder up to 0.300).
                        if (short_by < 0.10 || short_by > 0.62) continue;
                        if (amp_ratio < 0.265)
                        {
                            r_new           = cand_r;
                            set_phasor_mark = true;
                        }
                        else if (amp_ratio < 0.300 && fg_frac >= 0.35)
                        {
                            r_new              = cand_r;
                            set_unmarked_short = true;
                        }
                        else
                        {
                            continue;
                        }
                    }
                    else if (gap <= 1.98 * P)
                    {
                        // Post-1.5*P transition (2.65..3.18 m): coarse range almost always locks to rf;
                        // only a tiny residual (~4/1,000 edges) wraps short when both echoes balance.
                        if (short_by < 0.10 || short_by > 0.60) continue;
                        if (fg_frac < 0.32 || fg_frac > 0.68) continue;
                        const double tail_gate = 1.0 - std::abs(2.0 * q - 1.0);
                        if (tail_gate >= 0.025) continue;
                        r_new              = cand_r;
                        set_unmarked_short = true;
                    }
                    else
                    {
                        // >= 2.0*P (> 3.18 m, including 3.5*P = 5.6..5.8 m): coarse range locks cleanly to rf.
                        continue;
                    }
                }
                else
                {
                    const double p_fire =
                        prob_scale * cfg.edge_spot_peak_prob * std::exp(-0.5 * (u * inv_sig_u) * (u * inv_sig_u));
                    if (u_fire >= p_fire) break;

                    double p_sh =
                        cfg.edge_spot_short_prob_near *
                        std::exp(-std::max(0.0, rn - 0.35) / cfg.edge_spot_short_decay_r_m);
                    if (cfg.edge_spot_short_step_peak_m > 0.0 && cfg.edge_spot_short_step_sigma_m > 0.0)
                    {
                        const double z_step =
                            ((rf - rn) - cfg.edge_spot_short_step_peak_m) / cfg.edge_spot_short_step_sigma_m;
                        p_sh *= std::exp(-0.5 * z_step * z_step);
                    }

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
                }
                r_new = std::clamp(r_new, cfg.min_range_m, cfg.max_range_m);

                const float r_new_f = static_cast<float>(r_new);
                if (ranges_m[j] == orig[j] || r_new_f < ranges_m[j])
                {
                    ranges_m[j] = r_new_f;
                    if (sync_int)
                    {
                        if (set_phasor_mark)
                        {
                            const double below_mark = std::clamp(
                                cfg.edge_spot_phasor_mark_rssi_mean +
                                    cfg.edge_spot_phasor_mark_rssi_std * std::clamp(z_eff, -2.5, 2.5),
                                7800.0, 15200.0);
                            (*intensities)[j] = static_cast<float>(32768.0 + below_mark);
                        }
                        else if (phasor_mode && (set_unmarked_short || phasor_str_scale < 0.999))
                        {
                            const double base_i =
                                ((*intensities)[j] > 0.0f && (*intensities)[j] < 32768.0f)
                                    ? static_cast<double>((*intensities)[j])
                                    : static_cast<double>(cfg.normal_intensity);
                            (*intensities)[j] = static_cast<float>(std::clamp(base_i * phasor_str_scale, 1500.0, 15000.0));
                        }
                        else if (set_unmarked_short)
                        {
                            const double base_i =
                                ((*intensities)[j] > 0.0f && (*intensities)[j] < 32768.0f)
                                    ? static_cast<double>((*intensities)[j])
                                    : static_cast<double>(cfg.normal_intensity);
                            (*intensities)[j] = static_cast<float>(std::clamp(base_i * 0.60, 1800.0, 11000.0));
                        }
                        else if ((*intensities)[j] <= 0.0f)
                        {
                            (*intensities)[j] = cfg.normal_intensity;
                        }
                    }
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

// Applies opt-in physical floor-plane intersection for a tilted 2D LiDAR mount (floor_tilt_rad > 0).
// A scan plane tilted downward by floor_tilt_rad toward device-frame azimuth floor_tilt_az_deg
// intersects the flat floor z=0 at r_floor(theta) = floor_height_m / (sin(tilt) * cos(theta - az)),
// forming a straight Cartesian floor line. Only fires where r_floor < r_existing so nearer walls or
// covering the scanner naturally block the floor return. Zero RNG draws when disabled.
inline void applyTiltedFloorPlanePass(const SweptLidarNoiseConfig &cfg,
                                      double angle_min_rad,
                                      double angle_increment_rad,
                                      int32_t sweep_direction,
                                      std::vector<float> &ranges_m,
                                      std::mt19937 &rng,
                                      std::vector<float> *intensities = nullptr,
                                      const std::vector<float> *orig_ranges = nullptr,
                                      const std::vector<uint8_t> *close_occluded = nullptr)
{
    if (ranges_m.empty() || cfg.floor_tilt_rad <= 0.0 || cfg.floor_hit_prob <= 0.0 || cfg.floor_height_m <= 0.0)
        return;
    const double sin_tilt = std::sin(std::clamp(cfg.floor_tilt_rad, 0.0, 0.35));
    if (sin_tilt <= 1e-6) return;
    constexpr double kPi      = 3.14159265358979323846;
    constexpr double kTwoPi   = 6.28318530717958647692;
    constexpr double kDeg2Rad = 0.017453292519943295;
    constexpr double kRad2Deg = 57.29577951308232;
    const double     az_rad   = cfg.floor_tilt_az_deg * kDeg2Rad;
    const double     step_rad = static_cast<double>(sweep_direction) * angle_increment_rad;
    const double     r_max    = std::min(cfg.max_range_m, cfg.floor_max_range_m);
    const bool       sync_int = intensities != nullptr && intensities->size() == ranges_m.size();

    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::normal_distribution<double>       norm(0.0, 1.0);

    for (std::size_t i = 0; i < ranges_m.size(); ++i)
    {
        if (close_occluded != nullptr && i < close_occluded->size() && (*close_occluded)[i] != 0u) continue;
        double dev_rad = angle_min_rad + static_cast<double>(i) * step_rad;
        dev_rad        = std::fmod(dev_rad + kPi, kTwoPi);
        if (dev_rad < 0.0) dev_rad += kTwoPi;
        dev_rad -= kPi;
        const double dev_deg = dev_rad * kRad2Deg;
        if (dev_deg < cfg.floor_min_bearing_deg || dev_deg > cfg.floor_max_bearing_deg) continue;

        const double cos_d = std::cos(dev_rad - az_rad);
        if (cos_d <= 1e-3) continue;
        const double r_plane = cfg.floor_height_m / (sin_tilt * cos_d);
        if (!std::isfinite(r_plane) || r_plane < cfg.min_range_m || r_plane > r_max) continue;

        const double r_existing = static_cast<double>(ranges_m[i]);
        const double r_pre      = (orig_ranges != nullptr && i < orig_ranges->size())
                                      ? static_cast<double>((*orig_ranges)[i])
                                      : 0.0;
        const double r_occ      = (r_pre > 0.0) ? ((r_existing > 0.0) ? std::min(r_pre, r_existing) : r_pre)
                                                : r_existing;
        if (r_occ > 0.0 && r_occ < r_plane) continue;

        if (u01(rng) < cfg.floor_hit_prob)
        {
            const double r_noisy = r_plane + cfg.floor_range_noise_m * norm(rng);
            if (std::isfinite(r_noisy) && r_noisy >= cfg.min_range_m && r_noisy <= cfg.max_range_m &&
                (r_occ <= 0.0 || r_noisy < r_occ))
            {
                ranges_m[i] = static_cast<float>(r_noisy);
                if (sync_int) (*intensities)[i] = cfg.floor_intensity;
            }
        }
    }
}

}  // namespace gazebo_sim

#include "gazebo_sim_policy/SweptLidarSignalDropout.h"
