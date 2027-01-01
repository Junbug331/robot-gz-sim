#pragma once

// Unified signal-margin dropout, behind-obstacle multipath, per-beam bearing bias,
// and calibrated realism profile presets for SweptLidarPlugin.
// Included automatically by SweptLidarNoiseModel.h.

#include "gazebo_sim_policy/SweptLidarTiming.h"

namespace gazebo_sim
{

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
        const auto &knots   = cfg.beam_bearing_bias_knots;
        double      dev_deg = dev_bearing_rad * kRadToDeg;
        if (dev_deg < -180.0 || dev_deg > 180.0)
        {
            dev_deg = std::fmod(dev_deg + 180.0, 360.0);
            if (dev_deg < 0.0) dev_deg += 360.0;
            dev_deg -= 180.0;
            if (dev_deg <= -180.0) dev_deg = 180.0;
        }
        double      bias_deg = 0.0;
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
