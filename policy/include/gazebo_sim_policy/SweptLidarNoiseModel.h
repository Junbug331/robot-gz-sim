#pragma once

// Pure C++17 2D swept LiDAR continuous motion-distortion, distance-dependent
// range noise, and mixed-pixel / edge-veiling ghost model for SweptLidarPlugin.
// ROS-free and Gazebo-free so host and simulator ctest share one implementation.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

namespace gazebo_sim
{

struct BearingBiasKnot
{
    double angle_deg = 0.0;
    double bias_deg  = 0.0;
};

struct SweptLidarNoiseConfig
{
    double min_range_m = 0.05;
    double max_range_m = 25.0;
    double range_noise_std_m = 0.003;     // Base white noise sigma_0 [m] (e.g., SICK TiM571 0.003 m)
    double range_noise_per_m = 0.0;       // Distance-proportional sigma_1 [m/m] (0.0 = constant sigma_0)
    double range_bias_m = 0.0;            // Constant systematic range offset [m] (0.0 = unbiased)
    double range_bias_rw_std = 0.0;       // Thermal range-bias random walk [m/sqrt(s)] (0.0 = disabled)
    double range_bias_corr_time_s = 120.0;// Ornstein-Uhlenbeck correlation time [s] (0.0 = pure RW)
    double edge_veiling_prob = 0.0;       // Mixed-pixel probability at sharp depth jumps (0.0 = disabled)
    double edge_jump_m = 0.25;            // Minimum range discontinuity [m] to qualify as a depth edge
    double   edge_veiling_min_frac = 0.15;  // Min interpolation fraction from foreground toward background
    double   edge_veiling_max_frac = 0.70;  // Max interpolation fraction from foreground toward background
    double   heavy_tail_prob       = 0.0;   // Probability of heavy-tail range outlier (TiM571: 0.005)
    double   heavy_tail_std_m      = 0.012; // Heavy-tail range std dev [m] (TiM571: 0.012 m)
    double   burst_dropout_prob    = 0.0;   // Probability of starting a contiguous dropout burst (TiM571: 0.001)
    uint32_t burst_dropout_max_len = 4u;    // Max consecutive dropped beams per burst (TiM571: 4)
    double   low_remission_max_range_m = 0.0; // Max range [m] on low-remission/dark surfaces (0.0 = disabled; TiM571: 8.0, STL-27L: 10.0)
    double   grazing_noise_scale_m     = 0.0; // Extra range std [m] per unit excess |tan(theta_inc)| on oblique hits (0.0 = disabled)
    double   grazing_grad_threshold    = 0.04; // Minimum |dr / (r * dtheta)| slope to trigger grazing-angle scatter
    double   grazing_dropout_prob      = 0.0; // Max dropout probability at extreme grazing incidence (0.0 = disabled)
    double   stray_clutter_prob        = 0.0; // Probability per beam of spurious near-field clutter/multipath hit (0.0 = disabled)
    double   stray_clutter_min_range_m = 0.25; // Lower bound [m] for stray clutter returns
    double   stray_clutter_max_range_m = 4.0;  // Upper bound [m] for stray clutter returns
    float    normal_intensity          = 200.0f; // Emitted intensity on nominal surfaces (200.0 default; TiM571 real walls ~10000)
    float    low_remission_intensity   = 40.0f;  // Emitted intensity on dark/low-remission surfaces
    double   beam_angle_jitter_rad     = 0.0;    // Per-beam angular pointing jitter std [rad] (0.0 = disabled; 0.00087 = 0.05 deg)
    double   bearing_scale_error       = 0.0;    // Systematic fractional bearing scale error (0.0 = ideal; e.g. +0.0077 for STL-27L)
    std::vector<BearingBiasKnot> beam_bearing_bias_knots;  // Optional sorted knot table (angle_deg -> bias_deg)
    bool     physical_intensity_scaling = false; // Scale remission by max(cos_inc, floor) / (1 + k * r^2)
    double   intensity_cos_floor       = 0.15;   // Floor on cos(theta_inc) for intensity scaling [0.01..1.0]
    double   intensity_range_atten_k   = 0.04;   // Range attenuation coefficient k [m^-2] in 1 / (1 + k * r^2)
    double   baseline_dropout_prob     = 0.0;    // Per-beam baseline dropout probability [0..1] (0.0 = disabled)
    double   low_remission_dropout_prob = 0.0;   // Extra dropout probability on low-remission surfaces [0..1]
    double   edge_stray_prob           = 0.0;    // Probability of near-edge stray offset at depth jumps (0.0 = disabled)
    double   edge_stray_jump_m         = 0.25;   // Minimum adjacent range jump [m] to trigger edge stray
    double   edge_stray_offset_min_m   = 0.13;   // Minimum edge stray perturbation magnitude [m]
    double   edge_stray_offset_max_m   = 0.45;   // Maximum edge stray perturbation magnitude [m]
    double   multipath_behind_prob     = 0.0;    // Probability per valid beam of behind-obstacle secondary bounce (0.0 = disabled)
    double   multipath_behind_min_m    = 0.60;   // Minimum extra secondary-bounce path behind true hit [m]
    double   multipath_behind_max_m    = 2.60;   // Maximum extra secondary-bounce path behind true hit [m]
    double   multipath_intensity_scale = 0.72;   // Remission scale factor for attenuated secondary-bounce echoes (0, 1]
    double   period_jitter_std_s       = 0.0;    // Per-revolution rotor period jitter std [s] (0.0 = exact nominal)

    bool validate(std::string &error) const
    {
        if (!std::isfinite(min_range_m) || !std::isfinite(max_range_m) ||
            min_range_m <= 0.0 || max_range_m <= min_range_m)
        {
            error = "invalid [min_range_m, max_range_m]";
            return false;
        }
        if (!std::isfinite(range_noise_std_m) || range_noise_std_m < 0.0 ||
            !std::isfinite(range_noise_per_m) || range_noise_per_m < 0.0)
        {
            error = "range noise sigmas must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(range_bias_m) || !std::isfinite(range_bias_rw_std) || range_bias_rw_std < 0.0 ||
            !std::isfinite(range_bias_corr_time_s) || range_bias_corr_time_s < 0.0)
        {
            error = "range bias and thermal drift parameters must be finite and non-negative";
            return false;
        }
        if (!std::isfinite(edge_veiling_prob) || edge_veiling_prob < 0.0 || edge_veiling_prob > 1.0)
        {
            error = "edge_veiling_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(edge_jump_m) || edge_jump_m <= 0.0)
        {
            error = "edge_jump_m must be finite and > 0";
            return false;
        }
        if (!std::isfinite(edge_veiling_min_frac) || !std::isfinite(edge_veiling_max_frac) ||
            edge_veiling_min_frac < 0.0 || edge_veiling_max_frac > 1.0 ||
            edge_veiling_min_frac > edge_veiling_max_frac)
        {
            error = "edge veiling fractions must satisfy 0 <= min <= max <= 1";
            return false;
        }
        if (!std::isfinite(heavy_tail_prob) || heavy_tail_prob < 0.0 || heavy_tail_prob > 1.0)
        {
            error = "heavy_tail_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(heavy_tail_std_m) || heavy_tail_std_m < 0.0)
        {
            error = "heavy_tail_std_m must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(burst_dropout_prob) || burst_dropout_prob < 0.0 || burst_dropout_prob > 1.0)
        {
            error = "burst_dropout_prob must be in [0, 1]";
            return false;
        }
        if (burst_dropout_prob > 0.0 && burst_dropout_max_len == 0u)
        {
            error = "burst_dropout_max_len must be >= 1 when burst_dropout_prob > 0";
            return false;
        }
        if (!std::isfinite(low_remission_max_range_m) || low_remission_max_range_m < 0.0 ||
            (low_remission_max_range_m > 0.0 && low_remission_max_range_m < min_range_m))
        {
            error = "low_remission_max_range_m must be 0.0 (disabled) or >= min_range_m";
            return false;
        }
        if (!std::isfinite(grazing_noise_scale_m) || grazing_noise_scale_m < 0.0)
        {
            error = "grazing_noise_scale_m must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(grazing_grad_threshold) || grazing_grad_threshold <= 0.0)
        {
            error = "grazing_grad_threshold must be finite and > 0";
            return false;
        }
        if (!std::isfinite(grazing_dropout_prob) || grazing_dropout_prob < 0.0 || grazing_dropout_prob > 1.0)
        {
            error = "grazing_dropout_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(stray_clutter_prob) || stray_clutter_prob < 0.0 || stray_clutter_prob > 1.0)
        {
            error = "stray_clutter_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(stray_clutter_min_range_m) || !std::isfinite(stray_clutter_max_range_m) ||
            stray_clutter_min_range_m <= 0.0 || stray_clutter_max_range_m <= stray_clutter_min_range_m)
        {
            error = "stray clutter range bounds must be finite with 0 < min < max";
            return false;
        }
        if (!std::isfinite(normal_intensity) || normal_intensity < 0.0f ||
            !std::isfinite(low_remission_intensity) || low_remission_intensity < 0.0f)
        {
            error = "normal_intensity and low_remission_intensity must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(beam_angle_jitter_rad) || beam_angle_jitter_rad < 0.0 || beam_angle_jitter_rad > 0.1)
        {
            error = "beam_angle_jitter_rad must be finite in [0, 0.1]";
            return false;
        }
        if (!std::isfinite(bearing_scale_error) || std::abs(bearing_scale_error) > 0.1)
        {
            error = "bearing_scale_error must be finite in [-0.1, 0.1]";
            return false;
        }
        for (std::size_t k = 0; k < beam_bearing_bias_knots.size(); ++k)
        {
            const auto &knot = beam_bearing_bias_knots[k];
            if (!std::isfinite(knot.angle_deg) || !std::isfinite(knot.bias_deg) || std::abs(knot.bias_deg) > 10.0)
            {
                error = "beam_bearing_bias_knots must have finite angle_deg and |bias_deg| <= 10";
                return false;
            }
            if (k > 0 && knot.angle_deg <= beam_bearing_bias_knots[k - 1].angle_deg + 1e-9)
            {
                error = "beam_bearing_bias_knots must be strictly ascending in angle_deg";
                return false;
            }
        }
        if (!std::isfinite(intensity_cos_floor) || intensity_cos_floor <= 0.0 || intensity_cos_floor > 1.0)
        {
            error = "intensity_cos_floor must be finite in (0, 1]";
            return false;
        }
        if (!std::isfinite(intensity_range_atten_k) || intensity_range_atten_k < 0.0)
        {
            error = "intensity_range_atten_k must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(baseline_dropout_prob) || baseline_dropout_prob < 0.0 || baseline_dropout_prob > 1.0)
        {
            error = "baseline_dropout_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(low_remission_dropout_prob) || low_remission_dropout_prob < 0.0 ||
            low_remission_dropout_prob > 1.0)
        {
            error = "low_remission_dropout_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(edge_stray_prob) || edge_stray_prob < 0.0 || edge_stray_prob > 1.0)
        {
            error = "edge_stray_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(edge_stray_jump_m) || edge_stray_jump_m <= 0.0)
        {
            error = "edge_stray_jump_m must be finite and > 0";
            return false;
        }
        if (!std::isfinite(edge_stray_offset_min_m) || !std::isfinite(edge_stray_offset_max_m) ||
            edge_stray_offset_min_m <= 0.0 || edge_stray_offset_max_m < edge_stray_offset_min_m)
        {
            error = "edge stray offsets must be finite with 0 < min <= max";
            return false;
        }
        if (!std::isfinite(multipath_behind_prob) || multipath_behind_prob < 0.0 || multipath_behind_prob > 1.0)
        {
            error = "multipath_behind_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(multipath_behind_min_m) || !std::isfinite(multipath_behind_max_m) ||
            multipath_behind_min_m <= 0.0 || multipath_behind_max_m < multipath_behind_min_m)
        {
            error = "multipath_behind bounds must be finite with 0 < min <= max";
            return false;
        }
        if (!std::isfinite(multipath_intensity_scale) || multipath_intensity_scale <= 0.0 ||
            multipath_intensity_scale > 1.0)
        {
            error = "multipath_intensity_scale must be finite in (0, 1]";
            return false;
        }
        if (!std::isfinite(period_jitter_std_s) || period_jitter_std_s < 0.0 || period_jitter_std_s > 0.05)
        {
            error = "period_jitter_std_s must be finite in [0, 0.05]";
            return false;
        }
        return true;
    }
};

struct SweptPose2D
{
    double x_m = 0.0;
    double y_m = 0.0;
    double yaw_rad = 0.0;
};

struct SweptTwist2D
{
    double vx_world_mps = 0.0;
    double vy_world_mps = 0.0;
    double wz_rad_s = 0.0;
};

inline double wrapPiSwept(double angle_rad)
{
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kTwoPi = 6.28318530717958647692;
    double w = std::fmod(angle_rad + kPi, kTwoPi);
    if (w < 0.0) w += kTwoPi;
    return w - kPi;
}

inline SweptPose2D interpolateSweptPose2D(const SweptPose2D &ref_pose,
                                          const SweptTwist2D &twist,
                                          double dt_s)
{
    if (!std::isfinite(dt_s)) return ref_pose;
    return {
        ref_pose.x_m + twist.vx_world_mps * dt_s,
        ref_pose.y_m + twist.vy_world_mps * dt_s,
        wrapPiSwept(ref_pose.yaw_rad + twist.wz_rad_s * dt_s),
    };
}

inline int32_t computeBeamOffsetUs(uint32_t beam_idx,
                                   uint32_t num_beams,
                                   int64_t active_sweep_ns,
                                   bool full_circle)
{
    if (num_beams <= 1u || active_sweep_ns <= 0) return 0;
    const uint32_t denom = full_circle ? num_beams : (num_beams - 1u);
    const double frac = static_cast<double>(std::min(beam_idx, denom)) / static_cast<double>(denom);
    const int64_t ns = std::llround(frac * static_cast<double>(active_sweep_ns));
    return static_cast<int32_t>(ns / 1000LL);
}

// Exact nominal span [ns] from beam 0 to beam (num_beams - 1):
// full-circle scans span (N - 1) / N * active_sweep_ns; partial-FOV scans span active_sweep_ns.
inline int64_t computeSweptScanSpanNs(uint32_t num_beams,
                                      int64_t active_sweep_ns,
                                      bool full_circle)
{
    if (num_beams <= 1u || active_sweep_ns <= 0) return 0;
    if (!full_circle) return active_sweep_ns;
    return static_cast<int64_t>(
        std::llround(static_cast<double>(num_beams - 1u) * static_cast<double>(active_sweep_ns) /
                     static_cast<double>(num_beams)));
}

// Exact nominal slice offset [ns] from scan_start_sim_ns without integer truncation or 1 ms floor clamp.
// When num_beams > 1 is provided on a full-circle scan, slices span [0, (N - 1)/N * active_sweep_ns] so
// the final slice fires at the last beam's timestamp rather than clamping early at (K - 1)/K * period.
inline int64_t computeSweptSliceOffsetNs(uint32_t slice,
                                         uint32_t slices_per_rev,
                                         int64_t scan_period_ns,
                                         int64_t active_sweep_ns,
                                         bool full_circle,
                                         uint32_t num_beams = 0u)
{
    if (slices_per_rev <= 1u) return std::max<int64_t>(0, scan_period_ns);
    const uint32_t clamped_slice = std::min(slice, slices_per_rev - 1u);
    if (full_circle && num_beams > 1u)
    {
        const int64_t span_ns = computeSweptScanSpanNs(num_beams, active_sweep_ns, true);
        return static_cast<int64_t>(std::llround(
            static_cast<double>(clamped_slice) * static_cast<double>(span_ns) /
            static_cast<double>(slices_per_rev - 1u)));
    }
    const int64_t span_ns = std::max<int64_t>(0, active_sweep_ns);
    const double  denom   = static_cast<double>(full_circle ? slices_per_rev : (slices_per_rev - 1u));
    return static_cast<int64_t>(std::llround(static_cast<double>(clamped_slice) * static_cast<double>(span_ns) / denom));
}

// Phase-locked next-revolution start [ns]: advances by exact scan_period_ns (skipping whole missed
// revolutions after a simulation time jump) so tick quantization never accumulates revolution drift.
inline int64_t advanceSweptScanStartNs(int64_t scan_start_sim_ns,
                                       int64_t scan_period_ns,
                                       int64_t sim_ns)
{
    if (scan_period_ns <= 0) return sim_ns;
    int64_t next_start = scan_start_sim_ns + scan_period_ns;
    if (sim_ns - next_start >= scan_period_ns)
    {
        next_start += ((sim_ns - next_start) / scan_period_ns) * scan_period_ns;
    }
    return next_start;
}

// Perturb one revolution period [ns] with a bounded Gaussian offset while preserving strictly positive cadence.
inline int64_t computeJitteredScanPeriodNs(int64_t nominal_period_ns,
                                           double period_jitter_std_s,
                                           double z_standard_normal)
{
    if (nominal_period_ns <= 0 || !std::isfinite(period_jitter_std_s) || period_jitter_std_s <= 0.0)
    {
        return nominal_period_ns;
    }
    const double z          = std::isfinite(z_standard_normal) ? z_standard_normal : 0.0;
    const double nominal_s  = static_cast<double>(nominal_period_ns) * 1e-9;
    const double max_abs_s  = std::min(3.0 * period_jitter_std_s, 0.15 * nominal_s);
    const double delta_s    = std::clamp(period_jitter_std_s * z, -max_abs_s, max_abs_s);
    const int64_t jitter_ns = static_cast<int64_t>(std::llround(delta_s * 1e9));
    return std::max<int64_t>(1000000LL, nominal_period_ns + jitter_ns);
}

inline int64_t computeActiveSweepNsForPeriod(int64_t rev_period_ns, double fov_span_deg, bool full_circle)
{
    if (rev_period_ns <= 0) return 0;
    if (full_circle) return rev_period_ns;
    return std::max<int64_t>(
        1000LL, static_cast<int64_t>(std::llround(static_cast<double>(rev_period_ns) * (std::abs(fov_span_deg) / 360.0))));
}

// Compute a continuous, strictly monotonic microsecond offset for beam `beam_idx` within
// slice [i_begin, i_end) anchored at [slice_offset_ns, next_slice_offset_ns] and clamped to
// scan_span_ns so:
//   - beam i_begin lands on exact slice_offset_ns / 1000
//   - final slice lands on scan_span_ns / 1000 (never exceeds scan_end_sim_ns)
//   - offsets across the whole scan stay sorted and satisfy ActiveFanTimingAndRevolutionCadence.
inline int32_t computeSliceBeamOffsetUs(uint32_t beam_idx,
                                        uint32_t i_begin,
                                        uint32_t i_end,
                                        int64_t slice_offset_ns,
                                        int64_t next_slice_offset_ns,
                                        int64_t scan_span_ns)
{
    if (scan_span_ns <= 0) return 0;
    const int64_t t0 = std::clamp<int64_t>(slice_offset_ns, 0, scan_span_ns);
    const int64_t t1 = std::clamp<int64_t>(next_slice_offset_ns, t0, scan_span_ns);
    if (i_end <= i_begin + 1u || beam_idx <= i_begin || t1 <= t0)
    {
        return static_cast<int32_t>(t0 / 1000LL);
    }
    const uint32_t local_idx = std::min(beam_idx - i_begin, i_end - i_begin - 1u);
    const double frac = static_cast<double>(local_idx) / static_cast<double>(i_end - i_begin);
    const int64_t t_ns = std::clamp<int64_t>(
        t0 + std::llround(frac * static_cast<double>(t1 - t0)), t0, t1);
    return static_cast<int32_t>(t_ns / 1000LL);
}

// Compute the clamped time offset [s] from the pose sample timestamp (relative to scan start) to a
// beam's nominal sweep offset, compensating any <= 1 physics-tick lag while bounding extrapolation.
inline double computeClampedBeamDtS(int32_t beam_offset_us,
                                    int64_t pose_offset_ns,
                                    double max_abs_dt_s = 0.025)
{
    const double raw_dt_s =
        static_cast<double>(beam_offset_us) * 1e-6 - static_cast<double>(pose_offset_ns) * 1e-9;
    if (!std::isfinite(raw_dt_s)) return 0.0;
    const double lim = (std::isfinite(max_abs_dt_s) && max_abs_dt_s > 0.0) ? max_abs_dt_s : 0.025;
    return std::clamp(raw_dt_s, -lim, lim);
}

inline std::vector<std::string> parsePipePatterns(const std::string &pattern)
{
    std::vector<std::string> out;
    std::size_t              pos = 0;
    while (pos <= pattern.size())
    {
        const std::size_t sep = pattern.find('|', pos);
        const std::size_t end = (sep == std::string::npos) ? pattern.size() : sep;
        std::size_t       b   = pos;
        std::size_t       e   = end;
        while (b < e && (pattern[b] == ' ' || pattern[b] == '\t' || pattern[b] == '\r' || pattern[b] == '\n')) ++b;
        while (e > b && (pattern[e - 1] == ' ' || pattern[e - 1] == '\t' || pattern[e - 1] == '\r' || pattern[e - 1] == '\n')) --e;
        if (e > b)
        {
            std::string tok;
            tok.reserve(e - b);
            for (std::size_t k = b; k < e; ++k)
            {
                const unsigned char ch = static_cast<unsigned char>(pattern[k]);
                tok.push_back((ch >= 'A' && ch <= 'Z') ? static_cast<char>(ch + ('a' - 'A')) : static_cast<char>(ch));
            }
            out.push_back(std::move(tok));
        }
        if (sep == std::string::npos) break;
        pos = sep + 1;
    }
    return out;
}

inline bool matchesAnyPatternCaseInsensitive(const std::string &name,
                                             const std::vector<std::string> &lower_tokens)
{
    if (name.empty() || lower_tokens.empty()) return false;
    std::string lower;
    lower.reserve(name.size());
    for (unsigned char ch : name)
    {
        lower.push_back((ch >= 'A' && ch <= 'Z') ? static_cast<char>(ch + ('a' - 'A')) : static_cast<char>(ch));
    }
    for (const std::string &tok : lower_tokens)
    {
        if (!tok.empty() && lower.find(tok) != std::string::npos) return true;
    }
    return false;
}

// Parse comma- or pipe-separated substring tokens into trimmed lowercase entries.
inline std::vector<std::string> parseDelimitedPatterns(const std::string &pattern)
{
    std::vector<std::string> out;
    std::size_t              pos = 0;
    while (pos <= pattern.size())
    {
        std::size_t sep = pattern.find_first_of(",|", pos);
        std::size_t end = (sep == std::string::npos) ? pattern.size() : sep;
        std::size_t b   = pos;
        std::size_t e   = end;
        while (b < e && (pattern[b] == ' ' || pattern[b] == '\t' || pattern[b] == '\r' || pattern[b] == '\n')) ++b;
        while (e > b && (pattern[e - 1] == ' ' || pattern[e - 1] == '\t' || pattern[e - 1] == '\r' || pattern[e - 1] == '\n')) --e;
        if (e > b)
        {
            std::string tok;
            tok.reserve(e - b);
            for (std::size_t k = b; k < e; ++k)
            {
                const unsigned char ch = static_cast<unsigned char>(pattern[k]);
                tok.push_back((ch >= 'A' && ch <= 'Z') ? static_cast<char>(ch + ('a' - 'A')) : static_cast<char>(ch));
            }
            out.push_back(std::move(tok));
        }
        if (sep == std::string::npos) break;
        pos = sep + 1;
    }
    return out;
}

// Resolve a collider's logical link name, unwrapping sdformat fixed-joint lumping when present.
inline std::string extractEffectiveLinkName(const std::string &parent_link_name, const std::string &collision_name)
{
    constexpr const char *kLumpTag = "_fixed_joint_lump__";
    const std::size_t     pos      = collision_name.find(kLumpTag);
    if (pos != std::string::npos)
    {
        return collision_name.substr(pos + 19u);
    }
    return parent_link_name;
}

// Match an own-model collider against opt-in arm/link occlusion tokens without matching base chassis or sensor links.
inline bool shouldOccludeOwnLink(const std::string &parent_link_name,
                                 const std::string &collision_name,
                                 const std::string &sensor_link_name,
                                 const std::vector<std::string> &occlude_link_tokens)
{
    if (occlude_link_tokens.empty()) return false;
    const bool is_lumped = collision_name.find("_fixed_joint_lump__") != std::string::npos;
    if (!is_lumped && !sensor_link_name.empty() && parent_link_name == sensor_link_name) return false;
    const std::string eff_link = extractEffectiveLinkName(parent_link_name, collision_name);
    return matchesAnyPatternCaseInsensitive(eff_link, occlude_link_tokens);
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

inline double rangeNoiseSigma(const SweptLidarNoiseConfig &cfg, double true_range_m)
{
    if (!std::isfinite(true_range_m) || true_range_m <= 0.0) return 0.0;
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
    const double sigma = rangeNoiseSigma(cfg, true_range_m);
    const double bias  = cfg.range_bias_m + (std::isfinite(active_range_bias_m) ? active_range_bias_m : 0.0);
    const double noisy = true_range_m + bias + (std::isfinite(z_standard_normal) ? z_standard_normal * sigma : 0.0);
    if (!std::isfinite(noisy) || noisy < cfg.min_range_m || noisy > cfg.max_range_m)
    {
        return 0.0;
    }
    return noisy;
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
                                 std::vector<float> *intensities = nullptr)
{
    if (cfg.edge_veiling_prob <= 0.0 || ranges_m.size() < 2u) return;
    const bool sync_int = intensities != nullptr && intensities->size() == ranges_m.size();
    const std::vector<float> orig = ranges_m;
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
        if (mixed >= cfg.min_range_m && mixed <= cfg.max_range_m)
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
                               std::vector<float> *intensities = nullptr)
{
    if (cfg.edge_stray_prob <= 0.0 || ranges_m.size() < 2u) return;
    const bool                             sync_int = intensities != nullptr && intensities->size() == ranges_m.size();
    const std::vector<float>               orig     = ranges_m;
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
        if (perturbed >= cfg.min_range_m && perturbed <= cfg.max_range_m)
        {
            ranges_m[i] = static_cast<float>(perturbed);
            if (sync_int && (*intensities)[i] <= 0.0f) (*intensities)[i] = cfg.normal_intensity;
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
                                       const std::vector<float> *cos_incidences = nullptr)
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
        const double             dtheta = std::abs(angle_increment_rad);
        const std::vector<float> orig   = ranges_m;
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

// Applies behind-obstacle secondary-bounce multipath echoes: r_mp = r + Uniform(min_m, max_m)
// with attenuated remission intensity. Zero RNG draws when multipath_behind_prob <= 0.0.
inline void applyMultipathBehindPass(const SweptLidarNoiseConfig &cfg,
                                     std::vector<float> &ranges_m,
                                     std::mt19937 &rng,
                                     std::vector<float> *intensities = nullptr)
{
    if (ranges_m.empty() || cfg.multipath_behind_prob <= 0.0) return;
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
        if (u01(rng) >= cfg.multipath_behind_prob) continue;
        const double r_mp = r + udelta(rng);
        if (std::isfinite(r_mp) && r_mp >= cfg.min_range_m && r_mp <= cfg.max_range_m)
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
        cfg.range_bias_rw_std          = 0.0005;
        cfg.range_bias_corr_time_s     = 120.0;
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
