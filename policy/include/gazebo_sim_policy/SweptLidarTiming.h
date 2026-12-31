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

struct MultipathRangeKnot
{
    double range_m = 0.0;
    double prob    = 0.0;
};

struct SweptLidarNoiseConfig
{
    double min_range_m = 0.05;
    double max_range_m = 25.0;
    double   range_noise_std_m = 0.003;     // Base white noise sigma_0 [m] (e.g., SICK TiM571 0.003 m)
    double   range_noise_per_m = 0.0;       // Distance-proportional sigma_1 [m/m] (0.0 = constant sigma_0)
    double   wall_texture_std_m      = 0.0;  // World-anchored C^1 spatial surface-roughness std [m] (0.0 = disabled)
    double   wall_texture_corr_len_m = 0.25; // Spatial correlation length [m] of world-anchored surface texture (> 0)
    bool     range_scatter_hump_enabled       = false;  // Opt-in distance-dependent surface scatter hump (LDS-01, OFF by default)
    double   range_scatter_hump_peak_std_m    = 0.036;  // Peak median range scatter std [m] near peak_range_m
    double   range_scatter_hump_peak_range_m  = 1.14;   // Distance [m] of the triangulation scatter hump peak
    double   range_scatter_hump_log_width     = 0.24;   // Log-distance Gaussian width of the scatter hump
    double   range_scatter_hump_floor_std_m   = 0.0008; // Quiet near-field quantization/sensor floor std [m]
    double   range_scatter_hump_r2_coeff      = 0.0033; // Triangulation r^2 far-field scaling [m^-1]
    double   range_scatter_hump_patch_log_std = 0.78;   // Log-normal surface patch spread std across bearings
    double   range_scatter_hump_spatial_corr  = 0.90;   // Neighbouring-beam AR(1) correlation of log(scatter) in [0, 1)
    double range_bias_m = 0.0;            // Constant systematic range offset [m] (0.0 = unbiased)
    double range_sweep_jitter_std_m = 0.0; // Shared per-sweep white range offset std [m] (0.0 = disabled)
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
    double   signal_dropout_s0         = 0.0;    // Photodiode SNR drop threshold S_0 (0.0 = disabled; zero RNG draws)
    double   signal_dropout_r_sat_m    = 3.0;    // Near-field AGC saturation knee r_sat [m] in S = rho*cos / (1 + (r/r_sat)^2)
    double   signal_dropout_slope      = 1.85;   // Logistic SNR threshold slope k in p = 1 / (1 + (S/S_0)^k)
    double   signal_dropout_spatial_corr = 0.65; // Adjacent-beam AR(1) spatial correlation [0, 0.99]
    double   signal_dropout_rest_corr  = 0.99;   // At-rest temporal AR(1) correlation [0, 0.999] (decays with motion)
    double   edge_stray_prob           = 0.0;    // Probability of near-edge stray offset at depth jumps (0.0 = disabled)
    double   edge_stray_jump_m         = 0.25;   // Minimum adjacent range jump [m] to trigger edge stray
    double   edge_stray_offset_min_m   = 0.13;   // Minimum edge stray perturbation magnitude [m]
    double   edge_stray_offset_max_m   = 0.45;   // Maximum edge stray perturbation magnitude [m]
    double   stray_min_range_m         = 0.0;    // Suppress edge_veiling/edge_stray/multipath below this range [m] (0.0 = legacy)
    bool     edge_spot_enabled         = false;  // Finite-spot mixed/short edge artifact pass (OFF by default)
    double   edge_spot_half_div_rad    = 0.0072; // Laser beam half-divergence [rad] (SICK TiM571: 7.2 mrad)
    double   edge_spot_half_aperture_m = 0.0035; // Laser beam half-aperture [m] (SICK TiM571: 3.5 mm)
    double   edge_spot_jump_m          = 0.25;   // Minimum foreground->background depth jump [m]
    double   edge_spot_u_cutoff        = 1.25;   // Max normalized spot offset u = dtheta / theta_half(r_near)
    double   edge_spot_peak_prob       = 0.70;   // Peak spot-overlap artifact probability at u -> 0
    double   edge_spot_sigma_u         = 0.50;   // Gaussian falloff width in normalized spot units u
    double   edge_spot_temporal_corr   = 0.88;   // Per-beam AR(1) temporal correlation for firing persistence
    double   edge_spot_val_temporal_corr = 0.96; // Per-beam AR(1) temporal correlation for return range stability
    double   edge_spot_spatial_val_corr = 0.94;  // Spatial correlation along adjacent beams of the same edge
    double   edge_spot_short_prob_near = 0.43;   // Near-field leading-edge walk (SHORT) share at r_near <= 0.35 m
    double   edge_spot_short_decay_r_m = 2.0;    // Exponential decay scale [m] of SHORT share with r_near
    double   edge_spot_short_walk_min_m = 0.05;  // Min additive leading-edge walk undershoot [m]
    double   edge_spot_short_walk_max_m = 0.40;  // Max additive leading-edge walk undershoot [m]
    double   edge_spot_refl_log_mean   = -0.8;   // Mean log foreground/background reflectivity ratio in optical mix
    double   edge_spot_refl_log_std    = 1.2;    // Spread of log reflectivity ratio in inverse-square optical mix
    double   edge_spot_short_motion_v_mps    = 0.0; // Reference linear speed [m/s] for motion-gated SHORT/BETWEEN (0 = ungated)
    double   edge_spot_short_motion_w_radps  = 0.0; // Reference angular speed [rad/s] for motion-gated SHORT/BETWEEN (0 = ungated)
    double   edge_spot_stationary_prob_scale = 1.0; // Multiplier on edge_spot_peak_prob at standstill when motion-gated [0, 1]
    double   edge_spot_beam_corr             = 0.0; // Motion-coupled static beam share at standstill [0, 0.9999] (0 = legacy AR(1))
    double   edge_spot_val_beam_corr         = -1.0; // Static value share at standstill (< 0 = reuse edge_spot_beam_corr; [0, 0.99999])
    double   edge_spot_beam_corr_ratio_mid   = 0.0; // Two-echo range-ratio rf/rn midpoint where standing beam lock transitions to flipping (0 = disabled / constant beam_corr)
    double   edge_spot_beam_corr_ratio_width = 0.20; // Logistic transition width in rf/rn (> 0)
    double   edge_spot_range_power           = 2.0; // Optical mix exponent p in w_fg/w_bg ~ (rf/rn)^p (2.0 = legacy 1/r^2; TiM571 ~ 0.85)
    double   edge_spot_short_step_peak_m     = 0.0; // Gaussian step-size peak [m] for SHORT pulse overlap (0 = disabled / legacy)
    double   edge_spot_short_step_sigma_m    = 0.65; // Gaussian step-size sigma [m] for SHORT pulse overlap
    double   edge_spot_phasor_period_m       = 0.0; // CW-AM two-echo phasor ambiguity period P [m] (0 = disabled / legacy; SICK TiM571: 1.594 m)
    double   edge_spot_phasor_phase_offset_rad = 0.55; // Receiver dispersion phase offset [rad] in phasor sum
    double   edge_spot_phasor_mark_rssi_mean = 11500.0; // Below-bit-15 RSSI mean for 1.5*P marked destructive-interference returns
    double   edge_spot_phasor_mark_rssi_std  = 1400.0; // Below-bit-15 RSSI std for 1.5*P marked returns (clamped [7800, 15200])
    double   edge_spot_phasor_coarse_overlap_m = 0.0;  // Pulse-overlap midpoint [m] enabling unified symmetric CW-AM + coarse-turn law (0 = legacy phasor)
    double   edge_spot_phasor_coarse_width_m   = 0.25; // Logistic pulse-separation transition width [m] (> 0)
    double   edge_spot_phasor_fg_near_lock     = 0.25; // Min near-echo share locking overlapping-pulse coarse turn to near surface [0, 1]
    double   edge_spot_phasor_fg_far_lock      = 0.37; // Weak-echo rejection threshold [0, 0.5) once pulses separate
    double   edge_spot_phasor_cancel_drop_amp  = 0.14; // Destructive-cancellation amp_ratio below which beam drops to 0.0 [0, 0.5]
    double   edge_spot_phasor_iq_sigma         = 0.012; // Normalized I/Q phasor noise std before atan2 [0, 0.25] (default 0.012)
    bool     edge_spot_phasor_coarse_centroid_fallback = false; // When fg_frac < fg_near_lock, unwrap via energy centroid r_mean instead of binary rf (false = legacy)
    bool     edge_spot_motion_linear_s         = false; // Smooth rational innovation s_beam = m_ex / (1 + m_ex) (a_beam = sqrt(1 - s^2)) vs legacy a_beam = 1 - m
    double   edge_spot_beam_spatial_corr       = 0.0;   // Adjacent-beam spatial AR(1) corr [0, 0.999] for u_beam_fire (0 = legacy white noise)
    double   edge_spot_val_beam_spatial_corr   = -1.0;  // Adjacent-beam spatial AR(1) corr for u_beam_val (< 0 = reuse edge_spot_beam_spatial_corr; [0, 0.999])
    double   multipath_behind_prob     = 0.0;    // Probability per valid beam of behind-obstacle secondary bounce (0.0 = disabled)
    std::vector<MultipathRangeKnot> multipath_behind_range_table; // Optional sorted range_m:prob knots overriding flat prob
    double   multipath_behind_min_m    = 0.60;   // Minimum extra secondary-bounce path behind true hit [m]
    double   multipath_behind_max_m    = 2.60;   // Maximum extra secondary-bounce path behind true hit [m]
    double   multipath_intensity_scale = 0.72;   // Remission scale factor for attenuated secondary-bounce echoes (0, 1]
    double   short_echo_offset_m            = 1.610;  // TiM571 fixed-shortfall ghost offset delta_r [m]
    double   short_echo_offset_std_m        = 0.006;  // Per-hit shortfall jitter std [m]
    double   short_echo_unit_offset_std_m   = 0.008;  // Per-scanner unit offset spread std [m] (clamped +/-0.020 m)
    double   short_echo_min_range_m         = 2.75;   // Minimum wall distance [m] for short echoes (0% below)
    double   short_echo_diffuse_prob        = 0.0;    // Off-normal flickering probability (0.0 = disabled)
    double   short_echo_specular_prob       = 0.0;    // Normal-incidence specular lobe peak probability (0.0 = disabled)
    double   short_echo_specular_half_deg   = 1.12;   // Logistic half-angle [deg] of normal-incidence specular lobe
    double   short_echo_specular_slope_deg  = 0.14;   // Logistic transition width [deg] of specular lobe
    double   short_echo_specular_min_range_m = 3.80;  // Lower range [m] of normal-incidence specular window
    double   short_echo_specular_max_range_m = 6.20;  // Upper range [m] of normal-incidence specular window
    double   short_echo_spatial_corr        = 0.38;   // Beam-to-beam AR(1) correlation [0, 0.99]
    double   short_echo_temporal_corr       = 0.48;   // Scan-to-scan AR(1) correlation [0, 0.999]
    double   short_echo_intensity_scale     = 1.075;  // Reported intensity ratio I_ghost / I_wall
    double   period_jitter_std_s       = 0.0;    // Per-revolution rotor period jitter std [s] (0.0 = exact nominal)
    bool     bounded_period_jitter     = false;  // Crystal-locked phase jitter around fixed nominal grid (no random walk)
    // Opt-in tilted-scanner floor-plane intersection (OFF by default: floor_tilt_rad == 0.0).
    // Models a tilted LiDAR hitting the flat floor plane z=0 along a straight Cartesian line when unoccluded.
    double   floor_tilt_rad            = 0.0;    // Downward tilt angle [rad] of scan plane (0.0 = disabled)
    double   floor_tilt_az_deg         = 135.09; // Device-frame azimuth [deg] of maximum downward tilt
    double   floor_height_m            = 0.135;  // Sensor height above floor plane [m]
    double   floor_max_range_m         = 2.75;   // Max range [m] where grazing floor return stays above photodiode threshold
    double   floor_hit_prob            = 0.57;   // Grazing floor return probability per beam [0, 1]
    float    floor_intensity           = 18.0f;  // Grazing floor return intensity
    double   floor_range_noise_m       = 0.032;  // Range scatter std [m] on grazing floor hits
    double   floor_min_bearing_deg     = -180.0; // Optional device-frame bearing window lower bound [deg]
    double   floor_max_bearing_deg     = 180.0;  // Optional device-frame bearing window upper bound [deg]
    // Opt-in clear-glass specular LiDAR reflection (OFF by default: glass_specular_r0_m == 0.0).
    // Models static glass_pane/lidar_transparent panes returning one solid specular stretch around
    // the normal that slides smoothly with the robot while outside rays drop or pass through.
    double   glass_specular_r0_m           = 0.0;    // 50%-hit normal-incidence range R0 [m] (0.0 = disabled; zero RNG draws)
    double   glass_specular_sigma_deg      = 17.0;   // Specular Gaussian angular width sigma [deg] (> 0)
    double   glass_specular_threshold_std  = 0.20;   // Per-scan scalar log-threshold std (motion-correlated AR(1))
    double   glass_specular_thru_dropout   = 0.80;   // Outside-stretch non-returning (no-echo) probability [0, 1]
    float    glass_specular_peak_intensity = 185.0f; // Specular reflection peak intensity at normal incidence

    bool glassSpecularEnabled() const noexcept
    {
        return glass_specular_r0_m > 0.0;
    }

    bool shortEchoEnabled() const noexcept
    {
        return short_echo_diffuse_prob > 0.0 || short_echo_specular_prob > 0.0;
    }

    bool validate(std::string &error) const
    {
        if (!std::isfinite(min_range_m) || !std::isfinite(max_range_m) ||
            min_range_m <= 0.0 || max_range_m <= min_range_m)
        {
            error = "invalid [min_range_m, max_range_m]";
            return false;
        }
        if (!std::isfinite(range_noise_std_m) || range_noise_std_m < 0.0 ||
            !std::isfinite(range_noise_per_m) || range_noise_per_m < 0.0 ||
            !std::isfinite(range_sweep_jitter_std_m) || range_sweep_jitter_std_m < 0.0)
        {
            error = "range noise sigmas must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(wall_texture_std_m) || wall_texture_std_m < 0.0 ||
            !std::isfinite(wall_texture_corr_len_m) || wall_texture_corr_len_m <= 0.0)
        {
            error = "wall_texture_std_m must be finite >= 0 and wall_texture_corr_len_m must be finite > 0";
            return false;
        }
        if (!std::isfinite(range_scatter_hump_peak_std_m) || range_scatter_hump_peak_std_m < 0.0 ||
            !std::isfinite(range_scatter_hump_peak_range_m) || range_scatter_hump_peak_range_m <= 0.0 ||
            !std::isfinite(range_scatter_hump_log_width) || range_scatter_hump_log_width <= 0.0 ||
            !std::isfinite(range_scatter_hump_floor_std_m) || range_scatter_hump_floor_std_m < 0.0 ||
            !std::isfinite(range_scatter_hump_r2_coeff) || range_scatter_hump_r2_coeff < 0.0 ||
            !std::isfinite(range_scatter_hump_patch_log_std) || range_scatter_hump_patch_log_std < 0.0 ||
            !std::isfinite(range_scatter_hump_spatial_corr) || range_scatter_hump_spatial_corr < 0.0 ||
            range_scatter_hump_spatial_corr >= 1.0)
        {
            error = "range_scatter_hump parameters must be finite and valid";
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
        if (!std::isfinite(signal_dropout_s0) || signal_dropout_s0 < 0.0 || signal_dropout_s0 > 1.0 ||
            !std::isfinite(signal_dropout_r_sat_m) || signal_dropout_r_sat_m <= 0.0 ||
            !std::isfinite(signal_dropout_slope) || signal_dropout_slope <= 0.0 ||
            !std::isfinite(signal_dropout_spatial_corr) || signal_dropout_spatial_corr < 0.0 ||
            signal_dropout_spatial_corr >= 1.0 || !std::isfinite(signal_dropout_rest_corr) ||
            signal_dropout_rest_corr < 0.0 || signal_dropout_rest_corr >= 1.0)
        {
            error = "signal_dropout parameters must be finite and in valid ranges";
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
        if (!std::isfinite(stray_min_range_m) || stray_min_range_m < 0.0)
        {
            error = "stray_min_range_m must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(edge_spot_half_div_rad) || edge_spot_half_div_rad < 0.0 ||
            !std::isfinite(edge_spot_half_aperture_m) || edge_spot_half_aperture_m < 0.0 ||
            (edge_spot_half_div_rad == 0.0 && edge_spot_half_aperture_m == 0.0))
        {
            error = "edge_spot beam geometry must be finite and positive";
            return false;
        }
        if (!std::isfinite(edge_spot_jump_m) || edge_spot_jump_m <= 0.0 ||
            !std::isfinite(edge_spot_u_cutoff) || edge_spot_u_cutoff <= 0.0 ||
            !std::isfinite(edge_spot_peak_prob) || edge_spot_peak_prob < 0.0 || edge_spot_peak_prob > 1.0 ||
            !std::isfinite(edge_spot_sigma_u) || edge_spot_sigma_u <= 0.0)
        {
            error = "edge_spot firing parameters must be finite and valid";
            return false;
        }
        if (!std::isfinite(edge_spot_temporal_corr) || edge_spot_temporal_corr < 0.0 ||
            edge_spot_temporal_corr >= 1.0 || !std::isfinite(edge_spot_val_temporal_corr) ||
            edge_spot_val_temporal_corr < 0.0 || edge_spot_val_temporal_corr >= 1.0 ||
            !std::isfinite(edge_spot_spatial_val_corr) || edge_spot_spatial_val_corr < 0.0 ||
            edge_spot_spatial_val_corr > 1.0)
        {
            error = "edge_spot correlation parameters must be finite in [0, 1)";
            return false;
        }
        if (!std::isfinite(edge_spot_short_prob_near) || edge_spot_short_prob_near < 0.0 ||
            edge_spot_short_prob_near > 1.0 || !std::isfinite(edge_spot_short_decay_r_m) ||
            edge_spot_short_decay_r_m <= 0.0 || !std::isfinite(edge_spot_short_walk_min_m) ||
            !std::isfinite(edge_spot_short_walk_max_m) || edge_spot_short_walk_min_m < 0.0 ||
            edge_spot_short_walk_max_m < edge_spot_short_walk_min_m || !std::isfinite(edge_spot_refl_log_mean) ||
            !std::isfinite(edge_spot_refl_log_std) || edge_spot_refl_log_std < 0.0 ||
            !std::isfinite(edge_spot_short_motion_v_mps) || edge_spot_short_motion_v_mps < 0.0 ||
            !std::isfinite(edge_spot_short_motion_w_radps) || edge_spot_short_motion_w_radps < 0.0 ||
            !std::isfinite(edge_spot_stationary_prob_scale) || edge_spot_stationary_prob_scale < 0.0 ||
            edge_spot_stationary_prob_scale > 1.0 ||
            !std::isfinite(edge_spot_beam_corr) || edge_spot_beam_corr < 0.0 || edge_spot_beam_corr >= 1.0 ||
            !std::isfinite(edge_spot_val_beam_corr) || edge_spot_val_beam_corr >= 1.0 ||
            !std::isfinite(edge_spot_beam_corr_ratio_mid) || edge_spot_beam_corr_ratio_mid < 0.0 ||
            !std::isfinite(edge_spot_beam_corr_ratio_width) || edge_spot_beam_corr_ratio_width <= 0.0 ||
            !std::isfinite(edge_spot_range_power) || edge_spot_range_power < 0.0 || edge_spot_range_power > 4.0 ||
            !std::isfinite(edge_spot_short_step_peak_m) || edge_spot_short_step_peak_m < 0.0 ||
            !std::isfinite(edge_spot_short_step_sigma_m) || edge_spot_short_step_sigma_m <= 0.0 ||
            !std::isfinite(edge_spot_phasor_period_m) || edge_spot_phasor_period_m < 0.0 ||
            !std::isfinite(edge_spot_phasor_phase_offset_rad) || std::abs(edge_spot_phasor_phase_offset_rad) > 3.15 ||
            !std::isfinite(edge_spot_phasor_mark_rssi_mean) || edge_spot_phasor_mark_rssi_mean < 0.0 ||
            edge_spot_phasor_mark_rssi_mean >= 32768.0 ||
            !std::isfinite(edge_spot_phasor_mark_rssi_std) || edge_spot_phasor_mark_rssi_std < 0.0 ||
            !std::isfinite(edge_spot_phasor_coarse_overlap_m) || edge_spot_phasor_coarse_overlap_m < 0.0 ||
            !std::isfinite(edge_spot_phasor_coarse_width_m) || edge_spot_phasor_coarse_width_m <= 0.0 ||
            !std::isfinite(edge_spot_phasor_fg_near_lock) || edge_spot_phasor_fg_near_lock < 0.0 ||
            edge_spot_phasor_fg_near_lock > 1.0 ||
            !std::isfinite(edge_spot_phasor_fg_far_lock) || edge_spot_phasor_fg_far_lock < 0.0 ||
            edge_spot_phasor_fg_far_lock >= 0.5 ||
            !std::isfinite(edge_spot_phasor_cancel_drop_amp) || edge_spot_phasor_cancel_drop_amp < 0.0 ||
            edge_spot_phasor_cancel_drop_amp > 0.5 ||
            !std::isfinite(edge_spot_phasor_iq_sigma) || edge_spot_phasor_iq_sigma < 0.0 ||
            edge_spot_phasor_iq_sigma > 0.25 ||
            !std::isfinite(edge_spot_beam_spatial_corr) || edge_spot_beam_spatial_corr < 0.0 ||
            edge_spot_beam_spatial_corr > 0.999 ||
            !std::isfinite(edge_spot_val_beam_spatial_corr) ||
            (edge_spot_val_beam_spatial_corr >= 0.0 && edge_spot_val_beam_spatial_corr > 0.999))
        {
            error = "edge_spot range-mixing parameters must be finite and valid";
            return false;
        }
        if (!std::isfinite(multipath_behind_prob) || multipath_behind_prob < 0.0 || multipath_behind_prob > 1.0)
        {
            error = "multipath_behind_prob must be in [0, 1]";
            return false;
        }
        for (std::size_t k = 0; k < multipath_behind_range_table.size(); ++k)
        {
            const auto &knot = multipath_behind_range_table[k];
            if (!std::isfinite(knot.range_m) || knot.range_m < 0.0 ||
                !std::isfinite(knot.prob) || knot.prob < 0.0 || knot.prob > 1.0)
            {
                error = "multipath_behind_range_table knots must have range_m >= 0 and prob in [0, 1]";
                return false;
            }
            if (k > 0 && knot.range_m <= multipath_behind_range_table[k - 1].range_m + 1e-9)
            {
                error = "multipath_behind_range_table must be strictly ascending in range_m";
                return false;
            }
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
        if (!std::isfinite(short_echo_offset_m) || short_echo_offset_m <= 0.0 ||
            !std::isfinite(short_echo_offset_std_m) || short_echo_offset_std_m < 0.0 ||
            !std::isfinite(short_echo_unit_offset_std_m) || short_echo_unit_offset_std_m < 0.0 ||
            !std::isfinite(short_echo_min_range_m) || short_echo_min_range_m < 0.0 ||
            !std::isfinite(short_echo_diffuse_prob) || short_echo_diffuse_prob < 0.0 || short_echo_diffuse_prob > 1.0 ||
            !std::isfinite(short_echo_specular_prob) || short_echo_specular_prob < 0.0 || short_echo_specular_prob > 1.0 ||
            !std::isfinite(short_echo_specular_half_deg) || short_echo_specular_half_deg <= 0.0 ||
            !std::isfinite(short_echo_specular_slope_deg) || short_echo_specular_slope_deg <= 0.0 ||
            !std::isfinite(short_echo_specular_min_range_m) || !std::isfinite(short_echo_specular_max_range_m) ||
            short_echo_specular_min_range_m < 0.0 || short_echo_specular_max_range_m <= short_echo_specular_min_range_m ||
            !std::isfinite(short_echo_spatial_corr) || short_echo_spatial_corr < 0.0 || short_echo_spatial_corr >= 1.0 ||
            !std::isfinite(short_echo_temporal_corr) || short_echo_temporal_corr < 0.0 || short_echo_temporal_corr >= 1.0 ||
            !std::isfinite(short_echo_intensity_scale) || short_echo_intensity_scale <= 0.0 || short_echo_intensity_scale > 5.0)
        {
            error = "short_echo parameters must be finite and in valid ranges";
            return false;
        }
        if (!std::isfinite(period_jitter_std_s) || period_jitter_std_s < 0.0 || period_jitter_std_s > 0.05)
        {
            error = "period_jitter_std_s must be finite in [0, 0.05]";
            return false;
        }
        if (!std::isfinite(glass_specular_r0_m) || glass_specular_r0_m < 0.0 || glass_specular_r0_m > 25.0 ||
            !std::isfinite(glass_specular_sigma_deg) || glass_specular_sigma_deg <= 0.0 ||
            glass_specular_sigma_deg > 90.0 ||
            !std::isfinite(glass_specular_threshold_std) || glass_specular_threshold_std < 0.0 ||
            glass_specular_threshold_std > 5.0 ||
            !std::isfinite(glass_specular_thru_dropout) || glass_specular_thru_dropout < 0.0 ||
            glass_specular_thru_dropout > 1.0 ||
            !std::isfinite(glass_specular_peak_intensity) || glass_specular_peak_intensity < 0.0f)
        {
            error = "glass_specular parameters must be finite and in valid ranges";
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

// Bounded crystal-clock phase offset [ns] around a fixed nominal grid (zero cumulative random walk).
// Uses sigma_phi = period_jitter_std_s / sqrt(2) so inter-scan dt_k = T + (phi_{k+1} - phi_k) has
// exact standard deviation period_jitter_std_s while |t_k - (t_0 + k*T)| stays strictly bounded.
inline int64_t computeBoundedCrystalPhaseOffsetNs(int64_t nominal_period_ns,
                                                  double period_jitter_std_s,
                                                  double z_standard_normal)
{
    if (nominal_period_ns <= 0 || !std::isfinite(period_jitter_std_s) || period_jitter_std_s <= 0.0)
    {
        return 0;
    }
    const double z         = std::isfinite(z_standard_normal) ? z_standard_normal : 0.0;
    const double sigma_phi = period_jitter_std_s * 0.7071067811865475;  // 1 / sqrt(2)
    const double nominal_s = static_cast<double>(nominal_period_ns) * 1e-9;
    const double max_abs_s = std::min(3.0 * sigma_phi, 0.15 * nominal_s);
    const double delta_s   = std::clamp(sigma_phi * z, -max_abs_s, max_abs_s);
    return static_cast<int64_t>(std::llround(delta_s * 1e9));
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


}  // namespace gazebo_sim
