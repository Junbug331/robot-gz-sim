#pragma once

// Configuration, scaled intrinsics, and validation helpers for FisheyeCameraRemap.
// Pure C++17, ROS-free and Gazebo-free.

#include "gazebo_sim_policy/CameraLensDistortion.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace gazebo_sim
{

enum class SourceProjection
{
    Equidistant,
    Rectilinear,
};

struct FisheyeRemapConfig
{
    CameraLensKind        lens_kind                 = CameraLensKind::Fisheye;
    SourceProjection      src_projection            = SourceProjection::Equidistant;
    uint32_t              output_width              = 640u;
    uint32_t              output_height             = 360u;
    uint32_t              calib_width               = 1920u;
    uint32_t              calib_height              = 1080u;
    double                fx                        = 450.0;
    double                fy                        = 450.0;
    double                cx                        = 960.0;
    double                cy                        = 540.0;
    std::array<double, 4> fisheye_k{0.0, 0.0, 0.0, 0.0};
    // OpenCV 8-term rational Brown-Conrady [k1, k2, p1, p2, k3, k4, k5, k6] when lens_kind == Standard.
    std::array<double, 8> standard_dist{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    // Source image model:
    //   - Equidistant: fragPos radius r = src_f * theta, where 1.0 fragPos unit = src_width / 2 px.
    //   - Rectilinear: single-pass pinhole camera with horizontal FOV src_hfov_rad (square pixels).
    uint32_t              src_width                 = 512u;
    uint32_t              src_height                = 512u;
    double                src_f                     = 1.0 / 1.56;
    double                src_cutoff_rad            = 1.56;
    double                src_hfov_rad              = 0.0;

    // Circular aperture & optical shading (pixel radii & optional center in calib_width x calib_height coordinates).
    // Set image_circle_radius_px <= 0.0 to disable circular aperture masking.
    // Set image_circle_cx_px / image_circle_cy_px < 0.0 to center the circle on (cx, cy).
    double                image_circle_radius_px    = 0.0;
    double                image_circle_cx_px        = -1.0;
    double                image_circle_cy_px        = -1.0;
    double                vignette_feather_px       = 24.0;
    double                barrel_rim_outer_px       = 0.0;
    double                barrel_rim_feather_px     = 20.0;
    double                barrel_rim_gain           = 0.0;
    double                natural_vignette_strength = 0.0;

    // Optional 850 nm IR-bandpass + coaxial LED ring response + optical veiling-glare bloom.
    bool                  ir_bandpass_enabled          = false;
    double                ir_background_gain           = 0.06;
    double                ir_highlight_knee            = 175.0;
    double                ir_highlight_gamma           = 0.75;
    bool                  ir_chromatic_key_enabled     = false;
    double                ir_coaxial_led_falloff_power = 0.0;
    double                ir_glare_bloom_strength      = 0.0;
    double                ir_glare_bloom_radius_px     = 48.0;
    uint8_t               ir_glare_bloom_threshold     = 160u;

    // Normalized [0, 1] per-channel Gaussian pixel noise stddev (0.0 disables noise).
    double                noise_stddev              = 0.0;
    uint32_t              noise_seed                = 0u;

    // Opt-in rotational horizontal motion blur during yaw turns (<= 0 disables with zero cost).
    double                motion_blur_shutter_s     = 0.0;
    double                motion_blur_max_px        = 48.0;
};

struct ScaledCameraIntrinsics
{
    CameraLensKind        lens_kind = CameraLensKind::Fisheye;
    uint32_t              width     = 0u;
    uint32_t              height    = 0u;
    double                fx        = 0.0;
    double                fy        = 0.0;
    double                cx        = 0.0;
    double                cy        = 0.0;
    std::array<double, 4> fisheye_k{0.0, 0.0, 0.0, 0.0};
    std::array<double, 8> standard_dist{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
};

inline bool validateFisheyeRemapConfig(const FisheyeRemapConfig &cfg, std::string &why)
{
    if (cfg.output_width == 0u || cfg.output_height == 0u)
    {
        why = "output_width and output_height must be > 0";
        return false;
    }
    if (cfg.calib_width == 0u || cfg.calib_height == 0u)
    {
        why = "calib_width and calib_height must be > 0";
        return false;
    }
    if (cfg.src_width < 2u || cfg.src_height < 2u)
    {
        why = "src_width and src_height must be >= 2";
        return false;
    }
    if (!std::isfinite(cfg.fx) || cfg.fx <= 0.0 || !std::isfinite(cfg.fy) || cfg.fy <= 0.0)
    {
        why = "fx and fy must be finite and > 0";
        return false;
    }
    if (!std::isfinite(cfg.cx) || !std::isfinite(cfg.cy) || !std::isfinite(cfg.image_circle_cx_px) ||
        !std::isfinite(cfg.image_circle_cy_px))
    {
        why = "cx, cy, and image_circle center must be finite";
        return false;
    }
    for (double k : cfg.fisheye_k)
    {
        if (!std::isfinite(k))
        {
            why = "fisheye_k entries must all be finite";
            return false;
        }
    }
    for (double d : cfg.standard_dist)
    {
        if (!std::isfinite(d))
        {
            why = "standard_dist entries must all be finite";
            return false;
        }
    }
    if (!std::isfinite(cfg.ir_background_gain) || cfg.ir_background_gain < 0.0 || cfg.ir_background_gain > 1.0)
    {
        why = "ir_background_gain must be in [0, 1]";
        return false;
    }
    if (!std::isfinite(cfg.ir_highlight_knee) || cfg.ir_highlight_knee < 1.0 || cfg.ir_highlight_knee > 254.0)
    {
        why = "ir_highlight_knee must be in [1, 254]";
        return false;
    }
    if (!std::isfinite(cfg.ir_highlight_gamma) || cfg.ir_highlight_gamma < 0.1 || cfg.ir_highlight_gamma > 4.0)
    {
        why = "ir_highlight_gamma must be in [0.1, 4.0]";
        return false;
    }
    if (!std::isfinite(cfg.ir_coaxial_led_falloff_power) || cfg.ir_coaxial_led_falloff_power < 0.0 ||
        cfg.ir_coaxial_led_falloff_power > 6.0)
    {
        why = "ir_coaxial_led_falloff_power must be in [0, 6]";
        return false;
    }
    if (!std::isfinite(cfg.ir_glare_bloom_strength) || cfg.ir_glare_bloom_strength < 0.0 ||
        cfg.ir_glare_bloom_strength > 2.0)
    {
        why = "ir_glare_bloom_strength must be in [0, 2]";
        return false;
    }
    if (!std::isfinite(cfg.ir_glare_bloom_radius_px) || cfg.ir_glare_bloom_radius_px < 4.0 ||
        cfg.ir_glare_bloom_radius_px > 200.0)
    {
        why = "ir_glare_bloom_radius_px must be in [4, 200]";
        return false;
    }
    if (cfg.ir_glare_bloom_threshold > 254u)
    {
        why = "ir_glare_bloom_threshold must be in [0, 254]";
        return false;
    }
    if (cfg.src_projection == SourceProjection::Rectilinear)
    {
        if (!std::isfinite(cfg.src_hfov_rad) || cfg.src_hfov_rad <= 0.05 || cfg.src_hfov_rad >= 3.05)
        {
            why = "src_hfov_rad must be in (0.05, 3.05) rad for rectilinear source projection";
            return false;
        }
    }
    else
    {
        if (!std::isfinite(cfg.src_f) || cfg.src_f <= 0.0)
        {
            why = "src_f must be finite and > 0";
            return false;
        }
        if (!std::isfinite(cfg.src_cutoff_rad) || cfg.src_cutoff_rad <= 0.0 ||
            cfg.src_cutoff_rad >= 3.14159265358979323846)
        {
            why = "src_cutoff_rad must be in (0, pi)";
            return false;
        }
    }
    if (!std::isfinite(cfg.image_circle_radius_px) || cfg.image_circle_radius_px < 0.0)
    {
        why = "image_circle_radius_px must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.vignette_feather_px) || cfg.vignette_feather_px < 0.0)
    {
        why = "vignette_feather_px must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.barrel_rim_outer_px) || cfg.barrel_rim_outer_px < 0.0 ||
        !std::isfinite(cfg.barrel_rim_feather_px) || cfg.barrel_rim_feather_px < 0.0 ||
        !std::isfinite(cfg.barrel_rim_gain) || cfg.barrel_rim_gain < 0.0 || cfg.barrel_rim_gain > 1.0)
    {
        why = "barrel rim parameters must be finite with barrel_rim_gain in [0, 1]";
        return false;
    }
    if (!std::isfinite(cfg.natural_vignette_strength) || cfg.natural_vignette_strength < 0.0 ||
        cfg.natural_vignette_strength > 0.9)
    {
        why = "natural_vignette_strength must be in [0, 0.9]";
        return false;
    }
    if (!std::isfinite(cfg.noise_stddev) || cfg.noise_stddev < 0.0 || cfg.noise_stddev > 0.5)
    {
        why = "noise_stddev must be in [0, 0.5]";
        return false;
    }
    if (!std::isfinite(cfg.motion_blur_shutter_s) || cfg.motion_blur_shutter_s < 0.0 ||
        cfg.motion_blur_shutter_s > 0.2)
    {
        why = "motion_blur_shutter_s must be in [0, 0.2]";
        return false;
    }
    if (!std::isfinite(cfg.motion_blur_max_px) || cfg.motion_blur_max_px < 1.0 ||
        cfg.motion_blur_max_px > 256.0)
    {
        why = "motion_blur_max_px must be in [1, 256]";
        return false;
    }
    return true;
}

}  // namespace gazebo_sim
