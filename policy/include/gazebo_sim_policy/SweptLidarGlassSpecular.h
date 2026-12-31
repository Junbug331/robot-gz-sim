#pragma once

// Pure C++17, ROS-free and Gazebo-free 2D LiDAR clear-glass specular reflection model.
//
// Models clear glass panes (static colliders matching isLidarTransparentCollisionName) returning
// ONE solid contiguous specular stretch around the pane normal that slides smoothly with the robot,
// while rays outside the specular cone either drop (specular bounce away from receiver) or pass
// through to walls/objects behind the glass:
//   log_S(r, theta) = 2 * ln(R0 / r) - 0.5 * (theta / sigma_rad)^2
// Reflected iff log_S(r, theta) >= log_thresh_scan, where log_thresh_scan is a single per-scan
// scalar evolving smoothly with robot translation and rotation (no per-beam ripple).
// Grounded in LDROBOT STL-27L recordings on the KumKang 2F east glass wall (FIT: 20261231T064154Z;
// HOLDOUT: 063642Z & 064423Z) and verified on per-scan stretch count, width, solidity, returns,
// pass-through share, and scan-to-scan shift beside the cart.
// Consumes zero RNG draws and leaves scans bit-identical when !cfg.glassSpecularEnabled().

#include "gazebo_sim_policy/PrimitiveRayGeometry.h"
#include "gazebo_sim_policy/SweptLidarTiming.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

namespace gazebo_sim
{

inline constexpr uint64_t kLidarGlassSpecularSeedSalt = 0x474C5353ULL;  // "GLSS"

enum class GlassSpecularDecision : uint8_t
{
    PassThrough = 0,
    Reflect     = 1,
    Drop        = 2,
};

struct GlassSpecularResult
{
    GlassSpecularDecision decision  = GlassSpecularDecision::PassThrough;
    float                 intensity = 0.0f;
};

struct GlassSpecularState
{
    double log_thresh  = 0.0;
    bool   initialized = false;

    void reset() noexcept
    {
        log_thresh  = 0.0;
        initialized = false;
    }
};

// Advance the per-scan scalar log-threshold once per revolution.
// Preserves stationary variance (threshold_std^2) at every speed while evolving smoothly as the
// robot translates or rotates, producing one solid specular stretch per pane per scan.
// Consumes zero RNG draws when !cfg.glassSpecularEnabled().
inline void stepGlassSpecularScan(const SweptLidarNoiseConfig &cfg,
                                  GlassSpecularState &state,
                                  std::mt19937 &rng,
                                  double linear_speed_mps = 0.0,
                                  double angular_speed_radps = 0.0,
                                  double dt_s = 0.0)
{
    if (!cfg.glassSpecularEnabled()) return;

    const double s_th = std::max(0.0, cfg.glass_specular_threshold_std);
    if (!state.initialized)
    {
        state.log_thresh  = (s_th > 0.0) ? (s_th * std::normal_distribution<double>(0.0, 1.0)(rng)) : 0.0;
        state.initialized = true;
        return;
    }

    if (s_th <= 0.0)
    {
        state.log_thresh = 0.0;
        return;
    }

    const double v_eff  = (std::isfinite(linear_speed_mps) && linear_speed_mps > 0.0) ? linear_speed_mps : 0.0;
    const double w_eff  = (std::isfinite(angular_speed_radps) && angular_speed_radps > 0.0) ? angular_speed_radps : 0.0;
    const double dt_eff = (std::isfinite(dt_s) && dt_s > 0.0) ? dt_s : 0.0;
    const double u_move = (v_eff * dt_eff) / 0.60 + (w_eff * dt_eff) / 0.30;
    const double rho_t  = 0.98 * std::exp(-u_move);
    const double beta_t = std::sqrt(std::max(0.0, 1.0 - rho_t * rho_t));
    const double z      = std::normal_distribution<double>(0.0, 1.0)(rng);
    state.log_thresh    = rho_t * state.log_thresh + beta_t * s_th * z;
}

// Compute incidence cosine against a glass pane's broad surface normal when the collider is a thin
// sheet box (prevents false normal-incidence reflections when a grazing ray clips a 14 mm seam cap).
inline double computeGlassPaneBroadFaceCosIncidence(const RayCollider &col,
                                                    const RayVec3 &world_ray_dir,
                                                    double fallback_cos_inc) noexcept
{
    if (col.kind == RayPrimitiveKind::Box)
    {
        RayVec3 local_normal{0.0, 0.0, 0.0};
        if (col.dims.x < 0.05 && col.dims.y > 4.0 * col.dims.x)
        {
            local_normal = {1.0, 0.0, 0.0};
        }
        else if (col.dims.y < 0.05 && col.dims.x > 4.0 * col.dims.y)
        {
            local_normal = {0.0, 1.0, 0.0};
        }
        if (local_normal.x != 0.0 || local_normal.y != 0.0)
        {
            const RayVec3 world_n = rayRotateVec(rayQuatConjugate(col.inv_rot), local_normal);
            const double  d_len   = std::sqrt(world_ray_dir.x * world_ray_dir.x +
                                              world_ray_dir.y * world_ray_dir.y +
                                              world_ray_dir.z * world_ray_dir.z);
            const double  n_len   = std::sqrt(world_n.x * world_n.x + world_n.y * world_n.y + world_n.z * world_n.z);
            if (d_len > 1e-12 && n_len > 1e-12)
            {
                const double dot = world_n.x * world_ray_dir.x + world_n.y * world_ray_dir.y +
                                   world_n.z * world_ray_dir.z;
                return std::clamp(std::abs(dot) / (d_len * n_len), 0.0, 1.0);
            }
        }
    }
    return std::isfinite(fallback_cos_inc) ? std::clamp(fallback_cos_inc, 0.0, 1.0) : 0.0;
}

// Evaluate specular reflection vs. Fresnel pass-through vs. non-returning glass drop for a ray
// intersecting a clear glass pane at distance glass_range_m and incidence cosine cos_incidence.
inline GlassSpecularResult evaluateGlassSpecularHit(const SweptLidarNoiseConfig &cfg,
                                                    double glass_range_m,
                                                    double cos_incidence,
                                                    double scan_log_thresh,
                                                    double u01_draw) noexcept
{
    if (!cfg.glassSpecularEnabled() || !std::isfinite(glass_range_m) || glass_range_m <= 0.0 ||
        !std::isfinite(cos_incidence) || cos_incidence <= 0.0)
    {
        return {};
    }

    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    const double     c         = std::clamp(cos_incidence, 0.0, 1.0);
    const double     theta_deg = std::acos(c) * kRadToDeg;
    const double     sig_deg   = std::max(1e-3, cfg.glass_specular_sigma_deg);
    const double     ang_ratio = theta_deg / sig_deg;
    const double     log_s     = 2.0 * std::log(cfg.glass_specular_r0_m / glass_range_m) -
                                 0.5 * ang_ratio * ang_ratio;
    const double     thresh    = std::isfinite(scan_log_thresh) ? scan_log_thresh : 0.0;

    if (log_s >= thresh)
    {
        const double exp_ang = std::exp(-0.5 * ang_ratio * ang_ratio);
        const double atten   = 1.0 / (1.0 + std::max(0.0, cfg.intensity_range_atten_k) * glass_range_m * glass_range_m);
        const double raw_int = static_cast<double>(cfg.glass_specular_peak_intensity) * exp_ang * atten;
        const float  inten   = static_cast<float>(std::clamp(raw_int, 15.0, 255.0));
        return {GlassSpecularDecision::Reflect, inten};
    }

    if (cfg.glass_specular_thru_dropout > 0.0 && std::isfinite(u01_draw) && u01_draw < cfg.glass_specular_thru_dropout)
    {
        return {GlassSpecularDecision::Drop, 0.0f};
    }
    return {GlassSpecularDecision::PassThrough, 0.0f};
}

}  // namespace gazebo_sim
