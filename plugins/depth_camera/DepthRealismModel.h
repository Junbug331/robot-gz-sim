#pragma once

// Pure C++17, ROS-free and Gazebo-free opt-in stereo depth realism post-pass for DepthCameraPlugin.
// Models Intel RealSense D435i quadratic stereo range noise (sigma_Z(z) = depth_quad_noise_coeff * z^2,
// matching <= 2% RMS at 2.0 m), 4-connected thin-object depth discontinuity edge noise & dropout,
// and glossy/blank-surface correspondence dropout. All parameters default to 0.0 (disabled).

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace gazebo_sim
{

struct DepthRealismConfig
{
    double quad_noise_coeff   = 0.0;   // [1/m] sigma_Z(z) = quad_noise_coeff * z^2 (0.0 = off)
    double edge_dropout_prob  = 0.0;   // [0..1] dropout probability on 4-connected depth discontinuities
    double edge_jump_m        = 0.15;  // [m] neighbor depth jump threshold classifying a depth edge
    double edge_noise_std_m   = 0.0;   // [m] extra grazing/edge scatter sigma on surviving edge pixels
    double glare_dropout_prob = 0.0;   // [0..1] glossy/blank-surface stereo dropout probability

    bool enabled() const noexcept
    {
        return quad_noise_coeff > 0.0 || edge_dropout_prob > 0.0 || edge_noise_std_m > 0.0 ||
               glare_dropout_prob > 0.0;
    }
};

inline std::string normalizeDepthRealismToken(const std::string &raw)
{
    std::size_t start = 0u;
    while (start < raw.size() && std::isspace(static_cast<unsigned char>(raw[start]))) ++start;
    std::size_t end = raw.size();
    while (end > start && std::isspace(static_cast<unsigned char>(raw[end - 1u]))) --end;
    std::string out;
    out.reserve(end - start);
    for (std::size_t i = start; i < end; ++i)
    {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(raw[i]))));
    }
    return out;
}

inline bool resolveDepthRealismPreset(const std::string &preset_name, DepthRealismConfig &out_cfg, std::string &error)
{
    const std::string key = normalizeDepthRealismToken(preset_name);
    if (key.empty() || key == "none")
    {
        out_cfg = DepthRealismConfig{};
        return true;
    }
    if (key == "d435i_typical")
    {
        // Intel D435i datasheet: <= 2% Z-RMS at 2 m (0.005 * 2^2 = 0.020 m = 1.0% RMS at 2 m).
        out_cfg.quad_noise_coeff   = 0.005;
        out_cfg.edge_dropout_prob  = 0.25;
        out_cfg.edge_jump_m        = 0.15;
        out_cfg.edge_noise_std_m   = 0.015;
        out_cfg.glare_dropout_prob = 0.015;
        return true;
    }
    if (key == "d435i_harsh")
    {
        // Upper envelope at Intel D435i 2% RMS @ 2 m limit (0.010 * 2^2 = 0.040 m = 2.0% RMS at 2 m).
        out_cfg.quad_noise_coeff   = 0.010;
        out_cfg.edge_dropout_prob  = 0.50;
        out_cfg.edge_jump_m        = 0.10;
        out_cfg.edge_noise_std_m   = 0.035;
        out_cfg.glare_dropout_prob = 0.05;
        return true;
    }
    error = "unsupported depth_realism_preset '" + preset_name + "' (expected none|d435i_typical|d435i_harsh)";
    return false;
}

inline bool validateDepthRealismConfig(const DepthRealismConfig &cfg, std::string &error)
{
    if (!std::isfinite(cfg.quad_noise_coeff) || cfg.quad_noise_coeff < 0.0)
    {
        error = "depth_quad_noise_coeff must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.edge_dropout_prob) || cfg.edge_dropout_prob < 0.0 || cfg.edge_dropout_prob > 1.0)
    {
        error = "depth_edge_dropout_prob must be finite and in [0, 1]";
        return false;
    }
    if (!std::isfinite(cfg.edge_jump_m) || cfg.edge_jump_m <= 0.0)
    {
        error = "depth_edge_jump_m must be finite and > 0";
        return false;
    }
    if (!std::isfinite(cfg.edge_noise_std_m) || cfg.edge_noise_std_m < 0.0)
    {
        error = "depth_edge_noise_std_m must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.glare_dropout_prob) || cfg.glare_dropout_prob < 0.0 || cfg.glare_dropout_prob > 1.0)
    {
        error = "depth_glare_dropout_prob must be finite and in [0, 1]";
        return false;
    }
    return true;
}

inline double depthRealismQuadSigmaM(const DepthRealismConfig &cfg, double depth_m) noexcept
{
    if (!std::isfinite(depth_m) || depth_m <= 0.0 || cfg.quad_noise_coeff <= 0.0) return 0.0;
    return cfg.quad_noise_coeff * depth_m * depth_m;
}

// Applies opt-in quadratic range noise, thin-object edge dropout/scatter, and glossy/blank-surface
// dropout in-place to a row-major 16UC1 millimeter depth buffer. When cfg.enabled() is false,
// performs zero RNG draws and zero pixel mutations.
inline void applyDepthRealismPostPass(std::vector<uint16_t> &depth_mm,
                                      uint32_t cols,
                                      uint32_t rows,
                                      double min_depth_m,
                                      double max_depth_m,
                                      const DepthRealismConfig &cfg,
                                      std::mt19937 *rng,
                                      std::vector<uint16_t> *scratch_orig = nullptr)
{
    if (!cfg.enabled() || !rng || cols == 0u || rows == 0u) return;
    const std::size_t n_px = static_cast<std::size_t>(cols) * static_cast<std::size_t>(rows);
    if (depth_mm.size() != n_px) return;

    std::vector<uint16_t> local_orig;
    std::vector<uint16_t> &orig = scratch_orig ? *scratch_orig : local_orig;
    orig.assign(depth_mm.begin(), depth_mm.end());

    const bool check_edge = (cfg.edge_dropout_prob > 0.0 || cfg.edge_noise_std_m > 0.0) &&
                            (cols >= 2u || rows >= 2u);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::normal_distribution<double>       normal(0.0, 1.0);

    for (uint32_t r = 0u; r < rows; ++r)
    {
        const std::size_t row_off = static_cast<std::size_t>(r) * cols;
        for (uint32_t c = 0u; c < cols; ++c)
        {
            const std::size_t idx    = row_off + c;
            const uint16_t    raw_mm = orig[idx];
            if (raw_mm == 0u) continue;
            const double z_m = static_cast<double>(raw_mm) * 0.001;

            if (cfg.glare_dropout_prob > 0.0 && u01(*rng) < cfg.glare_dropout_prob)
            {
                depth_mm[idx] = 0u;
                continue;
            }

            bool is_edge = false;
            if (check_edge)
            {
                const auto neighbor_jumps = [&](std::size_t nb_idx) -> bool {
                    const uint16_t nb_mm = orig[nb_idx];
                    if (nb_mm == 0u) return false;
                    const double z_nb = static_cast<double>(nb_mm) * 0.001;
                    return std::abs(z_nb - z_m) >= cfg.edge_jump_m;
                };
                if (c > 0u && neighbor_jumps(idx - 1u)) is_edge = true;
                else if (c + 1u < cols && neighbor_jumps(idx + 1u)) is_edge = true;
                else if (r > 0u && neighbor_jumps(idx - cols)) is_edge = true;
                else if (r + 1u < rows && neighbor_jumps(idx + cols)) is_edge = true;
            }

            if (is_edge && cfg.edge_dropout_prob > 0.0 && u01(*rng) < cfg.edge_dropout_prob)
            {
                depth_mm[idx] = 0u;
                continue;
            }

            double sigma_m = depthRealismQuadSigmaM(cfg, z_m);
            if (is_edge && cfg.edge_noise_std_m > 0.0)
            {
                sigma_m = std::hypot(sigma_m, cfg.edge_noise_std_m);
            }
            if (sigma_m > 0.0)
            {
                const double noisy_m = z_m + sigma_m * normal(*rng);
                if (!std::isfinite(noisy_m) || noisy_m < min_depth_m || noisy_m > max_depth_m)
                {
                    depth_mm[idx] = 0u;
                }
                else
                {
                    const double   mm      = std::round(noisy_m * 1000.0);
                    const uint32_t clamped = static_cast<uint32_t>(std::clamp(mm, 1.0, 65535.0));
                    depth_mm[idx]          = static_cast<uint16_t>(clamped);
                }
            }
        }
    }
}

}  // namespace gazebo_sim
