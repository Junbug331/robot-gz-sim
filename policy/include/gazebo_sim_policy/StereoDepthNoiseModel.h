#pragma once

// Pure C++17, ROS-free and Gazebo-free stereo depth RMS noise model, depth-to-color
// alignment reprojector, and PointCloud2 xyz/xyzrgb point builder for RealSense D455.
//
// Stereo triangulation depth RMS error law (Intel RealSense D400 Series Datasheet):
//   sigma_Z(Z) = sqrt(sigma_0^2 + (Z^2 * sigma_d / (f_x * B))^2)
// where B = 0.095 m (D455 baseline), f_x is depth focal length in pixels, sigma_d is
// subpixel disparity RMS (0.08 px nominal), and sigma_0 is floor noise before 1 mm rounding.

#include "gazebo_sim_policy/ParallelRowPool.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <random>
#include <string>
#include <vector>

namespace gazebo_sim
{

struct StereoDepthNoiseConfig
{
    double baseline_m        = 0.095;
    double focal_length_px   = 446.80;
    double subpixel_rms_px   = 0.08;
    double floor_noise_std_m = 0.0005;
    double min_depth_m            = 0.35;
    double max_depth_m            = 6.0;
    double edge_jump_m            = 0.15;  // Depth step [m] to classify a foreground-to-background stereo edge
    double edge_flying_pixel_prob = 0.0;   // Mixed/flying-pixel probability at sharp depth discontinuities (0.0 = off)
    double edge_dropout_prob      = 0.0;   // Stereo occlusion shadow dropout probability at depth edges (0.0 = off)
    double edge_noise_std_m       = 0.0;   // Extra grazing/edge scatter sigma [m] on surviving edge pixels (0.0 = off)
    double edge_flying_min_frac   = 0.15;  // Min interpolation fraction toward background for flying pixels
    double edge_flying_max_frac   = 0.85;  // Max interpolation fraction toward background for flying pixels
    double glare_dropout_prob     = 0.0;   // Glossy/blank-surface stereo correspondence dropout probability (0.0 = off)
    double far_dropout_prob       = 0.0;   // Max texture/SNR dropout probability at max_depth_m (scales with (z/z_max)^2)

    bool validate(std::string &why) const
    {
        if (!std::isfinite(baseline_m) || baseline_m <= 0.0)
        {
            why = "baseline_m must be finite and > 0";
            return false;
        }
        if (!std::isfinite(focal_length_px) || focal_length_px <= 0.0)
        {
            why = "focal_length_px must be finite and > 0";
            return false;
        }
        if (!std::isfinite(subpixel_rms_px) || subpixel_rms_px < 0.0)
        {
            why = "subpixel_rms_px must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(floor_noise_std_m) || floor_noise_std_m < 0.0)
        {
            why = "floor_noise_std_m must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(min_depth_m) || !std::isfinite(max_depth_m) ||
            min_depth_m <= 0.0 || max_depth_m <= min_depth_m || max_depth_m > 65.0)
        {
            why = "invalid [min_depth_m, max_depth_m] range";
            return false;
        }
        if (!std::isfinite(edge_jump_m) || edge_jump_m <= 0.0)
        {
            why = "edge_jump_m must be finite and > 0";
            return false;
        }
        if (!std::isfinite(edge_flying_pixel_prob) || edge_flying_pixel_prob < 0.0 || edge_flying_pixel_prob > 1.0)
        {
            why = "edge_flying_pixel_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(edge_dropout_prob) || edge_dropout_prob < 0.0 || edge_dropout_prob > 1.0)
        {
            why = "edge_dropout_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(edge_noise_std_m) || edge_noise_std_m < 0.0)
        {
            why = "edge_noise_std_m must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(edge_flying_min_frac) || !std::isfinite(edge_flying_max_frac) ||
            edge_flying_min_frac < 0.0 || edge_flying_max_frac > 1.0 ||
            edge_flying_min_frac > edge_flying_max_frac)
        {
            why = "edge flying fractions must satisfy 0 <= min <= max <= 1";
            return false;
        }
        if (!std::isfinite(glare_dropout_prob) || glare_dropout_prob < 0.0 || glare_dropout_prob > 1.0)
        {
            why = "glare_dropout_prob must be in [0, 1]";
            return false;
        }
        if (!std::isfinite(far_dropout_prob) || far_dropout_prob < 0.0 || far_dropout_prob > 1.0)
        {
            why = "far_dropout_prob must be in [0, 1]";
            return false;
        }
        return true;
    }
};

struct StereoPinholeIntrinsics
{
    uint32_t width  = 0u;
    uint32_t height = 0u;
    double   fx     = 0.0;
    double   fy     = 0.0;
    double   cx     = 0.0;
    double   cy     = 0.0;

    bool valid() const
    {
        return width > 0u && height > 0u &&
               std::isfinite(fx) && fx > 0.0 &&
               std::isfinite(fy) && fy > 0.0 &&
               std::isfinite(cx) && std::isfinite(cy);
    }
};

struct StereoPointXYZRGB
{
    float    x          = 0.0f;
    float    y          = 0.0f;
    float    z          = 0.0f;
    uint32_t rgb_packed = 0u;
};

namespace detail
{

struct FastStereoRng
{
    uint64_t state      = 0u;
    float    spare_norm = 0.0f;
    bool     has_spare  = false;

    static uint64_t mix64(uint64_t x) noexcept
    {
        x += 0x9E3779B97F4A7C15ULL;
        x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
        x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
        return x ^ (x >> 31);
    }

    explicit FastStereoRng(uint64_t seed) noexcept : state(mix64(seed)) {}

    uint64_t nextU64() noexcept
    {
        uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
        z          = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z          = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }

    float nextFloat01() noexcept
    {
        return static_cast<float>(nextU64() >> 40) * (1.0f / 16777216.0f);
    }

    // Standard normal N(0, 1) via Marsaglia polar method (2 independent normals per log/sqrt).
    float nextNormal() noexcept
    {
        if (has_spare)
        {
            has_spare = false;
            return spare_norm;
        }
        float u = 0.0f;
        float v = 0.0f;
        float s = 0.0f;
        do
        {
            const uint64_t r = nextU64();
            u = static_cast<float>(static_cast<uint32_t>(r >> 40)) * (2.0f / 16777216.0f) - 1.0f;
            v = static_cast<float>(static_cast<uint32_t>((r >> 16) & 0xFFFFFFu)) * (2.0f / 16777216.0f) - 1.0f;
            s = u * u + v * v;
        } while (s >= 1.0f || s <= 1e-30f);
        const float scale = std::sqrt(-2.0f * std::log(s) / s);
        spare_norm        = v * scale;
        has_spare         = true;
        return u * scale;
    }
};

inline uint64_t drawStereoFrameSeed(std::mt19937 &rng) noexcept
{
    const uint64_t lo = static_cast<uint64_t>(rng());
    const uint64_t hi = static_cast<uint64_t>(rng());
    return (hi << 32) | lo;
}

inline uint16_t positiveDepthMToMm(float z_m) noexcept
{
    const int mm = static_cast<int>(z_m * 1000.0f + 0.5f);
    return static_cast<uint16_t>(std::clamp(mm, 1, 65535));
}

}  // namespace detail

inline double stereoDepthSigmaM(const StereoDepthNoiseConfig &cfg, double depth_m)
{
    if (!std::isfinite(depth_m) || depth_m <= 0.0) return 0.0;
    const double quad = (depth_m * depth_m * cfg.subpixel_rms_px) / (cfg.focal_length_px * cfg.baseline_m);
    return std::sqrt(cfg.floor_noise_std_m * cfg.floor_noise_std_m + quad * quad);
}

inline bool applyStereoDepthNoiseToMm(const float *raw_depth_m, std::size_t count,
                                      const StereoDepthNoiseConfig &cfg, std::mt19937 *rng,
                                      std::vector<uint16_t> &out_mm, std::string &why,
                                      uint32_t max_threads = 0u)
{
    if (!cfg.validate(why)) return false;
    if (!raw_depth_m || count == 0u)
    {
        out_mm.assign(count, 0u);
        return true;
    }

    out_mm.resize(count);
    const float min_z      = static_cast<float>(cfg.min_depth_m);
    const float max_z      = static_cast<float>(cfg.max_depth_m);
    const float quad_coeff = static_cast<float>(cfg.subpixel_rms_px / (cfg.focal_length_px * cfg.baseline_m));
    const float floor_sq   = static_cast<float>(cfg.floor_noise_std_m * cfg.floor_noise_std_m);
    const bool  has_noise  = (rng != nullptr) && (quad_coeff > 0.0f || floor_sq > 0.0f);
    const uint64_t frame_seed = has_noise ? detail::drawStereoFrameSeed(*rng) : 0u;

    constexpr uint32_t kBlockPx = 1024u;
    const uint32_t     n_blocks = static_cast<uint32_t>((count + kBlockPx - 1u) / kBlockPx);
    uint16_t          *dst      = out_mm.data();

    auto processBlocks = [&](uint32_t b_begin, uint32_t b_end) {
        for (uint32_t b = b_begin; b < b_end; ++b)
        {
            const std::size_t i_begin = static_cast<std::size_t>(b) * kBlockPx;
            const std::size_t i_end   = std::min(count, i_begin + kBlockPx);
            if (!has_noise)
            {
                for (std::size_t i = i_begin; i < i_end; ++i)
                {
                    const float z = raw_depth_m[i];
                    dst[i]        = (z >= min_z && z <= max_z) ? detail::positiveDepthMToMm(z) : 0u;
                }
                continue;
            }
            detail::FastStereoRng block_rng(frame_seed ^ (static_cast<uint64_t>(b) * 0x9E3779B97F4A7C15ULL));
            for (std::size_t i = i_begin; i < i_end; ++i)
            {
                const float z = raw_depth_m[i];
                if (!(z >= min_z && z <= max_z))
                {
                    dst[i] = 0u;
                    continue;
                }
                const float quad  = z * z * quad_coeff;
                const float sigma = std::sqrt(floor_sq + quad * quad);
                const float noisy = (sigma > 0.0f) ? (z + sigma * block_rng.nextNormal()) : z;
                dst[i]            = (noisy >= min_z && noisy <= max_z) ? detail::positiveDepthMToMm(noisy) : 0u;
            }
        }
    };

    if (max_threads == 1u || count < 65536u || n_blocks < 8u)
    {
        processBlocks(0u, n_blocks);
    }
    else
    {
        sharedParallelRowPool().parallelFor(n_blocks, 4u, processBlocks);
    }
    return true;
}

// 2D image-aware stereo depth noise model: applies quadratic stereo triangulation RMS noise
// sigma_Z(Z) ~ Z^2 plus optional depth-edge flying pixels, stereo occlusion edge dropouts, and
// quadratic far-range low-SNR dropouts in a single cache-friendly pass. When all 2D artifact
// probabilities are 0.0, delegates to applyStereoDepthNoiseToMm() for bit-identical output.
inline bool applyStereoDepthNoise2DToMm(const float *raw_depth_m, uint32_t width, uint32_t height,
                                        const StereoDepthNoiseConfig &cfg, std::mt19937 *rng,
                                        std::vector<uint16_t> &out_mm, std::string &why,
                                        uint32_t max_threads = 0u)
{
    const std::size_t count         = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    const bool        do_far        = cfg.far_dropout_prob > 0.0;
    const bool        do_glare      = cfg.glare_dropout_prob > 0.0;
    const bool        do_edge_fg    = (cfg.edge_flying_pixel_prob > 0.0 || cfg.edge_dropout_prob > 0.0) &&
                                      width >= 2u && height >= 2u;
    const bool        do_edge_noise = cfg.edge_noise_std_m > 0.0 && width >= 2u && height >= 2u;
    const bool        do_edge       = do_edge_fg || do_edge_noise;
    if (!raw_depth_m || !rng || count == 0u || (!do_far && !do_glare && !do_edge))
    {
        return applyStereoDepthNoiseToMm(raw_depth_m, count, cfg, rng, out_mm, why, max_threads);
    }
    if (!cfg.validate(why)) return false;

    out_mm.resize(count);
    const float    min_z          = static_cast<float>(cfg.min_depth_m);
    const float    max_z          = static_cast<float>(cfg.max_depth_m);
    const float    quad_coeff     = static_cast<float>(cfg.subpixel_rms_px / (cfg.focal_length_px * cfg.baseline_m));
    const float    floor_sq       = static_cast<float>(cfg.floor_noise_std_m * cfg.floor_noise_std_m);
    const bool     has_noise      = (quad_coeff > 0.0f || floor_sq > 0.0f);
    const float    far_coeff      = static_cast<float>(cfg.far_dropout_prob / (cfg.max_depth_m * cfg.max_depth_m));
    const float    glare_prob     = static_cast<float>(cfg.glare_dropout_prob);
    const float    edge_jump      = static_cast<float>(cfg.edge_jump_m);
    const float    edge_drop_p    = static_cast<float>(cfg.edge_dropout_prob);
    const float    edge_drop_fly  = static_cast<float>(cfg.edge_dropout_prob + cfg.edge_flying_pixel_prob);
    const float    fly_min        = static_cast<float>(cfg.edge_flying_min_frac);
    const float    fly_span       = static_cast<float>(cfg.edge_flying_max_frac - cfg.edge_flying_min_frac);
    const float    edge_noise_std = static_cast<float>(cfg.edge_noise_std_m);
    const uint64_t frame_seed     = detail::drawStereoFrameSeed(*rng);
    uint16_t      *dst            = out_mm.data();

    auto processRows = [&](uint32_t r_begin, uint32_t r_end) {
        for (uint32_t r = r_begin; r < r_end; ++r)
        {
            detail::FastStereoRng row_rng(frame_seed ^ (static_cast<uint64_t>(r) * 0x9E3779B97F4A7C15ULL));
            const std::size_t     row_off = static_cast<std::size_t>(r) * width;
            for (uint32_t c = 0u; c < width; ++c)
            {
                const std::size_t idx   = row_off + c;
                const float       z_raw = raw_depth_m[idx];
                if (!(z_raw >= min_z && z_raw <= max_z))
                {
                    dst[idx] = 0u;
                    continue;
                }

                float noisy = z_raw;
                if (has_noise)
                {
                    const float quad  = z_raw * z_raw * quad_coeff;
                    const float sigma = std::sqrt(floor_sq + quad * quad);
                    if (sigma > 0.0f) noisy += sigma * row_rng.nextNormal();
                }
                if (!(noisy >= min_z && noisy <= max_z))
                {
                    dst[idx] = 0u;
                    continue;
                }
                uint16_t px_mm = detail::positiveDepthMToMm(noisy);

                if (do_far && row_rng.nextFloat01() < far_coeff * z_raw * z_raw)
                {
                    dst[idx] = 0u;
                    continue;
                }

                if (do_glare && row_rng.nextFloat01() < glare_prob)
                {
                    dst[idx] = 0u;
                    continue;
                }

                if (do_edge)
                {
                    float max_far_z = 0.0f;
                    bool  any_edge  = false;
                    const auto check_nb = [&](std::size_t nb_idx) {
                        const float z_nb = raw_depth_m[nb_idx];
                        if (z_nb >= min_z && z_nb <= max_z)
                        {
                            const float dz = z_nb - z_raw;
                            if (dz >= edge_jump)
                            {
                                if (z_nb > max_far_z) max_far_z = z_nb;
                                any_edge = true;
                            }
                            else if (-dz >= edge_jump)
                            {
                                any_edge = true;
                            }
                        }
                    };
                    if (c > 0u) check_nb(idx - 1u);
                    if (c + 1u < width) check_nb(idx + 1u);
                    if (r > 0u) check_nb(idx - width);
                    if (r + 1u < height) check_nb(idx + width);

                    bool replaced_or_dropped = false;
                    if (do_edge_fg && max_far_z > 0.0f)
                    {
                        const float u = row_rng.nextFloat01();
                        if (u < edge_drop_p)
                        {
                            px_mm               = 0u;
                            replaced_or_dropped = true;
                        }
                        else if (u < edge_drop_fly)
                        {
                            const float frac  = fly_min + fly_span * row_rng.nextFloat01();
                            const float z_mix = z_raw + frac * (max_far_z - z_raw);
                            if (z_mix >= min_z && z_mix <= max_z)
                            {
                                px_mm               = detail::positiveDepthMToMm(z_mix);
                                replaced_or_dropped = true;
                            }
                        }
                    }
                    if (do_edge_noise && any_edge && !replaced_or_dropped)
                    {
                        const float z_cur   = static_cast<float>(px_mm) * 0.001f;
                        const float z_noisy = z_cur + edge_noise_std * row_rng.nextNormal();
                        px_mm = (z_noisy >= min_z && z_noisy <= max_z) ? detail::positiveDepthMToMm(z_noisy) : 0u;
                    }
                }
                dst[idx] = px_mm;
            }
        }
    };

    if (max_threads == 1u || count < 65536u || height < 32u)
    {
        processRows(0u, height);
    }
    else
    {
        sharedParallelRowPool().parallelFor(height, 16u, processRows);
    }
    return true;
}

// Reproject a 16UC1 depth image (mm) from depth optical frame into color optical frame
// using P_color = P_depth + t_color_from_depth_opt_m (for D455: {-0.059, 0, 0} m) with
// nearest-surface Z-buffering.
inline bool alignDepthMmToColor(const std::vector<uint16_t> &depth_mm,
                                const StereoPinholeIntrinsics &depth_intr,
                                const StereoPinholeIntrinsics &color_intr,
                                const std::array<double, 3> &t_color_from_depth_opt_m,
                                std::vector<uint16_t> &out_aligned_mm,
                                std::string &why)
{
    if (!depth_intr.valid() || !color_intr.valid())
    {
        why = "depth and color pinhole intrinsics must be valid";
        return false;
    }
    const std::size_t expected = static_cast<std::size_t>(depth_intr.width) * depth_intr.height;
    if (depth_mm.size() != expected)
    {
        why = "depth_mm size does not match depth intrinsics width*height";
        return false;
    }
    const std::size_t out_count = static_cast<std::size_t>(color_intr.width) * color_intr.height;
    out_aligned_mm.assign(out_count, 0u);

    const double inv_fx = 1.0 / depth_intr.fx;
    const double inv_fy = 1.0 / depth_intr.fy;
    for (uint32_t r = 0; r < depth_intr.height; ++r)
    {
        const double y_norm = (static_cast<double>(r) - depth_intr.cy) * inv_fy;
        const std::size_t row_off = static_cast<std::size_t>(r) * depth_intr.width;
        for (uint32_t c = 0; c < depth_intr.width; ++c)
        {
            const uint16_t mm = depth_mm[row_off + c];
            if (mm == 0u) continue;
            const double zd = static_cast<double>(mm) * 0.001;
            const double xd = (static_cast<double>(c) - depth_intr.cx) * inv_fx * zd;
            const double yd = y_norm * zd;

            const double xc = xd + t_color_from_depth_opt_m[0];
            const double yc = yd + t_color_from_depth_opt_m[1];
            const double zc = zd + t_color_from_depth_opt_m[2];
            if (zc <= 1e-4) continue;

            const long uc = std::lround(color_intr.fx * (xc / zc) + color_intr.cx);
            const long vc = std::lround(color_intr.fy * (yc / zc) + color_intr.cy);
            if (uc < 0 || uc >= static_cast<long>(color_intr.width) ||
                vc < 0 || vc >= static_cast<long>(color_intr.height))
                continue;

            const uint16_t zc_mm = static_cast<uint16_t>(std::clamp(std::round(zc * 1000.0), 1.0, 65535.0));
            const std::size_t dst_idx =
                static_cast<std::size_t>(vc) * color_intr.width + static_cast<std::size_t>(uc);
            if (out_aligned_mm[dst_idx] == 0u || zc_mm < out_aligned_mm[dst_idx])
            {
                out_aligned_mm[dst_idx] = zc_mm;
            }
        }
    }
    return true;
}

inline uint32_t packRgb8(uint8_t r, uint8_t g, uint8_t b)
{
    return (static_cast<uint32_t>(r) << 16) | (static_cast<uint32_t>(g) << 8) | static_cast<uint32_t>(b);
}

inline float packRgbFloat(uint32_t rgb_packed)
{
    float f = 0.0f;
    std::memcpy(&f, &rgb_packed, sizeof(float));
    return f;
}

// Back-project a 16UC1 depth image (mm) into optical-frame 3D points. When color_rgb8 is provided
// (length == color_intr.width * color_intr.height * 3), each point samples RGB either directly
// (when depth_is_aligned_to_color == true) or via t_color_from_depth_opt_m projection.
inline bool buildPointCloudFromDepthMm(const std::vector<uint16_t> &depth_mm,
                                       const StereoPinholeIntrinsics &depth_intr,
                                       const uint8_t *color_rgb8,
                                       const StereoPinholeIntrinsics &color_intr,
                                       const std::array<double, 3> &t_color_from_depth_opt_m,
                                       bool depth_is_aligned_to_color,
                                       std::vector<StereoPointXYZRGB> &out_points,
                                       std::string &why)
{
    if (!depth_intr.valid())
    {
        why = "depth pinhole intrinsics must be valid";
        return false;
    }
    const std::size_t expected = static_cast<std::size_t>(depth_intr.width) * depth_intr.height;
    if (depth_mm.size() != expected)
    {
        why = "depth_mm size does not match depth intrinsics width*height";
        return false;
    }
    const bool use_color = (color_rgb8 != nullptr) && color_intr.valid();
    if (use_color && depth_is_aligned_to_color &&
        (depth_intr.width != color_intr.width || depth_intr.height != color_intr.height))
    {
        why = "aligned depth and color dimensions must match";
        return false;
    }

    out_points.clear();
    out_points.reserve(expected / 2u);
    const double inv_fx = 1.0 / depth_intr.fx;
    const double inv_fy = 1.0 / depth_intr.fy;
    for (uint32_t r = 0; r < depth_intr.height; ++r)
    {
        const double y_norm = (static_cast<double>(r) - depth_intr.cy) * inv_fy;
        const std::size_t row_off = static_cast<std::size_t>(r) * depth_intr.width;
        for (uint32_t c = 0; c < depth_intr.width; ++c)
        {
            const uint16_t mm = depth_mm[row_off + c];
            if (mm == 0u) continue;
            const double z = static_cast<double>(mm) * 0.001;
            const double x = (static_cast<double>(c) - depth_intr.cx) * inv_fx * z;
            const double y = y_norm * z;

            uint32_t rgb = packRgb8(200u, 200u, 200u);
            if (use_color)
            {
                long uc = static_cast<long>(c);
                long vc = static_cast<long>(r);
                if (!depth_is_aligned_to_color)
                {
                    const double xc = x + t_color_from_depth_opt_m[0];
                    const double yc = y + t_color_from_depth_opt_m[1];
                    const double zc = z + t_color_from_depth_opt_m[2];
                    if (zc > 1e-4)
                    {
                        uc = std::lround(color_intr.fx * (xc / zc) + color_intr.cx);
                        vc = std::lround(color_intr.fy * (yc / zc) + color_intr.cy);
                    }
                    else
                    {
                        uc = -1;
                        vc = -1;
                    }
                }
                if (uc >= 0 && uc < static_cast<long>(color_intr.width) &&
                    vc >= 0 && vc < static_cast<long>(color_intr.height))
                {
                    const std::size_t cidx =
                        (static_cast<std::size_t>(vc) * color_intr.width + static_cast<std::size_t>(uc)) * 3u;
                    rgb = packRgb8(color_rgb8[cidx], color_rgb8[cidx + 1u], color_rgb8[cidx + 2u]);
                }
            }
            out_points.push_back(StereoPointXYZRGB{
                static_cast<float>(x),
                static_cast<float>(y),
                static_cast<float>(z),
                rgb,
            });
        }
    }
    return true;
}

}  // namespace gazebo_sim
