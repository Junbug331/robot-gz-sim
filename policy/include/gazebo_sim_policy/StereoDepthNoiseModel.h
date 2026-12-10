#pragma once

// Pure C++17, ROS-free and Gazebo-free stereo depth RMS noise model, depth-to-color
// alignment reprojector, and PointCloud2 xyz/xyzrgb point builder for RealSense D455.
//
// Stereo triangulation depth RMS error law (Intel RealSense D400 Series Datasheet):
//   sigma_Z(Z) = sqrt(sigma_0^2 + (Z^2 * sigma_d / (f_x * B))^2)
// where B = 0.095 m (D455 baseline), f_x is depth focal length in pixels, sigma_d is
// subpixel disparity RMS (0.08 px nominal), and sigma_0 is floor noise before 1 mm rounding.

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
    double min_depth_m       = 0.35;
    double max_depth_m       = 6.0;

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

inline double stereoDepthSigmaM(const StereoDepthNoiseConfig &cfg, double depth_m)
{
    if (!std::isfinite(depth_m) || depth_m <= 0.0) return 0.0;
    const double quad = (depth_m * depth_m * cfg.subpixel_rms_px) / (cfg.focal_length_px * cfg.baseline_m);
    return std::hypot(cfg.floor_noise_std_m, quad);
}

inline bool applyStereoDepthNoiseToMm(const float *raw_depth_m, std::size_t count,
                                      const StereoDepthNoiseConfig &cfg, std::mt19937 *rng,
                                      std::vector<uint16_t> &out_mm, std::string &why)
{
    if (!cfg.validate(why)) return false;
    out_mm.assign(count, 0u);
    if (!raw_depth_m || count == 0u) return true;

    std::normal_distribution<double> normal(0.0, 1.0);
    for (std::size_t i = 0; i < count; ++i)
    {
        const double z = static_cast<double>(raw_depth_m[i]);
        if (!std::isfinite(z) || z < cfg.min_depth_m || z > cfg.max_depth_m) continue;
        double noisy = z;
        if (rng)
        {
            const double sigma = stereoDepthSigmaM(cfg, z);
            if (sigma > 0.0) noisy += sigma * normal(*rng);
        }
        if (!std::isfinite(noisy) || noisy < cfg.min_depth_m || noisy > cfg.max_depth_m) continue;
        const double mm = std::round(noisy * 1000.0);
        out_mm[i]       = static_cast<uint16_t>(std::clamp(mm, 1.0, 65535.0));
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
