#pragma once

// Pure C++17, ROS-free and Gazebo-free Kannala-Brandt fisheye camera remapper.
//
// Transforms an oversampled equidistant raw image (e.g. from a GPU cubemap wide-angle
// renderer) into an exact calibrated Kannala-Brandt fisheye image with:
//   - arbitrary anisotropic focal lengths (fx, fy) and off-center principal point (cx, cy),
//   - full 4-term OpenCV Kannala-Brandt radial polynomial (k1, k2, k3, k4),
//   - automatic resolution scaling from calibration resolution to runtime output resolution,
//   - configurable circular aperture mask, vignette feathering, recessed lens-barrel rim,
//     natural peripheral illumination falloff, and deterministic Gaussian sensor noise.

#include "gazebo_sim_policy/CameraLensDistortion.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <vector>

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

    // Circular aperture & optical shading (pixel radii are expressed in calib_width x calib_height coordinates).
    // Set image_circle_radius_px <= 0.0 to disable circular aperture masking.
    double                image_circle_radius_px    = 0.0;
    double                vignette_feather_px       = 24.0;
    double                barrel_rim_outer_px       = 0.0;
    double                barrel_rim_feather_px     = 20.0;
    double                barrel_rim_gain           = 0.0;
    double                natural_vignette_strength = 0.0;

    // Optional 850 nm IR-bandpass + LED ring response: suppresses non-emissive visible background
    // below ir_highlight_knee to monochrome low luminance while preserving bright retro-reflective blobs
    // and their concentric IR bloom halo via a concave highlight shoulder (ir_highlight_gamma <= 1.0).
    // When ir_chromatic_key_enabled is true, ONLY magenta-keyed 850 nm IR emissive markers
    // (R, B >> G) trigger the highlight shoulder so sunlit white/grey visible walls never bloom.
    bool                  ir_bandpass_enabled          = false;
    double                ir_background_gain           = 0.06;
    double                ir_highlight_knee            = 175.0;
    double                ir_highlight_gamma           = 0.75;
    bool                  ir_chromatic_key_enabled     = false;
    double                ir_coaxial_led_falloff_power = 0.0;

    // Normalized [0, 1] per-channel Gaussian pixel noise stddev (0.0 disables noise).
    double                noise_stddev              = 0.0;
    uint32_t              noise_seed                = 0u;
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
    if (!std::isfinite(cfg.cx) || !std::isfinite(cfg.cy))
    {
        why = "cx and cy must be finite";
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
    if (cfg.src_projection == SourceProjection::Rectilinear)
    {
        if (!std::isfinite(cfg.src_hfov_rad) || cfg.src_hfov_rad <= 0.05 ||
            cfg.src_hfov_rad >= 3.05)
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
    return true;
}

class FisheyeCameraRemap
{
public:
    FisheyeCameraRemap() = default;

    bool configure(const FisheyeRemapConfig &cfg, std::string &why)
    {
        if (!validateFisheyeRemapConfig(cfg, why))
        {
            configured_ = false;
            return false;
        }

        const double sx = static_cast<double>(cfg.output_width) / static_cast<double>(cfg.calib_width);
        const double sy = static_cast<double>(cfg.output_height) / static_cast<double>(cfg.calib_height);

        ScaledCameraIntrinsics scaled{};
        scaled.lens_kind     = cfg.lens_kind;
        scaled.width         = cfg.output_width;
        scaled.height        = cfg.output_height;
        scaled.fx            = cfg.fx * sx;
        scaled.fy            = cfg.fy * sy;
        scaled.cx            = (cfg.cx + 0.5) * sx - 0.5;
        scaled.cy            = (cfg.cy + 0.5) * sy - 0.5;
        scaled.fisheye_k     = cfg.fisheye_k;
        scaled.standard_dist = cfg.standard_dist;

        CameraLensConfig lens_cfg{};
        lens_cfg.kind          = cfg.lens_kind;
        lens_cfg.width         = scaled.width;
        lens_cfg.height        = scaled.height;
        lens_cfg.fx            = scaled.fx;
        lens_cfg.fy            = scaled.fy;
        lens_cfg.cx            = scaled.cx;
        lens_cfg.cy            = scaled.cy;
        lens_cfg.fisheye_k     = scaled.fisheye_k;
        lens_cfg.standard_dist = scaled.standard_dist;

        CameraLensModel lens;
        if (!lens.configure(lens_cfg, why))
        {
            configured_ = false;
            return false;
        }

        cfg_        = cfg;
        scaled_     = scaled;
        lens_       = lens;
        configured_ = true;

        buildLut(cfg_.src_width, cfg_.src_height);
        buildNoiseTable();
        buildIrLut();
        return true;
    }

    bool configured() const { return configured_; }
    const FisheyeRemapConfig &config() const { return cfg_; }
    const ScaledCameraIntrinsics &scaledIntrinsics() const { return scaled_; }
    const CameraLensModel &lensModel() const { return lens_; }
    std::size_t activePixelCount() const { return active_pixels_; }

    // Rebuild the LUT in-place if the runtime source frame size differs from the configured size.
    bool ensureSourceSize(uint32_t src_w, uint32_t src_h)
    {
        if (!configured_ || src_w < 2u || src_h < 2u) return false;
        if (src_w == lut_src_w_ && src_h == lut_src_h_) return true;
        cfg_.src_width  = src_w;
        cfg_.src_height = src_h;
        buildLut(src_w, src_h);
        return true;
    }

    // Remap an RGB8 (3 bytes/pixel) equidistant source buffer into an RGB8 Kannala-Brandt output buffer.
    bool remapRgb8(const uint8_t *src_rgb, uint32_t src_w, uint32_t src_h, uint8_t *dst_rgb)
    {
        if (!configured_ || !src_rgb || !dst_rgb) return false;
        if (!ensureSourceSize(src_w, src_h)) return false;

        const uint32_t    out_w   = cfg_.output_width;
        const uint32_t    out_h   = cfg_.output_height;
        const std::size_t out_str = static_cast<std::size_t>(out_w) * 3u;
        const std::size_t src_str = static_cast<std::size_t>(src_w) * 3u;

        const bool         add_noise = !noise_table_.empty();
        uint32_t           noise_idx = nextNoiseOffset();
        constexpr uint32_t kMask     = kNoiseTableSize - 1u;

        for (uint32_t y = 0u; y < out_h; ++y)
        {
            uint8_t       *dst_row = dst_rgb + static_cast<std::size_t>(y) * out_str;
            const RowSpan  span    = row_spans_[y];
            if (span.x_begin >= span.x_end)
            {
                std::memset(dst_row, 0, out_str);
                continue;
            }
            if (span.x_begin > 0u)
            {
                std::memset(dst_row, 0, static_cast<std::size_t>(span.x_begin) * 3u);
            }
            if (span.x_end < out_w)
            {
                std::memset(dst_row + static_cast<std::size_t>(span.x_end) * 3u, 0,
                            static_cast<std::size_t>(out_w - span.x_end) * 3u);
            }

            const LutEntry *lut_row = &lut_[span.lut_offset];

            for (uint32_t x = span.x_begin, i = 0u; x < span.x_end; ++x, ++i)
            {
                const LutEntry &e      = lut_row[i];
                uint8_t        *dst_px = dst_row + static_cast<std::size_t>(x) * 3u;
                if (e.gain == 0u)
                {
                    dst_px[0] = 0u;
                    dst_px[1] = 0u;
                    dst_px[2] = 0u;
                    continue;
                }

                const uint8_t *p00 = src_rgb + e.src_byte_offset;
                const uint8_t *p01 = p00 + 3u;
                const uint8_t *p10 = p00 + src_str;
                const uint8_t *p11 = p10 + 3u;

                const uint32_t wx1 = e.wx;
                const uint32_t wy1 = e.wy;
                const uint32_t wx0 = 256u - wx1;
                const uint32_t wy0 = 256u - wy1;
                const uint32_t w00 = wx0 * wy0;
                const uint32_t w01 = wx1 * wy0;
                const uint32_t w10 = wx0 * wy1;
                const uint32_t w11 = wx1 * wy1;
                const uint32_t g   = e.gain;

                const uint32_t i0 = w00 * p00[0] + w01 * p01[0] + w10 * p10[0] + w11 * p11[0];
                const uint32_t i1 = w00 * p00[1] + w01 * p01[1] + w10 * p10[1] + w11 * p11[1];
                const uint32_t i2 = w00 * p00[2] + w01 * p01[2] + w10 * p10[2] + w11 * p11[2];

                uint32_t c0, c1, c2;
                if (g == 256u)
                {
                    c0 = (i0 + 32768u) >> 16;
                    c1 = (i1 + 32768u) >> 16;
                    c2 = (i2 + 32768u) >> 16;
                }
                else
                {
                    c0 = (((i0 + 128u) >> 8) * g + 32768u) >> 16;
                    c1 = (((i1 + 128u) >> 8) * g + 32768u) >> 16;
                    c2 = (((i2 + 128u) >> 8) * g + 32768u) >> 16;
                }

                if (cfg_.ir_bandpass_enabled)
                {
                    // Monochrome 850 nm IR response:
                    //   - ir_chromatic_key_enabled == true: only magenta-keyed emissive IR tags (min(R, B) - G)
                    //     drive the highlight curve (attenuated by coaxial LED-ring cos(theta)^p gain), so sunlit
                    //     white/grey walls (R ~= G ~= B) stay strictly at ir_bg_lut_[lum] and never bloom.
                    //   - ir_chromatic_key_enabled == false: backward-compatible mode using max(lum, ir_key_sig)
                    //     so both legacy white-emissive and chromatic-keyed ceiling blobs are detected cleanly.
                    const uint32_t lum        = std::min<uint32_t>(255u, (77u * c0 + 150u * c1 + 29u * c2 + 128u) >> 8);
                    const uint32_t min_rb     = std::min(c0, c2);
                    const uint32_t raw_chroma = (min_rb > c1) ? (min_rb - c1) : 0u;
                    const uint32_t ir_key_sig =
                        std::min<uint32_t>(255u, (raw_chroma * static_cast<uint32_t>(e.ir_led_gain) + 128u) >> 8);
                    int32_t val = 0;
                    if (cfg_.ir_chromatic_key_enabled)
                    {
                        const uint8_t bg_out  = ir_bg_lut_[lum];
                        const uint8_t tag_out = (ir_key_sig > 0u) ? ir_lut_[ir_key_sig] : 0u;
                        val                   = static_cast<int32_t>(std::max(bg_out, tag_out));
                    }
                    else
                    {
                        const uint32_t eff_sig = std::max(lum, ir_key_sig);
                        val                    = static_cast<int32_t>(ir_lut_[eff_sig]);
                    }
                    if (add_noise)
                    {
                        val += static_cast<int32_t>(noise_table_[noise_idx & kMask]);
                        noise_idx += 7u;
                    }
                    const uint8_t out_v = static_cast<uint8_t>(std::clamp(val, 0, 255));
                    dst_px[0] = out_v;
                    dst_px[1] = out_v;
                    dst_px[2] = out_v;
                }
                else if (add_noise)
                {
                    int32_t v0 = static_cast<int32_t>(c0) + static_cast<int32_t>(noise_table_[noise_idx & kMask]);
                    noise_idx += 7u;
                    int32_t v1 = static_cast<int32_t>(c1) + static_cast<int32_t>(noise_table_[noise_idx & kMask]);
                    noise_idx += 7u;
                    int32_t v2 = static_cast<int32_t>(c2) + static_cast<int32_t>(noise_table_[noise_idx & kMask]);
                    noise_idx += 7u;
                    dst_px[0] = static_cast<uint8_t>(std::clamp(v0, 0, 255));
                    dst_px[1] = static_cast<uint8_t>(std::clamp(v1, 0, 255));
                    dst_px[2] = static_cast<uint8_t>(std::clamp(v2, 0, 255));
                }
                else
                {
                    dst_px[0] = static_cast<uint8_t>(std::min<uint32_t>(c0, 255u));
                    dst_px[1] = static_cast<uint8_t>(std::min<uint32_t>(c1, 255u));
                    dst_px[2] = static_cast<uint8_t>(std::min<uint32_t>(c2, 255u));
                }
            }
        }
        return true;
    }

private:
    static constexpr uint32_t kNoiseTableSize = 65536u;

    struct LutEntry
    {
        uint32_t src_byte_offset = 0u;
        uint16_t wx              = 0u;    // [0, 256]
        uint16_t wy              = 0u;    // [0, 256]
        uint16_t gain            = 0u;    // [0, 256]
        uint16_t ir_led_gain     = 256u;  // [0, 256] coaxial 850 nm LED-ring angular falloff cos(theta)^p
    };

    struct RowSpan
    {
        uint32_t x_begin    = 0u;
        uint32_t x_end      = 0u;
        uint32_t lut_offset = 0u;
    };

    static double smoothstep(double edge0, double edge1, double x)
    {
        if (edge1 <= edge0) return (x < edge0) ? 0.0 : 1.0;
        const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }

    uint32_t nextNoiseOffset()
    {
        // Fast xorshift32 per-frame offset so consecutive frames get independent noise realizations.
        uint32_t s = noise_state_;
        if (s == 0u) s = 0x9E3779B9u;
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        noise_state_ = s;
        return s & (kNoiseTableSize - 1u);
    }

    void buildIrLut()
    {
        const double knee = cfg_.ir_highlight_knee;
        const double bg_at_knee = knee * cfg_.ir_background_gain;
        const double span = std::max(1.0, 255.0 - knee);
        for (uint32_t i = 0u; i < 256u; ++i)
        {
            const double x = static_cast<double>(i);
            double out = 0.0;
            if (x <= knee)
            {
                out = x * cfg_.ir_background_gain;
            }
            else
            {
                const double t = (x - knee) / span;
                const double curved = std::pow(std::clamp(t, 0.0, 1.0), cfg_.ir_highlight_gamma);
                out = bg_at_knee + (255.0 - bg_at_knee) * curved;
            }
            ir_lut_[i]    = static_cast<uint8_t>(std::clamp(std::lround(out), 0L, 255L));
            ir_bg_lut_[i] = static_cast<uint8_t>(std::clamp(std::lround(x * cfg_.ir_background_gain), 0L, 255L));
        }
    }

    void buildNoiseTable()
    {
        noise_table_.clear();
        if (cfg_.noise_stddev <= 0.0) return;

        bool from_entropy = false;
        const uint32_t seed = resolveSeed32(cfg_.noise_seed, &from_entropy);
        noise_state_ = seed;

        std::mt19937 rng(seed);
        std::normal_distribution<double> dist(0.0, cfg_.noise_stddev * 255.0);
        noise_table_.resize(kNoiseTableSize);
        for (uint32_t i = 0u; i < kNoiseTableSize; ++i)
        {
            const long v = std::lround(dist(rng));
            noise_table_[i] = static_cast<int16_t>(std::clamp(v, -255L, 255L));
        }
    }

    void buildLut(uint32_t src_w, uint32_t src_h)
    {
        lut_src_w_     = src_w;
        lut_src_h_     = src_h;
        active_pixels_ = 0u;

        const uint32_t out_w = cfg_.output_width;
        const uint32_t out_h = cfg_.output_height;
        const double   sx    = static_cast<double>(out_w) / static_cast<double>(cfg_.calib_width);
        const double   sy    = static_cast<double>(out_h) / static_cast<double>(cfg_.calib_height);

        const double src_cx    = 0.5 * static_cast<double>(src_w) - 0.5;
        const double src_cy    = 0.5 * static_cast<double>(src_h) - 0.5;
        const double src_f_px  = 0.5 * static_cast<double>(src_w) * cfg_.src_f;
        const bool   is_rect   = (cfg_.src_projection == SourceProjection::Rectilinear);
        const double rect_f_px = is_rect ? ((0.5 * static_cast<double>(src_w)) / std::tan(0.5 * cfg_.src_hfov_rad)) : 0.0;
        const double max_u     = static_cast<double>(src_w - 1u) - 1e-4;
        const double max_v     = static_cast<double>(src_h - 1u) - 1e-4;

        const bool   use_circle = (cfg_.image_circle_radius_px > 0.0);
        const double half_f     = 0.5 * cfg_.vignette_feather_px;
        const double r_inner    = std::max(0.0, cfg_.image_circle_radius_px - half_f);
        const double r_outer    = cfg_.image_circle_radius_px + half_f;
        const bool   use_barrel = use_circle && (cfg_.barrel_rim_gain > 0.0) && (cfg_.barrel_rim_outer_px > r_outer);

        // Compute the optical edge angle at image_circle_radius_px so the recessed lens-barrel rim
        // reflects ambient edge light softly without exceeding src_cutoff_rad.
        double barrel_edge_theta = cfg_.src_cutoff_rad * 0.96;
        if (use_barrel)
        {
            double rx_e = 0.0, ry_e = 0.0, rz_e = 1.0;
            if (lens_.pixelToOpticalRay(scaled_.cx + cfg_.image_circle_radius_px * sx, scaled_.cy, rx_e, ry_e, rz_e))
            {
                barrel_edge_theta = std::min(barrel_edge_theta, std::acos(std::clamp(rz_e, -1.0, 1.0)));
            }
        }

        row_spans_.assign(out_h, RowSpan{});
        lut_.clear();
        lut_.reserve(static_cast<std::size_t>(out_w) * static_cast<std::size_t>(out_h) / 2u);

        std::vector<LutEntry> row_buf(out_w);

        for (uint32_t y = 0u; y < out_h; ++y)
        {
            const double v_out   = static_cast<double>(y);
            const double dy_cal  = (v_out - scaled_.cy) / sy;
            uint32_t     x_first = out_w;
            uint32_t     x_last  = 0u;

            for (uint32_t x = 0u; x < out_w; ++x)
            {
                row_buf[x] = LutEntry{};
                const double u_out  = static_cast<double>(x);
                const double dx_cal = (u_out - scaled_.cx) / sx;
                const double r_cal  = std::hypot(dx_cal, dy_cal);

                double ap_gain = 1.0;
                bool   in_barrel_only = false;
                if (use_circle)
                {
                    if (use_barrel)
                    {
                        if (r_cal >= cfg_.barrel_rim_outer_px) continue;
                        const double t_ap   = 1.0 - smoothstep(r_inner, r_outer, r_cal);
                        const double b_fade = 1.0 - smoothstep(
                            std::max(r_outer, cfg_.barrel_rim_outer_px - cfg_.barrel_rim_feather_px),
                            cfg_.barrel_rim_outer_px, r_cal);
                        ap_gain = t_ap + (1.0 - t_ap) * cfg_.barrel_rim_gain * b_fade;
                        in_barrel_only = (t_ap < 1e-4);
                    }
                    else
                    {
                        if (r_cal >= r_outer) continue;
                        ap_gain = 1.0 - smoothstep(r_inner, r_outer, r_cal);
                    }
                    if (ap_gain <= 1e-4) continue;
                }

                double rx = 0.0, ry = 0.0, rz = 1.0;
                double theta = 0.0;
                double dir_x = 0.0;
                double dir_y = 0.0;

                if (lens_.pixelToOpticalRay(u_out, v_out, rx, ry, rz))
                {
                    theta = std::acos(std::clamp(rz, -1.0, 1.0));
                    const double sin_t = std::hypot(rx, ry);
                    if (sin_t > 1e-12)
                    {
                        dir_x = rx / sin_t;
                        dir_y = ry / sin_t;
                    }
                    if (in_barrel_only && theta > barrel_edge_theta)
                    {
                        theta = barrel_edge_theta;
                    }
                }
                else if (use_barrel && r_cal > 1e-6)
                {
                    // Outer lens-barrel rim beyond the valid optical polynomial still reflects faint edge ambient light.
                    theta = barrel_edge_theta;
                    dir_x = dx_cal / r_cal;
                    dir_y = dy_cal / r_cal;
                    rz    = std::cos(theta);
                }
                else
                {
                    continue;
                }

                double u_src = 0.0;
                double v_src = 0.0;
                if (is_rect)
                {
                    if (rz <= 1e-6) continue;
                    u_src = src_cx + rect_f_px * (rx / rz);
                    v_src = src_cy + rect_f_px * (ry / rz);
                }
                else
                {
                    if (theta >= cfg_.src_cutoff_rad) continue;
                    const double r_src_px = src_f_px * theta;
                    u_src                 = src_cx + r_src_px * dir_x;
                    v_src                 = src_cy + r_src_px * dir_y;
                }
                if (u_src < 0.0 || v_src < 0.0 || u_src >= max_u || v_src >= max_v) continue;

                const uint32_t x0 = static_cast<uint32_t>(std::floor(u_src));
                const uint32_t y0 = static_cast<uint32_t>(std::floor(v_src));
                const double   fx_frac = u_src - static_cast<double>(x0);
                const double   fy_frac = v_src - static_cast<double>(y0);

                const double cos_t    = std::clamp(rz, 0.0, 1.0);
                const double nat_gain = std::clamp(1.0 - cfg_.natural_vignette_strength * (1.0 - cos_t * cos_t), 0.1, 1.0);
                const double total_g  = std::clamp(ap_gain * nat_gain, 0.0, 1.0);
                const uint16_t g_q8   = static_cast<uint16_t>(std::lround(total_g * 256.0));
                if (g_q8 == 0u) continue;

                const double   led_gain =
                    (cfg_.ir_coaxial_led_falloff_power > 0.0)
                        ? std::clamp(std::pow(cos_t, cfg_.ir_coaxial_led_falloff_power), 0.0, 1.0)
                        : 1.0;

                LutEntry e{};
                e.src_byte_offset = (y0 * src_w + x0) * 3u;
                e.wx              = static_cast<uint16_t>(std::clamp(std::lround(fx_frac * 256.0), 0L, 256L));
                e.wy              = static_cast<uint16_t>(std::clamp(std::lround(fy_frac * 256.0), 0L, 256L));
                e.gain            = g_q8;
                e.ir_led_gain     = static_cast<uint16_t>(std::clamp(std::lround(led_gain * 256.0), 0L, 256L));

                row_buf[x] = e;
                if (x < x_first) x_first = x;
                x_last = x + 1u;
                ++active_pixels_;
            }

            if (x_first < x_last)
            {
                const uint32_t offset = static_cast<uint32_t>(lut_.size());
                row_spans_[y] = RowSpan{x_first, x_last, offset};
                lut_.insert(lut_.end(), row_buf.begin() + static_cast<std::ptrdiff_t>(x_first),
                            row_buf.begin() + static_cast<std::ptrdiff_t>(x_last));
            }
        }
    }

    FisheyeRemapConfig     cfg_{};
    ScaledCameraIntrinsics scaled_{};
    CameraLensModel        lens_{};
    uint32_t               lut_src_w_     = 0u;
    uint32_t               lut_src_h_     = 0u;
    std::size_t            active_pixels_ = 0u;
    std::vector<RowSpan>   row_spans_;
    std::vector<LutEntry>  lut_;
    std::vector<int16_t>   noise_table_;
    std::array<uint8_t, 256> ir_lut_{};
    std::array<uint8_t, 256> ir_bg_lut_{};
    uint32_t               noise_state_   = 0x9E3779B9u;
    bool                   configured_    = false;
};

}  // namespace gazebo_sim
