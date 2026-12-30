#pragma once

// Pure C++17, ROS-free and Gazebo-free Kannala-Brandt fisheye & Brown-Conrady camera remapper.
//
// Optimized for high-resolution (1920x1080 @ 30 Hz) GPU camera frames:
//   - Compact 8-byte LutEntry (33% smaller LUT cache footprint than unpacked 12-byte entries,
//     preserving exact Q8 [0, 256] weights for wx, wy, and optical gain).
//   - Separate compact ir_led_gains_ array allocated only when IR coaxial LED falloff is enabled.
//   - Branch-hoisted inner pixel loops specialized by (IrMode, HasNoise, HasLedGain), eliminating
//     per-pixel mode checks across ~2M pixels/frame with zero per-frame heap allocations.

#include "gazebo_sim_policy/FisheyeCameraRemapConfig.h"
#include "gazebo_sim_policy/ParallelRowPool.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"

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
        buildBloomState();
        buildMotionBlurState();
        return true;
    }

    bool configured() const { return configured_; }
    const FisheyeRemapConfig &config() const { return cfg_; }
    const ScaledCameraIntrinsics &scaledIntrinsics() const { return scaled_; }
    const CameraLensModel &lensModel() const { return lens_; }
    std::size_t activePixelCount() const { return active_pixels_; }
    void        setMaxThreads(uint32_t max_threads) noexcept { max_threads_ = max_threads; }
    uint32_t    maxThreads() const noexcept { return max_threads_; }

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

    // Compute horizontal motion-blur span [px] for a given body yaw rate (0 when disabled or still).
    double computeMotionBlurSpanPx(double yaw_rate_radps) const noexcept
    {
        if (!configured_ || cfg_.motion_blur_shutter_s <= 0.0 || !std::isfinite(yaw_rate_radps)) return 0.0;
        const double abs_w = std::abs(yaw_rate_radps);
        if (abs_w <= 1e-4) return 0.0;
        return std::clamp(abs_w * cfg_.motion_blur_shutter_s * scaled_.fx, 0.0, cfg_.motion_blur_max_px);
    }

    // Apply O(W*H) zero-allocation deterministic 1D horizontal box blur in-place to active pixels.
    void applyHorizontalMotionBlur(uint8_t *dst_rgb, double yaw_rate_radps)
    {
        if (!configured_ || !dst_rgb) return;
        const double blur_px = computeMotionBlurSpanPx(yaw_rate_radps);
        if (blur_px <= 1e-4) return;

        const double half_span = 0.5 * blur_px;
        int          rad       = static_cast<int>(std::floor(half_span));
        uint32_t     frac_q8   = static_cast<uint32_t>(
            std::clamp(std::lround((half_span - static_cast<double>(rad)) * 256.0), 0L, 256L));
        if (frac_q8 == 256u)
        {
            ++rad;
            frac_q8 = 0u;
        }
        if (rad == 0 && frac_q8 == 0u) return;

        const uint32_t    total_w_q8 = static_cast<uint32_t>(2 * rad + 1) * 256u + 2u * frac_q8;
        const uint32_t    half_w_q8  = total_w_q8 >> 1;
        const uint32_t    out_w      = cfg_.output_width;
        const uint32_t    out_h      = cfg_.output_height;
        const std::size_t out_str    = static_cast<std::size_t>(out_w) * 3u;
        const bool        use_heap   = (out_w > kMotionBlurStackMaxW);
        const bool        use_par    = (max_threads_ != 1u && out_h >= 64u && active_pixels_ >= 16384u);

        auto blurRows = [&](uint32_t y_begin, uint32_t y_end) {
            std::array<uint8_t, kMotionBlurStackMaxW * 3u> stack_row;
            for (uint32_t y = y_begin; y < y_end; ++y)
            {
                const RowSpan span = row_spans_[y];
                if (span.x_begin >= span.x_end) continue;
                const uint32_t count = span.x_end - span.x_begin;
                if (count <= 1u) continue;

                uint8_t *dst_span = dst_rgb + static_cast<std::size_t>(y) * out_str +
                                    static_cast<std::size_t>(span.x_begin) * 3u;
                uint8_t *row_src = use_heap
                                       ? (blur_scratch_.data() + static_cast<std::size_t>(y) * out_str +
                                          static_cast<std::size_t>(span.x_begin) * 3u)
                                       : stack_row.data();
                std::memcpy(row_src, dst_span, static_cast<std::size_t>(count) * 3u);

                const LutEntry *lut_row = &lut_[span.lut_offset];
                const int       n_i     = static_cast<int>(count);
                uint32_t        sum0    = 0u;
                uint32_t        sum1    = 0u;
                uint32_t        sum2    = 0u;
                for (int k = -rad; k <= rad; ++k)
                {
                    const int      idx = std::clamp(k, 0, n_i - 1);
                    const uint8_t *p   = row_src + static_cast<std::size_t>(idx) * 3u;
                    sum0 += p[0];
                    sum1 += p[1];
                    sum2 += p[2];
                }

                uint8_t *dst_px = dst_span;
                for (int i = 0; i < n_i; ++i, dst_px += 3u)
                {
                    if (lut_row[i].gain() != 0u)
                    {
                        uint32_t acc0 = sum0 << 8;
                        uint32_t acc1 = sum1 << 8;
                        uint32_t acc2 = sum2 << 8;
                        if (frac_q8 > 0u)
                        {
                            const int      lo  = std::max(0, i - rad - 1);
                            const int      hi  = std::min(n_i - 1, i + rad + 1);
                            const uint8_t *plo = row_src + static_cast<std::size_t>(lo) * 3u;
                            const uint8_t *phi = row_src + static_cast<std::size_t>(hi) * 3u;
                            acc0 += frac_q8 * (static_cast<uint32_t>(plo[0]) + static_cast<uint32_t>(phi[0]));
                            acc1 += frac_q8 * (static_cast<uint32_t>(plo[1]) + static_cast<uint32_t>(phi[1]));
                            acc2 += frac_q8 * (static_cast<uint32_t>(plo[2]) + static_cast<uint32_t>(phi[2]));
                        }
                        dst_px[0] = static_cast<uint8_t>((acc0 + half_w_q8) / total_w_q8);
                        dst_px[1] = static_cast<uint8_t>((acc1 + half_w_q8) / total_w_q8);
                        dst_px[2] = static_cast<uint8_t>((acc2 + half_w_q8) / total_w_q8);
                    }

                    if (i + 1 < n_i)
                    {
                        const int      rem_idx = std::clamp(i - rad, 0, n_i - 1);
                        const int      add_idx = std::clamp(i + rad + 1, 0, n_i - 1);
                        const uint8_t *prem    = row_src + static_cast<std::size_t>(rem_idx) * 3u;
                        const uint8_t *padd    = row_src + static_cast<std::size_t>(add_idx) * 3u;
                        sum0                   = sum0 - prem[0] + padd[0];
                        sum1                   = sum1 - prem[1] + padd[1];
                        sum2                   = sum2 - prem[2] + padd[2];
                    }
                }
            }
        };

        if (use_par)
            sharedParallelRowPool().parallelFor(out_h, 16u, blurRows);
        else
            blurRows(0u, out_h);
    }

    // Remap an RGB8 (3 bytes/pixel) raw GPU buffer into a calibrated RGB8 output buffer.
    bool remapRgb8(const uint8_t *src_rgb, uint32_t src_w, uint32_t src_h, uint8_t *dst_rgb,
                   double yaw_rate_radps = 0.0)
    {
        if (!configured_ || !src_rgb || !dst_rgb) return false;
        if (!ensureSourceSize(src_w, src_h)) return false;

        const bool add_noise = !noise_table_.empty();
        if (!cfg_.ir_bandpass_enabled)
        {
            if (add_noise)
                dispatchRemap<IrMode::None, true, false>(src_rgb, src_w, dst_rgb);
            else
                dispatchRemap<IrMode::None, false, false>(src_rgb, src_w, dst_rgb);
        }
        else if (cfg_.ir_chromatic_key_enabled)
        {
            const bool has_led = !ir_led_gains_.empty();
            if (add_noise && has_led)
                dispatchRemap<IrMode::ChromaticKey, true, true>(src_rgb, src_w, dst_rgb);
            else if (add_noise)
                dispatchRemap<IrMode::ChromaticKey, true, false>(src_rgb, src_w, dst_rgb);
            else if (has_led)
                dispatchRemap<IrMode::ChromaticKey, false, true>(src_rgb, src_w, dst_rgb);
            else
                dispatchRemap<IrMode::ChromaticKey, false, false>(src_rgb, src_w, dst_rgb);
        }
        else
        {
            const bool has_led = !ir_led_gains_.empty();
            if (add_noise && has_led)
                dispatchRemap<IrMode::LegacyLuma, true, true>(src_rgb, src_w, dst_rgb);
            else if (add_noise)
                dispatchRemap<IrMode::LegacyLuma, true, false>(src_rgb, src_w, dst_rgb);
            else if (has_led)
                dispatchRemap<IrMode::LegacyLuma, false, true>(src_rgb, src_w, dst_rgb);
            else
                dispatchRemap<IrMode::LegacyLuma, false, false>(src_rgb, src_w, dst_rgb);
        }
        if (cfg_.motion_blur_shutter_s > 0.0 && std::isfinite(yaw_rate_radps) && std::abs(yaw_rate_radps) > 1e-4)
        {
            applyHorizontalMotionBlur(dst_rgb, yaw_rate_radps);
        }
        if (!bloom_a_.empty())
        {
            applyIrGlareBloom(dst_rgb);
        }
        return true;
    }

private:
    static constexpr uint32_t kNoiseTableSize = 65536u;

    enum class IrMode
    {
        None,
        LegacyLuma,
        ChromaticKey,
    };

    // Compact 8-byte LUT entry: packed holds Q8 [0, 256] weights in 9-bit fields:
    // bits [0..8] = wx, [9..17] = wy, [18..26] = gain.
    struct LutEntry
    {
        uint32_t src_byte_offset = 0u;
        uint32_t packed          = 0u;

        static uint32_t pack(uint32_t wx, uint32_t wy, uint32_t gain) noexcept
        {
            return (wx & 0x1FFu) | ((wy & 0x1FFu) << 9u) | ((gain & 0x1FFu) << 18u);
        }
        uint32_t wx() const noexcept { return packed & 0x1FFu; }
        uint32_t wy() const noexcept { return (packed >> 9u) & 0x1FFu; }
        uint32_t gain() const noexcept { return (packed >> 18u) & 0x1FFu; }
    };
    static_assert(sizeof(LutEntry) == 8u, "LutEntry must stay compact at 8 bytes");

    struct RowSpan
    {
        uint32_t x_begin       = 0u;
        uint32_t x_end         = 0u;
        uint32_t lut_offset    = 0u;
        uint32_t active_prefix = 0u;
    };

    template <IrMode kIrMode, bool kAddNoise, bool kHasLedGain>
    void dispatchRemap(const uint8_t *src_rgb, uint32_t src_w, uint8_t *dst_rgb)
    {
        const uint32_t     out_w            = cfg_.output_width;
        const uint32_t     out_h            = cfg_.output_height;
        const std::size_t  out_str          = static_cast<std::size_t>(out_w) * 3u;
        const std::size_t  src_str          = static_cast<std::size_t>(src_w) * 3u;
        const uint32_t     frame_noise_base = kAddNoise ? nextNoiseOffset() : 0u;
        constexpr uint32_t kMask            = kNoiseTableSize - 1u;
        constexpr uint32_t kNoiseStep       = (kIrMode != IrMode::None) ? 7u : 21u;
        const int16_t     *noise_tbl        = kAddNoise ? noise_table_.data() : nullptr;
        const uint16_t    *led_tbl          = kHasLedGain ? ir_led_gains_.data() : nullptr;

        auto processRows = [&](uint32_t y_begin, uint32_t y_end) {
            for (uint32_t y = y_begin; y < y_end; ++y)
            {
                uint8_t      *dst_row = dst_rgb + static_cast<std::size_t>(y) * out_str;
                const RowSpan span    = row_spans_[y];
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

                uint32_t        noise_idx = kAddNoise ? (frame_noise_base + span.active_prefix * kNoiseStep) : 0u;
                const LutEntry *lut_row   = &lut_[span.lut_offset];
                const uint16_t *led_row   = kHasLedGain ? (led_tbl + span.lut_offset) : nullptr;
                uint8_t        *dst_px    = dst_row + static_cast<std::size_t>(span.x_begin) * 3u;
                const uint32_t  count     = span.x_end - span.x_begin;

                for (uint32_t i = 0u; i < count; ++i, dst_px += 3u)
                {
                    const LutEntry e = lut_row[i];
                    const uint32_t g = e.gain();
                    if (g == 0u)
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

                    const uint32_t wx1 = e.wx();
                    const uint32_t wy1 = e.wy();
                    const uint32_t wx0 = 256u - wx1;
                    const uint32_t wy0 = 256u - wy1;
                    const uint32_t w00 = wx0 * wy0;
                    const uint32_t w01 = wx1 * wy0;
                    const uint32_t w10 = wx0 * wy1;
                    const uint32_t w11 = wx1 * wy1;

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

                    if constexpr (kIrMode != IrMode::None)
                    {
                        const uint32_t lum        = std::min<uint32_t>(255u, (77u * c0 + 150u * c1 + 29u * c2 + 128u) >> 8);
                        const uint32_t min_rb     = std::min(c0, c2);
                        const uint32_t raw_chroma = (min_rb > c1) ? (min_rb - c1) : 0u;
                        const uint32_t ir_key_sig =
                            kHasLedGain
                                ? std::min<uint32_t>(255u, (raw_chroma * static_cast<uint32_t>(led_row[i]) + 128u) >> 8)
                                : std::min<uint32_t>(255u, raw_chroma);
                        int32_t val = 0;
                        if constexpr (kIrMode == IrMode::ChromaticKey)
                        {
                            const uint8_t bg_out  = ir_bg_lut_[lum];
                            const uint8_t tag_out = (ir_key_sig > 0u) ? ir_lut_[ir_key_sig] : 0u;
                            val                   = static_cast<int32_t>(std::max(bg_out, tag_out));
                        }
                        else
                        {
                            const uint8_t hi_out = ir_lut_[std::max(lum, ir_key_sig)];
                            if constexpr (kHasLedGain)
                            {
                                const uint8_t bg_out = ir_bg_lut_[lum];
                                if (hi_out > bg_out)
                                {
                                    const uint32_t diff = static_cast<uint32_t>(hi_out - bg_out);
                                    val = static_cast<int32_t>(bg_out) +
                                          static_cast<int32_t>((diff * static_cast<uint32_t>(led_row[i]) + 128u) >> 8);
                                }
                                else
                                {
                                    val = static_cast<int32_t>(hi_out);
                                }
                            }
                            else
                            {
                                val = static_cast<int32_t>(hi_out);
                            }
                        }
                        if constexpr (kAddNoise)
                        {
                            val += static_cast<int32_t>(noise_tbl[noise_idx & kMask]);
                            noise_idx += 7u;
                        }
                        const uint8_t out_v = static_cast<uint8_t>(std::clamp(val, 0, 255));
                        dst_px[0]           = out_v;
                        dst_px[1]           = out_v;
                        dst_px[2]           = out_v;
                    }
                    else if constexpr (kAddNoise)
                    {
                        int32_t v0 = static_cast<int32_t>(c0) + static_cast<int32_t>(noise_tbl[noise_idx & kMask]);
                        noise_idx += 7u;
                        int32_t v1 = static_cast<int32_t>(c1) + static_cast<int32_t>(noise_tbl[noise_idx & kMask]);
                        noise_idx += 7u;
                        int32_t v2 = static_cast<int32_t>(c2) + static_cast<int32_t>(noise_tbl[noise_idx & kMask]);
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
        };

        if (max_threads_ == 1u || out_h < 64u || active_pixels_ < 16384u)
        {
            processRows(0u, out_h);
        }
        else
        {
            sharedParallelRowPool().parallelFor(out_h, 16u, processRows);
        }
    }

    static double smoothstep(double edge0, double edge1, double x)
    {
        if (edge1 <= edge0) return (x < edge0) ? 0.0 : 1.0;
        const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }

    uint32_t nextNoiseOffset()
    {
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
        const double knee       = cfg_.ir_highlight_knee;
        const double bg_at_knee = knee * cfg_.ir_background_gain;
        const double span       = std::max(1.0, 255.0 - knee);
        for (uint32_t i = 0u; i < 256u; ++i)
        {
            const double x = static_cast<double>(i);
            double       out = 0.0;
            if (x <= knee)
            {
                out = x * cfg_.ir_background_gain;
            }
            else
            {
                const double t      = (x - knee) / span;
                const double curved = std::pow(std::clamp(t, 0.0, 1.0), cfg_.ir_highlight_gamma);
                out                 = bg_at_knee + (255.0 - bg_at_knee) * curved;
            }
            ir_lut_[i]    = static_cast<uint8_t>(std::clamp(std::lround(out), 0L, 255L));
            ir_bg_lut_[i] = static_cast<uint8_t>(std::clamp(std::lround(x * cfg_.ir_background_gain), 0L, 255L));
        }
    }

    void buildNoiseTable()
    {
        noise_table_.clear();
        if (cfg_.noise_stddev <= 0.0) return;

        bool           from_entropy = false;
        const uint32_t seed         = resolveSeed32(cfg_.noise_seed, &from_entropy);
        noise_state_                = seed;

        std::mt19937                     rng(seed);
        std::normal_distribution<double> dist(0.0, cfg_.noise_stddev * 255.0);
        noise_table_.resize(kNoiseTableSize);
        for (uint32_t i = 0u; i < kNoiseTableSize; ++i)
        {
            const long v    = std::lround(dist(rng));
            noise_table_[i] = static_cast<int16_t>(std::clamp(v, -255L, 255L));
        }
    }

    void buildLut(uint32_t src_w, uint32_t src_h)
    {
        lut_src_w_     = src_w;
        lut_src_h_     = src_h;
        active_pixels_ = 0u;

        const uint32_t out_w     = cfg_.output_width;
        const uint32_t out_h     = cfg_.output_height;
        const double   sx        = static_cast<double>(out_w) / static_cast<double>(cfg_.calib_width);
        const double   sy        = static_cast<double>(out_h) / static_cast<double>(cfg_.calib_height);
        const double   src_cx    = 0.5 * static_cast<double>(src_w) - 0.5;
        const double   src_cy    = 0.5 * static_cast<double>(src_h) - 0.5;
        const double   src_f_px  = 0.5 * static_cast<double>(src_w) * cfg_.src_f;
        const bool     is_rect   = (cfg_.src_projection == SourceProjection::Rectilinear);
        const double   rect_f_px = is_rect ? ((0.5 * static_cast<double>(src_w)) / std::tan(0.5 * cfg_.src_hfov_rad)) : 0.0;
        const double   max_u     = static_cast<double>(src_w - 1u) - 1e-4;
        const double   max_v     = static_cast<double>(src_h - 1u) - 1e-4;

        const bool   use_circle       = (cfg_.image_circle_radius_px > 0.0);
        const double circle_cx_scaled = (cfg_.image_circle_cx_px >= 0.0)
                                            ? ((cfg_.image_circle_cx_px + 0.5) * sx - 0.5)
                                            : scaled_.cx;
        const double circle_cy_scaled = (cfg_.image_circle_cy_px >= 0.0)
                                            ? ((cfg_.image_circle_cy_px + 0.5) * sy - 0.5)
                                            : scaled_.cy;
        const double half_f           = 0.5 * cfg_.vignette_feather_px;
        const double r_inner     = std::max(0.0, cfg_.image_circle_radius_px - half_f);
        const double r_outer     = cfg_.image_circle_radius_px + half_f;
        const bool   use_barrel  = use_circle && (cfg_.barrel_rim_gain > 0.0) && (cfg_.barrel_rim_outer_px > r_outer);
        const bool   need_led    = cfg_.ir_bandpass_enabled && (cfg_.ir_coaxial_led_falloff_power > 0.0);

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
        ir_led_gains_.clear();
        if (need_led)
        {
            ir_led_gains_.reserve(static_cast<std::size_t>(out_w) * static_cast<std::size_t>(out_h) / 2u);
        }

        std::vector<LutEntry> row_buf(out_w);
        std::vector<uint16_t> row_led(need_led ? out_w : 0u, 256u);

        for (uint32_t y = 0u; y < out_h; ++y)
        {
            const double   v_out             = static_cast<double>(y);
            const double   dy_cal            = (v_out - circle_cy_scaled) / sy;
            const uint32_t row_active_prefix = static_cast<uint32_t>(active_pixels_);
            uint32_t       x_first           = out_w;
            uint32_t       x_last            = 0u;

            for (uint32_t x = 0u; x < out_w; ++x)
            {
                row_buf[x] = LutEntry{};
                if (need_led) row_led[x] = 256u;

                const double u_out  = static_cast<double>(x);
                const double dx_cal = (u_out - circle_cx_scaled) / sx;
                const double r_cal  = std::hypot(dx_cal, dy_cal);

                double ap_gain        = 1.0;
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
                        ap_gain        = t_ap + (1.0 - t_ap) * cfg_.barrel_rim_gain * b_fade;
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

                const uint32_t x0      = static_cast<uint32_t>(std::floor(u_src));
                const uint32_t y0      = static_cast<uint32_t>(std::floor(v_src));
                const double   fx_frac = u_src - static_cast<double>(x0);
                const double   fy_frac = v_src - static_cast<double>(y0);

                const double   cos_t    = std::clamp(rz, 0.0, 1.0);
                const double   nat_gain = std::clamp(1.0 - cfg_.natural_vignette_strength * (1.0 - cos_t * cos_t), 0.1, 1.0);
                const double   total_g  = std::clamp(ap_gain * nat_gain, 0.0, 1.0);
                const uint32_t g_q8     = static_cast<uint32_t>(std::lround(total_g * 256.0));
                if (g_q8 == 0u) continue;

                const uint32_t wx_q8 = static_cast<uint32_t>(std::clamp(std::lround(fx_frac * 256.0), 0L, 256L));
                const uint32_t wy_q8 = static_cast<uint32_t>(std::clamp(std::lround(fy_frac * 256.0), 0L, 256L));

                LutEntry e{};
                e.src_byte_offset = (y0 * src_w + x0) * 3u;
                e.packed          = LutEntry::pack(wx_q8, wy_q8, g_q8);
                row_buf[x]        = e;

                if (need_led)
                {
                    const double led_gain = std::clamp(std::pow(cos_t, cfg_.ir_coaxial_led_falloff_power), 0.0, 1.0);
                    row_led[x]            = static_cast<uint16_t>(std::clamp(std::lround(led_gain * 256.0), 0L, 256L));
                }
                if (x < x_first) x_first = x;
                x_last = x + 1u;
                ++active_pixels_;
            }

            if (x_first < x_last)
            {
                const uint32_t offset = static_cast<uint32_t>(lut_.size());
                row_spans_[y]         = RowSpan{x_first, x_last, offset, row_active_prefix};
                lut_.insert(lut_.end(), row_buf.begin() + static_cast<std::ptrdiff_t>(x_first),
                            row_buf.begin() + static_cast<std::ptrdiff_t>(x_last));
                if (need_led)
                {
                    ir_led_gains_.insert(ir_led_gains_.end(), row_led.begin() + static_cast<std::ptrdiff_t>(x_first),
                                         row_led.begin() + static_cast<std::ptrdiff_t>(x_last));
                }
            }
        }
    }

    void buildBloomState()
    {
        bloom_a_.clear();
        bloom_b_.clear();
        bloom_kernel_.clear();
        bloom_w_     = 0u;
        bloom_h_     = 0u;
        bloom_k_rad_ = 0;
        bloom_gain_  = 0.0f;
        if (!cfg_.ir_bandpass_enabled || cfg_.ir_glare_bloom_strength <= 0.0) return;

        bloom_w_               = std::max<uint32_t>(1u, (cfg_.output_width + kBloomScale - 1u) / kBloomScale);
        bloom_h_               = std::max<uint32_t>(1u, (cfg_.output_height + kBloomScale - 1u) / kBloomScale);
        const std::size_t n_ds = static_cast<std::size_t>(bloom_w_) * static_cast<std::size_t>(bloom_h_);
        bloom_a_.assign(n_ds, 0.0f);
        bloom_b_.assign(n_ds, 0.0f);

        const double sx       = static_cast<double>(cfg_.output_width) / static_cast<double>(cfg_.calib_width);
        const double sy       = static_cast<double>(cfg_.output_height) / static_cast<double>(cfg_.calib_height);
        const double sigma_ds = std::max(
            0.5, cfg_.ir_glare_bloom_radius_px * 0.5 * (sx + sy) / static_cast<double>(kBloomScale));
        bloom_k_rad_ = static_cast<int>(std::clamp(std::lround(2.5 * sigma_ds), 1L, 32L));
        bloom_kernel_.resize(static_cast<std::size_t>(2 * bloom_k_rad_ + 1));
        double       wsum    = 0.0;
        const double inv_2s2 = 0.5 / (sigma_ds * sigma_ds);
        for (int k = -bloom_k_rad_; k <= bloom_k_rad_; ++k)
        {
            const double w                                            = std::exp(-static_cast<double>(k * k) * inv_2s2);
            bloom_kernel_[static_cast<std::size_t>(k + bloom_k_rad_)] = static_cast<float>(w);
            wsum += w;
        }
        const float inv_wsum = static_cast<float>(1.0 / wsum);
        for (float &w : bloom_kernel_) w *= inv_wsum;
        bloom_gain_ = static_cast<float>(
            cfg_.ir_glare_bloom_strength * 255.0 /
            std::max(1.0, 255.0 - static_cast<double>(cfg_.ir_glare_bloom_threshold)));
    }

    void applyIrGlareBloom(uint8_t *dst_rgb)
    {
        const uint32_t    out_w   = cfg_.output_width;
        const uint32_t    out_h   = cfg_.output_height;
        const uint32_t    bw      = bloom_w_;
        const uint32_t    bh      = bloom_h_;
        const uint8_t     thr     = cfg_.ir_glare_bloom_threshold;
        const std::size_t out_str = static_cast<std::size_t>(out_w) * 3u;
        const bool        use_par = (max_threads_ != 1u && out_h >= 64u && active_pixels_ >= 16384u);

        auto downsampleRows = [&](uint32_t by_begin, uint32_t by_end) {
            for (uint32_t by = by_begin; by < by_end; ++by)
            {
                const uint32_t y0      = by * kBloomScale;
                const uint32_t y1      = std::min(out_h, y0 + kBloomScale);
                float         *out_row = bloom_a_.data() + static_cast<std::size_t>(by) * bw;
                for (uint32_t bx = 0u; bx < bw; ++bx)
                {
                    const uint32_t x0  = bx * kBloomScale;
                    const uint32_t x1  = std::min(out_w, x0 + kBloomScale);
                    uint32_t       acc = 0u;
                    const uint32_t cnt = (y1 - y0) * (x1 - x0);
                    for (uint32_t y = y0; y < y1; ++y)
                    {
                        const uint8_t *p =
                            dst_rgb + static_cast<std::size_t>(y) * out_str + static_cast<std::size_t>(x0) * 3u;
                        for (uint32_t x = x0; x < x1; ++x, p += 3u)
                        {
                            if (p[0] > thr) acc += static_cast<uint32_t>(p[0] - thr);
                        }
                    }
                    out_row[bx] = static_cast<float>(acc) / static_cast<float>(cnt);
                }
            }
        };
        if (use_par && bh >= 16u)
            sharedParallelRowPool().parallelFor(bh, 4u, downsampleRows);
        else
            downsampleRows(0u, bh);

        const int    krad = bloom_k_rad_;
        const float *kern = bloom_kernel_.data() + krad;
        const int    bwi  = static_cast<int>(bw);
        const int    bhi  = static_cast<int>(bh);
        for (int by = 0; by < bhi; ++by)
        {
            const float *src_r = bloom_a_.data() + static_cast<std::size_t>(by) * bw;
            float       *dst_r = bloom_b_.data() + static_cast<std::size_t>(by) * bw;
            for (int bx = 0; bx < bwi; ++bx)
            {
                float sum = 0.0f;
                for (int k = -krad; k <= krad; ++k)
                {
                    const int sx = std::clamp(bx + k, 0, bwi - 1);
                    sum += src_r[sx] * kern[k];
                }
                dst_r[bx] = sum;
            }
        }
        for (int by = 0; by < bhi; ++by)
        {
            float *dst_r = bloom_a_.data() + static_cast<std::size_t>(by) * bw;
            for (int bx = 0; bx < bwi; ++bx)
            {
                float sum = 0.0f;
                for (int k = -krad; k <= krad; ++k)
                {
                    const int sy = std::clamp(by + k, 0, bhi - 1);
                    sum += bloom_b_[static_cast<std::size_t>(sy) * bw + static_cast<std::size_t>(bx)] * kern[k];
                }
                dst_r[bx] = sum * bloom_gain_;
            }
        }

        const float inv_scale = 1.0f / static_cast<float>(kBloomScale);
        const float max_fx    = static_cast<float>(bw - 1u);
        const float max_fy    = static_cast<float>(bh - 1u);
        auto        addBloomRows = [&](uint32_t y_begin, uint32_t y_end) {
            for (uint32_t y = y_begin; y < y_end; ++y)
            {
                const RowSpan span = row_spans_[y];
                if (span.x_begin >= span.x_end) continue;
                const float     fy      = std::clamp((static_cast<float>(y) + 0.5f) * inv_scale - 0.5f, 0.0f, max_fy);
                const uint32_t  by0     = static_cast<uint32_t>(fy);
                const uint32_t  by1     = std::min(by0 + 1u, bh - 1u);
                const float     wy      = fy - static_cast<float>(by0);
                const float     wy0     = 1.0f - wy;
                const float    *br0     = bloom_a_.data() + static_cast<std::size_t>(by0) * bw;
                const float    *br1     = bloom_a_.data() + static_cast<std::size_t>(by1) * bw;
                const LutEntry *lut_row = &lut_[span.lut_offset];
                uint8_t        *dst_px  = dst_rgb + static_cast<std::size_t>(y) * out_str +
                                          static_cast<std::size_t>(span.x_begin) * 3u;
                const uint32_t  count   = span.x_end - span.x_begin;
                for (uint32_t i = 0u; i < count; ++i, dst_px += 3u)
                {
                    if (lut_row[i].gain() == 0u) continue;
                    const uint32_t x   = span.x_begin + i;
                    const float    fx  = std::clamp((static_cast<float>(x) + 0.5f) * inv_scale - 0.5f, 0.0f, max_fx);
                    const uint32_t bx0 = static_cast<uint32_t>(fx);
                    const uint32_t bx1 = std::min(bx0 + 1u, bw - 1u);
                    const float    wx  = fx - static_cast<float>(bx0);
                    const float    v0  = br0[bx0] * (1.0f - wx) + br0[bx1] * wx;
                    const float    v1  = br1[bx0] * (1.0f - wx) + br1[bx1] * wx;
                    const int32_t  add = static_cast<int32_t>(std::lround(v0 * wy0 + v1 * wy));
                    if (add > 0)
                    {
                        const uint8_t out_v =
                            static_cast<uint8_t>(std::min<int32_t>(255, static_cast<int32_t>(dst_px[0]) + add));
                        dst_px[0] = out_v;
                        dst_px[1] = out_v;
                        dst_px[2] = out_v;
                    }
                }
            }
        };
        if (use_par)
            sharedParallelRowPool().parallelFor(out_h, 16u, addBloomRows);
        else
            addBloomRows(0u, out_h);
    }

    void buildMotionBlurState()
    {
        blur_scratch_.clear();
        if (cfg_.motion_blur_shutter_s > 0.0 && cfg_.output_width > kMotionBlurStackMaxW)
        {
            blur_scratch_.resize(
                static_cast<std::size_t>(cfg_.output_width) * static_cast<std::size_t>(cfg_.output_height) * 3u);
        }
    }

    static constexpr uint32_t kBloomScale          = 8u;
    static constexpr uint32_t kMotionBlurStackMaxW = 2048u;

    FisheyeRemapConfig       cfg_{};
    ScaledCameraIntrinsics   scaled_{};
    CameraLensModel          lens_{};
    uint32_t                 lut_src_w_     = 0u;
    uint32_t                 lut_src_h_     = 0u;
    std::size_t              active_pixels_ = 0u;
    std::vector<RowSpan>     row_spans_;
    std::vector<LutEntry>    lut_;
    std::vector<uint16_t>    ir_led_gains_;
    std::vector<int16_t>     noise_table_;
    std::vector<uint8_t>     blur_scratch_;
    std::vector<float>       bloom_a_;
    std::vector<float>       bloom_b_;
    std::vector<float>       bloom_kernel_;
    uint32_t                 bloom_w_       = 0u;
    uint32_t                 bloom_h_       = 0u;
    int                      bloom_k_rad_   = 0;
    float                    bloom_gain_    = 0.0f;
    std::array<uint8_t, 256> ir_lut_{};
    std::array<uint8_t, 256> ir_bg_lut_{};
    uint32_t                 noise_state_   = 0x9E3779B9u;
    uint32_t                 max_threads_   = 0u;
    bool                     configured_    = false;
};

}  // namespace gazebo_sim
