#pragma once

// Pure C++17, ROS-free and Gazebo-free pixel-driven Auto-Exposure (AE), Auto-White-Balance (AWB),
// and highlight veiling-glare post-processor for FisheyeCameraPlugin.
// Driven strictly by image pixel content (active-disk luma and bright highlight fraction), never
// by wall/sim clocks or scene entity names, so it responds consistently in any environment.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>

namespace gazebo_sim
{

struct CameraAutoExposureAwbConfig
{
    bool     enabled                 = false;
    double   target_luma             = 165.0;  ///< Target active-disk mean luma [0..255]
    double   ae_tau_s                = 0.25;   ///< First-order AE settling time constant [s]
    double   ae_min_gain             = 0.72;   ///< Lower bound on exposure gain
    double   ae_max_gain             = 1.45;   ///< Upper bound on exposure gain
    double   ae_highlight_weight     = 0.35;   ///< Highlight contribution pulling AE down under bright lamps
    uint32_t highlight_threshold     = 235u;   ///< Pixel max(R,G,B) threshold counted as bright highlight [1..255]
    double   highlight_baseline_frac = 0.006;  ///< Highlight fraction below which AWB stays at base room balance
    double   highlight_full_frac     = 0.035;  ///< Highlight fraction at which AWB reaches full cool highlight balance
    double   awb_tau_s               = 0.09;   ///< First-order AWB/glare time constant [s]
    double   awb_gray_world_weight   = 0.0;    ///< Opt-in gray-world scene-color AWB blend [0..1] (0 = off/legacy)
    double   awb_gain_min            = 0.65;   ///< Lower clamp for gray-world per-channel AWB gain
    double   awb_gain_max            = 1.45;   ///< Upper clamp for gray-world per-channel AWB gain
    double   base_r_gain             = 1.0;    ///< Warm-neutral room R gain (no bright highlight glare)
    double   base_g_gain             = 1.0;    ///< Warm-neutral room G gain
    double   base_b_gain             = 1.0;    ///< Warm-neutral room B gain
    double   cool_r_gain             = 1.0;    ///< Cool highlight-balanced R gain
    double   cool_g_gain             = 1.0;    ///< Cool highlight-balanced G gain
    double   cool_b_gain             = 1.0;    ///< Cool highlight-balanced B gain
    double   veiling_glare_max_lift  = 0.0;    ///< Max additive veiling glare lift [0..60] at full highlight
    double   sensor_noise_std_luma   = 0.0;    ///< Optional per-pixel CMOS read noise std [0..25] luma counts (0 = off)
    uint32_t sample_stride_px        = 8u;     ///< Metering subsample stride [px]
};

inline bool validateCameraAutoExposureAwbConfig(const CameraAutoExposureAwbConfig &cfg, std::string &why)
{
    if (!cfg.enabled) return true;
    if (!std::isfinite(cfg.target_luma) || cfg.target_luma <= 1.0 || cfg.target_luma > 250.0)
    {
        why = "target_luma must be in (1, 250]";
        return false;
    }
    if (!std::isfinite(cfg.ae_tau_s) || cfg.ae_tau_s < 0.0 ||
        !std::isfinite(cfg.awb_tau_s) || cfg.awb_tau_s < 0.0)
    {
        why = "ae_tau_s and awb_tau_s must be finite and >= 0";
        return false;
    }
    if (!std::isfinite(cfg.ae_min_gain) || !std::isfinite(cfg.ae_max_gain) ||
        cfg.ae_min_gain <= 0.0 || cfg.ae_max_gain < cfg.ae_min_gain)
    {
        why = "invalid [ae_min_gain, ae_max_gain]";
        return false;
    }
    if (!std::isfinite(cfg.ae_highlight_weight) || cfg.ae_highlight_weight < 0.0 || cfg.ae_highlight_weight > 4.0)
    {
        why = "ae_highlight_weight must be in [0, 4]";
        return false;
    }
    if (cfg.highlight_threshold == 0u || cfg.highlight_threshold > 255u)
    {
        why = "highlight_threshold must be in [1, 255]";
        return false;
    }
    if (!std::isfinite(cfg.highlight_baseline_frac) || !std::isfinite(cfg.highlight_full_frac) ||
        cfg.highlight_baseline_frac < 0.0 || cfg.highlight_full_frac <= cfg.highlight_baseline_frac ||
        cfg.highlight_full_frac > 1.0)
    {
        why = "invalid [highlight_baseline_frac, highlight_full_frac]";
        return false;
    }
    const std::array<double, 6> gains = {
        cfg.base_r_gain, cfg.base_g_gain, cfg.base_b_gain,
        cfg.cool_r_gain, cfg.cool_g_gain, cfg.cool_b_gain,
    };
    for (double g : gains)
    {
        if (!std::isfinite(g) || g <= 0.0 || g > 4.0)
        {
            why = "AWB channel gains must be in (0, 4]";
            return false;
        }
    }
    if (!std::isfinite(cfg.awb_gray_world_weight) || cfg.awb_gray_world_weight < 0.0 ||
        cfg.awb_gray_world_weight > 1.0)
    {
        why = "awb_gray_world_weight must be in [0, 1]";
        return false;
    }
    if (!std::isfinite(cfg.awb_gain_min) || !std::isfinite(cfg.awb_gain_max) ||
        cfg.awb_gain_min <= 0.0 || cfg.awb_gain_max < cfg.awb_gain_min || cfg.awb_gain_max > 4.0)
    {
        why = "invalid [awb_gain_min, awb_gain_max]";
        return false;
    }
    if (!std::isfinite(cfg.veiling_glare_max_lift) || cfg.veiling_glare_max_lift < 0.0 ||
        cfg.veiling_glare_max_lift > 60.0)
    {
        why = "veiling_glare_max_lift must be in [0, 60]";
        return false;
    }
    if (!std::isfinite(cfg.sensor_noise_std_luma) || cfg.sensor_noise_std_luma < 0.0 ||
        cfg.sensor_noise_std_luma > 25.0)
    {
        why = "sensor_noise_std_luma must be in [0, 25]";
        return false;
    }
    if (cfg.sample_stride_px == 0u)
    {
        why = "sample_stride_px must be >= 1";
        return false;
    }
    return true;
}

inline bool loadCameraAutoExposureAwbConfigFile(const std::string &path,
                                                CameraAutoExposureAwbConfig &cfg,
                                                std::string &why)
{
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        why = "cannot open AE/AWB config file '" + path + "'";
        return false;
    }
    CameraAutoExposureAwbConfig parsed{};
    std::string                 line;
    int                         lineno = 0;
    while (std::getline(ifs, line))
    {
        ++lineno;
        const std::size_t hash = line.find('#');
        if (hash != std::string::npos) line.resize(hash);
        const auto trim = [](std::string s) {
            const std::size_t a = s.find_first_not_of(" \t\r\n");
            if (a == std::string::npos) return std::string{};
            const std::size_t b = s.find_last_not_of(" \t\r\n");
            return s.substr(a, b - a + 1u);
        };
        line = trim(line);
        if (line.empty()) continue;
        const std::size_t colon = line.find(':');
        if (colon == std::string::npos)
        {
            why = "malformed line " + std::to_string(lineno) + " in '" + path + "'";
            return false;
        }
        const std::string key = trim(line.substr(0u, colon));
        const std::string val = trim(line.substr(colon + 1u));
        try
        {
            if (key == "enabled") parsed.enabled = (val == "true" || val == "1" || val == "yes");
            else if (key == "target_luma") parsed.target_luma = std::stod(val);
            else if (key == "ae_tau_s") parsed.ae_tau_s = std::stod(val);
            else if (key == "ae_min_gain") parsed.ae_min_gain = std::stod(val);
            else if (key == "ae_max_gain") parsed.ae_max_gain = std::stod(val);
            else if (key == "ae_highlight_weight") parsed.ae_highlight_weight = std::stod(val);
            else if (key == "highlight_threshold") parsed.highlight_threshold = static_cast<uint32_t>(std::stoul(val));
            else if (key == "highlight_baseline_frac") parsed.highlight_baseline_frac = std::stod(val);
            else if (key == "highlight_full_frac") parsed.highlight_full_frac = std::stod(val);
            else if (key == "awb_tau_s") parsed.awb_tau_s = std::stod(val);
            else if (key == "awb_gray_world_weight") parsed.awb_gray_world_weight = std::stod(val);
            else if (key == "awb_gain_min") parsed.awb_gain_min = std::stod(val);
            else if (key == "awb_gain_max") parsed.awb_gain_max = std::stod(val);
            else if (key == "base_r_gain") parsed.base_r_gain = std::stod(val);
            else if (key == "base_g_gain") parsed.base_g_gain = std::stod(val);
            else if (key == "base_b_gain") parsed.base_b_gain = std::stod(val);
            else if (key == "cool_r_gain") parsed.cool_r_gain = std::stod(val);
            else if (key == "cool_g_gain") parsed.cool_g_gain = std::stod(val);
            else if (key == "cool_b_gain") parsed.cool_b_gain = std::stod(val);
            else if (key == "veiling_glare_max_lift") parsed.veiling_glare_max_lift = std::stod(val);
            else if (key == "sensor_noise_std_luma") parsed.sensor_noise_std_luma = std::stod(val);
            else if (key == "sample_stride_px") parsed.sample_stride_px = static_cast<uint32_t>(std::stoul(val));
            else
            {
                why = "unknown AE/AWB config key '" + key + "' at line " + std::to_string(lineno);
                return false;
            }
        }
        catch (...)
        {
            why = "invalid value '" + val + "' for key '" + key + "' at line " + std::to_string(lineno);
            return false;
        }
    }
    if (!validateCameraAutoExposureAwbConfig(parsed, why)) return false;
    cfg = parsed;
    return true;
}

class CameraAutoExposureAwb
{
public:
    bool configure(const CameraAutoExposureAwbConfig &cfg, std::string &why)
    {
        if (!validateCameraAutoExposureAwbConfig(cfg, why))
        {
            cfg_.enabled = false;
            return false;
        }
        cfg_ = cfg;
        reset();
        return true;
    }

    void reset()
    {
        initialized_        = false;
        last_sim_time_s_    = 0.0;
        ae_gain_            = 1.0;
        r_gain_             = cfg_.base_r_gain;
        g_gain_             = cfg_.base_g_gain;
        b_gain_             = cfg_.base_b_gain;
        glare_lift_         = 0.0;
        last_mean_luma_      = 0.0;
        last_highlight_frac_ = 0.0;
        noise_frame_seq_     = 0u;
    }

    bool   enabled() const { return cfg_.enabled; }
    double aeGain() const { return ae_gain_; }
    double rGain() const { return r_gain_; }
    double gGain() const { return g_gain_; }
    double bGain() const { return b_gain_; }
    double glareLift() const { return glare_lift_; }
    double lastMeanLuma() const { return last_mean_luma_; }
    double lastHighlightFrac() const { return last_highlight_frac_; }

    // Meter active pixels and apply in-place AE + AWB + highlight veiling glare to RGB8 buffer.
    // Returns true if frame was modified, false if disabled or invalid buffer.
    bool processRgb8(uint8_t *rgb, uint32_t width, uint32_t height, double sim_time_s)
    {
        if (!cfg_.enabled || !rgb || width == 0u || height == 0u) return false;

        const uint32_t stride = cfg_.sample_stride_px;
        const uint32_t h_thr  = cfg_.highlight_threshold;
        uint64_t       active = 0u;
        uint64_t       bright = 0u;
        double         sum_y  = 0.0;
        double         sum_r  = 0.0;
        double         sum_g  = 0.0;
        double         sum_b  = 0.0;

        for (uint32_t y = 0u; y < height; y += stride)
        {
            const uint8_t *row = rgb + static_cast<std::size_t>(y) * static_cast<std::size_t>(width) * 3u;
            for (uint32_t x = 0u; x < width; x += stride)
            {
                const std::size_t off = static_cast<std::size_t>(x) * 3u;
                const uint32_t    r   = row[off + 0u];
                const uint32_t    g   = row[off + 1u];
                const uint32_t    b   = row[off + 2u];
                if (r + g + b <= 12u) continue;  // Skip black circular fisheye mask border.
                ++active;
                sum_r += static_cast<double>(r);
                sum_g += static_cast<double>(g);
                sum_b += static_cast<double>(b);
                sum_y += 0.299 * static_cast<double>(r) + 0.587 * static_cast<double>(g) +
                         0.114 * static_cast<double>(b);
                if (std::max({r, g, b}) >= h_thr) ++bright;
            }
        }

        if (active == 0u) return false;
        const double mean_y   = sum_y / static_cast<double>(active);
        const double hi_frac  = static_cast<double>(bright) / static_cast<double>(active);
        last_mean_luma_       = mean_y;
        last_highlight_frac_  = hi_frac;

        const double denom = std::max(1e-6, cfg_.highlight_full_frac - cfg_.highlight_baseline_frac);
        const double h     = std::clamp((hi_frac - cfg_.highlight_baseline_frac) / denom, 0.0, 1.0);

        const double eff_luma  = std::max(10.0, mean_y * (1.0 + cfg_.ae_highlight_weight * h));
        const double ae_target = std::clamp(cfg_.target_luma / eff_luma, cfg_.ae_min_gain, cfg_.ae_max_gain);
        double       r_target  = cfg_.base_r_gain + h * (cfg_.cool_r_gain - cfg_.base_r_gain);
        double       g_target  = cfg_.base_g_gain + h * (cfg_.cool_g_gain - cfg_.base_g_gain);
        double       b_target  = cfg_.base_b_gain + h * (cfg_.cool_b_gain - cfg_.base_b_gain);
        if (cfg_.awb_gray_world_weight > 0.0)
        {
            const double inv_n   = 1.0 / static_cast<double>(active);
            const double mean_r  = std::max(10.0, sum_r * inv_n);
            const double mean_g  = std::max(10.0, sum_g * inv_n);
            const double mean_b  = std::max(10.0, sum_b * inv_n);
            const double gray    = (mean_r + mean_g + mean_b) / 3.0;
            const double gw_r    = std::clamp(gray / mean_r, cfg_.awb_gain_min, cfg_.awb_gain_max);
            const double gw_g    = std::clamp(gray / mean_g, cfg_.awb_gain_min, cfg_.awb_gain_max);
            const double gw_b    = std::clamp(gray / mean_b, cfg_.awb_gain_min, cfg_.awb_gain_max);
            const double w       = cfg_.awb_gray_world_weight;
            r_target             = (1.0 - w) * r_target + w * (r_target * gw_r);
            g_target             = (1.0 - w) * g_target + w * (g_target * gw_g);
            b_target             = (1.0 - w) * b_target + w * (b_target * gw_b);
        }
        const double gl_target = cfg_.veiling_glare_max_lift * h;

        const bool time_valid = std::isfinite(sim_time_s);
        const double dt_s     = (initialized_ && time_valid) ? (sim_time_s - last_sim_time_s_) : 0.0;
        if (!initialized_ || !time_valid || dt_s < 0.0 || dt_s > 2.0)
        {
            ae_gain_     = ae_target;
            r_gain_      = r_target;
            g_gain_      = g_target;
            b_gain_      = b_target;
            glare_lift_  = gl_target;
            initialized_ = true;
        }
        else if (dt_s > 0.0)
        {
            const double a_ae  = (cfg_.ae_tau_s > 1e-6) ? (1.0 - std::exp(-dt_s / cfg_.ae_tau_s)) : 1.0;
            const double a_awb = (cfg_.awb_tau_s > 1e-6) ? (1.0 - std::exp(-dt_s / cfg_.awb_tau_s)) : 1.0;
            ae_gain_    += a_ae * (ae_target - ae_gain_);
            r_gain_     += a_awb * (r_target - r_gain_);
            g_gain_     += a_awb * (g_target - g_gain_);
            b_gain_     += a_awb * (b_target - b_gain_);
            glare_lift_ += a_awb * (gl_target - glare_lift_);
        }
        if (time_valid) last_sim_time_s_ = sim_time_s;

        std::array<uint8_t, 256> lut_r{};
        std::array<uint8_t, 256> lut_g{};
        std::array<uint8_t, 256> lut_b{};
        const double sr = ae_gain_ * r_gain_;
        const double sg = ae_gain_ * g_gain_;
        const double sb = ae_gain_ * b_gain_;
        for (int v = 0; v < 256; ++v)
        {
            const double dv = static_cast<double>(v);
            lut_r[static_cast<std::size_t>(v)] =
                static_cast<uint8_t>(std::clamp(static_cast<int>(std::lround(dv * sr + glare_lift_)), 0, 255));
            lut_g[static_cast<std::size_t>(v)] =
                static_cast<uint8_t>(std::clamp(static_cast<int>(std::lround(dv * sg + glare_lift_)), 0, 255));
            lut_b[static_cast<std::size_t>(v)] =
                static_cast<uint8_t>(std::clamp(static_cast<int>(std::lround(dv * sb + glare_lift_)), 0, 255));
        }

        const std::size_t n_px = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
        if (cfg_.sensor_noise_std_luma <= 0.0)
        {
            for (std::size_t i = 0u; i < n_px; ++i)
            {
                uint8_t *px = rgb + i * 3u;
                if ((px[0] | px[1] | px[2]) == 0u) continue;  // Keep circular mask border pure black.
                px[0] = lut_r[px[0]];
                px[1] = lut_g[px[1]];
                px[2] = lut_b[px[2]];
            }
        }
        else
        {
            // Fast deterministic zero-alloc triangular-sum (~Gaussian) CMOS read/shot noise per active pixel.
            // Sum of two uniform [-1, 1] draws has variance 2/3, so scale by sqrt(1.5) * std to match target std.
            uint32_t rng_state = 0x9E3779B9u ^ (++noise_frame_seq_ * 0x85EBCA6Bu);
            if (rng_state == 0u) rng_state = 0x6D2B79F5u;
            const double scale = cfg_.sensor_noise_std_luma * 1.224744871391589;
            for (std::size_t i = 0u; i < n_px; ++i)
            {
                uint8_t *px = rgb + i * 3u;
                if ((px[0] | px[1] | px[2]) == 0u) continue;
                rng_state ^= rng_state << 13u;
                rng_state ^= rng_state >> 17u;
                rng_state ^= rng_state << 5u;
                const double u1 = static_cast<double>(rng_state & 0xFFFFu) * (2.0 / 65535.0) - 1.0;
                const double u2 = static_cast<double>((rng_state >> 16u) & 0xFFFFu) * (2.0 / 65535.0) - 1.0;
                const int    dn = static_cast<int>(std::lround(0.5 * (u1 + u2) * scale * 2.0));
                px[0]           = static_cast<uint8_t>(std::clamp(static_cast<int>(lut_r[px[0]]) + dn, 1, 255));
                px[1]           = static_cast<uint8_t>(std::clamp(static_cast<int>(lut_g[px[1]]) + dn, 1, 255));
                px[2]           = static_cast<uint8_t>(std::clamp(static_cast<int>(lut_b[px[2]]) + dn, 1, 255));
            }
        }
        return true;
    }

private:
    CameraAutoExposureAwbConfig cfg_{};
    bool                        initialized_         = false;
    double                      last_sim_time_s_     = 0.0;
    double                      ae_gain_             = 1.0;
    double                      r_gain_              = 1.0;
    double                      g_gain_              = 1.0;
    double                      b_gain_              = 1.0;
    double                      glare_lift_          = 0.0;
    double                      last_mean_luma_      = 0.0;
    double                      last_highlight_frac_ = 0.0;
    uint32_t                    noise_frame_seq_     = 0u;
};

}  // namespace gazebo_sim
