#include "gazebo_sim_policy/FisheyeCameraRemap.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

// Render a synthetic RGB8 equidistant source frame where each 3D optical direction encodes
// an analytical color gradient, or a pinpoint Gaussian spot at a target 3D optical ray.
void renderEquidistantSpot(uint32_t src_w, uint32_t src_h, double src_f,
                           double rx, double ry, double rz,
                           double sigma_px, std::vector<uint8_t> &img)
{
    img.assign(static_cast<std::size_t>(src_w) * static_cast<std::size_t>(src_h) * 3u, 0u);
    const double src_cx   = 0.5 * static_cast<double>(src_w) - 0.5;
    const double src_cy   = 0.5 * static_cast<double>(src_h) - 0.5;
    const double src_f_px = 0.5 * static_cast<double>(src_w) * src_f;

    const double norm  = std::sqrt(rx * rx + ry * ry + rz * rz);
    const double ux    = rx / norm;
    const double uy    = ry / norm;
    const double uz    = rz / norm;
    const double theta = std::acos(std::clamp(uz, -1.0, 1.0));
    const double sin_t = std::hypot(ux, uy);
    const double u_c   = (sin_t > 1e-12) ? (src_cx + src_f_px * theta * (ux / sin_t)) : src_cx;
    const double v_c   = (sin_t > 1e-12) ? (src_cy + src_f_px * theta * (uy / sin_t)) : src_cy;

    const int x0 = std::max(0, static_cast<int>(std::floor(u_c - 4.0 * sigma_px)));
    const int x1 = std::min(static_cast<int>(src_w) - 1, static_cast<int>(std::ceil(u_c + 4.0 * sigma_px)));
    const int y0 = std::max(0, static_cast<int>(std::floor(v_c - 4.0 * sigma_px)));
    const int y1 = std::min(static_cast<int>(src_h) - 1, static_cast<int>(std::ceil(v_c + 4.0 * sigma_px)));

    for (int y = y0; y <= y1; ++y)
    {
        for (int x = x0; x <= x1; ++x)
        {
            const double dx = static_cast<double>(x) - u_c;
            const double dy = static_cast<double>(y) - v_c;
            const double w  = std::exp(-0.5 * (dx * dx + dy * dy) / (sigma_px * sigma_px));
            const uint8_t v = static_cast<uint8_t>(std::clamp(std::lround(255.0 * w), 0L, 255L));
            const std::size_t off = (static_cast<std::size_t>(y) * src_w + static_cast<std::size_t>(x)) * 3u;
            img[off]     = v;
            img[off + 1] = v;
            img[off + 2] = v;
        }
    }
}

void computeCentroid(const std::vector<uint8_t> &img, uint32_t w, uint32_t h, double &cx_out, double &cy_out)
{
    double sum_w = 0.0;
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (uint32_t y = 0u; y < h; ++y)
    {
        for (uint32_t x = 0u; x < w; ++x)
        {
            const uint8_t v = img[(static_cast<std::size_t>(y) * w + x) * 3u];
            if (v > 8u)
            {
                const double wt = static_cast<double>(v);
                sum_w += wt;
                sum_x += wt * static_cast<double>(x);
                sum_y += wt * static_cast<double>(y);
            }
        }
    }
    ASSERT_GT(sum_w, 100.0);
    cx_out = sum_x / sum_w;
    cy_out = sum_y / sum_w;
}

TEST(FisheyeCameraRemapTest, KannalaBrandtProjectionMatchesSubPixelAcrossField)
{
    // Full off-center anisotropic 4-term Kannala-Brandt fisheye lens at 960x540 (half of 1920x1080).
    FisheyeRemapConfig cfg{};
    cfg.output_width           = 960u;
    cfg.output_height          = 540u;
    cfg.calib_width            = 1920u;
    cfg.calib_height           = 1080u;
    cfg.fx                     = 450.015;
    cfg.fy                     = 450.202;
    cfg.cx                     = 1003.161;
    cfg.cy                     = 595.683;
    cfg.fisheye_k              = {-0.028212, 0.010529, -0.016584, 0.007508};
    cfg.src_width              = 704u;
    cfg.src_height             = 704u;
    cfg.src_cutoff_rad         = 1.56;
    cfg.src_f                  = 1.0 / cfg.src_cutoff_rad;
    cfg.image_circle_radius_px = 560.0;
    cfg.vignette_feather_px    = 24.0;
    cfg.barrel_rim_outer_px    = 640.0;
    cfg.barrel_rim_feather_px  = 20.0;
    cfg.barrel_rim_gain        = 0.25;
    cfg.natural_vignette_strength = 0.0;
    cfg.noise_stddev           = 0.0;

    FisheyeCameraRemap remap;
    std::string        why;
    ASSERT_TRUE(remap.configure(cfg, why)) << why;

    // Verify scaled intrinsics match exact pixel-center scaling.
    EXPECT_NEAR(remap.scaledIntrinsics().fx, 450.015 * 0.5, 1e-9);
    EXPECT_NEAR(remap.scaledIntrinsics().fy, 450.202 * 0.5, 1e-9);
    EXPECT_NEAR(remap.scaledIntrinsics().cx, (1003.161 + 0.5) * 0.5 - 0.5, 1e-9);
    EXPECT_NEAR(remap.scaledIntrinsics().cy, (595.683 + 0.5) * 0.5 - 0.5, 1e-9);

    std::vector<uint8_t> src;
    std::vector<uint8_t> dst(static_cast<std::size_t>(cfg.output_width) * cfg.output_height * 3u);

    // Sample rays across the clear optical field (0..65 deg, multiple azimuths).
    double max_err_px = 0.0;
    double sum_sq     = 0.0;
    int    count      = 0;
    for (double deg : {0.0, 20.0, 40.0, 55.0, 65.0})
    {
        const double th = deg * kPi / 180.0;
        const std::vector<double> az_list = (deg == 0.0) ? std::vector<double>{0.0}
                                                         : std::vector<double>{0.0, 1.1, 2.5, -1.8};
        for (double az : az_list)
        {
            const double rx = std::sin(th) * std::cos(az);
            const double ry = std::sin(th) * std::sin(az);
            const double rz = std::cos(th);

            double exp_u = 0.0, exp_v = 0.0;
            ASSERT_TRUE(remap.lensModel().project(rx, ry, rz, exp_u, exp_v));
            // Skip spots that land too close to the cropped bottom/top sensor edge.
            if (exp_u < 20.0 || exp_u > cfg.output_width - 20.0 ||
                exp_v < 20.0 || exp_v > cfg.output_height - 20.0)
                continue;

            renderEquidistantSpot(cfg.src_width, cfg.src_height, cfg.src_f, rx, ry, rz, 2.2, src);
            ASSERT_TRUE(remap.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst.data()));

            double got_u = 0.0, got_v = 0.0;
            computeCentroid(dst, cfg.output_width, cfg.output_height, got_u, got_v);
            const double err = std::hypot(got_u - exp_u, got_v - exp_v);
            max_err_px = std::max(max_err_px, err);
            sum_sq += err * err;
            ++count;
        }
    }
    ASSERT_GE(count, 12);
    const double rmse_px = std::sqrt(sum_sq / static_cast<double>(count));
    EXPECT_LT(rmse_px, 0.25);
    EXPECT_LT(max_err_px, 0.50);
}

TEST(FisheyeCameraRemapTest, CircularApertureBarrelRimAndNaturalVignetteProfile)
{
    FisheyeRemapConfig cfg{};
    cfg.output_width              = 640u;
    cfg.output_height             = 360u;
    cfg.calib_width               = 1920u;
    cfg.calib_height              = 1080u;
    cfg.fx                        = 450.0;
    cfg.fy                        = 450.0;
    cfg.cx                        = 1003.0;
    cfg.cy                        = 595.0;
    cfg.fisheye_k                 = {-0.028, 0.010, -0.016, 0.007};
    cfg.src_width                 = 512u;
    cfg.src_height                = 512u;
    cfg.src_cutoff_rad            = 1.56;
    cfg.src_f                     = 1.0 / cfg.src_cutoff_rad;
    cfg.image_circle_radius_px    = 558.0;
    cfg.vignette_feather_px       = 24.0;
    cfg.barrel_rim_outer_px       = 640.0;
    cfg.barrel_rim_feather_px     = 20.0;
    cfg.barrel_rim_gain           = 0.25;
    cfg.natural_vignette_strength = 0.20;
    cfg.noise_stddev              = 0.0;

    FisheyeCameraRemap remap;
    std::string        why;
    ASSERT_TRUE(remap.configure(cfg, why)) << why;

    // Uniform bright white source (200 across all channels).
    std::vector<uint8_t> src(static_cast<std::size_t>(cfg.src_width) * cfg.src_height * 3u, 200u);
    std::vector<uint8_t> dst(static_cast<std::size_t>(cfg.output_width) * cfg.output_height * 3u, 99u);
    ASSERT_TRUE(remap.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst.data()));

    const auto pxAt = [&](uint32_t x, uint32_t y) -> uint8_t {
        return dst[(static_cast<std::size_t>(y) * cfg.output_width + x) * 3u];
    };

    const uint32_t cx_i = static_cast<uint32_t>(std::lround(remap.scaledIntrinsics().cx));
    const uint32_t cy_i = static_cast<uint32_t>(std::lround(remap.scaledIntrinsics().cy));

    // Optical center must preserve full brightness (200).
    EXPECT_EQ(pxAt(cx_i, cy_i), 200u);

    // Mid-field inside clear aperture (r_cal = 400 px -> dx = 133 px) has gentle natural vignette.
    const uint8_t mid_val = pxAt(cx_i + 133u, cy_i);
    EXPECT_GT(mid_val, 160u);
    EXPECT_LT(mid_val, 200u);

    // Recessed lens barrel rim (r_cal = 600 px -> dx = 200 px) is dim (~25% * nat_gain of 200 -> ~40).
    const uint8_t rim_val = pxAt(cx_i + 200u, cy_i);
    EXPECT_GT(rim_val, 20u);
    EXPECT_LT(rim_val, 70u);

    // Far left/right corners outside barrel_rim_outer_px must be pure black (0).
    EXPECT_EQ(pxAt(0u, cy_i), 0u);
    EXPECT_EQ(pxAt(cfg.output_width - 1u, cy_i), 0u);
    EXPECT_EQ(pxAt(10u, 10u), 0u);
    EXPECT_EQ(pxAt(cfg.output_width - 10u, 10u), 0u);
}

TEST(FisheyeCameraRemapTest, DeterministicNoiseAndDynamicSourceResize)
{
    FisheyeRemapConfig cfg{};
    cfg.output_width           = 320u;
    cfg.output_height          = 180u;
    cfg.calib_width            = 1920u;
    cfg.calib_height           = 1080u;
    cfg.fx                     = 450.0;
    cfg.fy                     = 450.0;
    cfg.cx                     = 960.0;
    cfg.cy                     = 540.0;
    cfg.src_width              = 256u;
    cfg.src_height             = 256u;
    cfg.src_cutoff_rad         = 1.56;
    cfg.src_f                  = 1.0 / cfg.src_cutoff_rad;
    cfg.image_circle_radius_px = 540.0;
    cfg.noise_stddev           = 0.02;
    cfg.noise_seed             = 424242u;

    FisheyeCameraRemap r1, r2;
    std::string        why;
    ASSERT_TRUE(r1.configure(cfg, why)) << why;
    ASSERT_TRUE(r2.configure(cfg, why)) << why;

    std::vector<uint8_t> src(256u * 256u * 3u, 128u);
    std::vector<uint8_t> out1(320u * 180u * 3u);
    std::vector<uint8_t> out2(320u * 180u * 3u);
    ASSERT_TRUE(r1.remapRgb8(src.data(), 256u, 256u, out1.data()));
    ASSERT_TRUE(r2.remapRgb8(src.data(), 256u, 256u, out2.data()));
    EXPECT_EQ(out1, out2);

    // Consecutive frame gets fresh noise realization.
    std::vector<uint8_t> out1_next(320u * 180u * 3u);
    ASSERT_TRUE(r1.remapRgb8(src.data(), 256u, 256u, out1_next.data()));
    EXPECT_NE(out1, out1_next);

    // Dynamic source resolution change rebuilds LUT seamlessly.
    std::vector<uint8_t> src_big(384u * 384u * 3u, 128u);
    ASSERT_TRUE(r1.remapRgb8(src_big.data(), 384u, 384u, out1_next.data()));
    EXPECT_EQ(r1.config().src_width, 384u);
    EXPECT_EQ(r1.config().src_height, 384u);
}

TEST(FisheyeCameraRemapTest, RejectsInvalidConfigs)
{
    auto expectBad = [](auto mutate) {
        FisheyeRemapConfig cfg{};
        mutate(cfg);
        FisheyeCameraRemap r;
        std::string        why;
        EXPECT_FALSE(r.configure(cfg, why));
        EXPECT_FALSE(why.empty());
    };
    expectBad([](auto &c) { c.output_width = 0u; });
    expectBad([](auto &c) { c.calib_height = 0u; });
    expectBad([](auto &c) { c.src_width = 1u; });
    expectBad([](auto &c) { c.fx = -10.0; });
    expectBad([](auto &c) { c.cx = std::numeric_limits<double>::quiet_NaN(); });
    expectBad([](auto &c) { c.src_cutoff_rad = 3.5; });
    expectBad([](auto &c) { c.barrel_rim_gain = 1.5; });
    expectBad([](auto &c) { c.natural_vignette_strength = 0.95; });
    expectBad([](auto &c) { c.noise_stddev = -0.01; });
    expectBad([](auto &c) { c.ir_background_gain = 1.2; });
    expectBad([](auto &c) { c.ir_highlight_knee = 0.5; });
    expectBad([](auto &c) { c.ir_highlight_knee = 255.0; });
    expectBad([](auto &c) { c.ir_highlight_gamma = 0.05; });
    expectBad([](auto &c) { c.ir_highlight_gamma = 4.5; });
    expectBad([](auto &c) { c.standard_dist[0] = std::numeric_limits<double>::infinity(); });
}

TEST(FisheyeCameraRemapTest, StandardBrownConradyCamera0MatchesSubPixelAcrossField)
{
    // Real kt-cart-85 camera0_calibration.json parameters at half scale (960x540).
    FisheyeRemapConfig cfg{};
    cfg.lens_kind                 = CameraLensKind::Standard;
    cfg.output_width              = 960u;
    cfg.output_height             = 540u;
    cfg.calib_width               = 1920u;
    cfg.calib_height              = 1080u;
    cfg.fx                        = 1355.851630;
    cfg.fy                        = 1357.700469;
    cfg.cx                        = 1015.200457;
    cfg.cy                        = 563.307101;
    cfg.standard_dist             = {-0.417129, 0.144704, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    cfg.src_width                 = 768u;
    cfg.src_height                = 768u;
    cfg.src_cutoff_rad            = 1.20;
    cfg.src_f                     = 1.0 / cfg.src_cutoff_rad;
    cfg.image_circle_radius_px    = 0.0;
    cfg.natural_vignette_strength = 0.0;
    cfg.noise_stddev              = 0.0;

    FisheyeCameraRemap remap;
    std::string        why;
    ASSERT_TRUE(remap.configure(cfg, why)) << why;
    EXPECT_EQ(remap.scaledIntrinsics().lens_kind, CameraLensKind::Standard);
    // Nearly the entire rectangular 960x540 frame must be active (>98%).
    EXPECT_GT(remap.activePixelCount(), static_cast<std::size_t>(0.98 * 960.0 * 540.0));

    std::vector<uint8_t> src;
    std::vector<uint8_t> dst(static_cast<std::size_t>(cfg.output_width) * cfg.output_height * 3u);

    double max_err_px = 0.0;
    double sum_sq     = 0.0;
    int    count      = 0;
    for (double deg : {0.0, 12.0, 24.0, 34.0, 42.0})
    {
        const double th = deg * kPi / 180.0;
        const std::vector<double> az_list = (deg == 0.0) ? std::vector<double>{0.0}
                                                         : std::vector<double>{0.0, 0.6, 2.5, -0.7, -2.4};
        for (double az : az_list)
        {
            const double rx = std::sin(th) * std::cos(az);
            const double ry = std::sin(th) * std::sin(az);
            const double rz = std::cos(th);

            double exp_u = 0.0, exp_v = 0.0;
            ASSERT_TRUE(remap.lensModel().project(rx, ry, rz, exp_u, exp_v));
            if (exp_u < 20.0 || exp_u > cfg.output_width - 20.0 ||
                exp_v < 20.0 || exp_v > cfg.output_height - 20.0)
                continue;

            renderEquidistantSpot(cfg.src_width, cfg.src_height, cfg.src_f, rx, ry, rz, 2.2, src);
            ASSERT_TRUE(remap.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst.data()));

            double got_u = 0.0, got_v = 0.0;
            computeCentroid(dst, cfg.output_width, cfg.output_height, got_u, got_v);
            const double err = std::hypot(got_u - exp_u, got_v - exp_v);
            max_err_px = std::max(max_err_px, err);
            sum_sq += err * err;
            ++count;
        }
    }
    ASSERT_GE(count, 10);
    const double rmse_px = std::sqrt(sum_sq / static_cast<double>(count));
    EXPECT_LT(rmse_px, 0.25);
    EXPECT_LT(max_err_px, 0.50);
}

TEST(FisheyeCameraRemapTest, IrBandpassSuppressesBackgroundAndPreservesBrightBlobs)
{
    FisheyeRemapConfig cfg{};
    cfg.lens_kind           = CameraLensKind::Standard;
    cfg.output_width        = 160u;
    cfg.output_height       = 120u;
    cfg.calib_width         = 160u;
    cfg.calib_height        = 120u;
    cfg.fx                  = 120.0;
    cfg.fy                  = 120.0;
    cfg.cx                  = 80.0;
    cfg.cy                  = 60.0;
    cfg.src_width           = 160u;
    cfg.src_height          = 160u;
    cfg.src_cutoff_rad      = 1.20;
    cfg.src_f               = 1.0 / cfg.src_cutoff_rad;
    cfg.ir_bandpass_enabled = true;
    cfg.ir_background_gain  = 0.06;
    cfg.ir_highlight_knee   = 200.0;
    cfg.noise_stddev        = 0.0;

    FisheyeCameraRemap remap;
    std::string        why;
    ASSERT_TRUE(remap.configure(cfg, why)) << why;

    // Non-emissive brightly lit warehouse wall/rack RGB (180, 165, 140) -> suppressed monochrome <= 12.
    std::vector<uint8_t> src_bg(160u * 160u * 3u);
    for (std::size_t i = 0; i < src_bg.size(); i += 3)
    {
        src_bg[i] = 180u; src_bg[i + 1] = 165u; src_bg[i + 2] = 140u;
    }
    std::vector<uint8_t> dst(160u * 120u * 3u);
    ASSERT_TRUE(remap.remapRgb8(src_bg.data(), 160u, 160u, dst.data()));
    const std::size_t c_off = (60u * 160u + 80u) * 3u;
    EXPECT_EQ(dst[c_off], dst[c_off + 1]);
    EXPECT_EQ(dst[c_off], dst[c_off + 2]);
    EXPECT_LE(dst[c_off], 15u);

    // Emissive retro-reflective ceiling blob core (255, 255, 255) -> preserved at 255.
    std::vector<uint8_t> src_blob(160u * 160u * 3u, 255u);
    ASSERT_TRUE(remap.remapRgb8(src_blob.data(), 160u, 160u, dst.data()));
    EXPECT_EQ(dst[c_off], 255u);
    EXPECT_EQ(dst[c_off + 1], 255u);
    EXPECT_EQ(dst[c_off + 2], 255u);
}

TEST(FisheyeCameraRemapTest, IrBandpassBloomProducesRealisticHalfScaleSpotsAt3p5To3p85m)
{
    // Exact smart_cart camera_0 configuration at full 1920x1080 with updated IR highlight knee/gamma.
    FisheyeRemapConfig cfg{};
    cfg.lens_kind                 = CameraLensKind::Standard;
    cfg.output_width              = 1920u;
    cfg.output_height             = 1080u;
    cfg.calib_width               = 1920u;
    cfg.calib_height              = 1080u;
    cfg.fx                        = 1355.851630;
    cfg.fy                        = 1357.700469;
    cfg.cx                        = 1015.200457;
    cfg.cy                        = 563.307101;
    cfg.standard_dist             = {-0.417129, 0.144704, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    cfg.src_width                 = 1408u;
    cfg.src_height                = 1408u;
    cfg.src_cutoff_rad            = 1.20;
    cfg.src_f                     = 1.0 / cfg.src_cutoff_rad;
    cfg.image_circle_radius_px    = 0.0;
    cfg.natural_vignette_strength = 0.0;
    cfg.ir_bandpass_enabled       = true;
    cfg.ir_background_gain        = 0.06;
    cfg.ir_highlight_knee         = 175.0;
    cfg.ir_highlight_gamma        = 0.75;
    cfg.noise_stddev              = 0.0;

    FisheyeCameraRemap remap;
    std::string        why;
    ASSERT_TRUE(remap.configure(cfg, why)) << why;

    // 1. Verify IR LUT suppresses non-emissive ceiling (luma=60) & bright wall (180,165,140 -> lum=166)
    //    while preserving 0.90 bloom (linear=230, sRGB=243) and legacy 0.62 sRGB bloom (205) well above min_contrast=18.
    std::vector<uint8_t> src(static_cast<std::size_t>(cfg.src_width) * cfg.src_height * 3u);
    std::vector<uint8_t> dst(static_cast<std::size_t>(cfg.output_width) * cfg.output_height * 3u);
    const std::size_t c_off =
        (static_cast<std::size_t>(std::lround(cfg.cy)) * cfg.output_width +
         static_cast<std::size_t>(std::lround(cfg.cx))) * 3u;

    auto evalUniform = [&](uint8_t r, uint8_t g, uint8_t b) -> uint8_t {
        for (std::size_t i = 0; i < src.size(); i += 3u)
        {
            src[i] = r; src[i + 1] = g; src[i + 2] = b;
        }
        EXPECT_TRUE(remap.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst.data()));
        return dst[c_off];
    };
    EXPECT_LE(evalUniform(60u, 60u, 60u), 5u);
    EXPECT_LE(evalUniform(180u, 165u, 140u), 12u);
    EXPECT_GE(evalUniform(205u, 205u, 205u), 115u);
    EXPECT_GE(evalUniform(230u, 230u, 230u), 185u);
    EXPECT_EQ(evalUniform(255u, 255u, 255u), 255u);

    // 2. Render concentric 2.0 cm core (255) + 4.8 cm bloom (linear 230) on dark ceiling (40)
    //    at H = 3.50 m and H = 3.85 m along optical center (elev = 47.034 deg, cam_z = 0.163 m),
    //    then run half-scale 2x2 INTER_AREA + 3x3 Gaussian blur (matching blobtrack::Detector).
    const double sin_elev = std::sin(47.034 * kPi / 180.0);
    const double src_cx   = 0.5 * static_cast<double>(cfg.src_width) - 0.5;
    const double src_cy   = 0.5 * static_cast<double>(cfg.src_height) - 0.5;
    const double src_f_px = 0.5 * static_cast<double>(cfg.src_width) * cfg.src_f;

    for (double ceil_z : {3.50, 3.85})
    {
        const double range_m = (ceil_z - 0.162941) / sin_elev;
        const double r_core_ang_x  = (0.010) / range_m;
        const double r_core_ang_y  = r_core_ang_x * sin_elev;
        const double r_bloom_ang_x = (0.024) / range_m;
        const double r_bloom_ang_y = r_bloom_ang_x * sin_elev;
        const double a_core  = src_f_px * r_core_ang_x;
        const double b_core  = src_f_px * r_core_ang_y;
        const double a_bloom = src_f_px * r_bloom_ang_x;
        const double b_bloom = src_f_px * r_bloom_ang_y;

        std::fill(src.begin(), src.end(), static_cast<uint8_t>(40u));
        const int y0 = std::max(0, static_cast<int>(std::floor(src_cy - a_bloom - 4.0)));
        const int y1 = std::min(static_cast<int>(cfg.src_height) - 1, static_cast<int>(std::ceil(src_cy + a_bloom + 4.0)));
        const int x0 = std::max(0, static_cast<int>(std::floor(src_cx - a_bloom - 4.0)));
        const int x1 = std::min(static_cast<int>(cfg.src_width) - 1, static_cast<int>(std::ceil(src_cx + a_bloom + 4.0)));
        for (int y = y0; y <= y1; ++y)
        {
            for (int x = x0; x <= x1; ++x)
            {
                const double dx = static_cast<double>(x) - src_cx;
                const double dy = static_cast<double>(y) - src_cy;
                uint8_t val = 40u;
                if ((dx / a_core) * (dx / a_core) + (dy / b_core) * (dy / b_core) <= 1.0)
                    val = 255u;
                else if ((dx / a_bloom) * (dx / a_bloom) + (dy / b_bloom) * (dy / b_bloom) <= 1.0)
                    val = 230u;
                const std::size_t off = (static_cast<std::size_t>(y) * cfg.src_width + static_cast<std::size_t>(x)) * 3u;
                src[off] = src[off + 1] = src[off + 2] = val;
            }
        }
        ASSERT_TRUE(remap.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst.data()));

        // Extract 64x64 ROI around principal point -> 32x32 half-scale -> 3x3 Gaussian blur -> contrast >= 18.
        const int ox = static_cast<int>(std::lround(cfg.cx)) - 32;
        const int oy = static_cast<int>(std::lround(cfg.cy)) - 32;
        double half[32][32]{};
        for (int hy = 0; hy < 32; ++hy)
        {
            for (int hx = 0; hx < 32; ++hx)
            {
                const int fx0 = ox + 2 * hx;
                const int fy0 = oy + 2 * hy;
                auto p = [&](int xx, int yy) -> double {
                    return static_cast<double>(dst[(static_cast<std::size_t>(yy) * cfg.output_width + static_cast<std::size_t>(xx)) * 3u]);
                };
                half[hy][hx] = 0.25 * (p(fx0, fy0) + p(fx0 + 1, fy0) + p(fx0, fy0 + 1) + p(fx0 + 1, fy0 + 1));
            }
        }
        const double bg_val = half[0][0];
        const int kw[3][3] = {{1, 2, 1}, {2, 4, 2}, {1, 2, 1}};
        int area_half = 0;
        double peak_contrast = 0.0;
        for (int hy = 1; hy < 31; ++hy)
        {
            for (int hx = 1; hx < 31; ++hx)
            {
                double s = 0.0;
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                        s += static_cast<double>(kw[dy + 1][dx + 1]) * half[hy + dy][hx + dx];
                const double tophat = (s / 16.0) - bg_val;
                peak_contrast = std::max(peak_contrast, tophat);
                if (tophat >= 18.0) ++area_half;
            }
        }
        EXPECT_GE(area_half, 15) << "H=" << ceil_z << "m spot area too small";
        EXPECT_LE(area_half, 55) << "H=" << ceil_z << "m spot area too large";
        EXPECT_GT(peak_contrast, 150.0) << "H=" << ceil_z << "m weak contrast";
    }
}

TEST(FisheyeCameraRemapTest, ChromaticIrKeyRejectsSunlitWhiteWallsAndDetectsTaggedBlobsUnderBrightAndDarkAmbient)
{
    FisheyeRemapConfig cfg{};
    cfg.lens_kind                    = CameraLensKind::Standard;
    cfg.output_width                 = 160u;
    cfg.output_height                = 120u;
    cfg.calib_width                  = 160u;
    cfg.calib_height                 = 120u;
    cfg.fx                           = 120.0;
    cfg.fy                           = 120.0;
    cfg.cx                           = 80.0;
    cfg.cy                           = 60.0;
    cfg.src_width                    = 160u;
    cfg.src_height                   = 160u;
    cfg.src_cutoff_rad               = 1.20;
    cfg.src_f                        = 1.0 / cfg.src_cutoff_rad;
    cfg.ir_bandpass_enabled          = true;
    cfg.ir_chromatic_key_enabled     = true;
    cfg.ir_background_gain           = 0.06;
    cfg.ir_highlight_knee            = 175.0;
    cfg.ir_highlight_gamma           = 0.75;
    cfg.ir_coaxial_led_falloff_power = 1.5;
    cfg.noise_stddev                 = 0.0;

    FisheyeCameraRemap remap;
    std::string        why;
    ASSERT_TRUE(remap.configure(cfg, why)) << why;

    std::vector<uint8_t> dst(160u * 120u * 3u);

    // 1. Bright sunlit white wall (255, 255, 255) across entire frame -> ZERO false IR blob (all pixels <= 16).
    std::vector<uint8_t> src_sunlit(160u * 160u * 3u, 255u);
    ASSERT_TRUE(remap.remapRgb8(src_sunlit.data(), 160u, 160u, dst.data()));
    uint8_t max_sunlit = 0u;
    for (std::size_t i = 0; i < dst.size(); i += 3u)
    {
        EXPECT_EQ(dst[i], dst[i + 1u]);
        EXPECT_EQ(dst[i], dst[i + 2u]);
        max_sunlit = std::max(max_sunlit, dst[i]);
    }
    EXPECT_LE(max_sunlit, 16u) << "sunlit white wall must not bloom into a false IR ceiling blob";

    // 2. Magenta-tagged 850 nm IR ceiling disc (255, 0, 255) at center produces clean bright peak under BOTH
    //    dark ambient (10, 10, 10) and bright sunlit ambient (245, 245, 240) while surrounding wall stays <= 16.
    auto paintTaggedDisc = [&](uint8_t bg_r, uint8_t bg_g, uint8_t bg_b, int cx, int cy, int rad, uint8_t tag_lvl) {
        std::vector<uint8_t> img(160u * 160u * 3u);
        for (int y = 0; y < 160; ++y)
        {
            for (int x = 0; x < 160; ++x)
            {
                const std::size_t off = (static_cast<std::size_t>(y) * 160u + static_cast<std::size_t>(x)) * 3u;
                const int         dx  = x - cx;
                const int         dy  = y - cy;
                if (dx * dx + dy * dy <= rad * rad)
                {
                    img[off]     = tag_lvl;
                    img[off + 1] = 0u;
                    img[off + 2] = tag_lvl;
                }
                else
                {
                    img[off]     = bg_r;
                    img[off + 1] = bg_g;
                    img[off + 2] = bg_b;
                }
            }
        }
        return img;
    };

    const auto src_dark_tag   = paintTaggedDisc(10u, 10u, 10u, 80, 80, 5, 255u);
    const auto src_bright_tag = paintTaggedDisc(245u, 245u, 240u, 80, 80, 5, 255u);

    std::vector<uint8_t> dst_dark(160u * 120u * 3u);
    std::vector<uint8_t> dst_bright(160u * 120u * 3u);
    ASSERT_TRUE(remap.remapRgb8(src_dark_tag.data(), 160u, 160u, dst_dark.data()));
    ASSERT_TRUE(remap.remapRgb8(src_bright_tag.data(), 160u, 160u, dst_bright.data()));

    const std::size_t center_off = (60u * 160u + 80u) * 3u;
    const std::size_t wall_off   = (15u * 160u + 15u) * 3u;
    EXPECT_GE(dst_dark[center_off], 250u);
    EXPECT_GE(dst_bright[center_off], 250u);
    EXPECT_LE(dst_dark[wall_off], 2u);
    EXPECT_LE(dst_bright[wall_off], 16u);

    // 3. Coaxial LED-ring falloff (cos(theta)^1.5): an off-axis magenta disc (slightly below saturation)
    //    is strictly dimmer than the same disc on-axis.
    const auto src_on_axis  = paintTaggedDisc(20u, 20u, 20u, 80, 80, 5, 240u);
    const auto src_off_axis = paintTaggedDisc(20u, 20u, 20u, 122, 80, 6, 240u);
    ASSERT_TRUE(remap.remapRgb8(src_on_axis.data(), 160u, 160u, dst_dark.data()));
    ASSERT_TRUE(remap.remapRgb8(src_off_axis.data(), 160u, 160u, dst_bright.data()));
    const uint8_t peak_on  = *std::max_element(dst_dark.begin(), dst_dark.end());
    const uint8_t peak_off = *std::max_element(dst_bright.begin(), dst_bright.end());
    EXPECT_GT(peak_on, peak_off);
    EXPECT_GT(peak_off, 30u);

    // 4. Reject invalid coaxial LED falloff power.
    FisheyeRemapConfig bad = cfg;
    bad.ir_coaxial_led_falloff_power = -0.1;
    EXPECT_FALSE(validateFisheyeRemapConfig(bad, why));
    bad.ir_coaxial_led_falloff_power = 7.0;
    EXPECT_FALSE(validateFisheyeRemapConfig(bad, why));
}

TEST(FisheyeCameraRemapTest, RectilinearSourceCoversFullStandardCamera0AndMatchesEquidistantGeometry)
{
    // Trolley-cart ceiling camera_0 standard-lens intrinsics with 1536x864 rectilinear pinhole source.
    FisheyeRemapConfig rect_cfg{};
    rect_cfg.lens_kind      = CameraLensKind::Standard;
    rect_cfg.src_projection = SourceProjection::Rectilinear;
    rect_cfg.src_hfov_rad   = 1.72;
    rect_cfg.src_width      = 1536u;
    rect_cfg.src_height     = 864u;
    rect_cfg.output_width   = 1920u;
    rect_cfg.output_height  = 1080u;
    rect_cfg.calib_width    = 1920u;
    rect_cfg.calib_height   = 1080u;
    rect_cfg.fx             = 1355.85;
    rect_cfg.fy             = 1357.70;
    rect_cfg.cx             = 1015.20;
    rect_cfg.cy             = 563.30;
    rect_cfg.standard_dist  = {-0.417129, 0.144704, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    std::string        why;
    FisheyeCameraRemap rect_remap;
    ASSERT_TRUE(rect_remap.configure(rect_cfg, why)) << why;
    EXPECT_EQ(rect_remap.activePixelCount(), 1920u * 1080u);

    // Compare rendered centroid of a synthetic 3D scene point projected into BOTH a rectilinear source
    // and an equidistant reference source -> output distorted pixel coordinates must agree to < 0.25 px.
    FisheyeRemapConfig eq_cfg = rect_cfg;
    eq_cfg.src_projection     = SourceProjection::Equidistant;
    eq_cfg.src_width          = 1024u;
    eq_cfg.src_height         = 1024u;
    eq_cfg.src_f              = 1.0 / 1.56;
    eq_cfg.src_cutoff_rad     = 1.56;
    eq_cfg.output_width       = 480u;
    eq_cfg.output_height      = 270u;

    FisheyeRemapConfig rect_small = eq_cfg;
    rect_small.src_projection     = SourceProjection::Rectilinear;
    rect_small.src_hfov_rad       = 1.72;
    rect_small.src_width          = 768u;
    rect_small.src_height         = 432u;

    FisheyeCameraRemap eq_remap;
    FisheyeCameraRemap rect_small_remap;
    ASSERT_TRUE(eq_remap.configure(eq_cfg, why)) << why;
    ASSERT_TRUE(rect_small_remap.configure(rect_small, why)) << why;
    EXPECT_EQ(rect_small_remap.activePixelCount(), 480u * 270u);

    // Test 5 rays across the field (center + 4 off-axis quadrants up to ~40 deg).
    const std::array<std::pair<double, double>, 5> test_rays = {
        std::make_pair(0.0, 0.0),
        std::make_pair(0.45, 0.22),
        std::make_pair(-0.55, 0.30),
        std::make_pair(0.65, -0.32),
        std::make_pair(-0.75, -0.35),
    };

    const double rect_f  = 0.5 * static_cast<double>(rect_small.src_width) / std::tan(0.5 * rect_small.src_hfov_rad);
    const double rect_cx = 0.5 * static_cast<double>(rect_small.src_width) - 0.5;
    const double rect_cy = 0.5 * static_cast<double>(rect_small.src_height) - 0.5;

    auto paintDot = [](std::uint32_t w, std::uint32_t h, double cx, double cy, double rad) {
        std::vector<std::uint8_t> img(static_cast<std::size_t>(w) * h * 3u, 0u);
        for (std::uint32_t y = 0; y < h; ++y)
        {
            for (std::uint32_t x = 0; x < w; ++x)
            {
                const double dx = static_cast<double>(x) - cx;
                const double dy = static_cast<double>(y) - cy;
                const double d2 = dx * dx + dy * dy;
                if (d2 <= rad * rad)
                {
                    const double      val = 255.0 * std::exp(-0.5 * d2 / (0.35 * rad * rad));
                    const auto        px  = static_cast<std::uint8_t>(std::clamp(std::lround(val), 0l, 255l));
                    const std::size_t off = (static_cast<std::size_t>(y) * w + x) * 3u;
                    img[off] = img[off + 1] = img[off + 2] = px;
                }
            }
        }
        return img;
    };

    auto centroid = [](const std::vector<std::uint8_t>& img, std::uint32_t w, std::uint32_t h) {
        double sum_w = 0.0, sum_x = 0.0, sum_y = 0.0;
        for (std::uint32_t y = 0; y < h; ++y)
        {
            for (std::uint32_t x = 0; x < w; ++x)
            {
                const double v = static_cast<double>(img[(static_cast<std::size_t>(y) * w + x) * 3u]);
                if (v > 20.0)
                {
                    sum_w += v;
                    sum_x += v * static_cast<double>(x);
                    sum_y += v * static_cast<double>(y);
                }
            }
        }
        return std::make_pair(sum_w > 0.0 ? sum_x / sum_w : -1.0, sum_w > 0.0 ? sum_y / sum_w : -1.0);
    };

    std::vector<std::uint8_t> dst_eq(480u * 270u * 3u, 0xA5u);
    std::vector<std::uint8_t> dst_rect(480u * 270u * 3u, 0xA5u);

    for (const auto& [xu, yu] : test_rays)
    {
        const double inv_n = 1.0 / std::sqrt(xu * xu + yu * yu + 1.0);
        const double rx    = xu * inv_n;
        const double ry    = yu * inv_n;
        const double rz    = inv_n;

        const double u_rect   = rect_cx + rect_f * xu;
        const double v_rect   = rect_cy + rect_f * yu;
        const auto   src_rect = paintDot(rect_small.src_width, rect_small.src_height, u_rect, v_rect, 4.0);

        std::vector<std::uint8_t> src_eq;
        renderEquidistantSpot(eq_cfg.src_width, eq_cfg.src_height, eq_cfg.src_f, rx, ry, rz, 2.5, src_eq);

        ASSERT_TRUE(rect_small_remap.remapRgb8(src_rect.data(), rect_small.src_width, rect_small.src_height,
                                               dst_rect.data()));
        ASSERT_TRUE(eq_remap.remapRgb8(src_eq.data(), eq_cfg.src_width, eq_cfg.src_height, dst_eq.data()));

        const auto [rx_c, ry_c] = centroid(dst_rect, 480u, 270u);
        const auto [ex_c, ey_c] = centroid(dst_eq, 480u, 270u);
        EXPECT_NEAR(rx_c, ex_c, 0.25) << "xu=" << xu << " yu=" << yu;
        EXPECT_NEAR(ry_c, ey_c, 0.25) << "xu=" << xu << " yu=" << yu;
    }
}

TEST(FisheyeCameraRemapTest, RectilinearValidationAndOutOfBoundsMarginZeroing)
{
    FisheyeRemapConfig cfg{};
    cfg.lens_kind      = CameraLensKind::Standard;
    cfg.src_projection = SourceProjection::Rectilinear;
    cfg.src_width      = 160u;
    cfg.src_height     = 120u;
    cfg.output_width   = 160u;
    cfg.output_height  = 120u;
    cfg.calib_width    = 160u;
    cfg.calib_height   = 120u;
    cfg.fx             = 90.0;
    cfg.fy             = 90.0;
    cfg.cx             = 80.0;
    cfg.cy             = 60.0;
    cfg.standard_dist  = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    std::string why;
    cfg.src_hfov_rad = 0.0;
    EXPECT_FALSE(validateFisheyeRemapConfig(cfg, why));
    cfg.src_hfov_rad = kPi;
    EXPECT_FALSE(validateFisheyeRemapConfig(cfg, why));

    // Narrow rectilinear source (1.0 rad) leaves corner pixels outside source bounds -> must be zeroed even when
    // dst starts with non-zero sentinel bytes.
    cfg.src_hfov_rad = 1.0;
    FisheyeCameraRemap remap;
    ASSERT_TRUE(remap.configure(cfg, why)) << why;
    EXPECT_LT(remap.activePixelCount(), 160u * 120u);
    EXPECT_GT(remap.activePixelCount(), 0u);

    std::vector<std::uint8_t> src(160u * 120u * 3u, 180u);
    std::vector<std::uint8_t> dst(160u * 120u * 3u, 0xA5u);
    ASSERT_TRUE(remap.remapRgb8(src.data(), 160u, 120u, dst.data()));

    // Center pixel must sample the white source; far corner must be strictly zeroed (not 0xA5!).
    const std::size_t center_off = (60u * 160u + 80u) * 3u;
    EXPECT_EQ(dst[center_off], 180u);
    EXPECT_EQ(dst[0], 0u);
    EXPECT_EQ(dst[1], 0u);
    EXPECT_EQ(dst[2], 0u);
    const std::size_t last_off = (119u * 160u + 159u) * 3u;
    EXPECT_EQ(dst[last_off], 0u);
}

TEST(FisheyeCameraRemapTest, LegacyLumaCoaxialLedFalloffDimsOffAxisWhiteMarkersAndKeepsAmbientFlat)
{
    FisheyeRemapConfig base_cfg{};
    base_cfg.lens_kind                    = CameraLensKind::Standard;
    base_cfg.src_projection               = SourceProjection::Rectilinear;
    base_cfg.src_hfov_rad                 = 1.72;
    base_cfg.src_width                    = 640u;
    base_cfg.src_height                   = 360u;
    base_cfg.output_width                 = 640u;
    base_cfg.output_height                = 360u;
    base_cfg.calib_width                  = 1920u;
    base_cfg.calib_height                 = 1080u;
    base_cfg.fx                           = 1355.851630;
    base_cfg.fy                           = 1357.700469;
    base_cfg.cx                           = 1015.200457;
    base_cfg.cy                           = 563.307101;
    base_cfg.standard_dist                = {-0.417129, 0.144704, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    base_cfg.ir_bandpass_enabled          = true;
    base_cfg.ir_background_gain           = 0.20;
    base_cfg.ir_highlight_knee            = 175.0;
    base_cfg.ir_highlight_gamma           = 0.75;
    base_cfg.ir_chromatic_key_enabled     = false;
    base_cfg.ir_coaxial_led_falloff_power = 0.0;
    base_cfg.ir_glare_bloom_strength      = 0.0;
    base_cfg.noise_stddev                 = 0.0;

    FisheyeRemapConfig led_cfg = base_cfg;
    led_cfg.ir_coaxial_led_falloff_power = 4.0;

    FisheyeCameraRemap r_base, r_led;
    std::string        why;
    ASSERT_TRUE(r_base.configure(base_cfg, why)) << why;
    ASSERT_TRUE(r_led.configure(led_cfg, why)) << why;

    const std::size_t n_bytes = 640u * 360u * 3u;
    std::vector<uint8_t> dst_base(n_bytes), dst_led(n_bytes);

    // 1. Ambient ceiling (140, below knee 175) must stay completely flat across center & edge even with power=4.0.
    std::vector<uint8_t> src_amb(n_bytes, 140u);
    ASSERT_TRUE(r_base.remapRgb8(src_amb.data(), 640u, 360u, dst_base.data()));
    ASSERT_TRUE(r_led.remapRgb8(src_amb.data(), 640u, 360u, dst_led.data()));
    EXPECT_EQ(dst_base, dst_led) << "ambient ceiling below highlight knee must be unaffected by coaxial LED falloff";
    const uint32_t cx_i = static_cast<uint32_t>(std::lround(r_led.scaledIntrinsics().cx));
    const uint32_t cy_i = static_cast<uint32_t>(std::lround(r_led.scaledIntrinsics().cy));
    EXPECT_EQ(dst_led[(cy_i * 640u + cx_i) * 3u], 28u);
    EXPECT_EQ(dst_led[(cy_i * 640u + 50u) * 3u], 28u);

    // 2. White retroreflector field (255): power=0 keeps 255 everywhere; power=4.0 keeps center at 255 and dims
    //    outer field (dx_cal ~= -750 px -> dx = -250 px, theta ~= 29 deg) down to ~160..190 matching real IR data.
    std::vector<uint8_t> src_white(n_bytes, 255u);
    ASSERT_TRUE(r_base.remapRgb8(src_white.data(), 640u, 360u, dst_base.data()));
    ASSERT_TRUE(r_led.remapRgb8(src_white.data(), 640u, 360u, dst_led.data()));

    const uint8_t base_ctr  = dst_base[(cy_i * 640u + cx_i) * 3u];
    const uint8_t base_edge = dst_base[(cy_i * 640u + (cx_i - 250u)) * 3u];
    const uint8_t led_ctr   = dst_led[(cy_i * 640u + cx_i) * 3u];
    const uint8_t led_edge  = dst_led[(cy_i * 640u + (cx_i - 250u)) * 3u];
    EXPECT_EQ(base_ctr, 255u);
    EXPECT_EQ(base_edge, 255u);
    EXPECT_EQ(led_ctr, 255u);
    EXPECT_GE(led_edge, 145u);
    EXPECT_LE(led_edge, 195u);
    EXPECT_LT(led_edge, led_ctr);
}

TEST(FisheyeCameraRemapTest, IrGlareBloomLiftsHaloAroundLargeFixtureWithoutBloomingSmallMarker)
{
    FisheyeRemapConfig cfg{};
    cfg.lens_kind                    = CameraLensKind::Standard;
    cfg.src_projection               = SourceProjection::Rectilinear;
    cfg.src_hfov_rad                 = 1.72;
    cfg.src_width                    = 640u;
    cfg.src_height                   = 360u;
    cfg.output_width                 = 640u;
    cfg.output_height                = 360u;
    cfg.calib_width                  = 1920u;
    cfg.calib_height                 = 1080u;
    cfg.fx                           = 1355.851630;
    cfg.fy                           = 1357.700469;
    cfg.cx                           = 1015.200457;
    cfg.cy                           = 563.307101;
    cfg.standard_dist                = {-0.417129, 0.144704, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    cfg.ir_bandpass_enabled          = true;
    cfg.ir_background_gain           = 0.20;
    cfg.ir_highlight_knee            = 175.0;
    cfg.ir_highlight_gamma           = 0.75;
    cfg.ir_coaxial_led_falloff_power = 4.0;
    cfg.ir_glare_bloom_strength      = 0.45;
    cfg.ir_glare_bloom_radius_px     = 48.0;
    cfg.ir_glare_bloom_threshold     = 160u;
    cfg.noise_stddev                 = 0.0;

    FisheyeCameraRemap r_seq, r_par;
    std::string        why;
    ASSERT_TRUE(r_seq.configure(cfg, why)) << why;
    ASSERT_TRUE(r_par.configure(cfg, why)) << why;
    r_seq.setMaxThreads(1u);
    r_par.setMaxThreads(0u);

    auto pxAt = [](const std::vector<uint8_t> &img, uint32_t w, uint32_t x, uint32_t y) -> uint8_t {
        return img[(static_cast<std::size_t>(y) * w + x) * 3u];
    };

    const uint32_t cx_i = static_cast<uint32_t>(std::lround(r_seq.scaledIntrinsics().cx));
    const uint32_t cy_i = static_cast<uint32_t>(std::lround(r_seq.scaledIntrinsics().cy));

    // Scene A: Small ceiling retroreflector (3x3 px at 640x360 ~= 9x9 px at 1080p) on ambient 120 ceiling (bg=24).
    std::vector<uint8_t> src_small(640u * 360u * 3u, 120u);
    for (uint32_t y = 179u; y <= 181u; ++y)
    {
        for (uint32_t x = 319u; x <= 321u; ++x)
        {
            const std::size_t off = (static_cast<std::size_t>(y) * 640u + x) * 3u;
            src_small[off] = src_small[off + 1u] = src_small[off + 2u] = 255u;
        }
    }
    std::vector<uint8_t> dst_small_seq(640u * 360u * 3u), dst_small_par(640u * 360u * 3u);
    ASSERT_TRUE(r_seq.remapRgb8(src_small.data(), 640u, 360u, dst_small_seq.data()));
    ASSERT_TRUE(r_par.remapRgb8(src_small.data(), 640u, 360u, dst_small_par.data()));
    EXPECT_EQ(dst_small_seq, dst_small_par) << "bloom parallel vs sequential must be bit-identical";
    // Halo 10 px away from small marker must be <= 2 luma above ambient bg=24.
    const uint8_t small_halo = pxAt(dst_small_seq, 640u, cx_i + 12u, cy_i);
    EXPECT_LE(small_halo, 26u);

    // Scene B: Large ceiling lamp panel (50x50 px in src -> ~82x82 px in 640x360 output) on ambient 120 ceiling.
    std::vector<uint8_t> src_lamp(640u * 360u * 3u, 120u);
    for (uint32_t y = 155u; y < 205u; ++y)
    {
        for (uint32_t x = 295u; x < 345u; ++x)
        {
            const std::size_t off = (static_cast<std::size_t>(y) * 640u + x) * 3u;
            src_lamp[off] = src_lamp[off + 1u] = src_lamp[off + 2u] = 255u;
        }
    }
    // Verify unbloomed reference at dx = +52 px is strictly outside the lamp (pure ambient bg=24).
    FisheyeRemapConfig nobloom_cfg       = cfg;
    nobloom_cfg.ir_glare_bloom_strength  = 0.0;
    FisheyeCameraRemap r_nobloom;
    ASSERT_TRUE(r_nobloom.configure(nobloom_cfg, why)) << why;
    std::vector<uint8_t> dst_lamp_nobloom(640u * 360u * 3u);
    ASSERT_TRUE(r_nobloom.remapRgb8(src_lamp.data(), 640u, 360u, dst_lamp_nobloom.data()));
    EXPECT_LE(pxAt(dst_lamp_nobloom, 640u, cx_i + 52u, cy_i), 26u);

    std::vector<uint8_t> dst_lamp_seq(640u * 360u * 3u), dst_lamp_par(640u * 360u * 3u);
    ASSERT_TRUE(r_seq.remapRgb8(src_lamp.data(), 640u, 360u, dst_lamp_seq.data()));
    ASSERT_TRUE(r_par.remapRgb8(src_lamp.data(), 640u, 360u, dst_lamp_par.data()));
    EXPECT_EQ(dst_lamp_seq, dst_lamp_par) << "bloom parallel vs sequential must be bit-identical on glare frame";

    // Outside the lamp edge (dx = +52 px from center, ~11 px outside mapped lamp) halo lifts ambient 24 substantially.
    const uint8_t lamp_halo = pxAt(dst_lamp_seq, 640u, cx_i + 52u, cy_i);
    const uint8_t far_bg    = pxAt(dst_lamp_seq, 640u, 16u, 16u);
    EXPECT_GE(lamp_halo, 40u);
    EXPECT_LE(lamp_halo, 140u);
    EXPECT_LE(far_bg, 26u);

    // Out-of-aperture black margin stays strictly 0 with bloom enabled, and tiny 8x8 output stays bounds-safe.
    FisheyeRemapConfig tiny = cfg;
    tiny.output_width  = 8u;
    tiny.output_height = 8u;
    tiny.calib_width   = 8u;
    tiny.calib_height  = 8u;
    tiny.fx            = 6.0;
    tiny.fy            = 6.0;
    tiny.cx            = 4.0;
    tiny.cy            = 4.0;
    tiny.src_width     = 8u;
    tiny.src_height    = 8u;
    tiny.image_circle_radius_px = 3.0;
    tiny.vignette_feather_px    = 0.5;
    FisheyeCameraRemap r_tiny;
    ASSERT_TRUE(r_tiny.configure(tiny, why)) << why;
    std::vector<uint8_t> src_tiny(8u * 8u * 3u, 255u), dst_tiny(8u * 8u * 3u, 99u);
    ASSERT_TRUE(r_tiny.remapRgb8(src_tiny.data(), 8u, 8u, dst_tiny.data()));
    EXPECT_EQ(dst_tiny[0], 0u);  // Out-of-circle corner stays black even under full-white bloom.

    // Invalid bloom parameter checks fail closed.
    auto expectBadBloom = [&](auto mutate) {
        FisheyeRemapConfig bad = cfg;
        mutate(bad);
        std::string err;
        EXPECT_FALSE(validateFisheyeRemapConfig(bad, err));
        EXPECT_FALSE(err.empty());
    };
    expectBadBloom([](auto &c) { c.ir_glare_bloom_strength = -0.1; });
    expectBadBloom([](auto &c) { c.ir_glare_bloom_strength = 2.5; });
    expectBadBloom([](auto &c) { c.ir_glare_bloom_strength = std::numeric_limits<double>::quiet_NaN(); });
    expectBadBloom([](auto &c) { c.ir_glare_bloom_radius_px = 2.0; });
    expectBadBloom([](auto &c) { c.ir_glare_bloom_radius_px = 250.0; });
    expectBadBloom([](auto &c) { c.ir_glare_bloom_threshold = 255u; });
}

double computeActiveLaplacianVariance(const std::vector<uint8_t> &rgb, uint32_t w, uint32_t h,
                                      double cx, double cy, double inner_radius_px)
{
    std::vector<double> gray(static_cast<std::size_t>(w) * h, 0.0);
    for (std::size_t i = 0; i < static_cast<std::size_t>(w) * h; ++i)
    {
        gray[i] = 0.299 * static_cast<double>(rgb[i * 3u]) +
                  0.587 * static_cast<double>(rgb[i * 3u + 1u]) +
                  0.114 * static_cast<double>(rgb[i * 3u + 2u]);
    }
    const double r2_max = inner_radius_px * inner_radius_px;
    double       sum    = 0.0;
    double       sum_sq = 0.0;
    std::size_t  n      = 0u;
    for (uint32_t y = 1u; y + 1u < h; ++y)
    {
        for (uint32_t x = 1u; x + 1u < w; ++x)
        {
            const double dx = static_cast<double>(x) - cx;
            const double dy = static_cast<double>(y) - cy;
            if (dx * dx + dy * dy > r2_max) continue;
            const std::size_t idx = static_cast<std::size_t>(y) * w + x;
            const double      lap = gray[idx - 1u] + gray[idx + 1u] + gray[idx - w] + gray[idx + w] - 4.0 * gray[idx];
            sum += lap;
            sum_sq += lap * lap;
            ++n;
        }
    }
    if (n == 0u) return 0.0;
    const double mean = sum / static_cast<double>(n);
    return std::max(0.0, sum_sq / static_cast<double>(n) - mean * mean);
}

// Render a textured synthetic corridor + person-like target in equidistant source space so that
// Kannala-Brandt remapping produces realistic vertical, horizontal, and diagonal edges inside the aperture.
std::vector<uint8_t> renderTexturedCorridorPersonSource(uint32_t src_w, uint32_t src_h)
{
    std::vector<uint8_t> src(static_cast<std::size_t>(src_w) * src_h * 3u, 0u);
    const double         cx = 0.5 * static_cast<double>(src_w) - 0.5;
    const double         cy = 0.5 * static_cast<double>(src_h) - 0.5;
    const double         sw = static_cast<double>(src_w);
    const double         sh = static_cast<double>(src_h);
    for (uint32_t y = 0u; y < src_h; ++y)
    {
        const double ny = (static_cast<double>(y) - cy) / (0.5 * sh);
        for (uint32_t x = 0u; x < src_w; ++x)
        {
            const double nx = (static_cast<double>(x) - cx) / (0.5 * sw);
            // Smooth warehouse wall/floor background with vertical rack uprights & horizontal shelf beams.
            double r = 110.0 + 35.0 * std::sin(26.0 * nx) + 28.0 * std::sin(22.0 * ny) +
                       18.0 * std::sin(38.0 * nx + 14.0 * ny);
            double g = 108.0 + 32.0 * std::sin(26.0 * nx + 0.3) + 28.0 * std::sin(22.0 * ny) +
                       16.0 * std::cos(34.0 * nx - 18.0 * ny);
            double b = 104.0 + 30.0 * std::sin(26.0 * nx + 0.6) + 26.0 * std::sin(22.0 * ny) +
                       14.0 * std::sin(30.0 * nx + 24.0 * ny);

            // Person-like torso + head silhouette near center with high-contrast vertical & horizontal edges.
            const bool in_torso = (std::abs(nx - 0.05) < 0.14) && (ny > -0.18 && ny < 0.32);
            const bool in_head  = ((nx - 0.05) * (nx - 0.05) + (ny + 0.28) * (ny + 0.28)) < (0.075 * 0.075);
            const bool in_legs  = (std::abs(nx - 0.05) < 0.11 && std::abs(nx - 0.05) > 0.025) &&
                                  (ny >= 0.32 && ny < 0.62);
            if (in_torso)
            {
                const double vest = (std::abs(ny - 0.08) < 0.045) ? 235.0 : 52.0;
                const double fold = 25.0 * std::sin(90.0 * nx);
                r                 = vest + fold;
                g                 = (std::abs(ny - 0.08) < 0.045) ? 220.0 : (70.0 + fold);
                b                 = (std::abs(ny - 0.08) < 0.045) ? 45.0 : (145.0 + fold);
            }
            else if (in_head)
            {
                r = 205.0 + 18.0 * std::sin(70.0 * nx);
                g = 170.0 + 14.0 * std::sin(70.0 * nx);
                b = 145.0 + 12.0 * std::sin(70.0 * nx);
            }
            else if (in_legs)
            {
                r = 42.0 + 15.0 * std::cos(80.0 * nx);
                g = 46.0 + 15.0 * std::cos(80.0 * nx);
                b = 58.0 + 15.0 * std::cos(80.0 * nx);
            }

            // Sharp vertical rack posts flanking the corridor.
            if (std::abs(std::abs(nx) - 0.42) < 0.025 || std::abs(std::abs(nx) - 0.72) < 0.02)
            {
                r = 215.0;
                g = 120.0;
                b = 35.0;
            }
            // Crisp horizontal shelf rail across upper corridor.
            if (std::abs(ny + 0.46) < 0.022)
            {
                r = 225.0;
                g = 225.0;
                b = 225.0;
            }

            const std::size_t off = (static_cast<std::size_t>(y) * src_w + x) * 3u;
            src[off]              = static_cast<uint8_t>(std::clamp(std::lround(r), 0L, 255L));
            src[off + 1u]         = static_cast<uint8_t>(std::clamp(std::lround(g), 0L, 255L));
            src[off + 2u]         = static_cast<uint8_t>(std::clamp(std::lround(b), 0L, 255L));
        }
    }
    return src;
}

TEST(FisheyeCameraRemapTest, MotionBlurValidationSpanAndParallelDeterminism)
{
    FisheyeRemapConfig cfg{};
    cfg.output_width              = 640u;
    cfg.output_height             = 360u;
    cfg.calib_width               = 1920u;
    cfg.calib_height              = 1080u;
    cfg.fx                        = 450.015;
    cfg.fy                        = 450.202;
    cfg.cx                        = 1003.161;
    cfg.cy                        = 595.683;
    cfg.fisheye_k                 = {-0.028212, 0.010529, -0.016584, 0.007508};
    cfg.src_width                 = 512u;
    cfg.src_height                = 512u;
    cfg.src_cutoff_rad            = 1.56;
    cfg.src_f                     = 1.0 / cfg.src_cutoff_rad;
    cfg.image_circle_radius_px    = 558.0;
    cfg.vignette_feather_px       = 24.0;
    cfg.barrel_rim_outer_px       = 640.0;
    cfg.barrel_rim_feather_px     = 20.0;
    cfg.barrel_rim_gain           = 0.25;
    cfg.natural_vignette_strength = 0.0;
    cfg.noise_stddev              = 0.0;
    cfg.motion_blur_shutter_s     = 0.0;
    cfg.motion_blur_max_px        = 48.0;

    // 1. Validation rejects out-of-range / non-finite blur parameters.
    auto expectBadBlur = [&](auto mutate) {
        FisheyeRemapConfig bad = cfg;
        mutate(bad);
        std::string err;
        EXPECT_FALSE(validateFisheyeRemapConfig(bad, err));
        EXPECT_FALSE(err.empty());
    };
    expectBadBlur([](auto &c) { c.motion_blur_shutter_s = -0.001; });
    expectBadBlur([](auto &c) { c.motion_blur_shutter_s = 0.25; });
    expectBadBlur([](auto &c) { c.motion_blur_shutter_s = std::numeric_limits<double>::quiet_NaN(); });
    expectBadBlur([](auto &c) { c.motion_blur_max_px = 0.5; });
    expectBadBlur([](auto &c) { c.motion_blur_max_px = 300.0; });
    expectBadBlur([](auto &c) { c.motion_blur_max_px = std::numeric_limits<double>::infinity(); });

    // 2. Default OFF (shutter_s == 0.0) produces bit-identical output even at large yaw_rate.
    const auto src = renderTexturedCorridorPersonSource(cfg.src_width, cfg.src_height);
    FisheyeCameraRemap r_off;
    std::string        why;
    ASSERT_TRUE(r_off.configure(cfg, why)) << why;
    EXPECT_DOUBLE_EQ(r_off.computeMotionBlurSpanPx(1.5), 0.0);

    std::vector<uint8_t> dst_off_0(640u * 360u * 3u), dst_off_spin(640u * 360u * 3u);
    ASSERT_TRUE(r_off.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst_off_0.data(), 0.0));
    ASSERT_TRUE(r_off.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst_off_spin.data(), 2.0));
    EXPECT_EQ(dst_off_0, dst_off_spin);

    // 3. Enabled shutter_s > 0.0: yaw_rate=0 and |yaw_rate| <= 1e-4 are bit-identical to disabled,
    //    and non-zero yaw_rate produces exact bit-identical parallel == sequential output with black corners preserved.
    FisheyeRemapConfig blur_cfg    = cfg;
    blur_cfg.motion_blur_shutter_s = 0.014;
    blur_cfg.motion_blur_max_px    = 48.0;

    FisheyeCameraRemap r_seq, r_par;
    ASSERT_TRUE(r_seq.configure(blur_cfg, why)) << why;
    ASSERT_TRUE(r_par.configure(blur_cfg, why)) << why;
    r_seq.setMaxThreads(1u);
    r_par.setMaxThreads(0u);

    EXPECT_DOUBLE_EQ(r_seq.computeMotionBlurSpanPx(0.0), 0.0);
    EXPECT_DOUBLE_EQ(r_seq.computeMotionBlurSpanPx(5e-5), 0.0);
    EXPECT_DOUBLE_EQ(r_seq.computeMotionBlurSpanPx(std::numeric_limits<double>::quiet_NaN()), 0.0);
    EXPECT_NEAR(r_seq.computeMotionBlurSpanPx(1.0), 0.014 * (450.015 / 3.0), 1e-9);
    EXPECT_NEAR(r_seq.computeMotionBlurSpanPx(-1.0), r_seq.computeMotionBlurSpanPx(1.0), 1e-12);
    EXPECT_DOUBLE_EQ(r_seq.computeMotionBlurSpanPx(100.0), 48.0);

    std::vector<uint8_t> dst_still(640u * 360u * 3u), dst_tiny(640u * 360u * 3u);
    ASSERT_TRUE(r_seq.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst_still.data(), 0.0));
    ASSERT_TRUE(r_seq.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst_tiny.data(), 5e-5));
    EXPECT_EQ(dst_still, dst_off_0);
    EXPECT_EQ(dst_tiny, dst_off_0);

    std::vector<uint8_t> dst_seq(640u * 360u * 3u), dst_par(640u * 360u * 3u), dst_neg(640u * 360u * 3u);
    ASSERT_TRUE(r_seq.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst_seq.data(), 1.0));
    ASSERT_TRUE(r_par.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst_par.data(), 1.0));
    ASSERT_TRUE(r_seq.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst_neg.data(), -1.0));
    EXPECT_EQ(dst_seq, dst_par) << "motion blur parallel vs sequential must be bit-identical";
    EXPECT_EQ(dst_seq, dst_neg) << "symmetric horizontal blur must be invariant to yaw sign";
    EXPECT_NE(dst_seq, dst_still);

    // Out-of-aperture corners must stay pure black (0) even with motion blur active.
    EXPECT_EQ(dst_seq[0], 0u);
    EXPECT_EQ(dst_seq[(180u * 640u + 0u) * 3u], 0u);
    EXPECT_EQ(dst_seq[(180u * 640u + 639u) * 3u], 0u);
    EXPECT_EQ(dst_seq[(10u * 640u + 10u) * 3u], 0u);
}

TEST(FisheyeCameraRemapTest, MotionBlurYawTurnSharpnessDropMatchesHardwareBand)
{
    // Calibrate smart_cart_1230 front camera_4 rotational motion blur at 1.0 rad/s against
    // the measured hardware -23%..-49% Laplacian sharpness drop band (target -25%..-45%).
    constexpr double kCalibratedShutterS = 0.0080;

    for (const auto [out_w, out_h, src_n] :
         {std::tuple<uint32_t, uint32_t, uint32_t>{640u, 360u, 512u},
          std::tuple<uint32_t, uint32_t, uint32_t>{1920u, 1080u, 1024u}})
    {
        FisheyeRemapConfig cfg{};
        cfg.output_width              = out_w;
        cfg.output_height             = out_h;
        cfg.calib_width               = 1920u;
        cfg.calib_height              = 1080u;
        cfg.fx                        = 450.015;
        cfg.fy                        = 450.202;
        cfg.cx                        = 1003.161;
        cfg.cy                        = 595.683;
        cfg.fisheye_k                 = {-0.028212, 0.010529, -0.016584, 0.007508};
        cfg.src_width                 = src_n;
        cfg.src_height                = src_n;
        cfg.src_cutoff_rad            = 1.56;
        cfg.src_f                     = 1.0 / cfg.src_cutoff_rad;
        cfg.image_circle_radius_px    = 558.0;
        cfg.vignette_feather_px       = 24.0;
        cfg.barrel_rim_outer_px       = 640.0;
        cfg.barrel_rim_feather_px     = 20.0;
        cfg.barrel_rim_gain           = 0.25;
        cfg.natural_vignette_strength = 0.0;
        cfg.noise_stddev              = 0.0;
        cfg.motion_blur_shutter_s     = kCalibratedShutterS;
        cfg.motion_blur_max_px        = 48.0;

        FisheyeCameraRemap r_seq, r_par;
        std::string        why;
        ASSERT_TRUE(r_seq.configure(cfg, why)) << why;
        ASSERT_TRUE(r_par.configure(cfg, why)) << why;
        r_seq.setMaxThreads(1u);
        r_par.setMaxThreads(0u);

        const auto           src = renderTexturedCorridorPersonSource(src_n, src_n);
        const std::size_t    n_b = static_cast<std::size_t>(out_w) * out_h * 3u;
        std::vector<uint8_t> dst_still(n_b), dst_turn_seq(n_b), dst_turn_par(n_b);

        ASSERT_TRUE(r_seq.remapRgb8(src.data(), src_n, src_n, dst_still.data(), 0.0));
        ASSERT_TRUE(r_seq.remapRgb8(src.data(), src_n, src_n, dst_turn_seq.data(), 1.0));
        ASSERT_TRUE(r_par.remapRgb8(src.data(), src_n, src_n, dst_turn_par.data(), 1.0));
        EXPECT_EQ(dst_turn_seq, dst_turn_par) << out_w << "x" << out_h << " parallel != sequential";

        const double scale_x  = static_cast<double>(out_w) / 1920.0;
        const double inner_r  = 500.0 * scale_x;
        const double var_0    = computeActiveLaplacianVariance(
            dst_still, out_w, out_h, r_seq.scaledIntrinsics().cx, r_seq.scaledIntrinsics().cy, inner_r);
        const double var_turn = computeActiveLaplacianVariance(
            dst_turn_seq, out_w, out_h, r_seq.scaledIntrinsics().cx, r_seq.scaledIntrinsics().cy, inner_r);
        ASSERT_GT(var_0, 1.0);
        const double drop_pct = 100.0 * (var_turn - var_0) / var_0;
        std::printf("[MOTION_BLUR_CAL] %ux%u shutter=%.4fs blur_px=%.2f lap_var_still=%.3f lap_var_turn=%.3f drop=%.2f%%\n",
                    out_w, out_h, kCalibratedShutterS, r_seq.computeMotionBlurSpanPx(1.0), var_0, var_turn, drop_pct);
        EXPECT_LE(drop_pct, -25.0) << out_w << "x" << out_h << " drop_pct=" << drop_pct;
        EXPECT_GE(drop_pct, -45.0) << out_w << "x" << out_h << " drop_pct=" << drop_pct;
    }
}

TEST(FisheyeCameraRemapTest, Measured1230LensShifted760PxCircleAndExactRowProjection)
{
    FisheyeRemapConfig cfg{};
    cfg.lens_kind                 = CameraLensKind::Fisheye;
    cfg.src_projection            = SourceProjection::Equidistant;
    cfg.output_width              = 1920u;
    cfg.output_height             = 1080u;
    cfg.calib_width               = 1920u;
    cfg.calib_height              = 1080u;
    cfg.fx                        = 564.662;
    cfg.fy                        = 564.662;
    cfg.cx                        = 1032.432;
    cfg.cy                        = 579.88;
    cfg.fisheye_k                 = {-0.056, 0.0, 0.0, 0.0};
    cfg.src_width                 = 1408u;
    cfg.src_height                = 1408u;
    cfg.src_cutoff_rad            = 1.66;
    cfg.src_f                     = 1.0 / cfg.src_cutoff_rad;
    cfg.image_circle_radius_px    = 760.0;
    cfg.image_circle_cx_px        = 1025.0;
    cfg.image_circle_cy_px        = 579.0;
    cfg.vignette_feather_px       = 26.0;
    cfg.barrel_rim_outer_px       = 0.0;
    cfg.barrel_rim_gain           = 0.0;
    cfg.natural_vignette_strength = 0.0;
    cfg.noise_stddev              = 0.0;

    FisheyeCameraRemap remap;
    std::string        why;
    ASSERT_TRUE(remap.configure(cfg, why)) << why;

    // Remap a uniform bright source (RGB=200) to verify the exact shifted 760 px picture circle
    // centered at (1025, 579) with no barrel ring inside and no hard clip past 89 deg on the left.
    const std::vector<uint8_t> src(static_cast<std::size_t>(cfg.src_width) * cfg.src_height * 3u, 200u);
    std::vector<uint8_t>       dst(static_cast<std::size_t>(cfg.output_width) * cfg.output_height * 3u, 0u);
    ASSERT_TRUE(remap.remapRgb8(src.data(), cfg.src_width, cfg.src_height, dst.data()));

    auto pxR = [&](int u, int v) -> uint8_t {
        return dst[(static_cast<std::size_t>(v) * cfg.output_width + static_cast<std::size_t>(u)) * 3u];
    };

    // Inside 760 px circle on left and right of circle center (1025, 579): full 200 (no barrel dip!).
    // Left edge at u = 1025 - 740 = 285 is 747.4 px from optical center (1032.432) and > 87.5 deg;
    // at u = 1025 - 758 = 267 (r_opt = 765.4 px -> theta = 90.1 deg!) it is still active and smooth!
    EXPECT_EQ(pxR(1025, 579), 200u);
    EXPECT_EQ(pxR(1025 - 740, 579), 200u);
    EXPECT_EQ(pxR(1025 + 740, 579), 200u);
    EXPECT_GT(pxR(1025 - 758, 579), 80u);
    EXPECT_GT(pxR(1025 + 758, 579), 80u);
    // Outside 760 + 13 = 773 px on both left and right of (1025, 579): masked to 0.
    EXPECT_EQ(pxR(1025 - 780, 579), 0u);
    EXPECT_EQ(pxR(1025 + 780, 579), 0u);

    // Verify Smart-Cart's exact 1.70 m person head/feet pixel rows (base_R_opt & t_cam).
    const double R[3][3] = {
        {-0.009119, 0.766271, 0.642459},
        {-0.999738, 0.006499, -0.021941},
        {-0.020988, -0.642479, 0.766011},
    };
    const double t[3] = {0.413114, -0.049176, 0.165668};
    auto         projV = [&](double x_b, double z_b) -> double {
        const double dx = x_b - t[0];
        const double dy = 0.0 - t[1];
        const double dz = z_b - t[2];
        const double xo = R[0][0] * dx + R[1][0] * dy + R[2][0] * dz;
        const double yo = R[0][1] * dx + R[1][1] * dy + R[2][1] * dz;
        const double zo = R[0][2] * dx + R[1][2] * dy + R[2][2] * dz;
        double       u = 0.0, v = 0.0;
        EXPECT_TRUE(remap.lensModel().project(xo, yo, zo, u, v));
        return v;
    };
    EXPECT_NEAR(projV(1.0, 1.70), 393.0, 1.5);
    EXPECT_NEAR(projV(2.0, 1.70), 639.0, 1.5);
    EXPECT_NEAR(projV(2.5, 1.70), 714.0, 1.5);
    EXPECT_GT(projV(1.0, 0.0), 1080.0);
    EXPECT_GT(projV(2.0, 0.0), 1080.0);
    EXPECT_GT(projV(2.5, 0.0), 1080.0);
    EXPECT_LT(projV(3.4, 0.0), 1080.0);
}

}  // namespace
}  // namespace gazebo_sim
