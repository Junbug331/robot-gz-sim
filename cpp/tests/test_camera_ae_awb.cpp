#include <gazebo_sim_policy/CameraAutoExposureAwb.h>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

std::vector<uint8_t> makeSyntheticFrame(uint32_t w, uint32_t h,
                                        uint8_t bg_r, uint8_t bg_g, uint8_t bg_b,
                                        bool with_bright_lamp,
                                        bool with_black_border = true)
{
    std::vector<uint8_t> img(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 3u, 0u);
    for (uint32_t y = 0u; y < h; ++y)
    {
        for (uint32_t x = 0u; x < w; ++x)
        {
            const std::size_t off = (static_cast<std::size_t>(y) * w + x) * 3u;
            if (with_black_border && (x < 8u || x >= w - 8u))
            {
                img[off + 0u] = 0u;
                img[off + 1u] = 0u;
                img[off + 2u] = 0u;
                continue;
            }
            img[off + 0u] = bg_r;
            img[off + 1u] = bg_g;
            img[off + 2u] = bg_b;
        }
    }
    if (with_bright_lamp)
    {
        // Bright ceiling LED panel occupying ~1.6% of active pixels in upper center.
        for (uint32_t y = 8u; y < 24u; ++y)
        {
            for (uint32_t x = w / 2u - 16u; x < w / 2u + 16u; ++x)
            {
                const std::size_t off = (static_cast<std::size_t>(y) * w + x) * 3u;
                img[off + 0u] = 255u;
                img[off + 1u] = 255u;
                img[off + 2u] = 255u;
            }
        }
    }
    return img;
}

TEST(CameraAutoExposureAwbTest, DisabledDefaultIsBitIdenticalNoOp)
{
    CameraAutoExposureAwb mod;
    EXPECT_FALSE(mod.enabled());

    auto frame = makeSyntheticFrame(160u, 120u, 140u, 140u, 140u, true);
    const auto before = frame;
    EXPECT_FALSE(mod.processRgb8(frame.data(), 160u, 120u, 0.1));
    EXPECT_EQ(frame, before);
}

TEST(CameraAutoExposureAwbTest, LoadsShippedYamlAndRejectsMalformedConfigs)
{
    CameraAutoExposureAwbConfig cfg{};
    std::string                 why;
    ASSERT_TRUE(loadCameraAutoExposureAwbConfigFile(CAMERA4_AE_AWB_YAML_PATH, cfg, why)) << why;
    EXPECT_TRUE(cfg.enabled);
    EXPECT_GT(cfg.base_r_gain / cfg.base_b_gain, cfg.cool_r_gain / cfg.cool_b_gain);
    EXPECT_GT(cfg.awb_tau_s, 0.04);
    EXPECT_LT(cfg.awb_tau_s, 0.20);

    // Nonexistent file fails closed.
    EXPECT_FALSE(loadCameraAutoExposureAwbConfigFile("/nonexistent/camera4_ae_awb.yaml", cfg, why));

    // Invalid config parameters fail closed.
    CameraAutoExposureAwbConfig bad = cfg;
    bad.highlight_full_frac = bad.highlight_baseline_frac;
    EXPECT_FALSE(validateCameraAutoExposureAwbConfig(bad, why));

    bad = cfg;
    bad.target_luma = 0.0;
    EXPECT_FALSE(validateCameraAutoExposureAwbConfig(bad, why));

    bad = cfg;
    bad.cool_b_gain = -1.0;
    EXPECT_FALSE(validateCameraAutoExposureAwbConfig(bad, why));
}

TEST(CameraAutoExposureAwbTest, SteadyNoLampStretchStaysFlatAndLampUncoverShiftsRbInRealSpread)
{
    CameraAutoExposureAwbConfig cfg{};
    std::string                 why;
    ASSERT_TRUE(loadCameraAutoExposureAwbConfigFile(CAMERA4_AE_AWB_YAML_PATH, cfg, why)) << why;
    cfg.sample_stride_px = 2u;

    CameraAutoExposureAwb mod;
    ASSERT_TRUE(mod.configure(cfg, why)) << why;

    // 1. Steady no-lamp scene over 60 frames (2.0 s @ 30 Hz): output must stay completely flat
    //    and black fisheye mask borders must remain pure black (0, 0, 0).
    constexpr uint32_t kW = 160u;
    constexpr uint32_t kH = 120u;
    double             rb_first = 0.0;
    double             rb_min   = 1e9;
    double             rb_max   = 0.0;
    for (int f = 0; f < 60; ++f)
    {
        auto img = makeSyntheticFrame(kW, kH, 140u, 140u, 140u, false, true);
        ASSERT_TRUE(mod.processRgb8(img.data(), kW, kH, f / 30.0));
        // Border pixel stays pure black even with veiling glare enabled.
        EXPECT_EQ(img[0u], 0u);
        EXPECT_EQ(img[1u], 0u);
        EXPECT_EQ(img[2u], 0u);

        const std::size_t mid = (static_cast<std::size_t>(kH / 2u) * kW + kW / 2u) * 3u;
        const double      rb  = static_cast<double>(img[mid + 0u]) / std::max<double>(1.0, img[mid + 2u]);
        if (f == 0) rb_first = rb;
        rb_min = std::min(rb_min, rb);
        rb_max = std::max(rb_max, rb);
    }
    EXPECT_LT((rb_max - rb_min) / rb_first, 0.005);
    EXPECT_GT(rb_first, 1.10);

    // 2. Ceiling lamp uncovers at t = 2.0 s: pixel-driven AWB shifts R/B down within 0.10-0.26 s
    //    by -7% to -25%, matching real 094225Z recording, and shifts dark near-gray fabric from
    //    R > B (warm red-purple hue) to B > R (cool blue hue).
    double rb_after_0p17s = 0.0;
    double rb_settled     = 0.0;
    for (int f = 60; f < 90; ++f)
    {
        auto img = makeSyntheticFrame(kW, kH, 140u, 140u, 140u, true, true);
        // Embed dark near-gray jeans patch (R=106, G=92, B=108) at (x=40, y=80).
        const std::size_t joff = (80u * kW + 40u) * 3u;
        img[joff + 0u]         = 106u;
        img[joff + 1u]         = 92u;
        img[joff + 2u]         = 108u;

        ASSERT_TRUE(mod.processRgb8(img.data(), kW, kH, f / 30.0));
        EXPECT_EQ(img[0u], 0u);

        const std::size_t mid = (static_cast<std::size_t>(kH / 2u) * kW + kW / 2u) * 3u;
        const double      rb  = static_cast<double>(img[mid + 0u]) / std::max<double>(1.0, img[mid + 2u]);
        if (f == 65) rb_after_0p17s = rb;  // +0.167 s after lamp uncover
        if (f == 89)
        {
            rb_settled = rb;
            // Under cool AWB, dark near-gray jeans flip from R > B to B > R (hue jump to blue).
            EXPECT_GT(img[joff + 2u], img[joff + 0u]);
        }
    }
    const double drop_0p17 = (rb_first - rb_after_0p17s) / rb_first;
    const double drop_full = (rb_first - rb_settled) / rb_first;
    EXPECT_GT(drop_0p17, 0.06);
    EXPECT_GT(drop_full, 0.12);
    EXPECT_LT(drop_full, 0.25);

    // 3. Lamp leaves view again: AWB recovers smoothly back toward warm room balance.
    double rb_recovered = 0.0;
    for (int f = 90; f < 135; ++f)
    {
        auto img = makeSyntheticFrame(kW, kH, 140u, 140u, 140u, false, true);
        ASSERT_TRUE(mod.processRgb8(img.data(), kW, kH, f / 30.0));
        if (f == 134)
        {
            const std::size_t mid = (static_cast<std::size_t>(kH / 2u) * kW + kW / 2u) * 3u;
            rb_recovered = static_cast<double>(img[mid + 0u]) / std::max<double>(1.0, img[mid + 2u]);
        }
    }
    EXPECT_NEAR(rb_recovered, rb_first, 0.02);

    // 4. Reset restores clean deterministic initial state.
    mod.reset();
    auto img_r = makeSyntheticFrame(kW, kH, 140u, 140u, 140u, false, true);
    ASSERT_TRUE(mod.processRgb8(img_r.data(), kW, kH, 0.0));
    const std::size_t mid = (static_cast<std::size_t>(kH / 2u) * kW + kW / 2u) * 3u;
    const double      rb_r = static_cast<double>(img_r[mid + 0u]) / std::max<double>(1.0, img_r[mid + 2u]);
    EXPECT_NEAR(rb_r, rb_first, 1e-6);
}

TEST(CameraAutoExposureAwbTest, CorridorGlassDoor1228PresetLoadsAndReproducesCoolDaylightShift)
{
    std::string corridor_path(CAMERA4_AE_AWB_YAML_PATH);
    const auto  slash = corridor_path.find_last_of('/');
    ASSERT_NE(slash, std::string::npos);
    corridor_path.replace(slash + 1u, std::string::npos, "camera4_ae_awb_corridor_glass_1228.yaml");

    CameraAutoExposureAwbConfig cfg{};
    std::string                 why;
    ASSERT_TRUE(loadCameraAutoExposureAwbConfigFile(corridor_path, cfg, why)) << why;
    EXPECT_TRUE(cfg.enabled);
    EXPECT_NEAR(cfg.target_luma, 111.0, 2.0);
    EXPECT_NEAR(cfg.cool_r_gain / cfg.cool_b_gain, 0.826, 0.02);
    EXPECT_NEAR(cfg.base_r_gain / cfg.base_b_gain, 1.150, 0.02);
    EXPECT_NEAR(cfg.veiling_glare_max_lift, 18.0, 0.5);
    EXPECT_NEAR(cfg.sensor_noise_std_luma, 2.2, 0.2);

    CameraAutoExposureAwb mod;
    ASSERT_TRUE(mod.configure(cfg, why)) << why;
    auto img = makeSyntheticFrame(120u, 80u, 110u, 110u, 110u, false, true);
    ASSERT_TRUE(mod.processRgb8(img.data(), 120u, 80u, 0.0));
    // Pure black fisheye border must remain pure black even with CMOS noise enabled.
    EXPECT_EQ(img[0u], 0u);
    EXPECT_EQ(img[1u], 0u);
    EXPECT_EQ(img[2u], 0u);
    // Active region has realistic non-zero pixel variance around ~2.2 luma std.
    double sum = 0.0, sum_sq = 0.0;
    int    cnt = 0;
    for (uint32_t y = 20u; y < 60u; ++y)
    {
        for (uint32_t x = 30u; x < 90u; ++x)
        {
            const std::size_t off = (static_cast<std::size_t>(y) * 120u + x) * 3u;
            const double      g   = static_cast<double>(img[off + 1u]);
            sum    += g;
            sum_sq += g * g;
            ++cnt;
        }
    }
    const double mean = sum / cnt;
    const double std_g = std::sqrt(std::max(0.0, sum_sq / cnt - mean * mean));
    EXPECT_GT(std_g, 1.5);
    EXPECT_LT(std_g, 3.2);
}

TEST(CameraAutoExposureAwbTest, GrayWorldAwbDrift1230DriftsAcrossWarmCoolScenesAtFixedExposure)
{
    std::string drift_path(CAMERA4_AE_AWB_YAML_PATH);
    const auto  slash = drift_path.find_last_of('/');
    ASSERT_NE(slash, std::string::npos);
    drift_path.replace(slash + 1u, std::string::npos, "camera4_awb_drift_1230.yaml");

    CameraAutoExposureAwbConfig cfg{};
    std::string                 why;
    ASSERT_TRUE(loadCameraAutoExposureAwbConfigFile(drift_path, cfg, why)) << why;
    EXPECT_TRUE(cfg.enabled);
    EXPECT_NEAR(cfg.ae_min_gain, 1.0, 1e-6);
    EXPECT_NEAR(cfg.ae_max_gain, 1.0, 1e-6);
    EXPECT_GT(cfg.awb_gray_world_weight, 0.5);
    EXPECT_GE(cfg.awb_tau_s, 1.0);
    EXPECT_LE(cfg.awb_tau_s, 3.0);

    CameraAutoExposureAwb mod;
    ASSERT_TRUE(mod.configure(cfg, why)) << why;
    // Cool blueish scene -> gray-world boosts R/B above 1.0
    for (int f = 0; f < 90; ++f)
    {
        auto img = makeSyntheticFrame(120u, 80u, 85u, 110u, 150u, false, true);
        ASSERT_TRUE(mod.processRgb8(img.data(), 120u, 80u, f / 30.0));
    }
    const double rb_cool_scene = mod.rGain() / mod.bGain();
    EXPECT_NEAR(mod.aeGain(), 1.0, 1e-6);
    EXPECT_GT(rb_cool_scene, 1.15);

    // Warm brownish scene -> gray-world drifts smoothly down over ~1.8 s to R/B < 0.88
    double rb_mid = 0.0;
    for (int f = 90; f < 240; ++f)
    {
        auto img = makeSyntheticFrame(120u, 80u, 150u, 110u, 85u, false, true);
        ASSERT_TRUE(mod.processRgb8(img.data(), 120u, 80u, f / 30.0));
        if (f == 120) rb_mid = mod.rGain() / mod.bGain();
    }
    const double rb_warm_scene = mod.rGain() / mod.bGain();
    EXPECT_NEAR(mod.aeGain(), 1.0, 1e-6);
    EXPECT_LT(rb_warm_scene, 0.88);
    EXPECT_GT(rb_cool_scene - rb_warm_scene, 0.30);
    EXPECT_GT(rb_mid, rb_warm_scene + 0.05);  // Slow tau=1.8 s drift, not instant snap
    EXPECT_LT(rb_mid, rb_cool_scene - 0.05);

    // Companion fixed 4600K preset keeps R/B constant at 1.00 across identical warm/cool scenes
    std::string fixed_path(CAMERA4_AE_AWB_YAML_PATH);
    fixed_path.replace(slash + 1u, std::string::npos, "camera4_fixed_4600k_1230.yaml");
    CameraAutoExposureAwbConfig fcfg{};
    ASSERT_TRUE(loadCameraAutoExposureAwbConfigFile(fixed_path, fcfg, why)) << why;
    EXPECT_NEAR(fcfg.awb_gray_world_weight, 0.0, 1e-9);
    CameraAutoExposureAwb fmod;
    ASSERT_TRUE(fmod.configure(fcfg, why)) << why;
    for (int f = 0; f < 60; ++f)
    {
        auto img = makeSyntheticFrame(120u, 80u, 150u, 110u, 85u, false, true);
        ASSERT_TRUE(fmod.processRgb8(img.data(), 120u, 80u, f / 30.0));
    }
    EXPECT_NEAR(fmod.rGain() / fmod.bGain(), 1.0, 1e-6);
}

}  // namespace
}  // namespace gazebo_sim
