#include <gazebo_sim_policy/StereoDepthNoiseModel.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace
{
using gazebo_sim::StereoDepthNoiseConfig;
using gazebo_sim::StereoPinholeIntrinsics;
using gazebo_sim::StereoPointXYZRGB;
using gazebo_sim::alignDepthMmToColor;
using gazebo_sim::applyStereoDepthNoiseToMm;
using gazebo_sim::buildPointCloudFromDepthMm;
using gazebo_sim::packRgb8;
using gazebo_sim::stereoDepthSigmaM;

TEST(StereoDepthNoiseModel, RejectsInvalidConfig)
{
    std::string why;
    StereoDepthNoiseConfig bad{};
    bad.baseline_m = 0.0;
    EXPECT_FALSE(bad.validate(why));

    bad = StereoDepthNoiseConfig{};
    bad.focal_length_px = -10.0;
    EXPECT_FALSE(bad.validate(why));

    bad = StereoDepthNoiseConfig{};
    bad.min_depth_m = 5.0;
    bad.max_depth_m = 4.0;
    EXPECT_FALSE(bad.validate(why));

    bad = StereoDepthNoiseConfig{};
    bad.subpixel_rms_px = -0.1;
    EXPECT_FALSE(bad.validate(why));
}

TEST(StereoDepthNoiseModel, MatchesIntelD455UnderTwoPercentAtFourMetres)
{
    // Intel RealSense D455: B = 95 mm, subpixel RMS = 0.08 px, 848x480 BKM fx = 446.80 px.
    StereoDepthNoiseConfig cfg{};
    std::string why;
    ASSERT_TRUE(cfg.validate(why)) << why;

    const double s1 = stereoDepthSigmaM(cfg, 1.0);
    const double s2 = stereoDepthSigmaM(cfg, 2.0);
    const double s4 = stereoDepthSigmaM(cfg, 4.0);

    EXPECT_NEAR(s1, 0.00195, 0.0001);
    EXPECT_NEAR(s2, 0.00755, 0.0002);
    EXPECT_NEAR(s4, 0.03016, 0.0005);
    EXPECT_LT(s4 / 4.0, 0.02);  // Intel datasheet: < 2% RMS at 4 m.
    EXPECT_NEAR(s4 / s2, 4.0, 0.05);
}

TEST(StereoDepthNoiseModel, MonteCarloNoiseGrowsQuadraticallyWithDistance)
{
    StereoDepthNoiseConfig cfg{};
    cfg.floor_noise_std_m = 0.0;
    cfg.min_depth_m       = 0.35;
    cfg.max_depth_m       = 6.0;

    constexpr std::size_t kSamples = 20000u;
    std::vector<float> raw1(kSamples, 1.0f);
    std::vector<float> raw4(kSamples, 4.0f);
    std::vector<uint16_t> out1, out4;
    std::mt19937 rng1(12345u);
    std::mt19937 rng4(67890u);
    std::string why;

    ASSERT_TRUE(applyStereoDepthNoiseToMm(raw1.data(), raw1.size(), cfg, &rng1, out1, why)) << why;
    ASSERT_TRUE(applyStereoDepthNoiseToMm(raw4.data(), raw4.size(), cfg, &rng4, out4, why)) << why;

    auto sampleStdM = [](const std::vector<uint16_t> &mm) {
        double mean = 0.0;
        std::size_t n = 0;
        for (uint16_t v : mm)
        {
            if (v == 0u) continue;
            mean += static_cast<double>(v) * 0.001;
            ++n;
        }
        mean /= static_cast<double>(n);
        double var = 0.0;
        for (uint16_t v : mm)
        {
            if (v == 0u) continue;
            const double d = static_cast<double>(v) * 0.001 - mean;
            var += d * d;
        }
        return std::sqrt(var / static_cast<double>(n));
    };

    const double std1 = sampleStdM(out1);
    const double std4 = sampleStdM(out4);
    EXPECT_NEAR(std1, stereoDepthSigmaM(cfg, 1.0), 0.00025);
    EXPECT_NEAR(std4, stereoDepthSigmaM(cfg, 4.0), 0.0015);
    EXPECT_NEAR(std4 / std1, 16.0, 1.5);
}

TEST(StereoDepthNoiseModel, InvalidatesOutOfRangeAndNonFinitePixels)
{
    StereoDepthNoiseConfig cfg{};
    const float raw[] = {
        0.10f,
        0.34f,
        1.50f,
        6.50f,
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
    };
    std::vector<uint16_t> out;
    std::string why;
    ASSERT_TRUE(applyStereoDepthNoiseToMm(raw, 6u, cfg, nullptr, out, why)) << why;
    ASSERT_EQ(out.size(), 6u);
    EXPECT_EQ(out[0], 0u);
    EXPECT_EQ(out[1], 0u);
    EXPECT_EQ(out[2], 1500u);
    EXPECT_EQ(out[3], 0u);
    EXPECT_EQ(out[4], 0u);
    EXPECT_EQ(out[5], 0u);
}

TEST(StereoDepthNoiseModel, AlignsDepthToColorWithD455BaselineOffsetAndZBuffer)
{
    StereoPinholeIntrinsics intr{100u, 80u, 400.0, 400.0, 50.0, 40.0};
    std::vector<uint16_t> depth(100u * 80u, 0u);
    // Point directly in front of RGB lens at Z = 2.0 m sits at X_d = +0.059 m in depth optical frame:
    // u_d = cx + fx * 0.059 / 2.0 = 50 + 11.8 = 62 -> projects onto color center (50, 40).
    depth[40u * 100u + 62u] = 2000u;

    std::vector<uint16_t> aligned;
    std::string why;
    ASSERT_TRUE(alignDepthMmToColor(depth, intr, intr, {-0.059, 0.0, 0.0}, aligned, why)) << why;
    EXPECT_EQ(aligned[40u * 100u + 50u], 2000u);
    EXPECT_EQ(aligned[40u * 100u + 62u], 0u);
}

TEST(StereoDepthNoiseModel, BuildsColoredPointCloudWithStereoNoise)
{
    StereoPinholeIntrinsics intr{4u, 4u, 400.0, 400.0, 2.0, 2.0};
    std::vector<uint16_t> depth(16u, 0u);
    depth[2u * 4u + 2u] = 2500u;
    std::vector<uint8_t> rgb(16u * 3u, 0u);
    rgb[(2u * 4u + 2u) * 3u + 0u] = 12u;
    rgb[(2u * 4u + 2u) * 3u + 1u] = 34u;
    rgb[(2u * 4u + 2u) * 3u + 2u] = 56u;

    std::vector<StereoPointXYZRGB> pts;
    std::string why;
    ASSERT_TRUE(buildPointCloudFromDepthMm(depth, intr, rgb.data(), intr, {0.0, 0.0, 0.0}, true, pts, why)) << why;
    ASSERT_EQ(pts.size(), 1u);
    EXPECT_NEAR(pts[0].x, 0.0f, 1e-5f);
    EXPECT_NEAR(pts[0].y, 0.0f, 1e-5f);
    EXPECT_NEAR(pts[0].z, 2.5f, 1e-5f);
    EXPECT_EQ(pts[0].rgb_packed, packRgb8(12u, 34u, 56u));
}

TEST(StereoDepthNoiseModel, Depth2DFlyingPixelsEdgeDropoutAndFarDropoutAreDefaultSafeAndPhysical)
{
    constexpr uint32_t kW = 40u;
    constexpr uint32_t kH = 30u;
    // Left half foreground box at 1.2 m, right half background wall at 4.5 m (sharp 3.3 m edge at col 19/20).
    std::vector<float> raw(kW * kH, 4.5f);
    for (uint32_t r = 0; r < kH; ++r)
    {
        for (uint32_t c = 0; c < kW / 2u; ++c) raw[r * kW + c] = 1.2f;
    }

    // Default config (2D edge/far artifacts off): bit-identical to 1D applyStereoDepthNoiseToMm.
    StereoDepthNoiseConfig base_cfg{};
    std::vector<uint16_t>  out_1d, out_2d;
    std::mt19937           rng_a(555u), rng_b(555u);
    std::string            why;
    ASSERT_TRUE(gazebo_sim::applyStereoDepthNoiseToMm(raw.data(), raw.size(), base_cfg, &rng_a, out_1d, why)) << why;
    ASSERT_TRUE(gazebo_sim::applyStereoDepthNoise2DToMm(raw.data(), kW, kH, base_cfg, &rng_b, out_2d, why)) << why;
    EXPECT_EQ(out_1d, out_2d);

    // Enable flying pixels + edge dropout with zero base noise so interior stays exact and edge shows artifacts.
    StereoDepthNoiseConfig edge_cfg{};
    edge_cfg.subpixel_rms_px        = 0.0;
    edge_cfg.floor_noise_std_m      = 0.0;
    edge_cfg.edge_jump_m            = 0.20;
    edge_cfg.edge_dropout_prob      = 0.35;
    edge_cfg.edge_flying_pixel_prob = 0.55;
    edge_cfg.far_dropout_prob       = 0.25;
    ASSERT_TRUE(edge_cfg.validate(why)) << why;

    std::mt19937          rng_e(777u);
    std::vector<uint16_t> out_edge;
    ASSERT_TRUE(gazebo_sim::applyStereoDepthNoise2DToMm(raw.data(), kW, kH, edge_cfg, &rng_e, out_edge, why)) << why;

    int edge_drops   = 0;
    int edge_flying  = 0;
    int fg_interior  = 0;
    int fg_drops     = 0;
    int bg_drops     = 0;
    for (uint32_t r = 0; r < kH; ++r)
    {
        for (uint32_t c = 0; c < kW; ++c)
        {
            const uint16_t mm = out_edge[r * kW + c];
            if (c == kW / 2u - 1u)
            {
                if (mm == 0u) ++edge_drops;
                else if (mm > 1300u && mm < 4400u) ++edge_flying;
            }
            else if (c < kW / 2u - 2u)
            {
                ++fg_interior;
                if (mm == 0u) ++fg_drops;
                else EXPECT_EQ(mm, 1200u);
            }
            else if (c > kW / 2u + 1u)
            {
                if (mm == 0u) ++bg_drops;
            }
        }
    }
    EXPECT_GT(edge_drops, 3);
    EXPECT_GT(edge_flying, 5);
    // Far-range dropout scales quadratically with Z^2: 4.5 m background drops much more often than 1.2 m foreground.
    EXPECT_GT(bg_drops, fg_drops * 3 + 5);

    // Invalid configs fail validation cleanly.
    StereoDepthNoiseConfig bad = edge_cfg;
    bad.edge_flying_pixel_prob = 1.2;
    EXPECT_FALSE(bad.validate(why));
    bad = edge_cfg;
    bad.far_dropout_prob = -0.1;
    EXPECT_FALSE(bad.validate(why));
    bad = edge_cfg;
    bad.edge_noise_std_m = -0.01;
    EXPECT_FALSE(bad.validate(why));
    bad = edge_cfg;
    bad.glare_dropout_prob = 1.1;
    EXPECT_FALSE(bad.validate(why));
}

TEST(StereoDepthNoiseModel, Depth2DEdgeScatterAndGlareDropoutMatchCpuRealismParity)
{
    constexpr uint32_t kW = 40u;
    constexpr uint32_t kH = 30u;
    std::vector<float> raw(kW * kH, 4.0f);
    for (uint32_t r = 0; r < kH; ++r)
    {
        for (uint32_t c = 0; c < kW / 2u; ++c) raw[r * kW + c] = 1.5f;
    }

    // Only edge_noise_std_m enabled (zero base noise): interior stays exact, BOTH sides of edge scatter.
    StereoDepthNoiseConfig cfg{};
    cfg.subpixel_rms_px   = 0.0;
    cfg.floor_noise_std_m = 0.0;
    cfg.edge_jump_m       = 0.15;
    cfg.edge_noise_std_m  = 0.035;
    std::string why;
    ASSERT_TRUE(cfg.validate(why)) << why;

    std::mt19937          rng(2026u);
    std::vector<uint16_t> out;
    ASSERT_TRUE(gazebo_sim::applyStereoDepthNoise2DToMm(raw.data(), kW, kH, cfg, &rng, out, why)) << why;

    int edge_scattered = 0;
    for (uint32_t r = 0; r < kH; ++r)
    {
        for (uint32_t c = 0; c < kW; ++c)
        {
            const uint16_t mm = out[r * kW + c];
            if (c == kW / 2u - 1u)
            {
                if (mm != 1500u) ++edge_scattered;
            }
            else if (c == kW / 2u)
            {
                if (mm != 4000u) ++edge_scattered;
            }
            else if (c < kW / 2u - 1u)
            {
                EXPECT_EQ(mm, 1500u);
            }
            else
            {
                EXPECT_EQ(mm, 4000u);
            }
        }
    }
    EXPECT_GT(edge_scattered, 40);

    // Glare dropout drops uniform fraction across flat surface.
    StereoDepthNoiseConfig glare_cfg{};
    glare_cfg.subpixel_rms_px    = 0.0;
    glare_cfg.floor_noise_std_m  = 0.0;
    glare_cfg.glare_dropout_prob = 0.10;
    std::mt19937          rng_g(3030u);
    std::vector<uint16_t> out_g;
    ASSERT_TRUE(gazebo_sim::applyStereoDepthNoise2DToMm(raw.data(), kW, kH, glare_cfg, &rng_g, out_g, why)) << why;
    int drops = 0;
    for (uint16_t mm : out_g)
    {
        if (mm == 0u) ++drops;
    }
    const double drop_frac = static_cast<double>(drops) / static_cast<double>(out_g.size());
    EXPECT_NEAR(drop_frac, 0.10, 0.03);
}

}  // namespace
