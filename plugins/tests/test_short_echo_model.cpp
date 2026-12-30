#include <gazebo_sim_policy/SweptLidarGhostModel.h>
#include <gazebo_sim_policy/SweptLidarShortEcho.h>

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <string>
#include <vector>

namespace gazebo_sim
{
namespace
{

SweptLidarNoiseConfig makeLifter1229ShortEchoCfg()
{
    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m                      = 0.05;
    cfg.max_range_m                      = 25.0;
    cfg.normal_intensity                 = 11300.0f;
    cfg.short_echo_offset_m              = 1.610;
    cfg.short_echo_offset_std_m          = 0.006;
    cfg.short_echo_unit_offset_std_m     = 0.008;
    cfg.short_echo_min_range_m           = 2.75;
    cfg.short_echo_diffuse_prob          = 0.0038;
    cfg.short_echo_specular_prob         = 0.985;
    cfg.short_echo_specular_half_deg     = 1.12;
    cfg.short_echo_specular_slope_deg    = 0.14;
    cfg.short_echo_specular_min_range_m  = 3.80;
    cfg.short_echo_specular_max_range_m  = 6.20;
    cfg.short_echo_spatial_corr          = 0.38;
    cfg.short_echo_temporal_corr         = 0.48;
    cfg.short_echo_intensity_scale       = 1.075;
    return cfg;
}

TEST(ShortEchoModelTest, DisabledModeLeavesScanAndRngUntouched)
{
    SweptLidarNoiseConfig cfg{};  // default diffuse=0, specular=0 -> disabled
    EXPECT_FALSE(cfg.shortEchoEnabled());
    std::string err;
    EXPECT_TRUE(cfg.validate(err)) << err;

    std::mt19937 rng_a(42u);
    std::mt19937 rng_b(42u);
    std::vector<float> ranges(811u, 4.50f);
    std::vector<float> inten(811u, 9000.0f);
    std::vector<float> cos_inc(811u, 1.0f);
    std::vector<uint8_t> low_rem(811u, 0u);
    ShortEchoState st{};
    std::vector<ShortEchoHit> hits;

    applyShortEchoPass(cfg, ranges, st, rng_a, &inten, &cos_inc, &low_rem, 0.0, 0.0, &hits);

    EXPECT_TRUE(hits.empty());
    EXPECT_EQ(rng_a(), rng_b());  // Zero RNG draws consumed when disabled.
    for (std::size_t i = 0; i < ranges.size(); ++i)
    {
        EXPECT_FLOAT_EQ(ranges[i], 4.50f);
        EXPECT_FLOAT_EQ(inten[i], 9000.0f);
    }
}

TEST(ShortEchoModelTest, CloseWallsBelowMinRangeNeverTriggerShortEcho)
{
    const auto cfg = makeLifter1229ShortEchoCfg();
    std::mt19937 rng(123u);
    ShortEchoState st{};
    std::vector<float> cos_inc(200u, 1.0f);  // Pure normal incidence
    std::vector<uint8_t> low_rem(200u, 0u);
    std::vector<ShortEchoHit> hits;

    std::size_t total_hits = 0u;
    for (int s = 0; s < 100; ++s)
    {
        std::vector<float> ranges(200u, 2.50f);  // < 2.75 m range gate
        std::vector<float> inten(200u, 10000.0f);
        applyShortEchoPass(cfg, ranges, st, rng, &inten, &cos_inc, &low_rem, 0.0, 0.0, &hits);
        total_hits += hits.size();
    }
    EXPECT_EQ(total_hits, 0u);
}

TEST(ShortEchoModelTest, LowRemissionSurfacesDoNotEmitShortEchoes)
{
    const auto cfg = makeLifter1229ShortEchoCfg();
    std::mt19937 rng(77u);
    ShortEchoState st{};
    std::vector<float> cos_inc(100u, 1.0f);
    std::vector<uint8_t> low_rem(100u, 1u);
    std::vector<ShortEchoHit> hits;

    std::size_t total_hits = 0u;
    for (int s = 0; s < 50; ++s)
    {
        std::vector<float> ranges(100u, 4.50f);
        std::vector<float> inten(100u, 2400.0f);
        applyShortEchoPass(cfg, ranges, st, rng, &inten, &cos_inc, &low_rem, 0.0, 0.0, &hits);
        total_hits += hits.size();
    }
    EXPECT_EQ(total_hits, 0u);
}

TEST(ShortEchoModelTest, DiffuseOffNormalWallProducesNarrowFlickering161mEchoes)
{
    const auto cfg = makeLifter1229ShortEchoCfg();
    std::mt19937 rng(42u);
    ShortEchoState st{};
    constexpr std::size_t kBeams = 200u;
    constexpr int kScans         = 600;
    const float cos10            = static_cast<float>(std::cos(10.0 * 3.14159265358979323846 / 180.0));
    std::vector<float> cos_inc(kBeams, cos10);
    std::vector<uint8_t> low_rem(kBeams, 0u);
    std::vector<ShortEchoHit> hits;

    std::size_t total_hits = 0u;
    std::size_t w1_runs    = 0u;
    std::size_t total_runs = 0u;
    std::size_t prev_same  = 0u;
    std::vector<uint8_t> prev_mask(kBeams, 0u);
    double sum_delta = 0.0;
    double sum_ir    = 0.0;

    for (int s = 0; s < kScans; ++s)
    {
        std::vector<float> ranges(kBeams, 3.30f);
        std::vector<float> inten(kBeams, 7500.0f);
        applyShortEchoPass(cfg, ranges, st, rng, &inten, &cos_inc, &low_rem, 0.30, 0.0, &hits);

        std::vector<uint8_t> cur_mask(kBeams, 0u);
        for (const auto &h : hits)
        {
            cur_mask[h.beam_idx] = 1u;
            const double delta   = h.true_range_m - h.ghost_range_m;
            EXPECT_GT(delta, 1.56);
            EXPECT_LT(delta, 1.66);
            EXPECT_LT(inten[h.beam_idx], 32000.0f);  // Unmarked like real TiM571 short echoes
            sum_delta += delta;
            sum_ir += static_cast<double>(inten[h.beam_idx]) / 7500.0;
            if (prev_mask[h.beam_idx]) ++prev_same;
        }
        total_hits += hits.size();
        for (std::size_t i = 0; i < kBeams; ++i)
        {
            if (cur_mask[i] && (i == 0u || !cur_mask[i - 1]))
            {
                std::size_t w = 1u;
                while (i + w < kBeams && cur_mask[i + w]) ++w;
                ++total_runs;
                if (w == 1u) ++w1_runs;
            }
        }
        prev_mask.swap(cur_mask);
    }

    // Expect ~0.3-0.5% diffuse rate (~250-600 hits across 120k beams), predominantly narrow flickering runs.
    EXPECT_GT(total_hits, 150u);
    EXPECT_LT(total_hits, 900u);
    const double w1_frac = static_cast<double>(w1_runs) / static_cast<double>(total_runs);
    const double p_stay  = static_cast<double>(prev_same) / static_cast<double>(total_hits);
    EXPECT_GT(w1_frac, 0.85);
    EXPECT_LT(p_stay, 0.20);
    EXPECT_NEAR(sum_delta / static_cast<double>(total_hits), 1.610, 0.025);
    EXPECT_NEAR(sum_ir / static_cast<double>(total_hits), 1.075, 0.005);
}

TEST(ShortEchoModelTest, NormalIncidenceFlatWallProducesWideSteadyBlock)
{
    const auto cfg = makeLifter1229ShortEchoCfg();
    std::mt19937 rng(99u);
    ShortEchoState st{};
    // Flat wall at d=4.50 m perpendicular to beam index 50, 1/3 deg spacing (TiM571).
    constexpr std::size_t kBeams = 101u;
    constexpr double kStepRad    = (1.0 / 3.0) * 3.14159265358979323846 / 180.0;
    std::vector<float> base_r(kBeams);
    std::vector<float> cos_inc(kBeams);
    for (std::size_t i = 0; i < kBeams; ++i)
    {
        const double th = (static_cast<double>(i) - 50.0) * kStepRad;
        cos_inc[i]      = static_cast<float>(std::cos(th));
        base_r[i]       = static_cast<float>(4.50 / std::cos(th));
    }
    std::vector<uint8_t> low_rem(kBeams, 0u);
    std::vector<ShortEchoHit> hits;

    std::size_t wide_scans   = 0u;
    std::size_t center_hits  = 0u;
    std::size_t flank_hits   = 0u;  // beams > 5 deg away (indices < 35 or > 65)
    for (int s = 0; s < 100; ++s)
    {
        auto ranges = base_r;
        std::vector<float> inten(kBeams, 9400.0f);
        applyShortEchoPass(cfg, ranges, st, rng, &inten, &cos_inc, &low_rem, 0.0, 0.0, &hits);

        std::size_t max_run = 0u;
        std::size_t cur_run = 0u;
        for (std::size_t i = 0; i < kBeams; ++i)
        {
            const bool is_gh = (base_r[i] - ranges[i]) > 1.50f;
            if (is_gh)
            {
                ++cur_run;
                if (cur_run > max_run) max_run = cur_run;
                if (i == 50u) ++center_hits;
                if (i < 35u || i > 65u) ++flank_hits;
            }
            else
            {
                cur_run = 0u;
            }
        }
        if (max_run >= 5u) ++wide_scans;
    }
    EXPECT_GE(wide_scans, 80u);   // Wide 5+ beam block persists across almost every standing scan
    EXPECT_GE(center_hits, 90u);  // Center beam (theta=0) fires almost continuously
    EXPECT_LT(flank_hits, 100u);  // Flanks (>5 deg off normal) stay in rare diffuse regime
}

TEST(ShortEchoModelTest, UnitOffsetSpreadAndResetRepeatability)
{
    const auto cfg = makeLifter1229ShortEchoCfg();
    std::mt19937 rng_a1(101u), rng_a2(101u), rng_b(202u);
    ShortEchoState st_a1{}, st_a2{}, st_b{};

    std::vector<float> r_a1(50u, 4.50f), r_a2(50u, 4.50f), r_b(50u, 4.50f);
    std::vector<float> i_a1(50u, 9000.0f), i_a2(50u, 9000.0f), i_b(50u, 9000.0f);
    std::vector<float> cos_inc(50u, 1.0f);
    std::vector<uint8_t> low_rem(50u, 0u);

    applyShortEchoPass(cfg, r_a1, st_a1, rng_a1, &i_a1, &cos_inc, &low_rem, 0.0, 0.0);
    applyShortEchoPass(cfg, r_a2, st_a2, rng_a2, &i_a2, &cos_inc, &low_rem, 0.0, 0.0);
    applyShortEchoPass(cfg, r_b, st_b, rng_b, &i_b, &cos_inc, &low_rem, 0.0, 0.0);

    // Same seed reproduces bit-identically (and after reset).
    EXPECT_DOUBLE_EQ(st_a1.unit_offset_m, st_a2.unit_offset_m);
    EXPECT_EQ(r_a1, r_a2);
    // Different scanner seeds yield distinct unit offsets within +/-0.020 m.
    EXPECT_NE(st_a1.unit_offset_m, st_b.unit_offset_m);
    EXPECT_LE(std::abs(st_a1.unit_offset_m), 0.020);
    EXPECT_LE(std::abs(st_b.unit_offset_m), 0.020);

    // Reset + reseed replays identically.
    st_a1.reset();
    rng_a1.seed(101u);
    std::vector<float> r_replay(50u, 4.50f), i_replay(50u, 9000.0f);
    applyShortEchoPass(cfg, r_replay, st_a1, rng_a1, &i_replay, &cos_inc, &low_rem, 0.0, 0.0);
    EXPECT_EQ(r_replay, r_a2);
    EXPECT_EQ(std::string(lidarGhostKindName(LidarGhostKind::ShortEcho)), "short_echo");
}

TEST(ShortEchoModelTest, Lifter1230CopulaMatchesRealAdjacencyAndStillPersistence)
{
    auto cfg = makeLifter1229ShortEchoCfg();
    cfg.short_echo_spatial_corr  = 0.86;
    cfg.short_echo_temporal_corr = 0.82;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    std::mt19937 rng(20261230u);
    ShortEchoState st{};
    constexpr std::size_t kBeams = 200u;
    constexpr int kScans         = 800;
    const float cos10            = static_cast<float>(std::cos(10.0 * 3.14159265358979323846 / 180.0));
    std::vector<float> cos_inc(kBeams, cos10);
    std::vector<uint8_t> low_rem(kBeams, 0u);
    std::vector<ShortEchoHit> hits;

    std::size_t total_hits = 0u;
    std::size_t adj_beams  = 0u;
    std::size_t total_runs = 0u;
    std::size_t multi_runs = 0u;
    std::size_t stay_hits  = 0u;
    std::vector<uint8_t> prev_mask(kBeams, 0u);

    for (int s = 0; s < kScans; ++s)
    {
        std::vector<float> ranges(kBeams, 3.30f);
        std::vector<float> inten(kBeams, 7500.0f);
        applyShortEchoPass(cfg, ranges, st, rng, &inten, &cos_inc, &low_rem, 0.0, 0.0, &hits);

        std::vector<uint8_t> cur_mask(kBeams, 0u);
        for (const auto &h : hits)
        {
            cur_mask[h.beam_idx] = 1u;
            if (prev_mask[h.beam_idx]) ++stay_hits;
        }
        total_hits += hits.size();
        for (std::size_t i = 0; i < kBeams; ++i)
        {
            if (!cur_mask[i]) continue;
            const bool has_nb = (i > 0u && cur_mask[i - 1u]) || (i + 1u < kBeams && cur_mask[i + 1u]);
            if (has_nb) ++adj_beams;
            if (i == 0u || !cur_mask[i - 1u])
            {
                std::size_t w = 1u;
                while (i + w < kBeams && cur_mask[i + w]) ++w;
                ++total_runs;
                if (w >= 2u) ++multi_runs;
            }
        }
        prev_mask.swap(cur_mask);
    }

    const double rate       = static_cast<double>(total_hits) / static_cast<double>(kBeams * kScans);
    const double p_adj_beam = static_cast<double>(adj_beams) / static_cast<double>(total_hits);
    const double p_stay     = static_cast<double>(stay_hits) / static_cast<double>(total_hits);
    const double p_multi    = static_cast<double>(multi_runs) / static_cast<double>(total_runs);

    EXPECT_GT(rate, 0.0020);
    EXPECT_LT(rate, 0.0065);
    EXPECT_GE(p_adj_beam, 0.48);
    EXPECT_LE(p_adj_beam, 0.74);
    EXPECT_GE(p_stay, 0.30);
    EXPECT_LE(p_stay, 0.56);
    EXPECT_GE(p_multi, 0.20);
    EXPECT_LE(p_multi, 0.55);

    // Normal-incidence specular flat wall must still produce steady 5+ beam blocks.
    std::mt19937 rng_spec(777u);
    ShortEchoState st_spec{};
    constexpr std::size_t kSpecBeams = 101u;
    constexpr double kStepRad        = (1.0 / 3.0) * 3.14159265358979323846 / 180.0;
    std::vector<float> base_r(kSpecBeams), spec_cos(kSpecBeams);
    for (std::size_t i = 0; i < kSpecBeams; ++i)
    {
        const double th = (static_cast<double>(i) - 50.0) * kStepRad;
        spec_cos[i]     = static_cast<float>(std::cos(th));
        base_r[i]       = static_cast<float>(4.50 / std::cos(th));
    }
    std::vector<uint8_t> spec_low(kSpecBeams, 0u);
    std::size_t wide_scans = 0u;
    for (int s = 0; s < 100; ++s)
    {
        auto ranges = base_r;
        std::vector<float> inten(kSpecBeams, 9400.0f);
        applyShortEchoPass(cfg, ranges, st_spec, rng_spec, &inten, &spec_cos, &spec_low, 0.0, 0.0, &hits);
        std::size_t cur = 0u, mx = 0u;
        for (std::size_t i = 0; i < kSpecBeams; ++i)
        {
            if ((base_r[i] - ranges[i]) > 1.50f)
            {
                if (++cur > mx) mx = cur;
            }
            else
            {
                cur = 0u;
            }
        }
        if (mx >= 5u) ++wide_scans;
    }
    EXPECT_GE(wide_scans, 85u);
}

TEST(ShortEchoModelTest, ValidateRejectsOutOfRangeConfig)
{
    std::string err;
    auto bad1 = makeLifter1229ShortEchoCfg();
    bad1.short_echo_diffuse_prob = -0.1;
    EXPECT_FALSE(bad1.validate(err));

    auto bad2 = makeLifter1229ShortEchoCfg();
    bad2.short_echo_specular_max_range_m = bad2.short_echo_specular_min_range_m;
    EXPECT_FALSE(bad2.validate(err));

    auto bad3 = makeLifter1229ShortEchoCfg();
    bad3.short_echo_spatial_corr = 1.0;
    EXPECT_FALSE(bad3.validate(err));
}

}  // namespace
}  // namespace gazebo_sim
