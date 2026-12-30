#include <gazebo_sim_policy/SweptLidarNoiseModel.h>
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

constexpr double kTim571StepRad = (270.0 / 810.0) * 3.14159265358979323846 / 180.0;  // 0.3333 deg

SweptLidarNoiseConfig makeTim571PhasorCfg()
{
    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m                         = 0.05;
    cfg.max_range_m                         = 25.0;
    cfg.normal_intensity                    = 11300.0f;
    cfg.edge_spot_enabled                   = true;
    cfg.edge_spot_half_div_rad              = 0.0045;
    cfg.edge_spot_half_aperture_m           = 0.0020;
    cfg.edge_spot_jump_m                    = 0.25;
    cfg.edge_spot_u_cutoff                  = 1.25;
    cfg.edge_spot_peak_prob                 = 0.60;
    cfg.edge_spot_sigma_u                   = 0.42;
    cfg.edge_spot_beam_corr                 = 0.9985;
    cfg.edge_spot_val_beam_corr             = 0.985;
    cfg.edge_spot_beam_corr_ratio_mid       = 0.0;
    cfg.edge_spot_temporal_corr             = 0.50;
    cfg.edge_spot_val_temporal_corr         = 0.40;
    cfg.edge_spot_range_power               = 2.0;
    cfg.edge_spot_refl_log_mean             = 0.0;
    cfg.edge_spot_refl_log_std              = 0.65;
    cfg.edge_spot_phasor_period_m           = 1.605;
    cfg.edge_spot_phasor_phase_offset_rad   = 0.0;
    cfg.edge_spot_phasor_mark_rssi_mean     = 12300.0;
    cfg.edge_spot_phasor_mark_rssi_std      = 900.0;
    return cfg;
}

// Build a clean step edge: beams [0..edge] at r_near, beams [edge+1..N-1] at r_near + gap.
void makeStepScan(std::size_t n, std::size_t edge, float r_near, float gap,
                  std::vector<float> &ranges, std::vector<float> &inten)
{
    ranges.assign(n, r_near + gap);
    inten.assign(n, 10000.0f);
    for (std::size_t i = 0; i <= edge && i < n; ++i) ranges[i] = r_near;
}

TEST(Tim571PhasorEdgeModelTest, DisabledPhasorMatchesLegacyBitIdentically)
{
    SweptLidarNoiseConfig cfg_a{};
    cfg_a.edge_spot_enabled       = true;
    cfg_a.edge_spot_peak_prob     = 0.80;
    cfg_a.edge_spot_beam_corr     = 0.95;
    cfg_a.edge_spot_phasor_period_m = 0.0;  // Disabled -> legacy mode

    SweptLidarNoiseConfig cfg_b = cfg_a;
    std::string           err;
    ASSERT_TRUE(cfg_a.validate(err)) << err;

    std::mt19937        rng_a(2026u), rng_b(2026u);
    FiniteSpotEdgeState st_a{}, st_b{};
    std::vector<float>  ra, ia, rb, ib;
    for (int s = 0; s < 20; ++s)
    {
        makeStepScan(60u, 30u, 0.60f, 2.40f, ra, ia);
        makeStepScan(60u, 30u, 0.60f, 2.40f, rb, ib);
        applyFiniteSpotEdgePass(cfg_a, kTim571StepRad, ra, st_a, rng_a, &ia, 0.0, 0.0);
        applyFiniteSpotEdgePass(cfg_b, kTim571StepRad, rb, st_b, rng_b, &ib, 0.0, 0.0);
        EXPECT_EQ(ra, rb);
        EXPECT_EQ(ia, ib);
        for (float v : ia) EXPECT_LT(v, 32768.0f);
    }
    EXPECT_EQ(rng_a(), rng_b());
}

TEST(Tim571PhasorEdgeModelTest, ReproducesFourTiM571GapRegimesAndMarkBit)
{
    const auto cfg = makeTim571PhasorCfg();
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    struct Stats
    {
        int marked_short     = 0;
        int unmarked_short   = 0;
        int adj_marked_pairs = 0;
        double min_below_mark = 1e9;
        double max_below_mark = 0.0;
        double sum_short_m    = 0.0;
    };

    auto evalBand = [&](float gap_m) -> Stats {
        Stats st_out{};
        // Sweep across 300 independent moving-robot edge realizations so sub-beam latent varies freely.
        std::mt19937        rng(9001u);
        FiniteSpotEdgeState state{};
        std::vector<float>  ranges, inten;
        for (int s = 0; s < 400; ++s)
        {
            makeStepScan(60u, 30u, 0.60f, gap_m, ranges, inten);
            applyFiniteSpotEdgePass(cfg, kTim571StepRad, ranges, state, rng, &inten, 0.45, 0.50);
            for (std::size_t j = 31u; j < 36u; ++j)
            {
                const bool marked = inten[j] >= 32768.0f;
                if (marked && j + 1u < 36u && inten[j + 1u] >= 32768.0f) ++st_out.adj_marked_pairs;
                const double short_by = 0.60 - static_cast<double>(ranges[j]);
                if (short_by >= 0.10 && short_by <= 0.60)
                {
                    if (marked)
                    {
                        ++st_out.marked_short;
                        const double below = static_cast<double>(inten[j]) - 32768.0;
                        st_out.min_below_mark = std::min(st_out.min_below_mark, below);
                        st_out.max_below_mark = std::max(st_out.max_below_mark, below);
                        st_out.sum_short_m += short_by;
                    }
                    else
                    {
                        ++st_out.unmarked_short;
                        st_out.sum_short_m += short_by;
                    }
                }
            }
        }
        return st_out;
    };

    // Band 1: 0.50 m (< 0.5*P) -> readings land behind near edge; 0 marked, ~0 short.
    const Stats s_near = evalBand(0.50f);
    EXPECT_EQ(s_near.marked_short, 0);
    EXPECT_LE(s_near.unmarked_short, 10);

    // Band 2: 1.20 m (0.5*P band: 0.85..1.50 m) -> substantial unmarked short readings, 0 marked.
    const Stats s_half = evalBand(1.20f);
    EXPECT_EQ(s_half.marked_short, 0);
    EXPECT_GT(s_half.unmarked_short, 30);

    // Band 3: 1.85 m (quiet valley: 1.65..2.10 m) -> 0 marked, 0 short.
    const Stats s_valley = evalBand(1.85f);
    EXPECT_EQ(s_valley.marked_short, 0);
    EXPECT_EQ(s_valley.unmarked_short, 0);

    // Band 4: 2.445 m (1.5*P resonant center: 2.125..2.645 m) -> strong marked short readings, 0 adjacent marked pairs.
    const Stats s_1p5 = evalBand(2.445f);
    EXPECT_GT(s_1p5.marked_short, 15);
    EXPECT_EQ(s_1p5.adj_marked_pairs, 0);
    EXPECT_GE(s_1p5.min_below_mark, 7757.0);
    EXPECT_LE(s_1p5.max_below_mark, 15500.0);
    const double mean_short = s_1p5.sum_short_m / static_cast<double>(s_1p5.marked_short + s_1p5.unmarked_short);
    EXPECT_GT(mean_short, 0.14);
    EXPECT_LT(mean_short, 0.50);
}

TEST(Tim571PhasorEdgeModelTest, MatchesAllSevenRealTiM571GapBandsAndEliminates287And570OverRate)
{
    const auto cfg = makeTim571PhasorCfg();
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    struct BandRate
    {
        double unm_per_1k = 0.0;
        double mrk_per_1k = 0.0;
        double mean_short = 0.0;
    };

    auto measureBand = [&](double lo_gap, double hi_gap, double lo_rn, double hi_rn, int n_edges) -> BandRate {
        std::mt19937                           rng(20261230u);
        std::uniform_real_distribution<double> u_rn(lo_rn, hi_rn);
        std::uniform_real_distribution<double> u_gap(lo_gap, hi_gap);
        int                                    unm = 0;
        int                                    mrk = 0;
        double                                 sum_sh = 0.0;
        std::vector<float>                     ranges, inten;
        for (int e = 0; e < n_edges; ++e)
        {
            const float rn  = static_cast<float>(u_rn(rng));
            const float gap = static_cast<float>(u_gap(rng));
            FiniteSpotEdgeState state{};
            makeStepScan(60u, 30u, rn, gap, ranges, inten);
            applyFiniteSpotEdgePass(cfg, kTim571StepRad, ranges, state, rng, &inten, 0.5, 0.5);
            for (std::size_t j = 31u; j < 35u; ++j)
            {
                const double short_by = static_cast<double>(rn) - static_cast<double>(ranges[j]);
                if (short_by >= 0.10 && short_by <= 0.62)
                {
                    if (inten[j] >= 32768.0f)
                        ++mrk;
                    else
                        ++unm;
                    sum_sh += short_by;
                    break;
                }
            }
        }
        BandRate out{};
        out.unm_per_1k = 1000.0 * static_cast<double>(unm) / static_cast<double>(n_edges);
        out.mrk_per_1k = 1000.0 * static_cast<double>(mrk) / static_cast<double>(n_edges);
        out.mean_short = (unm + mrk > 0) ? (sum_sh / static_cast<double>(unm + mrk)) : 0.0;
        return out;
    };

    // 1) 0.30..0.75 m (< 0.5*P): ~0 unmarked, 0 marked.
    const auto b1 = measureBand(0.30, 0.75, 0.45, 1.80, 4000);
    EXPECT_LE(b1.unm_per_1k, 5.0);
    EXPECT_EQ(b1.mrk_per_1k, 0.0);

    // 2) 0.85..1.50 m (0.5*P..P): substantial unmarked (real L0 131, L1 209 per 1k), 0 marked.
    const auto b2 = measureBand(0.85, 1.50, 0.45, 1.80, 6000);
    EXPECT_GE(b2.unm_per_1k, 110.0);
    EXPECT_LE(b2.unm_per_1k, 240.0);
    EXPECT_EQ(b2.mrk_per_1k, 0.0);

    // 3) 1.65..2.10 m (quiet valley): ~0 unmarked, 0 marked.
    const auto b3 = measureBand(1.65, 2.10, 0.45, 1.80, 4000);
    EXPECT_LE(b3.unm_per_1k, 5.0);
    EXPECT_EQ(b3.mrk_per_1k, 0.0);

    // 4) 2.125..2.645 m (1.5*P marked band): real L1 6.0 unm / 33 mrk, median short 0.33 m.
    const auto b4 = measureBand(2.125, 2.645, 0.45, 1.80, 8000);
    EXPECT_GE(b4.mrk_per_1k, 18.0);
    EXPECT_LE(b4.mrk_per_1k, 48.0);
    EXPECT_GE(b4.unm_per_1k, 2.0);
    EXPECT_LE(b4.unm_per_1k, 14.0);
    EXPECT_GT(b4.mean_short, 0.25);
    EXPECT_LT(b4.mean_short, 0.42);

    // 5) 2.70..3.15 m (post-1.5*P): real L1 3.7 / L0 8.7 unm per 1k, 0 marked (cured from 350/1k).
    const auto b5 = measureBand(2.70, 3.15, 0.45, 1.80, 8000);
    EXPECT_LE(b5.unm_per_1k, 10.0);
    EXPECT_EQ(b5.mrk_per_1k, 0.0);

    // 6) Exact 2.87 m gap (rn=0.435, rf=3.305): must stay <= 12/1k unmarked (cured from 350/1k), 0 marked.
    const auto b6 = measureBand(2.87, 2.87, 0.435, 0.435, 6000);
    EXPECT_LE(b6.unm_per_1k, 12.0);
    EXPECT_EQ(b6.mrk_per_1k, 0.0);

    // 7) 5.60..5.80 m (3.5*P): 0/1k unmarked and 0/1k marked (cured from 423..602 false holds per drive).
    const auto b7 = measureBand(5.60, 5.80, 0.45, 1.80, 4000);
    EXPECT_EQ(b7.unm_per_1k, 0.0);
    EXPECT_EQ(b7.mrk_per_1k, 0.0);
}

TEST(Tim571PhasorEdgeModelTest, UnmarkedSplitBeamStrengthFollowsPlain037Floor)
{
    const auto cfg = makeTim571PhasorCfg();
    std::mt19937       rng(777u);
    std::vector<float> ranges, inten;
    int                unmarked_hits = 0;
    for (int e = 0; e < 1000; ++e)
    {
        FiniteSpotEdgeState state{};
        makeStepScan(60u, 30u, 0.60f, 1.20f, ranges, inten);
        applyFiniteSpotEdgePass(cfg, kTim571StepRad, ranges, state, rng, &inten, 0.5, 0.5);
        if (ranges[31] <= 0.50f && inten[31] < 32768.0f)
        {
            ++unmarked_hits;
            // sqrt(0.37) ~= 0.608276 -> intensity cannot collapse below ~60.8% of normal_intensity (10000).
            EXPECT_GE(inten[31], 6050.0f);
            EXPECT_LE(inten[31], 10100.0f);
        }
    }
    EXPECT_GT(unmarked_hits, 80);
}

TEST(Tim571PhasorEdgeModelTest, AtRestMarkedEdgePersistsPartiallyNot100Percent)
{
    const auto cfg = makeTim571PhasorCfg();

    // Test across 60 seeds standing still at the 2.445 m resonant edge (rn=0.684, rf=3.129):
    // active edges persist at rest (some near-100%, boundary edges strictly partial like 3-5 of 5 scans).
    int edges_with_persistent_marks = 0;
    int edges_strictly_partial      = 0;
    for (uint32_t seed = 100u; seed < 160u; ++seed)
    {
        std::mt19937        rng(seed);
        FiniteSpotEdgeState state{};
        std::vector<float>  ranges, inten;
        int                 marked_scans = 0;
        constexpr int       kScans       = 100;
        for (int s = 0; s < kScans; ++s)
        {
            makeStepScan(60u, 30u, 0.684f, 2.445f, ranges, inten);
            applyFiniteSpotEdgePass(cfg, kTim571StepRad, ranges, state, rng, &inten, 0.0, 0.0);
            if (inten[31] >= 32768.0f && ranges[31] <= 0.584f) ++marked_scans;
        }
        if (marked_scans >= 25)
        {
            ++edges_with_persistent_marks;
            if (marked_scans < kScans) ++edges_strictly_partial;
        }
    }
    EXPECT_GT(edges_with_persistent_marks, 3);
    EXPECT_GT(edges_strictly_partial, 2);
}

TEST(Tim571PhasorEdgeModelTest, BandCenterHighDutyTapersTowardEdgesAndMatchesRssi)
{
    const auto cfg = makeTim571PhasorCfg();

    auto measureBandDuty = [&](float gap_m, double &max_edge_duty, double &mean_rssi) -> double {
        double sum_duty = 0.0;
        max_edge_duty   = 0.0;
        double sum_rssi = 0.0;
        int    n_rssi   = 0;
        constexpr int kSeeds = 60;
        constexpr int kScans = 120;
        for (int s_idx = 0; s_idx < kSeeds; ++s_idx)
        {
            std::mt19937        rng(500u + static_cast<uint32_t>(s_idx));
            FiniteSpotEdgeState state{};
            std::vector<float>  ranges, inten;
            int                 marked = 0;
            for (int k = 0; k < kScans; ++k)
            {
                makeStepScan(60u, 30u, 0.684f, gap_m, ranges, inten);
                applyFiniteSpotEdgePass(cfg, kTim571StepRad, ranges, state, rng, &inten, 0.0, 0.0);
                if (inten[31] >= 32768.0f && ranges[31] <= 0.584f)
                {
                    ++marked;
                    sum_rssi += static_cast<double>(inten[31]) - 32768.0;
                    ++n_rssi;
                }
            }
            const double d = static_cast<double>(marked) / static_cast<double>(kScans);
            sum_duty += d;
            if (d > max_edge_duty) max_edge_duty = d;
        }
        mean_rssi = (n_rssi > 0) ? (sum_rssi / static_cast<double>(n_rssi)) : 0.0;
        return sum_duty / static_cast<double>(kSeeds);
    };

    double max_center = 0.0, rssi_center = 0.0;
    double max_lo = 0.0, rssi_lo = 0.0;
    double max_hi = 0.0, rssi_hi = 0.0;
    const double mean_center = measureBandDuty(2.445f, max_center, rssi_center);
    const double mean_lo     = measureBandDuty(2.360f, max_lo, rssi_lo);
    const double mean_hi     = measureBandDuty(2.580f, max_hi, rssi_hi);

    // Band center (2.445 m) reaches near-100% duty on active standing edges and tapers toward band ends.
    EXPECT_GT(max_center, 0.90);
    EXPECT_GT(mean_center, mean_lo);
    EXPECT_GT(mean_center, mean_hi);
    EXPECT_GT(rssi_center, 11300.0);
    EXPECT_LT(rssi_center, 13300.0);
}

TEST(Tim571PhasorEdgeModelTest, ShortEchoPassPreservesMarkedPhasorBeam)
{
    SweptLidarNoiseConfig cfg = makeTim571PhasorCfg();
    cfg.short_echo_diffuse_prob  = 0.99;
    cfg.short_echo_min_range_m   = 0.10;
    std::mt19937       rng(7u);
    ShortEchoState     st{};
    std::vector<float> ranges(20u, 3.0f);
    std::vector<float> inten(20u, 11000.0f);
    std::vector<float> cos_inc(20u, 1.0f);
    std::vector<uint8_t> low_rem(20u, 0u);
    ranges[10] = 0.35f;
    inten[10]  = 32768.0f + 11500.0f;

    applyShortEchoPass(cfg, ranges, st, rng, &inten, &cos_inc, &low_rem, 0.0, 0.0);
    EXPECT_FLOAT_EQ(ranges[10], 0.35f);
    EXPECT_FLOAT_EQ(inten[10], 32768.0f + 11500.0f);
}

}  // namespace
}  // namespace gazebo_sim
