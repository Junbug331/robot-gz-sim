#include <gazebo_sim_policy/SweptLidarNoiseModel.h>
#include <gazebo_sim_policy/SweptLidarShortEcho.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <string>
#include <utility>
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

TEST(Tim571PhasorEdgeModelTest, StandstillShortWanderCuredAndSlowDriveStaysActive)
{
    auto measureWander = [](double beam_corr, double val_beam_corr, double v_mps, double v_ref) {
        SweptLidarNoiseConfig cfg = makeTim571PhasorCfg();
        cfg.edge_spot_beam_corr          = beam_corr;
        cfg.edge_spot_val_beam_corr      = val_beam_corr;
        cfg.edge_spot_short_motion_v_mps = v_ref;
        cfg.edge_spot_short_motion_w_radps = 0.25;
        std::vector<double> step_medians_mm;
        std::vector<double> iqrs_mm;
        for (uint32_t seed = 1000u; seed < 1180u; ++seed)
        {
            std::mt19937        rng(seed);
            FiniteSpotEdgeState st{};
            const float         rn  = 0.45f + 0.002f * static_cast<float>(seed - 1000u);
            const float         gap = 0.90f + 0.0085f * static_cast<float>(seed - 1000u);
            std::vector<double> short_vals;
            constexpr int       kScans = 240;
            for (int sc = 0; sc < kScans; ++sc)
            {
                std::vector<float> ranges, inten;
                makeStepScan(60u, 30u, rn, gap, ranges, inten);
                applyFiniteSpotEdgePass(cfg, kTim571StepRad, ranges, st, rng, &inten, v_mps, 0.0);
                if (sc % 4 == 0 && ranges[31] < rn - 0.06f)
                {
                    short_vals.push_back(static_cast<double>(ranges[31]));
                }
            }
            if (short_vals.size() >= 22u)
            {
                std::vector<double> diffs;
                for (std::size_t i = 1; i < short_vals.size(); ++i)
                    diffs.push_back(std::abs(short_vals[i] - short_vals[i - 1]) * 1000.0);
                std::sort(diffs.begin(), diffs.end());
                std::sort(short_vals.begin(), short_vals.end());
                step_medians_mm.push_back(diffs[diffs.size() / 2]);
                const double q25 = short_vals[short_vals.size() / 4];
                const double q75 = short_vals[(3 * short_vals.size()) / 4];
                iqrs_mm.push_back((q75 - q25) * 1000.0);
            }
        }
        std::sort(step_medians_mm.begin(), step_medians_mm.end());
        std::sort(iqrs_mm.begin(), iqrs_mm.end());
        return std::pair<double, double>{
            step_medians_mm.empty() ? -1.0 : step_medians_mm[step_medians_mm.size() / 2],
            iqrs_mm.empty() ? -1.0 : iqrs_mm[iqrs_mm.size() / 2],
        };
    };

    const auto [old_step, old_iqr]   = measureWander(0.9985, 0.985, 0.0, 0.0);
    const auto [new_step, new_iqr]   = measureWander(0.9999, 0.99998, 0.0, 0.24);
    const auto [kick_step, kick_iqr] = measureWander(0.9999, 0.99998, 0.011, 0.24);
    const auto [slow_step, slow_iqr] = measureWander(0.9999, 0.99998, 0.08, 0.24);

    // Old 0.9985/0.985 wanders ~10+ mm; cured 0.9999/0.99998 holds ~3-6 mm step and ~5-10 mm IQR.
    EXPECT_GT(old_step, 8.0);
    EXPECT_LT(new_step, 6.5);
    EXPECT_LT(new_iqr, 10.5);
    // 11 mm/s arm-reaction kick stays inside the 12 mm/s deadband (no false decorrelation).
    EXPECT_NEAR(kick_step, new_step, 1.0);
    EXPECT_NEAR(kick_iqr, new_iqr, 1.5);
    // Slow driving at 0.08 m/s (approach speed < 0.1 m/s) stays fully active, NOT frozen.
    EXPECT_GT(slow_step, 18.0);
    EXPECT_GT(slow_iqr, 25.0);
}

SweptLidarNoiseConfig makeTim571UnifiedCfg()
{
    SweptLidarNoiseConfig cfg = makeTim571PhasorCfg();
    cfg.edge_spot_beam_corr                   = 0.9999;
    cfg.edge_spot_val_beam_corr               = 0.99998;
    cfg.edge_spot_short_motion_v_mps          = 0.24;
    cfg.edge_spot_short_motion_w_radps        = 0.25;
    cfg.edge_spot_range_power                 = 0.11;
    cfg.edge_spot_refl_log_std                = 0.35;
    cfg.edge_spot_phasor_coarse_overlap_m     = 2.85;
    cfg.edge_spot_phasor_coarse_width_m       = 0.25;
    cfg.edge_spot_phasor_fg_near_lock         = 0.25;
    cfg.edge_spot_phasor_fg_far_lock          = 0.37;
    cfg.edge_spot_phasor_cancel_drop_amp      = 0.14;
    cfg.edge_spot_motion_linear_s             = true;
    return cfg;
}

TEST(Tim571PhasorEdgeModelTest, UnifiedDisabledPreservesLegacyPhasorBitIdentically)
{
    SweptLidarNoiseConfig cfg_a = makeTim571PhasorCfg();
    SweptLidarNoiseConfig cfg_b = cfg_a;
    ASSERT_DOUBLE_EQ(cfg_a.edge_spot_phasor_coarse_overlap_m, 0.0);
    ASSERT_FALSE(cfg_a.edge_spot_motion_linear_s);
    std::string err;
    ASSERT_TRUE(cfg_a.validate(err)) << err;

    std::mt19937        rng_a(20261231u), rng_b(20261231u);
    FiniteSpotEdgeState st_a{}, st_b{};
    std::vector<float>  ra, ia, rb, ib;
    for (int s = 0; s < 40; ++s)
    {
        makeStepScan(60u, 30u, 0.55f, 2.44f, ra, ia);
        makeStepScan(60u, 30u, 0.55f, 2.44f, rb, ib);
        applyFiniteSpotEdgePass(cfg_a, kTim571StepRad, ra, st_a, rng_a, &ia, 0.05, 0.0);
        applyFiniteSpotEdgePass(cfg_b, kTim571StepRad, rb, st_b, rng_b, &ib, 0.05, 0.0);
        EXPECT_EQ(ra, rb);
        EXPECT_EQ(ia, ib);
    }
    EXPECT_EQ(rng_a(), rng_b());
}

TEST(Tim571PhasorEdgeModelTest, UnifiedPhasorMatchesSixBandShortBetweenBit15AndThinPoleSafety)
{
    const auto cfg = makeTim571UnifiedCfg();
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    // 1) Thin 1-beam pole guard: st <= 0 must not erase a 1-beam foreground return.
    {
        std::mt19937        rng(31415u);
        FiniteSpotEdgeState st{};
        for (int s = 0; s < 60; ++s)
        {
            std::vector<float> ranges(60u, 3.0f);
            std::vector<float> inten(60u, 10000.0f);
            ranges[30] = 0.50f;
            applyFiniteSpotEdgePass(cfg, kTim571StepRad, ranges, st, rng, &inten, 0.0, 0.0);
            EXPECT_FLOAT_EQ(ranges[30], 0.50f);
        }
    }

    // 2) Score all 6 real TiM571 gap bands using the exact lone_both.py neighbor-consistency rule.
    auto isLike = [](const std::vector<float> &r, std::size_t a, std::size_t b) {
        if (r[a] <= 0.0f || r[b] <= 0.0f) return false;
        const double da = static_cast<double>(a > b ? a - b : b - a);
        const double mn = static_cast<double>(std::min(r[a], r[b]));
        return std::abs(static_cast<double>(r[a] - r[b])) <= 2.0 * kTim571StepRad * da * mn + 3.0 * std::hypot(0.006, 0.006);
    };

    struct BandRes
    {
        double short_pct     = 0.0;
        double between_pct   = 0.0;
        double short_mrk_pct = 0.0;
        double betw_mrk_pct  = 0.0;
    };

    std::vector<double> stand_short_steps_mm, stand_short_iqrs_mm;
    std::vector<double> stand_betw_steps_mm, stand_betw_iqrs_mm;

    auto evalBand = [&](double lo_gap, double hi_gap) -> BandRes {
        std::mt19937 rng(20261231u);
        constexpr int kEdges = 120;
        constexpr int kScans = 32;
        double sum_s = 0.0, sum_b = 0.0;
        int s_tot = 0, s_mrk = 0, b_tot = 0, b_mrk = 0;
        for (int e = 0; e < kEdges; ++e)
        {
            const float rn  = static_cast<float>(0.25 + 0.50 * ((e % 17) + 0.5) / 17.0);
            const float gap = static_cast<float>(lo_gap + (hi_gap - lo_gap) * (((e * 7) % 19) + 0.5) / 19.0);
            FiniteSpotEdgeState st{};
            std::vector<std::vector<float>> R(kScans), I(kScans);
            for (int sc = 0; sc < kScans; ++sc)
            {
                makeStepScan(60u, 30u, rn, gap, R[sc], I[sc]);
                applyFiniteSpotEdgePass(cfg, kTim571StepRad, R[sc], st, rng, &I[sc], 0.0, 0.0);
            }
            // Median scan to find edge e_det (just like lone_both.py).
            std::vector<float> med(60u, 0.0f);
            for (std::size_t k = 0; k < 60u; ++k)
            {
                std::vector<float> col;
                for (int sc = 0; sc < kScans; ++sc)
                    if (R[sc][k] > 0.0f) col.push_back(R[sc][k]);
                if (!col.empty())
                {
                    std::sort(col.begin(), col.end());
                    med[k] = col[col.size() / 2];
                }
            }
            std::size_t e_det = 30u;
            for (std::size_t c = 26u; c <= 32u; ++c)
            {
                float lo4 = med[c - 3], hi4 = med[c - 3];
                bool ok4 = true;
                for (std::size_t q = c - 3; q <= c; ++q)
                {
                    if (med[q] <= 0.0f) ok4 = false;
                    lo4 = std::min(lo4, med[q]);
                    hi4 = std::max(hi4, med[q]);
                }
                if (ok4 && (hi4 - lo4) <= 0.035f && med[c + 1] > 0.0f && std::abs(med[c + 1] - med[c]) >= 0.035f &&
                    med[c + 4] > hi4 + 0.30f && med[c + 5] > hi4 + 0.30f)
                {
                    e_det = c;
                    break;
                }
            }
            const float nm = 0.25f * (med[e_det - 3] + med[e_det - 2] + med[e_det - 1] + med[e_det]);
            int sc_cnt = 0, bc_cnt = 0, n_v = 0;
            std::vector<double> sv, bv;
            for (int sc = 0; sc < kScans; ++sc)
            {
                const auto &r  = R[sc];
                const auto &iv = I[sc];
                if (r[e_det] <= 0.0f || std::abs(r[e_det] - nm) > 0.06f) continue;
                ++n_v;
                std::size_t before = e_det, idx = e_det + 1;
                bool hs = false, hb = false;
                while (idx - e_det <= 3u && idx + 1u < 60u)
                {
                    std::size_t nxt = idx + 1u;
                    while (nxt < 59u && r[nxt] <= 0.0f) ++nxt;
                    if (r[idx] <= 0.0f) { ++idx; continue; }
                    if (r[nxt] <= 0.0f || isLike(r, idx, nxt)) break;
                    if (!isLike(r, before, idx))
                    {
                        if (r[idx] < nm - 0.06f)
                        {
                            if (!hs) sv.push_back(static_cast<double>(r[idx]));
                            hs = true;
                            ++s_tot;
                            if (iv[idx] >= 32768.0f) ++s_mrk;
                        }
                        if (r[idx] > nm + 0.06f)
                        {
                            if (!hb) bv.push_back(static_cast<double>(r[idx]));
                            hb = true;
                            ++b_tot;
                            if (iv[idx] >= 32768.0f) ++b_mrk;
                        }
                    }
                    before = idx;
                    idx    = nxt;
                }
                sc_cnt += hs ? 1 : 0;
                bc_cnt += hb ? 1 : 0;
            }
            if (n_v >= 10)
            {
                sum_s += static_cast<double>(sc_cnt) / static_cast<double>(n_v);
                sum_b += static_cast<double>(bc_cnt) / static_cast<double>(n_v);
                auto pushStats = [](std::vector<double> &vals, std::vector<double> &steps, std::vector<double> &iqrs) {
                    std::vector<double> diffs;
                    for (std::size_t k = 1; k < vals.size(); ++k)
                        diffs.push_back(std::abs(vals[k] - vals[k - 1]) * 1000.0);
                    std::sort(diffs.begin(), diffs.end());
                    std::sort(vals.begin(), vals.end());
                    steps.push_back(diffs[diffs.size() / 2]);
                    iqrs.push_back((vals[(3 * vals.size()) / 4] - vals[vals.size() / 4]) * 1000.0);
                };
                if (sv.size() >= 12u && static_cast<double>(sc_cnt) / static_cast<double>(n_v) >= 0.36)
                    pushStats(sv, stand_short_steps_mm, stand_short_iqrs_mm);
                if (bv.size() >= 12u && static_cast<double>(bc_cnt) / static_cast<double>(n_v) >= 0.36)
                    pushStats(bv, stand_betw_steps_mm, stand_betw_iqrs_mm);
            }
        }
        return {
            100.0 * sum_s / static_cast<double>(kEdges),
            100.0 * sum_b / static_cast<double>(kEdges),
            s_tot > 0 ? 100.0 * static_cast<double>(s_mrk) / static_cast<double>(s_tot) : 0.0,
            b_tot > 0 ? 100.0 * static_cast<double>(b_mrk) / static_cast<double>(b_tot) : 0.0,
        };
    };

    const auto b0 = evalBand(0.30, 0.8025);
    const auto b1 = evalBand(0.8025, 1.605);
    const auto b2 = evalBand(1.605, 2.12);
    const auto b3 = evalBand(2.12, 2.65);
    const auto b4 = evalBand(2.65, 3.21);
    const auto b5 = evalBand(3.21, 5.50);

    // Every previously-zero BETWEEN band now matches real TiM571 shares.
    EXPECT_LE(b0.short_pct, 2.0);
    EXPECT_GE(b0.between_pct, 75.0);
    EXPECT_GE(b1.short_pct, 55.0);
    EXPECT_GE(b1.between_pct, 6.0);
    EXPECT_DOUBLE_EQ(b1.short_mrk_pct, 0.0);  // Real TiM571: 0% marked SHORT in 0.80..1.60 m.
    EXPECT_LE(b2.short_pct, 2.0);
    EXPECT_GE(b2.between_pct, 65.0);
    EXPECT_GE(b3.short_pct, 4.0);
    EXPECT_LE(b3.short_pct, 25.0);
    EXPECT_GE(b3.between_pct, 50.0);
    EXPECT_GE(b3.short_mrk_pct, 55.0);        // Real TiM571: ~75% marked SHORT in 2.12..2.65 m.
    EXPECT_GE(b3.betw_mrk_pct, 70.0);         // Real TiM571: ~94% marked BETWEEN in 2.12..2.65 m.
    EXPECT_GE(b4.between_pct, 15.0);
    EXPECT_DOUBLE_EQ(b4.short_mrk_pct, 0.0);  // Real TiM571: 0% marked SHORT in 2.65..3.21 m.
    EXPECT_LE(b5.short_pct, 2.0);
    EXPECT_GE(b5.between_pct, 25.0);
    EXPECT_LE(b5.between_pct, 55.0);

    // Standstill wander remains locked (~3..7 mm step, ~4..10 mm IQR) for both SHORT and BETWEEN.
    ASSERT_FALSE(stand_short_steps_mm.empty());
    ASSERT_FALSE(stand_betw_steps_mm.empty());
    std::sort(stand_short_steps_mm.begin(), stand_short_steps_mm.end());
    std::sort(stand_short_iqrs_mm.begin(), stand_short_iqrs_mm.end());
    std::sort(stand_betw_steps_mm.begin(), stand_betw_steps_mm.end());
    std::sort(stand_betw_iqrs_mm.begin(), stand_betw_iqrs_mm.end());
    EXPECT_LT(stand_short_steps_mm[stand_short_steps_mm.size() / 2], 7.0);
    EXPECT_LT(stand_short_iqrs_mm[stand_short_iqrs_mm.size() / 2], 10.0);
    EXPECT_LT(stand_betw_steps_mm[stand_betw_steps_mm.size() / 2], 7.0);
    EXPECT_LT(stand_betw_iqrs_mm[stand_betw_iqrs_mm.size() / 2], 10.0);
}

TEST(Tim571PhasorEdgeModelTest, LinearMotionDecorrelationCuresCrawlAndKeepsSlowDriveActive)
{
    auto measureSpeed = [](bool linear_s, double v_mps) {
        SweptLidarNoiseConfig cfg = makeTim571UnifiedCfg();
        cfg.edge_spot_motion_linear_s = linear_s;
        std::vector<double> step15_mm;
        for (uint32_t seed = 2000u; seed < 2100u; ++seed)
        {
            std::mt19937        rng(seed);
            FiniteSpotEdgeState st{};
            std::vector<double> vals;
            for (int sc = 0; sc < 150; ++sc)
            {
                std::vector<float> ranges, inten;
                makeStepScan(60u, 30u, 0.55f, 1.15f, ranges, inten);
                applyFiniteSpotEdgePass(cfg, kTim571StepRad, ranges, st, rng, &inten, v_mps, 0.0);
                // Track whichever edge beam (30 or 31) reads SHORT.
                if (ranges[30] > 0.0f && ranges[30] < 0.49f)
                    vals.push_back(static_cast<double>(ranges[30]));
                else if (ranges[31] > 0.0f && ranges[31] < 0.49f)
                    vals.push_back(static_cast<double>(ranges[31]));
            }
            if (vals.size() >= 15u)
            {
                std::vector<double> diffs;
                for (std::size_t k = 1; k < vals.size(); ++k)
                    diffs.push_back(std::abs(vals[k] - vals[k - 1]) * 1000.0);
                std::sort(diffs.begin(), diffs.end());
                step15_mm.push_back(diffs[diffs.size() / 2]);
            }
        }
        std::sort(step15_mm.begin(), step15_mm.end());
        return step15_mm.empty() ? -1.0 : step15_mm[step15_mm.size() / 2];
    };

    const double old_crawl = measureSpeed(false, 0.035);
    const double new_rest  = measureSpeed(true, 0.000);
    const double new_kick  = measureSpeed(true, 0.011);
    const double new_crawl = measureSpeed(true, 0.035);
    const double new_075   = measureSpeed(true, 0.075);
    const double new_150   = measureSpeed(true, 0.150);
    const double new_240   = measureSpeed(true, 0.240);

    EXPECT_LT(new_rest, 6.0);
    EXPECT_NEAR(new_kick, new_rest, 1.0);
    EXPECT_GT(old_crawl, 18.0);
    EXPECT_LT(new_crawl, 13.0);
    EXPECT_LT(new_crawl, old_crawl - 8.0);
    EXPECT_GT(new_075, new_crawl + 3.0);
    EXPECT_GT(new_150, new_075 + 4.0);
    EXPECT_GT(new_240, new_150 + 1.0);
}

TEST(Tim571PhasorEdgeModelTest, SpatialAr1BeamCorrelationPreservesDefaultsAndCurbsSweepingDriveWander)
{
    // 1. Default zero-change parity: spatial_corr == 0.0 and val_spatial_corr == -1.0 must produce
    //    bit-identical ranges and intensities against legacy lifter_rig_1230 config.
    {
        auto cfg_a = makeTim571PhasorCfg();
        auto cfg_b = makeTim571PhasorCfg();
        ASSERT_DOUBLE_EQ(cfg_a.edge_spot_beam_spatial_corr, 0.0);
        ASSERT_DOUBLE_EQ(cfg_a.edge_spot_val_beam_spatial_corr, -1.0);
        std::mt19937        rng_a(77u), rng_b(77u);
        FiniteSpotEdgeState st_a{}, st_b{};
        for (int sc = 0; sc < 30; ++sc)
        {
            std::vector<float> ra, ia, rb, ib;
            makeStepScan(80u, 40u, 0.60f, 1.25f, ra, ia);
            makeStepScan(80u, 40u, 0.60f, 1.25f, rb, ib);
            applyFiniteSpotEdgePass(cfg_a, kTim571StepRad, ra, st_a, rng_a, &ia, 0.15, 0.0);
            applyFiniteSpotEdgePass(cfg_b, kTim571StepRad, rb, st_b, rng_b, &ib, 0.15, 0.0);
            EXPECT_EQ(ra, rb);
            EXPECT_EQ(ia, ib);
        }
    }

    // 2. Stationary unit-variance spatial AR(1) generator matches target lag-1 correlation.
    {
        std::mt19937        rng(12345u);
        std::vector<double> buf;
        double              sum_x = 0.0, sum_x2 = 0.0, sum_xy = 0.0;
        std::size_t         cnt = 0;
        for (int t = 0; t < 200; ++t)
        {
            sampleSpatialAr1BeamNoise(400u, 0.69, rng, buf);
            for (std::size_t j = 0; j + 1 < buf.size(); ++j)
            {
                sum_x += buf[j];
                sum_x2 += buf[j] * buf[j];
                sum_xy += buf[j] * buf[j + 1];
                ++cnt;
            }
        }
        const double mean = sum_x / static_cast<double>(cnt);
        const double var  = sum_x2 / static_cast<double>(cnt) - mean * mean;
        const double corr = (sum_xy / static_cast<double>(cnt) - mean * mean) / var;
        EXPECT_NEAR(var, 1.0, 0.06);
        EXPECT_NEAR(corr, 0.69, 0.04);
    }

    // 3. Sweeping edge at 0.15 m/s (shifting +2 beams/scan): spatial AR(1) 0.69/0.97 curbs wander vs rho_s=0.
    auto sweepWander = [](double rho_sf, double rho_sv) {
        auto cfg = makeTim571UnifiedCfg();
        cfg.edge_spot_beam_spatial_corr     = rho_sf;
        cfg.edge_spot_val_beam_spatial_corr = rho_sv;
        std::vector<double> steps_mm;
        for (uint32_t seed = 3100u; seed < 3160u; ++seed)
        {
            std::mt19937        rng(seed);
            FiniteSpotEdgeState st{};
            std::vector<double> offs;
            for (int sc = 0; sc < 24; ++sc)
            {
                const std::size_t edge = static_cast<std::size_t>(20 + 2 * sc);
                std::vector<float> r, iv;
                makeStepScan(120u, edge, 0.60f, 1.20f, r, iv);
                applyFiniteSpotEdgePass(cfg, kTim571StepRad, r, st, rng, &iv, 0.15, 0.0);
                double best_off = -1.0;
                for (std::size_t j = edge - 1; j <= edge + 2; ++j)
                {
                    if (r[j] > 0.05f && r[j] < 0.54f) best_off = std::max(best_off, (0.60 - r[j]) * 1000.0);
                }
                if (best_off > 0.0) offs.push_back(best_off);
            }
            if (offs.size() >= 6u)
            {
                std::vector<double> ds;
                for (std::size_t k = 1; k < offs.size(); ++k) ds.push_back(std::abs(offs[k] - offs[k - 1]));
                std::sort(ds.begin(), ds.end());
                steps_mm.push_back(ds[ds.size() / 2]);
            }
        }
        std::sort(steps_mm.begin(), steps_mm.end());
        return steps_mm.empty() ? -1.0 : steps_mm[steps_mm.size() / 2];
    };
    const double w_white   = sweepWander(0.0, -1.0);
    const double w_spatial = sweepWander(0.69, 0.97);
    EXPECT_GT(w_white, 40.0);
    EXPECT_LT(w_spatial, w_white - 10.0);
}

TEST(Tim571PhasorEdgeModelTest, ValidationRejectsInvalidUnifiedPhasorBounds)
{
    std::string err;
    auto        cfg = makeTim571UnifiedCfg();
    EXPECT_TRUE(cfg.validate(err)) << err;

    auto bad = cfg;
    bad.edge_spot_phasor_coarse_overlap_m = -0.1;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_phasor_coarse_width_m = 0.0;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_phasor_fg_near_lock = 1.2;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_phasor_fg_far_lock = 0.5;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_phasor_cancel_drop_amp = 0.6;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_beam_spatial_corr = -0.05;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_beam_spatial_corr = 1.0;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_val_beam_spatial_corr = 1.0;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_phasor_iq_sigma = -0.001;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_phasor_iq_sigma = 0.30;
    EXPECT_FALSE(bad.validate(err));
    // Negative edge_spot_val_beam_spatial_corr means reuse edge_spot_beam_spatial_corr and is valid.
    auto reuse_ok = cfg;
    reuse_ok.edge_spot_val_beam_spatial_corr = -1.0;
    EXPECT_TRUE(reuse_ok.validate(err)) << err;
}

TEST(Tim571PhasorEdgeModelTest, Lifter1231Eliminates287mFalseShortAndHits2445mMarkedPhase)
{
    auto cfg = makeTim571UnifiedCfg();
    cfg.edge_spot_phasor_coarse_overlap_m         = 2.66;
    cfg.edge_spot_phasor_coarse_width_m           = 0.08;
    cfg.edge_spot_phasor_fg_near_lock             = 0.50;
    cfg.edge_spot_phasor_cancel_drop_amp          = 0.03;
    cfg.edge_spot_phasor_iq_sigma                 = 0.003;
    cfg.edge_spot_phasor_coarse_centroid_fallback = true;
    cfg.edge_spot_beam_spatial_corr               = 0.69;
    cfg.edge_spot_val_beam_spatial_corr           = 0.97;

    // 1. Condition (1): 2.87 m gap (F3_l 1.8*P) must have <= 1% unmarked SHORT across 120 edges.
    int short_287 = 0, tot_287 = 0;
    for (uint32_t seed = 8100u; seed < 8220u; ++seed)
    {
        std::mt19937        rng(seed);
        FiniteSpotEdgeState st{};
        for (int k = 0; k < 20; ++k)
        {
            std::vector<float> r, iv;
            makeStepScan(80u, 40u, 0.43f, 2.87f, r, iv);
            applyFiniteSpotEdgePass(cfg, kTim571StepRad, r, st, rng, &iv, 0.0, 0.0);
            bool gs = false;
            for (std::size_t j = 39u; j <= 42u; ++j)
            {
                if (r[j] > 0.05f && r[j] < 0.43f - 0.06f) gs = true;
            }
            if (gs) ++short_287;
            ++tot_287;
        }
    }
    EXPECT_LE(100.0 * short_287 / tot_287, 1.0);

    // 2. Under exact equal-echo fg_near_lock=0.50 (no single-wheel fit), 2.445 m gap (rn=0.684 m)
    //    reaches a standing bit-15 marked 0.35..0.41 m short phase at ~60..80% duty while keeping
    //    all pulls bounded near P/4 (<= 0.43 m).
    double best_duty = 0.0;
    double max_pull  = 0.0;
    for (int iu = 0; iu < 160; ++iu)
    {
        const double        uf = -0.5 + 2.5 * static_cast<double>(iu) / 159.0;
        std::mt19937        rng(9000u + static_cast<uint32_t>(iu));
        FiniteSpotEdgeState st{};
        std::vector<float>  r0, i0;
        makeStepScan(80u, 40u, 0.684f, 2.445f, r0, i0);
        applyFiniteSpotEdgePass(cfg, kTim571StepRad, r0, st, rng, &i0, 0.0, 0.0);
        // Pin standing edge phase uf and nominal remission uv=0 at beam 41 (j1 = edge + 1).
        st.u_beam_fire[41] = static_cast<float>(uf);
        st.u_beam_val[41]  = 0.0f;
        int hits = 0;
        for (int k = 0; k < 120; ++k)
        {
            std::vector<float> r, iv;
            makeStepScan(80u, 40u, 0.684f, 2.445f, r, iv);
            applyFiniteSpotEdgePass(cfg, kTim571StepRad, r, st, rng, &iv, 0.0, 0.0);
            const double pull_m = 0.684 - static_cast<double>(r[41]);
            if (r[41] > 0.05f && pull_m > 0.06) max_pull = std::max(max_pull, pull_m);
            if (r[41] > 0.05f && iv[41] >= 32768.0f && pull_m >= 0.35 && pull_m <= 0.41) ++hits;
        }
        best_duty = std::max(best_duty, 100.0 * static_cast<double>(hits) / 120.0);
    }
    EXPECT_GE(best_duty, 55.0);
    EXPECT_LE(max_pull, 0.43);
}

TEST(Tim571PhasorEdgeModelTest, EqualEchoCoarseLockBoundsPullToQuarterPeriodAndPreservesBetween)
{
    auto cfg = makeTim571UnifiedCfg();
    cfg.edge_spot_phasor_coarse_overlap_m         = 2.66;
    cfg.edge_spot_phasor_coarse_width_m           = 0.12;
    cfg.edge_spot_phasor_fg_near_lock             = 0.50;
    cfg.edge_spot_phasor_coarse_centroid_fallback = true;
    cfg.edge_spot_beam_spatial_corr               = 0.69;
    cfg.edge_spot_val_beam_spatial_corr           = 0.97;

    // 1. Cabinet at rn = 0.93 m across all critical gaps (0.82..0.98 and 2.45..2.87 m):
    //    equal-echo lock (Re(z) >= 0) bounds SHORT pull to <= P/4 + noise (< 0.43 m) -> 0 readings < 0.50 m.
    const double gaps[] = {0.82, 0.88, 0.92, 0.98, 1.20, 2.45, 2.50, 2.60, 2.75, 2.87};
    double       max_pull = 0.0;
    int          lt05_cnt = 0;
    for (double gap : gaps)
    {
        for (uint32_t s = 0u; s < 150u; ++s)
        {
            std::mt19937        rng(61000u + static_cast<uint32_t>(gap * 100.0) * 500u + s);
            FiniteSpotEdgeState st{};
            std::vector<float>  r, iv;
            makeStepScan(80u, 40u, 0.93f, static_cast<float>(gap), r, iv);
            applyFiniteSpotEdgePass(cfg, kTim571StepRad, r, st, rng, &iv, 0.0, 0.0);
            for (std::size_t j = 39u; j <= 43u; ++j)
            {
                if (r[j] > 0.05f && r[j] < 0.93f - 0.06f)
                {
                    max_pull = std::max(max_pull, 0.93 - static_cast<double>(r[j]));
                    if (r[j] < 0.50f) ++lt05_cnt;
                }
            }
        }
    }
    EXPECT_EQ(lt05_cnt, 0);
    EXPECT_LE(max_pull, 0.43);

    // 2. Centroid fallback (r_mean) preserves k=1 BETWEEN unwraps at 2.48 m compared to binary rf.
    auto cfg_rf                                   = cfg;
    cfg_rf.edge_spot_phasor_coarse_centroid_fallback = false;
    int betw_rmean = 0, betw_rf = 0;
    for (uint32_t s = 0u; s < 250u; ++s)
    {
        std::mt19937        rng1(71000u + s), rng2(71000u + s);
        FiniteSpotEdgeState st1{}, st2{};
        std::vector<float>  r1, i1, r2, i2;
        makeStepScan(80u, 40u, 0.65f, 2.48f, r1, i1);
        makeStepScan(80u, 40u, 0.65f, 2.48f, r2, i2);
        applyFiniteSpotEdgePass(cfg, kTim571StepRad, r1, st1, rng1, &i1, 0.0, 0.0);
        applyFiniteSpotEdgePass(cfg_rf, kTim571StepRad, r2, st2, rng2, &i2, 0.0, 0.0);
        for (std::size_t j = 40u; j <= 42u; ++j)
        {
            if (r1[j] > 0.65f + 0.06f && r1[j] < 0.65f + 2.48f - 0.06f) { ++betw_rmean; break; }
        }
        for (std::size_t j = 40u; j <= 42u; ++j)
        {
            if (r2[j] > 0.65f + 0.06f && r2[j] < 0.65f + 2.48f - 0.06f) { ++betw_rf; break; }
        }
    }
    EXPECT_GT(betw_rmean, betw_rf + 20);
}

}  // namespace
}  // namespace gazebo_sim
