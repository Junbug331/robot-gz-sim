#include <gazebo_sim_policy/SweptLidarGhostModel.h>
#include <gazebo_sim_policy/SweptLidarNoiseModel.h>
#include <gazebo_sim_policy/SweptLidarPoseHistory.h>

#include <cmath>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(SweptLidarNoiseModelTest, BeamOffsetsAreMonotonicAndMatchRealSensorSweeps)
{
    // SICK TiM571: 270 deg at 15 Hz -> 66.667 ms period, 50.000 ms active sweep across 811 beams.
    const int64_t tim571_sweep_ns = 50000000LL;
    EXPECT_EQ(computeBeamOffsetUs(0u, 811u, tim571_sweep_ns, false), 0);
    EXPECT_EQ(computeBeamOffsetUs(810u, 811u, tim571_sweep_ns, false), 50000);
    int32_t prev = -1;
    for (uint32_t i = 0; i < 811u; ++i)
    {
        const int32_t us = computeBeamOffsetUs(i, 811u, tim571_sweep_ns, false);
        EXPECT_GE(us, prev);
        prev = us;
    }

    // STL-27L: 360 deg at 10 Hz -> 100.000 ms period across 720 beams.
    const int64_t stl27l_sweep_ns = 100000000LL;
    EXPECT_EQ(computeBeamOffsetUs(0u, 720u, stl27l_sweep_ns, true), 0);
    EXPECT_EQ(computeBeamOffsetUs(360u, 720u, stl27l_sweep_ns, true), 50000);
}

TEST(SweptLidarNoiseModelTest, SliceBoundedContinuousOffsetsSatisfyPluginTimingContract)
{
    // Exact contract from test_diff_drive_plugin_policy.cpp ActiveFanTimingAndRevolutionCadence (MUST-F1-1).
    auto check_case = [](uint32_t beams, double rate_hz, uint32_t slices, bool full_circle, int64_t active_ns,
                         int64_t expected_span_ns) {
        const int64_t period_ns = std::llround(1e9 / rate_hz);
        auto slice_ns = [&](uint32_t k) -> int64_t {
            if (slices == 1u) return 0;
            return computeSweptSliceOffsetNs(k, slices, period_ns, active_ns, full_circle);
        };
        const int64_t span_ns = slices == 1u ? 0 : slice_ns(slices - 1u);
        ASSERT_EQ(span_ns, expected_span_ns);

        std::vector<int32_t> offsets(beams, -1);
        for (uint32_t k = 0; k < slices; ++k)
        {
            const uint32_t i_begin = (static_cast<uint64_t>(k) * beams) / slices;
            const uint32_t i_end = ((static_cast<uint64_t>(k) + 1u) * beams) / slices;
            const int64_t t0 = slice_ns(k);
            const int64_t t1 = (k + 1u < slices) ? slice_ns(k + 1u) : span_ns;
            for (uint32_t i = i_begin; i < i_end; ++i)
            {
                offsets[i] = computeSliceBeamOffsetUs(i, i_begin, i_end, t0, t1, span_ns);
            }
        }
        EXPECT_EQ(offsets.front(), 0);
        EXPECT_EQ(offsets.back() - offsets.front(), span_ns / 1000);
        EXPECT_TRUE(std::is_sorted(offsets.begin(), offsets.end()));
        for (uint32_t k = 0; k < slices; ++k)
        {
            EXPECT_EQ(offsets[k * beams / slices], static_cast<int32_t>(slice_ns(k) / 1000));
        }
        if (slices > 1u && beams / slices > 2u)
        {
            const uint32_t mid = (beams / slices) / 2u;
            // Non-final slice must produce strictly increasing intra-slice timestamps (continuous sweep).
            EXPECT_GT(offsets[mid], offsets[0]);
            EXPECT_LT(offsets[mid], offsets[beams / slices]);
        }
    };

    check_case(811u, 15.0, 20u, false, 50000000LL, 50000000LL);
    check_case(720u, 10.0, 20u, true, 100000000LL, 95000000LL);
    check_case(811u, 15.0, 20u, false, 66481482LL, 66481482LL);
    check_case(811u, 15.0, 1u, false, 50000000LL, 0LL);
    check_case(720u, 15.0, 100u, true, 66666667LL, 66000000LL);
}

TEST(SweptLidarNoiseModelTest, ExactSliceTimingAndZeroRevolutionPhaseDriftOver1000Revs)
{
    struct Preset
    {
        const char *name;
        double      rate_hz;
        double      fov_deg;
        uint32_t    slices;
        int64_t     expected_span_ns;
    };
    const Preset presets[] = {
        {"TiM571_15Hz_270deg_20sl", 15.0, 270.0, 20u, 50000000LL},
        {"STL27L_10Hz_360deg_20sl", 10.0, 360.0, 20u, 95000000LL},
        {"LDS01_5Hz_360deg_20sl", 5.0, 360.0, 20u, 190000000LL},
        {"FullCircle_15Hz_360deg_100sl", 15.0, 360.0, 100u, 66000000LL},
    };

    // High-slice full-circle scans must not clamp slice spacing to >= 1 ms.
    EXPECT_EQ(computeSweptSliceOffsetNs(1u, 100u, 66666667LL, 66666667LL, true), 666667LL);
    EXPECT_EQ(computeSweptSliceOffsetNs(99u, 100u, 66666667LL, 66666667LL, true), 66000000LL);

    constexpr int kRevs = 1000;
    for (int64_t dt_ns : {1000000LL, 2000000LL})
    {
        for (const Preset &p : presets)
        {
            SCOPED_TRACE(::testing::Message() << p.name << " dt_ns=" << dt_ns);
            const bool    full_circle = std::abs(p.fov_deg) >= 359.5;
            const int64_t period_ns   = static_cast<int64_t>(std::llround(1e9 / p.rate_hz));
            const int64_t active_ns =
                full_circle ? period_ns : static_cast<int64_t>(std::llround(period_ns * (std::abs(p.fov_deg) / 360.0)));

            ASSERT_EQ(computeSweptSliceOffsetNs(0u, p.slices, period_ns, active_ns, full_circle), 0LL);
            ASSERT_EQ(computeSweptSliceOffsetNs(p.slices - 1u, p.slices, period_ns, active_ns, full_circle),
                      p.expected_span_ns);

            int64_t  scan_start = dt_ns;
            uint32_t next_slice = 0u;
            int64_t  sim_ns     = 0LL;
            int64_t  first_start = -1LL;
            int64_t  last_start  = -1LL;
            int      completed   = 0;

            while (completed < kRevs)
            {
                sim_ns += dt_ns;
                int64_t target_ns =
                    scan_start + computeSweptSliceOffsetNs(next_slice, p.slices, period_ns, active_ns, full_circle);
                if (sim_ns < target_ns) continue;

                bool published_this_tick = false;
                do
                {
                    const int64_t sample_ns = target_ns;
                    if (++next_slice == p.slices)
                    {
                        if (first_start < 0) first_start = scan_start;
                        EXPECT_EQ(sample_ns - scan_start, p.expected_span_ns);
                        EXPECT_GE(sim_ns - sample_ns, 0LL);
                        EXPECT_LE(sim_ns - sample_ns, dt_ns);
                        last_start          = scan_start;
                        scan_start          = advanceSweptScanStartNs(scan_start, period_ns, sim_ns);
                        next_slice          = 0u;
                        published_this_tick = true;
                        ++completed;
                    }
                    target_ns =
                        scan_start + computeSweptSliceOffsetNs(next_slice, p.slices, period_ns, active_ns, full_circle);
                } while (target_ns <= sim_ns && (!published_this_tick || next_slice + 1u < p.slices));
            }

            // Exact zero cumulative phase drift across 1,000 revolutions.
            const int64_t total_elapsed = last_start - first_start;
            EXPECT_EQ(total_elapsed, static_cast<int64_t>(kRevs - 1) * period_ns);
            EXPECT_DOUBLE_EQ(static_cast<double>(total_elapsed) / static_cast<double>(kRevs - 1),
                             static_cast<double>(period_ns));
        }
    }

    // Sim-time jump skips whole missed revolutions while preserving exact revolution phase.
    const int64_t start0 = 1000000LL;
    const int64_t period = 66666667LL;
    const int64_t jumped = advanceSweptScanStartNs(start0, period, start0 + 5LL * period + 123456LL);
    EXPECT_EQ(jumped, start0 + 5LL * period);
}

TEST(SweptLidarNoiseModelTest, ContinuousMotionDistortionDeskewsStraightWallExactly)
{
    // Robot spins at 1.2 rad/s and translates at 0.8 m/s while scanning a straight wall at x = 3.5 m.
    const SweptPose2D start_pose{0.0, 0.0, 0.0};
    const SweptTwist2D twist{0.8, 0.0, 1.2};
    const double wall_x_m = 3.5;
    const uint32_t num_beams = 811u;
    const int64_t active_sweep_ns = 50000000LL;
    constexpr double kPi = 3.14159265358979323846;

    double sq_err_raw = 0.0;
    double sq_err_deskewed = 0.0;
    int count = 0;

    for (uint32_t i = 0; i < num_beams; ++i)
    {
        const double bearing = (-135.0 + (270.0 * static_cast<double>(i) / 810.0)) * kPi / 180.0;
        const int32_t off_us = computeBeamOffsetUs(i, num_beams, active_sweep_ns, false);
        const double dt_s = static_cast<double>(off_us) * 1e-6;
        const SweptPose2D beam_pose = interpolateSweptPose2D(start_pose, twist, dt_s);
        const double ray_yaw = beam_pose.yaw_rad + bearing;
        const double cos_r = std::cos(ray_yaw);
        if (cos_r <= 0.35) continue;

        const double true_r = (wall_x_m - beam_pose.x_m) / cos_r;
        if (true_r <= 0.1 || true_r >= 10.0) continue;

        // Raw point projected assuming static start_pose shows real motion distortion.
        const double x_raw = start_pose.x_m + true_r * std::cos(start_pose.yaw_rad + bearing);
        const double err_raw = x_raw - wall_x_m;
        sq_err_raw += err_raw * err_raw;

        // Deskewed point using exact per-beam pose recovers the wall identically.
        const double x_de = beam_pose.x_m + true_r * std::cos(beam_pose.yaw_rad + bearing);
        const double err_de = x_de - wall_x_m;
        sq_err_deskewed += err_de * err_de;
        ++count;
    }

    ASSERT_GT(count, 200);
    const double rms_raw = std::sqrt(sq_err_raw / count);
    const double rms_de = std::sqrt(sq_err_deskewed / count);
    EXPECT_GT(rms_raw, 0.05);
    EXPECT_LT(rms_de, 1e-9);
}

TEST(SweptLidarNoiseModelTest, DistanceProportionalRangeNoiseMatchesAnalyticSigma)
{
    SweptLidarNoiseConfig cfg{};
    cfg.range_noise_std_m = 0.003;
    cfg.range_noise_per_m = 0.001;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    std::mt19937 rng(12345u);
    std::normal_distribution<double> zdist(0.0, 1.0);

    for (double true_r : {1.0, 10.0})
    {
        const double expected_sigma = rangeNoiseSigma(cfg, true_r);
        double sum = 0.0;
        double sum_sq = 0.0;
        constexpr int kSamples = 20000;
        for (int i = 0; i < kSamples; ++i)
        {
            const double noisy = applyRangeNoise(cfg, true_r, zdist(rng));
            const double diff = noisy - true_r;
            sum += diff;
            sum_sq += diff * diff;
        }
        const double mean = sum / kSamples;
        const double emp_std = std::sqrt(sum_sq / kSamples - mean * mean);
        EXPECT_NEAR(emp_std, expected_sigma, 0.05 * expected_sigma);
    }

    // Out-of-bounds hits return 0.0.
    EXPECT_DOUBLE_EQ(applyRangeNoise(cfg, 0.02, 0.0), 0.0);
    EXPECT_DOUBLE_EQ(applyRangeNoise(cfg, 30.0, 0.0), 0.0);
}

TEST(SweptLidarNoiseModelTest, EdgeVeilingPerturbsSharpDiscontinuityOnlyWhenEnabled)
{
    // Foreground caster at 1.10 m next to background wall at 4.50 m.
    const std::vector<float> base_scan = {4.50f, 4.50f, 1.10f, 1.10f, 1.10f, 4.50f, 4.50f};

    SweptLidarNoiseConfig off_cfg{};
    off_cfg.edge_veiling_prob = 0.0;
    auto scan_off = base_scan;
    std::mt19937 rng1(77u);
    applyEdgeVeilingPass(off_cfg, scan_off, rng1);
    EXPECT_EQ(scan_off, base_scan);

    SweptLidarNoiseConfig on_cfg{};
    on_cfg.edge_veiling_prob = 1.0;
    on_cfg.edge_jump_m = 0.25;
    on_cfg.edge_veiling_min_frac = 0.20;
    on_cfg.edge_veiling_max_frac = 0.60;
    auto scan_on = base_scan;
    std::mt19937 rng2(77u);
    applyEdgeVeilingPass(on_cfg, scan_on, rng2);

    // Edge beams (indices 2 and 4) become mixed-pixel returns strictly between 1.10 and 4.50 m;
    // interior caster beam (index 3) and background wall beams stay untouched.
    EXPECT_GT(scan_on[2], 1.10f + 0.19f * (4.50f - 1.10f));
    EXPECT_LT(scan_on[2], 1.10f + 0.61f * (4.50f - 1.10f));
    EXPECT_GT(scan_on[4], 1.10f + 0.19f * (4.50f - 1.10f));
    EXPECT_LT(scan_on[4], 1.10f + 0.61f * (4.50f - 1.10f));
    EXPECT_FLOAT_EQ(scan_on[3], 1.10f);
    EXPECT_FLOAT_EQ(scan_on[0], 4.50f);
    EXPECT_FLOAT_EQ(scan_on[6], 4.50f);
}

TEST(SweptLidarNoiseModelTest, RejectsInvalidConfigs)
{
    std::string err;
    SweptLidarNoiseConfig bad_range{};
    bad_range.max_range_m = bad_range.min_range_m;
    EXPECT_FALSE(bad_range.validate(err));

    SweptLidarNoiseConfig bad_sigma{};
    bad_sigma.range_noise_per_m = -0.001;
    EXPECT_FALSE(bad_sigma.validate(err));

    SweptLidarNoiseConfig bad_prob{};
    bad_prob.edge_veiling_prob = 1.5;
    EXPECT_FALSE(bad_prob.validate(err));

    SweptLidarNoiseConfig bad_frac{};
    bad_frac.edge_veiling_min_frac = 0.8;
    bad_frac.edge_veiling_max_frac = 0.2;
    EXPECT_FALSE(bad_frac.validate(err));

    SweptLidarNoiseConfig bad_tail{};
    bad_tail.heavy_tail_prob = 1.1;
    EXPECT_FALSE(bad_tail.validate(err));

    SweptLidarNoiseConfig bad_burst{};
    bad_burst.burst_dropout_prob = 0.01;
    bad_burst.burst_dropout_max_len = 0u;
    EXPECT_FALSE(bad_burst.validate(err));
}

TEST(SweptLidarNoiseModelTest, Tim571HeavyTailAndBurstDropoutMatchSpec)
{
    const std::vector<float> base(4000u, 3.00f);

    // Zero probability leaves scan untouched.
    SweptLidarNoiseConfig off_cfg{};
    auto scan_off = base;
    std::mt19937 rng0(99u);
    applyHeavyTailAndBurstDropoutPass(off_cfg, scan_off, rng0);
    EXPECT_EQ(scan_off, base);

    // TiM571 heavy-tail (0.5%, 12 mm) + burst dropout (0.1%, 1..4 beams).
    SweptLidarNoiseConfig tim_cfg{};
    tim_cfg.range_noise_std_m = 0.003;
    tim_cfg.heavy_tail_prob = 0.05;   // elevated for statistical test power
    tim_cfg.heavy_tail_std_m = 0.012;
    tim_cfg.burst_dropout_prob = 0.02;
    tim_cfg.burst_dropout_max_len = 4u;
    std::string err;
    ASSERT_TRUE(tim_cfg.validate(err)) << err;

    auto scan = base;
    std::mt19937 rng1(1234u);
    applyHeavyTailAndBurstDropoutPass(tim_cfg, scan, rng1);

    int zero_count = 0;
    int tail_hits = 0;
    int max_run = 0;
    int cur_run = 0;
    for (float r : scan)
    {
        if (r == 0.0f)
        {
            ++zero_count;
            ++cur_run;
            max_run = std::max(max_run, cur_run);
        }
        else
        {
            cur_run = 0;
            if (std::abs(r - 3.00f) > 0.005f) ++tail_hits;
        }
    }
    EXPECT_GT(zero_count, 40);
    EXPECT_GE(max_run, 2);
    EXPECT_GT(tail_hits, 50);
}

TEST(SweptLidarNoiseModelTest, ThermalRangeBiasAndDriftMatchesOrnsteinUhlenbeck)
{
    SweptLidarNoiseConfig cfg{};
    cfg.range_noise_std_m = 0.0;
    cfg.range_bias_m = 0.004;
    cfg.range_bias_rw_std = 0.001;
    cfg.range_bias_corr_time_s = 60.0;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    // Constant range bias shifts noise-free measurements identically.
    EXPECT_NEAR(applyRangeNoise(cfg, 3.0, 0.0, 0.0), 3.004, 1e-9);
    EXPECT_NEAR(applyRangeNoise(cfg, 3.0, 0.0, -0.002), 3.002, 1e-9);

    // Ornstein-Uhlenbeck drift stays bounded around stationary sigma = rw_std * sqrt(tau / 2).
    std::mt19937 rng(4242u);
    std::normal_distribution<double> zdist(0.0, 1.0);
    double bias = 0.0;
    double sum_sq = 0.0;
    constexpr int kSteps = 6000;
    for (int i = 0; i < kSteps; ++i)
    {
        bias = stepRangeBiasDrift(bias, cfg, 0.1, zdist(rng));
        sum_sq += bias * bias;
    }
    const double emp_rms = std::sqrt(sum_sq / kSteps);
    const double expected_rms = cfg.range_bias_rw_std * std::sqrt(cfg.range_bias_corr_time_s * 0.5);
    EXPECT_GT(emp_rms, 0.5 * expected_rms);
    EXPECT_LT(emp_rms, 1.5 * expected_rms);

    SweptLidarNoiseConfig bad_drift{};
    bad_drift.range_bias_rw_std = -0.001;
    EXPECT_FALSE(bad_drift.validate(err));
}

TEST(SweptLidarNoiseModelTest, ContinuousPerBeamInterpEliminatesSliceStepJumpsAndTickLag)
{
    // Spinning 20-slice TiM571 (811 beams, 15 Hz, 50 ms active sweep) on a 1 kHz physics clock
    // scanning a straight wall at x = 3.5 m. Each slice's pose arrives at ceil(target_ns / 1ms),
    // creating <= 1 ms tick lag plus 2.63 ms intra-slice quantization if not interpolated.
    constexpr double   kPi        = 3.14159265358979323846;
    constexpr uint32_t kBeams     = 811u;
    constexpr uint32_t kSlices    = 20u;
    constexpr int64_t  kSweepNs   = 50000000LL;
    constexpr double   kWallX     = 3.5;
    const SweptPose2D  start_pose{0.0, 0.0, 0.0};
    const SweptTwist2D twist{0.4, -0.2, 1.5};

    auto slice_ns = [&](uint32_t k) -> int64_t {
        return std::llround(static_cast<double>(k) * static_cast<double>(kSweepNs) / (kSlices - 1u));
    };

    std::vector<double> x_err_discrete(kBeams, 0.0);
    std::vector<double> x_err_interp(kBeams, 0.0);
    std::vector<bool>   valid(kBeams, false);

    for (uint32_t k = 0; k < kSlices; ++k)
    {
        const uint32_t i_begin   = (static_cast<uint64_t>(k) * kBeams) / kSlices;
        const uint32_t i_end     = ((static_cast<uint64_t>(k) + 1u) * kBeams) / kSlices;
        const int64_t  t0_ns     = slice_ns(k);
        const int64_t  t1_ns     = (k + 1u < kSlices) ? slice_ns(k + 1u) : kSweepNs;
        // 1 kHz physics tick on or after nominal slice deadline (introduces <= 1 ms tick lag).
        const int64_t  pose_ns   = ((t0_ns + 999999LL) / 1000000LL) * 1000000LL;
        const SweptPose2D slice_pose = interpolateSweptPose2D(start_pose, twist, static_cast<double>(pose_ns) * 1e-9);

        for (uint32_t i = i_begin; i < i_end; ++i)
        {
            const double  bearing = (-45.0 + 270.0 * static_cast<double>(i) / 810.0) * kPi / 180.0;
            const int32_t beam_us = computeSliceBeamOffsetUs(i, i_begin, i_end, t0_ns, t1_ns, kSweepNs);
            const double  true_t  = static_cast<double>(beam_us) * 1e-6;
            const SweptPose2D true_pose = interpolateSweptPose2D(start_pose, twist, true_t);

            const double dt_s = computeClampedBeamDtS(beam_us, pose_ns, 0.025);
            const SweptPose2D interp_pose = interpolateSweptPose2D(slice_pose, twist, dt_s);

            const double cos_true = std::cos(true_pose.yaw_rad + bearing);
            if (cos_true <= 0.5) continue;

            const double r_disc   = (kWallX - slice_pose.x_m) / std::cos(slice_pose.yaw_rad + bearing);
            const double r_interp = (kWallX - interp_pose.x_m) / std::cos(interp_pose.yaw_rad + bearing);
            if (r_disc <= 0.1 || r_interp <= 0.1) continue;

            // Deskew both scans using the emitted per-beam timestamp pose (true_pose).
            const double x_disc = true_pose.x_m + r_disc * std::cos(true_pose.yaw_rad + bearing);
            const double x_int  = true_pose.x_m + r_interp * std::cos(true_pose.yaw_rad + bearing);
            x_err_discrete[i]   = x_disc - kWallX;
            x_err_interp[i]     = x_int - kWallX;
            valid[i]            = true;
        }
    }

    double sq_disc = 0.0;
    double sq_int  = 0.0;
    double max_jump_disc = 0.0;
    double max_jump_int  = 0.0;
    int    n_valid = 0;
    for (uint32_t i = 0; i < kBeams; ++i)
    {
        if (!valid[i]) continue;
        sq_disc += x_err_discrete[i] * x_err_discrete[i];
        sq_int += x_err_interp[i] * x_err_interp[i];
        ++n_valid;
        if (i > 0 && valid[i - 1])
        {
            max_jump_disc = std::max(max_jump_disc, std::abs(x_err_discrete[i] - x_err_discrete[i - 1]));
            max_jump_int  = std::max(max_jump_int, std::abs(x_err_interp[i] - x_err_interp[i - 1]));
        }
    }
    ASSERT_GT(n_valid, 200);
    EXPECT_GT(std::sqrt(sq_disc / n_valid), 0.002);
    EXPECT_LT(std::sqrt(sq_int / n_valid), 1e-6);
    EXPECT_GT(max_jump_disc, 0.004);
    EXPECT_LT(max_jump_int, 1e-6);

    // Clamping bounds oversized clock jumps cleanly; static robot has exact zero shift.
    EXPECT_DOUBLE_EQ(computeClampedBeamDtS(50000, 0, 0.025), 0.025);
    EXPECT_DOUBLE_EQ(computeClampedBeamDtS(0, 100000000LL, 0.025), -0.025);
    const SweptPose2D static_pose = interpolateSweptPose2D(start_pose, SweptTwist2D{}, 0.002);
    EXPECT_DOUBLE_EQ(static_pose.x_m, start_pose.x_m);
    EXPECT_DOUBLE_EQ(static_pose.y_m, start_pose.y_m);
    EXPECT_DOUBLE_EQ(static_pose.yaw_rad, start_pose.yaw_rad);
}

TEST(SweptLidarNoiseModelTest, LowRemissionSurfacePatternAndRangeAttenuation)
{
    const auto tokens = parsePipePatterns(" dark | BLACK | rubber | tire | mat ");
    ASSERT_EQ(tokens.size(), 5u);
    EXPECT_TRUE(matchesAnyPatternCaseInsensitive("dark_rubber_bumper", tokens));
    EXPECT_TRUE(matchesAnyPatternCaseInsensitive("Black_Mat_0/col", tokens));
    EXPECT_TRUE(matchesAnyPatternCaseInsensitive("caster_0_tire_shoulder_col", tokens));
    EXPECT_FALSE(matchesAnyPatternCaseInsensitive("warehouse_north_wall/col", tokens));
    EXPECT_FALSE(matchesAnyPatternCaseInsensitive("steel_rack_post", tokens));
    EXPECT_FALSE(matchesAnyPatternCaseInsensitive("", tokens));

    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m = 0.05;
    cfg.max_range_m = 25.0;
    std::string err;

    // Disabled (0.0) keeps full 25 m range on low-remission hits.
    cfg.low_remission_max_range_m = 0.0;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(applyLowRemissionRangeLimit(cfg, 15.0, true), 15.0);

    // TiM571 (8.0 m at 10% remission): attenuates > 8.0 m dark hits while preserving <= 8.0 m and normal walls.
    cfg.low_remission_max_range_m = 8.0;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(applyLowRemissionRangeLimit(cfg, 5.0, true), 5.0);
    EXPECT_DOUBLE_EQ(applyLowRemissionRangeLimit(cfg, 8.0, true), 8.0);
    EXPECT_DOUBLE_EQ(applyLowRemissionRangeLimit(cfg, 8.01, true), 0.0);
    EXPECT_DOUBLE_EQ(applyLowRemissionRangeLimit(cfg, 20.0, false), 20.0);

    // STL-27L (10.0 m at 4% black remission).
    cfg.low_remission_max_range_m = 10.0;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(applyLowRemissionRangeLimit(cfg, 9.9, true), 9.9);
    EXPECT_DOUBLE_EQ(applyLowRemissionRangeLimit(cfg, 10.1, true), 0.0);

    // Validation rejects negative or below-min_range values.
    cfg.low_remission_max_range_m = -1.0;
    EXPECT_FALSE(cfg.validate(err));
    cfg.low_remission_max_range_m = 0.02;
    EXPECT_FALSE(cfg.validate(err));
}

TEST(SweptLidarNoiseModelTest, GrazingAngleScatterDropoutAndStrayClutterAreDefaultSafeAndPhysical)
{
    constexpr double kDtheta = 0.3333 * 3.14159265358979323846 / 180.0;
    // Construct a straight wall at x = 2.0 m scanned across bearings [0..75] deg:
    // near 0 deg incidence is perpendicular (|tan_inc| ~ 0), near 75 deg incidence is steep grazing (|tan_inc| ~ 3.7).
    std::vector<float> base_wall(225u, 0.0f);
    for (std::size_t i = 0; i < base_wall.size(); ++i)
    {
        const double th = static_cast<double>(i) * kDtheta;
        base_wall[i]    = static_cast<float>(2.0 / std::cos(th));
    }

    // Default config (grazing & clutter disabled): exact bit-identical no-op.
    SweptLidarNoiseConfig off_cfg{};
    auto                  scan_off = base_wall;
    std::mt19937          rng0(101u);
    applyGrazingAndClutterPass(off_cfg, kDtheta, scan_off, rng0);
    EXPECT_EQ(scan_off, base_wall);

    // Grazing scatter enabled: perpendicular beams (< 10 deg) remain untouched while grazing beams (> 60 deg) scatter.
    SweptLidarNoiseConfig grazing_cfg{};
    grazing_cfg.grazing_noise_scale_m  = 0.008;
    grazing_cfg.grazing_grad_threshold = 0.25;
    grazing_cfg.grazing_dropout_prob   = 0.20;
    std::string err;
    ASSERT_TRUE(grazing_cfg.validate(err)) << err;

    auto         scan_g = base_wall;
    std::mt19937 rng1(202u);
    applyGrazingAndClutterPass(grazing_cfg, kDtheta, scan_g, rng1);

    int perp_changed    = 0;
    int grazing_changed = 0;
    int grazing_drops   = 0;
    for (std::size_t i = 0; i < base_wall.size(); ++i)
    {
        const double deg = static_cast<double>(i) * 0.3333;
        if (deg < 10.0 && scan_g[i] != base_wall[i]) ++perp_changed;
        if (deg > 60.0)
        {
            if (scan_g[i] != base_wall[i]) ++grazing_changed;
            if (scan_g[i] == 0.0f) ++grazing_drops;
        }
    }
    EXPECT_EQ(perp_changed, 0);
    EXPECT_GT(grazing_changed, 30);
    EXPECT_GT(grazing_drops, 2);

    // Stray clutter injects near-field spurious hits without pushing close real returns farther away.
    SweptLidarNoiseConfig clutter_cfg{};
    clutter_cfg.stray_clutter_prob        = 0.10;
    clutter_cfg.stray_clutter_min_range_m = 0.30;
    clutter_cfg.stray_clutter_max_range_m = 2.00;
    ASSERT_TRUE(clutter_cfg.validate(err)) << err;

    std::vector<float> far_wall(500u, 8.0f);
    std::mt19937       rng2(303u);
    applyGrazingAndClutterPass(clutter_cfg, kDtheta, far_wall, rng2);
    int clutter_hits = 0;
    for (float r : far_wall)
    {
        if (r < 7.99f)
        {
            EXPECT_GE(r, 0.30f);
            EXPECT_LE(r, 2.00f);
            ++clutter_hits;
        }
    }
    EXPECT_GT(clutter_hits, 20);
    EXPECT_LT(clutter_hits, 100);

    // Calibrated realism presets validate cleanly.
    const auto tim_prof = makeSweptLidarRealismConfig("tim571_calibrated");
    EXPECT_TRUE(tim_prof.validate(err)) << err;
    EXPECT_GT(tim_prof.grazing_noise_scale_m, 0.0);
    const auto lds03_prof = makeSweptLidarRealismConfig("lds03_calibrated");
    EXPECT_TRUE(lds03_prof.validate(err)) << err;
    EXPECT_DOUBLE_EQ(lds03_prof.max_range_m, 12.0);
}

TEST(SweptLidarNoiseModelTest, FullCircleScanSpanAndLastSliceReachLastBeamExactTimestamp)
{
    // LDS-02: 360 beams @ 5 Hz (200 ms period) -> beam 359 at 359/360 * 200 ms = 199,444.444 us.
    EXPECT_EQ(computeSweptScanSpanNs(360u, 200000000LL, true), 199444444LL);
    EXPECT_EQ(computeSweptSliceOffsetNs(19u, 20u, 200000000LL, 200000000LL, true, 360u), 199444444LL);
    EXPECT_EQ(computeBeamOffsetUs(359u, 360u, 200000000LL, true), 199444);

    // LDS-03: 400 beams @ 10 Hz (100 ms period) -> beam 399 at 399/400 * 100 ms = 99,750 us.
    EXPECT_EQ(computeSweptScanSpanNs(400u, 100000000LL, true), 99750000LL);
    EXPECT_EQ(computeSweptSliceOffsetNs(19u, 20u, 100000000LL, 100000000LL, true, 400u), 99750000LL);
    EXPECT_EQ(computeBeamOffsetUs(399u, 400u, 100000000LL, true), 99750);

    // TiM571 partial FOV (811 beams, 270 deg, 50 ms active sweep) unchanged.
    EXPECT_EQ(computeSweptScanSpanNs(811u, 50000000LL, false), 50000000LL);
    EXPECT_EQ(computeSweptSliceOffsetNs(19u, 20u, 66666667LL, 50000000LL, false, 811u), 50000000LL);
    EXPECT_EQ(computeBeamOffsetUs(810u, 811u, 50000000LL, false), 50000);
}

TEST(SweptLidarNoiseModelTest, LoneGhostDefaultOffIsBitIdenticalAndIsolatedRng)
{
    SweptLidarGhostConfig cfg{};
    std::string           err;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(cfg.lone_ghost_rate_per_scan, 0.0);

    LidarScanGeometry2D geom{};
    geom.num_beams           = 811u;
    geom.angle_min_rad       = -0.7853981633974483;
    geom.angle_increment_rad = (4.712388980384690) / 810.0;
    geom.sweep_direction     = 1;
    geom.min_range_m         = 0.05;
    geom.max_range_m         = 25.0;

    std::vector<float> ranges(811u, 5.0f);
    std::vector<float> intensities(811u, 10000.0f);
    const auto         ranges_before      = ranges;
    const auto         intensities_before = intensities;

    std::mt19937                 ghost_rng(42u);
    const std::mt19937           rng_before = ghost_rng;
    SweptLidarGhostTracker       tracker;
    std::vector<LidarGhostEvent> events;

    tracker.stepScan(cfg, geom, {0.0, 0.0, 0.0}, 100000000LL, 1u, 1u, "lidar_1_link", {}, ghost_rng,
                     ranges, intensities, &events);
    EXPECT_EQ(ranges, ranges_before);
    EXPECT_EQ(intensities, intensities_before);
    EXPECT_TRUE(events.empty());
    EXPECT_EQ(ghost_rng, rng_before);
}

TEST(SweptLidarNoiseModelTest, Rig93TwoSweepLoneGhostReprojectionAndJsonlFormat)
{
    // Exact rig .93 TiM571 (lidar_1) frames 1709 -> 1710 kinematics:
    // base_T_lidar1 = (0.5872, -0.2859), yaw = -134.758 deg.
    // Robot moves (2.1297, 0.1654, -173.97 deg) -> (2.1081, 0.1637, -173.99 deg).
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    auto composeWorldLidar = [&](double bx, double by, double byaw_deg) -> SweptPose2D {
        const double byaw = byaw_deg * kDeg;
        const double c    = std::cos(byaw);
        const double s    = std::sin(byaw);
        const double lx   = 0.58721947;
        const double ly   = -0.28594198;
        const double lyaw = -134.758089 * kDeg;
        return {bx + c * lx - s * ly, by + s * lx + c * ly, wrapPiSwept(byaw + lyaw)};
    };
    const SweptPose2D world_T_lidar_1709 = composeWorldLidar(2.1297, 0.1654, -173.97);
    const SweptPose2D world_T_lidar_1710 = composeWorldLidar(2.1081, 0.1637, -173.99);
    const SweptPose2D world_T_lidar_1711 = composeWorldLidar(2.0845, 0.1616, -174.01);

    LidarScanGeometry2D geom{};
    geom.num_beams           = 811u;
    geom.angle_min_rad       = -45.0 * kDeg;
    geom.angle_increment_rad = (270.0 * kDeg) / 810.0;
    geom.sweep_direction     = 1;
    geom.min_range_m         = 0.05;
    geom.max_range_m         = 25.0;

    LidarGhostCommand cmd{};
    std::string       err;
    ASSERT_TRUE(parseLidarGhostCommand(
        "sensor_id=1 mode=beam range=0.399 bearing_deg=78.32 sweeps=2 intensity=46582 world_anchored=1 tag=rig93_1709",
        cmd, err))
        << err;

    SweptLidarGhostConfig        cfg{};
    SweptLidarGhostTracker       tracker;
    std::mt19937                 ghost_rng(77u);
    std::vector<LidarGhostEvent> events;

    // Sweep 1 (frame 1709): beam at +78.33 deg (idx 370), range 0.399 m, intensity 46582.
    std::vector<float> r1(811u, 2.0f), i1(811u, 10000.0f);
    tracker.stepScan(cfg, geom, world_T_lidar_1709, 48550000000LL, 1709u, 1u, "lidar_1_link", {cmd}, ghost_rng,
                     r1, i1, &events);
    ASSERT_EQ(events.size(), 1u);
    EXPECT_EQ(events[0].beam_idx, 370u);
    EXPECT_NEAR(r1[370u], 0.399f, 1e-4f);
    EXPECT_FLOAT_EQ(i1[370u], 46582.0f);
    EXPECT_NEAR(events[0].world_pt_x_m, 1.261, 0.01);
    EXPECT_NEAR(events[0].world_pt_y_m, 0.696, 0.01);

    // Sweep 2 (frame 1710): same world point reprojects closer in bearing as robot advances ~21.7 mm.
    std::vector<float> r2(811u, 2.0f), i2(811u, 10000.0f);
    tracker.stepScan(cfg, geom, world_T_lidar_1710, 48617000000LL, 1710u, 1u, "lidar_1_link", {}, ghost_rng,
                     r2, i2, &events);
    ASSERT_EQ(events.size(), 2u);
    EXPECT_EQ(events[1].sweep_k, 2u);
    EXPECT_EQ(events[1].lifetime_sweeps, 2u);
    EXPECT_LT(events[1].beam_idx, events[0].beam_idx);
    EXPECT_NEAR(r2[events[1].beam_idx], 0.40f, 0.025f);
    EXPECT_FLOAT_EQ(i2[events[1].beam_idx], 46582.0f);

    // Sweep 3 (frame 1711): expired, scan completely clean.
    std::vector<float> r3(811u, 2.0f), i3(811u, 10000.0f);
    tracker.stepScan(cfg, geom, world_T_lidar_1711, 48684000000LL, 1711u, 1u, "lidar_1_link", {}, ghost_rng,
                     r3, i3, &events);
    EXPECT_EQ(events.size(), 2u);
    EXPECT_FLOAT_EQ(r3[370u], 2.0f);
    EXPECT_EQ(tracker.activeCount(), 0u);

    const std::string line = formatLidarGhostEventJsonl(events[0]);
    EXPECT_NE(line.find("\"kind\":\"scheduled_beam\""), std::string::npos);
    EXPECT_NE(line.find("\"tag\":\"rig93_1709\""), std::string::npos);
    EXPECT_NE(line.find("\"intensity\":46582.0"), std::string::npos);
}

TEST(SweptLidarNoiseModelTest, LoneGhostOpenSpaceClearanceAndCommandValidation)
{
    LidarGhostCommand cmd{};
    std::string       err;
    EXPECT_FALSE(parseLidarGhostCommand("mode=beam range=0.4", cmd, err));
    EXPECT_FALSE(parseLidarGhostCommand("mode=unknown", cmd, err));
    EXPECT_FALSE(parseLidarGhostCommand("mode=beam range=-1 bearing_deg=0", cmd, err));
    EXPECT_TRUE(parseLidarGhostCommand(
        "sensor_id=0 mode=random_ahead min_r=0.5 max_r=2.0 min_bearing_deg=-30 max_bearing_deg=30 sweeps=2 clearance_m=0.3 tag=leg1",
        cmd, err))
        << err;

    // Close real wall at 0.4 m across the entire sector blocks random_ahead in [0.5, 2.0] m.
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    LidarScanGeometry2D geom{};
    geom.num_beams           = 181u;
    geom.angle_min_rad       = -90.0 * kDeg;
    geom.angle_increment_rad = 1.0 * kDeg;
    geom.sweep_direction     = 1;
    geom.min_range_m         = 0.05;
    geom.max_range_m         = 25.0;

    SweptLidarGhostConfig        cfg{};
    SweptLidarGhostTracker       tracker;
    std::mt19937                 ghost_rng(99u);
    std::vector<float>           close_wall(181u, 0.4f), intens(181u, 200.0f);
    std::vector<LidarGhostEvent> events;
    tracker.stepScan(cfg, geom, {0.0, 0.0, 0.0}, 100000000LL, 1u, 0u, "lidar_0_link", {cmd}, ghost_rng,
                     close_wall, intens, &events);
    EXPECT_TRUE(events.empty());

    // Open floor at 6.0 m allows random_ahead to spawn exactly 1 lone ghost lasting 2 sweeps.
    std::vector<float> open_floor(181u, 6.0f), intens2(181u, 200.0f);
    tracker.stepScan(cfg, geom, {0.0, 0.0, 0.0}, 200000000LL, 2u, 0u, "lidar_0_link", {cmd}, ghost_rng,
                     open_floor, intens2, &events);
    ASSERT_EQ(events.size(), 1u);
    EXPECT_GE(events[0].range_m, 0.5);
    EXPECT_LE(events[0].range_m, 2.0);
    EXPECT_EQ(tracker.activeCount(), 1u);

    // Edge-veiling hit capture reports modified beams.
    SweptLidarNoiseConfig ev_cfg{};
    ev_cfg.edge_veiling_prob = 1.0;
    ev_cfg.edge_jump_m       = 0.25;
    std::vector<float>          edge_scan = {1.0f, 1.0f, 4.0f, 4.0f};
    std::mt19937                ev_rng(11u);
    std::vector<EdgeVeilingHit> hits;
    applyEdgeVeilingPass(ev_cfg, edge_scan, ev_rng, &hits);
    ASSERT_EQ(hits.size(), 1u);
    EXPECT_EQ(hits[0].beam_idx, 1u);
    EXPECT_GT(hits[0].mixed_range_m, 1.0);
    EXPECT_LT(hits[0].mixed_range_m, 4.0);
}

TEST(SweptLidarNoiseModelTest, IntensityRangeZeroInvariantHoldsAcrossTenThousandNoisyScans)
{
    SweptLidarNoiseConfig cfg = makeSweptLidarRealismConfig("tim571_calibrated");
    cfg.min_range_m           = 0.05;
    cfg.max_range_m           = 10.0;
    cfg.edge_veiling_prob     = 0.35;
    cfg.heavy_tail_prob       = 0.08;
    cfg.heavy_tail_std_m      = 0.25;
    cfg.burst_dropout_prob    = 0.04;
    cfg.burst_dropout_max_len = 4u;
    cfg.grazing_noise_scale_m = 0.05;
    cfg.grazing_dropout_prob  = 0.25;
    cfg.stray_clutter_prob    = 0.03;
    cfg.normal_intensity      = 10000.0f;
    cfg.low_remission_intensity = 40.0f;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    // 48-beam scan containing near-min beams, grazing slope, sharp depth jump, dark surface, and initial dropouts.
    constexpr std::size_t kBeams = 48u;
    std::vector<float>    base_ranges(kBeams, 0.0f);
    std::vector<float>    base_intens(kBeams, 0.0f);
    for (std::size_t i = 0; i < kBeams; ++i)
    {
        if (i < 8u)
        {
            base_ranges[i] = 0.0f;
            base_intens[i] = 0.0f;
        }
        else if (i < 20u)
        {
            // Oblique wall to trigger grazing scatter & dropout.
            base_ranges[i] = 0.06f + 0.04f * static_cast<float>(i - 8u);
            base_intens[i] = cfg.normal_intensity;
        }
        else if (i < 34u)
        {
            // Sharp jump up to a far wall near max_range_m so heavy-tail can push OOB.
            base_ranges[i] = 9.90f;
            base_intens[i] = cfg.low_remission_intensity;
        }
        else
        {
            base_ranges[i] = 1.20f;
            base_intens[i] = cfg.normal_intensity;
        }
    }

    const double dtheta = (270.0 * 3.14159265358979323846 / 180.0) / 810.0;
    std::mt19937 rng(20261217u);
    uint64_t     dropped_from_valid = 0u;
    uint64_t     clutter_on_empty   = 0u;
    uint64_t     veiled_kept_int    = 0u;

    for (int scan = 0; scan < 10000; ++scan)
    {
        std::vector<float> ranges = base_ranges;
        std::vector<float> intens = base_intens;
        applyEdgeVeilingPass(cfg, ranges, rng, nullptr, &intens);
        applyGrazingAndClutterPass(cfg, dtheta, ranges, rng, &intens);
        applyHeavyTailAndBurstDropoutPass(cfg, ranges, rng, &intens);

        for (std::size_t i = 0; i < kBeams; ++i)
        {
            const bool range_zero = (ranges[i] == 0.0f);
            const bool int_zero   = (intens[i] == 0.0f);
            ASSERT_EQ(range_zero, int_zero)
                << "scan=" << scan << " beam=" << i << " range=" << ranges[i] << " intens=" << intens[i];
            if (base_ranges[i] > 0.0f && range_zero) ++dropped_from_valid;
            if (base_ranges[i] == 0.0f && !range_zero)
            {
                EXPECT_FLOAT_EQ(intens[i], cfg.normal_intensity);
                ++clutter_on_empty;
            }
            if (i == 19u && ranges[i] > base_ranges[i] + 0.5f && intens[i] > 0.0f) ++veiled_kept_int;
        }
    }
    EXPECT_GT(dropped_from_valid, 1000u);
    EXPECT_GT(clutter_on_empty, 500u);
    EXPECT_GT(veiled_kept_int, 100u);
}

TEST(SweptLidarNoiseModelTest, AnalyticGrazingCosIncidenceElevatesNoiseAndDropoutOnOblique80DegWall)
{
    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m            = 0.05;
    cfg.max_range_m            = 25.0;
    cfg.grazing_noise_scale_m  = 0.004;
    cfg.grazing_grad_threshold = 0.04;
    cfg.grazing_dropout_prob   = 0.20;
    cfg.normal_intensity       = 200.0f;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    // Two isolated beams (identical range so neighbor-difference slope would be 0.0!):
    // beam 0: perpendicular hit (cos_inc = 1.0, tan = 0.0)
    // beam 1: 80 deg oblique wall (cos_inc = cos(80 deg) ~= 0.1736, tan ~= 5.67)
    const double cos_80 = std::cos(80.0 * 3.14159265358979323846 / 180.0);
    const std::vector<float> cos_inc = {1.0f, static_cast<float>(cos_80)};
    std::mt19937             rng(20261217u);

    int    perp_drops   = 0;
    int    oblique_drops = 0;
    double oblique_sq   = 0.0;
    int    oblique_kept = 0;
    constexpr int kTrials = 4000;
    for (int t = 0; t < kTrials; ++t)
    {
        std::vector<float> ranges = {3.0f, 3.0f};
        std::vector<float> intens = {200.0f, 120.0f};
        applyGrazingAndClutterPass(cfg, 0.0058, ranges, rng, &intens, &cos_inc);

        // Zero-intensity invariant on every beam.
        ASSERT_EQ(ranges[0] == 0.0f, intens[0] == 0.0f);
        ASSERT_EQ(ranges[1] == 0.0f, intens[1] == 0.0f);

        if (ranges[0] == 0.0f)
        {
            ++perp_drops;
        }
        else
        {
            EXPECT_FLOAT_EQ(ranges[0], 3.0f);
        }

        if (ranges[1] == 0.0f)
        {
            ++oblique_drops;
        }
        else
        {
            const double diff = static_cast<double>(ranges[1]) - 3.0;
            oblique_sq += diff * diff;
            ++oblique_kept;
        }
    }
    EXPECT_EQ(perp_drops, 0);
    const double drop_rate = static_cast<double>(oblique_drops) / static_cast<double>(kTrials);
    EXPECT_GT(drop_rate, 0.14);
    EXPECT_LT(drop_rate, 0.26);
    ASSERT_GT(oblique_kept, 2000);
    const double oblique_std = std::sqrt(oblique_sq / static_cast<double>(oblique_kept));
    // Expected std = grazing_noise_scale_m * (tan(80 deg) - 0.04) ~= 0.004 * 5.63 ~= 0.0225 m.
    EXPECT_GT(oblique_std, 0.017);
    EXPECT_LT(oblique_std, 0.029);
}

TEST(SweptLidarNoiseModelTest, PhysicalIntensityScalingIsMonotonicInCosIncidenceAndPreservesZeroInvariant)
{
    SweptLidarNoiseConfig cfg{};
    cfg.normal_intensity           = 10000.0f;
    cfg.low_remission_intensity    = 1500.0f;
    cfg.physical_intensity_scaling = false;
    cfg.intensity_cos_floor        = 0.15;
    cfg.intensity_range_atten_k    = 0.04;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    // Legacy compatibility when physical_intensity_scaling == false.
    EXPECT_FLOAT_EQ(computeScaledRemissionIntensity(cfg, 0.0, 1.0, false), 0.0f);
    EXPECT_FLOAT_EQ(computeScaledRemissionIntensity(cfg, 3.0, 0.2, false), 10000.0f);
    EXPECT_FLOAT_EQ(computeScaledRemissionIntensity(cfg, 3.0, 0.2, true), 1500.0f);

    // Enable physically-scaled remission intensity: albedo * max(cos_inc, floor) / (1 + k * r^2).
    cfg.physical_intensity_scaling = true;
    EXPECT_FLOAT_EQ(computeScaledRemissionIntensity(cfg, 0.0, 1.0, false), 0.0f);
    const std::vector<double> cosines = {0.15, 0.30, 0.50, 0.70, 0.90, 1.00};
    float                     prev_i  = 0.0f;
    for (double c : cosines)
    {
        const float val = computeScaledRemissionIntensity(cfg, 2.0, c, false);
        EXPECT_GT(val, prev_i);
        prev_i = val;
    }
    // Grazing angles below floor clamp at floor.
    EXPECT_FLOAT_EQ(computeScaledRemissionIntensity(cfg, 2.0, 0.05, false),
                    computeScaledRemissionIntensity(cfg, 2.0, 0.15, false));
    // Monotonic range attenuation and low-remission surface contrast.
    EXPECT_GT(computeScaledRemissionIntensity(cfg, 1.0, 1.0, false),
              computeScaledRemissionIntensity(cfg, 4.0, 1.0, false));
    EXPECT_GT(computeScaledRemissionIntensity(cfg, 2.0, 0.8, false),
              computeScaledRemissionIntensity(cfg, 2.0, 0.8, true));

    // Validation guards for new B2.2 config knobs.
    SweptLidarNoiseConfig bad_jitter = cfg;
    bad_jitter.beam_angle_jitter_rad = -0.001;
    EXPECT_FALSE(bad_jitter.validate(err));
    bad_jitter.beam_angle_jitter_rad = 0.5;
    EXPECT_FALSE(bad_jitter.validate(err));
    SweptLidarNoiseConfig bad_floor = cfg;
    bad_floor.intensity_cos_floor   = 0.0;
    EXPECT_FALSE(bad_floor.validate(err));
    SweptLidarNoiseConfig bad_atten = cfg;
    bad_atten.intensity_range_atten_k = -0.1;
    EXPECT_FALSE(bad_atten.validate(err));
}

TEST(SweptLidarNoiseModelTest, CausalPoseHistoryConstantOmegaLeverArmMatchesAnalyticalWall)
{
    // Constant-omega spin (2.0 rad/s) with an off-center 0.58 m lever arm sampled at 1 kHz.
    // Every interpolated beam ray against an east wall at x = 4.0 m must agree with exact
    // analytical moving-wall geometry to < 0.1 mm.
    constexpr double   kPi         = 3.14159265358979323846;
    constexpr double   kOmegaRadS  = 2.0;
    constexpr double   kLeverArmM  = 0.58;
    constexpr double   kWallXM     = 4.0;
    constexpr uint32_t kBeams      = 720u;
    constexpr int64_t  kSweepNs    = 100000000LL;
    constexpr int64_t  kStartNs    = 1000000LL;

    SweptLidarPoseHistory<> pose_history;
    for (int ms = 1; ms <= 105; ++ms)
    {
        const double t_s     = static_cast<double>(ms - 1) * 1e-3;
        const double yaw_rad = kOmegaRadS * t_s;
        const std::array<double, 3> world_t_lidar{
            kLeverArmM * std::cos(yaw_rad),
            kLeverArmM * std::sin(yaw_rad),
            0.20,
        };
        const std::array<double, 4> world_q_lidar{
            0.0, 0.0, std::sin(0.5 * yaw_rad), std::cos(0.5 * yaw_rad)};
        pose_history.push(static_cast<int64_t>(ms) * 1000000LL, world_t_lidar, world_q_lidar);
    }

    double max_range_err_m = 0.0;
    int    checked_beams   = 0;
    for (uint32_t i = 0u; i < kBeams; ++i)
    {
        const int64_t beam_offset_ns = computeBeamOffsetNs(i, kBeams, kSweepNs, true);
        const int64_t beam_sim_ns    = kStartNs + beam_offset_ns;
        const double  t_s            = static_cast<double>(beam_offset_ns) * 1e-9;
        const double  bearing_rad    = -kPi + static_cast<double>(i) * (2.0 * kPi / static_cast<double>(kBeams));

        const double exact_yaw = kOmegaRadS * t_s;
        const double exact_ox  = kLeverArmM * std::cos(exact_yaw);
        const double exact_dx  = std::cos(exact_yaw + bearing_rad);
        if (exact_dx < 0.35) continue;  // forward hemisphere facing x = +4.0 m wall

        const double exact_range_m = (kWallXM - exact_ox) / exact_dx;

        StampedSe3Pose world_T_beam{};
        ASSERT_TRUE(pose_history.sample(beam_sim_ns, world_T_beam));
        const std::array<double, 3> lidar_dir_vec{std::cos(bearing_rad), std::sin(bearing_rad), 0.0};
        const std::array<double, 3> world_dir_vec =
            rotateVecByQuatXyzw(world_T_beam.world_q_lidar_xyzw, lidar_dir_vec);
        const double sim_range_m = (kWallXM - world_T_beam.world_t_lidar[0]) / world_dir_vec[0];

        max_range_err_m = std::max(max_range_err_m, std::abs(sim_range_m - exact_range_m));
        ++checked_beams;
    }
    ASSERT_GT(checked_beams, 200);
    EXPECT_LT(max_range_err_m, 1e-4) << "max_range_err_m=" << max_range_err_m;
}

TEST(SweptLidarNoiseModelTest, CausalPoseHistoryTracksHighAngularAccelerationWithin0005Deg)
{
    // High angular acceleration (alpha = 20 rad/s^2, changing angular momentum) over 100 ms:
    // theta(t) = theta_0 + w_0 * t + 0.5 * alpha * t^2.
    // Causal 1 kHz SLERP must stay within < 0.005 deg everywhere and vastly beat 5 ms forward extrapolation.
    constexpr double kPi        = 3.14159265358979323846;
    constexpr double kRadToDeg  = 180.0 / kPi;
    constexpr double kTheta0Rad = 0.15;
    constexpr double kOmega0    = 0.40;
    constexpr double kAlpha     = 20.0;

    SweptLidarPoseHistory<> pose_history;
    for (int ms = 1; ms <= 105; ++ms)
    {
        const double t_s     = static_cast<double>(ms - 1) * 1e-3;
        const double yaw_rad = kTheta0Rad + kOmega0 * t_s + 0.5 * kAlpha * t_s * t_s;
        pose_history.push(static_cast<int64_t>(ms) * 1000000LL, {0.0, 0.0, 0.0},
                          {0.0, 0.0, std::sin(0.5 * yaw_rad), std::cos(0.5 * yaw_rad)});
    }

    double max_causal_err_deg = 0.0;
    for (uint32_t i = 0u; i < 1000u; ++i)
    {
        const int64_t offset_ns = computeBeamOffsetNs(i, 1000u, 100000000LL, true);
        const double  t_s       = static_cast<double>(offset_ns) * 1e-9;
        const double  exact_yaw = kTheta0Rad + kOmega0 * t_s + 0.5 * kAlpha * t_s * t_s;

        StampedSe3Pose world_T_beam{};
        ASSERT_TRUE(pose_history.sample(1000000LL + offset_ns, world_T_beam));
        const auto   world_x_axis = rotateVecByQuatXyzw(world_T_beam.world_q_lidar_xyzw, {1.0, 0.0, 0.0});
        const double interp_yaw   = std::atan2(world_x_axis[1], world_x_axis[0]);
        const double err_deg      = std::abs(wrapPiSwept(interp_yaw - exact_yaw)) * kRadToDeg;
        max_causal_err_deg        = std::max(max_causal_err_deg, err_deg);
    }

    // Compare against legacy +5 ms forward linear extrapolation from 1-tick finite difference:
    // error = 0.5 * alpha * (0.005)^2 + alpha * 0.001 * 0.005 = 0.00035 rad (~0.020 deg).
    const double legacy_forward_err_deg = (0.5 * kAlpha * 0.005 * 0.005) * kRadToDeg;
    EXPECT_LT(max_causal_err_deg, 0.005) << "max_causal_err_deg=" << max_causal_err_deg;
    EXPECT_LT(max_causal_err_deg * 20.0, legacy_forward_err_deg);
}

TEST(SweptLidarNoiseModelTest, CausalPoseHistoryApplies3DRollPitchAndExpandsZBand)
{
    // Pure pitch rotation around Y from 0 to -0.20 rad over 10 ms (pitches +X ray upward to +Z).
    SweptLidarPoseHistory<> pose_history;
    for (int ms = 0; ms <= 10; ++ms)
    {
        const double pitch_rad = -0.02 * static_cast<double>(ms);
        pose_history.push(static_cast<int64_t>(ms) * 1000000LL,
                          {0.0, 0.0, 0.20 + 0.002 * static_cast<double>(ms)},
                          {0.0, std::sin(0.5 * pitch_rad), 0.0, std::cos(0.5 * pitch_rad)});
    }

    StampedSe3Pose world_T_mid{};
    ASSERT_TRUE(pose_history.sample(5500000LL, world_T_mid));
    const double expected_pitch = -0.11;
    const auto   world_dir_vec  = rotateVecByQuatXyzw(world_T_mid.world_q_lidar_xyzw, {1.0, 0.0, 0.0});
    EXPECT_NEAR(world_T_mid.world_t_lidar[2], 0.211, 1e-9);
    EXPECT_NEAR(world_dir_vec[0], std::cos(expected_pitch), 1e-9);
    EXPECT_NEAR(world_dir_vec[1], 0.0, 1e-9);
    EXPECT_NEAR(world_dir_vec[2], -std::sin(expected_pitch), 1e-9);

    double z_lo = 0.20;
    double z_hi = 0.20;
    pose_history.expandZBandOverRange(0LL, 10000000LL, 5.0, z_lo, z_hi);
    EXPECT_GT(z_hi, 0.22 + 5.0 * std::sin(0.20));
    EXPECT_LT(z_lo, 0.22 - 5.0 * std::sin(0.20));
}

TEST(SweptLidarNoiseModelTest, GaussianRangeNoiseMatchesTheoreticalMeanAndStd)
{
    // Verify STL-27L realistic Gaussian range noise sigma(r) = sqrt(sigma_0^2 + (sigma_1 * r)^2).
    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m       = 0.03;
    cfg.max_range_m       = 25.0;
    cfg.range_noise_std_m = 0.0045;
    cfg.range_noise_per_m = 0.0022;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    std::mt19937                     rng(20261218u);
    std::normal_distribution<double> z_dist(0.0, 1.0);
    constexpr int                    kSamples = 20000;

    for (double true_r : {1.0, 3.0, 7.0})
    {
        const double expected_sigma = std::hypot(cfg.range_noise_std_m, cfg.range_noise_per_m * true_r);
        double       sum            = 0.0;
        double       sum_sq         = 0.0;
        for (int k = 0; k < kSamples; ++k)
        {
            const double meas = applyRangeNoise(cfg, true_r, z_dist(rng), 0.0);
            const double d    = meas - true_r;
            sum += d;
            sum_sq += d * d;
        }
        const double mean = sum / static_cast<double>(kSamples);
        const double var  = (sum_sq / static_cast<double>(kSamples)) - mean * mean;
        const double std  = std::sqrt(std::max(0.0, var));
        EXPECT_LT(std::abs(mean), 3.0 * expected_sigma / std::sqrt(static_cast<double>(kSamples)))
            << "true_r=" << true_r;
        EXPECT_NEAR(std, expected_sigma, 0.05 * expected_sigma) << "true_r=" << true_r;
    }
}

TEST(SweptLidarNoiseModelTest, MultipathBehindObstaclePassMatchesRealBouncePhysicsAndZeroRngDisabled)
{
    // Disabled (multipath_behind_prob == 0.0) must consume zero RNG draws and leave scan bit-identical.
    SweptLidarNoiseConfig off_cfg{};
    off_cfg.multipath_behind_prob = 0.0;
    std::string err;
    ASSERT_TRUE(off_cfg.validate(err)) << err;
    std::vector<float> r_off = {2.5f, 0.0f, 3.0f, 4.0f};
    std::vector<float> i_off = {10000.0f, 0.0f, 10000.0f, 10000.0f};
    std::mt19937       rng_a(42u), rng_b(42u);
    applyMultipathBehindPass(off_cfg, r_off, rng_a, &i_off);
    EXPECT_EQ(rng_a(), rng_b());
    EXPECT_FLOAT_EQ(r_off[0], 2.5f);
    EXPECT_FLOAT_EQ(r_off[1], 0.0f);
    EXPECT_FLOAT_EQ(i_off[0], 10000.0f);

    // Invalid bounds rejected.
    SweptLidarNoiseConfig bad_cfg{};
    bad_cfg.multipath_behind_prob = 1.5;
    EXPECT_FALSE(bad_cfg.validate(err));
    bad_cfg = SweptLidarNoiseConfig{};
    bad_cfg.multipath_behind_min_m = 2.0;
    bad_cfg.multipath_behind_max_m = 1.0;
    EXPECT_FALSE(bad_cfg.validate(err));
    bad_cfg = SweptLidarNoiseConfig{};
    bad_cfg.multipath_intensity_scale = 0.0;
    EXPECT_FALSE(bad_cfg.validate(err));

    // Active pass: behind-obstacle jumps land in [r + min, r + max], skip invalid/OOB, attenuate intensity by 0.72.
    SweptLidarNoiseConfig cfg = makeSweptLidarRealismConfig("tim571_calibrated");
    EXPECT_NEAR(cfg.multipath_behind_prob, 0.005, 1e-9);
    cfg.max_range_m               = 10.0;
    cfg.multipath_behind_prob     = 0.50;
    cfg.multipath_behind_min_m    = 0.60;
    cfg.multipath_behind_max_m    = 2.60;
    cfg.multipath_intensity_scale = 0.72;
    ASSERT_TRUE(cfg.validate(err)) << err;

    std::vector<float> ranges(2000u, 3.0f);
    std::vector<float> intens(2000u, 10000.0f);
    ranges[0] = 0.0f;
    intens[0] = 0.0f;
    ranges[1] = 9.8f;  // r + min = 10.4 > max_range_m -> must stay untouched (not dropped)
    intens[1] = 10000.0f;
    std::mt19937 rng(20261218u);
    applyMultipathBehindPass(cfg, ranges, rng, &intens);

    EXPECT_FLOAT_EQ(ranges[0], 0.0f);
    EXPECT_FLOAT_EQ(intens[0], 0.0f);
    EXPECT_FLOAT_EQ(ranges[1], 9.8f);
    EXPECT_FLOAT_EQ(intens[1], 10000.0f);

    int    jumped = 0;
    double sum_d  = 0.0;
    for (std::size_t k = 2u; k < ranges.size(); ++k)
    {
        if (ranges[k] > 3.001f)
        {
            const double delta = static_cast<double>(ranges[k]) - 3.0;
            EXPECT_GE(delta, 0.60 - 1e-4);
            EXPECT_LE(delta, 2.60 + 1e-4);
            EXPECT_NEAR(intens[k], 7200.0f, 1.0f);
            sum_d += delta;
            ++jumped;
        }
        else
        {
            EXPECT_FLOAT_EQ(ranges[k], 3.0f);
            EXPECT_FLOAT_EQ(intens[k], 10000.0f);
        }
    }
    EXPECT_GT(jumped, 850);
    EXPECT_LT(jumped, 1150);
    EXPECT_NEAR(sum_d / static_cast<double>(jumped), 1.60, 0.10);
}

TEST(SweptLidarNoiseModelTest, BearingNonUniformityScaleAndKnotInterpolation)
{
    SweptLidarNoiseConfig cfg{};
    std::string           err;
    ASSERT_TRUE(cfg.validate(err)) << err;
    constexpr double kPi       = 3.14159265358979323846;
    constexpr double kDegToRad = kPi / 180.0;

    // Default (0.0 scale and empty knots): exact zero distortion.
    EXPECT_DOUBLE_EQ(evaluateBeamBearingBiasRad(cfg, 0.5, -kPi), 0.0);
    EXPECT_DOUBLE_EQ(evaluateBeamBearingBiasRad(cfg, -kPi, -kPi), 0.0);

    // Pure +0.77% bearing scale error (STL-27L): delta = 0.0077 * (dev - angle_min).
    cfg.bearing_scale_error = 0.0077;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(evaluateBeamBearingBiasRad(cfg, -kPi, -kPi), 0.0);
    EXPECT_NEAR(evaluateBeamBearingBiasRad(cfg, 0.0, -kPi), 0.0077 * kPi, 1e-12);
    EXPECT_NEAR(evaluateBeamBearingBiasRad(cfg, kPi, -kPi), 0.0077 * 2.0 * kPi, 1e-12);

    // Knot table parsing, sorting, clamping, and linear interpolation.
    std::vector<BearingBiasKnot> knots;
    ASSERT_TRUE(parseBeamBearingBiasKnots("90:0.4, -90:-0.2, 0:0.1", knots, &err)) << err;
    ASSERT_EQ(knots.size(), 3u);
    EXPECT_DOUBLE_EQ(knots[0].angle_deg, -90.0);
    EXPECT_DOUBLE_EQ(knots[1].angle_deg, 0.0);
    EXPECT_DOUBLE_EQ(knots[2].angle_deg, 90.0);

    cfg.bearing_scale_error     = 0.0;
    cfg.beam_bearing_bias_knots = knots;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_NEAR(evaluateBeamBearingBiasRad(cfg, -120.0 * kDegToRad, -kPi), -0.2 * kDegToRad, 1e-12);
    EXPECT_NEAR(evaluateBeamBearingBiasRad(cfg, -45.0 * kDegToRad, -kPi), -0.05 * kDegToRad, 1e-12);
    EXPECT_NEAR(evaluateBeamBearingBiasRad(cfg, 45.0 * kDegToRad, -kPi), 0.25 * kDegToRad, 1e-12);
    EXPECT_NEAR(evaluateBeamBearingBiasRad(cfg, 150.0 * kDegToRad, -kPi), 0.4 * kDegToRad, 1e-12);

    // Invalid configs and knot strings fail closed.
    EXPECT_FALSE(parseBeamBearingBiasKnots("bad_token", knots, &err));
    EXPECT_FALSE(parseBeamBearingBiasKnots("10:0.1, 10:0.2", knots, &err));
    EXPECT_FALSE(parseBeamBearingBiasKnots("10:25.0", knots, &err));
    cfg.bearing_scale_error = 0.25;
    EXPECT_FALSE(cfg.validate(err));
}

TEST(SweptLidarNoiseModelTest, FiniteSpotEdgePassMatchesBeamPhysicsPersistenceAndDefaultOff)
{
    constexpr double kAngleIncRad = 3.14159265358979323846 / 540.0;  // 0.3333 deg (TiM571)
    SweptLidarNoiseConfig cfg{};
    std::string           err;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_FALSE(cfg.edge_spot_enabled);

    // Build a 101-beam scan: 5.0 m wall, a near wheel at 0.50 m (indices 25..34),
    // and a far box at 2.50 m (indices 65..74).
    std::vector<float> base(101u, 5.0f);
    for (std::size_t i = 25u; i <= 34u; ++i) base[i] = 0.50f;
    for (std::size_t i = 65u; i <= 74u; ++i) base[i] = 2.50f;

    // 1. Default OFF: zero RNG draws and bit-identical scan.
    {
        auto                r_off = base;
        FiniteSpotEdgeState st;
        std::mt19937        rng(777u);
        const std::mt19937  rng_before = rng;
        applyFiniteSpotEdgePass(cfg, kAngleIncRad, r_off, st, rng);
        EXPECT_EQ(r_off, base);
        EXPECT_EQ(rng, rng_before);
        EXPECT_FALSE(st.initialized);
    }

    // 2. Smooth wall (no sharp depth jump) stays untouched even when enabled.
    cfg.edge_spot_enabled = true;
    ASSERT_TRUE(cfg.validate(err)) << err;
    {
        std::vector<float>  smooth(80u, 3.0f);
        auto                out = smooth;
        FiniteSpotEdgeState st;
        std::mt19937        rng(888u);
        applyFiniteSpotEdgePass(cfg, kAngleIncRad, out, st, rng);
        EXPECT_EQ(out, smooth);
    }

    // 3. Sharp edges over 400 scans: SHORT + BETWEEN within finite-spot cone, temporal persistence,
    //    and additive near-field walk at far edge (never teleports below r_near - walk_max).
    FiniteSpotEdgeState st_a;
    std::mt19937        rng_a(1398228304u);
    int                 n_short = 0, n_between = 0, n_far_outside = 0;
    int                 m11 = 0, m10 = 0;
    bool                prev_fired = false;
    std::vector<float>  first_scan_a;

    for (int sc = 0; sc < 400; ++sc)
    {
        auto r = base;
        applyFiniteSpotEdgePass(cfg, kAngleIncRad, r, st_a, rng_a);
        if (sc == 0) first_scan_a = r;

        // Wheel interior (25..34) and far interior (65..74) never mutated.
        for (std::size_t i = 25u; i <= 34u; ++i) EXPECT_FLOAT_EQ(r[i], 0.50f);
        for (std::size_t i = 65u; i <= 74u; ++i) EXPECT_FLOAT_EQ(r[i], 2.50f);

        // Far outside finite-spot cone (indices 0..19, 41..59, 81..100) must stay untouched.
        for (std::size_t i = 0u; i <= 19u; ++i)
            if (r[i] != 5.0f) ++n_far_outside;
        for (std::size_t i = 41u; i <= 59u; ++i)
            if (r[i] != 5.0f) ++n_far_outside;

        // Check step +1 outside wheel edge (index 35): SHORT and BETWEEN both occur with temporal persistence.
        const float r35 = r[35];
        const bool  fired = (r35 != 5.0f);
        if (fired)
        {
            if (r35 < 0.49f)
                ++n_short;
            else if (r35 > 0.51f && r35 < 4.95f)
                ++n_between;
            EXPECT_GE(r35, static_cast<float>(cfg.min_range_m));
            EXPECT_LE(r35, 5.0f);
        }
        if (sc > 0 && prev_fired)
        {
            if (fired)
                ++m11;
            else
                ++m10;
        }
        prev_fired = fired;

        // Far edge at 2.50 m (indices 63..64, 75..76): additive walk never teleports below 2.50 - 0.40 - eps.
        for (std::size_t idx : {63u, 64u, 75u, 76u})
        {
            EXPECT_GE(r[idx], 2.50f - static_cast<float>(cfg.edge_spot_short_walk_max_m) - 1e-4f);
        }
    }
    EXPECT_EQ(n_far_outside, 0);
    EXPECT_GT(n_short, 20);
    EXPECT_GT(n_between, 30);
    ASSERT_GT(m11 + m10, 50);
    const double p11 = static_cast<double>(m11) / static_cast<double>(m11 + m10);
    EXPECT_GT(p11, 0.70);

    // 4. Reset + re-seed reproduces bit-identically.
    st_a.reset();
    std::mt19937 rng_b(1398228304u);
    auto         r_replay = base;
    applyFiniteSpotEdgePass(cfg, kAngleIncRad, r_replay, st_a, rng_b);
    EXPECT_EQ(r_replay, first_scan_a);

    // 5. Invalid edge_spot configs fail closed.
    auto bad = cfg;
    bad.edge_spot_peak_prob = 1.5;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_temporal_corr = 1.0;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_short_walk_max_m = 0.01;
    bad.edge_spot_short_walk_min_m = 0.10;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_short_motion_v_mps = -0.01;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_short_motion_w_radps = -0.05;
    EXPECT_FALSE(bad.validate(err));
    bad = cfg;
    bad.edge_spot_stationary_prob_scale = 1.2;
    EXPECT_FALSE(bad.validate(err));
}

TEST(SweptLidarNoiseModelTest, FiniteSpotEdgePassMotionGatingMatchesRealLds01StandingAndMoving)
{
    // Map-verified real Waffle Pi LDS-01 (360 beams, 1 deg, 5 Hz) measurements (real2.py + real3.py):
    //   Standing: SHORT = 0.30% of edge readings (0.58% middle beam, max <=3 in 10 scans),
    //             false BETWEEN ~1.5% [0.5..11.9]% (max 3/55 scans at one beam).
    //   Moving:   SHORT = 0.58% map-verified unseen (95% CI [0.28..1.06]%),
    //             false BETWEEN = 7.57..7.84% map-verified.
    constexpr double kAngleIncRad = 2.0 * 3.14159265358979323846 / 360.0;
    SweptLidarNoiseConfig tb3_cfg{};
    tb3_cfg.min_range_m                     = 0.12;
    tb3_cfg.max_range_m                     = 3.5;
    tb3_cfg.edge_spot_enabled               = true;
    tb3_cfg.edge_spot_half_div_rad          = 0.0175;
    tb3_cfg.edge_spot_half_aperture_m       = 0.0040;
    tb3_cfg.edge_spot_jump_m                = 0.30;
    tb3_cfg.edge_spot_u_cutoff              = 2.10;
    tb3_cfg.edge_spot_peak_prob             = 0.09;
    tb3_cfg.edge_spot_sigma_u               = 1.60;
    tb3_cfg.edge_spot_temporal_corr         = 0.10;
    tb3_cfg.edge_spot_val_temporal_corr     = 0.15;
    tb3_cfg.edge_spot_short_prob_near       = 0.14;
    tb3_cfg.edge_spot_short_walk_min_m      = 0.10;
    tb3_cfg.edge_spot_short_walk_max_m      = 0.28;
    tb3_cfg.edge_spot_refl_log_mean         = 0.75;
    tb3_cfg.edge_spot_refl_log_std          = 1.95;
    tb3_cfg.edge_spot_short_motion_v_mps    = 0.05;
    tb3_cfg.edge_spot_short_motion_w_radps  = 0.15;
    tb3_cfg.edge_spot_stationary_prob_scale = 0.50;
    std::string err;
    ASSERT_TRUE(tb3_cfg.validate(err)) << err;

    std::vector<float> base(360u, 2.8f);
    struct Obj { std::size_t a, b; float rn, rf; };
    const std::vector<Obj> objs = {
        {20u, 45u, 0.70f, 1.30f},
        {80u, 105u, 1.00f, 1.80f},
        {140u, 165u, 1.25f, 2.10f},
        {200u, 225u, 1.55f, 2.25f},
        {260u, 285u, 1.80f, 2.60f},
        {310u, 335u, 0.85f, 1.60f},
    };
    for (const auto &o : objs)
    {
        for (std::size_t i = o.a; i < o.b; ++i) base[i] = o.rn;
        for (std::size_t i = o.b; i < o.b + 15u; ++i) base[i] = o.rf;
        for (std::size_t i = o.a - 15u; i < o.a; ++i) base[i] = o.rf;
    }

    struct RegimeStats {
        double sho_per_edge_pct = 0.0;
        double bet_per_edge_pct = 0.0;
        int    max_sho_in_10    = 0;
    };

    auto run_regime = [&](double v_mps, double w_radps, int n_scans) {
        FiniteSpotEdgeState st;
        std::mt19937        rng(20261224u);
        int                 edge_opp = 0;
        int                 sho      = 0;
        int                 bet      = 0;
        std::vector<std::vector<int>> beam_sho(360u);
        for (auto &v : beam_sho) v.assign(static_cast<std::size_t>(n_scans), 0);

        for (int s = 0; s < n_scans; ++s)
        {
            auto r = base;
            applyFiniteSpotEdgePass(tb3_cfg, kAngleIncRad, r, st, rng, nullptr, v_mps, w_radps);
            for (const auto &o : objs)
            {
                const std::pair<std::size_t, int> edges[2] = {{o.a, -1}, {o.b - 1u, 1}};
                for (const auto &[ei, dir] : edges)
                {
                    ++edge_opp;
                    for (int st_k : {1, 2})
                    {
                        const std::size_t j = static_cast<std::size_t>(static_cast<int>(ei) + dir * st_k);
                        if (std::abs(r[j] - base[j]) <= 1e-4f) continue;
                        if (r[j] < o.rn - 0.05f)
                        {
                            ++sho;
                            beam_sho[j][static_cast<std::size_t>(s)] = 1;
                        }
                        else if (r[j] > o.rn + 0.05f && r[j] < o.rf - 0.05f)
                        {
                            ++bet;
                        }
                    }
                }
            }
        }
        int max_in_10 = 0;
        for (const auto &vec : beam_sho)
        {
            for (int s = 0; s + 10 <= n_scans; ++s)
            {
                int cnt = 0;
                for (int k = 0; k < 10; ++k) cnt += vec[static_cast<std::size_t>(s + k)];
                if (cnt > max_in_10) max_in_10 = cnt;
            }
        }
        return RegimeStats{
            100.0 * static_cast<double>(sho) / static_cast<double>(edge_opp),
            100.0 * static_cast<double>(bet) / static_cast<double>(edge_opp),
            max_in_10,
        };
    };

    // 1. Standing robot (1000 scans at v=0,w=0 and DART micro-jitter v=0.001,w=0.002):
    //    rare SHORT (~0.3..0.6% per edge = ~0.2..0.3% per reading), rare BETWEEN (~2.5..5%), no spells (>3/10).
    const auto st_zero = run_regime(0.0, 0.0, 1000);
    EXPECT_GE(st_zero.sho_per_edge_pct, 0.15);
    EXPECT_LE(st_zero.sho_per_edge_pct, 0.70);
    EXPECT_GE(st_zero.bet_per_edge_pct, 2.0);
    EXPECT_LE(st_zero.bet_per_edge_pct, 5.5);
    EXPECT_LE(st_zero.max_sho_in_10, 3);

    const auto st_jitter = run_regime(0.001, 0.002, 1000);
    EXPECT_DOUBLE_EQ(st_jitter.sho_per_edge_pct, st_zero.sho_per_edge_pct);
    EXPECT_DOUBLE_EQ(st_jitter.bet_per_edge_pct, st_zero.bet_per_edge_pct);
    EXPECT_LE(st_jitter.max_sho_in_10, 3);

    // 2. Moving robot (1000 scans straight and turning):
    //    map-verified moving SHORT (~0.5..1.1%), BETWEEN (~5.5..9.5%).
    const auto mv_lin = run_regime(0.15, 0.0, 1000);
    EXPECT_GE(mv_lin.sho_per_edge_pct, 0.35);
    EXPECT_LE(mv_lin.sho_per_edge_pct, 1.20);
    EXPECT_GE(mv_lin.bet_per_edge_pct, 5.5);
    EXPECT_LE(mv_lin.bet_per_edge_pct, 10.0);
    EXPECT_GT(mv_lin.bet_per_edge_pct, st_zero.bet_per_edge_pct * 1.4);

    const auto mv_turn = run_regime(0.0, 0.40, 1000);
    EXPECT_GE(mv_turn.sho_per_edge_pct, 0.35);
    EXPECT_LE(mv_turn.sho_per_edge_pct, 1.20);
    EXPECT_GE(mv_turn.bet_per_edge_pct, 5.5);
    EXPECT_LE(mv_turn.bet_per_edge_pct, 10.0);

    // 3. Ungated lifter config (v_ref=0, w_ref=0) produces bit-identical output at v=0,w=0 vs moving.
    SweptLidarNoiseConfig lifter_cfg{};
    lifter_cfg.edge_spot_enabled = true;
    ASSERT_TRUE(lifter_cfg.validate(err)) << err;
    FiniteSpotEdgeState st_a, st_b;
    std::mt19937        rng_a(555u), rng_b(555u);
    auto                r_a = base;
    auto                r_b = base;
    applyFiniteSpotEdgePass(lifter_cfg, 3.14159265358979323846 / 540.0, r_a, st_a, rng_a, nullptr, 0.0, 0.0);
    applyFiniteSpotEdgePass(lifter_cfg, 3.14159265358979323846 / 540.0, r_b, st_b, rng_b, nullptr, 1.0, 0.5);
    EXPECT_EQ(r_a, r_b);
}

TEST(SweptLidarNoiseModelTest, StrayMinRangeFloorSuppressesNearFieldStraysOnlyWhenSet)
{
    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m               = 0.03;
    cfg.max_range_m               = 25.0;
    cfg.edge_veiling_prob         = 1.0;
    cfg.edge_jump_m               = 0.25;
    cfg.edge_stray_prob           = 1.0;
    cfg.edge_stray_jump_m         = 0.25;
    cfg.edge_stray_offset_min_m   = 0.15;
    cfg.edge_stray_offset_max_m   = 0.35;
    cfg.multipath_behind_prob     = 0.5;
    cfg.multipath_behind_min_m    = 0.6;
    cfg.multipath_behind_max_m    = 2.0;

    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(cfg.stray_min_range_m, 0.0);

    // Near obstacle at 1.2 m in front of 6.0 m wall, plus far obstacle at 4.5 m in front of 9.0 m wall.
    const std::vector<float> base = {
        6.0f, 6.0f, 1.2f, 1.2f, 1.2f, 6.0f, 6.0f,
        9.0f, 9.0f, 4.5f, 4.5f, 4.5f, 9.0f, 9.0f,
    };

    // 1. Default stray_min_range_m == 0.0: near edge at 1.2 m DOES get perturbed.
    {
        auto         scan = base;
        std::mt19937 rng(42u);
        applyEdgeStrayPass(cfg, scan, rng);
        EXPECT_NE(scan[2], base[2]);
    }

    // 2. Output-range stray_min_range_m == 5.0 m (STL-27L sharp 5.000 m sensor filter):
    //    NO perturbed return from edge_veiling, edge_stray, or multipath_behind may land below 5.0 m;
    //    near obstacle (1.2 m in front of 6.0 m wall) emits 0 strays (< 5.0 m), while cross-5m edge
    //    (4.5 m in front of 9.0 m wall) still emits mixed/multipath returns landing >= 5.0 m.
    cfg.stray_min_range_m = 5.0;
    ASSERT_TRUE(cfg.validate(err)) << err;
    {
        auto         s_veil = base;
        auto         s_str  = base;
        auto         s_mp   = base;
        std::mt19937 rng1(42u), rng2(42u), rng3(42u);
        applyEdgeVeilingPass(cfg, s_veil, rng1);
        applyEdgeStrayPass(cfg, s_str, rng2);
        applyMultipathBehindPass(cfg, s_mp, rng3);

        // Near foreground beams (1.2 m) cannot reach >= 5.0 m under any pass -> stay untouched.
        for (std::size_t idx = 2u; idx <= 4u; ++idx)
        {
            EXPECT_FLOAT_EQ(s_veil[idx], base[idx]);
            EXPECT_FLOAT_EQ(s_str[idx], base[idx]);
            EXPECT_FLOAT_EQ(s_mp[idx], base[idx]);
        }
        // Strictly ZERO perturbed return below 5.0 m across all beams and all three passes.
        for (std::size_t idx = 0u; idx < base.size(); ++idx)
        {
            if (s_veil[idx] != base[idx]) EXPECT_GE(s_veil[idx], 5.0f);
            if (s_str[idx] != base[idx]) EXPECT_GE(s_str[idx], 5.0f);
            if (s_mp[idx] != base[idx]) EXPECT_GE(s_mp[idx], 5.0f);
        }
        // Cross-5m foreground edge (4.5 m -> 9.0 m) produces mixed returns landing >= 5.0 m.
        EXPECT_NE(s_veil[9], base[9]);
        EXPECT_GE(s_veil[9], 5.0f);
        // Far wall (9.0 m) produces edge stray returns landing >= 5.0 m.
        EXPECT_NE(s_str[8], base[8]);
        EXPECT_GE(s_str[8], 5.0f);
    }

    // 3. Negative stray_min_range_m fails closed.
    cfg.stray_min_range_m = -0.1;
    EXPECT_FALSE(cfg.validate(err));
}

TEST(SweptLidarNoiseModelTest, FiniteSpotEdgeContrastGatedRestFlipPreservesFarLockAndValue)
{
    constexpr double kAngleIncRad = 3.14159265358979323846 / 540.0;

    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m                     = 0.05;
    cfg.max_range_m                     = 25.0;
    cfg.edge_spot_enabled               = true;
    cfg.edge_spot_peak_prob             = 0.80;
    cfg.edge_spot_sigma_u               = 0.32;
    cfg.edge_spot_beam_corr             = 0.995;
    cfg.edge_spot_val_beam_corr         = 0.99998;
    cfg.edge_spot_temporal_corr         = 0.50;
    cfg.edge_spot_val_temporal_corr     = 0.30;
    cfg.edge_spot_range_power           = 0.85;
    cfg.edge_spot_refl_log_mean         = 0.85;
    cfg.edge_spot_refl_log_std          = 1.40;
    cfg.edge_spot_short_prob_near       = 0.45;
    cfg.edge_spot_short_step_peak_m     = 1.45;
    cfg.edge_spot_short_step_sigma_m    = 0.65;
    cfg.edge_spot_short_walk_min_m      = 0.05;
    cfg.edge_spot_short_walk_max_m      = 0.25;
    cfg.edge_spot_short_motion_v_mps    = 0.30;
    cfg.edge_spot_short_motion_w_radps  = 0.35;
    cfg.edge_spot_stationary_prob_scale = 1.0;

    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(cfg.edge_spot_beam_corr_ratio_mid, 0.0);

    // Bounds validation on new fields
    cfg.edge_spot_beam_corr_ratio_mid = -0.1;
    EXPECT_FALSE(cfg.validate(err));
    cfg.edge_spot_beam_corr_ratio_mid   = 3.2;
    cfg.edge_spot_beam_corr_ratio_width = 0.0;
    EXPECT_FALSE(cfg.validate(err));
    cfg.edge_spot_beam_corr_ratio_width = 0.20;
    ASSERT_TRUE(cfg.validate(err)) << err;

    // Build 40 high-contrast edges (rn=0.70 m, rf=5.60 m, rf/rn=8.0) and 40 low-contrast far edges
    // (rn=2.50 m, rf=5.50 m, rf/rn=2.2) in separate scans.
    auto make_scan = [](float rn, float rf) {
        std::vector<float> s(420, rf);
        for (int e = 0; e < 40; ++e)
        {
            const std::size_t idx = static_cast<std::size_t>(5 + e * 10);
            s[idx]                = rn;
            s[idx + 1]            = rn;
            s[idx + 2]            = rn;
        }
        return s;
    };
    const auto base_hi = make_scan(0.70f, 5.60f);  // rf/rn = 8.0
    const auto base_lo = make_scan(2.50f, 5.50f);  // rf/rn = 2.2

    // 1. Default ratio_mid == 0.0 is bit-identical across runs and locks high-contrast edges at rest.
    SweptLidarNoiseConfig cfg_const = cfg;
    cfg_const.edge_spot_beam_corr_ratio_mid = 0.0;

    auto run_series = [&](const SweptLidarNoiseConfig &c, const std::vector<float> &base, float rn, float rf,
                          double v_mps, int n_scans) {
        FiniteSpotEdgeState st{};
        std::mt19937        rng(20261225u);
        std::vector<int>    duty(40, 0);
        std::vector<int>    cur_run(40, 0);
        std::vector<int>    max_run(40, 0);
        std::vector<double> mix_vals_by_e[40];
        int                 total_btw = 0;
        for (int s = 0; s < n_scans; ++s)
        {
            auto scan = base;
            applyFiniteSpotEdgePass(c, kAngleIncRad, scan, st, rng, nullptr, v_mps, 0.0);
            for (int e = 0; e < 40; ++e)
            {
                const float v = scan[static_cast<std::size_t>(5 + e * 10 + 3)];
                if (v > rn + 0.30f && v < rf - 0.50f)
                {
                    ++duty[static_cast<std::size_t>(e)];
                    ++cur_run[static_cast<std::size_t>(e)];
                    ++total_btw;
                    mix_vals_by_e[e].push_back(static_cast<double>(v));
                    if (cur_run[static_cast<std::size_t>(e)] > max_run[static_cast<std::size_t>(e)])
                    {
                        max_run[static_cast<std::size_t>(e)] = cur_run[static_cast<std::size_t>(e)];
                    }
                }
                else
                {
                    cur_run[static_cast<std::size_t>(e)] = 0;
                }
            }
        }
        int                 locked_90 = 0;
        int                 worst_run = 0;
        std::vector<double> beam_spreads_mm;
        for (int e = 0; e < 40; ++e)
        {
            if (duty[static_cast<std::size_t>(e)] >= static_cast<int>(0.9 * n_scans)) ++locked_90;
            if (max_run[static_cast<std::size_t>(e)] > worst_run) worst_run = max_run[static_cast<std::size_t>(e)];
            if (mix_vals_by_e[e].size() >= 10u)
            {
                auto &mv = mix_vals_by_e[e];
                std::sort(mv.begin(), mv.end());
                const double med = mv[mv.size() / 2u];
                std::vector<double> dev;
                dev.reserve(mv.size());
                for (double x : mv) dev.push_back(std::abs(x - med));
                std::sort(dev.begin(), dev.end());
                beam_spreads_mm.push_back(1.4826 * dev[dev.size() / 2u] * 1000.0);
            }
        }
        std::sort(beam_spreads_mm.begin(), beam_spreads_mm.end());
        const double med_mad_mm =
            beam_spreads_mm.empty() ? 999.0 : beam_spreads_mm[beam_spreads_mm.size() / 2u];
        return std::tuple<int, int, int, double>{total_btw, locked_90, worst_run, med_mad_mm};
    };

    // High-contrast standing (rf/rn = 8.0): constant rho locks permanently; contrast-gated flips every 1..6 scans
    // with zero permanent locks, preserved total BETWEEN count, and repeatable mixed VALUE (MAD < 6 mm).
    const auto [btw_hi_const, lock_hi_const, run_hi_const, mad_hi_const] =
        run_series(cfg_const, base_hi, 0.70f, 5.60f, 0.0, 300);
    const auto [btw_hi_law, lock_hi_law, run_hi_law, mad_hi_law] =
        run_series(cfg, base_hi, 0.70f, 5.60f, 0.0, 300);
    EXPECT_GT(lock_hi_const, 5);
    EXPECT_EQ(run_hi_const, 300);
    EXPECT_EQ(lock_hi_law, 0);
    EXPECT_LT(run_hi_law, 45);  // Never holds for 3.0 s (45 scans)
    EXPECT_LT(mad_hi_law, 6.0); // False VALUE stays at its place (+- 4 mm)
    EXPECT_GT(btw_hi_law, static_cast<int>(0.65 * btw_hi_const));
    EXPECT_LT(btw_hi_law, static_cast<int>(1.35 * btw_hi_const));
    (void)mad_hi_const;

    // Low-contrast far standing (rf/rn = 2.2): stays locked at rest just like constant rho_beam=0.995.
    const auto [btw_lo_const, lock_lo_const, run_lo_const, mad_lo_const] =
        run_series(cfg_const, base_lo, 2.50f, 5.50f, 0.0, 300);
    const auto [btw_lo_law, lock_lo_law, run_lo_law, mad_lo_law] =
        run_series(cfg, base_lo, 2.50f, 5.50f, 0.0, 300);
    EXPECT_GT(lock_lo_const, 2);
    EXPECT_GE(lock_lo_law, lock_lo_const - 2);
    EXPECT_GE(run_lo_law, 150);
    EXPECT_LT(mad_lo_law, 6.0);
    (void)btw_lo_const;
    (void)btw_lo_law;
    (void)run_lo_const;
    (void)mad_lo_const;

    // Moving robot (v = 0.40 m/s): total BETWEEN rate preserved.
    const auto [btw_mv_const, lock_mv_const, run_mv_const, mad_mv_const] =
        run_series(cfg_const, base_hi, 0.70f, 5.60f, 0.40, 200);
    const auto [btw_mv_law, lock_mv_law, run_mv_law, mad_mv_law] =
        run_series(cfg, base_hi, 0.70f, 5.60f, 0.40, 200);
    EXPECT_GT(btw_mv_law, static_cast<int>(0.80 * btw_mv_const));
    EXPECT_LT(btw_mv_law, static_cast<int>(1.20 * btw_mv_const));
    (void)lock_mv_const;
    (void)run_mv_const;
    (void)mad_mv_const;
    (void)lock_mv_law;
    (void)run_mv_law;
    (void)mad_mv_law;

    // Neighbor pair check (24_13 real target: two neighboring false beams within 0.10 m ~ 0.02% vs old 0.37-0.43%).
    {
        FiniteSpotEdgeState st_p{};
        std::mt19937        rng_p(20261225u);
        int                 ends     = 0;
        int                 st1_hits = 0;
        int                 pair_10  = 0;
        for (int s = 0; s < 300; ++s)
        {
            auto scan = base_hi;
            applyFiniteSpotEdgePass(cfg, kAngleIncRad, scan, st_p, rng_p, nullptr, 0.0, 0.0);
            for (int e = 0; e < 40; ++e)
            {
                ++ends;
                const float v1  = scan[static_cast<std::size_t>(5 + e * 10 + 3)];
                const float v2  = scan[static_cast<std::size_t>(5 + e * 10 + 4)];
                const bool  b1  = (v1 > 1.00f && v1 < 5.10f);
                const bool  b2  = (v2 > 1.00f && v2 < 5.10f);
                if (b1) ++st1_hits;
                if (b1 && b2 && std::abs(v1 - v2) <= 0.10f) ++pair_10;
            }
        }
        const double st1_pct  = 100.0 * static_cast<double>(st1_hits) / static_cast<double>(ends);
        const double pair_pct = 100.0 * static_cast<double>(pair_10) / static_cast<double>(ends);
        EXPECT_GT(st1_pct, 12.0);
        EXPECT_LT(st1_pct, 35.0);
        EXPECT_LT(pair_pct, 0.08);
    }
}


TEST(SweptLidarNoiseModelTest, FiniteSpotEdgePassBeamTiedCorrelationStandingVsMoving)
{
    // Real LDS-01 standing recordings (READER_K2.md / clump.py):
    //   BETWEEN edge spots recur at the same beam while standing (6+ of 10 scans agree on one
    //   false place ~0.25/look across ~8 room edges, clump.py rho=0.80 -> ~0.21, vs bf6392b 0.004),
    //   and decorrelate smoothly to fresh per-scan draws when the robot moves.
    constexpr double kAngleIncRad = 2.0 * 3.14159265358979323846 / 360.0;
    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m                     = 0.12;
    cfg.max_range_m                     = 3.5;
    cfg.range_noise_std_m               = 0.005;
    cfg.range_noise_per_m               = 0.015;
    cfg.edge_spot_enabled               = true;
    cfg.edge_spot_half_div_rad          = 0.0175;
    cfg.edge_spot_half_aperture_m       = 0.0040;
    cfg.edge_spot_jump_m                = 0.30;
    cfg.edge_spot_u_cutoff              = 2.10;
    cfg.edge_spot_peak_prob             = 0.175;
    cfg.edge_spot_sigma_u               = 1.60;
    cfg.edge_spot_temporal_corr         = 0.10;
    cfg.edge_spot_val_temporal_corr     = 0.15;
    cfg.edge_spot_beam_corr             = 0.80;
    cfg.edge_spot_short_prob_near       = 0.032;
    cfg.edge_spot_short_walk_min_m      = 0.10;
    cfg.edge_spot_short_walk_max_m      = 0.28;
    cfg.edge_spot_refl_log_mean         = 0.75;
    cfg.edge_spot_refl_log_std          = 1.95;
    cfg.edge_spot_short_motion_v_mps    = 0.05;
    cfg.edge_spot_short_motion_w_radps  = 0.15;
    cfg.edge_spot_stationary_prob_scale = 1.0;

    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    // 1. Invalid edge_spot_beam_corr fails closed.
    auto bad = cfg;
    bad.edge_spot_beam_corr = -0.05;
    EXPECT_FALSE(bad.validate(err));
    bad.edge_spot_beam_corr = 1.0;
    EXPECT_FALSE(bad.validate(err));
    bad.edge_spot_beam_corr = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(bad.validate(err));

    // 2. Scene with 4 cups/bottles (8 sharp edges, wall >= 1.1 m behind each object).
    std::vector<float> base(360u, 2.6f);
    struct Obj { std::size_t a, b; float rn, rf; };
    const std::vector<Obj> objs = {
        {25u, 36u, 0.58f, 1.90f},
        {110u, 122u, 0.85f, 2.20f},
        {200u, 212u, 1.10f, 2.50f},
        {290u, 302u, 0.72f, 2.10f},
    };
    for (const auto &o : objs)
    {
        for (std::size_t i = o.a; i < o.b; ++i) base[i] = o.rn;
        for (std::size_t i = o.b; i < o.b + 12u; ++i) base[i] = o.rf;
        for (std::size_t i = o.a - 12u; i < o.a; ++i) base[i] = o.rf;
    }

    // Mode cluster (matching rec1.py tells(ten, 6)): >= 6 of 10 scans within 3*(5 mm + 1%*r).
    auto tells_mode = [](const std::vector<float> &ten, int least, double &out_mean) -> bool {
        int    best_cnt = 0;
        double best_sum = 0.0;
        for (std::size_t i = 0; i < ten.size(); ++i)
        {
            const double ri  = static_cast<double>(ten[i]);
            const double tol = 3.0 * (0.005 + 0.010 * ri);
            int          cnt = 0;
            double       sum = 0.0;
            for (std::size_t k = 0; k < ten.size(); ++k)
            {
                const double rk = static_cast<double>(ten[k]);
                if (std::abs(rk - ri) <= tol)
                {
                    ++cnt;
                    sum += rk;
                }
            }
            if (cnt > best_cnt)
            {
                best_cnt = cnt;
                best_sum = sum;
            }
        }
        if (best_cnt >= least)
        {
            out_mean = best_sum / static_cast<double>(best_cnt);
            return true;
        }
        return false;
    };

    struct LookStats {
        double told6_per_8edges = 0.0;
        double median_per_8edges = 0.0;
        double scan_between_pct = 0.0;
        double lag2_z_corr      = 0.0;
    };

    auto eval_regime = [&](double beam_corr, double v_mps, double w_radps, int n_looks) {
        auto c = cfg;
        c.edge_spot_beam_corr = beam_corr;
        std::mt19937 rng(20261224u + static_cast<uint32_t>(beam_corr * 100.0) * 17u);
        std::normal_distribution<double> gnorm(0.0, 1.0);

        int    told6_hits = 0;
        int    med_hits   = 0;
        int    bet_scans  = 0;
        int    tot_scans  = 0;
        double corr_num   = 0.0;
        double corr_den_a = 0.0;
        double corr_den_b = 0.0;

        for (int lk = 0; lk < n_looks; ++lk)
        {
            FiniteSpotEdgeState st;  // fresh robot stop / pose per look
            std::vector<std::vector<float>> scans(10u);
            std::vector<float> z_s0;
            std::vector<float> z_s2;

            for (int s = 0; s < 10; ++s)
            {
                auto r = base;
                for (std::size_t bi = 0; bi < r.size(); ++bi)
                {
                    r[bi] = static_cast<float>(applyRangeNoise(c, static_cast<double>(r[bi]), gnorm(rng)));
                }
                applyFiniteSpotEdgePass(c, kAngleIncRad, r, st, rng, nullptr, v_mps, w_radps);
                scans[static_cast<std::size_t>(s)] = std::move(r);
                if (s == 0) z_s0 = st.z_fire;
                if (s == 2) z_s2 = st.z_fire;
            }
            for (std::size_t bi = 0; bi < z_s0.size(); ++bi)
            {
                const double a = static_cast<double>(z_s0[bi]);
                const double b = static_cast<double>(z_s2[bi]);
                corr_num += a * b;
                corr_den_a += a * a;
                corr_den_b += b * b;
            }

            for (const auto &o : objs)
            {
                // First far-side beam beside each of the 2 edges (8 edges total per look).
                const std::size_t edge_beams[2] = {o.a - 1u, o.b};
                for (std::size_t j : edge_beams)
                {
                    std::vector<float> ten(10u);
                    for (int s = 0; s < 10; ++s)
                    {
                        ten[static_cast<std::size_t>(s)] = scans[static_cast<std::size_t>(s)][j];
                        ++tot_scans;
                        if (ten[static_cast<std::size_t>(s)] > o.rn + 0.09f &&
                            ten[static_cast<std::size_t>(s)] < o.rf - 0.09f)
                        {
                            ++bet_scans;
                        }
                    }
                    double told_r = 0.0;
                    if (tells_mode(ten, 6, told_r) && told_r > o.rn + 0.09 && told_r < o.rf - 0.09)
                    {
                        ++told6_hits;
                    }
                    auto sorted_ten = ten;
                    std::sort(sorted_ten.begin(), sorted_ten.end());
                    const double med_r = 0.5 * (static_cast<double>(sorted_ten[4]) + static_cast<double>(sorted_ten[5]));
                    if (med_r > o.rn + 0.09 && med_r < o.rf - 0.09)
                    {
                        ++med_hits;
                    }
                }
            }
        }

        LookStats out;
        out.told6_per_8edges  = static_cast<double>(told6_hits) / static_cast<double>(n_looks);
        out.median_per_8edges = static_cast<double>(med_hits) / static_cast<double>(n_looks);
        out.scan_between_pct  = 100.0 * static_cast<double>(bet_scans) / static_cast<double>(tot_scans);
        out.lag2_z_corr       = corr_num / std::sqrt(std::max(1e-12, corr_den_a * corr_den_b));
        return out;
    };

    const auto stand_rho0   = eval_regime(0.0, 0.0, 0.0, 250);
    const auto stand_rho08  = eval_regime(0.80, 0.0, 0.0, 250);
    const auto crawl_rho08  = eval_regime(0.80, 0.025, 0.0, 250);
    const auto drive_rho08  = eval_regime(0.80, 0.20, 0.0, 250);
    const auto turn_rho08   = eval_regime(0.80, 0.0, 0.50, 250);

    // Standing rho=0.0 (bf6392b): almost no 6/10 agreement.
    EXPECT_LT(stand_rho0.told6_per_8edges, 0.04);
    EXPECT_NEAR(stand_rho0.lag2_z_corr, 0.01, 0.05);

    // Standing rho=0.80: strong beam-tied clumping (~1.5% per edge = ~0.205 per ~13-edge room look,
    // matching rec3_a.log/clump.py 0.205 vs 0.004 at rho=0.0), lag-2 correlation ~0.80,
    // and unchanged marginal per-scan BETWEEN rate.
    EXPECT_GT(stand_rho08.told6_per_8edges, 0.08);
    EXPECT_LT(stand_rho08.told6_per_8edges, 0.35);
    EXPECT_GT(stand_rho08.told6_per_8edges, stand_rho0.told6_per_8edges * 8.0 + 0.05);
    EXPECT_GT(stand_rho08.median_per_8edges, stand_rho08.told6_per_8edges);
    EXPECT_NEAR(stand_rho08.lag2_z_corr, 0.80, 0.05);
    EXPECT_NEAR(stand_rho08.scan_between_pct, stand_rho0.scan_between_pct, 2.0);

    // One continuous law: slow crawl sits strictly between standstill and full driving.
    EXPECT_GT(crawl_rho08.lag2_z_corr, 0.08);
    EXPECT_LT(crawl_rho08.lag2_z_corr, 0.55);

    // Driving & turning: beam component decorrelates cleanly back to fresh per-scan draws.
    EXPECT_LT(drive_rho08.told6_per_8edges, 0.05);
    EXPECT_NEAR(drive_rho08.lag2_z_corr, 0.0, 0.05);
    EXPECT_NEAR(drive_rho08.scan_between_pct, stand_rho0.scan_between_pct, 2.0);
    EXPECT_LT(turn_rho08.told6_per_8edges, 0.05);
    EXPECT_NEAR(turn_rho08.lag2_z_corr, 0.0, 0.05);
}

TEST(SweptLidarNoiseModelTest, RangeScatterHumpMatchesRealLds01DistanceProfileAndSpatialCorrelation)
{
    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m                      = 0.12;
    cfg.max_range_m                      = 3.50;
    cfg.range_noise_std_m                = 0.005;
    cfg.range_noise_per_m                = 0.015;
    cfg.range_scatter_hump_enabled       = false;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    // 1. Default OFF: bit-identical and consumes zero RNG draws.
    {
        std::vector<float>    r_off(360u, 1.0f);
        std::vector<float>    i_off(360u, 200.0f);
        RangeScatterHumpState st_off{};
        std::mt19937          rng_a(777u), rng_b(777u);
        applyRangeScatterHumpPass(cfg, r_off, st_off, rng_a, &i_off, 0.0, 0.0, 0.2);
        EXPECT_EQ(rng_a(), rng_b());
        for (float v : r_off) EXPECT_FLOAT_EQ(v, 1.0f);
        EXPECT_FALSE(st_off.initialized);
    }

    // 2. Enable opt-in LDS-01 distance-hump: applyRangeNoise must not double-add flat noise.
    cfg.range_scatter_hump_enabled = true;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(applyRangeNoise(cfg, 0.50, 3.0, 0.0), 0.50);
    EXPECT_DOUBLE_EQ(applyRangeNoise(cfg, 0.50, 3.0, 0.01), 0.51);

    // 3. Measure rob = 1.4826 * MAD across 14 standing scans per beam over multiple stretches at each distance.
    auto quantile = [](std::vector<double> vals, double q) -> double {
        std::sort(vals.begin(), vals.end());
        const double pos = q * static_cast<double>(vals.size() - 1u);
        const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
        const std::size_t hi = std::min(vals.size() - 1u, lo + 1u);
        const double frac = pos - static_cast<double>(lo);
        return vals[lo] * (1.0 - frac) + vals[hi] * frac;
    };
    auto rob_mad = [&](const std::vector<double> &xs) -> double {
        const double med = quantile(xs, 0.5);
        std::vector<double> dev;
        dev.reserve(xs.size());
        for (double x : xs) dev.push_back(std::abs(x - med));
        return 1.4826 * quantile(dev, 0.5);
    };

    auto eval_distance = [&](double dist_m) {
        std::mt19937 rng(20261224u + static_cast<uint32_t>(dist_m * 1000.0));
        std::vector<double> robs;
        std::vector<double> log_a, log_b;
        std::vector<double> scan_pair_corrs;
        constexpr int kStretches = 12;
        constexpr int kScans     = 20;
        constexpr std::size_t kBeams = 180u;
        for (int st_idx = 0; st_idx < kStretches; ++st_idx)
        {
            RangeScatterHumpState st{};
            std::vector<std::vector<double>> beam_series(kBeams);
            for (auto &bs : beam_series) bs.reserve(kScans);
            for (int s = 0; s < kScans; ++s)
            {
                std::vector<float> r(kBeams, static_cast<float>(dist_m));
                applyRangeScatterHumpPass(cfg, r, st, rng, nullptr, 0.0, 0.0, 0.2);
                for (std::size_t i = 0; i < kBeams; ++i)
                {
                    if (r[i] > 0.0f) beam_series[i].push_back(static_cast<double>(r[i]));
                }
            }
            std::vector<double> stretch_rob(kBeams, -1.0);
            for (std::size_t i = 0; i < kBeams; ++i)
            {
                if (beam_series[i].size() >= 14u)
                {
                    stretch_rob[i] = rob_mad(beam_series[i]);
                    robs.push_back(stretch_rob[i]);
                }
            }
            for (std::size_t i = 0; i + 1u < kBeams; ++i)
            {
                if (stretch_rob[i] >= 0.0 && stretch_rob[i + 1u] >= 0.0)
                {
                    log_a.push_back(std::log(stretch_rob[i] + 0.001));
                    log_b.push_back(std::log(stretch_rob[i + 1u] + 0.001));
                }
                if (beam_series[i].size() == static_cast<std::size_t>(kScans) &&
                    beam_series[i + 1u].size() == static_cast<std::size_t>(kScans) &&
                    stretch_rob[i] > 0.025 && stretch_rob[i + 1u] > 0.025)
                {
                    const double ma = quantile(beam_series[i], 0.5);
                    const double mb = quantile(beam_series[i + 1u], 0.5);
                    double num = 0.0, da = 0.0, db = 0.0;
                    for (int s = 0; s < kScans; ++s)
                    {
                        const double u = beam_series[i][s] - ma;
                        const double v = beam_series[i + 1u][s] - mb;
                        num += u * v;
                        da += u * u;
                        db += v * v;
                    }
                    if (da > 1e-12 && db > 1e-12) scan_pair_corrs.push_back(num / std::sqrt(da * db));
                }
            }
        }
        double mean_a = 0.0, mean_b = 0.0;
        for (std::size_t k = 0; k < log_a.size(); ++k)
        {
            mean_a += log_a[k];
            mean_b += log_b[k];
        }
        mean_a /= static_cast<double>(log_a.size());
        mean_b /= static_cast<double>(log_b.size());
        double num = 0.0, da = 0.0, db = 0.0;
        for (std::size_t k = 0; k < log_a.size(); ++k)
        {
            const double u = log_a[k] - mean_a;
            const double v = log_b[k] - mean_b;
            num += u * v;
            da += u * u;
            db += v * v;
        }
        const double log_corr = num / std::sqrt(std::max(1e-12, da * db));
        const double scan_corr_med = scan_pair_corrs.empty() ? 0.0 : quantile(scan_pair_corrs, 0.5);
        return std::tuple<double, double, double, double>{
            1e3 * quantile(robs, 0.5), 1e3 * quantile(robs, 0.9), log_corr, scan_corr_med};
    };

    const auto [med_050, p90_050, _lc05, _sc05]   = eval_distance(0.50);
    const auto [med_085, p90_085, _lc085, _sc085] = eval_distance(0.85);
    const auto [med_100, p90_100, lc_100, sc_100] = eval_distance(1.00);
    const auto [med_140, p90_140, _lc14, _sc14]   = eval_distance(1.40);
    const auto [med_220, p90_220, _lc22, _sc22]   = eval_distance(2.20);
    const auto [med_270, p90_270, _lc27, _sc27]   = eval_distance(2.70);

    // Match real LDS-01 standing profile (READER_K2J.md section 3 / rec7.py with k_r2=0.0033):
    // 0.45-0.65 m: 1.5 / 2.2 mm, 0.90-1.20 m: 33 / 105 mm, 2.0-3.2 m: 10.4 / 24.5 mm.
    EXPECT_LT(med_050, 2.2);
    EXPECT_LT(p90_050, 5.0);
    EXPECT_GT(med_085, 12.0);
    EXPECT_LT(med_085, 28.0);
    EXPECT_GT(med_100, 26.0);
    EXPECT_LT(med_100, 48.0);
    EXPECT_GT(p90_100, 75.0);
    EXPECT_LT(p90_100, 145.0);
    EXPECT_GT(med_140, 18.0);
    EXPECT_LT(med_140, 40.0);
    EXPECT_GT(med_220, 10.0);
    EXPECT_LT(med_220, 24.0);
    EXPECT_GT(med_270, 15.0);
    EXPECT_LT(med_270, 34.0);
    EXPECT_GT(med_100, med_050 * 15.0);
    EXPECT_GT(med_100, med_220 * 1.5);

    // Neighbouring beams correlate strongly in log(scatter) (~0.90) while jumping independently each scan (~0.00).
    EXPECT_GT(lc_100, 0.78);
    EXPECT_LT(lc_100, 0.96);
    EXPECT_NEAR(sc_100, 0.0, 0.12);

    // 4. Motion decorrelation: stationary keeps g_beam identical; driving smoothly updates g_beam.
    RangeScatterHumpState st_m{};
    std::mt19937 rng_m(999u);
    std::vector<float> r_m(180u, 1.0f);
    applyRangeScatterHumpPass(cfg, r_m, st_m, rng_m, nullptr, 0.0, 0.0, 0.2);
    const std::vector<float> g0 = st_m.g_beam;
    applyRangeScatterHumpPass(cfg, r_m, st_m, rng_m, nullptr, 0.0, 0.0, 0.2);
    EXPECT_EQ(st_m.g_beam, g0);
    for (int k = 0; k < 20; ++k)
    {
        r_m.assign(180u, 1.0f);
        applyRangeScatterHumpPass(cfg, r_m, st_m, rng_m, nullptr, 0.4, 0.0, 0.2);
    }
    double dot = 0.0, na = 0.0, nb = 0.0;
    for (std::size_t i = 0; i < g0.size(); ++i)
    {
        dot += static_cast<double>(g0[i]) * static_cast<double>(st_m.g_beam[i]);
        na += static_cast<double>(g0[i]) * static_cast<double>(g0[i]);
        nb += static_cast<double>(st_m.g_beam[i]) * static_cast<double>(st_m.g_beam[i]);
    }
    EXPECT_LT(std::abs(dot / std::sqrt(std::max(1e-12, na * nb))), 0.35);
}

TEST(SweptLidarNoiseModel, TiltedFloorPlaneRespectsOcclusionAndShroudCover)
{
    SweptLidarNoiseConfig cfg{};
    cfg.min_range_m           = 0.03;
    cfg.max_range_m           = 25.0;
    cfg.floor_tilt_rad        = 0.1279;
    cfg.floor_tilt_az_deg     = 135.09;
    cfg.floor_height_m        = 0.135;
    cfg.floor_max_range_m     = 2.75;
    cfg.floor_hit_prob        = 1.0;
    cfg.floor_intensity       = 18.0f;
    cfg.floor_range_noise_m   = 0.0;
    cfg.floor_min_bearing_deg = -178.5;
    cfg.floor_max_bearing_deg = -157.5;

    constexpr int n = 2160;
    const double  a_min = 3.14159265358979323846;
    const double  a_inc = (2.0 * 3.14159265358979323846) / static_cast<double>(n);

    // 1. Open space (far 6 m wall): beams in [-178.5, -157.5] deg hit the floor at 1.54..2.75 m.
    std::vector<float>   r_open(n, 6.0f);
    std::vector<float>   i_open(n, 200.0f);
    std::vector<float>   orig_open = r_open;
    std::vector<uint8_t> occ_none(n, 0u);
    std::mt19937         rng1(42u);
    applyTiltedFloorPlanePass(cfg, a_min, a_inc, -1, r_open, rng1, &i_open, &orig_open, &occ_none);
    int open_hits = 0;
    for (int k = 0; k < n; ++k)
    {
        if (i_open[k] == 18.0f && r_open[k] >= 1.45f && r_open[k] <= 2.76f) ++open_hits;
    }
    EXPECT_GT(open_hits, 100);

    // 2. Shroud / hand cover (< min_range_m -> close_occluded=1) + post-dropout near wall (orig=0.9 m, r=0.0):
    //    ZERO floor hits may leak through either!
    std::vector<float>   r_blk(n, 0.0f);
    std::vector<float>   i_blk(n, 0.0f);
    std::vector<float>   orig_blk(n, 0.90f);
    std::vector<uint8_t> occ_shroud(n, 0u);
    for (int k = 0; k < n / 2; ++k)
    {
        orig_blk[k]   = 0.0f;
        occ_shroud[k] = 1u;
    }
    std::mt19937 rng2(42u);
    applyTiltedFloorPlanePass(cfg, a_min, a_inc, -1, r_blk, rng2, &i_blk, &orig_blk, &occ_shroud);
    int leaked = 0;
    for (int k = 0; k < n; ++k)
    {
        if (r_blk[k] > 0.0f || i_blk[k] > 0.0f) ++leaked;
    }
    EXPECT_EQ(leaked, 0);
}

TEST(SweptLidarNoiseModelTest, LidarTransparentGlassPaneCollisionMatch)
{
    // Physically solid clear-glass panes are skipped by SweptLidarWorldCache so 2D LiDAR rays
    // pass straight through while Gazebo physics & ContactMonitor still enforce solid collisions.
    EXPECT_TRUE(isLidarTransparentCollisionName("site_glass_partitions/glass_partition_012_glass_pane_col"));
    EXPECT_TRUE(isLidarTransparentCollisionName("glass_partitions_and_doors/glass_pane_n_1_col"));
    EXPECT_TRUE(isLidarTransparentCollisionName("GLASS_PANE_EAST_COL"));
    EXPECT_TRUE(isLidarTransparentCollisionName("custom_wall/lidar_transparent_window_col"));
    EXPECT_TRUE(isLidarTransparentCollisionName("Lidar_Transparent"));

    // Solid framing, mullions, dark surfaces, and regular walls MUST stay visible to LiDAR.
    EXPECT_FALSE(isLidarTransparentCollisionName(""));
    EXPECT_FALSE(isLidarTransparentCollisionName("glass_metal_mullions/glass_mullion_n_1_col"));
    EXPECT_FALSE(isLidarTransparentCollisionName("glass_metal_mullions/glass_jamb_s_2_col"));
    EXPECT_FALSE(isLidarTransparentCollisionName("glass_metal_mullions/glass_header_n_col"));
    EXPECT_FALSE(isLidarTransparentCollisionName("dark_low_remission_panels_and_cabinets/dark_black_wall_panel_n1_col"));
    EXPECT_FALSE(isLidarTransparentCollisionName("corridor_walls/wall_001_col"));
}

}  // namespace
}  // namespace gazebo_sim
