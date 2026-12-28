#include "gazebo_sim_policy/ImuNoiseModel.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"
#include "gazebo_sim_policy/TimedReleaseQueue.h"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

constexpr double kGravity = 9.80665;
constexpr double kPi      = 3.14159265358979323846;

TEST(ImuNoiseModelTest, WhiteNoiseMatchesConfiguredStdAcrossAxes)
{
    // Measured rig .93 WT901 white noise sigmas (106.26 Hz rest captures).
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2 = 0.00516;
    cfg.gyro_noise_std_rad_s = 0.000527;
    cfg.accel_bias_rw_std    = 0.0;
    cfg.gyro_bias_rw_std     = 0.0;

    ImuNoiseModel model;
    std::string   why;
    ASSERT_TRUE(model.configure(cfg, why, 0x112233u)) << why;

    const int      kN = 20000;
    ImuSampleInput in{};
    in.accel_mps2 = {0.0, 0.0, kGravity};
    in.gyro_rad_s = {0.0, 0.0, 0.0};
    in.dt_s       = 1.0 / 106.26;

    double sum_ax_sq = 0.0;
    double sum_az_sq = 0.0;
    double sum_gz_sq = 0.0;
    for (int i = 0; i < kN; ++i)
    {
        const auto out = model.step(in);
        sum_ax_sq += out.accel_mps2[0] * out.accel_mps2[0];
        const double daz = out.accel_mps2[2] - kGravity;
        sum_az_sq += daz * daz;
        sum_gz_sq += out.gyro_rad_s[2] * out.gyro_rad_s[2];
    }

    const double emp_ax = std::sqrt(sum_ax_sq / static_cast<double>(kN));
    const double emp_az = std::sqrt(sum_az_sq / static_cast<double>(kN));
    const double emp_gz = std::sqrt(sum_gz_sq / static_cast<double>(kN));

    EXPECT_NEAR(emp_ax, cfg.accel_noise_std_mps2, cfg.accel_noise_std_mps2 * 0.05);
    EXPECT_NEAR(emp_az, cfg.accel_noise_std_mps2, cfg.accel_noise_std_mps2 * 0.05);
    EXPECT_NEAR(emp_gz, cfg.gyro_noise_std_rad_s, cfg.gyro_noise_std_rad_s * 0.05);
}

TEST(ImuNoiseModelTest, BiasRandomWalkVarianceGrowsLinearlyWithElapsedTime)
{
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2 = 0.0;
    cfg.gyro_noise_std_rad_s = 0.0;
    cfg.accel_bias_rw_std    = 0.002;
    cfg.gyro_bias_rw_std     = 0.0004;

    const int    kTrials = 2000;
    const double dt_s    = 0.01;  // 100 Hz

    auto runRwVar = [&](int steps) {
        double sum_ab_sq = 0.0;
        double sum_gb_sq = 0.0;
        for (int t = 0; t < kTrials; ++t)
        {
            ImuNoiseModel model;
            std::string   why;
            model.configure(cfg, why, 10000u * static_cast<uint32_t>(steps) + static_cast<uint32_t>(t));
            ImuSampleInput in{};
            in.dt_s = dt_s;
            ImuSampleOutput last{};
            for (int i = 0; i < steps; ++i) last = model.step(in);
            sum_ab_sq += last.accel_bias_mps2[0] * last.accel_bias_mps2[0];
            sum_gb_sq += last.gyro_bias_rad_s[2] * last.gyro_bias_rad_s[2];
        }
        return std::pair<double, double>{sum_ab_sq / static_cast<double>(kTrials),
                                         sum_gb_sq / static_cast<double>(kTrials)};
    };

    const auto [ab_var_2s, gb_var_2s] = runRwVar(200);  // T = 2.0 s
    const auto [ab_var_8s, gb_var_8s] = runRwVar(800);  // T = 8.0 s

    const double exp_ab_2s = cfg.accel_bias_rw_std * cfg.accel_bias_rw_std * 2.0;
    const double exp_ab_8s = cfg.accel_bias_rw_std * cfg.accel_bias_rw_std * 8.0;
    const double exp_gb_2s = cfg.gyro_bias_rw_std * cfg.gyro_bias_rw_std * 2.0;
    const double exp_gb_8s = cfg.gyro_bias_rw_std * cfg.gyro_bias_rw_std * 8.0;

    EXPECT_NEAR(ab_var_2s, exp_ab_2s, exp_ab_2s * 0.12);
    EXPECT_NEAR(ab_var_8s, exp_ab_8s, exp_ab_8s * 0.12);
    EXPECT_NEAR(gb_var_2s, exp_gb_2s, exp_gb_2s * 0.12);
    EXPECT_NEAR(gb_var_8s, exp_gb_8s, exp_gb_8s * 0.12);
    EXPECT_NEAR(gb_var_8s / gb_var_2s, 4.0, 0.45);
}

TEST(ImuNoiseModelTest, TurnOnStaticAndRandomBiasOffsetMeasurements)
{
    // Deterministic static turn-on bias (rig .93 rest gz bias ~ +4.1e-5 rad/s).
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2 = 0.0;
    cfg.gyro_noise_std_rad_s = 0.0;
    cfg.accel_bias_rw_std    = 0.0;
    cfg.gyro_bias_rw_std     = 0.0;
    cfg.accel_bias_init_mps2 = {-0.12, -0.05, +0.03};
    cfg.gyro_bias_init_rad_s = {0.0, 0.0, +0.000041};

    ImuNoiseModel model;
    std::string   why;
    ASSERT_TRUE(model.configure(cfg, why, 77u)) << why;

    ImuSampleInput in{};
    in.accel_mps2 = {0.0, 0.0, kGravity};
    in.gyro_rad_s = {0.0, 0.0, 0.5};
    const auto out = model.step(in);
    EXPECT_NEAR(out.accel_mps2[0], -0.12, 1e-12);
    EXPECT_NEAR(out.accel_mps2[1], -0.05, 1e-12);
    EXPECT_NEAR(out.accel_mps2[2], kGravity + 0.03, 1e-12);
    EXPECT_NEAR(out.gyro_rad_s[2], 0.500041, 1e-12);

    // Stochastic per-boot turn-on bias draw std matches configured sigma over 4000 sessions.
    ImuNoiseConfig boot_cfg{};
    boot_cfg.accel_noise_std_mps2     = 0.0;
    boot_cfg.gyro_noise_std_rad_s     = 0.0;
    boot_cfg.accel_bias_rw_std        = 0.0;
    boot_cfg.gyro_bias_rw_std         = 0.0;
    boot_cfg.gyro_bias_init_std_rad_s = 0.00004;
    double sum_sq = 0.0;
    const int kBoots = 4000;
    for (int i = 0; i < kBoots; ++i)
    {
        ImuNoiseModel m;
        ASSERT_TRUE(m.configure(boot_cfg, why, 50000u + static_cast<uint32_t>(i)));
        const double gz_b = m.gyroBias()[2];
        sum_sq += gz_b * gz_b;
    }
    const double emp_boot_std = std::sqrt(sum_sq / static_cast<double>(kBoots));
    EXPECT_NEAR(emp_boot_std, boot_cfg.gyro_bias_init_std_rad_s, boot_cfg.gyro_bias_init_std_rad_s * 0.06);
}

TEST(ImuNoiseModelTest, MountRotationPreservesGravityNormAndRotatesAxesExactly)
{
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2 = 0.0;
    cfg.gyro_noise_std_rad_s = 0.0;
    cfg.accel_bias_rw_std    = 0.0;
    cfg.gyro_bias_rw_std     = 0.0;
    cfg.mount_rpy_rad        = {0.37, -0.52, 1.13};  // Arbitrary 3D SO(3) mount

    ImuNoiseModel model;
    std::string   why;
    ASSERT_TRUE(model.configure(cfg, why, 1u)) << why;

    ImuSampleInput in{};
    in.accel_mps2 = {0.0, 0.0, kGravity};
    in.gyro_rad_s = {0.1, -0.2, 0.8};
    const auto out = model.step(in);

    const double g_norm = std::sqrt(out.accel_mps2[0] * out.accel_mps2[0] +
                                    out.accel_mps2[1] * out.accel_mps2[1] +
                                    out.accel_mps2[2] * out.accel_mps2[2]);
    EXPECT_NEAR(g_norm, kGravity, 1e-12);

    const double w_in  = std::sqrt(0.1 * 0.1 + 0.2 * 0.2 + 0.8 * 0.8);
    const double w_out = std::sqrt(out.gyro_rad_s[0] * out.gyro_rad_s[0] +
                                   out.gyro_rad_s[1] * out.gyro_rad_s[1] +
                                   out.gyro_rad_s[2] * out.gyro_rad_s[2]);
    EXPECT_NEAR(w_out, w_in, 1e-12);

    // 90 deg yaw mount: imu +X maps to body +Y.
    cfg.mount_rpy_rad = {0.0, 0.0, 0.5 * kPi};
    ASSERT_TRUE(model.configure(cfg, why, 2u));
    in.accel_mps2 = {1.0, 0.0, 0.0};
    in.gyro_rad_s = {0.0, 0.0, 1.0};
    const auto out90 = model.step(in);
    EXPECT_NEAR(out90.accel_mps2[0], 0.0, 1e-12);
    EXPECT_NEAR(out90.accel_mps2[1], 1.0, 1e-12);
    EXPECT_NEAR(out90.accel_mps2[2], 0.0, 1e-12);
    EXPECT_NEAR(out90.gyro_rad_s[2], 1.0, 1e-12);
}

TEST(ImuNoiseModelTest, ScaleFactorsAndFaultStepsApplyInBodyFrame)
{
    // Measured rig .93 WT901 scale factors: accel_scale=1.0353, gyro_scale=0.9930.
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2 = 0.0;
    cfg.gyro_noise_std_rad_s = 0.0;
    cfg.accel_bias_rw_std    = 0.0;
    cfg.gyro_bias_rw_std     = 0.0;
    cfg.accel_scale          = 1.0353;
    cfg.gyro_scale           = 0.9930;

    ImuNoiseModel model;
    std::string   why;
    ASSERT_TRUE(model.configure(cfg, why, 3u)) << why;

    ImuSampleInput in{};
    in.accel_mps2         = {0.0, 0.0, kGravity};
    in.gyro_rad_s         = {0.0, 0.0, 1.0};
    in.fault_accel_x_step = 0.25;
    in.fault_gyro_z_step  = -0.05;
    const auto out = model.step(in);

    EXPECT_NEAR(out.accel_mps2[0], 0.25, 1e-12);
    EXPECT_NEAR(out.accel_mps2[2], kGravity * 1.0353, 1e-9);
    EXPECT_NEAR(out.gyro_rad_s[2], 0.9930 - 0.05, 1e-12);
}

TEST(ImuNoiseModelTest, RejectsInvalidConfigsAndNonPositiveScales)
{
    auto expectBad = [](auto mutate) {
        ImuNoiseConfig cfg{};
        mutate(cfg);
        std::string   why;
        ImuNoiseModel m;
        EXPECT_FALSE(m.configure(cfg, why));
        EXPECT_FALSE(why.empty());
    };
    expectBad([](auto &c) { c.accel_scale = 0.0; });
    expectBad([](auto &c) { c.accel_scale = -1.0; });
    expectBad([](auto &c) { c.gyro_scale = 0.0; });
    expectBad([](auto &c) { c.gyro_scale = std::numeric_limits<double>::quiet_NaN(); });
    expectBad([](auto &c) { c.accel_noise_std_mps2 = -0.01; });
    expectBad([](auto &c) { c.gyro_noise_std_rad_s = -0.001; });
    expectBad([](auto &c) { c.accel_bias_rw_std = -0.001; });
    expectBad([](auto &c) { c.gyro_bias_rw_std = -0.0001; });
    expectBad([](auto &c) { c.accel_bias_init_std_mps2 = -0.01; });
    expectBad([](auto &c) { c.gyro_bias_init_std_rad_s = -0.001; });
    expectBad([](auto &c) { c.accel_quant_mps2 = -0.001; });
    expectBad([](auto &c) { c.gyro_quant_rad_s = std::numeric_limits<double>::quiet_NaN(); });
    expectBad([](auto &c) { c.mount_rpy_rad = {0.0, std::numeric_limits<double>::infinity(), 0.0}; });
}

TEST(ImuNoiseModelTest, EntropySeedsAreUncorrelatedAndExplicitSeedsReplayBitIdentically)
{
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2 = 0.01;
    cfg.gyro_noise_std_rad_s = 0.002;
    cfg.accel_bias_rw_std    = 0.0;
    cfg.gyro_bias_rw_std     = 0.0;

    bool           from_ent_a = false;
    bool           from_ent_b = false;
    const uint32_t seed_a     = resolveSeed32(0u, &from_ent_a);
    const uint32_t seed_b     = resolveSeed32(0u, &from_ent_b);
    EXPECT_TRUE(from_ent_a);
    EXPECT_TRUE(from_ent_b);
    EXPECT_NE(seed_a, 0u);
    EXPECT_NE(seed_b, 0u);
    EXPECT_NE(seed_a, seed_b);

    // SplitMix64 derivation produces distinct non-zero seeds across all sensor streams.
    std::set<uint32_t> derived;
    for (uint64_t idx = 1u; idx <= 12u; ++idx)
    {
        const uint32_t s = deriveSensorSeed(42u, idx);
        EXPECT_NE(s, 0u);
        EXPECT_TRUE(derived.insert(s).second);
    }
    EXPECT_NE(deriveSensorSeed(42u, SensorSeedStream::Camera0), deriveSensorSeed(42u, SensorSeedStream::Camera1));
    // Pin SplitMix64 golden vector (cross-checked with Python launch derivation).
    EXPECT_EQ(deriveSensorSeed(42u, SensorSeedStream::Wheel), 0x094A8555u);
    EXPECT_EQ(deriveSensorSeed(42u, SensorSeedStream::D455Front), 0x9F53740Cu);

    auto collectGz = [&](uint32_t seed) {
        ImuNoiseModel model;
        std::string   why;
        EXPECT_TRUE(model.configure(cfg, why, seed)) << why;
        ImuSampleInput in{};
        in.dt_s = 0.01;
        std::vector<double> vals;
        vals.reserve(2000u);
        for (int i = 0; i < 2000; ++i) vals.push_back(model.step(in).gyro_rad_s[2]);
        return vals;
    };

    const auto seq_a = collectGz(seed_a);
    const auto seq_b = collectGz(seed_b);
    ASSERT_EQ(seq_a.size(), seq_b.size());

    double mean_a = 0.0;
    double mean_b = 0.0;
    for (std::size_t i = 0; i < seq_a.size(); ++i)
    {
        mean_a += seq_a[i];
        mean_b += seq_b[i];
    }
    mean_a /= static_cast<double>(seq_a.size());
    mean_b /= static_cast<double>(seq_b.size());
    double cov = 0.0, var_a = 0.0, var_b = 0.0;
    for (std::size_t i = 0; i < seq_a.size(); ++i)
    {
        const double da = seq_a[i] - mean_a;
        const double db = seq_b[i] - mean_b;
        cov += da * db;
        var_a += da * da;
        var_b += db * db;
    }
    const double corr = cov / std::sqrt(var_a * var_b);
    EXPECT_LT(std::abs(corr), 0.15) << "distinct entropy seeds produced correlated noise r=" << corr;

    // Explicit identical seeds replay bit-for-bit identically.
    bool           from_ent_exp = true;
    const uint32_t explicit_s   = resolveSeed32(123456789u, &from_ent_exp);
    EXPECT_FALSE(from_ent_exp);
    EXPECT_EQ(explicit_s, 123456789u);
    const auto replay_1 = collectGz(explicit_s);
    const auto replay_2 = collectGz(explicit_s);
    EXPECT_EQ(replay_1, replay_2);
}

TEST(ImuNoiseModelTest, TimedReleaseQueueHasSubMillisecondJitterAndHonorsClear)
{
    using Clock = std::chrono::steady_clock;
    constexpr int  kSamples   = 40;
    constexpr auto kPeriod    = std::chrono::milliseconds(10);
    constexpr auto kDelay     = std::chrono::milliseconds(11);

    std::mutex                               mtx;
    std::condition_variable                  done_cv;
    std::vector<std::pair<int, Clock::time_point>> released;
    released.reserve(kSamples);

    TimedReleaseQueue<int> queue([&](int &&seq) {
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(mtx);
        released.emplace_back(seq, now);
        if (released.size() == static_cast<std::size_t>(kSamples)) done_cv.notify_one();
    });

    const auto t0 = Clock::now() + std::chrono::milliseconds(5);
    for (int i = 0; i < kSamples; ++i)
    {
        const auto scheduled = t0 + i * kPeriod + kDelay;
        queue.push(scheduled, int{i});
    }

    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(done_cv.wait_for(lock, std::chrono::seconds(5),
                                     [&]() { return released.size() == static_cast<std::size_t>(kSamples); }));
    }

    std::vector<double> intervals_ms;
    intervals_ms.reserve(kSamples - 1);
    for (int i = 0; i < kSamples; ++i)
    {
        EXPECT_EQ(released[i].first, i);
        if (i > 0)
        {
            const double dt_ms =
                std::chrono::duration<double, std::milli>(released[i].second - released[i - 1].second).count();
            intervals_ms.push_back(dt_ms);
        }
    }
    double mean_ms = 0.0;
    for (double v : intervals_ms) mean_ms += v;
    mean_ms /= static_cast<double>(intervals_ms.size());
    double var_ms = 0.0;
    for (double v : intervals_ms) var_ms += (v - mean_ms) * (v - mean_ms);
    const double std_ms = std::sqrt(var_ms / static_cast<double>(intervals_ms.size()));

    EXPECT_NEAR(mean_ms, 10.0, 0.5);
    EXPECT_LT(std_ms, 0.5) << "release interval std dev exceeded 0.5 ms: " << std_ms << " ms";

    // clear() discards queued future items cleanly without publishing them.
    queue.push(Clock::now() + std::chrono::seconds(30), 999);
    EXPECT_EQ(queue.pendingCount(), 1u);
    queue.clear();
    EXPECT_EQ(queue.pendingCount(), 0u);
    queue.stop();
}

TEST(ImuNoiseModelTest, OrientationNoiseAndSixAxisYawDriftMatchSpec)
{
    // WT901 datasheet: 0.05 deg (0.000873 rad) attitude jitter + 6-axis cumulative yaw drift from gyro Z bias.
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2     = 0.0;
    cfg.gyro_noise_std_rad_s     = 0.0;
    cfg.accel_bias_rw_std        = 0.0;
    cfg.gyro_bias_rw_std         = 0.0;
    cfg.gyro_bias_init_rad_s     = {0.0, 0.0, 0.001};  // 1 mrad/s steady Z bias -> 0.01 rad over 10 s
    cfg.orient_rp_noise_std_rad  = 0.000873;
    cfg.orient_yaw_noise_std_rad = 0.000873;
    cfg.orient_yaw_bias_drift    = true;

    ImuNoiseModel model;
    std::string   why;
    ASSERT_TRUE(model.configure(cfg, why, 0xCAFE1234u)) << why;

    ImuSampleInput in{};
    in.dt_s = 0.01;  // 100 Hz
    double sum_roll_sq  = 0.0;
    double sum_pitch_sq = 0.0;
    double sum_yaw_err_sq = 0.0;
    const int kSteps = 1000;  // 10.0 s
    for (int i = 0; i < kSteps; ++i)
    {
        const auto out = model.step(in);
        const auto &q  = out.orientation_xyzw;
        const double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        EXPECT_NEAR(norm, 1.0, 1e-12);
        const double roll  = std::atan2(2.0 * (q[3] * q[0] + q[1] * q[2]), 1.0 - 2.0 * (q[0] * q[0] + q[1] * q[1]));
        const double pitch = std::asin(std::clamp(2.0 * (q[3] * q[1] - q[2] * q[0]), -1.0, 1.0));
        const double yaw   = std::atan2(2.0 * (q[3] * q[2] + q[0] * q[1]), 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
        const double expected_drift = 0.001 * static_cast<double>(i + 1) * in.dt_s;
        sum_roll_sq += roll * roll;
        sum_pitch_sq += pitch * pitch;
        sum_yaw_err_sq += (yaw - expected_drift) * (yaw - expected_drift);
    }

    EXPECT_NEAR(model.yawDriftRad(), 0.01, 1e-12);
    EXPECT_NEAR(std::sqrt(sum_roll_sq / kSteps), cfg.orient_rp_noise_std_rad, cfg.orient_rp_noise_std_rad * 0.12);
    EXPECT_NEAR(std::sqrt(sum_pitch_sq / kSteps), cfg.orient_rp_noise_std_rad, cfg.orient_rp_noise_std_rad * 0.12);
    EXPECT_NEAR(std::sqrt(sum_yaw_err_sq / kSteps), cfg.orient_yaw_noise_std_rad, cfg.orient_yaw_noise_std_rad * 0.12);
}

TEST(ImuNoiseModelTest, AdcQuantizationAndDisabledOrientationMatchRawSixAxisImu)
{
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2 = 0.0082;
    cfg.gyro_noise_std_rad_s = 0.00062;
    cfg.accel_bias_rw_std    = 0.0;
    cfg.gyro_bias_rw_std     = 0.0;
    cfg.accel_quant_mps2     = 0.004789;
    cfg.gyro_quant_rad_s     = 0.0010652;
    cfg.reports_orientation  = false;

    ImuNoiseModel model;
    std::string   why;
    ASSERT_TRUE(model.configure(cfg, why, 0x5A5A5A5Au)) << why;

    ImuSampleInput in{};
    in.accel_mps2       = {-0.33, -0.27, -9.48};
    in.gyro_rad_s       = {0.0, 0.0, 0.25};
    in.orientation_xyzw = {0.0, 0.0, 0.0, 1.0};
    in.dt_s             = 1.0 / 106.21;

    for (int i = 0; i < 200; ++i)
    {
        const auto out = model.step(in);
        for (double a : out.accel_mps2)
        {
            const double q_idx = a / cfg.accel_quant_mps2;
            EXPECT_NEAR(q_idx, std::round(q_idx), 1e-9);
        }
        for (double g : out.gyro_rad_s)
        {
            const double q_idx = g / cfg.gyro_quant_rad_s;
            EXPECT_NEAR(q_idx, std::round(q_idx), 1e-9);
        }
        EXPECT_DOUBLE_EQ(out.orientation_xyzw[0], 0.0);
        EXPECT_DOUBLE_EQ(out.orientation_xyzw[1], 0.0);
        EXPECT_DOUBLE_EQ(out.orientation_xyzw[2], 0.0);
        EXPECT_DOUBLE_EQ(out.orientation_xyzw[3], 0.0);
    }
}

TEST(ImuNoiseModelTest, MountRotationRecoversBodyOrientationFromWorldImuQuaternion)
{
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2 = 0.0;
    cfg.gyro_noise_std_rad_s = 0.0;
    cfg.accel_bias_rw_std    = 0.0;
    cfg.gyro_bias_rw_std     = 0.0;
    cfg.mount_rpy_rad        = {0.37, -0.52, 1.13};

    ImuNoiseModel model;
    std::string   why;
    ASSERT_TRUE(model.configure(cfg, why, 7u)) << why;

    // 1. Body aligned with world (world_q_b = identity) => raw IMU reports world_q_imu = b_q_imu.
    //    Mount un-rotation must recover world_q_b == (0, 0, 0, 1).
    const auto b_q_imu = imuQuatFromRpy(cfg.mount_rpy_rad[0], cfg.mount_rpy_rad[1], cfg.mount_rpy_rad[2]);
    ImuSampleInput in{};
    in.orientation_xyzw = b_q_imu;
    const auto out_id   = model.step(in);
    EXPECT_NEAR(out_id.orientation_xyzw[0], 0.0, 1e-12);
    EXPECT_NEAR(out_id.orientation_xyzw[1], 0.0, 1e-12);
    EXPECT_NEAR(out_id.orientation_xyzw[2], 0.0, 1e-12);
    EXPECT_NEAR(out_id.orientation_xyzw[3], 1.0, 1e-12);

    // 2. Arbitrary body pose world_q_b_true => raw IMU reports world_q_imu = world_q_b_true * b_q_imu.
    const auto world_q_b_true = imuQuatFromRpy(0.25, -0.31, 0.87);
    const auto world_q_imu    = imuQuatMul(world_q_b_true, b_q_imu);
    in.orientation_xyzw       = world_q_imu;
    const auto out_rot        = model.step(in);
    const double dot = out_rot.orientation_xyzw[0] * world_q_b_true[0] +
                       out_rot.orientation_xyzw[1] * world_q_b_true[1] +
                       out_rot.orientation_xyzw[2] * world_q_b_true[2] +
                       out_rot.orientation_xyzw[3] * world_q_b_true[3];
    EXPECT_NEAR(std::abs(dot), 1.0, 1e-12);
    const double sign = dot >= 0.0 ? 1.0 : -1.0;
    for (std::size_t k = 0; k < 4u; ++k)
    {
        EXPECT_NEAR(sign * out_rot.orientation_xyzw[k], world_q_b_true[k], 1e-12);
    }

    // 3. 90 deg yaw mount (common upside-down / sideways IMU mount) must not double to 180 deg.
    cfg.mount_rpy_rad = {0.0, 0.0, 0.5 * kPi};
    ASSERT_TRUE(model.configure(cfg, why, 8u)) << why;
    in.orientation_xyzw = imuQuatFromRpy(0.0, 0.0, 0.5 * kPi);
    const auto out90    = model.step(in);
    EXPECT_NEAR(out90.orientation_xyzw[0], 0.0, 1e-12);
    EXPECT_NEAR(out90.orientation_xyzw[1], 0.0, 1e-12);
    EXPECT_NEAR(out90.orientation_xyzw[2], 0.0, 1e-12);
    EXPECT_NEAR(out90.orientation_xyzw[3], 1.0, 1e-12);
}

TEST(ImuNoiseModelTest, MotionAndLiftVibrationKeepRestRmsIdenticalAndElevateMovingRms)
{
    ImuNoiseConfig base_cfg{};
    base_cfg.accel_noise_std_mps2 = 0.00516;
    base_cfg.gyro_noise_std_rad_s = 0.000527;
    base_cfg.accel_bias_rw_std    = 0.0;
    base_cfg.gyro_bias_rw_std     = 0.0;

    ImuNoiseConfig vib_cfg      = base_cfg;
    vib_cfg.vib_accel_per_mps   = 0.08;
    vib_cfg.vib_gyro_per_mps    = 0.008;
    vib_cfg.vib_lift_accel_mps2 = 0.06;

    ImuNoiseModel m_base;
    ImuNoiseModel m_vib_rest;
    std::string   why;
    ASSERT_TRUE(m_base.configure(base_cfg, why, 0x20261217u)) << why;
    ASSERT_TRUE(m_vib_rest.configure(vib_cfg, why, 0x20261217u)) << why;

    ImuSampleInput rest_in{};
    rest_in.accel_mps2 = {0.0, 0.0, kGravity};
    rest_in.gyro_rad_s = {0.0, 0.0, 0.0};
    rest_in.dt_s       = 0.01;
    // 1. At rest, vibration-enabled model must match baseline bit-for-bit (preserving calibrated rest RMS).
    for (int i = 0; i < 500; ++i)
    {
        const auto o_base = m_base.step(rest_in);
        const auto o_vib  = m_vib_rest.step(rest_in);
        EXPECT_EQ(o_base.accel_mps2, o_vib.accel_mps2);
        EXPECT_EQ(o_base.gyro_rad_s, o_vib.gyro_rad_s);
    }

    // 2. Moving at 0.8 m/s elevates accel & gyro RMS per hypot(base, vib_gain * speed).
    ImuNoiseModel m_move;
    ASSERT_TRUE(m_move.configure(vib_cfg, why, 0x30261217u)) << why;
    ImuSampleInput move_in     = rest_in;
    move_in.linear_speed_mps   = 0.8;
    constexpr int kSamples     = 20000;
    double        sum_ax_sq    = 0.0;
    double        sum_gz_sq    = 0.0;
    for (int i = 0; i < kSamples; ++i)
    {
        const auto out = m_move.step(move_in);
        sum_ax_sq += out.accel_mps2[0] * out.accel_mps2[0];
        sum_gz_sq += out.gyro_rad_s[2] * out.gyro_rad_s[2];
    }
    const double emp_move_ax = std::sqrt(sum_ax_sq / static_cast<double>(kSamples));
    const double emp_move_gz = std::sqrt(sum_gz_sq / static_cast<double>(kSamples));
    const double exp_move_ax = std::hypot(vib_cfg.accel_noise_std_mps2, vib_cfg.vib_accel_per_mps * 0.8);
    const double exp_move_gz = std::hypot(vib_cfg.gyro_noise_std_rad_s, vib_cfg.vib_gyro_per_mps * 0.8);
    EXPECT_NEAR(emp_move_ax, exp_move_ax, exp_move_ax * 0.05);
    EXPECT_NEAR(emp_move_gz, exp_move_gz, exp_move_gz * 0.05);
    EXPECT_GT(emp_move_ax, base_cfg.accel_noise_std_mps2 * 5.0);
    EXPECT_GT(emp_move_gz, base_cfg.gyro_noise_std_rad_s * 5.0);

    // 3. Lift actuator vibration at rest elevates accel RMS without altering gyro RMS.
    ImuNoiseModel m_lift;
    ASSERT_TRUE(m_lift.configure(vib_cfg, why, 0x40261217u)) << why;
    ImuSampleInput lift_in = rest_in;
    lift_in.lift_moving    = true;
    double sum_lift_ax_sq  = 0.0;
    double sum_lift_gz_sq  = 0.0;
    for (int i = 0; i < kSamples; ++i)
    {
        const auto out = m_lift.step(lift_in);
        sum_lift_ax_sq += out.accel_mps2[0] * out.accel_mps2[0];
        sum_lift_gz_sq += out.gyro_rad_s[2] * out.gyro_rad_s[2];
    }
    const double emp_lift_ax = std::sqrt(sum_lift_ax_sq / static_cast<double>(kSamples));
    const double emp_lift_gz = std::sqrt(sum_lift_gz_sq / static_cast<double>(kSamples));
    const double exp_lift_ax = std::hypot(vib_cfg.accel_noise_std_mps2, vib_cfg.vib_lift_accel_mps2);
    EXPECT_NEAR(emp_lift_ax, exp_lift_ax, exp_lift_ax * 0.05);
    EXPECT_NEAR(emp_lift_gz, base_cfg.gyro_noise_std_rad_s, base_cfg.gyro_noise_std_rad_s * 0.05);

    // 4. Reject negative / NaN vibration gains.
    ImuNoiseConfig bad = vib_cfg;
    bad.vib_accel_per_mps = -0.01;
    EXPECT_FALSE(validateImuNoiseConfig(bad, why));
    bad = vib_cfg;
    bad.vib_gyro_per_mps = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(validateImuNoiseConfig(bad, why));
    bad = vib_cfg;
    bad.vib_lift_accel_mps2 = -0.02;
    EXPECT_FALSE(validateImuNoiseConfig(bad, why));
}

TEST(ImuNoiseModelTest, AnisotropicAxisVibrationMatchesPerAxisRmsAndDefaultIsBitIdentical)
{
    ImuNoiseConfig iso{};
    iso.accel_noise_std_mps2 = 0.02;
    iso.gyro_noise_std_rad_s = 0.001;
    iso.accel_bias_rw_std    = 0.0;
    iso.gyro_bias_rw_std     = 0.0;
    iso.vib_accel_per_mps    = 1.05;
    iso.vib_gyro_per_mps     = 0.0115;

    ImuNoiseConfig explicit_ones = iso;
    explicit_ones.vib_accel_axis_scale = {1.0, 1.0, 1.0};
    explicit_ones.vib_gyro_axis_scale  = {1.0, 1.0, 1.0};

    ImuNoiseModel m_iso, m_ones;
    std::string   why;
    ASSERT_TRUE(m_iso.configure(iso, why, 0x12280810u)) << why;
    ASSERT_TRUE(m_ones.configure(explicit_ones, why, 0x12280810u)) << why;

    ImuSampleInput move_in{};
    move_in.accel_mps2       = {0.0, 0.0, 0.0};
    move_in.gyro_rad_s       = {0.0, 0.0, 0.0};
    move_in.dt_s             = 0.01;
    move_in.linear_speed_mps = 1.0;

    for (int i = 0; i < 64; ++i)
    {
        const auto a = m_iso.step(move_in);
        const auto b = m_ones.step(move_in);
        EXPECT_EQ(a.accel_mps2, b.accel_mps2);
        EXPECT_EQ(a.gyro_rad_s, b.gyro_rad_s);
    }

    // Anisotropic Smart-Cart corridor floor vibration (vertical ~2x horizontal, pitch/roll ~2-3x yaw).
    ImuNoiseConfig aniso = iso;
    aniso.vib_accel_axis_scale = {0.95, 0.62, 1.98};
    aniso.vib_gyro_axis_scale  = {1.85, 3.10, 1.00};
    ImuNoiseModel m_aniso;
    ASSERT_TRUE(m_aniso.configure(aniso, why, 0x12280810u)) << why;

    std::array<double, 3> a_sq{0.0, 0.0, 0.0};
    std::array<double, 3> g_sq{0.0, 0.0, 0.0};
    constexpr int         kN = 8000;
    for (int i = 0; i < kN; ++i)
    {
        const auto out = m_aniso.step(move_in);
        for (std::size_t k = 0u; k < 3u; ++k)
        {
            a_sq[k] += out.accel_mps2[k] * out.accel_mps2[k];
            g_sq[k] += out.gyro_rad_s[k] * out.gyro_rad_s[k];
        }
    }
    for (std::size_t k = 0u; k < 3u; ++k)
    {
        const double emp_a = std::sqrt(a_sq[k] / static_cast<double>(kN));
        const double exp_a = std::hypot(aniso.accel_noise_std_mps2, aniso.vib_accel_per_mps * aniso.vib_accel_axis_scale[k]);
        EXPECT_NEAR(emp_a, exp_a, exp_a * 0.05);

        const double emp_g = std::sqrt(g_sq[k] / static_cast<double>(kN));
        const double exp_g = std::hypot(aniso.gyro_noise_std_rad_s, aniso.vib_gyro_per_mps * aniso.vib_gyro_axis_scale[k]);
        EXPECT_NEAR(emp_g, exp_g, exp_g * 0.05);
    }

    // Reject negative / non-finite axis scales.
    ImuNoiseConfig bad = aniso;
    bad.vib_accel_axis_scale[2] = -0.5;
    EXPECT_FALSE(validateImuNoiseConfig(bad, why));
    bad = aniso;
    bad.vib_gyro_axis_scale[1] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(validateImuNoiseConfig(bad, why));
}

TEST(ImuNoiseModelTest, Ar1ResonantVibrationMatchesAutocorrelationAndZeroRhoIsBitIdentical)
{
    ImuNoiseConfig base{};
    base.accel_noise_std_mps2 = 0.008;
    base.gyro_noise_std_rad_s = 0.0006;
    base.accel_bias_rw_std    = 0.0;
    base.gyro_bias_rw_std     = 0.0;
    base.vib_accel_per_mps    = 1.05;
    base.vib_accel_axis_scale = {0.95, 0.62, 1.98};
    base.vib_accel_ar1_rho    = 0.0;

    ImuNoiseConfig ar1 = base;
    ar1.vib_accel_ar1_rho = -0.68;

    ImuNoiseModel m_white, m_ar1;
    std::string   why;
    ASSERT_TRUE(m_white.configure(base, why, 0x1228BEEFu)) << why;
    ASSERT_TRUE(m_ar1.configure(ar1, why, 0x1228BEEFu)) << why;

    ImuSampleInput move_in{};
    move_in.accel_mps2       = {0.0, 0.0, 0.0};
    move_in.gyro_rad_s       = {0.0, 0.0, 0.0};
    move_in.dt_s             = 0.01;
    move_in.linear_speed_mps = 1.0;

    constexpr int       kN = 10000;
    std::vector<double> az_vals(kN);
    double              az_sq = 0.0;
    for (int i = 0; i < kN; ++i)
    {
        const auto out = m_ar1.step(move_in);
        az_vals[i]     = out.accel_mps2[2];
        az_sq         += out.accel_mps2[2] * out.accel_mps2[2];
    }
    const double emp_std = std::sqrt(az_sq / static_cast<double>(kN));
    const double exp_std = std::hypot(ar1.accel_noise_std_mps2, ar1.vib_accel_per_mps * ar1.vib_accel_axis_scale[2]);
    EXPECT_NEAR(emp_std, exp_std, exp_std * 0.05);

    double c1 = 0.0, c2 = 0.0;
    for (int i = 2; i < kN; ++i)
    {
        c1 += az_vals[i] * az_vals[i - 1];
        c2 += az_vals[i] * az_vals[i - 2];
    }
    const double r1 = c1 / az_sq;
    const double r2 = c2 / az_sq;
    EXPECT_NEAR(r1, -0.68, 0.04);
    EXPECT_NEAR(r2, 0.68 * 0.68, 0.04);

    // Reject |rho| > 0.95.
    ImuNoiseConfig bad = ar1;
    bad.vib_accel_ar1_rho = -0.99;
    EXPECT_FALSE(validateImuNoiseConfig(bad, why));
}

}  // namespace
}  // namespace gazebo_sim
