#include "gazebo_sim_policy/ImuNoiseModel.h"

#include <cmath>
#include <limits>
#include <string>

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
    expectBad([](auto &c) { c.mount_rpy_rad = {0.0, std::numeric_limits<double>::infinity(), 0.0}; });
}

}  // namespace
}  // namespace gazebo_sim
