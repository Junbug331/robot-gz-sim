#include "gazebo_sim_policy/DiffDriveOdomNoiseModel.h"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

constexpr double kPi    = 3.14159265358979323846;
constexpr double kTwoPi = 6.28318530717958647692;

TEST(DiffDriveOdomNoiseModelTest, ZeroDriftIdealMatchesPhysicalKinematicsExactly)
{
    DiffDriveOdomNoiseConfig cfg{};
    DiffDriveOdomNoiseModel  model(12345u);
    DiffDriveOdomPose2D      pose{};

    const double r_m = 0.050;
    const double b_m = 0.613;

    // Drive 5.0 m straight in 500 steps, then pure 360 deg spin in 400 steps.
    const double d_wheel_straight = (5.0 / 500.0) / r_m;
    for (int i = 0; i < 500; ++i)
    {
        const auto s = model.step(cfg, d_wheel_straight, d_wheel_straight);
        integrateDiffDriveOdom2D(pose, s.d_enc_left_rad, s.d_enc_right_rad, r_m, b_m);
    }
    EXPECT_NEAR(pose.x_m, 5.0, 1e-12);
    EXPECT_NEAR(pose.y_m, 0.0, 1e-12);
    EXPECT_NEAR(pose.yaw_rad, 0.0, 1e-12);

    const double d_wheel_spin = (kTwoPi * 0.5 * b_m / 400.0) / r_m;
    for (int i = 0; i < 400; ++i)
    {
        const auto s = model.step(cfg, -d_wheel_spin, +d_wheel_spin);
        integrateDiffDriveOdom2D(pose, s.d_enc_left_rad, s.d_enc_right_rad, r_m, b_m);
    }
    EXPECT_NEAR(pose.x_m, 5.0, 1e-12);
    EXPECT_NEAR(pose.y_m, 0.0, 1e-12);
    EXPECT_NEAR(pose.yaw_rad, kTwoPi, 1e-12);
}

TEST(DiffDriveOdomNoiseModelTest, TireRadiusAsymmetryCausesDeterministicStraightLineLateralDrift)
{
    DiffDriveOdomNoiseConfig cfg{};
    cfg.delta_r_left  = +0.004;
    cfg.delta_r_right = -0.004;

    DiffDriveOdomNoiseModel model(7u);
    DiffDriveOdomPose2D     pose{};

    const double r_m    = 0.080;
    const double b_m    = 0.565;
    const double dist_m = 10.0;
    const int    steps  = 1000;
    const double d_phys = (dist_m / steps) / r_m;

    for (int i = 0; i < steps; ++i)
    {
        const auto s = model.step(cfg, d_phys, d_phys);
        integrateDiffDriveOdom2D(pose, s.d_enc_left_rad, s.d_enc_right_rad, r_m, b_m);
    }

    // Analytic reported arc: d_enc_L = d_phys / (1 + dr_L), d_enc_R = d_phys / (1 + dr_R).
    const double scale_l          = 1.0 / (1.0 + cfg.delta_r_left);
    const double scale_r          = 1.0 / (1.0 + cfg.delta_r_right);
    const double expected_yaw_rad = (dist_m / b_m) * (scale_r - scale_l);
    const double expected_arc_m   = 0.5 * dist_m * (scale_l + scale_r);
    const double expected_y_m     = (expected_arc_m / expected_yaw_rad) * (1.0 - std::cos(expected_yaw_rad));

    EXPECT_NEAR(pose.yaw_rad, expected_yaw_rad, 1e-6);
    EXPECT_NEAR(pose.y_m, expected_y_m, 1e-4);
    EXPECT_GT(std::abs(pose.y_m), 0.50);
}

TEST(DiffDriveOdomNoiseModelTest, EffectiveWheelbaseScrubBiasesPureSpinHeadingExactly)
{
    // Case 1: rig .93 measured smooth-spin scrub (REPORT_SPIN_SHAKE_1209.md: ~0.07% over 2-3.5 turns).
    {
        DiffDriveOdomNoiseConfig cfg{};
        cfg.effective_wheelbase_scale = 1.0007;
        DiffDriveOdomNoiseModel model(11u);
        DiffDriveOdomPose2D     pose{};

        const double r_m    = 0.050;
        const double b_m    = 0.613;
        const int    steps  = 600;
        const double d_spin = (kTwoPi * 0.5 * b_m / steps) / r_m;
        for (int i = 0; i < steps; ++i)
        {
            const auto s = model.step(cfg, -d_spin, +d_spin);
            integrateDiffDriveOdom2D(pose, s.d_enc_left_rad, s.d_enc_right_rad, r_m, b_m);
        }
        EXPECT_NEAR(pose.yaw_rad, kTwoPi * 1.0007, 1e-9);
        EXPECT_NEAR(pose.x_m, 0.0, 1e-12);
        EXPECT_NEAR(pose.y_m, 0.0, 1e-12);
    }

    // Case 2: generic_diff_drive scrub (1.05).
    {
        DiffDriveOdomNoiseConfig cfg{};
        cfg.effective_wheelbase_scale = 1.05;
        DiffDriveOdomNoiseModel model(13u);
        DiffDriveOdomPose2D     pose{};

        const double r_m    = 0.080;
        const double b_m    = 0.500;
        const int    steps  = 400;
        const double d_spin = (kTwoPi * 0.5 * b_m / steps) / r_m;
        for (int i = 0; i < steps; ++i)
        {
            const auto s = model.step(cfg, -d_spin, +d_spin);
            integrateDiffDriveOdom2D(pose, s.d_enc_left_rad, s.d_enc_right_rad, r_m, b_m);
        }
        EXPECT_NEAR(pose.yaw_rad, kTwoPi * 1.05, 1e-9);
        EXPECT_NEAR(pose.x_m, 0.0, 1e-12);
        EXPECT_NEAR(pose.y_m, 0.0, 1e-12);
    }
}

TEST(DiffDriveOdomNoiseModelTest, ProportionalSlipNoiseVarianceScalesLinearlyWithDistance)
{
    DiffDriveOdomNoiseConfig cfg{};
    cfg.slip_noise_lon_std = 0.008;
    cfg.slip_noise_yaw_std = 0.015;

    const double r_m      = 0.050;
    const double b_m      = 0.613;
    const int    kTrials  = 4000;
    const double d_step   = 0.20;  // 0.20 rad/step = 0.01 m/step

    auto runLonVar = [&](int steps) {
        DiffDriveOdomNoiseModel model(0xBEEFu + static_cast<uint32_t>(steps));
        double                  sum_sq = 0.0;
        const double            true_rad = steps * d_step;
        for (int t = 0; t < kTrials; ++t)
        {
            double enc_common = 0.0;
            for (int i = 0; i < steps; ++i)
            {
                const auto s = model.step(cfg, d_step, d_step);
                enc_common += 0.5 * (s.d_enc_left_rad + s.d_enc_right_rad);
            }
            const double err = enc_common - true_rad;
            sum_sq += err * err;
        }
        return sum_sq / static_cast<double>(kTrials);
    };

    const double var_2m = runLonVar(200);  // 40 rad = 2.0 m
    const double var_8m = runLonVar(800);  // 160 rad = 8.0 m

    const double expected_var_2m = cfg.slip_noise_lon_std * cfg.slip_noise_lon_std * 40.0;
    const double expected_var_8m = cfg.slip_noise_lon_std * cfg.slip_noise_lon_std * 160.0;

    EXPECT_NEAR(var_2m, expected_var_2m, expected_var_2m * 0.10);
    EXPECT_NEAR(var_8m, expected_var_8m, expected_var_8m * 0.10);
    EXPECT_NEAR(var_8m / var_2m, 4.0, 0.35);

    // Pure spin yaw slip variance check (1 turn = pi * B / r wheel radians differential).
    const double            spin_total_rad = kPi * b_m / r_m;
    const int               spin_steps     = 100;
    const double            d_spin         = spin_total_rad / spin_steps;
    DiffDriveOdomNoiseModel yaw_model(0xCAFEu);
    double                  yaw_sum_sq = 0.0;
    for (int t = 0; t < kTrials; ++t)
    {
        double enc_diff = 0.0;
        for (int i = 0; i < spin_steps; ++i)
        {
            const auto s = yaw_model.step(cfg, -d_spin, +d_spin);
            enc_diff += 0.5 * (s.d_enc_right_rad - s.d_enc_left_rad);
        }
        const double err = enc_diff - spin_total_rad;
        yaw_sum_sq += err * err;
    }
    const double emp_yaw_var = yaw_sum_sq / static_cast<double>(kTrials);
    const double exp_yaw_var = cfg.slip_noise_yaw_std * cfg.slip_noise_yaw_std * spin_total_rad;
    EXPECT_NEAR(emp_yaw_var, exp_yaw_var, exp_yaw_var * 0.10);
}

TEST(DiffDriveOdomNoiseModelTest, CorrelatedSlipBiasDriftsWithPositiveAutocorrelationAndStaysBounded)
{
    DiffDriveOdomNoiseConfig cfg{};
    cfg.slip_bias_lon_rw_std   = 0.002;
    cfg.slip_bias_yaw_rw_std   = 0.003;
    cfg.slip_bias_corr_len_rad = 20.0;

    DiffDriveOdomNoiseModel model(0x13579u);
    const int               kSteps = 10000;
    const double            d_step = 0.5;  // 5000 wheel rad total

    std::vector<double> b_lon;
    b_lon.reserve(kSteps);
    double max_abs_lon = 0.0;
    for (int i = 0; i < kSteps; ++i)
    {
        const auto s = model.step(cfg, d_step, d_step);
        b_lon.push_back(s.slip_bias_lon);
        max_abs_lon = std::max(max_abs_lon, std::abs(s.slip_bias_lon));
    }

    // Empirical lag-1 autocorrelation must match exp(-d_step / L_c) = exp(-0.025) ~= 0.975.
    double num = 0.0;
    double den = 0.0;
    for (int i = 1; i < kSteps; ++i)
    {
        num += b_lon[i] * b_lon[i - 1];
        den += b_lon[i - 1] * b_lon[i - 1];
    }
    const double lag1_corr = num / den;
    EXPECT_GT(lag1_corr, 0.90);
    EXPECT_LT(lag1_corr, 0.999);

    // Stationary std = sigma_b * sqrt(L_c / 2) = 0.002 * sqrt(10) ~= 0.00632; 6-sigma bound < 0.05.
    EXPECT_GT(max_abs_lon, 0.005);
    EXPECT_LT(max_abs_lon, 0.06);

    // When slip_bias_*_rw_std == 0, bias stays identically 0 and RNG stream is deterministic.
    DiffDriveOdomNoiseConfig white_only{};
    white_only.slip_noise_lon_std = 0.005;
    DiffDriveOdomNoiseModel m1(42u);
    DiffDriveOdomNoiseModel m2(42u);
    const auto              r1 = m1.step(white_only, 0.5, 0.5);
    const auto              r2 = m2.step(white_only, 0.5, 0.5);
    EXPECT_DOUBLE_EQ(r1.d_enc_left_rad, r2.d_enc_left_rad);
    EXPECT_DOUBLE_EQ(r1.d_enc_right_rad, r2.d_enc_right_rad);
    EXPECT_DOUBLE_EQ(r1.slip_bias_lon, 0.0);
    EXPECT_DOUBLE_EQ(r1.slip_bias_yaw, 0.0);
}

TEST(DiffDriveOdomNoiseModelTest, StartStopLurchInjectsMeasuredUnevenStopDisplacement)
{
    // Reproduces rig .93 measured 24 mm uneven-stop lurch (REPORT_SPIN_SHAKE_1209.md, r = 0.050 m => 0.48 rad).
    DiffDriveOdomNoiseConfig cfg{};
    cfg.start_stop_lurch_bias_rad = 0.48;

    DiffDriveOdomNoiseModel model(93u);
    DiffDriveOdomPose2D     pose{};
    const double            r_m = 0.050;
    const double            b_m = 0.613;

    // Smooth spin steps: spin_stop_event = false => zero translation.
    for (int i = 0; i < 100; ++i)
    {
        const auto s = model.step(cfg, -0.05, +0.05, 1.0, false);
        integrateDiffDriveOdom2D(pose, s.d_enc_left_rad, s.d_enc_right_rad, r_m, b_m);
    }
    EXPECT_NEAR(pose.x_m, 0.0, 1e-12);
    EXPECT_NEAR(pose.y_m, 0.0, 1e-12);

    // Final abrupt stop: spin_stop_event = true => exact 0.024 m common-mode displacement along current heading.
    const auto stop_step = model.step(cfg, 0.0, 0.0, 1.0, true);
    const double yaw_before = pose.yaw_rad;
    integrateDiffDriveOdom2D(pose, stop_step.d_enc_left_rad, stop_step.d_enc_right_rad, r_m, b_m);
    const double disp_m = std::hypot(pose.x_m, pose.y_m);
    EXPECT_NEAR(disp_m, 0.024, 1e-12);
    EXPECT_NEAR(pose.x_m, 0.024 * std::cos(yaw_before), 1e-12);
    EXPECT_NEAR(pose.y_m, 0.024 * std::sin(yaw_before), 1e-12);
}

TEST(DiffDriveOdomNoiseModelTest, EncoderQuantizationAndInvalidConfigRefusal)
{
    // lifter_amr (878 ticks/rev) and trolley_cart (5470 ticks/rev).
    for (uint32_t ticks : {878u, 5470u, 4096u})
    {
        const double max_err = kPi / static_cast<double>(ticks);
        for (int i = -100; i <= 100; ++i)
        {
            const double raw = 0.073 * static_cast<double>(i);
            const double q   = quantizeEncoderRad(ticks, raw);
            EXPECT_LE(std::abs(q - raw), max_err + 1e-12);
        }
    }
    EXPECT_DOUBLE_EQ(quantizeEncoderRad(0u, 1.234567), 1.234567);

    std::string why;
    EXPECT_TRUE(validateDiffDriveOdomNoiseConfig(DiffDriveOdomNoiseConfig{}, why));

    auto checkBad = [&](auto mutate) {
        DiffDriveOdomNoiseConfig c{};
        mutate(c);
        std::string reason;
        EXPECT_FALSE(validateDiffDriveOdomNoiseConfig(c, reason));
        EXPECT_FALSE(reason.empty());
    };
    checkBad([](auto &c) { c.delta_r_left = 0.5; });
    checkBad([](auto &c) { c.delta_r_right = -0.6; });
    checkBad([](auto &c) { c.effective_wheelbase_scale = 0.4; });
    checkBad([](auto &c) { c.slip_noise_lon_std = -0.001; });
    checkBad([](auto &c) { c.slip_noise_yaw_std = std::numeric_limits<double>::quiet_NaN(); });
    checkBad([](auto &c) { c.slip_bias_lon_rw_std = -0.001; });
    checkBad([](auto &c) { c.slip_bias_corr_len_rad = 0.0; });
    checkBad([](auto &c) { c.start_stop_lurch_bias_rad = std::numeric_limits<double>::infinity(); });
    checkBad([](auto &c) { c.yaw_rate_slip_onset_rad_s = -0.1; });
    checkBad([](auto &c) { c.yaw_rate_slip_quad = -0.2; });
}

TEST(DiffDriveOdomNoiseModelTest, HighYawRateScrubSlipMatchesRealUlamrAndStaysZeroBelowOnset)
{
    DiffDriveOdomNoiseConfig cfg{};
    cfg.effective_wheelbase_scale = 1.0007;
    cfg.yaw_rate_slip_onset_rad_s = 0.35;
    cfg.yaw_rate_slip_quad        = 0.58;
    DiffDriveOdomNoiseModel model(20261218u);

    // Below onset (0.30 rad/s): exact nominal wheelbase scale (1.0007), zero extra slip.
    const auto gentle = model.step(cfg, -0.01, +0.01, 1.0, false, 0.30);
    EXPECT_NEAR(0.5 * (gentle.d_enc_right_rad - gentle.d_enc_left_rad) / 0.01, 1.0007, 1e-12);

    // At 1.00 rad/s loaded spin: matches real ULAMR Rec 3 ratio 1.2482 within 0.3%.
    const auto fast = model.step(cfg, -0.01, +0.01, 1.0, false, 1.00);
    EXPECT_NEAR(0.5 * (fast.d_enc_right_rad - fast.d_enc_left_rad) / 0.01, 1.0007 + 0.58 * 0.65 * 0.65, 1e-12);

    // Extreme yaw rate clamps excess scrub at 0.50.
    const auto extreme = model.step(cfg, -0.01, +0.01, 1.0, false, 5.0);
    EXPECT_NEAR(0.5 * (extreme.d_enc_right_rad - extreme.d_enc_left_rad) / 0.01, 1.5007, 1e-12);
}

}  // namespace
}  // namespace gazebo_sim
