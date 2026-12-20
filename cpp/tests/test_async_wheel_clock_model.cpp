#include "gazebo_sim_policy/AsyncWheelClockModel.h"

#include <cmath>
#include <gtest/gtest.h>

using gazebo_sim::AsyncWheelClockConfig;
using gazebo_sim::AsyncWheelClockModel;

TEST(AsyncWheelClockModelTest, DisabledModeIsBitExactPassthrough)
{
    AsyncWheelClockModel  model;
    AsyncWheelClockConfig cfg{};
    cfg.dual_clock_hz = 0.0;
    model.reset(cfg, 42u);
    EXPECT_FALSE(model.enabled());

    double pos_l = 1.234567;
    double pos_r = 1.234567;
    double vel_l = 7.5;
    double vel_r = 7.5;
    model.step(10000000LL, 0.001, pos_l, pos_r, 0.0075, 0.0075, false);
    model.applyToPublish(pos_l, pos_r, vel_l, vel_r);
    EXPECT_DOUBLE_EQ(pos_l, 1.234567);
    EXPECT_DOUBLE_EQ(pos_r, 1.234567);
    EXPECT_DOUBLE_EQ(vel_l, 7.5);
    EXPECT_DOUBLE_EQ(vel_r, 7.5);
}

TEST(AsyncWheelClockModelTest, LifterDual50HzVescProducesExpectedSlamFrameYawZigzagAndConservesDistance)
{
    // Lifter .93 geometry: wheel_radius=0.050 m, wheel_base=0.605 m, v=0.375 m/s -> w_wheel=7.5 rad/s.
    // Two independent 50 Hz VESC clocks (T=20 ms) sampled at 15 Hz SLAM frames (66.67 ms) produce
    // +-v*0.020/0.605 = +-0.0124 rad (~0.71 deg) alternating yaw steps with zero cumulative drift.
    constexpr double kWheelRadiusM = 0.050;
    constexpr double kWheelBaseM   = 0.605;
    constexpr double kSpeedMps     = 0.375;
    constexpr double kWheelRadS    = kSpeedMps / kWheelRadiusM;  // 7.5 rad/s
    constexpr double kDtS          = 0.001;
    constexpr double kRadToDeg     = 180.0 / 3.14159265358979323846;

    AsyncWheelClockModel  model;
    AsyncWheelClockConfig cfg{};
    cfg.dual_clock_hz   = 50.0;
    cfg.right_phase_s   = 0.010;  // 10 ms half-period offset
    cfg.clock_drift_ppm = 100.0;
    model.reset(cfg, 42u);
    ASSERT_TRUE(model.enabled());

    double true_pos_l    = 0.0;
    double true_pos_r    = 0.0;
    double prev_slam_l   = 0.0;
    double prev_slam_r   = 0.0;
    bool   have_slam     = false;
    double max_abs_dyaw  = 0.0;
    double sum_dyaw      = 0.0;
    int    nonzero_steps = 0;
    int    slam_frames   = 0;

    for (int ms = 1; ms <= 20000; ++ms)
    {
        const int64_t sim_ns = static_cast<int64_t>(ms) * 1000000LL;
        const double  d_rad  = kWheelRadS * kDtS;
        true_pos_l += d_rad;
        true_pos_r += d_rad;
        model.step(sim_ns, kDtS, true_pos_l, true_pos_r, d_rad, d_rad, false);

        // Sample at ~15 Hz SLAM cadence (every 67 ms)
        if (ms % 67 == 0)
        {
            double pl = true_pos_l;
            double pr = true_pos_r;
            double vl = kWheelRadS;
            double vr = kWheelRadS;
            model.applyToPublish(pl, pr, vl, vr);
            if (have_slam)
            {
                const double d_s_l = (pl - prev_slam_l) * kWheelRadiusM;
                const double d_s_r = (pr - prev_slam_r) * kWheelRadiusM;
                const double dyaw_deg = ((d_s_r - d_s_l) / kWheelBaseM) * kRadToDeg;
                max_abs_dyaw = std::max(max_abs_dyaw, std::abs(dyaw_deg));
                sum_dyaw += dyaw_deg;
                if (std::abs(dyaw_deg) > 0.3) ++nonzero_steps;
                ++slam_frames;
            }
            prev_slam_l = pl;
            prev_slam_r = pr;
            have_slam   = true;
        }
    }

    // Per-frame peak zigzag ~0.71 deg (matches real ~0.6 deg at 0.375 m/s)
    EXPECT_GT(nonzero_steps, slam_frames / 3);
    EXPECT_NEAR(max_abs_dyaw, (kSpeedMps * 0.020 / kWheelBaseM) * kRadToDeg, 0.15);
    // Cumulative yaw error stays bounded by <= 1 VESC period (~0.75 deg) over 20 s
    EXPECT_LT(std::abs(sum_dyaw), 0.90);

    // Final latched positions stay within 1 VESC period (20 ms * 7.5 rad/s = 0.15 rad) of true distance
    double final_l = true_pos_l;
    double final_r = true_pos_r;
    double final_vl = 0.0;
    double final_vr = 0.0;
    model.applyToPublish(final_l, final_r, final_vl, final_vr);
    EXPECT_NEAR(final_l, true_pos_l, kWheelRadS * 0.022);
    EXPECT_NEAR(final_r, true_pos_r, kWheelRadS * 0.022);
    EXPECT_NEAR(final_vl, kWheelRadS, 0.2);
    EXPECT_NEAR(final_vr, kWheelRadS, 0.2);
}

TEST(AsyncWheelClockModelTest, StandstillProducesZeroSkewAndDropoutZeroesVelocity)
{
    AsyncWheelClockModel  model;
    AsyncWheelClockConfig cfg{};
    cfg.dual_clock_hz = 50.0;
    model.reset(cfg, 7u);

    for (int ms = 1; ms <= 500; ++ms)
    {
        model.step(static_cast<int64_t>(ms) * 1000000LL, 0.001, 2.0, 2.0, 0.0, 0.0, false);
    }
    double pl = 0.0, pr = 0.0, vl = 9.0, vr = 9.0;
    model.applyToPublish(pl, pr, vl, vr);
    EXPECT_DOUBLE_EQ(pl, 2.0);
    EXPECT_DOUBLE_EQ(pr, 2.0);
    EXPECT_DOUBLE_EQ(vl, 0.0);
    EXPECT_DOUBLE_EQ(vr, 0.0);

    // Move then trigger encoder dropout -> latched velocity drops to 0.0 on next latch
    double pos = 2.0;
    for (int ms = 501; ms <= 600; ++ms)
    {
        pos += 0.01;
        model.step(static_cast<int64_t>(ms) * 1000000LL, 0.001, pos, pos, 0.01, 0.01, false);
    }
    for (int ms = 601; ms <= 700; ++ms)
    {
        model.step(static_cast<int64_t>(ms) * 1000000LL, 0.001, pos, pos, 0.0, 0.0, true);
    }
    model.applyToPublish(pl, pr, vl, vr);
    EXPECT_DOUBLE_EQ(vl, 0.0);
    EXPECT_DOUBLE_EQ(vr, 0.0);

    // Seed-derived phase is strictly inside [0.2*T, 0.8*T]
    EXPECT_GE(model.rightPhaseNs(), 3900000LL);
    EXPECT_LE(model.rightPhaseNs(), 16100000LL);
}
