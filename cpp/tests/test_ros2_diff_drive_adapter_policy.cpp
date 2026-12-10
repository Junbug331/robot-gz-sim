#include "gazebo_sim_policy/Ros2DiffDriveAdapterPolicy.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

TEST(Ros2DiffDriveAdapterPolicyTest, TwistToWheelSpeedsExactInverseKinematics)
{
    Ros2DiffDriveKinematics kin{};
    kin.wheel_radius_m        = 0.050;
    kin.wheel_separation_m    = 0.613;
    kin.max_wheel_speed_rad_s = 40.0;

    Ros2WheelSpeedCmd cmd{};
    std::string       why;

    // Pure forward 0.8 m/s -> both wheels 16.0 rad/s.
    ASSERT_TRUE(twistToWheelSpeeds(kin, 0.8, 0.0, cmd, why)) << why;
    EXPECT_FALSE(cmd.saturated);
    EXPECT_NEAR(cmd.left_vel_rad_s, 16.0, 1e-12);
    EXPECT_NEAR(cmd.right_vel_rad_s, 16.0, 1e-12);

    // Pure CCW spin 1.0 rad/s -> v_l = -0.3065 m/s, v_r = +0.3065 m/s.
    ASSERT_TRUE(twistToWheelSpeeds(kin, 0.0, 1.0, cmd, why)) << why;
    EXPECT_FALSE(cmd.saturated);
    EXPECT_NEAR(cmd.left_vel_rad_s, -0.3065 / 0.050, 1e-12);
    EXPECT_NEAR(cmd.right_vel_rad_s, +0.3065 / 0.050, 1e-12);
}

TEST(Ros2DiffDriveAdapterPolicyTest, SaturationPreservesCommandedCurvature)
{
    Ros2DiffDriveKinematics kin{};
    kin.wheel_radius_m        = 0.080;
    kin.wheel_separation_m    = 0.500;
    kin.max_wheel_speed_rad_s = 20.0;

    // Request vx=2.0 m/s, wz=2.0 rad/s -> unclipped wL=18.75, wR=31.25 (> 20).
    Ros2WheelSpeedCmd cmd{};
    std::string       why;
    ASSERT_TRUE(twistToWheelSpeeds(kin, 2.0, 2.0, cmd, why)) << why;
    EXPECT_TRUE(cmd.saturated);
    EXPECT_NEAR(cmd.right_vel_rad_s, 20.0, 1e-12);

    const double vx_eff = 0.5 * kin.wheel_radius_m * (cmd.left_vel_rad_s + cmd.right_vel_rad_s);
    const double wz_eff = kin.wheel_radius_m * (cmd.right_vel_rad_s - cmd.left_vel_rad_s) / kin.wheel_separation_m;
    // Curvature kappa = wz / vx = 2.0 / 2.0 = 1.0 rad/m must be preserved exactly.
    EXPECT_NEAR(wz_eff / vx_eff, 1.0, 1e-12);
}

TEST(Ros2DiffDriveAdapterPolicyTest, IntegratorReproducesCircularArcAndUnitQuaternion)
{
    Ros2DiffDriveKinematics kin{};
    kin.wheel_radius_m        = 0.080;
    kin.wheel_separation_m    = 0.500;
    kin.max_wheel_speed_rad_s = 25.0;

    Ros2WheelOdomIntegrator integ;
    std::string             why;
    ASSERT_TRUE(integ.configure(kin, why)) << why;

    // Drive quarter-circle of radius R = 2.0 m CCW (vx = 0.5 m/s, wz = 0.25 rad/s, T = 2*pi s).
    const double vx   = 0.5;
    const double wz   = 0.25;
    const double w_l  = (vx - 0.5 * kin.wheel_separation_m * wz) / kin.wheel_radius_m;
    const double w_r  = (vx + 0.5 * kin.wheel_separation_m * wz) / kin.wheel_radius_m;
    const int    kN   = 1000;
    const double dt_s = (0.5 * kPi / wz) / kN;

    double           enc_l = 0.0, enc_r = 0.0;
    Ros2OdomEstimate est = integ.update(0, enc_l, enc_r, w_l, w_r);
    for (int i = 1; i <= kN; ++i)
    {
        enc_l += w_l * dt_s;
        enc_r += w_r * dt_s;
        const int64_t sim_ns = static_cast<int64_t>(std::llround(i * dt_s * 1e9));
        est                  = integ.update(sim_ns, enc_l, enc_r, w_l, w_r);
    }

    EXPECT_NEAR(est.x_m, 2.0, 1e-4);
    EXPECT_NEAR(est.y_m, 2.0, 1e-4);
    EXPECT_NEAR(est.yaw_rad, 0.5 * kPi, 1e-6);
    EXPECT_NEAR(est.qz * est.qz + est.qw * est.qw, 1.0, 1e-12);
    EXPECT_NEAR(est.vx_mps, vx, 1e-12);
    EXPECT_NEAR(est.wz_rps, wz, 1e-12);
    EXPECT_GT(est.pose_cov[0], 0.0);
    EXPECT_GT(est.pose_cov[35], 0.0);
}

TEST(Ros2DiffDriveAdapterPolicyTest, SimTimeRewindResetsPoseAndEncoderBaseline)
{
    Ros2DiffDriveKinematics kin{};
    Ros2WheelOdomIntegrator integ;
    std::string             why;
    ASSERT_TRUE(integ.configure(kin, why)) << why;

    integ.update(1000000000LL, 0.0, 0.0, 0.0, 0.0);
    const auto moved = integ.update(2000000000LL, 10.0, 10.0, 10.0, 10.0);
    EXPECT_NEAR(moved.x_m, 0.80, 1e-12);

    // Rewind sim_ns < prev_sim_ns_ resets pose back to origin.
    const auto reset_est = integ.update(500000000LL, 5.0, 5.0, 0.0, 0.0);
    EXPECT_NEAR(reset_est.x_m, 0.0, 1e-12);
    EXPECT_NEAR(reset_est.y_m, 0.0, 1e-12);
    EXPECT_NEAR(reset_est.yaw_rad, 0.0, 1e-12);
}

TEST(Ros2DiffDriveAdapterPolicyTest, RejectsInvalidKinematicsAndNonFiniteTwist)
{
    Ros2DiffDriveKinematics bad{};
    Ros2WheelSpeedCmd       cmd{};
    std::string             why;

    bad.wheel_radius_m = 0.0;
    EXPECT_FALSE(twistToWheelSpeeds(bad, 0.5, 0.0, cmd, why));
    EXPECT_FALSE(why.empty());

    Ros2DiffDriveKinematics good{};
    EXPECT_FALSE(twistToWheelSpeeds(good, std::numeric_limits<double>::quiet_NaN(), 0.0, cmd, why));
    EXPECT_FALSE(twistToWheelSpeeds(good, 0.0, std::numeric_limits<double>::infinity(), cmd, why));
}

TEST(Ros2DiffDriveAdapterPolicyTest, SaturatedCommandsNeverExceedCeilingByUlpAndPassWheelCommandPolicy)
{
    // Exact IEEE-754 +1 ULP cases where peak * (max_w / peak) > max_w without post-scale clamping:
    //   generic_diff_drive (r=0.08, max_w=25.0) at peak=32.15003 -> 25.000000000000004
    //   arm_amr            (r=0.10, max_w=24.0855) at peak=32.53703 -> 24.085500000000003
    struct Case
    {
        Ros2DiffDriveKinematics kin;
        double                  vx;
        double                  wz;
    };
    const Case cases[] = {
        {{0.08, 0.50, 25.0}, 32.15003 * 0.08, 0.0},
        {{0.08, 0.50, 25.0}, -32.15003 * 0.08, 0.0},
        {{0.10, 0.50, 24.0855}, 32.53703 * 0.10, 0.0},
        {{0.10, 0.50, 24.0855}, -32.53703 * 0.10, 0.0},
        {{0.05, 0.613, 40.0}, 2.5, 1.37},
        {{0.0625, 0.532, 37.638}, 3.1, -2.19},
        {{0.075, 0.48, 16.660}, 1.9, 1.73},
    };

    for (const auto &tc : cases)
    {
        Ros2WheelSpeedCmd cmd{};
        std::string       why;
        ASSERT_TRUE(twistToWheelSpeeds(tc.kin, tc.vx, tc.wz, cmd, why)) << why;
        EXPECT_TRUE(cmd.saturated);
        EXPECT_LE(std::abs(cmd.left_vel_rad_s), tc.kin.max_wheel_speed_rad_s);
        EXPECT_LE(std::abs(cmd.right_vel_rad_s), tc.kin.max_wheel_speed_rad_s);
        std::string policy_why;
        EXPECT_TRUE(validateWheelCmdValues(1u, cmd.left_vel_rad_s, cmd.right_vel_rad_s, 0.0, 0.0,
                                           tc.kin.max_wheel_speed_rad_s, policy_why))
            << policy_why;
    }

    // Dense sweep across saturated commands on generic_diff_drive and arm_amr ceilings.
    const Ros2DiffDriveKinematics robots[] = {
        {0.08, 0.50, 25.0},
        {0.10, 0.50, 24.0855},
    };
    for (const auto &kin : robots)
    {
        for (int i = 0; i < 200; ++i)
        {
            const double vx = (kin.max_wheel_speed_rad_s + 0.13 * i + 0.00003) * kin.wheel_radius_m;
            const double wz = (i % 7 - 3) * 0.37;
            Ros2WheelSpeedCmd cmd{};
            std::string       why;
            ASSERT_TRUE(twistToWheelSpeeds(kin, vx, wz, cmd, why)) << why;
            std::string policy_why;
            ASSERT_TRUE(validateWheelCmdValues(1u, cmd.left_vel_rad_s, cmd.right_vel_rad_s, 0.0, 0.0,
                                               kin.max_wheel_speed_rad_s, policy_why))
                << policy_why;
        }
    }
}

}  // namespace
}  // namespace gazebo_sim
