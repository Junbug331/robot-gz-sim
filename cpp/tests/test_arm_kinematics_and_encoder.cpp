#include "gazebo_sim_policy/ArmKinematicsAndEncoderModel.h"
#include "gazebo_sim_policy/ArmTrajectoryController.h"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double kPi  = 3.14159265358979323846;

TEST(ArmKinematicsAndEncoderTest, SixDofForwardKinematicsMatchesArmAmrUrdfCheckpoints)
{
    struct Checkpoint
    {
        const char           *name;
        std::array<double, 6> q_deg;
        std::array<double, 3> want_m;
    };
    const Checkpoint cases[] = {
        {"zero", {0, 0, 0, 0, 0, 0}, {-0.820000, -0.202000, 0.050000}},
        {"ready", {0, -90, 90, -90, -90, 0}, {-0.497000, -0.102000, 0.477000}},
        {"home", {0, -90, 110, -110, -90, 0}, {-0.473179, -0.102000, 0.341902}},
        // Live 6-DOF controller telemetry sample (V3.8.36): verified to < 0.05 mm.
        {"live_v3_8_36",
         {89.95018005371094, -60.747867584228516, -108.55232238769531, 5.470973968505859, 93.43230438232422,
          -88.23696899414062},
         {0.0962286148071289, 0.2478350372314453, 0.72190478515625}},
    };
    for (const auto &tc : cases)
    {
        std::array<double, 6> q_rad{};
        for (std::size_t i = 0; i < 6u; ++i) q_rad[i] = tc.q_deg[i] * kDeg;
        const auto got = computeArmFkInArmBase(q_rad).translation();
        const double err = std::sqrt((got[0] - tc.want_m[0]) * (got[0] - tc.want_m[0]) +
                                     (got[1] - tc.want_m[1]) * (got[1] - tc.want_m[1]) +
                                     (got[2] - tc.want_m[2]) * (got[2] - tc.want_m[2]));
        const double tol = (std::string(tc.name) == "live_v3_8_36") ? 5e-5 : 1e-5;
        EXPECT_LT(err, tol) << "checkpoint " << tc.name;
    }

    // Home pose in arm_amr base_link: arm_base_joint is (-0.260, 0, 0.5245) with yaw = pi.
    const std::array<double, 6> q_home = {0, -90 * kDeg, 110 * kDeg, -110 * kDeg, -90 * kDeg, 0};
    const auto                  p_base = computeArmFkInRobotBase(q_home).translation();
    EXPECT_NEAR(p_base[0], -0.260 + 0.473179, 1e-4);
    EXPECT_NEAR(p_base[1], +0.102000, 1e-4);
    EXPECT_NEAR(p_base[2], 0.5245 + 0.341902, 1e-4);
}

TEST(ArmKinematicsAndEncoderTest, WorkspaceClearanceAllowsHomeAndRejectsLowChassisIntrusion)
{
    const std::array<double, 6> q_home = {0, -90 * kDeg, 110 * kDeg, -110 * kDeg, -90 * kDeg, 0};
    std::string                 why;
    EXPECT_TRUE(checkArmWorkspaceClearance(q_home, 0.275, 0.95, why)) << why;

    // Pointing arm downward into arm_amr chassis deck (z < 0.275 m).
    const std::array<double, 6> q_down = {0, +90 * kDeg, 0, 0, 0, 0};
    EXPECT_FALSE(checkArmWorkspaceClearance(q_down, 0.275, 0.95, why));
    EXPECT_FALSE(why.empty());
}

TEST(ArmKinematicsAndEncoderTest, GearBacklashHysteresisHoldsDeadzoneOnReversal)
{
    ArmJointSensorConfig cfg{};
    cfg.backlash_half_rad = 0.002;  // 2 mrad half-deadzone (~0.115 deg)

    ArmJointSensorModel model;
    std::string         why;
    ASSERT_TRUE(model.configure(1u, cfg, why, 9u)) << why;

    std::vector<double> q_out, v_out;
    // Start at 0 -> initializes y = 0.
    model.measure({0.0}, {0.0}, q_out, v_out);
    EXPECT_DOUBLE_EQ(q_out[0], 0.0);

    // Move positive to +0.010 -> output trails by backlash_half_rad: y = +0.008.
    model.measure({0.010}, {0.1}, q_out, v_out);
    EXPECT_NEAR(q_out[0], 0.008, 1e-12);

    // Reverse by 0.003 (< 2 * b = 0.004): input is 0.007, inside [0.006, 0.010] -> output holds at 0.008!
    model.measure({0.007}, {-0.1}, q_out, v_out);
    EXPECT_NEAR(q_out[0], 0.008, 1e-12);

    // Continue reversing past deadzone to 0.000 -> output now leads input by +b: y = +0.002.
    model.measure({0.000}, {-0.1}, q_out, v_out);
    EXPECT_NEAR(q_out[0], 0.002, 1e-12);
}

TEST(ArmKinematicsAndEncoderTest, EncoderNoiseAndQuantizationMatchConfiguredSpec)
{
    ArmJointSensorConfig cfg{};
    cfg.pos_noise_std_rad     = 0.0005;
    cfg.vel_noise_std_rad_s   = 0.002;
    cfg.encoder_ticks_per_rev = 0u;

    ArmJointSensorModel model;
    std::string         why;
    ASSERT_TRUE(model.configure(1u, cfg, why, 77u)) << why;

    const int           kN = 20000;
    double              pos_sq = 0.0, vel_sq = 0.0;
    std::vector<double> q_out, v_out;
    for (int i = 0; i < kN; ++i)
    {
        model.measure({1.0}, {0.5}, q_out, v_out);
        pos_sq += (q_out[0] - 1.0) * (q_out[0] - 1.0);
        vel_sq += (v_out[0] - 0.5) * (v_out[0] - 0.5);
    }
    EXPECT_NEAR(std::sqrt(pos_sq / kN), cfg.pos_noise_std_rad, cfg.pos_noise_std_rad * 0.05);
    EXPECT_NEAR(std::sqrt(vel_sq / kN), cfg.vel_noise_std_rad_s, cfg.vel_noise_std_rad_s * 0.05);

    // 17-bit absolute joint encoder quantization (131072 ticks/rev -> max error <= pi / 131072).
    ArmJointSensorConfig qcfg{};
    qcfg.encoder_ticks_per_rev = 131072u;
    ASSERT_TRUE(model.configure(1u, qcfg, why, 1u));
    const double max_err = kPi / 131072.0;
    for (int i = -50; i <= 50; ++i)
    {
        const double raw = 0.031 * static_cast<double>(i);
        model.measure({raw}, {0.0}, q_out, v_out);
        EXPECT_LE(std::abs(q_out[0] - raw), max_err + 1e-12);
    }
}

TEST(ArmKinematicsAndEncoderTest, RejectsInvalidSensorConfigs)
{
    auto checkBad = [](auto mutate) {
        ArmJointSensorConfig c{};
        mutate(c);
        std::string         why;
        ArmJointSensorModel m;
        EXPECT_FALSE(m.configure(6u, c, why));
        EXPECT_FALSE(why.empty());
    };
    checkBad([](auto &c) { c.pos_noise_std_rad = -1e-4; });
    checkBad([](auto &c) { c.vel_noise_std_rad_s = -1e-3; });
    checkBad([](auto &c) { c.backlash_half_rad = -1e-4; });
    checkBad([](auto &c) { c.pos_noise_std_rad = std::numeric_limits<double>::quiet_NaN(); });
}

TEST(ArmKinematicsAndEncoderTest, TrajectoryControllerAndSensorModelEndToEndMove)
{
    ArmControllerConfig cfg{};
    cfg.init_pos_rad     = {0.0, -90.0 * kDeg, 110.0 * kDeg, -110.0 * kDeg, -90.0 * kDeg, 0.0};
    cfg.min_rad          = std::vector<double>(6, -175.0 * kDeg);
    cfg.max_rad          = std::vector<double>(6, +175.0 * kDeg);
    cfg.max_vel_rad_s    = std::vector<double>(6, 180.0 * kDeg);
    cfg.max_accel_rad_s2 = std::vector<double>(6, 180.0 * kDeg);
    cfg.kp               = 25.0;

    ArmTrajectoryController ctrl;
    ctrl.configure(cfg);
    ArmJointSensorConfig scfg{};
    scfg.encoder_ticks_per_rev = 131072u;
    scfg.backlash_half_rad     = 0.0005;
    ArmJointSensorModel sensor;
    std::string         why;
    ASSERT_TRUE(sensor.configure(6u, scfg, why, 5u)) << why;

    std::vector<double> q = cfg.init_pos_rad;
    std::vector<double> v(6, 0.0);
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;
    auto goal = q;
    goal[0]   = 0.4;
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.5, goal, q, why)) << why;

    std::vector<double> v_cmd, q_meas, v_meas;
    sensor.measure(q, v, q_meas, v_meas);  // Initial 50 Hz sample at t=0 seeds gear backlash state.
    for (int s = 0; s < 2000; ++s)
    {
        ctrl.step(0.001, q, v, v_cmd);
        for (std::size_t i = 0; i < 6u; ++i)
        {
            q[i] += v_cmd[i] * 0.001;
            v[i] = v_cmd[i];
        }
    }
    sensor.measure(q, v, q_meas, v_meas);
    EXPECT_NEAR(q[0], goal[0], 1e-4);
    EXPECT_NEAR(q_meas[0], goal[0] - scfg.backlash_half_rad, 2e-4);
    EXPECT_FALSE(ctrl.moving());
}

}  // namespace
}  // namespace gazebo_sim
