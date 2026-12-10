// Unit tests for ArmTrajectoryController: trapezoidal acceleration limit, exact limit vs limit+1e-6 fault,
// enable/disable/stop/clear-fault/speed-override, and 50 ms ahead / 500 ms stale wire freshness.

#include "gazebo_sim_policy/ArmTrajectoryController.h"

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

namespace
{

using namespace gazebo_sim;

constexpr double kDeg = 3.14159265358979323846 / 180.0;

ArmControllerConfig sixDofConfig()
{
    ArmControllerConfig cfg;
    cfg.init_pos_rad     = {0.0, -90.0 * kDeg, 110.0 * kDeg, -110.0 * kDeg, -90.0 * kDeg, 0.0};
    cfg.min_rad          = std::vector<double>(6, -175.0 * kDeg);
    cfg.max_rad          = std::vector<double>(6, +175.0 * kDeg);
    cfg.max_vel_rad_s    = std::vector<double>(6, 180.0 * kDeg);
    cfg.max_accel_rad_s2 = std::vector<double>(6, 180.0 * kDeg);
    cfg.kp               = 25.0;
    return cfg;
}

TEST(ArmTrajectoryPolicy, ExactLimitAcceptedAndLimitPlus1e6LatchesFault)
{
    ArmTrajectoryController ctrl;
    const auto              cfg = sixDofConfig();
    ctrl.configure(cfg);

    std::string why;
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, cfg.init_pos_rad, why)) << why;
    EXPECT_TRUE(ctrl.enabled());
    EXPECT_FALSE(ctrl.fault());

    auto at_limit = cfg.init_pos_rad;
    at_limit[0]   = 175.0 * kDeg;
    EXPECT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, at_limit, cfg.init_pos_rad, why)) << why;
    EXPECT_FALSE(ctrl.fault());

    auto over_limit = cfg.init_pos_rad;
    over_limit[0]   = 175.0 * kDeg + 1e-6;
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, over_limit, cfg.init_pos_rad, why));
    EXPECT_TRUE(ctrl.fault());

    // Subsequent valid move is refused until CLEAR_FAULT.
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, cfg.init_pos_rad, cfg.init_pos_rad, why));
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdClearFault, 0.0, {}, cfg.init_pos_rad, why)) << why;
    EXPECT_FALSE(ctrl.fault());
    EXPECT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, cfg.init_pos_rad, cfg.init_pos_rad, why)) << why;
}

TEST(ArmTrajectoryPolicy, TrapezoidalProfileBoundsAccelerationAndReachesGoal)
{
    ArmTrajectoryController ctrl;
    const auto              cfg = sixDofConfig();
    ctrl.configure(cfg);

    std::vector<double> q = cfg.init_pos_rad;
    std::vector<double> v(6, 0.0);
    std::string         why;
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;

    auto goal = cfg.init_pos_rad;
    goal[0]   = 1.0;  // +1 rad on J1
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, goal, q, why)) << why;

    const double        dt       = 0.001;
    std::vector<double> prev_vel = ctrl.qDotRef();
    std::vector<double> v_cmd;
    double              max_accel_seen = 0.0;

    for (int step = 0; step < 3000; ++step)
    {
        if (step == 600)
        {
            ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdSpeedOverride, 0.5, {}, q, why)) << why;
        }
        ctrl.step(dt, q, v, v_cmd);
        const auto &ref_vel = ctrl.qDotRef();
        for (std::size_t i = 0; i < 6; ++i)
        {
            const double acc = std::abs(ref_vel[i] - prev_vel[i]) / dt;
            max_accel_seen   = std::max(max_accel_seen, acc);
            // Ideal velocity plant integration.
            q[i] += v_cmd[i] * dt;
            v[i] = v_cmd[i];
        }
        prev_vel = ref_vel;
    }

    EXPECT_LE(max_accel_seen, cfg.max_accel_rad_s2[0] + 1e-3);
    EXPECT_NEAR(q[0], goal[0], 1e-4);
    EXPECT_FALSE(ctrl.moving());
}

// M2 pin: re-targeting mid-move (same-direction jog extension + direction reversal) never steps q_dot_ref to 0.
TEST(ArmTrajectoryPolicy, RetargetMidMoveBoundsAccelerationAndReachesNewGoal)
{
    ArmTrajectoryController ctrl;
    const auto              cfg = sixDofConfig();
    ctrl.configure(cfg);

    std::vector<double> q = cfg.init_pos_rad;
    std::vector<double> v(6, 0.0);
    std::string         why;
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;

    auto g1 = cfg.init_pos_rad;
    g1[0]   = 1.0;
    auto g2 = cfg.init_pos_rad;
    g2[0]   = 1.8;  // same-direction jog extension while at cruise speed
    auto g3 = cfg.init_pos_rad;
    g3[0]   = -0.4; // direction reversal while moving

    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, g1, q, why)) << why;

    const double        dt       = 0.001;
    std::vector<double> prev_vel = ctrl.qDotRef();
    std::vector<double> v_cmd;
    double              max_accel_seen = 0.0;

    for (int step = 0; step < 6000; ++step)
    {
        if (step == 500)
        {
            ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, g2, q, why)) << why;
        }
        if (step == 1000)
        {
            ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, g3, q, why)) << why;
        }
        ctrl.step(dt, q, v, v_cmd);
        const auto &ref_vel = ctrl.qDotRef();
        for (std::size_t i = 0; i < 6; ++i)
        {
            const double acc = std::abs(ref_vel[i] - prev_vel[i]) / dt;
            max_accel_seen   = std::max(max_accel_seen, acc);
            q[i] += v_cmd[i] * dt;
            v[i] = v_cmd[i];
        }
        prev_vel = ref_vel;
    }

    EXPECT_LE(max_accel_seen, cfg.max_accel_rad_s2[0] + 1e-3);
    EXPECT_NEAR(q[0], g3[0], 1e-4);
    EXPECT_FALSE(ctrl.moving());
}

TEST(ArmTrajectoryPolicy, FreshnessRejectsStaleAndAheadCommands)
{
    const int64_t now = 10000000000LL;
    std::string   why;
    EXPECT_TRUE(checkArmCmdFreshness(now - 10000000LL, now, why)) << why;
    EXPECT_TRUE(checkArmCmdFreshness(now + 40000000LL, now, why)) << why;
    EXPECT_FALSE(checkArmCmdFreshness(now + 60000000LL, now, why));
    EXPECT_FALSE(checkArmCmdFreshness(now - 600000000LL, now, why));
    EXPECT_FALSE(checkArmCmdFreshness(0LL, now, why));
}

}  // namespace
