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

TEST(ArmTrajectoryPolicy, OperatingModeSwitchesWhenIdleAndRefusesWhileMoving)
{
    ArmTrajectoryController ctrl;
    const auto              cfg = sixDofConfig();
    ctrl.configure(cfg);

    std::vector<double> q = cfg.init_pos_rad;
    std::vector<double> v(6, 0.0);
    std::vector<double> v_cmd;
    std::string         why;

    EXPECT_FALSE(ctrl.manualMode());
    EXPECT_EQ(ctrl.statusBits() & kPluginArmStatusManualMode, 0u);

    // Switch to manual while disabled & idle.
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdSetMode, 1.0, {}, q, why)) << why;
    EXPECT_TRUE(ctrl.manualMode());
    EXPECT_NE(ctrl.statusBits() & kPluginArmStatusManualMode, 0u);

    // Invalid scalar rejected.
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdSetMode, 0.5, {}, q, why));

    // Switch back to automatic, enable, start moving, and verify mode switch is refused in motion.
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdSetMode, 0.0, {}, q, why)) << why;
    EXPECT_FALSE(ctrl.manualMode());
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;
    auto goal = q;
    goal[0]   = 1.0;
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, goal, q, why)) << why;
    ctrl.step(0.001, q, v, v_cmd);
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdSetMode, 1.0, {}, q, why));
    EXPECT_FALSE(ctrl.manualMode());
}

TEST(ArmTrajectoryPolicy, EmergencyStopDisablesBrakesAndBlocksEnableUntilReleased)
{
    ArmTrajectoryController ctrl;
    const auto              cfg = sixDofConfig();
    ctrl.configure(cfg);

    std::vector<double> q = cfg.init_pos_rad;
    std::vector<double> v(6, 0.0);
    std::vector<double> v_cmd;
    std::string         why;

    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;
    auto goal = q;
    goal[0]   = 1.2;
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.5, goal, q, why)) << why;
    for (int i = 0; i < 200; ++i)
    {
        ctrl.step(0.001, q, v, v_cmd);
        for (std::size_t j = 0; j < 6; ++j) { q[j] += v_cmd[j] * 0.001; v[j] = v_cmd[j]; }
    }
    EXPECT_TRUE(ctrl.moving());

    // Engage E-stop mid-motion: drops enabled, sets E_STOP bit, brakes to rest, blocks Enable/Move/ClearFault.
    ctrl.setEmergencyStop(true, q);
    EXPECT_TRUE(ctrl.eStop());
    EXPECT_FALSE(ctrl.enabled());
    EXPECT_NE(ctrl.statusBits() & kPluginArmStatusEStop, 0u);
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why));
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.2, goal, q, why));
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdClearFault, 0.0, {}, q, why));

    for (int i = 0; i < 600; ++i)
    {
        ctrl.step(0.001, q, v, v_cmd);
        for (std::size_t j = 0; j < 6; ++j) { q[j] += v_cmd[j] * 0.001; v[j] = v_cmd[j]; }
    }
    EXPECT_FALSE(ctrl.moving());
    EXPECT_NEAR(v_cmd[0], 0.0, 1e-6);

    // Release E-stop: arm remains disabled until explicit Enable.
    ctrl.setEmergencyStop(false, q);
    EXPECT_FALSE(ctrl.eStop());
    EXPECT_FALSE(ctrl.enabled());
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.2, goal, q, why));
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;
    EXPECT_TRUE(ctrl.enabled());
}

TEST(ArmTrajectoryPolicy, SustainedFollowingErrorTriggersProtectiveStopAndHaltsPush)
{
    ArmTrajectoryController ctrl;
    auto                    cfg    = sixDofConfig();
    cfg.max_following_error_rad    = 0.15;
    cfg.following_error_debounce_s = 0.05;
    ctrl.configure(cfg);

    std::vector<double> q = cfg.init_pos_rad;
    std::vector<double> v(6, 0.0);
    std::vector<double> v_cmd;
    std::string         why;

    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;
    auto goal = q;
    goal[0]   = 1.0;
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.5, goal, q, why)) << why;

    // Simulate rigid obstacle blocking J1 (q stays frozen while reference advances).
    bool tripped = false;
    for (int step = 0; step < 1000; ++step)
    {
        ctrl.step(0.001, q, v, v_cmd);
        if (ctrl.protectiveStop())
        {
            tripped = true;
            break;
        }
    }
    ASSERT_TRUE(tripped);
    EXPECT_NE(ctrl.statusBits() & kPluginArmStatusProtectiveStop, 0u);
    EXPECT_FALSE(ctrl.moving());
    // Stopped pushing into obstacle immediately: reference snapped to q_meas and v_cmd == 0.
    EXPECT_NEAR(ctrl.qRef()[0], q[0], 1e-9);
    EXPECT_NEAR(v_cmd[0], 0.0, 1e-9);

    // New moves are refused until ClearFault; ClearFault clears protective stop without re-pushing old goal.
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.2, goal, q, why));
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdClearFault, 0.0, {}, q, why)) << why;
    EXPECT_FALSE(ctrl.protectiveStop());
    ctrl.step(0.001, q, v, v_cmd);
    EXPECT_NEAR(v_cmd[0], 0.0, 1e-9);
    EXPECT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.2, q, q, why)) << why;
}

TEST(ArmTrajectoryPolicy, PostStopHasZeroCreepAndDisabledVelocityNoiseNeverSetsMoving)
{
    ArmTrajectoryController ctrl;
    auto                    cfg = sixDofConfig();
    cfg.settling_pos_eps_rad    = 0.005;
    ctrl.configure(cfg);

    std::vector<double> q = cfg.init_pos_rad;
    std::vector<double> v(6, 0.0);
    std::vector<double> v_cmd;
    std::string         why;

    // Disabled & idle: noisy velocity readings must NOT set MOVING.
    std::vector<double> noisy_v(6, 0.05);
    ctrl.step(0.001, q, noisy_v, v_cmd);
    EXPECT_FALSE(ctrl.moving());

    // Enabled: while q_meas lags q_ref by > settling_pos_eps_rad (0.02 rad), MOVING stays true.
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;
    auto lagged_q = q;
    lagged_q[0] -= 0.02;
    ctrl.step(0.001, lagged_q, v, v_cmd);
    EXPECT_TRUE(ctrl.moving());
    EXPECT_GT(v_cmd[0], 0.0);

    // Calling Stop while q_dot_ref == 0 snaps q_ref to lagged_q so v_cmd immediately drops to 0 (no post-stop creep).
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdStop, 0.0, {}, lagged_q, why)) << why;
    ctrl.step(0.001, lagged_q, v, v_cmd);
    EXPECT_NEAR(ctrl.qRef()[0], lagged_q[0], 1e-9);
    EXPECT_NEAR(v_cmd[0], 0.0, 1e-9);
    EXPECT_FALSE(ctrl.moving());
}

TEST(ArmTrajectoryPolicy, OvertravelAllowsEnableHoldAndInwardRecoveryWhileFaultingOutward)
{
    ArmControllerConfig cfg;
    cfg.init_pos_rad     = {0.0, -35.0 * kDeg, 35.0 * kDeg, 0.0, 0.0};
    cfg.min_rad          = {-110.0 * kDeg, -100.0 * kDeg, -96.8 * kDeg, -95.0 * kDeg, -157.2 * kDeg};
    cfg.max_rad          = {+110.0 * kDeg, +100.0 * kDeg, +96.8 * kDeg, +95.0 * kDeg, +162.8 * kDeg};
    cfg.max_vel_rad_s    = std::vector<double>(5, 270.0 * kDeg);
    cfg.max_accel_rad_s2 = std::vector<double>(5, 360.0 * kDeg);
    cfg.kp               = 25.0;
    cfg.overtravel_rad   = 6.0 * kDeg;

    ArmTrajectoryController ctrl;
    ctrl.configure(cfg);

    // Real SO-ARM101 sagged rest pose: lift = -102.8 deg (past -100), elbow = +97.1 deg (past +96.8).
    std::vector<double> q = {0.0, -102.8 * kDeg, 97.1 * kDeg, 0.0, 0.0};
    std::vector<double> v(5, 0.0);
    std::vector<double> v_cmd;
    std::string         why;

    // Beyond 6 deg overtravel (-106.5 deg) must be refused on Enable.
    auto too_far = q;
    too_far[1]   = -106.5 * kDeg;
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, too_far, why));
    EXPECT_FALSE(ctrl.enabled());

    // Within 6 deg overtravel: Enable succeeds and holds exact sagged pose without snapping back.
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;
    EXPECT_TRUE(ctrl.enabled());
    EXPECT_NEAR(ctrl.qRef()[1], -102.8 * kDeg, 1e-9);
    EXPECT_NEAR(ctrl.qRef()[2], +97.1 * kDeg, 1e-9);
    ctrl.step(0.001, q, v, v_cmd);
    EXPECT_NEAR(v_cmd[1], 0.0, 1e-9);
    EXPECT_NEAR(v_cmd[2], 0.0, 1e-9);

    // Moving another joint (pan) while holding sagged lift/elbow in place succeeds.
    auto hold_and_pan = q;
    hold_and_pan[0]   = 15.0 * kDeg;
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, hold_and_pan, q, why)) << why;
    EXPECT_FALSE(ctrl.fault());

    // Moving further outward on a sagged joint (-103.5 deg < -102.8 deg) latches FAULT.
    auto outward = q;
    outward[1]   = -103.5 * kDeg;
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, outward, q, why));
    EXPECT_TRUE(ctrl.fault());

    // Clear fault while still resting at sagged pose, then bring both joints inward into soft limits.
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdClearFault, 0.0, {}, q, why)) << why;
    EXPECT_FALSE(ctrl.fault());
    EXPECT_NEAR(ctrl.qRef()[1], -102.8 * kDeg, 1e-9);

    std::vector<double> inward = {0.0, -90.0 * kDeg, 85.0 * kDeg, 0.0, 0.0};
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, inward, q, why)) << why;
    for (int step = 0; step < 2000; ++step)
    {
        ctrl.step(0.001, q, v, v_cmd);
        for (std::size_t i = 0; i < 5; ++i)
        {
            q[i] += v_cmd[i] * 0.001;
            v[i] = v_cmd[i];
        }
    }
    EXPECT_NEAR(q[1], -90.0 * kDeg, 1e-3);
    EXPECT_NEAR(q[2], +85.0 * kDeg, 1e-3);

    // Once back inside soft limits, commanding outside (-100.5 deg) must still latch FAULT.
    auto back_out = q;
    back_out[1]   = -100.5 * kDeg;
    EXPECT_FALSE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.3, back_out, q, why));
    EXPECT_TRUE(ctrl.fault());
}

}  // namespace
