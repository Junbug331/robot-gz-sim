#include <gazebo_sim_policy/WalkingPersonTrajectory.h>

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

WalkingPersonConfig makeLoopConfig()
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps = 1.0;
    cfg.stride_length_m = 1.30;
    cfg.max_leg_swing_rad = 0.35;
    cfg.max_arm_swing_rad = 0.25;
    cfg.gait_taper_m = 0.15;
    cfg.z_m = 0.0;
    cfg.loop = true;
    cfg.waypoints = {
        {2.0, -4.0, 2.0},
        {17.5, -4.0, 2.0},
        {17.5, 4.5, 1.0},
        {2.0, 4.5, 1.5},
    };
    return cfg;
}

TEST(WalkingPersonTrajectoryTest, LoopPeriodAndInitialPauseFaceOutgoingLeg)
{
    WalkingPersonTrajectory traj(makeLoopConfig());
    ASSERT_TRUE(traj.valid()) << traj.error();
    // Perimeter = 15.5 + 8.5 + 15.5 + 8.5 = 48.0 m at 1.0 m/s; pauses = 2.0 + 2.0 + 1.0 + 1.5 = 6.5 s.
    EXPECT_NEAR(traj.totalPeriodSec(), 54.5, 1e-9);

    const auto s0 = traj.sample(0.0);
    EXPECT_TRUE(s0.paused);
    EXPECT_FALSE(s0.finished);
    EXPECT_NEAR(s0.x_m, 2.0, 1e-9);
    EXPECT_NEAR(s0.y_m, -4.0, 1e-9);
    EXPECT_NEAR(s0.yaw_rad, 0.0, 1e-9);
    EXPECT_NEAR(s0.speed_mps, 0.0, 1e-9);
    EXPECT_NEAR(s0.left_hip_rad, 0.0, 1e-9);
    EXPECT_NEAR(s0.right_hip_rad, 0.0, 1e-9);

    const auto s1 = traj.sample(1.5);
    EXPECT_TRUE(s1.paused);
    EXPECT_NEAR(s1.x_m, 2.0, 1e-9);
    EXPECT_NEAR(s1.y_m, -4.0, 1e-9);
}

TEST(WalkingPersonTrajectoryTest, MidSegmentWalkMovesAtConfiguredSpeedWithCounterSwingGait)
{
    WalkingPersonTrajectory traj(makeLoopConfig());
    ASSERT_TRUE(traj.valid());

    // Initial pause ends at t=2.0 s; at t=7.0 s walked 5.0 m along +X.
    const auto s = traj.sample(7.0);
    EXPECT_FALSE(s.paused);
    EXPECT_NEAR(s.x_m, 7.0, 1e-9);
    EXPECT_NEAR(s.y_m, -4.0, 1e-9);
    EXPECT_NEAR(s.yaw_rad, 0.0, 1e-9);
    EXPECT_NEAR(s.speed_mps, 1.0, 1e-9);
    EXPECT_NEAR(s.left_hip_rad, -s.right_hip_rad, 1e-9);
    EXPECT_NEAR(s.left_shoulder_rad, -s.right_shoulder_rad, 1e-9);
    // Natural human counter-swing: left arm opposes left leg.
    EXPECT_LE(s.left_hip_rad * s.left_shoulder_rad, 0.0);
    EXPECT_LE(std::abs(s.left_hip_rad), 0.35 + 1e-9);
    EXPECT_LE(std::abs(s.left_shoulder_rad), 0.25 + 1e-9);
}

TEST(WalkingPersonTrajectoryTest, CornerPauseAndTurnHeadingAndLoopWrap)
{
    WalkingPersonTrajectory traj(makeLoopConfig());
    ASSERT_TRUE(traj.valid());

    // End of first leg at t = 2.0 + 15.5 = 17.5 s; pauses for 2.0 s at (17.5, -4.0).
    const auto pause_corner = traj.sample(18.5);
    EXPECT_TRUE(pause_corner.paused);
    EXPECT_NEAR(pause_corner.x_m, 17.5, 1e-9);
    EXPECT_NEAR(pause_corner.y_m, -4.0, 1e-9);
    EXPECT_NEAR(pause_corner.left_hip_rad, 0.0, 1e-9);

    // Second leg begins at t = 19.5 s heading +Y (+pi/2).
    const auto north_walk = traj.sample(22.5);
    EXPECT_FALSE(north_walk.paused);
    EXPECT_NEAR(north_walk.x_m, 17.5, 1e-9);
    EXPECT_NEAR(north_walk.y_m, -1.0, 1e-9);
    EXPECT_NEAR(north_walk.yaw_rad, 1.5707963267948966, 1e-9);

    // Period wrap returns identically to t=7.0 s.
    const auto a = traj.sample(7.0);
    const auto b = traj.sample(7.0 + traj.totalPeriodSec());
    EXPECT_NEAR(a.x_m, b.x_m, 1e-9);
    EXPECT_NEAR(a.y_m, b.y_m, 1e-9);
    EXPECT_NEAR(a.yaw_rad, b.yaw_rad, 1e-9);
    EXPECT_NEAR(a.left_hip_rad, b.left_hip_rad, 1e-9);
}

TEST(WalkingPersonTrajectoryTest, OpenPathStopsCleanlyAtFinalWaypoint)
{
    auto cfg = makeLoopConfig();
    cfg.loop = false;
    cfg.waypoints = {
        {0.0, 0.0, 0.0},
        {4.0, 0.0, 1.0},
    };
    WalkingPersonTrajectory traj(cfg);
    ASSERT_TRUE(traj.valid());
    EXPECT_NEAR(traj.totalPeriodSec(), 5.0, 1e-9);

    const auto during_end_pause = traj.sample(4.5);
    EXPECT_TRUE(during_end_pause.paused);
    EXPECT_FALSE(during_end_pause.finished);
    EXPECT_NEAR(during_end_pause.x_m, 4.0, 1e-9);

    const auto after_end = traj.sample(10.0);
    EXPECT_TRUE(after_end.paused);
    EXPECT_TRUE(after_end.finished);
    EXPECT_NEAR(after_end.x_m, 4.0, 1e-9);
    EXPECT_NEAR(after_end.speed_mps, 0.0, 1e-9);
    EXPECT_NEAR(after_end.left_hip_rad, 0.0, 1e-9);
}

TEST(WalkingPersonTrajectoryTest, RejectsInvalidConfigsAndClampsBadSimTime)
{
    WalkingPersonConfig bad_speed = makeLoopConfig();
    bad_speed.speed_mps = 0.0;
    EXPECT_FALSE(WalkingPersonTrajectory(bad_speed).valid());

    WalkingPersonConfig bad_nan = makeLoopConfig();
    bad_nan.waypoints[1].x_m = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(WalkingPersonTrajectory(bad_nan).valid());

    WalkingPersonConfig bad_pause = makeLoopConfig();
    bad_pause.waypoints[0].pause_s = -0.5;
    EXPECT_FALSE(WalkingPersonTrajectory(bad_pause).valid());

    WalkingPersonConfig zero_travel = makeLoopConfig();
    zero_travel.waypoints = {{1.0, 2.0, 0.0}, {1.0, 2.0, 0.0}};
    EXPECT_FALSE(WalkingPersonTrajectory(zero_travel).valid());

    WalkingPersonTrajectory good(makeLoopConfig());
    const auto neg = good.sample(-5.0);
    const auto nan_s = good.sample(std::numeric_limits<double>::quiet_NaN());
    EXPECT_NEAR(neg.x_m, 2.0, 1e-9);
    EXPECT_NEAR(nan_s.x_m, 2.0, 1e-9);
}

TEST(WalkingPersonTrajectoryTest, ParsesTwoThreeAndFourFieldWaypointsAndAppliesDwellYawAndReset)
{
    WalkingWaypoint2D wp{};
    ASSERT_TRUE(parseWalkingWaypointLine("1.5 -2.25", wp));
    EXPECT_NEAR(wp.x_m, 1.5, 1e-9);
    EXPECT_NEAR(wp.y_m, -2.25, 1e-9);
    EXPECT_NEAR(wp.pause_s, 0.0, 1e-9);
    EXPECT_FALSE(wp.has_dwell_yaw);

    ASSERT_TRUE(parseWalkingWaypointLine("3.0 4.0 1.25", wp));
    EXPECT_NEAR(wp.pause_s, 1.25, 1e-9);
    EXPECT_FALSE(wp.has_dwell_yaw);

    ASSERT_TRUE(parseWalkingWaypointLine("5.0 -1.0 1.5707963 2.5  ", wp));
    EXPECT_NEAR(wp.x_m, 5.0, 1e-9);
    EXPECT_NEAR(wp.y_m, -1.0, 1e-9);
    EXPECT_TRUE(wp.has_dwell_yaw);
    EXPECT_NEAR(wp.dwell_yaw_rad, 1.5707963, 1e-7);
    EXPECT_NEAR(wp.pause_s, 2.5, 1e-9);

    EXPECT_FALSE(parseWalkingWaypointLine("", wp));
    EXPECT_FALSE(parseWalkingWaypointLine("1.0", wp));
    EXPECT_FALSE(parseWalkingWaypointLine("1.0 2.0 -0.1", wp));
    EXPECT_FALSE(parseWalkingWaypointLine("1.0 2.0 0.0 -0.5", wp));
    EXPECT_FALSE(parseWalkingWaypointLine("1.0 2.0 0.0 1.0 0.0", wp));
    EXPECT_FALSE(parseWalkingWaypointLine("1.0 2.0 0.0 1.0 -1.5", wp));
    EXPECT_FALSE(parseWalkingWaypointLine("1.0 2.0 0.0 1.0 1.5 9.0", wp));
    EXPECT_FALSE(parseWalkingWaypointLine("1.0 2.0 abc", wp));

    ASSERT_TRUE(parseWalkingWaypointLine("6.0 0.0 0.0 0.0 1.55", wp));
    EXPECT_NEAR(wp.x_m, 6.0, 1e-9);
    EXPECT_TRUE(wp.has_dwell_yaw);
    EXPECT_NEAR(wp.pause_s, 0.0, 1e-9);
    EXPECT_NEAR(wp.segment_speed_mps, 1.55, 1e-9);

    // Four-field multi-waypoint trajectory: explicit dwell yaw during pause, travel heading while walking,
    // and exact reset back to waypoint 0 (pos_err == 0).
    WalkingPersonConfig cfg{};
    cfg.speed_mps = 2.0;
    cfg.loop = true;
    WalkingWaypoint2D w0{}, w1{}, w2{}, w3{};
    ASSERT_TRUE(parseWalkingWaypointLine("0.0 0.0 -1.5707963268 1.0", w0));
    ASSERT_TRUE(parseWalkingWaypointLine("4.0 0.0 0.7853981634 1.5", w1));
    ASSERT_TRUE(parseWalkingWaypointLine("4.0 4.0 3.1415926536 0.5", w2));
    ASSERT_TRUE(parseWalkingWaypointLine("0.0 4.0 0.0 0.0", w3));
    cfg.waypoints = {w0, w1, w2, w3};

    WalkingPersonTrajectory traj(cfg);
    ASSERT_TRUE(traj.valid()) << traj.error();
    // Perimeter 16 m at 2 m/s = 8.0 s; pauses = 1.0 + 1.5 + 0.5 + 0.0 = 3.0 s -> 11.0 s.
    EXPECT_NEAR(traj.totalPeriodSec(), 11.0, 1e-9);

    const auto at_start = traj.sample(0.0);
    EXPECT_TRUE(at_start.paused);
    EXPECT_NEAR(at_start.x_m, 0.0, 1e-9);
    EXPECT_NEAR(at_start.y_m, 0.0, 1e-9);
    EXPECT_NEAR(at_start.yaw_rad, -1.5707963268, 1e-9);

    // Mid-segment 0->1 (t=2.0 s -> 1.0 s into walk = 2.0 m along +X): faces travel heading 0.0 rad.
    const auto mid_walk = traj.sample(2.0);
    EXPECT_FALSE(mid_walk.paused);
    EXPECT_NEAR(mid_walk.x_m, 2.0, 1e-9);
    EXPECT_NEAR(mid_walk.y_m, 0.0, 1e-9);
    EXPECT_NEAR(mid_walk.yaw_rad, 0.0, 1e-9);

    // Dwell at waypoint 1 (t in [3.0, 4.5)): applies explicit dwell yaw pi/4.
    const auto dwell1 = traj.sample(3.5);
    EXPECT_TRUE(dwell1.paused);
    EXPECT_NEAR(dwell1.x_m, 4.0, 1e-9);
    EXPECT_NEAR(dwell1.y_m, 0.0, 1e-9);
    EXPECT_NEAR(dwell1.yaw_rad, 0.7853981634, 1e-9);

    // Exact reset back to t=0.0 matches initial pose and neutral limbs bit-for-bit.
    const auto reset_s = traj.sample(0.0);
    EXPECT_DOUBLE_EQ(reset_s.x_m, at_start.x_m);
    EXPECT_DOUBLE_EQ(reset_s.y_m, at_start.y_m);
    EXPECT_DOUBLE_EQ(reset_s.yaw_rad, at_start.yaw_rad);
    EXPECT_DOUBLE_EQ(reset_s.left_hip_rad, 0.0);
    EXPECT_DOUBLE_EQ(reset_s.right_hip_rad, 0.0);

    // Non-looping terminal explicit dwell yaw persists into finished state.
    cfg.loop = false;
    cfg.waypoints = {w0, w1};
    WalkingPersonTrajectory open_traj(cfg);
    ASSERT_TRUE(open_traj.valid());
    const auto finished = open_traj.sample(100.0);
    EXPECT_TRUE(finished.finished);
    EXPECT_NEAR(finished.x_m, 4.0, 1e-9);
    EXPECT_NEAR(finished.yaw_rad, 0.7853981634, 1e-9);
}

TEST(WalkingPersonTrajectoryTest, DwellPoseDriftDetectionCatchesContactDisplacementAndHandlesYawWrap)
{
    WalkingPersonSample cmd{};
    cmd.x_m = 2.0;
    cmd.y_m = -4.0;
    cmd.z_m = 0.0;
    cmd.yaw_rad = 3.14159265358979323846;

    // Undisturbed dwell (within tolerance, including +/-pi yaw wrap) does not trigger re-assert.
    EXPECT_FALSE(walkingPersonPoseDrifted(cmd, 2.0, -4.0, 0.0, 3.14159265358979323846));
    EXPECT_FALSE(walkingPersonPoseDrifted(cmd, 2.0 + 5e-5, -4.0 - 5e-5, 0.0, -3.14159265358979323846));

    // DART contact push (> 1e-4 m in any axis or > 1e-4 rad yaw) triggers pose re-assert.
    EXPECT_TRUE(walkingPersonPoseDrifted(cmd, 2.0002, -4.0, 0.0, cmd.yaw_rad));
    EXPECT_TRUE(walkingPersonPoseDrifted(cmd, 2.0, -2.85, 0.0, cmd.yaw_rad));
    EXPECT_TRUE(walkingPersonPoseDrifted(cmd, 2.0, -4.0, 0.0005, cmd.yaw_rad));
    EXPECT_TRUE(walkingPersonPoseDrifted(cmd, 2.0, -4.0, 0.0, cmd.yaw_rad - 0.001));
    EXPECT_TRUE(walkingPersonPoseDrifted(cmd, std::numeric_limits<double>::quiet_NaN(), -4.0, 0.0, cmd.yaw_rad));

    WalkingPersonSample same = cmd;
    EXPECT_TRUE(walkingPersonSampleMatches(cmd, same));
    same.left_hip_rad = 1e-3;
    EXPECT_FALSE(walkingPersonSampleMatches(cmd, same));
}

TEST(WalkingPersonTrajectoryTest, FiveFieldPerSegmentSpeedProfileMatchesSpeedChangeScenario)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps = 0.80;
    cfg.loop = false;
    WalkingWaypoint2D w0{}, w1{}, w2{}, w3{};
    ASSERT_TRUE(parseWalkingWaypointLine("2.0 0.0 0.0 15.0 0.80", w0));
    ASSERT_TRUE(parseWalkingWaypointLine("6.0 0.0 0.0 0.0 1.55", w1));
    ASSERT_TRUE(parseWalkingWaypointLine("12.2 0.0 0.0 0.0 0.80", w2));
    ASSERT_TRUE(parseWalkingWaypointLine("18.6 0.0 0.0 600.0 0.80", w3));
    cfg.waypoints = {w0, w1, w2, w3};

    WalkingPersonTrajectory traj(cfg);
    ASSERT_TRUE(traj.valid()) << traj.error();
    // 15 s dwell + 5 s @ 0.80 + 4 s @ 1.55 + 8 s @ 0.80 + 600 s final dwell = 632.0 s.
    EXPECT_NEAR(traj.totalPeriodSec(), 632.0, 1e-6);

    const auto s_dwell = traj.sample(10.0);
    EXPECT_TRUE(s_dwell.paused);
    EXPECT_NEAR(s_dwell.x_m, 2.0, 1e-9);

    const auto s_base1 = traj.sample(17.5);
    EXPECT_FALSE(s_base1.paused);
    EXPECT_NEAR(s_base1.speed_mps, 0.80, 1e-9);
    EXPECT_NEAR(s_base1.x_m, 4.0, 1e-6);

    const auto s_fast = traj.sample(22.0);
    EXPECT_FALSE(s_fast.paused);
    EXPECT_NEAR(s_fast.speed_mps, 1.55, 1e-9);
    EXPECT_NEAR(s_fast.x_m, 9.1, 1e-6);

    const auto s_base2 = traj.sample(28.0);
    EXPECT_FALSE(s_base2.paused);
    EXPECT_NEAR(s_base2.speed_mps, 0.80, 1e-9);
    EXPECT_NEAR(s_base2.x_m, 15.4, 1e-6);
}

TEST(WalkingPersonTrajectoryTest, StationaryPivotEventTriggerLatchesOnlyAfterSustainedInPlaceTurn)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps = 1.05;
    cfg.loop = false;
    cfg.trigger_robot_within_m = 2.60;
    cfg.trigger_robot_min_x_m = 6.20;
    cfg.trigger_robot_max_x_m = 7.80;
    cfg.trigger_robot_min_abs_yaw_rate_rad_s = 0.15;
    cfg.trigger_robot_max_speed_mps = 0.20;
    cfg.trigger_hold_s = 0.25;
    cfg.waypoints = {
        WalkingWaypoint2D{7.0, -5.80, 0.0, true, 1.5708, 1.05},
        WalkingWaypoint2D{7.0, -4.65, 6.0, true, 1.5708, 1.05},
        WalkingWaypoint2D{8.3, -4.65, 0.0, true, 0.0, 1.05},
    };

    WalkingPersonYieldController ctrl(cfg);
    ASSERT_TRUE(ctrl.valid()) << ctrl.error();
    EXPECT_FALSE(ctrl.triggered());

    // Robot still approaching at x=4.5: must not trigger.
    RobotObstacle2D far_robot{4.5, -4.0, 0.0, 0.365, 0.23, 0.0, 0.0, 0.40};
    auto s = ctrl.step(0.50, {far_robot});
    EXPECT_FALSE(ctrl.triggered());
    EXPECT_TRUE(s.paused);
    EXPECT_NEAR(s.y_m, -5.80, 1e-9);

    // Robot at crossing x=7.0 but not rotating (yaw_rate=0): must not trigger.
    RobotObstacle2D still_robot{7.0, -4.0, 0.0, 0.365, 0.23, 0.0, 0.0, 0.01};
    s = ctrl.step(0.50, {still_robot});
    EXPECT_FALSE(ctrl.triggered());

    // Robot at crossing rotating while cruising fast (speed=0.80 > 0.20): must not trigger.
    RobotObstacle2D cruising_robot{7.0, -4.0, 0.0, 0.365, 0.23, 0.80, 0.0, 0.40};
    s = ctrl.step(0.50, {cruising_robot});
    EXPECT_FALSE(ctrl.triggered());

    // Brief 0.10 s rotation glitch followed by stop resets hold timer.
    RobotObstacle2D pivot_robot{7.0, -4.0, -0.3, 0.365, 0.23, 0.02, 0.0, -0.35};
    ctrl.step(0.10, {pivot_robot});
    EXPECT_FALSE(ctrl.triggered());
    ctrl.step(0.05, {still_robot});
    EXPECT_FALSE(ctrl.triggered());

    // NaN yaw rate safely ignored.
    RobotObstacle2D nan_robot{7.0, -4.0, 0.0, 0.365, 0.23, 0.0, 0.0, std::numeric_limits<double>::quiet_NaN()};
    ctrl.step(0.50, {nan_robot});
    EXPECT_FALSE(ctrl.triggered());

    // Sustained in-place rotation >= 0.25 s latches trigger and starts walking north.
    ctrl.step(0.20, {pivot_robot});
    EXPECT_FALSE(ctrl.triggered());
    s = ctrl.step(0.10, {pivot_robot});
    EXPECT_TRUE(ctrl.triggered());
    s = ctrl.step(0.50, {still_robot});  // stays latched even if robot brakes to zero
    EXPECT_TRUE(ctrl.triggered());
    EXPECT_GT(s.y_m, -5.40);

    // Reset re-arms trigger cleanly.
    ctrl.reset();
    EXPECT_FALSE(ctrl.triggered());
    EXPECT_NEAR(ctrl.currentSample().y_m, -5.80, 1e-9);
}

TEST(WalkingPersonTrajectoryTest, XGateEventTriggerHoldsUntilRobotReachesSceneCEntry)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps = 1.05;
    cfg.loop = false;
    cfg.trigger_robot_within_m = 2.60;
    cfg.trigger_robot_min_x_m = 6.20;
    cfg.trigger_robot_max_x_m = 8.20;
    cfg.trigger_hold_s = 0.10;
    cfg.waypoints = {
        WalkingWaypoint2D{8.0, -3.05, 0.0, true, 3.1416, 1.05},
        WalkingWaypoint2D{5.4, -3.05, 0.0, true, 3.1416, 1.05},
        WalkingWaypoint2D{5.0, -4.00, 8.0, true, -2.0, 1.05},
    };

    WalkingPersonYieldController ctrl(cfg);
    ASSERT_TRUE(ctrl.valid()) << ctrl.error();
    EXPECT_FALSE(ctrl.triggered());

    // Robot still back at x=2.9 or x=5.8: must hold at (8.0, -3.05).
    RobotObstacle2D early{5.8, -4.0, 0.0, 0.365, 0.23, 0.8, 0.0, 0.0};
    auto s = ctrl.step(1.0, {early});
    EXPECT_FALSE(ctrl.triggered());
    EXPECT_NEAR(s.x_m, 8.0, 1e-9);

    // Robot reaches x=6.4 within 2.6 m: latches after 0.10 s hold and walks west.
    RobotObstacle2D arrived{6.4, -4.0, 0.0, 0.365, 0.23, 0.5, 0.0, 0.0};
    s = ctrl.step(0.15, {arrived});
    EXPECT_TRUE(ctrl.triggered());
    s = ctrl.step(1.0, {arrived});
    EXPECT_LT(s.x_m, 7.1);
}

TEST(WalkingPersonTrajectoryTest, ActorAnimStateWrapsAndSwitchesCleanly)
{
    EXPECT_NEAR(wrapAnimTimeSec(0.0, 1.083333), 0.0, 1e-9);
    EXPECT_NEAR(wrapAnimTimeSec(-0.5, 1.083333), 0.0, 1e-9);
    EXPECT_NEAR(wrapAnimTimeSec(std::numeric_limits<double>::quiet_NaN(), 1.083333), 0.0, 1e-9);
    EXPECT_NEAR(wrapAnimTimeSec(1.25, 1.0), 0.25, 1e-9);
    EXPECT_NEAR(wrapAnimTimeSec(2.5, 0.0), 2.5, 1e-9);

    const auto paused_state = computeActorAnimState(true, 1.5, 2.3, 1.083333, 2.0);
    EXPECT_FALSE(paused_state.use_walk_anim);
    EXPECT_NEAR(paused_state.anim_time_s, 0.3, 1e-9);

    const auto walk_state = computeActorAnimState(false, 2.166666 + 0.2, 0.5, 1.083333, 2.0);
    EXPECT_TRUE(walk_state.use_walk_anim);
    EXPECT_NEAR(walk_state.anim_time_s, 0.2, 1e-6);

    // Speed-matched walk animation scaling prevents foot sliding at 0.8..1.8 m/s.
    EXPECT_NEAR(computeActorWalkAnimScale(1.2, 1.2), 1.0, 1e-9);
    EXPECT_NEAR(computeActorWalkAnimScale(1.8, 1.2), 1.5, 1e-9);
    EXPECT_NEAR(computeActorWalkAnimScale(0.8, 1.2), 0.8 / 1.2, 1e-9);
    EXPECT_NEAR(computeActorWalkAnimScale(1.8, 0.0), 1.0, 1e-9);
}

TEST(WalkingPersonTrajectoryTest, RoundedCornerFilletAndSmoothAccelDecelHoldContinuousTangentYaw)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps       = 1.5;
    cfg.corner_radius_m = 0.90;
    cfg.accel_mps2      = 2.0;
    cfg.decel_mps2      = 2.0;
    cfg.loop            = false;
    cfg.waypoints = {
        WalkingWaypoint2D{0.0, 0.0, 1.0, true, 0.0, 1.5},
        WalkingWaypoint2D{6.0, 0.0, 0.0, false, 0.0, 1.5},
        WalkingWaypoint2D{6.0, 6.0, 2.0, true, 1.5707963268, 1.5},
    };

    WalkingPersonTrajectory traj(cfg);
    ASSERT_TRUE(traj.valid()) << traj.error();

    // Verify smooth ramp from rest after 1.0 s pause (0 -> 1.5 m/s at 2.0 m/s^2 takes 0.75 s).
    const auto s_ramp_mid = traj.sample(1.375);
    EXPECT_FALSE(s_ramp_mid.paused);
    EXPECT_NEAR(s_ramp_mid.speed_mps, 0.75, 0.02);

    // Sample densely through the 90 deg rounded corner and verify C1 tangent continuity & radius 0.90 m.
    bool saw_mid_arc = false;
    double prev_x = 0.0, prev_y = 0.0, prev_yaw = 0.0;
    bool has_prev = false;
    for (double t = 1.05; t < traj.totalPeriodSec() - 2.05; t += 0.02)
    {
        const auto s = traj.sample(t);
        if (s.yaw_rad > 0.3 && s.yaw_rad < 1.27)
        {
            saw_mid_arc = true;
            // Arc center for (0,0)->(6,0)->(6,6) with r=0.90 is (5.10, 0.90).
            const double r_dist = std::hypot(s.x_m - 5.10, s.y_m - 0.90);
            EXPECT_NEAR(r_dist, 0.90, 1e-3);
        }
        if (has_prev)
        {
            const double step_d = std::hypot(s.x_m - prev_x, s.y_m - prev_y);
            if (step_d > 1e-4)
            {
                const double chord_yaw = std::atan2(s.y_m - prev_y, s.x_m - prev_x);
                const double dyaw = std::abs(std::remainder(s.yaw_rad - chord_yaw, 6.28318530717958647692));
                EXPECT_LT(dyaw, 0.03);
            }
            const double yaw_step = std::abs(std::remainder(s.yaw_rad - prev_yaw, 6.28318530717958647692));
            EXPECT_LT(yaw_step, 0.05);
        }
        prev_x = s.x_m;
        prev_y = s.y_m;
        prev_yaw = s.yaw_rad;
        has_prev = true;
    }
    EXPECT_TRUE(saw_mid_arc);
}

TEST(WalkingPersonTrajectoryTest, FastSpeedChangeF2TransitionsWithinHalfSecondAndYTriggerMatches)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps  = 0.8;
    cfg.accel_mps2 = 2.2;
    cfg.decel_mps2 = 2.2;
    cfg.loop       = false;
    cfg.waypoints  = {
        WalkingWaypoint2D{0.0, 0.0, 0.0, true, 0.0, 0.8},
        WalkingWaypoint2D{4.0, 0.0, 0.0, true, 0.0, 1.8},
        WalkingWaypoint2D{13.0, 0.0, 0.0, true, 0.0, 0.8},
        WalkingWaypoint2D{19.0, 0.0, 2.0, true, 0.0, 0.8},
    };
    WalkingPersonTrajectory traj(cfg);
    ASSERT_TRUE(traj.valid()) << traj.error();

    // Check that peak 1.8 m/s is reached and transitions from 0.8 -> 1.8 take <= 0.50 s.
    double t_leave_08 = -1.0;
    double t_reach_18 = -1.0;
    for (double t = 0.0; t < traj.totalPeriodSec() - 2.0; t += 0.01)
    {
        const auto s = traj.sample(t);
        if (t_leave_08 < 0.0 && s.x_m > 3.9 && s.speed_mps > 0.82) t_leave_08 = t;
        if (t_leave_08 >= 0.0 && t_reach_18 < 0.0 && s.speed_mps >= 1.79) t_reach_18 = t;
    }
    ASSERT_GT(t_leave_08, 0.0);
    ASSERT_GT(t_reach_18, t_leave_08);
    EXPECT_LE(t_reach_18 - t_leave_08, 0.50);

    // Y-coordinate event trigger gate.
    WalkingPersonConfig tcfg{};
    tcfg.trigger_robot_min_y_m = 1.0;
    tcfg.trigger_robot_max_y_m = 3.0;
    EXPECT_TRUE(hasWalkingPersonEventTrigger(tcfg));
    RobotObstacle2D r_out{5.0, 0.5, 0.0, 0.36, 0.23, 0.0, 0.0, 0.0};
    RobotObstacle2D r_in{5.0, 2.0, 0.0, 0.36, 0.23, 0.0, 0.0, 0.0};
    EXPECT_FALSE(robotMatchesWalkingTrigger(5.0, 2.0, r_out, tcfg));
    EXPECT_TRUE(robotMatchesWalkingTrigger(5.0, 2.0, r_in, tcfg));
}

}  // namespace
}  // namespace gazebo_sim
