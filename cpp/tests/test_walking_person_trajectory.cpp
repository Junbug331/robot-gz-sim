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

}  // namespace
}  // namespace gazebo_sim
