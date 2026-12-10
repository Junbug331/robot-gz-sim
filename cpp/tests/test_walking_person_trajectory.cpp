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

}  // namespace
}  // namespace gazebo_sim
