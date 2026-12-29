#include <gazebo_sim_policy/WalkingPersonClearancePolicy.h>
#include <gazebo_sim_policy/WalkingPersonTrajectory.h>

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

constexpr double kLifterHalfLengthM = 0.68;
constexpr double kLifterHalfWidthM = 0.36;
constexpr double kHipHalfSepYM = 0.11;
constexpr double kLegRadiusM = 0.065;
constexpr double kTorsoRadiusM = 0.17;

double minPersonBodyClearanceToRobotM(const WalkingPersonSample &s, const RobotObstacle2D &obs)
{
    const double torso_clear_m = signedDistanceToRobotObb2D(s.x_m, s.y_m, obs) - kTorsoRadiusM;
    const double left_x_m = -std::sin(s.yaw_rad);
    const double left_y_m = std::cos(s.yaw_rad);
    const double world_pt_lleg_x_m = s.x_m + kHipHalfSepYM * left_x_m;
    const double world_pt_lleg_y_m = s.y_m + kHipHalfSepYM * left_y_m;
    const double world_pt_rleg_x_m = s.x_m - kHipHalfSepYM * left_x_m;
    const double world_pt_rleg_y_m = s.y_m - kHipHalfSepYM * left_y_m;
    const double lleg_clear_m = signedDistanceToRobotObb2D(world_pt_lleg_x_m, world_pt_lleg_y_m, obs) - kLegRadiusM;
    const double rleg_clear_m = signedDistanceToRobotObb2D(world_pt_rleg_x_m, world_pt_rleg_y_m, obs) - kLegRadiusM;
    return std::min(torso_clear_m, std::min(lleg_clear_m, rleg_clear_m));
}

WalkingPersonConfig makeStraightConfig(bool yield_enabled)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps = 1.0;
    cfg.stride_length_m = 1.30;
    cfg.max_leg_swing_rad = 0.35;
    cfg.max_arm_swing_rad = 0.25;
    cfg.gait_taper_m = 0.15;
    cfg.z_m = 0.0;
    cfg.loop = false;
    cfg.waypoints = {
        {0.0, 0.0, 0.0},
        {12.0, 0.0, 0.0},
    };
    cfg.yield_enabled = yield_enabled;
    cfg.yield_stop_radius_m = 1.15;
    cfg.yield_detour_offset_m = 0.95;
    cfg.yield_robot_half_length_m = kLifterHalfLengthM;
    cfg.yield_robot_half_width_m = kLifterHalfWidthM;
    cfg.yield_wait_before_detour_s = 1.5;
    return cfg;
}

WalkingPersonConfig makeWorkerFollowD3Config(bool yield_enabled)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps = 1.05;
    cfg.stride_length_m = 1.30;
    cfg.max_leg_swing_rad = 0.35;
    cfg.max_arm_swing_rad = 0.25;
    cfg.gait_taper_m = 0.15;
    cfg.z_m = 0.0;
    cfg.loop = true;
    cfg.waypoints = {
        {2.0, -4.0, 15.0},
        {9.5, -3.8, 0.0},
        {16.5, -3.8, 0.0},
        {18.2, -2.0, 0.0},
        {18.2, 2.8, 0.0},
        {16.5, 4.4, 0.0},
        {10.0, 4.4, 0.0},
        {3.5, 4.4, 0.0},
        {1.8, 2.8, 0.0},
        {1.8, -2.0, 0.0},
    };
    cfg.yield_enabled = yield_enabled;
    cfg.yield_stop_radius_m = 1.15;
    cfg.yield_detour_offset_m = 0.95;
    cfg.yield_robot_half_length_m = kLifterHalfLengthM;
    cfg.yield_robot_half_width_m = kLifterHalfWidthM;
    cfg.yield_wait_before_detour_s = 1.5;
    cfg.yield_corridor_half_width_m = 1.40;
    return cfg;
}

TEST(WalkingPersonYieldTest, DisabledYieldIsBitIdenticalToLegacySample)
{
    const WalkingPersonConfig cfg = makeWorkerFollowD3Config(/*yield_enabled=*/false);
    ASSERT_FALSE(cfg.yield_enabled);
    ASSERT_DOUBLE_EQ(cfg.trigger_robot_within_m, 0.0);

    WalkingPersonTrajectory legacy(cfg);
    WalkingPersonYieldController ctrl(cfg);
    ASSERT_TRUE(legacy.valid());
    ASSERT_TRUE(ctrl.valid());

    // Place a robot directly on the path; disabled yield must ignore it bit-for-bit.
    const std::vector<RobotObstacle2D> robots = {
        {5.0, -3.9, 0.0, kLifterHalfLengthM, kLifterHalfWidthM},
    };

    double t_s = 0.0;
    constexpr double kDtSec = 0.02;
    for (int i = 0; i < 4000; ++i)
    {
        t_s += kDtSec;
        const WalkingPersonSample expected = legacy.sample(t_s);
        const WalkingPersonSample actual = ctrl.step(kDtSec, robots);
        EXPECT_DOUBLE_EQ(actual.x_m, expected.x_m);
        EXPECT_DOUBLE_EQ(actual.y_m, expected.y_m);
        EXPECT_DOUBLE_EQ(actual.z_m, expected.z_m);
        EXPECT_DOUBLE_EQ(actual.yaw_rad, expected.yaw_rad);
        EXPECT_DOUBLE_EQ(actual.speed_mps, expected.speed_mps);
        EXPECT_DOUBLE_EQ(actual.left_hip_rad, expected.left_hip_rad);
        EXPECT_DOUBLE_EQ(actual.right_hip_rad, expected.right_hip_rad);
        EXPECT_DOUBLE_EQ(actual.left_shoulder_rad, expected.left_shoulder_rad);
        EXPECT_DOUBLE_EQ(actual.right_shoulder_rad, expected.right_shoulder_rad);
        EXPECT_EQ(actual.paused, expected.paused);
        EXPECT_EQ(actual.finished, expected.finished);
    }
}

TEST(WalkingPersonYieldTest, StopsWaitsDetoursAndRejoinsAroundStationaryLifterRobot)
{
    const WalkingPersonConfig cfg = makeStraightConfig(/*yield_enabled=*/true);
    WalkingPersonYieldController ctrl(cfg);
    ASSERT_TRUE(ctrl.valid()) << ctrl.error();

    const RobotObstacle2D world_robot{5.0, 0.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM};
    const std::vector<RobotObstacle2D> robots = {world_robot};

    bool saw_yielding_stop = false;
    bool saw_detouring = false;
    double max_abs_lateral_m = 0.0;
    double min_center_obb_dist_m = std::numeric_limits<double>::infinity();
    double min_body_clear_m = std::numeric_limits<double>::infinity();
    double stopped_duration_s = 0.0;

    constexpr double kDtSec = 0.02;
    WalkingPersonSample last{};
    for (int i = 0; i < 1200; ++i)
    {
        last = ctrl.step(kDtSec, robots);
        const double center_dist_m = signedDistanceToRobotObb2D(last.x_m, last.y_m, world_robot);
        const double body_clear_m = minPersonBodyClearanceToRobotM(last, world_robot);
        min_center_obb_dist_m = std::min(min_center_obb_dist_m, center_dist_m);
        min_body_clear_m = std::min(min_body_clear_m, body_clear_m);
        max_abs_lateral_m = std::max(max_abs_lateral_m, std::abs(last.y_m));

        if (ctrl.yieldState() == WalkingYieldState::Yielding && last.speed_mps < 0.05)
        {
            saw_yielding_stop = true;
            stopped_duration_s += kDtSec;
        }
        if (ctrl.yieldState() == WalkingYieldState::Detouring)
        {
            saw_detouring = true;
        }
    }

    EXPECT_TRUE(saw_yielding_stop);
    EXPECT_GE(stopped_duration_s, 1.40);
    EXPECT_TRUE(saw_detouring);
    EXPECT_GE(max_abs_lateral_m, 0.85);
    EXPECT_GT(min_center_obb_dist_m, 0.35);
    EXPECT_GT(min_body_clear_m, 0.15);
    EXPECT_TRUE(last.finished);
    EXPECT_NEAR(last.x_m, 12.0, 0.02);
    EXPECT_NEAR(last.y_m, 0.0, 0.02);
    EXPECT_EQ(ctrl.yieldState(), WalkingYieldState::Nominal);
}

TEST(WalkingPersonYieldTest, ReturnLapExactD3GeometryNeverOverlapsStationaryRobotDeck)
{
    // Exact D3 grazing & centered return-lap scenarios on worker_follow.sdf:
    // Return leg runs (1.8, 2.8) -> (1.8, -2.0) -> (2.0, -4.0).
    // Robot offset so right leg clips ~49 mm inside deck when yield_enabled=false.
    const RobotObstacle2D world_robot_grazing{1.314, -0.5, -1.5707963268, kLifterHalfLengthM, kLifterHalfWidthM};
    const RobotObstacle2D world_robot_centered{1.80, -0.5, -1.5707963268, kLifterHalfLengthM, kLifterHalfWidthM};

    // Baseline check: legacy fixed trajectory DOES overlap the grazing stationary robot deck.
    {
        WalkingPersonTrajectory legacy(makeWorkerFollowD3Config(/*yield_enabled=*/false));
        double min_legacy_clear_m = std::numeric_limits<double>::infinity();
        for (int i = 0; i < 6000; ++i)
        {
            const WalkingPersonSample s = legacy.sample(0.02 * static_cast<double>(i));
            min_legacy_clear_m = std::min(min_legacy_clear_m, minPersonBodyClearanceToRobotM(s, world_robot_grazing));
        }
        EXPECT_LT(min_legacy_clear_m, -0.04);
    }

    // With yield_enabled=true, both grazing and centered return-lap robots keep strictly positive clearance.
    for (const RobotObstacle2D &world_robot : {world_robot_grazing, world_robot_centered})
    {
        WalkingPersonYieldController ctrl(makeWorkerFollowD3Config(/*yield_enabled=*/true));
        ASSERT_TRUE(ctrl.valid());
        const std::vector<RobotObstacle2D> robots = {world_robot};
        double min_body_clear_m = std::numeric_limits<double>::infinity();
        double min_center_dist_m = std::numeric_limits<double>::infinity();
        bool saw_detour = false;

        constexpr double kDtSec = 0.02;
        for (int i = 0; i < 6500; ++i)
        {
            const WalkingPersonSample s = ctrl.step(kDtSec, robots);
            ASSERT_TRUE(std::isfinite(s.x_m));
            ASSERT_TRUE(std::isfinite(s.y_m));
            ASSERT_TRUE(std::isfinite(s.yaw_rad));
            min_center_dist_m = std::min(min_center_dist_m, signedDistanceToRobotObb2D(s.x_m, s.y_m, world_robot));
            min_body_clear_m = std::min(min_body_clear_m, minPersonBodyClearanceToRobotM(s, world_robot));
            if (ctrl.yieldState() == WalkingYieldState::Detouring)
            {
                saw_detour = true;
            }
        }
        EXPECT_TRUE(saw_detour);
        EXPECT_GT(min_center_dist_m, 0.35);
        EXPECT_GT(min_body_clear_m, 0.15);
    }
}

TEST(WalkingPersonYieldTest, ProximityStepOutTriggerHoldsBehindRackUntilRobotEntersRadius)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps = 0.85;
    cfg.loop = false;
    cfg.waypoints = {
        {4.0, 5.0, 0.0},
        {1.0, 5.0, 0.0},
        {1.0, 0.0, 0.0},
    };
    cfg.yield_enabled = true;
    cfg.trigger_robot_within_m = 5.5;

    WalkingPersonYieldController ctrl(cfg);
    ASSERT_TRUE(ctrl.valid());
    EXPECT_FALSE(ctrl.triggered());

    // Robot far away (> 5.5 m): worker remains completely stationary behind rack.
    const std::vector<RobotObstacle2D> far_robots = {
        {12.0, 0.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM},
    };
    for (int i = 0; i < 100; ++i)
    {
        const WalkingPersonSample s = ctrl.step(0.02, far_robots);
        EXPECT_FALSE(ctrl.triggered());
        EXPECT_TRUE(s.paused);
        EXPECT_NEAR(s.x_m, 4.0, 1e-9);
        EXPECT_NEAR(s.y_m, 5.0, 1e-9);
        EXPECT_DOUBLE_EQ(s.left_hip_rad, 0.0);
    }

    // Robot approaches within trigger radius (distance = 5.0 m <= 5.5 m).
    const std::vector<RobotObstacle2D> near_robots = {
        {4.0, 0.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM},
    };
    WalkingPersonSample after{};
    for (int i = 0; i < 150; ++i)
    {
        after = ctrl.step(0.02, near_robots);
    }
    EXPECT_TRUE(ctrl.triggered());
    EXPECT_LT(after.x_m, 2.0);
    EXPECT_GT(after.speed_mps, 0.5);
}

TEST(WalkingPersonYieldTest, HandlesNanMissingRobotPauseResetCorridorClampAndMultiRobot)
{
    WalkingPersonConfig cfg = makeStraightConfig(/*yield_enabled=*/true);
    cfg.yield_corridor_half_width_m = 0.60;  // Narrow corridor: cannot fit 0.95 m detour.
    WalkingPersonYieldController ctrl(cfg);
    ASSERT_TRUE(ctrl.valid());

    // NaN / Inf / non-positive robot obstacles are ignored safely with zero NaNs.
    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    const double inf_val = std::numeric_limits<double>::infinity();
    const std::vector<RobotObstacle2D> bad_robots = {
        {nan_val, 0.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM},
        {5.0, inf_val, 0.0, kLifterHalfLengthM, kLifterHalfWidthM},
        {5.0, 0.0, 0.0, -0.5, kLifterHalfWidthM},
    };
    const WalkingPersonSample s_bad_dt = ctrl.step(nan_val, bad_robots);
    EXPECT_TRUE(std::isfinite(s_bad_dt.x_m));
    EXPECT_TRUE(std::isfinite(s_bad_dt.y_m));

    const WalkingPersonSample s_zero_dt = ctrl.step(0.0, bad_robots);
    EXPECT_NEAR(s_zero_dt.x_m, 0.0, 1e-9);

    for (int i = 0; i < 50; ++i)
    {
        const WalkingPersonSample s = ctrl.step(0.02, bad_robots);
        ASSERT_TRUE(std::isfinite(s.x_m));
        ASSERT_TRUE(std::isfinite(s.y_m));
        ASSERT_TRUE(std::isfinite(s.yaw_rad));
    }
    EXPECT_GT(ctrl.currentSample().x_m, 0.5);

    // Narrow corridor blocked wall-to-wall: holds safely in Yielding rather than clipping wall or robot.
    const RobotObstacle2D blocker{5.0, 0.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM};
    const std::vector<RobotObstacle2D> blocked = {blocker};
    for (int i = 0; i < 400; ++i)
    {
        const WalkingPersonSample s = ctrl.step(0.02, blocked);
        EXPECT_GT(minPersonBodyClearanceToRobotM(s, blocker), 0.10);
        EXPECT_LE(std::abs(s.y_m), cfg.yield_corridor_half_width_m + 1e-6);
    }
    EXPECT_EQ(ctrl.yieldState(), WalkingYieldState::Yielding);

    // Once robot clears (empty robot list), pedestrian resumes smoothly to finish.
    const std::vector<RobotObstacle2D> no_robots{};
    for (int i = 0; i < 500; ++i)
    {
        ctrl.step(0.02, no_robots);
    }
    EXPECT_TRUE(ctrl.currentSample().finished);

    // Reset returns cleanly to waypoint 0.
    ctrl.reset();
    EXPECT_NEAR(ctrl.currentSample().x_m, 0.0, 1e-9);
    EXPECT_NEAR(ctrl.currentSample().y_m, 0.0, 1e-9);
    EXPECT_EQ(ctrl.yieldState(), WalkingYieldState::Nominal);

    // Model name parsing and fleet suffix matching.
    const auto defaults = parseYieldRobotModelNames("");
    EXPECT_TRUE(matchesYieldRobotModelName("lifter_amr", defaults));
    EXPECT_TRUE(matchesYieldRobotModelName("lifter_amr_2", defaults));
    EXPECT_TRUE(matchesYieldRobotModelName("trolley_cart", defaults));
    EXPECT_TRUE(matchesYieldRobotModelName("moons", defaults));
    EXPECT_TRUE(matchesYieldRobotModelName("leadshine1", defaults));
    EXPECT_TRUE(matchesYieldRobotModelName("generic_diff_drive", defaults));
    EXPECT_FALSE(matchesYieldRobotModelName("pallet_rack_01", defaults));

    const auto custom = parseYieldRobotModelNames(" lifter_amr , custom_amr ");
    ASSERT_EQ(custom.size(), 2u);
    EXPECT_TRUE(matchesYieldRobotModelName("custom_amr", custom));
    EXPECT_FALSE(matchesYieldRobotModelName("moons", custom));
}

TEST(WalkingPersonYieldTest, MultiRobotStaggeredCorridorKeepsPositiveClearanceFromAllRobots)
{
    WalkingPersonConfig cfg = makeStraightConfig(/*yield_enabled=*/true);
    cfg.waypoints = {
        {0.0, 0.0, 0.0},
        {16.0, 0.0, 0.0},
    };
    cfg.yield_corridor_half_width_m = 2.0;
    WalkingPersonYieldController ctrl(cfg);
    ASSERT_TRUE(ctrl.valid());

    // Two stationary robots at x=4.5 (slightly left) and x=10.5 (slightly right).
    const RobotObstacle2D world_robot_a{4.5, 0.25, 0.0, kLifterHalfLengthM, kLifterHalfWidthM};
    const RobotObstacle2D world_robot_b{10.5, -0.25, 0.0, kLifterHalfLengthM, kLifterHalfWidthM};
    const std::vector<RobotObstacle2D> robots = {world_robot_a, world_robot_b};

    double min_clear_a_m = std::numeric_limits<double>::infinity();
    double min_clear_b_m = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 1800; ++i)
    {
        const WalkingPersonSample s = ctrl.step(0.02, robots);
        min_clear_a_m = std::min(min_clear_a_m, minPersonBodyClearanceToRobotM(s, world_robot_a));
        min_clear_b_m = std::min(min_clear_b_m, minPersonBodyClearanceToRobotM(s, world_robot_b));
    }
    EXPECT_GT(min_clear_a_m, 0.15);
    EXPECT_GT(min_clear_b_m, 0.15);
    EXPECT_TRUE(ctrl.currentSample().finished);
    EXPECT_NEAR(ctrl.currentSample().y_m, 0.0, 0.02);
}

TEST(WalkingPersonYieldTest, ScheduledClockLocksToWorldSimTimeAndTruthTickForcesFreshUpdate)
{
    // Scheduled walker locks directly to authoritative world simTime even if startup ticks elapsed.
    EXPECT_DOUBLE_EQ(resolveWalkingPersonSimTimeSec(0.0, 0.001, 0.047, /*reactive_mode=*/false), 0.047);
    // Synthetic tests with world_sim_time_s == 0 fall back cleanly to dt integration.
    EXPECT_DOUBLE_EQ(resolveWalkingPersonSimTimeSec(0.100, 0.001, 0.0, /*reactive_mode=*/false), 0.101);
    // Reactive/event-triggered walkers preserve dt integration so post-trigger clocks never jump.
    EXPECT_DOUBLE_EQ(resolveWalkingPersonSimTimeSec(0.100, 0.001, 12.500, /*reactive_mode=*/true), 0.101);

    // Between 50 Hz apply ticks (0.020 s), an ordinary step is skipped...
    EXPECT_FALSE(shouldRunWalkingPersonPreUpdate(
        /*sim_time_s=*/1.050, /*last_apply_sim_s=*/1.040, /*min_update_dt_s=*/0.020,
        /*has_last_sample=*/true, /*actor_force_next_sync=*/false,
        /*publish_truth=*/true, /*force_next_truth=*/false,
        /*last_truth_pub_sim_s=*/1.020, /*truth_period_s=*/0.050));
    // ...but when the 20 Hz truth publish is due at 1.050 (last pub 1.000), PreUpdate MUST run
    // so PostUpdate publishes a 0-lag sample from the exact same 1 ms tick.
    EXPECT_TRUE(shouldRunWalkingPersonPreUpdate(
        /*sim_time_s=*/1.050, /*last_apply_sim_s=*/1.040, /*min_update_dt_s=*/0.020,
        /*has_last_sample=*/true, /*actor_force_next_sync=*/false,
        /*publish_truth=*/true, /*force_next_truth=*/false,
        /*last_truth_pub_sim_s=*/1.000, /*truth_period_s=*/0.050));

    // While waiting for a distance/position trigger, PreUpdate runs at physics tick rate (1 ms)
    // so trigger latch spread stays well within <= 0.03 m even at 1.5 m/s robot speed.
    EXPECT_TRUE(shouldRunWalkingPersonPreUpdate(
        /*sim_time_s=*/1.041, /*last_apply_sim_s=*/1.040, /*min_update_dt_s=*/0.020,
        /*has_last_sample=*/true, /*actor_force_next_sync=*/false,
        /*publish_truth=*/true, /*force_next_truth=*/false,
        /*last_truth_pub_sim_s=*/1.040, /*truth_period_s=*/0.050,
        /*waiting_for_trigger=*/true));
}

TEST(WalkingPersonYieldTest, DistanceToPointAndLineTriggersWithRobotFilterAndFirstStepLog)
{
    // Helper parsers.
    double px = 0.0, py = 0.0;
    EXPECT_TRUE(parsePoint2DLine(" 4.5  -1.25 ", px, py));
    EXPECT_DOUBLE_EQ(px, 4.5);
    EXPECT_DOUBLE_EQ(py, -1.25);
    EXPECT_FALSE(parsePoint2DLine("4.5", px, py));

    double x1 = 0.0, y1 = 0.0, x2 = 0.0, y2 = 0.0;
    EXPECT_TRUE(parseLine2DLine("5.0 -2.0 5.0 2.0", x1, y1, x2, y2));
    EXPECT_DOUBLE_EQ(x1, 5.0);
    EXPECT_DOUBLE_EQ(y2, 2.0);
    EXPECT_FALSE(parseLine2DLine("5.0 -2.0 5.0", x1, y1, x2, y2));

    EXPECT_TRUE(parseOptionalModelNameCsv("   ").empty());
    const auto filter_names = parseOptionalModelNameCsv(" trolley_cart , lifter_amr ");
    ASSERT_EQ(filter_names.size(), 2u);
    EXPECT_EQ(filter_names[0], "trolley_cart");
    EXPECT_EQ(filter_names[1], "lifter_amr");

    // 1. Point trigger with explicit robot-model filter and zero initial pause.
    {
        WalkingPersonConfig cfg{};
        cfg.speed_mps = 1.2;
        cfg.loop = false;
        cfg.waypoints = {{8.0, 2.0, 0.0}, {8.0, -2.0, 0.0}};
        cfg.trigger_distance_m = 3.0;
        cfg.has_trigger_point = true;
        cfg.trigger_point_x_m = 6.0;
        cfg.trigger_point_y_m = 0.0;
        cfg.trigger_robot_models = {"trolley_cart"};

        WalkingPersonYieldController ctrl(cfg);
        ASSERT_TRUE(ctrl.valid()) << ctrl.error();
        EXPECT_FALSE(ctrl.triggered());
        EXPECT_FALSE(ctrl.triggerRecord().valid);
        EXPECT_FALSE(ctrl.firstStepRecord().valid);

        // Non-matching robot inside 3.0 m must NOT trigger.
        const std::vector<RobotObstacle2D> wrong_robot = {
            {5.5, 0.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM, 0.0, 0.0, 0.0, "lifter_amr"},
        };
        for (int i = 0; i < 50; ++i)
        {
            const WalkingPersonSample s = ctrl.step(0.001, wrong_robot);
            EXPECT_FALSE(ctrl.triggered());
            EXPECT_TRUE(s.paused);
            EXPECT_NEAR(s.y_m, 2.0, 1e-9);
        }

        // Matching robot approaches at 1.5 m/s in 1 ms steps: crosses d <= 3.0 m at x = 3.000 m.
        double rx = 2.0;
        for (int i = 0; i < 1000; ++i)
        {
            rx += 1.5 * 0.001;
            const std::vector<RobotObstacle2D> robots = {
                {rx, 0.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM, 1.5, 0.0, 0.0, "trolley_cart"},
            };
            ctrl.step(0.001, robots);
            if (ctrl.firstStepRecord().valid)
            {
                break;
            }
        }
        ASSERT_TRUE(ctrl.triggered());
        ASSERT_TRUE(ctrl.triggerRecord().valid);
        ASSERT_TRUE(ctrl.firstStepRecord().valid);
        EXPECT_EQ(ctrl.triggerRecord().robot_name, "trolley_cart");
        EXPECT_LE(ctrl.triggerRecord().target_distance_m, 3.0);
        EXPECT_GT(ctrl.triggerRecord().target_distance_m, 2.995);
        EXPECT_LE(ctrl.firstStepRecord().target_distance_m, 3.0);
        EXPECT_GT(ctrl.firstStepRecord().target_distance_m, 2.990);

        // Reset re-arms trigger and clears records.
        ctrl.reset();
        EXPECT_FALSE(ctrl.triggered());
        EXPECT_FALSE(ctrl.triggerRecord().valid);
        EXPECT_FALSE(ctrl.firstStepRecord().valid);
    }

    // 2. Infinite line vs finite segment trigger + initial waypoint pause_s > 0.
    {
        // Vertical line x = 6.0 from y = -1.0 to y = +1.0.
        // Robot drives along y = 4.0 (3.0 m above segment top, but perpendicular distance to infinite line is |6 - x|).
        WalkingPersonConfig inf_cfg{};
        inf_cfg.speed_mps = 1.0;
        inf_cfg.loop = false;
        inf_cfg.waypoints = {{6.0, 2.0, 0.10}, {6.0, -2.0, 0.0}};  // 0.10 s pause before first step
        inf_cfg.trigger_distance_m = 2.0;
        inf_cfg.has_trigger_line = true;
        inf_cfg.trigger_line_x1_m = 6.0;
        inf_cfg.trigger_line_y1_m = -1.0;
        inf_cfg.trigger_line_x2_m = 6.0;
        inf_cfg.trigger_line_y2_m = 1.0;
        inf_cfg.trigger_line_is_segment = false;

        WalkingPersonConfig seg_cfg = inf_cfg;
        seg_cfg.trigger_line_is_segment = true;

        WalkingPersonYieldController inf_ctrl(inf_cfg);
        WalkingPersonYieldController seg_ctrl(seg_cfg);
        ASSERT_TRUE(inf_ctrl.valid()) << inf_ctrl.error();
        ASSERT_TRUE(seg_ctrl.valid()) << seg_ctrl.error();

        // At (4.0, 4.0): distance to infinite line x=6 is 2.0 m (triggers!),
        // whereas distance to finite segment [(6,-1),(6,1)] is hypot(2, 3) = 3.606 m (does NOT trigger!).
        const std::vector<RobotObstacle2D> robots_high = {
            {4.0, 4.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM, 0.0, 0.0, 0.0, "lifter_amr"},
        };
        inf_ctrl.step(0.001, robots_high);
        seg_ctrl.step(0.001, robots_high);
        EXPECT_TRUE(inf_ctrl.triggered());
        EXPECT_FALSE(seg_ctrl.triggered());
        EXPECT_NEAR(inf_ctrl.triggerRecord().target_distance_m, 2.0, 1e-6);
        // Because waypoint 0 has pause_s=0.10 s, first step hasn't happened yet.
        EXPECT_FALSE(inf_ctrl.firstStepRecord().valid);

        // Advance 0.12 s while robot moves to x = 4.12 (d = 1.88 m): first_step captures distance at first motion.
        for (int i = 1; i <= 120; ++i)
        {
            const std::vector<RobotObstacle2D> moving = {
                {4.0 + 0.001 * static_cast<double>(i), 4.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM, 1.0, 0.0, 0.0, "lifter_amr"},
            };
            inf_ctrl.step(0.001, moving);
        }
        ASSERT_TRUE(inf_ctrl.firstStepRecord().valid);
        EXPECT_NEAR(inf_ctrl.firstStepRecord().target_distance_m, 1.90, 0.01);

        // Finite segment triggers once robot comes within 2.0 m of segment endpoint (6, 1), e.g. (6.0, 2.9).
        const std::vector<RobotObstacle2D> robots_seg_near = {
            {6.0, 2.9, 0.0, kLifterHalfLengthM, kLifterHalfWidthM, 0.0, 0.0, 0.0, "lifter_amr"},
        };
        seg_ctrl.step(0.001, robots_seg_near);
        EXPECT_TRUE(seg_ctrl.triggered());
        EXPECT_NEAR(seg_ctrl.triggerRecord().target_distance_m, 1.9, 1e-6);
    }

    // 3. Invalid trigger configurations are rejected cleanly.
    {
        WalkingPersonConfig bad_no_target = makeStraightConfig(false);
        bad_no_target.trigger_distance_m = 2.5;
        WalkingPersonYieldController c1(bad_no_target);
        EXPECT_FALSE(c1.valid());

        WalkingPersonConfig bad_both = makeStraightConfig(false);
        bad_both.trigger_distance_m = 2.5;
        bad_both.has_trigger_point = true;
        bad_both.has_trigger_line = true;
        bad_both.trigger_line_x2_m = 1.0;
        WalkingPersonYieldController c2(bad_both);
        EXPECT_FALSE(c2.valid());

        WalkingPersonConfig bad_degen_line = makeStraightConfig(false);
        bad_degen_line.trigger_distance_m = 2.5;
        bad_degen_line.has_trigger_line = true;
        bad_degen_line.trigger_line_x1_m = 3.0;
        bad_degen_line.trigger_line_y1_m = 1.0;
        bad_degen_line.trigger_line_x2_m = 3.0;
        bad_degen_line.trigger_line_y2_m = 1.0;
        WalkingPersonYieldController c3(bad_degen_line);
        EXPECT_FALSE(c3.valid());

        WalkingPersonConfig bad_neg = makeStraightConfig(false);
        bad_neg.trigger_distance_m = -1.0;
        WalkingPersonYieldController c4(bad_neg);
        EXPECT_FALSE(c4.valid());
    }
}

TEST(WalkingPersonYieldTest, StopOnRobotAheadOffByDefaultIsBitIdenticalToLegacy)
{
    const WalkingPersonConfig cfg = makeStraightConfig(/*yield_enabled=*/false);
    ASSERT_FALSE(cfg.stop_on_robot_ahead);

    WalkingPersonTrajectory legacy(cfg);
    WalkingPersonYieldController ctrl(cfg);
    ASSERT_TRUE(legacy.valid());
    ASSERT_TRUE(ctrl.valid());

    const std::vector<RobotObstacle2D> robots = {
        {5.0, 0.0, 0.0, kLifterHalfLengthM, kLifterHalfWidthM, 0.0, 0.0, 0.0, "lifter_amr", 0.0, 0.0},
    };
    double t_s = 0.0;
    for (int i = 0; i < 600; ++i)
    {
        t_s += 0.02;
        const WalkingPersonSample exp = legacy.sample(t_s);
        const WalkingPersonSample act = ctrl.step(0.02, robots);
        EXPECT_DOUBLE_EQ(act.x_m, exp.x_m);
        EXPECT_DOUBLE_EQ(act.y_m, exp.y_m);
        EXPECT_DOUBLE_EQ(act.yaw_rad, exp.yaw_rad);
        EXPECT_DOUBLE_EQ(act.speed_mps, exp.speed_mps);
        EXPECT_EQ(ctrl.yieldState(), WalkingYieldState::Nominal);
    }
}

TEST(WalkingPersonYieldTest, StopOnRobotAheadStopsAt040mWaitsWithoutDetourAndResumesForAnyTrueBody)
{
    // Test both symmetric lifter and asymmetric Smart-Cart (body_center_x_m=+0.0325, front=+0.440 m).
    struct Case
    {
        const char *name;
        RobotObstacle2D obs;
        double front_x_m;
    };
    const std::vector<Case> cases = {
        {"lifter_amr", {5.0, 0.0, 0.0, 0.68, 0.36, 0.0, 0.0, 0.0, "lifter_amr", 0.0, 0.0}, 5.0 - 0.68},
        {"trolley_cart_asymmetric",
         {5.0, 0.0, 0.0, 0.4075, 0.24, 0.0, 0.0, 0.0, "trolley_cart", 0.0325, 0.0},
         5.0 + 0.0325 - 0.4075},
    };

    for (const auto &tc : cases)
    {
        SCOPED_TRACE(tc.name);
        WalkingPersonConfig cfg = makeStraightConfig(/*yield_enabled=*/false);
        cfg.speed_mps = 1.2;
        cfg.stop_on_robot_ahead = true;
        cfg.stop_ahead_distance_m = 0.40;
        cfg.stop_release_hysteresis_m = 0.05;
        cfg.person_front_extent_m = 0.17;
        cfg.person_half_width_m = 0.28;

        WalkingPersonYieldController ctrl(cfg);
        ASSERT_TRUE(ctrl.valid()) << ctrl.error();
        EXPECT_STREQ(walkingYieldStateName(ctrl.yieldState()), "nominal");

        const std::vector<RobotObstacle2D> blocking = {tc.obs};
        bool saw_waiting = false;
        double stopped_time_s = 0.0;
        double max_abs_y_m = 0.0;
        double min_surface_gap_m = std::numeric_limits<double>::infinity();
        WalkingPersonSample s{};
        for (int i = 0; i < 450; ++i)
        {
            s = ctrl.step(0.02, blocking);
            max_abs_y_m = std::max(max_abs_y_m, std::abs(s.y_m));
            const double surface_gap_m = tc.front_x_m - (s.x_m + cfg.person_front_extent_m);
            min_surface_gap_m = std::min(min_surface_gap_m, surface_gap_m);
            if (ctrl.yieldState() == WalkingYieldState::Yielding && s.paused)
            {
                saw_waiting = true;
                stopped_time_s += 0.02;
            }
        }
        EXPECT_TRUE(saw_waiting);
        EXPECT_GE(stopped_time_s, 3.0);
        EXPECT_STREQ(walkingYieldStateName(ctrl.yieldState()), "waiting");
        EXPECT_TRUE(s.paused);
        EXPECT_DOUBLE_EQ(s.speed_mps, 0.0);
        EXPECT_NEAR(max_abs_y_m, 0.0, 1e-9);
        EXPECT_GE(min_surface_gap_m, 0.37);
        EXPECT_LE(min_surface_gap_m, 0.45);

        // Move robot sideways off the walking line: person must immediately resume walking along y=0.
        RobotObstacle2D moved = tc.obs;
        moved.world_t_robot_y_m = 1.5;
        const std::vector<RobotObstacle2D> cleared = {moved};
        for (int i = 0; i < 500; ++i)
        {
            s = ctrl.step(0.02, cleared);
            max_abs_y_m = std::max(max_abs_y_m, std::abs(s.y_m));
        }
        EXPECT_EQ(ctrl.yieldState(), WalkingYieldState::Nominal);
        EXPECT_STREQ(walkingYieldStateName(ctrl.yieldState()), "nominal");
        EXPECT_TRUE(s.finished);
        EXPECT_NEAR(s.x_m, 12.0, 0.02);
        EXPECT_NEAR(max_abs_y_m, 0.0, 1e-9);
    }
}

TEST(WalkingPersonYieldTest, StopOnRobotAheadIgnoresRobotBesideOrBehindAndComposesWithTrigger)
{
    WalkingPersonConfig cfg = makeStraightConfig(/*yield_enabled=*/false);
    cfg.speed_mps = 1.1;
    cfg.accel_mps2 = 1.5;
    cfg.decel_mps2 = 1.5;
    cfg.stop_on_robot_ahead = true;
    cfg.stop_ahead_distance_m = 0.40;
    cfg.person_front_extent_m = 0.17;
    cfg.person_half_width_m = 0.28;
    cfg.trigger_distance_m = 4.0;
    cfg.has_trigger_point = true;
    cfg.trigger_point_x_m = 2.0;
    cfg.trigger_point_y_m = 0.0;

    WalkingPersonYieldController ctrl(cfg);
    ASSERT_TRUE(ctrl.valid()) << ctrl.error();

    // Robot standing beside the walking line (y = 0.28 + 0.36 + 0.15 = 0.79 m) and another behind (x = -2.0).
    // Robot at (2.0, 0.85) is within 4.0 m of trigger point (2,0) so it triggers walking, but stays off the line.
    const std::vector<RobotObstacle2D> off_line_robots = {
        {2.0, 0.85, 0.0, 0.68, 0.36, 0.0, 0.0, 0.0, "lifter_amr", 0.0, 0.0},
        {-2.0, 0.0, 0.0, 0.68, 0.36, 0.0, 0.0, 0.0, "trolley_cart", 0.0, 0.0},
    };
    WalkingPersonSample s{};
    for (int i = 0; i < 800; ++i)
    {
        s = ctrl.step(0.02, off_line_robots);
        EXPECT_NE(ctrl.yieldState(), WalkingYieldState::Yielding);
    }
    EXPECT_TRUE(ctrl.triggered());
    EXPECT_TRUE(ctrl.firstStepRecord().valid);
    EXPECT_TRUE(s.finished);
    EXPECT_NEAR(s.x_m, 12.0, 0.02);
}

TEST(WalkingPersonYieldTest, HumanTimeTurnSlowsToZeroRotatesOver21sAndStepsInPlace)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps = 1.2;
    cfg.loop = false;
    cfg.turn_180_duration_s = 2.1;
    cfg.waypoints = {
        {0.0, 0.0, 0.0},
        {5.0, 0.0, 0.0},
        {0.0, 0.0, 0.0},
    };
    WalkingPersonTrajectory traj(cfg);
    ASSERT_TRUE(traj.valid()) << traj.error();

    double turn_start_s = -1.0;
    double turn_end_s = -1.0;
    double max_turn_hip_rad = 0.0;
    double speed_before_turn_mps = 99.0;
    double prev_yaw = 0.0;
    double max_step_dyaw_rad = 0.0;
    constexpr double kDt = 0.01;
    for (int i = 0; i < 1500; ++i)
    {
        const double t = i * kDt;
        const WalkingPersonSample s = traj.sample(t);
        if (i > 0)
        {
            const double dy = std::abs(std::remainder(s.yaw_rad - prev_yaw, 6.28318530717958647692));
            max_step_dyaw_rad = std::max(max_step_dyaw_rad, dy);
        }
        prev_yaw = s.yaw_rad;
        if (s.turning)
        {
            if (turn_start_s < 0.0) turn_start_s = t;
            turn_end_s = t;
            max_turn_hip_rad = std::max(max_turn_hip_rad, std::abs(s.left_hip_rad));
            EXPECT_DOUBLE_EQ(s.speed_mps, 0.0);
            EXPECT_NEAR(s.x_m, 5.0, 1e-6);
        }
        else if (turn_start_s < 0.0 && s.x_m > 4.95)
        {
            speed_before_turn_mps = std::min(speed_before_turn_mps, s.speed_mps);
        }
    }
    ASSERT_GT(turn_start_s, 0.0);
    EXPECT_NEAR(turn_end_s - turn_start_s, 2.10, 0.03);
    EXPECT_LT(speed_before_turn_mps, 0.25);
    EXPECT_GT(max_turn_hip_rad, 0.10);
    // Smooth cosine turn over 2.1 s has peak rate pi*pi/(2*2.1) ~ 2.35 rad/s -> <= 0.03 rad per 10 ms tick.
    EXPECT_LT(max_step_dyaw_rad, 0.03);
}

TEST(WalkingPersonYieldTest, BendAndCrouchPosturesRampHoldAndStandSynchronized)
{
    WalkingWaypoint2D wp{};
    EXPECT_TRUE(parseWalkingWaypointLine("3.0 0.0 0.0 4.0 1.2 bend 0.8", wp));
    EXPECT_EQ(wp.posture, WalkingPosture::Bend);
    EXPECT_DOUBLE_EQ(wp.posture_transition_s, 0.8);
    EXPECT_TRUE(parseWalkingWaypointLine("3.0 0.0 1.57 5.0 1.0 crouch", wp));
    EXPECT_EQ(wp.posture, WalkingPosture::Crouch);
    EXPECT_DOUBLE_EQ(wp.posture_transition_s, 0.8);
    EXPECT_FALSE(parseWalkingWaypointLine("3.0 0.0 0.0 4.0 1.2 jump 0.8", wp));
    EXPECT_FALSE(parseWalkingWaypointLine("3.0 0.0 0.0 4.0 1.2 bend -0.2", wp));

    WalkingPersonConfig cfg{};
    cfg.speed_mps = 1.0;
    cfg.loop = false;
    WalkingWaypoint2D w0{0.0, 0.0, 0.0, true, 0.0, 1.0, WalkingPosture::Stand, 0.8};
    WalkingWaypoint2D w1{2.0, 0.0, 4.0, true, 0.0, 1.0, WalkingPosture::Bend, 0.8};
    WalkingWaypoint2D w2{4.0, 0.0, 4.0, true, 1.5708, 1.0, WalkingPosture::Crouch, 0.8};
    cfg.waypoints = {w0, w1, w2};

    WalkingPersonTrajectory traj(cfg);
    ASSERT_TRUE(traj.valid()) << traj.error();

    // Leg 0->2 takes 2.0 s; bend dwell is [2.0, 6.0]: full bend at t = 4.0 s, upright at t = 2.0 and 5.99 s.
    const WalkingPersonSample s_bend_start = traj.sample(2.001);
    const WalkingPersonSample s_bend_hold  = traj.sample(4.0);
    const WalkingPersonSample s_bend_end   = traj.sample(5.999);
    EXPECT_EQ(s_bend_hold.posture, WalkingPosture::Bend);
    EXPECT_NEAR(s_bend_start.posture_progress, 0.0, 0.02);
    EXPECT_NEAR(s_bend_hold.posture_progress, 1.0, 1e-6);
    EXPECT_NEAR(s_bend_end.posture_progress, 0.0, 0.02);
    EXPECT_NEAR(s_bend_hold.torso_pitch_rad, 1.18, 1e-4);
    EXPECT_NEAR(s_bend_hold.left_hip_rad, -1.18, 1e-4);
    EXPECT_NEAR(s_bend_hold.right_hip_rad, -1.18, 1e-4);

    // Leg 2->4 takes 2.0 s ([6.0, 8.0]); crouch dwell is [8.0, 12.0]: full crouch at t = 10.0 s.
    const WalkingPersonSample s_crouch = traj.sample(10.0);
    EXPECT_EQ(s_crouch.posture, WalkingPosture::Crouch);
    EXPECT_NEAR(s_crouch.posture_progress, 1.0, 1e-6);
    EXPECT_NEAR(s_crouch.pelvis_drop_m, 0.42, 1e-4);
    EXPECT_NEAR(s_crouch.torso_pitch_rad, 0.48, 1e-4);
}

TEST(WalkingPersonYieldTest, BodyPartSegmentToRobotObbSignedDistDetectsOverhangAndClearance)
{
    // Smart-Cart true body OBB at origin: x in [-0.375, +0.440], y in [-0.24, +0.24].
    const RobotObstacle2D cart{0.0, 0.0, 0.0, 0.4075, 0.24, 0.0, 0.0, 0.0, "trolley_cart", 0.0325, 0.0};

    // Vertical arm (r=0.045) centered at (0.385, 0.0): penetrates front (+0.440) by 0.055 + 0.045 = 0.100 m -> -0.100 m.
    EXPECT_NEAR(segmentToRobotObbSignedDist2D(0.385, 0.0, 0.385, 0.0, 0.045, cart), -0.100, 1e-6);

    // Vertical leg (r=0.065) centered at (0.485, 0.0): penetrates front (+0.440) by 0.065 - 0.045 = 0.020 m -> -0.020 m.
    EXPECT_NEAR(segmentToRobotObbSignedDist2D(0.485, 0.0, 0.485, 0.0, 0.065, cart), -0.020, 1e-6);

    // Trunk (r=0.170) at (1.110, 0.0): clear by 1.110 - 0.440 - 0.170 = +0.500 m.
    EXPECT_NEAR(segmentToRobotObbSignedDist2D(1.110, 0.0, 1.110, 0.0, 0.170, cart), 0.500, 1e-6);

    // Forward-tilted arm segment from (0.60, 0.0) to (0.40, 0.0) with r=0.045: tip penetrates by 0.040 + 0.045 = 0.085 m.
    EXPECT_NEAR(segmentToRobotObbSignedDist2D(0.60, 0.0, 0.40, 0.0, 0.045, cart), -0.085, 1e-6);
}

TEST(WalkingPersonYieldTest, ActorCommandPoseHelperMatchesWalkStandAndAppliesBendCrouchOffsets)
{
    WalkingPersonSample s{};
    s.x_m              = 3.0;
    s.y_m              = -1.5;
    s.z_m              = 0.02;
    s.yaw_rad          = 0.5 * 3.14159265358979323846;  // facing +Y
    s.posture          = WalkingPosture::Stand;
    s.posture_progress = 1.0;

    // Walk / Stand must remain bit-identical (zero posture shift).
    const auto p_stand = computeWalkingActorCommandPose(s, 1.02, 0.18, 0.14, 0.42, 0.10);
    EXPECT_DOUBLE_EQ(p_stand.x_m, 3.0);
    EXPECT_DOUBLE_EQ(p_stand.y_m, -1.5);
    EXPECT_DOUBLE_EQ(p_stand.z_m, 1.04);
    EXPECT_DOUBLE_EQ(p_stand.yaw_rad, s.yaw_rad);

    // Full Bend (progress=1.0 -> ease=1.0) shifts +0.14 m along +Y heading and drops -0.18 m in Z.
    s.posture          = WalkingPosture::Bend;
    s.posture_progress = 1.0;
    const auto p_bend  = computeWalkingActorCommandPose(s, 1.02, 0.18, 0.14, 0.42, 0.10);
    EXPECT_NEAR(p_bend.x_m, 3.0, 1e-9);
    EXPECT_NEAR(p_bend.y_m, -1.36, 1e-9);
    EXPECT_NEAR(p_bend.z_m, 0.86, 1e-9);

    // Halfway Crouch (progress=0.5 -> ease=0.5) shifts +0.05 m along heading and drops -0.21 m in Z.
    s.posture           = WalkingPosture::Crouch;
    s.posture_progress  = 0.5;
    const auto p_crouch = computeWalkingActorCommandPose(s, 1.02, 0.18, 0.14, 0.42, 0.10);
    EXPECT_NEAR(p_crouch.x_m, 3.0, 1e-9);
    EXPECT_NEAR(p_crouch.y_m, -1.45, 1e-9);
    EXPECT_NEAR(p_crouch.z_m, 0.83, 1e-9);

    // Out-of-range progress clamps cleanly to [0, 1].
    s.posture_progress       = 2.5;
    const auto p_crouch_full = computeWalkingActorCommandPose(s, 1.02, 0.18, 0.14, 0.42, 0.10);
    EXPECT_NEAR(p_crouch_full.y_m, -1.40, 1e-9);
    EXPECT_NEAR(p_crouch_full.z_m, 0.62, 1e-9);
}

TEST(WalkingPersonYieldTest, SignedLineCrossingTriggerFiresWithinOneStepAndHonorsDirectionAndArming)
{
    WalkingPersonConfig cfg{};
    cfg.speed_mps              = 1.0;
    cfg.loop                   = false;
    cfg.has_trigger_line       = true;
    cfg.trigger_line_crossing  = true;
    cfg.trigger_line_cross_dir = -1;  // positive -> negative side of line (-10,-1.0)->(10,-1.0), i.e. moving -Y across y=-1.0
    cfg.trigger_line_x1_m      = -10.0;
    cfg.trigger_line_y1_m      = -1.0;
    cfg.trigger_line_x2_m      = 10.0;
    cfg.trigger_line_y2_m      = -1.0;
    cfg.trigger_robot_models   = {"lifter_amr"};
    cfg.waypoints              = {
        WalkingWaypoint2D{2.6, -2.4, 0.0},
        WalkingWaypoint2D{-2.9, -2.4, 0.0},
    };

    WalkingPersonYieldController ctrl;
    ASSERT_TRUE(ctrl.configure(cfg));
    EXPECT_FALSE(ctrl.triggered());

    // Robot drives at 0.5 m/s in -Y from y=0.0 toward crossing at y=-2.4; mark is at y=-1.0 (1.40 m before crossing).
    RobotObstacle2D robot{};
    robot.model_name = "lifter_amr";
    robot.world_t_robot_x_m = -0.3;
    robot.world_t_robot_y_m = 0.0;
    constexpr double kDt = 0.001;  // 1 ms simulator step
    constexpr double kV  = 0.5;

    // Test arming gate: disarm first, cross line -> must NOT fire; return, re-arm, cross -> MUST fire within 1 step (0.5 mm).
    ctrl.setTriggerArmed(false);
    for (int step = 0; step < 3000; ++step)
    {
        robot.world_t_robot_y_m = 0.0 - static_cast<double>(step) * kV * kDt;
        const auto s = ctrl.step(kDt, {robot});
        EXPECT_FALSE(ctrl.triggered());
        EXPECT_DOUBLE_EQ(s.x_m, 2.6);
    }

    // Re-arm while robot moves +Y (wrong direction: negative -> positive) -> must NOT fire.
    ctrl.setTriggerArmed(true);
    for (int step = 0; step < 3000; ++step)
    {
        robot.world_t_robot_y_m = -1.5 + static_cast<double>(step) * kV * kDt;
        ctrl.step(kDt, {robot});
        EXPECT_FALSE(ctrl.triggered());
    }

    // Now drive -Y at 0.5 m/s across y=-1.0 -> must fire on the EXACT 1 ms step crossing y=-1.0.
    double trig_robot_y = 999.0;
    for (int step = 0; step < 3000; ++step)
    {
        robot.world_t_robot_y_m = 0.0 - static_cast<double>(step) * kV * kDt;
        const auto s = ctrl.step(kDt, {robot});
        if (ctrl.triggered())
        {
            trig_robot_y = robot.world_t_robot_y_m;
            EXPECT_LT(s.x_m, 2.6);  // person already stepped on the trigger tick
            break;
        }
    }
    EXPECT_TRUE(ctrl.triggered());
    EXPECT_NEAR(trig_robot_y, -1.0, kV * kDt + 1e-9);
}

TEST(WalkingPersonYieldTest, ColliderPoseKeepsRigidLegsClearOfFloorDuringBendAndCrouch)
{
    constexpr double kHipH = 0.86;
    constexpr double kLegL = 0.84;
    constexpr double kLegR = 0.065;

    auto legBottomZ = [&](const WalkingPersonSample &s) {
        constexpr double kMaxHipRad = 0.68;
        const auto p = computeWalkingColliderPose(s, kHipH, kLegL, kLegR, 0.045, kMaxHipRad);
        // Hip world Z = root_z + hip_h * cos(torso_pitch)
        const double hip_z = p.z_m + kHipH * std::cos(p.torso_pitch_rad);
        const double lh    = std::clamp(s.left_hip_rad, -kMaxHipRad, kMaxHipRad);
        const double rh    = std::clamp(s.right_hip_rad, -kMaxHipRad, kMaxHipRad);
        const double tilt  = std::max(std::abs(p.torso_pitch_rad + lh),
                                      std::abs(p.torso_pitch_rad + rh));
        return hip_z - (kLegL * std::cos(tilt) + kLegR * std::sin(tilt));
    };

    // Upright Stand: exact +0.020 m clearance (unmodified).
    WalkingPersonSample stand{};
    stand.z_m = 0.0;
    EXPECT_NEAR(legBottomZ(stand), 0.020, 1e-6);

    // Full Bend (pelvis_drop_m = 0.05, torso_pitch = +1.18, hip = -1.18 clamped to -0.68): stays >= +0.045 m clear!
    WalkingPersonSample bend{};
    bend.z_m = 0.0;
    bend.posture = WalkingPosture::Bend;
    bend.posture_progress = 1.0;
    bend.pelvis_drop_m = 0.05;
    bend.torso_pitch_rad = 1.18;
    bend.left_hip_rad = -1.18;
    bend.right_hip_rad = -1.18;
    EXPECT_GE(legBottomZ(bend), 0.0449);

    // Full Crouch (pelvis_drop_m = 0.42, torso_pitch = +0.48, hip = -0.65): stays >= +0.045 m clear!
    WalkingPersonSample crouch{};
    crouch.z_m = 0.0;
    crouch.posture = WalkingPosture::Crouch;
    crouch.posture_progress = 1.0;
    crouch.pelvis_drop_m = 0.42;
    crouch.torso_pitch_rad = 0.48;
    crouch.left_hip_rad = -0.65;
    crouch.right_hip_rad = -0.65;
    EXPECT_GE(legBottomZ(crouch), 0.0449);
}

TEST(WalkingPersonClearancePolicyTest, SingleLinkTwoLegPersonPublishesLegsAndMinClearance)
{
    constexpr double kInf = std::numeric_limits<double>::infinity();

    // Gate 5 two-leg model: one link "body" with two leg collisions "left_leg" and "right_leg".
    EXPECT_EQ(classifyWalkingBodyPart("body", "left_leg_col"), WalkingBodyPart::Legs);
    EXPECT_EQ(classifyWalkingBodyPart("body", "right_leg"), WalkingBodyPart::Legs);
    EXPECT_EQ(classifyWalkingBodyPart("left_leg", "col"), WalkingBodyPart::Legs);
    EXPECT_EQ(classifyWalkingBodyPart("body", "left_arm_col"), WalkingBodyPart::Arms);
    EXPECT_EQ(classifyWalkingBodyPart("body", "torso_col"), WalkingBodyPart::Trunk);

    // Legs-only model (trunk=+inf, arms=+inf) MUST still emit valid clearance_min_m and clearance_legs_m.
    const auto legs_only = aggregateWalkingBodyClearances(kInf, 0.1064, kInf);
    ASSERT_TRUE(legs_only.valid);
    EXPECT_FALSE(legs_only.has_trunk);
    EXPECT_TRUE(legs_only.has_legs);
    EXPECT_FALSE(legs_only.has_arms);
    EXPECT_NEAR(legs_only.legs_m, 0.1064, 1e-9);
    EXPECT_NEAR(legs_only.min_m, 0.1064, 1e-9);

    std::string json_legs;
    appendWalkingClearanceJson(json_legs, legs_only);
    EXPECT_EQ(json_legs, ",\"clearance_legs_m\":0.1064,\"clearance_min_m\":0.1064");

    // Trunk-only cylinder person (e.g. single link "body", single collision "cyl") MUST emit clearance_min_m.
    const auto trunk_only = aggregateWalkingBodyClearances(0.4200, kInf, kInf);
    ASSERT_TRUE(trunk_only.valid);
    EXPECT_TRUE(trunk_only.has_trunk);
    EXPECT_FALSE(trunk_only.has_legs);
    EXPECT_FALSE(trunk_only.has_arms);
    EXPECT_NEAR(trunk_only.min_m, 0.4200, 1e-9);

    // Full 3-part humanoid MUST remain byte-identical to legacy 4-key JSON output.
    const auto full = aggregateWalkingBodyClearances(0.5000, 0.2500, 0.3750);
    ASSERT_TRUE(full.valid);
    EXPECT_NEAR(full.min_m, 0.2500, 1e-9);
    std::string json_full;
    appendWalkingClearanceJson(json_full, full);
    EXPECT_EQ(json_full,
              ",\"clearance_trunk_m\":0.5000,\"clearance_legs_m\":0.2500,"
              "\"clearance_arms_m\":0.3750,\"clearance_min_m\":0.2500");

    // No finite colliders -> valid=false, emits nothing.
    const auto empty = aggregateWalkingBodyClearances(kInf, kInf, kInf);
    EXPECT_FALSE(empty.valid);
    std::string json_empty;
    appendWalkingClearanceJson(json_empty, empty);
    EXPECT_TRUE(json_empty.empty());
}

}  // namespace
}  // namespace gazebo_sim
