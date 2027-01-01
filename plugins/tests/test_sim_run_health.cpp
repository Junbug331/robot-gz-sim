#include <gazebo_sim_policy/SimRunHealth.h>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(SimRunHealthTest, CleanFastForwardRunPrintsOkAndExcludesPausedTime)
{
    SimRunHealthConfig cfg{};
    cfg.sim_clock_mode  = true;
    cfg.target_rtf      = 2.0;
    cfg.max_allowed_rtf = 2.0;
    SimRunHealthTracker tr(cfg);

    // Paused for 5 s of wall time before start -> must not trigger stall or RTF fault.
    int64_t wall_ns = 1'000'000'000LL;
    tr.onPaused(wall_ns);
    wall_ns += 5'000'000'000LL;

    // Advance 10 s of sim time in 5 s of wall time (exact 2.0x) at 2 ms sim steps.
    int64_t sim_ns = 10'000'000LL;
    for (int i = 0; i < 5000; ++i)
    {
        tr.onClockTick(sim_ns, wall_ns);
        if (i % 50 == 0) tr.onLidarScan(0u, sim_ns, 0.10);
        if (i % 17 == 0) tr.onCameraFrame(sim_ns, sim_ns - 25'000'000LL, true);
        if (i % 17 == 0) tr.onDepthFrame(sim_ns, sim_ns - 30'000'000LL, true);
        sim_ns += 2'000'000LL;
        wall_ns += 1'000'000LL;
    }

    // Mid-run explicit pause of 3 s wall time -> must not trigger stall.
    tr.onPaused(wall_ns);
    wall_ns += 3'000'000'000LL;
    for (int i = 0; i < 500; ++i)
    {
        tr.onClockTick(sim_ns, wall_ns);
        sim_ns += 2'000'000LL;
        wall_ns += 1'000'000LL;
    }

    const auto rep = tr.evaluate();
    EXPECT_TRUE(rep.ok) << rep.formatLine();
    EXPECT_NEAR(rep.achieved_rtf, 2.0, 0.02);
    EXPECT_EQ(rep.backward_clock_jumps, 0u);
    EXPECT_EQ(rep.lidar_dropped_scans, 0u);
    EXPECT_LT(rep.steady_max_wall_stall_s, 0.01);
    EXPECT_NE(rep.formatLine().find("SIM_RUN_HEALTH: OK "), std::string::npos);
}

TEST(SimRunHealthTest, FastForwardSlowerThanAskedIsReportedAndOk)
{
    // Lead rule (msg_6e0ee407801b): in fast_forward, running at 1.594x when 2.0x was asked
    // (e.g. F1:55202 loaded rolltainer carry) gives the program MORE real time per sim second.
    // achieved_rtf is REPORTED and never voids the run.
    SimRunHealthConfig cfg{};
    cfg.sim_clock_mode  = true;
    cfg.target_rtf      = 2.0;
    cfg.max_allowed_rtf = 2.0;
    SimRunHealthTracker tr(cfg);

    int64_t sim_ns  = 10'000'000LL;
    int64_t wall_ns = 1'000'000'000LL;
    // 2 ms sim per 1.2547 ms wall -> exact 1.594x
    for (int i = 0; i < 4000; ++i)
    {
        tr.onClockTick(sim_ns, wall_ns);
        if (i % 33 == 0) tr.onLidarScan(0u, sim_ns, 0.0667);  // 15 Hz TiM571
        sim_ns += 2'000'000LL;
        wall_ns += 1'254'705LL;
    }

    const auto rep = tr.evaluate();
    EXPECT_TRUE(rep.ok) << rep.formatLine();
    EXPECT_NEAR(rep.achieved_rtf, 1.594, 0.01);
    EXPECT_EQ(rep.reasons.find("rtf_below_target"), std::string::npos);
    EXPECT_NE(rep.formatLine().find("SIM_RUN_HEALTH: OK target_rtf=2.00 achieved_rtf=1.594"), std::string::npos);
}

TEST(SimRunHealthTest, WallModeAt085TriggersVoidRtfBelowTarget)
{
    // Lead rule (msg_6e0ee407801b): 1x wall clock keeps the 0.90 floor unchanged.
    SimRunHealthConfig cfg{};
    cfg.sim_clock_mode = false;
    cfg.target_rtf     = 1.0;
    SimRunHealthTracker tr(cfg);

    int64_t sim_ns  = 10'000'000LL;
    int64_t wall_ns = 1'000'000'000LL;
    // 2 ms sim per 2.3529 ms wall -> exact 0.85x (< 0.90)
    for (int i = 0; i < 3000; ++i)
    {
        tr.onClockTick(sim_ns, wall_ns);
        if (i % 50 == 0) tr.onLidarScan(0u, sim_ns, 0.10);
        sim_ns += 2'000'000LL;
        wall_ns += 2'352'941LL;
    }

    const auto rep = tr.evaluate();
    EXPECT_FALSE(rep.ok);
    EXPECT_NEAR(rep.achieved_rtf, 0.85, 0.01);
    EXPECT_EQ(rep.reasons, "rtf_below_target");
    EXPECT_NE(rep.formatLine().find("SIM_RUN_HEALTH: VOID "), std::string::npos);
}

TEST(SimRunHealthTest, FastForwardPlantedStallTriggersVoid)
{
    SimRunHealthConfig cfg{};
    cfg.sim_clock_mode = true;
    cfg.target_rtf     = 2.0;
    SimRunHealthTracker tr(cfg);

    int64_t sim_ns  = 10'000'000LL;
    int64_t wall_ns = 1'000'000'000LL;
    for (int i = 0; i < 3000; ++i)
    {
        if (i == 2000) wall_ns += 750'000'000LL;  // 0.75 s steady stall at sim 4.0 s
        tr.onClockTick(sim_ns, wall_ns);
        if (i % 50 == 0) tr.onLidarScan(0u, sim_ns, 0.10);
        sim_ns += 2'000'000LL;
        wall_ns += 1'250'000LL;  // 1.6x
    }

    const auto rep = tr.evaluate();
    EXPECT_FALSE(rep.ok);
    EXPECT_EQ(rep.reasons, "steady_clock_stall");
    EXPECT_GE(rep.steady_max_wall_stall_s, 0.74);
}

TEST(SimRunHealthTest, FastForwardPlantedDroppedScanTriggersVoid)
{
    SimRunHealthConfig cfg{};
    cfg.sim_clock_mode = true;
    cfg.target_rtf     = 2.0;
    SimRunHealthTracker tr(cfg);

    int64_t sim_ns  = 10'000'000LL;
    int64_t wall_ns = 1'000'000'000LL;
    for (int i = 0; i < 3000; ++i)
    {
        tr.onClockTick(sim_ns, wall_ns);
        if (i % 50 == 0 && i != 1000 && i != 1050) tr.onLidarScan(0u, sim_ns, 0.10);  // 0.30 s gap > 2.2 * 0.10
        sim_ns += 2'000'000LL;
        wall_ns += 1'250'000LL;  // 1.6x
    }

    const auto rep = tr.evaluate();
    EXPECT_FALSE(rep.ok);
    EXPECT_EQ(rep.reasons, "lidar_dropped");
    EXPECT_EQ(rep.lidar_dropped_scans, 1u);
}

TEST(SimRunHealthTest, FastForwardAboveProvenSpeedTriggersVoid)
{
    // Case A: asked target_rtf (2.5) exceeds proven ceiling (2.0) even if machine runs at 1.9x.
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode  = true;
        cfg.target_rtf      = 2.5;
        cfg.max_allowed_rtf = 2.0;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        for (int i = 0; i < 2000; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 1'052'631LL;  // 1.9x
        }
        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok);
        EXPECT_EQ(rep.reasons, "rtf_above_proven");
        EXPECT_NE(rep.formatLine().find("max_proven_rtf=2.00"), std::string::npos);
    }

    // Case B: unthrottled (target_rtf=0) achieving 2.6x exceeds proven ceiling (2.0 * 1.05 = 2.10).
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode  = true;
        cfg.target_rtf      = 0.0;
        cfg.max_allowed_rtf = 2.0;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        for (int i = 0; i < 2500; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 769'231LL;  // 2.6x
        }
        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok);
        EXPECT_EQ(rep.reasons, "rtf_above_proven");
    }
}

TEST(SimRunHealthTest, FastForwardBackwardClockSensorAndLateFramesStillVoid)
{
    SimRunHealthConfig cfg{};
    cfg.sim_clock_mode = true;
    cfg.target_rtf     = 2.0;
    SimRunHealthTracker tr(cfg);

    int64_t sim_ns  = 10'000'000LL;
    int64_t wall_ns = 1'000'000'000LL;
    for (int i = 0; i < 2000; ++i)
    {
        tr.onClockTick(sim_ns, wall_ns);
        sim_ns += 2'000'000LL;
        wall_ns += 1'000'000LL;
    }
    tr.onClockTick(sim_ns - 50'000'000LL, wall_ns + 1'000'000LL);
    tr.onSensorStamp(1'000'000'000LL, 1'100'000'000LL);
    tr.onCameraFrame(sim_ns, sim_ns - 200'000'000LL, true);
    tr.onDepthFrame(sim_ns, sim_ns - 250'000'000LL, true);

    const auto rep = tr.evaluate();
    EXPECT_FALSE(rep.ok);
    EXPECT_NE(rep.reasons.find("backward_clock"), std::string::npos);
    EXPECT_NE(rep.reasons.find("backward_sensor"), std::string::npos);
    EXPECT_NE(rep.reasons.find("late_camera"), std::string::npos);
    EXPECT_NE(rep.reasons.find("late_depth"), std::string::npos);
}

TEST(SimRunHealthTest, StartupShaderStallIsSeparatedFromSteadyStall)
{
    SimRunHealthConfig cfg{};
    cfg.sim_clock_mode = true;
    cfg.target_rtf     = 0.0;
    SimRunHealthTracker tr(cfg);

    int64_t sim_ns  = 10'000'000LL;
    int64_t wall_ns = 1'000'000'000LL;
    for (int i = 0; i < 2500; ++i)
    {
        if (i == 50) wall_ns += 900'000'000LL;  // 0.9 s Ogre2 first-frame shader compile at sim 0.1 s
        tr.onClockTick(sim_ns, wall_ns);
        sim_ns += 2'000'000LL;
        wall_ns += 1'000'000LL;
    }

    const auto rep = tr.evaluate();
    EXPECT_TRUE(rep.ok) << rep.formatLine();
    EXPECT_GE(rep.startup_max_wall_stall_s, 0.85);
    EXPECT_LT(rep.steady_max_wall_stall_s, 0.01);
}

TEST(SimRunHealthTest, CleanImuInWallAndFastForwardIncludingPauseIsOk)
{
    for (const bool sim_clock : {false, true})
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = sim_clock;
        cfg.target_rtf     = sim_clock ? 2.0 : 1.0;
        cfg.expect_imu     = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        tr.onPaused(wall_ns);
        wall_ns += 3'000'000'000LL;

        const int64_t wall_step_ns = sim_clock ? 1'000'000LL : 2'000'000LL;
        for (int i = 0; i < 3000; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            if (i % 5 == 0)  // 100 Hz IMU (10 ms sim period)
            {
                const int64_t stamp_ns = sim_clock ? sim_ns : (wall_ns - 11'000'000LL);
                const int64_t recv_ns  = sim_clock ? sim_ns : wall_ns;
                tr.onImuSample(stamp_ns, recv_ns);
            }
            sim_ns += 2'000'000LL;
            wall_ns += wall_step_ns;
        }
        // Mid-run 4 s pause must not trigger false IMU silence.
        tr.onPaused(wall_ns);
        wall_ns += 4'000'000'000LL;
        for (int i = 0; i < 500; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            if (i % 5 == 0)
            {
                const int64_t stamp_ns = sim_clock ? sim_ns : (wall_ns - 11'000'000LL);
                const int64_t recv_ns  = sim_clock ? sim_ns : wall_ns;
                tr.onImuSample(stamp_ns, recv_ns);
            }
            sim_ns += 2'000'000LL;
            wall_ns += wall_step_ns;
        }
        tr.freeze();
        // Post-freeze ticks during shutdown teardown must not alter health.
        for (int i = 0; i < 200; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += wall_step_ns;
        }

        const auto rep = tr.evaluate();
        EXPECT_TRUE(rep.ok) << "sim_clock=" << sim_clock << " " << rep.formatLine();
        EXPECT_EQ(rep.imu_dropped_gaps, 0u);
        EXPECT_LT(rep.steady_max_imu_gap_s, 0.02);
        EXPECT_NE(rep.formatLine().find("imu_drop=0 "), std::string::npos);
    }
}

TEST(SimRunHealthTest, ImuSilenceOver100msOutsideStartTriggersVoid)
{
    for (const bool sim_clock : {false, true})
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = sim_clock;
        cfg.target_rtf     = sim_clock ? 2.0 : 1.0;
        cfg.expect_imu     = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        const int64_t wall_step_ns = sim_clock ? 1'000'000LL : 2'000'000LL;
        for (int i = 0; i < 3000; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            // Plant a 0.16 s IMU silence at sim_t = 4.00..4.16 s (outside 2.0 s startup warmup).
            const bool in_hole = (i >= 2000 && i < 2080);
            if (!in_hole && i % 5 == 0)
            {
                const int64_t stamp_ns = sim_clock ? sim_ns : (wall_ns - 11'000'000LL);
                const int64_t recv_ns  = sim_clock ? sim_ns : wall_ns;
                tr.onImuSample(stamp_ns, recv_ns);
            }
            sim_ns += 2'000'000LL;
            wall_ns += wall_step_ns;
        }

        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok) << "sim_clock=" << sim_clock << " " << rep.formatLine();
        EXPECT_EQ(rep.imu_dropped_gaps, 1u);
        EXPECT_GE(rep.steady_max_imu_gap_s, 0.155);
        EXPECT_EQ(rep.reasons, "imu_dropped");
        EXPECT_NE(rep.formatLine().find("SIM_RUN_HEALTH: VOID "), std::string::npos);
        EXPECT_NE(rep.formatLine().find("imu_drop=1 "), std::string::npos);
    }
}

TEST(SimRunHealthTest, ImuSilenceDuringStartupWarmupDoesNotVoid)
{
    SimRunHealthConfig cfg{};
    cfg.sim_clock_mode = false;
    cfg.target_rtf     = 1.0;
    cfg.expect_imu     = true;
    SimRunHealthTracker tr(cfg);

    int64_t sim_ns  = 10'000'000LL;
    int64_t wall_ns = 1'000'000'000LL;
    for (int i = 0; i < 2500; ++i)
    {
        tr.onClockTick(sim_ns, wall_ns);
        // 0.24 s IMU gap at sim_t = 0.20..0.44 s (inside 2.0 s startup warmup).
        const bool in_startup_hole = (i >= 100 && i < 220);
        if (!in_startup_hole && i % 5 == 0)
        {
            tr.onImuSample(wall_ns - 11'000'000LL, wall_ns);
        }
        sim_ns += 2'000'000LL;
        wall_ns += 2'000'000LL;
    }

    const auto rep = tr.evaluate();
    EXPECT_TRUE(rep.ok) << rep.formatLine();
    EXPECT_EQ(rep.imu_dropped_gaps, 0u);
    EXPECT_GE(rep.startup_max_imu_gap_s, 0.23);
    EXPECT_LT(rep.steady_max_imu_gap_s, 0.02);
}

TEST(SimRunHealthTest, ImuTrailingSilenceAndDeadAfterUnpauseAndNeverStartsTriggerVoid)
{
    // Case A: IMU stops mid-run and never sends another sample before shutdown.
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = false;
        cfg.target_rtf     = 1.0;
        cfg.expect_imu     = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        for (int i = 0; i < 2500; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            if (i < 1500 && i % 5 == 0) tr.onImuSample(wall_ns - 11'000'000LL, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 2'000'000LL;
        }
        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok);
        EXPECT_EQ(rep.imu_dropped_gaps, 1u);
        EXPECT_GE(rep.steady_max_imu_gap_s, 1.9);
        EXPECT_EQ(rep.reasons, "imu_dropped");
    }

    // Case B: IMU dies during pause and never resumes after unpause.
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = false;
        cfg.target_rtf     = 1.0;
        cfg.expect_imu     = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        for (int i = 0; i < 1500; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            if (i % 5 == 0) tr.onImuSample(wall_ns - 11'000'000LL, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 2'000'000LL;
        }
        tr.onPaused(wall_ns);
        wall_ns += 2'000'000'000LL;
        for (int i = 0; i < 200; ++i)  // 0.40 s unpaused with no IMU
        {
            tr.onClockTick(sim_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 2'000'000LL;
        }
        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok);
        EXPECT_EQ(rep.imu_dropped_gaps, 1u);
        EXPECT_GE(rep.steady_max_imu_gap_s, 0.35);
        EXPECT_EQ(rep.reasons, "imu_dropped");
    }

    // Case C: expect_imu=true but IMU never emits a single sample across a 3 s run.
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = false;
        cfg.target_rtf     = 1.0;
        cfg.expect_imu     = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        for (int i = 0; i < 1500; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 2'000'000LL;
        }
        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok);
        EXPECT_EQ(rep.imu_dropped_gaps, 1u);
        EXPECT_GE(rep.steady_max_imu_gap_s, 0.9);
        EXPECT_EQ(rep.reasons, "imu_dropped");
    }
}

TEST(SimRunHealthTest, CleanWheelsInWallAndFastForwardIncludingPauseIsOk)
{
    for (const bool sim_clock : {false, true})
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = sim_clock;
        cfg.target_rtf     = sim_clock ? 2.0 : 1.0;
        cfg.expect_wheels  = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        tr.onPaused(wall_ns);
        wall_ns += 3'000'000'000LL;

        const int64_t wall_step_ns = sim_clock ? 1'000'000LL : 2'000'000LL;
        for (int i = 0; i < 3000; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            if (i % 10 == 0)  // 50 Hz wheel state (20 ms sim period)
            {
                const int64_t t_ns = sim_clock ? sim_ns : wall_ns;
                tr.onWheelSample(t_ns, t_ns);
            }
            sim_ns += 2'000'000LL;
            wall_ns += wall_step_ns;
        }
        // Mid-run 4 s pause must not trigger false wheel silence.
        tr.onPaused(wall_ns);
        wall_ns += 4'000'000'000LL;
        for (int i = 0; i < 500; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            if (i % 10 == 0)
            {
                const int64_t t_ns = sim_clock ? sim_ns : wall_ns;
                tr.onWheelSample(t_ns, t_ns);
            }
            sim_ns += 2'000'000LL;
            wall_ns += wall_step_ns;
        }
        tr.freeze();
        // Post-freeze ticks during shutdown teardown must not alter health.
        for (int i = 0; i < 200; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += wall_step_ns;
        }

        const auto rep = tr.evaluate();
        EXPECT_TRUE(rep.ok) << "sim_clock=" << sim_clock << " " << rep.formatLine();
        EXPECT_EQ(rep.wheel_dropped_gaps, 0u);
        EXPECT_LT(rep.steady_max_wheel_gap_s, 0.03);
        EXPECT_NE(rep.formatLine().find("wheel_drop=0 "), std::string::npos);
    }
}

TEST(SimRunHealthTest, WheelSilenceOver100msOutsideStartTriggersVoid)
{
    for (const bool sim_clock : {false, true})
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = sim_clock;
        cfg.target_rtf     = sim_clock ? 2.0 : 1.0;
        cfg.expect_wheels  = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        const int64_t wall_step_ns = sim_clock ? 1'000'000LL : 2'000'000LL;
        for (int i = 0; i < 3000; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            // Plant a 0.18 s wheel silence at sim_t = 4.00..4.18 s (outside 2.0 s startup warmup).
            const bool in_hole = (i >= 2000 && i < 2090);
            if (!in_hole && i % 10 == 0)
            {
                const int64_t t_ns = sim_clock ? sim_ns : wall_ns;
                tr.onWheelSample(t_ns, t_ns);
            }
            sim_ns += 2'000'000LL;
            wall_ns += wall_step_ns;
        }

        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok) << "sim_clock=" << sim_clock << " " << rep.formatLine();
        EXPECT_EQ(rep.wheel_dropped_gaps, 1u);
        EXPECT_GE(rep.steady_max_wheel_gap_s, 0.175);
        EXPECT_EQ(rep.reasons, "wheel_dropped");
        EXPECT_NE(rep.formatLine().find("SIM_RUN_HEALTH: VOID "), std::string::npos);
        EXPECT_NE(rep.formatLine().find("wheel_drop=1 "), std::string::npos);
    }
}

TEST(SimRunHealthTest, WheelSilenceDuringStartupWarmupDoesNotVoid)
{
    SimRunHealthConfig cfg{};
    cfg.sim_clock_mode = false;
    cfg.target_rtf     = 1.0;
    cfg.expect_wheels  = true;
    SimRunHealthTracker tr(cfg);

    int64_t sim_ns  = 10'000'000LL;
    int64_t wall_ns = 1'000'000'000LL;
    for (int i = 0; i < 2500; ++i)
    {
        tr.onClockTick(sim_ns, wall_ns);
        // 0.24 s wheel gap at sim_t = 0.20..0.44 s (inside 2.0 s startup warmup).
        const bool in_startup_hole = (i >= 100 && i < 220);
        if (!in_startup_hole && i % 10 == 0)
        {
            tr.onWheelSample(wall_ns, wall_ns);
        }
        sim_ns += 2'000'000LL;
        wall_ns += 2'000'000LL;
    }

    const auto rep = tr.evaluate();
    EXPECT_TRUE(rep.ok) << rep.formatLine();
    EXPECT_EQ(rep.wheel_dropped_gaps, 0u);
    EXPECT_GE(rep.startup_max_wheel_gap_s, 0.23);
    EXPECT_LT(rep.steady_max_wheel_gap_s, 0.03);
}

TEST(SimRunHealthTest, WheelTrailingSilenceDeadAfterUnpauseNeverStartsAndCombinedImuVoid)
{
    // Case A: wheels stop mid-run and never send another sample before shutdown.
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = false;
        cfg.target_rtf     = 1.0;
        cfg.expect_wheels  = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        for (int i = 0; i < 2500; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            if (i < 1500 && i % 10 == 0) tr.onWheelSample(wall_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 2'000'000LL;
        }
        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok);
        EXPECT_EQ(rep.wheel_dropped_gaps, 1u);
        EXPECT_GE(rep.steady_max_wheel_gap_s, 1.9);
        EXPECT_EQ(rep.reasons, "wheel_dropped");
    }

    // Case B: wheels die during pause and never resume after unpause.
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = false;
        cfg.target_rtf     = 1.0;
        cfg.expect_wheels  = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        for (int i = 0; i < 1500; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            if (i % 10 == 0) tr.onWheelSample(wall_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 2'000'000LL;
        }
        tr.onPaused(wall_ns);
        wall_ns += 2'000'000'000LL;
        for (int i = 0; i < 200; ++i)  // 0.40 s unpaused with no wheels
        {
            tr.onClockTick(sim_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 2'000'000LL;
        }
        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok);
        EXPECT_EQ(rep.wheel_dropped_gaps, 1u);
        EXPECT_GE(rep.steady_max_wheel_gap_s, 0.35);
        EXPECT_EQ(rep.reasons, "wheel_dropped");
    }

    // Case C: expect_wheels=true and expect_imu=true, neither emits across 3 s -> both reasons reported.
    {
        SimRunHealthConfig cfg{};
        cfg.sim_clock_mode = false;
        cfg.target_rtf     = 1.0;
        cfg.expect_imu     = true;
        cfg.expect_wheels  = true;
        SimRunHealthTracker tr(cfg);

        int64_t sim_ns  = 10'000'000LL;
        int64_t wall_ns = 1'000'000'000LL;
        for (int i = 0; i < 1500; ++i)
        {
            tr.onClockTick(sim_ns, wall_ns);
            sim_ns += 2'000'000LL;
            wall_ns += 2'000'000LL;
        }
        const auto rep = tr.evaluate();
        EXPECT_FALSE(rep.ok);
        EXPECT_EQ(rep.imu_dropped_gaps, 1u);
        EXPECT_EQ(rep.wheel_dropped_gaps, 1u);
        EXPECT_GE(rep.steady_max_wheel_gap_s, 0.9);
        EXPECT_EQ(rep.reasons, "imu_dropped,wheel_dropped");
    }
}

}  // namespace
}  // namespace gazebo_sim
