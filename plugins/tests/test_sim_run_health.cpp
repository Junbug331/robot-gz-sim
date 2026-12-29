#include <gazebo_sim_policy/SimRunHealth.h>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(SimRunHealthTest, CleanFastForwardRunPrintsOkAndExcludesPausedTime)
{
    SimRunHealthConfig cfg{};
    cfg.target_rtf = 2.0;
    SimRunHealthTracker tr(cfg);

    // Paused for 5 s of wall time before start -> must not trigger stall or RTF shortfall.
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

    // Mid-run explicit pause of 3 s wall time -> must not trigger stall or RTF shortfall.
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

TEST(SimRunHealthTest, SlowRtfDroppedScanOrSteadyStallTriggersVoid)
{
    SimRunHealthConfig cfg{};
    cfg.target_rtf = 2.0;
    SimRunHealthTracker tr(cfg);

    // Run at only 1.2x (< 0.90 * 2.0 = 1.8x), drop 1 LiDAR scan, and inject a 0.75 s steady stall.
    int64_t sim_ns  = 10'000'000LL;
    int64_t wall_ns = 1'000'000'000LL;
    for (int i = 0; i < 3000; ++i)
    {
        if (i == 2000) wall_ns += 750'000'000LL;  // 0.75 s steady stall at sim 4.0 s
        tr.onClockTick(sim_ns, wall_ns);
        if (i % 50 == 0 && i != 1000 && i != 1050) tr.onLidarScan(0u, sim_ns, 0.10);
        sim_ns += 2'000'000LL;
        wall_ns += 1'666'667LL;  // 1.2x
    }

    const auto rep = tr.evaluate();
    EXPECT_FALSE(rep.ok);
    EXPECT_NE(rep.reasons.find("rtf_below_target"), std::string::npos);
    EXPECT_NE(rep.reasons.find("lidar_dropped"), std::string::npos);
    EXPECT_NE(rep.reasons.find("steady_clock_stall"), std::string::npos);
    EXPECT_NE(rep.formatLine().find("SIM_RUN_HEALTH: VOID "), std::string::npos);
}

TEST(SimRunHealthTest, StartupShaderStallIsSeparatedFromSteadyStall)
{
    SimRunHealthConfig cfg{};
    cfg.target_rtf = 0.0;  // unthrottled max speed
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

}  // namespace
}  // namespace gazebo_sim
