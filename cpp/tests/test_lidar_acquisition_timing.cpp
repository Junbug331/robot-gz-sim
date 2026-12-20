#include "gazebo_sim_policy/LidarAcquisitionTiming.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

namespace
{

using gazebo_sim::kGzs1HeaderFlagAcquisitionTimeValid;
using gazebo_sim::LidarAcquisitionBounds;
using gazebo_sim::LidarAcquisitionTracker;
using gazebo_sim::RelayLidarTiming;
using gazebo_sim::resolveRelayLidarAcquisitionTiming;
using gazebo_sim::scaleBeamOffsetsUsToAcqSpan;

TEST(LidarAcquisitionTimingTest, BracketsExactSubTickAndRevolutionWrapConservatively)
{
    LidarAcquisitionTracker tr;
    constexpr int64_t       kWall0 = 10'000'000'000LL;  // 10 s steady clock

    // 1 ms physics ticks at 1.0 RTF from sim 1 ms to 70 ms.
    for (int ms = 1; ms <= 67; ++ms)
    {
        const int64_t sim_ns  = ms * 1'000'000LL;
        const int64_t mono_ns = kWall0 + ms * 1'000'000LL;
        tr.onPhysicsTick(sim_ns, mono_ns);
        if (ms == 1) tr.armOrLatchSweepStart(1'000'000LL);
    }

    // Rev 1: start_sim = 1 ms (exact tick match), end_sim = 66.666667 ms completed at tick 67 ms.
    const LidarAcquisitionBounds rev1 = tr.completeSweep(1'000'000LL, 66'666'667LL, kWall0 + 67'000'000LL);
    ASSERT_TRUE(rev1.valid);
    EXPECT_EQ(rev1.acq_start_mono_ns, kWall0 + 1'000'000LL);
    EXPECT_EQ(rev1.acq_end_mono_ns, kWall0 + 67'000'000LL);

    // Rev 2 starts at 66.666667 ms (0.333 ms earlier than current tick 67 ms, strictly inside [66 ms, 67 ms]).
    // Conservative lower bound MUST latch tick 66 ms (strictly <= true beam 0 instant).
    tr.armOrLatchSweepStart(66'666'667LL);
    for (int ms = 68; ms <= 134; ++ms)
    {
        tr.onPhysicsTick(ms * 1'000'000LL, kWall0 + ms * 1'000'000LL);
    }
    const LidarAcquisitionBounds rev2 = tr.completeSweep(66'666'667LL, 133'333'334LL, kWall0 + 134'000'000LL);
    ASSERT_TRUE(rev2.valid);
    EXPECT_EQ(rev2.acq_start_mono_ns, kWall0 + 66'000'000LL);
    EXPECT_EQ(rev2.acq_end_mono_ns, kWall0 + 134'000'000LL);
}

TEST(LidarAcquisitionTimingTest, CapturesMidSweepRateChangeWithoutClockAnchor)
{
    LidarAcquisitionTracker tr;
    int64_t                 wall_ns = 50'000'000'000LL;

    // First half of 50 ms sim sweep runs at RTF 1.0 (1 ms wall / 1 ms sim),
    // second half drops to RTF 0.5 (2 ms wall / 1 ms sim).
    // True wall span = 25 ms + 50 ms = 75 ms, independent of any /clock receipt delay.
    for (int ms = 1; ms <= 51; ++ms)
    {
        const int64_t step_wall = (ms <= 26) ? 1'000'000LL : 2'000'000LL;
        wall_ns += step_wall;
        tr.onPhysicsTick(ms * 1'000'000LL, wall_ns);
        if (ms == 1) tr.armOrLatchSweepStart(1'000'000LL);
    }

    const LidarAcquisitionBounds acq = tr.completeSweep(1'000'000LL, 51'000'000LL, wall_ns);
    ASSERT_TRUE(acq.valid);
    EXPECT_EQ(acq.acq_start_mono_ns, 50'001'000'000LL);
    EXPECT_EQ(acq.acq_end_mono_ns, 50'076'000'000LL);
    EXPECT_EQ(acq.acq_end_mono_ns - acq.acq_start_mono_ns, 75'000'000LL);
}

TEST(LidarAcquisitionTimingTest, PauseResetRewindAndUnbracketedFailClosed)
{
    LidarAcquisitionTracker tr;
    constexpr int64_t       kWall0 = 20'000'000'000LL;

    // 1. Unbracketed start (sweep started at sim 1 ms, first observed tick is sim 5 ms) -> invalid.
    tr.onPhysicsTick(5'000'000LL, kWall0 + 5'000'000LL);
    tr.armOrLatchSweepStart(1'000'000LL);
    const LidarAcquisitionBounds unbracketed = tr.completeSweep(1'000'000LL, 50'000'000LL, kWall0 + 50'000'000LL);
    EXPECT_FALSE(unbracketed.valid);

    // 2. Pause mid-sweep invalidates in-progress sweep, then next unbroken sweep succeeds.
    tr.resetAll();
    for (int ms = 1; ms <= 20; ++ms)
    {
        tr.onPhysicsTick(ms * 1'000'000LL, kWall0 + ms * 1'000'000LL);
        if (ms == 1) tr.armOrLatchSweepStart(1'000'000LL);
    }
    tr.onPauseOrReset(20'000'000LL);
    for (int ms = 21; ms <= 67; ++ms)
    {
        tr.onPhysicsTick(ms * 1'000'000LL, kWall0 + 500'000'000LL + ms * 1'000'000LL);
    }
    const LidarAcquisitionBounds paused = tr.completeSweep(1'000'000LL, 67'000'000LL, kWall0 + 567'000'000LL);
    EXPECT_FALSE(paused.valid);

    // Next unbroken revolution starting after pause succeeds cleanly.
    tr.armOrLatchSweepStart(67'000'000LL);
    for (int ms = 68; ms <= 134; ++ms)
    {
        tr.onPhysicsTick(ms * 1'000'000LL, kWall0 + 500'000'000LL + ms * 1'000'000LL);
    }
    const LidarAcquisitionBounds post_pause =
        tr.completeSweep(67'000'000LL, 134'000'000LL, kWall0 + 634'000'000LL);
    ASSERT_TRUE(post_pause.valid);
    EXPECT_EQ(post_pause.acq_start_mono_ns, kWall0 + 567'000'000LL);
    EXPECT_EQ(post_pause.acq_end_mono_ns, kWall0 + 634'000'000LL);

    // 3. Sim-time rewind mid-sweep invalidates in-progress sweep.
    tr.armOrLatchSweepStart(134'000'000LL);
    tr.onPhysicsTick(2'000'000LL, kWall0 + 700'000'000LL);
    const LidarAcquisitionBounds rewound = tr.completeSweep(134'000'000LL, 200'000'000LL, kWall0 + 700'000'000LL);
    EXPECT_FALSE(rewound.valid);
}

TEST(LidarAcquisitionTimingTest, RelayPreservesPreRelayDelayAndRefusesLegacyClampedOrStale)
{
    constexpr int64_t kStart = 100'000'000'000LL;
    constexpr int64_t kEnd   = 100'066'667'000LL;
    constexpr int64_t kRecv  = 100'106'667'000LL;  // +40 ms pre-relay delay

    // Valid trailer: preserves exact acquisition bounds & pre-relay delay, sets flag 0x0001.
    const RelayLidarTiming ok = resolveRelayLidarAcquisitionTiming(
        true, kStart, kEnd, kRecv, 1'000'000LL, 67'667'000LL, 1.0);
    ASSERT_TRUE(ok.valid);
    EXPECT_EQ(ok.header_flags, kGzs1HeaderFlagAcquisitionTimeValid);
    EXPECT_EQ(ok.scan_start_ns, kStart);
    EXPECT_EQ(ok.scan_end_ns, kEnd);
    EXPECT_EQ(ok.stamp_mono_ns, kEnd);
    EXPECT_EQ(kRecv - ok.scan_end_ns, 40'000'000LL);

    // Legacy SWPT packet (no trailer): falls back with flags = 0 (unknown provenance).
    const RelayLidarTiming legacy = resolveRelayLidarAcquisitionTiming(
        false, 0, 0, kRecv, 1'000'000LL, 67'667'000LL, 1.0);
    EXPECT_FALSE(legacy.valid);
    EXPECT_EQ(legacy.header_flags, 0u);
    EXPECT_EQ(legacy.scan_end_ns, kRecv);
    EXPECT_EQ(legacy.scan_start_ns, kRecv - 66'667'000LL);

    // Future acquisition end (> recv_mono_ns): MUST NOT clamp and claim valid -> flags = 0.
    const RelayLidarTiming future = resolveRelayLidarAcquisitionTiming(
        true, kStart, kRecv + 5'000'000LL, kRecv, 1'000'000LL, 67'667'000LL, 1.0);
    EXPECT_FALSE(future.valid);
    EXPECT_EQ(future.header_flags, 0u);

    // Stale (> 5 s age): fails closed with flags = 0.
    const RelayLidarTiming stale = resolveRelayLidarAcquisitionTiming(
        true, kStart, kEnd, kStart + 6'000'000'000LL, 1'000'000LL, 67'667'000LL, 1.0);
    EXPECT_FALSE(stale.valid);
    EXPECT_EQ(stale.header_flags, 0u);
}

TEST(LidarAcquisitionTimingTest, BeamOffsetScalingFloorsWithinHostSpan)
{
    // Non-integer us span: 75,000,900 ns -> floor max_us = 75,000 us.
    std::vector<int32_t> offsets{0, 25000, 50000};
    scaleBeamOffsetsUsToAcqSpan(offsets, 1'000'000LL, 51'000'000LL, 10'000'000'000LL, 10'075'000'900LL);
    ASSERT_EQ(offsets.size(), 3u);
    EXPECT_EQ(offsets[0], 0);
    EXPECT_EQ(offsets[1], 37500);
    EXPECT_EQ(offsets[2], 75000);
    EXPECT_LE(offsets.back(), (10'075'000'900LL - 10'000'000'000LL) / 1000LL);
}

}  // namespace
