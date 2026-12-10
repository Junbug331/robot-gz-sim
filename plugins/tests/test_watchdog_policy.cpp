// Unit tests pinning shared wheel-command policy: watchdog bounds, negative-age and oversized-step
// staleness, wheel-speed/ramp validation, fault-duration ceiling, wire freshness, rate limiting,
// and internal plugin packet framing.

#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/PluginWireCodec.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <chrono>
#include <gtest/gtest.h>
#include <limits>
#include <string>

namespace
{

using namespace gazebo_sim;

TEST(WheelCommandPolicy, ClampsWireStretchAndTooShortValues)
{
    const auto stretched = clampWatchdogMs(30000u, 400u);
    EXPECT_EQ(stretched.effective_ms, kMaxWatchdogMs);
    EXPECT_EQ(stretched.requested_ms, 30000u);
    EXPECT_TRUE(stretched.clamped);

    const auto too_short = clampWatchdogMs(10u, 400u);
    EXPECT_EQ(too_short.effective_ms, kMinWatchdogMs);
    EXPECT_EQ(too_short.requested_ms, 10u);
    EXPECT_TRUE(too_short.clamped);

    const auto in_range = clampWatchdogMs(250u, 400u);
    EXPECT_EQ(in_range.effective_ms, 250u);
    EXPECT_FALSE(in_range.clamped);

    const auto use_default = clampWatchdogMs(0u, 400u);
    EXPECT_EQ(use_default.effective_ms, 400u);
    EXPECT_FALSE(use_default.clamped);

    const auto clamped_default = clampWatchdogMs(0u, 30000u);
    EXPECT_EQ(clamped_default.effective_ms, kMaxWatchdogMs);
    EXPECT_FALSE(clamped_default.clamped);
}

TEST(WheelCommandPolicy, TreatsNegativeAgeAfterSimTimeRewindAsStale)
{
    EXPECT_FALSE(isWatchdogLive(false, 1000000000LL, 1000000000LL, 400u));
    EXPECT_TRUE(isWatchdogLive(true, 1000000000LL, 1000000000LL, 400u));
    EXPECT_TRUE(isWatchdogLive(true, 1400000000LL, 1000000000LL, 400u));
    EXPECT_FALSE(isWatchdogLive(true, 1400000001LL, 1000000000LL, 400u));

    EXPECT_FALSE(isWatchdogLive(true, 50000000LL, 1000000000LL, 400u));
    EXPECT_FALSE(isWatchdogLive(true, 999999999LL, 1000000000LL, 2000u));
}

TEST(WheelCommandPolicy, FlagsOversizedPhysicsStepAboveLimit)
{
    EXPECT_FALSE(isStepDtOversized(0.001));
    EXPECT_FALSE(isStepDtOversized(0.1));
    EXPECT_TRUE(isStepDtOversized(0.1001));
    EXPECT_TRUE(isStepDtOversized(0.25));
    EXPECT_TRUE(isStepDtOversized(std::numeric_limits<double>::quiet_NaN()));
}

TEST(WheelCommandPolicy, EnforcesMaxWheelSpeedAndNamesFieldAndValueOnRefusal)
{
    std::string why;
    EXPECT_TRUE(validateWheelCmdValues(1u, kMaxWheelSpeedRadS, -kMaxWheelSpeedRadS, 14.0, 18.0,
                                       kMaxWheelSpeedRadS, why))
        << why;

    why.clear();
    EXPECT_FALSE(validateWheelCmdValues(1u, 500.0, 0.0, 1e9, 0.0, kMaxWheelSpeedRadS, why));
    EXPECT_NE(why.find("left_vel_rad_s"), std::string::npos) << why;
    EXPECT_NE(why.find("500"), std::string::npos) << why;

    why.clear();
    EXPECT_FALSE(validateWheelCmdValues(1u, 0.0, -25.01, 0.0, 0.0, 25.0, why));
    EXPECT_NE(why.find("right_vel_rad_s"), std::string::npos) << why;
    EXPECT_NE(why.find("-25.01"), std::string::npos) << why;

    why.clear();
    EXPECT_FALSE(validateWheelCmdValues(1u, 0.0, -(kMaxWheelSpeedRadS + 0.01), 0.0, 0.0, kMaxWheelSpeedRadS, why));
    EXPECT_NE(why.find("right_vel_rad_s"), std::string::npos) << why;
    EXPECT_NE(why.find(formatPolicyDouble(-(kMaxWheelSpeedRadS + 0.01))), std::string::npos) << why;

    why.clear();
    EXPECT_FALSE(validateWheelCmdValues(2u, 0.0, 0.0, 0.0, 0.0, kMaxWheelSpeedRadS, why));
    EXPECT_NE(why.find("enable=2"), std::string::npos) << why;

    why.clear();
    EXPECT_FALSE(validateWheelCmdValues(1u, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0,
                                        kMaxWheelSpeedRadS, why));
    EXPECT_NE(why.find("left_vel_rad_s"), std::string::npos) << why;

    why.clear();
    EXPECT_FALSE(validateWheelCmdValues(1u, 1.0, 1.0, -2.5, 0.0, kMaxWheelSpeedRadS, why));
    EXPECT_NE(why.find("accel_limit_rad_s2=-2.5"), std::string::npos) << why;

    why.clear();
    EXPECT_FALSE(validateWheelCmdValues(1u, 1.0, 1.0, 0.0, -3.5, kMaxWheelSpeedRadS, why));
    EXPECT_NE(why.find("decel_limit_rad_s2=-3.5"), std::string::npos) << why;

    why.clear();
    EXPECT_FALSE(validateWheelCmdValues(1u, kMaxWheelSpeedRadS + 5.0, 0.0, 0.0, 0.0, 1000.0, why));
    EXPECT_NE(why.find("left_vel_rad_s"), std::string::npos) << why;
    EXPECT_NE(why.find(formatPolicyDouble(kMaxWheelSpeedRadS + 5.0)), std::string::npos) << why;
}

TEST(WheelCommandPolicy, ValidatesFaultDurationCeilingAgainstOverflow)
{
    std::string why;
    EXPECT_TRUE(validateFaultDurationS(0.0, why)) << why;
    EXPECT_TRUE(validateFaultDurationS(kMaxFaultDurationS, why)) << why;

    why.clear();
    EXPECT_FALSE(validateFaultDurationS(-0.5, why));
    EXPECT_NE(why.find("duration_s=-0.5"), std::string::npos) << why;

    why.clear();
    EXPECT_FALSE(validateFaultDurationS(std::numeric_limits<double>::infinity(), why));
    EXPECT_NE(why.find("duration_s="), std::string::npos) << why;

    why.clear();
    EXPECT_FALSE(validateFaultDurationS(1e12, why));
    EXPECT_NE(why.find("duration_s="), std::string::npos) << why;
    EXPECT_NE(why.find("86400"), std::string::npos) << why;
}

TEST(WheelCommandPolicy, RefusesStaleOrFutureWireTimestamps)
{
    std::string   why;
    const int64_t now_ns = 5000000000LL;

    const auto fresh = checkWireCommandFreshness(now_ns - 50000000LL, now_ns, 400u, why);
    EXPECT_TRUE(fresh.fresh) << why;
    EXPECT_EQ(fresh.age_ns, 50000000LL);

    const auto at_edge = checkWireCommandFreshness(now_ns - 400000000LL, now_ns, 400u, why);
    EXPECT_TRUE(at_edge.fresh) << why;

    why.clear();
    const auto stale = checkWireCommandFreshness(now_ns - 450000000LL, now_ns, 400u, why);
    EXPECT_FALSE(stale.fresh);
    EXPECT_NE(why.find("age_ms=450"), std::string::npos) << why;
    EXPECT_NE(why.find("watchdog_ms=400"), std::string::npos) << why;

    why.clear();
    const auto zero_stamp = checkWireCommandFreshness(0LL, now_ns, 400u, why);
    EXPECT_FALSE(zero_stamp.fresh);
    EXPECT_NE(why.find("stamp_mono_ns=0"), std::string::npos) << why;

    why.clear();
    const auto future = checkWireCommandFreshness(now_ns + 200000000LL, now_ns, 400u, why);
    EXPECT_FALSE(future.fresh);
    EXPECT_NE(why.find("leads steady clock"), std::string::npos) << why;
}

TEST(WheelCommandPolicy, RateLimiterAdmitsOncePerWindowAndCountsSuppressed)
{
    SteadyRateLimiter limiter(std::chrono::seconds(2));
    const auto        t0 = SteadyRateLimiter::Clock::time_point(std::chrono::seconds(10));

    EXPECT_TRUE(limiter.admit(t0));
    EXPECT_EQ(limiter.takeSuppressedCount(), 0u);
    EXPECT_FALSE(limiter.admit(t0 + std::chrono::milliseconds(500)));
    EXPECT_FALSE(limiter.admit(t0 + std::chrono::milliseconds(1999)));
    EXPECT_TRUE(limiter.admit(t0 + std::chrono::seconds(2)));
    EXPECT_EQ(limiter.takeSuppressedCount(), 2u);
}

TEST(WheelCommandPolicy, PluginWireCodecRoundTripsAndPreservesStamp)
{
    PluginWheelCmdPacket tx;
    tx.enable_byte        = 1u;
    tx.watchdog_ms        = 250u;
    tx.left_vel_rad_s     = 3.5;
    tx.right_vel_rad_s    = -3.5;
    tx.accel_limit_rad_s2 = 14.0;
    tx.decel_limit_rad_s2 = 18.0;
    tx.stamp_mono_ns      = 987654321000LL;

    const std::string    raw = encodePluginWheelCmd(tx);
    PluginWheelCmdPacket rx;
    std::string          why;
    ASSERT_TRUE(decodePluginWheelCmd(raw, rx, why)) << why;
    EXPECT_EQ(rx.enable_byte, tx.enable_byte);
    EXPECT_EQ(rx.watchdog_ms, tx.watchdog_ms);
    EXPECT_DOUBLE_EQ(rx.left_vel_rad_s, tx.left_vel_rad_s);
    EXPECT_DOUBLE_EQ(rx.right_vel_rad_s, tx.right_vel_rad_s);
    EXPECT_EQ(rx.stamp_mono_ns, tx.stamp_mono_ns);

    EXPECT_FALSE(decodePluginWheelCmd("short", rx, why));
    EXPECT_NE(why.find("bytes=5"), std::string::npos) << why;
}

TEST(WheelCommandPolicy, ComputesDerivedPostWatchdogStopBoundForRampLagAndStep)
{
    constexpr double kGenericRigMaxRadS = 25.0;
    // Generic diff-drive rig xacro: 25 rad/s, 18 rad/s^2, tau=0.03 s, dt=0.001 s -> 1.389 + 0.189 = 1.578 s.
    EXPECT_NEAR(computePostWatchdogStopBoundS(kGenericRigMaxRadS, 18.0, 0.03, 0.001), 1.578, 1e-9);
    // Plugin compiled defaults (default_decel_rad_s2=16.0, tau_motor_s=0.04) -> 1.563 + 0.259 = 1.822 s.
    EXPECT_NEAR(computePostWatchdogStopBoundS(kGenericRigMaxRadS, 16.0, 0.04, 0.001), 1.822, 1e-9);
    // Ramp 16 rad/s^2 with rig tau=0.03 s -> 1.563 + 0.186 = 1.749 s.
    EXPECT_NEAR(computePostWatchdogStopBoundS(kGenericRigMaxRadS, 16.0, 0.03, 0.001), 1.749, 1e-9);
    // Coarser 10 ms physics step includes whole-step rounding (1.390 + 0.190 = 1.580 s).
    EXPECT_NEAR(computePostWatchdogStopBoundS(kGenericRigMaxRadS, 18.0, 0.03, 0.010), 1.580, 1e-9);
}

}  // namespace
