#include "gazebo_sim_policy/SimRateScaler.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(SimRateScalerTest, UnitRateIsBitIdenticalAcrossAllSensors)
{
    const std::array<double, 3> gyro{0.123456789, -0.987654321, 0.5};
    const std::array<double, 3> accel{0.42, -1.17, 9.812345};
    const std::array<double, 4> quat{0.1, -0.2, 0.3, 0.92736185};

    const auto g_out = scaleGyroForHostClock(gyro, 1.0);
    EXPECT_DOUBLE_EQ(g_out[0], gyro[0]);
    EXPECT_DOUBLE_EQ(g_out[1], gyro[1]);
    EXPECT_DOUBLE_EQ(g_out[2], gyro[2]);

    const auto a_out = scaleAccelForHostClock(accel, quat, true, 1.0);
    EXPECT_DOUBLE_EQ(a_out[0], accel[0]);
    EXPECT_DOUBLE_EQ(a_out[1], accel[1]);
    EXPECT_DOUBLE_EQ(a_out[2], accel[2]);

    EXPECT_DOUBLE_EQ(scaleWheelVelForHostClock(12.3456789, 1.0), 12.3456789);
    EXPECT_EQ(scaleScanDurationNsForHostClock(66666667LL, 1.0), 66666667LL);

    std::vector<int32_t> offs{0, 82, 165, 49938, 66584};
    const auto           orig = offs;
    scaleBeamTimeOffsetsUsForHostClock(offs, 1.0);
    EXPECT_EQ(offs, orig);
}

TEST(SimRateScalerTest, ConstantTurnAt070RtfIntegratesWithinHalfPercent)
{
    // Gate 1 (SIM_CLOCK_DECISION.md): constant 0.5 rad/s turn at r = 0.70 for 10 s sim time.
    // Unscaled gyro integrated over host time yields 5.0 / 0.70 = 7.143 rad (+42.86% error).
    // Scaled gyro must stay within 0.5% of true 5.0 rad.
    SimRateEstimator est;
    constexpr double kTrueOmega   = 0.5;
    constexpr double kRtf         = 0.70;
    constexpr double kSimDuration = 10.0;
    constexpr int    kSteps       = 1000;  // 100 Hz sim samples
    const int64_t    dt_sim_ns    = 10000000LL;
    const int64_t    dt_host_ns   = static_cast<int64_t>(std::llround(static_cast<double>(dt_sim_ns) / kRtf));

    int64_t sim_ns  = 1000000000LL;
    int64_t host_ns = 10000000000LL;
    // Warm up estimator for 150 ms before turn starts (as in live sim boot).
    for (int i = 0; i < 15; ++i)
    {
        est.update(sim_ns, host_ns);
        sim_ns += dt_sim_ns;
        host_ns += dt_host_ns;
    }

    double integrated_scaled_rad   = 0.0;
    double integrated_unscaled_rad = 0.0;
    for (int i = 0; i < kSteps; ++i)
    {
        const auto u         = est.update(sim_ns, host_ns);
        const auto g_scaled  = scaleGyroForHostClock({0.0, 0.0, kTrueOmega}, u.rate);
        const double dt_host = static_cast<double>(dt_host_ns) * 1e-9;
        integrated_scaled_rad += g_scaled[2] * dt_host;
        integrated_unscaled_rad += kTrueOmega * dt_host;
        sim_ns += dt_sim_ns;
        host_ns += dt_host_ns;
    }

    const double true_angle = kTrueOmega * kSimDuration;
    const double unscaled_rel_err = std::abs(integrated_unscaled_rad - true_angle) / true_angle;
    const double scaled_rel_err   = std::abs(integrated_scaled_rad - true_angle) / true_angle;
    EXPECT_GT(unscaled_rel_err, 0.40);
    EXPECT_LT(scaled_rel_err, 0.005);
}

TEST(SimRateScalerTest, SteppingRate10To07To10DuringTurnEndsWithinOneDegree)
{
    // Gate 2 (SIM_CLOCK_DECISION.md): r steps 1.0 -> 0.7 -> 1.0 during a single turn; end heading within 1 deg.
    SimRateEstimator est;
    constexpr double kTrueOmega = 0.5;
    const int64_t    dt_sim_ns  = 10000000LL;  // 100 Hz sim

    int64_t sim_ns  = 1000000000LL;
    int64_t host_ns = 20000000000LL;
    // Pre-warm at r = 1.0.
    for (int i = 0; i < 20; ++i)
    {
        est.update(sim_ns, host_ns);
        sim_ns += dt_sim_ns;
        host_ns += dt_sim_ns;
    }

    double integrated_rad = 0.0;
    double true_rad       = 0.0;
    // 1.5 s at r=1.0, 3.0 s at r=0.7, 1.5 s at r=1.0 (total 6.0 s sim = 3.0 rad = 171.9 deg)
    for (int i = 0; i < 600; ++i)
    {
        const double r_true   = (i >= 150 && i < 450) ? 0.70 : 1.00;
        const int64_t dt_h_ns = static_cast<int64_t>(std::llround(static_cast<double>(dt_sim_ns) / r_true));
        sim_ns += dt_sim_ns;
        host_ns += dt_h_ns;
        const auto   u        = est.update(sim_ns, host_ns);
        const auto   g_scaled = scaleGyroForHostClock({0.0, 0.0, kTrueOmega}, u.rate);
        integrated_rad += g_scaled[2] * (static_cast<double>(dt_h_ns) * 1e-9);
        true_rad += kTrueOmega * (static_cast<double>(dt_sim_ns) * 1e-9);
    }

    const double err_deg = std::abs(integrated_rad - true_rad) * 180.0 / M_PI;
    EXPECT_LT(err_deg, 1.0);
}

TEST(SimRateScalerTest, MissingPausedAndResetClockHoldSafeRateWithSingleLogAndNoNaN)
{
    // Gate 3 (SIM_CLOCK_DECISION.md): missing clock -> 1.0, pause (d_sim=0) -> hold last good + 1 log,
    // backward jump (world reset) -> hold last good + 1 log, never NaN.
    SimRateEstimator est;
    EXPECT_DOUBLE_EQ(est.rate(), 1.0);
    EXPECT_FALSE(est.hasSamples());

    // Drive at r = 0.75 for 200 ms so last_good_r_ settles to 0.75.
    int64_t sim_ns  = 1000000000LL;
    int64_t host_ns = 5000000000LL;
    for (int i = 0; i <= 20; ++i)
    {
        est.update(sim_ns, host_ns);
        sim_ns += 7500000LL;
        host_ns += 10000000LL;
    }
    ASSERT_NEAR(est.rate(), 0.75, 0.01);

    // Pause: sim_ns stays constant while host advances -> logs ONCE, holds 0.75.
    const int64_t paused_sim = sim_ns - 7500000LL;
    const auto    p1         = est.update(paused_sim, host_ns);
    EXPECT_EQ(p1.anomaly, SimRateAnomaly::Paused);
    EXPECT_TRUE(p1.should_log);
    EXPECT_NEAR(p1.rate, 0.75, 0.01);
    EXPECT_TRUE(std::isfinite(p1.rate));

    const auto p2 = est.update(paused_sim, host_ns + 10000000LL);
    EXPECT_EQ(p2.anomaly, SimRateAnomaly::Paused);
    EXPECT_FALSE(p2.should_log);  // One log line per pause episode.
    EXPECT_NEAR(p2.rate, 0.75, 0.01);

    // World reset: sim_ns steps backward -> holds last good r, logs once, no NaN.
    const auto r1 = est.update(100000000LL, host_ns + 20000000LL);
    EXPECT_EQ(r1.anomaly, SimRateAnomaly::ClockReset);
    EXPECT_TRUE(r1.should_log);
    EXPECT_NEAR(r1.rate, 0.75, 0.01);
    EXPECT_TRUE(std::isfinite(r1.rate));

    // Extreme sanitize bounds [0.3, 1.2] and NaN guard.
    EXPECT_DOUBLE_EQ(sanitizeSimRate(std::numeric_limits<double>::quiet_NaN()), 1.0);
    EXPECT_DOUBLE_EQ(sanitizeSimRate(0.0), 1.0);
    EXPECT_DOUBLE_EQ(sanitizeSimRate(0.05), 0.3);
    EXPECT_DOUBLE_EQ(sanitizeSimRate(2.5), 1.2);
}

TEST(SimRateScalerTest, AccelPreservesGravityAndScalesLinearMotionByRateSquared)
{
    constexpr double g = 9.80665;
    // Upright stationary with linear forward accel +2.0 m/s^2 at r = 0.70 -> ax becomes 2.0 * 0.49 = 0.98, az stays g.
    const auto a_upright = scaleAccelForHostClock({2.0, -1.0, g + 0.5}, {0.0, 0.0, 0.0, 1.0}, true, 0.70, g);
    EXPECT_NEAR(a_upright[0], 2.0 * 0.49, 1e-6);
    EXPECT_NEAR(a_upright[1], -1.0 * 0.49, 1e-6);
    EXPECT_NEAR(a_upright[2], g + 0.5 * 0.49, 1e-6);

    // Rolled +90 deg about X: world +Z maps to body +Y, so gravity in body frame is (0, +g, 0).
    // Check stationary rolled IMU: raw accel = (0, +g, 0) must stay (0, +g, 0) at r = 0.70!
    const double                 s45 = std::sqrt(0.5);
    const std::array<double, 4>  world_q_imu_roll90{s45, 0.0, 0.0, s45};
    const auto a_rolled = scaleAccelForHostClock({1.0, g, 0.0}, world_q_imu_roll90, true, 0.70, g);
    EXPECT_NEAR(a_rolled[0], 1.0 * 0.49, 1e-5);
    EXPECT_NEAR(a_rolled[1], g, 1e-5);
    EXPECT_NEAR(a_rolled[2], 0.0, 1e-5);

    // Inverted 180 deg about X (e.g. upside-down WT901): world +Z maps to imu -Z, so gravity is (0, 0, -g).
    const std::array<double, 4> world_q_imu_inv{1.0, 0.0, 0.0, 0.0};
    for (const double r : {0.50, 0.90, 0.92, 0.95, 1.00})
    {
        const auto a_inv = scaleAccelForHostClock({1.2, -0.4, -g + 0.5}, world_q_imu_inv, true, r, g);
        const double r2  = r * r;
        EXPECT_NEAR(a_inv[0], 1.2 * r2, 1e-6);
        EXPECT_NEAR(a_inv[1], -0.4 * r2, 1e-6);
        EXPECT_NEAR(a_inv[2], -g + 0.5 * r2, 1e-6);
    }

    // Raw 6-axis inverted/tilted IMU with orientation_valid=false must NEVER assume +g along +Z.
    const std::array<double, 3> imu_accel_inverted{-0.35, -0.13, -9.48};
    for (const double r : {0.50, 0.90, 0.92, 0.95, 1.00})
    {
        const auto a_no_ori = scaleAccelForHostClock(imu_accel_inverted, {0.0, 0.0, 0.0, 0.0}, false, r, g);
        EXPECT_NEAR(a_no_ori[0], imu_accel_inverted[0], 1e-12);
        EXPECT_NEAR(a_no_ori[1], imu_accel_inverted[1], 1e-12);
        EXPECT_NEAR(a_no_ori[2], imu_accel_inverted[2], 1e-12);
    }
}

TEST(SimRateScalerTest, LidarOffsetsAndDurationScaleInverselyWithRate)
{
    EXPECT_EQ(scaleScanDurationNsForHostClock(50000000LL, 0.70), 71428571LL);
    std::vector<int32_t> offs{0, 7000, 35000, 49000};
    scaleBeamTimeOffsetsUsForHostClock(offs, 0.70);
    EXPECT_EQ(offs[0], 0);
    EXPECT_EQ(offs[1], 10000);
    EXPECT_EQ(offs[2], 50000);
    EXPECT_EQ(offs[3], 70000);
}

TEST(SimRateScalerTest, SpawnRelativeInvertedAndTiltedImuPreservesGravityAcrossRatesAndYawRotation)
{
    constexpr double g = 9.80665;
    // Simulates Gazebo default ImuSensor on trolley_cart (inverted + 2.6 deg tilt):
    // At spawn, Gazebo publishes ref_q_imu = (0,0,0,1) while raw physical accel is (-0.3474, -0.2779, -9.7966).
    const std::array<double, 3> spawn_g_imu{-0.3474, -0.2779, -9.79655};
    const double                s_norm = std::sqrt(spawn_g_imu[0] * spawn_g_imu[0] +
                                                   spawn_g_imu[1] * spawn_g_imu[1] +
                                                   spawn_g_imu[2] * spawn_g_imu[2]);
    const std::array<double, 3> exact_g_imu{
        spawn_g_imu[0] * (g / s_norm), spawn_g_imu[1] * (g / s_norm), spawn_g_imu[2] * (g / s_norm)};

    RefGravityLockState         ref_state{};
    const std::array<double, 4> q_identity{0.0, 0.0, 0.0, 1.0};

    // Single stationary tick must NOT lock yet, while still returning the inverted direction.
    std::array<double, 3> locked_g = resolveRefGravityForRateScale(
        exact_g_imu, {0.0, 0.0, 0.0}, q_identity, true, 100000000LL, ref_state, g);
    EXPECT_FALSE(ref_state.locked);
    EXPECT_NEAR(locked_g[0], exact_g_imu[0], 1e-9);
    EXPECT_NEAR(locked_g[1], exact_g_imu[1], 1e-9);
    EXPECT_NEAR(locked_g[2], exact_g_imu[2], 1e-9);

    // Sustained rest over 0.50 s at 100 Hz (51 samples spanning 0.50 s) locks exact reference gravity.
    for (int i = 1; i <= 50; ++i)
    {
        const int64_t t_ns = 100000000LL + static_cast<int64_t>(i) * 10000000LL;
        locked_g = resolveRefGravityForRateScale(exact_g_imu, {0.0, 0.0, 0.0}, q_identity, true, t_ns, ref_state, g);
        if (i < 50) EXPECT_FALSE(ref_state.locked) << "locked too early at i=" << i;
    }
    ASSERT_TRUE(ref_state.locked);
    EXPECT_NEAR(locked_g[0], exact_g_imu[0], 1e-9);
    EXPECT_NEAR(locked_g[1], exact_g_imu[1], 1e-9);
    EXPECT_NEAR(locked_g[2], exact_g_imu[2], 1e-9);

    // At sub-unity sim rates (0.50..0.99), parked inverted accel must have ZERO gravity corruption!
    for (const double r : {0.50, 0.85, 0.95, 0.978, 1.00})
    {
        const auto a_rest = scaleAccelForHostClockWithRefGravity(exact_g_imu, q_identity, true, r, locked_g);
        EXPECT_NEAR(a_rest[0], exact_g_imu[0], 1e-9) << "r=" << r;
        EXPECT_NEAR(a_rest[1], exact_g_imu[1], 1e-9) << "r=" << r;
        EXPECT_NEAR(a_rest[2], exact_g_imu[2], 1e-9) << "r=" << r;
    }

    // After robot rotates +90 deg in yaw around world Z (which is -90 deg in inverted IMU Z,
    // wait: q_rel = world_q_init^{-1} * Rz(+pi/2) * world_q_init; test an arbitrary 3D delta rotation q_rel):
    const double                ang = 0.7;
    const std::array<double, 4> q_rel{0.0, std::sin(0.5 * ang), 0.0, std::cos(0.5 * ang)};
    const std::array<double, 4> q_rel_inv{-q_rel[0], -q_rel[1], -q_rel[2], q_rel[3]};
    const auto                  g_rot_imu = rotateVecByUnitQuat(q_rel_inv, exact_g_imu);
    const std::array<double, 3> a_lin_imu{0.8, -0.4, 0.2};
    const std::array<double, 3> a_total_imu{
        g_rot_imu[0] + a_lin_imu[0], g_rot_imu[1] + a_lin_imu[1], g_rot_imu[2] + a_lin_imu[2]};
    const double r  = 0.80;
    const double r2 = r * r;
    const auto   a_scaled = scaleAccelForHostClockWithRefGravity(a_total_imu, q_rel, true, r, locked_g);
    EXPECT_NEAR(a_scaled[0], g_rot_imu[0] + a_lin_imu[0] * r2, 1e-6);
    EXPECT_NEAR(a_scaled[1], g_rot_imu[1] + a_lin_imu[1] * r2, 1e-6);
    EXPECT_NEAR(a_scaled[2], g_rot_imu[2] + a_lin_imu[2] * r2, 1e-6);
}

TEST(SimRateScalerTest, SpawnSettlingSidewaysImpulseDoesNotLockAndLevelRobotReadsLevelAtSubUnityRate)
{
    constexpr double            g = 9.80665;
    const std::array<double, 4> q_level{0.0, 0.0, 0.0, 1.0};
    const std::array<double, 3> zero_gyro{0.0, 0.0, 0.0};
    const std::array<double, 3> level_accel{0.0, 0.0, g};

    // Reproduce tb3_pi_omx spawn-settling bug: first sample has sideways impulse (1.70, 0.0, 9.66)
    // with gyro = 0 and norm = sqrt(1.70^2 + 9.66^2) = 9.8085 ~= g (passes | ||a|| - g | < 0.15!).
    // Must NOT lock this tilted vector, and a level robot at rate 0.95 (and 0.48) must read level.
    RefGravityLockState         ref_state{};
    const std::array<double, 3> impulse_accel{1.70, 0.0, 9.66};
    const auto g0 = resolveRefGravityForRateScale(impulse_accel, zero_gyro, q_level, true, 10000000LL, ref_state, g);
    EXPECT_FALSE(ref_state.locked);
    EXPECT_NEAR(g0[0], 0.0, 1e-12);
    EXPECT_NEAR(g0[1], 0.0, 1e-12);
    EXPECT_NEAR(g0[2], g, 1e-12);

    // Even if settling decays over 0.25 s (exceeding 0.05 m/s^2 spread), it must not lock a tilted vector.
    int64_t t_ns = 20000000LL;
    for (int i = 1; i <= 25; ++i)
    {
        const double ax = 1.70 * (1.0 - static_cast<double>(i) / 25.0);
        const double az = std::sqrt(g * g - ax * ax);
        const auto   gi = resolveRefGravityForRateScale({ax, 0.0, az}, zero_gyro, q_level, true, t_ns, ref_state, g);
        EXPECT_FALSE(ref_state.locked);
        EXPECT_NEAR(gi[0], 0.0, 1e-12);
        EXPECT_NEAR(gi[2], g, 1e-12);
        t_ns += 10000000LL;
    }

    // While still unlocked (before 0.5 s of steady rest), level robot at r=0.95 and r=0.48 reads exact level.
    for (int i = 0; i < 40; ++i)
    {
        const auto ref_g = resolveRefGravityForRateScale(level_accel, zero_gyro, q_level, true, t_ns, ref_state, g);
        EXPECT_FALSE(ref_state.locked);
        for (const double r : {0.95, 0.48})
        {
            const auto a_out = scaleAccelForHostClockWithRefGravity(level_accel, q_level, true, r, ref_g);
            EXPECT_NEAR(a_out[0], 0.0, 1e-12) << "r=" << r;
            EXPECT_NEAR(a_out[1], 0.0, 1e-12) << "r=" << r;
            EXPECT_NEAR(a_out[2], g, 1e-12) << "r=" << r;
        }
        t_ns += 10000000LL;
    }

    // Finish the 0.50 s sustained rest -> locks exact (0, 0, g) and stays exact level at r=0.95 and r=0.48.
    std::array<double, 3> ref_g_final{0.0, 0.0, g};
    for (int i = 0; i < 15; ++i)
    {
        ref_g_final = resolveRefGravityForRateScale(level_accel, zero_gyro, q_level, true, t_ns, ref_state, g);
        t_ns += 10000000LL;
    }
    ASSERT_TRUE(ref_state.locked);
    EXPECT_NEAR(ref_g_final[0], 0.0, 1e-12);
    EXPECT_NEAR(ref_g_final[1], 0.0, 1e-12);
    EXPECT_NEAR(ref_g_final[2], g, 1e-12);

    for (const double r : {0.95, 0.48})
    {
        const auto   a_out    = scaleAccelForHostClockWithRefGravity(level_accel, q_level, true, r, ref_g_final);
        const double tilt_deg = std::atan2(std::hypot(a_out[0], a_out[1]), a_out[2]) * 180.0 / M_PI;
        EXPECT_NEAR(a_out[0], 0.0, 1e-12) << "r=" << r;
        EXPECT_NEAR(a_out[1], 0.0, 1e-12) << "r=" << r;
        EXPECT_NEAR(a_out[2], g, 1e-12) << "r=" << r;
        EXPECT_NEAR(tilt_deg, 0.0, 1e-9) << "r=" << r;
    }

    // If a robot is never still (oscillating >= 0.06 m/s^2 on X), it never locks and keeps default (0, 0, g).
    RefGravityLockState never_still{};
    for (int i = 0; i < 100; ++i)
    {
        const double ax  = (i % 2 == 0) ? 0.04 : -0.04;  // peak-to-peak 0.08 > 0.05 m/s^2
        const double az  = std::sqrt(g * g - ax * ax);
        const auto   ref = resolveRefGravityForRateScale(
            {ax, 0.0, az}, zero_gyro, q_level, true, 100000000LL + i * 10000000LL, never_still, g);
        EXPECT_FALSE(never_still.locked);
        EXPECT_NEAR(ref[0], 0.0, 1e-12);
        EXPECT_NEAR(ref[2], g, 1e-12);
    }
}

}  // namespace
}  // namespace gazebo_sim
