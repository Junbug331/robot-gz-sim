#include "gazebo_sim_policy/MotorCommandDelayLine.h"
#include "gazebo_sim_policy/WheelSpeedTorqueController.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(WheelSpeedTorqueControllerTest, DisabledModeOutputsZeroTorque)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled              = false;
    cfg.kp_nm_per_rad_s      = 4.5;
    cfg.ki_nm_per_rad        = 14.0;
    cfg.max_wheel_torque_nm  = 35.0;
    cfg.drag_bias_left_nm    = 0.25;
    cfg.drag_bias_right_nm   = 0.08;

    WheelSpeedTorqueController ctrl(cfg);
    for (int i = 0; i < 100; ++i)
    {
        const auto out = ctrl.step(true, 10.0, -10.0, 2.0, -2.0, 0.001);
        EXPECT_DOUBLE_EQ(out.left_torque_nm, 0.0);
        EXPECT_DOUBLE_EQ(out.right_torque_nm, 0.0);
        EXPECT_FALSE(out.left_saturated);
        EXPECT_FALSE(out.right_saturated);
        EXPECT_DOUBLE_EQ(ctrl.leftIntegratorNm(), 0.0);
        EXPECT_DOUBLE_EQ(ctrl.rightIntegratorNm(), 0.0);
    }
}

TEST(WheelSpeedTorqueControllerTest, TracksForwardAndReverseSetpointsCrisplyOnSimulatedPlant)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled             = true;
    cfg.kp_nm_per_rad_s     = 4.5;
    cfg.ki_nm_per_rad       = 14.0;
    cfg.max_wheel_torque_nm = 35.0;

    std::string why;
    ASSERT_TRUE(validateWheelTorqueControlConfig(cfg, why)) << why;

    WheelSpeedTorqueController ctrl(cfg);

    // Reflected translational inertia per drive wheel for a ~145 kg AMR with r = 0.050 m.
    constexpr double kWheelJ = 0.184;
    constexpr double kDt     = 0.001;
    double           vl      = 0.0;
    double           vr      = 0.0;

    // 1. Accelerate from rest to +10 rad/s (0.50 m/s) over 1.5 s.
    for (int step = 0; step < 1500; ++step)
    {
        const auto out = ctrl.step(true, 10.0, 10.0, vl, vr, kDt);
        EXPECT_LE(std::abs(out.left_torque_nm), cfg.max_wheel_torque_nm + 1e-12);
        EXPECT_LE(std::abs(out.right_torque_nm), cfg.max_wheel_torque_nm + 1e-12);
        vl += (out.left_torque_nm / kWheelJ) * kDt;
        vr += (out.right_torque_nm / kWheelJ) * kDt;
    }
    EXPECT_NEAR(vl, 10.0, 0.02);
    EXPECT_NEAR(vr, 10.0, 0.02);

    // 2. Reverse cleanly to -10 rad/s (-0.50 m/s) over 1.5 s.
    for (int step = 0; step < 1500; ++step)
    {
        const auto out = ctrl.step(true, -10.0, -10.0, vl, vr, kDt);
        vl += (out.left_torque_nm / kWheelJ) * kDt;
        vr += (out.right_torque_nm / kWheelJ) * kDt;
    }
    EXPECT_NEAR(vl, -10.0, 0.02);
    EXPECT_NEAR(vr, -10.0, 0.02);
}

TEST(WheelSpeedTorqueControllerTest, AsymmetricCasterLoadCausesMomentarySpeedMismatchThenRecovers)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled              = true;
    cfg.kp_nm_per_rad_s      = 4.5;
    cfg.ki_nm_per_rad        = 14.0;
    cfg.max_wheel_torque_nm  = 35.0;
    cfg.drag_bias_left_nm    = 0.25;
    cfg.drag_bias_right_nm   = 0.08;

    WheelSpeedTorqueController ctrl(cfg);

    constexpr double kWheelJ = 0.184;
    constexpr double kDt     = 0.001;
    double           vl      = -10.0;
    double           vr      = -10.0;
    double           peak_dv = 0.0;

    // Apply asymmetric external caster-flip load for 0.6 s while commanding straight reverse (-10 rad/s).
    for (int step = 0; step < 1600; ++step)
    {
        const bool   flipping = step < 600;
        const double load_l   = flipping ? 1.8 : 0.0;  // Opposes negative wheel rotation (positive N*m).
        const double load_r   = flipping ? 0.4 : 0.0;

        const auto out = ctrl.step(true, -10.0, -10.0, vl, vr, kDt);
        vl += ((out.left_torque_nm + load_l) / kWheelJ) * kDt;
        vr += ((out.right_torque_nm + load_r) / kWheelJ) * kDt;
        peak_dv = std::max(peak_dv, std::abs(vr - vl));
    }

    // Momentary wheel-speed mismatch appears in the realistic 0.15..0.55 rad/s band and recovers cleanly.
    EXPECT_GT(peak_dv, 0.15);
    EXPECT_LT(peak_dv, 0.55);
    EXPECT_NEAR(vl, -10.0, 0.02);
    EXPECT_NEAR(vr, -10.0, 0.02);
}

TEST(WheelSpeedTorqueControllerTest, AntiWindupClampsTorqueAndReversesWithoutLag)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled             = true;
    cfg.kp_nm_per_rad_s     = 4.5;
    cfg.ki_nm_per_rad       = 14.0;
    cfg.max_wheel_torque_nm = 25.0;

    WheelSpeedTorqueController ctrl(cfg);

    // Hold rotor locked at 0 while commanding +40 rad/s for 2 s -> proportional alone exceeds 25 N*m.
    for (int step = 0; step < 2000; ++step)
    {
        const auto out = ctrl.step(true, 40.0, -40.0, 0.0, 0.0, 0.001);
        EXPECT_DOUBLE_EQ(out.left_torque_nm, 25.0);
        EXPECT_DOUBLE_EQ(out.right_torque_nm, -25.0);
        EXPECT_TRUE(out.left_saturated);
        EXPECT_TRUE(out.right_saturated);
    }

    // Conditional anti-windup prevented integrator runaway while saturated.
    EXPECT_DOUBLE_EQ(ctrl.leftIntegratorNm(), 0.0);
    EXPECT_DOUBLE_EQ(ctrl.rightIntegratorNm(), 0.0);

    // Immediate reversal must produce opposite-sign torque on the very next tick.
    const auto rev = ctrl.step(true, -5.0, 5.0, 0.0, 0.0, 0.001);
    EXPECT_LT(rev.left_torque_nm, -20.0);
    EXPECT_GT(rev.right_torque_nm, 20.0);
}

TEST(WheelSpeedTorqueControllerTest, PassiveDragOpposesMotionWithoutStandstillCreep)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled              = true;
    cfg.kp_nm_per_rad_s      = 4.5;
    cfg.ki_nm_per_rad        = 0.0;  // Isolate proportional + drag terms.
    cfg.max_wheel_torque_nm  = 35.0;
    cfg.drag_bias_left_nm    = 0.40;
    cfg.drag_bias_right_nm   = 0.10;
    cfg.drag_vel_ramp_rad_s  = 0.20;

    WheelSpeedTorqueController ctrl(cfg);

    // Zero speed + zero command -> exact zero output (no spontaneous creep).
    const auto rest = ctrl.step(true, 0.0, 0.0, 0.0, 0.0, 0.001);
    EXPECT_DOUBLE_EQ(rest.left_torque_nm, 0.0);
    EXPECT_DOUBLE_EQ(rest.right_torque_nm, 0.0);

    // Moving forward at matched speed (err == 0): passive drag subtracts full bias.
    const auto fwd = ctrl.step(true, 5.0, 5.0, 5.0, 5.0, 0.001);
    EXPECT_NEAR(fwd.left_torque_nm, -0.40, 1e-12);
    EXPECT_NEAR(fwd.right_torque_nm, -0.10, 1e-12);

    // Moving backward at matched speed (err == 0): passive drag adds positive resistive torque.
    const auto bwd = ctrl.step(true, -5.0, -5.0, -5.0, -5.0, 0.001);
    EXPECT_NEAR(bwd.left_torque_nm, 0.40, 1e-12);
    EXPECT_NEAR(bwd.right_torque_nm, 0.10, 1e-12);

    // Inside ramp width (|v| = 0.10 = 0.5 * ramp): half drag bias smoothly.
    const auto slow = ctrl.step(true, 0.10, -0.10, 0.10, -0.10, 0.001);
    EXPECT_NEAR(slow.left_torque_nm, -0.20, 1e-12);
    EXPECT_NEAR(slow.right_torque_nm, 0.05, 1e-12);
}

TEST(WheelSpeedTorqueControllerTest, DisabledBrakingClearsIntegratorAtRest)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled             = true;
    cfg.kp_nm_per_rad_s     = 4.5;
    cfg.ki_nm_per_rad       = 14.0;
    cfg.max_wheel_torque_nm = 35.0;
    cfg.idle_stop_vel_rad_s = 0.02;

    WheelSpeedTorqueController ctrl(cfg);

    // Build non-zero integrator while enabled.
    for (int i = 0; i < 100; ++i)
    {
        ctrl.step(true, 2.0, 2.0, 1.5, 1.5, 0.001);
    }
    ASSERT_GT(ctrl.leftIntegratorNm(), 0.5);

    // Disabled with zero target and wheel settled at rest -> clears integrator and emits exact zero torque.
    const auto stopped = ctrl.step(false, 0.0, 0.0, 0.0, 0.0, 0.001);
    EXPECT_DOUBLE_EQ(ctrl.leftIntegratorNm(), 0.0);
    EXPECT_DOUBLE_EQ(ctrl.rightIntegratorNm(), 0.0);
    EXPECT_DOUBLE_EQ(stopped.left_torque_nm, 0.0);
    EXPECT_DOUBLE_EQ(stopped.right_torque_nm, 0.0);
}

TEST(WheelSpeedTorqueControllerTest, EnabledZeroTargetSmoothlyUnwindsLeftoverIntegratorWithoutCreep)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled              = true;
    cfg.kp_nm_per_rad_s      = 16.0;
    cfg.ki_nm_per_rad        = 64.0;
    cfg.max_wheel_torque_nm  = 35.0;
    cfg.drag_bias_left_nm    = 0.12;
    cfg.drag_bias_right_nm   = 0.06;
    cfg.idle_stop_vel_rad_s  = 0.02;

    WheelSpeedTorqueController ctrl(cfg);

    // Build asymmetric integrator while enabled and moving against asymmetric passive drag.
    for (int i = 0; i < 200; ++i)
    {
        ctrl.step(true, 2.0, 2.0, 1.8, 1.9, 0.001);
    }
    ASSERT_GT(ctrl.leftIntegratorNm(), 0.2);
    ASSERT_GT(ctrl.rightIntegratorNm(), 0.1);

    // Armed zero-speed stop on an unloaded plant (J = 0.184 kg*m^2): the overdamped PI loop
    // smoothly unwinds leftover integrator to zero without a torque step or rest creep.
    constexpr double kWheelJ = 0.184;
    constexpr double kDt     = 0.001;
    double           vl      = 0.005;
    double           vr      = -0.005;
    for (int step = 0; step < 2000; ++step)
    {
        const auto out = ctrl.step(true, 0.0, 0.0, vl, vr, kDt);
        vl += (out.left_torque_nm / kWheelJ) * kDt;
        vr += (out.right_torque_nm / kWheelJ) * kDt;
    }
    EXPECT_NEAR(vl, 0.0, 1e-4);
    EXPECT_NEAR(vr, 0.0, 1e-4);
    EXPECT_NEAR(ctrl.leftIntegratorNm(), 0.0, 1e-3);
    EXPECT_NEAR(ctrl.rightIntegratorNm(), 0.0, 1e-3);
}

TEST(WheelSpeedTorqueControllerTest, EnabledZeroTargetHoldsAsymmetricPreloadWithoutStepKick)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled              = true;
    cfg.kp_nm_per_rad_s      = 16.0;
    cfg.ki_nm_per_rad        = 64.0;
    cfg.max_wheel_torque_nm  = 35.0;
    cfg.drag_bias_left_nm    = 0.12;
    cfg.drag_bias_right_nm   = 0.06;
    cfg.idle_stop_vel_rad_s  = 0.02;

    WheelSpeedTorqueController ctrl(cfg);

    // Simulate asymmetric loaded-caster static preload after a 90 deg turn (+1.69 / -1.47 N*m)
    // while commanding armed zero speed (real VESC speed-loop hold during lift lowering).
    constexpr double kWheelJ     = 0.184;
    constexpr double kDt         = 0.001;
    constexpr double kPreloadL   = 1.69;
    constexpr double kPreloadR   = -1.47;
    double           vl          = 0.0;
    double           vr          = 0.0;
    double           prev_tl     = 0.0;
    double           prev_tr     = 0.0;
    double           max_step_tl = 0.0;
    double           max_step_tr = 0.0;
    double           peak_v_hold = 0.0;

    // 1. Settle to static equilibrium against the asymmetric preload (2.0 s).
    for (int step = 0; step < 2000; ++step)
    {
        const auto out = ctrl.step(true, 0.0, 0.0, vl, vr, kDt);
        vl += ((out.left_torque_nm + kPreloadL) / kWheelJ) * kDt;
        vr += ((out.right_torque_nm + kPreloadR) / kWheelJ) * kDt;
        prev_tl = out.left_torque_nm;
        prev_tr = out.right_torque_nm;
    }
    ASSERT_LT(std::abs(vl), cfg.idle_stop_vel_rad_s);
    ASSERT_LT(std::abs(vr), cfg.idle_stop_vel_rad_s);
    ASSERT_NEAR(ctrl.leftIntegratorNm() - cfg.kp_nm_per_rad_s * vl, -kPreloadL, 0.05);
    ASSERT_NEAR(ctrl.rightIntegratorNm() - cfg.kp_nm_per_rad_s * vr, -kPreloadR, 0.05);

    // 2. Hold for 2.0 s while wheels stay inside idle_stop_vel_rad_s (0.02 rad/s), then
    //    smoothly unload over 0.5 s (as the cart transfers onto its floor casters) and
    //    settle for 1.5 s. No sudden integrator drop or velocity kick may occur at any tick.
    for (int step = 0; step < 4000; ++step)
    {
        const double frac   = (step < 2000) ? 1.0 : std::max(0.0, 1.0 - (step - 2000) / 500.0);
        const auto   out    = ctrl.step(true, 0.0, 0.0, vl, vr, kDt);
        max_step_tl         = std::max(max_step_tl, std::abs(out.left_torque_nm - prev_tl));
        max_step_tr         = std::max(max_step_tr, std::abs(out.right_torque_nm - prev_tr));
        prev_tl             = out.left_torque_nm;
        prev_tr             = out.right_torque_nm;
        vl += ((out.left_torque_nm + frac * kPreloadL) / kWheelJ) * kDt;
        vr += ((out.right_torque_nm + frac * kPreloadR) / kWheelJ) * kDt;
        if (step < 2000)
        {
            peak_v_hold = std::max({peak_v_hold, std::abs(vl), std::abs(vr)});
        }
    }
    EXPECT_LT(max_step_tl, 0.01);
    EXPECT_LT(max_step_tr, 0.01);
    EXPECT_LT(peak_v_hold, cfg.idle_stop_vel_rad_s);
    EXPECT_NEAR(vl, 0.0, 1e-3);
    EXPECT_NEAR(vr, 0.0, 1e-3);
    EXPECT_NEAR(ctrl.leftIntegratorNm(), 0.0, 1e-3);
    EXPECT_NEAR(ctrl.rightIntegratorNm(), 0.0, 1e-3);
}

TEST(WheelSpeedTorqueControllerTest, ArmedStandstillBleedsDockingPreloadBeforeLiftAndLeave)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled                     = true;
    cfg.kp_nm_per_rad_s             = 16.0;
    cfg.ki_nm_per_rad               = 64.0;
    cfg.max_wheel_torque_nm         = 35.0;
    cfg.idle_stop_vel_rad_s         = 0.02;
    cfg.standstill_integrator_tau_s = 0.20;

    WheelSpeedTorqueController ctrl(cfg);

    // Build strong asymmetric docking/turn preload while driving (target != 0).
    for (int i = 0; i < 400; ++i)
    {
        ctrl.step(true, 2.0, -2.0, 1.85, -1.90, 0.001);
    }
    ASSERT_GT(ctrl.leftIntegratorNm(), 1.5);
    ASSERT_LT(ctrl.rightIntegratorNm(), -1.0);

    // 1. Hold armed at standstill on a flat floor (static Coulomb friction holds wheels at 0.0)
    //    for 1.0 s (PAD_CHECK dwell), then release friction to 0.05 N*m (deck lifts cart).
    //    Leftover integrator must bleed smoothly to ~0 before lift so 0 encoder ticks occur.
    constexpr double kWheelJ     = 0.184;
    constexpr double kDt         = 0.001;
    double           vl          = 0.0;
    double           vr          = 0.0;
    double           thl         = 0.0;
    double           thr         = 0.0;
    double           thl_lift0   = 0.0;
    double           thr_lift0   = 0.0;
    double           prev_tl     = ctrl.leftIntegratorNm();
    double           prev_tr     = ctrl.rightIntegratorNm();
    double           max_step_nm = 0.0;
    for (int step = 0; step < 3000; ++step)
    {
        const auto   out  = ctrl.step(true, 0.0, 0.0, vl, vr, kDt);
        const double fric = (step < 1000) ? 4.0 : 0.05;
        if (step > 0)
        {
            max_step_nm = std::max({max_step_nm, std::abs(out.left_torque_nm - prev_tl),
                                    std::abs(out.right_torque_nm - prev_tr)});
        }
        prev_tl = out.left_torque_nm;
        prev_tr = out.right_torque_nm;
        auto advance = [&](double u, double &v, double &th) {
            if (std::abs(v) < 1e-6 && std::abs(u) <= fric)
            {
                v = 0.0;
            }
            else
            {
                const double f = std::copysign(fric, (std::abs(v) >= 1e-6) ? v : u);
                v += ((u - f) / kWheelJ) * kDt;
            }
            th += v * kDt;
        };
        advance(out.left_torque_nm, vl, thl);
        advance(out.right_torque_nm, vr, thr);
        if (step == 999)
        {
            thl_lift0 = thl;
            thr_lift0 = thr;
            EXPECT_LT(std::abs(ctrl.leftIntegratorNm()), 0.05);
            EXPECT_LT(std::abs(ctrl.rightIntegratorNm()), 0.05);
        }
    }
    const double dl_ticks = std::abs(thl - thl_lift0) * 887.0 / (2.0 * M_PI);
    const double dr_ticks = std::abs(thr - thr_lift0) * 887.0 / (2.0 * M_PI);
    EXPECT_LT(max_step_nm, 0.05);
    EXPECT_LT(dl_ticks, 0.1);
    EXPECT_LT(dr_ticks, 0.1);
    // After 3.0 s standstill (e.g. lowering -> LEAVE_CART), both integrators are effectively zero.
    EXPECT_NEAR(ctrl.leftIntegratorNm(), 0.0, 1e-4);
    EXPECT_NEAR(ctrl.rightIntegratorNm(), 0.0, 1e-4);
}

TEST(WheelSpeedTorqueControllerTest, LowSpeedTurnCasterBreakawayOvershootStaysBoundedAndTracksFullLoad)
{
    // Critically damped heavy-AMR PI tuning: kp=24, ki=32 (ki/kp=1.33 rad/s), r=0.050 m, wb=0.613 m.
    WheelTorqueControlConfig cfg{};
    cfg.enabled                     = true;
    cfg.kp_nm_per_rad_s             = 24.0;
    cfg.ki_nm_per_rad               = 32.0;
    cfg.max_wheel_torque_nm         = 35.0;
    cfg.drag_bias_left_nm           = 0.12;
    cfg.drag_bias_right_nm          = 0.06;
    cfg.drag_vel_ramp_rad_s         = 0.20;
    cfg.idle_stop_vel_rad_s         = 0.02;
    cfg.standstill_integrator_tau_s = 0.20;

    std::string why;
    ASSERT_TRUE(validateWheelTorqueControlConfig(cfg, why)) << why;

    constexpr double kWheelRadiusM = 0.050;
    constexpr double kWheelbaseM   = 0.613;
    constexpr double kJointDamp    = 0.05;
    constexpr double kDt           = 0.001;
    constexpr double kTargetW      = 0.613;  // +-0.613 rad/s -> 0.100 rad/s robot yaw rate.

    auto advanceWheel = [&](double u, double drag_nm, double j_eff, double &v) {
        if (std::abs(v) < 1e-6 && std::abs(u) <= drag_nm)
        {
            v = 0.0;
            return;
        }
        const double f = std::copysign(drag_nm, (std::abs(v) >= 1e-6) ? v : u);
        v += ((u - f - kJointDamp * v) / j_eff) * kDt;
    };

    // 1. Swivel-caster breakaway drag step (stiction 20 N*m for 60 ms -> 0.35 N*m rolling drag)
    //    across unloaded (0.388 kg*m^2) and 250 kg loaded (1.030 kg*m^2) rotational inertias.
    for (double j_turn : {0.388, 1.030})
    {
        const double zeta = (cfg.kp_nm_per_rad_s + kJointDamp) / (2.0 * std::sqrt(j_turn * cfg.ki_nm_per_rad));
        EXPECT_GE(zeta, 0.9);

        WheelSpeedTorqueController ctrl(cfg);
        double                     vl       = 0.0;
        double                     vr       = 0.0;
        double                     peak_w   = 0.0;
        double                     peak_yaw = 0.0;
        for (int step = 0; step < 2500; ++step)
        {
            const double drag = (step < 60) ? 20.0 : 0.35;
            const auto   out  = ctrl.step(true, -kTargetW, +kTargetW, vl, vr, kDt);
            advanceWheel(out.left_torque_nm, drag, j_turn, vl);
            advanceWheel(out.right_torque_nm, drag, j_turn, vr);
            peak_w   = std::max({peak_w, std::abs(vl), std::abs(vr)});
            peak_yaw = std::max(peak_yaw, std::abs((vr - vl) * kWheelRadiusM / kWheelbaseM));
        }
        // Overshoot stays < 10% (< 0.674 rad/s wheel, < 0.110 rad/s robot yaw) and settles cleanly.
        EXPECT_LT(peak_w, 0.674);
        EXPECT_LT(peak_yaw, 0.110);
        EXPECT_NEAR(vl, -kTargetW, 0.01 * kTargetW);
        EXPECT_NEAR(vr, +kTargetW, 0.01 * kTargetW);
    }

    // 2. Full 250 kg load steady-state tracking within 1% under sustained 1.5 N*m/wheel rolling drag.
    {
        WheelSpeedTorqueController ctrl(cfg);
        constexpr double           kJTransLoaded = 0.519;
        constexpr double           kCruiseW      = 10.0;
        double                     vl            = 0.0;
        double                     vr            = 0.0;
        for (int step = 0; step < 500; ++step)
        {
            const auto out = ctrl.step(true, kCruiseW, kCruiseW, vl, vr, kDt);
            advanceWheel(out.left_torque_nm, 1.5, kJTransLoaded, vl);
            advanceWheel(out.right_torque_nm, 1.5, kJTransLoaded, vr);
        }
        EXPECT_NEAR(vl, kCruiseW, 0.01 * kCruiseW);
        EXPECT_NEAR(vr, kCruiseW, 0.01 * kCruiseW);
    }
    {
        WheelSpeedTorqueController ctrl(cfg);
        constexpr double           kJTurnLoaded = 1.030;
        double                     vl           = 0.0;
        double                     vr           = 0.0;
        for (int step = 0; step < 2500; ++step)
        {
            const auto out = ctrl.step(true, -kTargetW, +kTargetW, vl, vr, kDt);
            advanceWheel(out.left_torque_nm, 1.5, kJTurnLoaded, vl);
            advanceWheel(out.right_torque_nm, 1.5, kJTurnLoaded, vr);
        }
        EXPECT_NEAR(vl, -kTargetW, 0.01 * kTargetW);
        EXPECT_NEAR(vr, +kTargetW, 0.01 * kTargetW);
    }
}

TEST(WheelSpeedTorqueControllerTest, ValidationAndNonFiniteGuardWork)
{
    auto checkBad = [](auto mutate) {
        WheelTorqueControlConfig c{};
        c.enabled = true;
        mutate(c);
        std::string reason;
        EXPECT_FALSE(validateWheelTorqueControlConfig(c, reason));
        EXPECT_FALSE(reason.empty());
    };
    checkBad([](auto &c) { c.kp_nm_per_rad_s = -1.0; });
    checkBad([](auto &c) { c.ki_nm_per_rad = -0.5; });
    checkBad([](auto &c) { c.max_wheel_torque_nm = 0.0; });
    checkBad([](auto &c) { c.max_wheel_torque_nm = -10.0; });
    checkBad([](auto &c) { c.drag_bias_left_nm = -0.1; });
    checkBad([](auto &c) { c.drag_bias_right_nm = std::numeric_limits<double>::quiet_NaN(); });
    checkBad([](auto &c) { c.drag_vel_ramp_rad_s = 0.0; });
    checkBad([](auto &c) { c.idle_stop_vel_rad_s = -0.01; });
    checkBad([](auto &c) { c.standstill_integrator_tau_s = -0.05; });
    checkBad([](auto &c) { c.standstill_integrator_tau_s = std::numeric_limits<double>::quiet_NaN(); });

    WheelTorqueControlConfig valid{};
    valid.enabled = true;
    WheelSpeedTorqueController ctrl(valid);
    ctrl.step(true, 2.0, 2.0, 1.0, 1.0, 0.001);
    const auto nan_out = ctrl.step(true, std::numeric_limits<double>::quiet_NaN(), 2.0, 1.0, 1.0, 0.001);
    EXPECT_DOUBLE_EQ(nan_out.left_torque_nm, 0.0);
    EXPECT_DOUBLE_EQ(ctrl.leftIntegratorNm(), 0.0);
}

TEST(WheelSpeedTorqueControllerTest, CoastModeAppliesOnlyPassiveDragWhileActiveBrakeAppliesFullPi)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled              = true;
    cfg.kp_nm_per_rad_s      = 24.0;
    cfg.ki_nm_per_rad        = 32.0;
    cfg.max_wheel_torque_nm  = 35.0;
    cfg.drag_bias_left_nm    = 0.12;
    cfg.drag_bias_right_nm   = 0.06;
    cfg.drag_vel_ramp_rad_s  = 0.20;

    WheelSpeedTorqueController ctrl(cfg);

    // Build non-zero integrator while actively driving.
    for (int i = 0; i < 100; ++i)
    {
        ctrl.step(WheelDriveMode::Driven, 10.0, 10.0, 9.0, 9.0, 0.001);
    }
    ASSERT_GT(ctrl.leftIntegratorNm(), 1.0);
    ASSERT_GT(ctrl.rightIntegratorNm(), 1.0);

    // Entering Coast mode while moving at +10 rad/s clears integrator and outputs ONLY passive drag.
    const auto coast_fwd = ctrl.step(WheelDriveMode::Coast, 0.0, 0.0, 10.0, 10.0, 0.001);
    EXPECT_DOUBLE_EQ(ctrl.leftIntegratorNm(), 0.0);
    EXPECT_DOUBLE_EQ(ctrl.rightIntegratorNm(), 0.0);
    EXPECT_NEAR(coast_fwd.left_torque_nm, -0.12, 1e-12);
    EXPECT_NEAR(coast_fwd.right_torque_nm, -0.06, 1e-12);

    // Moving in reverse in Coast mode opposes negative velocity with positive drag only.
    const auto coast_rev = ctrl.step(WheelDriveMode::Coast, 0.0, 0.0, -5.0, -5.0, 0.001);
    EXPECT_NEAR(coast_rev.left_torque_nm, 0.12, 1e-12);
    EXPECT_NEAR(coast_rev.right_torque_nm, 0.06, 1e-12);

    // At standstill in Coast mode, torque is exact zero (zero spontaneous creep).
    const auto coast_rest = ctrl.step(WheelDriveMode::Coast, 0.0, 0.0, 0.0, 0.0, 0.001);
    EXPECT_DOUBLE_EQ(coast_rest.left_torque_nm, 0.0);
    EXPECT_DOUBLE_EQ(coast_rest.right_torque_nm, 0.0);

    // Compare freewheel coast-down vs ActiveBrake from 10 rad/s on J = 0.184 kg*m^2:
    // Coast allows long smooth roll-down; ActiveBrake halts rapidly with full PI braking torque.
    constexpr double kWheelJ = 0.184;
    constexpr double kDt     = 0.001;
    double           v_coast = 10.0;
    double           v_brake = 10.0;
    WheelSpeedTorqueController ctrl_coast(cfg);
    WheelSpeedTorqueController ctrl_brake(cfg);
    for (int step = 0; step < 200; ++step)
    {
        const auto oc = ctrl_coast.step(WheelDriveMode::Coast, 0.0, 0.0, v_coast, v_coast, kDt);
        const auto ob = ctrl_brake.step(WheelDriveMode::ActiveBrake, 0.0, 0.0, v_brake, v_brake, kDt);
        v_coast += (oc.left_torque_nm / kWheelJ) * kDt;
        v_brake += (ob.left_torque_nm / kWheelJ) * kDt;
    }
    EXPECT_GT(v_coast, 9.5) << "freewheel coast should lose little speed over 0.2 s";
    EXPECT_LT(std::abs(v_brake), 0.1) << "active brake should arrest wheel within 0.2 s";

    // Low-inertia TB3 torque-PI plant check (J = 0.001 kg*m^2, kp = 0.15, ki = 0.50, max = 1.4 N*m).
    WheelTorqueControlConfig tb3_cfg{};
    tb3_cfg.enabled             = true;
    tb3_cfg.kp_nm_per_rad_s     = 0.15;
    tb3_cfg.ki_nm_per_rad       = 0.50;
    tb3_cfg.max_wheel_torque_nm = 1.4;
    tb3_cfg.drag_bias_left_nm   = 0.008;
    tb3_cfg.drag_bias_right_nm  = 0.004;
    WheelSpeedTorqueController tb3_ctrl(tb3_cfg);
    double v_tb3_l = 0.0;
    double v_tb3_r = 0.0;
    for (int step = 0; step < 500; ++step)
    {
        const auto out = tb3_ctrl.step(WheelDriveMode::Driven, 5.0, 5.0, v_tb3_l, v_tb3_r, kDt);
        EXPECT_TRUE(std::isfinite(out.left_torque_nm));
        EXPECT_LE(std::abs(out.left_torque_nm), tb3_cfg.max_wheel_torque_nm + 1e-12);
        v_tb3_l += (out.left_torque_nm / 0.001) * kDt;
        v_tb3_r += (out.right_torque_nm / 0.001) * kDt;
    }
    EXPECT_NEAR(v_tb3_l, 5.0, 0.05);
    EXPECT_NEAR(v_tb3_r, 5.0, 0.05);
}

TEST(WheelSpeedTorqueControllerTest, MotorCommandDelayLineBuffersDelaysAndFlushesOnReset)
{
    MotorCommandDelayLine dl;
    dl.configure(0.0);
    DelayedWheelCommand c0{true, false, 10.0, 10.0, 100.0, 100.0};
    auto                out0 = dl.step(1000000LL, c0);
    EXPECT_TRUE(out0.active);
    EXPECT_DOUBLE_EQ(out0.left_vel_rad_s, 10.0);

    // 30 ms transport delay at 1 kHz: command injected at t=10 ms emerges at t=40 ms.
    dl.configure(0.030);
    EXPECT_NEAR(dl.delayS(), 0.030, 1e-9);
    for (int ms = 0; ms < 60; ++ms)
    {
        DelayedWheelCommand in{};
        in.active          = (ms >= 10);
        in.left_vel_rad_s  = (ms >= 10) ? 12.0 : 0.0;
        in.right_vel_rad_s = (ms >= 10) ? 12.0 : 0.0;
        const auto eff     = dl.step(static_cast<int64_t>(ms) * 1000000LL, in);
        if (ms < 40)
        {
            EXPECT_DOUBLE_EQ(eff.left_vel_rad_s, 0.0) << "early release at ms=" << ms;
        }
        else
        {
            EXPECT_DOUBLE_EQ(eff.left_vel_rad_s, 12.0) << "missed release at ms=" << ms;
        }
    }

    // Immediate reset flush clears buffered commands (safety braking path).
    dl.reset();
    DelayedWheelCommand zero{};
    const auto          flushed = dl.step(61000000LL, zero);
    EXPECT_FALSE(flushed.active);
    EXPECT_DOUBLE_EQ(flushed.left_vel_rad_s, 0.0);
}

TEST(WheelSpeedTorqueControllerTest, BackEmfEnvelopeAsymmetricBrakeTorqueCurrentLagAndPiRebound)
{
    WheelTorqueControlConfig cfg{};
    cfg.enabled              = true;
    cfg.kp_nm_per_rad_s      = 4.8;
    cfg.ki_nm_per_rad        = 32.0;
    cfg.max_wheel_torque_nm  = 20.0;
    cfg.max_brake_torque_nm  = 24.0;
    cfg.no_load_wheel_rad_s  = 48.0;
    cfg.tau_current_s        = 0.0;
    cfg.integrator_limit_nm  = 12.0;
    std::string why;
    ASSERT_TRUE(validateWheelTorqueControlConfig(cfg, why)) << why;

    // 1. Back-EMF reduces motoring ceiling at high speed (24 rad/s = 50% of 48 rad/s -> 10 N*m),
    //    while full max_brake_torque_nm (24 N*m) stays available when braking from +24 rad/s.
    WheelSpeedTorqueController ctrl(cfg);
    const auto motoring = ctrl.step(WheelDriveMode::Driven, 35.0, 35.0, 24.0, 24.0, 0.001);
    EXPECT_NEAR(motoring.left_torque_nm, 10.0, 1e-9);
    EXPECT_TRUE(motoring.left_saturated);

    ctrl.resetState();
    const auto braking = ctrl.step(WheelDriveMode::Driven, 0.0, 0.0, 24.0, 24.0, 0.001);
    EXPECT_NEAR(braking.left_torque_nm, -24.0, 1e-9);
    EXPECT_TRUE(braking.left_saturated);

    // 2. Current-loop lag smooths step torque rise without overshoot.
    cfg.tau_current_s = 0.008;
    WheelSpeedTorqueController lag_ctrl(cfg);
    const auto                 t1 = lag_ctrl.step(WheelDriveMode::Driven, 10.0, 10.0, 0.0, 0.0, 0.001);
    const auto                 t2 = lag_ctrl.step(WheelDriveMode::Driven, 10.0, 10.0, 0.0, 0.0, 0.001);
    EXPECT_GT(t1.left_torque_nm, 0.0);
    EXPECT_LT(t1.left_torque_nm, 4.0);
    EXPECT_GT(t2.left_torque_nm, t1.left_torque_nm);

    // 3. Linear 2.0 m/s^2 (23.39 rad/s^2) braking ramp to zero produces measurable physical PI reverse rebound
    //    on trolley linear reflected inertia J_lin = 0.116 kg*m^2 and then settles cleanly back to zero.
    WheelSpeedTorqueController ramp_ctrl(cfg);
    constexpr double           kJLin = 0.116;
    constexpr double           kDt   = 0.001;
    double                     w     = 23.392;  // 2.0 m/s at r = 0.0855 m
    double                     min_w = w;
    for (int ms = 0; ms < 1600; ++ms)
    {
        const double tgt = std::max(0.0, 23.392 - 23.392 * (static_cast<double>(ms) * kDt));
        const auto   out = ramp_ctrl.step(WheelDriveMode::Driven, tgt, tgt, w, w, kDt);
        w += (out.left_torque_nm / kJLin) * kDt;
        if (ms >= 980) min_w = std::min(min_w, w);
    }
    EXPECT_LT(min_w, -0.15) << "expected physical PI reverse rebound when 2 m/s^2 ramp hits zero";
    EXPECT_GT(min_w, -1.50) << "reverse rebound must remain bounded";
    EXPECT_NEAR(w, 0.0, 0.05) << "wheel must settle cleanly back to standstill";

    // 4. Invalid negative / NaN new config fields are rejected.
    auto checkBad = [](auto mutate) {
        WheelTorqueControlConfig c{};
        c.enabled = true;
        mutate(c);
        std::string r;
        EXPECT_FALSE(validateWheelTorqueControlConfig(c, r));
    };
    checkBad([](auto &c) { c.max_brake_torque_nm = -1.0; });
    checkBad([](auto &c) { c.no_load_wheel_rad_s = -5.0; });
    checkBad([](auto &c) { c.tau_current_s = -0.01; });
    checkBad([](auto &c) { c.integrator_limit_nm = std::numeric_limits<double>::quiet_NaN(); });
}

}  // namespace
}  // namespace gazebo_sim
