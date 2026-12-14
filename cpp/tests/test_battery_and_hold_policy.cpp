#include "gazebo_sim_policy/BatteryDischargeModel.h"

#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(BatteryDischargeModelTest, DisabledModePreservesExactConstantBusRail)
{
    for (double rail_v : {56.9, 31.62, 48.0})
    {
        BatteryDischargeConfig cfg{};
        cfg.enabled           = false;
        cfg.nominal_voltage_v = rail_v;

        BatteryDischargeModel model(cfg);
        EXPECT_DOUBLE_EQ(model.state().bus_voltage_v, rail_v);
        EXPECT_DOUBLE_EQ(model.state().soc, 1.0);
        EXPECT_FALSE(model.state().undervoltage);

        for (int i = 0; i < 1000; ++i)
        {
            const auto &st = model.step(0.01, 15.0, -15.0, 12.0, 12.0, true);
            EXPECT_DOUBLE_EQ(st.bus_voltage_v, rail_v);
            EXPECT_DOUBLE_EQ(st.current_a, 0.0);
            EXPECT_DOUBLE_EQ(st.soc, 1.0);
            EXPECT_FALSE(st.undervoltage);
        }
    }
}

TEST(BatteryDischargeModelTest, IntegratesCurrentSagAndOcvDropUnderTractionAndHoldLoad)
{
    BatteryDischargeConfig cfg{};
    cfg.enabled                  = true;
    cfg.nominal_voltage_v        = 56.9;
    cfg.min_voltage_v            = 46.0;
    cfg.capacity_ah              = 40.0;
    cfg.initial_soc              = 1.0;
    cfg.idle_current_a           = 2.0;
    cfg.load_current_per_rad_s   = 0.5;
    cfg.accel_current_per_rad_s2 = 0.2;
    cfg.hold_current_a           = 5.0;
    cfg.internal_resistance_ohm  = 0.05;
    cfg.undervoltage_cutoff_v    = 47.0;

    std::string why;
    ASSERT_TRUE(validateBatteryDischargeConfig(cfg, why)) << why;

    BatteryDischargeModel model(cfg);
    EXPECT_DOUBLE_EQ(model.openCircuitVoltageV(1.0), 56.9);
    EXPECT_DOUBLE_EQ(model.openCircuitVoltageV(0.0), 46.0);
    EXPECT_GT(model.openCircuitVoltageV(0.5), 46.0);
    EXPECT_LT(model.openCircuitVoltageV(0.5), 56.9);

    // 1. Heavy acceleration + cruise draw: I = 2.0 + 0.5*(10+10) + 0.2*(5+5) = 14.0 A.
    const auto &loaded = model.step(1.0, 10.0, 10.0, 5.0, 5.0, false);
    EXPECT_NEAR(loaded.current_a, 14.0, 1e-12);
    EXPECT_NEAR(loaded.discharged_ah, 14.0 / 3600.0, 1e-12);
    EXPECT_NEAR(loaded.soc, 1.0 - (14.0 / 3600.0) / 40.0, 1e-12);
    // Voltage sag = I * R_int = 14.0 * 0.05 = 0.70 V below OCV.
    EXPECT_NEAR(loaded.ocv_v - loaded.bus_voltage_v, 0.70, 1e-9);
    EXPECT_LT(loaded.bus_voltage_v, 56.25);
    EXPECT_FALSE(loaded.undervoltage);

    // 2. Dropping to idle rebounds terminal voltage toward OCV (only idle sag = 2.0 * 0.05 = 0.10 V).
    const double v_under_load = loaded.bus_voltage_v;
    const auto  &idle         = model.step(1.0, 0.0, 0.0, 0.0, 0.0, false);
    EXPECT_NEAR(idle.current_a, 2.0, 1e-12);
    EXPECT_NEAR(idle.ocv_v - idle.bus_voltage_v, 0.10, 1e-9);
    EXPECT_GT(idle.bus_voltage_v, v_under_load + 0.55);

    // 3. Dock standstill hold draws idle + hold_current_a = 7.0 A -> 0.35 V sag.
    const auto &holding = model.step(1.0, 0.0, 0.0, 0.0, 0.0, true);
    EXPECT_NEAR(holding.current_a, 7.0, 1e-12);
    EXPECT_NEAR(holding.ocv_v - holding.bus_voltage_v, 0.35, 1e-9);
    EXPECT_GT(holding.discharged_wh, 0.0);
}

TEST(BatteryDischargeModelTest, UndervoltageCutoffTripsUnderHeavyDepletionOrSag)
{
    BatteryDischargeConfig cfg{};
    cfg.enabled                 = true;
    cfg.nominal_voltage_v       = 48.0;
    cfg.min_voltage_v           = 40.0;
    cfg.capacity_ah             = 1.0;  // Small test pack for fast depletion
    cfg.initial_soc             = 0.15;
    cfg.idle_current_a          = 10.0;
    cfg.internal_resistance_ohm = 0.10;
    cfg.undervoltage_cutoff_v   = 42.0;

    BatteryDischargeModel model(cfg);
    // Run until pack depletes past undervoltage threshold.
    for (int i = 0; i < 60; ++i)
    {
        model.step(1.0, 0.0, 0.0, 0.0, 0.0, false);
    }
    EXPECT_LT(model.state().bus_voltage_v, 42.0);
    EXPECT_TRUE(model.state().undervoltage);
    EXPECT_GE(model.state().soc, 0.0);
}

TEST(BatteryDischargeModelTest, ValidationRejectsInvalidParameters)
{
    auto checkBad = [](auto mutate) {
        BatteryDischargeConfig c{};
        c.enabled = true;
        mutate(c);
        std::string reason;
        EXPECT_FALSE(validateBatteryDischargeConfig(c, reason));
        EXPECT_FALSE(reason.empty());
    };
    checkBad([](auto &c) { c.nominal_voltage_v = 0.0; });
    checkBad([](auto &c) { c.min_voltage_v = c.nominal_voltage_v; });
    checkBad([](auto &c) { c.capacity_ah = -10.0; });
    checkBad([](auto &c) { c.initial_soc = 1.2; });
    checkBad([](auto &c) { c.idle_current_a = -0.1; });
    checkBad([](auto &c) { c.load_current_per_rad_s = std::numeric_limits<double>::quiet_NaN(); });
    checkBad([](auto &c) { c.internal_resistance_ohm = -0.01; });
}

TEST(StandstillHoldControllerTest, EngagesAtZeroVelocityResistsDisturbanceAndClampsTorque)
{
    StandstillHoldConfig cfg{};
    cfg.hold_torque_nm         = 12.0;
    cfg.engage_max_speed_rad_s = 0.45;
    cfg.hold_kp_nm_per_rad     = 100.0;
    cfg.hold_kd_nm_s_per_rad   = 10.0;
    cfg.hold_current_a         = 5.0;

    std::string why;
    ASSERT_TRUE(validateStandstillHoldConfig(cfg, why)) << why;

    StandstillHoldController ctrl(cfg);

    // Moving faster than engage_max_speed_rad_s -> does not lock prematurely even on zero command.
    auto out = ctrl.step(/*enabled=*/true, 0.0, 0.0, 0.05, 1.0, 2.0, 1.2, 1.2);
    EXPECT_FALSE(out.engaged);
    EXPECT_DOUBLE_EQ(out.left_torque_nm, 0.0);

    // Once settled below engage_max_speed_rad_s -> locks rotor at (1.5, 2.5).
    out = ctrl.step(true, 0.0, 0.0, 0.05, 1.5, 2.5, 0.1, -0.1);
    EXPECT_TRUE(out.engaged);
    EXPECT_DOUBLE_EQ(ctrl.lockPosLeftRad(), 1.5);
    EXPECT_DOUBLE_EQ(ctrl.lockPosRightRad(), 2.5);
    EXPECT_DOUBLE_EQ(out.hold_current_a, 5.0);

    // External slope/push moves wheels forward by +0.05 rad at +0.10 rad/s -> restoring torque opposes motion.
    // raw = 100 * (-0.05) - 10 * (0.10) = -6.0 N*m (within +-12.0 N*m).
    out = ctrl.step(true, 0.0, 0.0, 0.05, 1.55, 2.55, 0.10, 0.10);
    EXPECT_TRUE(out.engaged);
    EXPECT_NEAR(out.left_torque_nm, -6.0, 1e-9);
    EXPECT_NEAR(out.right_torque_nm, -6.0, 1e-9);

    // Large push (+0.5 rad displacement) saturates cleanly at -hold_torque_nm (-12.0 N*m).
    out = ctrl.step(true, 0.0, 0.0, 0.05, 2.0, 2.0, 0.0, 0.0);
    EXPECT_TRUE(out.engaged);
    EXPECT_DOUBLE_EQ(out.left_torque_nm, -12.0);
    EXPECT_DOUBLE_EQ(out.right_torque_nm, +12.0);

    // Non-zero velocity command disengages immediately.
    out = ctrl.step(true, 2.0, 2.0, 0.05, 1.5, 2.5, 0.0, 0.0);
    EXPECT_FALSE(out.engaged);
    EXPECT_FALSE(ctrl.engaged());
    EXPECT_DOUBLE_EQ(out.left_torque_nm, 0.0);
    EXPECT_DOUBLE_EQ(out.hold_current_a, 0.0);

    // Disabled drive never holds.
    out = ctrl.step(false, 0.0, 0.0, 0.05, 1.5, 2.5, 0.0, 0.0, /*explicit_hold_override=*/true);
    EXPECT_FALSE(out.engaged);
}

TEST(WheelFaultParserTest, PreservesLegacyFormatAndPropagatesNativeFaultsSeparatelyFromDiagMask)
{
    WheelFaultCommand cmd;
    std::string       why;

    // Legacy 4-token format: unchanged semantics, native_fault_mask == 0.
    ASSERT_TRUE(parseWheelFaultCommand("3.5 1 0 10.0", cmd, why)) << why;
    EXPECT_FALSE(cmd.native_only);
    EXPECT_DOUBLE_EQ(cmd.slip_multiplier, 3.5);
    EXPECT_TRUE(cmd.encoder_dropout);
    EXPECT_FALSE(cmd.stream_silence);
    EXPECT_DOUBLE_EQ(cmd.duration_s, 10.0);
    EXPECT_EQ(cmd.native_fault_mask, 0u);

    // Extended 5-token format with named native fault.
    ASSERT_TRUE(parseWheelFaultCommand("1.0 0 0 5.0 overcurrent", cmd, why)) << why;
    EXPECT_FALSE(cmd.native_only);
    EXPECT_EQ(cmd.native_fault_mask, kNativeFaultOvercurrentBit);
    EXPECT_EQ(cmd.native_fault_mask & kSimDiagFaultMask, 0u);

    // Native-only shorthand with combined named faults.
    ASSERT_TRUE(parseWheelFaultCommand("native overtemp|stall 2.5", cmd, why)) << why;
    EXPECT_TRUE(cmd.native_only);
    EXPECT_DOUBLE_EQ(cmd.duration_s, 2.5);
    EXPECT_EQ(cmd.native_fault_mask, kNativeFaultOvertempBit | kNativeFaultStallBit);
    EXPECT_EQ(cmd.native_fault_mask & kSimDiagFaultMask, 0u);

    // Explicit hex mask strictly above 0x3.
    ASSERT_TRUE(parseWheelFaultCommand("native 0x0014 0", cmd, why)) << why;
    EXPECT_TRUE(cmd.native_only);
    EXPECT_EQ(cmd.native_fault_mask, 0x0014u);

    // Clear command resets native fault mask to 0.
    ASSERT_TRUE(parseWheelFaultCommand("native clear 0", cmd, why)) << why;
    EXPECT_TRUE(cmd.native_only);
    EXPECT_EQ(cmd.native_fault_mask, 0u);

    // Colliding with kSimDiagFaultMask (0x1, 0x2, 0x3, 0x5) is refused.
    for (const char *bad : {"native 0x01 1.0", "native 0x02 1.0", "native 0x03 1.0", "native 0x05 1.0",
                            "1.0 0 0 5.0 0x01", "native unknown_fault 1.0", "1.0 0 0 1e12"})
    {
        std::string err;
        EXPECT_FALSE(parseWheelFaultCommand(bad, cmd, err)) << "should refuse: " << bad;
        EXPECT_FALSE(err.empty()) << bad;
    }
}

}  // namespace
}  // namespace gazebo_sim
