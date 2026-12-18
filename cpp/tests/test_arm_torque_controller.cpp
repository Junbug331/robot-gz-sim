// Unit tests for ArmJointTorqueController (effort-clamped PID joint torque servo with anti-windup).

#include "gazebo_sim_policy/ArmJointTorqueController.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace gazebo_sim
{
namespace
{

ArmJointTorqueConfig makeOmxConfig()
{
    ArmJointTorqueConfig cfg{};
    cfg.kp            = {14.0, 22.0, 16.0, 8.0};
    cfg.kd            = {0.50, 1.10, 0.50, 0.20};
    cfg.ki            = {40.0, 65.0, 48.0, 24.0};
    cfg.max_effort_nm = {4.1, 4.1, 4.1, 4.1};
    return cfg;
}

TEST(ArmJointTorqueControllerTest, RejectsInvalidConfigs)
{
    ArmJointTorqueController ctrl;
    std::string              why;

    ArmJointTorqueConfig empty_cfg{};
    EXPECT_FALSE(ctrl.configure(empty_cfg, why));

    ArmJointTorqueConfig mismatch = makeOmxConfig();
    mismatch.ki.pop_back();
    EXPECT_FALSE(ctrl.configure(mismatch, why));

    ArmJointTorqueConfig neg_gain = makeOmxConfig();
    neg_gain.kp[1]                = -1.0;
    EXPECT_FALSE(ctrl.configure(neg_gain, why));

    ArmJointTorqueConfig zero_effort = makeOmxConfig();
    zero_effort.max_effort_nm[0]     = 0.0;
    EXPECT_FALSE(ctrl.configure(zero_effort, why));

    ArmJointTorqueConfig bad_clamp = makeOmxConfig();
    bad_clamp.integrator_clamp_fraction = 1.2;
    EXPECT_FALSE(ctrl.configure(bad_clamp, why));

    EXPECT_FALSE(ctrl.configured());
}

TEST(ArmJointTorqueControllerTest, HoldsGravityWithoutDroopAndReflectsPayloadDelta)
{
    ArmJointTorqueConfig cfg{};
    cfg.kp            = {22.0};
    cfg.kd            = {1.10};
    cfg.ki            = {65.0};
    cfg.max_effort_nm = {4.1};

    ArmJointTorqueController ctrl;
    std::string              why;
    ASSERT_TRUE(ctrl.configure(cfg, why)) << why;

    // 1-DOF arm link plant with constant gravity disturbance + payload increment.
    const double I_eff   = 0.045;
    const double damping = 0.20;
    const double dt      = 0.001;
    double       q       = 0.0;
    double       qd      = 0.0;
    const double q_ref   = 0.0;

    std::vector<double> tau;
    auto run_steps = [&](double tau_gravity_nm, int steps) {
        for (int k = 0; k < steps; ++k)
        {
            ctrl.step(dt, {q_ref}, {0.0}, {q}, {qd}, tau);
            const double qdd = (tau[0] - tau_gravity_nm - damping * qd) / I_eff;
            qd += qdd * dt;
            q += qd * dt;
        }
        return tau[0];
    };

    const double tau_empty = run_steps(1.05, 1500);
    EXPECT_NEAR(q, q_ref, 2e-3);
    EXPECT_NEAR(tau_empty, 1.05, 0.03);

    // Adding a 50 g cube at 0.36 m adds ~0.18 N*m gravity load; effort must rise by the payload torque.
    const double tau_loaded = run_steps(1.23, 1500);
    EXPECT_NEAR(q, q_ref, 2e-3);
    EXPECT_NEAR(tau_loaded, 1.23, 0.03);
    EXPECT_GT(tau_loaded - tau_empty, 0.14);
}

TEST(ArmJointTorqueControllerTest, ClampsAtStallTorqueAndPreventsIntegratorWindup)
{
    ArmJointTorqueConfig cfg{};
    cfg.kp            = {22.0};
    cfg.kd            = {1.10};
    cfg.ki            = {65.0};
    cfg.max_effort_nm = {4.1};

    ArmJointTorqueController ctrl;
    std::string              why;
    ASSERT_TRUE(ctrl.configure(cfg, why)) << why;

    // Joint blocked by rigid obstacle: err_q = +0.5 rad -> P alone = 11.0 N*m > 4.1 N*m stall limit.
    std::vector<double> tau;
    for (int k = 0; k < 2000; ++k)
    {
        ctrl.step(0.001, {0.5}, {0.0}, {0.0}, {0.0}, tau);
        ASSERT_EQ(tau.size(), 1u);
        EXPECT_LE(tau[0], 4.1 + 1e-12);
        EXPECT_GE(tau[0], -4.1 - 1e-12);
    }
    EXPECT_NEAR(tau[0], 4.1, 1e-9);
    // Conditional anti-windup must have kept the integrator at 0.0 while saturated!
    EXPECT_NEAR(ctrl.integratorTerms()[0], 0.0, 1e-9);

    // Reversing command immediately produces negative torque without waiting to unwind.
    ctrl.step(0.001, {-0.2}, {0.0}, {0.0}, {0.0}, tau);
    EXPECT_LT(tau[0], -3.5);

    // Reset clears integrator state cleanly.
    ctrl.step(0.001, {0.05}, {0.0}, {0.0}, {0.0}, tau);
    EXPECT_GT(ctrl.integratorTerms()[0], 0.0);
    ctrl.reset();
    EXPECT_NEAR(ctrl.integratorTerms()[0], 0.0, 1e-12);
}

TEST(ArmJointTorqueControllerTest, GuardsNonFiniteInputsAndLargeDt)
{
    ArmJointTorqueController ctrl;
    std::string              why;
    ASSERT_TRUE(ctrl.configure(makeOmxConfig(), why)) << why;

    const double        nan = std::numeric_limits<double>::quiet_NaN();
    std::vector<double> tau;
    ctrl.step(0.001, {0.0, nan, 0.1, 0.0}, {0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}, tau);
    ASSERT_EQ(tau.size(), 4u);
    EXPECT_NEAR(tau[1], 0.0, 1e-12);
    EXPECT_TRUE(std::isfinite(tau[2]));
    EXPECT_GT(tau[2], 0.0);

    // Huge dt hitch is clamped to max_dt_s (0.05 s) and never overflows torque limit.
    ctrl.step(100.0, {0.1, 0.1, 0.1, 0.1}, {0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}, tau);
    for (double t : tau)
    {
        EXPECT_TRUE(std::isfinite(t));
        EXPECT_LE(std::abs(t), 4.1 + 1e-12);
    }
}

}  // namespace
}  // namespace gazebo_sim
