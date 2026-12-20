// Unit tests for OpenMANIPULATOR-X 4-DOF FK, SO-ARM101 5-DOF FK, GripperForceController
// (parallel 2-finger & revolute jaw, effort clamping, contact-stall OBJECT_GRASPED latch,
// immediate STOP/DISABLE zero-effort + fresh ENABLE requirement, fault/clear, freshness),
// and PluginGripper{Cmd,State}Packet wire codecs.

#include "gazebo_sim_policy/ArmKinematicsAndEncoderModel.h"
#include "gazebo_sim_policy/GripperForceController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <string>

namespace
{

using namespace gazebo_sim;

constexpr double kPi     = 3.14159265358979323846;
constexpr double kHalfPi = 1.57079632679489661923;
constexpr double kDeg    = kPi / 180.0;

GripperControllerConfig makeOmxGripperCfg()
{
    GripperControllerConfig cfg;
    cfg.kind                  = kPluginGripperKindPrismaticParallel;
    cfg.joint_closed          = -0.010;
    cfg.joint_open            = 0.019;
    cfg.init_joint            = 0.019;
    cfg.has_mimic_joint       = true;
    cfg.mimic_multiplier      = 1.0;
    cfg.min_phys              = 0.020;
    cfg.max_phys              = 0.078;
    cfg.max_speed_joint       = 0.05;
    cfg.max_effort_phys       = 12.0;
    cfg.kp                    = 1000.0;
    cfg.kd                    = 5.0;
    cfg.sync_kp               = 250.0;
    cfg.settling_eps_joint    = 0.0005;
    cfg.moving_vel_eps        = 0.002;
    cfg.stall_pos_err_joint   = 0.0015;
    cfg.stall_vel_eps_joint   = 0.005;
    cfg.stall_min_gap_joint   = 0.0015;
    cfg.stall_effort_fraction = 0.35;
    cfg.stall_debounce_s      = 0.08;
    return cfg;
}

GripperControllerConfig makeSo101GripperCfg()
{
    GripperControllerConfig cfg;
    cfg.kind                  = kPluginGripperKindRevoluteJaw;
    cfg.joint_closed          = -0.1745329;
    cfg.joint_open            = 1.7453293;
    cfg.init_joint            = 1.10;
    cfg.has_mimic_joint       = false;
    cfg.mimic_multiplier      = 1.0;
    cfg.min_phys              = -0.1745329;
    cfg.max_phys              = 1.7453293;
    cfg.max_speed_joint       = 2.0;
    cfg.max_effort_phys       = 2.5;
    cfg.kp                    = 15.0;
    cfg.kd                    = 0.25;
    cfg.sync_kp               = 0.0;
    cfg.settling_eps_joint    = 0.015;
    cfg.moving_vel_eps        = 0.02;
    cfg.stall_pos_err_joint   = 0.04;
    cfg.stall_vel_eps_joint   = 0.06;
    cfg.stall_min_gap_joint   = 0.04;
    cfg.stall_effort_fraction = 0.30;
    cfg.stall_debounce_s      = 0.08;
    return cfg;
}

TEST(Tb3ArmFkTest, OpenManipulatorXZeroAndExtendedPosesMatchUrdfChain)
{
    const auto T0 = computeOmxFkInArmBase({0.0, 0.0, 0.0, 0.0});
    const auto p0 = T0.translation();
    // link1->j1 (0.012,0,0.017) + j2 (0,0,0.0595) + j3 (0.024,0,0.128) + j4 (0.124,0,0) + ee (0.126,0,0)
    EXPECT_NEAR(p0[0], 0.2860, 1e-6);
    EXPECT_NEAR(p0[1], 0.0, 1e-6);
    EXPECT_NEAR(p0[2], 0.2045, 1e-6);

    // Extended forward: q = [0, +pi/2, -pi/2, 0] puts upper arm horizontal (+X) and forearm horizontal (+X).
    // RotY(+pi/2) maps (0.024, 0, 0.128) -> (0.128, 0, -0.024); then RotY(-pi/2) restores orientation -> (0.250, 0, 0).
    const auto Text = computeOmxFkInArmBase({0.0, kHalfPi, -kHalfPi, 0.0});
    const auto pext = Text.translation();
    EXPECT_NEAR(pext[0], 0.012 + 0.128 + 0.124 + 0.126, 1e-6);
    EXPECT_NEAR(pext[1], 0.0, 1e-6);
    EXPECT_NEAR(pext[2], 0.017 + 0.0595 - 0.024, 1e-6);

    // Yaw rotation q1 = +90 deg rotates (x - 0.012) into +Y while preserving Z.
    const auto Tyaw = computeOmxFkInArmBase({kHalfPi, 0.0, 0.0, 0.0});
    const auto pyaw = Tyaw.translation();
    EXPECT_NEAR(pyaw[0], 0.012, 1e-6);
    EXPECT_NEAR(pyaw[1], 0.2740, 1e-6);
    EXPECT_NEAR(pyaw[2], 0.2045, 1e-6);
}

TEST(Tb3ArmFkTest, SoArm101ZeroAndBentPosesMatchOfficialCalibUrdf)
{
    // Verify against independent product of official so101_new_calib.urdf transforms.
    const auto T0 = computeSoArm101FkInArmBase({0.0, 0.0, 0.0, 0.0, 0.0});
    const auto p0 = T0.translation();
    EXPECT_NEAR(p0[0], 0.3913619, 1e-5);
    EXPECT_NEAR(p0[1], -0.00001125, 1e-5);
    EXPECT_NEAR(p0[2], 0.2264687, 1e-5);

    // Shoulder pan +90 deg swings the arm around shoulder_pan Z (which has rpy=(pi, 0, pi), so axis points -Z -> -Y).
    const auto Tpan = computeSoArm101FkInArmBase({kHalfPi, 0.0, 0.0, 0.0, 0.0});
    const auto ppan = Tpan.translation();
    EXPECT_NEAR(ppan[0], 0.0388353, 1e-3);
    EXPECT_LT(ppan[1], -0.30);
    EXPECT_NEAR(ppan[2], p0[2], 1e-6);

    // Pure wrist_roll rotation keeps tip position invariant along gripper axis.
    const auto Troll0  = computeSoArm101FkInArmBase({0.0, 30.0 * kDeg, -20.0 * kDeg, 45.0 * kDeg, 0.0});
    const auto Troll90 = computeSoArm101FkInArmBase({0.0, 30.0 * kDeg, -20.0 * kDeg, 45.0 * kDeg, kHalfPi});
    const double dx = Troll0.translation()[0] - Troll90.translation()[0];
    const double dy = Troll0.translation()[1] - Troll90.translation()[1];
    const double dz = Troll0.translation()[2] - Troll90.translation()[2];
    // Tip offset has small -0.0079 m lateral eccentricity from wrist_roll axis, so displacement <= 0.012 m.
    EXPECT_LT(std::sqrt(dx * dx + dy * dy + dz * dz), 0.015);
}

TEST(GripperForceControllerTest, ConfigValidationAndFreshnessGuards)
{
    GripperForceController ctrl;
    std::string            why;

    GripperControllerConfig bad = makeOmxGripperCfg();
    bad.kind                    = 99u;
    EXPECT_FALSE(ctrl.configure(bad, why));

    bad      = makeOmxGripperCfg();
    bad.kp   = 0.0;
    EXPECT_FALSE(ctrl.configure(bad, why));

    bad          = makeOmxGripperCfg();
    bad.max_phys = bad.min_phys;
    EXPECT_FALSE(ctrl.configure(bad, why));

    // When has_mimic_joint is true, zero, near-zero, NaN, and Inf mimic_multiplier must be refused.
    for (double bad_mult : {0.0, 1e-7, -1e-7, 1e-6, -1e-6, std::numeric_limits<double>::quiet_NaN(),
                            std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
    {
        bad                   = makeOmxGripperCfg();
        bad.has_mimic_joint   = true;
        bad.mimic_multiplier  = bad_mult;
        why.clear();
        EXPECT_FALSE(ctrl.configure(bad, why)) << "expected refusal for mimic_multiplier=" << bad_mult;
        EXPECT_FALSE(why.empty());
    }

    // Valid negative mimic_multiplier (opposed jaw axes) is accepted; unused multiplier ignored when !has_mimic_joint.
    GripperControllerConfig opposed = makeOmxGripperCfg();
    opposed.has_mimic_joint         = true;
    opposed.mimic_multiplier        = -1.0;
    EXPECT_TRUE(ctrl.configure(opposed, why)) << why;

    GripperControllerConfig single = makeSo101GripperCfg();
    single.has_mimic_joint         = false;
    single.mimic_multiplier        = 0.0;
    EXPECT_TRUE(ctrl.configure(single, why)) << why;

    EXPECT_FALSE(checkGripperCmdFreshness(0, 1000000000LL, why));
    EXPECT_FALSE(checkGripperCmdFreshness(-5, 1000000000LL, why));
    EXPECT_FALSE(checkGripperCmdFreshness(1000000000LL + 60000000LL, 1000000000LL, why));   // > 50 ms ahead
    EXPECT_FALSE(checkGripperCmdFreshness(1000000000LL - 550000000LL, 1000000000LL, why));  // > 500 ms stale
    EXPECT_TRUE(checkGripperCmdFreshness(1000000000LL - 10000000LL, 1000000000LL, why));
}

TEST(GripperForceControllerTest, OmxParallelMimicGraspLatchSlipStopAndReenable)
{
    GripperForceController ctrl;
    std::string            why;
    ASSERT_TRUE(ctrl.configure(makeOmxGripperCfg(), why)) << why;

    // Disabled initially: MOVE_NORM refused, step outputs zero effort.
    EXPECT_FALSE(ctrl.applyCommand(kPluginGripperCmdMoveNorm, 0.0, 1.0, 1.0, 0.019, 100, why));
    auto out = ctrl.step(0.001, 0.019, 0.0, 0.019, 0.0);
    EXPECT_DOUBLE_EQ(out.primary_effort, 0.0);
    EXPECT_DOUBLE_EQ(out.mimic_effort, 0.0);
    EXPECT_EQ(out.status_bits, kPluginGripperStatusReady);

    // Enable and command close to 0.0 with 50% effort limit (6.0 N).
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdEnable, 0.0, 1.0, 1.0, 0.019, 200, why)) << why;
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdMoveNorm, 0.0, 1.0, 0.5, 0.019, 300, why)) << why;

    // Out-of-order timestamp is rejected.
    EXPECT_FALSE(ctrl.applyCommand(kPluginGripperCmdMoveNorm, 0.5, 1.0, 0.5, 0.019, 250, why));

    // Simulate closing freely until jaws hit a 40 mm cube at q = 0.0 m (midway between -0.010 and +0.019).
    double q_l = 0.019;
    double q_r = 0.019;
    for (int i = 0; i < 600; ++i)
    {
        // Introduce slight asymmetry on right finger to exercise mimic sync centering.
        const double q_r_step = (i < 100) ? (q_r + 0.001) : q_r;
        out = ctrl.step(0.001, q_l, 0.0, q_r_step, 0.0);
        EXPECT_LE(std::abs(out.primary_effort), 6.0 + 1e-9);
        EXPECT_LE(std::abs(out.mimic_effort), 6.0 + 1e-9);
        // Move jaws toward 0.0 m where cube blocks them.
        if (q_l > 0.0)
        {
            q_l = std::max(0.0, q_l - 0.00005);
            q_r = std::max(0.0, q_r - 0.00005);
        }
    }
    EXPECT_TRUE(ctrl.objectGrasped());
    EXPECT_NE(out.status_bits & kPluginGripperStatusObjectGrasped, 0u);
    EXPECT_EQ(out.status_bits & kPluginGripperStatusMoving, 0u);
    EXPECT_EQ(out.status_bits & kPluginGripperStatusFault, 0u);
    EXPECT_LT(out.primary_effort, -5.0);  // steady closing grasp force held!
    EXPECT_LT(out.mimic_effort, -5.0);

    // Operator STOP while grasping MUST zero grasp effort immediately, clear latch, and require fresh ENABLE.
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdStop, 0.0, 1.0, 1.0, 0.0, 400, why)) << why;
    out = ctrl.step(0.001, 0.0, 0.0, 0.0, 0.0);
    EXPECT_DOUBLE_EQ(out.primary_effort, 0.0);
    EXPECT_DOUBLE_EQ(out.mimic_effort, 0.0);
    EXPECT_FALSE(ctrl.enabled());
    EXPECT_FALSE(ctrl.objectGrasped());
    EXPECT_EQ(out.status_bits, kPluginGripperStatusReady);
    EXPECT_FALSE(ctrl.applyCommand(kPluginGripperCmdMoveNorm, 1.0, 1.0, 1.0, 0.0, 500, why));

    // Re-enable, grasp again, then verify DISABLE while grasping also zeroes effort and requires fresh ENABLE.
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdEnable, 0.0, 1.0, 1.0, 0.0, 600, why)) << why;
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdMoveNorm, 0.0, 1.0, 0.8, 0.0, 700, why)) << why;
    for (int i = 0; i < 300; ++i)
    {
        out = ctrl.step(0.001, 0.0, 0.0, 0.0, 0.0);
    }
    EXPECT_TRUE(ctrl.objectGrasped());
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdDisable, 0.0, 1.0, 1.0, 0.0, 800, why)) << why;
    out = ctrl.step(0.001, 0.0, 0.0, 0.0, 0.0);
    EXPECT_DOUBLE_EQ(out.primary_effort, 0.0);
    EXPECT_DOUBLE_EQ(out.mimic_effort, 0.0);
    EXPECT_FALSE(ctrl.enabled());
    EXPECT_FALSE(ctrl.objectGrasped());
    EXPECT_FALSE(ctrl.applyCommand(kPluginGripperCmdMovePhys, 0.050, 1.0, 1.0, 0.0, 900, why));

    // Re-enable, close to empty closed stop (-0.010 m): must NOT latch OBJECT_GRASPED.
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdEnable, 0.0, 1.0, 1.0, 0.019, 1000, why)) << why;
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdMoveNorm, 0.0, 1.0, 1.0, 0.019, 1100, why)) << why;
    for (int i = 0; i < 300; ++i)
    {
        out = ctrl.step(0.001, -0.0095, 0.0, -0.0095, 0.0);
    }
    EXPECT_FALSE(ctrl.objectGrasped());
}

TEST(GripperForceControllerTest, So101RevoluteJawGraspOpenSlipAndFaultRecovery)
{
    GripperForceController ctrl;
    std::string            why;
    ASSERT_TRUE(ctrl.configure(makeSo101GripperCfg(), why)) << why;
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdEnable, 0.0, 1.0, 1.0, 1.10, 100, why)) << why;
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdSetEffortLimit, 0.0, 1.0, 0.6, 1.10, 200, why)) << why;
    EXPECT_DOUBLE_EQ(ctrl.effortFraction(), 0.6);

    // Move to closed angle (-0.1745 rad) while blocked by cube at +0.75 rad.
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdMovePhys, -0.1745329, 1.0, 0.6, 1.10, 300, why)) << why;
    GripperStepOutput out;
    for (int i = 0; i < 900; ++i)
    {
        out = ctrl.step(0.001, 0.75, 0.0);
        EXPECT_LE(std::abs(out.primary_effort), 2.5 * 0.6 + 1e-9);
    }
    EXPECT_TRUE(ctrl.objectGrasped());
    EXPECT_NEAR(out.position_phys, 0.75, 1e-6);

    // Object slips out (jaw falls to closed hard-stop): OBJECT_GRASPED must clear.
    out = ctrl.step(0.001, -0.1745, 0.0);
    EXPECT_FALSE(ctrl.objectGrasped());

    // Out-of-range MOVE_NORM latches FAULT and drops effort; ENABLE refused until CLEAR_FAULT.
    EXPECT_FALSE(ctrl.applyCommand(kPluginGripperCmdMoveNorm, 1.5, 1.0, 1.0, 0.5, 400, why));
    EXPECT_TRUE(ctrl.fault());
    EXPECT_FALSE(ctrl.enabled());
    EXPECT_FALSE(ctrl.applyCommand(kPluginGripperCmdEnable, 0.0, 1.0, 1.0, 0.5, 500, why));
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdClearFault, 0.0, 1.0, 1.0, 0.5, 600, why)) << why;
    EXPECT_FALSE(ctrl.fault());
    ASSERT_TRUE(ctrl.applyCommand(kPluginGripperCmdEnable, 0.0, 1.0, 1.0, 0.5, 700, why)) << why;
    EXPECT_TRUE(ctrl.enabled());
}

TEST(PluginGripperWireCodecTest, RoundTripAndMalformedRefusal)
{
    PluginGripperCmdPacket cmd;
    cmd.kind            = kPluginGripperCmdMovePhys;
    cmd.stamp_mono_ns   = 1234567890123LL;
    cmd.target          = 0.042;
    cmd.speed_fraction  = 0.75;
    cmd.effort_fraction = 0.50;
    const std::string wire_cmd = encodePluginGripperCmd(cmd);
    ASSERT_EQ(wire_cmd.size(), kGripperCmdPacketBytes);

    PluginGripperCmdPacket cmd_out;
    std::string            why;
    ASSERT_TRUE(decodePluginGripperCmd(wire_cmd, cmd_out, why)) << why;
    EXPECT_EQ(cmd_out.kind, cmd.kind);
    EXPECT_EQ(cmd_out.stamp_mono_ns, cmd.stamp_mono_ns);
    EXPECT_DOUBLE_EQ(cmd_out.target, cmd.target);
    EXPECT_DOUBLE_EQ(cmd_out.speed_fraction, cmd.speed_fraction);
    EXPECT_DOUBLE_EQ(cmd_out.effort_fraction, cmd.effort_fraction);

    std::string bad_cmd = wire_cmd;
    bad_cmd[0]          = 'X';
    EXPECT_FALSE(decodePluginGripperCmd(bad_cmd, cmd_out, why));

    PluginGripperStatePacket st;
    st.sim_ns        = 987654321LL;
    st.status_bits   = kPluginGripperStatusReady | kPluginGripperStatusEnabled | kPluginGripperStatusObjectGrasped;
    st.kind          = kPluginGripperKindPrismaticParallel;
    st.position_norm = 0.345;
    st.position_phys = 0.040;
    st.velocity_phys = 0.001;
    st.effort_phys   = 5.8;
    st.min_phys      = 0.020;
    st.max_phys      = 0.078;
    const std::string wire_st = encodePluginGripperState(st);
    ASSERT_EQ(wire_st.size(), kGripperStatePacketBytes);

    PluginGripperStatePacket st_out;
    ASSERT_TRUE(decodePluginGripperState(wire_st, st_out));
    EXPECT_EQ(st_out.sim_ns, st.sim_ns);
    EXPECT_EQ(st_out.status_bits, st.status_bits);
    EXPECT_EQ(st_out.kind, st.kind);
    EXPECT_DOUBLE_EQ(st_out.position_norm, st.position_norm);
    EXPECT_DOUBLE_EQ(st_out.position_phys, st.position_phys);
    EXPECT_DOUBLE_EQ(st_out.velocity_phys, st.velocity_phys);
    EXPECT_DOUBLE_EQ(st_out.effort_phys, st.effort_phys);
    EXPECT_DOUBLE_EQ(st_out.min_phys, st.min_phys);
    EXPECT_DOUBLE_EQ(st_out.max_phys, st.max_phys);
    EXPECT_FALSE(decodePluginGripperState("short", st_out));
}

}  // namespace
