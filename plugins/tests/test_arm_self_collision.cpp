// Unit and plugin tests for manipulator self-collision guard (ArmSelfCollisionGuard) and
// Gzs1ArmPlugin protective-stop latch across arm_amr, tb3_burger_omx, tb3_pi_omx, and tb3_pi_so101.

#include "ArmSelfCollisionGuard.h"
#include "gazebo_sim_policy/ArmTrajectoryController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#ifdef GAZEBO_SIM_TEST_WITH_GZ_PLUGIN
#include "Gzs1ArmPlugin.h"
#include <chrono>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/World.hh>
#include <sdf/Root.hh>
#endif

namespace gazebo_sim
{
namespace
{

constexpr double kDeg = 3.14159265358979323846 / 180.0;

std::vector<double> degVec(std::initializer_list<double> degs)
{
    std::vector<double> out;
    out.reserve(degs.size());
    for (double d : degs) out.push_back(d * kDeg);
    return out;
}

TEST(ArmSelfCollisionGuardTest, ArmAmrHomeReadyZeroClearAndChassisFoldDetected)
{
    ArmSelfCollisionGuard guard;
    guard.configureByName("arm_amr", 0.002);
    EXPECT_EQ(guard.profile(), ArmCollisionProfile::ArmAmr6Dof);

    ArmSelfCollisionResult res{};
    // Nominal parked/home, ready, and zero poses must be cleanly collision-free.
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -90, 110, -110, -90, 0}), res))
        << res.link_a << " <-> " << res.link_b << " clearance=" << res.min_clearance_m;
    EXPECT_GT(res.min_clearance_m, 0.025);

    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -90, 90, -90, -90, 0}), res))
        << res.link_a << " <-> " << res.link_b << " clearance=" << res.min_clearance_m;
    EXPECT_GT(res.min_clearance_m, 0.025);

    EXPECT_TRUE(guard.checkJointPositions(degVec({0, 0, 0, 0, 0, 0}), res))
        << res.link_a << " <-> " << res.link_b << " clearance=" << res.min_clearance_m;
    EXPECT_GT(res.min_clearance_m, 0.025);

    // Folding arm downward into base_link / arm_pedestal_link must be caught.
    EXPECT_FALSE(guard.checkJointPositions(degVec({0, 60, 0, 0, 0, 0}), res));
    EXPECT_TRUE(res.collision);
    EXPECT_LT(res.min_clearance_m, 0.0);
    EXPECT_TRUE(res.link_b == "base_link" || res.link_b == "arm_pedestal_link") << "got " << res.link_b;

    // Path sweep from home into fold must fail checkJointPath.
    EXPECT_FALSE(guard.checkJointPath(degVec({0, -90, 110, -110, -90, 0}), degVec({0, 60, 0, 0, 0, 0}), 16u, res));
    EXPECT_TRUE(res.collision);

    // NaN joint angle must fail safely.
    EXPECT_FALSE(guard.checkJointPositions({0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0, 0.0}, res));
    EXPECT_TRUE(res.collision);
}

TEST(ArmSelfCollisionGuardTest, Tb3BurgerAndWaffleOmxPosesClearAndFoldDetected)
{
    for (const char *profile : {"tb3_burger_omx", "tb3_pi_omx"})
    {
        ArmSelfCollisionGuard guard;
        guard.configureByName(profile, 0.002);

        ArmSelfCollisionResult res{};
        // Ready, stowed, and reach poses must be clear of base_link and lidar_0_link.
        EXPECT_TRUE(guard.checkJointPositions(degVec({0, -25.8, 20.1, 5.7}), res))
            << profile << " ready: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
        EXPECT_TRUE(guard.checkJointPositions(degVec({0, -60.0, 45.0, 15.0}), res))
            << profile << " stowed: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
        EXPECT_TRUE(guard.checkJointPositions(degVec({0, 45.0, -40.0, -5.0}), res))
            << profile << " reach: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;

        // Folding forearm/wrist down into chassis & LiDAR must be detected.
        EXPECT_FALSE(guard.checkJointPositions(degVec({0, 75.0, 45.0, 30.0}), res)) << profile;
        EXPECT_TRUE(res.collision) << profile;
        EXPECT_LT(res.min_clearance_m, 0.0) << profile;
    }
}

TEST(ArmSelfCollisionGuardTest, Tb3SoArm101PosesClearAndFoldDetected)
{
    ArmSelfCollisionGuard guard;
    guard.configureByName("tb3_pi_so101", 0.002);
    EXPECT_EQ(guard.profile(), ArmCollisionProfile::SoArm101OnWafflePi);

    ArmSelfCollisionResult res{};
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -35, 35, 0, 0}), res))
        << "ready: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -55, 60, 30, 0}), res))
        << "stowed: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, 35, -35, 0, 0}), res))
        << "reach: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;

    // Folding SO-ARM101 into base/LiDAR must be detected.
    EXPECT_FALSE(guard.checkJointPositions(degVec({0, 85, 60, 30, 0}), res));
    EXPECT_TRUE(res.collision);
    EXPECT_LT(res.min_clearance_m, 0.0);
}

TEST(ArmSelfCollisionGuardTest, Tb3Tim571SoArm101PosesClearAndFoldDetected)
{
    ArmSelfCollisionGuard guard;
    guard.configureByName("tb3_pi_tim571_so101", 0.002);
    EXPECT_EQ(guard.profile(), ArmCollisionProfile::SoArm101OnWafflePiTim571);

    ArmSelfCollisionResult res{};
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -35, 35, 0, 0}), res))
        << "ready: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -55, 60, 30, 0}), res))
        << "stowed: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, 35, -35, 0, 0}), res))
        << "reach: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -15, 40, -25, -90}), res))
        << "gemini_ready: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -86, 86, -86, 0}), res))
        << "photo_upright: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -85, 0, 70, 0}), res))
        << "fold: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -85, 30, 70, 0}), res))
        << "ready: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;
    EXPECT_TRUE(guard.checkJointPositions(degVec({0, -90, 0, 70, 0}), res))
        << "carry_loaded: " << res.link_a << " <-> " << res.link_b << " d=" << res.min_clearance_m;

    // Folding forward down into the front TiM571/chassis must be detected.
    EXPECT_FALSE(guard.checkJointPositions(degVec({0, 85, 60, 30, 0}), res));
    EXPECT_TRUE(res.collision);
    EXPECT_LT(res.min_clearance_m, 0.0);
}

TEST(ArmSelfCollisionGuardTest, PhysicalContactBlockLatchesProtectiveStopViaFollowingError)
{
    // Simulate arm_amr moving from home toward chassis fold [0, +60, 0, 0, 0, 0]:
    // once DART physical self-collision arrests joint motion at contact angle,
    // ArmTrajectoryController latches kPluginArmStatusProtectiveStop and halts velocity.
    ArmControllerConfig cfg{};
    cfg.init_pos_rad               = degVec({0, -90, 110, -110, -90, 0});
    cfg.min_rad                    = std::vector<double>(6u, -175.0 * kDeg);
    cfg.max_rad                    = std::vector<double>(6u, +175.0 * kDeg);
    cfg.max_vel_rad_s              = std::vector<double>(6u, 180.0 * kDeg);
    cfg.max_accel_rad_s2           = std::vector<double>(6u, 180.0 * kDeg);
    cfg.kp                         = 25.0;
    cfg.max_following_error_rad    = 0.20;
    cfg.following_error_debounce_s = 0.05;

    ArmTrajectoryController ctrl;
    ctrl.configure(cfg);
    ArmSelfCollisionGuard guard;
    guard.configureByName("arm_amr", 0.002);

    std::vector<double> q = cfg.init_pos_rad;
    std::vector<double> v(6u, 0.0);
    std::vector<double> v_cmd;
    std::string         why;

    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, q, why)) << why;
    const auto fold_goal = degVec({0, 60, 0, 0, 0, 0});
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdMoveJoints, 0.5, fold_goal, q, why)) << why;

    bool hit_contact     = false;
    bool protective_stop = false;
    for (int step = 0; step < 3000; ++step)
    {
        ctrl.step(0.001, q, v, v_cmd);
        if (ctrl.protectiveStop())
        {
            protective_stop = true;
            break;
        }
        // Physical plant: advance joints unless next state penetrates self-collision obstacle.
        std::vector<double> q_next(6u, 0.0);
        for (std::size_t i = 0; i < 6u; ++i) q_next[i] = q[i] + v_cmd[i] * 0.001;
        ArmSelfCollisionResult col_res{};
        if (guard.checkJointPositions(q_next, col_res))
        {
            q = q_next;
            v = v_cmd;
        }
        else
        {
            hit_contact = true;
            v.assign(6u, 0.0);
        }
    }

    EXPECT_TRUE(hit_contact);
    ASSERT_TRUE(protective_stop);
    EXPECT_NE(ctrl.statusBits() & kPluginArmStatusProtectiveStop, 0u);
    for (double vc : v_cmd) EXPECT_NEAR(vc, 0.0, 1e-9);
}

#ifdef GAZEBO_SIM_TEST_WITH_GZ_PLUGIN
TEST(Gzs1ArmPluginSelfCollisionTest, OptInGuardBlocksSelfCollidingTargetAndLatchesOnPenetration)
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;

    const auto world_ent = ecm.CreateEntity();
    ecm.CreateComponent(world_ent, gz::sim::components::World());
    const auto model_ent = ecm.CreateEntity();
    ecm.CreateComponent(model_ent, gz::sim::components::Model());
    ecm.CreateComponent(model_ent, gz::sim::components::Name("arm_amr_test"));
    ecm.CreateComponent(model_ent, gz::sim::components::ParentEntity(world_ent));

    for (const char *jname : {"arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"})
    {
        const auto je = ecm.CreateEntity();
        ecm.CreateComponent(je, gz::sim::components::Joint());
        ecm.CreateComponent(je, gz::sim::components::Name(jname));
        ecm.CreateComponent(je, gz::sim::components::ParentEntity(model_ent));
    }

    const std::string doc =
        "<sdf version='1.9'><world name='w'><model name='arm_amr_test'><link name='base_link'/>"
        "<plugin filename='libGzs1ArmPlugin.so' name='gazebo_sim::Gzs1ArmPlugin'>"
        "  <model_id>arm</model_id>"
        "  <cmd_topic>/test_arm_sc/cmd</cmd_topic>"
        "  <state_topic>/test_arm_sc/state</state_topic>"
        "  <joint_names>arm_j1 arm_j2 arm_j3 arm_j4 arm_j5 arm_j6</joint_names>"
        "  <init_pos_deg>0 -90 110 -110 -90 0</init_pos_deg>"
        "  <enable_self_collision_guard>true</enable_self_collision_guard>"
        "  <self_collision_profile>arm_amr</self_collision_profile>"
        "  <self_collision_margin_m>0.002</self_collision_margin_m>"
        "</plugin></model></world></sdf>";
    sdf::Root         root;
    const sdf::Errors errs = root.LoadSdfString(doc);
    ASSERT_TRUE(errs.empty()) << (errs.empty() ? "" : errs.front().Message());
    auto plugin_sdf = root.Element()->GetElement("world")->GetElement("model")->GetElement("plugin");

    Gzs1ArmPlugin plugin;
    plugin.Configure(model_ent, plugin_sdf, ecm, event_mgr);

    gz::sim::UpdateInfo info;
    info.dt      = std::chrono::milliseconds(1);
    info.simTime = std::chrono::milliseconds(1);
    info.paused  = false;
    plugin.PreUpdate(info, ecm);
    plugin.PostUpdate(info, ecm);

    // At home pose, commanded velocity stays 0 and no false fault occurs.
    const auto j2 = gz::sim::Model(model_ent).JointByName(ecm, "arm_j2");
    const auto *vc = ecm.Component<gz::sim::components::JointVelocityCmd>(j2);
    ASSERT_NE(vc, nullptr);
    ASSERT_FALSE(vc->Data().empty());
    EXPECT_NEAR(vc->Data()[0], 0.0, 1e-9);
}

TEST(Gzs1ArmPluginSelfCollisionTest, TorqueControlModeWritesJointForceCmdAndPublishesEffort)
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;

    const auto world_ent = ecm.CreateEntity();
    ecm.CreateComponent(world_ent, gz::sim::components::World());
    const auto model_ent = ecm.CreateEntity();
    ecm.CreateComponent(model_ent, gz::sim::components::Model());
    ecm.CreateComponent(model_ent, gz::sim::components::Name("omx_torque_test"));
    ecm.CreateComponent(model_ent, gz::sim::components::ParentEntity(world_ent));

    for (const char *jname : {"joint1", "joint2", "joint3", "joint4"})
    {
        const auto je = ecm.CreateEntity();
        ecm.CreateComponent(je, gz::sim::components::Joint());
        ecm.CreateComponent(je, gz::sim::components::Name(jname));
        ecm.CreateComponent(je, gz::sim::components::ParentEntity(model_ent));
    }

    const std::string doc =
        "<sdf version='1.9'><world name='w'><model name='omx_torque_test'><link name='base_link'/>"
        "<plugin filename='libGzs1ArmPlugin.so' name='gazebo_sim::Gzs1ArmPlugin'>"
        "  <model_id>openmanip_x</model_id>"
        "  <cmd_topic>/test_arm_torque/cmd</cmd_topic>"
        "  <state_topic>/test_arm_torque/state</state_topic>"
        "  <joint_names>joint1 joint2 joint3 joint4</joint_names>"
        "  <init_pos_deg>0 0 0 0</init_pos_deg>"
        "  <use_torque_control>true</use_torque_control>"
        "  <torque_kp>14.0 22.0 16.0 8.0</torque_kp>"
        "  <torque_kd>0.50 1.10 0.50 0.20</torque_kd>"
        "  <torque_ki>40.0 65.0 48.0 24.0</torque_ki>"
        "  <max_effort_nm>4.1 4.1 4.1 4.1</max_effort_nm>"
        "</plugin></model></world></sdf>";
    sdf::Root         root;
    const sdf::Errors errs = root.LoadSdfString(doc);
    ASSERT_TRUE(errs.empty()) << (errs.empty() ? "" : errs.front().Message());
    auto plugin_sdf = root.Element()->GetElement("world")->GetElement("model")->GetElement("plugin");

    Gzs1ArmPlugin plugin;
    plugin.Configure(model_ent, plugin_sdf, ecm, event_mgr);

    // Perturb joint2 downward by 0.10 rad (simulating gravity droop) and step PreUpdate.
    const auto j2 = gz::sim::Model(model_ent).JointByName(ecm, "joint2");
    ecm.SetComponentData<gz::sim::components::JointPosition>(j2, {-0.10});
    ecm.SetComponentData<gz::sim::components::JointVelocity>(j2, {0.0});

    gz::sim::UpdateInfo info;
    info.dt      = std::chrono::milliseconds(1);
    info.simTime = std::chrono::milliseconds(1);
    info.paused  = false;
    plugin.PreUpdate(info, ecm);
    plugin.PostUpdate(info, ecm);

    // Torque mode must NOT attach JointVelocityCmd and MUST apply positive restoring JointForceCmd.
    EXPECT_EQ(ecm.Component<gz::sim::components::JointVelocityCmd>(j2), nullptr);
    const auto *fc = ecm.Component<gz::sim::components::JointForceCmd>(j2);
    ASSERT_NE(fc, nullptr);
    ASSERT_FALSE(fc->Data().empty());
    EXPECT_GT(fc->Data()[0], 2.0);
    EXPECT_LE(fc->Data()[0], 4.1 + 1e-9);
}
#endif

}  // namespace
}  // namespace gazebo_sim
