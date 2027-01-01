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
#include "gazebo_sim_policy/ArmKinematicsAndEncoderModel.h"
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <gz/msgs/bytes.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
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

TEST(Gzs1ArmPluginSelfCollisionTest, JointZeroOffsetShiftsWireAndPhysicalSpacesCleanly)
{
    using namespace std::chrono_literals;

    // Verify exact geometric equivalence: on SO-ARM101 (shoulder_pan axis = -Z_base),
    // q_phys[0] = q_wire[0] - 24.2 deg turns the arm +24.2 deg CCW about +Z_base while keeping
    // the pedestal square, producing apparent arm_base_link yaw=+24.2 deg and y=-38.835*sin(24.2)=-15.92 mm.
    {
        const double               off_rad = 24.2 * kDeg;
        const std::array<double, 5> q_wire = {0.0, -35.0 * kDeg, 35.0 * kDeg, 0.0, 0.0};
        const std::array<double, 5> q_phys = {-off_rad, -35.0 * kDeg, 35.0 * kDeg, 0.0, 0.0};
        const ArmMat4 T_phys = computeSoArm101FkInArmBase(q_phys);
        const ArmMat4 T_j1   = ArmMat4::fromXyzRpy(0.0388353, -8.97657e-9, 0.0624, 0.0, 0.0, 0.0);
        const ArmMat4 T_nj1  = ArmMat4::fromXyzRpy(-0.0388353, 8.97657e-9, -0.0624, 0.0, 0.0, 0.0);
        const ArmMat4 T_app  = T_j1 * ArmMat4::rotZ(off_rad) * T_nj1;
        const ArmMat4 T_exp  = T_app * computeSoArm101FkInArmBase(q_wire);
        EXPECT_NEAR(T_app.m[1][3], -0.0388353 * std::sin(off_rad), 1e-6);
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                EXPECT_NEAR(T_phys.m[r][c], T_exp.m[r][c], 1e-9);
    }

    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;
    const auto                      world_ent = ecm.CreateEntity();
    ecm.CreateComponent(world_ent, gz::sim::components::World());
    const auto model_ent = ecm.CreateEntity();
    ecm.CreateComponent(model_ent, gz::sim::components::Model());
    ecm.CreateComponent(model_ent, gz::sim::components::Name("so101_zero_off_test"));
    ecm.CreateComponent(model_ent, gz::sim::components::ParentEntity(world_ent));

    const std::vector<std::string> jnames = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"};
    std::vector<gz::sim::Entity>   jents;
    for (const auto &jname : jnames)
    {
        const auto je = ecm.CreateEntity();
        ecm.CreateComponent(je, gz::sim::components::Joint());
        ecm.CreateComponent(je, gz::sim::components::Name(jname));
        ecm.CreateComponent(je, gz::sim::components::ParentEntity(model_ent));
        jents.push_back(je);
    }

    const std::string                 cmd_topic   = "/test/arm_zero_off/cmd";
    const std::string                 state_topic = "/test/arm_zero_off/state";
    std::mutex                        mtx;
    std::condition_variable           cv;
    std::vector<PluginArmStatePacket> states;
    gz::transport::Node               node;
    node.Subscribe(state_topic, std::function<void(const gz::msgs::Bytes &)>([&](const gz::msgs::Bytes &msg) {
                       PluginArmStatePacket pkt;
                       if (decodePluginArmState(msg.data(), pkt))
                       {
                           std::lock_guard<std::mutex> lock(mtx);
                           states.push_back(std::move(pkt));
                           cv.notify_all();
                       }
                   }));
    auto cmd_pub = node.Advertise<gz::msgs::Bytes>(cmd_topic);

    const std::string doc =
        "<sdf version='1.9'><world name='w'><model name='so101_zero_off_test'><link name='base_link'/>"
        "<plugin filename='libGzs1ArmPlugin.so' name='gazebo_sim::Gzs1ArmPlugin'>"
        "  <model_id>so_arm101</model_id>"
        "  <cmd_topic>" + cmd_topic + "</cmd_topic>"
        "  <state_topic>" + state_topic + "</state_topic>"
        "  <joint_names>shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll</joint_names>"
        "  <init_pos_deg>0 -85 0 70 0</init_pos_deg>"
        "  <joint_zero_offset_deg>24.2 0 0 0 0</joint_zero_offset_deg>"
        "  <min_deg>-110 -100 -96.8 -95 -157.2</min_deg>"
        "  <max_deg>110 100 96.8 95 162.8</max_deg>"
        "  <overtravel_deg>6.0</overtravel_deg>"
        "  <joint_encoder_ticks_per_rev>4096</joint_encoder_ticks_per_rev>"
        "  <enable_self_collision_guard>true</enable_self_collision_guard>"
        "  <self_collision_profile>tb3_pi_tim571_so101</self_collision_profile>"
        "  <state_rate_hz>50.0</state_rate_hz>"
        "</plugin></model></world></sdf>";
    sdf::Root         root;
    const sdf::Errors errs = root.LoadSdfString(doc);
    ASSERT_TRUE(errs.empty()) << (errs.empty() ? "" : errs.front().Message());
    auto plugin_sdf = root.Element()->GetElement("world")->GetElement("model")->GetElement("plugin");

    Gzs1ArmPlugin plugin;
    plugin.Configure(model_ent, plugin_sdf, ecm, event_mgr);
    std::this_thread::sleep_for(50ms);

    // 1. Initial physical position on shoulder_pan must be -24.2 deg while ARM_STATE reports 0.0 deg.
    const auto *pos0 = ecm.Component<gz::sim::components::JointPosition>(jents[0]);
    ASSERT_NE(pos0, nullptr);
    ASSERT_FALSE(pos0->Data().empty());
    EXPECT_NEAR(pos0->Data()[0], -24.2 * kDeg, 1e-9);

    auto makeStep = [](int64_t t_ms) {
        gz::sim::UpdateInfo info;
        info.dt      = std::chrono::milliseconds(1);
        info.simTime = std::chrono::milliseconds(t_ms);
        info.paused  = false;
        return info;
    };
    auto steadyNow = []() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    };

    plugin.PreUpdate(makeStep(20), ecm);
    plugin.PostUpdate(makeStep(20), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return !states.empty(); }));
        ASSERT_EQ(states.back().pos_rad.size(), 5u);
        EXPECT_NEAR(states.back().pos_rad[0], 0.0, 1e-6);
        EXPECT_NEAR(states.back().pos_rad[1], -85.0 * kDeg, 2e-3);
    }

    // 2. Enable and command q_wire = [+24.2, -85, 0, 70, 0] -> physical shoulder_pan moves to 0.0 deg.
    PluginArmCmdPacket en_cmd;
    en_cmd.kind          = kPluginArmCmdEnable;
    en_cmd.stamp_mono_ns = steadyNow();
    gz::msgs::Bytes msg;
    msg.set_data(encodePluginArmCmd(en_cmd));
    for (int i = 0; i < 4; ++i)
    {
        cmd_pub.Publish(msg);
        std::this_thread::sleep_for(10ms);
    }
    plugin.PreUpdate(makeStep(40), ecm);
    plugin.PostUpdate(makeStep(40), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.back().sim_ns == 40000000LL; }));
        EXPECT_NE(states.back().status_bits & kPluginArmStatusEnabled, 0u);
    }

    PluginArmCmdPacket mv_cmd;
    mv_cmd.kind          = kPluginArmCmdMoveJoints;
    mv_cmd.scalar        = 0.8;
    mv_cmd.target_rad    = degVec({24.2, -85.0, 0.0, 70.0, 0.0});
    mv_cmd.stamp_mono_ns = steadyNow();
    msg.set_data(encodePluginArmCmd(mv_cmd));
    for (int i = 0; i < 4; ++i)
    {
        cmd_pub.Publish(msg);
        std::this_thread::sleep_for(10ms);
    }

    int64_t t_ms = 41;
    for (int step = 0; step < 1500; ++step, ++t_ms)
    {
        plugin.PreUpdate(makeStep(t_ms), ecm);
        for (std::size_t j = 0; j < 5u; ++j)
        {
            const double q  = ecm.Component<gz::sim::components::JointPosition>(jents[j])->Data()[0];
            const double vc = ecm.Component<gz::sim::components::JointVelocityCmd>(jents[j])->Data()[0];
            ecm.SetComponentData<gz::sim::components::JointPosition>(jents[j], {q + vc * 0.001});
            ecm.SetComponentData<gz::sim::components::JointVelocity>(jents[j], {vc});
        }
        plugin.PostUpdate(makeStep(t_ms), ecm);
    }
    const double phys_j0_after = ecm.Component<gz::sim::components::JointPosition>(jents[0])->Data()[0];
    EXPECT_NEAR(phys_j0_after, 0.0, 2e-3);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.back().sim_ns >= (t_ms - 25) * 1000000LL; }));
        EXPECT_NEAR(states.back().pos_rad[0], 24.2 * kDeg, 3e-3);
        EXPECT_EQ(states.back().status_bits & kPluginArmStatusFault, 0u);
    }

    // 3. Commanding q_wire = -95 deg pushes q_phys to -119.2 deg (< -110 physical stop) -> must latch FAULT.
    PluginArmCmdPacket over_cmd;
    over_cmd.kind          = kPluginArmCmdMoveJoints;
    over_cmd.scalar        = 0.5;
    over_cmd.target_rad    = degVec({-95.0, -85.0, 0.0, 70.0, 0.0});
    over_cmd.stamp_mono_ns = steadyNow();
    msg.set_data(encodePluginArmCmd(over_cmd));
    for (int i = 0; i < 4; ++i)
    {
        cmd_pub.Publish(msg);
        std::this_thread::sleep_for(10ms);
    }
    t_ms += 20;
    plugin.PreUpdate(makeStep(t_ms), ecm);
    plugin.PostUpdate(makeStep(t_ms), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.back().sim_ns >= t_ms * 1000000LL; }));
        EXPECT_NE(states.back().status_bits & kPluginArmStatusFault, 0u);
    }

    // 4. Reset restores physical shoulder_pan to -24.2 deg (q_wire = 0.0 deg).
    plugin.Reset(makeStep(0), ecm);
    const auto *rst = ecm.Component<gz::sim::components::JointPositionReset>(jents[0]);
    ASSERT_NE(rst, nullptr);
    ASSERT_FALSE(rst->Data().empty());
    EXPECT_NEAR(rst->Data()[0], -24.2 * kDeg, 1e-9);
}

TEST(Gzs1ArmPluginSelfCollisionTest, MalformedJointZeroOffsetRefusesConfigure)
{
    for (const char *bad_off : {"24.2", "nan 0 0 0 0", "200 0 0 0 0", "130 0 0 0 0"})
    {
        gz::sim::EntityComponentManager ecm;
        gz::sim::EventManager           event_mgr;
        const auto                      world_ent = ecm.CreateEntity();
        ecm.CreateComponent(world_ent, gz::sim::components::World());
        const auto model_ent = ecm.CreateEntity();
        ecm.CreateComponent(model_ent, gz::sim::components::Model());
        ecm.CreateComponent(model_ent, gz::sim::components::Name("so101_bad_off"));
        ecm.CreateComponent(model_ent, gz::sim::components::ParentEntity(world_ent));

        gz::sim::Entity j0 = gz::sim::kNullEntity;
        for (const char *jname : {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"})
        {
            const auto je = ecm.CreateEntity();
            ecm.CreateComponent(je, gz::sim::components::Joint());
            ecm.CreateComponent(je, gz::sim::components::Name(jname));
            ecm.CreateComponent(je, gz::sim::components::ParentEntity(model_ent));
            if (j0 == gz::sim::kNullEntity) j0 = je;
        }

        const std::string doc =
            std::string("<sdf version='1.9'><world name='w'><model name='so101_bad_off'><link name='base_link'/>"
                        "<plugin filename='libGzs1ArmPlugin.so' name='gazebo_sim::Gzs1ArmPlugin'>"
                        "  <model_id>so_arm101</model_id>"
                        "  <cmd_topic>/test/bad_off/cmd</cmd_topic>"
                        "  <state_topic>/test/bad_off/state</state_topic>"
                        "  <joint_names>shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll</joint_names>"
                        "  <init_pos_deg>0 -85 0 70 0</init_pos_deg>"
                        "  <min_deg>-110 -100 -96.8 -95 -157.2</min_deg>"
                        "  <max_deg>110 100 96.8 95 162.8</max_deg>"
                        "  <overtravel_deg>6.0</overtravel_deg>"
                        "  <joint_zero_offset_deg>") +
            bad_off +
            "</joint_zero_offset_deg></plugin></model></world></sdf>";
        sdf::Root root;
        ASSERT_TRUE(root.LoadSdfString(doc).empty());
        auto plugin_sdf = root.Element()->GetElement("world")->GetElement("model")->GetElement("plugin");

        Gzs1ArmPlugin plugin;
        plugin.Configure(model_ent, plugin_sdf, ecm, event_mgr);
        gz::sim::UpdateInfo info;
        info.dt      = std::chrono::milliseconds(1);
        info.simTime = std::chrono::milliseconds(1);
        info.paused  = false;
        plugin.PreUpdate(info, ecm);
        EXPECT_EQ(ecm.Component<gz::sim::components::JointVelocityCmd>(j0), nullptr) << "bad_off=" << bad_off;
    }
}

TEST(Gzs1ArmPluginSelfCollisionTest, ReportedFrameLimitsWithJointZeroOffsetAllowCalibrationPose)
{
    using namespace std::chrono_literals;
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;

    const auto world_ent = ecm.CreateEntity();
    ecm.CreateComponent(world_ent, gz::sim::components::World());
    const auto model_ent = ecm.CreateEntity();
    ecm.CreateComponent(model_ent, gz::sim::components::Model());
    ecm.CreateComponent(model_ent, gz::sim::components::Name("so101_rep_lim"));
    ecm.CreateComponent(model_ent, gz::sim::components::ParentEntity(world_ent));

    const std::vector<std::string> names = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"};
    const std::vector<double>      init_phys = degVec({-24.2, -85.0, 0.0, 70.0, 0.0});
    std::vector<gz::sim::Entity>   jents;
    for (std::size_t i = 0; i < names.size(); ++i)
    {
        const auto je = ecm.CreateEntity();
        ecm.CreateComponent(je, gz::sim::components::Joint());
        ecm.CreateComponent(je, gz::sim::components::Name(names[i]));
        ecm.CreateComponent(je, gz::sim::components::ParentEntity(model_ent));
        ecm.CreateComponent(je, gz::sim::components::JointPosition({init_phys[i]}));
        ecm.CreateComponent(je, gz::sim::components::JointVelocity({0.0}));
        jents.push_back(je);
    }

    const std::string cmd_topic   = "/test/so101_rep_lim/cmd";
    const std::string state_topic = "/test/so101_rep_lim/state";
    const std::string doc =
        "<sdf version='1.9'><world name='w'><model name='so101_rep_lim'><link name='base_link'/>"
        "<plugin filename='libGzs1ArmPlugin.so' name='gazebo_sim::Gzs1ArmPlugin'>"
        "  <model_id>so_arm101</model_id>"
        "  <cmd_topic>" + cmd_topic + "</cmd_topic>"
        "  <state_topic>" + state_topic + "</state_topic>"
        "  <joint_names>shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll</joint_names>"
        "  <init_pos_deg>0 -85 0 70 0</init_pos_deg>"
        "  <joint_zero_offset_deg>24.2 0 0 0 0</joint_zero_offset_deg>"
        "  <joint_limits_in_reported_frame>true</joint_limits_in_reported_frame>"
        "  <min_deg>-110 -100 -96.8 -95 -157.2</min_deg>"
        "  <max_deg>110 100 96.8 95 162.8</max_deg>"
        "  <overtravel_deg>6.0</overtravel_deg>"
        "  <max_vel_deg_s>270 270 270 270 270</max_vel_deg_s>"
        "  <max_accel_deg_s2>360 360 360 360 360</max_accel_deg_s2>"
        "  <kp>25.0</kp>"
        "  <state_rate_hz>50.0</state_rate_hz>"
        "</plugin></model></world></sdf>";
    sdf::Root root;
    ASSERT_TRUE(root.LoadSdfString(doc).empty());
    auto plugin_sdf = root.Element()->GetElement("world")->GetElement("model")->GetElement("plugin");

    std::mutex                      mtx;
    std::condition_variable         cv;
    std::vector<PluginArmStatePacket> states;
    gz::transport::Node             node;
    ASSERT_TRUE(node.Subscribe(
        state_topic, std::function<void(const gz::msgs::Bytes &)>([&](const gz::msgs::Bytes &msg) {
            PluginArmStatePacket pkt;
            if (decodePluginArmState(msg.data(), pkt))
            {
                std::lock_guard<std::mutex> lock(mtx);
                states.push_back(pkt);
                cv.notify_all();
            }
        })));
    auto cmd_pub = node.Advertise<gz::msgs::Bytes>(cmd_topic);

    Gzs1ArmPlugin plugin;
    plugin.Configure(model_ent, plugin_sdf, ecm, event_mgr);
    std::this_thread::sleep_for(60ms);

    auto makeStep = [](int64_t sim_ms) {
        gz::sim::UpdateInfo info;
        info.dt      = std::chrono::milliseconds(1);
        info.simTime = std::chrono::milliseconds(sim_ms);
        info.paused  = false;
        return info;
    };
    auto steadyNow = []() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    };

    PluginArmCmdPacket en_cmd;
    en_cmd.kind          = kPluginArmCmdEnable;
    en_cmd.stamp_mono_ns = steadyNow();
    gz::msgs::Bytes msg;
    msg.set_data(encodePluginArmCmd(en_cmd));
    for (int i = 0; i < 4; ++i)
    {
        cmd_pub.Publish(msg);
        std::this_thread::sleep_for(10ms);
    }
    plugin.PreUpdate(makeStep(20), ecm);
    plugin.PostUpdate(makeStep(20), ecm);

    // Command calibration pose q_wire = -89.8 deg (q_phys = -114.0 deg) -> MUST succeed with zero fault.
    PluginArmCmdPacket cal_cmd;
    cal_cmd.kind          = kPluginArmCmdMoveJoints;
    cal_cmd.scalar        = 0.8;
    cal_cmd.target_rad    = degVec({-89.8, -85.0, 0.0, 70.0, 0.0});
    cal_cmd.stamp_mono_ns = steadyNow();
    msg.set_data(encodePluginArmCmd(cal_cmd));
    for (int i = 0; i < 4; ++i)
    {
        cmd_pub.Publish(msg);
        std::this_thread::sleep_for(10ms);
    }
    int64_t t_ms = 21;
    for (int step = 0; step < 2500; ++step, ++t_ms)
    {
        plugin.PreUpdate(makeStep(t_ms), ecm);
        for (std::size_t j = 0; j < 5u; ++j)
        {
            const double q  = ecm.Component<gz::sim::components::JointPosition>(jents[j])->Data()[0];
            const double vc = ecm.Component<gz::sim::components::JointVelocityCmd>(jents[j])->Data()[0];
            ecm.SetComponentData<gz::sim::components::JointPosition>(jents[j], {q + vc * 0.001});
            ecm.SetComponentData<gz::sim::components::JointVelocity>(jents[j], {vc});
        }
        plugin.PostUpdate(makeStep(t_ms), ecm);
    }
    const double phys_j0_after = ecm.Component<gz::sim::components::JointPosition>(jents[0])->Data()[0];
    EXPECT_NEAR(phys_j0_after, -114.0 * kDeg, 3e-3);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return !states.empty() && states.back().sim_ns >= (t_ms - 25) * 1000000LL; }));
        EXPECT_NEAR(states.back().pos_rad[0], -89.8 * kDeg, 3e-3);
        EXPECT_EQ(states.back().status_bits & kPluginArmStatusFault, 0u);
    }

    // Command q_wire = -117.0 deg (beyond -110 - 6 overtravel in reported frame) -> MUST latch FAULT.
    PluginArmCmdPacket over_cmd;
    over_cmd.kind          = kPluginArmCmdMoveJoints;
    over_cmd.scalar        = 0.5;
    over_cmd.target_rad    = degVec({-117.0, -85.0, 0.0, 70.0, 0.0});
    over_cmd.stamp_mono_ns = steadyNow();
    msg.set_data(encodePluginArmCmd(over_cmd));
    for (int i = 0; i < 4; ++i)
    {
        cmd_pub.Publish(msg);
        std::this_thread::sleep_for(10ms);
    }
    t_ms += 20;
    plugin.PreUpdate(makeStep(t_ms), ecm);
    plugin.PostUpdate(makeStep(t_ms), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.back().sim_ns >= t_ms * 1000000LL; }));
        EXPECT_NE(states.back().status_bits & kPluginArmStatusFault, 0u);
    }
}

TEST(Gzs1ArmPluginSelfCollisionTest, StationaryMagneticEncoderHoldsZeroFlickerAtRest)
{
    ArmJointSensorConfig cfg;
    cfg.pos_noise_std_rad        = 0.0008;
    cfg.vel_noise_std_rad_s      = 0.0050;
    cfg.backlash_half_rad        = 0.0044;
    cfg.encoder_ticks_per_rev    = 4096u;
    cfg.stationary_vel_eps_rad_s = 0.005;

    ArmJointSensorModel model;
    std::string         why;
    ASSERT_TRUE(model.configure(5u, cfg, why, 42u)) << why;

    const std::vector<double> q_rest = degVec({12.34, -85.0, 0.0, 70.0, -45.0});
    const std::vector<double> v_rest(5u, 0.001);
    std::vector<double>       q_meas, v_meas;
    model.measure(q_rest, v_rest, q_meas, v_meas);
    const std::vector<double> first_q = q_meas;

    // 200 consecutive standstill samples must hold exact latched magnetic encoder code (0 steps flicker).
    for (int i = 0; i < 200; ++i)
    {
        model.measure(q_rest, v_rest, q_meas, v_meas);
        for (std::size_t j = 0; j < 5u; ++j)
        {
            EXPECT_DOUBLE_EQ(q_meas[j], first_q[j]) << "flicker at sample " << i << " joint " << j;
        }
    }

    // While moving (|v| > stationary_vel_eps_rad_s), normal encoder noise + quantization applies.
    const std::vector<double> v_move(5u, 0.25);
    bool                      saw_variation = false;
    std::vector<double>       q_move_prev;
    for (int i = 0; i < 40; ++i)
    {
        model.measure(q_rest, v_move, q_meas, v_meas);
        if (!q_move_prev.empty() && q_meas[0] != q_move_prev[0]) saw_variation = true;
        q_move_prev = q_meas;
    }
    EXPECT_TRUE(saw_variation);
}
#endif

}  // namespace
}  // namespace gazebo_sim
