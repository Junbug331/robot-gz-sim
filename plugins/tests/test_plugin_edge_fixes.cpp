// Unit and plugin tests for arm/gripper pause and rewind safety, fisheye CameraInfo
// distortion model selection, and recursive nested-model mass lookup.

#include "FisheyeCameraPlugin.h"
#include "Gzs1ArmPlugin.h"
#include "Gzs1GripperPlugin.h"
#include "OrgoDeckMassLookup.h"
#include "gazebo_sim_policy/ArmTrajectoryController.h"
#include "gazebo_sim_policy/GripperForceController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <gz/math/Inertial.hh>
#include <gz/math/MassMatrix3.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/bytes.pb.h>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/Uuid.hh>
#include <sdf/Root.hh>

namespace
{

using namespace gazebo_sim;
using namespace std::chrono_literals;

int64_t steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::shared_ptr<sdf::Element> parsePluginElement(const std::string &plugin_xml)
{
    const std::string full =
        "<sdf version='1.9'><world name='w'><model name='m'><link name='base_link'/>" + plugin_xml +
        "</model></world></sdf>";
    sdf::Root         root;
    const sdf::Errors errs = root.LoadSdfString(full);
    EXPECT_TRUE(errs.empty()) << (errs.empty() ? "" : errs.front().Message());
    return root.Element()->GetElement("world")->GetElement("model")->GetElement("plugin");
}

gz::sim::UpdateInfo makeStep(int64_t sim_ms, int64_t dt_ms, bool paused = false)
{
    gz::sim::UpdateInfo info;
    info.simTime = std::chrono::milliseconds(sim_ms);
    info.dt      = std::chrono::milliseconds(dt_ms);
    info.paused  = paused;
    return info;
}

TEST(Gzs1ArmPluginPauseAndRewindTest, DiscardsCommandsSentWhilePausedAndRecoversPublishOnRewind)
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;

    const auto world_ent = ecm.CreateEntity();
    ecm.CreateComponent(world_ent, gz::sim::components::World());
    const auto model_ent = ecm.CreateEntity();
    ecm.CreateComponent(model_ent, gz::sim::components::Model());
    ecm.CreateComponent(model_ent, gz::sim::components::Name("arm_pause_rewind"));
    ecm.CreateComponent(model_ent, gz::sim::components::ParentEntity(world_ent));

    for (const char *jname : {"arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"})
    {
        const auto je = ecm.CreateEntity();
        ecm.CreateComponent(je, gz::sim::components::Joint());
        ecm.CreateComponent(je, gz::sim::components::Name(jname));
        ecm.CreateComponent(je, gz::sim::components::ParentEntity(model_ent));
    }

    const std::string cmd_topic   = "/test/arm_pr/cmd";
    const std::string state_topic = "/test/arm_pr/state";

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

    Gzs1ArmPlugin plugin;
    plugin.Configure(
        model_ent,
        parsePluginElement(
            "<plugin filename='libGzs1ArmPlugin.so' name='gazebo_sim::Gzs1ArmPlugin'>"
            "<model_id>arm</model_id>"
            "<cmd_topic>" + cmd_topic + "</cmd_topic>"
            "<state_topic>" + state_topic + "</state_topic>"
            "<joint_names>arm_j1 arm_j2 arm_j3 arm_j4 arm_j5 arm_j6</joint_names>"
            "<init_pos_deg>0 -90 110 -110 -90 0</init_pos_deg>"
            "<state_rate_hz>50.0</state_rate_hz>"
            "</plugin>"),
        ecm, event_mgr);

    // Allow gz-transport local discovery to settle.
    std::this_thread::sleep_for(50ms);

    // 1. Initial unpaused step publishes disabled state at t = 20 ms.
    plugin.PreUpdate(makeStep(20, 1, false), ecm);
    plugin.PostUpdate(makeStep(20, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return !states.empty(); }));
        EXPECT_EQ(states.back().status_bits & kPluginArmStatusEnabled, 0u);
    }

    // 2. While paused, publish ENABLE command and step paused PreUpdate; must NEVER execute on unpause.
    plugin.PreUpdate(makeStep(21, 1, true), ecm);
    PluginArmCmdPacket enable_cmd;
    enable_cmd.kind          = kPluginArmCmdEnable;
    enable_cmd.stamp_mono_ns = steadyNowNs();
    gz::msgs::Bytes cmd_msg;
    cmd_msg.set_data(encodePluginArmCmd(enable_cmd));
    for (int i = 0; i < 5; ++i)
    {
        cmd_pub.Publish(cmd_msg);
        std::this_thread::sleep_for(10ms);
        plugin.PreUpdate(makeStep(21, 1, true), ecm);
    }

    plugin.PreUpdate(makeStep(40, 1, false), ecm);
    plugin.PostUpdate(makeStep(40, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.size() >= 2u && states.back().sim_ns == 40000000LL; }));
        EXPECT_EQ(states.back().status_bits & kPluginArmStatusEnabled, 0u)
            << "command sent while paused must be discarded and not execute on unpause";
    }

    // 3. Fresh command after unpause enables normally.
    enable_cmd.stamp_mono_ns = steadyNowNs();
    cmd_msg.set_data(encodePluginArmCmd(enable_cmd));
    for (int i = 0; i < 5; ++i)
    {
        cmd_pub.Publish(cmd_msg);
        std::this_thread::sleep_for(10ms);
    }
    plugin.PreUpdate(makeStep(60, 1, false), ecm);
    plugin.PostUpdate(makeStep(60, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.back().sim_ns == 60000000LL; }));
        EXPECT_NE(states.back().status_bits & kPluginArmStatusEnabled, 0u);
    }

    // 4. Advance to 5000 ms, then rewind sim time to 10 ms without Reset: publish must recover immediately.
    plugin.PostUpdate(makeStep(5000, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.back().sim_ns == 5000000000LL; }));
    }

    plugin.PostUpdate(makeStep(10, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 1s, [&] { return states.back().sim_ns == 10000000LL; }))
            << "arm state publishing must recover immediately after sim-time rewind";
    }
}

TEST(Gzs1GripperPluginPauseAndRewindTest, DiscardsCommandsSentWhilePausedAndRecoversPublishOnRewind)
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;

    const auto world_ent = ecm.CreateEntity();
    ecm.CreateComponent(world_ent, gz::sim::components::World());
    const auto model_ent = ecm.CreateEntity();
    ecm.CreateComponent(model_ent, gz::sim::components::Model());
    ecm.CreateComponent(model_ent, gz::sim::components::Name("gripper_pause_rewind"));
    ecm.CreateComponent(model_ent, gz::sim::components::ParentEntity(world_ent));

    const auto j_left = ecm.CreateEntity();
    ecm.CreateComponent(j_left, gz::sim::components::Joint());
    ecm.CreateComponent(j_left, gz::sim::components::Name("gripper_left_joint"));
    ecm.CreateComponent(j_left, gz::sim::components::ParentEntity(model_ent));

    const auto j_right = ecm.CreateEntity();
    ecm.CreateComponent(j_right, gz::sim::components::Joint());
    ecm.CreateComponent(j_right, gz::sim::components::Name("gripper_right_joint"));
    ecm.CreateComponent(j_right, gz::sim::components::ParentEntity(model_ent));

    const std::string cmd_topic   = "/test/gripper_pr/cmd";
    const std::string state_topic = "/test/gripper_pr/state";

    std::mutex                            mtx;
    std::condition_variable               cv;
    std::vector<PluginGripperStatePacket> states;
    gz::transport::Node                   node;
    node.Subscribe(state_topic, std::function<void(const gz::msgs::Bytes &)>([&](const gz::msgs::Bytes &msg) {
                       PluginGripperStatePacket pkt;
                       if (decodePluginGripperState(msg.data(), pkt))
                       {
                           std::lock_guard<std::mutex> lock(mtx);
                           states.push_back(pkt);
                           cv.notify_all();
                       }
                   }));
    auto cmd_pub = node.Advertise<gz::msgs::Bytes>(cmd_topic);

    Gzs1GripperPlugin plugin;
    plugin.Configure(
        model_ent,
        parsePluginElement(
            "<plugin filename='libGzs1GripperPlugin.so' name='gazebo_sim::Gzs1GripperPlugin'>"
            "<cmd_topic>" + cmd_topic + "</cmd_topic>"
            "<state_topic>" + state_topic + "</state_topic>"
            "<primary_joint>gripper_left_joint</primary_joint>"
            "<mimic_joint>gripper_right_joint</mimic_joint>"
            "<mimic_multiplier>1.0</mimic_multiplier>"
            "<state_rate_hz>50.0</state_rate_hz>"
            "</plugin>"),
        ecm, event_mgr);

    std::this_thread::sleep_for(50ms);

    // 1. Initial unpaused step publishes disabled state at t = 20 ms.
    plugin.PreUpdate(makeStep(20, 1, false), ecm);
    plugin.PostUpdate(makeStep(20, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return !states.empty(); }));
        EXPECT_EQ(states.back().status_bits & kPluginGripperStatusEnabled, 0u);
    }

    // 2. While paused, publish ENABLE command; must be discarded and not execute on unpause.
    plugin.PreUpdate(makeStep(21, 1, true), ecm);
    PluginGripperCmdPacket enable_cmd;
    enable_cmd.kind            = kPluginGripperCmdEnable;
    enable_cmd.stamp_mono_ns   = steadyNowNs();
    gz::msgs::Bytes cmd_msg;
    cmd_msg.set_data(encodePluginGripperCmd(enable_cmd));
    for (int i = 0; i < 5; ++i)
    {
        cmd_pub.Publish(cmd_msg);
        std::this_thread::sleep_for(10ms);
        plugin.PreUpdate(makeStep(21, 1, true), ecm);
    }

    plugin.PreUpdate(makeStep(40, 1, false), ecm);
    plugin.PostUpdate(makeStep(40, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.size() >= 2u && states.back().sim_ns == 40000000LL; }));
        EXPECT_EQ(states.back().status_bits & kPluginGripperStatusEnabled, 0u)
            << "gripper command sent while paused must be discarded";
    }

    // 3. Fresh command after unpause enables normally.
    enable_cmd.stamp_mono_ns = steadyNowNs();
    cmd_msg.set_data(encodePluginGripperCmd(enable_cmd));
    for (int i = 0; i < 5; ++i)
    {
        cmd_pub.Publish(cmd_msg);
        std::this_thread::sleep_for(10ms);
    }
    plugin.PreUpdate(makeStep(60, 1, false), ecm);
    plugin.PostUpdate(makeStep(60, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.back().sim_ns == 60000000LL; }));
        EXPECT_NE(states.back().status_bits & kPluginGripperStatusEnabled, 0u);
    }

    // 4. Advance to 5000 ms, then rewind to 10 ms without Reset: publish must recover immediately.
    plugin.PostUpdate(makeStep(5000, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.back().sim_ns == 5000000000LL; }));
    }
    plugin.PostUpdate(makeStep(10, 1, false), ecm);
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, 1s, [&] { return states.back().sim_ns == 10000000LL; }))
            << "gripper state publishing must recover immediately after sim-time rewind";
    }
}

TEST(Gzs1GripperPluginPauseAndRewindTest, RefusesZeroMimicMultiplierInSdfConfigure)
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;

    const auto model_ent = ecm.CreateEntity();
    ecm.CreateComponent(model_ent, gz::sim::components::Model());
    ecm.CreateComponent(model_ent, gz::sim::components::Name("gripper_zero_mimic"));

    const auto j_left = ecm.CreateEntity();
    ecm.CreateComponent(j_left, gz::sim::components::Joint());
    ecm.CreateComponent(j_left, gz::sim::components::Name("gripper_left_joint"));
    ecm.CreateComponent(j_left, gz::sim::components::ParentEntity(model_ent));

    const auto j_right = ecm.CreateEntity();
    ecm.CreateComponent(j_right, gz::sim::components::Joint());
    ecm.CreateComponent(j_right, gz::sim::components::Name("gripper_right_joint"));
    ecm.CreateComponent(j_right, gz::sim::components::ParentEntity(model_ent));

    Gzs1GripperPlugin plugin;
    plugin.Configure(
        model_ent,
        parsePluginElement(
            "<plugin filename='libGzs1GripperPlugin.so' name='gazebo_sim::Gzs1GripperPlugin'>"
            "<cmd_topic>/test/gripper_bad_mimic/cmd</cmd_topic>"
            "<state_topic>/test/gripper_bad_mimic/state</state_topic>"
            "<primary_joint>gripper_left_joint</primary_joint>"
            "<mimic_joint>gripper_right_joint</mimic_joint>"
            "<mimic_multiplier>0.0</mimic_multiplier>"
            "</plugin>"),
        ecm, event_mgr);

    // Plugin must refuse configuration instead of attaching JointForceCmd and dividing by zero.
    plugin.PreUpdate(makeStep(10, 1, false), ecm);
    EXPECT_EQ(ecm.Component<gz::sim::components::JointForceCmd>(j_left), nullptr);
}

TEST(FisheyeCameraPluginDistortionTest, EmitsRationalPolynomial8TermsWhenK4K5K6NonZeroAndKeepsPlumbBob5Terms)
{
    auto runCase = [&](const std::string &tag, double k4, double k5, double k6,
                       gz::msgs::CameraInfo::Distortion::DistortionModelType expected_model,
                       int expected_k_size) {
        gz::sim::EntityComponentManager ecm;
        gz::sim::EventManager           event_mgr;
        const auto                      model_ent = ecm.CreateEntity();
        ecm.CreateComponent(model_ent, gz::sim::components::Model());

        const std::string in_topic   = "/test/fisheye_dist/" + tag + "/raw";
        const std::string out_topic  = "/test/fisheye_dist/" + tag + "/img";
        const std::string info_topic = "/test/fisheye_dist/" + tag + "/info";

        std::mutex              mtx;
        std::condition_variable cv;
        bool                    got_info = false;
        gz::msgs::CameraInfo    rx_info;

        gz::transport::Node node;
        node.Subscribe(info_topic, std::function<void(const gz::msgs::CameraInfo &)>([&](const gz::msgs::CameraInfo &m) {
                           std::lock_guard<std::mutex> lock(mtx);
                           rx_info  = m;
                           got_info = true;
                           cv.notify_all();
                       }));
        auto raw_pub = node.Advertise<gz::msgs::Image>(in_topic);

        FisheyeCameraPlugin plugin;
        plugin.Configure(
            model_ent,
            parsePluginElement(
                "<plugin filename='libFisheyeCameraPlugin.so' name='gazebo_sim::FisheyeCameraPlugin'>"
                "<input_topic>" + in_topic + "</input_topic>"
                "<output_topic>" + out_topic + "</output_topic>"
                "<output_camera_info_topic>" + info_topic + "</output_camera_info_topic>"
                "<lens_model>standard</lens_model>"
                "<width>8</width><height>8</height>"
                "<calib_width>8</calib_width><calib_height>8</calib_height>"
                "<raw_width>8</raw_width><raw_height>8</raw_height>"
                "<fx>6.0</fx><fy>6.0</fy><cx>4.0</cx><cy>4.0</cy>"
                "<k1>-0.1</k1><k2>0.02</k2><p1>0.001</p1><p2>-0.002</p2><k3>0.003</k3>"
                "<k4>" + std::to_string(k4) + "</k4>"
                "<k5>" + std::to_string(k5) + "</k5>"
                "<k6>" + std::to_string(k6) + "</k6>"
                "</plugin>"),
            ecm, event_mgr);

        std::this_thread::sleep_for(50ms);

        gz::msgs::Image raw;
        raw.set_width(8u);
        raw.set_height(8u);
        raw.set_step(24u);
        raw.set_pixel_format_type(gz::msgs::PixelFormatType::RGB_INT8);
        raw.mutable_data()->assign(8u * 8u * 3u, static_cast<char>(128));
        for (int i = 0; i < 5; ++i)
        {
            raw_pub.Publish(raw);
            std::unique_lock<std::mutex> lock(mtx);
            if (cv.wait_for(lock, 100ms, [&] { return got_info; })) break;
        }

        ASSERT_TRUE(got_info) << "no CameraInfo received for " << tag;
        EXPECT_EQ(rx_info.distortion().model(), expected_model) << tag;
        ASSERT_EQ(rx_info.distortion().k_size(), expected_k_size) << tag;
        EXPECT_DOUBLE_EQ(rx_info.distortion().k(0), -0.1);
        EXPECT_DOUBLE_EQ(rx_info.distortion().k(1), 0.02);
        EXPECT_DOUBLE_EQ(rx_info.distortion().k(2), 0.001);
        EXPECT_DOUBLE_EQ(rx_info.distortion().k(3), -0.002);
        EXPECT_DOUBLE_EQ(rx_info.distortion().k(4), 0.003);
        if (expected_k_size == 8)
        {
            EXPECT_DOUBLE_EQ(rx_info.distortion().k(5), k4);
            EXPECT_DOUBLE_EQ(rx_info.distortion().k(6), k5);
            EXPECT_DOUBLE_EQ(rx_info.distortion().k(7), k6);
        }
    };

    runCase("plumb_bob", 0.0, 0.0, 0.0, gz::msgs::CameraInfo::Distortion::PLUMB_BOB, 5);
    runCase("rational_k4", 0.15, 0.0, 0.0, gz::msgs::CameraInfo::Distortion::RATIONAL_POLYNOMIAL, 8);
    runCase("rational_k5", 0.0, -0.04, 0.0, gz::msgs::CameraInfo::Distortion::RATIONAL_POLYNOMIAL, 8);
    runCase("rational_k6", 0.0, 0.0, 0.007, gz::msgs::CameraInfo::Distortion::RATIONAL_POLYNOMIAL, 8);
}

TEST(FisheyeCameraPluginMotionBlurTest, TracksBaseLinkYawRateAndClearsOnPauseAndReset)
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;
    const auto                      model_ent = ecm.CreateEntity();
    ecm.CreateComponent(model_ent, gz::sim::components::Model());
    ecm.CreateComponent(model_ent, gz::sim::components::Name("cart_blur"));
    ecm.CreateComponent(model_ent, gz::sim::components::Pose(gz::math::Pose3d::Zero));

    const auto base_link = ecm.CreateEntity();
    ecm.CreateComponent(base_link, gz::sim::components::Link());
    ecm.CreateComponent(base_link, gz::sim::components::Name("base_link"));
    ecm.CreateComponent(base_link, gz::sim::components::ParentEntity(model_ent));
    ecm.CreateComponent(base_link, gz::sim::components::Pose(gz::math::Pose3d::Zero));

    FisheyeCameraPlugin plugin_on;
    plugin_on.Configure(
        model_ent,
        parsePluginElement(
            "<plugin filename='libFisheyeCameraPlugin.so' name='gazebo_sim::FisheyeCameraPlugin'>"
            "<input_topic>/test/fisheye_blur/on/raw</input_topic>"
            "<output_topic>/test/fisheye_blur/on/img</output_topic>"
            "<output_camera_info_topic>/test/fisheye_blur/on/info</output_camera_info_topic>"
            "<width>8</width><height>8</height>"
            "<calib_width>8</calib_width><calib_height>8</calib_height>"
            "<raw_width>8</raw_width><raw_height>8</raw_height>"
            "<fx>6.0</fx><fy>6.0</fy><cx>4.0</cx><cy>4.0</cy>"
            "<motion_blur_shutter_s>0.008</motion_blur_shutter_s>"
            "</plugin>"),
        ecm, event_mgr);

    FisheyeCameraPlugin plugin_off;
    plugin_off.Configure(
        model_ent,
        parsePluginElement(
            "<plugin filename='libFisheyeCameraPlugin.so' name='gazebo_sim::FisheyeCameraPlugin'>"
            "<input_topic>/test/fisheye_blur/off/raw</input_topic>"
            "<output_topic>/test/fisheye_blur/off/img</output_topic>"
            "<output_camera_info_topic>/test/fisheye_blur/off/info</output_camera_info_topic>"
            "<width>8</width><height>8</height>"
            "<calib_width>8</calib_width><calib_height>8</calib_height>"
            "<raw_width>8</raw_width><raw_height>8</raw_height>"
            "<fx>6.0</fx><fy>6.0</fy><cx>4.0</cx><cy>4.0</cy>"
            "</plugin>"),
        ecm, event_mgr);

    // Rotate base_link at +1.0 rad/s (0.01 rad per 10 ms step).
    for (int step = 1; step <= 5; ++step)
    {
        const double yaw = 0.01 * static_cast<double>(step);
        ecm.SetComponentData<gz::sim::components::Pose>(base_link, gz::math::Pose3d(0, 0, 0, 0, 0, yaw));
        plugin_on.PostUpdate(makeStep(step * 10, 10, false), ecm);
        plugin_off.PostUpdate(makeStep(step * 10, 10, false), ecm);
    }
    EXPECT_NEAR(plugin_on.latestYawRateRadps(), 1.0, 1e-3);
    EXPECT_DOUBLE_EQ(plugin_off.latestYawRateRadps(), 0.0);

    // Pause clears stored yaw rate immediately.
    plugin_on.PostUpdate(makeStep(60, 10, true), ecm);
    EXPECT_DOUBLE_EQ(plugin_on.latestYawRateRadps(), 0.0);

    // Resume rotating, then Reset clears stored yaw rate cleanly.
    ecm.SetComponentData<gz::sim::components::Pose>(base_link, gz::math::Pose3d(0, 0, 0, 0, 0, 0.10));
    plugin_on.PostUpdate(makeStep(70, 10, false), ecm);
    ecm.SetComponentData<gz::sim::components::Pose>(base_link, gz::math::Pose3d(0, 0, 0, 0, 0, 0.11));
    plugin_on.PostUpdate(makeStep(80, 10, false), ecm);
    EXPECT_NEAR(plugin_on.latestYawRateRadps(), 1.0, 1e-3);

    plugin_on.Reset(makeStep(0, 0, false), ecm);
    EXPECT_DOUBLE_EQ(plugin_on.latestYawRateRadps(), 0.0);
}

TEST(OrgoDeckMassLookupTest, RecursivelySumsNestedChildModelsAndGuardsCyclesAndDepth)
{
    gz::sim::EntityComponentManager ecm;

    auto addLinkWithMass = [&](gz::sim::Entity parent_model, double mass_kg) {
        const auto link_ent = ecm.CreateEntity();
        ecm.CreateComponent(link_ent, gz::sim::components::Link());
        ecm.CreateComponent(link_ent, gz::sim::components::ParentEntity(parent_model));
        gz::math::MassMatrix3d mm;
        mm.SetMass(mass_kg);
        gz::math::Inertiald inertial;
        inertial.SetMassMatrix(mm);
        ecm.CreateComponent(link_ent, gz::sim::components::Inertial(inertial));
        return link_ent;
    };

    // 1. Flat model with two direct links + one invalid NaN link.
    const auto flat_model = ecm.CreateEntity();
    ecm.CreateComponent(flat_model, gz::sim::components::Model());
    addLinkWithMass(flat_model, 12.5);
    addLinkWithMass(flat_model, 7.5);
    addLinkWithMass(flat_model, std::numeric_limits<double>::quiet_NaN());
    EXPECT_DOUBLE_EQ(computeModelMassKg(flat_model, ecm), 20.0);

    // 2. 3-level nested model hierarchy (top pallet -> included crate -> inner box).
    const auto top_model = ecm.CreateEntity();
    ecm.CreateComponent(top_model, gz::sim::components::Model());
    addLinkWithMass(top_model, 15.0);

    const auto child_model = ecm.CreateEntity();
    ecm.CreateComponent(child_model, gz::sim::components::Model());
    ecm.CreateComponent(child_model, gz::sim::components::ParentEntity(top_model));
    addLinkWithMass(child_model, 25.0);

    const auto grandchild_model = ecm.CreateEntity();
    ecm.CreateComponent(grandchild_model, gz::sim::components::Model());
    ecm.CreateComponent(grandchild_model, gz::sim::components::ParentEntity(child_model));
    addLinkWithMass(grandchild_model, 10.5);

    EXPECT_DOUBLE_EQ(computeModelMassKg(top_model, ecm), 50.5);

    // 3. Synthetic cycle in ECM parent pointers must terminate without infinite recursion.
    const auto cyc_a = ecm.CreateEntity();
    const auto cyc_b = ecm.CreateEntity();
    ecm.CreateComponent(cyc_a, gz::sim::components::Model());
    ecm.CreateComponent(cyc_b, gz::sim::components::Model());
    ecm.CreateComponent(cyc_b, gz::sim::components::ParentEntity(cyc_a));
    ecm.CreateComponent(cyc_a, gz::sim::components::ParentEntity(cyc_b));
    addLinkWithMass(cyc_a, 3.0);
    addLinkWithMass(cyc_b, 4.0);
    EXPECT_DOUBLE_EQ(computeModelMassKg(cyc_a, ecm), 7.0);
}

}  // namespace

int main(int argc, char **argv)
{
    if (setenv("GZ_PARTITION", gz::transport::Uuid().ToString().c_str(), 1) != 0)
    {
        std::perror("setenv GZ_PARTITION");
        return 1;
    }
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
