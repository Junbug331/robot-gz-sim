// Integration tests linking DiffDriveFidelityPlugin and SweptLidarPlugin directly against a real
// gz::sim::EntityComponentManager to pin plugin invocation of WheelCommandPolicy, oversized-step
// zeroing, pause/resume command discard, refusal log rate limiting, and world-reset scan recovery.

#include "DiffDriveFidelityPlugin.h"
#include "SweptLidarPlugin.h"
#include "gazebo_sim_policy/ContactMonitorPolicy.h"
#include "gazebo_sim_policy/GroundTruthJsonMerge.h"
#include "gazebo_sim_policy/LidarAcquisitionTiming.h"
#include "gazebo_sim_policy/PluginWireCodec.h"
#include "gazebo_sim_policy/WallClockPauseTracker.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include <gtest/gtest.h>
#include <gz/math/Pose3.hh>
#include <gz/msgs/bytes.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/NodeOptions.hh>
#include <gz/transport/Uuid.hh>
#include <sdf/Box.hh>
#include <sdf/Geometry.hh>
#include <sdf/Root.hh>

namespace gazebo_sim
{

struct DiffDriveFidelityPluginTestAccess
{
    static void handleWheelCmd(DiffDriveFidelityPlugin &plugin, const gz::msgs::Bytes &msg)
    {
        plugin.handleWheelCmd(msg);
    }

    static void handleWheelFault(DiffDriveFidelityPlugin &plugin, const gz::msgs::StringMsg &msg)
    {
        plugin.handleWheelFault(msg);
    }
};

}  // namespace gazebo_sim

namespace
{

using namespace gazebo_sim;
using PluginTestAccess = gazebo_sim::DiffDriveFidelityPluginTestAccess;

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
    sdf::Root root;
    const sdf::Errors errs = root.LoadSdfString(full);
    EXPECT_TRUE(errs.empty()) << (errs.empty() ? "" : errs.front().Message());
    auto world = root.Element()->GetElement("world");
    auto model = world->GetElement("model");
    return model->GetElement("plugin");
}

struct RigFixture
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;
    gz::sim::Entity                 model_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 left_joint{gz::sim::kNullEntity};
    gz::sim::Entity                 right_joint{gz::sim::kNullEntity};
    gz::sim::Entity                 base_link{gz::sim::kNullEntity};
    gz::sim::Entity                 lidar_link{gz::sim::kNullEntity};

    RigFixture()
    {
        model_ent = ecm.CreateEntity();
        ecm.CreateComponent(model_ent, gz::sim::components::Model());
        ecm.CreateComponent(model_ent, gz::sim::components::Name("test_rig"));
        ecm.CreateComponent(model_ent, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        left_joint = ecm.CreateEntity();
        ecm.CreateComponent(left_joint, gz::sim::components::Joint());
        ecm.CreateComponent(left_joint, gz::sim::components::Name("left_wheel_joint"));
        ecm.CreateComponent(left_joint, gz::sim::components::ParentEntity(model_ent));

        right_joint = ecm.CreateEntity();
        ecm.CreateComponent(right_joint, gz::sim::components::Joint());
        ecm.CreateComponent(right_joint, gz::sim::components::Name("right_wheel_joint"));
        ecm.CreateComponent(right_joint, gz::sim::components::ParentEntity(model_ent));

        base_link = ecm.CreateEntity();
        ecm.CreateComponent(base_link, gz::sim::components::Link());
        ecm.CreateComponent(base_link, gz::sim::components::Name("base_link"));
        ecm.CreateComponent(base_link, gz::sim::components::ParentEntity(model_ent));
        ecm.CreateComponent(base_link, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        lidar_link = ecm.CreateEntity();
        ecm.CreateComponent(lidar_link, gz::sim::components::Link());
        ecm.CreateComponent(lidar_link, gz::sim::components::Name("lidar_0_link"));
        ecm.CreateComponent(lidar_link, gz::sim::components::ParentEntity(model_ent));
        ecm.CreateComponent(lidar_link, gz::sim::components::Pose(gz::math::Pose3d::Zero));
    }

    void addWall(const std::string &name, double cx, double cy, double sx, double sy)
    {
        const auto m = ecm.CreateEntity();
        ecm.CreateComponent(m, gz::sim::components::Model());
        ecm.CreateComponent(m, gz::sim::components::Name(name));
        ecm.CreateComponent(m, gz::sim::components::Pose(gz::math::Pose3d(cx, cy, 0.5, 0, 0, 0)));
        const auto l = ecm.CreateEntity();
        ecm.CreateComponent(l, gz::sim::components::Link());
        ecm.CreateComponent(l, gz::sim::components::ParentEntity(m));
        ecm.CreateComponent(l, gz::sim::components::Pose(gz::math::Pose3d::Zero));
        const auto c = ecm.CreateEntity();
        ecm.CreateComponent(c, gz::sim::components::Collision());
        ecm.CreateComponent(c, gz::sim::components::ParentEntity(l));
        ecm.CreateComponent(c, gz::sim::components::Pose(gz::math::Pose3d::Zero));
        sdf::Geometry geom;
        geom.SetType(sdf::GeometryType::BOX);
        sdf::Box box;
        box.SetSize(gz::math::Vector3d(sx, sy, 2.0));
        geom.SetBoxShape(box);
        ecm.CreateComponent(c, gz::sim::components::Geometry(geom));
    }

    void addSelfBox(const std::string &name, double cx, double cy, double cz, double sx, double sy, double sz)
    {
        const auto c = ecm.CreateEntity();
        ecm.CreateComponent(c, gz::sim::components::Collision());
        ecm.CreateComponent(c, gz::sim::components::Name(name));
        ecm.CreateComponent(c, gz::sim::components::ParentEntity(base_link));
        ecm.CreateComponent(c, gz::sim::components::Pose(gz::math::Pose3d(cx, cy, cz, 0, 0, 0)));
        sdf::Geometry geom;
        geom.SetType(sdf::GeometryType::BOX);
        sdf::Box box;
        box.SetSize(gz::math::Vector3d(sx, sy, sz));
        geom.SetBoxShape(box);
        ecm.CreateComponent(c, gz::sim::components::Geometry(geom));
    }

    double jointCmd(gz::sim::Entity joint) const
    {
        const auto *comp = ecm.Component<gz::sim::components::JointVelocityCmd>(joint);
        if (!comp || comp->Data().empty()) return 0.0;
        return comp->Data()[0];
    }

    double jointForceCmd(gz::sim::Entity joint) const
    {
        const auto *comp = ecm.Component<gz::sim::components::JointForceCmd>(joint);
        if (!comp || comp->Data().empty()) return 0.0;
        return comp->Data()[0];
    }
};

gz::msgs::Bytes makeCmdMsg(uint8_t enable_byte, uint32_t watchdog_ms, double left_vel_rad_s,
                           double right_vel_rad_s, double accel_limit_rad_s2, double decel_limit_rad_s2,
                           int64_t stamp_mono_ns)
{
    PluginWheelCmdPacket pkt;
    pkt.enable_byte        = enable_byte;
    pkt.watchdog_ms        = watchdog_ms;
    pkt.left_vel_rad_s     = left_vel_rad_s;
    pkt.right_vel_rad_s    = right_vel_rad_s;
    pkt.accel_limit_rad_s2 = accel_limit_rad_s2;
    pkt.decel_limit_rad_s2 = decel_limit_rad_s2;
    pkt.stamp_mono_ns      = stamp_mono_ns;
    gz::msgs::Bytes msg;
    msg.set_data(encodePluginWheelCmd(pkt));
    return msg;
}

gz::sim::UpdateInfo makeStep(int64_t sim_ms, int64_t dt_ms, bool paused = false)
{
    gz::sim::UpdateInfo info;
    info.simTime = std::chrono::milliseconds(sim_ms);
    info.dt      = std::chrono::milliseconds(dt_ms);
    info.paused  = paused;
    return info;
}

void configureDefaultPlugin(RigFixture &rig, DiffDriveFidelityPlugin &plugin, const std::string &tag,
                            double decel_limit_rad_s2 = 18.0, double tau_motor_s = 0.03)
{
    const std::string decel_tag =
        decel_limit_rad_s2 > 0.0
            ? ("<decel_limit_rad_s2>" + std::to_string(decel_limit_rad_s2) + "</decel_limit_rad_s2>")
            : std::string();
    const std::string tau_tag =
        tau_motor_s > 0.0 ? ("<tau_motor_s>" + std::to_string(tau_motor_s) + "</tau_motor_s>") : std::string();
    const std::string xml =
        "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
        "<cmd_topic>/test/" + tag + "/cmd</cmd_topic>"
        "<state_topic>/test/" + tag + "/state</state_topic>"
        "<ground_truth_topic>/test/" + tag + "/gt</ground_truth_topic>"
        "<fault_topic>/test/" + tag + "/fault</fault_topic>"
        "<accel_limit_rad_s2>14.0</accel_limit_rad_s2>" +
        decel_tag +
        "<max_wheel_speed_rad_s>25.0</max_wheel_speed_rad_s>" +
        tau_tag +
        "<deadband_rad_s>0.04</deadband_rad_s>"
        "<default_watchdog_ms>400</default_watchdog_ms>"
        "</plugin>";
    plugin.Configure(rig.model_ent, parsePluginElement(xml), rig.ecm, rig.event_mgr);
}

TEST(DiffDrivePluginPolicy, RejectsOverspeedAndRateLimitsRefusalLogs)
{
    RigFixture              rig;
    DiffDriveFidelityPlugin plugin;
    configureDefaultPlugin(rig, plugin, "overspeed");

    const int64_t now_ns = steadyNowNs();
    for (int k = 0; k < 10; ++k)
    {
        PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 50u, 500.0, 500.0, 1e9, 0.0, now_ns + k));
    }
    plugin.PreUpdate(makeStep(10, 1), rig.ecm);

    EXPECT_FALSE(plugin.lastAppliedEnabled());
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.left_joint), 0.0);
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.right_joint), 0.0);
    EXPECT_EQ(plugin.wheelCmdRefusalLogCount(), 1u);
}

TEST(DiffDrivePluginPolicy, ZeroesWheelsOnOversizedPhysicsStep)
{
    RigFixture              rig;
    DiffDriveFidelityPlugin plugin;
    configureDefaultPlugin(rig, plugin, "oversized_step");

    PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 6.0, 6.0, 50.0, 18.0, steadyNowNs()));
    for (int ms = 1; ms <= 50; ++ms)
    {
        plugin.PreUpdate(makeStep(ms, 1), rig.ecm);
    }
    ASSERT_TRUE(plugin.lastAppliedEnabled());
    ASSERT_GT(rig.jointCmd(rig.left_joint), 1.0);

    PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 6.0, 6.0, 50.0, 18.0, steadyNowNs()));
    plugin.PreUpdate(makeStep(200, 150), rig.ecm);

    EXPECT_FALSE(plugin.lastAppliedEnabled());
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.left_joint), 0.0);
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.right_joint), 0.0);
}

TEST(DiffDrivePluginPolicy, EnforcesWatchdogClampAndAnalyticalStopBoundInSimTime)
{
    const auto verify_for_cfg = [](const std::string &tag, double sdf_decel_rad_s2, double sdf_tau_s,
                                   double effective_decel_rad_s2, double effective_tau_s) {
        RigFixture              rig;
        DiffDriveFidelityPlugin plugin;
        configureDefaultPlugin(rig, plugin, tag, sdf_decel_rad_s2, sdf_tau_s);

        constexpr double kRigMaxRadS = 25.0;
        int64_t          sim_ms      = 0;
        for (int k = 0; k < 800; ++k)
        {
            if (k % 20 == 0)
            {
                PluginTestAccess::handleWheelCmd(
                    plugin, makeCmdMsg(1u, 30000u, -kRigMaxRadS, kRigMaxRadS, 100.0, 0.0,
                                       steadyNowNs()));
            }
            ++sim_ms;
            plugin.PreUpdate(makeStep(sim_ms, 1), rig.ecm);
        }
        const int64_t last_cmd_ms = sim_ms;
        ASSERT_TRUE(plugin.lastAppliedEnabled());
        ASSERT_GT(std::abs(rig.jointCmd(rig.left_joint)), 24.5);

        int64_t disable_ms = -1;
        int64_t zero_ms    = -1;
        for (int k = 0; k < 4000; ++k)
        {
            ++sim_ms;
            plugin.PreUpdate(makeStep(sim_ms, 1), rig.ecm);
            if (disable_ms < 0 && !plugin.lastAppliedEnabled()) disable_ms = sim_ms;
            if (disable_ms >= 0 && zero_ms < 0 && rig.jointCmd(rig.left_joint) == 0.0 &&
                rig.jointCmd(rig.right_joint) == 0.0)
            {
                zero_ms = sim_ms;
                break;
            }
        }

        const int64_t derived_bound_ms = static_cast<int64_t>(std::llround(
            computePostWatchdogStopBoundS(kRigMaxRadS, effective_decel_rad_s2, effective_tau_s, 0.001) *
            1000.0));
        ASSERT_GT(disable_ms, 0);
        ASSERT_GT(zero_ms, 0);
        EXPECT_LE(disable_ms - last_cmd_ms, static_cast<int64_t>(kMaxWatchdogMs) + 20);
        EXPECT_LE(zero_ms - disable_ms, derived_bound_ms);
    };

    const DiffDriveFidelityConfig defaults{};
    // Generic rig configured ramp & lag (18 rad/s^2, tau=0.03 s -> 1.578 s).
    verify_for_cfg("wd_stop_18_tau03", 18.0, 0.03, 18.0, 0.03);
    // Compiled plugin defaults (default_decel_rad_s2=16.0, tau_motor_s=0.04 -> 1.822 s).
    verify_for_cfg("wd_stop_compiled_defaults", 0.0, 0.0, defaults.default_decel_rad_s2, defaults.tau_motor_s);
}

TEST(DiffDrivePluginPolicy, RefusesStaleWireTimestampAndDiscardsPausedCommands)
{
    RigFixture              rig;
    DiffDriveFidelityPlugin plugin;
    configureDefaultPlugin(rig, plugin, "fresh_pause");

    // 1. Stale wire timestamp (> 400 ms old) must never enable the drive.
    PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 5.0, 5.0, 14.0, 18.0, steadyNowNs() - 900000000LL));
    plugin.PreUpdate(makeStep(10, 1), rig.ecm);
    EXPECT_FALSE(plugin.lastAppliedEnabled());
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.left_joint), 0.0);

    // 2. Command arriving while paused must be discarded and stay disabled on resume.
    plugin.PreUpdate(makeStep(20, 1, /*paused=*/true), rig.ecm);
    PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 6.0, 6.0, 14.0, 18.0, steadyNowNs()));
    plugin.PreUpdate(makeStep(21, 1, /*paused=*/false), rig.ecm);
    EXPECT_FALSE(plugin.lastAppliedEnabled());
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.left_joint), 0.0);

    // 3. Fresh command after resume enables normally.
    PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 6.0, 6.0, 50.0, 18.0, steadyNowNs()));
    for (int ms = 22; ms <= 40; ++ms)
    {
        plugin.PreUpdate(makeStep(ms, 1, /*paused=*/false), rig.ecm);
    }
    EXPECT_TRUE(plugin.lastAppliedEnabled());
    EXPECT_GT(rig.jointCmd(rig.left_joint), 0.2);

    // 4. Huge fault duration (> 86400 s) is refused without activating encoder dropout.
    gz::msgs::StringMsg huge_fault;
    huge_fault.set_data("8.0 1 0 1e12");
    PluginTestAccess::handleWheelFault(plugin, huge_fault);
    plugin.PostUpdate(makeStep(50, 10, /*paused=*/false), rig.ecm);
    EXPECT_GE(plugin.publishedWheelStateCount(), 1u);
    EXPECT_EQ(plugin.lastPublishedFaultMask(), 0u);
}

TEST(SweptLidarPolicy, ResumesPublishingImmediatelyAfterWorldReset)
{
    RigFixture       rig;
    SweptLidarPlugin lidar;
    const std::string swept_topic = "/test/lidar_reset/swept";
    const std::string xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<link_name>lidar_0_link</link_name>"
        "<sensor_id>0</sensor_id>"
        "<topic>/test/lidar_reset/scan</topic>"
        "<swept_topic>" + swept_topic + "</swept_topic>"
        "<fault_topic>/test/lidar_reset/fault</fault_topic>"
        "<num_beams>16</num_beams>"
        "<scan_rate_hz>10.0</scan_rate_hz>"
        "<slices_per_rev>2</slices_per_rev>"
        "</plugin>";
    lidar.Configure(rig.model_ent, parsePluginElement(xml), rig.ecm, rig.event_mgr);

    // Advance to 500 ms -> emits scans.
    for (int ms = 10; ms <= 500; ms += 10)
    {
        lidar.PostUpdate(makeStep(ms, 10), rig.ecm);
    }
    const uint64_t before_reset = lidar.publishedScanCount();
    ASSERT_GE(before_reset, 1u);

    // Rewind simTime back to 10 ms (world reset) and run only up to 250 ms (< 500 ms!).
    for (int ms = 10; ms <= 250; ms += 10)
    {
        lidar.PostUpdate(makeStep(ms, 10), rig.ecm);
    }
    EXPECT_GT(lidar.publishedScanCount(), before_reset);
}

TEST(SweptLidarPolicy, UpsideDownSimViewKeepsForwardArcAcross180Deg)
{
    RigFixture rig;
    // Mount lidar_0 at a measured trolley yaw (-90.873 deg) with upside_down=true and sim_view_deg [2.8, 181.0].
    rig.ecm.SetComponentData<gz::sim::components::Pose>(
        rig.lidar_link, gz::math::Pose3d(0.415885, 0.001126, 0.135, 0.0, 0.0, -1.586029));

    rig.addWall("front_wall", 3.0, 0.0, 0.2, 8.0);   // forward (+X): inside [2.8, 181.0]
    rig.addWall("left_wall", 0.0, 3.0, 8.0, 0.2);    // left (+Y): crosses 180..181 deg edge
    rig.addWall("rear_wall", -3.0, 0.0, 0.2, 8.0);   // rear (-X): outside [2.8, 181.0], must stay 0

    SweptLidarPlugin lidar;
    const std::string xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<link_name>lidar_0_link</link_name>"
        "<sensor_id>0</sensor_id>"
        "<topic>/test/lidar_simview/scan</topic>"
        "<swept_topic>/test/lidar_simview/swept</swept_topic>"
        "<fault_topic>/test/lidar_simview/fault</fault_topic>"
        "<fov_min_deg>-180.0</fov_min_deg>"
        "<fov_max_deg>180.0</fov_max_deg>"
        "<num_beams>720</num_beams>"
        "<scan_rate_hz>10.0</scan_rate_hz>"
        "<sweep_direction>-1</sweep_direction>"
        "<range_noise_std_m>0.0</range_noise_std_m>"
        "<upside_down>true</upside_down>"
        "<sim_view_deg>2.8 181.0</sim_view_deg>"
        "<slices_per_rev>1</slices_per_rev>"
        "</plugin>";
    lidar.Configure(rig.model_ent, parsePluginElement(xml), rig.ecm, rig.event_mgr);

    for (int ms = 10; ms <= 120; ms += 10)
    {
        lidar.PostUpdate(makeStep(ms, 10), rig.ecm);
    }
    ASSERT_GE(lidar.publishedScanCount(), 1u);
    const auto &ranges = lidar.lastRangesM();
    ASSERT_EQ(ranges.size(), 720u);

    // Beam index for dev_bearing = +180 - i*0.5; phys_bearing = -dev_bearing = -180 + i*0.5.
    // Forward (+X in base) is phys_bearing = +90.873 deg -> i = 542 -> hits front_wall (~2.48 m).
    EXPECT_NEAR(ranges[542], 2.484, 0.05);
    // Past-180 edge: phys_bearing = +180.5 deg (dev=-180.5 -> i=1 -> phys=-179.5 deg = +180.5 deg) -> hits left_wall!
    EXPECT_GT(ranges[1], 2.0f);
    // Rear (-X in base) is phys_bearing = -90 deg -> i = 180 -> outside [2.8, 181.0], must be 0.
    EXPECT_FLOAT_EQ(ranges[180], 0.0f);

    // Full-circle edge: sim_view_deg [-180, 180] has span 360 deg (not 0) and passes both front and rear walls.
    SweptLidarPlugin full_circle_lidar;
    const std::string full_xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<link_name>lidar_0_link</link_name>"
        "<sensor_id>0</sensor_id>"
        "<topic>/test/lidar_simview_full/scan</topic>"
        "<swept_topic>/test/lidar_simview_full/swept</swept_topic>"
        "<fault_topic>/test/lidar_simview_full/fault</fault_topic>"
        "<fov_min_deg>-180.0</fov_min_deg>"
        "<fov_max_deg>180.0</fov_max_deg>"
        "<num_beams>720</num_beams>"
        "<scan_rate_hz>10.0</scan_rate_hz>"
        "<sweep_direction>-1</sweep_direction>"
        "<range_noise_std_m>0.0</range_noise_std_m>"
        "<upside_down>true</upside_down>"
        "<sim_view_deg>-180.0 180.0</sim_view_deg>"
        "<slices_per_rev>1</slices_per_rev>"
        "</plugin>";
    full_circle_lidar.Configure(rig.model_ent, parsePluginElement(full_xml), rig.ecm, rig.event_mgr);
    for (int ms = 10; ms <= 120; ms += 10)
    {
        full_circle_lidar.PostUpdate(makeStep(ms, 10), rig.ecm);
    }
    ASSERT_GE(full_circle_lidar.publishedScanCount(), 1u);
    const auto &full_ranges = full_circle_lidar.lastRangesM();
    ASSERT_EQ(full_ranges.size(), 720u);
    EXPECT_NEAR(full_ranges[542], 2.484, 0.05);
    EXPECT_GT(full_ranges[180], 2.0f);
}

TEST(SweptLidarPolicy, PhysicalSelfOcclusionDropsBlindZoneAndPreservesForwardWindow)
{
    RigFixture rig;
    // Calibrated upside-down trolley STL-27L pose at (0.415885, 0.001126, 0.135), yaw = -90.873 deg.
    rig.ecm.SetComponentData<gz::sim::components::Pose>(
        rig.lidar_link, gz::math::Pose3d(0.415885, 0.001126, 0.135, 0.0, 0.0, -1.586029));

    // Surrounding 4-wall room at +-3 m.
    rig.addWall("front_wall", 3.0, 0.0, 0.2, 8.0);
    rig.addWall("rear_wall", -3.0, 0.0, 0.2, 8.0);
    rig.addWall("left_wall", 0.0, 3.0, 8.0, 0.2);
    rig.addWall("right_wall", 0.0, -3.0, 8.0, 0.2);

    // Physical 3D shroud occluders on base_link matching trolley_cart.urdf.xacro (all inside min_range=0.03 m).
    rig.addSelfBox("base_link_collision_lidar_0_shroud_left", 0.396375, 0.034126, 0.135, 0.042749, 0.024, 0.019);
    rig.addSelfBox("base_link_collision_lidar_0_shroud_right", 0.396588, -0.031874, 0.135, 0.043176, 0.024, 0.019);
    rig.addSelfBox("base_link_collision_lidar_0_shroud_rear", 0.385943, 0.001126, 0.135, 0.021885, 0.045, 0.019);
    // Unmatched self collider (e.g. front_module_col) must remain ignored.
    rig.addSelfBox("front_module_col", 0.4075, 0.0, 0.158, 0.065, 0.190, 0.072);

    SweptLidarPlugin lidar;
    const std::string xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<link_name>lidar_0_link</link_name>"
        "<sensor_id>0</sensor_id>"
        "<topic>/test/lidar_phys_occ/scan</topic>"
        "<swept_topic>/test/lidar_phys_occ/swept</swept_topic>"
        "<fault_topic>/test/lidar_phys_occ/fault</fault_topic>"
        "<fov_min_deg>-180.0</fov_min_deg>"
        "<fov_max_deg>180.0</fov_max_deg>"
        "<num_beams>2160</num_beams>"
        "<scan_rate_hz>10.0</scan_rate_hz>"
        "<sweep_direction>-1</sweep_direction>"
        "<min_range_m>0.03</min_range_m>"
        "<max_range_m>25.0</max_range_m>"
        "<range_noise_std_m>0.0</range_noise_std_m>"
        "<upside_down>true</upside_down>"
        "<self_occlude_collision_pattern>lidar_0_shroud_</self_occlude_collision_pattern>"
        "<slices_per_rev>1</slices_per_rev>"
        "</plugin>";
    lidar.Configure(rig.model_ent, parsePluginElement(xml), rig.ecm, rig.event_mgr);

    for (int ms = 10; ms <= 120; ms += 10)
    {
        lidar.PostUpdate(makeStep(ms, 10), rig.ecm);
    }
    ASSERT_GE(lidar.publishedScanCount(), 1u);
    const auto &ranges = lidar.lastRangesM();
    ASSERT_EQ(ranges.size(), 2160u);

    int    valid_count = 0;
    double min_deg     = 360.0;
    double max_deg     = -360.0;
    for (uint32_t i = 0; i < 2160u; ++i)
    {
        const double dev_deg  = 180.0 - static_cast<double>(i) * (360.0 / 2160.0);
        double       phys_deg = std::fmod(-dev_deg, 360.0);
        if (phys_deg < 0.0) phys_deg += 360.0;
        if (ranges[i] > 0.0f)
        {
            ++valid_count;
            EXPECT_GT(ranges[i], 2.0f) << "no spurious close self-hit at phys_deg=" << phys_deg;
            min_deg = std::min(min_deg, phys_deg);
            max_deg = std::max(max_deg, phys_deg);
        }
    }
    EXPECT_EQ(valid_count, 1012);
    EXPECT_NEAR(min_deg, 7.167, 0.25);
    EXPECT_NEAR(max_deg, 175.667, 0.25);
    // Forward beam (phys_deg = +90.873 -> i = 1625) sees front wall (~2.48 m).
    EXPECT_NEAR(ranges[1625], 2.484, 0.05);
    // Rear beam (phys_deg = 270 -> i = 540) physically blocked inside <0.03 m blind zone -> 0.0.
    EXPECT_FLOAT_EQ(ranges[540], 0.0f);
}

TEST(SweptLidarPolicy, ActiveFanTimingAndRevolutionCadence)
{
    auto check = [](int min_deg, double max_deg, uint32_t beams, int hz, uint32_t slices,
                    int64_t span_ns, int64_t period_ns) {
        SCOPED_TRACE(::testing::Message() << beams << " beams, " << slices << " slices");
        RigFixture rig;
        std::mutex mutex;
        std::condition_variable received;
        std::vector<std::string> packets;
        gz::transport::Node observer;
        const auto topic = "/test/timing_" + std::to_string(beams) + "_" + std::to_string(slices);
        std::function<void(const gz::msgs::Bytes &)> on_scan = [&](const auto &msg) {
            std::lock_guard<std::mutex> lock(mutex);
            packets.push_back(msg.data());
            received.notify_one();
        };
        ASSERT_TRUE(observer.Subscribe(topic, on_scan));
        SweptLidarPlugin lidar;
        lidar.Configure(rig.model_ent, parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<swept_topic>" + topic + "</swept_topic><fov_min_deg>" + std::to_string(min_deg) +
            "</fov_min_deg><fov_max_deg>" + std::to_string(max_deg) +
            "</fov_max_deg><num_beams>" + std::to_string(beams) +
            "</num_beams><scan_rate_hz>" + std::to_string(hz) +
            "</scan_rate_hz><slices_per_rev>" + std::to_string(slices) + "</slices_per_rev></plugin>"),
            rig.ecm, rig.event_mgr);

        std::vector<int> published_ms;
        for (int ms = 1; ms <= 220 && published_ms.size() < 2; ++ms)
        {
            lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
            if (lidar.publishedScanCount() > published_ms.size()) published_ms.push_back(ms);
        }
        ASSERT_EQ(published_ms.size(), 2u);
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(received.wait_for(lock, std::chrono::seconds(2), [&] { return packets.size() == 2; }));
        int64_t expected_start_ns = 1000000 + (slices == 1 ? period_ns : 0);
        for (size_t frame = 0; frame < packets.size(); ++frame)
        {
            const auto &packet = packets[frame];
            const size_t base_bytes = 48u + 12u * beams;
            ASSERT_EQ(packet.size(), base_bytes + 24u);
            size_t cursor = 6;  // SWPT magic + sensor_id -> pad/flags uint16
            uint16_t pad_flags = 0;
            ASSERT_TRUE(detail::readLittleEndian(packet, cursor, pad_flags));
            EXPECT_EQ(pad_flags, static_cast<uint16_t>(kSweptPktFlagHasAcqMonoNs | kSweptPktFlagHasRangeBiasM));
            int64_t start_ns, end_ns;
            ASSERT_TRUE(detail::readLittleEndian(packet, cursor, start_ns));
            ASSERT_TRUE(detail::readLittleEndian(packet, cursor, end_ns));
            size_t trailer_cursor = base_bytes;
            int64_t acq_start_mono_ns = 0, acq_end_mono_ns = 0;
            double applied_range_bias_m = -1.0;
            ASSERT_TRUE(detail::readLittleEndian(packet, trailer_cursor, acq_start_mono_ns));
            ASSERT_TRUE(detail::readLittleEndian(packet, trailer_cursor, acq_end_mono_ns));
            ASSERT_TRUE(detail::readLittleEndian(packet, trailer_cursor, applied_range_bias_m));
            EXPECT_GT(acq_start_mono_ns, 0);
            EXPECT_LE(acq_start_mono_ns, acq_end_mono_ns);
            EXPECT_DOUBLE_EQ(applied_range_bias_m, 0.0);
            EXPECT_EQ(start_ns, expected_start_ns);
            EXPECT_EQ(end_ns - start_ns, span_ns);
            EXPECT_EQ(published_ms[frame], (expected_start_ns + span_ns + 999999) / 1000000);
            cursor = 28;  // angular increment
            float angle_step;
            ASSERT_TRUE(detail::readLittleEndian(packet, cursor, angle_step));
            cursor = 48 + 8 * beams;  // range and intensity arrays precede the offsets
            std::vector<int32_t> offsets(beams);
            for (auto &offset : offsets) ASSERT_TRUE(detail::readLittleEndian(packet, cursor, offset));
            EXPECT_EQ(offsets.front(), 0);
            EXPECT_EQ(offsets.back() - offsets.front(), span_ns / 1000);
            EXPECT_TRUE(std::is_sorted(offsets.begin(), offsets.end()));
            if (min_deg == -45 && slices > 1)
            {
                const double beam_us = double(offsets.back() - offsets.front()) / (beams - 1);
                EXPECT_NEAR(beam_us, 61.7284, 0.0001);
                EXPECT_NEAR(angle_step * 1e6 / (2 * M_PI * beam_us), 15.0, 0.0001);
                for (uint32_t k = 0; k < slices; ++k)
                    EXPECT_EQ(offsets[k * beams / slices], std::llround(k * 50000000.0 / (slices - 1)) / 1000);
            }
            expected_start_ns += period_ns;
        }
    };
    check(-45, 225, 811, 15, 20, 50000000, 66666667);
    check(-180, 180, 720, 10, 20, 99861111, 100000000);
    check(0, 359, 811, 15, 20, 66481482, 66666667);
    check(-45, 225, 811, 15, 1, 0, 66666667);
}

TEST(SweptLidarPolicy, RangeBiasTrailerSnapshotsAppliedBiasBeforeDriftStep)
{
    RigFixture rig;
    // Static wall at x = 4.0 m (thickness 0.2 m -> near face at x = 3.9 m).
    const auto wall_model = rig.ecm.CreateEntity();
    rig.ecm.CreateComponent(wall_model, gz::sim::components::Model());
    rig.ecm.CreateComponent(wall_model, gz::sim::components::Name("bias_test_wall"));
    rig.ecm.CreateComponent(wall_model, gz::sim::components::Pose(gz::math::Pose3d(4.0, 0.0, 0.2, 0.0, 0.0, 0.0)));
    const auto wall_link = rig.ecm.CreateEntity();
    rig.ecm.CreateComponent(wall_link, gz::sim::components::Link());
    rig.ecm.CreateComponent(wall_link, gz::sim::components::Name("link"));
    rig.ecm.CreateComponent(wall_link, gz::sim::components::ParentEntity(wall_model));
    rig.ecm.CreateComponent(wall_link, gz::sim::components::Pose(gz::math::Pose3d::Zero));
    const auto wall_col = rig.ecm.CreateEntity();
    rig.ecm.CreateComponent(wall_col, gz::sim::components::Collision());
    rig.ecm.CreateComponent(wall_col, gz::sim::components::Name("col"));
    rig.ecm.CreateComponent(wall_col, gz::sim::components::ParentEntity(wall_link));
    rig.ecm.CreateComponent(wall_col, gz::sim::components::Pose(gz::math::Pose3d::Zero));
    sdf::Geometry geom;
    geom.SetType(sdf::GeometryType::BOX);
    sdf::Box box;
    box.SetSize(gz::math::Vector3d(0.2, 6.0, 1.0));
    geom.SetBoxShape(box);
    rig.ecm.CreateComponent(wall_col, gz::sim::components::Geometry(geom));

    std::mutex               mutex;
    std::condition_variable  received;
    std::vector<std::string> packets;
    gz::transport::Node      observer;
    const std::string        topic = "/test/range_bias_trailer_order";
    std::function<void(const gz::msgs::Bytes &)> on_scan = [&](const auto &msg) {
        std::lock_guard<std::mutex> lock(mutex);
        packets.push_back(msg.data());
        received.notify_one();
    };
    ASSERT_TRUE(observer.Subscribe(topic, on_scan));

    constexpr uint32_t kBeams = 9u;
    SweptLidarPlugin   lidar;
    lidar.Configure(
        rig.model_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<swept_topic>" + topic + "</swept_topic>"
            "<fov_min_deg>-40</fov_min_deg><fov_max_deg>40</fov_max_deg>"
            "<num_beams>9</num_beams><scan_rate_hz>10</scan_rate_hz><slices_per_rev>3</slices_per_rev>"
            "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m>"
            "<range_bias_m>0.010</range_bias_m><range_bias_rw_std>0.008</range_bias_rw_std>"
            "<range_bias_corr_time_s>120.0</range_bias_corr_time_s><noise_seed>42</noise_seed>"
            "</plugin>"),
        rig.ecm, rig.event_mgr);

    for (int ms = 1; ms <= 400 && lidar.publishedScanCount() < 3u; ++ms)
    {
        lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
    }
    ASSERT_EQ(lidar.publishedScanCount(), 3u);
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(received.wait_for(lock, std::chrono::seconds(2), [&] { return packets.size() == 3u; }));

    constexpr double kTrueCenterDistM = 3.9;
    std::vector<double> reported_biases;
    for (size_t f = 0; f < packets.size(); ++f)
    {
        const auto &pkt        = packets[f];
        const size_t base_bytes = 48u + 12u * kBeams;
        ASSERT_EQ(pkt.size(), base_bytes + 24u);
        size_t   c_flags = 6u;
        uint16_t flags   = 0u;
        ASSERT_TRUE(detail::readLittleEndian(pkt, c_flags, flags));
        EXPECT_EQ(flags, static_cast<uint16_t>(kSweptPktFlagHasAcqMonoNs | kSweptPktFlagHasRangeBiasM));
        size_t c_mid_range = 48u + 4u * sizeof(float);  // beam 4 = 0 deg forward
        float  mid_range_m = 0.0f;
        ASSERT_TRUE(detail::readLittleEndian(pkt, c_mid_range, mid_range_m));
        size_t c_bias         = base_bytes + 16u;
        double reported_bias  = 0.0;
        ASSERT_TRUE(detail::readLittleEndian(pkt, c_bias, reported_bias));
        reported_biases.push_back(reported_bias);
        // The trailer must match the EXACT bias added to this scan's beams, not the next scan's step.
        EXPECT_NEAR(static_cast<double>(mid_range_m) - kTrueCenterDistM, reported_bias, 1e-4) << "frame=" << f;
    }
    EXPECT_DOUBLE_EQ(reported_biases[0], 0.010);
    EXPECT_NE(reported_biases[1], reported_biases[0]);
    EXPECT_NE(reported_biases[2], reported_biases[1]);
}

TEST(SweptLidarPolicy, GroundTruthLidarRangeBiasSuffixFormattingAndMerge)
{
    EXPECT_EQ(formatLidarRangeBiasGtSuffix({false, false}, {0.0, 0.0}), ",\"lidar_range_bias_m\":{}");
    EXPECT_EQ(formatLidarRangeBiasGtSuffix({true, false}, {-1e-9, 0.0}),
              ",\"lidar_range_bias_m\":{\"0\":0.000000}");
    EXPECT_EQ(formatLidarRangeBiasGtSuffix({true, true}, {0.001234, -0.0025}),
              ",\"lidar_range_bias_m\":{\"0\":0.001234,\"1\":-0.002500}");
    EXPECT_EQ(formatLidarRangeBiasGtSuffix({true, true}, {std::numeric_limits<double>::quiet_NaN(), 0.003}),
              ",\"lidar_range_bias_m\":{\"1\":0.003000}");
    const std::string merged = mergeGroundTruthJsonSuffixes(
        "{\"sim_time_ns\":1000,\"x\":1.0}",
        emptyContactsGtSuffix(),
        formatLidarRangeBiasGtSuffix({true, false}, {0.0015, 0.0}));
    EXPECT_EQ(merged,
              "{\"sim_time_ns\":1000,\"x\":1.0,\"contact_count\":0,\"contact_seq\":0,\"contacts\":[],"
              "\"lidar_range_bias_m\":{\"0\":0.001500}}");

    // Empty people list produces empty suffix (zero wire change when no person truth is published).
    EXPECT_EQ(formatPeopleTruthGtSuffix({}), "");

    ParsedPersonTruth p1{};
    ASSERT_TRUE(parsePersonTruthJson(
        "{\"sim_time_ns\":2500000000,\"id\":\"target_worker\",\"model\":\"walking_worker\","
        "\"role\":\"target\",\"x\":4.2500,\"y\":0.0000,\"z\":0.0000,\"yaw\":0.0000,"
        "\"vx\":0.8000,\"vy\":0.0000,\"speed_mps\":0.8000,\"paused\":false}",
        p1));
    EXPECT_EQ(p1.id, "target_worker");
    EXPECT_EQ(p1.model, "walking_worker");
    EXPECT_EQ(p1.role, "target");
    EXPECT_NEAR(p1.world_t_person_x_m, 4.25, 1e-6);
    EXPECT_NEAR(p1.speed_mps, 0.80, 1e-6);
    EXPECT_FALSE(parsePersonTruthJson("{\"id\":\"missing_fields\"}", p1));

    const std::string people_suffix = formatPeopleTruthGtSuffix({p1});
    EXPECT_NE(people_suffix.find("\"people\":[{\"id\":\"target_worker\""), std::string::npos);
    EXPECT_NE(people_suffix.find("\"speed_mps\":0.8000"), std::string::npos);

    ParsedPersonTruth p2{};
    ASSERT_TRUE(parsePersonTruthJson(
        "{\"sim_time_ns\":3000000000,\"id\":\"actor_2\",\"model\":\"human_actor_worker_olive\","
        "\"role\":\"passer\",\"x\":1.25,\"y\":-0.5,\"z\":0.0,\"yaw\":1.5708,"
        "\"vx\":0.0,\"vy\":-1.2e0,\"speed_mps\":1.2,"
        "\"actor_world_x\":1.26,\"actor_world_y\":-0.51,\"actor_world_z\":0.0,"
        "\"actor_world_yaw\":1.5708,\"actor_render_sim_time_ns\":2990000000}",
        p2));
    EXPECT_TRUE(p2.has_actor_world);
    EXPECT_EQ(p2.actor_render_sim_ns, 2990000000LL);
    const std::string two_suffix = formatPeopleTruthGtSuffix({p1, p2});
    EXPECT_NE(two_suffix.find("\"actor_world_x\":1.2600"), std::string::npos);
    EXPECT_NE(two_suffix.find("\"actor_render_sim_time_ns\":2990000000"), std::string::npos);
    // Legacy person truth without yield_state must omit both yield_state and waiting_for_robot.
    EXPECT_EQ(two_suffix.find("\"yield_state\""), std::string::npos);
    EXPECT_EQ(two_suffix.find("\"waiting_for_robot\""), std::string::npos);

    ParsedPersonTruth p3{};
    ASSERT_TRUE(parsePersonTruthJson(
        "{\"sim_time_ns\":3100000000,\"id\":\"worker_stop\",\"model\":\"walking_person\","
        "\"role\":\"person\",\"x\":4.0,\"y\":0.0,\"z\":0.0,\"yaw\":0.0,"
        "\"vx\":0.0,\"vy\":0.0,\"speed_mps\":0.0,\"paused\":true,"
        "\"yield_state\":\"waiting\",\"waiting_for_robot\":true}",
        p3));
    EXPECT_TRUE(p3.has_yield_state);
    EXPECT_EQ(p3.yield_state, "waiting");
    EXPECT_TRUE(p3.waiting_for_robot);
    const std::string stop_suffix = formatPeopleTruthGtSuffix({p3});
    EXPECT_NE(stop_suffix.find("\"yield_state\":\"waiting\",\"waiting_for_robot\":true"), std::string::npos);

    GroundTruthJsonFormatter gt_fmt;
    const std::string        gt0 = gt_fmt.format(1000000000LL, gz::math::Pose3d(1.0, -2.0, 0.0, 0.0, 0.0, 0.0), 0.02);
    EXPECT_EQ(gt0,
              "{\"sim_time_ns\":1000000000,\"x\":1.000000,\"y\":-2.000000,\"z\":0.000000,\"yaw\":0.000000,"
              "\"qx\":0.000000,\"qy\":0.000000,\"qz\":0.000000,\"qw\":1.000000,"
              "\"vx\":0.000000,\"vy\":0.000000,\"wz\":0.000000}");
    const std::string gt1 = gt_fmt.format(1020000000LL, gz::math::Pose3d(1.02, -2.0, 0.0, 0.0, 0.0, 0.01), 0.02);
    EXPECT_NE(gt1.find("\"sim_time_ns\":1020000000,\"x\":1.020000"), std::string::npos);
    EXPECT_NE(gt1.find("\"wz\":0.500000}"), std::string::npos);
}

TEST(SweptLidarPolicy, ContinuousBeamInterpMatchesFullCircleLds02AndLds03WithoutFinalSliceClamp)
{
    auto verify_full_circle = [](uint32_t beams, int hz, int32_t expected_last_us, int64_t expected_span_ns) {
        SCOPED_TRACE(::testing::Message() << beams << " beams @ " << hz << " Hz");
        RigFixture rig;
        std::mutex mutex;
        std::condition_variable received;
        std::vector<std::string> packets;
        gz::transport::Node observer;
        const auto topic = "/test/full_circle_" + std::to_string(beams) + "_" + std::to_string(hz);
        std::function<void(const gz::msgs::Bytes &)> on_scan = [&](const auto &msg) {
            std::lock_guard<std::mutex> lock(mutex);
            packets.push_back(msg.data());
            received.notify_one();
        };
        ASSERT_TRUE(observer.Subscribe(topic, on_scan));
        SweptLidarPlugin lidar;
        lidar.Configure(rig.model_ent, parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<swept_topic>" + topic + "</swept_topic><fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>"
            "<num_beams>" + std::to_string(beams) + "</num_beams><scan_rate_hz>" + std::to_string(hz) +
            "</scan_rate_hz><slices_per_rev>20</slices_per_rev>"
            "<continuous_beam_interp>true</continuous_beam_interp></plugin>"),
            rig.ecm, rig.event_mgr);

        const int max_ms = (2000 / hz) + 20;
        for (int ms = 1; ms <= max_ms && lidar.publishedScanCount() < 2u; ++ms)
            lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
        ASSERT_EQ(lidar.publishedScanCount(), 2u);
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(received.wait_for(lock, std::chrono::seconds(2), [&] { return packets.size() == 2u; }));

        const auto &packet = packets.back();
        size_t cursor = 8;
        int64_t start_ns = 0, end_ns = 0;
        ASSERT_TRUE(detail::readLittleEndian(packet, cursor, start_ns));
        ASSERT_TRUE(detail::readLittleEndian(packet, cursor, end_ns));
        EXPECT_EQ(end_ns - start_ns, expected_span_ns);

        cursor = 48 + 8 * beams;
        std::vector<int32_t> offsets(beams);
        for (auto &offset : offsets) ASSERT_TRUE(detail::readLittleEndian(packet, cursor, offset));
        EXPECT_EQ(offsets.front(), 0);
        EXPECT_EQ(offsets.back(), expected_last_us);
        EXPECT_TRUE(std::is_sorted(offsets.begin(), offsets.end()));
        // Final slice must advance strictly monotonically (no 19/20 * period clamp plateau).
        const uint32_t last_slice_begin = (19u * beams) / 20u;
        for (uint32_t i = last_slice_begin + 1u; i < beams; ++i)
            EXPECT_GT(offsets[i], offsets[i - 1u]) << "beam " << i;
        const double derived_beam_us = static_cast<double>(offsets.back() - offsets.front()) / (beams - 1u);
        const double derived_hz      = 1e6 / (derived_beam_us * static_cast<double>(beams));
        EXPECT_NEAR(derived_hz, static_cast<double>(hz), 1e-4);
    };
    verify_full_circle(360u, 5, 199444, 199444444LL);   // LDS-02 (G4)
    verify_full_circle(400u, 10, 99750, 99750000LL);    // LDS-03 (G5)
    verify_full_circle(2160u, 10, 99953, 99953704LL);   // STL-27L
}

TEST(SweptLidarPolicy, MovingRigCastsEachSliceAtItsOwnTick)
{
    RigFixture rig;
    rig.addWall("north_wall", 0.0, 3.1, 20.0, 0.2);   // near face y = +3.0 m
    rig.addWall("south_wall", 0.0, -3.1, 20.0, 0.2);  // near face y = -3.0 m

    std::mutex mutex;
    std::condition_variable received;
    std::string packet;
    gz::transport::Node observer;
    const std::string topic = "/test/moving_slices/swept";
    std::function<void(const gz::msgs::Bytes &)> on_scan = [&](const auto &msg) {
        std::lock_guard<std::mutex> lock(mutex);
        packet = msg.data();
        received.notify_one();
    };
    ASSERT_TRUE(observer.Subscribe(topic, on_scan));

    SweptLidarPlugin lidar;
    lidar.Configure(rig.model_ent, parsePluginElement(
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<swept_topic>" + topic + "</swept_topic>"
        "<fov_min_deg>-45.0</fov_min_deg><fov_max_deg>225.0</fov_max_deg>"
        "<num_beams>811</num_beams><scan_rate_hz>15.0</scan_rate_hz>"
        "<slices_per_rev>20</slices_per_rev><range_noise_std_m>0.0</range_noise_std_m>"
        "</plugin>"), rig.ecm, rig.event_mgr);

    for (int ms = 1; ms <= 60 && lidar.publishedScanCount() == 0; ++ms)
    {
        rig.ecm.SetComponentData<gz::sim::components::Pose>(
            rig.model_ent, gz::math::Pose3d(0.0, 0.001 * ms, 0.0, 0.0, 0.0, 0.0));
        lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
    }
    ASSERT_EQ(lidar.publishedScanCount(), 1u);
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(received.wait_for(lock, std::chrono::seconds(2), [&] { return !packet.empty(); }));
    ASSERT_EQ(packet.size(), 48u + 12u * 811u + 24u);

    std::vector<float> ranges(811);
    size_t cursor = 48;
    for (float &r : ranges) ASSERT_TRUE(detail::readLittleEndian(packet, cursor, r));

    // Check early, mid, and late slices against the rig's y = 0.001 * cast_ms pose.
    const std::pair<uint32_t, uint32_t> samples[] = {
        {0u, 0u}, {6u, 270u}, {10u, 405u}, {13u, 540u}, {19u, 810u},
    };
    for (const auto &[slice, beam] : samples)
    {
        ASSERT_GE(beam, (slice * 811u) / 20u);
        ASSERT_LT(beam, ((slice + 1u) * 811u) / 20u);
        const int64_t target_ns = 1000000 + std::llround(static_cast<double>(slice) * 50000000.0 / 19.0);
        const int64_t cast_ms = (target_ns + 999999) / 1000000;
        const double y_m = 0.001 * static_cast<double>(cast_ms);
        const double bearing_rad = (-45.0 + static_cast<double>(beam) * (270.0 / 810.0)) * (M_PI / 180.0);
        const double sin_b = std::sin(bearing_rad);
        const double expected_m = (sin_b > 0.0 ? (3.0 - y_m) : (3.0 + y_m)) / std::abs(sin_b);
        EXPECT_NEAR(ranges[beam], expected_m, 1e-4) << "beam=" << beam << " slice=" << slice;
    }
}

TEST(SweptLidarPolicy, SingleSlicePartialFovSkipsMissedRevolutions)
{
    RigFixture rig;
    std::mutex mutex;
    std::condition_variable received;
    std::vector<std::string> packets;
    gz::transport::Node observer;
    const std::string topic = "/test/single_slice_jump/swept";
    std::function<void(const gz::msgs::Bytes &)> on_scan = [&](const auto &msg) {
        std::lock_guard<std::mutex> lock(mutex);
        packets.push_back(msg.data());
        received.notify_one();
    };
    ASSERT_TRUE(observer.Subscribe(topic, on_scan));

    SweptLidarPlugin lidar;
    lidar.Configure(rig.model_ent, parsePluginElement(
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<swept_topic>" + topic + "</swept_topic>"
        "<fov_min_deg>-45.0</fov_min_deg><fov_max_deg>225.0</fov_max_deg>"
        "<num_beams>811</num_beams><scan_rate_hz>15.0</scan_rate_hz>"
        "<slices_per_rev>1</slices_per_rev></plugin>"), rig.ecm, rig.event_mgr);

    for (int ms = 1; ms <= 68; ++ms) lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
    ASSERT_EQ(lidar.publishedScanCount(), 1u);

    // Jump 500 ms ahead: must publish one current-revolution scan and not burst stale scans.
    lidar.PostUpdate(makeStep(568, 500), rig.ecm);
    ASSERT_EQ(lidar.publishedScanCount(), 2u);
    for (int ms = 569; ms <= 600; ++ms) lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
    EXPECT_EQ(lidar.publishedScanCount(), 2u);
    for (int ms = 601; ms <= 602; ++ms) lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
    ASSERT_EQ(lidar.publishedScanCount(), 3u);

    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(received.wait_for(lock, std::chrono::seconds(2), [&] { return packets.size() == 3u; }));
    const int64_t expected_stamps_ns[] = {67666667, 534333336, 601000003};
    for (size_t k = 0; k < 3u; ++k)
    {
        size_t cursor = 8;
        int64_t start_ns = 0, end_ns = 0;
        ASSERT_TRUE(detail::readLittleEndian(packets[k], cursor, start_ns));
        ASSERT_TRUE(detail::readLittleEndian(packets[k], cursor, end_ns));
        EXPECT_EQ(start_ns, expected_stamps_ns[k]);
        EXPECT_EQ(end_ns, expected_stamps_ns[k]);
    }
}

TEST(SweptLidarPolicy, NearFullArcCastsNextSliceZeroOnPublishTick)
{
    RigFixture rig;
    rig.addWall("east_wall", 3.1, 0.0, 0.2, 8.0);  // near face x = +3.0 m

    std::mutex mutex;
    std::condition_variable received;
    std::vector<std::string> packets;
    gz::transport::Node observer;
    const std::string topic = "/test/near_full_nonslip/swept";
    std::function<void(const gz::msgs::Bytes &)> on_scan = [&](const auto &msg) {
        std::lock_guard<std::mutex> lock(mutex);
        packets.push_back(msg.data());
        received.notify_one();
    };
    ASSERT_TRUE(observer.Subscribe(topic, on_scan));

    SweptLidarPlugin lidar;
    lidar.Configure(rig.model_ent, parsePluginElement(
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<swept_topic>" + topic + "</swept_topic>"
        "<fov_min_deg>0.0</fov_min_deg><fov_max_deg>359.0</fov_max_deg>"
        "<num_beams>811</num_beams><scan_rate_hz>15.0</scan_rate_hz>"
        "<slices_per_rev>20</slices_per_rev><range_noise_std_m>0.0</range_noise_std_m>"
        "</plugin>"), rig.ecm, rig.event_mgr);

    std::vector<int> published_ms;
    for (int ms = 1; ms <= 140 && published_ms.size() < 2u; ++ms)
    {
        rig.ecm.SetComponentData<gz::sim::components::Pose>(
            rig.model_ent, gz::math::Pose3d(0.001 * ms, 0.0, 0.0, 0.0, 0.0, 0.0));
        lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
        if (lidar.publishedScanCount() > published_ms.size()) published_ms.push_back(ms);
    }
    ASSERT_EQ(published_ms.size(), 2u);
    EXPECT_EQ(published_ms[0], 68);
    EXPECT_EQ(published_ms[1], 135);

    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(received.wait_for(lock, std::chrono::seconds(2), [&] { return packets.size() == 2u; }));
    float rev1_beam0 = 0.0f, rev2_beam0 = 0.0f;
    size_t cursor = 48;
    ASSERT_TRUE(detail::readLittleEndian(packets[0], cursor, rev1_beam0));
    cursor = 48;
    ASSERT_TRUE(detail::readLittleEndian(packets[1], cursor, rev2_beam0));
    lock.unlock();
    // Rev 1 slice 0 cast at ms=1 (x=0.001 m); rev 2 slice 0 due at 67.667 ms -> cast on publish tick ms=68 (x=0.068 m).
    EXPECT_NEAR(rev1_beam0, 2.999, 1e-4);
    EXPECT_NEAR(rev2_beam0, 2.932, 1e-4);

    // An oversized 150 ms step must still publish at most one scan on that tick.
    const uint64_t before_jump = lidar.publishedScanCount();
    lidar.PostUpdate(makeStep(285, 150), rig.ecm);
    EXPECT_LE(lidar.publishedScanCount() - before_jump, 1u);
}

TEST(SweptLidarPolicy, MarkerServicePreservesSweptPacket)
{
    using namespace std::chrono_literals;
    RigFixture rig;
    rig.addWall("wall", 3.0, 0.0, 0.2, 8.0);
    std::mutex mutex;
    std::condition_variable received;
    std::string packet;
    bool saw_rays = false;
    gz::transport::Node observer;
    std::vector<std::string> services;
    gz::transport::NodeOptions local_partition;
    ASSERT_TRUE(local_partition.SetPartition("gazebo_sim_local"));
    gz::transport::Node local_gui(local_partition);
    gz::transport::AdvertiseServiceOptions local_only;
    local_only.SetScope(gz::transport::Scope_t::PROCESS);
    std::function<void(const gz::msgs::Marker &)> ignore_marker = [](const auto &) {};
    ASSERT_TRUE(local_gui.Advertise("/marker", ignore_marker, local_only));
    local_gui.ServiceList(services);
    ASSERT_NE(std::find(services.begin(), services.end(), "/marker"), services.end());
    observer.ServiceList(services);
    ASSERT_EQ(std::count(services.begin(), services.end(), "/marker"), 0);

    std::function<void(const gz::msgs::Bytes &)> on_scan = [&](const auto &msg) {
        std::lock_guard<std::mutex> lock(mutex);
        packet = msg.data();
        received.notify_one();
    };
    ASSERT_TRUE(observer.Subscribe("/lidar_0/swept", on_scan));
    SweptLidarPlugin lidar;
    lidar.Configure(rig.model_ent, parsePluginElement(
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<num_beams>32</num_beams><slices_per_rev>2</slices_per_rev>"
        "<range_noise_std_m>0</range_noise_std_m></plugin>"), rig.ecm, rig.event_mgr);

    // Replay the same two simulation instants so every wire timestamp and beam offset matches.
    auto scan = [&] {
        {
            std::lock_guard<std::mutex> lock(mutex);
            packet.clear();
        }
        lidar.PostUpdate(makeStep(10, 1), rig.ecm);
        lidar.PostUpdate(makeStep(107, 1), rig.ecm);
        std::unique_lock<std::mutex> lock(mutex);
        received.wait_for(lock, 2s, [&] { return !packet.empty(); });
        return packet;
    };
    const std::string without_marker = scan();
    ASSERT_FALSE(without_marker.empty());
    std::function<void(const gz::msgs::Marker &)> on_marker = [&](const auto &marker) {
        std::lock_guard<std::mutex> lock(mutex);
        saw_rays = marker.point_size() >= 2;
        received.notify_one();
    };
    ASSERT_TRUE(observer.Advertise("/marker", on_marker));
    const auto deadline = std::chrono::steady_clock::now() + 6s;
    do
    {
        ASSERT_FALSE(scan().empty());
        std::unique_lock<std::mutex> lock(mutex);
        if (received.wait_for(lock, 100ms, [&] { return saw_rays; })) break;
    } while (std::chrono::steady_clock::now() < deadline);
    {
        std::lock_guard<std::mutex> lock(mutex);
        ASSERT_TRUE(saw_rays);
    }
    const std::string with_marker = scan();
    constexpr size_t kBasePacketBytes = 48u + 12u * 32u;
    ASSERT_EQ(without_marker.size(), kBasePacketBytes + 24u);
    ASSERT_EQ(with_marker.size(), kBasePacketBytes + 24u);
    EXPECT_EQ(with_marker.substr(0, kBasePacketBytes), without_marker.substr(0, kBasePacketBytes));
}

TEST(SweptLidarPolicy, CausalSe3SpinWithLeverArmMatchesAnalyticalWall)
{
    RigFixture rig;
    rig.addWall("east_wall", 4.1, 0.0, 0.2, 20.0);  // near face x = +4.0 m
    // Mount lidar_0_link at an off-center +0.58 m lever arm in model frame.
    constexpr double kLeverArmM = 0.58;
    rig.ecm.SetComponentData<gz::sim::components::Pose>(
        rig.lidar_link, gz::math::Pose3d(kLeverArmM, 0.0, 0.20, 0.0, 0.0, 0.0));

    SweptLidarPlugin lidar;
    lidar.Configure(rig.model_ent, parsePluginElement(
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<swept_topic>/test/causal_lever/swept</swept_topic>"
        "<fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>"
        "<num_beams>720</num_beams><scan_rate_hz>10.0</scan_rate_hz>"
        "<slices_per_rev>20</slices_per_rev><continuous_beam_interp>true</continuous_beam_interp>"
        "<range_noise_std_m>0.0</range_noise_std_m></plugin>"),
        rig.ecm, rig.event_mgr);

    constexpr double kOmegaRadS = 2.0;
    for (int ms = 1; ms <= 105 && lidar.publishedScanCount() == 0u; ++ms)
    {
        const double t_s = static_cast<double>(ms - 1) * 1e-3;
        rig.ecm.SetComponentData<gz::sim::components::Pose>(
            rig.model_ent, gz::math::Pose3d(0.0, 0.0, 0.0, 0.0, 0.0, kOmegaRadS * t_s));
        lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
    }
    ASSERT_EQ(lidar.publishedScanCount(), 1u);
    const auto &ranges = lidar.lastRangesM();
    ASSERT_EQ(ranges.size(), 720u);

    double max_err_m = 0.0;
    int    checked   = 0;
    for (uint32_t i = 0u; i < 720u; ++i)
    {
        const int64_t offset_ns   = computeBeamOffsetNs(i, 720u, 100000000LL, true);
        const double  t_s         = static_cast<double>(offset_ns) * 1e-9;
        const double  yaw_rad     = kOmegaRadS * t_s;
        const double  bearing_rad = -M_PI + static_cast<double>(i) * (2.0 * M_PI / 720.0);
        const double  dx          = std::cos(yaw_rad + bearing_rad);
        if (dx < 0.40) continue;
        const double ox         = kLeverArmM * std::cos(yaw_rad);
        const double exact_r_m  = (4.0 - ox) / dx;
        ASSERT_GT(ranges[i], 0.0f) << "beam=" << i;
        max_err_m = std::max(max_err_m, std::abs(static_cast<double>(ranges[i]) - exact_r_m));
        ++checked;
    }
    ASSERT_GT(checked, 200);
    EXPECT_LT(max_err_m, 1e-4) << "max_err_m=" << max_err_m;
}

TEST(SweptLidarPolicy, CausalSe3TracksHighAngularAcceleration)
{
    RigFixture rig;
    rig.addWall("east_wall", 4.1, 0.0, 0.2, 30.0);  // near face x = +4.0 m

    SweptLidarPlugin lidar;
    lidar.Configure(rig.model_ent, parsePluginElement(
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<swept_topic>/test/causal_alpha/swept</swept_topic>"
        "<fov_min_deg>-60.0</fov_min_deg><fov_max_deg>60.0</fov_max_deg>"
        "<num_beams>241</num_beams><scan_rate_hz>10.0</scan_rate_hz>"
        "<slices_per_rev>10</slices_per_rev><continuous_beam_interp>true</continuous_beam_interp>"
        "<range_noise_std_m>0.0</range_noise_std_m></plugin>"),
        rig.ecm, rig.event_mgr);

    // High angular acceleration alpha = 20 rad/s^2 (changing angular momentum).
    constexpr double kOmega0RadS  = 0.30;
    constexpr double kAlphaRadS2  = 20.0;
    for (int ms = 1; ms <= 105 && lidar.publishedScanCount() == 0u; ++ms)
    {
        const double t_s = static_cast<double>(ms - 1) * 1e-3;
        const double yaw = kOmega0RadS * t_s + 0.5 * kAlphaRadS2 * t_s * t_s;
        rig.ecm.SetComponentData<gz::sim::components::Pose>(
            rig.model_ent, gz::math::Pose3d(0.0, 0.0, 0.0, 0.0, 0.0, yaw));
        lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
    }
    ASSERT_EQ(lidar.publishedScanCount(), 1u);
    const auto &ranges = lidar.lastRangesM();
    ASSERT_EQ(ranges.size(), 241u);

    const int64_t active_sweep_ns = std::llround(1e8 * (120.0 / 360.0));
    double        max_angle_err_deg = 0.0;
    int           checked           = 0;
    for (uint32_t i = 0u; i < 241u; ++i)
    {
        const int64_t offset_ns   = computeBeamOffsetNs(i, 241u, active_sweep_ns, false);
        const double  t_s         = static_cast<double>(offset_ns) * 1e-9;
        const double  exact_yaw   = kOmega0RadS * t_s + 0.5 * kAlphaRadS2 * t_s * t_s;
        const double  bearing_rad = (-60.0 + static_cast<double>(i) * 0.5) * (M_PI / 180.0);
        const double  world_ang   = exact_yaw + bearing_rad;
        if (std::abs(world_ang) < 0.25 || std::abs(world_ang) > 1.0) continue;
        // Invert r = 4.0 / cos(world_ang) back to |world_ang| to verify angular accuracy directly.
        const double cos_meas = std::clamp(4.0 / static_cast<double>(ranges[i]), -1.0, 1.0);
        const double meas_ang = std::copysign(std::acos(cos_meas), world_ang);
        const double err_deg  = std::abs(meas_ang - world_ang) * (180.0 / M_PI);
        max_angle_err_deg     = std::max(max_angle_err_deg, err_deg);
        ++checked;
    }
    ASSERT_GT(checked, 60);
    EXPECT_LT(max_angle_err_deg, 0.005) << "max_angle_err_deg=" << max_angle_err_deg;
}

TEST(SweptLidarPolicy, CausalSe3Applies3DRollPitchTiltDuringSweep)
{
    RigFixture rig;
    // Elevated shelf box centered at x = 3.1 m, z = 0.75 m (z in [0.45, 1.05] m).
    // A flat ray at z = 0 passes cleanly underneath; pitching nose up (negative Y pitch) hits it!
    {
        const auto m = rig.ecm.CreateEntity();
        rig.ecm.CreateComponent(m, gz::sim::components::Model());
        rig.ecm.CreateComponent(m, gz::sim::components::Name("elevated_shelf"));
        rig.ecm.CreateComponent(m, gz::sim::components::Pose(gz::math::Pose3d(3.1, 0.0, 0.75, 0.0, 0.0, 0.0)));
        const auto l = rig.ecm.CreateEntity();
        rig.ecm.CreateComponent(l, gz::sim::components::Link());
        rig.ecm.CreateComponent(l, gz::sim::components::ParentEntity(m));
        rig.ecm.CreateComponent(l, gz::sim::components::Pose(gz::math::Pose3d::Zero));
        const auto c = rig.ecm.CreateEntity();
        rig.ecm.CreateComponent(c, gz::sim::components::Collision());
        rig.ecm.CreateComponent(c, gz::sim::components::ParentEntity(l));
        rig.ecm.CreateComponent(c, gz::sim::components::Pose(gz::math::Pose3d::Zero));
        sdf::Geometry geom;
        geom.SetType(sdf::GeometryType::BOX);
        sdf::Box box;
        box.SetSize(gz::math::Vector3d(0.2, 6.0, 0.6));
        geom.SetBoxShape(box);
        rig.ecm.CreateComponent(c, gz::sim::components::Geometry(geom));
    }

    SweptLidarPlugin lidar;
    lidar.Configure(rig.model_ent, parsePluginElement(
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<swept_topic>/test/causal_tilt/swept</swept_topic>"
        "<fov_min_deg>-10.0</fov_min_deg><fov_max_deg>10.0</fov_max_deg>"
        "<num_beams>21</num_beams><scan_rate_hz>10.0</scan_rate_hz>"
        "<slices_per_rev>5</slices_per_rev><continuous_beam_interp>true</continuous_beam_interp>"
        "<range_noise_std_m>0.0</range_noise_std_m></plugin>"),
        rig.ecm, rig.event_mgr);

    // Pitch smoothly nose-up at -80 rad/s across the 5.556 ms sweep so Beam 0 (t=0, pitch=0)
    // passes underneath the elevated shelf, while Beam 10 (t=2.778 ms, exact interpolated pitch
    // -0.2222 rad between 3 ms and 4 ms ticks) exercises continuous 3D SLERP and hits x = 3.0 m.
    constexpr double kPitchRateRadS = -80.0;
    for (int ms = 1; ms <= 30 && lidar.publishedScanCount() == 0u; ++ms)
    {
        const double t_s           = static_cast<double>(ms - 1) * 1e-3;
        const double dynamic_pitch = kPitchRateRadS * t_s;
        rig.ecm.SetComponentData<gz::sim::components::Pose>(
            rig.model_ent, gz::math::Pose3d(0.0, 0.0, 0.0, 0.0, dynamic_pitch, 0.0));
        lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
    }
    ASSERT_EQ(lidar.publishedScanCount(), 1u);
    const auto &ranges = lidar.lastRangesM();
    ASSERT_EQ(ranges.size(), 21u);
    EXPECT_FLOAT_EQ(ranges[0], 0.0f);
    const int64_t active_sweep_ns      = std::llround(1e8 * (20.0 / 360.0));
    const double  beam10_t_s           = static_cast<double>(computeBeamOffsetNs(10u, 21u, active_sweep_ns, false)) * 1e-9;
    const double  exact_beam10_pitch   = kPitchRateRadS * beam10_t_s;
    const double  expected_3d_range_m  = 3.0 / std::cos(exact_beam10_pitch);
    EXPECT_NEAR(ranges[10], expected_3d_range_m, 1e-3);
}

TEST(SweptLidarPolicy, GaussianRangeNoiseMatchesStl27lDistribution)
{
    RigFixture rig;
    rig.addWall("east_wall", 3.1, 0.0, 0.2, 10.0);  // near face x = +3.0 m

    SweptLidarPlugin lidar;
    lidar.Configure(rig.model_ent, parsePluginElement(
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<swept_topic>/test/gaussian_stl27l/swept</swept_topic>"
        "<fov_min_deg>-10.0</fov_min_deg><fov_max_deg>10.0</fov_max_deg>"
        "<num_beams>41</num_beams><scan_rate_hz>20.0</scan_rate_hz>"
        "<slices_per_rev>2</slices_per_rev><continuous_beam_interp>true</continuous_beam_interp>"
        "<range_noise_std_m>0.0045</range_noise_std_m>"
        "<range_noise_per_m>0.0022</range_noise_per_m>"
        "<noise_seed>424242</noise_seed></plugin>"),
        rig.ecm, rig.event_mgr);

    // Collect 2000 samples across the 5 near-normal beams (bearing in [-1, +1] deg, r ~= 3.0 m)
    // over 400 scans to verify zero-mean Gaussian distribution with exact STL-27L realistic sigma.
    std::vector<double> errors;
    errors.reserve(2000u);
    uint64_t seen = 0u;
    for (int ms = 1; ms <= 25000 && errors.size() < 2000u; ++ms)
    {
        lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
        if (lidar.publishedScanCount() > seen)
        {
            seen = lidar.publishedScanCount();
            const auto &ranges = lidar.lastRangesM();
            for (uint32_t b = 18u; b <= 22u && errors.size() < 2000u; ++b)
            {
                const double bearing_rad = (-10.0 + static_cast<double>(b) * 0.5) * (M_PI / 180.0);
                const double true_r_m    = 3.0 / std::cos(bearing_rad);
                const float  r           = ranges[b];
                if (r > 0.0f) errors.push_back(static_cast<double>(r) - true_r_m);
            }
        }
    }
    ASSERT_EQ(errors.size(), 2000u);
    double sum = 0.0, sum_sq = 0.0;
    for (double e : errors)
    {
        sum += e;
        sum_sq += e * e;
    }
    const double n              = static_cast<double>(errors.size());
    const double mean           = sum / n;
    const double std_meas       = std::sqrt(std::max(0.0, sum_sq / n - mean * mean));
    const double expected_sigma = std::hypot(0.0045, 0.0022 * 3.0);
    EXPECT_LT(std::abs(mean), 3.0 * expected_sigma / std::sqrt(n));
    EXPECT_NEAR(std_meas, expected_sigma, 0.05 * expected_sigma);
}

TEST(DiffDriveFidelityPolicy, ResetClearsCommandRampEncoderAndPersistentFault)
{
    using namespace std::chrono_literals;
    RigFixture rig;
    std::mutex mutex;
    std::condition_variable cv;
    std::vector<PluginWheelStatePacket> states;
    gz::transport::Node observer;
    std::function<void(const gz::msgs::Bytes &)> on_state = [&](const auto &msg) {
        PluginWheelStatePacket pkt;
        if (decodePluginWheelState(msg.data(), pkt))
        {
            std::lock_guard<std::mutex> lock(mutex);
            states.push_back(pkt);
            cv.notify_all();
        }
    };
    ASSERT_TRUE(observer.Subscribe("/gazebo_sim/wheel_state", on_state));

    DiffDriveFidelityPlugin plugin;
    plugin.Configure(
        rig.model_ent,
        parsePluginElement(
            "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
            "<delta_r_left>0.006</delta_r_left><delta_r_right>-0.005</delta_r_right>"
            "<slip_noise_lon_std>0.02</slip_noise_lon_std><slip_noise_yaw_std>0.03</slip_noise_yaw_std>"
            "<encoder_ticks_per_rev>4096</encoder_ticks_per_rev><state_rate_hz>100.0</state_rate_hz>"
            "</plugin>"),
        rig.ecm, rig.event_mgr);

    // Episode 1: drive wheels, advance encoders, and inject a persistent fault (duration_s = 0).
    PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 8.0, 8.0, 20.0, 20.0, steadyNowNs()));
    gz::msgs::StringMsg persistent_fault;
    persistent_fault.set_data("3.0 1 0 0");
    PluginTestAccess::handleWheelFault(plugin, persistent_fault);
    for (int ms = 1; ms <= 100; ++ms)
    {
        plugin.PreUpdate(makeStep(ms, 1), rig.ecm);
        const double pos = 0.02 * static_cast<double>(ms);
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {pos});
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {pos});
        plugin.PostUpdate(makeStep(ms, 1), rig.ecm);
    }
    ASSERT_GT(rig.jointCmd(rig.left_joint), 1.0);
    ASSERT_NE(plugin.lastPublishedFaultMask(), 0u);
    {
        std::unique_lock<std::mutex> lock(mutex);
        cv.wait_for(lock, 2s, [&] {
            return !states.empty() && states.back().sim_ns == 100000000LL;
        });
    }

    // Reset must zero velocity cmd, ramp/applied state, encoder baseline, and persistent faults.
    plugin.Reset(makeStep(0, 0), rig.ecm);
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.left_joint), 0.0);
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.right_joint), 0.0);
    EXPECT_FALSE(plugin.lastAppliedEnabled());
    EXPECT_EQ(plugin.lastPublishedFaultMask(), 0u);

    // Stepping without a new command must remain at exact zero (no leaked pending/ramped command).
    plugin.PreUpdate(makeStep(1, 1), rig.ecm);
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.left_joint), 0.0);
    EXPECT_DOUBLE_EQ(rig.jointCmd(rig.right_joint), 0.0);

    // Episodes 2 and 3 with identical inputs must produce bit-for-bit identical encoder telemetry.
    auto run_episode = [&]() -> PluginWheelStatePacket {
        plugin.Reset(makeStep(0, 0), rig.ecm);
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {0.0});
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {0.0});
        {
            std::lock_guard<std::mutex> lock(mutex);
            states.clear();
        }
        PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 6.0, 5.0, 20.0, 20.0, steadyNowNs()));
        for (int ms = 1; ms <= 20; ++ms)
        {
            plugin.PreUpdate(makeStep(ms, 1), rig.ecm);
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {0.01 * ms});
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {0.008 * ms});
            plugin.PostUpdate(makeStep(ms, 1), rig.ecm);
        }
        std::unique_lock<std::mutex> lock(mutex);
        cv.wait_for(lock, 2s, [&] {
            return !states.empty() && states.back().sim_ns == 20000000LL;
        });
        EXPECT_FALSE(states.empty());
        return states.empty() ? PluginWheelStatePacket{} : states.back();
    };

    const PluginWheelStatePacket ep2 = run_episode();
    const PluginWheelStatePacket ep3 = run_episode();
    EXPECT_EQ(ep2.fault_mask, 0u);
    EXPECT_EQ(ep3.fault_mask, 0u);
    EXPECT_LT(ep2.left_pos_rad, 0.4);  // Started from 0.0, not Episode 1's 1.5 rad.
    EXPECT_DOUBLE_EQ(ep2.left_pos_rad, ep3.left_pos_rad);
    EXPECT_DOUBLE_EQ(ep2.right_pos_rad, ep3.right_pos_rad);
    EXPECT_DOUBLE_EQ(ep2.left_vel_rad_s, ep3.left_vel_rad_s);
    EXPECT_DOUBLE_EQ(ep2.right_vel_rad_s, ep3.right_vel_rad_s);
}

TEST(DiffDriveFidelityPolicy, TorqueControlDrivesJointForceCmdAndReportsRealEffort)
{
    RigFixture              rig;
    DiffDriveFidelityPlugin plugin;
    plugin.Configure(
        rig.model_ent,
        parsePluginElement(
            "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
            "<cmd_topic>/test/torque_ctrl/cmd</cmd_topic>"
            "<state_topic>/test/torque_ctrl/state</state_topic>"
            "<ground_truth_topic>/test/torque_ctrl/gt</ground_truth_topic>"
            "<fault_topic>/test/torque_ctrl/fault</fault_topic>"
            "<accel_limit_rad_s2>20.0</accel_limit_rad_s2>"
            "<decel_limit_rad_s2>10.0</decel_limit_rad_s2>"
            "<max_wheel_speed_rad_s>40.0</max_wheel_speed_rad_s>"
            "<tau_motor_s>0.04</tau_motor_s>"
            "<use_torque_control>true</use_torque_control>"
            "<wheel_kp>4.5</wheel_kp>"
            "<wheel_ki>14.0</wheel_ki>"
            "<max_wheel_torque_nm>35.0</max_wheel_torque_nm>"
            "<wheel_drag_bias_left_nm>0.25</wheel_drag_bias_left_nm>"
            "<wheel_drag_bias_right_nm>0.08</wheel_drag_bias_right_nm>"
            "</plugin>"),
        rig.ecm, rig.event_mgr);

    ASSERT_TRUE(plugin.useTorqueControl());

    PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 8.0, 8.0, 20.0, 10.0, steadyNowNs()));
    rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.left_joint, {1.0});
    rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.right_joint, {1.0});
    for (int ms = 1; ms <= 200; ++ms)
    {
        plugin.PreUpdate(makeStep(ms, 1), rig.ecm);
    }

    EXPECT_FALSE(rig.ecm.EntityHasComponentType(rig.left_joint, gz::sim::components::JointVelocityCmd::typeId));
    EXPECT_FALSE(rig.ecm.EntityHasComponentType(rig.right_joint, gz::sim::components::JointVelocityCmd::typeId));
    EXPECT_TRUE(rig.ecm.EntityHasComponentType(rig.left_joint, gz::sim::components::JointForceCmd::typeId));
    EXPECT_TRUE(rig.ecm.EntityHasComponentType(rig.right_joint, gz::sim::components::JointForceCmd::typeId));
    EXPECT_GT(rig.jointForceCmd(rig.left_joint), 5.0);
    EXPECT_GT(rig.jointForceCmd(rig.right_joint), 5.0);
    EXPECT_NEAR(rig.jointForceCmd(rig.right_joint) - rig.jointForceCmd(rig.left_joint), 0.17, 1e-6);
    EXPECT_DOUBLE_EQ(plugin.lastTorqueLeftNm(), rig.jointForceCmd(rig.left_joint));
    EXPECT_DOUBLE_EQ(plugin.lastTorqueRightNm(), rig.jointForceCmd(rig.right_joint));

    // Reset clears torque command and integrator cleanly.
    plugin.Reset(makeStep(0, 0), rig.ecm);
    EXPECT_DOUBLE_EQ(rig.jointForceCmd(rig.left_joint), 0.0);
    EXPECT_DOUBLE_EQ(rig.jointForceCmd(rig.right_joint), 0.0);
    EXPECT_DOUBLE_EQ(plugin.lastTorqueLeftNm(), 0.0);
    EXPECT_DOUBLE_EQ(plugin.lastTorqueRightNm(), 0.0);
}

TEST(DiffDriveFidelityPolicy, TorqueControlArmedStopZeroesStandstillVelocityBuzzWhileReportingRealMotion)
{
    using namespace std::chrono_literals;
    RigFixture              rig;
    DiffDriveFidelityPlugin plugin;
    const std::string       state_topic = "/test/torque_standstill/state";
    plugin.Configure(
        rig.model_ent,
        parsePluginElement(
            "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
            "<cmd_topic>/test/torque_standstill/cmd</cmd_topic>"
            "<state_topic>" + state_topic + "</state_topic>"
            "<ground_truth_topic>/test/torque_standstill/gt</ground_truth_topic>"
            "<fault_topic>/test/torque_standstill/fault</fault_topic>"
            "<accel_limit_rad_s2>18.0</accel_limit_rad_s2>"
            "<decel_limit_rad_s2>10.0</decel_limit_rad_s2>"
            "<max_wheel_speed_rad_s>40.0</max_wheel_speed_rad_s>"
            "<tau_motor_s>0.08</tau_motor_s>"
            "<deadband_rad_s>0.01</deadband_rad_s>"
            "<encoder_ticks_per_rev>887</encoder_ticks_per_rev>"
            "<delta_r_left>0.0</delta_r_left>"
            "<delta_r_right>0.0</delta_r_right>"
            "<effective_wheelbase_scale>1.0</effective_wheelbase_scale>"
            "<slip_noise_lon_std>0.0</slip_noise_lon_std>"
            "<slip_noise_yaw_std>0.0</slip_noise_yaw_std>"
            "<use_torque_control>true</use_torque_control>"
            "<wheel_kp>16.0</wheel_kp>"
            "<wheel_ki>64.0</wheel_ki>"
            "<max_wheel_torque_nm>35.0</max_wheel_torque_nm>"
            "<wheel_drag_bias_left_nm>0.12</wheel_drag_bias_left_nm>"
            "<wheel_drag_bias_right_nm>0.06</wheel_drag_bias_right_nm>"
            "<state_rate_hz>100.0</state_rate_hz>"
            "</plugin>"),
        rig.ecm, rig.event_mgr);

    std::mutex                          mutex;
    std::condition_variable             cv;
    std::vector<PluginWheelStatePacket> states;
    gz::transport::Node                 sub_node;
    sub_node.Subscribe(
        state_topic,
        std::function<void(const gz::msgs::Bytes &)>([&](const gz::msgs::Bytes &msg) {
            PluginWheelStatePacket pkt;
            if (decodePluginWheelState(msg.data(), pkt))
            {
                std::lock_guard<std::mutex> lock(mutex);
                states.push_back(pkt);
                cv.notify_all();
            }
        }));

    // 1. Drive briefly while enabled, then command armed zero speed (like PAD_CHECK).
    double pos_l = 0.0;
    double pos_r = 0.0;
    int64_t sim_ms = 0;
    for (int k = 0; k < 100; ++k)
    {
        if (k % 20 == 0)
            PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 2.0, 2.0, 18.0, 10.0, steadyNowNs()));
        ++sim_ms;
        pos_l += 0.002;
        pos_r += 0.002;
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {pos_l});
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {pos_r});
        rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.left_joint, {2.0});
        rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.right_joint, {2.0});
        plugin.PreUpdate(makeStep(sim_ms, 1), rig.ecm);
        plugin.PostUpdate(makeStep(sim_ms, 1), rig.ecm);
    }

    // 2. Command armed zero speed for 1.0 s while DART injects 5e-4 rad/s solver micro-buzz at standstill.
    for (int k = 0; k < 1000; ++k)
    {
        if (k % 20 == 0)
            PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 0.0, 0.0, 18.0, 10.0, steadyNowNs()));
        ++sim_ms;
        const double buzz = (k % 2 == 0) ? 5e-4 : -5e-4;
        pos_l += buzz * 0.001;
        pos_r -= buzz * 0.001;
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {pos_l});
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {pos_r});
        rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.left_joint, {buzz});
        rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.right_joint, {-buzz});
        plugin.PreUpdate(makeStep(sim_ms, 1), rig.ecm);
        plugin.PostUpdate(makeStep(sim_ms, 1), rig.ecm);
    }
    const int64_t stop_sim_ns = sim_ms * 1000000LL;
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return !states.empty() && states.back().sim_ns >= stop_sim_ns; }));
        // Standstill micro-buzz (5e-4 rad/s) must be reported as exact 0.0 rad/s.
        EXPECT_DOUBLE_EQ(states.back().left_vel_rad_s, 0.0);
        EXPECT_DOUBLE_EQ(states.back().right_vel_rad_s, 0.0);
    }

    // 3. Real motion while still commanding zero (e.g., external push at 0.20 rad/s) must still be reported!
    for (int k = 0; k < 30; ++k)
    {
        if (k % 20 == 0)
            PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 0.0, 0.0, 18.0, 10.0, steadyNowNs()));
        ++sim_ms;
        pos_l += 0.20 * 0.001;
        pos_r += 0.20 * 0.001;
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {pos_l});
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {pos_r});
        rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.left_joint, {0.20});
        rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.right_joint, {0.20});
        plugin.PreUpdate(makeStep(sim_ms, 1), rig.ecm);
        plugin.PostUpdate(makeStep(sim_ms, 1), rig.ecm);
    }
    const int64_t push_sim_ns = sim_ms * 1000000LL;
    {
        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return !states.empty() && states.back().sim_ns >= push_sim_ns; }));
        EXPECT_NEAR(states.back().left_vel_rad_s, 0.20, 0.01);
        EXPECT_NEAR(states.back().right_vel_rad_s, 0.20, 0.01);
    }
}

TEST(SweptLidarPolicy, ResetRestoresDeterminismAndClearsPersistentFault)
{
    using namespace std::chrono_literals;
    RigFixture rig;
    rig.addWall("wall", 3.0, 0.0, 0.2, 8.0);
    gz::transport::Node fault_pub_node;
    auto fault_pub = fault_pub_node.Advertise<gz::msgs::StringMsg>("/gazebo_sim/fault/lidar");

    SweptLidarPlugin lidar;
    lidar.Configure(
        rig.model_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<num_beams>32</num_beams><slices_per_rev>2</slices_per_rev>"
            "<range_noise_std_m>0.02</range_noise_std_m><edge_veiling_prob>0.1</edge_veiling_prob>"
            "</plugin>"),
        rig.ecm, rig.event_mgr);

    auto run_scan = [&]() -> std::vector<float> {
        lidar.PostUpdate(makeStep(10, 1), rig.ecm);
        lidar.PostUpdate(makeStep(107, 1), rig.ecm);
        return lidar.lastRangesM();
    };

    const std::vector<float> ep1 = run_scan();
    ASSERT_EQ(lidar.publishedScanCount(), 1u);
    ASSERT_GT(ep1.size(), 0u);

    // Inject a persistent silence + 100% dropout fault and wait briefly for transport delivery.
    gz::msgs::StringMsg fault_msg;
    fault_msg.set_data("0 1.0 1 0");
    for (int i = 0; i < 10; ++i)
    {
        fault_pub.Publish(fault_msg);
        std::this_thread::sleep_for(10ms);
    }
    const uint64_t before_silenced = lidar.publishedScanCount();
    lidar.PostUpdate(makeStep(110, 1), rig.ecm);
    lidar.PostUpdate(makeStep(207, 1), rig.ecm);
    EXPECT_EQ(lidar.publishedScanCount(), before_silenced);

    // Reset must clear scan buffers, persistent fault, and RNG state for bit-for-bit repeatability.
    lidar.Reset(makeStep(0, 0), rig.ecm);
    for (float r : lidar.lastRangesM()) EXPECT_FLOAT_EQ(r, 0.0f);

    const std::vector<float> ep2 = run_scan();
    EXPECT_EQ(lidar.publishedScanCount(), before_silenced + 1u);
    EXPECT_EQ(ep2, ep1);

    lidar.Reset(makeStep(0, 0), rig.ecm);
    const std::vector<float> ep3 = run_scan();
    EXPECT_EQ(lidar.publishedScanCount(), before_silenced + 2u);
    EXPECT_EQ(ep3, ep1);
}

TEST(PluginSeedPolicy, EntropyDefaultDiffersAcrossInstancesAndExplicitOrEnvSeedReplays)
{
    unsetenv("GAZEBO_SIM_SEED_LIDAR_0");
    unsetenv("GAZEBO_SIM_SEED_LIDAR_1");
    unsetenv("GAZEBO_SIM_SEED_WHEEL");

    RigFixture rig;
    rig.addWall("wall", 3.0, 0.0, 0.2, 8.0);

    const std::string lidar_xml_no_seed =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>0</sensor_id><num_beams>32</num_beams><slices_per_rev>1</slices_per_rev>"
        "<range_noise_std_m>0.03</range_noise_std_m></plugin>";
    SweptLidarPlugin l_a;
    SweptLidarPlugin l_b;
    l_a.Configure(rig.model_ent, parsePluginElement(lidar_xml_no_seed), rig.ecm, rig.event_mgr);
    l_b.Configure(rig.model_ent, parsePluginElement(lidar_xml_no_seed), rig.ecm, rig.event_mgr);
    EXPECT_NE(l_a.resolvedNoiseSeed(), 0u);
    EXPECT_NE(l_b.resolvedNoiseSeed(), 0u);
    EXPECT_NE(l_a.resolvedNoiseSeed(), l_b.resolvedNoiseSeed());
    l_a.PostUpdate(makeStep(10, 1), rig.ecm);
    l_a.PostUpdate(makeStep(110, 1), rig.ecm);
    l_b.PostUpdate(makeStep(10, 1), rig.ecm);
    l_b.PostUpdate(makeStep(110, 1), rig.ecm);
    EXPECT_NE(l_a.lastRangesM(), l_b.lastRangesM());

    const std::string lidar_xml_explicit =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>0</sensor_id><noise_seed>77777</noise_seed><num_beams>32</num_beams>"
        "<slices_per_rev>1</slices_per_rev><range_noise_std_m>0.03</range_noise_std_m></plugin>";
    SweptLidarPlugin l_exp1;
    SweptLidarPlugin l_exp2;
    l_exp1.Configure(rig.model_ent, parsePluginElement(lidar_xml_explicit), rig.ecm, rig.event_mgr);
    l_exp2.Configure(rig.model_ent, parsePluginElement(lidar_xml_explicit), rig.ecm, rig.event_mgr);
    EXPECT_EQ(l_exp1.resolvedNoiseSeed(), 77777u);
    EXPECT_EQ(l_exp2.resolvedNoiseSeed(), 77777u);
    l_exp1.PostUpdate(makeStep(10, 1), rig.ecm);
    l_exp1.PostUpdate(makeStep(110, 1), rig.ecm);
    l_exp2.PostUpdate(makeStep(10, 1), rig.ecm);
    l_exp2.PostUpdate(makeStep(110, 1), rig.ecm);
    EXPECT_EQ(l_exp1.lastRangesM(), l_exp2.lastRangesM());

    // Launch env seed overrides legacy single-robot lidar 1 fallback (1398228305).
    setenv("GAZEBO_SIM_SEED_LIDAR_1", "98765", 1);
    SweptLidarPlugin l_env;
    l_env.Configure(
        rig.model_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<sensor_id>1</sensor_id><noise_seed>1398228305</noise_seed><num_beams>16</num_beams>"
            "<slices_per_rev>1</slices_per_rev></plugin>"),
        rig.ecm, rig.event_mgr);
    unsetenv("GAZEBO_SIM_SEED_LIDAR_1");
    EXPECT_EQ(l_env.resolvedNoiseSeed(), 98765u);

    // DiffDriveFidelityPlugin draws distinct non-zero entropy by default and honors env / explicit seeds.
    DiffDriveFidelityPlugin d_a;
    DiffDriveFidelityPlugin d_b;
    configureDefaultPlugin(rig, d_a, "seed_a");
    configureDefaultPlugin(rig, d_b, "seed_b");
    EXPECT_NE(d_a.resolvedNoiseSeed(), 0u);
    EXPECT_NE(d_b.resolvedNoiseSeed(), 0u);
    EXPECT_NE(d_a.resolvedNoiseSeed(), d_b.resolvedNoiseSeed());

    setenv("GAZEBO_SIM_SEED_WHEEL", "13579", 1);
    DiffDriveFidelityPlugin d_env;
    configureDefaultPlugin(rig, d_env, "seed_env");
    unsetenv("GAZEBO_SIM_SEED_WHEEL");
    EXPECT_EQ(d_env.resolvedNoiseSeed(), 13579u);
}

TEST(DiffDrivePluginPolicy, TorqueModeSeparatesDisabledCoastFromWatchdogActiveBrake)
{
    RigFixture rig;
    const std::string xml =
        "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
        "<cmd_topic>/test/coast_brake/cmd</cmd_topic>"
        "<state_topic>/test/coast_brake/state</state_topic>"
        "<ground_truth_topic>/test/coast_brake/gt</ground_truth_topic>"
        "<fault_topic>/test/coast_brake/fault</fault_topic>"
        "<use_torque_control>true</use_torque_control>"
        "<wheel_kp>24.0</wheel_kp>"
        "<wheel_ki>32.0</wheel_ki>"
        "<max_wheel_torque_nm>35.0</max_wheel_torque_nm>"
        "<wheel_drag_bias_left_nm>0.12</wheel_drag_bias_left_nm>"
        "<wheel_drag_bias_right_nm>0.06</wheel_drag_bias_right_nm>"
        "<default_watchdog_ms>200</default_watchdog_ms>"
        "</plugin>";
    DiffDriveFidelityPlugin plugin;
    plugin.Configure(rig.model_ent, parsePluginElement(xml), rig.ecm, rig.event_mgr);

    // Wheel is spinning at +8 rad/s.
    rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.left_joint, {8.0});
    rig.ecm.SetComponentData<gz::sim::components::JointVelocity>(rig.right_joint, {8.0});

    // 1. Fresh command with enable=false -> Coast mode (passive drag only, zero active PI braking across 50 ms).
    PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(0u, 200u, 0.0, 0.0, 10.0, 10.0, steadyNowNs()));
    for (int step = 0; step < 50; ++step)
    {
        plugin.PreUpdate(makeStep(10 + step, 1), rig.ecm);
        EXPECT_FALSE(plugin.lastAppliedEnabled());
        EXPECT_NEAR(rig.jointForceCmd(rig.left_joint), -0.12, 1e-9);
        EXPECT_NEAR(rig.jointForceCmd(rig.right_joint), -0.06, 1e-9);
    }

    // 2. Watchdog expires (>200 ms later) -> ActiveBrake mode ramps reference down and applies strong PI braking.
    for (int step = 0; step < 50; ++step)
    {
        plugin.PreUpdate(makeStep(400 + step, 1), rig.ecm);
    }
    EXPECT_FALSE(plugin.lastAppliedEnabled());
    EXPECT_LT(rig.jointForceCmd(rig.left_joint), -5.0);
    EXPECT_LT(rig.jointForceCmd(rig.right_joint), -5.0);
}

TEST(DiffDriveFidelityPolicy, PublishWindowVelocityAveragesBrownianNoiseAndLurchWithout1msSpike)
{
    using namespace std::chrono_literals;

    // 1. Brownian slip noise at both 100 Hz (10 ms) and 50 Hz (20 ms): published velocity must
    //    equal (pos(t2) - pos(t1)) / (t2 - t1), eliminating 1 ms sqrt(N) noise amplification.
    for (double rate_hz : {100.0, 50.0})
    {
        RigFixture              rig;
        DiffDriveFidelityPlugin plugin;
        const std::string       tag         = (rate_hz > 75.0) ? "pub_avg_100hz" : "pub_avg_50hz";
        const std::string       state_topic = "/test/" + tag + "/state";
        plugin.Configure(
            rig.model_ent,
            parsePluginElement(
                "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
                "<cmd_topic>/test/" + tag + "/cmd</cmd_topic>"
                "<state_topic>" + state_topic + "</state_topic>"
                "<ground_truth_topic>/test/" + tag + "/gt</ground_truth_topic>"
                "<fault_topic>/test/" + tag + "/fault</fault_topic>"
                "<delta_r_left>0.0</delta_r_left>"
                "<delta_r_right>0.0</delta_r_right>"
                "<effective_wheelbase_scale>1.0</effective_wheelbase_scale>"
                "<slip_noise_lon_std>0.05</slip_noise_lon_std>"
                "<slip_noise_yaw_std>0.04</slip_noise_yaw_std>"
                "<encoder_ticks_per_rev>0</encoder_ticks_per_rev>"
                "<noise_seed>424242</noise_seed>"
                "<state_rate_hz>" + std::to_string(rate_hz) + "</state_rate_hz>"
                "</plugin>"),
            rig.ecm, rig.event_mgr);

        std::mutex                          mutex;
        std::condition_variable             cv;
        std::vector<PluginWheelStatePacket> states;
        gz::transport::Node                 sub_node;
        sub_node.Subscribe(
            state_topic,
            std::function<void(const gz::msgs::Bytes &)>([&](const gz::msgs::Bytes &msg) {
                PluginWheelStatePacket pkt;
                if (decodePluginWheelState(msg.data(), pkt))
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    states.push_back(pkt);
                    cv.notify_all();
                }
            }));

        const int64_t total_ms = 200;
        for (int64_t ms = 1; ms <= total_ms; ++ms)
        {
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {0.01 * ms});
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {0.01 * ms});
            plugin.PostUpdate(makeStep(ms, 1), rig.ecm);
        }

        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] {
            return !states.empty() && states.back().sim_ns == total_ms * 1000000LL;
        }));
        const std::size_t expected_packets = (rate_hz > 75.0) ? 20u : 10u;
        ASSERT_EQ(states.size(), expected_packets);

        // Verify cumulative position is bit-identical to standalone DiffDriveEncoderModel with same seed.
        DiffDriveFidelityConfig ref_cfg{};
        ref_cfg.delta_r_left              = 0.0;
        ref_cfg.delta_r_right             = 0.0;
        ref_cfg.effective_wheelbase_scale = 1.0;
        ref_cfg.slip_noise_lon_std        = 0.05;
        ref_cfg.slip_noise_yaw_std        = 0.04;
        ref_cfg.encoder_ticks_per_rev     = 0u;
        ref_cfg.noise_seed                = 424242u;
        DiffDriveEncoderModel ref_enc;
        ref_enc.reset(ref_cfg.noise_seed);
        for (int64_t ms = 1; ms <= total_ms; ++ms)
        {
            ref_enc.step(ref_cfg, 0.01 * ms, 0.01 * ms, 0.001, 1.0, false);
        }
        EXPECT_DOUBLE_EQ(states.back().left_pos_rad, ref_enc.output().enc_left_rad);
        EXPECT_DOUBLE_EQ(states.back().right_pos_rad, ref_enc.output().enc_right_rad);

        for (std::size_t k = 1u; k < states.size(); ++k)
        {
            const double dt_s      = static_cast<double>(states[k].sim_ns - states[k - 1u].sim_ns) * 1e-9;
            const double exp_vel_l = (states[k].left_pos_rad - states[k - 1u].left_pos_rad) / dt_s;
            const double exp_vel_r = (states[k].right_pos_rad - states[k - 1u].right_pos_rad) / dt_s;
            EXPECT_NEAR(states[k].left_vel_rad_s, exp_vel_l, 1e-9) << "rate_hz=" << rate_hz << " k=" << k;
            EXPECT_NEAR(states[k].right_vel_rad_s, exp_vel_r, 1e-9) << "rate_hz=" << rate_hz << " k=" << k;
        }
    }

    // 2. Spin-stop lurch on a 1 ms tick inside a 10 ms publish window must average across pub_dt_s
    //    rather than producing a 10x velocity spike (0.48 / 0.001 = 480 rad/s).
    {
        RigFixture              rig;
        DiffDriveFidelityPlugin plugin;
        const std::string       state_topic = "/test/pub_avg_lurch/state";
        plugin.Configure(
            rig.model_ent,
            parsePluginElement(
                "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
                "<cmd_topic>/test/pub_avg_lurch/cmd</cmd_topic>"
                "<state_topic>" + state_topic + "</state_topic>"
                "<ground_truth_topic>/test/pub_avg_lurch/gt</ground_truth_topic>"
                "<fault_topic>/test/pub_avg_lurch/fault</fault_topic>"
                "<delta_r_left>0.0</delta_r_left>"
                "<delta_r_right>0.0</delta_r_right>"
                "<effective_wheelbase_scale>1.0</effective_wheelbase_scale>"
                "<slip_noise_lon_std>0.0</slip_noise_lon_std>"
                "<slip_noise_yaw_std>0.0</slip_noise_yaw_std>"
                "<start_stop_lurch_bias_rad>0.48</start_stop_lurch_bias_rad>"
                "<encoder_ticks_per_rev>0</encoder_ticks_per_rev>"
                "<noise_seed>93</noise_seed>"
                "<state_rate_hz>100.0</state_rate_hz>"
                "</plugin>"),
            rig.ecm, rig.event_mgr);

        std::mutex                          mutex;
        std::condition_variable             cv;
        std::vector<PluginWheelStatePacket> states;
        gz::transport::Node                 sub_node;
        sub_node.Subscribe(
            state_topic,
            std::function<void(const gz::msgs::Bytes &)>([&](const gz::msgs::Bytes &msg) {
                PluginWheelStatePacket pkt;
                if (decodePluginWheelState(msg.data(), pkt))
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    states.push_back(pkt);
                    cv.notify_all();
                }
            }));

        // Spin for ticks 1..19 (diff_rate = 2.0 rad/s >= 0.5), then stop abruptly on publish tick 20.
        double pos_l = 0.0;
        double pos_r = 0.0;
        for (int64_t ms = 1; ms <= 20; ++ms)
        {
            if (ms <= 19)
            {
                pos_l -= 0.002;
                pos_r += 0.002;
            }
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {pos_l});
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {pos_r});
            plugin.PostUpdate(makeStep(ms, 1), rig.ecm);
        }

        std::unique_lock<std::mutex> lock(mutex);
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.size() >= 2u; }));
        const double pub_dt_s  = static_cast<double>(states[1].sim_ns - states[0].sim_ns) * 1e-9;
        const double exp_vel_l = (states[1].left_pos_rad - states[0].left_pos_rad) / pub_dt_s;
        const double exp_vel_r = (states[1].right_pos_rad - states[0].right_pos_rad) / pub_dt_s;
        EXPECT_NEAR(states[1].left_vel_rad_s, exp_vel_l, 1e-9);
        EXPECT_NEAR(states[1].right_vel_rad_s, exp_vel_r, 1e-9);
        EXPECT_LT(std::abs(states[1].left_vel_rad_s), 60.0);
        EXPECT_LT(std::abs(states[1].right_vel_rad_s), 60.0);

        // 3. Zero-slip steady velocity after Reset() reports exact commanded wheel velocity.
        plugin.Reset(makeStep(0, 0), rig.ecm);
        states.clear();
        lock.unlock();
        for (int64_t ms = 1; ms <= 20; ++ms)
        {
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {0.005 * ms});
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {0.005 * ms});
            plugin.PostUpdate(makeStep(ms, 1), rig.ecm);
        }
        lock.lock();
        ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.size() >= 2u; }));
        EXPECT_NEAR(states[0].left_vel_rad_s, 5.0, 1e-9);
        EXPECT_NEAR(states[1].left_vel_rad_s, 5.0, 1e-9);
        EXPECT_NEAR(states[1].right_vel_rad_s, 5.0, 1e-9);
    }
}

TEST(DiffDrivePluginPolicy, CommandDelayLineDelaysLiveCommandsFlushesOnWatchdogAndQuantizesVel)
{
    using namespace std::chrono_literals;
    RigFixture              rig;
    DiffDriveFidelityPlugin plugin;
    const std::string       tag = "cmd_delay_quant_" + gz::transport::Uuid().ToString();
    const std::string       xml =
        "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
        "<cmd_topic>/test/" + tag + "/cmd</cmd_topic>"
        "<state_topic>/test/" + tag + "/state</state_topic>"
        "<ground_truth_topic>/test/" + tag + "/gt</ground_truth_topic>"
        "<fault_topic>/test/" + tag + "/fault</fault_topic>"
        "<accel_limit_rad_s2>200.0</accel_limit_rad_s2>"
        "<decel_limit_rad_s2>200.0</decel_limit_rad_s2>"
        "<max_wheel_speed_rad_s>37.0</max_wheel_speed_rad_s>"
        "<tau_motor_s>0.001</tau_motor_s>"
        "<cmd_delay_s>0.025</cmd_delay_s>"
        "<vel_quant_rad_s>0.007778</vel_quant_rad_s>"
        "<deadband_rad_s>0.01</deadband_rad_s>"
        "<default_watchdog_ms>100</default_watchdog_ms>"
        "<state_rate_hz>50.0</state_rate_hz>"
        "<encoder_ticks_per_rev>0</encoder_ticks_per_rev>"
        "<delta_r_left>0.0</delta_r_left>"
        "<delta_r_right>0.0</delta_r_right>"
        "<effective_wheelbase_scale>1.0</effective_wheelbase_scale>"
        "<slip_noise_lon_std>0.0</slip_noise_lon_std>"
        "<slip_noise_yaw_std>0.0</slip_noise_yaw_std>"
        "</plugin>";
    plugin.Configure(rig.model_ent, parsePluginElement(xml), rig.ecm, rig.event_mgr);

    gz::transport::Node                  node;
    std::mutex                           mutex;
    std::condition_variable              cv;
    std::vector<PluginWheelStatePacket>  states;
    std::function<void(const gz::msgs::Bytes &)> on_state = [&](const gz::msgs::Bytes &msg) {
        PluginWheelStatePacket pkt;
        if (decodePluginWheelState(msg.data(), pkt))
        {
            std::lock_guard<std::mutex> lock(mutex);
            states.push_back(pkt);
            cv.notify_all();
        }
    };
    ASSERT_TRUE(node.Subscribe("/test/" + tag + "/state", on_state));

    // Inject live command at t=10 ms: must stay 0 before t=35 ms (25 ms delay) and activate at t>=35 ms.
    const int64_t now_ns = steadyNowNs();
    for (int64_t ms = 1; ms <= 45; ++ms)
    {
        if (ms == 10 || ms == 30)
        {
            PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 100u, 10.0, 10.0, 200.0, 200.0, now_ns));
        }
        plugin.PreUpdate(makeStep(ms, 1), rig.ecm);
        if (ms < 35)
        {
            EXPECT_DOUBLE_EQ(rig.jointCmd(rig.left_joint), 0.0) << "cmd leaked early at ms=" << ms;
        }
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {0.01 * ms});
        rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {0.01 * ms});
        plugin.PostUpdate(makeStep(ms, 1), rig.ecm);
    }
    EXPECT_GT(rig.jointCmd(rig.left_joint), 1.0);

    // Watchdog expires at t=135 ms (> 100 ms after last cmd at t=30 ms): delay line MUST flush immediately
    // and decelerate toward 0 without waiting another 25 ms.
    const double vel_before_wd = rig.jointCmd(rig.left_joint);
    plugin.PreUpdate(makeStep(140, 1), rig.ecm);
    EXPECT_LT(rig.jointCmd(rig.left_joint), vel_before_wd);

    // Verify published velocity is quantized to exact multiples of 0.007778 rad/s.
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cv.wait_for(lock, 2s, [&] { return states.size() >= 2u; }));
    const double q = 0.007778;
    for (const auto &st : states)
    {
        const double rem = std::abs(st.left_vel_rad_s - std::round(st.left_vel_rad_s / q) * q);
        EXPECT_LT(rem, 1e-9) << "unquantized velocity " << st.left_vel_rad_s;
    }
}

TEST(WallClockPauseTrackerTest, DetectsStallsAboveThresholdAndTracksMaxAndCount)
{
    WallClockPauseTracker tracker(0.10);
    const auto ns = [](double sec) -> int64_t { return static_cast<int64_t>(std::llround(sec * 1e9)); };
    // First observation initializes baseline without firing.
    auto ev0 = tracker.update(ns(1.000), ns(1000.000), true);
    EXPECT_FALSE(ev0.detected);
    EXPECT_EQ(tracker.summary().count, 0u);
    EXPECT_DOUBLE_EQ(tracker.summary().max_pause_s, 0.0);

    // Normal 50 ms step: no stall.
    auto ev1 = tracker.update(ns(1.050), ns(1000.050), true);
    EXPECT_FALSE(ev1.detected);
    EXPECT_EQ(tracker.summary().count, 0u);

    // Exactly 0.10 s gap (not strictly greater than threshold): no stall.
    auto ev2 = tracker.update(ns(1.100), ns(1000.150), true);
    EXPECT_FALSE(ev2.detected);
    EXPECT_EQ(tracker.summary().count, 0u);

    // 0.18 s wall-clock stall while sim advances: fires.
    auto ev3 = tracker.update(ns(1.150), ns(1000.330), true);
    EXPECT_TRUE(ev3.detected);
    EXPECT_NEAR(ev3.pause_s, 0.180, 1e-6);
    EXPECT_NEAR(ev3.at_sim_s, 1.150, 1e-6);
    EXPECT_EQ(tracker.summary().count, 1u);
    EXPECT_NEAR(tracker.summary().max_pause_s, 0.180, 1e-6);

    // Wall gap while simulation itself is paused (sim_time unchanged): ignored.
    auto ev4 = tracker.update(ns(1.150), ns(1001.000), true);
    EXPECT_FALSE(ev4.detected);
    EXPECT_EQ(tracker.summary().count, 1u);

    // Larger 0.42 s stall while sim advances: updates count and max.
    auto ev5 = tracker.update(ns(1.200), ns(1001.420), true);
    EXPECT_TRUE(ev5.detected);
    EXPECT_NEAR(ev5.pause_s, 0.420, 1e-6);
    EXPECT_EQ(tracker.summary().count, 2u);
    EXPECT_NEAR(tracker.summary().max_pause_s, 0.420, 1e-6);

    // Sim clock reset clears baseline without spurious pause.
    auto ev6 = tracker.update(ns(0.010), ns(1002.000), true);
    EXPECT_FALSE(ev6.detected);
    EXPECT_EQ(tracker.summary().count, 2u);

    // Suffix formatter matches contract.
    EXPECT_EQ(formatWallClockPauseGtSuffix(tracker.summary().count, tracker.summary().max_pause_s),
              ",\"wall_pause_count\":2,\"max_wall_pause_s\":0.420");
}

TEST(DiffDriveFidelityPluginTest, SimTimeClockAndLockstepPreserveCommandAcrossPauseAndTripSimWatchdog)
{
    RigFixture rig;
    auto elem = parsePluginElement(
        "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
        "  <left_joint>left_wheel_joint</left_joint>"
        "  <right_joint>right_wheel_joint</right_joint>"
        "  <wheel_radius_m>0.08</wheel_radius_m>"
        "  <wheel_separation_m>0.50</wheel_separation_m>"
        "  <max_wheel_speed_rad_s>15.0</max_wheel_speed_rad_s>"
        "  <watchdog_ms>200</watchdog_ms>"
        "  <use_torque_control>false</use_torque_control>"
        "  <zero_slip>true</zero_slip>"
        "  <use_sim_time_clock>true</use_sim_time_clock>"
        "  <lockstep_preserve_cmd_on_pause>true</lockstep_preserve_cmd_on_pause>"
        "</plugin>");

    DiffDriveFidelityPlugin plugin;
    plugin.Configure(rig.model_ent, elem, rig.ecm, rig.event_mgr);

    // Start paused at t_sim = 100 ms (lockstep inter-step pause).
    plugin.PreUpdate(makeStep(100, 0, true), rig.ecm);

    // Send a wheel command while paused: must be accepted in lockstep mode.
    PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 200u, 4.0, 4.0, 20.0, 20.0, 100'000'000LL));

    // Pause tick after command must NOT clear active_cmd_ in lockstep mode.
    plugin.PreUpdate(makeStep(100, 0, true), rig.ecm);

    // Advance 150 ms of sim time: wheels must accelerate strongly toward commanded 4.0 rad/s.
    for (int ms = 101; ms <= 250; ++ms)
    {
        plugin.PreUpdate(makeStep(ms, 1, false), rig.ecm);
    }
    EXPECT_GT(rig.jointCmd(rig.left_joint), 1.5);
    EXPECT_GT(rig.jointCmd(rig.right_joint), 1.5);

    // Pause again, then advance past 200 ms sim-time watchdog + decel settle (t_sim = 900 ms) in <1 ms wall time.
    plugin.PreUpdate(makeStep(250, 0, true), rig.ecm);
    for (int ms = 251; ms <= 900; ++ms)
    {
        plugin.PreUpdate(makeStep(ms, 1, false), rig.ecm);
    }
    EXPECT_NEAR(rig.jointCmd(rig.left_joint), 0.0, 1e-3);
    EXPECT_NEAR(rig.jointCmd(rig.right_joint), 0.0, 1e-3);
}

TEST(DiffDriveFidelityPluginTest, SporadicWheelDropoutPausesPublishWhileKeepingMotorPhysicsRunning)
{
    auto runScenario = [](double drop_rate_hz) {
        RigFixture rig;
        const std::string tag = (drop_rate_hz > 0.0) ? "wheel_drop_on" : "wheel_drop_off";
        const std::string drop_xml =
            (drop_rate_hz > 0.0)
                ? ("<wheel_dropout_rate_hz>" + std::to_string(drop_rate_hz) + "</wheel_dropout_rate_hz>"
                   "<wheel_dropout_min_s>0.17</wheel_dropout_min_s>"
                   "<wheel_dropout_max_s>0.40</wheel_dropout_max_s>")
                : std::string();
        auto elem = parsePluginElement(
            "<plugin filename='libDiffDriveFidelityPlugin.so' name='gazebo_sim::DiffDriveFidelityPlugin'>"
            "  <cmd_topic>/test/" + tag + "/cmd</cmd_topic>"
            "  <state_topic>/test/" + tag + "/state</state_topic>"
            "  <ground_truth_topic>/test/" + tag + "/gt</ground_truth_topic>"
            "  <fault_topic>/test/" + tag + "/fault</fault_topic>"
            "  <accel_limit_rad_s2>40.0</accel_limit_rad_s2>"
            "  <decel_limit_rad_s2>40.0</decel_limit_rad_s2>"
            "  <max_wheel_speed_rad_s>25.0</max_wheel_speed_rad_s>"
            "  <tau_motor_s>0.01</tau_motor_s>"
            "  <default_watchdog_ms>400</default_watchdog_ms>"
            "  <state_rate_hz>50.0</state_rate_hz>"
            "  <noise_seed>4242</noise_seed>" +
            drop_xml +
            "</plugin>");
        DiffDriveFidelityPlugin plugin;
        plugin.Configure(rig.model_ent, elem, rig.ecm, rig.event_mgr);

        double min_cmd_after_ramp = 1e9;
        for (int ms = 1; ms <= 4000; ++ms)
        {
            if (ms % 50 == 1)
            {
                PluginTestAccess::handleWheelCmd(plugin, makeCmdMsg(1u, 400u, 6.0, 6.0, 40.0, 40.0, steadyNowNs()));
            }
            plugin.PreUpdate(makeStep(ms, 1, false), rig.ecm);
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.left_joint, {0.006 * ms});
            rig.ecm.SetComponentData<gz::sim::components::JointPosition>(rig.right_joint, {0.006 * ms});
            plugin.PostUpdate(makeStep(ms, 1, false), rig.ecm);
            if (ms >= 500)
            {
                min_cmd_after_ramp = std::min(min_cmd_after_ramp, rig.jointCmd(rig.left_joint));
            }
        }
        EXPECT_GT(min_cmd_after_ramp, 5.5) << "wheel motor command must keep running during readout dropout";
        return plugin.publishedWheelStateCount();
    };

    const uint64_t pub_off = runScenario(0.0);
    const uint64_t pub_on  = runScenario(2.0);
    EXPECT_GE(pub_off, 195u);
    EXPECT_GT(pub_on, 40u);
    EXPECT_LT(pub_on, pub_off - 15u);
}

TEST(GroundTruthJsonMergeTest, RoundTripsBodyClearanceAndPostureFields)
{
    const std::string raw =
        "{\"sim_time_ns\":1234000000,\"id\":\"target_worker\",\"role\":\"target\",\"x\":2.500,\"y\":-0.100,\"z\":0.000,"
        "\"yaw\":0.000,\"vx\":0.000,\"vy\":0.000,\"speed_mps\":0.000,\"posture\":\"bend\",\"posture_progress\":0.850,"
        "\"clearance_trunk_m\":0.120,\"clearance_legs_m\":0.210,\"clearance_arms_m\":-0.045,"
        "\"clearance_min_m\":-0.045}";
    ParsedPersonTruth parsed;
    ASSERT_TRUE(parsePersonTruthJson(raw, parsed));
    EXPECT_EQ(parsed.id, "target_worker");
    EXPECT_TRUE(parsed.has_posture);
    EXPECT_EQ(parsed.posture, "bend");
    EXPECT_NEAR(parsed.posture_progress, 0.850, 1e-6);
    EXPECT_TRUE(parsed.has_body_clearance);
    EXPECT_NEAR(parsed.clearance_trunk_m, 0.120, 1e-6);
    EXPECT_NEAR(parsed.clearance_legs_m, 0.210, 1e-6);
    EXPECT_NEAR(parsed.clearance_arms_m, -0.045, 1e-6);
    EXPECT_NEAR(parsed.clearance_min_m, -0.045, 1e-6);

    std::vector<ParsedPersonTruth> people{parsed};
    const std::string merged = formatPeopleTruthGtSuffix(people);
    EXPECT_NE(merged.find("\"posture\":\"bend\""), std::string::npos);
    EXPECT_NE(merged.find("\"posture_progress\":0.8500"), std::string::npos);
    EXPECT_NE(merged.find("\"clearance_arms_m\":-0.0450"), std::string::npos);
    EXPECT_NE(merged.find("\"clearance_min_m\":-0.0450"), std::string::npos);
}

}  // namespace

int main(int argc, char **argv)
{
    if (setenv("GZ_PARTITION", "gazebo_sim_local", 0) != 0 ||
        setenv("GZ_PARTITION", gz::transport::Uuid().ToString().c_str(), 1) != 0)
    {
        std::perror("setenv GZ_PARTITION");
        return 1;
    }
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
