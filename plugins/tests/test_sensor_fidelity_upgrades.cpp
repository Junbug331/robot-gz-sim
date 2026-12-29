// Unit and plugin tests for SweptLidarPlugin and ImuNoiseModel fidelity upgrades:
// own-arm link occlusion, grazing/baseline/low-remission dropouts, caster edge stray returns,
// rotor period jitter, bounded IMU bias RW, ADC quantization, and monotonic delivery timing.
#include "SweptLidarPlugin.h"
#include "gazebo_sim_policy/ImuNoiseModel.h"
#include "gazebo_sim_policy/SweptLidarNoiseModel.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/components/World.hh>
#include <sdf/Box.hh>
#include <sdf/Geometry.hh>
#include <sdf/Root.hh>

namespace
{

using namespace gazebo_sim;

std::shared_ptr<sdf::Element> parsePluginXml(const std::string &plugin_xml)
{
    const std::string doc =
        "<sdf version='1.9'><world name='w'><model name='m'><link name='base_link'/>" + plugin_xml +
        "</model></world></sdf>";
    sdf::Root root;
    const sdf::Errors errs = root.LoadSdfString(doc);
    EXPECT_TRUE(errs.empty()) << (errs.empty() ? "" : errs.front().Message());
    return root.Element()->GetElement("world")->GetElement("model")->GetElement("plugin");
}

gz::sim::UpdateInfo makeStep(int64_t sim_ms, int64_t dt_ms = 1)
{
    gz::sim::UpdateInfo info;
    info.simTime = std::chrono::milliseconds(sim_ms);
    info.dt      = std::chrono::milliseconds(dt_ms);
    info.paused  = false;
    return info;
}

struct FidelityRig
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;
    gz::sim::Entity                 world_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 robot_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 lidar0_link{gz::sim::kNullEntity};
    gz::sim::Entity                 base_link{gz::sim::kNullEntity};

    FidelityRig()
    {
        world_ent = ecm.CreateEntity();
        ecm.CreateComponent(world_ent, gz::sim::components::World());

        robot_ent = ecm.CreateEntity();
        ecm.CreateComponent(robot_ent, gz::sim::components::Model());
        ecm.CreateComponent(robot_ent, gz::sim::components::Name("arm_amr"));
        ecm.CreateComponent(robot_ent, gz::sim::components::ParentEntity(world_ent));
        ecm.CreateComponent(robot_ent, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        lidar0_link = addRobotLink("lidar_0_link", gz::math::Pose3d::Zero);
        base_link   = addRobotLink("base_link", gz::math::Pose3d::Zero);
    }

    gz::sim::Entity addRobotLink(const std::string &link_name, const gz::math::Pose3d &model_T_link)
    {
        const auto link_ent = ecm.CreateEntity();
        ecm.CreateComponent(link_ent, gz::sim::components::Link());
        ecm.CreateComponent(link_ent, gz::sim::components::Name(link_name));
        ecm.CreateComponent(link_ent, gz::sim::components::ParentEntity(robot_ent));
        ecm.CreateComponent(link_ent, gz::sim::components::Pose(model_T_link));
        return link_ent;
    }

    gz::sim::Entity addBoxCollider(gz::sim::Entity parent_link, const std::string &col_name,
                                   const gz::math::Pose3d &link_T_col, double sx, double sy, double sz)
    {
        const auto col_ent = ecm.CreateEntity();
        ecm.CreateComponent(col_ent, gz::sim::components::Collision());
        ecm.CreateComponent(col_ent, gz::sim::components::Name(col_name));
        ecm.CreateComponent(col_ent, gz::sim::components::ParentEntity(parent_link));
        ecm.CreateComponent(col_ent, gz::sim::components::Pose(link_T_col));
        sdf::Geometry geom;
        geom.SetType(sdf::GeometryType::BOX);
        sdf::Box box;
        box.SetSize(gz::math::Vector3d(sx, sy, sz));
        geom.SetBoxShape(box);
        ecm.CreateComponent(col_ent, gz::sim::components::Geometry(geom));
        return col_ent;
    }

    gz::sim::Entity addStaticBoxModel(const std::string &name, const gz::math::Pose3d &world_T_box,
                                      double sx, double sy, double sz, const std::string &col_name = "col")
    {
        const auto m = ecm.CreateEntity();
        ecm.CreateComponent(m, gz::sim::components::Model());
        ecm.CreateComponent(m, gz::sim::components::Name(name));
        ecm.CreateComponent(m, gz::sim::components::ParentEntity(world_ent));
        ecm.CreateComponent(m, gz::sim::components::Static(true));
        ecm.CreateComponent(m, gz::sim::components::Pose(world_T_box));

        const auto l = ecm.CreateEntity();
        ecm.CreateComponent(l, gz::sim::components::Link());
        ecm.CreateComponent(l, gz::sim::components::Name("link"));
        ecm.CreateComponent(l, gz::sim::components::ParentEntity(m));
        ecm.CreateComponent(l, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        addBoxCollider(l, col_name, gz::math::Pose3d::Zero, sx, sy, sz);
        return m;
    }

    void finishStep()
    {
        ecm.ProcessRemoveEntityRequests();
        ecm.ClearNewlyCreatedEntities();
    }
};

TEST(SensorFidelityUpgrades, IdealDefaultsAreBitIdenticalAcrossAllNewKnobs)
{
    SweptLidarNoiseConfig cfg{};
    std::string           err;
    ASSERT_TRUE(cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(cfg.baseline_dropout_prob, 0.0);
    EXPECT_DOUBLE_EQ(cfg.low_remission_dropout_prob, 0.0);
    EXPECT_DOUBLE_EQ(cfg.edge_stray_prob, 0.0);
    EXPECT_DOUBLE_EQ(cfg.period_jitter_std_s, 0.0);

    // Zero-flag passes consume zero RNG draws and leave range/intensity buffers bit-identical.
    const std::vector<float> base_ranges = {4.50f, 4.50f, 1.10f, 1.10f, 4.50f, 4.50f};
    const std::vector<float> base_intens = {200.0f, 200.0f, 200.0f, 200.0f, 200.0f, 200.0f};
    auto                     r_copy      = base_ranges;
    auto                     i_copy      = base_intens;
    std::mt19937             rng(12345u);
    const std::mt19937       rng_before = rng;
    applyBaselineDropoutPass(cfg, r_copy, rng, &i_copy);
    applyEdgeStrayPass(cfg, r_copy, rng, &i_copy);
    EXPECT_EQ(r_copy, base_ranges);
    EXPECT_EQ(i_copy, base_intens);
    EXPECT_EQ(rng, rng_before);
    EXPECT_EQ(computeJitteredScanPeriodNs(66666667LL, 0.0, 1.5), 66666667LL);

    // Plugin with omitted vs explicit zero new SDF tags produces bit-identical scans & timestamps.
    FidelityRig rig;
    rig.addStaticBoxModel("wall", gz::math::Pose3d(4.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.2, 8.0, 2.0);
    rig.addStaticBoxModel("caster", gz::math::Pose3d(1.2, 0.0, 0.0, 0.0, 0.0, 0.0), 0.1, 0.2, 2.0);
    rig.finishStep();

    const std::string common_xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
        "<fov_min_deg>-90.0</fov_min_deg><fov_max_deg>90.0</fov_max_deg>"
        "<num_beams>91</num_beams><scan_rate_hz>15.0</scan_rate_hz><slices_per_rev>10</slices_per_rev>"
        "<range_noise_std_m>0.003</range_noise_std_m><noise_seed>9911</noise_seed>";

    SweptLidarPlugin lidar_omitted;
    SweptLidarPlugin lidar_explicit_zero;
    lidar_omitted.Configure(
        rig.robot_ent,
        parsePluginXml(common_xml + "<topic>/test/id/a</topic><swept_topic>/test/id/as</swept_topic></plugin>"),
        rig.ecm, rig.event_mgr);
    lidar_explicit_zero.Configure(
        rig.robot_ent,
        parsePluginXml(common_xml + "<topic>/test/id/b</topic><swept_topic>/test/id/bs</swept_topic>"
                                    "<occlude_own_link_patterns></occlude_own_link_patterns>"
                                    "<baseline_dropout_prob>0.0</baseline_dropout_prob>"
                                    "<low_remission_dropout_prob>0.0</low_remission_dropout_prob>"
                                    "<edge_stray_prob>0.0</edge_stray_prob>"
                                    "<period_jitter_std_s>0.0</period_jitter_std_s></plugin>"),
        rig.ecm, rig.event_mgr);

    for (int ms = 1; ms <= 150; ++ms)
    {
        lidar_omitted.PostUpdate(makeStep(ms, 1), rig.ecm);
        lidar_explicit_zero.PostUpdate(makeStep(ms, 1), rig.ecm);
    }
    ASSERT_GE(lidar_omitted.publishedScanCount(), 2u);
    EXPECT_EQ(lidar_omitted.publishedScanCount(), lidar_explicit_zero.publishedScanCount());
    EXPECT_EQ(lidar_omitted.lastScanStartSimNs(), lidar_explicit_zero.lastScanStartSimNs());
    EXPECT_EQ(lidar_omitted.lastScanEndSimNs(), lidar_explicit_zero.lastScanEndSimNs());
    EXPECT_EQ(lidar_omitted.lastRangesM(), lidar_explicit_zero.lastRangesM());
    EXPECT_EQ(lidar_omitted.lastIntensities(), lidar_explicit_zero.lastIntensities());
    EXPECT_EQ(lidar_omitted.lastOffsetsUs(), lidar_explicit_zero.lastOffsetsUs());
}

TEST(SensorFidelityUpgrades, OwnArmLinkOcclusionBlocksArmLinksButIgnoresBaseChassisAndArmNamedBodyCol)
{
    // Pure policy checks: base_link with collision "arm_amr_body_col" must NOT occlude,
    // while moving arm links and fixed-joint lumped arm links MUST occlude.
    const auto tokens = parseDelimitedPatterns("arm_, link1, link2, link3, link4, link5, link6, gripper, wrist");
    EXPECT_FALSE(shouldOccludeOwnLink("base_link", "arm_amr_body_col", "lidar_0_link", tokens));
    EXPECT_FALSE(shouldOccludeOwnLink("lidar_0_link", "arm_lidar_housing", "lidar_0_link", tokens));
    EXPECT_TRUE(shouldOccludeOwnLink("arm_link2", "col", "lidar_0_link", tokens));
    EXPECT_TRUE(shouldOccludeOwnLink("link3", "link3_col", "lidar_0_link", tokens));
    EXPECT_TRUE(shouldOccludeOwnLink("wrist_link", "collision", "lidar_0_link", tokens));
    EXPECT_TRUE(shouldOccludeOwnLink("gripper_left_link", "collision", "lidar_0_link", tokens));
    EXPECT_TRUE(shouldOccludeOwnLink("base_link", "base_link_fixed_joint_lump__arm_base_link_collision", "lidar_0_link",
                                     tokens));

    // Plugin integration test:
    //  - Wall at x = 4.0 m (near face x = 3.9 m)
    //  - Own chassis collider on base_link named "arm_amr_body_col" at x = 0.25 m (must be ignored!)
    //  - Own arm link "arm_link3" at x = 0.60 m (near face x = 0.50 m, must occlude when enabled!)
    FidelityRig rig;
    rig.addStaticBoxModel("front_wall", gz::math::Pose3d(4.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.2, 8.0, 2.0);
    rig.addBoxCollider(rig.base_link, "arm_amr_body_col", gz::math::Pose3d(0.25, 0.0, 0.0, 0.0, 0.0, 0.0), 0.1, 0.4,
                       0.4);
    const auto arm_link3 = rig.addRobotLink("arm_link3", gz::math::Pose3d(0.60, 0.0, 0.0, 0.0, 0.0, 0.0));
    rig.addBoxCollider(arm_link3, "collision", gz::math::Pose3d::Zero, 0.2, 0.2, 0.4);
    rig.finishStep();

    const std::string base_xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
        "<fov_min_deg>-90.0</fov_min_deg><fov_max_deg>90.0</fov_max_deg>"
        "<num_beams>33</num_beams><scan_rate_hz>10.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
        "<range_noise_std_m>0.0</range_noise_std_m><noise_seed>42</noise_seed>";

    SweptLidarPlugin lidar_off;
    SweptLidarPlugin lidar_on;
    lidar_off.Configure(
        rig.robot_ent,
        parsePluginXml(base_xml + "<topic>/test/arm/off</topic><swept_topic>/test/arm/offs</swept_topic></plugin>"),
        rig.ecm, rig.event_mgr);
    lidar_on.Configure(
        rig.robot_ent,
        parsePluginXml(base_xml +
                       "<topic>/test/arm/on</topic><swept_topic>/test/arm/ons</swept_topic>"
                       "<occlude_own_link_patterns>arm_,link1,link2,link3,link4,link5,link6,gripper,wrist"
                       "</occlude_own_link_patterns></plugin>"),
        rig.ecm, rig.event_mgr);

    lidar_off.PostUpdate(makeStep(10, 10), rig.ecm);
    lidar_on.PostUpdate(makeStep(10, 10), rig.ecm);
    lidar_off.PostUpdate(makeStep(110, 100), rig.ecm);
    lidar_on.PostUpdate(makeStep(110, 100), rig.ecm);
    ASSERT_EQ(lidar_off.publishedScanCount(), 1u);
    ASSERT_EQ(lidar_on.publishedScanCount(), 1u);

    // Beam 16 points along +X: off sees wall (3.9 m), on sees arm_link3 (0.50 m), ignoring base_link arm_amr_body_col (0.20 m).
    EXPECT_NEAR(lidar_off.lastRangesM()[16], 3.9f, 0.02f);
    EXPECT_NEAR(lidar_on.lastRangesM()[16], 0.50f, 0.02f);

    // Retract arm_link3 out of scan plane (z = +1.5 m): lidar_on sees straight through base_link to wall (3.9 m).
    rig.ecm.SetComponentData<gz::sim::components::Pose>(arm_link3, gz::math::Pose3d(0.60, 0.0, 1.5, 0.0, 0.0, 0.0));
    lidar_on.PostUpdate(makeStep(210, 100), rig.ecm);
    ASSERT_EQ(lidar_on.publishedScanCount(), 2u);
    EXPECT_NEAR(lidar_on.lastRangesM()[16], 3.9f, 0.02f);
}

TEST(SensorFidelityUpgrades, NearRangeOwnArmColumnDropsRayAndHidesWallBehindIt)
{
    // Reproduces TB3+OMX arm column behind LiDAR:
    //  - Rear wall at x = -2.0 m (near face x = -1.9 m) and front wall at x = +2.0 m (near face x = +1.9 m)
    //  - Arm column "link1" ("arm_link1_col") centered at x = -0.068 m, size 0.047 x 0.029 x 0.0405 m
    //    (front face 0.0445 m behind LiDAR, strictly < min_range_m = 0.12 m)
    //  - Sensor's own lidar_0_link housing collider (must NEVER self-occlude even if matched by pattern)
    FidelityRig rig;
    rig.addStaticBoxModel("rear_wall", gz::math::Pose3d(-2.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.2, 8.0, 2.0);
    rig.addStaticBoxModel("front_wall", gz::math::Pose3d(2.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.2, 8.0, 2.0);
    rig.addBoxCollider(rig.lidar0_link, "lidar_0_link_arm_guard_col", gz::math::Pose3d::Zero, 0.064, 0.064, 0.02);
    const auto link1 = rig.addRobotLink("link1", gz::math::Pose3d(-0.068, 0.0, 0.0, 0.0, 0.0, 0.0));
    rig.addBoxCollider(link1, "arm_link1_col", gz::math::Pose3d::Zero, 0.047, 0.029, 0.0405);
    rig.finishStep();

    const std::string base_xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
        "<fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>"
        "<num_beams>360</num_beams><scan_rate_hz>10.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
        "<min_range_m>0.12</min_range_m><max_range_m>3.5</max_range_m>"
        "<range_noise_std_m>0.0</range_noise_std_m><noise_seed>42</noise_seed>";

    SweptLidarPlugin lidar_link_pat;
    SweptLidarPlugin lidar_pipe_col_pat;
    lidar_link_pat.Configure(
        rig.robot_ent,
        parsePluginXml(base_xml +
                       "<topic>/test/near_arm/link</topic><swept_topic>/test/near_arm/links</swept_topic>"
                       "<occlude_own_link_patterns>link1|link2|link3|gripper</occlude_own_link_patterns></plugin>"),
        rig.ecm, rig.event_mgr);
    lidar_pipe_col_pat.Configure(
        rig.robot_ent,
        parsePluginXml(base_xml +
                       "<topic>/test/near_arm/col</topic><swept_topic>/test/near_arm/cols</swept_topic>"
                       "<self_occlude_collision_pattern>other_col|arm_link1_col|lidar_0_link_arm_guard_col"
                       "</self_occlude_collision_pattern></plugin>"),
        rig.ecm, rig.event_mgr);

    lidar_link_pat.PostUpdate(makeStep(10, 10), rig.ecm);
    lidar_pipe_col_pat.PostUpdate(makeStep(10, 10), rig.ecm);
    lidar_link_pat.PostUpdate(makeStep(110, 100), rig.ecm);
    lidar_pipe_col_pat.PostUpdate(makeStep(110, 100), rig.ecm);
    ASSERT_EQ(lidar_link_pat.publishedScanCount(), 1u);
    ASSERT_EQ(lidar_pipe_col_pat.publishedScanCount(), 1u);

    for (const auto *plug : {&lidar_link_pat, &lidar_pipe_col_pat})
    {
        const auto &r = plug->lastRangesM();
        ASSERT_EQ(r.size(), 360u);
        // Beam 0 = -180 deg (straight back through link1): must return 0.0 (no return, rear wall hidden).
        EXPECT_FLOAT_EQ(r[0], 0.0f);
        EXPECT_FLOAT_EQ(r[10], 0.0f);
        EXPECT_FLOAT_EQ(r[350], 0.0f);
        // Outside the +-18 deg arm shadow (e.g. -155 deg = beam 25, +155 deg = beam 335), rear wall is visible.
        EXPECT_NEAR(r[25], 1.9f / std::cos(25.0 * M_PI / 180.0), 0.03f);
        EXPECT_NEAR(r[335], 1.9f / std::cos(25.0 * M_PI / 180.0), 0.03f);
        // Beam 180 = 0 deg (straight forward): front wall is visible (own lidar_0_link housing never blocks).
        EXPECT_NEAR(r[180], 1.9f, 0.02f);
    }
}

TEST(SensorFidelityUpgrades, EdgeStrayFiresOnlyAtDiscontinuitiesWithinBoundsAndIsDeterministic)
{
    // Smooth wall at 4.50 m with a 3-beam foreground caster at 1.10 m (indices 10, 11, 12).
    std::vector<float> base(25u, 4.50f);
    base[10] = 1.10f;
    base[11] = 1.10f;
    base[12] = 1.10f;

    SweptLidarNoiseConfig cfg{};
    cfg.edge_stray_prob         = 1.0;
    cfg.edge_stray_jump_m       = 0.25;
    cfg.edge_stray_offset_min_m = 0.13;
    cfg.edge_stray_offset_max_m = 0.45;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    auto         scan_a = base;
    auto         scan_b = base;
    std::mt19937 rng_a(777u);
    std::mt19937 rng_b(777u);
    applyEdgeStrayPass(cfg, scan_a, rng_a);
    applyEdgeStrayPass(cfg, scan_b, rng_b);
    EXPECT_EQ(scan_a, scan_b);

    // Edge beams: 9 (bg next to fg), 10 (fg next to bg), 12 (fg next to bg), 13 (bg next to fg).
    for (std::size_t i = 0; i < base.size(); ++i)
    {
        const bool is_edge = (i == 9u || i == 10u || i == 12u || i == 13u);
        if (!is_edge)
        {
            EXPECT_FLOAT_EQ(scan_a[i], base[i]) << "non-edge beam perturbed at i=" << i;
        }
        else
        {
            const double delta = std::abs(static_cast<double>(scan_a[i]) - static_cast<double>(base[i]));
            EXPECT_GE(delta, 0.13 - 1e-5) << "edge stray below min at i=" << i;
            EXPECT_LE(delta, 0.45 + 1e-5) << "edge stray above max at i=" << i;
            if (i == 10u || i == 12u)
            {
                EXPECT_GT(scan_a[i], base[i]);  // foreground caster edge pulls outward toward background
            }
            else
            {
                EXPECT_LT(scan_a[i], base[i]);  // background wall edge pulls inward toward caster
            }
        }
    }

    // Smooth wall with gentle 0.05 m ramp (< 0.25 m jump) must remain 100% untouched.
    std::vector<float> smooth(40u);
    for (std::size_t i = 0; i < smooth.size(); ++i) smooth[i] = 2.0f + 0.05f * static_cast<float>(i);
    auto         smooth_out = smooth;
    std::mt19937 rng_s(888u);
    applyEdgeStrayPass(cfg, smooth_out, rng_s);
    EXPECT_EQ(smooth_out, smooth);

    // Invalid bounds rejected.
    SweptLidarNoiseConfig bad = cfg;
    bad.edge_stray_offset_min_m = 0.50;
    bad.edge_stray_offset_max_m = 0.40;
    EXPECT_FALSE(bad.validate(err));
}

TEST(SensorFidelityUpgrades, BaselineLowRemissionGrazingDropoutsAndRotorJitterAreMonotonicAndDeterministic)
{
    // 1. Baseline & low-remission dropout pure policy checks.
    SweptLidarNoiseConfig drop_cfg{};
    drop_cfg.baseline_dropout_prob      = 0.10;
    drop_cfg.low_remission_dropout_prob = 0.25;
    std::string err;
    ASSERT_TRUE(drop_cfg.validate(err)) << err;

    std::vector<float> ranges(4000u, 3.0f);
    std::vector<float> intens(4000u, 200.0f);
    std::mt19937       rng(5050u);
    applyBaselineDropoutPass(drop_cfg, ranges, rng, &intens);
    int dropped = 0;
    for (std::size_t i = 0; i < ranges.size(); ++i)
    {
        if (ranges[i] == 0.0f)
        {
            EXPECT_FLOAT_EQ(intens[i], 0.0f);
            ++dropped;
        }
    }
    EXPECT_NEAR(static_cast<double>(dropped) / static_cast<double>(ranges.size()), 0.10, 0.02);
    EXPECT_DOUBLE_EQ(applyLowRemissionDropout(drop_cfg, 3.0, true, 0.10), 0.0);
    EXPECT_DOUBLE_EQ(applyLowRemissionDropout(drop_cfg, 3.0, true, 0.50), 3.0);
    EXPECT_DOUBLE_EQ(applyLowRemissionDropout(drop_cfg, 3.0, false, 0.01), 3.0);

    // 2. Plugin rotor period jitter: monotonic intra-scan & cross-revolution timestamps + deterministic Reset().
    FidelityRig rig;
    rig.addStaticBoxModel("wall", gz::math::Pose3d(3.5, 0.0, 0.0, 0.0, 0.0, 0.0), 0.2, 8.0, 2.0);
    rig.addStaticBoxModel("dark_tire", gz::math::Pose3d(0.0, 2.5, 0.0, 0.0, 0.0, 0.0), 2.0, 0.2, 2.0, "tire_col");
    rig.finishStep();

    const std::string xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
        "<topic>/test/jit/scan</topic><swept_topic>/test/jit/swept</swept_topic>"
        "<fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>"
        "<num_beams>180</num_beams><scan_rate_hz>10.0</scan_rate_hz><slices_per_rev>10</slices_per_rev>"
        "<continuous_beam_interp>true</continuous_beam_interp>"
        "<range_noise_std_m>0.002</range_noise_std_m>"
        "<baseline_dropout_prob>0.01</baseline_dropout_prob>"
        "<low_remission_dropout_prob>0.20</low_remission_dropout_prob>"
        "<grazing_dropout_prob>0.10</grazing_dropout_prob>"
        "<period_jitter_std_s>0.002</period_jitter_std_s>"
        "<noise_seed>314159</noise_seed></plugin>";

    SweptLidarPlugin lidar;
    lidar.Configure(rig.robot_ent, parsePluginXml(xml), rig.ecm, rig.event_mgr);

    auto collectRun = [&]() {
        std::vector<int64_t> starts;
        std::vector<int64_t> ends;
        int64_t              prev_last_beam_ns = -1;
        uint64_t             seen              = lidar.publishedScanCount();
        for (int ms = 1; ms <= 1600; ++ms)
        {
            lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
            if (lidar.publishedScanCount() > seen)
            {
                seen = lidar.publishedScanCount();
                const int64_t s_ns = lidar.lastScanStartSimNs();
                const int64_t e_ns = lidar.lastScanEndSimNs();
                const auto   &offs = lidar.lastOffsetsUs();
                EXPECT_TRUE(std::is_sorted(offs.begin(), offs.end()));
                EXPECT_EQ(offs.front(), 0);
                EXPECT_GT(e_ns, s_ns);
                const int64_t first_beam_ns = s_ns + static_cast<int64_t>(offs.front()) * 1000LL;
                const int64_t last_beam_ns  = s_ns + static_cast<int64_t>(offs.back()) * 1000LL;
                EXPECT_GT(first_beam_ns, prev_last_beam_ns);
                EXPECT_LE(last_beam_ns, e_ns);
                prev_last_beam_ns = last_beam_ns;
                starts.push_back(s_ns);
                ends.push_back(e_ns);
            }
        }
        return std::pair<std::vector<int64_t>, std::vector<int64_t>>{starts, ends};
    };

    const auto [starts1, ends1] = collectRun();
    ASSERT_GE(starts1.size(), 12u);

    // Revolution periods must exhibit non-zero jitter around 100 ms while staying bounded within +-15%.
    double sum_dt = 0.0;
    double sum_sq = 0.0;
    for (std::size_t i = 1u; i < starts1.size(); ++i)
    {
        const double dt_s = static_cast<double>(starts1[i] - starts1[i - 1u]) * 1e-9;
        EXPECT_GT(dt_s, 0.085);
        EXPECT_LT(dt_s, 0.115);
        sum_dt += dt_s;
        sum_sq += dt_s * dt_s;
    }
    const double n_dt   = static_cast<double>(starts1.size() - 1u);
    const double mean_s = sum_dt / n_dt;
    const double std_s  = std::sqrt(std::max(0.0, sum_sq / n_dt - mean_s * mean_s));
    EXPECT_NEAR(mean_s, 0.100, 0.004);
    EXPECT_GT(std_s, 0.0005);

    // Reset replays jittered revolution timestamps bit-for-bit identically.
    lidar.Reset(makeStep(0, 0), rig.ecm);
    const auto [starts2, ends2] = collectRun();
    EXPECT_EQ(starts2, starts1);
    EXPECT_EQ(ends2, ends1);
}

TEST(SensorFidelityUpgrades, ImuBoundedBiasRwQuantizationAndMonotonicDeliveryJitter)
{
    // 1. Static bias + bounded random-walk drift + WT901 16-bit ADC quantization.
    ImuNoiseConfig cfg{};
    cfg.accel_noise_std_mps2     = 0.00516;
    cfg.gyro_noise_std_rad_s     = 0.000527;
    cfg.accel_bias_init_mps2     = {0.05, -0.02, 0.01};
    cfg.gyro_bias_init_rad_s     = {0.001, -0.001, 0.002};
    cfg.accel_bias_rw_std        = 0.05;   // intentionally large to hit bound
    cfg.gyro_bias_rw_std         = 0.005;  // intentionally large to hit bound
    cfg.accel_bias_rw_bound_mps2 = 0.049;
    cfg.gyro_bias_rw_bound_rad_s = 0.00087;
    cfg.accel_quant_mps2         = 0.004789;
    cfg.gyro_quant_rad_s         = 0.0010653;

    ImuNoiseModel model;
    std::string   why;
    ASSERT_TRUE(model.configure(cfg, why, 0x12345678u)) << why;

    ImuSampleInput in{};
    in.dt_s = 0.01;
    bool hit_gyro_bound = false;
    bool hit_accel_bound = false;
    for (int i = 0; i < 20000; ++i)
    {
        const auto out = model.step(in);
        for (std::size_t k = 0; k < 3u; ++k)
        {
            const double da = out.accel_bias_mps2[k] - cfg.accel_bias_init_mps2[k];
            const double dg = out.gyro_bias_rad_s[k] - cfg.gyro_bias_init_rad_s[k];
            EXPECT_LE(std::abs(da), cfg.accel_bias_rw_bound_mps2 + 1e-12);
            EXPECT_LE(std::abs(dg), cfg.gyro_bias_rw_bound_rad_s + 1e-12);
            if (std::abs(da) >= cfg.accel_bias_rw_bound_mps2 - 1e-9) hit_accel_bound = true;
            if (std::abs(dg) >= cfg.gyro_bias_rw_bound_rad_s - 1e-9) hit_gyro_bound = true;

            const double aq = out.accel_mps2[k] / cfg.accel_quant_mps2;
            const double gq = out.gyro_rad_s[k] / cfg.gyro_quant_rad_s;
            EXPECT_NEAR(aq, std::round(aq), 1e-9);
            EXPECT_NEAR(gq, std::round(gq), 1e-9);
        }
    }
    EXPECT_TRUE(hit_accel_bound);
    EXPECT_TRUE(hit_gyro_bound);

    // 2. Bounded delivery timing jitter: strictly monotonic FIFO release even under tight burst arrivals.
    ImuDeliveryTimingConfig tcfg{};
    tcfg.base_latency_s        = 0.011;
    tcfg.delivery_jitter_std_s = 0.004;
    tcfg.max_jitter_abs_s      = 0.006;
    ImuDeliveryTimingModel tm_a;
    ImuDeliveryTimingModel tm_b;
    ASSERT_TRUE(tm_a.configure(tcfg, why, 4242u)) << why;
    ASSERT_TRUE(tm_b.configure(tcfg, why, 4242u)) << why;

    int64_t              prev_rel_ns = -1;
    std::vector<int64_t> seq_a;
    std::vector<int64_t> seq_b;
    int64_t              arrival_ns = 1000000000LL;
    for (int i = 0; i < 2000; ++i)
    {
        // Alternate 0 ms burst arrivals and 10 ms nominal spacing to stress monotonic clamping.
        if (i % 4 != 0) arrival_ns += 0LL;
        else arrival_ns += 10000000LL;
        const int64_t rel_a = tm_a.computeReleaseNs(arrival_ns);
        const int64_t rel_b = tm_b.computeReleaseNs(arrival_ns);
        EXPECT_EQ(rel_a, rel_b);
        EXPECT_GT(rel_a, prev_rel_ns);
        // On non-clamped arrivals, jitter stays bounded within base_latency + max_jitter_abs.
        if (i == 0)
        {
            const double d_s = static_cast<double>(rel_a - arrival_ns) * 1e-9;
            EXPECT_GE(d_s, tcfg.base_latency_s - tcfg.max_jitter_abs_s - 1e-6);
            EXPECT_LE(d_s, tcfg.base_latency_s + tcfg.max_jitter_abs_s + 1e-6);
        }
        prev_rel_ns = rel_a;
        seq_a.push_back(rel_a);
        seq_b.push_back(rel_b);
    }

    // Reset replays identically.
    tm_a.reset();
    arrival_ns = 1000000000LL;
    for (int i = 0; i < 2000; ++i)
    {
        if (i % 4 == 0) arrival_ns += 10000000LL;
        EXPECT_EQ(tm_a.computeReleaseNs(arrival_ns), seq_a[static_cast<std::size_t>(i)]);
    }

    // Zero delivery jitter is exact deterministic base_latency_s.
    ImuDeliveryTimingConfig ideal_tcfg{};
    ideal_tcfg.base_latency_s        = 0.011;
    ideal_tcfg.delivery_jitter_std_s = 0.0;
    ImuDeliveryTimingModel tm_ideal;
    ASSERT_TRUE(tm_ideal.configure(ideal_tcfg, why, 1u)) << why;
    EXPECT_EQ(tm_ideal.computeReleaseNs(2000000000LL), 2011000000LL);
    EXPECT_EQ(tm_ideal.computeReleaseNs(2010000000LL), 2021000000LL);
}

TEST(SensorFidelityUpgrades, SweptLidarBearingNonUniformityShiftsHitBearingWithNominalHeader)
{
    FidelityRig rig;
    // Narrow 8 cm pillar at (2.0, 0.0, 0.0) (nominal bearing 0 deg = beam index 180 of 360 in [-180, 180)).
    rig.addStaticBoxModel("pillar", gz::math::Pose3d(2.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.08, 0.08, 1.0);
    rig.finishStep();

    auto runScan = [&](double bearing_scale_error, const std::string &knots_spec) {
        SweptLidarPlugin lidar;
        std::string      xml =
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<link_name>lidar_0_link</link_name><sensor_id>0</sensor_id>"
            "<topic>/test/bn_scan</topic><swept_topic>/test/bn_swpt</swept_topic>"
            "<fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>"
            "<num_beams>360</num_beams><scan_rate_hz>10.0</scan_rate_hz><sweep_direction>1</sweep_direction>"
            "<min_range_m>0.05</min_range_m><max_range_m>10.0</max_range_m>"
            "<range_noise_std_m>0.0</range_noise_std_m><slices_per_rev>1</slices_per_rev>"
            "<bearing_scale_error>" + std::to_string(bearing_scale_error) + "</bearing_scale_error>";
        if (!knots_spec.empty())
        {
            xml += "<beam_bearing_bias_deg>" + knots_spec + "</beam_bearing_bias_deg>";
        }
        xml += "<noise_seed>42</noise_seed></plugin>";
        lidar.Configure(rig.robot_ent, parsePluginXml(xml), rig.ecm, rig.event_mgr);
        for (int ms = 10; ms <= 300; ms += 10)
        {
            lidar.PostUpdate(makeStep(ms, 10), rig.ecm);
            if (lidar.publishedScanCount() > 0u) break;
        }
        EXPECT_GT(lidar.publishedScanCount(), 0u);
        return lidar.lastRangesM();
    };

    const auto nominal = runScan(0.0, "");
    const auto scaled  = runScan(0.05, "");  // +5% scale -> at +180 deg from angle_min (-180 deg), +9 deg shift!
    const auto knotted = runScan(0.0, "-180:5.0,180:5.0");

    auto minBeamIdx = [](const std::vector<float> &r) -> int {
        int   best = -1;
        float best_r = 1e9f;
        for (std::size_t i = 0; i < r.size(); ++i)
        {
            if (r[i] > 0.1f && r[i] < best_r)
            {
                best_r = r[i];
                best   = static_cast<int>(i);
            }
        }
        return best;
    };

    const int idx_nom = minBeamIdx(nominal);
    const int idx_sc  = minBeamIdx(scaled);
    const int idx_kn  = minBeamIdx(knotted);
    EXPECT_NEAR(idx_nom, 180, 1);
    // With +5% scale error, beam i samples at dev = -180 + 1.05 * i -> hits 0 deg at i = 180 / 1.05 ~= 171!
    EXPECT_NEAR(idx_sc, 171, 2);
    // With constant +5 deg knot bias, beam i samples at dev + 5 deg -> hits 0 deg at i = 175!
    EXPECT_NEAR(idx_kn, 175, 2);
}

TEST(SensorFidelityUpgrades, FiniteSpotEdgeSwitchIsPerScannerDefaultOffAndResetDeterministic)
{
    FidelityRig rig;
    // Far wall at x = 4.5 m, near wheel-like post at x = 0.55 m (half-width 0.05 m -> ~10 deg arc).
    rig.addStaticBoxModel("wall", gz::math::Pose3d(4.5, 0.0, 0.0, 0.0, 0.0, 0.0), 0.2, 10.0, 2.0);
    rig.addStaticBoxModel("wheel", gz::math::Pose3d(0.55, 0.0, 0.0, 0.0, 0.0, 0.0), 0.10, 0.10, 2.0);
    rig.finishStep();

    const std::string common =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<link_name>lidar_0_link</link_name>"
        "<fov_min_deg>-45.0</fov_min_deg><fov_max_deg>45.0</fov_max_deg>"
        "<num_beams>271</num_beams><scan_rate_hz>15.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
        "<range_noise_std_m>0.0</range_noise_std_m><noise_seed>1398228304</noise_seed>";

    SweptLidarPlugin lidar_omitted;
    SweptLidarPlugin lidar_off;
    SweptLidarPlugin lidar_on;
    lidar_omitted.Configure(
        rig.robot_ent,
        parsePluginXml(common + "<sensor_id>0</sensor_id><topic>/test/es/om</topic><swept_topic>/test/es/oms</swept_topic></plugin>"),
        rig.ecm, rig.event_mgr);
    lidar_off.Configure(
        rig.robot_ent,
        parsePluginXml(common + "<sensor_id>1</sensor_id><topic>/test/es/off</topic><swept_topic>/test/es/offs</swept_topic>"
                                "<edge_spot_enabled>false</edge_spot_enabled></plugin>"),
        rig.ecm, rig.event_mgr);
    lidar_on.Configure(
        rig.robot_ent,
        parsePluginXml(common + "<sensor_id>0</sensor_id><topic>/test/es/on</topic><swept_topic>/test/es/ons</swept_topic>"
                                "<edge_spot_enabled>true</edge_spot_enabled></plugin>"),
        rig.ecm, rig.event_mgr);

    int                perturbed_scans = 0;
    std::vector<float> first_on;
    uint64_t           prev_cnt = 0;
    for (int ms = 10; ms <= 2200; ms += 10)
    {
        const auto step = makeStep(ms, 10);
        lidar_omitted.PostUpdate(step, rig.ecm);
        lidar_off.PostUpdate(step, rig.ecm);
        lidar_on.PostUpdate(step, rig.ecm);
        if (lidar_on.publishedScanCount() > prev_cnt)
        {
            prev_cnt = lidar_on.publishedScanCount();
            EXPECT_EQ(lidar_omitted.lastRangesM(), lidar_off.lastRangesM());
            if (prev_cnt == 1u) first_on = lidar_on.lastRangesM();
            if (lidar_on.lastRangesM() != lidar_off.lastRangesM()) ++perturbed_scans;
        }
    }
    ASSERT_GE(prev_cnt, 25u);
    EXPECT_GT(perturbed_scans, 10);

    // Reset() must replay the first scan bit-for-bit identically.
    lidar_on.Reset(makeStep(0, 0), rig.ecm);
    const uint64_t before_reset_cnt = lidar_on.publishedScanCount();
    for (int ms = 10; ms <= 200; ms += 10)
    {
        lidar_on.PostUpdate(makeStep(ms, 10), rig.ecm);
        if (lidar_on.publishedScanCount() > before_reset_cnt) break;
    }
    ASSERT_GT(lidar_on.publishedScanCount(), before_reset_cnt);
    EXPECT_EQ(lidar_on.lastRangesM(), first_on);
}

TEST(SensorFidelityUpgrades, BoundedCrystalJitterLocksDualScannerPhaseWithoutWalk)
{
    FidelityRig rig;
    rig.addStaticBoxModel("wall", gz::math::Pose3d(4.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.2, 10.0, 2.0);
    rig.finishStep();

    const std::string base_xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<link_name>lidar_0_link</link_name><fov_min_deg>-45.0</fov_min_deg><fov_max_deg>225.0</fov_max_deg>"
        "<num_beams>64</num_beams><scan_rate_hz>15.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
        "<range_noise_std_m>0.003</range_noise_std_m><period_jitter_std_s>0.00191</period_jitter_std_s>"
        "<bounded_period_jitter>true</bounded_period_jitter>";

    SweptLidarPlugin l0, l1;
    l0.Configure(
        rig.robot_ent,
        parsePluginXml(base_xml + "<sensor_id>0</sensor_id><noise_seed>101</noise_seed>"
                                  "<scan_phase_offset_ns>0</scan_phase_offset_ns>"
                                  "<topic>/test/bcj/l0</topic><swept_topic>/test/bcj/l0s</swept_topic></plugin>"),
        rig.ecm, rig.event_mgr);
    l1.Configure(
        rig.robot_ent,
        parsePluginXml(base_xml + "<sensor_id>1</sensor_id><noise_seed>202</noise_seed>"
                                  "<scan_phase_offset_ns>9220000</scan_phase_offset_ns>"
                                  "<topic>/test/bcj/l1</topic><swept_topic>/test/bcj/l1s</swept_topic></plugin>"),
        rig.ecm, rig.event_mgr);

    std::vector<int64_t> starts0, starts1;
    uint64_t             c0 = 0, c1 = 0;
    for (int ms = 1; ms <= 30000; ++ms)
    {
        const auto step = makeStep(ms, 1);
        l0.PostUpdate(step, rig.ecm);
        l1.PostUpdate(step, rig.ecm);
        if (l0.publishedScanCount() > c0)
        {
            c0 = l0.publishedScanCount();
            if (!starts0.empty()) { EXPECT_GT(l0.lastScanStartSimNs(), starts0.back()); }
            starts0.push_back(l0.lastScanStartSimNs());
        }
        if (l1.publishedScanCount() > c1)
        {
            c1 = l1.publishedScanCount();
            if (!starts1.empty()) { EXPECT_GT(l1.lastScanStartSimNs(), starts1.back()); }
            starts1.push_back(l1.lastScanStartSimNs());
        }
    }
    const std::size_t n = std::min(starts0.size(), starts1.size());
    ASSERT_GE(n, 400u);

    auto dtStdMs = [](const std::vector<int64_t> &ts) -> double {
        std::vector<double> dts;
        dts.reserve(ts.size());
        for (std::size_t i = 1; i < ts.size(); ++i) dts.push_back(static_cast<double>(ts[i] - ts[i - 1]) * 1e-6);
        double mean = 0.0;
        for (double v : dts) mean += v;
        mean /= static_cast<double>(dts.size());
        double var = 0.0;
        for (double v : dts) var += (v - mean) * (v - mean);
        return std::sqrt(var / static_cast<double>(dts.size() - 1u));
    };
    EXPECT_NEAR(dtStdMs(starts0), 1.91, 0.30);
    EXPECT_NEAR(dtStdMs(starts1), 1.91, 0.30);

    // Phase difference stays locked around 9.22 ms with zero drift over 400+ revolutions.
    std::vector<double> phases_ms;
    phases_ms.reserve(n);
    double max_abs_dev_ms = 0.0;
    for (std::size_t i = 0; i < n; ++i)
    {
        const double d_ms = static_cast<double>(starts1[i] - starts0[i]) * 1e-6;
        phases_ms.push_back(d_ms);
        max_abs_dev_ms = std::max(max_abs_dev_ms, std::abs(d_ms - 9.22));
    }
    std::sort(phases_ms.begin(), phases_ms.end());
    const double med_ms = phases_ms[phases_ms.size() / 2u];
    EXPECT_NEAR(med_ms, 9.22, 0.45);
    EXPECT_LT(max_abs_dev_ms, 9.0);  // Strictly bounded (<= 2 * 3 * sigma_phi = 8.1 ms)
}

TEST(SensorFidelityUpgrades, Tim571MotionCoupledEdgeSpotPhysicsAndLegacyBitIdentity)
{
    using namespace gazebo_sim;
    const double dtheta = M_PI / 540.0;

    // 1) Legacy defaults (beam_corr=0, range_power=2.0, short_step_peak_m=0) validate cleanly and stay deterministic.
    SweptLidarNoiseConfig legacy_cfg{};
    legacy_cfg.edge_spot_enabled = true;
    std::string err;
    ASSERT_TRUE(legacy_cfg.validate(err)) << err;
    EXPECT_DOUBLE_EQ(legacy_cfg.edge_spot_beam_corr, 0.0);
    EXPECT_DOUBLE_EQ(legacy_cfg.edge_spot_range_power, 2.0);
    EXPECT_DOUBLE_EQ(legacy_cfg.edge_spot_short_step_peak_m, 0.0);

    // 2) New TiM571 12-18 fitted opt-in law.
    SweptLidarNoiseConfig tim_cfg{};
    tim_cfg.edge_spot_enabled              = true;
    tim_cfg.edge_spot_peak_prob            = 0.62;
    tim_cfg.edge_spot_sigma_u              = 0.55;
    tim_cfg.edge_spot_beam_corr            = 0.88;
    tim_cfg.edge_spot_val_beam_corr        = 0.9995;
    tim_cfg.edge_spot_temporal_corr        = 0.30;
    tim_cfg.edge_spot_val_temporal_corr    = 0.30;
    tim_cfg.edge_spot_range_power          = 0.85;
    tim_cfg.edge_spot_refl_log_mean        = 1.14;
    tim_cfg.edge_spot_refl_log_std         = 1.40;
    tim_cfg.edge_spot_short_prob_near      = 0.45;
    tim_cfg.edge_spot_short_step_peak_m    = 1.45;
    tim_cfg.edge_spot_short_step_sigma_m   = 0.65;
    tim_cfg.edge_spot_short_walk_min_m     = 0.05;
    tim_cfg.edge_spot_short_walk_max_m     = 0.25;
    ASSERT_TRUE(tim_cfg.validate(err)) << err;

    // 2a) Large step (rn=0.6 m, rf=6.1 m, step=5.5 m) across 40 edges:
    //     SHORT must be ~0%, BETWEEN mix fraction much larger than legacy 1/r^2, and scan-to-scan step at rest < 12 mm.
    std::vector<float> base_large(400, 6.1f);
    for (int e = 0; e < 40; ++e)
    {
        const std::size_t idx = static_cast<std::size_t>(5 + e * 10);
        base_large[idx]       = 0.6f;
        base_large[idx + 1]   = 0.6f;
        base_large[idx + 2]   = 0.6f;
    }

    FiniteSpotEdgeState st_tim{};
    std::mt19937        rng_tim(1225u);
    int                 short_large = 0;
    std::vector<double> btw_fracs;
    std::vector<double> rest_steps_mm;
    std::vector<int>    active_counts(40, 0);
    std::vector<float>  prev_scan(400, 0.0f);
    for (int s = 0; s < 120; ++s)
    {
        std::vector<float> scan = base_large;
        applyFiniteSpotEdgePass(tim_cfg, dtheta, scan, st_tim, rng_tim, nullptr, 0.0, 0.0);
        for (int e = 0; e < 40; ++e)
        {
            const std::size_t jb = static_cast<std::size_t>(5 + e * 10 + 3);
            const double      rv = static_cast<double>(scan[jb]);
            if (rv < 0.55)
            {
                ++short_large;
            }
            else if (rv > 0.65 && rv < 6.0)
            {
                ++active_counts[static_cast<std::size_t>(e)];
                btw_fracs.push_back((rv - 0.6) / 5.5);
                if (s > 0 && prev_scan[jb] > 0.65f && prev_scan[jb] < 6.0f)
                {
                    rest_steps_mm.push_back(1000.0 * std::abs(rv - static_cast<double>(prev_scan[jb])));
                }
            }
        }
        prev_scan = scan;
    }
    EXPECT_EQ(short_large, 0);
    ASSERT_GT(btw_fracs.size(), 200u);
    std::sort(btw_fracs.begin(), btw_fracs.end());
    EXPECT_GT(btw_fracs[btw_fracs.size() / 2u], 0.08);
    ASSERT_GT(rest_steps_mm.size(), 100u);
    std::sort(rest_steps_mm.begin(), rest_steps_mm.end());
    EXPECT_LT(rest_steps_mm[rest_steps_mm.size() / 2u], 15.0);  // Locked at rest (not 30-156 mm wander)
    int locked_beams = 0;
    for (int c : active_counts)
    {
        if (c >= 108) ++locked_beams;  // >= 90% duty cycle
    }
    EXPECT_GT(locked_beams, 0);

    // 2b) Pulse-overlap step (rn=0.6 m, rf=2.0 m, step=1.4 m) while moving: SHORT fires with undershoot in [0.05, 0.25] m.
    std::vector<float> base_mid(400, 2.0f);
    for (int e = 0; e < 40; ++e)
    {
        const std::size_t idx = static_cast<std::size_t>(5 + e * 10);
        base_mid[idx]         = 0.6f;
        base_mid[idx + 1]     = 0.6f;
        base_mid[idx + 2]     = 0.6f;
    }
    FiniteSpotEdgeState st_mid{};
    std::mt19937        rng_mid(2025u);
    int                 short_mid = 0;
    for (int s = 0; s < 80; ++s)
    {
        std::vector<float> scan = base_mid;
        applyFiniteSpotEdgePass(tim_cfg, dtheta, scan, st_mid, rng_mid, nullptr, 0.30, 0.0);
        for (int e = 0; e < 40; ++e)
        {
            const std::size_t jb = static_cast<std::size_t>(5 + e * 10 + 3);
            const double      rv = static_cast<double>(scan[jb]);
            if (rv < 0.56)
            {
                ++short_mid;
                const double under = 0.6 - rv;
                EXPECT_GE(under, 0.049);
                EXPECT_LE(under, 0.251);
            }
        }
    }
    EXPECT_GT(short_mid, 50);
}

TEST(SweptLidarSignalDropout, ZeroWhenDisabledAndMatchesNearFarStandingLaw)
{
    // 1) Disabled (s0 == 0): bit-identical and consumes zero RNG draws.
    SweptLidarNoiseConfig off_cfg{};
    off_cfg.signal_dropout_s0 = 0.0;
    std::vector<float>        base(811, 5.0f);
    std::vector<float>        scan_off = base;
    std::vector<float>        inten(811, 10755.0f);
    std::vector<float>        cos_inc(811, 0.85f);
    std::vector<uint8_t>      low_rem(811, 0u);
    SignalMarginDropoutState  st_off{};
    std::mt19937              rng_off(42u);
    std::mt19937              rng_ref(42u);
    applySignalMarginDropoutPass(off_cfg, scan_off, st_off, rng_off, &inten, &cos_inc, &low_rem, 0.0, 0.0);
    EXPECT_EQ(scan_off, base);
    EXPECT_EQ(rng_off(), rng_ref());

    // 2) Calibrated TiM571 law: near (0.6 m) near-zero & 0 runs of 3+; far (11 m, 18 m) inside 12-24 spread.
    SweptLidarNoiseConfig cfg{};
    cfg.normal_intensity            = 10755.0f;
    cfg.low_remission_intensity     = 2400.0f;
    cfg.signal_dropout_s0           = 0.0115;
    cfg.signal_dropout_r_sat_m      = 3.0;
    cfg.signal_dropout_slope        = 1.85;
    cfg.signal_dropout_spatial_corr = 0.65;
    cfg.signal_dropout_rest_corr    = 0.99;
    std::string err;
    ASSERT_TRUE(cfg.validate(err)) << err;

    auto measure_band = [&](float range_m, float cos_val, int scans, double v_mps) {
        SignalMarginDropoutState st{};
        std::mt19937             rng(1225u);
        std::vector<float>       ci(400, cos_val);
        std::vector<uint8_t>     lr(400, 0u);
        int                      empty = 0;
        int                      runs3 = 0;
        std::vector<int>         per_beam(400, 0);
        for (int s = 0; s < scans; ++s)
        {
            std::vector<float> r(400, range_m);
            applySignalMarginDropoutPass(cfg, r, st, rng, nullptr, &ci, &lr, v_mps, 0.0);
            int cur = 0;
            for (int i = 0; i < 400; ++i)
            {
                if (r[static_cast<std::size_t>(i)] <= 0.0f)
                {
                    ++empty;
                    ++per_beam[static_cast<std::size_t>(i)];
                    ++cur;
                }
                else
                {
                    if (cur >= 3) ++runs3;
                    cur = 0;
                }
            }
            if (cur >= 3) ++runs3;
        }
        int locked = 0, any_e = 0;
        for (int c : per_beam)
        {
            if (c > 0) ++any_e;
            if (c >= static_cast<int>(0.6 * scans)) ++locked;
        }
        return std::tuple<double, int, int, int>(100.0 * empty / (400.0 * scans), runs3, locked, any_e);
    };

    auto [near_pct, near_r3, near_lk, near_any] = measure_band(0.6f, 0.90f, 300, 0.5);
    EXPECT_LT(near_pct, 0.15);
    EXPECT_EQ(near_r3, 0);

    auto [mid_pct, mid_r3, mid_lk, mid_any] = measure_band(6.0f, 0.85f, 300, 0.5);
    EXPECT_GT(mid_pct, 0.25);
    EXPECT_LT(mid_pct, 1.5);

    auto [far11_pct, far11_r3, far11_lk, far11_any] = measure_band(11.0f, 0.80f, 300, 0.5);
    EXPECT_GT(far11_pct, 2.5);
    EXPECT_LT(far11_pct, 9.0);
    EXPECT_GT(far11_r3, 0);

    auto [far18_pct, far18_r3, far18_lk, far18_any] = measure_band(18.0f, 0.85f, 300, 0.5);
    EXPECT_GT(far18_pct, 12.0);
    EXPECT_LT(far18_pct, 32.0);

    // Standing lock: far wall at rest holds high-duty locked empty beams.
    auto [st_pct, st_r3, st_lk, st_any] = measure_band(15.0f, 0.85f, 100, 0.0);
    EXPECT_GT(st_any, 0);
    EXPECT_GT(st_lk, 0);
    (void)mid_r3; (void)mid_lk; (void)mid_any; (void)far11_lk; (void)far11_any; (void)far18_r3; (void)far18_lk; (void)far18_any; (void)near_lk; (void)near_any; (void)st_pct; (void)st_r3;
}

TEST(SweptLidarMultipathRangeTable, ZeroOnNearWheelsMatchesFarBandsAndPreservesFlatLegacy)
{
    // 1) Empty range table: flat legacy probability is byte-identical.
    SweptLidarNoiseConfig flat_cfg{};
    flat_cfg.multipath_behind_prob = 0.005;
    std::vector<float> a(500, 3.0f);
    std::vector<float> b = a;
    std::mt19937       r1(77u), r2(77u);
    applyMultipathBehindPass(flat_cfg, a, r1);
    applyMultipathBehindPass(flat_cfg, b, r2);
    EXPECT_EQ(a, b);
    EXPECT_EQ(r1(), r2());

    // 2) Calibrated TiM571 range table: 0 hits on <=1.2 m wheels, ~0.045% at 6 m, ~0.28% at 10 m, ~0.05% at 18 m.
    SweptLidarNoiseConfig tbl_cfg{};
    tbl_cfg.multipath_behind_prob = 0.0;
    std::string err;
    ASSERT_TRUE(parseMultipathRangeTable(
        "1.2:0.0,1.5:0.00012,4.0:0.00015,6.0:0.00045,7.8:0.00060,8.5:0.0028,14.5:0.0028,15.5:0.0005",
        tbl_cfg.multipath_behind_range_table, &err))
        << err;
    ASSERT_TRUE(tbl_cfg.validate(err)) << err;

    auto count_rate = [&](float range_m, int scans) {
        std::mt19937 rng(999u);
        int          hits = 0;
        for (int s = 0; s < scans; ++s)
        {
            std::vector<float> r(1000, range_m);
            applyMultipathBehindPass(tbl_cfg, r, rng);
            for (float v : r)
                if (v > range_m + 0.5f) ++hits;
        }
        return 100.0 * hits / (1000.0 * scans);
    };

    EXPECT_EQ(count_rate(0.8f, 200), 0.0);
    const double r3  = count_rate(3.0f, 300);
    const double r6  = count_rate(6.0f, 300);
    const double r10 = count_rate(10.0f, 200);
    const double r18 = count_rate(18.0f, 300);
    EXPECT_LT(r3, 0.04);
    EXPECT_GT(r6, 0.02);
    EXPECT_LT(r6, 0.08);
    EXPECT_GT(r10, 0.20);
    EXPECT_LT(r10, 0.38);
    EXPECT_GT(r18, 0.02);
    EXPECT_LT(r18, 0.09);
}

TEST(SensorFidelityUpgrades, ImuLiftAnisotropicAr1AndGyroZuptRelaxation)
{
    // 1. Validation rejects invalid lift AR(1) rho, negative lift axis scale, and negative ZUPT tau.
    std::string why;
    {
        ImuNoiseConfig bad{};
        bad.vib_lift_accel_ar1_rho = -0.99;
        EXPECT_FALSE(validateImuNoiseConfig(bad, why));
    }
    {
        ImuNoiseConfig bad{};
        bad.vib_lift_accel_axis_scale = {0.35, -0.1, 1.0};
        EXPECT_FALSE(validateImuNoiseConfig(bad, why));
    }
    {
        ImuNoiseConfig bad{};
        bad.gyro_bias_zupt_tau_s = -1.0;
        EXPECT_FALSE(validateImuNoiseConfig(bad, why));
    }

    // 2. Anisotropic + resonant AR(1) lift vibration matches jetson-lifter-rig 12-29:
    //    Z std ~0.029 m/s^2 with rho ~ -0.71, X/Y ~0.35x / 0.42x Z, and resets cleanly when lift stops.
    ImuNoiseConfig lcfg{};
    lcfg.accel_noise_std_mps2      = 0.0;
    lcfg.gyro_noise_std_rad_s      = 0.0;
    lcfg.accel_bias_rw_std         = 0.0;
    lcfg.gyro_bias_rw_std          = 0.0;
    lcfg.vib_lift_accel_mps2       = 0.029;
    lcfg.vib_lift_accel_axis_scale = {0.35, 0.42, 1.00};
    lcfg.vib_lift_accel_ar1_rho    = -0.71;

    ImuNoiseModel lmodel;
    ASSERT_TRUE(lmodel.configure(lcfg, why, 20261229u)) << why;

    ImuSampleInput in{};
    in.dt_s        = 0.01;
    in.lift_moving = true;
    constexpr int kN = 4000;
    std::vector<double> ax, ay, az;
    ax.reserve(kN);
    ay.reserve(kN);
    az.reserve(kN);
    for (int i = 0; i < kN; ++i)
    {
        const auto out = lmodel.step(in);
        ax.push_back(out.accel_mps2[0]);
        ay.push_back(out.accel_mps2[1]);
        az.push_back(out.accel_mps2[2] - 9.80665);
    }
    auto calc_std = [](const std::vector<double> &v) {
        double m = 0.0;
        for (double x : v) m += x;
        m /= static_cast<double>(v.size());
        double s2 = 0.0;
        for (double x : v) s2 += (x - m) * (x - m);
        return std::sqrt(s2 / static_cast<double>(v.size()));
    };
    const double sx = calc_std(ax);
    const double sy = calc_std(ay);
    const double sz = calc_std(az);
    EXPECT_NEAR(sx, 0.029 * 0.35, 0.0025);
    EXPECT_NEAR(sy, 0.029 * 0.42, 0.0025);
    EXPECT_NEAR(sz, 0.029 * 1.00, 0.0040);

    double num = 0.0, den = 0.0;
    for (int i = 1; i < kN; ++i)
    {
        num += az[static_cast<std::size_t>(i - 1)] * az[static_cast<std::size_t>(i)];
        den += az[static_cast<std::size_t>(i - 1)] * az[static_cast<std::size_t>(i - 1)];
    }
    EXPECT_NEAR(num / den, -0.71, 0.06);

    // Stopping lift zeroes lift vibration immediately.
    in.lift_moving = false;
    const auto quiet_out = lmodel.step(in);
    EXPECT_DOUBLE_EQ(quiet_out.accel_mps2[0], 0.0);
    EXPECT_DOUBLE_EQ(quiet_out.accel_mps2[2], 9.80665);

    // 3. WT901C stationary gyro ZUPT relaxation: walks during motion up to bound,
    //    then decays exponentially with tau=9.0 s toward gyro_bias_origin_ at rest.
    ImuNoiseConfig zcfg{};
    zcfg.accel_noise_std_mps2     = 0.0;
    zcfg.gyro_noise_std_rad_s     = 0.0;
    zcfg.accel_bias_rw_std        = 0.0;
    zcfg.gyro_bias_rw_std         = 0.0005;
    zcfg.gyro_bias_rw_bound_rad_s = 0.0014;
    zcfg.gyro_bias_zupt_tau_s     = 9.0;

    ImuNoiseModel zmodel;
    ASSERT_TRUE(zmodel.configure(zcfg, why, 777u)) << why;

    ImuSampleInput move_in{};
    move_in.dt_s             = 0.01;
    move_in.linear_speed_mps = 0.45;
    for (int i = 0; i < 3000; ++i)
    {
        (void)zmodel.step(move_in);
    }
    const double peak_gz_bias = zmodel.gyroBias()[2];
    ASSERT_GT(std::abs(peak_gz_bias), 0.0002);
    EXPECT_LE(std::abs(peak_gz_bias), 0.0014 + 1e-12);

    // Stand still for 9.0 s (= 1 tau) -> bias decays by exp(-1) = 0.36788.
    ImuSampleInput stop_in{};
    stop_in.dt_s = 0.01;
    for (int i = 0; i < 900; ++i)
    {
        (void)zmodel.step(stop_in);
    }
    EXPECT_NEAR(zmodel.gyroBias()[2], peak_gz_bias * std::exp(-1.0), 1e-6);

    // Stand still for another 27.0 s (= 4 tau total) -> < 2% of peak remains.
    for (int i = 0; i < 2700; ++i)
    {
        (void)zmodel.step(stop_in);
    }
    EXPECT_NEAR(zmodel.gyroBias()[2], peak_gz_bias * std::exp(-4.0), 1e-6);
}

}  // namespace
