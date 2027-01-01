// Regression tests for SweptLidarPlugin SharedWorldCache entity removal eviction.
// Verifies that removing a static or dynamic obstacle on the exact physics step a LiDAR slice
// fires never freezes the deleted obstacle as a permanent ghost in the shared RayGrid2D cache.
#include "SweptLidarPlugin.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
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

using gazebo_sim::SweptLidarPlugin;

std::shared_ptr<sdf::Element> parsePluginElement(const std::string &plugin_xml)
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

struct CacheRig
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;
    gz::sim::Entity                 world_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 robot_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 lidar0_link{gz::sim::kNullEntity};
    gz::sim::Entity                 lidar1_link{gz::sim::kNullEntity};

    CacheRig()
    {
        world_ent = ecm.CreateEntity();
        ecm.CreateComponent(world_ent, gz::sim::components::World());

        robot_ent = ecm.CreateEntity();
        ecm.CreateComponent(robot_ent, gz::sim::components::Model());
        ecm.CreateComponent(robot_ent, gz::sim::components::Name("rig"));
        ecm.CreateComponent(robot_ent, gz::sim::components::ParentEntity(world_ent));
        ecm.CreateComponent(robot_ent, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        auto addLink = [&](const std::string &name) {
            const auto l = ecm.CreateEntity();
            ecm.CreateComponent(l, gz::sim::components::Link());
            ecm.CreateComponent(l, gz::sim::components::Name(name));
            ecm.CreateComponent(l, gz::sim::components::ParentEntity(robot_ent));
            ecm.CreateComponent(l, gz::sim::components::Pose(gz::math::Pose3d::Zero));
            return l;
        };
        lidar0_link = addLink("lidar_0_link");
        lidar1_link = addLink("lidar_1_link");
        base_link   = addLink("base_link");
    }

    gz::sim::Entity base_link{gz::sim::kNullEntity};

    gz::sim::Entity addSelfBox(const std::string &col_name, double cx, double cy, double cz,
                               double sx, double sy, double sz, double yaw = 0.0)
    {
        const auto c = ecm.CreateEntity();
        ecm.CreateComponent(c, gz::sim::components::Collision());
        ecm.CreateComponent(c, gz::sim::components::Name(col_name));
        ecm.CreateComponent(c, gz::sim::components::ParentEntity(base_link));
        ecm.CreateComponent(c, gz::sim::components::Pose(gz::math::Pose3d(cx, cy, cz, 0.0, 0.0, yaw)));
        sdf::Geometry geom;
        geom.SetType(sdf::GeometryType::BOX);
        sdf::Box box;
        box.SetSize(gz::math::Vector3d(sx, sy, sz));
        geom.SetBoxShape(box);
        ecm.CreateComponent(c, gz::sim::components::Geometry(geom));
        return c;
    }

    gz::sim::Entity addBoxModel(const std::string &name, double cx, double cy, double sx, double sy,
                                bool is_static, const std::string &col_name = "col")
    {
        const auto m = ecm.CreateEntity();
        ecm.CreateComponent(m, gz::sim::components::Model());
        ecm.CreateComponent(m, gz::sim::components::Name(name));
        ecm.CreateComponent(m, gz::sim::components::ParentEntity(world_ent));
        ecm.CreateComponent(m, gz::sim::components::Static(is_static));
        ecm.CreateComponent(m, gz::sim::components::Pose(gz::math::Pose3d(cx, cy, 0.4, 0, 0, 0)));

        const auto l = ecm.CreateEntity();
        ecm.CreateComponent(l, gz::sim::components::Link());
        ecm.CreateComponent(l, gz::sim::components::ParentEntity(m));
        ecm.CreateComponent(l, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        const auto c = ecm.CreateEntity();
        ecm.CreateComponent(c, gz::sim::components::Collision());
        ecm.CreateComponent(c, gz::sim::components::Name(col_name));
        ecm.CreateComponent(c, gz::sim::components::ParentEntity(l));
        ecm.CreateComponent(c, gz::sim::components::Pose(gz::math::Pose3d::Zero));
        sdf::Geometry geom;
        geom.SetType(sdf::GeometryType::BOX);
        sdf::Box box;
        box.SetSize(gz::math::Vector3d(sx, sy, 2.0));
        geom.SetBoxShape(box);
        ecm.CreateComponent(c, gz::sim::components::Geometry(geom));
        return m;
    }

    void finishStep()
    {
        ecm.ProcessRemoveEntityRequests();
        ecm.ClearNewlyCreatedEntities();
    }
};

// Beam index 16 of 33 beams spanning [-pi/2, +pi/2] points straight ahead along +X (bearing 0).
float frontRange(const SweptLidarPlugin &lidar)
{
    const auto &ranges = lidar.lastRangesM();
    EXPECT_EQ(ranges.size(), 33u);
    return ranges[16];
}

TEST(SweptLidarSharedCache, StaticObstacleRemovedOnSliceStepLeavesZeroGhost)
{
    CacheRig rig;
    rig.addBoxModel("far_wall", 5.0, 0.0, 0.2, 8.0, /*is_static=*/true);
    rig.finishStep();

    const std::string xml0 =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
        "<scan_rate_hz>10.0</scan_rate_hz><num_beams>33</num_beams><slices_per_rev>1</slices_per_rev>"
        "<fov_min_deg>-90</fov_min_deg><fov_max_deg>90</fov_max_deg>"
        "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m>"
        "<noise_seed>42</noise_seed></plugin>";
    const std::string xml1 =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>1</sensor_id><link_name>lidar_1_link</link_name>"
        "<scan_rate_hz>10.0</scan_rate_hz><num_beams>33</num_beams><slices_per_rev>1</slices_per_rev>"
        "<fov_min_deg>-90</fov_min_deg><fov_max_deg>90</fov_max_deg>"
        "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m>"
        "<noise_seed>43</noise_seed></plugin>";

    SweptLidarPlugin l0;
    SweptLidarPlugin l1;
    l0.Configure(rig.robot_ent, parsePluginElement(xml0), rig.ecm, rig.event_mgr);
    l1.Configure(rig.robot_ent, parsePluginElement(xml1), rig.ecm, rig.event_mgr);

    int64_t  t_ms     = 10;
    uint64_t expected = 0;
    auto     stepBoth = [&]() {
        l0.PostUpdate(makeStep(t_ms), rig.ecm);
        l1.PostUpdate(makeStep(t_ms), rig.ecm);
        rig.finishStep();
        t_ms += 100;
    };

    // First PostUpdate arms scan_active_ at t=10ms (slice 0 due at t=60ms); second fires scan #1.
    stepBoth();
    stepBoth();
    ++expected;
    ASSERT_EQ(l0.publishedScanCount(), expected);
    ASSERT_EQ(l1.publishedScanCount(), expected);
    ASSERT_NEAR(frontRange(l0), 4.9f, 0.05f);
    ASSERT_NEAR(frontRange(l1), 4.9f, 0.05f);

    // Repeat 5 spawn + same-step-removal cycles for both static and dynamic boxes.
    for (int cycle = 0; cycle < 5; ++cycle)
    {
        const bool is_static = (cycle % 2 == 0);
        const auto box = rig.addBoxModel("box_" + std::to_string(cycle), 0.95, 0.0, 0.30, 0.30, is_static);

        // Scan while obstacle is present -> hits front face at x = 0.80 m.
        stepBoth();
        ++expected;
        ASSERT_EQ(l0.publishedScanCount(), expected);
        ASSERT_EQ(l1.publishedScanCount(), expected);
        ASSERT_NEAR(frontRange(l0), 0.80f, 0.05f) << "cycle=" << cycle << " static=" << is_static;
        ASSERT_NEAR(frontRange(l1), 0.80f, 0.05f) << "cycle=" << cycle << " static=" << is_static;

        // RequestRemoveEntity BEFORE PostUpdate on a slice step (exact UserCommands timing).
        rig.ecm.RequestRemoveEntity(box);
        l0.PostUpdate(makeStep(t_ms), rig.ecm);
        l1.PostUpdate(makeStep(t_ms), rig.ecm);
        ++expected;
        ASSERT_EQ(l0.publishedScanCount(), expected);
        ASSERT_EQ(l1.publishedScanCount(), expected);
        // Must already be evicted on the removal step itself!
        EXPECT_NEAR(frontRange(l0), 4.9f, 0.05f) << "removal-step ghost l0 cycle=" << cycle;
        EXPECT_NEAR(frontRange(l1), 4.9f, 0.05f) << "removal-step ghost l1 cycle=" << cycle;
        rig.finishStep();
        t_ms += 100;

        // And must remain evicted on subsequent scans after ProcessRemoveEntityRequests().
        stepBoth();
        ++expected;
        ASSERT_EQ(l0.publishedScanCount(), expected);
        ASSERT_EQ(l1.publishedScanCount(), expected);
        EXPECT_NEAR(frontRange(l0), 4.9f, 0.05f) << "persistent ghost l0 cycle=" << cycle;
        EXPECT_NEAR(frontRange(l1), 4.9f, 0.05f) << "persistent ghost l1 cycle=" << cycle;
    }
}

TEST(SweptLidarSharedCache, ContinuousBeamInterpEliminatesRotationStepJumps)
{
    CacheRig rig;
    rig.addBoxModel("front_wall", 3.5, 0.0, 0.2, 20.0, /*is_static=*/true);  // near face x = 3.4 m
    rig.finishStep();

    const std::string base_xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<link_name>lidar_0_link</link_name><fov_min_deg>-45.0</fov_min_deg><fov_max_deg>225.0</fov_max_deg>"
        "<num_beams>811</num_beams><scan_rate_hz>15.0</scan_rate_hz><slices_per_rev>20</slices_per_rev>"
        "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m>";

    SweptLidarPlugin discrete_lidar;
    SweptLidarPlugin interp_lidar;
    discrete_lidar.Configure(
        rig.robot_ent,
        parsePluginElement(base_xml + "<sensor_id>0</sensor_id><topic>/test/cbi/d_scan</topic>"
                                      "<swept_topic>/test/cbi/d_swept</swept_topic>"
                                      "<continuous_beam_interp>false</continuous_beam_interp></plugin>"),
        rig.ecm, rig.event_mgr);
    interp_lidar.Configure(
        rig.robot_ent,
        parsePluginElement(base_xml + "<sensor_id>1</sensor_id><topic>/test/cbi/i_scan</topic>"
                                      "<swept_topic>/test/cbi/i_swept</swept_topic>"
                                      "<continuous_beam_interp>true</continuous_beam_interp></plugin>"),
        rig.ecm, rig.event_mgr);

    // 1) Static robot: discrete and continuous interpolation must produce bit-identical ranges.
    for (int ms = 1; ms <= 60 && interp_lidar.publishedScanCount() < 1u; ++ms)
    {
        discrete_lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
        interp_lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
    }
    ASSERT_EQ(discrete_lidar.publishedScanCount(), 1u);
    ASSERT_EQ(interp_lidar.publishedScanCount(), 1u);
    EXPECT_EQ(discrete_lidar.lastRangesM(), interp_lidar.lastRangesM());

    // 2) Spinning robot at wz = 1.5 rad/s: run until 2 full post-reset scans complete so every slice has live 1 ms velocity.
    discrete_lidar.Reset(makeStep(0, 0), rig.ecm);
    interp_lidar.Reset(makeStep(0, 0), rig.ecm);
    const uint64_t base_disc_count = discrete_lidar.publishedScanCount();
    const uint64_t base_int_count  = interp_lidar.publishedScanCount();
    constexpr double kWzRadS = 1.5;
    int              scan2_end_ms = 0;
    for (int ms = 1; ms <= 140 && interp_lidar.publishedScanCount() < base_int_count + 2u; ++ms)
    {
        const double yaw = kWzRadS * static_cast<double>(ms) * 1e-3;
        rig.ecm.SetComponentData<gz::sim::components::Pose>(
            rig.robot_ent, gz::math::Pose3d(0.0, 0.0, 0.0, 0.0, 0.0, yaw));
        discrete_lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
        interp_lidar.PostUpdate(makeStep(ms, 1), rig.ecm);
        if (interp_lidar.publishedScanCount() == base_int_count + 2u) scan2_end_ms = ms;
    }
    ASSERT_EQ(discrete_lidar.publishedScanCount(), base_disc_count + 2u);
    ASSERT_EQ(interp_lidar.publishedScanCount(), base_int_count + 2u);
    ASSERT_GT(scan2_end_ms, 100);

    const auto &r_disc = discrete_lidar.lastRangesM();
    const auto &r_int  = interp_lidar.lastRangesM();
    const auto &off_us = interp_lidar.lastOffsetsUs();
    ASSERT_EQ(r_int.size(), 811u);
    ASSERT_EQ(off_us.size(), 811u);
    EXPECT_EQ(off_us.front(), 0);
    EXPECT_EQ(off_us.back(), 50000);
    EXPECT_TRUE(std::is_sorted(off_us.begin(), off_us.end()));
    EXPECT_GT(off_us[20], off_us[0]);
    EXPECT_LT(off_us[20], off_us[40]);

    // Scan #2 starts at t = 1 ms + 66.666667 ms = 67.666667 ms.
    const double scan2_start_s = 0.001 + (66666667.0 * 1e-9);
    constexpr double kPi = 3.14159265358979323846;
    double sq_disc = 0.0;
    double sq_int  = 0.0;
    double max_jump_disc = 0.0;
    double max_jump_int  = 0.0;
    double prev_err_disc = 0.0;
    double prev_err_int  = 0.0;
    bool   have_prev     = false;
    int    n_valid       = 0;

    for (uint32_t i = 0; i < 811u; ++i)
    {
        const double bearing   = (-45.0 + 270.0 * static_cast<double>(i) / 810.0) * kPi / 180.0;
        const double beam_t_s  = scan2_start_s + static_cast<double>(off_us[i]) * 1e-6;
        const double true_yaw  = kWzRadS * beam_t_s;
        const double world_ang = true_yaw + bearing;
        if (std::cos(world_ang) <= 0.5 || r_disc[i] <= 0.0f || r_int[i] <= 0.0f)
        {
            have_prev = false;
            continue;
        }
        const double err_disc = static_cast<double>(r_disc[i]) * std::cos(world_ang) - 3.4;
        const double err_int  = static_cast<double>(r_int[i]) * std::cos(world_ang) - 3.4;
        sq_disc += err_disc * err_disc;
        sq_int += err_int * err_int;
        ++n_valid;
        if (have_prev)
        {
            max_jump_disc = std::max(max_jump_disc, std::abs(err_disc - prev_err_disc));
            max_jump_int  = std::max(max_jump_int, std::abs(err_int - prev_err_int));
        }
        prev_err_disc = err_disc;
        prev_err_int  = err_int;
        have_prev     = true;
    }
    ASSERT_GT(n_valid, 150);
    EXPECT_GT(std::sqrt(sq_disc / n_valid), 0.002);
    EXPECT_LT(std::sqrt(sq_int / n_valid), 1e-3);
    EXPECT_GT(max_jump_disc, 0.004);
    EXPECT_LT(max_jump_int, 1e-3);
}

TEST(SweptLidarSharedCache, LowRemissionSurfaceAttenuatesBeyondLimitWithoutSeeThrough)
{
    CacheRig rig;
    // +X: dark rubber panel at x = 9.9 m in front of normal wall at x = 15.9 m.
    rig.addBoxModel("dark_rubber_panel", 10.0, 0.0, 0.2, 2.0, /*is_static=*/true, "rubber_col");
    rig.addBoxModel("back_white_wall", 16.0, 0.0, 0.2, 10.0, /*is_static=*/true, "wall_col");
    // +Y: close black mat at y = 4.9 m (within 8.0 m limit -> valid hit with reduced intensity).
    rig.addBoxModel("close_black_mat", 0.0, 5.0, 2.0, 0.2, /*is_static=*/false, "mat_col");
    // -Y: distant normal steel pillar at y = -11.9 m (outside 8.0 m -> full 25 m normal range).
    rig.addBoxModel("steel_pillar", 0.0, -12.0, 2.0, 0.2, /*is_static=*/true, "steel_col");
    rig.finishStep();

    SweptLidarPlugin lidar;
    const std::string xml =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
        "<topic>/test/remission/scan</topic><swept_topic>/test/remission/swept</swept_topic>"
        "<fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>"
        "<num_beams>360</num_beams><scan_rate_hz>10.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
        "<min_range_m>0.05</min_range_m><max_range_m>25.0</max_range_m>"
        "<low_remission_max_range_m>8.0</low_remission_max_range_m>"
        "<low_remission_pattern>dark|black|rubber|tire|mat</low_remission_pattern>"
        "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m></plugin>";
    lidar.Configure(rig.robot_ent, parsePluginElement(xml), rig.ecm, rig.event_mgr);

    lidar.PostUpdate(makeStep(10, 10), rig.ecm);
    lidar.PostUpdate(makeStep(110, 100), rig.ecm);
    ASSERT_EQ(lidar.publishedScanCount(), 1u);

    const auto &ranges = lidar.lastRangesM();
    const auto &intens = lidar.lastIntensities();
    ASSERT_EQ(ranges.size(), 360u);
    ASSERT_EQ(intens.size(), 360u);
    // Bearing = -180 + i deg: i=180 -> 0 deg (+X), i=270 -> +90 deg (+Y), i=90 -> -90 deg (-Y).
    EXPECT_FLOAT_EQ(ranges[180], 0.0f);     // 9.9 m dark panel absorbed (> 8 m), no see-through to 15.9 m wall.
    EXPECT_FLOAT_EQ(intens[180], 0.0f);
    EXPECT_NEAR(ranges[270], 4.9f, 0.02f);  // 4.9 m black mat detected within 8 m limit.
    EXPECT_FLOAT_EQ(intens[270], 40.0f);
    EXPECT_NEAR(ranges[90], 11.9f, 0.02f);  // 11.9 m normal steel pillar keeps full 25 m range.
    EXPECT_FLOAT_EQ(intens[90], 200.0f);
}

TEST(SweptLidarSharedCache, PocketSelfOcclusionBlocksInwardCornerAndPreservesClear270)
{
    CacheRig rig;
    rig.addBoxModel("north_wall", 0.0, 4.1, 10.0, 0.2, /*is_static=*/true);
    rig.addBoxModel("south_wall", 0.0, -4.1, 10.0, 0.2, /*is_static=*/true);
    rig.addBoxModel("east_wall", 4.1, 0.0, 0.2, 10.0, /*is_static=*/true);
    rig.addBoxModel("west_wall", -4.1, 0.0, 0.2, 10.0, /*is_static=*/true);

    // Mount lidar_0 at lifter_amr front-right corner with its internal pocket collider.
    rig.ecm.SetComponentData<gz::sim::components::Pose>(
        rig.lidar0_link, gz::math::Pose3d(0.580, -0.290, 0.120, 0.0, 0.0, -2.356194));
    rig.addSelfBox("lidar_0_pocket_back", 0.559200, -0.269200, 0.125, 0.040, 0.040, 0.028, 1.570797);
    rig.finishStep();

    SweptLidarPlugin tim_lidar;
    tim_lidar.Configure(
        rig.robot_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
            "<topic>/test/pocket/tim_scan</topic><swept_topic>/test/pocket/tim_swept</swept_topic>"
            "<fov_min_deg>-45.0</fov_min_deg><fov_max_deg>225.0</fov_max_deg>"
            "<num_beams>811</num_beams><scan_rate_hz>15.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
            "<min_range_m>0.05</min_range_m><max_range_m>25.0</max_range_m>"
            "<self_occlude_collision_pattern>lidar_0_pocket_</self_occlude_collision_pattern>"
            "<range_noise_std_m>0.0</range_noise_std_m></plugin>"),
        rig.ecm, rig.event_mgr);

    SweptLidarPlugin probe_360;
    probe_360.Configure(
        rig.robot_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<sensor_id>1</sensor_id><link_name>lidar_0_link</link_name>"
            "<topic>/test/pocket/p360_scan</topic><swept_topic>/test/pocket/p360_swept</swept_topic>"
            "<fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>"
            "<num_beams>720</num_beams><scan_rate_hz>10.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
            "<min_range_m>0.05</min_range_m><max_range_m>25.0</max_range_m>"
            "<self_occlude_collision_pattern>lidar_0_pocket_</self_occlude_collision_pattern>"
            "<range_noise_std_m>0.0</range_noise_std_m></plugin>"),
        rig.ecm, rig.event_mgr);

    tim_lidar.PostUpdate(makeStep(10, 10), rig.ecm);
    probe_360.PostUpdate(makeStep(10, 10), rig.ecm);
    tim_lidar.PostUpdate(makeStep(120, 110), rig.ecm);
    probe_360.PostUpdate(makeStep(120, 110), rig.ecm);
    ASSERT_EQ(tim_lidar.publishedScanCount(), 1u);
    ASSERT_EQ(probe_360.publishedScanCount(), 1u);

    // Every single beam in the clear 270-deg outward sector [-45, +225] must see the room walls (> 3 m).
    for (uint32_t i = 0; i < 811u; ++i)
    {
        EXPECT_GT(tim_lidar.lastRangesM()[i], 3.0f) << "clear beam blocked at i=" << i;
    }

    // Inward dead corner rays (-133 .. -47 deg in lidar frame) must drop out (< 0.05 m pocket hit -> 0.0).
    int dead_checked = 0;
    for (uint32_t i = 0; i < 720u; ++i)
    {
        const double deg = -180.0 + 0.5 * static_cast<double>(i);
        if (deg >= -133.0 && deg <= -47.0)
        {
            EXPECT_FLOAT_EQ(probe_360.lastRangesM()[i], 0.0f) << "inward ray leaked at deg=" << deg;
            ++dead_checked;
        }
    }
    EXPECT_GT(dead_checked, 160);
}

TEST(SweptLidarSharedCache, PausedStepObstacleRemovalEvictsOnResume)
{
    CacheRig rig;
    rig.addBoxModel("far_wall", 5.0, 0.0, 0.2, 8.0, /*is_static=*/true);
    const auto box = rig.addBoxModel("paused_box", 1.1, 0.0, 0.2, 1.0, /*is_static=*/true);
    rig.finishStep();

    SweptLidarPlugin lidar;
    lidar.Configure(
        rig.robot_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
            "<topic>/test/paused/scan</topic><swept_topic>/test/paused/swept</swept_topic>"
            "<scan_rate_hz>10.0</scan_rate_hz><num_beams>33</num_beams><slices_per_rev>1</slices_per_rev>"
            "<fov_min_deg>-90</fov_min_deg><fov_max_deg>90</fov_max_deg>"
            "<range_noise_std_m>0.0</range_noise_std_m><noise_seed>55</noise_seed></plugin>"),
        rig.ecm, rig.event_mgr);

    lidar.PostUpdate(makeStep(10), rig.ecm);
    rig.finishStep();
    lidar.PostUpdate(makeStep(110), rig.ecm);
    rig.finishStep();
    ASSERT_EQ(lidar.publishedScanCount(), 1u);
    ASSERT_NEAR(frontRange(lidar), 1.0f, 0.05f);

    // Queue removal while simulation is paused, then process removals while still paused.
    rig.ecm.RequestRemoveEntity(box);
    gz::sim::UpdateInfo paused_step = makeStep(110, 0);
    paused_step.paused              = true;
    lidar.PostUpdate(paused_step, rig.ecm);
    rig.finishStep();

    // Unpause on the next scan step: cache must evict the removed box cleanly.
    lidar.PostUpdate(makeStep(210), rig.ecm);
    rig.finishStep();
    ASSERT_EQ(lidar.publishedScanCount(), 2u);
    EXPECT_NEAR(frontRange(lidar), 4.9f, 0.05f);
}

TEST(SweptLidarSharedCache, ScheduledTwoSweepGhostEmitsAndWritesGroundTruthJsonl)
{
    const std::string log_path = "/tmp/test_swept_lidar_ghost_gt.jsonl";
    std::remove(log_path.c_str());

    CacheRig rig;
    rig.addBoxModel("far_wall", 6.0, 0.0, 0.2, 10.0, /*is_static=*/true);
    rig.finishStep();

    SweptLidarPlugin lidar;
    lidar.Configure(
        rig.robot_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
            "<topic>/test/ghost/scan</topic><swept_topic>/test/ghost/swept</swept_topic>"
            "<ghost_topic>/test/ghost/cmd</ghost_topic>"
            "<ghost_log_path>" + log_path + "</ghost_log_path>"
            "<scan_rate_hz>10.0</scan_rate_hz><num_beams>33</num_beams><slices_per_rev>1</slices_per_rev>"
            "<fov_min_deg>-90</fov_min_deg><fov_max_deg>90</fov_max_deg>"
            "<normal_intensity>10000</normal_intensity>"
            "<range_noise_std_m>0.0</range_noise_std_m><noise_seed>71</noise_seed></plugin>"),
        rig.ecm, rig.event_mgr);

    std::string err;
    ASSERT_TRUE(lidar.enqueueGhostCommand(
        "sensor_id=0 mode=beam range=0.40 bearing_deg=0.0 sweeps=2 intensity=46582 tag=gt_check", &err))
        << err;

    // Scan 1: ghost present on center beam (idx 16) with range 0.40 m and intensity 46582.
    lidar.PostUpdate(makeStep(10), rig.ecm);
    rig.finishStep();
    lidar.PostUpdate(makeStep(110), rig.ecm);
    rig.finishStep();
    ASSERT_EQ(lidar.publishedScanCount(), 1u);
    EXPECT_NEAR(lidar.lastRangesM()[16], 0.40f, 1e-3f);
    EXPECT_FLOAT_EQ(lidar.lastIntensities()[16], 46582.0f);
    EXPECT_FLOAT_EQ(lidar.lastIntensities()[15], 10000.0f);

    // Scan 2: ghost still present on sweep 2.
    lidar.PostUpdate(makeStep(210), rig.ecm);
    rig.finishStep();
    ASSERT_EQ(lidar.publishedScanCount(), 2u);
    EXPECT_NEAR(lidar.lastRangesM()[16], 0.40f, 1e-3f);

    // Scan 3: expired, back to real wall (~5.9 m) and normal wall intensity (10000).
    lidar.PostUpdate(makeStep(310), rig.ecm);
    rig.finishStep();
    ASSERT_EQ(lidar.publishedScanCount(), 3u);
    EXPECT_NEAR(lidar.lastRangesM()[16], 5.9f, 0.05f);
    EXPECT_FLOAT_EQ(lidar.lastIntensities()[16], 10000.0f);

    lidar.flushGhostLogForTest();
    std::ifstream ifs(log_path);
    ASSERT_TRUE(ifs.is_open());
    std::vector<std::string> lines;
    std::string              line;
    while (std::getline(ifs, line))
    {
        if (!line.empty()) lines.push_back(line);
    }
    ASSERT_EQ(lines.size(), 2u);
    EXPECT_NE(lines[0].find("\"tag\":\"gt_check\""), std::string::npos);
    EXPECT_NE(lines[0].find("\"sweep_k\":1"), std::string::npos);
    EXPECT_NE(lines[1].find("\"sweep_k\":2"), std::string::npos);
    std::remove(log_path.c_str());
}

TEST(SweptLidarSharedCache, UpsideDownLidarEmitsPhysicalBearingsInRosLaserScanAndUnchangedSwpt)
{
    CacheRig rig;
    // Place an asymmetric obstacle strictly on +Y (left side of +X, physical bearing +90 deg)
    // and open far walls everywhere else so mirroring +90 deg <-> -90 deg is immediately visible.
    rig.addBoxModel("left_pillar", 0.0, 1.15, 0.30, 0.30, /*is_static=*/true);  // near face y = +1.0 m
    rig.addBoxModel("far_n", 0.0, 6.1, 14.0, 0.2, /*is_static=*/true);
    rig.addBoxModel("far_s", 0.0, -6.1, 14.0, 0.2, /*is_static=*/true);
    rig.addBoxModel("far_e", 6.1, 0.0, 0.2, 14.0, /*is_static=*/true);
    rig.addBoxModel("far_w", -6.1, 0.0, 0.2, 14.0, /*is_static=*/true);
    rig.finishStep();

    gz::transport::Node sub_node;
    std::mutex          mtx;
    gz::msgs::LaserScan ccw_scan{};
    gz::msgs::LaserScan cw_scan{};
    bool                got_ccw = false;
    bool                got_cw  = false;
    std::string         ccw_swpt;
    std::function<void(const gz::msgs::LaserScan &)> on_ccw = [&](const gz::msgs::LaserScan &m) {
        std::lock_guard<std::mutex> lock(mtx);
        ccw_scan = m;
        got_ccw  = true;
    };
    std::function<void(const gz::msgs::LaserScan &)> on_cw = [&](const gz::msgs::LaserScan &m) {
        std::lock_guard<std::mutex> lock(mtx);
        cw_scan = m;
        got_cw  = true;
    };
    std::function<void(const gz::msgs::Bytes &)> on_swpt = [&](const gz::msgs::Bytes &m) {
        std::lock_guard<std::mutex> lock(mtx);
        ccw_swpt = m.data();
    };
    ASSERT_TRUE(sub_node.Subscribe("/test/ud_ccw/scan", on_ccw));
    ASSERT_TRUE(sub_node.Subscribe("/test/ud_cw/scan", on_cw));
    ASSERT_TRUE(sub_node.Subscribe("/test/ud_ccw/swept", on_swpt));

    // 1. arm_amr style: sweep_direction=+1, upside_down=true, fov=[-45, +225], 271 beams (1 deg step).
    //    Obstacle at physical +90 deg (NOT in [-225, +45]? Wait: physical +30 deg IS in [-225, +45]!).
    //    Put an obstacle at physical +30 deg (x = 1.732, y = 1.0, range = 2.0 m) as well.
    rig.addBoxModel("left_30_pillar", 1.732, 1.0, 0.24, 0.24, /*is_static=*/true);
    rig.finishStep();

    SweptLidarPlugin ccw_lidar;
    ccw_lidar.Configure(
        rig.robot_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
            "<topic>/test/ud_ccw/scan</topic><swept_topic>/test/ud_ccw/swept</swept_topic>"
            "<fov_min_deg>-45.0</fov_min_deg><fov_max_deg>225.0</fov_max_deg>"
            "<num_beams>271</num_beams><scan_rate_hz>10.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
            "<sweep_direction>1</sweep_direction><upside_down>true</upside_down>"
            "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m></plugin>"),
        rig.ecm, rig.event_mgr);

    // 2. trolley_cart style: sweep_direction=-1, upside_down=true, fov=[-180, +180], 360 beams (1 deg step).
    SweptLidarPlugin cw_lidar;
    cw_lidar.Configure(
        rig.robot_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<sensor_id>1</sensor_id><link_name>lidar_1_link</link_name>"
            "<topic>/test/ud_cw/scan</topic><swept_topic>/test/ud_cw/swept</swept_topic>"
            "<fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>"
            "<num_beams>360</num_beams><scan_rate_hz>10.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
            "<sweep_direction>-1</sweep_direction><upside_down>true</upside_down>"
            "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m></plugin>"),
        rig.ecm, rig.event_mgr);

    // Allow gz-transport subscription discovery so HasConnections() is true.
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    ccw_lidar.PostUpdate(makeStep(10), rig.ecm);
    cw_lidar.PostUpdate(makeStep(10), rig.ecm);
    ccw_lidar.PostUpdate(makeStep(110), rig.ecm);
    cw_lidar.PostUpdate(makeStep(110), rig.ecm);
    ASSERT_EQ(ccw_lidar.publishedScanCount(), 1u);
    ASSERT_EQ(cw_lidar.publishedScanCount(), 1u);

    for (int wait_i = 0; wait_i < 50; ++wait_i)
    {
        {
            std::lock_guard<std::mutex> lock(mtx);
            if (got_ccw && got_cw && !ccw_swpt.empty()) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    std::lock_guard<std::mutex> lock(mtx);
    ASSERT_TRUE(got_ccw);
    ASSERT_TRUE(got_cw);
    ASSERT_FALSE(ccw_swpt.empty());

    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    // CCW upside-down: ascending physical bearings [-225 deg, +45 deg], positive angle_step.
    EXPECT_NEAR(ccw_scan.angle_min(), -225.0 * kDeg, 1e-4);
    EXPECT_NEAR(ccw_scan.angle_max(), 45.0 * kDeg, 1e-4);
    EXPECT_GT(ccw_scan.angle_step(), 0.0);
    // Physical +30 deg is beam index 255 in [-225, +45] at 1 deg step; physical -30 deg is index 195 (open ~6.9 m).
    EXPECT_LT(ccw_scan.ranges(255), 2.1);
    EXPECT_GT(ccw_scan.ranges(195), 5.0);

    // CW upside-down: ascending physical bearings [-180 deg, +179 deg], positive angle_step.
    EXPECT_NEAR(cw_scan.angle_min(), -180.0 * kDeg, 1e-4);
    EXPECT_NEAR(cw_scan.angle_max(), 179.0 * kDeg, 1e-4);
    EXPECT_GT(cw_scan.angle_step(), 0.0);
    // Physical +90 deg is beam index 270 (hits left_pillar at ~1.0 m); physical -90 deg is index 90 (hits far_s ~6.0 m).
    EXPECT_NEAR(cw_scan.ranges(270), 1.0, 0.05);
    EXPECT_NEAR(cw_scan.ranges(90), 6.0, 0.1);

    // SWPT wire packet MUST keep raw device angle_min (-45 deg) and sweep_direction (+1) unchanged.
    float   swpt_angle_min = 0.0f;
    int32_t swpt_sweep_dir = 0;
    std::memcpy(&swpt_angle_min, &ccw_swpt[24], sizeof(swpt_angle_min));
    std::memcpy(&swpt_sweep_dir, &ccw_swpt[40], sizeof(swpt_sweep_dir));
    EXPECT_NEAR(swpt_angle_min, static_cast<float>(-45.0 * kDeg), 1e-4f);
    EXPECT_EQ(swpt_sweep_dir, 1);
}

TEST(SweptLidarSharedCache, FramePrefixAndMarkerNsPrefixScopeLaserScanFrameIdOnly)
{
    CacheRig rig;
    rig.addBoxModel("far_wall", 5.0, 0.0, 0.2, 8.0, /*is_static=*/true);
    rig.finishStep();

    gz::transport::Node sub_node;
    std::mutex          mtx;
    std::string         f_single, f_marker, f_explicit;
    std::function<void(const gz::msgs::LaserScan &)> on_s = [&](const gz::msgs::LaserScan &m) {
        std::lock_guard<std::mutex> lock(mtx);
        f_single = m.frame();
    };
    std::function<void(const gz::msgs::LaserScan &)> on_m = [&](const gz::msgs::LaserScan &m) {
        std::lock_guard<std::mutex> lock(mtx);
        f_marker = m.frame();
    };
    std::function<void(const gz::msgs::LaserScan &)> on_e = [&](const gz::msgs::LaserScan &m) {
        std::lock_guard<std::mutex> lock(mtx);
        f_explicit = m.frame();
    };
    ASSERT_TRUE(sub_node.Subscribe("/test/fp_single/scan", on_s));
    ASSERT_TRUE(sub_node.Subscribe("/test/fp_marker/scan", on_m));
    ASSERT_TRUE(sub_node.Subscribe("/test/fp_explicit/scan", on_e));

    const std::string common =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
        "<scan_rate_hz>10.0</scan_rate_hz><num_beams>33</num_beams><slices_per_rev>1</slices_per_rev>"
        "<fov_min_deg>-90</fov_min_deg><fov_max_deg>90</fov_max_deg><range_noise_std_m>0.0</range_noise_std_m>";

    SweptLidarPlugin l_single, l_marker, l_explicit;
    l_single.Configure(
        rig.robot_ent,
        parsePluginElement(common + "<topic>/test/fp_single/scan</topic><swept_topic>/test/fp_single/sw</swept_topic></plugin>"),
        rig.ecm, rig.event_mgr);
    l_marker.Configure(
        rig.robot_ent,
        parsePluginElement(common + "<topic>/test/fp_marker/scan</topic><swept_topic>/test/fp_marker/sw</swept_topic>"
                                    "<marker_ns_prefix>cart_0</marker_ns_prefix></plugin>"),
        rig.ecm, rig.event_mgr);
    l_explicit.Configure(
        rig.robot_ent,
        parsePluginElement(common + "<topic>/test/fp_explicit/scan</topic><swept_topic>/test/fp_explicit/sw</swept_topic>"
                                    "<frame_prefix>bot_1/</frame_prefix></plugin>"),
        rig.ecm, rig.event_mgr);

    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    for (int t : {10, 110})
    {
        l_single.PostUpdate(makeStep(t), rig.ecm);
        l_marker.PostUpdate(makeStep(t), rig.ecm);
        l_explicit.PostUpdate(makeStep(t), rig.ecm);
    }
    for (int wait_i = 0; wait_i < 50; ++wait_i)
    {
        {
            std::lock_guard<std::mutex> lock(mtx);
            if (!f_single.empty() && !f_marker.empty() && !f_explicit.empty()) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_EQ(f_single, "lidar_0_link");
    EXPECT_EQ(f_marker, "cart_0/lidar_0_link");
    EXPECT_EQ(f_explicit, "bot_1/lidar_0_link");
}

TEST(SweptLidarSharedCache, DynamicRefreshReusesBufferInPlaceAndPreservesHeldSnapshotsCow)
{
    CacheRig rig;
    const auto dyn_a = rig.addBoxModel("dyn_a", 2.0, 0.0, 0.4, 0.4, /*is_static=*/false);
    const auto dyn_b = rig.addBoxModel("dyn_b", 4.0, 1.0, 0.4, 0.4, /*is_static=*/false);
    (void)dyn_b;
    rig.finishStep();

    gazebo_sim::invalidateSweptWorldCache();
    int caller_a = 0;

    // Step 1: initial build; drop snapshot before next step so use_count() == 1.
    const std::vector<gazebo_sim::RayCollider> *initial_ptr = nullptr;
    {
        auto snap1 = gazebo_sim::acquireSweptWorldSnapshot(rig.ecm, 10'000'000LL, &caller_a);
        ASSERT_TRUE(snap1.dynamic_colliders);
        ASSERT_EQ(snap1.dynamic_colliders->size(), 2u);
        initial_ptr = snap1.dynamic_colliders.get();
    }

    // Step 2: move dyn_a while no external snapshot is held -> in-place update, same allocation.
    rig.ecm.SetComponentData<gz::sim::components::Pose>(dyn_a, gz::math::Pose3d(2.75, 0.0, 0.5, 0.0, 0.0, 0.0));
    auto snap2 = gazebo_sim::acquireSweptWorldSnapshot(rig.ecm, 20'000'000LL, &caller_a);
    ASSERT_TRUE(snap2.dynamic_colliders);
    EXPECT_EQ(snap2.dynamic_colliders.get(), initial_ptr);
    double dyn_a_x_after_step2 = 0.0;
    for (const auto &c : *snap2.dynamic_colliders)
    {
        if (c.owner_id == static_cast<uint64_t>(dyn_a)) dyn_a_x_after_step2 = 0.5 * (c.min_x + c.max_x);
    }
    EXPECT_NEAR(dyn_a_x_after_step2, 2.75, 1e-6);

    // Step 3: hold snap2 (use_count() == 2) and move dyn_a again -> COW allocates new vector; snap2 unchanged!
    rig.ecm.SetComponentData<gz::sim::components::Pose>(dyn_a, gz::math::Pose3d(3.50, 0.0, 0.5, 0.0, 0.0, 0.0));
    auto snap3 = gazebo_sim::acquireSweptWorldSnapshot(rig.ecm, 30'000'000LL, &caller_a);
    ASSERT_TRUE(snap3.dynamic_colliders);
    EXPECT_NE(snap3.dynamic_colliders.get(), snap2.dynamic_colliders.get());

    double snap2_x = 0.0;
    double snap3_x = 0.0;
    for (const auto &c : *snap2.dynamic_colliders)
    {
        if (c.owner_id == static_cast<uint64_t>(dyn_a)) snap2_x = 0.5 * (c.min_x + c.max_x);
    }
    for (const auto &c : *snap3.dynamic_colliders)
    {
        if (c.owner_id == static_cast<uint64_t>(dyn_a)) snap3_x = 0.5 * (c.min_x + c.max_x);
    }
    EXPECT_NEAR(snap2_x, 2.75, 1e-6);
    EXPECT_NEAR(snap3_x, 3.50, 1e-6);
}

TEST(SweptLidarSharedCache, ScanStartDeviceDegShiftsTurnSeamAndBeamAges)
{
    CacheRig rig;
    // Place one distinct box along physical +90 deg (+Y at y=1.5 m) so we verify the physical hit
    // lands on the exact expected beam index and timestamp offset under every seam!
    rig.addBoxModel("north_box", 0.0, 1.5, 0.3, 0.2, /*is_static=*/true);
    rig.addBoxModel("outer_n", 0.0, 6.0, 14.0, 0.2, /*is_static=*/true);
    rig.addBoxModel("outer_s", 0.0, -6.0, 14.0, 0.2, /*is_static=*/true);
    rig.addBoxModel("outer_e", 6.0, 0.0, 0.2, 14.0, /*is_static=*/true);
    rig.addBoxModel("outer_w", -6.0, 0.0, 0.2, 14.0, /*is_static=*/true);
    rig.finishStep();

    auto run_seam = [&](const std::string &seam_tag, const std::string &topic_suffix,
                        float &out_angle_min, std::vector<float> &out_ranges, std::vector<int32_t> &out_offsets_us) {
        gz::transport::Node sub_node;
        std::mutex          mtx;
        std::string         swpt_bytes;
        std::function<void(const gz::msgs::Bytes &)> on_swpt = [&](const gz::msgs::Bytes &m) {
            std::lock_guard<std::mutex> lock(mtx);
            swpt_bytes = m.data();
        };
        const std::string swpt_topic = "/test/seam_" + topic_suffix + "/swept";
        ASSERT_TRUE(sub_node.Subscribe(swpt_topic, on_swpt));

        gazebo_sim::SweptLidarPlugin lidar;
        lidar.Configure(
            rig.robot_ent,
            parsePluginElement(
                "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
                "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
                "<topic>/test/seam_" + topic_suffix + "/scan</topic><swept_topic>" + swpt_topic + "</swept_topic>"
                "<fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>" + seam_tag +
                "<num_beams>2160</num_beams><scan_rate_hz>10.0</scan_rate_hz><slices_per_rev>20</slices_per_rev>"
                "<sweep_direction>-1</sweep_direction><upside_down>true</upside_down>"
                "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m></plugin>"),
            rig.ecm, rig.event_mgr);

        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        for (int ms = 1; ms <= 105; ++ms)
        {
            lidar.PostUpdate(makeStep(ms), rig.ecm);
            if (lidar.publishedScanCount() >= 1u) break;
        }
        ASSERT_GE(lidar.publishedScanCount(), 1u);
        for (int wait_i = 0; wait_i < 50; ++wait_i)
        {
            {
                std::lock_guard<std::mutex> lock(mtx);
                if (!swpt_bytes.empty()) break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::lock_guard<std::mutex> lock(mtx);
        ASSERT_GE(swpt_bytes.size(), 48u);
        std::memcpy(&out_angle_min, &swpt_bytes[24], sizeof(out_angle_min));
        out_ranges     = lidar.lastRangesM();
        out_offsets_us = lidar.lastOffsetsUs();
    };

    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    float            amin_def = 0.0f, amin_zero = 0.0f, amin_view = 0.0f;
    std::vector<float>   r_def, r_zero, r_view;
    std::vector<int32_t> o_def, o_zero, o_view;

    run_seam("", "def", amin_def, r_def, o_def);
    run_seam("<scan_start_device_deg>0.0</scan_start_device_deg>", "zero", amin_zero, r_zero, o_zero);
    run_seam("<scan_start_device_deg>159.35</scan_start_device_deg>", "view", amin_view, r_view, o_view);
    ASSERT_EQ(r_def.size(), 2160u);
    ASSERT_EQ(r_zero.size(), 2160u);
    ASSERT_EQ(r_view.size(), 2160u);
    ASSERT_EQ(o_zero.size(), 2160u);
    ASSERT_EQ(o_view.size(), 2160u);

    EXPECT_NEAR(amin_def, static_cast<float>(180.0 * kDeg), 1e-4f);
    EXPECT_NEAR(amin_zero, 0.0f, 1e-5f);
    EXPECT_NEAR(amin_view, static_cast<float>(-159.35 * kDeg), 1e-4f);

    // Physical +90 deg (north_box at y=1.5 m -> range ~1.40 m) must appear at:
    // - default (180 -> 0 -> -180): beam 1620 (75% of turn -> age ~25 ms)
    // - device_zero (0 -> -360):    beam 540  (25% of turn -> age ~75 ms)
    // - view_end (159.35 -> ...):   beam 1744 (~80.7% of turn -> age ~19.3 ms)
    EXPECT_NEAR(r_def[1620], 1.40f, 0.05f);
    EXPECT_NEAR(r_zero[540], 1.40f, 0.05f);
    EXPECT_NEAR(r_view[1744], 1.40f, 0.05f);

    // Check age of +156 deg (end of cut_left=24 view) before scan end (100 ms):
    // - device_zero: beam 936 -> offset ~43.3 ms -> age before 100 ms end ~56.7 ms
    // - view_end:    beam 2140 -> offset ~99.1 ms -> age before 100 ms end ~0.9 ms
    const double age_156_zero_ms = static_cast<double>(o_zero.back() - o_zero[936]) * 1e-3;
    const double age_156_view_ms = static_cast<double>(o_view.back() - o_view[2140]) * 1e-3;
    EXPECT_NEAR(age_156_zero_ms, 56.7, 3.0);
    EXPECT_LT(age_156_view_ms, 5.0);

    // Check evaluateBeamBearingBiasRad wraps bearings below -180 deg identically to (-180, +180].
    gazebo_sim::SweptLidarNoiseConfig ncfg{};
    ncfg.beam_bearing_bias_knots = {{-180.0, 0.1}, {0.0, 0.5}, {180.0, 0.1}};
    const double b1 = gazebo_sim::evaluateBeamBearingBiasRad(ncfg, -90.0 * kDeg, 0.0);
    const double b2 = gazebo_sim::evaluateBeamBearingBiasRad(ncfg, -450.0 * kDeg, 0.0);
    EXPECT_NEAR(b1, b2, 1e-12);
}

TEST(SweptLidarSharedCache, Lds01ClockwiseStart1DegEndsAtForwardZero)
{
    CacheRig rig;
    // Distinct front (+X at 1.2 m), right (-Y at 1.8 m), and left (+Y at 2.4 m) boxes inside outer walls.
    rig.addBoxModel("front_box", 1.2, 0.0, 0.2, 0.3, /*is_static=*/true);
    rig.addBoxModel("right_box", 0.0, -1.8, 0.3, 0.2, /*is_static=*/true);
    rig.addBoxModel("left_box", 0.0, 2.4, 0.3, 0.2, /*is_static=*/true);
    rig.addBoxModel("outer_n", 0.0, 3.2, 8.0, 0.2, /*is_static=*/true);
    rig.addBoxModel("outer_s", 0.0, -3.2, 8.0, 0.2, /*is_static=*/true);
    rig.addBoxModel("outer_e", 3.2, 0.0, 0.2, 8.0, /*is_static=*/true);
    rig.addBoxModel("outer_w", -3.2, 0.0, 0.2, 8.0, /*is_static=*/true);
    rig.finishStep();

    gz::transport::Node sub_node;
    std::mutex          mtx;
    std::string         swpt_bytes;
    std::function<void(const gz::msgs::Bytes &)> on_swpt = [&](const gz::msgs::Bytes &m) {
        std::lock_guard<std::mutex> lock(mtx);
        swpt_bytes = m.data();
    };
    const std::string swpt_topic = "/test/lds01_cw/swept";
    ASSERT_TRUE(sub_node.Subscribe(swpt_topic, on_swpt));

    gazebo_sim::SweptLidarPlugin lidar;
    lidar.Configure(
        rig.robot_ent,
        parsePluginElement(
            "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
            "<sensor_id>0</sensor_id><link_name>lidar_0_link</link_name>"
            "<topic>/test/lds01_cw/scan</topic><swept_topic>" + swpt_topic + "</swept_topic>"
            "<fov_min_deg>-180.0</fov_min_deg><fov_max_deg>180.0</fov_max_deg>"
            "<scan_start_device_deg>1.0</scan_start_device_deg>"
            "<num_beams>360</num_beams><scan_rate_hz>5.0</scan_rate_hz><slices_per_rev>20</slices_per_rev>"
            "<sweep_direction>-1</sweep_direction><upside_down>false</upside_down>"
            "<min_range_m>0.12</min_range_m><max_range_m>3.5</max_range_m>"
            "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m></plugin>"),
        rig.ecm, rig.event_mgr);

    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    for (int ms = 1; ms <= 210; ++ms)
    {
        lidar.PostUpdate(makeStep(ms), rig.ecm);
        if (lidar.publishedScanCount() >= 1u) break;
    }
    ASSERT_GE(lidar.publishedScanCount(), 1u);
    for (int wait_i = 0; wait_i < 50; ++wait_i)
    {
        {
            std::lock_guard<std::mutex> lock(mtx);
            if (!swpt_bytes.empty()) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::lock_guard<std::mutex> lock(mtx);
    ASSERT_GE(swpt_bytes.size(), 48u);

    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    float            angle_min = 0.0f;
    int32_t          sweep_dir = 0;
    std::memcpy(&angle_min, &swpt_bytes[24], sizeof(angle_min));
    std::memcpy(&sweep_dir, &swpt_bytes[40], sizeof(sweep_dir));
    EXPECT_NEAR(angle_min, static_cast<float>(-1.0 * kDeg), 1e-5f);
    EXPECT_EQ(sweep_dir, -1);

    const auto &r = lidar.lastRangesM();
    const auto &o = lidar.lastOffsetsUs();
    ASSERT_EQ(r.size(), 360u);
    ASSERT_EQ(o.size(), 360u);
    // Physical bearing(i) = -1 - i deg (CW):
    // i=0 -> -1 deg (front_box face 1.10 m, age 199.44 ms),
    // i=89 -> -90 deg (right_box face 1.70 m),
    // i=269 -> -270 == +90 deg (left_box face 2.30 m),
    // i=359 -> -360 == 0 deg forward (front_box face 1.10 m, age 0.0 ms).
    EXPECT_NEAR(r[0], 1.10f, 0.05f);
    EXPECT_NEAR(r[89], 1.70f, 0.05f);
    EXPECT_NEAR(r[269], 2.30f, 0.05f);
    EXPECT_NEAR(r[359], 1.10f, 0.05f);
    EXPECT_EQ(o[0], 0);
    EXPECT_NEAR(static_cast<double>(o[359]) * 1e-3, 199.444, 0.2);
}

}  // namespace
