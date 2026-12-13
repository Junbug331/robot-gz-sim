// Regression tests for SweptLidarPlugin SharedWorldCache entity removal eviction.
// Verifies that removing a static or dynamic obstacle on the exact physics step a LiDAR slice
// fires never freezes the deleted obstacle as a permanent ghost in the shared RayGrid2D cache.
#include "SweptLidarPlugin.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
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
    }

    gz::sim::Entity addBoxModel(const std::string &name, double cx, double cy, double sx, double sy,
                                bool is_static)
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

}  // namespace
