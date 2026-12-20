// Regression tests for DepthCameraPlugin SharedDepthWorldCache lifecycle and bit-identity:
// - static/dynamic primitive caching vs direct uncached ecm.Each() reference
// - dynamic spawn/move on non-camera intermediate ticks
// - exact-same-tick entity removal eviction (zero removal-tick ghost and zero persistent ghost)
// - removal/spawn while paused followed by resume
// - Reset() invalidation and multi-robot self-model exclusion
#include "DepthCameraPlugin.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/image.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>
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
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Plane.hh>
#include <sdf/Root.hh>
#include <sdf/Sphere.hh>

namespace
{

using gazebo_sim::DepthCameraConfig;
using gazebo_sim::DepthCameraPlugin;
using gazebo_sim::DepthCameraRaycaster;
using gazebo_sim::DepthPose3;
using gazebo_sim::DepthPrimitive;
using gazebo_sim::DepthPrimitiveKind;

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

gz::sim::UpdateInfo makeStep(int64_t sim_ms, int64_t dt_ms = 1, bool paused = false)
{
    gz::sim::UpdateInfo info;
    info.simTime = std::chrono::milliseconds(sim_ms);
    info.dt      = std::chrono::milliseconds(dt_ms);
    info.paused  = paused;
    return info;
}

DepthPose3 toDepthPose3Ref(const gz::math::Pose3d &p)
{
    DepthPose3 out{};
    out.pos = {p.Pos().X(), p.Pos().Y(), p.Pos().Z()};
    const auto &q = p.Rot();
    const double xx = q.X() * q.X(), yy = q.Y() * q.Y(), zz = q.Z() * q.Z();
    const double xy = q.X() * q.Y(), xz = q.X() * q.Z(), yz = q.Y() * q.Z();
    const double wx = q.W() * q.X(), wy = q.W() * q.Y(), wz = q.W() * q.Z();
    out.rot.m[0][0] = 1.0 - 2.0 * (yy + zz);
    out.rot.m[0][1] = 2.0 * (xy - wz);
    out.rot.m[0][2] = 2.0 * (xz + wy);
    out.rot.m[1][0] = 2.0 * (xy + wz);
    out.rot.m[1][1] = 1.0 - 2.0 * (xx + zz);
    out.rot.m[1][2] = 2.0 * (yz - wx);
    out.rot.m[2][0] = 2.0 * (xz - wy);
    out.rot.m[2][1] = 2.0 * (yz + wx);
    out.rot.m[2][2] = 1.0 - 2.0 * (xx + yy);
    return out;
}

gz::sim::Entity owningModelOfRef(gz::sim::Entity entity, const gz::sim::EntityComponentManager &ecm)
{
    gz::sim::Entity cur = entity;
    while (cur != gz::sim::kNullEntity)
    {
        if (ecm.EntityHasComponentType(cur, gz::sim::components::Model::typeId)) return cur;
        const auto *parent = ecm.Component<gz::sim::components::ParentEntity>(cur);
        if (!parent) return gz::sim::kNullEntity;
        cur = parent->Data();
    }
    return gz::sim::kNullEntity;
}

std::vector<uint16_t> renderUncachedReference(const gz::sim::EntityComponentManager &ecm,
                                              gz::sim::Entity self_model,
                                              gz::sim::Entity link_entity)
{
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    DepthCameraConfig cfg{};
    cfg.cols        = 64u;
    cfg.rows        = 48u;
    cfg.fov_h_rad   = 75.0 * kDegToRad;
    cfg.fov_v_rad   = 62.0 * kDegToRad;
    cfg.min_depth_m = 0.32;
    cfg.max_depth_m = 6.0;
    cfg.noise_std_m = 0.0;
    DepthCameraRaycaster rc;
    std::string err;
    EXPECT_TRUE(rc.configure(cfg, err)) << err;

    std::vector<DepthPrimitive> prims;
    ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
        [&](const gz::sim::Entity &col_ent,
            const gz::sim::components::Collision *,
            const gz::sim::components::Geometry *geom_comp) -> bool {
            if (owningModelOfRef(col_ent, ecm) == self_model) return true;
            const sdf::Geometry &g = geom_comp->Data();
            DepthPrimitive prim{};
            if (g.Type() == sdf::GeometryType::BOX && g.BoxShape())
            {
                prim.kind = DepthPrimitiveKind::Box;
                const auto s = g.BoxShape()->Size();
                prim.dims = {0.5 * s.X(), 0.5 * s.Y(), 0.5 * s.Z()};
            }
            else if (g.Type() == sdf::GeometryType::CYLINDER && g.CylinderShape())
            {
                prim.kind = DepthPrimitiveKind::Cylinder;
                prim.dims = {g.CylinderShape()->Radius(), 0.5 * g.CylinderShape()->Length(), 0.0};
            }
            else if (g.Type() == sdf::GeometryType::SPHERE && g.SphereShape())
            {
                prim.kind = DepthPrimitiveKind::Sphere;
                prim.dims = {g.SphereShape()->Radius(), 0.0, 0.0};
            }
            else if (g.Type() == sdf::GeometryType::PLANE && g.PlaneShape())
            {
                prim.kind = DepthPrimitiveKind::Plane;
                const auto s = g.PlaneShape()->Size();
                prim.dims = {0.5 * s.X(), 0.5 * s.Y(), 0.0};
            }
            else
            {
                return true;
            }
            prim.pose = toDepthPose3Ref(gz::sim::worldPose(col_ent, ecm));
            prims.push_back(prim);
            return true;
        });

    std::vector<uint16_t> out;
    rc.renderDepthMm(toDepthPose3Ref(gz::sim::worldPose(link_entity, ecm)), prims, out);
    return out;
}

uint16_t centerDepthMm(const DepthCameraPlugin &cam)
{
    const auto &img = cam.lastDepthMm();
    EXPECT_EQ(img.size(), 64u * 48u);
    return img[24u * 64u + 32u];
}

struct DepthCacheRig
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;
    gz::sim::Entity                 world_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 robot0_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 front_link{gz::sim::kNullEntity};
    gz::sim::Entity                 back_link{gz::sim::kNullEntity};
    gz::sim::Entity                 robot1_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 robot1_front_link{gz::sim::kNullEntity};

    DepthCacheRig()
    {
        world_ent = ecm.CreateEntity();
        ecm.CreateComponent(world_ent, gz::sim::components::World());

        robot0_ent = createRobot("robot0", gz::math::Pose3d(0.0, 0.0, 0.5, 0.0, 0.0, 0.0), front_link, back_link);
        gz::sim::Entity unused_back{gz::sim::kNullEntity};
        robot1_ent = createRobot("robot1", gz::math::Pose3d(2.5, 0.0, 0.5, 0.0, 0.0, 3.14159265358979323846),
                                 robot1_front_link, unused_back);
    }

    gz::sim::Entity createRobot(const std::string &name, const gz::math::Pose3d &pose,
                                gz::sim::Entity &out_front, gz::sim::Entity &out_back)
    {
        const auto m = ecm.CreateEntity();
        ecm.CreateComponent(m, gz::sim::components::Model());
        ecm.CreateComponent(m, gz::sim::components::Name(name));
        ecm.CreateComponent(m, gz::sim::components::ParentEntity(world_ent));
        ecm.CreateComponent(m, gz::sim::components::Pose(pose));

        const auto base = ecm.CreateEntity();
        ecm.CreateComponent(base, gz::sim::components::Link());
        ecm.CreateComponent(base, gz::sim::components::Name("base_link"));
        ecm.CreateComponent(base, gz::sim::components::ParentEntity(m));
        ecm.CreateComponent(base, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        // Self-model hull collider right in front of the camera mount (must be excluded by own cameras,
        // but visible to other robots!).
        const auto hull = ecm.CreateEntity();
        ecm.CreateComponent(hull, gz::sim::components::Collision());
        ecm.CreateComponent(hull, gz::sim::components::Name("hull_col"));
        ecm.CreateComponent(hull, gz::sim::components::ParentEntity(base));
        ecm.CreateComponent(hull, gz::sim::components::Pose(gz::math::Pose3d::Zero));
        sdf::Geometry geom;
        geom.SetType(sdf::GeometryType::BOX);
        sdf::Box box;
        box.SetSize(gz::math::Vector3d(0.8, 0.6, 0.4));
        geom.SetBoxShape(box);
        ecm.CreateComponent(hull, gz::sim::components::Geometry(geom));

        out_front = ecm.CreateEntity();
        ecm.CreateComponent(out_front, gz::sim::components::Link());
        ecm.CreateComponent(out_front, gz::sim::components::Name("front_depth_link"));
        ecm.CreateComponent(out_front, gz::sim::components::ParentEntity(m));
        ecm.CreateComponent(out_front, gz::sim::components::Pose(gz::math::Pose3d(0.4, 0.0, 0.0, 0.0, 0.0, 0.0)));

        out_back = ecm.CreateEntity();
        ecm.CreateComponent(out_back, gz::sim::components::Link());
        ecm.CreateComponent(out_back, gz::sim::components::Name("back_depth_link"));
        ecm.CreateComponent(out_back, gz::sim::components::ParentEntity(m));
        ecm.CreateComponent(out_back, gz::sim::components::Pose(
            gz::math::Pose3d(-0.4, 0.0, 0.0, 0.0, 0.0, 3.14159265358979323846)));
        return m;
    }

    gz::sim::Entity addBoxModel(const std::string &name, double cx, double cy, double cz,
                                double sx, double sy, double sz, bool is_static)
    {
        const auto m = ecm.CreateEntity();
        ecm.CreateComponent(m, gz::sim::components::Model());
        ecm.CreateComponent(m, gz::sim::components::Name(name));
        ecm.CreateComponent(m, gz::sim::components::ParentEntity(world_ent));
        ecm.CreateComponent(m, gz::sim::components::Static(is_static));
        ecm.CreateComponent(m, gz::sim::components::Pose(gz::math::Pose3d(cx, cy, cz, 0.0, 0.0, 0.0)));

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
        box.SetSize(gz::math::Vector3d(sx, sy, sz));
        geom.SetBoxShape(box);
        ecm.CreateComponent(c, gz::sim::components::Geometry(geom));
        return m;
    }

    gz::sim::Entity addFloorPlane()
    {
        const auto m = ecm.CreateEntity();
        ecm.CreateComponent(m, gz::sim::components::Model());
        ecm.CreateComponent(m, gz::sim::components::Name("floor"));
        ecm.CreateComponent(m, gz::sim::components::ParentEntity(world_ent));
        ecm.CreateComponent(m, gz::sim::components::Static(true));
        ecm.CreateComponent(m, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        const auto l = ecm.CreateEntity();
        ecm.CreateComponent(l, gz::sim::components::Link());
        ecm.CreateComponent(l, gz::sim::components::ParentEntity(m));
        ecm.CreateComponent(l, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        const auto c = ecm.CreateEntity();
        ecm.CreateComponent(c, gz::sim::components::Collision());
        ecm.CreateComponent(c, gz::sim::components::ParentEntity(l));
        ecm.CreateComponent(c, gz::sim::components::Pose(gz::math::Pose3d::Zero));
        sdf::Geometry geom;
        geom.SetType(sdf::GeometryType::PLANE);
        sdf::Plane plane;
        plane.SetSize(gz::math::Vector2d(40.0, 40.0));
        geom.SetPlaneShape(plane);
        ecm.CreateComponent(c, gz::sim::components::Geometry(geom));
        return m;
    }

    void finishStep()
    {
        ecm.ProcessRemoveEntityRequests();
        ecm.ClearNewlyCreatedEntities();
    }
};

std::string makeCamXml(const std::string &link_name, const std::string &topic, uint32_t seed)
{
    return "<plugin filename='libDepthCameraPlugin.so' name='gazebo_sim::DepthCameraPlugin'>"
           "<link_name>" + link_name + "</link_name>"
           "<topic>" + topic + "</topic>"
           "<cols>64</cols><rows>48</rows>"
           "<fov_h_deg>75.0</fov_h_deg><fov_v_deg>62.0</fov_v_deg>"
           "<min_depth_m>0.32</min_depth_m><max_depth_m>6.0</max_depth_m>"
           "<rate_hz>10.0</rate_hz><noise_std_m>0.0</noise_std_m>"
           "<rng_seed>" + std::to_string(seed) + "</rng_seed></plugin>";
}

bool waitForConnectionState(const DepthCameraPlugin &cam, bool expected, int timeout_ms = 2000)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (cam.hasConnections() == expected) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return cam.hasConnections() == expected;
}

TEST(DepthCameraSharedCache, SpawnMoveSameTickRemovalAndPauseHaveZeroGhost)
{
    DepthCacheRig rig;
    rig.addFloorPlane();
    // Remove robot1 so front view looks straight to far wall at x=4.5 m (front face x=4.4 m, lens at x=0.4 -> 4000 mm).
    rig.ecm.RequestRemoveEntity(rig.robot1_ent);
    rig.finishStep();
    rig.addBoxModel("far_front_wall", 4.5, 0.0, 0.5, 0.2, 6.0, 3.0, /*is_static=*/true);
    rig.addBoxModel("far_back_wall", -4.5, 0.0, 0.5, 0.2, 6.0, 3.0, /*is_static=*/true);
    rig.finishStep();

    DepthCameraPlugin front_cam;
    DepthCameraPlugin back_cam;
    front_cam.Configure(rig.robot0_ent, parsePluginElement(makeCamXml("front_depth_link", "/test/d0", 11u)),
                        rig.ecm, rig.event_mgr);
    back_cam.Configure(rig.robot0_ent, parsePluginElement(makeCamXml("back_depth_link", "/test/d1", 12u)),
                       rig.ecm, rig.event_mgr);

    gz::transport::Node sub_node;
    std::function<void(const gz::msgs::Image &)> noop_cb = [](const gz::msgs::Image &) {};
    ASSERT_TRUE(sub_node.Subscribe("/test/d0", noop_cb));
    ASSERT_TRUE(sub_node.Subscribe("/test/d1", noop_cb));
    ASSERT_TRUE(waitForConnectionState(front_cam, true));
    ASSERT_TRUE(waitForConnectionState(back_cam, true));

    int64_t t_ms = 10;
    auto stepTick = [&](int64_t dt_ms = 1, bool paused = false) {
        front_cam.PostUpdate(makeStep(t_ms, dt_ms, paused), rig.ecm);
        back_cam.PostUpdate(makeStep(t_ms, dt_ms, paused), rig.ecm);
        rig.finishStep();
        if (!paused) t_ms += dt_ms;
    };
    auto stepUntilNextFrame = [&]() {
        const uint64_t start = front_cam.publishedFrameCount();
        for (int i = 0; i < 200 && front_cam.publishedFrameCount() == start; ++i) stepTick(1, false);
        ASSERT_EQ(front_cam.publishedFrameCount(), start + 1u);
    };

    // First tick fires immediately because accum_s_ starts at period_s_ (100 ms).
    stepTick(1);
    ASSERT_EQ(front_cam.publishedFrameCount(), 1u);
    ASSERT_EQ(back_cam.publishedFrameCount(), 1u);
    EXPECT_EQ(front_cam.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot0_ent, rig.front_link));
    EXPECT_EQ(back_cam.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot0_ent, rig.back_link));
    EXPECT_NEAR(centerDepthMm(front_cam), 4000.0, 20.0);
    EXPECT_NEAR(centerDepthMm(back_cam), 4000.0, 20.0);

    // 5 cycles alternating static & dynamic obstacles spawned on an INTERMEDIATE non-camera tick,
    // moved (if dynamic), and removed on the EXACT camera tick.
    for (int cycle = 0; cycle < 5; ++cycle)
    {
        const bool is_static = (cycle % 2 == 0);
        // Spawn on an intermediate non-camera tick (ClearNewlyCreatedEntities() runs before next camera frame!).
        const auto box = rig.addBoxModel("obs_" + std::to_string(cycle), 2.0, 0.0, 0.5, 0.4, 1.2, 1.5, is_static);
        const uint64_t prev_frames = front_cam.publishedFrameCount();
        stepTick(1);
        ASSERT_EQ(front_cam.publishedFrameCount(), prev_frames);

        // Step until the next camera frame fires.
        stepUntilNextFrame();
        EXPECT_EQ(front_cam.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot0_ent, rig.front_link))
            << "spawn mismatch cycle=" << cycle << " static=" << is_static;
        // Front face at x = 1.8 m, lens at x = 0.4 m -> 1400 mm.
        EXPECT_NEAR(centerDepthMm(front_cam), 1400.0, 20.0);

        if (!is_static)
        {
            // Move dynamic box to x = 3.0 m (front face x = 2.8 m -> 2400 mm) and step to next frame.
            rig.ecm.SetComponentData<gz::sim::components::Pose>(box, gz::math::Pose3d(3.0, 0.0, 0.5, 0.0, 0.0, 0.0));
            stepUntilNextFrame();
            EXPECT_EQ(front_cam.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot0_ent, rig.front_link))
                << "dynamic move mismatch cycle=" << cycle;
            EXPECT_NEAR(centerDepthMm(front_cam), 2400.0, 20.0);
        }

        // Advance right up to the tick before the next camera frame, then RequestRemoveEntity BEFORE PostUpdate
        // on the firing tick (exact UserCommands removal timing).
        for (int k = 0; k < 50; ++k) stepTick(1);
        const uint64_t before_rm = front_cam.publishedFrameCount();
        rig.ecm.RequestRemoveEntity(box);
        // Step with dt=100 ms so this exact removal tick fires the camera BEFORE ProcessRemoveEntityRequests().
        front_cam.PostUpdate(makeStep(t_ms, 100, false), rig.ecm);
        back_cam.PostUpdate(makeStep(t_ms, 100, false), rig.ecm);
        ASSERT_EQ(front_cam.publishedFrameCount(), before_rm + 1u);
        // Must be evicted on the EXACT same removal tick (no ghost!).
        EXPECT_NEAR(centerDepthMm(front_cam), 4000.0, 20.0) << "same-tick removal ghost cycle=" << cycle;
        rig.finishStep();
        t_ms += 100;

        // Next frame after ProcessRemoveEntityRequests must remain clean & match uncached reference bit-for-bit.
        stepUntilNextFrame();
        EXPECT_EQ(front_cam.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot0_ent, rig.front_link))
            << "post-removal mismatch cycle=" << cycle;
        EXPECT_NEAR(centerDepthMm(front_cam), 4000.0, 20.0);
    }

    // Pause + removal + resume test.
    const auto pause_box = rig.addBoxModel("pause_obs", 1.6, 0.0, 0.5, 0.4, 1.2, 1.5, /*is_static=*/true);
    stepUntilNextFrame();
    EXPECT_NEAR(centerDepthMm(front_cam), 1000.0, 20.0);

    // Pause simulation, remove obstacle while paused, process removal, then resume.
    rig.ecm.RequestRemoveEntity(pause_box);
    stepTick(0, /*paused=*/true);
    stepTick(0, /*paused=*/true);
    stepUntilNextFrame();
    EXPECT_EQ(front_cam.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot0_ent, rig.front_link));
    EXPECT_NEAR(centerDepthMm(front_cam), 4000.0, 20.0);

    // Reset() must cleanly invalidate cache and produce bit-identical output on next frame.
    front_cam.Reset(makeStep(0, 0), rig.ecm);
    back_cam.Reset(makeStep(0, 0), rig.ecm);
    t_ms = 10;
    stepTick(1);
    EXPECT_EQ(front_cam.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot0_ent, rig.front_link));
    EXPECT_EQ(back_cam.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot0_ent, rig.back_link));
}

TEST(DepthCameraSharedCache, MultiRobotSharedSnapshotExcludesOnlyOwnModel)
{
    DepthCacheRig rig;
    rig.addFloorPlane();
    rig.addBoxModel("north_wall", 6.0, 0.0, 0.5, 0.2, 6.0, 3.0, /*is_static=*/true);
    rig.finishStep();

    DepthCameraPlugin r0_front;
    DepthCameraPlugin r1_front;
    r0_front.Configure(rig.robot0_ent, parsePluginElement(makeCamXml("front_depth_link", "/test/r0_d0", 21u)),
                       rig.ecm, rig.event_mgr);
    r1_front.Configure(rig.robot1_ent, parsePluginElement(makeCamXml("front_depth_link", "/test/r1_d0", 22u)),
                       rig.ecm, rig.event_mgr);

    gz::transport::Node sub_node;
    std::function<void(const gz::msgs::Image &)> noop_cb = [](const gz::msgs::Image &) {};
    ASSERT_TRUE(sub_node.Subscribe("/test/r0_d0", noop_cb));
    ASSERT_TRUE(sub_node.Subscribe("/test/r1_d0", noop_cb));
    ASSERT_TRUE(waitForConnectionState(r0_front, true));
    ASSERT_TRUE(waitForConnectionState(r1_front, true));

    const auto info = makeStep(10, 10, false);
    r0_front.PostUpdate(info, rig.ecm);
    r1_front.PostUpdate(info, rig.ecm);
    ASSERT_EQ(r0_front.publishedFrameCount(), 1u);
    ASSERT_EQ(r1_front.publishedFrameCount(), 1u);

    // Robot 0 (lens at x=0.4) must see Robot 1's hull (near face at x = 2.5 - 0.4 = 2.1 -> depth = 1700 mm)
    // and NOT its own hull. Robot 1 (at x=2.5 facing -X, lens at x=2.1) must see Robot 0's hull (x=0.4 -> 1700 mm).
    EXPECT_EQ(r0_front.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot0_ent, rig.front_link));
    EXPECT_EQ(r1_front.lastDepthMm(), renderUncachedReference(rig.ecm, rig.robot1_ent, rig.robot1_front_link));
    EXPECT_NEAR(centerDepthMm(r0_front), 1700.0, 20.0);
    EXPECT_NEAR(centerDepthMm(r1_front), 1700.0, 20.0);
}

TEST(DepthCameraSharedCache, SubscriberGatingZeroToOneToZeroAndStationarySnapshotReuse)
{
    DepthCacheRig rig;
    rig.addFloorPlane();
    const auto dyn_box = rig.addBoxModel("dyn_target", 2.0, 0.0, 0.5, 0.4, 1.2, 1.5, /*is_static=*/false);
    rig.finishStep();

    DepthCameraPlugin cam;
    cam.Configure(rig.robot0_ent, parsePluginElement(makeCamXml("front_depth_link", "/test/gate_d0", 31u)),
                  rig.ecm, rig.event_mgr);

    // 1. With 0 subscribers, PostUpdate skips raycasting and publishes 0 frames.
    for (int k = 1; k <= 5; ++k)
    {
        cam.PostUpdate(makeStep(k * 100, 100, false), rig.ecm);
    }
    EXPECT_EQ(cam.publishedFrameCount(), 0u);
    EXPECT_EQ(cam.lastDynamicSnapshotPtr(), nullptr);

    // 2. Transition 0 -> 1: first tick immediately renders and publishes.
    gz::transport::Node sub_node;
    std::function<void(const gz::msgs::Image &)> noop_cb = [](const gz::msgs::Image &) {};
    ASSERT_TRUE(sub_node.Subscribe("/test/gate_d0", noop_cb));
    ASSERT_TRUE(waitForConnectionState(cam, true));

    cam.PostUpdate(makeStep(600, 100, false), rig.ecm);
    ASSERT_EQ(cam.publishedFrameCount(), 1u);
    const void *snap_ptr_1 = cam.lastDynamicSnapshotPtr();
    ASSERT_NE(snap_ptr_1, nullptr);
    EXPECT_NEAR(centerDepthMm(cam), 1400.0, 20.0);

    // 3. Subsequent stationary tick reuses the exact cached dynamic snapshot shared_ptr.
    cam.PostUpdate(makeStep(700, 100, false), rig.ecm);
    ASSERT_EQ(cam.publishedFrameCount(), 2u);
    EXPECT_EQ(cam.lastDynamicSnapshotPtr(), snap_ptr_1);

    // 4. Moving a dynamic collider allocates a fresh snapshot with updated range.
    rig.ecm.SetComponentData<gz::sim::components::Pose>(dyn_box, gz::math::Pose3d(3.0, 0.0, 0.5, 0.0, 0.0, 0.0));
    cam.PostUpdate(makeStep(800, 100, false), rig.ecm);
    ASSERT_EQ(cam.publishedFrameCount(), 3u);
    EXPECT_NE(cam.lastDynamicSnapshotPtr(), snap_ptr_1);
    EXPECT_NEAR(centerDepthMm(cam), 1700.0, 20.0);  // robot1 hull at x=2.1 is nearer than moved box at x=2.8

    // 5. Transition 1 -> 0: stops publishing again.
    ASSERT_TRUE(sub_node.Unsubscribe("/test/gate_d0"));
    ASSERT_TRUE(waitForConnectionState(cam, false));
    for (int k = 9; k <= 12; ++k)
    {
        cam.PostUpdate(makeStep(k * 100, 100, false), rig.ecm);
    }
    EXPECT_EQ(cam.publishedFrameCount(), 3u);
}

}  // namespace
