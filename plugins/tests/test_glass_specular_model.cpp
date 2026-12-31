// Unit and plugin tests for opt-in clear-glass specular LiDAR reflection (SweptLidarGlassSpecular.h).
#include "SweptLidarPlugin.h"

#include <gazebo_sim_policy/SweptLidarGlassSpecular.h>

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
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

using gazebo_sim::GlassSpecularDecision;
using gazebo_sim::GlassSpecularResult;
using gazebo_sim::GlassSpecularState;
using gazebo_sim::RayCollider;
using gazebo_sim::RayPrimitiveKind;
using gazebo_sim::RayVec3;
using gazebo_sim::SweptLidarNoiseConfig;
using gazebo_sim::SweptLidarPlugin;

SweptLidarNoiseConfig makeKumkangGlassCfg()
{
    SweptLidarNoiseConfig cfg{};
    cfg.glass_specular_r0_m           = 1.30;
    cfg.glass_specular_sigma_deg      = 17.0;
    cfg.glass_specular_threshold_std  = 0.20;
    cfg.glass_specular_thru_dropout   = 0.80;
    cfg.glass_specular_peak_intensity = 185.0f;
    cfg.intensity_range_atten_k       = 0.06;
    return cfg;
}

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

struct GlassRig
{
    gz::sim::EntityComponentManager ecm;
    gz::sim::EventManager           event_mgr;
    gz::sim::Entity                 world_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 robot_ent{gz::sim::kNullEntity};
    gz::sim::Entity                 lidar_link{gz::sim::kNullEntity};

    GlassRig()
    {
        world_ent = ecm.CreateEntity();
        ecm.CreateComponent(world_ent, gz::sim::components::World());

        robot_ent = ecm.CreateEntity();
        ecm.CreateComponent(robot_ent, gz::sim::components::Model());
        ecm.CreateComponent(robot_ent, gz::sim::components::Name("cart"));
        ecm.CreateComponent(robot_ent, gz::sim::components::ParentEntity(world_ent));
        ecm.CreateComponent(robot_ent, gz::sim::components::Pose(gz::math::Pose3d::Zero));

        lidar_link = ecm.CreateEntity();
        ecm.CreateComponent(lidar_link, gz::sim::components::Link());
        ecm.CreateComponent(lidar_link, gz::sim::components::Name("lidar_0_link"));
        ecm.CreateComponent(lidar_link, gz::sim::components::ParentEntity(robot_ent));
        ecm.CreateComponent(lidar_link, gz::sim::components::Pose(gz::math::Pose3d(0.0, 0.0, 0.135, 0, 0, 0)));
    }

    void addStaticBox(const std::string &model_name, const std::string &col_name,
                      double cx, double cy, double cz, double sx, double sy, double sz, double yaw = 0.0)
    {
        const auto m = ecm.CreateEntity();
        ecm.CreateComponent(m, gz::sim::components::Model());
        ecm.CreateComponent(m, gz::sim::components::Name(model_name));
        ecm.CreateComponent(m, gz::sim::components::ParentEntity(world_ent));
        ecm.CreateComponent(m, gz::sim::components::Static(true));
        ecm.CreateComponent(m, gz::sim::components::Pose(gz::math::Pose3d(cx, cy, cz, 0, 0, yaw)));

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
        box.SetSize(gz::math::Vector3d(sx, sy, sz));
        geom.SetBoxShape(box);
        ecm.CreateComponent(c, gz::sim::components::Geometry(geom));
    }

    void finishStep()
    {
        ecm.ProcessRemoveEntityRequests();
        ecm.ClearNewlyCreatedEntities();
    }
};

TEST(GlassSpecularModel, DisabledConsumesZeroRngAndPassesThrough)
{
    SweptLidarNoiseConfig cfg{};
    EXPECT_FALSE(cfg.glassSpecularEnabled());
    std::string err;
    EXPECT_TRUE(cfg.validate(err)) << err;

    std::mt19937       rng_a(12345u);
    std::mt19937       rng_b(12345u);
    GlassSpecularState state;
    gazebo_sim::stepGlassSpecularScan(cfg, state, rng_a, 0.5, 0.2, 0.1);
    EXPECT_EQ(rng_a, rng_b);
    EXPECT_FALSE(state.initialized);

    const GlassSpecularResult res = gazebo_sim::evaluateGlassSpecularHit(cfg, 0.8, 1.0, 0.0, 0.0);
    EXPECT_EQ(res.decision, GlassSpecularDecision::PassThrough);
    EXPECT_FLOAT_EQ(res.intensity, 0.0f);
}

TEST(GlassSpecularModel, ConfigValidationRejectsInvalidParameters)
{
    std::string           err;
    SweptLidarNoiseConfig ok = makeKumkangGlassCfg();
    EXPECT_TRUE(ok.validate(err)) << err;

    auto bad = ok;
    bad.glass_specular_r0_m = -0.1;
    EXPECT_FALSE(bad.validate(err));

    bad = ok;
    bad.glass_specular_sigma_deg = 0.0;
    EXPECT_FALSE(bad.validate(err));

    bad = ok;
    bad.glass_specular_thru_dropout = 1.2;
    EXPECT_FALSE(bad.validate(err));

    bad = ok;
    bad.glass_specular_threshold_std = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(bad.validate(err));
}

TEST(GlassSpecularModel, MatchesKumkangRangeAndAngleLawAndNotOpaqueWall)
{
    const SweptLidarNoiseConfig            cfg = makeKumkangGlassCfg();
    std::mt19937                           rng(20261231u);
    std::normal_distribution<double>       norm(0.0, cfg.glass_specular_threshold_std);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    constexpr double                       kDegToRad = 3.14159265358979323846 / 180.0;

    auto sampleRates = [&](double range_m, double inc_deg, double &reflect_rate, double &drop_rate) {
        const double  cos_inc = std::cos(inc_deg * kDegToRad);
        int           n_ref   = 0;
        int           n_drop  = 0;
        constexpr int kN      = 20000;
        for (int k = 0; k < kN; ++k)
        {
            const auto r = gazebo_sim::evaluateGlassSpecularHit(cfg, range_m, cos_inc, norm(rng), u01(rng));
            if (r.decision == GlassSpecularDecision::Reflect)
            {
                ++n_ref;
                EXPECT_GE(r.intensity, 15.0f);
                EXPECT_LE(r.intensity, 255.0f);
            }
            else if (r.decision == GlassSpecularDecision::Drop)
            {
                ++n_drop;
            }
        }
        reflect_rate = static_cast<double>(n_ref) / static_cast<double>(kN);
        drop_rate    = static_cast<double>(n_drop) / static_cast<double>(kN);
    };

    double ref = 0.0;
    double drp = 0.0;
    sampleRates(0.80, 10.0, ref, drp);
    EXPECT_GT(ref, 0.95);

    sampleRates(1.00, 10.0, ref, drp);
    EXPECT_GT(ref, 0.90);

    sampleRates(1.22, 5.0, ref, drp);
    EXPECT_GT(ref, 0.45);
    EXPECT_LT(ref, 0.85);

    sampleRates(1.50, 15.0, ref, drp);
    EXPECT_LT(ref, 0.01);

    sampleRates(1.00, 40.0, ref, drp);
    EXPECT_LT(ref, 0.001);

    sampleRates(2.00, 0.0, ref, drp);
    EXPECT_LT(ref, 0.01);

    sampleRates(2.00, 50.0, ref, drp);
    EXPECT_LT(ref, 0.001);
    EXPECT_GT(drp, 0.77);
    EXPECT_LT(drp, 0.83);
}

TEST(GlassSpecularModel, SingleSolidContiguousSpecularStretchPerScanWithZeroHoles)
{
    // Verify the Lead's exact 064154Z stretch invariant: at 1/6 deg beam spacing across [-25, +25] deg
    // at d = 0.85 m, every reflecting scan forms EXACTLY ONE solid contiguous stretch with ZERO holes.
    const SweptLidarNoiseConfig cfg = makeKumkangGlassCfg();
    std::mt19937                rng(42u);
    GlassSpecularState          state;
    constexpr int               kSlots   = 300;
    constexpr double            kStepDeg = 50.0 / static_cast<double>(kSlots);
    constexpr double            kDeg2Rad = 3.14159265358979323846 / 180.0;
    constexpr double            kDPerpM  = 0.85;

    for (int scan = 0; scan < 50; ++scan)
    {
        gazebo_sim::stepGlassSpecularScan(cfg, state, rng, 0.70, 0.0, 0.10);
        int  runs    = 0;
        bool in_run  = false;
        int  n_hits  = 0;
        for (int j = 0; j < kSlots; ++j)
        {
            const double ang_deg = -25.0 + (static_cast<double>(j) + 0.5) * kStepDeg;
            const double cos_inc = std::cos(ang_deg * kDeg2Rad);
            const double r_glass = kDPerpM / cos_inc;
            const auto   res     = gazebo_sim::evaluateGlassSpecularHit(cfg, r_glass, cos_inc, state.log_thresh, 1.0);
            const bool   hit     = (res.decision == GlassSpecularDecision::Reflect);
            if (hit)
            {
                ++n_hits;
                if (!in_run)
                {
                    ++runs;
                    in_run = true;
                }
            }
            else
            {
                in_run = false;
            }
        }
        EXPECT_EQ(runs, 1) << "scan=" << scan << " broke into " << runs << " fragments";
        EXPECT_GT(n_hits, 100) << "scan=" << scan << " specular stretch too narrow";
    }
}

TEST(GlassSpecularModel, ThinGlassSeamCapUsesBroadFaceNormal)
{
    const RayCollider pane = gazebo_sim::makeRayCollider(
        RayPrimitiveKind::Box, {1.0, 0.0, 1.3}, {0.0, 0.0, 0.0, 1.0}, {0.007, 1.20, 1.34});
    const double  ang = 85.0 * 3.14159265358979323846 / 180.0;
    const RayVec3 dir{std::cos(ang), std::sin(ang), 0.0};
    const double  cos_broad = gazebo_sim::computeGlassPaneBroadFaceCosIncidence(pane, dir, 0.996);
    EXPECT_NEAR(cos_broad, std::cos(ang), 1e-6);
    EXPECT_LT(cos_broad, 0.10);
}

TEST(GlassSpecularModel, SweptLidarPluginFormsOneSolidStretchAndSlidesWithRobot)
{
    GlassRig rig;
    // Clear glass pane at x = 0.90 m (west face at 0.893 m), solid opaque wall behind at x = 3.00 m (face at 2.90 m).
    rig.addStaticBox("glass_wall", "glass_partition_011_glass_pane_col", 0.90, 0.0, 1.3, 0.014, 12.0, 2.6);
    rig.addStaticBox("back_wall", "wall_col", 3.00, 0.0, 1.3, 0.20, 16.0, 2.6);
    rig.finishStep();

    const std::string common =
        "<plugin filename='libSweptLidarPlugin.so' name='gazebo_sim::SweptLidarPlugin'>"
        "<link_name>lidar_0_link</link_name>"
        "<fov_min_deg>-60.0</fov_min_deg><fov_max_deg>60.0</fov_max_deg>"
        "<num_beams>721</num_beams><scan_rate_hz>10.0</scan_rate_hz><slices_per_rev>1</slices_per_rev>"
        "<min_range_m>0.05</min_range_m><max_range_m>25.0</max_range_m>"
        "<range_noise_std_m>0.0</range_noise_std_m><range_noise_per_m>0.0</range_noise_per_m>"
        "<noise_seed>42</noise_seed>";

    SweptLidarPlugin lidar_off;
    lidar_off.Configure(
        rig.robot_ent,
        parsePluginElement(common + "<sensor_id>0</sensor_id><topic>/test/glass/off</topic>"
                                    "<swept_topic>/test/glass/off_sw</swept_topic></plugin>"),
        rig.ecm, rig.event_mgr);

    SweptLidarPlugin lidar_on;
    lidar_on.Configure(
        rig.robot_ent,
        parsePluginElement(common + "<sensor_id>1</sensor_id><topic>/test/glass/on</topic>"
                                    "<swept_topic>/test/glass/on_sw</swept_topic>"
                                    "<glass_specular_r0_m>1.30</glass_specular_r0_m>"
                                    "<glass_specular_sigma_deg>17.0</glass_specular_sigma_deg>"
                                    "<glass_specular_threshold_std>0.20</glass_specular_threshold_std>"
                                    "<glass_specular_thru_dropout>0.0</glass_specular_thru_dropout>"
                                    "<glass_specular_peak_intensity>185.0</glass_specular_peak_intensity></plugin>"),
        rig.ecm, rig.event_mgr);

    lidar_off.PostUpdate(makeStep(10, 10), rig.ecm);
    lidar_on.PostUpdate(makeStep(10, 10), rig.ecm);
    lidar_off.PostUpdate(makeStep(110, 100), rig.ecm);
    lidar_on.PostUpdate(makeStep(110, 100), rig.ecm);
    ASSERT_EQ(lidar_off.publishedScanCount(), 1u);
    ASSERT_EQ(lidar_on.publishedScanCount(), 1u);

    const auto &r_off = lidar_off.lastRangesM();
    const auto &r_on  = lidar_on.lastRangesM();
    const auto &i_on  = lidar_on.lastIntensities();
    ASSERT_EQ(r_off.size(), 721u);
    ASSERT_EQ(r_on.size(), 721u);

    // Disabled plugin passes 100% of beams straight through to opaque wall at x = 2.90 m.
    EXPECT_NEAR(r_off[360], 2.90f, 0.02f);

    // Enabled plugin forms EXACTLY ONE solid contiguous stretch around normal with ZERO holes!
    int  runs       = 0;
    bool in_run     = false;
    int  glass_hits = 0;
    for (std::size_t idx = 0u; idx < r_on.size(); ++idx)
    {
        const bool is_glass = (r_on[idx] > 0.80f && r_on[idx] < 1.20f);
        if (is_glass)
        {
            ++glass_hits;
            EXPECT_GT(i_on[idx], 40.0f);
            EXPECT_LE(i_on[idx], 200.0f);
            if (!in_run)
            {
                ++runs;
                in_run = true;
            }
        }
        else
        {
            in_run = false;
        }
    }
    EXPECT_EQ(runs, 1);
    EXPECT_GT(glass_hits, 140);

    // Steep oblique beams (|bearing| >= 45 deg -> indices 0..90 and 630..720) must pass through to opaque back wall!
    for (std::size_t idx : {0u, 30u, 60u, 90u, 630u, 660u, 690u, 720u})
    {
        EXPECT_GT(r_on[idx], 3.5f) << "steep beam unexpectedly reflected at idx=" << idx;
        EXPECT_NEAR(r_on[idx], r_off[idx], 0.02f) << "steep beam did not match opaque back wall at idx=" << idx;
    }

    // Deterministic reset reproduces exact same scan bit-for-bit.
    const std::vector<float> first_scan = r_on;
    lidar_on.Reset(makeStep(0, 0), rig.ecm);
    lidar_on.PostUpdate(makeStep(10, 10), rig.ecm);
    lidar_on.PostUpdate(makeStep(110, 100), rig.ecm);
    EXPECT_EQ(lidar_on.lastRangesM(), first_scan);
}

}  // namespace
