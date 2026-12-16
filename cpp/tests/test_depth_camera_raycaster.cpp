#include <gazebo_sim_policy/DepthCameraRaycaster.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

DepthCameraConfig makeRig93D455Config()
{
    DepthCameraConfig cfg{};
    cfg.cols = 64u;
    cfg.rows = 48u;
    cfg.fov_h_rad = 75.0 * kDegToRad;
    cfg.fov_v_rad = 62.0 * kDegToRad;
    cfg.min_depth_m = 0.32;
    cfg.max_depth_m = 6.0;
    cfg.noise_std_m = 0.0;
    return cfg;
}

// Rig .93 mounts from rig93_near_rolltainer_20261209_cp_on_1928/collision_config.json.
DepthPose3 frontDepthMount()
{
    return {{0.562, 0.059, 0.060}, DepthMat3::fromRpy(0.0, -1.9 * kDegToRad, 0.0)};
}

DepthPose3 backDepthMount()
{
    return {{-0.562, -0.059, 0.215}, DepthMat3::fromRpy(0.0, 0.5 * kDegToRad, 180.0 * kDegToRad)};
}

// Real rack rolltainer placed with long side facing the robot (yaw = pi/2):
// rail underside at z=0.180 m, frame+bolster height 0.103 m (z in [0.180, 0.283] m),
// outer rail/bolster depth along robot X = 0.840 m (half = 0.420 m, matching .93 rail 0.411-0.437 m from centre).
std::vector<DepthPrimitive> makeRolltainerRails(double cart_center_x_m, double underside_z_m = 0.180)
{
    const double outer_half_x = 0.420;
    const double rail_thick_x = 0.045;
    const double rail_len_y = 1.860;
    const double rail_h_z = 0.103;
    const double rail_cz = underside_z_m + 0.5 * rail_h_z;

    DepthPrimitive near_rail{};
    near_rail.kind = DepthPrimitiveKind::Box;
    near_rail.pose = {{cart_center_x_m - outer_half_x + 0.5 * rail_thick_x, 0.0, rail_cz}, DepthMat3{}};
    near_rail.dims = {0.5 * rail_thick_x, 0.5 * rail_len_y, 0.5 * rail_h_z};

    DepthPrimitive far_rail{};
    far_rail.kind = DepthPrimitiveKind::Box;
    far_rail.pose = {{cart_center_x_m + outer_half_x - 0.5 * rail_thick_x, 0.0, rail_cz}, DepthMat3{}};
    far_rail.dims = {0.5 * rail_thick_x, 0.5 * rail_len_y, 0.5 * rail_h_z};

    DepthPrimitive floor{};
    floor.kind = DepthPrimitiveKind::Plane;
    floor.pose = {{0.0, 0.0, 0.0}, DepthMat3{}};
    floor.dims = {20.0, 20.0, 0.0};

    return {near_rail, far_rail, floor};
}

TEST(DepthCameraRaycasterTest, FrontDepthSeesRolltainerNearRailAtRig93ApproachRange)
{
    DepthCameraRaycaster rc;
    std::string err;
    ASSERT_TRUE(rc.configure(makeRig93D455Config(), err)) << err;

    // Rig .93 long-side standing approach: cart centre at x=1.353 m, robot front edge at x=0.680 m.
    const auto scene = makeRolltainerRails(1.353);
    std::vector<uint16_t> depth_mm;
    rc.renderDepthMm(frontDepthMount(), scene, depth_mm);
    const auto pts = rc.projectToFrame(frontDepthMount(), depth_mm);

    int near_rail_hits = 0;
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_z = std::numeric_limits<double>::infinity();
    for (const auto &p : pts)
    {
        if (p.z >= 0.175 && p.z <= 0.290 && p.x >= 0.90 && p.x <= 1.05)
        {
            ++near_rail_hits;
            min_x = std::min(min_x, p.x);
            max_x = std::max(max_x, p.x);
            min_z = std::min(min_z, p.z);
        }
    }

    // Must produce dense rail returns across FOV at 0.24-0.29 m ahead of robot front edge (x=0.680 m).
    EXPECT_GE(near_rail_hits, 200);
    const double ahead_of_front_m = min_x - 0.680;
    EXPECT_GE(ahead_of_front_m, 0.24);
    EXPECT_LE(ahead_of_front_m, 0.29);
    EXPECT_NEAR(min_x, 0.933, 0.005);
    EXPECT_NEAR(min_z, 0.180, 0.015);
}

TEST(DepthCameraRaycasterTest, StandingUnderCartNeitherDepthCameraSeesRolltainerRails)
{
    DepthCameraRaycaster rc;
    std::string err;
    ASSERT_TRUE(rc.configure(makeRig93D455Config(), err)) << err;

    // Rig .93 measured standing-under pose: cart centre at x=+0.074 m.
    const auto scene = makeRolltainerRails(0.074);

    std::vector<uint16_t> front_mm;
    rc.renderDepthMm(frontDepthMount(), scene, front_mm);
    for (const auto &p : rc.projectToFrame(frontDepthMount(), front_mm))
    {
        EXPECT_LT(p.z, 0.05) << "front_depth should only see floor while standing under the cart";
    }

    std::vector<uint16_t> back_mm;
    rc.renderDepthMm(backDepthMount(), scene, back_mm);
    for (const auto &p : rc.projectToFrame(backDepthMount(), back_mm))
    {
        EXPECT_LT(p.z, 0.05) << "back_depth should only see floor while standing under the cart";
    }
}

TEST(DepthCameraRaycasterTest, BackDepthSeesObstacleBehindRobotAndPersonBesideCasterIsSeen)
{
    DepthCameraRaycaster rc;
    std::string err;
    ASSERT_TRUE(rc.configure(makeRig93D455Config(), err)) << err;

    // Obstacle 0.60 m behind back_depth lens (x = -0.562 - 0.60 = -1.162 m).
    DepthPrimitive back_wall{};
    back_wall.kind = DepthPrimitiveKind::Box;
    back_wall.pose = {{-1.212, 0.0, 0.5}, DepthMat3{}};
    back_wall.dims = {0.05, 1.0, 0.5};
    std::vector<uint16_t> back_mm;
    rc.renderDepthMm(backDepthMount(), {back_wall}, back_mm);
    const auto back_pts = rc.projectToFrame(backDepthMount(), back_mm);
    ASSERT_GT(back_pts.size(), 500u);
    double max_x = -1e9;
    for (const auto &p : back_pts) max_x = std::max(max_x, p.x);
    EXPECT_NEAR(max_x, -1.162, 0.005);

    // Standing person leg cylinder (r=0.065 m, z in [0.02, 0.86] m) beside near-left caster at (1.10, 0.45).
    DepthPrimitive leg{};
    leg.kind = DepthPrimitiveKind::Cylinder;
    leg.pose = {{1.10, 0.45, 0.44}, DepthMat3{}};
    leg.dims = {0.065, 0.42, 0.0};
    std::vector<uint16_t> front_mm;
    rc.renderDepthMm(frontDepthMount(), {leg}, front_mm);
    const auto leg_pts = rc.projectToFrame(frontDepthMount(), front_mm);
    EXPECT_GT(leg_pts.size(), 40u);
}

TEST(DepthCameraRaycasterTest, RejectsInvalidConfigs)
{
    DepthCameraRaycaster rc;
    std::string err;

    auto bad_res = makeRig93D455Config();
    bad_res.cols = 0u;
    EXPECT_FALSE(rc.configure(bad_res, err));

    auto bad_range = makeRig93D455Config();
    bad_range.max_depth_m = bad_range.min_depth_m;
    EXPECT_FALSE(rc.configure(bad_range, err));

    auto bad_fov = makeRig93D455Config();
    bad_fov.fov_h_rad = 4.0;
    EXPECT_FALSE(rc.configure(bad_fov, err));

    auto bad_noise = makeRig93D455Config();
    bad_noise.noise_std_m = -0.01;
    EXPECT_FALSE(rc.configure(bad_noise, err));
}

// Verbatim unoptimized brute-force reference raycaster for bit-identical (0 ULP) verification.
void renderDepthMmBruteForceReference(const DepthCameraConfig &cfg,
                                      const DepthPose3 &sensor_world_pose,
                                      const std::vector<DepthPrimitive> &primitives,
                                      std::vector<uint16_t> &out_depth_mm,
                                      std::mt19937 *rng = nullptr)
{
    const std::size_t n_px = static_cast<std::size_t>(cfg.cols) * cfg.rows;
    std::vector<DepthVec3> rays_local(n_px, {1.0, 0.0, 0.0});
    std::vector<uint8_t> ray_valid(n_px, 1u);
    if (cfg.use_lens_model)
    {
        CameraLensModel lens_model;
        std::string err;
        ASSERT_TRUE(lens_model.configure(cfg.lens, err)) << err;
        for (uint32_t r = 0; r < cfg.rows; ++r)
        {
            const double v_px = static_cast<double>(r) + 0.5;
            for (uint32_t c = 0; c < cfg.cols; ++c)
            {
                const double u_px = static_cast<double>(c) + 0.5;
                const std::size_t idx = static_cast<std::size_t>(r) * cfg.cols + c;
                double rx = 0.0, ry = 0.0, rz = 1.0;
                if (lens_model.pixelToOpticalRay(u_px, v_px, rx, ry, rz))
                    rays_local[idx] = {rz, -rx, -ry};
                else
                    ray_valid[idx] = 0u;
            }
        }
    }
    else
    {
        const double tan_half_h = std::tan(0.5 * cfg.fov_h_rad);
        const double tan_half_v = std::tan(0.5 * cfg.fov_v_rad);
        for (uint32_t r = 0; r < cfg.rows; ++r)
        {
            const double ny = (static_cast<double>(r) + 0.5) / static_cast<double>(cfg.rows) - 0.5;
            const double tan_el = -2.0 * ny * tan_half_v;
            for (uint32_t c = 0; c < cfg.cols; ++c)
            {
                const double nx = (static_cast<double>(c) + 0.5) / static_cast<double>(cfg.cols) - 0.5;
                const double tan_az = -2.0 * nx * tan_half_h;
                rays_local[static_cast<std::size_t>(r) * cfg.cols + c] = normalize3({1.0, tan_az, tan_el});
            }
        }
    }

    out_depth_mm.assign(n_px, 0u);
    std::normal_distribution<double> noise_dist(0.0, cfg.noise_std_m);
    const DepthVec3 origin_w = sensor_world_pose.pos;
    for (std::size_t idx = 0; idx < n_px; ++idx)
    {
        if (!ray_valid[idx]) continue;
        const DepthVec3 &dir_l = rays_local[idx];
        const DepthVec3 dir_w = sensor_world_pose.rot.rotate(dir_l);
        const double inv_cos = 1.0 / std::max(dir_l.x, 1e-6);
        const double t_min_ray = 1e-4;
        double best_t = cfg.max_depth_m * inv_cos;
        bool hit = false;

        for (const auto &prim : primitives)
        {
            const DepthVec3 o_p = prim.pose.toLocalPoint(origin_w);
            const DepthVec3 d_p = prim.pose.toLocalDir(dir_w);
            double t_cand = 0.0;
            bool ok = false;
            switch (prim.kind)
            {
                case DepthPrimitiveKind::Box:
                    ok = depth_detail::intersectBox(o_p, d_p, prim.dims, t_min_ray, best_t, t_cand);
                    break;
                case DepthPrimitiveKind::Cylinder:
                    ok = depth_detail::intersectCylinder(
                        o_p, d_p, prim.dims.x, prim.dims.y, t_min_ray, best_t, t_cand);
                    break;
                case DepthPrimitiveKind::Sphere:
                    ok = depth_detail::intersectSphere(o_p, d_p, prim.dims.x, t_min_ray, best_t, t_cand);
                    break;
                case DepthPrimitiveKind::Plane:
                    ok = depth_detail::intersectPlane(
                        o_p, d_p, prim.dims.x, prim.dims.y, t_min_ray, best_t, t_cand);
                    break;
            }
            if (ok && t_cand < best_t)
            {
                best_t = t_cand;
                hit = true;
            }
        }

        if (!hit) continue;
        double depth_m = best_t * dir_l.x;
        if (rng && cfg.noise_std_m > 0.0) depth_m += noise_dist(*rng);
        if (depth_m < cfg.min_depth_m || depth_m > cfg.max_depth_m) continue;
        const double mm = std::round(depth_m * 1000.0);
        const uint32_t clamped = static_cast<uint32_t>(std::clamp(mm, 1.0, 65535.0));
        out_depth_mm[idx] = static_cast<uint16_t>(clamped);
    }
}

std::vector<DepthPrimitive> makeWarehouseScaleMixedScene(uint32_t seed)
{
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> xy_dist(-14.0, 14.0);
    std::uniform_real_distribution<double> z_dist(0.05, 3.0);
    std::uniform_real_distribution<double> ang_dist(-3.14159265358979323846, 3.14159265358979323846);
    std::uniform_real_distribution<double> dim_dist(0.03, 0.85);

    std::vector<DepthPrimitive> scene;
    // Floor plane + 4 long warehouse perimeter walls.
    DepthPrimitive floor{};
    floor.kind = DepthPrimitiveKind::Plane;
    floor.pose = {{0.0, 0.0, 0.0}, DepthMat3{}};
    floor.dims = {20.0, 20.0, 0.0};
    scene.push_back(floor);

    const double wall_specs[4][6] = {
        {16.0, 0.0, 3.0, 0.15, 13.0, 3.0},
        {-16.0, 0.0, 3.0, 0.15, 13.0, 3.0},
        {0.0, 13.0, 3.0, 16.0, 0.15, 3.0},
        {0.0, -13.0, 3.0, 16.0, 0.15, 3.0},
    };
    for (const auto &w : wall_specs)
    {
        DepthPrimitive wall{};
        wall.kind = DepthPrimitiveKind::Box;
        wall.pose = {{w[0], w[1], w[2]}, DepthMat3{}};
        wall.dims = {w[3], w[4], w[5]};
        scene.push_back(wall);
    }

    // 115 mixed boxes, cylinders, and spheres (matching warehouse 117+ collider density).
    for (int i = 0; i < 115; ++i)
    {
        DepthPrimitive p{};
        const int kind_i = i % 3;
        p.pose = {{xy_dist(rng), xy_dist(rng), z_dist(rng)},
                  DepthMat3::fromRpy(ang_dist(rng), ang_dist(rng), ang_dist(rng))};
        if (kind_i == 0)
        {
            p.kind = DepthPrimitiveKind::Box;
            p.dims = {dim_dist(rng), dim_dist(rng), dim_dist(rng)};
        }
        else if (kind_i == 1)
        {
            p.kind = DepthPrimitiveKind::Cylinder;
            p.dims = {0.03 + 0.35 * dim_dist(rng), 0.05 + 1.2 * dim_dist(rng), 0.0};
        }
        else
        {
            p.kind = DepthPrimitiveKind::Sphere;
            p.dims = {0.04 + 0.55 * dim_dist(rng), 0.0, 0.0};
        }
        scene.push_back(p);
    }
    return scene;
}

TEST(DepthCameraRaycasterTest, BitIdenticalWarehouseScaleRandomizedPosesAndNoise)
{
    auto cfg = makeRig93D455Config();
    cfg.noise_std_m = 0.005;
    DepthCameraRaycaster rc;
    std::string err;
    ASSERT_TRUE(rc.configure(cfg, err)) << err;

    const auto scene = makeWarehouseScaleMixedScene(20261216u);
    std::mt19937 pose_rng(9001u);
    std::uniform_real_distribution<double> xy_dist(-12.0, 12.0);
    std::uniform_real_distribution<double> z_dist(0.05, 1.5);
    std::uniform_real_distribution<double> rpy_dist(-0.6, 0.6);
    std::uniform_real_distribution<double> yaw_dist(-3.14159265358979323846, 3.14159265358979323846);

    DepthRaycasterScratch scratch;
    std::vector<uint16_t> ref_mm;
    std::vector<uint16_t> opt_mm;
    uint32_t max_abs_diff = 0u;
    uint64_t total_nonzero = 0u;

    for (int i = 0; i < 100; ++i)
    {
        const DepthPose3 sensor_pose{
            {xy_dist(pose_rng), xy_dist(pose_rng), z_dist(pose_rng)},
            DepthMat3::fromRpy(rpy_dist(pose_rng), rpy_dist(pose_rng), yaw_dist(pose_rng))};
        const uint32_t seed = 10000u + static_cast<uint32_t>(i);
        std::mt19937 rng_ref(seed);
        std::mt19937 rng_opt(seed);

        renderDepthMmBruteForceReference(cfg, sensor_pose, scene, ref_mm, &rng_ref);
        rc.renderDepthMm(sensor_pose, scene, opt_mm, &rng_opt, (i % 2 == 0) ? &scratch : nullptr);

        ASSERT_EQ(opt_mm.size(), ref_mm.size());
        for (std::size_t px = 0; px < ref_mm.size(); ++px)
        {
            if (ref_mm[px] != 0u) ++total_nonzero;
            const uint32_t diff = static_cast<uint32_t>(
                std::abs(static_cast<int>(opt_mm[px]) - static_cast<int>(ref_mm[px])));
            if (diff > max_abs_diff) max_abs_diff = diff;
        }
        EXPECT_EQ(opt_mm, ref_mm) << "mismatch at random pose i=" << i;
        EXPECT_EQ(rng_opt(), rng_ref()) << "RNG state diverged at random pose i=" << i;
    }
    EXPECT_EQ(max_abs_diff, 0u);
    EXPECT_GT(total_nonzero, 100000u);
}

TEST(DepthCameraRaycasterTest, BitIdenticalAdversarialEdgeCases)
{
    const auto cfg = makeRig93D455Config();
    DepthCameraRaycaster rc;
    std::string err;
    ASSERT_TRUE(rc.configure(cfg, err)) << err;

    const DepthPose3 origin_pose{{0.0, 0.0, 0.5}, DepthMat3::fromRpy(0.05, -0.04, 0.12)};
    std::vector<DepthPrimitive> scene;

    // 1. Box enclosing the camera (camera strictly inside collider).
    scene.push_back({DepthPrimitiveKind::Box, {{0.0, 0.0, 0.5}, DepthMat3::fromRpy(0.1, 0.2, 0.3)}, {2.0, 2.0, 2.0}});
    // 2. Long wall straddling the camera x=0 plane closely on the left.
    scene.push_back({DepthPrimitiveKind::Box, {{0.0, 0.45, 0.5}, DepthMat3{}}, {12.0, 0.05, 1.5}});
    // 3. Grazing box, cylinder, and sphere right at max_depth_m = 6.0 m and frustum corners.
    scene.push_back({DepthPrimitiveKind::Box, {{6.0, 0.0, 0.5}, DepthMat3::fromRpy(0.0, 0.0, 0.785)}, {0.01, 0.5, 0.5}});
    scene.push_back({DepthPrimitiveKind::Cylinder, {{5.999, 4.5, 0.5}, DepthMat3::fromRpy(0.5, 0.3, 0.2)}, {0.2, 1.0, 0.0}});
    scene.push_back({DepthPrimitiveKind::Sphere, {{6.0005, -0.1, 0.5}, DepthMat3{}}, {0.002, 0.0, 0.0}});
    // 4. Cylinder enclosing camera.
    scene.push_back({DepthPrimitiveKind::Cylinder, {{0.0, 0.0, 0.5}, DepthMat3::fromRpy(0.3, -0.2, 0.1)}, {1.5, 1.5, 0.0}});
    // 5. Sphere enclosing camera.
    scene.push_back({DepthPrimitiveKind::Sphere, {{0.0, 0.0, 0.5}, DepthMat3{}}, {1.2, 0.0, 0.0}});
    // 6. Zero-thickness thin box in front of camera.
    scene.push_back({DepthPrimitiveKind::Box, {{1.5, 0.0, 0.5}, DepthMat3{}}, {0.0, 0.8, 0.6}});
    // 7. Tilted plane + floor plane.
    scene.push_back({DepthPrimitiveKind::Plane, {{0.0, 0.0, 0.0}, DepthMat3{}}, {0.0, 0.0, 0.0}});
    scene.push_back({DepthPrimitiveKind::Plane, {{3.0, 0.0, 0.5}, DepthMat3::fromRpy(0.2, -1.2, 0.4)}, {4.0, 4.0, 0.0}});
    // 8. Primitives strictly behind and strictly beyond max range.
    scene.push_back({DepthPrimitiveKind::Box, {{-2.0, 0.0, 0.5}, DepthMat3{}}, {0.5, 0.5, 0.5}});
    scene.push_back({DepthPrimitiveKind::Sphere, {{15.0, 0.0, 0.5}, DepthMat3{}}, {1.0, 0.0, 0.0}});

    std::vector<uint16_t> ref_mm;
    std::vector<uint16_t> opt_mm;

    // Test every individual adversarial primitive alone, plus all combined, plus empty scene.
    renderDepthMmBruteForceReference(cfg, origin_pose, {}, ref_mm);
    rc.renderDepthMm(origin_pose, {}, opt_mm);
    EXPECT_EQ(opt_mm, ref_mm);

    for (std::size_t i = 0; i < scene.size(); ++i)
    {
        const std::vector<DepthPrimitive> single{scene[i]};
        renderDepthMmBruteForceReference(cfg, origin_pose, single, ref_mm);
        rc.renderDepthMm(origin_pose, single, opt_mm);
        EXPECT_EQ(opt_mm, ref_mm) << "mismatch on adversarial primitive index=" << i;
    }

    renderDepthMmBruteForceReference(cfg, origin_pose, scene, ref_mm);
    rc.renderDepthMm(origin_pose, scene, opt_mm);
    EXPECT_EQ(opt_mm, ref_mm);
}

TEST(DepthCameraRaycasterTest, BitIdenticalStandardAndFisheyeLensModels)
{
    const auto scene = makeWarehouseScaleMixedScene(777u);
    std::mt19937 pose_rng(4242u);
    std::uniform_real_distribution<double> xy_dist(-6.0, 6.0);
    std::uniform_real_distribution<double> yaw_dist(-3.14159265358979323846, 3.14159265358979323846);

    for (CameraLensKind kind : {CameraLensKind::Standard, CameraLensKind::Fisheye})
    {
        DepthCameraConfig cfg = makeRig93D455Config();
        cfg.use_lens_model = true;
        cfg.noise_std_m = 0.005;
        cfg.lens = CameraLensConfig::fromPinholeFov(cfg.cols, cfg.rows, cfg.fov_h_rad, cfg.fov_v_rad);
        cfg.lens.kind = kind;
        if (kind == CameraLensKind::Standard)
            cfg.lens.standard_dist = {-0.18, 0.05, 0.001, -0.002, 0.0, 0.0, 0.0, 0.0};
        else
            cfg.lens.fisheye_k = {-0.04, 0.01, -0.002, 0.0};

        DepthCameraRaycaster rc;
        std::string err;
        ASSERT_TRUE(rc.configure(cfg, err)) << err;

        std::vector<uint16_t> ref_mm;
        std::vector<uint16_t> opt_mm;
        for (int i = 0; i < 20; ++i)
        {
            const DepthPose3 pose{{xy_dist(pose_rng), xy_dist(pose_rng), 0.4},
                                  DepthMat3::fromRpy(0.02, -0.03, yaw_dist(pose_rng))};
            std::mt19937 rng_ref(500u + static_cast<uint32_t>(i));
            std::mt19937 rng_opt(500u + static_cast<uint32_t>(i));
            renderDepthMmBruteForceReference(cfg, pose, scene, ref_mm, &rng_ref);
            rc.renderDepthMm(pose, scene, opt_mm, &rng_opt);
            EXPECT_EQ(opt_mm, ref_mm) << "lens mismatch kind=" << static_cast<int>(kind) << " i=" << i;
            EXPECT_EQ(rng_opt(), rng_ref());
        }
    }
}

}  // namespace
}  // namespace gazebo_sim
