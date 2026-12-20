#include "gazebo_sim_policy/PrimitiveRaycaster.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <random>
#include <vector>

#include <gtest/gtest.h>

namespace
{

constexpr double kPi = 3.14159265358979323846;

gazebo_sim::RayQuat quatFromRpy(double roll, double pitch, double yaw)
{
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);
    return {
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    };
}

std::vector<gazebo_sim::RayCollider> buildSingleRobotRoomScene()
{
    std::vector<gazebo_sim::RayCollider> cols;
    const gazebo_sim::RayQuat            id{0.0, 0.0, 0.0, 1.0};
    // 10m x 10m calibration room walls + asymmetric pillar + rotated box + sphere + overhead beam.
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {5.0, 0.0, 1.25}, id, {0.1, 5.1, 1.25}));
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {-5.0, 0.0, 1.25}, id, {0.1, 5.1, 1.25}));
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {0.0, 5.0, 1.25}, id, {5.1, 0.1, 1.25}));
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {0.0, -5.0, 1.25}, id, {5.1, 0.1, 1.25}));
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Cylinder, {4.2, 4.1, 0.8}, id, {0.18, 0.8, 0.0}));
    cols.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Box, {1.8, -1.2, 0.35}, quatFromRpy(0.15, -0.1, 0.72), {0.4, 0.25, 0.35}));
    cols.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Cylinder, {-2.1, 1.4, 0.25}, quatFromRpy(0.35, 0.22, -0.5), {0.22, 0.6, 0.0}));
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Sphere, {0.5, 2.3, 0.18}, id, {0.18, 0.0, 0.0}));
    // Overhead beam above scan plane (culled by Z-band).
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {0.0, 0.0, 3.2}, id, {4.0, 0.3, 0.2}));
    return cols;
}

std::vector<gazebo_sim::RayCollider> buildFleetWarehouseScene(std::size_t n_robots)
{
    std::vector<gazebo_sim::RayCollider> cols;
    std::mt19937                         rng(20261211u);
    std::uniform_real_distribution<double> yaw_d(-kPi, kPi);
    std::uniform_real_distribution<double> tilt_d(-0.35, 0.35);

    const gazebo_sim::RayQuat id{0.0, 0.0, 0.0, 1.0};
    // 34m x 24m warehouse perimeter.
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {17.1, 0.0, 2.25}, id, {0.1, 12.2, 2.25}));
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {-17.1, 0.0, 2.25}, id, {0.1, 12.2, 2.25}));
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {0.0, 12.1, 2.25}, id, {17.2, 0.1, 2.25}));
    cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {0.0, -12.1, 2.25}, id, {17.2, 0.1, 2.25}));

    // 230 static warehouse rack uprights, shelves (multiple Z levels), pallets, and cylinders.
    for (int i = 0; i < 230; ++i)
    {
        const double x = -14.0 + (i % 23) * 1.25;
        const double y = (i / 23 < 5) ? (-9.5 + (i / 23) * 1.4) : (2.5 + ((i / 23) - 5) * 1.4);
        const double z = (i % 3 == 0) ? 0.45 : ((i % 3 == 1) ? 1.85 : 3.10);
        if (i % 7 == 0)
        {
            cols.push_back(gazebo_sim::makeRayCollider(
                gazebo_sim::RayPrimitiveKind::Cylinder, {x, y, z}, quatFromRpy(tilt_d(rng), tilt_d(rng), yaw_d(rng)),
                {0.16, 0.45, 0.0}));
        }
        else if (i % 11 == 0)
        {
            cols.push_back(gazebo_sim::makeRayCollider(
                gazebo_sim::RayPrimitiveKind::Sphere, {x, y, z}, id, {0.22, 0.0, 0.0}));
        }
        else
        {
            cols.push_back(gazebo_sim::makeRayCollider(
                gazebo_sim::RayPrimitiveKind::Box, {x, y, z}, quatFromRpy(0.0, 0.0, yaw_d(rng)),
                {0.35, 0.28, 0.35}));
        }
    }

    // Other fleet robots along the central convoy aisle (deck box + handle box + 2 wheel spheres + 4 caster spheres).
    for (std::size_t r = 1; r < n_robots; ++r)
    {
        const double rx  = 7.0 - 2.0 * static_cast<double>(r);
        const double ry  = (r % 2 == 0) ? 0.0 : 0.15;
        const auto   rot = quatFromRpy(0.0, 0.0, 0.04 * static_cast<double>(r));
        cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {rx, ry, 0.1505}, rot, {0.375, 0.225, 0.0205}));
        cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Box, {rx + 0.352, ry, 0.460}, rot, {0.025, 0.2075, 0.288}));
        cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Sphere, {rx, ry + 0.142, 0.0855}, id, {0.0855, 0.0, 0.0}));
        cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Sphere, {rx, ry - 0.142, 0.0855}, id, {0.0855, 0.0, 0.0}));
        cols.push_back(gazebo_sim::makeRayCollider(gazebo_sim::RayPrimitiveKind::Sphere, {rx + 0.302, ry + 0.170, 0.045}, id, {0.045, 0.0, 0.0}));
    }
    return cols;
}

void verifyByteIdenticalScan(const std::vector<gazebo_sim::RayCollider> &scene,
                             const gazebo_sim::RayVec3 &origin,
                             const gazebo_sim::RayQuat &sensor_rot,
                             uint32_t num_beams,
                             double min_range_m,
                             double max_range_m)
{
    const gazebo_sim::RayVec3 c0            = gazebo_sim::rayRotateVec(sensor_rot, {1.0, 0.0, 0.0});
    const gazebo_sim::RayVec3 c1            = gazebo_sim::rayRotateVec(sensor_rot, {0.0, 1.0, 0.0});
    const double              max_abs_dir_z = std::hypot(c0.z, c1.z);

    std::vector<gazebo_sim::RayCollider> z_filtered;
    z_filtered.reserve(scene.size());
    gazebo_sim::filterCollidersByZBand(scene, origin.z, max_abs_dir_z, max_range_m, z_filtered);

    // Split scene into static (first 80%) + dynamic (last 20%) and build RayGrid2D on static subset.
    const std::size_t split = (scene.size() * 4u) / 5u;
    std::vector<gazebo_sim::RayCollider> static_part(scene.begin(), scene.begin() + static_cast<std::ptrdiff_t>(split));
    std::vector<gazebo_sim::RayCollider> dynamic_part(scene.begin() + static_cast<std::ptrdiff_t>(split), scene.end());
    gazebo_sim::RayGrid2D grid;
    grid.build(static_part, 2.0);

    std::vector<float> brute_ranges(num_beams, 0.0f);
    std::vector<float> culled_full_ranges(num_beams, 0.0f);
    std::vector<float> culled_z_ranges(num_beams, 0.0f);
    std::vector<float> grid_ranges(num_beams, 0.0f);
    std::vector<float> fast_shared_ranges(num_beams, 0.0f);
    std::vector<float> fast_moving_ranges(num_beams, 0.0f);
    std::size_t        nonzero_hits = 0;

    const double z_tol = max_range_m * std::max(0.0, max_abs_dir_z) + 0.01;
    gazebo_sim::RayGrid2DScratch fast_scratch;
    grid.prepareSliceScratch(origin.z - z_tol, origin.z + z_tol, fast_scratch);
    double max_abs_diff_shared = 0.0;
    double max_abs_diff_moving = 0.0;

    for (uint32_t i = 0; i < num_beams; ++i)
    {
        const double              bearing       = -kPi + (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(num_beams);
        const gazebo_sim::RayVec3 lidar_dir_vec = {std::cos(bearing), std::sin(bearing), 0.0};
        const gazebo_sim::RayVec3 world_dir_vec = gazebo_sim::rayRotateVec(sensor_rot, lidar_dir_vec);

        const double r_brute       = gazebo_sim::castRayBruteForce(origin, world_dir_vec, min_range_m, max_range_m, scene);
        const double r_full        = gazebo_sim::castRayCulled(origin, world_dir_vec, min_range_m, max_range_m, scene);
        const double r_z           = gazebo_sim::castRayCulled(origin, world_dir_vec, min_range_m, max_range_m, z_filtered);
        const double r_grid        = grid.castRay(origin, world_dir_vec, min_range_m, max_range_m, dynamic_part);
        const double r_fast_shared = grid.castRayFast(origin, world_dir_vec, min_range_m, max_range_m, dynamic_part, 0u, true, fast_scratch);
        const double r_fast_moving = grid.castRayFast(origin, world_dir_vec, min_range_m, max_range_m, dynamic_part, 0u, false, fast_scratch);

        ASSERT_EQ(std::memcmp(&r_brute, &r_full, sizeof(double)), 0)
            << "double mismatch (full) beam=" << i << " brute=" << r_brute << " culled=" << r_full;
        ASSERT_EQ(std::memcmp(&r_brute, &r_z, sizeof(double)), 0)
            << "double mismatch (z-band) beam=" << i << " brute=" << r_brute << " culled_z=" << r_z;
        ASSERT_EQ(std::memcmp(&r_brute, &r_grid, sizeof(double)), 0)
            << "double mismatch (grid2d) beam=" << i << " brute=" << r_brute << " grid=" << r_grid;
        ASSERT_EQ(std::memcmp(&r_brute, &r_fast_shared, sizeof(double)), 0)
            << "double mismatch (grid2d fast shared) beam=" << i << " brute=" << r_brute << " fast=" << r_fast_shared;
        ASSERT_EQ(std::memcmp(&r_brute, &r_fast_moving, sizeof(double)), 0)
            << "double mismatch (grid2d fast moving) beam=" << i << " brute=" << r_brute << " fast=" << r_fast_moving;

        max_abs_diff_shared = std::max(max_abs_diff_shared, std::abs(r_brute - r_fast_shared));
        max_abs_diff_moving = std::max(max_abs_diff_moving, std::abs(r_brute - r_fast_moving));

        brute_ranges[i]       = static_cast<float>(r_brute);
        culled_full_ranges[i] = static_cast<float>(r_full);
        culled_z_ranges[i]    = static_cast<float>(r_z);
        grid_ranges[i]        = static_cast<float>(r_grid);
        fast_shared_ranges[i] = static_cast<float>(r_fast_shared);
        fast_moving_ranges[i] = static_cast<float>(r_fast_moving);
        if (r_brute > 0.0) ++nonzero_hits;
    }

    EXPECT_GT(nonzero_hits, num_beams / 2u);
    EXPECT_DOUBLE_EQ(max_abs_diff_shared, 0.0);
    EXPECT_DOUBLE_EQ(max_abs_diff_moving, 0.0);
    EXPECT_EQ(std::memcmp(brute_ranges.data(), culled_full_ranges.data(), num_beams * sizeof(float)), 0);
    EXPECT_EQ(std::memcmp(brute_ranges.data(), culled_z_ranges.data(), num_beams * sizeof(float)), 0);
    EXPECT_EQ(std::memcmp(brute_ranges.data(), grid_ranges.data(), num_beams * sizeof(float)), 0);
    EXPECT_EQ(std::memcmp(brute_ranges.data(), fast_shared_ranges.data(), num_beams * sizeof(float)), 0);
    EXPECT_EQ(std::memcmp(brute_ranges.data(), fast_moving_ranges.data(), num_beams * sizeof(float)), 0);
}

TEST(PrimitiveRaycasterParity, SingleRobotRoomSceneIsByteIdenticalLevelAndTilted)
{
    const auto scene = buildSingleRobotRoomScene();
    verifyByteIdenticalScan(scene, {0.415885, 0.001126, 0.135}, quatFromRpy(0.0, 0.0, -1.586029), 2160u, 0.03, 25.0);
    // Also check tilted LiDAR orientation (nonzero roll/pitch).
    verifyByteIdenticalScan(scene, {-0.3, 0.2, 0.211}, quatFromRpy(0.05, -0.04, 0.78), 811u, 0.05, 25.0);
}

TEST(PrimitiveRaycasterParity, FleetWarehouseSceneIsByteIdenticalAndZBandCullsUpperShelves)
{
    const auto scene = buildFleetWarehouseScene(8u);
    ASSERT_GT(scene.size(), 250u);

    const gazebo_sim::RayVec3 origin{7.415885, 0.001126, 0.135};
    const gazebo_sim::RayQuat rot = quatFromRpy(0.0, 0.0, -1.586029);

    std::vector<gazebo_sim::RayCollider> z_filtered;
    gazebo_sim::filterCollidersByZBand(scene, origin.z, 0.0, 25.0, z_filtered);
    // Upper shelves at z=1.85m and z=3.10m must be culled by Z-band while keeping all scan-plane hits.
    EXPECT_LT(z_filtered.size(), scene.size() / 2u);

    verifyByteIdenticalScan(scene, origin, rot, 2160u, 0.03, 25.0);
    // Second vantage point inside convoy aisle (dual_lidar_amr height z=0.211m, yaw=-0.78).
    verifyByteIdenticalScan(scene, {1.3676, 0.2719, 0.211}, quatFromRpy(0.0, 0.0, -0.780788), 811u, 0.05, 25.0);

    // Owner-ID self-filter parity: tagged colliders ignored via ignore_owner_id match brute-force without them.
    auto tagged_scene = scene;
    std::vector<gazebo_sim::RayCollider> without_self;
    for (std::size_t idx = 0; idx < tagged_scene.size(); ++idx)
    {
        tagged_scene[idx].owner_id = (idx % 13u == 0u) ? 777u : 1u;
        if (tagged_scene[idx].owner_id != 777u) without_self.push_back(tagged_scene[idx]);
    }
    gazebo_sim::RayGrid2D tagged_grid;
    tagged_grid.build(tagged_scene, 2.0);
    const std::vector<gazebo_sim::RayCollider> empty_dyn;
    for (uint32_t i = 0; i < 360u; ++i)
    {
        const double              b   = -kPi + (2.0 * kPi * static_cast<double>(i)) / 360.0;
        const gazebo_sim::RayVec3 dir = {std::cos(b), std::sin(b), 0.0};
        const double              r0  = gazebo_sim::castRayBruteForce(origin, dir, 0.05, 25.0, without_self);
        const double              r1  = tagged_grid.castRay(origin, dir, 0.05, 25.0, empty_dyn, 777u);
        ASSERT_EQ(std::memcmp(&r0, &r1, sizeof(double)), 0) << "ignore_owner_id mismatch beam=" << i;
    }
}

TEST(PrimitiveRaycasterParity, FastGridIsBitIdenticalAndBenchmarkedAgainstBaseline)
{
    const auto scene = buildFleetWarehouseScene(8u);
    const std::size_t split = (scene.size() * 4u) / 5u;
    std::vector<gazebo_sim::RayCollider> static_part(scene.begin(), scene.begin() + static_cast<std::ptrdiff_t>(split));
    std::vector<gazebo_sim::RayCollider> dynamic_part(scene.begin() + static_cast<std::ptrdiff_t>(split), scene.end());
    gazebo_sim::RayGrid2D grid;
    grid.build(static_part, 2.0);

    const gazebo_sim::RayVec3 world_origin_pt{1.3676, 0.2719, 0.211};
    const gazebo_sim::RayQuat world_q_lidar = quatFromRpy(0.0, 0.0, -0.780788);
    constexpr uint32_t        kBeams        = 811u;
    std::vector<gazebo_sim::RayVec3> world_dirs(kBeams);
    for (uint32_t i = 0; i < kBeams; ++i)
    {
        const double              bearing       = -kPi + (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(kBeams);
        const gazebo_sim::RayVec3 lidar_dir_vec = {std::cos(bearing), std::sin(bearing), 0.0};
        world_dirs[i]                           = gazebo_sim::rayRotateVec(world_q_lidar, lidar_dir_vec);
    }

    gazebo_sim::RayGrid2DScratch scratch;
    grid.prepareSliceScratch(world_origin_pt.z - 0.01, world_origin_pt.z + 0.01, scratch);
    grid.prepareDynamicScratch(dynamic_part, 0u, scratch);

    std::vector<double> baseline_out(kBeams, 0.0);
    std::vector<double> fast_out(kBeams, 0.0);
    double              max_abs_diff = 0.0;
    for (uint32_t i = 0; i < kBeams; ++i)
    {
        baseline_out[i] = grid.castRay(world_origin_pt, world_dirs[i], 0.05, 25.0, dynamic_part);
        fast_out[i]     = grid.castRayFast(world_origin_pt, world_dirs[i], 0.05, 25.0, dynamic_part, 0u, true, scratch);
        max_abs_diff    = std::max(max_abs_diff, std::abs(baseline_out[i] - fast_out[i]));
        ASSERT_EQ(std::memcmp(&baseline_out[i], &fast_out[i], sizeof(double)), 0) << "beam=" << i;
    }
    EXPECT_DOUBLE_EQ(max_abs_diff, 0.0);

    constexpr int kIters = 100;
    volatile double sink = 0.0;
    const auto t_bf0 = std::chrono::steady_clock::now();
    for (int it = 0; it < 20; ++it)
    {
        double acc = 0.0;
        for (uint32_t i = 0; i < kBeams; ++i)
        {
            acc += gazebo_sim::castRayBruteForce(world_origin_pt, world_dirs[i], 0.05, 25.0, scene);
        }
        sink = acc;
    }
    const auto t_bf1 = std::chrono::steady_clock::now();
    const auto t0 = std::chrono::steady_clock::now();
    for (int it = 0; it < kIters; ++it)
    {
        double acc = 0.0;
        for (uint32_t i = 0; i < kBeams; ++i)
        {
            acc += grid.castRay(world_origin_pt, world_dirs[i], 0.05, 25.0, dynamic_part);
        }
        sink = acc;
    }
    const auto t1 = std::chrono::steady_clock::now();
    for (int it = 0; it < kIters; ++it)
    {
        grid.prepareSliceScratch(world_origin_pt.z - 0.01, world_origin_pt.z + 0.01, scratch);
        grid.prepareDynamicScratch(dynamic_part, 0u, scratch);
        double acc = 0.0;
        for (uint32_t i = 0; i < kBeams; ++i)
        {
            acc += grid.castRayFast(world_origin_pt, world_dirs[i], 0.05, 25.0, dynamic_part, 0u, true, scratch);
        }
        sink = acc;
    }
    const auto t2 = std::chrono::steady_clock::now();
    const double brute_us = std::chrono::duration<double, std::micro>(t_bf1 - t_bf0).count() / 20.0;
    const double base_us  = std::chrono::duration<double, std::micro>(t1 - t0).count() / kIters;
    const double fast_us  = std::chrono::duration<double, std::micro>(t2 - t1).count() / kIters;
    std::cout << "[BENCH] RayGrid2D 811-beam warehouse scan: brute=" << brute_us
              << " us/scan, grid_baseline=" << base_us << " us/scan, grid_fast=" << fast_us
              << " us/scan, speedup_vs_grid=" << (base_us / std::max(fast_us, 1e-6))
              << "x, speedup_vs_brute=" << (brute_us / std::max(fast_us, 1e-6))
              << "x, max_abs_diff=" << max_abs_diff << std::endl;
    (void)sink;
}

TEST(PrimitiveRaycasterParity, AnalyticSurfaceNormalsAndCosIncidenceMatchExactGeometryAndPreserveParity)
{
    const gazebo_sim::RayQuat id_q{0.0, 0.0, 0.0, 1.0};
    // 1. Axis-aligned wall perpendicular to +X ray: cos_incidence = 1.0, world_normal_vec = (-1, 0, 0).
    std::vector<gazebo_sim::RayCollider> scene;
    scene.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Box, {3.0, 0.0, 0.2}, id_q, {0.1, 2.0, 1.0}));
    // 2. Oblique wall rotated so its inward-facing normal is 80 deg away from the incoming ray (+Y axis rotated by 10 deg).
    const double oblique_deg = 80.0;
    const double oblique_rad = oblique_deg * kPi / 180.0;
    scene.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Box, {0.0, 4.0, 0.2}, quatFromRpy(0.0, 0.0, oblique_rad), {0.05, 5.0, 1.0}));
    // 3. Vertical cylinder at (-2.0, 0.0) of radius 0.25 m.
    scene.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Cylinder, {-2.0, 0.0, 0.2}, id_q, {0.25, 0.5, 0.0}));

    gazebo_sim::RayGrid2D grid;
    grid.build(scene, 1.0);
    gazebo_sim::RayGrid2DScratch scratch;
    const gazebo_sim::RayVec3    world_origin_pt{0.0, 0.0, 0.2};
    grid.prepareSliceScratch(0.15, 0.25, scratch);
    const std::vector<gazebo_sim::RayCollider> empty_dyn;

    // Perpendicular box hit along +X.
    {
        const gazebo_sim::RayVec3 world_ray_dir{1.0, 0.0, 0.0};
        gazebo_sim::RayHitInfo    hit_fast{};
        gazebo_sim::RayHitInfo    hit_brute{};
        const double r_plain = grid.castRayFast(world_origin_pt, world_ray_dir, 0.05, 25.0, empty_dyn, 0u, true, scratch);
        const double r_fast  = grid.castRayFast(world_origin_pt, world_ray_dir, 0.05, 25.0, empty_dyn, 0u, true, scratch, &hit_fast);
        const double r_brute = gazebo_sim::castRayBruteForce(world_origin_pt, world_ray_dir, 0.05, 25.0, scene, &hit_brute);
        ASSERT_EQ(std::memcmp(&r_plain, &r_fast, sizeof(double)), 0);
        ASSERT_EQ(std::memcmp(&r_brute, &r_fast, sizeof(double)), 0);
        EXPECT_NEAR(r_fast, 2.9, 1e-9);
        EXPECT_TRUE(hit_fast.has_normal);
        EXPECT_NEAR(hit_fast.cos_incidence, 1.0, 1e-9);
        EXPECT_NEAR(hit_fast.world_normal_vec.x, -1.0, 1e-9);
        EXPECT_NEAR(hit_fast.world_normal_vec.y, 0.0, 1e-9);
        EXPECT_NEAR(hit_brute.cos_incidence, hit_fast.cos_incidence, 1e-12);
    }

    // Oblique 80 deg wall hit along +Y: box local X-face normal is rotated by +80 deg from +X -> (-cos(80), -sin(80))?
    // Actually box local X normal is (+cos(80), +sin(80)); ray along +Y has dot with (-cos(80), -sin(80)) = -sin(80).
    // Let's test explicit 80 deg incidence: ray along +X hitting a wall rotated by 80 deg around Z.
    {
        std::vector<gazebo_sim::RayCollider> oblique_scene;
        oblique_scene.push_back(gazebo_sim::makeRayCollider(
            gazebo_sim::RayPrimitiveKind::Box, {3.0, 0.0, 0.2}, quatFromRpy(0.0, 0.0, oblique_rad), {0.02, 4.0, 1.0}));
        gazebo_sim::RayGrid2D ob_grid;
        ob_grid.build(oblique_scene, 1.0);
        gazebo_sim::RayGrid2DScratch ob_scratch;
        ob_grid.prepareSliceScratch(0.15, 0.25, ob_scratch);
        gazebo_sim::RayHitInfo hit{};
        const double           r = ob_grid.castRayFast(
            world_origin_pt, {1.0, 0.0, 0.0}, 0.05, 25.0, empty_dyn, 0u, true, ob_scratch, &hit);
        ASSERT_GT(r, 2.5);
        EXPECT_TRUE(hit.has_normal);
        EXPECT_NEAR(hit.cos_incidence, std::cos(oblique_rad), 1e-6);
        const double n_norm = std::sqrt(hit.world_normal_vec.x * hit.world_normal_vec.x +
                                        hit.world_normal_vec.y * hit.world_normal_vec.y +
                                        hit.world_normal_vec.z * hit.world_normal_vec.z);
        EXPECT_NEAR(n_norm, 1.0, 1e-9);
    }

    // Off-center cylinder hit along -X (y_offset = 0.125 = R/2 => angle = 30 deg => cos_incidence = sqrt(3)/2).
    {
        const gazebo_sim::RayVec3 off_world_origin_pt{0.0, 0.125, 0.2};
        const gazebo_sim::RayVec3 world_ray_dir{-1.0, 0.0, 0.0};
        gazebo_sim::RayHitInfo    hit{};
        const double r = grid.castRayFast(off_world_origin_pt, world_ray_dir, 0.05, 25.0, empty_dyn, 0u, false, scratch, &hit);
        EXPECT_NEAR(r, 2.0 - 0.25 * std::sqrt(3.0) * 0.5, 1e-6);
        EXPECT_TRUE(hit.has_normal);
        EXPECT_NEAR(hit.cos_incidence, std::sqrt(3.0) * 0.5, 1e-6);
    }
}

TEST(PrimitiveRaycasterParity, ThinSixMmPoleBlinksRealisticallyWithBeamAngleJitter)
{
    // 6 mm diameter (3 mm radius) vertical pole at 2.0 m range.
    // Offset transversely by 3.2 mm from the nominal beam axis (just outside the 3 mm radius),
    // which is < 1 TiM571 angular step (0.333 deg => 11.6 mm spacing at 2 m).
    const gazebo_sim::RayQuat id_q{0.0, 0.0, 0.0, 1.0};
    std::vector<gazebo_sim::RayCollider> pole_scene;
    pole_scene.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Cylinder, {2.0, 0.0032, 0.2}, id_q, {0.003, 0.5, 0.0}));
    gazebo_sim::RayGrid2D pole_grid;
    pole_grid.build(pole_scene, 0.5);
    gazebo_sim::RayGrid2DScratch scratch;
    pole_grid.prepareSliceScratch(0.15, 0.25, scratch);
    const std::vector<gazebo_sim::RayCollider> empty_dyn;
    const gazebo_sim::RayVec3                  world_origin_pt{0.0, 0.0, 0.2};

    // Nominal (zero angular jitter): stays deterministically locked at 0% hits across all scans.
    int nominal_hits = 0;
    for (int scan = 0; scan < 500; ++scan)
    {
        const double r = pole_grid.castRayFast(
            world_origin_pt, {1.0, 0.0, 0.0}, 0.05, 25.0, empty_dyn, 0u, true, scratch);
        if (r > 0.0) ++nominal_hits;
    }
    EXPECT_EQ(nominal_hits, 0);

    // With realistic 0.05 deg (0.00087 rad) angular jitter: thin pole blinks intermittently across scans.
    constexpr double                 kJitterRad = 0.00087;
    std::mt19937                     rng(20261217u);
    std::normal_distribution<double> norm(0.0, 1.0);
    int                              jitter_hits = 0;
    constexpr int                    kScans      = 2000;
    for (int scan = 0; scan < kScans; ++scan)
    {
        const double              delta_yaw_rad = kJitterRad * norm(rng);
        const gazebo_sim::RayVec3 world_ray_dir{std::cos(delta_yaw_rad), std::sin(delta_yaw_rad), 0.0};
        const double              r = pole_grid.castRayFast(
            world_origin_pt, world_ray_dir, 0.05, 25.0, empty_dyn, 0u, true, scratch);
        if (r > 0.0) ++jitter_hits;
    }
    const double hit_prob = static_cast<double>(jitter_hits) / static_cast<double>(kScans);
    EXPECT_GT(hit_prob, 0.15);
    EXPECT_LT(hit_prob, 0.75);
}

TEST(PrimitiveRaycasterParity, PaddedZBandCacheReusesSliceAcrossJitterWithBitIdenticalRanges)
{
    const gazebo_sim::RayQuat            id_q{0.0, 0.0, 0.0, 1.0};
    std::vector<gazebo_sim::RayCollider> scene;
    // Place obstacles at various Z elevations (including one just outside the base Z band but inside the +50 mm pad).
    scene.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Box, {3.0, 0.0, 0.20}, id_q, {0.1, 2.0, 0.50}));
    scene.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Box, {2.0, 0.5, 0.30}, id_q, {0.1, 0.4, 0.03}));
    scene.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Cylinder, {2.5, -0.6, 0.18}, id_q, {0.15, 0.10, 0.0}));
    scene.push_back(gazebo_sim::makeRayCollider(
        gazebo_sim::RayPrimitiveKind::Box, {1.5, 0.0, 1.20}, id_q, {0.2, 1.0, 0.20}));

    gazebo_sim::RayGrid2D grid;
    grid.build(scene, 0.5);
    gazebo_sim::RayGrid2DScratch               scratch;
    const std::vector<gazebo_sim::RayCollider> empty_dyn;

    // Initial Z-band centered at z=0.20 m -> 1 rebuild.
    grid.prepareSliceScratch(0.18, 0.22, scratch);
    EXPECT_EQ(scratch.z_band_rebuilds, 1u);

    // 200 slices with +/-35 mm Z jitter stay strictly inside the +/-50 mm padded band -> 0 additional rebuilds!
    for (int step = 0; step < 200; ++step)
    {
        const double z_mid = 0.20 + 0.035 * std::sin(static_cast<double>(step) * 0.17);
        grid.prepareSliceScratch(z_mid - 0.01, z_mid + 0.01, scratch);
        EXPECT_EQ(scratch.z_band_rebuilds, 1u);

        for (int b = -20; b <= 20; b += 5)
        {
            const double              ang = static_cast<double>(b) * 0.04;
            const gazebo_sim::RayVec3 origin{0.0, 0.0, z_mid};
            const gazebo_sim::RayVec3 dir{std::cos(ang), std::sin(ang), 0.0};
            const double              r_fast  = grid.castRayFast(origin, dir, 0.05, 25.0, empty_dyn, 0u, true, scratch);
            const double              r_plain = grid.castRay(origin, dir, 0.05, 25.0, empty_dyn, 0u);
            ASSERT_EQ(std::memcmp(&r_fast, &r_plain, sizeof(double)), 0)
                << "bit-identity mismatch at step=" << step << " b=" << b;
        }
    }

    // Moving outside the +/-50 mm padded band triggers a rebuild and stays bit-identical.
    grid.prepareSliceScratch(1.10, 1.30, scratch);
    EXPECT_EQ(scratch.z_band_rebuilds, 2u);
    const double r_hi_fast =
        grid.castRayFast({0.0, 0.0, 1.20}, {1.0, 0.0, 0.0}, 0.05, 25.0, empty_dyn, 0u, true, scratch);
    const double r_hi_plain = grid.castRay({0.0, 0.0, 1.20}, {1.0, 0.0, 0.0}, 0.05, 25.0, empty_dyn, 0u);
    ASSERT_EQ(std::memcmp(&r_hi_fast, &r_hi_plain, sizeof(double)), 0);
    EXPECT_NEAR(r_hi_fast, 1.3, 1e-6);
}

}  // namespace
