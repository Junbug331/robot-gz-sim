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

}  // namespace
