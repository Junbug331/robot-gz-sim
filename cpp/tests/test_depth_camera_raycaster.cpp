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
    return {{0.562, 0.059, 0.045}, DepthMat3::fromRpy(0.0, -1.9 * kDegToRad, 0.0)};
}

DepthPose3 backDepthMount()
{
    return {{-0.562, -0.059, 0.207}, DepthMat3::fromRpy(0.0, 0.5 * kDegToRad, 180.0 * kDegToRad)};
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

}  // namespace
}  // namespace gazebo_sim
