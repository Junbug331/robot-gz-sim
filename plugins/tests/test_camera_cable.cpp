#include "gazebo_sim_policy/CameraCableGeometry.h"

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(CameraCableGeometryTest, LooseCablePreservesLengthsFloorClearanceChassisKeepoutAndCrossesLidarPlane)
{
    LooseCableParams params{};
    params.num_segments = 8;
    params.seg_length_m = 0.115;

    const CableVec3 p_anchor{-0.195, 0.105, 0.065};
    const CableVec3 g_dir{0.0, 0.0, -1.0};

    // Representative arm postures: folded upright, forward reach (f_16), down-left reach (f_41.5).
    const std::vector<CableVec3> cam_ports = {
        {-0.120, 0.110, 0.440},
        {0.050, 0.120, 0.360},
        {0.080, 0.180, 0.280},
    };

    std::vector<CableVec3> nodes;
    for (const auto &p_cam : cam_ports)
    {
        solveLooseCableNodes(p_anchor, p_cam, {0.0, 0.3, 0.95}, 0.0, g_dir, params, nodes);
        ASSERT_EQ(nodes.size(), static_cast<std::size_t>(params.num_segments + 1));

        // Anchor stays pinned; segment lengths stay exact.
        EXPECT_NEAR(cableNorm(nodes.front() - p_anchor), 0.0, 1e-9);
        for (int i = 0; i < params.num_segments; ++i)
        {
            const double len = cableNorm(nodes[static_cast<std::size_t>(i + 1)] - nodes[static_cast<std::size_t>(i)]);
            EXPECT_NEAR(len, params.seg_length_m, 1e-5);
        }

        // Upper end reaches close to the camera port (cable length 0.92 m > distance).
        EXPECT_LT(cableNorm(nodes.back() - p_cam), 0.03);

        // No interior node penetrates floor or solid chassis box, and cable crosses z = 0.166 m LiDAR plane.
        bool crosses_lidar_plane = false;
        for (std::size_t i = 1; i + 1 < nodes.size(); ++i)
        {
            EXPECT_GE(nodes[i].z, params.floor_clearance_m - 0.015);
            EXPECT_FALSE(pointInsideChassisBox(nodes[i], params.chassis));
        }
        for (std::size_t i = 0; i + 1 < nodes.size(); ++i)
        {
            const double z0 = nodes[i].z;
            const double z1 = nodes[i + 1].z;
            if ((z0 <= 0.166 && z1 >= 0.166) || (z0 >= 0.166 && z1 <= 0.166))
            {
                const double t = (std::abs(z1 - z0) > 1e-9) ? ((0.166 - z0) / (z1 - z0)) : 0.5;
                const CableVec3 hit = nodes[i] + (nodes[i + 1] - nodes[i]) * t;
                // Cable hangs on the left (+Y) side outside the chassis where TiM571 sees it.
                if (hit.y > 0.13) crosses_lidar_plane = true;
            }
        }
        EXPECT_TRUE(crosses_lidar_plane);
    }
}

TEST(CameraCableGeometryTest, ChainGimbalAnglesInvertExactlyAcross3DConfigurations)
{
    const CableVec3 anchor{-0.195, 0.105, 0.065};
    const double seg_len = 0.115;

    // Include steep vertical segments, left/right swings, and sharp bends.
    const std::vector<CableVec3> dirs = {
        {0.0, 1.0, 0.0},
        {0.5, 0.5, -0.707},
        {0.0, 0.0, -1.0},
        {1.0, 0.0, 0.0},
        {0.0, 0.0, 1.0},
        {-0.4, 0.3, 0.866},
        {0.2, -0.8, 0.56},
        {-0.7, -0.2, -0.68},
    };
    std::vector<CableVec3> nodes;
    nodes.push_back(anchor);
    for (const auto &d : dirs)
    {
        nodes.push_back(nodes.back() + cableNormalized(d) * seg_len);
    }

    std::vector<GimbalAngle> angles;
    solveChainGimbalAngles(nodes, angles);
    ASSERT_EQ(angles.size(), dirs.size());

    const auto fk = forwardChainNodes(anchor, seg_len, angles);
    ASSERT_EQ(fk.size(), nodes.size());
    for (std::size_t i = 0; i < nodes.size(); ++i)
    {
        EXPECT_LT(cableNorm(fk[i] - nodes[i]), 1e-6) << "mismatch at node " << i;
    }
}

TEST(CameraCableGeometryTest, HandlesNanInputsAndLargeTeleportReinitSafely)
{
    LooseCableParams params{};
    std::vector<CableVec3> nodes;
    const CableVec3 anchor{-0.195, 0.105, 0.065};
    solveLooseCableNodes(anchor, {0.0, 0.12, 0.40}, {0.0, 0.0, 1.0}, 0.0, {0.0, 0.0, -1.0}, params, nodes);
    ASSERT_EQ(nodes.size(), 9u);

    // NaN input must not corrupt existing valid nodes.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    solveLooseCableNodes(anchor, {nan, 0.12, 0.40}, {0.0, 0.0, 1.0}, 0.0, {0.0, 0.0, -1.0}, params, nodes);
    for (const auto &pt : nodes) EXPECT_TRUE(cableIsFinite(pt));

    // Large teleport (> 0.30 m) cleanly re-initializes and stays finite and taut/valid.
    solveLooseCableNodes(anchor, {0.25, 0.25, 0.45}, {0.0, 1.0, 0.0}, 0.0, {0.0, 0.0, -1.0}, params, nodes);
    for (const auto &pt : nodes) EXPECT_TRUE(cableIsFinite(pt));
    EXPECT_LT(cableNorm(nodes.back() - CableVec3{0.25, 0.25, 0.45}), 0.04);
}

TEST(CameraCableGeometryTest, TetherForceIsZeroInsideSlackBoundedOutsideAndPushesLeftOutOfChassis)
{
    CableTetherParams tp{};
    const CableVec3 anchor{-0.195, 0.105, 0.065};
    const CableVec3 base_y{0.0, 1.0, 0.0};

    // Inside slack and outside chassis -> exact zero force.
    const CableVec3 f_slack = computeCableTetherForce(
        {-0.10, 0.20, 0.01}, {0.0, 0.0, 0.0}, anchor, {-0.10, 0.20, 0.01}, base_y, tp);
    EXPECT_NEAR(cableNorm(f_slack), 0.0, 1e-9);

    // Far beyond slack -> pulled toward anchor and capped at max_force_n.
    const CableVec3 f_far = computeCableTetherForce(
        {0.80, 0.20, 0.01}, {0.0, 0.0, 0.0}, anchor, {0.80, 0.20, 0.01}, base_y, tp);
    EXPECT_LT(f_far.x, 0.0);
    EXPECT_LE(cableNorm(f_far), tp.max_force_n + 1e-6);

    // Inside chassis -> pushed outward along +Y.
    const CableVec3 f_in = computeCableTetherForce(
        {-0.05, 0.05, 0.05}, {0.0, 0.0, 0.0}, anchor, {-0.05, 0.05, 0.05}, base_y, tp);
    EXPECT_GT(f_in.y, 0.05);
    EXPECT_LE(cableNorm(f_in), tp.max_force_n + tp.keepout_force_n + 1e-6);

    // Non-finite input -> safe zero force.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const CableVec3 f_nan = computeCableTetherForce(
        {nan, 0.20, 0.01}, {0.0, 0.0, 0.0}, anchor, {-0.10, 0.20, 0.01}, base_y, tp);
    EXPECT_NEAR(cableNorm(f_nan), 0.0, 1e-9);
}

}  // namespace
}  // namespace gazebo_sim
