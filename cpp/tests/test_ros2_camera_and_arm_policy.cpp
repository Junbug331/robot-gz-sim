#include "gazebo_sim_policy/Ros2CameraAndArmPolicy.h"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

TEST(Ros2CameraAndArmPolicyTest, PinholeFovProducesPlumbBobCameraInfo)
{
    const auto cfg = CameraLensConfig::fromPinholeFov(64u, 48u, 75.0 * kPi / 180.0, 62.0 * kPi / 180.0);
    Ros2CameraInfoData info{};
    std::string        why;
    ASSERT_TRUE(buildRos2CameraInfoFromLens(cfg, "front_depth_optical_frame", info, why)) << why;

    EXPECT_EQ(info.frame_id, "front_depth_optical_frame");
    EXPECT_EQ(info.width, 64u);
    EXPECT_EQ(info.height, 48u);
    EXPECT_EQ(info.distortion_model, "plumb_bob");
    ASSERT_EQ(info.d.size(), 5u);
    EXPECT_NEAR(info.k[0], cfg.fx, 1e-12);
    EXPECT_NEAR(info.k[2], 32.0, 1e-12);
    EXPECT_NEAR(info.k[4], cfg.fy, 1e-12);
    EXPECT_NEAR(info.k[5], 24.0, 1e-12);
    EXPECT_NEAR(info.k[8], 1.0, 1e-12);
    EXPECT_NEAR(info.r[0], 1.0, 1e-12);
    EXPECT_NEAR(info.r[4], 1.0, 1e-12);
    EXPECT_NEAR(info.r[8], 1.0, 1e-12);
    EXPECT_NEAR(info.p[0], cfg.fx, 1e-12);
    EXPECT_NEAR(info.p[2], 32.0, 1e-12);
    EXPECT_NEAR(info.p[5], cfg.fy, 1e-12);
    EXPECT_NEAR(info.p[6], 24.0, 1e-12);
    EXPECT_NEAR(info.p[10], 1.0, 1e-12);
}

TEST(Ros2CameraAndArmPolicyTest, RationalBrownConradyProducesEightCoeffCameraInfo)
{
    auto cfg             = CameraLensConfig::fromPinholeFov(640u, 480u, 1.2, 0.9);
    cfg.standard_dist    = {-0.12, 0.04, 0.001, -0.002, 0.01, 0.02, -0.005, 0.001};
    Ros2CameraInfoData info{};
    std::string        why;
    ASSERT_TRUE(buildRos2CameraInfoFromLens(cfg, "rgb_optical_frame", info, why)) << why;

    EXPECT_EQ(info.distortion_model, "rational_polynomial");
    ASSERT_EQ(info.d.size(), 8u);
    EXPECT_NEAR(info.d[5], 0.02, 1e-12);
    EXPECT_NEAR(info.d[7], 0.001, 1e-12);
}

TEST(Ros2CameraAndArmPolicyTest, FisheyeProducesEquidistantFourCoeffCameraInfo)
{
    CameraLensConfig cfg{};
    cfg.kind      = CameraLensKind::Fisheye;
    cfg.width     = 800u;
    cfg.height    = 800u;
    cfg.fx        = 280.0;
    cfg.fy        = 280.0;
    cfg.cx        = 400.0;
    cfg.cy        = 400.0;
    cfg.fisheye_k = {-0.03, 0.004, -0.0005, 0.0001};

    Ros2CameraInfoData info{};
    std::string        why;
    ASSERT_TRUE(buildRos2CameraInfoFromLens(cfg, "fisheye_optical_frame", info, why)) << why;

    EXPECT_EQ(info.distortion_model, "equidistant");
    ASSERT_EQ(info.d.size(), 4u);
    EXPECT_NEAR(info.d[0], -0.03, 1e-12);
    EXPECT_NEAR(info.d[3], 0.0001, 1e-12);
}

TEST(Ros2CameraAndArmPolicyTest, RejectsEmptyFrameOrInvalidLensConfig)
{
    auto               cfg = CameraLensConfig::fromPinholeFov(64u, 48u, 1.0, 0.8);
    Ros2CameraInfoData info{};
    std::string        why;
    EXPECT_FALSE(buildRos2CameraInfoFromLens(cfg, "", info, why));
    EXPECT_FALSE(why.empty());

    cfg.fx = -10.0;
    EXPECT_FALSE(buildRos2CameraInfoFromLens(cfg, "cam", info, why));
}

TEST(Ros2CameraAndArmPolicyTest, MoveItReorderedJointTrajectoryMapsAndPassesController)
{
    Ros2ArmTrajectoryConfig cfg{};
    // Permuted joint order as MoveIt 2 may emit.
    const std::vector<std::string> msg_names{"arm_j6", "arm_j2", "arm_j4", "arm_j1", "arm_j5", "arm_j3"};
    // Target canonical 6-DOF ready pose: {0.1, -0.6, 1.2, -0.6, 0.2, 0.0}.
    const std::vector<double> msg_pos{0.0, -0.6, -0.6, 0.1, 0.2, 1.2};
    const std::vector<double> cur_pos{0.0, -1.5707963, 0.0, -1.5707963, 0.0, 0.0};

    PluginArmCmdPacket pkt{};
    std::string        why;
    ASSERT_TRUE(buildArmMoveFromJointTrajectory(cfg, msg_names, msg_pos, cur_pos, 2.0, 1000000000LL, pkt, why))
        << why;

    EXPECT_EQ(pkt.kind, kPluginArmCmdMoveJoints);
    EXPECT_GT(pkt.scalar, 0.0);
    EXPECT_LE(pkt.scalar, 1.0);
    ASSERT_EQ(pkt.target_rad.size(), 6u);
    EXPECT_NEAR(pkt.target_rad[0], 0.1, 1e-12);
    EXPECT_NEAR(pkt.target_rad[1], -0.6, 1e-12);
    EXPECT_NEAR(pkt.target_rad[2], 1.2, 1e-12);
    EXPECT_NEAR(pkt.target_rad[3], -0.6, 1e-12);
    EXPECT_NEAR(pkt.target_rad[4], 0.2, 1e-12);
    EXPECT_NEAR(pkt.target_rad[5], 0.0, 1e-12);

    // Confirm ArmTrajectoryController accepts the generated packet cleanly.
    ArmControllerConfig ctrl_cfg{};
    ctrl_cfg.init_pos_rad  = cur_pos;
    ctrl_cfg.min_rad       = {-3.05, -4.62, -2.82, -4.62, -3.05, -3.05};
    ctrl_cfg.max_rad       = {3.05, 1.48, 2.82, 1.48, 3.05, 3.05};
    ctrl_cfg.max_vel_rad_s = {1.5, 1.5, 1.5, 1.5, 1.5, 1.5};
    ctrl_cfg.max_accel_rad_s2 = {3.0, 3.0, 3.0, 3.0, 3.0, 3.0};
    ArmTrajectoryController ctrl;
    ctrl.configure(ctrl_cfg);
    ASSERT_TRUE(ctrl.applyCommand(kPluginArmCmdEnable, 0.0, {}, cur_pos, why)) << why;
    ASSERT_TRUE(ctrl.applyCommand(pkt.kind, pkt.scalar, pkt.target_rad, cur_pos, why)) << why;
}

TEST(Ros2CameraAndArmPolicyTest, RejectsDuplicateUnknownJointsAndLowChassisIntrusion)
{
    Ros2ArmTrajectoryConfig cfg{};
    PluginArmCmdPacket      pkt{};
    std::string             why;

    // Duplicate joint name rejected.
    const std::vector<std::string> dup_names{"arm_j1", "arm_j1", "arm_j3", "arm_j4", "arm_j5", "arm_j6"};
    const std::vector<double>      zeros(6, 0.0);
    EXPECT_FALSE(buildArmMoveFromJointTrajectory(cfg, dup_names, zeros, zeros, 1.0, 1000LL, pkt, why));

    // Unknown joint name rejected.
    const std::vector<std::string> bad_names{"arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "wrist_99"};
    EXPECT_FALSE(buildArmMoveFromJointTrajectory(cfg, bad_names, zeros, zeros, 1.0, 1000LL, pkt, why));

    // Pose plunging flange below chassis deck clearance (min_flange_z_m = 0.30 m) rejected.
    const std::vector<std::string> valid_names{"arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"};
    const std::vector<double>      plunge{0.0, 1.45, 0.1, 0.0, 0.0, 0.0};
    EXPECT_FALSE(buildArmMoveFromJointTrajectory(cfg, valid_names, plunge, zeros, 1.0, 1000LL, pkt, why));
}

}  // namespace
}  // namespace gazebo_sim
