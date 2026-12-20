#include "gzs1_zmq_helpers.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace
{

constexpr float kPi = 3.14159265358979323846f;

TEST(Gzs1Ros2AdapterHelpers, ToRosLaserScanUpsideDownCcwAndCwEmitAscendingPhysicalBearings)
{
    const auto stamp = gzs1_ros2_adapter::nsToStamp(1000000000LL);

    // 1. CCW upside-down scan (e.g. arm_amr): dev [-45, +225] deg -> phys [-225, +45] deg with reversed arrays.
    gazebo_sim_link::LidarScanMsg ccw{};
    ccw.angle_min_rad       = -kPi / 4.0f;
    ccw.angle_increment_rad = kPi / 2.0f;
    ccw.sweep_direction     = 1;
    ccw.range_min_m         = 0.05f;
    ccw.range_max_m         = 25.0f;
    ccw.ranges_m            = {1.0f, 2.0f, 3.0f, 4.0f};
    ccw.intensities         = {10.0f, 20.0f, 30.0f, 40.0f};

    const auto upright_msg = gzs1_ros2_adapter::toRosLaserScan(ccw, stamp, "lidar_0_link", false);
    EXPECT_NEAR(upright_msg.angle_min, -kPi / 4.0f, 1e-5f);
    EXPECT_NEAR(upright_msg.angle_increment, kPi / 2.0f, 1e-5f);
    EXPECT_NEAR(upright_msg.angle_max, 5.0f * kPi / 4.0f, 1e-5f);
    ASSERT_EQ(upright_msg.ranges.size(), 4u);
    EXPECT_FLOAT_EQ(upright_msg.ranges[0], 1.0f);
    EXPECT_FLOAT_EQ(upright_msg.intensities[0], 10.0f);

    const auto ccw_ud = gzs1_ros2_adapter::toRosLaserScan(ccw, stamp, "lidar_0_link", true);
    EXPECT_NEAR(ccw_ud.angle_min, -5.0f * kPi / 4.0f, 1e-5f);
    EXPECT_NEAR(ccw_ud.angle_increment, kPi / 2.0f, 1e-5f);
    EXPECT_NEAR(ccw_ud.angle_max, kPi / 4.0f, 1e-5f);
    ASSERT_EQ(ccw_ud.ranges.size(), 4u);
    EXPECT_FLOAT_EQ(ccw_ud.ranges[0], 4.0f);
    EXPECT_FLOAT_EQ(ccw_ud.ranges[3], 1.0f);
    EXPECT_FLOAT_EQ(ccw_ud.intensities[0], 40.0f);
    EXPECT_FLOAT_EQ(ccw_ud.intensities[3], 10.0f);

    // 2. CW upside-down scan (e.g. trolley_cart): dev [+180, +90, 0, -90] deg -> phys [-180, -90, 0, +90] deg,
    //    already ascending, so ranges keep their index order.
    gazebo_sim_link::LidarScanMsg cw{};
    cw.angle_min_rad       = kPi;
    cw.angle_increment_rad = kPi / 2.0f;
    cw.sweep_direction     = -1;
    cw.range_min_m         = 0.03f;
    cw.range_max_m         = 25.0f;
    cw.ranges_m            = {1.5f, 2.5f, 0.0f, 4.5f};
    cw.intensities         = {15.0f, 25.0f, 0.0f, 45.0f};

    const auto cw_ud = gzs1_ros2_adapter::toRosLaserScan(cw, stamp, "lidar_0_link", true);
    EXPECT_NEAR(cw_ud.angle_min, -kPi, 1e-5f);
    EXPECT_NEAR(cw_ud.angle_increment, kPi / 2.0f, 1e-5f);
    EXPECT_NEAR(cw_ud.angle_max, kPi / 2.0f, 1e-5f);
    ASSERT_EQ(cw_ud.ranges.size(), 4u);
    EXPECT_FLOAT_EQ(cw_ud.ranges[0], 1.5f);
    EXPECT_FLOAT_EQ(cw_ud.ranges[1], 2.5f);
    EXPECT_TRUE(std::isinf(cw_ud.ranges[2]));
    EXPECT_FLOAT_EQ(cw_ud.ranges[3], 4.5f);
    EXPECT_FLOAT_EQ(cw_ud.intensities[0], 15.0f);
    EXPECT_FLOAT_EQ(cw_ud.intensities[3], 45.0f);
}

TEST(Gzs1Ros2AdapterHelpers, AnalyticDepthTemplateUsesOpticalFrameAndHalfPixelCenter)
{
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    const auto lens = gazebo_sim::makeAnalyticDepthPinholeLens(64u, 48u, 75.0 * kDeg, 62.0 * kDeg);
    gazebo_sim::Ros2CameraInfoData tmpl{};
    std::string                    why;
    ASSERT_TRUE(gazebo_sim::buildRos2CameraInfoFromLens(lens, "front_d455_depth_optical_frame", tmpl, why)) << why;

    gazebo_sim_link::DepthFrameMsg depth{};
    depth.width       = 64u;
    depth.height      = 48u;
    depth.encoding_id = gazebo_sim_link::kDepthEncoding16UC1Mm;
    depth.data_mm.assign(64u * 48u, 1500u);

    sensor_msgs::msg::Image      img;
    sensor_msgs::msg::CameraInfo info;
    gzs1_ros2_adapter::toRosDepthMessages(depth, tmpl, gzs1_ros2_adapter::nsToStamp(2000000000LL), img, info);
    EXPECT_EQ(img.header.frame_id, "front_d455_depth_optical_frame");
    EXPECT_EQ(info.header.frame_id, "front_d455_depth_optical_frame");
    EXPECT_NEAR(info.k[2], 31.5, 1e-9);
    EXPECT_NEAR(info.k[5], 23.5, 1e-9);
    EXPECT_NEAR(info.p[2], 31.5, 1e-9);
    EXPECT_NEAR(info.p[6], 23.5, 1e-9);
}

}  // namespace
