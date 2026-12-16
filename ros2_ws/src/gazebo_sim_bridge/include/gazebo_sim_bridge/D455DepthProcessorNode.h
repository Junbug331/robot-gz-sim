#pragma once

#include "gazebo_sim_policy/StereoDepthNoiseModel.h"

#include <array>
#include <cstdint>
#include <mutex>
#include <random>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace gazebo_sim_bridge
{

class D455DepthProcessorNode final : public rclcpp::Node
{
public:
    explicit D455DepthProcessorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    uint32_t resolvedSeed() const { return rng_seed_; }

private:
    void onDepthInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
    void onColorInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
    void onColorImage(const sensor_msgs::msg::Image::SharedPtr msg);
    void onRawDepth(const sensor_msgs::msg::Image::SharedPtr msg);

    void publishPointCloud(const std_msgs::msg::Header &header,
                           const std::vector<gazebo_sim::StereoPointXYZRGB> &pts,
                           bool has_rgb);

    std::string ns_;
    std::string depth_optical_frame_;
    std::string color_optical_frame_;
    bool        enable_aligned_depth_ = false;
    bool        enable_pointcloud_    = false;
    bool        require_depth_info_ = false;
    bool        enable_color_         = false;

    gazebo_sim::StereoDepthNoiseConfig noise_cfg_{};
    std::array<double, 3>              color_opt_t_depth_opt_m_{-0.059, 0.0, 0.0};
    uint32_t                           rng_seed_ = 0u;
    std::mt19937                       rng_{};

    // Preallocated scratch and output buffers reused across frames to avoid per-frame heap churn.
    std::vector<float>                         raw_floats_buf_;
    std::vector<uint16_t>                      noisy_mm_buf_;
    sensor_msgs::msg::Image                    depth_out_msg_;
    std::vector<uint16_t>                      aligned_mm_buf_;
    sensor_msgs::msg::Image                    aligned_out_msg_;
    std::vector<uint8_t>                       color_rgb_scratch_;
    std::vector<gazebo_sim::StereoPointXYZRGB> pc_pts_buf_;
    sensor_msgs::msg::PointCloud2              pc_out_msg_;
    int                                        cached_pc_has_rgb_ = -1;

    std::mutex                             mtx_;
    bool                                   has_depth_info_ = false;
    bool                                   has_color_info_ = false;
    bool                                   has_color_img_  = false;
    sensor_msgs::msg::CameraInfo           depth_info_{};
    sensor_msgs::msg::CameraInfo           color_info_{};
    gazebo_sim::StereoPinholeIntrinsics    depth_intr_{};
    gazebo_sim::StereoPinholeIntrinsics    color_intr_{};
    std::vector<uint8_t>                   latest_color_rgb8_;

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr      raw_depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr raw_depth_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr      color_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_sub_;

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr       depth_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr  depth_info_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr       aligned_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr  aligned_info_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pc_pub_;
};

}  // namespace gazebo_sim_bridge
