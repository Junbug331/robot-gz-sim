#pragma once

// Standard ROS 2 Jazzy adapter for conventional ROS 2 stacks (Nav2, slam_toolbox, MoveIt 2).
// Bridges:
//   - /cmd_vel (geometry_msgs/Twist) -> Gazebo /gazebo_sim/wheel_cmd (PluginWheelCmdPacket)
//   - Gazebo /gazebo_sim/wheel_state (+ optional /gazebo_sim/arm_state)
//       -> /odom (nav_msgs/Odometry), /tf (odom -> base_link, optional), /joint_states
//   - /depth_{0,1}/image -> synchronized /depth_{0,1}/camera_info (sensor_msgs/CameraInfo)
//   - /arm_controller/joint_trajectory (trajectory_msgs/JointTrajectory) -> Gazebo /gazebo_sim/arm_cmd

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <gz/msgs/bytes.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/transport/Node.hh>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "gazebo_sim_policy/Ros2CameraAndArmPolicy.h"
#include "gazebo_sim_policy/Ros2DiffDriveAdapterPolicy.h"

namespace gazebo_sim_bridge
{

class Ros2StandardAdapterNode final : public rclcpp::Node
{
public:
    explicit Ros2StandardAdapterNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~Ros2StandardAdapterNode() override;

private:
    void           onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
    void           onGzWheelState(const gz::msgs::Bytes &msg);
    void           onGzArmState(const gz::msgs::Bytes &msg);
    void           onGzGripperState(const gz::msgs::Bytes &msg);
    void           onGzLiftState(const gz::msgs::Model &msg);
    void           onDepthImage(std::size_t idx, const sensor_msgs::msg::Image::SharedPtr msg);
    void           onArmTrajectory(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg);
    static int64_t steadyNowNs();

    gazebo_sim::Ros2DiffDriveKinematics kin_{};
    gazebo_sim::Ros2WheelOdomIntegrator odom_integrator_{};
    gazebo_sim::Ros2ArmTrajectoryConfig arm_traj_cfg_{};
    gazebo_sim::Ros2CameraInfoData      depth_info_templates_[2]{};
    uint32_t                            default_watchdog_ms_  = 400u;
    bool                                publish_tf_           = true;
    bool                                enable_arm_           = false;
    bool                                enable_gripper_       = false;
    bool                                has_depth_            = false;
    bool                                use_sim_time_clock_   = false;
    bool                                arm_enabled_sent_     = false;
    double                              gripper_joint_closed_ = -0.010;
    double                              gripper_joint_open_   = 0.019;
    std::vector<std::string>            gripper_joint_names_;
    std::string                         lift_joint_;
    std::string                         odom_frame_{"odom"};
    std::string                         base_frame_{"base_link"};
    std::string                         left_joint_{"left_wheel_joint"};
    std::string                         right_joint_{"right_wheel_joint"};
    std::string                         gz_wheel_state_topic_{"/gazebo_sim/wheel_state"};
    std::string                         gz_arm_state_topic_{"/gazebo_sim/arm_state"};
    std::string                         gz_gripper_state_topic_{"/gazebo_sim/gripper_state"};
    std::string                         gz_lift_state_topic_;

    std::atomic<bool>    shutting_down_{false};
    std::atomic<int64_t> latest_sim_ns_{0};
    std::mutex           state_mtx_;
    std::vector<double> last_arm_pos_;
    std::vector<double> last_arm_vel_;
    std::vector<double> last_arm_eff_;
    double              last_gripper_pos_  = 0.019;
    double              last_gripper_vel_  = 0.0;
    double              last_gripper_eff_  = 0.0;
    double              last_lift_pos_m_   = 0.0;
    double              last_lift_vel_mps_ = 0.0;

    gz::transport::Node            gz_node_;
    gz::transport::Node::Publisher gz_wheel_cmd_pub_;
    gz::transport::Node::Publisher gz_arm_cmd_pub_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr              cmd_vel_sub_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr  arm_traj_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr                depth_img_subs_[2];
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr                   odom_pub_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr                  tf_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr              joint_state_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr              depth_info_pubs_[2];
};

}  // namespace gazebo_sim_bridge
