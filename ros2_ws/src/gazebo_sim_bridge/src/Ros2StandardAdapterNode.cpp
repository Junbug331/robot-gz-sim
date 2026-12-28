#include "gazebo_sim_bridge/Ros2StandardAdapterNode.h"
#include "gazebo_sim_policy/PluginWireCodec.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <stdexcept>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace gazebo_sim_bridge
{
namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

std::string prefixFrame(const std::string &prefix, const std::string &frame)
{
    if (prefix.empty() || frame.empty() || frame.rfind(prefix, 0) == 0) return frame;
    return prefix + frame;
}
}  // namespace

Ros2StandardAdapterNode::Ros2StandardAdapterNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("ros2_standard_adapter_node", options)
{
    kin_.wheel_radius_m        = declare_parameter<double>("wheel_radius_m", 0.08);
    kin_.wheel_separation_m    = declare_parameter<double>("wheel_separation_m", 0.50);
    kin_.max_wheel_speed_rad_s = declare_parameter<double>("max_wheel_speed_rad_s", 25.0);
    publish_tf_                = declare_parameter<bool>("publish_tf", true);
    odom_frame_                = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_                = declare_parameter<std::string>("base_frame", "base_link");
    left_joint_                = declare_parameter<std::string>("left_joint", "left_wheel_joint");
    right_joint_               = declare_parameter<std::string>("right_joint", "right_wheel_joint");
    enable_arm_                = declare_parameter<bool>("enable_arm", false);
    enable_gripper_            = declare_parameter<bool>("enable_gripper", false);
    has_depth_                 = declare_parameter<bool>("has_depth", false);
    use_sim_time_clock_        = declare_parameter<bool>("use_sim_time_clock", false);
    const int    raw_wd        = declare_parameter<int>("default_watchdog_ms", 400);
    const int    depth_w       = declare_parameter<int>("depth_width", 64);
    const int    depth_h       = declare_parameter<int>("depth_height", 48);
    const double depth_fov_h   = declare_parameter<double>("depth_fov_h_deg", 75.0);
    const double depth_fov_v   = declare_parameter<double>("depth_fov_v_deg", 62.0);
    const std::string depth0_frame =
        declare_parameter<std::string>("depth0_frame", "front_d455_depth_optical_frame");
    const std::string depth1_frame =
        declare_parameter<std::string>("depth1_frame", "back_d455_depth_optical_frame");

    const auto arm_names = declare_parameter<std::vector<std::string>>(
        "arm_joint_names", {"arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"});
    if (!arm_names.empty()) arm_traj_cfg_.expected_joint_names = arm_names;
    arm_traj_cfg_.max_joint_vel_rad_s = declare_parameter<double>("arm_max_joint_vel_rad_s", 1.5);
    arm_traj_cfg_.check_arm_clearance = declare_parameter<bool>("check_arm_clearance", true);

    rcl_interfaces::msg::ParameterDescriptor gripper_joints_desc;
    gripper_joints_desc.dynamic_typing = true;
    const auto gripper_joints_val = declare_parameter(
        "gripper_joint_names", rclcpp::ParameterValue(std::vector<std::string>{}), gripper_joints_desc);
    if (gripper_joints_val.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY)
    {
        gripper_joint_names_ = gripper_joints_val.get<std::vector<std::string>>();
    }
    gripper_joint_closed_ = declare_parameter<double>("gripper_joint_closed", -0.010);
    gripper_joint_open_   = declare_parameter<double>("gripper_joint_open", 0.019);
    last_gripper_pos_     = gripper_joint_open_;

    lift_joint_          = declare_parameter<std::string>("lift_joint", "");
    gz_lift_state_topic_ = declare_parameter<std::string>("gz_lift_state_topic", "");
    last_lift_pos_m_     = declare_parameter<double>("initial_lift_height_m", 0.0);

    std::string topic_prefix = declare_parameter<std::string>("topic_prefix", "");
    while (!topic_prefix.empty() && topic_prefix.back() == '/') topic_prefix.pop_back();
    if (!topic_prefix.empty() && topic_prefix.front() != '/') topic_prefix.insert(topic_prefix.begin(), '/');
    const auto scoped = [&](const std::string &legacy_root, const std::string &suffix) -> std::string {
        return topic_prefix.empty() ? (legacy_root + suffix) : (topic_prefix + suffix);
    };
    const std::string frame_prefix = declare_parameter<std::string>("frame_prefix", "");
    default_watchdog_ms_           = gazebo_sim::clampWatchdogMs(
                               0u, raw_wd > 0 ? static_cast<uint32_t>(raw_wd) : 400u)
                               .effective_ms;

    std::string why;
    if (!odom_integrator_.configure(kin_, why))
    {
        RCLCPP_FATAL(get_logger(), "[Ros2StandardAdapter] invalid kinematics: %s", why.c_str());
        throw std::invalid_argument("Ros2StandardAdapterNode: " + why);
    }

    // Create all publishers before any Gazebo or ROS 2 subscription callback can fire.
    odom_pub_               = create_publisher<nav_msgs::msg::Odometry>(scoped("", "/odom"), rclcpp::QoS(20));
    tf_pub_                 = create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(20));
    joint_state_pub_        = create_publisher<sensor_msgs::msg::JointState>(scoped("", "/joint_states"), rclcpp::QoS(20));
    gz_wheel_cmd_pub_       = gz_node_.Advertise<gz::msgs::Bytes>(scoped("/gazebo_sim", "/wheel_cmd"));
    gz_wheel_state_topic_   = scoped("/gazebo_sim", "/wheel_state");
    gz_arm_state_topic_     = scoped("/gazebo_sim", "/arm_state");
    gz_gripper_state_topic_ = scoped("/gazebo_sim", "/gripper_state");

    if (has_depth_)
    {
        const auto lens = gazebo_sim::makeAnalyticDepthPinholeLens(
            static_cast<uint32_t>(depth_w > 0 ? depth_w : 64),
            static_cast<uint32_t>(depth_h > 0 ? depth_h : 48),
            depth_fov_h * kDegToRad,
            depth_fov_v * kDegToRad);
        const std::string frames[2]      = {prefixFrame(frame_prefix, depth0_frame), prefixFrame(frame_prefix, depth1_frame)};
        const std::string info_topics[2] = {scoped("", "/depth_0/camera_info"), scoped("", "/depth_1/camera_info")};
        const std::string img_topics[2]  = {scoped("", "/depth_0/image"), scoped("", "/depth_1/image")};
        for (std::size_t i = 0; i < 2u; ++i)
        {
            if (!gazebo_sim::buildRos2CameraInfoFromLens(lens, frames[i], depth_info_templates_[i], why))
            {
                RCLCPP_FATAL(get_logger(), "[Ros2StandardAdapter] invalid depth camera info: %s", why.c_str());
                throw std::invalid_argument("Ros2StandardAdapterNode: " + why);
            }
            depth_info_pubs_[i] = create_publisher<sensor_msgs::msg::CameraInfo>(info_topics[i], rclcpp::QoS(10));
        }
        for (std::size_t i = 0; i < 2u; ++i)
        {
            depth_img_subs_[i] = create_subscription<sensor_msgs::msg::Image>(
                img_topics[i], rclcpp::QoS(10),
                [this, i](const sensor_msgs::msg::Image::SharedPtr msg) { onDepthImage(i, msg); });
        }
    }

    if (enable_arm_)
    {
        gz_arm_cmd_pub_ = gz_node_.Advertise<gz::msgs::Bytes>(scoped("/gazebo_sim", "/arm_cmd"));
        gz_node_.Subscribe(gz_arm_state_topic_, &Ros2StandardAdapterNode::onGzArmState, this);
        arm_traj_sub_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
            scoped("", "/arm_controller/joint_trajectory"), rclcpp::QoS(10),
            [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) { onArmTrajectory(msg); });
    }
    if (enable_gripper_)
    {
        gz_node_.Subscribe(gz_gripper_state_topic_, &Ros2StandardAdapterNode::onGzGripperState, this);
    }
    if (!lift_joint_.empty() && !gz_lift_state_topic_.empty())
    {
        gz_node_.Subscribe(gz_lift_state_topic_, &Ros2StandardAdapterNode::onGzLiftState, this);
    }

    gz_node_.Subscribe(gz_wheel_state_topic_, &Ros2StandardAdapterNode::onGzWheelState, this);
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        scoped("", "/cmd_vel"), rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) { onCmdVel(msg); });

    RCLCPP_INFO(get_logger(),
                "[Ros2StandardAdapter] r=%.4f sep=%.4f max_w=%.2f wd_ms=%u publish_tf=%d arm=%d(dof=%zu) "
                "gripper=%d(joints=%zu) lift='%s' depth=%d odom=%s base=%s",
                kin_.wheel_radius_m, kin_.wheel_separation_m, kin_.max_wheel_speed_rad_s, default_watchdog_ms_,
                publish_tf_ ? 1 : 0, enable_arm_ ? 1 : 0, arm_traj_cfg_.expected_joint_names.size(),
                enable_gripper_ ? 1 : 0, gripper_joint_names_.size(), lift_joint_.c_str(),
                has_depth_ ? 1 : 0, odom_frame_.c_str(), base_frame_.c_str());
}

Ros2StandardAdapterNode::~Ros2StandardAdapterNode()
{
    shutting_down_.store(true, std::memory_order_release);
    gz_node_.Unsubscribe(gz_wheel_state_topic_);
    gz_node_.Unsubscribe(gz_arm_state_topic_);
    gz_node_.Unsubscribe(gz_gripper_state_topic_);
    if (!gz_lift_state_topic_.empty()) gz_node_.Unsubscribe(gz_lift_state_topic_);
}

int64_t Ros2StandardAdapterNode::steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void Ros2StandardAdapterNode::onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok() || !msg) return;
    gazebo_sim::Ros2WheelSpeedCmd wheel_cmd{};
    std::string                   why;
    if (!gazebo_sim::twistToWheelSpeeds(kin_, msg->linear.x, msg->angular.z, wheel_cmd, why))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "[Ros2StandardAdapter] refused /cmd_vel: %s", why.c_str());
        return;
    }

    gazebo_sim::PluginWheelCmdPacket pkt{};
    pkt.enable_byte        = 1u;
    pkt.watchdog_ms        = default_watchdog_ms_;
    pkt.left_vel_rad_s     = wheel_cmd.left_vel_rad_s;
    pkt.right_vel_rad_s    = wheel_cmd.right_vel_rad_s;
    pkt.accel_limit_rad_s2 = 0.0;  // Use robot plugin default accel limit
    pkt.decel_limit_rad_s2 = 0.0;  // Use robot plugin default decel limit
    pkt.stamp_mono_ns      = use_sim_time_clock_ ? latest_sim_ns_.load(std::memory_order_acquire) : steadyNowNs();

    gz::msgs::Bytes out;
    out.set_data(gazebo_sim::encodePluginWheelCmd(pkt));
    gz_wheel_cmd_pub_.Publish(out);
}

void Ros2StandardAdapterNode::onDepthImage(std::size_t idx, const sensor_msgs::msg::Image::SharedPtr msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok() || !msg) return;
    if (idx >= 2u || !depth_info_pubs_[idx]) return;
    const auto &tmpl = depth_info_templates_[idx];

    sensor_msgs::msg::CameraInfo info;
    info.header.stamp     = msg->header.stamp;
    info.header.frame_id  = msg->header.frame_id.empty() ? tmpl.frame_id : msg->header.frame_id;
    info.width            = tmpl.width;
    info.height           = tmpl.height;
    info.distortion_model = tmpl.distortion_model;
    info.d                = tmpl.d;
    info.k                = tmpl.k;
    info.r                = tmpl.r;
    info.p                = tmpl.p;
    try
    {
        depth_info_pubs_[idx]->publish(info);
    }
    catch (const rclcpp::exceptions::RCLError &)
    {
    }
}

void Ros2StandardAdapterNode::onArmTrajectory(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok()) return;
    if (!enable_arm_ || !msg || msg->points.empty()) return;

    const auto  &last_pt = msg->points.back();
    const double t_s     = static_cast<double>(last_pt.time_from_start.sec) +
                       static_cast<double>(last_pt.time_from_start.nanosec) * 1e-9;

    std::vector<double> cur_pos;
    {
        std::lock_guard<std::mutex> lock(state_mtx_);
        cur_pos = last_arm_pos_;
    }

    gazebo_sim::PluginArmCmdPacket move_pkt{};
    std::string                    why;
    const int64_t                  now_ns =
        use_sim_time_clock_ ? latest_sim_ns_.load(std::memory_order_acquire) : steadyNowNs();
    if (!gazebo_sim::buildArmMoveFromJointTrajectory(arm_traj_cfg_, msg->joint_names, last_pt.positions, cur_pos, t_s,
                                                     now_ns, move_pkt, why))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "[Ros2StandardAdapter] refused /arm_controller/joint_trajectory: %s", why.c_str());
        return;
    }

    if (!arm_enabled_sent_)
    {
        gazebo_sim::PluginArmCmdPacket en_pkt{};
        en_pkt.kind          = gazebo_sim::kPluginArmCmdEnable;
        en_pkt.stamp_mono_ns = now_ns;
        gz::msgs::Bytes en_out;
        en_out.set_data(gazebo_sim::encodePluginArmCmd(en_pkt));
        gz_arm_cmd_pub_.Publish(en_out);
        arm_enabled_sent_ = true;
    }

    gz::msgs::Bytes out;
    out.set_data(gazebo_sim::encodePluginArmCmd(move_pkt));
    gz_arm_cmd_pub_.Publish(out);
}

void Ros2StandardAdapterNode::onGzArmState(const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok()) return;
    gazebo_sim::PluginArmStatePacket pkt;
    if (!gazebo_sim::decodePluginArmState(msg.data(), pkt)) return;
    if (pkt.sim_ns > 0) latest_sim_ns_.store(pkt.sim_ns, std::memory_order_release);
    std::lock_guard<std::mutex> lock(state_mtx_);
    last_arm_pos_ = std::move(pkt.pos_rad);
    last_arm_vel_ = std::move(pkt.vel_rad_s);
    last_arm_eff_ = std::move(pkt.effort_nm);
}

void Ros2StandardAdapterNode::onGzGripperState(const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok()) return;
    gazebo_sim::PluginGripperStatePacket pkt;
    if (!gazebo_sim::decodePluginGripperState(msg.data(), pkt)) return;
    const double norm = std::isfinite(pkt.position_norm) ? std::clamp(pkt.position_norm, 0.0, 1.0) : 0.0;
    const double q    = gripper_joint_closed_ + norm * (gripper_joint_open_ - gripper_joint_closed_);
    const double phys_span = pkt.max_phys - pkt.min_phys;
    const double q_vel =
        (std::isfinite(pkt.velocity_phys) && std::isfinite(phys_span) && std::abs(phys_span) > 1e-9)
            ? (pkt.velocity_phys * (gripper_joint_open_ - gripper_joint_closed_) / phys_span)
            : 0.0;
    const double q_eff = std::isfinite(pkt.effort_phys) ? pkt.effort_phys : 0.0;
    std::lock_guard<std::mutex> lock(state_mtx_);
    last_gripper_pos_ = q;
    last_gripper_vel_ = q_vel;
    last_gripper_eff_ = q_eff;
}

void Ros2StandardAdapterNode::onGzLiftState(const gz::msgs::Model &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok()) return;
    for (int i = 0; i < msg.joint_size(); ++i)
    {
        const auto &j = msg.joint(i);
        if (!j.has_axis1()) continue;
        if (!j.name().empty() && j.name() != lift_joint_) continue;
        const double p = j.axis1().position();
        const double v = j.axis1().velocity();
        std::lock_guard<std::mutex> lock(state_mtx_);
        if (std::isfinite(p)) last_lift_pos_m_ = p;
        if (std::isfinite(v)) last_lift_vel_mps_ = v;
        break;
    }
}

void Ros2StandardAdapterNode::onGzWheelState(const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok()) return;
    gazebo_sim::PluginWheelStatePacket pkt;
    if (!gazebo_sim::decodePluginWheelState(msg.data(), pkt)) return;
    if (pkt.sim_ns > 0) latest_sim_ns_.store(pkt.sim_ns, std::memory_order_release);

    gazebo_sim::Ros2OdomEstimate est{};
    std::vector<double>          arm_pos, arm_vel, arm_eff;
    double                       grp_pos = 0.0, grp_vel = 0.0, grp_eff = 0.0;
    double                       lift_pos = 0.0, lift_vel = 0.0;
    {
        std::lock_guard<std::mutex> lock(state_mtx_);
        est      = odom_integrator_.update(pkt.sim_ns, pkt.left_pos_rad, pkt.right_pos_rad,
                                           pkt.left_vel_rad_s, pkt.right_vel_rad_s);
        arm_pos  = last_arm_pos_;
        arm_vel  = last_arm_vel_;
        arm_eff  = last_arm_eff_;
        grp_pos  = last_gripper_pos_;
        grp_vel  = last_gripper_vel_;
        grp_eff  = last_gripper_eff_;
        lift_pos = last_lift_pos_m_;
        lift_vel = last_lift_vel_mps_;
    }

    const int64_t safe_sim_ns = est.sim_ns > 0 ? est.sim_ns : 0;
    builtin_interfaces::msg::Time stamp;
    stamp.sec     = static_cast<int32_t>(safe_sim_ns / 1000000000LL);
    stamp.nanosec = static_cast<uint32_t>(safe_sim_ns % 1000000000LL);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp            = stamp;
    odom.header.frame_id         = odom_frame_;
    odom.child_frame_id          = base_frame_;
    odom.pose.pose.position.x    = est.x_m;
    odom.pose.pose.position.y    = est.y_m;
    odom.pose.pose.position.z    = 0.0;
    odom.pose.pose.orientation.z = est.qz;
    odom.pose.pose.orientation.w = est.qw;
    odom.pose.covariance         = est.pose_cov;
    odom.twist.twist.linear.x    = est.vx_mps;
    odom.twist.twist.angular.z   = est.wz_rps;
    odom.twist.covariance        = est.twist_cov;

    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name         = {left_joint_, right_joint_};
    js.position     = {pkt.left_pos_rad, pkt.right_pos_rad};
    js.velocity     = {pkt.left_vel_rad_s, pkt.right_vel_rad_s};
    js.effort       = {pkt.left_effort_nm, pkt.right_effort_nm};
    for (std::size_t i = 0; i < arm_pos.size() && i < arm_traj_cfg_.expected_joint_names.size(); ++i)
    {
        js.name.push_back(arm_traj_cfg_.expected_joint_names[i]);
        js.position.push_back(arm_pos[i]);
        js.velocity.push_back(i < arm_vel.size() ? arm_vel[i] : 0.0);
        js.effort.push_back(i < arm_eff.size() ? arm_eff[i] : 0.0);
    }
    if (enable_gripper_)
    {
        for (const std::string &gname : gripper_joint_names_)
        {
            js.name.push_back(gname);
            js.position.push_back(grp_pos);
            js.velocity.push_back(grp_vel);
            js.effort.push_back(grp_eff);
        }
    }
    if (!lift_joint_.empty())
    {
        js.name.push_back(lift_joint_);
        js.position.push_back(lift_pos);
        js.velocity.push_back(lift_vel);
        js.effort.push_back(0.0);
    }

    if (shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok()) return;
    try
    {
        odom_pub_->publish(odom);
        if (publish_tf_)
        {
            geometry_msgs::msg::TransformStamped tf;
            tf.header.stamp            = stamp;
            tf.header.frame_id         = odom_frame_;
            tf.child_frame_id          = base_frame_;
            tf.transform.translation.x = est.x_m;
            tf.transform.translation.y = est.y_m;
            tf.transform.translation.z = 0.0;
            tf.transform.rotation.z    = est.qz;
            tf.transform.rotation.w    = est.qw;

            tf2_msgs::msg::TFMessage tf_msg;
            tf_msg.transforms.push_back(std::move(tf));
            tf_pub_->publish(tf_msg);
        }
        joint_state_pub_->publish(js);
    }
    catch (const rclcpp::exceptions::RCLError &)
    {
    }
}

}  // namespace gazebo_sim_bridge
