// Thin, Gazebo-free ROS 2 (Humble 22.04 / Jazzy 24.04 / Lyrical 26.04) adapter node over GZS1 ZeroMQ.
// Links only libzmq (<zmq.h>), GazeboSimLinkMessages, GazeboSimLinkExtMessages, and gazebo_sim_policy.

#include "gzs1_zmq_helpers.h"
#include "gazebo_sim_policy/Ros2DiffDriveAdapterPolicy.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace
{

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

class Gzs1Ros2AdapterNode final : public rclcpp::Node
{
public:
    explicit Gzs1Ros2AdapterNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
        : rclcpp::Node("gzs1_ros2_adapter_node", options)
    {
        const std::string host = declare_parameter<std::string>("connect_host", "127.0.0.1");
        if (host.empty()) throw std::invalid_argument("connect_host must be non-empty");

        const int sim_clock_port   = declare_parameter<int>("sim_clock_port", 26549);
        const int wheel_state_port = declare_parameter<int>("wheel_state_port", 26550);
        const int wheel_cmd_port   = declare_parameter<int>("wheel_cmd_port", 26551);
        const int lidar0_port      = declare_parameter<int>("lidar0_port", 26560);
        const int lidar1_port      = declare_parameter<int>("lidar1_port", 26561);
        const int imu_port         = declare_parameter<int>("imu_port", 26570);
        const int depth0_port      = declare_parameter<int>("depth0_port", 26575);
        const int depth1_port      = declare_parameter<int>("depth1_port", 26576);
        const int arm_state_port     = declare_parameter<int>("arm_state_port", 26582);
        const int arm_cmd_port       = declare_parameter<int>("arm_cmd_port", 26583);
        const int gripper_state_port = declare_parameter<int>("gripper_state_port", 26584);

        enable_sim_clock_   = declare_parameter<bool>("enable_sim_clock", true);
        enable_lidar_1_     = declare_parameter<bool>("enable_lidar_1", false);
        lidar0_upside_down_ = declare_parameter<bool>("lidar0_upside_down", false);
        lidar1_upside_down_ = declare_parameter<bool>("lidar1_upside_down", false);
        enable_depth_       = declare_parameter<bool>("enable_depth", false);
        enable_arm_         = declare_parameter<bool>("enable_arm", false);
        enable_gripper_     = declare_parameter<bool>("enable_gripper", false);
        publish_tf_         = declare_parameter<bool>("publish_tf", true);

        kin_.wheel_radius_m        = declare_parameter<double>("wheel_radius_m", 0.08);
        kin_.wheel_separation_m    = declare_parameter<double>("wheel_separation_m", 0.50);
        kin_.max_wheel_speed_rad_s = declare_parameter<double>("max_wheel_speed_rad_s", 25.0);
        const int raw_wd           = declare_parameter<int>("default_watchdog_ms", 400);
        default_watchdog_ms_       = gazebo_sim::clampWatchdogMs(
                                   0u, raw_wd > 0 ? static_cast<uint32_t>(raw_wd) : 400u)
                                   .effective_ms;

        odom_frame_   = declare_parameter<std::string>("odom_frame", "odom");
        base_frame_   = declare_parameter<std::string>("base_frame", "base_link");
        lidar0_frame_ = declare_parameter<std::string>("lidar0_frame", "lidar_0_link");
        lidar1_frame_ = declare_parameter<std::string>("lidar1_frame", "lidar_1_link");
        imu_frame_    = declare_parameter<std::string>("imu_frame", "imu_link");
        left_joint_   = declare_parameter<std::string>("left_joint", "left_wheel_joint");
        right_joint_  = declare_parameter<std::string>("right_joint", "right_wheel_joint");

        const auto declared_arm_joints = declare_parameter<std::vector<std::string>>(
            "arm_joint_names", {"arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"});
        if (!declared_arm_joints.empty()) arm_traj_cfg_.expected_joint_names = declared_arm_joints;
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
        last_gripper_pos_     = gripper_joint_closed_;

        lift_joint_      = declare_parameter<std::string>("lift_joint", "");
        last_lift_pos_m_ = declare_parameter<double>("initial_lift_height_m", 0.0);

        const std::string depth0_frame = declare_parameter<std::string>("depth0_frame", "front_d455_depth_optical_frame");
        const std::string depth1_frame = declare_parameter<std::string>("depth1_frame", "back_d455_depth_optical_frame");
        const int    depth_w     = declare_parameter<int>("depth_width", 64);
        const int    depth_h     = declare_parameter<int>("depth_height", 48);
        const double depth_fov_h = declare_parameter<double>("depth_fov_h_deg", 75.0);
        const double depth_fov_v = declare_parameter<double>("depth_fov_v_deg", 62.0);

        std::string why;
        if (!odom_integrator_.configure(kin_, why))
        {
            throw std::invalid_argument("gzs1_ros2_adapter: invalid kinematics: " + why);
        }

        const auto reliable_qos = rclcpp::QoS(20).reliable();
        if (enable_sim_clock_) clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(10));
        odom_pub_        = create_publisher<nav_msgs::msg::Odometry>("/odom", reliable_qos);
        tf_pub_          = create_publisher<tf2_msgs::msg::TFMessage>("/tf", reliable_qos);
        joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", reliable_qos);
        scan0_pub_       = create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::QoS(10).reliable());
        if (enable_lidar_1_) scan1_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan_1", rclcpp::QoS(10).reliable());
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu", reliable_qos);

        if (enable_depth_)
        {
            const auto lens = gazebo_sim::makeAnalyticDepthPinholeLens(
                static_cast<uint32_t>(depth_w > 0 ? depth_w : 64),
                static_cast<uint32_t>(depth_h > 0 ? depth_h : 48),
                depth_fov_h * kDegToRad,
                depth_fov_v * kDegToRad);
            const std::string frames[2]      = {depth0_frame, depth1_frame};
            const char       *img_topics[2]  = {"/depth_0/image", "/depth_1/image"};
            const char       *info_topics[2] = {"/depth_0/camera_info", "/depth_1/camera_info"};
            for (std::size_t i = 0; i < 2u; ++i)
            {
                if (!gazebo_sim::buildRos2CameraInfoFromLens(lens, frames[i], depth_info_tmpl_[i], why))
                {
                    throw std::invalid_argument("gzs1_ros2_adapter: invalid depth lens: " + why);
                }
                depth_img_pubs_[i]  = create_publisher<sensor_msgs::msg::Image>(img_topics[i], rclcpp::QoS(10).reliable());
                depth_info_pubs_[i] = create_publisher<sensor_msgs::msg::CameraInfo>(info_topics[i], rclcpp::QoS(10).reliable());
            }
        }

        zmq_ctx_ = zmq_ctx_new();
        if (!zmq_ctx_) throw std::runtime_error("zmq_ctx_new failed");

        const auto ep = [&](int port) { return "tcp://" + host + ":" + std::to_string(port); };
        if (enable_sim_clock_) clock_sub_ = gzs1_ros2_adapter::connectSubSocket(zmq_ctx_, ep(sim_clock_port), 4096);
        wheel_sub_  = gzs1_ros2_adapter::connectSubSocket(zmq_ctx_, ep(wheel_state_port), 4096);
        wheel_push_ = gzs1_ros2_adapter::connectPushSocket(zmq_ctx_, ep(wheel_cmd_port));
        lidar0_sub_ = gzs1_ros2_adapter::connectSubSocket(zmq_ctx_, ep(lidar0_port), 262144);
        if (enable_lidar_1_) lidar1_sub_ = gzs1_ros2_adapter::connectSubSocket(zmq_ctx_, ep(lidar1_port), 262144);
        imu_sub_ = gzs1_ros2_adapter::connectSubSocket(zmq_ctx_, ep(imu_port), 4096);
        if (enable_depth_)
        {
            depth0_sub_ = gzs1_ros2_adapter::connectSubSocket(zmq_ctx_, ep(depth0_port), 1048576);
            depth1_sub_ = gzs1_ros2_adapter::connectSubSocket(zmq_ctx_, ep(depth1_port), 1048576);
        }
        if (enable_arm_)
        {
            arm_sub_  = gzs1_ros2_adapter::connectSubSocket(zmq_ctx_, ep(arm_state_port), 8192);
            arm_push_ = gzs1_ros2_adapter::connectPushSocket(zmq_ctx_, ep(arm_cmd_port));
            arm_traj_sub_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
                "/arm_controller/joint_trajectory", rclcpp::QoS(10),
                [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr m) { onArmTrajectory(m); });
        }
        if (enable_gripper_)
        {
            gripper_sub_ = gzs1_ros2_adapter::connectSubSocket(zmq_ctx_, ep(gripper_state_port), 4096);
        }

        cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", rclcpp::QoS(10),
            [this](const geometry_msgs::msg::Twist::SharedPtr m) { onCmdVel(m); });

        poll_timer_ = create_wall_timer(std::chrono::milliseconds(2), [this]() { pollStreams(); });

        RCLCPP_INFO(get_logger(),
                    "[gzs1_ros2_adapter] connected host=%s clk=%d(en=%d) wheels=%d/%d lidar0=%d imu=%d depth=%d/%d(en=%d) arm=%d/%d(en=%d)",
                    host.c_str(), sim_clock_port, enable_sim_clock_ ? 1 : 0, wheel_state_port, wheel_cmd_port,
                    lidar0_port, imu_port, depth0_port, depth1_port, enable_depth_ ? 1 : 0, arm_state_port,
                    arm_cmd_port, enable_arm_ ? 1 : 0);
    }

    ~Gzs1Ros2AdapterNode() override
    {
        gzs1_ros2_adapter::closeSocket(clock_sub_);
        gzs1_ros2_adapter::closeSocket(wheel_sub_);
        gzs1_ros2_adapter::closeSocket(wheel_push_);
        gzs1_ros2_adapter::closeSocket(lidar0_sub_);
        gzs1_ros2_adapter::closeSocket(lidar1_sub_);
        gzs1_ros2_adapter::closeSocket(imu_sub_);
        gzs1_ros2_adapter::closeSocket(depth0_sub_);
        gzs1_ros2_adapter::closeSocket(depth1_sub_);
        gzs1_ros2_adapter::closeSocket(arm_sub_);
        gzs1_ros2_adapter::closeSocket(arm_push_);
        gzs1_ros2_adapter::closeSocket(gripper_sub_);
        if (zmq_ctx_)
        {
            zmq_ctx_term(zmq_ctx_);
            zmq_ctx_ = nullptr;
        }
    }

private:
    builtin_interfaces::msg::Time activeStamp()
    {
        const int64_t sim_ns = latest_sim_time_ns_.load(std::memory_order_acquire);
        if (sim_ns > 0) return gzs1_ros2_adapter::nsToStamp(sim_ns);
        return now();
    }

    void pollStreams()
    {
        std::vector<uint8_t> raw;
        if (clock_sub_ && gzs1_ros2_adapter::recvNonBlocking(clock_sub_, raw)) handleSimClock(raw);
        if (arm_sub_ && gzs1_ros2_adapter::recvNonBlocking(arm_sub_, raw)) handleArmState(raw);
        if (gripper_sub_ && gzs1_ros2_adapter::recvNonBlocking(gripper_sub_, raw)) handleGripperState(raw);
        if (wheel_sub_ && gzs1_ros2_adapter::recvNonBlocking(wheel_sub_, raw)) handleWheelState(raw);
        if (lidar0_sub_ && gzs1_ros2_adapter::recvNonBlocking(lidar0_sub_, raw)) handleLidarScan(0u, raw);
        if (lidar1_sub_ && gzs1_ros2_adapter::recvNonBlocking(lidar1_sub_, raw)) handleLidarScan(1u, raw);
        if (imu_sub_ && gzs1_ros2_adapter::recvNonBlocking(imu_sub_, raw)) handleImuSample(raw);
        if (depth0_sub_ && gzs1_ros2_adapter::recvNonBlocking(depth0_sub_, raw)) handleDepthFrame(0u, raw);
        if (depth1_sub_ && gzs1_ros2_adapter::recvNonBlocking(depth1_sub_, raw)) handleDepthFrame(1u, raw);
    }

    void handleSimClock(const std::vector<uint8_t> &raw)
    {
        std::string why;
        const auto  dec = gazebo_sim_link::decodeSimClock(raw.data(), raw.size(), why);
        if (!dec) return;
        latest_sim_time_ns_.store(dec->payload.sim_time_ns, std::memory_order_release);
        if (clock_pub_)
        {
            rosgraph_msgs::msg::Clock msg;
            msg.clock = gzs1_ros2_adapter::nsToStamp(dec->payload.sim_time_ns);
            clock_pub_->publish(msg);
        }
    }

    void handleArmState(const std::vector<uint8_t> &raw)
    {
        std::string why;
        const auto  dec = gazebo_sim_link::decodeArmState(raw.data(), raw.size(), why);
        if (!dec) return;
        std::lock_guard<std::mutex> lock(state_mtx_);
        last_arm_pos_ = dec->payload.pos_rad;
        last_arm_vel_ = dec->payload.vel_rad_s;
        last_arm_eff_ = dec->payload.effort_nm;
    }

    void handleGripperState(const std::vector<uint8_t> &raw)
    {
        std::string why;
        const auto  dec = gazebo_sim_link::decodeGripperState(raw.data(), raw.size(), why);
        if (!dec) return;
        const auto  &p    = dec->payload;
        const double norm = std::isfinite(p.position_norm) ? std::clamp(p.position_norm, 0.0, 1.0) : 0.0;
        const double q    = gripper_joint_closed_ + norm * (gripper_joint_open_ - gripper_joint_closed_);
        const double span = p.max_phys - p.min_phys;
        const double qv =
            (std::isfinite(p.velocity_phys) && std::isfinite(span) && std::abs(span) > 1e-9)
                ? (p.velocity_phys * (gripper_joint_open_ - gripper_joint_closed_) / span)
                : 0.0;
        const double qe = std::isfinite(p.effort_phys) ? p.effort_phys : 0.0;
        std::lock_guard<std::mutex> lock(state_mtx_);
        last_gripper_pos_ = q;
        last_gripper_vel_ = qv;
        last_gripper_eff_ = qe;
    }

    void handleWheelState(const std::vector<uint8_t> &raw)
    {
        std::string why;
        const auto  dec = gazebo_sim_link::decodeWheelState(raw.data(), raw.size(), why);
        if (!dec) return;

        const int64_t sim_ns  = latest_sim_time_ns_.load(std::memory_order_acquire);
        const int64_t odom_ns = sim_ns > 0 ? sim_ns : dec->header.stamp_mono_ns;

        gazebo_sim::Ros2OdomEstimate est{};
        std::vector<double>          arm_pos, arm_vel, arm_eff;
        double                       grp_pos = 0.0, grp_vel = 0.0, grp_eff = 0.0;
        double                       lift_pos = 0.0;
        {
            std::lock_guard<std::mutex> lock(state_mtx_);
            est      = odom_integrator_.update(odom_ns, dec->payload.left_pos_rad, dec->payload.right_pos_rad,
                                               dec->payload.left_vel_rad_s, dec->payload.right_vel_rad_s);
            arm_pos  = last_arm_pos_;
            arm_vel  = last_arm_vel_;
            arm_eff  = last_arm_eff_;
            grp_pos  = last_gripper_pos_;
            grp_vel  = last_gripper_vel_;
            grp_eff  = last_gripper_eff_;
            lift_pos = last_lift_pos_m_;
        }

        const auto stamp = activeStamp();
        nav_msgs::msg::Odometry odom;
        odom.header.stamp            = stamp;
        odom.header.frame_id         = odom_frame_;
        odom.child_frame_id          = base_frame_;
        odom.pose.pose.position.x    = est.x_m;
        odom.pose.pose.position.y    = est.y_m;
        odom.pose.pose.orientation.z = est.qz;
        odom.pose.pose.orientation.w = est.qw;
        odom.pose.covariance         = est.pose_cov;
        odom.twist.twist.linear.x    = est.vx_mps;
        odom.twist.twist.angular.z   = est.wz_rps;
        odom.twist.covariance        = est.twist_cov;
        odom_pub_->publish(odom);

        if (publish_tf_)
        {
            geometry_msgs::msg::TransformStamped tf;
            tf.header.stamp            = stamp;
            tf.header.frame_id         = odom_frame_;
            tf.child_frame_id          = base_frame_;
            tf.transform.translation.x = est.x_m;
            tf.transform.translation.y = est.y_m;
            tf.transform.rotation.z    = est.qz;
            tf.transform.rotation.w    = est.qw;
            tf2_msgs::msg::TFMessage tf_msg;
            tf_msg.transforms.push_back(std::move(tf));
            tf_pub_->publish(tf_msg);
        }

        sensor_msgs::msg::JointState js;
        js.header.stamp = stamp;
        js.name         = {left_joint_, right_joint_};
        js.position     = {dec->payload.left_pos_rad, dec->payload.right_pos_rad};
        js.velocity     = {dec->payload.left_vel_rad_s, dec->payload.right_vel_rad_s};
        js.effort       = {dec->payload.left_effort_nm, dec->payload.right_effort_nm};
        for (std::size_t i = 0; i < arm_pos.size() && i < arm_traj_cfg_.expected_joint_names.size(); ++i)
        {
            js.name.push_back(arm_traj_cfg_.expected_joint_names[i]);
            js.position.push_back(arm_pos[i]);
            js.velocity.push_back(i < arm_vel.size() ? arm_vel[i] : 0.0);
            js.effort.push_back(i < arm_eff.size() ? arm_eff[i] : 0.0);
        }
        if (enable_gripper_ && !gripper_joint_names_.empty())
        {
            for (const auto &gname : gripper_joint_names_)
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
            js.velocity.push_back(0.0);
            js.effort.push_back(0.0);
        }
        joint_state_pub_->publish(js);
    }

    void handleLidarScan(uint16_t sensor_id, const std::vector<uint8_t> &raw)
    {
        auto &pub = (sensor_id == 0u) ? scan0_pub_ : scan1_pub_;
        if (!pub) return;
        std::string why;
        const auto  dec = gazebo_sim_link::decodeLidarScan(raw.data(), raw.size(), why);
        if (!dec) return;
        pub->publish(gzs1_ros2_adapter::toRosLaserScan(
            dec->payload, activeStamp(), (sensor_id == 0u) ? lidar0_frame_ : lidar1_frame_,
            (sensor_id == 0u) ? lidar0_upside_down_ : lidar1_upside_down_));
    }

    void handleImuSample(const std::vector<uint8_t> &raw)
    {
        std::string why;
        const auto  dec = gazebo_sim_link::decodeImuSample(raw.data(), raw.size(), why);
        if (!dec) return;
        imu_pub_->publish(gzs1_ros2_adapter::toRosImu(dec->payload, activeStamp(), imu_frame_));
    }

    void handleDepthFrame(std::size_t idx, const std::vector<uint8_t> &raw)
    {
        if (idx >= 2u || !depth_img_pubs_[idx] || !depth_info_pubs_[idx]) return;
        std::string why;
        const auto  dec = gazebo_sim_link::decodeDepthFrame(raw.data(), raw.size(), why);
        if (!dec) return;
        sensor_msgs::msg::Image      img;
        sensor_msgs::msg::CameraInfo info;
        gzs1_ros2_adapter::toRosDepthMessages(dec->payload, depth_info_tmpl_[idx], activeStamp(), img, info);
        depth_img_pubs_[idx]->publish(img);
        depth_info_pubs_[idx]->publish(info);
    }

    void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        if (!wheel_push_ || !msg) return;
        gazebo_sim::Ros2WheelSpeedCmd wcmd{};
        std::string                   why;
        if (!gazebo_sim::twistToWheelSpeeds(kin_, msg->linear.x, msg->angular.z, wcmd, why))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "[gzs1_ros2_adapter] refused /cmd_vel: %s",
                                 why.c_str());
            return;
        }
        gazebo_sim_link::WheelCmdMsg out;
        out.enable          = true;
        out.left_vel_rad_s  = wcmd.left_vel_rad_s;
        out.right_vel_rad_s = wcmd.right_vel_rad_s;
        out.watchdog_ms     = default_watchdog_ms_;
        const auto frame = gazebo_sim_link::encodeFrame({0u, ++wheel_cmd_seq_, gzs1_ros2_adapter::steadyNowNs()}, out);
        std::lock_guard<std::mutex> lock(push_mtx_);
        zmq_send(wheel_push_, frame.data(), frame.size(), ZMQ_DONTWAIT);
    }

    void onArmTrajectory(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
    {
        if (!arm_push_ || !msg || msg->points.empty()) return;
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
        const int64_t                  now_ns = gzs1_ros2_adapter::steadyNowNs();
        if (!gazebo_sim::buildArmMoveFromJointTrajectory(arm_traj_cfg_, msg->joint_names, last_pt.positions, cur_pos,
                                                         t_s, now_ns, move_pkt, why))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[gzs1_ros2_adapter] refused /arm_controller/joint_trajectory: %s", why.c_str());
            return;
        }
        std::lock_guard<std::mutex> lock(push_mtx_);
        if (!arm_enabled_sent_)
        {
            gazebo_sim_link::ArmCmdMsg en;
            en.kind           = gazebo_sim_link::ArmCmdKind::Enable;
            const auto en_frm = gazebo_sim_link::encodeFrame({0u, ++arm_cmd_seq_, now_ns}, en);
            zmq_send(arm_push_, en_frm.data(), en_frm.size(), ZMQ_DONTWAIT);
            arm_enabled_sent_ = true;
        }
        gazebo_sim_link::ArmCmdMsg mv;
        mv.kind           = gazebo_sim_link::ArmCmdKind::MoveJoints;
        mv.scalar         = move_pkt.scalar;
        mv.target_rad     = move_pkt.target_rad;
        const auto mv_frm = gazebo_sim_link::encodeFrame({0u, ++arm_cmd_seq_, now_ns}, mv);
        zmq_send(arm_push_, mv_frm.data(), mv_frm.size(), ZMQ_DONTWAIT);
    }

    bool enable_sim_clock_   = true;
    bool enable_lidar_1_     = false;
    bool lidar0_upside_down_ = false;
    bool lidar1_upside_down_ = false;
    bool enable_depth_       = false;
    bool enable_arm_         = false;
    bool enable_gripper_     = false;
    bool publish_tf_         = true;
    bool arm_enabled_sent_   = false;

    gazebo_sim::Ros2DiffDriveKinematics           kin_{};
    gazebo_sim::Ros2WheelOdomIntegrator           odom_integrator_{};
    gazebo_sim::Ros2ArmTrajectoryConfig           arm_traj_cfg_{};
    uint32_t                                      default_watchdog_ms_ = 400u;
    std::string                                   odom_frame_, base_frame_, lidar0_frame_, lidar1_frame_, imu_frame_;
    std::string                                   left_joint_, right_joint_;
    std::vector<std::string>                      gripper_joint_names_;
    double                                        gripper_joint_closed_ = -0.010;
    double                                        gripper_joint_open_   = 0.019;
    std::string                                   lift_joint_;
    std::array<gazebo_sim::Ros2CameraInfoData, 2> depth_info_tmpl_{};

    void *zmq_ctx_     = nullptr;
    void *clock_sub_   = nullptr;
    void *wheel_sub_   = nullptr;
    void *wheel_push_  = nullptr;
    void *lidar0_sub_  = nullptr;
    void *lidar1_sub_  = nullptr;
    void *imu_sub_     = nullptr;
    void *depth0_sub_  = nullptr;
    void *depth1_sub_  = nullptr;
    void *arm_sub_     = nullptr;
    void *arm_push_    = nullptr;
    void *gripper_sub_ = nullptr;

    std::mutex            state_mtx_, push_mtx_;
    std::vector<double>   last_arm_pos_, last_arm_vel_, last_arm_eff_;
    double                last_gripper_pos_ = -0.010;
    double                last_gripper_vel_ = 0.0;
    double                last_gripper_eff_ = 0.0;
    double                last_lift_pos_m_  = 0.0;
    std::atomic<int64_t>  latest_sim_time_ns_{0};
    std::atomic<uint32_t> wheel_cmd_seq_{0};
    std::atomic<uint32_t> arm_cmd_seq_{0};

    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr                  clock_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr                    odom_pub_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr                   tf_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr               joint_state_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr                scan0_pub_, scan1_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr                      imu_pub_;
    std::array<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr, 2>     depth_img_pubs_{};
    std::array<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr, 2> depth_info_pubs_{};
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr               cmd_vel_sub_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr   arm_traj_sub_;
    rclcpp::TimerBase::SharedPtr                                             poll_timer_;
};

}  // namespace

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Gzs1Ros2AdapterNode>();
    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
