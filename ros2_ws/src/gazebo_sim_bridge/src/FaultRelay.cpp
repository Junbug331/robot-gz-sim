#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/GripperForceController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>

namespace gazebo_sim_bridge
{

void GazeboSimLinkBridge::setDirectImuFaultCallback(std::function<void(const std::string &)> cb)
{
    std::lock_guard<std::mutex> lock(direct_imu_fault_mtx_);
    direct_imu_fault_cb_ = std::move(cb);
}

void GazeboSimLinkBridge::handleInjectFault(const std::shared_ptr<srv::InjectFault::Request> req,
                                            std::shared_ptr<srv::InjectFault::Response> res)
{
    const std::string &ft  = req->fault_type;
    const double       mag = req->magnitude;
    if (!std::isfinite(mag))
    {
        std::ostringstream oss;
        oss << "magnitude=" << mag << " (non-finite)";
        res->accepted = false;
        res->message  = oss.str();
        RCLCPP_WARN(get_logger(), "[GazeboSimLinkBridge] rejected fault_type='%s': %s", ft.c_str(),
                    res->message.c_str());
        return;
    }
    std::string dur_why;
    if (!gazebo_sim::validateFaultDurationS(req->duration_s, dur_why))
    {
        res->accepted = false;
        res->message  = dur_why;
        RCLCPP_WARN(get_logger(), "[GazeboSimLinkBridge] rejected fault_type='%s': %s", ft.c_str(),
                    res->message.c_str());
        return;
    }
    const double dur       = req->duration_s;
    const auto   pub_wheel = [&](double slip, int enc_drop, int silence, double d) {
        std::ostringstream os;
        os << slip << " " << enc_drop << " " << silence << " " << d;
        gz::msgs::StringMsg m;
        m.set_data(os.str());
        gz_wheel_fault_pub_.Publish(m);
    };
    const auto pub_lidar = [&](int sid, double drop, int silence, double d) {
        std::ostringstream os;
        os << sid << " " << drop << " " << silence << " " << d;
        gz::msgs::StringMsg m;
        m.set_data(os.str());
        gz_lidar_fault_pub_.Publish(m);
    };
    const auto pub_imu = [&](double gz_step, double ax_step, int silence, double d) {
        std::ostringstream os;
        os << gz_step << " " << ax_step << " " << silence << " " << d;
        const std::string payload = os.str();
        std::function<void(const std::string &)> direct_cb;
        {
            std::lock_guard<std::mutex> lock(direct_imu_fault_mtx_);
            direct_cb = direct_imu_fault_cb_;
        }
        if (direct_cb)
        {
            direct_cb(payload);
            return;
        }
        std_msgs::msg::String m;
        m.data = payload;
        imu_fault_pub_->publish(m);
    };

    if (ft == "wheel_slip_burst")          pub_wheel(mag > 0.0 ? mag : 8.0, 0, 0, dur);
    else if (ft == "encoder_dropout")      pub_wheel(1.0, 1, 0, dur);
    else if (ft == "wheel_stream_silence") pub_wheel(1.0, 0, 1, dur);
    else if (ft == "lidar_beam_dropout")   pub_lidar(static_cast<int>(req->sensor_id), std::clamp(mag, 0.0, 1.0), 0, dur);
    else if (ft == "lidar_silence")        pub_lidar(static_cast<int>(req->sensor_id), -1.0, 1, dur);
    else if (ft == "imu_bias_step")        pub_imu(mag, 0.0, 0, dur);
    else if (ft == "imu_silence")          pub_imu(0.0, 0.0, 1, dur);
    else if (ft == "clear_all")
    {
        pub_wheel(1.0, 0, 0, 0.0);
        pub_lidar(-1, -1.0, 0, 0.0);
        pub_imu(0.0, 0.0, 0, 0.0);
    }
    else
    {
        res->accepted = false;
        res->message  = "unknown fault_type: " + ft;
        RCLCPP_WARN(get_logger(), "[GazeboSimLinkBridge] rejected fault_type=%s", ft.c_str());
        return;
    }

    res->accepted = true;
    res->message  = "injected " + ft;
    RCLCPP_INFO(get_logger(), "[GazeboSimLinkBridge] injected fault=%s mag=%.4f dur=%.2fs sensor_id=%u",
                ft.c_str(), mag, dur, static_cast<unsigned int>(req->sensor_id));
}

std::atomic<bool> *GazeboSimLinkBridge::unplugFlagForParam(const std::string &name)
{
    if (name == "unplug_imu") return &unplug_imu_;
    if (name == "unplug_lidar_0") return &unplug_lidar0_;
    if (name == "unplug_lidar_1") return &unplug_lidar1_;
    if (name == "unplug_depth_0") return &unplug_depth0_;
    if (name == "unplug_depth_1") return &unplug_depth1_;
    if (name == "unplug_camera_0") return &unplug_camera0_;
    if (name == "unplug_camera_1") return &unplug_camera1_;
    if (name == "unplug_wheels") return &unplug_wheels_;
    if (name == "unplug_arm") return &unplug_arm_;
    if (name == "unplug_gripper") return &unplug_gripper_;
    return nullptr;
}

void GazeboSimLinkBridge::publishRosLidarUnplug(uint16_t sensor_id, bool unplugged)
{
    if (shutting_down_.load(std::memory_order_acquire) || !ros_lidar_fault_pub_) return;
    std_msgs::msg::String msg;
    msg.data = std::to_string(sensor_id) + " -1.0 " + (unplugged ? "1" : "0") + " 0.0";
    ros_lidar_fault_pub_->publish(msg);
}

rcl_interfaces::msg::SetParametersResult GazeboSimLinkBridge::onParametersSet(
    const std::vector<rclcpp::Parameter> &params)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto &param : params)
    {
        if (unplugFlagForParam(param.get_name()) && param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
        {
            result.successful = false;
            result.reason     = param.get_name() + " must be a boolean";
            return result;
        }
    }
    for (const auto &param : params)
    {
        const std::string &name = param.get_name();
        std::atomic<bool> *flag = unplugFlagForParam(name);
        if (!flag) continue;
        const bool unplugged = param.as_bool();
        flag->store(unplugged, std::memory_order_release);
        RCLCPP_INFO(get_logger(), "[GazeboSimLinkBridge] sensor %s -> %s",
                    name.c_str(), unplugged ? "UNPLUGGED" : "PLUGGED");
        if (name == "unplug_lidar_0") publishRosLidarUnplug(0u, unplugged);
        else if (name == "unplug_lidar_1") publishRosLidarUnplug(1u, unplugged);
        else if (name == "unplug_gripper" && unplugged && gz_gripper_cmd_pub_.Valid() &&
                 !shutting_down_.load(std::memory_order_acquire))
        {
            gazebo_sim::PluginGripperCmdPacket stop_pkt;
            stop_pkt.kind          = gazebo_sim::kPluginGripperCmdStop;
            stop_pkt.stamp_mono_ns = use_sim_time_clock_ ? latest_sim_ns_.load(std::memory_order_acquire) : steadyNowNs();
            gz::msgs::Bytes out;
            out.set_data(gazebo_sim::encodePluginGripperCmd(stop_pkt));
            gz_gripper_cmd_pub_.Publish(out);
        }
    }
    return result;
}

}  // namespace gazebo_sim_bridge
