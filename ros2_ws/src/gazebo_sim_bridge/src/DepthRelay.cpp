#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/Gzs1ExtCodec.h"

#include <charconv>
#include <functional>

namespace gazebo_sim_bridge
{
namespace
{
// Zero means a pre-stamp producer. Negative means ambiguous or invalid metadata.
int64_t captureStamp(const gz::msgs::Image &msg)
{
    int64_t stamp = 0;
    for (const auto &item : msg.header().data())
    {
        if (item.key() != "capture_steady_ns") continue;
        if (stamp != 0 || item.value_size() != 1) return -1;
        const auto &s = item.value(0);
        const auto *end = s.data() + s.size();
        const auto result = std::from_chars(s.data(), end, stamp);
        if (result.ec != std::errc{} || result.ptr != end || stamp <= 0) return -1;
    }
    return stamp;
}
}  // namespace

void GazeboSimLinkBridge::subscribeDepth(const std::string &prefix)
{
    const auto source = declare_parameter<std::string>("depth_source", "analytic");
    require_depth_stamp_ = declare_parameter<bool>("require_depth_stamp", false);
    if (source == "analytic")
    {
        depth_timing_pub_ = gz_node_.Advertise<gz::msgs::StringMsg>(prefix + "/depth/timing_v1");
        for (uint16_t id : {0, 1})
        {
            const std::function<void(const gz::msgs::Image &)> cb =
                [this, id](const auto &msg) { onGzDepthImage(id, msg); };
            gz_node_.Subscribe(prefix + "/depth_" + std::to_string(id) + "/image", cb);
        }
        return;
    }
    if (source != "d455" || require_depth_stamp_)
        throw std::invalid_argument("D455 relay requires ROS receipt timing");
    const auto width = declare_parameter<int>("depth_width", 848);
    if (width != 640 && width != 848) throw std::invalid_argument("Unsupported D455 depth width");
    depth_timing_pub_ = gz_node_.Advertise<gz::msgs::StringMsg>(prefix + "/depth/render_timing_v1");
    for (uint16_t id : {0, 1})
    {
        const std::string camera = id == 0 ? "front_d455" : "back_d455";
        depth_sub_[id] = create_subscription<sensor_msgs::msg::Image>(
            prefix + "/" + camera + "/depth/image_rect_raw", rclcpp::SensorDataQoS(),
            [this, id, camera, width](sensor_msgs::msg::Image::ConstSharedPtr msg) {
                const auto now = steadyNowNs();
                if (msg->header.frame_id != camera + "_depth_optical_frame" ||
                    msg->encoding != "16UC1" || msg->is_bigendian || msg->step != 2 * msg->width ||
                    msg->width != static_cast<uint32_t>(width) || msg->height != 480 ||
                    msg->data.size() != msg->width * 480 * 2)
                {
                    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid %s depth frame", camera.c_str());
                    return;
                }
                const Gzs1Origin origin{id, id == 0 ? ++depth0_seq_ : ++depth1_seq_, now};
                const auto frame = encodeDepthFrame16UC1MmExt(origin, msg->width, msg->height,
                                                              msg->data.data(), msg->data.size());
                if (frame.empty()) return;
                sendFrame(id == 0 ? depth0_pub_ : depth1_pub_, id == 0 ? depth0_pub_mtx_ : depth1_pub_mtx_, frame);
                if (depth_timing_pub_.HasConnections())
                {
                    const auto &sim = msg->header.stamp;
                    const int64_t sim_ns = static_cast<int64_t>(sim.sec) * 1000000000LL + sim.nanosec;
                    gz::msgs::StringMsg record;
                    record.set_data(std::to_string(id) + "," + std::to_string(origin.seq) + "," +
                                    std::to_string(sim_ns) + "," + std::to_string(now));
                    depth_timing_pub_.Publish(record);
                }
            });
    }
    RCLCPP_INFO(get_logger(), "Depth relay source=d455 %dx480 stamp=ROS callback receipt", static_cast<int>(width));
}

void GazeboSimLinkBridge::onGzDepthImage(uint16_t sensor_id, const gz::msgs::Image &msg)
{
    const auto now = steadyNowNs();
    void *sock = sensor_id == 0 ? depth0_pub_ : depth1_pub_;
    if (!sock) return;
    const auto stamp = captureStamp(msg);
    if (stamp < 0 || stamp > now || (!stamp && require_depth_stamp_))
    {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                              "Depth %u missing or invalid capture_steady_ns, check DepthCameraPlugin", sensor_id);
        return;
    }
    if (!stamp)
        RCLCPP_WARN_ONCE(get_logger(), "Legacy depth producer without capture_steady_ns, using receipt time");
    else
        RCLCPP_INFO_ONCE(get_logger(), "Depth relay source=analytic stamp=bridge_receipt timing=/depth/timing_v1");
    const Gzs1Origin origin{sensor_id, sensor_id == 0 ? ++depth0_seq_ : ++depth1_seq_, now};
    std::vector<uint8_t> frame;
    if (msg.pixel_format_type() == gz::msgs::PixelFormatType::L_INT16)
        frame = encodeDepthFrame16UC1MmExt(origin, msg.width(), msg.height(), msg.data().data(), msg.data().size());
    else if (msg.pixel_format_type() == gz::msgs::PixelFormatType::R_FLOAT32)
        frame = encodeDepthFrameFloatMetersExt(origin, msg.width(), msg.height(), msg.data().data(), msg.data().size());
    if (frame.empty()) return;
    sendFrame(sock, sensor_id == 0 ? depth0_pub_mtx_ : depth1_pub_mtx_, frame);
    if (stamp && depth_timing_pub_.HasConnections())
    {
        const auto &sim = msg.header().stamp();
        const int64_t sim_ns = static_cast<int64_t>(sim.sec()) * 1000000000LL + sim.nsec();
        gz::msgs::StringMsg record;
        record.set_data(std::to_string(sensor_id) + "," + std::to_string(origin.seq) + "," +
                        std::to_string(sim_ns) + "," + std::to_string(stamp) + "," + std::to_string(now));
        depth_timing_pub_.Publish(record);
    }
}
}  // namespace gazebo_sim_bridge
