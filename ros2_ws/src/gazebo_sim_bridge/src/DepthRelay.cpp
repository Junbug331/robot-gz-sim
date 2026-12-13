#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/Gzs1ExtCodec.h"

#include <charconv>
#include <cmath>
#include <cstdlib>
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
        const auto &s      = item.value(0);
        const auto *end    = s.data() + s.size();
        const auto  result = std::from_chars(s.data(), end, stamp);
        if (result.ec != std::errc{} || result.ptr != end || stamp <= 0) return -1;
    }
    return stamp;
}

enum class PinholeParseStatus
{
    Absent,
    Valid,
    Invalid,
};

struct ParsedPinhole
{
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
};

bool parseStrictFiniteDouble(const std::string &text, double &out)
{
    if (text.empty()) return false;
    char       *end = nullptr;
    const double v  = std::strtod(text.c_str(), &end);
    if (end != text.c_str() + text.size() || !std::isfinite(v)) return false;
    out = v;
    return true;
}

PinholeParseStatus parseAnalyticPinhole(const gz::msgs::Image &msg, ParsedPinhole &out)
{
    bool have_fx = false, have_fy = false, have_cx = false, have_cy = false;
    for (const auto &item : msg.header().data())
    {
        double *target = nullptr;
        bool   *flag   = nullptr;
        if (item.key() == "pinhole_fx")      { target = &out.fx; flag = &have_fx; }
        else if (item.key() == "pinhole_fy") { target = &out.fy; flag = &have_fy; }
        else if (item.key() == "pinhole_cx") { target = &out.cx; flag = &have_cx; }
        else if (item.key() == "pinhole_cy") { target = &out.cy; flag = &have_cy; }
        else continue;
        if (*flag || item.value_size() != 1 || !parseStrictFiniteDouble(item.value(0), *target))
            return PinholeParseStatus::Invalid;
        *flag = true;
    }
    if (!have_fx && !have_fy && !have_cx && !have_cy) return PinholeParseStatus::Absent;
    if (!have_fx || !have_fy || !have_cx || !have_cy || out.fx <= 0.0 || out.fy <= 0.0)
        return PinholeParseStatus::Invalid;
    return PinholeParseStatus::Valid;
}

bool extractRectifiedPinhole(const sensor_msgs::msg::CameraInfo &info, ParsedPinhole &out)
{
    if (!std::isfinite(info.p[0]) || !std::isfinite(info.p[2]) || !std::isfinite(info.p[5]) ||
        !std::isfinite(info.p[6]) || !std::isfinite(info.k[0]) || !std::isfinite(info.k[2]) ||
        !std::isfinite(info.k[4]) || !std::isfinite(info.k[5]))
    {
        return false;
    }
    if (info.p[0] != 0.0 || info.p[5] != 0.0)
    {
        out.fx = info.p[0];
        out.fy = info.p[5];
        out.cx = info.p[2];
        out.cy = info.p[6];
    }
    else
    {
        out.fx = info.k[0];
        out.fy = info.k[4];
        out.cx = info.k[2];
        out.cy = info.k[5];
    }
    return std::isfinite(out.fx) && std::isfinite(out.fy) && std::isfinite(out.cx) && std::isfinite(out.cy) &&
           out.fx > 0.0 && out.fy > 0.0;
}

}  // namespace

void GazeboSimLinkBridge::subscribeDepth(const std::string &prefix)
{
    const auto source = declare_parameter<std::string>("depth_source", "analytic");
    require_depth_stamp_ = declare_parameter<bool>("require_depth_stamp", false);
    if (source == "analytic")
    {
        depth_timing_pub_ = gz_node_->Advertise<gz::msgs::StringMsg>(prefix + "/depth/timing_v1");
        for (uint16_t id : {0, 1})
        {
            const std::function<void(const gz::msgs::Image &)> cb =
                [this, id](const auto &msg) { onGzDepthImage(id, msg); };
            gz_node_->Subscribe(prefix + "/depth_" + std::to_string(id) + "/image", cb);
        }
        return;
    }
    if (source != "d455" || require_depth_stamp_)
        throw std::invalid_argument("D455 relay requires ROS receipt timing");
    const auto width = declare_parameter<int>("depth_width", 848);
    if (width != 640 && width != 848) throw std::invalid_argument("Unsupported D455 depth width");
    depth_timing_pub_ = gz_node_->Advertise<gz::msgs::StringMsg>(prefix + "/depth/render_timing_v1");
    for (uint16_t id : {0, 1})
    {
        const std::string camera = id == 0 ? "front_d455" : "back_d455";
        rclcpp::SubscriptionOptions sub_opts;
        sub_opts.callback_group = (id == 0u) ? depth0_cb_group_ : depth1_cb_group_;
        depth_info_sub_[id] = create_subscription<sensor_msgs::msg::CameraInfo>(
            prefix + "/" + camera + "/depth/camera_info", rclcpp::SensorDataQoS().keep_last(2),
            [this, id, camera, width](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) {
                const auto    now = steadyNowNs();
                ParsedPinhole parsed{};
                const bool    ok = info && info->header.frame_id == camera + "_depth_optical_frame" &&
                                info->width == static_cast<uint32_t>(width) && info->height == 480u &&
                                extractRectifiedPinhole(*info, parsed);
                {
                    std::lock_guard<std::mutex> lock(depth_info_mtx_[id]);
                    if (ok)
                    {
                        depth_info_[id] = DepthIntrinsicsCache{
                            true, info->width, info->height, parsed.fx, parsed.fy, parsed.cx, parsed.cy};
                    }
                    else
                    {
                        depth_info_[id] = DepthIntrinsicsCache{};
                    }
                }
                if (!ok)
                {
                    int64_t prev = last_depth_err_ns_[id].load(std::memory_order_relaxed);
                    if (now - prev >= 5000000000LL &&
                        last_depth_err_ns_[id].compare_exchange_strong(prev, now, std::memory_order_relaxed))
                    {
                        RCLCPP_ERROR(get_logger(), "Invalid %s depth CameraInfo; refusing depth frames until valid",
                                     camera.c_str());
                    }
                }
            },
            sub_opts);

        depth_sub_[id] = create_subscription<sensor_msgs::msg::Image>(
            prefix + "/" + camera + "/depth/image_rect_raw", rclcpp::SensorDataQoS().keep_last(2),
            [this, id, camera, width](sensor_msgs::msg::Image::ConstSharedPtr msg) {
                const auto now = steadyNowNs();
                if (!msg || msg->header.frame_id != camera + "_depth_optical_frame" ||
                    msg->encoding != "16UC1" || msg->is_bigendian || msg->step != 2 * msg->width ||
                    msg->width != static_cast<uint32_t>(width) || msg->height != 480 ||
                    msg->data.size() != msg->width * 480 * 2)
                {
                    int64_t prev = last_depth_err_ns_[id].load(std::memory_order_relaxed);
                    if (now - prev >= 5000000000LL &&
                        last_depth_err_ns_[id].compare_exchange_strong(prev, now, std::memory_order_relaxed))
                    {
                        RCLCPP_ERROR(get_logger(), "Invalid %s depth frame", camera.c_str());
                    }
                    return;
                }
                DepthIntrinsicsCache intr{};
                {
                    std::lock_guard<std::mutex> lock(depth_info_mtx_[id]);
                    intr = depth_info_[id];
                }
                if (!intr.valid || intr.width != msg->width || intr.height != msg->height)
                {
                    int64_t prev = last_depth_err_ns_[id].load(std::memory_order_relaxed);
                    if (now - prev >= 5000000000LL &&
                        last_depth_err_ns_[id].compare_exchange_strong(prev, now, std::memory_order_relaxed))
                    {
                        RCLCPP_WARN(get_logger(),
                                    "Dropping %s depth frame: matching valid CameraInfo not available",
                                    camera.c_str());
                    }
                    return;
                }
                const int64_t frame_sim_ns =
                    static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL + msg->header.stamp.nanosec;
                int64_t capture_ns = now;
                if (frame_sim_ns > 0 && has_sim_clock_offset_.load(std::memory_order_acquire))
                {
                    const int64_t updated_ns = sim_clock_mono_updated_ns_.load(std::memory_order_relaxed);
                    if (now - updated_ns <= 2000000000LL)
                    {
                        const int64_t mapped = frame_sim_ns + sim_to_mono_offset_ns_.load(std::memory_order_relaxed);
                        if (mapped > 0 && mapped <= now && (now - mapped) <= 5000000000LL)
                        {
                            capture_ns = mapped;
                        }
                    }
                }
                const Gzs1Origin origin{id, id == 0 ? ++depth0_seq_ : ++depth1_seq_, now};
                const auto frame = encodeDepthFrame16UC1MmPinholeExt(
                    origin, msg->width, msg->height, intr.fx, intr.fy, intr.cx, intr.cy, capture_ns,
                    msg->data.data(), msg->data.size());
                if (frame.empty()) return;
                sendFrame(id == 0 ? depth0_pub_ : depth1_pub_, id == 0 ? depth0_pub_mtx_ : depth1_pub_mtx_, frame);
                std::lock_guard<std::mutex> timing_lock(depth_timing_pub_mtx_);
                if (!shutting_down_.load(std::memory_order_acquire) && depth_timing_pub_.HasConnections())
                {
                    const auto &sim = msg->header.stamp;
                    const int64_t sim_ns = static_cast<int64_t>(sim.sec) * 1000000000LL + sim.nanosec;
                    gz::msgs::StringMsg record;
                    record.set_data(std::to_string(id) + "," + std::to_string(origin.seq) + "," +
                                    std::to_string(sim_ns) + "," + std::to_string(now));
                    depth_timing_pub_.Publish(record);
                }
            },
            sub_opts);
    }
    RCLCPP_INFO(get_logger(),
                "Depth relay source=d455 %dx480 encoding=pinhole(2) stamp=sim_clock_mapped_exposure",
                static_cast<int>(width));
}

void GazeboSimLinkBridge::onGzDepthImage(uint16_t sensor_id, const gz::msgs::Image &msg)
{
    if (shutting_down_.load(std::memory_order_acquire)) return;
    const auto now = steadyNowNs();
    const auto stamp = captureStamp(msg);
    if (stamp < 0 || stamp > now || (!stamp && require_depth_stamp_))
    {
        const std::size_t slot = sensor_id == 0u ? 0u : 1u;
        int64_t prev = last_depth_err_ns_[slot].load(std::memory_order_relaxed);
        if (now - prev >= 5000000000LL &&
            last_depth_err_ns_[slot].compare_exchange_strong(prev, now, std::memory_order_relaxed))
        {
            RCLCPP_ERROR(get_logger(), "Depth %u missing or invalid capture_steady_ns, check DepthCameraPlugin",
                         sensor_id);
        }
        return;
    }
    ParsedPinhole            pinhole{};
    const PinholeParseStatus pinhole_status = parseAnalyticPinhole(msg, pinhole);
    if (pinhole_status == PinholeParseStatus::Invalid)
    {
        const std::size_t slot = sensor_id == 0u ? 0u : 1u;
        int64_t prev = last_depth_err_ns_[slot].load(std::memory_order_relaxed);
        if (now - prev >= 5000000000LL &&
            last_depth_err_ns_[slot].compare_exchange_strong(prev, now, std::memory_order_relaxed))
        {
            RCLCPP_ERROR(get_logger(), "Depth %u invalid pinhole intrinsics metadata; dropping frame", sensor_id);
        }
        return;
    }
    if (!stamp)
        RCLCPP_WARN_ONCE(get_logger(), "Legacy depth producer without capture_steady_ns, using receipt time");
    else
        RCLCPP_INFO_ONCE(get_logger(), "Depth relay source=analytic stamp=bridge_receipt timing=/depth/timing_v1");
    const Gzs1Origin     origin{sensor_id, sensor_id == 0 ? ++depth0_seq_ : ++depth1_seq_, now};
    const int64_t        capture_ns = stamp > 0 ? stamp : now;
    std::vector<uint8_t> frame;
    if (pinhole_status == PinholeParseStatus::Valid)
    {
        if (msg.pixel_format_type() == gz::msgs::PixelFormatType::L_INT16)
            frame = encodeDepthFrame16UC1MmPinholeExt(origin, msg.width(), msg.height(), pinhole.fx, pinhole.fy,
                                                      pinhole.cx, pinhole.cy, capture_ns, msg.data().data(),
                                                      msg.data().size());
        else if (msg.pixel_format_type() == gz::msgs::PixelFormatType::R_FLOAT32)
            frame = encodeDepthFrameFloatMetersPinholeExt(origin, msg.width(), msg.height(), pinhole.fx, pinhole.fy,
                                                          pinhole.cx, pinhole.cy, capture_ns, msg.data().data(),
                                                          msg.data().size());
    }
    else
    {
        if (msg.pixel_format_type() == gz::msgs::PixelFormatType::L_INT16)
            frame = encodeDepthFrame16UC1MmExt(origin, msg.width(), msg.height(), msg.data().data(), msg.data().size());
        else if (msg.pixel_format_type() == gz::msgs::PixelFormatType::R_FLOAT32)
            frame =
                encodeDepthFrameFloatMetersExt(origin, msg.width(), msg.height(), msg.data().data(), msg.data().size());
    }
    if (frame.empty()) return;
    sendFrame(sensor_id == 0 ? depth0_pub_ : depth1_pub_,
              sensor_id == 0 ? depth0_pub_mtx_ : depth1_pub_mtx_, frame);
    if (stamp)
    {
        std::lock_guard<std::mutex> timing_lock(depth_timing_pub_mtx_);
        if (!shutting_down_.load(std::memory_order_acquire) && depth_timing_pub_.HasConnections())
        {
            const auto &sim = msg.header().stamp();
            const int64_t sim_ns = static_cast<int64_t>(sim.sec()) * 1000000000LL + sim.nsec();
            gz::msgs::StringMsg record;
            record.set_data(std::to_string(sensor_id) + "," + std::to_string(origin.seq) + "," +
                            std::to_string(sim_ns) + "," + std::to_string(stamp) + "," + std::to_string(now));
            depth_timing_pub_.Publish(record);
        }
    }
}
}  // namespace gazebo_sim_bridge
