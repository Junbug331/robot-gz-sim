#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/Gzs1ExtCodec.h"

#include <zmq.h>

#include <array>
#include <charconv>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <stdexcept>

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

constexpr bool isAsciiAlpha(unsigned char c)
{
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
}

constexpr bool isAsciiDigit(unsigned char c)
{
    return c >= '0' && c <= '9';
}

}  // namespace

bool GazeboSimLinkBridge::isValidRosNs(const std::string &ns)
{
    if (ns.empty()) return false;
    const unsigned char first = static_cast<unsigned char>(ns[0]);
    if (!isAsciiAlpha(first) && first != '_') return false;
    for (unsigned char c : ns)
    {
        if (!isAsciiAlpha(c) && !isAsciiDigit(c) && c != '_') return false;
    }
    return true;
}

bool GazeboSimLinkBridge::isValidGzTopic(const std::string &topic)
{
    if (topic.size() < 2u || topic.front() != '/' || topic.back() == '/') return false;
    if (topic.find("//") != std::string::npos) return false;
    for (unsigned char c : topic)
    {
        if (c <= 0x20u || c >= 0x7fu) return false;
    }
    return true;
}

void GazeboSimLinkBridge::subscribeDepth(const std::string &prefix, bool enable_depth_0, bool enable_depth_1)
{
    const std::array<bool, 2> slot_enabled = {enable_depth_0, enable_depth_1};
    if (!slot_enabled[0] && !slot_enabled[1])
    {
        throw std::invalid_argument("enable_depth requires enable_depth_0 or enable_depth_1");
    }
    const auto source    = declare_parameter<std::string>("depth_source", "analytic");
    require_depth_stamp_ = declare_parameter<bool>("require_depth_stamp", false);
    const std::array<std::string, 2> gz_topics = {
        declare_parameter<std::string>("depth0_gz_topic", "/depth_0/image"),
        declare_parameter<std::string>("depth1_gz_topic", "/depth_1/image"),
    };
    for (std::size_t id = 0; id < 2u; ++id)
    {
        if (slot_enabled[id] && !isValidGzTopic(gz_topics[id]))
        {
            throw std::invalid_argument("Invalid depth Gazebo topic parameter");
        }
    }
    if (source == "analytic")
    {
        if (slot_enabled[0] && slot_enabled[1] && gz_topics[0] == gz_topics[1])
        {
            throw std::invalid_argument("Duplicate depth Gazebo topic parameters");
        }
        depth_timing_pub_ = gz_node_->Advertise<gz::msgs::StringMsg>(prefix + "/depth/timing_v1");
        for (uint16_t id : {0, 1})
        {
            if (!slot_enabled[id]) continue;
            const std::function<void(const gz::msgs::Image &)> cb =
                [this, id](const auto &msg) { onGzDepthImage(id, msg); };
            gz_node_->Subscribe(prefix + gz_topics[id], cb);
        }
        return;
    }
    const bool is_rendered =
        (source == "rgbd" || source == "stereo_depth" || source == "d455" || source == "realsense");
    if (!is_rendered || require_depth_stamp_)
        throw std::invalid_argument("Rendered RGB-D/stereo depth relay requires ROS receipt timing");
    const std::array<std::string, 2> ros_ns = {
        declare_parameter<std::string>("depth0_ros_ns", "front_d455"),
        declare_parameter<std::string>("depth1_ros_ns", "back_d455"),
    };
    for (std::size_t id = 0; id < 2u; ++id)
    {
        if (slot_enabled[id] && !isValidRosNs(ros_ns[id]))
        {
            throw std::invalid_argument("Invalid depth ROS namespace parameter");
        }
    }
    if (slot_enabled[0] && slot_enabled[1] && ros_ns[0] == ros_ns[1])
    {
        throw std::invalid_argument("Duplicate depth ROS namespace parameters");
    }
    const auto width  = declare_parameter<int>("depth_width", 848);
    const auto height = declare_parameter<int>("depth_height", 480);
    if (width <= 0 || width > 4096 || height <= 0 || height > 2048 ||
        static_cast<uint64_t>(width) * static_cast<uint64_t>(height) > kGzs1MaxDepthPixels)
    {
        throw std::invalid_argument("Unsupported depth relay dimensions");
    }
    const uint32_t    expected_w     = static_cast<uint32_t>(width);
    const uint32_t    expected_h     = static_cast<uint32_t>(height);
    const std::size_t expected_bytes = static_cast<std::size_t>(expected_w) * static_cast<std::size_t>(expected_h) * 2u;
    depth_timing_pub_ = gz_node_->Advertise<gz::msgs::StringMsg>(prefix + "/depth/render_timing_v1");
    for (uint16_t id : {0, 1})
    {
        if (!slot_enabled[id]) continue;
        const std::string camera = ros_ns[id];
        rclcpp::SubscriptionOptions sub_opts;
        sub_opts.callback_group = (id == 0u) ? depth0_cb_group_ : depth1_cb_group_;
        depth_info_sub_[id] = create_subscription<sensor_msgs::msg::CameraInfo>(
            prefix + "/" + camera + "/depth/camera_info", rclcpp::SensorDataQoS().keep_last(2),
            [this, id, camera, expected_w, expected_h](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) {
                const auto    now = steadyNowNs();
                ParsedPinhole parsed{};
                const bool    ok = info && info->header.frame_id == camera + "_depth_optical_frame" &&
                                info->width == expected_w && info->height == expected_h &&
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

        struct DepthStampTracker
        {
            int64_t last_capture_ns = 0;
            int64_t last_sim_ns     = 0;
        };
        auto stamp_tracker = std::make_shared<DepthStampTracker>();

        depth_sub_[id] = create_subscription<sensor_msgs::msg::Image>(
            prefix + "/" + camera + "/depth/image_rect_raw", rclcpp::SensorDataQoS().keep_last(2),
            [this, id, camera, expected_w, expected_h, expected_bytes,
             stamp_tracker](sensor_msgs::msg::Image::ConstSharedPtr msg) {
                if (shutting_down_.load(std::memory_order_acquire)) return;
                const bool unplugged = id == 0u ? unplug_depth0_.load(std::memory_order_acquire)
                                                : unplug_depth1_.load(std::memory_order_acquire);
                if (unplugged) return;
                const auto now = steadyNowNs();
                if (!msg || msg->header.frame_id != camera + "_depth_optical_frame" ||
                    msg->encoding != "16UC1" || msg->is_bigendian || msg->step != 2u * msg->width ||
                    msg->width != expected_w || msg->height != expected_h ||
                    msg->data.size() != expected_bytes)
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
                int64_t  capture_ns = use_sim_time_clock_
                                          ? (frame_sim_ns > 0 ? frame_sim_ns : latest_sim_ns_.load(std::memory_order_acquire))
                                          : mapSimStampToMonoNs(frame_sim_ns, now);
                int64_t  origin_ns  = use_sim_time_clock_ ? capture_ns : now;
                uint16_t hdr_flags  = use_sim_time_clock_ ? kGzs1HeaderFlagSimTime : 0u;
                if (frame_sim_ns > 0 && stamp_tracker->last_sim_ns > 0 && frame_sim_ns < stamp_tracker->last_sim_ns)
                {
                    stamp_tracker->last_sim_ns = 0;
                    if (use_sim_time_clock_) stamp_tracker->last_capture_ns = 0;
                }
                const bool sim_advanced = (frame_sim_ns == 0) || (frame_sim_ns > stamp_tracker->last_sim_ns);
                if (!use_sim_time_clock_ && sim_advanced && stamp_tracker->last_capture_ns > 0 &&
                    capture_ns <= stamp_tracker->last_capture_ns)
                {
                    capture_ns = (stamp_tracker->last_capture_ns < now) ? (stamp_tracker->last_capture_ns + 1) : now;
                }
                if (frame_sim_ns > stamp_tracker->last_sim_ns) stamp_tracker->last_sim_ns = frame_sim_ns;
                if (capture_ns > stamp_tracker->last_capture_ns) stamp_tracker->last_capture_ns = capture_ns;
                if (use_sim_time_clock_ && frame_sim_ns > 0)
                {
                    std::lock_guard<std::mutex> hlock(health_mtx_);
                    run_health_.onDepthFrame(latest_sim_ns_.load(std::memory_order_acquire), frame_sim_ns, true);
                }
                const Gzs1Origin origin{id, id == 0 ? ++depth0_seq_ : ++depth1_seq_, origin_ns, hdr_flags};
                void           *&pub_sock = id == 0 ? depth0_pub_ : depth1_pub_;
                std::mutex      &pub_mtx  = id == 0 ? depth0_pub_mtx_ : depth1_pub_mtx_;
                auto            &send_buf = depth_send_buf_[id == 0 ? 0u : 1u];
                bool             sent_ok  = false;
                {
                    std::lock_guard<std::mutex> lock(pub_mtx);
                    if (pub_sock && !shutting_down_.load(std::memory_order_acquire) &&
                        encodeDepthFrame16UC1MmPinholeExtInto(origin, msg->width, msg->height, intr.fx, intr.fy,
                                                              intr.cx, intr.cy, capture_ns, msg->data.data(),
                                                              msg->data.size(), send_buf) &&
                        !send_buf.empty())
                    {
                        zmq_send(pub_sock, send_buf.data(), send_buf.size(), ZMQ_DONTWAIT);
                        sent_ok = true;
                    }
                }
                if (!sent_ok) return;
                std::lock_guard<std::mutex> timing_lock(depth_timing_pub_mtx_);
                if (!shutting_down_.load(std::memory_order_acquire) && depth_timing_pub_.HasConnections())
                {
                    const auto &sim = msg->header.stamp;
                    const int64_t sim_ns = static_cast<int64_t>(sim.sec) * 1000000000LL + sim.nanosec;
                    gz::msgs::StringMsg record;
                    char                buf[128];
                    const int           n = std::snprintf(buf, sizeof(buf), "%u,%" PRIu64 ",%" PRId64 ",%" PRId64,
                                                          static_cast<unsigned int>(id), origin.seq, sim_ns, now);
                    if (n > 0 && static_cast<std::size_t>(n) < sizeof(buf))
                    {
                        record.set_data(buf, static_cast<std::size_t>(n));
                        depth_timing_pub_.Publish(record);
                    }
                }
            },
            sub_opts);
    }
    const std::string ns0_log = slot_enabled[0] ? ros_ns[0] : "disabled";
    const std::string ns1_log = slot_enabled[1] ? ros_ns[1] : "disabled";
    RCLCPP_INFO(get_logger(),
                "Depth relay source=%s %ux%u ns=%s,%s encoding=pinhole(2) stamp=sim_clock_mapped_exposure",
                source.c_str(), static_cast<unsigned int>(expected_w), static_cast<unsigned int>(expected_h),
                ns0_log.c_str(), ns1_log.c_str());
}

void GazeboSimLinkBridge::onGzDepthImage(uint16_t sensor_id, const gz::msgs::Image &msg)
{
    if (shutting_down_.load(std::memory_order_acquire)) return;
    const bool unplugged = sensor_id == 0u ? unplug_depth0_.load(std::memory_order_acquire)
                                           : unplug_depth1_.load(std::memory_order_acquire);
    if (unplugged) return;
    const auto now = steadyNowNs();
    const auto stamp = captureStamp(msg);
    if (stamp < 0 || (!use_sim_time_clock_ && stamp > now) || (!stamp && require_depth_stamp_))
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
    const int64_t frame_sim_ns =
        static_cast<int64_t>(msg.header().stamp().sec()) * 1000000000LL + msg.header().stamp().nsec();
    const int64_t  origin_ns   = use_sim_time_clock_
                                     ? (frame_sim_ns > 0 ? frame_sim_ns : latest_sim_ns_.load(std::memory_order_acquire))
                                     : now;
    const int64_t  capture_ns  = use_sim_time_clock_ ? origin_ns : (stamp > 0 ? stamp : now);
    const uint16_t hdr_flags   = use_sim_time_clock_ ? kGzs1HeaderFlagSimTime : 0u;
    if (use_sim_time_clock_ && frame_sim_ns > 0)
    {
        std::lock_guard<std::mutex> hlock(health_mtx_);
        run_health_.onDepthFrame(latest_sim_ns_.load(std::memory_order_acquire), frame_sim_ns, true);
    }
    const Gzs1Origin origin{sensor_id, sensor_id == 0 ? ++depth0_seq_ : ++depth1_seq_, origin_ns, hdr_flags};
    const std::size_t slot      = sensor_id == 0u ? 0u : 1u;
    void            *&pub_sock  = sensor_id == 0u ? depth0_pub_ : depth1_pub_;
    std::mutex       &pub_mtx   = sensor_id == 0u ? depth0_pub_mtx_ : depth1_pub_mtx_;
    bool              sent_ok   = false;
    {
        std::lock_guard<std::mutex> lock(pub_mtx);
        if (pub_sock && !shutting_down_.load(std::memory_order_acquire))
        {
            auto &send_buf = depth_send_buf_[slot];
            bool  encoded  = false;
            if (pinhole_status == PinholeParseStatus::Valid)
            {
                if (msg.pixel_format_type() == gz::msgs::PixelFormatType::L_INT16)
                {
                    encoded = encodeDepthFrame16UC1MmPinholeExtInto(
                        origin, msg.width(), msg.height(), pinhole.fx, pinhole.fy, pinhole.cx, pinhole.cy,
                        capture_ns, msg.data().data(), msg.data().size(), send_buf);
                }
                else if (msg.pixel_format_type() == gz::msgs::PixelFormatType::R_FLOAT32)
                {
                    send_buf = encodeDepthFrameFloatMetersPinholeExt(
                        origin, msg.width(), msg.height(), pinhole.fx, pinhole.fy, pinhole.cx, pinhole.cy,
                        capture_ns, msg.data().data(), msg.data().size());
                    encoded = !send_buf.empty();
                }
            }
            else
            {
                if (msg.pixel_format_type() == gz::msgs::PixelFormatType::L_INT16)
                {
                    encoded = encodeDepthFrame16UC1MmExtInto(
                        origin, msg.width(), msg.height(), msg.data().data(), msg.data().size(), send_buf);
                }
                else if (msg.pixel_format_type() == gz::msgs::PixelFormatType::R_FLOAT32)
                {
                    send_buf = encodeDepthFrameFloatMetersExt(
                        origin, msg.width(), msg.height(), msg.data().data(), msg.data().size());
                    encoded = !send_buf.empty();
                }
            }
            if (encoded && !send_buf.empty())
            {
                zmq_send(pub_sock, send_buf.data(), send_buf.size(), ZMQ_DONTWAIT);
                sent_ok = true;
            }
        }
    }
    if (!sent_ok) return;
    if (stamp)
    {
        std::lock_guard<std::mutex> timing_lock(depth_timing_pub_mtx_);
        if (!shutting_down_.load(std::memory_order_acquire) && depth_timing_pub_.HasConnections())
        {
            const auto &sim = msg.header().stamp();
            const int64_t sim_ns = static_cast<int64_t>(sim.sec()) * 1000000000LL + sim.nsec();
            gz::msgs::StringMsg record;
            char                buf[128];
            const int           n = std::snprintf(buf, sizeof(buf), "%u,%" PRIu64 ",%" PRId64 ",%" PRId64 ",%" PRId64,
                                                  static_cast<unsigned int>(sensor_id), origin.seq, sim_ns, stamp, now);
            if (n > 0 && static_cast<std::size_t>(n) < sizeof(buf))
            {
                record.set_data(buf, static_cast<std::size_t>(n));
                depth_timing_pub_.Publish(record);
            }
        }
    }
}
}  // namespace gazebo_sim_bridge
