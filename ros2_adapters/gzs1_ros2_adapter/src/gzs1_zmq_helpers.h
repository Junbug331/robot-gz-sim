#pragma once

// Minimal raw libzmq (<zmq.h>) socket helpers and GZS1 -> ROS 2 message conversions
// for gzs1_ros2_adapter (zero cppzmq and zero Gazebo dependencies).

#include "gazebo_sim_link/GazeboSimLinkExtMessages.h"
#include "gazebo_sim_link/GazeboSimLinkMessages.h"
#include "gazebo_sim_policy/Ros2CameraAndArmPolicy.h"

#include <zmq.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace gzs1_ros2_adapter
{

inline int64_t steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

inline builtin_interfaces::msg::Time nsToStamp(int64_t ns)
{
    builtin_interfaces::msg::Time t;
    const int64_t safe = ns > 0 ? ns : 0;
    t.sec     = static_cast<int32_t>(safe / 1000000000LL);
    t.nanosec = static_cast<uint32_t>(safe % 1000000000LL);
    return t;
}

inline void *connectSubSocket(void *ctx, const std::string &endpoint, int64_t max_msg_bytes)
{
    void *s = zmq_socket(ctx, ZMQ_SUB);
    if (!s) throw std::runtime_error("zmq_socket(SUB) failed for " + endpoint);
    const int linger   = 0;
    const int conflate = 1;
    const int rcv_hwm  = 64;
    zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(s, ZMQ_CONFLATE, &conflate, sizeof(conflate));
    zmq_setsockopt(s, ZMQ_RCVHWM, &rcv_hwm, sizeof(rcv_hwm));
    zmq_setsockopt(s, ZMQ_MAXMSGSIZE, &max_msg_bytes, sizeof(max_msg_bytes));
    zmq_setsockopt(s, ZMQ_SUBSCRIBE, "", 0);
    if (zmq_connect(s, endpoint.c_str()) != 0)
    {
        const std::string err = zmq_strerror(zmq_errno());
        zmq_close(s);
        throw std::runtime_error("zmq_connect(" + endpoint + ") failed: " + err);
    }
    return s;
}

inline void *connectPushSocket(void *ctx, const std::string &endpoint)
{
    void *s = zmq_socket(ctx, ZMQ_PUSH);
    if (!s) throw std::runtime_error("zmq_socket(PUSH) failed for " + endpoint);
    const int linger  = 0;
    const int snd_hwm = 64;
    zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(s, ZMQ_SNDHWM, &snd_hwm, sizeof(snd_hwm));
    if (zmq_connect(s, endpoint.c_str()) != 0)
    {
        const std::string err = zmq_strerror(zmq_errno());
        zmq_close(s);
        throw std::runtime_error("zmq_connect(" + endpoint + ") failed: " + err);
    }
    return s;
}

inline void closeSocket(void *&s)
{
    if (!s) return;
    const int linger = 0;
    zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_close(s);
    s = nullptr;
}

inline bool recvNonBlocking(void *sock, std::vector<uint8_t> &out)
{
    if (!sock) return false;
    zmq_msg_t msg;
    zmq_msg_init(&msg);
    const int rc = zmq_msg_recv(&msg, sock, ZMQ_DONTWAIT);
    if (rc < 0)
    {
        zmq_msg_close(&msg);
        return false;
    }
    const std::size_t n = zmq_msg_size(&msg);
    out.resize(n);
    if (n > 0u) std::memcpy(out.data(), zmq_msg_data(&msg), n);
    zmq_msg_close(&msg);
    return true;
}

inline sensor_msgs::msg::LaserScan toRosLaserScan(const gazebo_sim_link::LidarScanMsg &p,
                                                  const builtin_interfaces::msg::Time &stamp,
                                                  const std::string &frame_id,
                                                  bool upside_down = false)
{
    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp    = stamp;
    scan.header.frame_id = frame_id;
    const std::size_t n  = p.ranges_m.size();
    const float dev_step = p.angle_increment_rad * static_cast<float>(p.sweep_direction);
    bool        reverse_beams = false;
    if (upside_down)
    {
        const float phys_step = -dev_step;
        const float abs_inc   = std::abs(p.angle_increment_rad);
        if (phys_step < 0.0f)
        {
            const float dev_end  = (n > 0u) ? (p.angle_min_rad + dev_step * static_cast<float>(n - 1u))
                                            : p.angle_min_rad;
            scan.angle_min       = -dev_end;
            scan.angle_increment = abs_inc;
            scan.angle_max       = -p.angle_min_rad;
            reverse_beams        = true;
        }
        else
        {
            const float out_min  = -p.angle_min_rad;
            scan.angle_min       = out_min;
            scan.angle_increment = abs_inc;
            scan.angle_max       = (n > 0u) ? (out_min + abs_inc * static_cast<float>(n - 1u)) : out_min;
        }
    }
    else
    {
        scan.angle_min       = p.angle_min_rad;
        scan.angle_increment = dev_step;
        scan.angle_max       = (n > 0u) ? (p.angle_min_rad + dev_step * static_cast<float>(n - 1u))
                                        : p.angle_min_rad;
    }
    scan.range_min       = p.range_min_m;
    scan.range_max       = p.range_max_m;
    scan.scan_time       = p.scan_end_ns >= p.scan_start_ns
                               ? static_cast<float>(p.scan_end_ns - p.scan_start_ns) * 1e-9f
                               : 0.0f;
    if (p.beam_time_offset_us.size() >= 2u)
    {
        const double span_s =
            static_cast<double>(p.beam_time_offset_us.back() - p.beam_time_offset_us.front()) * 1e-6;
        scan.time_increment = static_cast<float>(span_s / static_cast<double>(p.beam_time_offset_us.size() - 1u));
    }
    scan.ranges.resize(n);
    const float inf             = std::numeric_limits<float>::infinity();
    const bool  has_intensities = (p.intensities.size() == n);
    if (has_intensities) scan.intensities.resize(n);
    for (std::size_t i = 0; i < n; ++i)
    {
        const std::size_t src = reverse_beams ? (n - 1u - i) : i;
        const float       r   = p.ranges_m[src];
        scan.ranges[i]        = (r <= 0.0f || !std::isfinite(r)) ? inf : r;
        if (has_intensities) scan.intensities[i] = p.intensities[src];
    }
    if (!has_intensities) scan.intensities = p.intensities;
    return scan;
}

inline sensor_msgs::msg::Imu toRosImu(const gazebo_sim_link::ImuSampleMsg &p,
                                      const builtin_interfaces::msg::Time &stamp,
                                      const std::string &frame_id)
{
    sensor_msgs::msg::Imu imu;
    imu.header.stamp          = stamp;
    imu.header.frame_id       = frame_id;
    imu.linear_acceleration.x = p.accel_mps2[0];
    imu.linear_acceleration.y = p.accel_mps2[1];
    imu.linear_acceleration.z = p.accel_mps2[2];
    imu.angular_velocity.x    = p.gyro_rad_s[0];
    imu.angular_velocity.y    = p.gyro_rad_s[1];
    imu.angular_velocity.z    = p.gyro_rad_s[2];
    if ((p.flags & gazebo_sim_link::kImuFlagOrientationValid) != 0u)
    {
        imu.orientation.x = p.quat_xyzw[0];
        imu.orientation.y = p.quat_xyzw[1];
        imu.orientation.z = p.quat_xyzw[2];
        imu.orientation.w = p.quat_xyzw[3];
    }
    else
    {
        imu.orientation_covariance[0] = -1.0;
    }
    return imu;
}

inline void toRosDepthMessages(const gazebo_sim_link::DepthFrameMsg &p,
                               const gazebo_sim::Ros2CameraInfoData &tmpl,
                               const builtin_interfaces::msg::Time &stamp,
                               sensor_msgs::msg::Image &img,
                               sensor_msgs::msg::CameraInfo &info)
{
    img.header.stamp    = stamp;
    img.header.frame_id = tmpl.frame_id;
    img.height          = p.height;
    img.width           = p.width;
    img.encoding        = "16UC1";
    img.is_bigendian    = 0u;
    img.step            = p.width * static_cast<uint32_t>(sizeof(uint16_t));
    img.data.resize(p.data_mm.size() * sizeof(uint16_t));
    std::memcpy(img.data.data(), p.data_mm.data(), img.data.size());

    info.header.stamp     = stamp;
    info.header.frame_id  = tmpl.frame_id;
    info.width            = p.width;
    info.height           = p.height;
    info.distortion_model = tmpl.distortion_model;
    info.d                = tmpl.d;
    info.k                = tmpl.k;
    info.r                = tmpl.r;
    info.p                = tmpl.p;
    if (p.intrinsics.has_value() && p.intrinsics->valid())
    {
        info.k = {p.intrinsics->fx, 0.0, p.intrinsics->cx, 0.0, p.intrinsics->fy, p.intrinsics->cy, 0.0, 0.0, 1.0};
        info.p = {p.intrinsics->fx, 0.0, p.intrinsics->cx, 0.0, 0.0, p.intrinsics->fy, p.intrinsics->cy, 0.0,
                  0.0,              0.0, 1.0,              0.0};
    }
}

}  // namespace gzs1_ros2_adapter
