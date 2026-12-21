#pragma once

// Pure C++17, ROS-free and Gazebo-free opt-in loss-accounted GZ_WHEEL_CMD receive trace
// formatter and bounded non-blocking FIFO ring for GazeboSimLinkBridge.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "gazebo_sim_policy/ContactMonitorPolicy.h"

namespace gazebo_sim
{

constexpr std::size_t kDefaultWheelCmdTraceRingCap = 8192u;

struct WheelCmdTraceRecord
{
    uint64_t    recv_seq           = 0u;
    uint64_t    dropped_count      = 0u;
    int64_t     recv_mono_ns       = 0;
    int32_t     slot               = 0;
    uint32_t    raw_bytes          = 0u;
    bool        decoded            = false;
    uint32_t    wire_seq           = 0u;
    uint16_t    wire_sensor_id     = 0u;
    int64_t     wire_stamp_mono_ns = 0;
    double      left_vel_rad_s     = 0.0;
    double      right_vel_rad_s    = 0.0;
    bool        enable             = false;
    uint32_t    watchdog_ms        = 0u;
    std::string outcome;
    std::string reason;
};

inline void appendJsonFiniteOrNull(std::ostringstream &oss, double value)
{
    if (std::isfinite(value))
        oss << value;
    else
        oss << "null";
}

inline std::string formatWheelCmdTraceJsonLine(const WheelCmdTraceRecord &rec)
{
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(6);

    std::string esc_outcome;
    std::string esc_reason;
    appendJsonEscapedString(esc_outcome, rec.outcome);
    appendJsonEscapedString(esc_reason, rec.reason);

    oss << "{\"recv_seq\":" << rec.recv_seq
        << ",\"dropped_count\":" << rec.dropped_count
        << ",\"recv_mono_ns\":" << rec.recv_mono_ns
        << ",\"slot\":" << rec.slot
        << ",\"raw_bytes\":" << rec.raw_bytes
        << ",\"decoded\":" << (rec.decoded ? "true" : "false")
        << ",\"wire_seq\":" << rec.wire_seq
        << ",\"wire_sensor_id\":" << rec.wire_sensor_id
        << ",\"wire_stamp_mono_ns\":" << rec.wire_stamp_mono_ns
        << ",\"left_vel_rad_s\":";
    appendJsonFiniteOrNull(oss, rec.left_vel_rad_s);
    oss << ",\"right_vel_rad_s\":";
    appendJsonFiniteOrNull(oss, rec.right_vel_rad_s);
    oss << ",\"enable\":" << (rec.enable ? "true" : "false")
        << ",\"watchdog_ms\":" << rec.watchdog_ms
        << ",\"outcome\":" << esc_outcome
        << ",\"reason\":" << esc_reason
        << "}\n";
    return oss.str();
}

// Bounded non-blocking FIFO ring that explicitly accounts for every dropped record
// so downstream scorers can detect any trace loss.
class WheelCmdTraceRing
{
public:
    explicit WheelCmdTraceRing(std::size_t capacity = kDefaultWheelCmdTraceRingCap) noexcept
        : capacity_(capacity > 0u ? capacity : 1u)
    {
    }

    bool push(WheelCmdTraceRecord rec)
    {
        if (queue_.size() >= capacity_)
        {
            ++dropped_count_;
            return false;
        }
        rec.dropped_count = dropped_count_;
        queue_.push_back(std::move(rec));
        return true;
    }

    void noteSinkDrop(uint64_t count = 1u) noexcept { dropped_count_ += count; }

    void drainTo(std::vector<WheelCmdTraceRecord> &out)
    {
        out.clear();
        out.reserve(queue_.size());
        while (!queue_.empty())
        {
            out.push_back(std::move(queue_.front()));
            queue_.pop_front();
        }
    }

    bool        empty() const noexcept { return queue_.empty(); }
    std::size_t size() const noexcept { return queue_.size(); }
    uint64_t    droppedCount() const noexcept { return dropped_count_; }

private:
    std::size_t                     capacity_;
    std::deque<WheelCmdTraceRecord> queue_;
    uint64_t                        dropped_count_{0u};
};

}  // namespace gazebo_sim
