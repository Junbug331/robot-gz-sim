#pragma once

// Pure C++17, ROS-free and Gazebo-free wire codec and clock-domain helpers for
// fast-forward simulated-time stamping and deterministic lockstep stepping ("GZST").
//
// Multiplexed on the existing clock_sync_port (26594, ZMQ_REP) alongside Cristian clock sync
// ("GZCS", 0x53435A47) so zero new host ports are exposed.

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>

namespace gazebo_sim
{

// Additive GZS1 header flag bits:
//   bit 1 (kGzs1HeaderFlagSimTime): header.stamp_mono_ns (and scan/capture stamps) are Gazebo sim nanoseconds.
//   bit 2 (kGzs1HeaderFlagSimShutdown): final MSG_SIM_CLOCK emitted during clean simulator teardown.
inline constexpr uint16_t kGzs1HeaderFlagSimTime     = 1u << 1;
inline constexpr uint16_t kGzs1HeaderFlagSimShutdown = 1u << 2;

// "GZST" little-endian magic for Lockstep Step Control REQ/REP on clock_sync_port (26594).
inline constexpr uint32_t    kSimStepMagic      = 0x54535A47u;
inline constexpr uint16_t    kSimStepVersion    = 1u;
inline constexpr std::size_t kSimStepReqBytes   = 24u;
inline constexpr std::size_t kSimStepRepBytes   = 72u;
inline constexpr uint32_t    kSimStepMaxSteps   = 10000u;
inline constexpr uint32_t    kSimStepDefaultTimeoutMs = 5000u;
inline constexpr uint32_t    kSimStepMaxTimeoutMs     = 60000u;

inline constexpr uint32_t kSimStepReqFlagDrainCmds = 1u << 0;

enum class SimStepOp : uint16_t
{
    Query   = 1,
    Step    = 2,
    Pause   = 3,
    Unpause = 4,
};

enum class SimStepStatus : uint16_t
{
    Ok               = 0,
    InvalidRequest   = 1,
    NotEnabled       = 2,
    GazeboCallFailed = 3,
    Timeout          = 4,
    ShuttingDown     = 5,
};

struct SimStepRequest
{
    uint16_t  version    = kSimStepVersion;
    SimStepOp op         = SimStepOp::Query;
    uint32_t  step_seq   = 0u;
    uint32_t  steps      = 0u;
    uint32_t  timeout_ms = kSimStepDefaultTimeoutMs;
    uint32_t  flags      = kSimStepReqFlagDrainCmds;
};

struct SimStepReply
{
    uint16_t      version        = kSimStepVersion;
    SimStepStatus status         = SimStepStatus::Ok;
    uint32_t      step_seq       = 0u;
    uint32_t      steps_executed = 0u;
    int64_t       sim_time_ns    = 0;
    uint32_t      wheel_seq      = 0u;
    uint32_t      lidar0_seq     = 0u;
    uint32_t      lidar1_seq     = 0u;
    uint32_t      imu_seq        = 0u;
    uint32_t      arm_seq        = 0u;
    uint32_t      gripper_seq    = 0u;
    uint32_t      depth0_seq     = 0u;
    uint32_t      depth1_seq     = 0u;
    uint32_t      camera0_seq    = 0u;
    uint32_t      camera1_seq    = 0u;
    uint64_t      wall_step_us   = 0u;
};

namespace detail
{
template <typename T>
inline void putStepLe(uint8_t *dst, std::size_t &off, T val)
{
    std::memcpy(dst + off, &val, sizeof(T));
    off += sizeof(T);
}

template <typename T>
inline void getStepLe(const uint8_t *src, std::size_t &off, T &out)
{
    std::memcpy(&out, src + off, sizeof(T));
    off += sizeof(T);
}
}  // namespace detail

inline std::array<uint8_t, kSimStepReqBytes> encodeSimStepRequest(const SimStepRequest &req)
{
    std::array<uint8_t, kSimStepReqBytes> out{};
    std::size_t                           off = 0u;
    detail::putStepLe<uint32_t>(out.data(), off, kSimStepMagic);
    detail::putStepLe<uint16_t>(out.data(), off, req.version);
    detail::putStepLe<uint16_t>(out.data(), off, static_cast<uint16_t>(req.op));
    detail::putStepLe<uint32_t>(out.data(), off, req.step_seq);
    detail::putStepLe<uint32_t>(out.data(), off, req.steps);
    detail::putStepLe<uint32_t>(out.data(), off, req.timeout_ms);
    detail::putStepLe<uint32_t>(out.data(), off, req.flags);
    return out;
}

inline std::optional<SimStepRequest> decodeSimStepRequest(const uint8_t *data, std::size_t size, std::string &why)
{
    if (!data || size != kSimStepReqBytes)
    {
        why = "size=" + std::to_string(size) + " (expected " + std::to_string(kSimStepReqBytes) + ")";
        return std::nullopt;
    }
    std::size_t off     = 0u;
    uint32_t    magic   = 0u;
    uint16_t    version = 0u;
    uint16_t    raw_op  = 0u;
    SimStepRequest req{};
    detail::getStepLe(data, off, magic);
    detail::getStepLe(data, off, version);
    detail::getStepLe(data, off, raw_op);
    detail::getStepLe(data, off, req.step_seq);
    detail::getStepLe(data, off, req.steps);
    detail::getStepLe(data, off, req.timeout_ms);
    detail::getStepLe(data, off, req.flags);
    if (magic != kSimStepMagic)
    {
        why = "magic mismatch";
        return std::nullopt;
    }
    if (version != kSimStepVersion)
    {
        why = "unsupported version=" + std::to_string(version);
        return std::nullopt;
    }
    if (raw_op < static_cast<uint16_t>(SimStepOp::Query) || raw_op > static_cast<uint16_t>(SimStepOp::Unpause))
    {
        why = "unsupported op=" + std::to_string(raw_op);
        return std::nullopt;
    }
    req.version = version;
    req.op      = static_cast<SimStepOp>(raw_op);
    if (req.op == SimStepOp::Step && (req.steps == 0u || req.steps > kSimStepMaxSteps))
    {
        why = "steps=" + std::to_string(req.steps) + " outside 1.." + std::to_string(kSimStepMaxSteps);
        return std::nullopt;
    }
    return req;
}

inline std::array<uint8_t, kSimStepRepBytes> encodeSimStepReply(const SimStepReply &rep)
{
    std::array<uint8_t, kSimStepRepBytes> out{};
    std::size_t                           off = 0u;
    detail::putStepLe<uint32_t>(out.data(), off, kSimStepMagic);
    detail::putStepLe<uint16_t>(out.data(), off, rep.version);
    detail::putStepLe<uint16_t>(out.data(), off, static_cast<uint16_t>(rep.status));
    detail::putStepLe<uint32_t>(out.data(), off, rep.step_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.steps_executed);
    detail::putStepLe<int64_t>(out.data(), off, rep.sim_time_ns);
    detail::putStepLe<uint32_t>(out.data(), off, rep.wheel_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.lidar0_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.lidar1_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.imu_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.arm_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.gripper_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.depth0_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.depth1_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.camera0_seq);
    detail::putStepLe<uint32_t>(out.data(), off, rep.camera1_seq);
    detail::putStepLe<uint64_t>(out.data(), off, rep.wall_step_us);
    return out;
}

inline std::optional<SimStepReply> decodeSimStepReply(const uint8_t *data, std::size_t size, std::string &why)
{
    if (!data || size != kSimStepRepBytes)
    {
        why = "size=" + std::to_string(size) + " (expected " + std::to_string(kSimStepRepBytes) + ")";
        return std::nullopt;
    }
    std::size_t  off        = 0u;
    uint32_t     magic      = 0u;
    uint16_t     version    = 0u;
    uint16_t     raw_status = 0u;
    SimStepReply rep{};
    detail::getStepLe(data, off, magic);
    detail::getStepLe(data, off, version);
    detail::getStepLe(data, off, raw_status);
    detail::getStepLe(data, off, rep.step_seq);
    detail::getStepLe(data, off, rep.steps_executed);
    detail::getStepLe(data, off, rep.sim_time_ns);
    detail::getStepLe(data, off, rep.wheel_seq);
    detail::getStepLe(data, off, rep.lidar0_seq);
    detail::getStepLe(data, off, rep.lidar1_seq);
    detail::getStepLe(data, off, rep.imu_seq);
    detail::getStepLe(data, off, rep.arm_seq);
    detail::getStepLe(data, off, rep.gripper_seq);
    detail::getStepLe(data, off, rep.depth0_seq);
    detail::getStepLe(data, off, rep.depth1_seq);
    detail::getStepLe(data, off, rep.camera0_seq);
    detail::getStepLe(data, off, rep.camera1_seq);
    detail::getStepLe(data, off, rep.wall_step_us);
    if (magic != kSimStepMagic)
    {
        why = "magic mismatch";
        return std::nullopt;
    }
    if (version != kSimStepVersion)
    {
        why = "unsupported version=" + std::to_string(version);
        return std::nullopt;
    }
    if (raw_status > static_cast<uint16_t>(SimStepStatus::ShuttingDown))
    {
        why = "unsupported status=" + std::to_string(raw_status);
        return std::nullopt;
    }
    rep.version = version;
    rep.status  = static_cast<SimStepStatus>(raw_status);
    return rep;
}

inline uint32_t resolveSimStepTimeoutMs(uint32_t requested_ms)
{
    if (requested_ms == 0u) return kSimStepDefaultTimeoutMs;
    return requested_ms > kSimStepMaxTimeoutMs ? kSimStepMaxTimeoutMs : requested_ms;
}

// Resolve authoritative "now" clock [ns] for command wire freshness checks.
// In pure sim-time clock mode, commands are stamped in simulated nanoseconds and compared
// against the simulator's current simulated clock; otherwise host CLOCK_MONOTONIC is used.
inline int64_t resolveCommandFreshnessClockNs(bool use_sim_time_clock, int64_t latest_sim_ns, int64_t steady_now_ns)
{
    if (use_sim_time_clock) return latest_sim_ns;
    return steady_now_ns;
}

}  // namespace gazebo_sim
