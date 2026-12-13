#pragma once

// Additive, strictly opt-in GZS1 kVersion=1 extension codecs (DepthFrame=8, SimClock=9).
// Pure C++17, ROS-free, and Gazebo-free; reuses the 32-byte Header from GazeboSimLinkMessages.h
// without modifying the core 7 GZS1 message types (1..5, 101, 102) or golden_frames.json.

#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "GazeboSimLinkExtMessages requires a little-endian host");
#else
#error "GazeboSimLinkExtMessages requires __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__"
#endif

namespace gazebo_sim_link
{

inline constexpr std::size_t kDepthFramePayloadHeaderBytes        = 16u;
inline constexpr std::size_t kDepthFramePinholePayloadHeaderBytes = 56u;
inline constexpr uint32_t    kDepthEncoding16UC1Mm                = 1u;
inline constexpr uint32_t    kDepthEncoding16UC1MmPinhole         = 2u;
inline constexpr uint32_t    kMaxDepthPixels                      = 4194304u;
inline constexpr std::size_t kSimClockPayloadBytes                = 16u;

enum class ExtMessageType : uint16_t
{
    DepthFrame = 8,
    SimClock   = 9,
};

struct DepthPinholeIntrinsics
{
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;

    bool valid() const
    {
        return std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) && std::isfinite(cy) && fx > 0.0 && fy > 0.0;
    }
};

struct DepthFrameMsg
{
    uint32_t                              width           = 0u;
    uint32_t                              height          = 0u;
    uint32_t                              encoding_id     = kDepthEncoding16UC1Mm;
    std::optional<DepthPinholeIntrinsics> intrinsics;
    int64_t                               capture_mono_ns = 0;
    std::vector<uint16_t>                 data_mm;
};

struct SimClockMsg
{
    int64_t sim_time_ns = 0;
    bool    paused      = false;
};

namespace detail
{

template <typename T>
inline void putExtLe(std::vector<uint8_t> &buf, T val)
{
    const std::size_t off = buf.size();
    buf.resize(off + sizeof(T));
    std::memcpy(&buf[off], &val, sizeof(T));
}

template <typename T>
inline bool getExtLe(const uint8_t *data, std::size_t size, std::size_t &off, T &out)
{
    if (off + sizeof(T) > size) return false;
    std::memcpy(&out, data + off, sizeof(T));
    off += sizeof(T);
    return true;
}

inline void writeExtHeader(std::vector<uint8_t> &buf, const FrameOrigin &origin, ExtMessageType type,
                           uint32_t payload_bytes)
{
    buf.clear();
    buf.reserve(kHeaderBytes + payload_bytes);
    putExtLe<uint32_t>(buf, kMagic);
    putExtLe<uint16_t>(buf, kVersion);
    putExtLe<uint16_t>(buf, static_cast<uint16_t>(type));
    putExtLe<uint16_t>(buf, origin.sensor_id);
    putExtLe<uint16_t>(buf, 0u);
    putExtLe<uint32_t>(buf, origin.seq);
    putExtLe<int64_t>(buf, origin.stamp_mono_ns);
    putExtLe<uint32_t>(buf, payload_bytes);
    putExtLe<uint32_t>(buf, 0u);
}

inline bool parseExtHeader(const uint8_t *data, std::size_t size, ExtMessageType expected_type, Header &hdr,
                           std::size_t &off, std::string &refusal)
{
    if (!data || size < kHeaderBytes)
    {
        refusal = "size=" + std::to_string(size) + " shorter than 32-byte GZS1 header";
        return false;
    }
    off = 0u;
    if (!getExtLe(data, size, off, hdr.magic) || !getExtLe(data, size, off, hdr.version) ||
        !getExtLe(data, size, off, hdr.type) || !getExtLe(data, size, off, hdr.sensor_id) ||
        !getExtLe(data, size, off, hdr.flags) || !getExtLe(data, size, off, hdr.seq) ||
        !getExtLe(data, size, off, hdr.stamp_mono_ns) || !getExtLe(data, size, off, hdr.payload_bytes) ||
        !getExtLe(data, size, off, hdr.reserved))
    {
        refusal = "truncated GZS1 header size=" + std::to_string(size);
        return false;
    }
    if (hdr.magic != kMagic)
    {
        std::ostringstream oss;
        oss << "magic=0x" << std::hex << hdr.magic << " (expected 0x" << kMagic << ")";
        refusal = oss.str();
        return false;
    }
    if (hdr.version != kVersion)
    {
        refusal = "version=" + std::to_string(hdr.version) + " (expected " + std::to_string(kVersion) + ")";
        return false;
    }
    if (hdr.type != static_cast<uint16_t>(expected_type))
    {
        refusal = "type=" + std::to_string(hdr.type) + " (expected " +
                  std::to_string(static_cast<uint16_t>(expected_type)) + ")";
        return false;
    }
    if (hdr.payload_bytes != size - kHeaderBytes)
    {
        refusal = "payload_bytes=" + std::to_string(hdr.payload_bytes) +
                  " != frame_payload=" + std::to_string(size - kHeaderBytes);
        return false;
    }
    return true;
}

}  // namespace detail

inline std::vector<uint8_t> encodeExtFrame(const FrameOrigin &origin, const DepthFrameMsg &p)
{
    const uint64_t pixels = static_cast<uint64_t>(p.width) * static_cast<uint64_t>(p.height);
    if (p.width == 0u || p.height == 0u || pixels > kMaxDepthPixels ||
        p.data_mm.size() != static_cast<std::size_t>(pixels))
    {
        return {};
    }
    const bool with_pinhole = (p.encoding_id == kDepthEncoding16UC1MmPinhole);
    if (!with_pinhole && p.encoding_id != kDepthEncoding16UC1Mm)
    {
        return {};
    }
    if (with_pinhole)
    {
        if (!p.intrinsics.has_value() || !p.intrinsics->valid() || p.capture_mono_ns <= 0 ||
            origin.stamp_mono_ns <= 0 || p.capture_mono_ns > origin.stamp_mono_ns)
        {
            return {};
        }
    }
    const std::size_t hdr_bytes =
        with_pinhole ? kDepthFramePinholePayloadHeaderBytes : kDepthFramePayloadHeaderBytes;
    const uint32_t payload_bytes =
        static_cast<uint32_t>(hdr_bytes + p.data_mm.size() * sizeof(uint16_t));
    std::vector<uint8_t> buf;
    detail::writeExtHeader(buf, origin, ExtMessageType::DepthFrame, payload_bytes);
    detail::putExtLe<uint32_t>(buf, p.width);
    detail::putExtLe<uint32_t>(buf, p.height);
    detail::putExtLe<uint32_t>(buf, p.encoding_id);
    detail::putExtLe<uint32_t>(buf, 0u);
    if (with_pinhole)
    {
        detail::putExtLe<double>(buf, p.intrinsics->fx);
        detail::putExtLe<double>(buf, p.intrinsics->fy);
        detail::putExtLe<double>(buf, p.intrinsics->cx);
        detail::putExtLe<double>(buf, p.intrinsics->cy);
        detail::putExtLe<int64_t>(buf, p.capture_mono_ns);
    }
    const std::size_t off = buf.size();
    buf.resize(off + p.data_mm.size() * sizeof(uint16_t));
    std::memcpy(&buf[off], p.data_mm.data(), p.data_mm.size() * sizeof(uint16_t));
    return buf;
}

inline std::vector<uint8_t> encodeExtFrame(const FrameOrigin &origin, const SimClockMsg &p)
{
    if (p.sim_time_ns < 0) return {};
    std::vector<uint8_t> buf;
    detail::writeExtHeader(buf, origin, ExtMessageType::SimClock, static_cast<uint32_t>(kSimClockPayloadBytes));
    detail::putExtLe<int64_t>(buf, p.sim_time_ns);
    detail::putExtLe<uint32_t>(buf, p.paused ? 1u : 0u);
    detail::putExtLe<uint32_t>(buf, 0u);
    return buf;
}

inline std::optional<Decoded<DepthFrameMsg>> decodeDepthFrame(const uint8_t *frame, std::size_t size,
                                                              std::string &refusal)
{
    Header      hdr;
    std::size_t off = 0u;
    if (!detail::parseExtHeader(frame, size, ExtMessageType::DepthFrame, hdr, off, refusal)) return std::nullopt;
    if (hdr.payload_bytes < kDepthFramePayloadHeaderBytes)
    {
        refusal = "DepthFrame payload_bytes=" + std::to_string(hdr.payload_bytes) + " < 16";
        return std::nullopt;
    }
    DepthFrameMsg msg;
    uint32_t      reserved = 0u;
    if (!detail::getExtLe(frame, size, off, msg.width) || !detail::getExtLe(frame, size, off, msg.height) ||
        !detail::getExtLe(frame, size, off, msg.encoding_id) || !detail::getExtLe(frame, size, off, reserved))
    {
        refusal = "truncated DepthFrame header";
        return std::nullopt;
    }
    if (msg.width == 0u || msg.height == 0u)
    {
        refusal = "DepthFrame dimensions must be non-zero (" + std::to_string(msg.width) + "x" +
                  std::to_string(msg.height) + ")";
        return std::nullopt;
    }
    const uint64_t pixels = static_cast<uint64_t>(msg.width) * static_cast<uint64_t>(msg.height);
    if (pixels > kMaxDepthPixels)
    {
        refusal = "DepthFrame pixel count=" + std::to_string(pixels) + " exceeds cap " +
                  std::to_string(kMaxDepthPixels);
        return std::nullopt;
    }
    if (msg.encoding_id != kDepthEncoding16UC1Mm && msg.encoding_id != kDepthEncoding16UC1MmPinhole)
    {
        refusal = "DepthFrame encoding_id=" + std::to_string(msg.encoding_id) +
                  " (expected 1=16UC1_MM or 2=16UC1_MM_PINHOLE)";
        return std::nullopt;
    }
    if (reserved != 0u)
    {
        refusal = "DepthFrame reserved=" + std::to_string(reserved) + " (expected 0)";
        return std::nullopt;
    }
    const bool        with_pinhole = (msg.encoding_id == kDepthEncoding16UC1MmPinhole);
    const std::size_t hdr_bytes =
        with_pinhole ? kDepthFramePinholePayloadHeaderBytes : kDepthFramePayloadHeaderBytes;
    const std::size_t expected_payload = hdr_bytes + static_cast<std::size_t>(pixels) * sizeof(uint16_t);
    if (hdr.payload_bytes != expected_payload)
    {
        refusal = "DepthFrame payload_bytes=" + std::to_string(hdr.payload_bytes) +
                  " != expected " + std::to_string(expected_payload);
        return std::nullopt;
    }
    if (with_pinhole)
    {
        DepthPinholeIntrinsics intr{};
        int64_t                capture_ns = 0;
        if (!detail::getExtLe(frame, size, off, intr.fx) || !detail::getExtLe(frame, size, off, intr.fy) ||
            !detail::getExtLe(frame, size, off, intr.cx) || !detail::getExtLe(frame, size, off, intr.cy) ||
            !detail::getExtLe(frame, size, off, capture_ns))
        {
            refusal = "truncated DepthFrame pinhole metadata";
            return std::nullopt;
        }
        if (!intr.valid())
        {
            refusal = "DepthFrame pinhole intrinsics must be finite with fx>0 and fy>0";
            return std::nullopt;
        }
        if (hdr.stamp_mono_ns <= 0 || capture_ns <= 0 || capture_ns > hdr.stamp_mono_ns)
        {
            refusal = "DepthFrame capture_mono_ns=" + std::to_string(capture_ns) +
                      " violates 0 < capture_mono_ns <= stamp_mono_ns=" + std::to_string(hdr.stamp_mono_ns);
            return std::nullopt;
        }
        msg.intrinsics      = intr;
        msg.capture_mono_ns = capture_ns;
    }
    msg.data_mm.resize(static_cast<std::size_t>(pixels));
    std::memcpy(msg.data_mm.data(), frame + off, static_cast<std::size_t>(pixels) * sizeof(uint16_t));
    return Decoded<DepthFrameMsg>{hdr, std::move(msg)};
}

inline std::optional<Decoded<SimClockMsg>> decodeSimClock(const uint8_t *frame, std::size_t size,
                                                          std::string &refusal)
{
    Header      hdr;
    std::size_t off = 0u;
    if (!detail::parseExtHeader(frame, size, ExtMessageType::SimClock, hdr, off, refusal)) return std::nullopt;
    if (hdr.payload_bytes != kSimClockPayloadBytes)
    {
        refusal = "SimClock payload_bytes=" + std::to_string(hdr.payload_bytes) + " (expected 16)";
        return std::nullopt;
    }
    SimClockMsg msg;
    uint32_t    paused_u32 = 0u;
    uint32_t    reserved   = 0u;
    if (!detail::getExtLe(frame, size, off, msg.sim_time_ns) || !detail::getExtLe(frame, size, off, paused_u32) ||
        !detail::getExtLe(frame, size, off, reserved))
    {
        refusal = "truncated SimClock payload";
        return std::nullopt;
    }
    if (msg.sim_time_ns < 0)
    {
        refusal = "SimClock sim_time_ns=" + std::to_string(msg.sim_time_ns) + " must be >= 0";
        return std::nullopt;
    }
    if (paused_u32 > 1u)
    {
        refusal = "SimClock paused=" + std::to_string(paused_u32) + " (expected 0 or 1)";
        return std::nullopt;
    }
    if (reserved != 0u)
    {
        refusal = "SimClock reserved=" + std::to_string(reserved) + " (expected 0)";
        return std::nullopt;
    }
    msg.paused = (paused_u32 != 0u);
    return Decoded<SimClockMsg>{hdr, msg};
}

}  // namespace gazebo_sim_link
