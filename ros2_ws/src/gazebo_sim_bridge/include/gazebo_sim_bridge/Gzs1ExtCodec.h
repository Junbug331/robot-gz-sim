#pragma once

// Simulator-side additive GZS1 kVersion=1 extension encoders (DepthFrame=8, SimClock=9).
// Wire-identical to sim/robot-gz-sim/cpp/include/gazebo_sim_link/GazeboSimLinkExtMessages.h.

#include "gazebo_sim_bridge/Gzs1Codec.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace gazebo_sim_bridge
{

inline constexpr uint16_t    kGzs1ExtTypeDepthFrame              = 8u;
inline constexpr uint16_t    kGzs1ExtTypeSimClock                = 9u;
inline constexpr uint32_t    kGzs1DepthEncoding16UC1Mm           = 1u;
inline constexpr uint32_t    kGzs1DepthEncoding16UC1MmPinhole    = 2u;
inline constexpr uint32_t    kGzs1MaxDepthPixels                 = 4194304u;
inline constexpr std::size_t kGzs1DepthPayloadHeaderBytes        = 16u;
inline constexpr std::size_t kGzs1DepthPinholePayloadHeaderBytes = 56u;
inline constexpr std::size_t kGzs1SimClockPayloadBytes           = 16u;

namespace detail
{
template <typename T>
inline void putExtLe(std::vector<uint8_t> &buf, T val)
{
    const std::size_t off = buf.size();
    buf.resize(off + sizeof(T));
    std::memcpy(&buf[off], &val, sizeof(T));
}

inline void writeExtHeader(std::vector<uint8_t> &buf, const Gzs1Origin &origin, uint16_t ext_type,
                           uint32_t payload_bytes)
{
    buf.clear();
    buf.reserve(kGzs1HeaderBytes + payload_bytes);
    putExtLe<uint32_t>(buf, kGzs1Magic);
    putExtLe<uint16_t>(buf, kGzs1Version);
    putExtLe<uint16_t>(buf, ext_type);
    putExtLe<uint16_t>(buf, origin.sensor_id);
    putExtLe<uint16_t>(buf, 0u);
    putExtLe<uint32_t>(buf, origin.seq);
    putExtLe<int64_t>(buf, origin.stamp_mono_ns);
    putExtLe<uint32_t>(buf, payload_bytes);
    putExtLe<uint32_t>(buf, 0u);
}
}  // namespace detail

inline bool encodeSimClockExtInto(const Gzs1Origin &origin, int64_t sim_time_ns, bool paused, std::vector<uint8_t> &buf)
{
    if (sim_time_ns < 0)
    {
        buf.clear();
        return false;
    }
    detail::writeExtHeader(buf, origin, kGzs1ExtTypeSimClock, static_cast<uint32_t>(kGzs1SimClockPayloadBytes));
    detail::putExtLe<int64_t>(buf, sim_time_ns);
    detail::putExtLe<uint32_t>(buf, paused ? 1u : 0u);
    detail::putExtLe<uint32_t>(buf, 0u);
    return true;
}

inline std::vector<uint8_t> encodeSimClockExt(const Gzs1Origin &origin, int64_t sim_time_ns, bool paused)
{
    std::vector<uint8_t> buf;
    encodeSimClockExtInto(origin, sim_time_ns, paused, buf);
    return buf;
}

inline bool encodeDepthFrame16UC1MmExtInto(const Gzs1Origin &origin, uint32_t width, uint32_t height,
                                           const void *mm_bytes, std::size_t mm_byte_len, std::vector<uint8_t> &buf)
{
    const uint64_t pixels = static_cast<uint64_t>(width) * static_cast<uint64_t>(height);
    const uint64_t need   = pixels * sizeof(uint16_t);
    if (width == 0u || height == 0u || pixels > kGzs1MaxDepthPixels || !mm_bytes || mm_byte_len != need)
    {
        buf.clear();
        return false;
    }
    const uint32_t payload_bytes = static_cast<uint32_t>(kGzs1DepthPayloadHeaderBytes + need);
    detail::writeExtHeader(buf, origin, kGzs1ExtTypeDepthFrame, payload_bytes);
    detail::putExtLe<uint32_t>(buf, width);
    detail::putExtLe<uint32_t>(buf, height);
    detail::putExtLe<uint32_t>(buf, kGzs1DepthEncoding16UC1Mm);
    detail::putExtLe<uint32_t>(buf, 0u);
    const std::size_t off = buf.size();
    buf.resize(off + static_cast<std::size_t>(need));
    std::memcpy(&buf[off], mm_bytes, static_cast<std::size_t>(need));
    return true;
}

inline std::vector<uint8_t> encodeDepthFrame16UC1MmExt(const Gzs1Origin &origin, uint32_t width, uint32_t height,
                                                       const void *mm_bytes, std::size_t mm_byte_len)
{
    std::vector<uint8_t> buf;
    encodeDepthFrame16UC1MmExtInto(origin, width, height, mm_bytes, mm_byte_len, buf);
    return buf;
}

inline std::vector<uint8_t> encodeDepthFrameFloatMetersExt(const Gzs1Origin &origin, uint32_t width, uint32_t height,
                                                           const void *float_bytes, std::size_t float_byte_len)
{
    const uint64_t pixels = static_cast<uint64_t>(width) * static_cast<uint64_t>(height);
    if (width == 0u || height == 0u || pixels > kGzs1MaxDepthPixels || !float_bytes ||
        float_byte_len != pixels * sizeof(float))
    {
        return {};
    }
    std::vector<uint16_t> mm(static_cast<std::size_t>(pixels), 0u);
    const auto           *src = static_cast<const uint8_t *>(float_bytes);
    for (std::size_t i = 0; i < mm.size(); ++i)
    {
        float m = 0.0f;
        std::memcpy(&m, src + i * sizeof(float), sizeof(float));
        if (std::isfinite(m) && m > 0.0f)
        {
            const double scaled = std::clamp(static_cast<double>(m) * 1000.0, 0.0, 65535.0);
            mm[i]               = static_cast<uint16_t>(std::llround(scaled));
        }
    }
    return encodeDepthFrame16UC1MmExt(origin, width, height, mm.data(), mm.size() * sizeof(uint16_t));
}

inline bool encodeDepthFrame16UC1MmPinholeExtInto(const Gzs1Origin &origin, uint32_t width, uint32_t height,
                                                  double fx, double fy, double cx, double cy,
                                                  int64_t capture_mono_ns, const void *mm_bytes,
                                                  std::size_t mm_byte_len, std::vector<uint8_t> &buf)
{
    const uint64_t pixels = static_cast<uint64_t>(width) * static_cast<uint64_t>(height);
    const uint64_t need   = pixels * sizeof(uint16_t);
    if (width == 0u || height == 0u || pixels > kGzs1MaxDepthPixels || !mm_bytes || mm_byte_len != need ||
        !std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(cx) || !std::isfinite(cy) || fx <= 0.0 ||
        fy <= 0.0 || capture_mono_ns <= 0 || origin.stamp_mono_ns <= 0 || capture_mono_ns > origin.stamp_mono_ns)
    {
        buf.clear();
        return false;
    }
    const uint32_t payload_bytes = static_cast<uint32_t>(kGzs1DepthPinholePayloadHeaderBytes + need);
    detail::writeExtHeader(buf, origin, kGzs1ExtTypeDepthFrame, payload_bytes);
    detail::putExtLe<uint32_t>(buf, width);
    detail::putExtLe<uint32_t>(buf, height);
    detail::putExtLe<uint32_t>(buf, kGzs1DepthEncoding16UC1MmPinhole);
    detail::putExtLe<uint32_t>(buf, 0u);
    detail::putExtLe<double>(buf, fx);
    detail::putExtLe<double>(buf, fy);
    detail::putExtLe<double>(buf, cx);
    detail::putExtLe<double>(buf, cy);
    detail::putExtLe<int64_t>(buf, capture_mono_ns);
    const std::size_t off = buf.size();
    buf.resize(off + static_cast<std::size_t>(need));
    std::memcpy(&buf[off], mm_bytes, static_cast<std::size_t>(need));
    return true;
}

inline std::vector<uint8_t> encodeDepthFrame16UC1MmPinholeExt(const Gzs1Origin &origin, uint32_t width, uint32_t height,
                                                              double fx, double fy, double cx, double cy,
                                                              int64_t capture_mono_ns, const void *mm_bytes,
                                                              std::size_t mm_byte_len)
{
    std::vector<uint8_t> buf;
    encodeDepthFrame16UC1MmPinholeExtInto(origin, width, height, fx, fy, cx, cy, capture_mono_ns, mm_bytes,
                                         mm_byte_len, buf);
    return buf;
}

inline std::vector<uint8_t> encodeDepthFrameFloatMetersPinholeExt(const Gzs1Origin &origin, uint32_t width,
                                                                  uint32_t height, double fx, double fy, double cx,
                                                                  double cy, int64_t capture_mono_ns,
                                                                  const void *float_bytes, std::size_t float_byte_len)
{
    const uint64_t pixels = static_cast<uint64_t>(width) * static_cast<uint64_t>(height);
    if (width == 0u || height == 0u || pixels > kGzs1MaxDepthPixels || !float_bytes ||
        float_byte_len != pixels * sizeof(float) || !std::isfinite(fx) || !std::isfinite(fy) ||
        !std::isfinite(cx) || !std::isfinite(cy) || fx <= 0.0 || fy <= 0.0 || capture_mono_ns <= 0 ||
        origin.stamp_mono_ns <= 0 || capture_mono_ns > origin.stamp_mono_ns)
    {
        return {};
    }
    std::vector<uint16_t> mm(static_cast<std::size_t>(pixels), 0u);
    const auto           *src = static_cast<const uint8_t *>(float_bytes);
    for (std::size_t i = 0; i < mm.size(); ++i)
    {
        float m = 0.0f;
        std::memcpy(&m, src + i * sizeof(float), sizeof(float));
        if (std::isfinite(m) && m > 0.0f)
        {
            const double scaled = std::clamp(static_cast<double>(m) * 1000.0, 0.0, 65535.0);
            mm[i]               = static_cast<uint16_t>(std::llround(scaled));
        }
    }
    return encodeDepthFrame16UC1MmPinholeExt(origin, width, height, fx, fy, cx, cy, capture_mono_ns, mm.data(),
                                             mm.size() * sizeof(uint16_t));
}

}  // namespace gazebo_sim_bridge
