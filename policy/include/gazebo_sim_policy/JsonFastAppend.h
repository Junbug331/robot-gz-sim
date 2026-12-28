#pragma once

// Zero-allocation, locale-independent C++17 primitives for hot-path JSON serialization and key lookup.
// Header-only, ROS-free and Gazebo-free.

#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>

namespace gazebo_sim
{

inline void appendInt64Fast(std::string &out, int64_t val)
{
    char buf[32];
    const auto res = std::to_chars(buf, buf + sizeof(buf), val, 10);
    if (res.ec == std::errc{})
    {
        out.append(buf, static_cast<std::size_t>(res.ptr - buf));
    }
}

inline void appendUint64Fast(std::string &out, uint64_t val)
{
    char buf[32];
    const auto res = std::to_chars(buf, buf + sizeof(buf), val, 10);
    if (res.ec == std::errc{})
    {
        out.append(buf, static_cast<std::size_t>(res.ptr - buf));
    }
}

// Appends a fixed-precision floating-point number matching C-locale std::fixed << std::setprecision(p).
inline void appendFixedDoubleFast(std::string &out, double val, int precision)
{
    char buf[64];
    const int n = std::snprintf(buf, sizeof(buf), "%.*f", precision, val);
    if (n > 0 && static_cast<std::size_t>(n) < sizeof(buf))
    {
        out.append(buf, static_cast<std::size_t>(n));
    }
}

// Locates '"<key>":' (or '"<key>":"' when quoted_value=true) using a stack buffer to avoid heap allocation.
// Returns the byte index immediately following the matched prefix, or std::string_view::npos if not found.
inline std::size_t findJsonKeyValueStart(std::string_view json, std::string_view key, bool quoted_value = false) noexcept
{
    const std::size_t suffix_len = quoted_value ? 3u : 2u;
    const std::size_t needle_len = 1u + key.size() + suffix_len;
    if (needle_len <= 64u)
    {
        char needle[64];
        needle[0] = '"';
        if (!key.empty()) std::memcpy(needle + 1u, key.data(), key.size());
        needle[key.size() + 1u] = '"';
        needle[key.size() + 2u] = ':';
        if (quoted_value) needle[key.size() + 3u] = '"';
        const std::size_t pos = json.find(std::string_view(needle, needle_len));
        return (pos == std::string_view::npos) ? std::string_view::npos : (pos + needle_len);
    }
    std::string needle;
    needle.reserve(needle_len);
    needle.push_back('"');
    needle.append(key);
    needle.append(quoted_value ? "\":\"" : "\":");
    const std::size_t pos = json.find(needle);
    return (pos == std::string_view::npos) ? std::string_view::npos : (pos + needle_len);
}

}  // namespace gazebo_sim
