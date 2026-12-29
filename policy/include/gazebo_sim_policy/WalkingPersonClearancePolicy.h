#pragma once

// Pure C++17, ROS-free and Gazebo-free body-part collider classification and
// clearance aggregation for WalkingPersonPlugin truth telemetry.

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <string_view>

namespace gazebo_sim
{

enum class WalkingBodyPart : uint8_t
{
    Trunk = 0,
    Legs  = 1,
    Arms  = 2,
};

struct WalkingBodyClearances
{
    bool   valid     = false;
    bool   has_trunk = false;
    bool   has_legs  = false;
    bool   has_arms  = false;
    double trunk_m   = 0.0;
    double legs_m    = 0.0;
    double arms_m    = 0.0;
    double min_m     = 0.0;
};

namespace detail
{

inline bool containsAsciiIcase(std::string_view hay, std::string_view needle) noexcept
{
    if (needle.empty() || needle.size() > hay.size()) return false;
    for (std::size_t i = 0u; i + needle.size() <= hay.size(); ++i)
    {
        bool match = true;
        for (std::size_t j = 0u; j < needle.size(); ++j)
        {
            const unsigned char a = static_cast<unsigned char>(hay[i + j]);
            const unsigned char b = static_cast<unsigned char>(needle[j]);
            if (std::tolower(a) != std::tolower(b))
            {
                match = false;
                break;
            }
        }
        if (match) return true;
    }
    return false;
}

inline bool matchWalkingBodyPartToken(std::string_view name, WalkingBodyPart &out) noexcept
{
    if (name.empty()) return false;
    if (containsAsciiIcase(name, "leg") || containsAsciiIcase(name, "foot") ||
        containsAsciiIcase(name, "calf") || containsAsciiIcase(name, "thigh") ||
        containsAsciiIcase(name, "ankle"))
    {
        out = WalkingBodyPart::Legs;
        return true;
    }
    if (containsAsciiIcase(name, "arm") || containsAsciiIcase(name, "hand") ||
        containsAsciiIcase(name, "shoulder") || containsAsciiIcase(name, "elbow"))
    {
        out = WalkingBodyPart::Arms;
        return true;
    }
    return false;
}

}  // namespace detail

// Classify a collider's body part by collision name first (handles single-link models such as
// link "body" with collisions "left_leg"/"right_leg"), then link name, defaulting to Trunk.
inline WalkingBodyPart classifyWalkingBodyPart(std::string_view link_name, std::string_view collision_name) noexcept
{
    WalkingBodyPart part = WalkingBodyPart::Trunk;
    if (detail::matchWalkingBodyPartToken(collision_name, part)) return part;
    if (detail::matchWalkingBodyPartToken(link_name, part)) return part;
    return WalkingBodyPart::Trunk;
}

// Aggregate minimum distances across whichever body-part categories exist on the actor model.
// Emits valid=true and exact min_m whenever at least one collider distance is finite.
inline WalkingBodyClearances aggregateWalkingBodyClearances(double min_trunk_m,
                                                            double min_legs_m,
                                                            double min_arms_m) noexcept
{
    WalkingBodyClearances out{};
    double                overall_min = std::numeric_limits<double>::infinity();
    if (std::isfinite(min_trunk_m))
    {
        out.has_trunk = true;
        out.trunk_m   = min_trunk_m;
        overall_min   = std::min(overall_min, min_trunk_m);
    }
    if (std::isfinite(min_legs_m))
    {
        out.has_legs = true;
        out.legs_m   = min_legs_m;
        overall_min  = std::min(overall_min, min_legs_m);
    }
    if (std::isfinite(min_arms_m))
    {
        out.has_arms = true;
        out.arms_m   = min_arms_m;
        overall_min  = std::min(overall_min, min_arms_m);
    }
    if (std::isfinite(overall_min))
    {
        out.valid = true;
        out.min_m = overall_min;
    }
    return out;
}

inline void appendWalkingClearanceJson(std::string &out, const WalkingBodyClearances &clr)
{
    if (!clr.valid) return;
    char buf[128];
    if (clr.has_trunk)
    {
        const int n = std::snprintf(buf, sizeof(buf), ",\"clearance_trunk_m\":%.4f", clr.trunk_m);
        if (n > 0 && static_cast<std::size_t>(n) < sizeof(buf)) out.append(buf, static_cast<std::size_t>(n));
    }
    if (clr.has_legs)
    {
        const int n = std::snprintf(buf, sizeof(buf), ",\"clearance_legs_m\":%.4f", clr.legs_m);
        if (n > 0 && static_cast<std::size_t>(n) < sizeof(buf)) out.append(buf, static_cast<std::size_t>(n));
    }
    if (clr.has_arms)
    {
        const int n = std::snprintf(buf, sizeof(buf), ",\"clearance_arms_m\":%.4f", clr.arms_m);
        if (n > 0 && static_cast<std::size_t>(n) < sizeof(buf)) out.append(buf, static_cast<std::size_t>(n));
    }
    const int mn = std::snprintf(buf, sizeof(buf), ",\"clearance_min_m\":%.4f", clr.min_m);
    if (mn > 0 && static_cast<std::size_t>(mn) < sizeof(buf)) out.append(buf, static_cast<std::size_t>(mn));
}

}  // namespace gazebo_sim
