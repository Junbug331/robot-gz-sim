#pragma once

// Pure C++17 Ground Truth JSON suffix formatters, person-truth parser, and
// zero-copy suffix splicer for GazeboSimLinkBridge.

#include "gazebo_sim_policy/ContactMonitorCore.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace gazebo_sim
{

// Format per-sensor LiDAR range bias suffix: ,"lidar_range_bias_m":{"0":0.001234,"1":-0.000567}
inline std::string formatLidarRangeBiasGtSuffix(const std::array<bool, 2> &has_bias,
                                                const std::array<double, 2> &bias_m)
{
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << ",\"lidar_range_bias_m\":{" << std::fixed << std::setprecision(6);
    bool first = true;
    for (std::size_t i = 0u; i < has_bias.size(); ++i)
    {
        if (!has_bias[i] || !std::isfinite(bias_m[i])) continue;
        if (!first) oss << ',';
        first              = false;
        const double round = std::abs(bias_m[i]) < 0.5e-6 ? 0.0 : bias_m[i];
        oss << '"' << i << "\":" << round;
    }
    oss << '}';
    return oss.str();
}

inline std::string formatContactMonitorHeartbeatGtSuffix(uint64_t body_hb_seq,
                                                         int64_t  body_hb_sim_ns,
                                                         uint64_t wc_hb_seq,
                                                         int64_t  wc_hb_sim_ns)
{
    if (body_hb_seq == 0u && wc_hb_seq == 0u) return {};
    std::string out;
    out.reserve(128u);
    if (body_hb_seq > 0u)
    {
        out.append(",\"contact_monitor_alive\":true,\"contact_monitor_hb_seq\":");
        out.append(std::to_string(body_hb_seq));
        out.append(",\"contact_monitor_hb_sim_ns\":");
        out.append(std::to_string(body_hb_sim_ns));
    }
    if (wc_hb_seq > 0u)
    {
        out.append(",\"wc_monitor_alive\":true,\"wc_monitor_hb_seq\":");
        out.append(std::to_string(wc_hb_seq));
        out.append(",\"wc_monitor_hb_sim_ns\":");
        out.append(std::to_string(wc_hb_sim_ns));
    }
    return out;
}

inline std::string formatSimReadyGtSuffix(bool sim_ready)
{
    return sim_ready ? ",\"sim_ready\":true" : ",\"sim_ready\":false";
}

inline bool extractJsonDoubleField(std::string_view json, std::string_view key, double &out_val) noexcept
{
    std::string needle;
    needle.reserve(key.size() + 3u);
    needle.push_back('"');
    needle.append(key);
    needle.append("\":");
    const std::size_t pos = json.find(needle);
    if (pos == std::string_view::npos) return false;
    std::size_t i = pos + needle.size();
    while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
    if (i >= json.size()) return false;
    std::size_t end = i;
    while (end < json.size())
    {
        const char ch = json[end];
        if ((ch >= '0' && ch <= '9') || ch == '-' || ch == '+' || ch == '.' || ch == 'e' || ch == 'E')
            ++end;
        else
            break;
    }
    if (end == i) return false;
    std::string  tmp(json.data() + i, end - i);
    char        *parse_end = nullptr;
    const double val       = std::strtod(tmp.c_str(), &parse_end);
    if (!parse_end || parse_end != tmp.c_str() + tmp.size() || !std::isfinite(val)) return false;
    out_val = val;
    return true;
}

inline bool extractJsonStringField(std::string_view json, std::string_view key, std::string &out_val)
{
    std::string needle;
    needle.reserve(key.size() + 4u);
    needle.push_back('"');
    needle.append(key);
    needle.append("\":\"");
    const std::size_t pos = json.find(needle);
    if (pos == std::string_view::npos) return false;
    std::size_t i = pos + needle.size();
    std::string parsed;
    bool        escaped = false;
    while (i < json.size())
    {
        const char ch = json[i++];
        if (escaped)
        {
            parsed.push_back(ch);
            escaped = false;
            continue;
        }
        if (ch == '\\')
        {
            escaped = true;
            continue;
        }
        if (ch == '"')
        {
            out_val.swap(parsed);
            return true;
        }
        parsed.push_back(ch);
    }
    return false;
}

struct ParsedPersonTruth
{
    int64_t     sim_ns               = 0;
    std::string id;
    std::string model;
    std::string role                 = "person";
    double      world_t_person_x_m   = 0.0;
    double      world_t_person_y_m   = 0.0;
    double      world_t_person_z_m   = 0.0;
    double      world_yaw_person_rad = 0.0;
    double      world_vx_mps         = 0.0;
    double      world_vy_mps         = 0.0;
    double      speed_mps            = 0.0;
    bool        has_actor_world      = false;
    double      actor_world_x_m      = 0.0;
    double      actor_world_y_m      = 0.0;
    double      actor_world_z_m      = 0.0;
    double      actor_world_yaw_rad  = 0.0;
    int64_t     actor_render_sim_ns  = 0;
};

// Parse a /gazebo_sim/person_truth JSON message (scoring-only, never tracker input).
inline bool parsePersonTruthJson(std::string_view json, ParsedPersonTruth &out)
{
    if (json.size() < 2u || json.front() != '{') return false;
    ParsedPersonTruth p{};
    if (!extractJsonInt64Field(json, "sim_time_ns", p.sim_ns) ||
        !extractJsonStringField(json, "id", p.id) || p.id.empty() ||
        !extractJsonDoubleField(json, "x", p.world_t_person_x_m) ||
        !extractJsonDoubleField(json, "y", p.world_t_person_y_m) ||
        !extractJsonDoubleField(json, "z", p.world_t_person_z_m) ||
        !extractJsonDoubleField(json, "yaw", p.world_yaw_person_rad) ||
        !extractJsonDoubleField(json, "vx", p.world_vx_mps) ||
        !extractJsonDoubleField(json, "vy", p.world_vy_mps) ||
        !extractJsonDoubleField(json, "speed_mps", p.speed_mps))
    {
        return false;
    }
    if (!extractJsonStringField(json, "model", p.model) || p.model.empty()) p.model = p.id;
    if (!extractJsonStringField(json, "role", p.role) || p.role.empty()) p.role = "person";
    if (extractJsonDoubleField(json, "actor_world_x", p.actor_world_x_m) &&
        extractJsonDoubleField(json, "actor_world_y", p.actor_world_y_m) &&
        extractJsonDoubleField(json, "actor_world_z", p.actor_world_z_m) &&
        extractJsonDoubleField(json, "actor_world_yaw", p.actor_world_yaw_rad))
    {
        p.has_actor_world = true;
        if (!extractJsonInt64Field(json, "actor_render_sim_time_ns", p.actor_render_sim_ns))
        {
            p.actor_render_sim_ns = p.sim_ns;
        }
    }
    out = std::move(p);
    return true;
}

// Format scoring-only per-person truth suffix: ,"people":[{...}]. Returns "" when empty.
inline std::string formatPeopleTruthGtSuffix(const std::vector<ParsedPersonTruth> &people)
{
    if (people.empty()) return {};
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << ",\"people\":[" << std::fixed << std::setprecision(4);
    std::string esc_id;
    std::string esc_model;
    std::string esc_role;
    for (std::size_t i = 0u; i < people.size(); ++i)
    {
        if (i > 0u) oss << ',';
        const ParsedPersonTruth &p = people[i];
        esc_id.clear();
        esc_model.clear();
        esc_role.clear();
        appendJsonEscapedString(esc_id, p.id);
        appendJsonEscapedString(esc_model, p.model);
        appendJsonEscapedString(esc_role, p.role);
        oss << "{\"id\":" << esc_id
            << ",\"model\":" << esc_model
            << ",\"role\":" << esc_role
            << ",\"sim_time_ns\":" << p.sim_ns
            << ",\"x\":" << p.world_t_person_x_m
            << ",\"y\":" << p.world_t_person_y_m
            << ",\"z\":" << p.world_t_person_z_m
            << ",\"yaw\":" << p.world_yaw_person_rad
            << ",\"vx\":" << p.world_vx_mps
            << ",\"vy\":" << p.world_vy_mps
            << ",\"speed_mps\":" << p.speed_mps;
        if (p.has_actor_world)
        {
            oss << ",\"actor_world_x\":" << p.actor_world_x_m
                << ",\"actor_world_y\":" << p.actor_world_y_m
                << ",\"actor_world_z\":" << p.actor_world_z_m
                << ",\"actor_world_yaw\":" << p.actor_world_yaw_rad
                << ",\"actor_render_sim_time_ns\":" << p.actor_render_sim_ns;
        }
        oss << '}';
    }
    oss << ']';
    return oss.str();
}

// Splice preformatted JSON suffixes before the closing '}' of a Ground Truth JSON object.
inline std::string mergeGroundTruthJsonSuffixes(std::string_view gt_json,
                                                std::string_view contacts_suffix,
                                                std::string_view extra_suffix)
{
    std::size_t end = gt_json.size();
    while (end > 0u && (gt_json[end - 1u] == ' ' || gt_json[end - 1u] == '\n' ||
                        gt_json[end - 1u] == '\r' || gt_json[end - 1u] == '\t'))
    {
        --end;
    }
    if (end < 2u || gt_json.front() != '{' || gt_json[end - 1u] != '}')
    {
        return std::string(gt_json);
    }
    const std::string_view suffix =
        contacts_suffix.empty() ? std::string_view(",\"contact_count\":0,\"contact_seq\":0,\"contacts\":[]")
                                : contacts_suffix;
    std::string merged;
    merged.reserve(end + suffix.size() + extra_suffix.size());
    merged.append(gt_json.data(), end - 1u);
    merged.append(suffix);
    if (!extra_suffix.empty()) merged.append(extra_suffix);
    merged.push_back('}');
    return merged;
}

inline std::string mergeContactsIntoGroundTruthJson(std::string_view gt_json, std::string_view gt_suffix)
{
    return mergeGroundTruthJsonSuffixes(gt_json, gt_suffix, {});
}

}  // namespace gazebo_sim
