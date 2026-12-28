#pragma once

// Pure C++17 Ground Truth JSON suffix formatters, person-truth parser, and
// zero-copy suffix splicer for GazeboSimLinkBridge.

#include "gazebo_sim_policy/ContactMonitorCore.h"

#include <array>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace gazebo_sim
{

// Zero-allocation append variant of formatLidarRangeBiasGtSuffix.
inline void appendLidarRangeBiasGtSuffix(std::string &out,
                                         const std::array<bool, 2> &has_bias,
                                         const std::array<double, 2> &bias_m)
{
    out.append(",\"lidar_range_bias_m\":{");
    bool first = true;
    char entry[48];
    for (std::size_t i = 0u; i < has_bias.size(); ++i)
    {
        if (!has_bias[i] || !std::isfinite(bias_m[i])) continue;
        if (!first) out.push_back(',');
        first              = false;
        const double round = std::abs(bias_m[i]) < 0.5e-6 ? 0.0 : bias_m[i];
        const int    n     = std::snprintf(entry, sizeof(entry), "\"%zu\":%.6f", i, round);
        if (n > 0 && static_cast<std::size_t>(n) < sizeof(entry))
        {
            out.append(entry, static_cast<std::size_t>(n));
        }
    }
    out.push_back('}');
}

// Format per-sensor LiDAR range bias suffix: ,"lidar_range_bias_m":{"0":0.001234,"1":-0.000567}
inline std::string formatLidarRangeBiasGtSuffix(const std::array<bool, 2> &has_bias,
                                                const std::array<double, 2> &bias_m)
{
    std::string out;
    out.reserve(64u);
    appendLidarRangeBiasGtSuffix(out, has_bias, bias_m);
    return out;
}

inline void appendContactMonitorHeartbeatGtSuffix(std::string &out,
                                                  uint64_t body_hb_seq,
                                                  int64_t  body_hb_sim_ns,
                                                  uint64_t wc_hb_seq,
                                                  int64_t  wc_hb_sim_ns)
{
    if (body_hb_seq == 0u && wc_hb_seq == 0u) return;
    if (body_hb_seq > 0u)
    {
        out.append(",\"contact_monitor_alive\":true,\"contact_monitor_hb_seq\":");
        appendUint64Fast(out, body_hb_seq);
        out.append(",\"contact_monitor_hb_sim_ns\":");
        appendInt64Fast(out, body_hb_sim_ns);
    }
    if (wc_hb_seq > 0u)
    {
        out.append(",\"wc_monitor_alive\":true,\"wc_monitor_hb_seq\":");
        appendUint64Fast(out, wc_hb_seq);
        out.append(",\"wc_monitor_hb_sim_ns\":");
        appendInt64Fast(out, wc_hb_sim_ns);
    }
}

inline std::string formatContactMonitorHeartbeatGtSuffix(uint64_t body_hb_seq,
                                                         int64_t  body_hb_sim_ns,
                                                         uint64_t wc_hb_seq,
                                                         int64_t  wc_hb_sim_ns)
{
    if (body_hb_seq == 0u && wc_hb_seq == 0u) return {};
    std::string out;
    out.reserve(128u);
    appendContactMonitorHeartbeatGtSuffix(out, body_hb_seq, body_hb_sim_ns, wc_hb_seq, wc_hb_sim_ns);
    return out;
}

inline void appendSimReadyGtSuffix(std::string &out, bool sim_ready)
{
    out.append(sim_ready ? ",\"sim_ready\":true" : ",\"sim_ready\":false");
}

inline std::string formatSimReadyGtSuffix(bool sim_ready)
{
    return sim_ready ? ",\"sim_ready\":true" : ",\"sim_ready\":false";
}

inline void appendWallClockPauseGtSuffix(std::string &out, uint64_t pause_count, double max_pause_s)
{
    char buf[96];
    const double clean_max = (std::isfinite(max_pause_s) && max_pause_s > 0.0) ? max_pause_s : 0.0;
    const int n = std::snprintf(buf, sizeof(buf), ",\"wall_pause_count\":%" PRIu64 ",\"max_wall_pause_s\":%.3f",
                                pause_count, clean_max);
    if (n > 0 && static_cast<std::size_t>(n) < sizeof(buf))
    {
        out.append(buf, static_cast<std::size_t>(n));
    }
}

inline std::string formatWallClockPauseGtSuffix(uint64_t pause_count, double max_pause_s)
{
    std::string out;
    out.reserve(64u);
    appendWallClockPauseGtSuffix(out, pause_count, max_pause_s);
    return out;
}

inline bool extractJsonDoubleField(std::string_view json, std::string_view key, double &out_val) noexcept
{
    std::size_t pos = std::string_view::npos;
    std::size_t needle_len = key.size() + 3u;
    if (needle_len <= 64u)
    {
        char needle[64];
        needle[0] = '"';
        std::memcpy(needle + 1u, key.data(), key.size());
        needle[key.size() + 1u] = '"';
        needle[key.size() + 2u] = ':';
        pos = json.find(std::string_view(needle, needle_len));
    }
    else
    {
        std::string needle;
        needle.reserve(needle_len);
        needle.push_back('"');
        needle.append(key);
        needle.append("\":");
        pos = json.find(needle);
    }
    if (pos == std::string_view::npos) return false;
    std::size_t i = pos + needle_len;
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
    const std::size_t num_len = end - i;
    double            val     = 0.0;
    char             *parse_end = nullptr;
    if (num_len < 64u)
    {
        char num_buf[64];
        std::memcpy(num_buf, json.data() + i, num_len);
        num_buf[num_len] = '\0';
        val = std::strtod(num_buf, &parse_end);
        if (!parse_end || parse_end != num_buf + num_len || !std::isfinite(val)) return false;
    }
    else
    {
        std::string tmp(json.data() + i, num_len);
        val = std::strtod(tmp.c_str(), &parse_end);
        if (!parse_end || parse_end != tmp.c_str() + tmp.size() || !std::isfinite(val)) return false;
    }
    out_val = val;
    return true;
}

inline bool extractJsonStringField(std::string_view json, std::string_view key, std::string &out_val)
{
    std::size_t       pos        = std::string_view::npos;
    const std::size_t needle_len = key.size() + 4u;
    if (needle_len <= 64u)
    {
        char needle[64];
        needle[0] = '"';
        std::memcpy(needle + 1u, key.data(), key.size());
        needle[key.size() + 1u] = '"';
        needle[key.size() + 2u] = ':';
        needle[key.size() + 3u] = '"';
        pos = json.find(std::string_view(needle, needle_len));
    }
    else
    {
        std::string needle;
        needle.reserve(needle_len);
        needle.push_back('"');
        needle.append(key);
        needle.append("\":\"");
        pos = json.find(needle);
    }
    if (pos == std::string_view::npos) return false;
    std::size_t i = pos + needle_len;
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

inline bool extractJsonBoolField(std::string_view json, std::string_view key, bool &out_val) noexcept
{
    const std::size_t needle_len = key.size() + 3u;
    std::size_t       pos        = std::string_view::npos;
    if (needle_len <= 64u)
    {
        char needle[64];
        needle[0] = '"';
        std::memcpy(needle + 1u, key.data(), key.size());
        needle[key.size() + 1u] = '"';
        needle[key.size() + 2u] = ':';
        pos = json.find(std::string_view(needle, needle_len));
    }
    else
    {
        std::string needle;
        needle.reserve(needle_len);
        needle.push_back('"');
        needle.append(key);
        needle.append("\":");
        pos = json.find(needle);
    }
    if (pos == std::string_view::npos) return false;
    std::size_t i = pos + needle_len;
    while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
    if (i + 4u <= json.size() && json.compare(i, 4u, "true") == 0)
    {
        out_val = true;
        return true;
    }
    if (i + 5u <= json.size() && json.compare(i, 5u, "false") == 0)
    {
        out_val = false;
        return true;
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
    bool        has_yield_state      = false;
    std::string yield_state;
    bool        waiting_for_robot    = false;
    bool        has_body_clearance   = false;
    double      clearance_trunk_m    = 0.0;
    double      clearance_legs_m     = 0.0;
    double      clearance_arms_m     = 0.0;
    double      clearance_min_m      = 0.0;
    bool        has_posture          = false;
    std::string posture;
    double      posture_progress     = 0.0;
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
    if (extractJsonStringField(json, "yield_state", p.yield_state) && !p.yield_state.empty())
    {
        p.has_yield_state = true;
        bool waiting_val = false;
        p.waiting_for_robot = extractJsonBoolField(json, "waiting_for_robot", waiting_val)
                                  ? waiting_val
                                  : (p.yield_state == "waiting");
    }
    if (extractJsonDoubleField(json, "clearance_trunk_m", p.clearance_trunk_m) &&
        extractJsonDoubleField(json, "clearance_legs_m", p.clearance_legs_m) &&
        extractJsonDoubleField(json, "clearance_arms_m", p.clearance_arms_m))
    {
        p.has_body_clearance = true;
        if (!extractJsonDoubleField(json, "clearance_min_m", p.clearance_min_m))
        {
            p.clearance_min_m = std::min(p.clearance_trunk_m, std::min(p.clearance_legs_m, p.clearance_arms_m));
        }
    }
    if (extractJsonStringField(json, "posture", p.posture) && !p.posture.empty())
    {
        p.has_posture = true;
        if (!extractJsonDoubleField(json, "posture_progress", p.posture_progress)) p.posture_progress = 0.0;
    }
    out = std::move(p);
    return true;
}

// Zero-allocation append variant of formatPeopleTruthGtSuffix.
inline void appendPeopleTruthGtSuffix(std::string &out, const std::vector<ParsedPersonTruth> &people)
{
    if (people.empty()) return;
    const std::size_t need = out.size() + 16u + people.size() * 320u;
    if (out.capacity() < need) out.reserve(need);
    out.append(",\"people\":[");
    char num_buf[256];
    for (std::size_t i = 0u; i < people.size(); ++i)
    {
        if (i > 0u) out.push_back(',');
        const ParsedPersonTruth &p = people[i];
        out.append("{\"id\":");
        appendJsonEscapedString(out, p.id);
        out.append(",\"model\":");
        appendJsonEscapedString(out, p.model);
        out.append(",\"role\":");
        appendJsonEscapedString(out, p.role);
        int n = std::snprintf(
            num_buf, sizeof(num_buf),
            ",\"sim_time_ns\":%" PRId64
            ",\"x\":%.4f,\"y\":%.4f,\"z\":%.4f,\"yaw\":%.4f,\"vx\":%.4f,\"vy\":%.4f,\"speed_mps\":%.4f",
            p.sim_ns, p.world_t_person_x_m, p.world_t_person_y_m, p.world_t_person_z_m, p.world_yaw_person_rad,
            p.world_vx_mps, p.world_vy_mps, p.speed_mps);
        if (n > 0 && static_cast<std::size_t>(n) < sizeof(num_buf))
        {
            out.append(num_buf, static_cast<std::size_t>(n));
        }
        if (p.has_actor_world)
        {
            n = std::snprintf(
                num_buf, sizeof(num_buf),
                ",\"actor_world_x\":%.4f,\"actor_world_y\":%.4f,\"actor_world_z\":%.4f,"
                "\"actor_world_yaw\":%.4f,\"actor_render_sim_time_ns\":%" PRId64,
                p.actor_world_x_m, p.actor_world_y_m, p.actor_world_z_m, p.actor_world_yaw_rad,
                p.actor_render_sim_ns);
            if (n > 0 && static_cast<std::size_t>(n) < sizeof(num_buf))
            {
                out.append(num_buf, static_cast<std::size_t>(n));
            }
        }
        if (p.has_yield_state)
        {
            out.append(",\"yield_state\":");
            appendJsonEscapedString(out, p.yield_state);
            out.append(p.waiting_for_robot ? ",\"waiting_for_robot\":true" : ",\"waiting_for_robot\":false");
        }
        if (p.has_body_clearance)
        {
            n = std::snprintf(
                num_buf, sizeof(num_buf),
                ",\"clearance_trunk_m\":%.4f,\"clearance_legs_m\":%.4f,\"clearance_arms_m\":%.4f,\"clearance_min_m\":%.4f",
                p.clearance_trunk_m, p.clearance_legs_m, p.clearance_arms_m, p.clearance_min_m);
            if (n > 0 && static_cast<std::size_t>(n) < sizeof(num_buf))
            {
                out.append(num_buf, static_cast<std::size_t>(n));
            }
        }
        if (p.has_posture)
        {
            out.append(",\"posture\":");
            appendJsonEscapedString(out, p.posture);
            n = std::snprintf(num_buf, sizeof(num_buf), ",\"posture_progress\":%.4f", p.posture_progress);
            if (n > 0 && static_cast<std::size_t>(n) < sizeof(num_buf))
            {
                out.append(num_buf, static_cast<std::size_t>(n));
            }
        }
        out.push_back('}');
    }
    out.push_back(']');
}

// Format scoring-only per-person truth suffix: ,"people":[{...}]. Returns "" when empty.
inline std::string formatPeopleTruthGtSuffix(const std::vector<ParsedPersonTruth> &people)
{
    if (people.empty()) return {};
    std::string out;
    appendPeopleTruthGtSuffix(out, people);
    return out;
}

// Zero-allocation splice into caller-owned buffer.
inline void mergeGroundTruthJsonSuffixesInto(std::string_view gt_json,
                                             std::string_view contacts_suffix,
                                             std::string_view extra_suffix,
                                             std::string &out)
{
    std::size_t end = gt_json.size();
    while (end > 0u && (gt_json[end - 1u] == ' ' || gt_json[end - 1u] == '\n' ||
                        gt_json[end - 1u] == '\r' || gt_json[end - 1u] == '\t'))
    {
        --end;
    }
    out.clear();
    if (end < 2u || gt_json.front() != '{' || gt_json[end - 1u] != '}')
    {
        out.assign(gt_json.data(), gt_json.size());
        return;
    }
    const std::string_view suffix =
        contacts_suffix.empty() ? std::string_view(",\"contact_count\":0,\"contact_seq\":0,\"contacts\":[]")
                                : contacts_suffix;
    const std::size_t need = end + suffix.size() + extra_suffix.size();
    if (out.capacity() < need) out.reserve(need);
    out.append(gt_json.data(), end - 1u);
    out.append(suffix);
    if (!extra_suffix.empty()) out.append(extra_suffix);
    out.push_back('}');
}

// Splice preformatted JSON suffixes before the closing '}' of a Ground Truth JSON object.
inline std::string mergeGroundTruthJsonSuffixes(std::string_view gt_json,
                                                std::string_view contacts_suffix,
                                                std::string_view extra_suffix)
{
    std::string merged;
    mergeGroundTruthJsonSuffixesInto(gt_json, contacts_suffix, extra_suffix, merged);
    return merged;
}

inline std::string mergeContactsIntoGroundTruthJson(std::string_view gt_json, std::string_view gt_suffix)
{
    return mergeGroundTruthJsonSuffixes(gt_json, gt_suffix, {});
}

}  // namespace gazebo_sim
