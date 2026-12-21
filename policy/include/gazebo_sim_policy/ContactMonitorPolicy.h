#pragma once

// Pure C++17, ROS-free and Gazebo-free contact-monitoring filter, pair deduplicator,
// compact JSON serializer, and Ground Truth JSON merger for ContactMonitorPlugin and
// GazeboSimLinkBridge.

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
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

constexpr std::size_t kDefaultMaxContactsPerJson = 32u;

struct ContactEventRecord
{
    uint64_t    self_entity_id  = 0u;
    uint64_t    other_entity_id = 0u;
    std::string self_name;
    std::string other_name;
    double      world_pt_x_m   = 0.0;
    double      world_pt_y_m   = 0.0;
    double      world_pt_z_m   = 0.0;
    double      world_normal_x = 0.0;
    double      world_normal_y = 0.0;
    double      world_normal_z = 0.0;
    double      depth_m        = 0.0;
};

struct ContactPairKey
{
    uint64_t lo = 0u;
    uint64_t hi = 0u;

    bool operator==(const ContactPairKey &rhs) const noexcept { return lo == rhs.lo && hi == rhs.hi; }
    bool operator<(const ContactPairKey &rhs) const noexcept
    {
        return (lo != rhs.lo) ? (lo < rhs.lo) : (hi < rhs.hi);
    }
};

inline ContactPairKey makeContactPairKey(uint64_t entity_a, uint64_t entity_b) noexcept
{
    return (entity_a <= entity_b) ? ContactPairKey{entity_a, entity_b} : ContactPairKey{entity_b, entity_a};
}

inline std::string toLowerAscii(std::string_view input)
{
    std::string out;
    out.reserve(input.size());
    for (unsigned char ch : input)
    {
        out.push_back((ch >= 'A' && ch <= 'Z') ? static_cast<char>(ch + ('a' - 'A')) : static_cast<char>(ch));
    }
    return out;
}

inline bool isFloorCollisionName(std::string_view scoped_name)
{
    if (scoped_name.empty()) return false;
    const std::string lower = toLowerAscii(scoped_name);
    if (lower.find("ground_plane") != std::string::npos) return true;

    std::size_t pos = 0u;
    while (pos < lower.size())
    {
        std::size_t end   = lower.find("::", pos);
        std::size_t slash = lower.find('/', pos);
        if (slash != std::string::npos && (end == std::string::npos || slash < end)) end = slash;
        const std::size_t      len = (end == std::string::npos) ? (lower.size() - pos) : (end - pos);
        const std::string_view seg(lower.data() + pos, len);
        if (seg == "ground" || seg == "floor" || seg == "floor_plane") return true;
        if (seg.size() > 5u && seg.compare(0u, 5u, "floor") == 0 &&
            (seg[5u] == '_' || (seg[5u] >= '0' && seg[5u] <= '9')))
        {
            return true;
        }
        if (end == std::string::npos) break;
        pos = (lower[end] == '/') ? (end + 1u) : (end + 2u);
    }
    return false;
}

inline bool isWheelOrCasterCollisionName(std::string_view scoped_name)
{
    if (scoped_name.empty()) return false;
    if (isFloorCollisionName(scoped_name)) return false;
    const std::string lower = toLowerAscii(scoped_name);
    if (lower.find("_pocket_") != std::string::npos || lower.find("_shroud_") != std::string::npos) return false;
    static constexpr std::string_view kWheelCasterTokens[] = {
        "wheel",
        "caster",
        "castor",
        "tire",
        "tread",
    };
    for (std::string_view tok : kWheelCasterTokens)
    {
        if (lower.find(tok) != std::string::npos) return true;
    }
    return false;
}

// Returns true iff a collision's scoped name represents a non-ground-rolling body that should
// carry gz::sim::components::ContactSensorData (e.g. chassis, rear_box, deck, front_module,
// handle, arm, bumper, rolltainer frames). Excludes ground planes, wheel/caster rolling treads,
// and internal LiDAR self-occluder pockets/shrouds so normal driving has near-zero overhead.
inline bool shouldMonitorCollisionName(std::string_view scoped_name)
{
    if (scoped_name.empty()) return false;
    const std::string lower = toLowerAscii(scoped_name);

    static constexpr std::string_view kExcludedSubstrings[] = {
        "ground_plane",
        "wheel",
        "caster",
        "castor",
        "tire",
        "tread",
        "_pocket_",
        "_shroud_",
    };
    for (std::string_view tok : kExcludedSubstrings)
    {
        if (lower.find(tok) != std::string::npos) return false;
    }

    // Reject standalone ground/floor path segments without falsely excluding names like "background".
    std::size_t pos = 0u;
    while (pos < lower.size())
    {
        std::size_t end = lower.find("::", pos);
        std::size_t slash = lower.find('/', pos);
        if (slash != std::string::npos && (end == std::string::npos || slash < end)) end = slash;
        const std::size_t len = (end == std::string::npos) ? (lower.size() - pos) : (end - pos);
        const std::string_view seg(lower.data() + pos, len);
        if (seg == "ground" || seg == "floor" || seg == "floor_plane") return false;
        if (end == std::string::npos) break;
        pos = (lower[end] == '/') ? (end + 1u) : (end + 2u);
    }
    return true;
}

inline bool isFiniteContactRecord(const ContactEventRecord &rec) noexcept
{
    return !rec.self_name.empty() && !rec.other_name.empty() &&
           std::isfinite(rec.world_pt_x_m) && std::isfinite(rec.world_pt_y_m) && std::isfinite(rec.world_pt_z_m) &&
           std::isfinite(rec.world_normal_x) && std::isfinite(rec.world_normal_y) && std::isfinite(rec.world_normal_z) &&
           std::isfinite(rec.depth_m);
}

// Filters invalid/non-finite entries and deduplicates unordered entity pairs (A,B) == (B,A),
// keeping the deepest penetration sample per pair in deterministic sorted pair order.
inline void deduplicateContacts(std::vector<ContactEventRecord> &records)
{
    records.erase(std::remove_if(records.begin(), records.end(),
                                 [](const ContactEventRecord &r) { return !isFiniteContactRecord(r); }),
                  records.end());
    if (records.empty()) return;

    std::sort(records.begin(), records.end(), [](const ContactEventRecord &a, const ContactEventRecord &b) {
        const ContactPairKey ka = makeContactPairKey(a.self_entity_id, a.other_entity_id);
        const ContactPairKey kb = makeContactPairKey(b.self_entity_id, b.other_entity_id);
        if (ka.lo != kb.lo) return ka.lo < kb.lo;
        if (ka.hi != kb.hi) return ka.hi < kb.hi;
        if (a.depth_m != b.depth_m) return a.depth_m > b.depth_m;  // deepest first
        if (a.self_name != b.self_name) return a.self_name < b.self_name;
        return a.other_name < b.other_name;
    });

    std::size_t write_idx = 0u;
    for (std::size_t i = 0u; i < records.size(); ++i)
    {
        if (write_idx == 0u)
        {
            if (i != 0u) records[0u] = std::move(records[i]);
            write_idx = 1u;
            continue;
        }
        const ContactPairKey prev_key =
            makeContactPairKey(records[write_idx - 1u].self_entity_id, records[write_idx - 1u].other_entity_id);
        const ContactPairKey cur_key =
            makeContactPairKey(records[i].self_entity_id, records[i].other_entity_id);
        if (cur_key == prev_key &&
            (cur_key.lo != 0u || cur_key.hi != 0u ||
             (records[write_idx - 1u].self_name == records[i].self_name &&
              records[write_idx - 1u].other_name == records[i].other_name)))
        {
            continue;
        }
        if (write_idx != i) records[write_idx] = std::move(records[i]);
        ++write_idx;
    }
    records.resize(write_idx);
}

inline void appendJsonEscapedString(std::string &out, std::string_view raw)
{
    out.push_back('"');
    for (unsigned char ch : raw)
    {
        switch (ch)
        {
            case '"':  out.append("\\\""); break;
            case '\\': out.append("\\\\"); break;
            case '\b': out.append("\\b"); break;
            case '\f': out.append("\\f"); break;
            case '\n': out.append("\\n"); break;
            case '\r': out.append("\\r"); break;
            case '\t': out.append("\\t"); break;
            default:
                if (ch < 0x20u)
                {
                    static constexpr char kHex[] = "0123456789abcdef";
                    out.append("\\u00");
                    out.push_back(kHex[(ch >> 4u) & 0x0Fu]);
                    out.push_back(kHex[ch & 0x0Fu]);
                }
                else
                {
                    out.push_back(static_cast<char>(ch));
                }
                break;
        }
    }
    out.push_back('"');
}

inline std::string formatContactsJson(int64_t sim_ns, uint64_t contact_seq,
                                      const std::vector<ContactEventRecord> &contacts,
                                      std::size_t max_entries = kDefaultMaxContactsPerJson)
{
    const std::size_t emit_n = std::min(contacts.size(), max_entries);
    std::ostringstream js;
    js << std::fixed << std::setprecision(6)
       << "{\"sim_ns\":" << sim_ns
       << ",\"contact_seq\":" << contact_seq
       << ",\"contact_count\":" << contacts.size()
       << ",\"contacts\":[";
    std::string esc_self;
    std::string esc_other;
    for (std::size_t i = 0u; i < emit_n; ++i)
    {
        if (i > 0u) js << ',';
        const ContactEventRecord &c = contacts[i];
        esc_self.clear();
        esc_other.clear();
        appendJsonEscapedString(esc_self, c.self_name);
        appendJsonEscapedString(esc_other, c.other_name);
        js << "{\"self\":" << esc_self
           << ",\"other\":" << esc_other
           << ",\"px\":" << c.world_pt_x_m
           << ",\"py\":" << c.world_pt_y_m
           << ",\"pz\":" << c.world_pt_z_m
           << ",\"nx\":" << c.world_normal_x
           << ",\"ny\":" << c.world_normal_y
           << ",\"nz\":" << c.world_normal_z
           << ",\"depth_m\":" << c.depth_m << '}';
    }
    js << "]}";
    return js.str();
}

inline bool extractJsonInt64Field(std::string_view json, std::string_view key, int64_t &out_val) noexcept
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
    int64_t val = 0;
    const auto res = std::from_chars(json.data() + i, json.data() + json.size(), val, 10);
    if (res.ec != std::errc{}) return false;
    out_val = val;
    return true;
}

inline bool extractJsonUint64Field(std::string_view json, std::string_view key, uint64_t &out_val) noexcept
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
    uint64_t val = 0u;
    const auto res = std::from_chars(json.data() + i, json.data() + json.size(), val, 10);
    if (res.ec != std::errc{}) return false;
    out_val = val;
    return true;
}

struct ParsedContactsEnvelope
{
    int64_t     sim_ns        = 0;
    uint64_t    contact_seq   = 0u;
    uint64_t    contact_count = 0u;
    std::string gt_suffix;  // Preformatted: ,"contact_count":N,"contact_seq":S,"contacts":[...]
};

inline std::string emptyContactsGtSuffix()
{
    return ",\"contact_count\":0,\"contact_seq\":0,\"contacts\":[]";
}

// Parse a /gazebo_sim/contacts JSON message into a validated Ground Truth suffix.
inline bool parseContactsJsonEnvelope(std::string_view json, ParsedContactsEnvelope &out)
{
    if (json.size() < 2u || json.front() != '{') return false;
    int64_t  sim_ns        = 0;
    uint64_t contact_seq   = 0u;
    uint64_t contact_count = 0u;
    if (!extractJsonInt64Field(json, "sim_ns", sim_ns) ||
        !extractJsonUint64Field(json, "contact_seq", contact_seq) ||
        !extractJsonUint64Field(json, "contact_count", contact_count))
    {
        return false;
    }

    const std::string_view arr_key = "\"contacts\":";
    const std::size_t      kpos    = json.find(arr_key);
    if (kpos == std::string_view::npos) return false;
    std::size_t start = kpos + arr_key.size();
    while (start < json.size() && (json[start] == ' ' || json[start] == '\t')) ++start;
    if (start >= json.size() || json[start] != '[') return false;

    int  depth     = 0;
    bool in_string = false;
    bool escaped   = false;
    std::size_t end = std::string_view::npos;
    for (std::size_t i = start; i < json.size(); ++i)
    {
        const char ch = json[i];
        if (in_string)
        {
            if (escaped)
            {
                escaped = false;
            }
            else if (ch == '\\')
            {
                escaped = true;
            }
            else if (ch == '"')
            {
                in_string = false;
            }
            continue;
        }
        if (ch == '"')
        {
            in_string = true;
        }
        else if (ch == '[')
        {
            ++depth;
        }
        else if (ch == ']')
        {
            --depth;
            if (depth == 0)
            {
                end = i;
                break;
            }
        }
    }
    if (end == std::string_view::npos || in_string || depth != 0) return false;

    out.sim_ns        = sim_ns;
    out.contact_seq   = contact_seq;
    out.contact_count = contact_count;
    out.gt_suffix.clear();
    out.gt_suffix.reserve(48u + (end - start + 1u));
    out.gt_suffix.append(",\"contact_count\":");
    out.gt_suffix.append(std::to_string(contact_count));
    out.gt_suffix.append(",\"contact_seq\":");
    out.gt_suffix.append(std::to_string(contact_seq));
    out.gt_suffix.append(",\"contacts\":");
    out.gt_suffix.append(json.data() + start, end - start + 1u);
    return true;
}

inline std::string formatWheelCasterContactsJson(int64_t sim_ns, uint64_t contact_seq,
                                                 const std::vector<ContactEventRecord> &contacts,
                                                 std::size_t max_entries = kDefaultMaxContactsPerJson)
{
    const std::size_t emit_n = std::min(contacts.size(), max_entries);
    std::ostringstream js;
    js.imbue(std::locale::classic());
    js << std::fixed << std::setprecision(6)
       << "{\"sim_ns\":" << sim_ns
       << ",\"wheel_caster_contact_seq\":" << contact_seq
       << ",\"wheel_caster_contact_count\":" << contacts.size()
       << ",\"wheel_caster_contacts\":[";
    std::string esc_self;
    std::string esc_other;
    for (std::size_t i = 0u; i < emit_n; ++i)
    {
        if (i > 0u) js << ',';
        const ContactEventRecord &c = contacts[i];
        esc_self.clear();
        esc_other.clear();
        appendJsonEscapedString(esc_self, c.self_name);
        appendJsonEscapedString(esc_other, c.other_name);
        js << "{\"sim_time_ns\":" << sim_ns
           << ",\"self\":" << esc_self
           << ",\"other\":" << esc_other
           << ",\"px\":" << c.world_pt_x_m
           << ",\"py\":" << c.world_pt_y_m
           << ",\"pz\":" << c.world_pt_z_m
           << ",\"nx\":" << c.world_normal_x
           << ",\"ny\":" << c.world_normal_y
           << ",\"nz\":" << c.world_normal_z
           << ",\"depth_m\":" << c.depth_m << '}';
    }
    js << "]}";
    return js.str();
}

inline std::string emptyWheelCasterContactsGtSuffix()
{
    return ",\"wheel_caster_contact_count\":0,\"wheel_caster_contact_seq\":0,\"wheel_caster_contacts\":[]";
}

// Parse a /gazebo_sim/wheel_caster_contacts JSON message into a validated Ground Truth suffix.
inline bool parseWheelCasterContactsJsonEnvelope(std::string_view json, ParsedContactsEnvelope &out)
{
    if (json.size() < 2u || json.front() != '{') return false;
    int64_t  sim_ns        = 0;
    uint64_t contact_seq   = 0u;
    uint64_t contact_count = 0u;
    if (!extractJsonInt64Field(json, "sim_ns", sim_ns) ||
        !extractJsonUint64Field(json, "wheel_caster_contact_seq", contact_seq) ||
        !extractJsonUint64Field(json, "wheel_caster_contact_count", contact_count))
    {
        return false;
    }

    const std::string_view arr_key = "\"wheel_caster_contacts\":";
    const std::size_t      kpos    = json.find(arr_key);
    if (kpos == std::string_view::npos) return false;
    std::size_t start = kpos + arr_key.size();
    while (start < json.size() && (json[start] == ' ' || json[start] == '\t')) ++start;
    if (start >= json.size() || json[start] != '[') return false;

    int         depth     = 0;
    bool        in_string = false;
    bool        escaped   = false;
    std::size_t end       = std::string_view::npos;
    for (std::size_t i = start; i < json.size(); ++i)
    {
        const char ch = json[i];
        if (in_string)
        {
            if (escaped)
            {
                escaped = false;
            }
            else if (ch == '\\')
            {
                escaped = true;
            }
            else if (ch == '"')
            {
                in_string = false;
            }
            continue;
        }
        if (ch == '"')
            in_string = true;
        else if (ch == '[')
            ++depth;
        else if (ch == ']')
        {
            --depth;
            if (depth == 0)
            {
                end = i;
                break;
            }
        }
    }
    if (end == std::string_view::npos || in_string || depth != 0) return false;

    out.sim_ns        = sim_ns;
    out.contact_seq   = contact_seq;
    out.contact_count = contact_count;
    out.gt_suffix.clear();
    out.gt_suffix.reserve(96u + (end - start + 1u));
    out.gt_suffix.append(",\"wheel_caster_contact_count\":");
    out.gt_suffix.append(std::to_string(contact_count));
    out.gt_suffix.append(",\"wheel_caster_contact_seq\":");
    out.gt_suffix.append(std::to_string(contact_seq));
    out.gt_suffix.append(",\"wheel_caster_contacts\":");
    out.gt_suffix.append(json.data() + start, end - start + 1u);
    return true;
}

// Format per-sensor LiDAR range bias suffix: ,"lidar_range_bias_m":{"0":0.001234,"1":-0.000567}
// Emits ,"lidar_range_bias_m":{} before any finite bias has been reported.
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
        first = false;
        const double rounded = std::abs(bias_m[i]) < 0.5e-6 ? 0.0 : bias_m[i];
        oss << '"' << i << "\":" << rounded;
    }
    oss << '}';
    return oss.str();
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
    std::string tmp(json.data() + i, end - i);
    char       *parse_end = nullptr;
    const double val      = std::strtod(tmp.c_str(), &parse_end);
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
            << ",\"speed_mps\":" << p.speed_mps << '}';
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

// Splice preformatted contacts JSON suffix before the closing '}' of a Ground Truth JSON object.
inline std::string mergeContactsIntoGroundTruthJson(std::string_view gt_json, std::string_view gt_suffix)
{
    return mergeGroundTruthJsonSuffixes(gt_json, gt_suffix, {});
}

}  // namespace gazebo_sim
