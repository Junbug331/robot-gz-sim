#pragma once

// Pure C++17, ROS-free and Gazebo-free contact-monitoring filter, pair deduplicator,
// and compact JSON serializer/parser for ContactMonitorPlugin and GazeboSimLinkBridge.

#include "gazebo_sim_policy/JsonFastAppend.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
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
    double      force_n        = 0.0;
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

    std::size_t pos = 0u;
    while (pos < lower.size())
    {
        std::size_t end   = lower.find("::", pos);
        std::size_t slash = lower.find('/', pos);
        if (slash != std::string::npos && (end == std::string::npos || slash < end)) end = slash;
        const std::size_t      len = (end == std::string::npos) ? (lower.size() - pos) : (end - pos);
        const std::string_view seg(lower.data() + pos, len);
        if (seg == "ground" || seg == "floor" || seg == "floor_plane") return false;
        if (end == std::string::npos) break;
        pos = (lower[end] == '/') ? (end + 1u) : (end + 2u);
    }
    return true;
}

inline bool isLiftDeckCollisionName(std::string_view scoped_name)
{
    if (scoped_name.empty()) return false;
    const std::string lower = toLowerAscii(scoped_name);
    std::size_t       pos   = 0u;
    while (pos < lower.size())
    {
        std::size_t end   = lower.find("::", pos);
        std::size_t slash = lower.find('/', pos);
        if (slash != std::string::npos && (end == std::string::npos || slash < end)) end = slash;
        const std::size_t      len = (end == std::string::npos) ? (lower.size() - pos) : (end - pos);
        const std::string_view seg(lower.data() + pos, len);
        if (seg == "lift_deck" || (seg.size() > 9u && seg.compare(0u, 10u, "lift_deck_") == 0))
        {
            return true;
        }
        if (end == std::string::npos) break;
        pos = (lower[end] == '/') ? (end + 1u) : (end + 2u);
    }
    return false;
}

inline bool isLoadModelName(std::string_view model_name)
{
    if (model_name.empty()) return false;
    const std::string lower = toLowerAscii(model_name);
    return lower == "rolltainer" || (lower.size() > 11u && lower.compare(0u, 11u, "rolltainer_") == 0);
}

inline bool isLoadCollisionName(std::string_view scoped_name)
{
    if (scoped_name.empty()) return false;
    if (isFloorCollisionName(scoped_name)) return false;
    const std::string lower = toLowerAscii(scoped_name);
    if (lower.find("_pocket_") != std::string::npos || lower.find("_shroud_") != std::string::npos) return false;

    std::vector<std::string_view> segs;
    std::size_t                   pos = 0u;
    while (pos < lower.size())
    {
        std::size_t end   = lower.find("::", pos);
        std::size_t slash = lower.find('/', pos);
        if (slash != std::string::npos && (end == std::string::npos || slash < end)) end = slash;
        const std::size_t len = (end == std::string::npos) ? (lower.size() - pos) : (end - pos);
        segs.emplace_back(lower.data() + pos, len);
        if (end == std::string::npos) break;
        pos = (lower[end] == '/') ? (end + 1u) : (end + 2u);
    }
    if (segs.empty()) return false;
    // Gazebo scoped names include the world as segment 0 (<world>::<model>::<link>::<col>);
    // unprefixed names start with <model>::<link>::<col>.
    const std::string_view model_seg = (segs.size() >= 4u) ? segs[1u] : segs[0u];
    return isLoadModelName(model_seg);
}

inline std::string formatLoadContactName(std::string_view scoped_name)
{
    if (scoped_name.size() >= 5u && scoped_name.compare(0u, 5u, "load:") == 0)
    {
        return std::string(scoped_name);
    }
    // Strip leading '<world>::' when Gazebo provides a 4+ segment world-scoped collision name.
    std::size_t sep_count = 0u;
    std::size_t first_sep = std::string_view::npos;
    std::size_t pos       = 0u;
    while (pos < scoped_name.size())
    {
        const std::size_t idx = scoped_name.find("::", pos);
        if (idx == std::string_view::npos) break;
        if (sep_count == 0u) first_sep = idx;
        ++sep_count;
        pos = idx + 2u;
    }
    const std::string_view trimmed =
        (sep_count >= 3u && first_sep != std::string_view::npos) ? scoped_name.substr(first_sep + 2u) : scoped_name;
    std::string out;
    out.reserve(5u + trimmed.size());
    out.append("load:");
    out.append(trimmed);
    return out;
}

inline bool isFiniteContactRecord(const ContactEventRecord &rec) noexcept
{
    return !rec.self_name.empty() && !rec.other_name.empty() &&
           std::isfinite(rec.world_pt_x_m) && std::isfinite(rec.world_pt_y_m) && std::isfinite(rec.world_pt_z_m) &&
           std::isfinite(rec.world_normal_x) && std::isfinite(rec.world_normal_y) && std::isfinite(rec.world_normal_z) &&
           std::isfinite(rec.depth_m) && std::isfinite(rec.force_n) && rec.force_n >= 0.0;
}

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
        if (a.depth_m != b.depth_m) return a.depth_m > b.depth_m;
        if (a.force_n != b.force_n) return a.force_n > b.force_n;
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

inline bool extractJsonInt64Field(std::string_view json, std::string_view key, int64_t &out_val) noexcept
{
    std::size_t i = findJsonKeyValueStart(json, key, false);
    if (i == std::string_view::npos) return false;
    while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
    if (i >= json.size()) return false;
    int64_t    val = 0;
    const auto res = std::from_chars(json.data() + i, json.data() + json.size(), val, 10);
    if (res.ec != std::errc{}) return false;
    out_val = val;
    return true;
}

inline bool extractJsonUint64Field(std::string_view json, std::string_view key, uint64_t &out_val) noexcept
{
    std::size_t i = findJsonKeyValueStart(json, key, false);
    if (i == std::string_view::npos) return false;
    while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
    if (i >= json.size()) return false;
    uint64_t   val = 0u;
    const auto res = std::from_chars(json.data() + i, json.data() + json.size(), val, 10);
    if (res.ec != std::errc{}) return false;
    out_val = val;
    return true;
}

inline bool findJsonArraySpan(std::string_view json, std::string_view arr_key,
                              std::size_t &start_out, std::size_t &end_out) noexcept
{
    const std::size_t kpos = json.find(arr_key);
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
                escaped = false;
            else if (ch == '\\')
                escaped = true;
            else if (ch == '"')
                in_string = false;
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
    start_out = start;
    end_out   = end;
    return true;
}

namespace detail
{

inline void appendContactRecordJson(std::string &out, int64_t sim_ns, const ContactEventRecord &c)
{
    out.append("{\"sim_time_ns\":");
    appendInt64Fast(out, sim_ns);
    out.append(",\"self\":");
    appendJsonEscapedString(out, c.self_name);
    out.append(",\"other\":");
    appendJsonEscapedString(out, c.other_name);
    char nums[256];
    const int n = std::snprintf(
        nums, sizeof(nums),
        ",\"px\":%.6f,\"py\":%.6f,\"pz\":%.6f,\"nx\":%.6f,\"ny\":%.6f,\"nz\":%.6f,\"depth_m\":%.6f,\"force_n\":%.6f}",
        c.world_pt_x_m, c.world_pt_y_m, c.world_pt_z_m,
        c.world_normal_x, c.world_normal_y, c.world_normal_z,
        c.depth_m, c.force_n);
    if (n > 0 && static_cast<std::size_t>(n) < sizeof(nums))
    {
        out.append(nums, static_cast<std::size_t>(n));
    }
    else
    {
        out.append(",\"px\":");
        appendFixedDoubleFast(out, c.world_pt_x_m, 6);
        out.append(",\"py\":");
        appendFixedDoubleFast(out, c.world_pt_y_m, 6);
        out.append(",\"pz\":");
        appendFixedDoubleFast(out, c.world_pt_z_m, 6);
        out.append(",\"nx\":");
        appendFixedDoubleFast(out, c.world_normal_x, 6);
        out.append(",\"ny\":");
        appendFixedDoubleFast(out, c.world_normal_y, 6);
        out.append(",\"nz\":");
        appendFixedDoubleFast(out, c.world_normal_z, 6);
        out.append(",\"depth_m\":");
        appendFixedDoubleFast(out, c.depth_m, 6);
        out.append(",\"force_n\":");
        appendFixedDoubleFast(out, c.force_n, 6);
        out.push_back('}');
    }
}

inline void formatContactsJsonCommonInto(int64_t sim_ns, uint64_t contact_seq,
                                         const std::vector<ContactEventRecord> &contacts,
                                         std::string_view seq_key, std::string_view count_key,
                                         std::string_view arr_key,
                                         std::string &out,
                                         std::size_t max_entries,
                                         uint64_t monitor_hb_seq)
{
    const std::size_t emit_n = std::min(contacts.size(), max_entries);
    out.clear();
    const std::size_t est_bytes = 128u + emit_n * 240u;
    if (out.capacity() < est_bytes) out.reserve(est_bytes);

    out.append("{\"sim_ns\":");
    appendInt64Fast(out, sim_ns);
    out.append(seq_key);
    appendUint64Fast(out, contact_seq);
    out.append(count_key);
    appendUint64Fast(out, static_cast<uint64_t>(contacts.size()));
    if (monitor_hb_seq > 0u)
    {
        out.append(",\"monitor_hb_seq\":");
        appendUint64Fast(out, monitor_hb_seq);
    }
    out.append(arr_key);
    for (std::size_t i = 0u; i < emit_n; ++i)
    {
        if (i > 0u) out.push_back(',');
        appendContactRecordJson(out, sim_ns, contacts[i]);
    }
    out.append("]}");
}

}  // namespace detail

inline void formatContactsJsonInto(int64_t sim_ns, uint64_t contact_seq,
                                   const std::vector<ContactEventRecord> &contacts,
                                   std::string &out,
                                   std::size_t max_entries = kDefaultMaxContactsPerJson,
                                   uint64_t monitor_hb_seq = 0u)
{
    detail::formatContactsJsonCommonInto(
        sim_ns, contact_seq, contacts,
        ",\"contact_seq\":", ",\"contact_count\":", ",\"contacts\":[",
        out, max_entries, monitor_hb_seq);
}

inline std::string formatContactsJson(int64_t sim_ns, uint64_t contact_seq,
                                      const std::vector<ContactEventRecord> &contacts,
                                      std::size_t max_entries = kDefaultMaxContactsPerJson,
                                      uint64_t monitor_hb_seq = 0u)
{
    std::string out;
    formatContactsJsonInto(sim_ns, contact_seq, contacts, out, max_entries, monitor_hb_seq);
    return out;
}

struct ParsedContactsEnvelope
{
    int64_t     sim_ns         = 0;
    uint64_t    contact_seq    = 0u;
    uint64_t    contact_count  = 0u;
    uint64_t    monitor_hb_seq = 0u;
    std::string gt_suffix;
};

inline std::string emptyContactsGtSuffix()
{
    return ",\"contact_count\":0,\"contact_seq\":0,\"contacts\":[]";
}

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
    uint64_t hb_seq = 0u;
    extractJsonUint64Field(json, "monitor_hb_seq", hb_seq);

    std::size_t start = 0u;
    std::size_t end   = 0u;
    if (!findJsonArraySpan(json, "\"contacts\":", start, end)) return false;

    out.sim_ns         = sim_ns;
    out.contact_seq    = contact_seq;
    out.contact_count  = contact_count;
    out.monitor_hb_seq = hb_seq;
    out.gt_suffix.clear();
    const std::size_t need = 64u + (end - start + 1u);
    if (out.gt_suffix.capacity() < need) out.gt_suffix.reserve(need);
    out.gt_suffix.append(",\"contact_count\":");
    appendUint64Fast(out.gt_suffix, contact_count);
    out.gt_suffix.append(",\"contact_seq\":");
    appendUint64Fast(out.gt_suffix, contact_seq);
    out.gt_suffix.append(",\"contacts\":");
    out.gt_suffix.append(json.data() + start, end - start + 1u);
    return true;
}

inline void formatWheelCasterContactsJsonInto(int64_t sim_ns, uint64_t contact_seq,
                                              const std::vector<ContactEventRecord> &contacts,
                                              std::string &out,
                                              std::size_t max_entries = kDefaultMaxContactsPerJson,
                                              uint64_t monitor_hb_seq = 0u)
{
    detail::formatContactsJsonCommonInto(
        sim_ns, contact_seq, contacts,
        ",\"wheel_caster_contact_seq\":", ",\"wheel_caster_contact_count\":", ",\"wheel_caster_contacts\":[",
        out, max_entries, monitor_hb_seq);
}

inline std::string formatWheelCasterContactsJson(int64_t sim_ns, uint64_t contact_seq,
                                                 const std::vector<ContactEventRecord> &contacts,
                                                 std::size_t max_entries = kDefaultMaxContactsPerJson,
                                                 uint64_t monitor_hb_seq = 0u)
{
    std::string out;
    formatWheelCasterContactsJsonInto(sim_ns, contact_seq, contacts, out, max_entries, monitor_hb_seq);
    return out;
}

inline std::string emptyWheelCasterContactsGtSuffix()
{
    return ",\"wheel_caster_contact_count\":0,\"wheel_caster_contact_seq\":0,\"wheel_caster_contacts\":[]";
}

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
    uint64_t hb_seq = 0u;
    extractJsonUint64Field(json, "monitor_hb_seq", hb_seq);

    std::size_t start = 0u;
    std::size_t end   = 0u;
    if (!findJsonArraySpan(json, "\"wheel_caster_contacts\":", start, end)) return false;

    out.sim_ns         = sim_ns;
    out.contact_seq    = contact_seq;
    out.contact_count  = contact_count;
    out.monitor_hb_seq = hb_seq;
    out.gt_suffix.clear();
    const std::size_t need = 96u + (end - start + 1u);
    if (out.gt_suffix.capacity() < need) out.gt_suffix.reserve(need);
    out.gt_suffix.append(",\"wheel_caster_contact_count\":");
    appendUint64Fast(out.gt_suffix, contact_count);
    out.gt_suffix.append(",\"wheel_caster_contact_seq\":");
    appendUint64Fast(out.gt_suffix, contact_seq);
    out.gt_suffix.append(",\"wheel_caster_contacts\":");
    out.gt_suffix.append(json.data() + start, end - start + 1u);
    return true;
}

}  // namespace gazebo_sim
