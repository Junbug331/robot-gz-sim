#pragma once

// Internal binary framing between GazeboSimLinkBridge and DiffDriveFidelityPlugin over gz-transport.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "PluginWireCodec serializes little-endian fields via memcpy and requires a little-endian host");
#else
#error "PluginWireCodec requires __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__"
#endif

namespace gazebo_sim
{

inline constexpr uint32_t    kWheelStatePacketMagic = 0x4C485747u;  // "GWHL"
inline constexpr uint32_t    kWheelCmdPacketMagic   = 0x444D4357u;  // "WCMD"
inline constexpr uint32_t    kArmStatePacketMagic   = 0x4D524147u;  // "GARM"
inline constexpr uint32_t    kArmCmdPacketMagic     = 0x444D4341u;  // "ACMD"
inline constexpr uint32_t    kGripperStatePacketMagic = 0x50524747u;  // "GGRP"
inline constexpr uint32_t    kGripperCmdPacketMagic   = 0x444D4347u;  // "GCMD"
inline constexpr std::size_t kWheelCmdPacketBytes   = 49u;
inline constexpr std::size_t kWheelStatePacketBytes = 73u;
inline constexpr std::size_t kGripperCmdPacketBytes   = 40u;
inline constexpr std::size_t kGripperStatePacketBytes = 68u;
inline constexpr uint32_t    kMaxPluginArmJoints    = 12u;

struct PluginWheelCmdPacket
{
    uint8_t  enable_byte        = 0u;
    uint32_t watchdog_ms        = 0u;
    double   left_vel_rad_s     = 0.0;
    double   right_vel_rad_s    = 0.0;
    double   accel_limit_rad_s2 = 0.0;
    double   decel_limit_rad_s2 = 0.0;
    int64_t  stamp_mono_ns      = 0;
};

struct PluginWheelStatePacket
{
    int64_t  sim_ns          = 0;
    double   left_pos_rad    = 0.0;
    double   right_pos_rad   = 0.0;
    double   left_vel_rad_s  = 0.0;
    double   right_vel_rad_s = 0.0;
    double   left_effort_nm  = 0.0;
    double   right_effort_nm = 0.0;
    double   bus_voltage_v   = 0.0;
    uint8_t  enabled_byte    = 0u;
    uint32_t fault_mask      = 0u;
};

struct PluginArmCmdPacket
{
    uint32_t            kind          = 0u;
    double              scalar        = 0.0;
    int64_t             stamp_mono_ns = 0;
    std::vector<double> target_rad;
};

struct PluginArmStatePacket
{
    int64_t             sim_ns           = 0;
    uint32_t            status_bits      = 0u;
    std::string         model_id;
    uint32_t            digital_in_bits  = 0u;
    uint32_t            digital_out_bits = 0u;
    std::vector<double> pos_rad;
    std::vector<double> vel_rad_s;
    std::vector<double> effort_nm;
};

struct PluginGripperCmdPacket
{
    uint32_t kind            = 0u;
    double   target          = 0.0;
    double   speed_fraction  = 1.0;
    double   effort_fraction = 1.0;
    int64_t  stamp_mono_ns   = 0;
};

struct PluginGripperStatePacket
{
    int64_t  sim_ns        = 0;
    uint32_t status_bits   = 0u;
    uint32_t kind          = 0u;
    double   position_norm = 0.0;
    double   position_phys = 0.0;
    double   velocity_phys = 0.0;
    double   effort_phys   = 0.0;
    double   min_phys      = 0.0;
    double   max_phys      = 0.0;
};

namespace detail
{

template <typename T>
inline void appendLittleEndian(std::string &buf, const T &val)
{
    const std::size_t old_size = buf.size();
    buf.resize(old_size + sizeof(T));
    std::memcpy(&buf[old_size], &val, sizeof(T));
}

template <typename T>
inline bool readLittleEndian(const std::string &buf, std::size_t &offset, T &out)
{
    if (offset + sizeof(T) > buf.size()) return false;
    std::memcpy(&out, &buf[offset], sizeof(T));
    offset += sizeof(T);
    return true;
}

}  // namespace detail

inline std::string encodePluginWheelCmd(const PluginWheelCmdPacket &pkt)
{
    std::string out;
    out.reserve(kWheelCmdPacketBytes);
    detail::appendLittleEndian(out, kWheelCmdPacketMagic);
    detail::appendLittleEndian(out, pkt.enable_byte);
    detail::appendLittleEndian(out, pkt.watchdog_ms);
    detail::appendLittleEndian(out, pkt.left_vel_rad_s);
    detail::appendLittleEndian(out, pkt.right_vel_rad_s);
    detail::appendLittleEndian(out, pkt.accel_limit_rad_s2);
    detail::appendLittleEndian(out, pkt.decel_limit_rad_s2);
    detail::appendLittleEndian(out, pkt.stamp_mono_ns);
    return out;
}

inline bool decodePluginWheelCmd(const std::string &raw, PluginWheelCmdPacket &out, std::string &why)
{
    std::size_t offset = 0u;
    uint32_t    magic  = 0u;
    if (raw.size() != kWheelCmdPacketBytes || !detail::readLittleEndian(raw, offset, magic) ||
        magic != kWheelCmdPacketMagic || !detail::readLittleEndian(raw, offset, out.enable_byte) ||
        !detail::readLittleEndian(raw, offset, out.watchdog_ms) ||
        !detail::readLittleEndian(raw, offset, out.left_vel_rad_s) ||
        !detail::readLittleEndian(raw, offset, out.right_vel_rad_s) ||
        !detail::readLittleEndian(raw, offset, out.accel_limit_rad_s2) ||
        !detail::readLittleEndian(raw, offset, out.decel_limit_rad_s2) ||
        !detail::readLittleEndian(raw, offset, out.stamp_mono_ns))
    {
        std::ostringstream oss;
        oss << "bad framing bytes=" << raw.size() << " (expected " << kWheelCmdPacketBytes
            << ") magic=0x" << std::hex << magic << std::dec;
        why = oss.str();
        return false;
    }
    return true;
}

inline void encodePluginWheelStateInto(const PluginWheelStatePacket &pkt, std::string &out)
{
    out.clear();
    if (out.capacity() < kWheelStatePacketBytes) out.reserve(kWheelStatePacketBytes);
    detail::appendLittleEndian(out, kWheelStatePacketMagic);
    detail::appendLittleEndian(out, pkt.sim_ns);
    detail::appendLittleEndian(out, pkt.left_pos_rad);
    detail::appendLittleEndian(out, pkt.right_pos_rad);
    detail::appendLittleEndian(out, pkt.left_vel_rad_s);
    detail::appendLittleEndian(out, pkt.right_vel_rad_s);
    detail::appendLittleEndian(out, pkt.left_effort_nm);
    detail::appendLittleEndian(out, pkt.right_effort_nm);
    detail::appendLittleEndian(out, pkt.bus_voltage_v);
    detail::appendLittleEndian(out, pkt.enabled_byte);
    detail::appendLittleEndian(out, pkt.fault_mask);
}

inline std::string encodePluginWheelState(const PluginWheelStatePacket &pkt)
{
    std::string out;
    encodePluginWheelStateInto(pkt, out);
    return out;
}

inline bool decodePluginWheelState(const std::string &raw, PluginWheelStatePacket &out)
{
    std::size_t offset = 0u;
    uint32_t    magic  = 0u;
    return raw.size() == kWheelStatePacketBytes && detail::readLittleEndian(raw, offset, magic) &&
           magic == kWheelStatePacketMagic && detail::readLittleEndian(raw, offset, out.sim_ns) &&
           detail::readLittleEndian(raw, offset, out.left_pos_rad) &&
           detail::readLittleEndian(raw, offset, out.right_pos_rad) &&
           detail::readLittleEndian(raw, offset, out.left_vel_rad_s) &&
           detail::readLittleEndian(raw, offset, out.right_vel_rad_s) &&
           detail::readLittleEndian(raw, offset, out.left_effort_nm) &&
           detail::readLittleEndian(raw, offset, out.right_effort_nm) &&
           detail::readLittleEndian(raw, offset, out.bus_voltage_v) &&
           detail::readLittleEndian(raw, offset, out.enabled_byte) &&
           detail::readLittleEndian(raw, offset, out.fault_mask);
}

inline std::string encodePluginArmCmd(const PluginArmCmdPacket &pkt)
{
    const uint32_t n = static_cast<uint32_t>(pkt.target_rad.size());
    std::string    out;
    out.reserve(28u + 8u * n);
    detail::appendLittleEndian(out, kArmCmdPacketMagic);
    detail::appendLittleEndian(out, pkt.kind);
    detail::appendLittleEndian(out, n);
    detail::appendLittleEndian(out, pkt.scalar);
    detail::appendLittleEndian(out, pkt.stamp_mono_ns);
    for (double q : pkt.target_rad) detail::appendLittleEndian(out, q);
    return out;
}

inline bool decodePluginArmCmd(const std::string &raw, PluginArmCmdPacket &out, std::string &why)
{
    std::size_t offset = 0u;
    uint32_t    magic  = 0u;
    uint32_t    n      = 0u;
    if (!detail::readLittleEndian(raw, offset, magic) || magic != kArmCmdPacketMagic ||
        !detail::readLittleEndian(raw, offset, out.kind) || !detail::readLittleEndian(raw, offset, n) ||
        !detail::readLittleEndian(raw, offset, out.scalar) ||
        !detail::readLittleEndian(raw, offset, out.stamp_mono_ns) || n > kMaxPluginArmJoints ||
        raw.size() != offset + 8u * static_cast<std::size_t>(n))
    {
        why = "bad arm_cmd plugin framing bytes=" + std::to_string(raw.size());
        return false;
    }
    out.target_rad.resize(n);
    for (uint32_t i = 0; i < n; ++i)
    {
        if (!detail::readLittleEndian(raw, offset, out.target_rad[i])) return false;
    }
    return true;
}

inline std::string encodePluginArmState(const PluginArmStatePacket &pkt)
{
    const uint32_t n = static_cast<uint32_t>(pkt.pos_rad.size());
    char           model_buf[16]{};
    const std::size_t copy_len = std::min<std::size_t>(pkt.model_id.size(), 16u);
    if (copy_len > 0u) std::memcpy(model_buf, pkt.model_id.data(), copy_len);

    std::string out;
    out.reserve(44u + 24u * n);
    detail::appendLittleEndian(out, kArmStatePacketMagic);
    detail::appendLittleEndian(out, pkt.sim_ns);
    detail::appendLittleEndian(out, pkt.status_bits);
    detail::appendLittleEndian(out, n);
    out.append(model_buf, 16u);
    detail::appendLittleEndian(out, pkt.digital_in_bits);
    detail::appendLittleEndian(out, pkt.digital_out_bits);
    for (uint32_t i = 0; i < n; ++i) detail::appendLittleEndian(out, pkt.pos_rad[i]);
    for (uint32_t i = 0; i < n; ++i) detail::appendLittleEndian(out, i < pkt.vel_rad_s.size() ? pkt.vel_rad_s[i] : 0.0);
    for (uint32_t i = 0; i < n; ++i) detail::appendLittleEndian(out, i < pkt.effort_nm.size() ? pkt.effort_nm[i] : 0.0);
    return out;
}

inline bool decodePluginArmState(const std::string &raw, PluginArmStatePacket &out)
{
    std::size_t offset = 0u;
    uint32_t    magic  = 0u;
    uint32_t    n      = 0u;
    if (!detail::readLittleEndian(raw, offset, magic) || magic != kArmStatePacketMagic ||
        !detail::readLittleEndian(raw, offset, out.sim_ns) ||
        !detail::readLittleEndian(raw, offset, out.status_bits) || !detail::readLittleEndian(raw, offset, n) ||
        n == 0u || n > kMaxPluginArmJoints || offset + 24u + 24u * static_cast<std::size_t>(n) != raw.size())
    {
        return false;
    }
    std::size_t model_len = 0u;
    while (model_len < 16u && raw[offset + model_len] != '\0') ++model_len;
    out.model_id.assign(raw.data() + offset, model_len);
    offset += 16u;
    if (!detail::readLittleEndian(raw, offset, out.digital_in_bits) ||
        !detail::readLittleEndian(raw, offset, out.digital_out_bits))
    {
        return false;
    }
    out.pos_rad.resize(n);
    out.vel_rad_s.resize(n);
    out.effort_nm.resize(n);
    for (uint32_t i = 0; i < n; ++i) detail::readLittleEndian(raw, offset, out.pos_rad[i]);
    for (uint32_t i = 0; i < n; ++i) detail::readLittleEndian(raw, offset, out.vel_rad_s[i]);
    for (uint32_t i = 0; i < n; ++i) detail::readLittleEndian(raw, offset, out.effort_nm[i]);
    return true;
}

inline std::string encodePluginGripperCmd(const PluginGripperCmdPacket &pkt)
{
    std::string out;
    out.reserve(kGripperCmdPacketBytes);
    detail::appendLittleEndian(out, kGripperCmdPacketMagic);
    detail::appendLittleEndian(out, pkt.kind);
    detail::appendLittleEndian(out, pkt.target);
    detail::appendLittleEndian(out, pkt.speed_fraction);
    detail::appendLittleEndian(out, pkt.effort_fraction);
    detail::appendLittleEndian(out, pkt.stamp_mono_ns);
    return out;
}

inline bool decodePluginGripperCmd(const std::string &raw, PluginGripperCmdPacket &out, std::string &why)
{
    std::size_t offset = 0u;
    uint32_t    magic  = 0u;
    if (raw.size() != kGripperCmdPacketBytes || !detail::readLittleEndian(raw, offset, magic) ||
        magic != kGripperCmdPacketMagic || !detail::readLittleEndian(raw, offset, out.kind) ||
        !detail::readLittleEndian(raw, offset, out.target) ||
        !detail::readLittleEndian(raw, offset, out.speed_fraction) ||
        !detail::readLittleEndian(raw, offset, out.effort_fraction) ||
        !detail::readLittleEndian(raw, offset, out.stamp_mono_ns))
    {
        why = "bad gripper_cmd plugin framing bytes=" + std::to_string(raw.size());
        return false;
    }
    return true;
}

inline std::string encodePluginGripperState(const PluginGripperStatePacket &pkt)
{
    std::string out;
    out.reserve(kGripperStatePacketBytes);
    detail::appendLittleEndian(out, kGripperStatePacketMagic);
    detail::appendLittleEndian(out, pkt.sim_ns);
    detail::appendLittleEndian(out, pkt.status_bits);
    detail::appendLittleEndian(out, pkt.kind);
    detail::appendLittleEndian(out, pkt.position_norm);
    detail::appendLittleEndian(out, pkt.position_phys);
    detail::appendLittleEndian(out, pkt.velocity_phys);
    detail::appendLittleEndian(out, pkt.effort_phys);
    detail::appendLittleEndian(out, pkt.min_phys);
    detail::appendLittleEndian(out, pkt.max_phys);
    return out;
}

inline bool decodePluginGripperState(const std::string &raw, PluginGripperStatePacket &out)
{
    std::size_t offset = 0u;
    uint32_t    magic  = 0u;
    return raw.size() == kGripperStatePacketBytes && detail::readLittleEndian(raw, offset, magic) &&
           magic == kGripperStatePacketMagic && detail::readLittleEndian(raw, offset, out.sim_ns) &&
           detail::readLittleEndian(raw, offset, out.status_bits) &&
           detail::readLittleEndian(raw, offset, out.kind) &&
           detail::readLittleEndian(raw, offset, out.position_norm) &&
           detail::readLittleEndian(raw, offset, out.position_phys) &&
           detail::readLittleEndian(raw, offset, out.velocity_phys) &&
           detail::readLittleEndian(raw, offset, out.effort_phys) &&
           detail::readLittleEndian(raw, offset, out.min_phys) &&
           detail::readLittleEndian(raw, offset, out.max_phys);
}

}  // namespace gazebo_sim
