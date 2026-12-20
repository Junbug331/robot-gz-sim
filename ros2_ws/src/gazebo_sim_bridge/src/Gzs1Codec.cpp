#include "gazebo_sim_bridge/Gzs1Codec.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "Gzs1Codec serializes fixed-width little-endian fields via memcpy and requires a little-endian host");
#else
#error "Gzs1Codec requires __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__"
#endif

namespace gazebo_sim_bridge
{
namespace
{

template <typename T>
void putLe(std::vector<uint8_t> &buf, T val)
{
    const std::size_t off = buf.size();
    buf.resize(off + sizeof(T));
    std::memcpy(&buf[off], &val, sizeof(T));
}

template <typename T>
bool getLe(const uint8_t *data, std::size_t size, std::size_t &off, T &out)
{
    if (off + sizeof(T) > size) return false;
    std::memcpy(&out, data + off, sizeof(T));
    off += sizeof(T);
    return true;
}

void writeHeader(std::vector<uint8_t> &buf, const Gzs1Origin &origin, Gzs1MessageType type, uint32_t payload_bytes)
{
    buf.clear();
    buf.reserve(kGzs1HeaderBytes + payload_bytes);
    putLe<uint32_t>(buf, kGzs1Magic);
    putLe<uint16_t>(buf, kGzs1Version);
    putLe<uint16_t>(buf, static_cast<uint16_t>(type));
    putLe<uint16_t>(buf, origin.sensor_id);
    putLe<uint16_t>(buf, origin.flags);
    putLe<uint32_t>(buf, origin.seq);
    putLe<int64_t>(buf, origin.stamp_mono_ns);
    putLe<uint32_t>(buf, payload_bytes);
    putLe<uint32_t>(buf, 0u);
}

bool parseHeader(const uint8_t *data, std::size_t size, Gzs1MessageType expected_type,
                 Gzs1Header &hdr, std::size_t &off, std::string &why)
{
    if (!data || size < kGzs1HeaderBytes)
    {
        why = "size=" + std::to_string(size) + " shorter than 32-byte GZS1 header";
        return false;
    }
    off = 0;
    if (!getLe(data, size, off, hdr.magic) || !getLe(data, size, off, hdr.version) ||
        !getLe(data, size, off, hdr.type) || !getLe(data, size, off, hdr.sensor_id) ||
        !getLe(data, size, off, hdr.flags) || !getLe(data, size, off, hdr.seq) ||
        !getLe(data, size, off, hdr.stamp_mono_ns) || !getLe(data, size, off, hdr.payload_bytes) ||
        !getLe(data, size, off, hdr.reserved))
    {
        why = "truncated GZS1 header size=" + std::to_string(size);
        return false;
    }
    if (hdr.magic != kGzs1Magic)
    {
        std::ostringstream oss;
        oss << "magic=0x" << std::hex << hdr.magic << " (expected 0x" << kGzs1Magic << ")";
        why = oss.str();
        return false;
    }
    if (hdr.version != kGzs1Version)
    {
        why = "version=" + std::to_string(hdr.version) + " (expected " + std::to_string(kGzs1Version) + ")";
        return false;
    }
    if (hdr.type != static_cast<uint16_t>(expected_type))
    {
        why = "type=" + std::to_string(hdr.type) + " (expected " +
              std::to_string(static_cast<uint16_t>(expected_type)) + ")";
        return false;
    }
    if (hdr.payload_bytes != size - kGzs1HeaderBytes)
    {
        why = "payload_bytes=" + std::to_string(hdr.payload_bytes) +
              " != frame_payload=" + std::to_string(size - kGzs1HeaderBytes);
        return false;
    }
    return true;
}

}  // namespace

void encodeWheelStateInto(const Gzs1Origin &origin, const WheelStatePayload &p, std::vector<uint8_t> &buf)
{
    writeHeader(buf, origin, Gzs1MessageType::WheelState, static_cast<uint32_t>(kWheelStatePayloadBytes));
    putLe<double>(buf, p.left_pos_rad);
    putLe<double>(buf, p.right_pos_rad);
    putLe<double>(buf, p.left_vel_rad_s);
    putLe<double>(buf, p.right_vel_rad_s);
    putLe<double>(buf, p.left_effort_nm);
    putLe<double>(buf, p.right_effort_nm);
    putLe<double>(buf, p.bus_voltage_v);
    putLe<uint8_t>(buf, p.enabled ? 1u : 0u);
    putLe<uint8_t>(buf, 0u);
    putLe<uint8_t>(buf, 0u);
    putLe<uint8_t>(buf, 0u);
    putLe<uint32_t>(buf, p.fault_mask);
}

std::vector<uint8_t> encodeWheelState(const Gzs1Origin &origin, const WheelStatePayload &p)
{
    std::vector<uint8_t> buf;
    encodeWheelStateInto(origin, p, buf);
    return buf;
}

std::vector<uint8_t> encodeWheelCmd(const Gzs1Origin &origin, const WheelCmdPayload &p)
{
    std::vector<uint8_t> buf;
    writeHeader(buf, origin, Gzs1MessageType::WheelCmd, static_cast<uint32_t>(kWheelCmdPayloadBytes));
    putLe<uint8_t>(buf, p.enable ? 1u : 0u);
    putLe<uint8_t>(buf, 0u);
    putLe<uint8_t>(buf, 0u);
    putLe<uint8_t>(buf, 0u);
    putLe<uint32_t>(buf, p.watchdog_ms);
    putLe<double>(buf, p.left_vel_rad_s);
    putLe<double>(buf, p.right_vel_rad_s);
    putLe<double>(buf, p.accel_limit_rad_s2);
    putLe<double>(buf, p.decel_limit_rad_s2);
    return buf;
}

void encodeLidarScanInto(const Gzs1Origin &origin, const LidarScanPayload &p, std::vector<uint8_t> &buf)
{
    const uint32_t n = static_cast<uint32_t>(p.ranges_m.size());
    const uint32_t i = static_cast<uint32_t>(p.intensities.size());
    const uint32_t t = static_cast<uint32_t>(p.beam_time_offset_us.size());
    const uint32_t payload_bytes =
        static_cast<uint32_t>(kLidarScanPayloadHeaderBytes + 4u * (n + i + t));
    writeHeader(buf, origin, Gzs1MessageType::LidarScan, payload_bytes);
    putLe<int64_t>(buf, p.scan_start_ns);
    putLe<int64_t>(buf, p.scan_end_ns);
    putLe<float>(buf, p.angle_min_rad);
    putLe<float>(buf, p.angle_increment_rad);
    putLe<float>(buf, p.range_min_m);
    putLe<float>(buf, p.range_max_m);
    putLe<int32_t>(buf, p.sweep_direction);
    putLe<uint32_t>(buf, n);
    putLe<uint32_t>(buf, i);
    putLe<uint32_t>(buf, t);
    const std::size_t off0 = buf.size();
    const std::size_t rn   = static_cast<std::size_t>(n) * sizeof(float);
    const std::size_t in   = static_cast<std::size_t>(i) * sizeof(float);
    const std::size_t tn   = static_cast<std::size_t>(t) * sizeof(int32_t);
    buf.resize(off0 + rn + in + tn);
    if (rn > 0u) std::memcpy(&buf[off0], p.ranges_m.data(), rn);
    if (in > 0u) std::memcpy(&buf[off0 + rn], p.intensities.data(), in);
    if (tn > 0u) std::memcpy(&buf[off0 + rn + in], p.beam_time_offset_us.data(), tn);
}

std::vector<uint8_t> encodeLidarScan(const Gzs1Origin &origin, const LidarScanPayload &p)
{
    std::vector<uint8_t> buf;
    encodeLidarScanInto(origin, p, buf);
    return buf;
}

void encodeImuSampleInto(const Gzs1Origin &origin, const ImuSamplePayload &p, std::vector<uint8_t> &buf)
{
    writeHeader(buf, origin, Gzs1MessageType::ImuSample, static_cast<uint32_t>(kImuSamplePayloadBytes));
    for (double v : p.accel_mps2) putLe<double>(buf, v);
    for (double v : p.gyro_rad_s) putLe<double>(buf, v);
    for (double v : p.quat_xyzw) putLe<double>(buf, v);
    putLe<uint32_t>(buf, p.flags);
    putLe<uint32_t>(buf, 0u);
}

std::vector<uint8_t> encodeImuSample(const Gzs1Origin &origin, const ImuSamplePayload &p)
{
    std::vector<uint8_t> buf;
    encodeImuSampleInto(origin, p, buf);
    return buf;
}

std::vector<uint8_t> encodeLiftFrame(const Gzs1Origin &origin, const LiftFramePayload &p)
{
    std::vector<uint8_t> buf;
    writeHeader(buf, origin, Gzs1MessageType::LiftFrame, static_cast<uint32_t>(kLiftFramePayloadBytes));
    putLe<uint32_t>(buf, p.can_id);
    putLe<uint8_t>(buf, p.dlc);
    putLe<uint8_t>(buf, 0u);
    putLe<uint8_t>(buf, 0u);
    putLe<uint8_t>(buf, 0u);
    for (uint8_t b : p.data) putLe<uint8_t>(buf, b);
    return buf;
}

void encodeArmStateInto(const Gzs1Origin &origin, const ArmStatePayload &p, std::vector<uint8_t> &buf)
{
    const uint32_t n             = static_cast<uint32_t>(p.pos_rad.size());
    const uint32_t payload_bytes = static_cast<uint32_t>(kArmStatePayloadHeaderBytes + 24u * n);
    writeHeader(buf, origin, Gzs1MessageType::ArmState, payload_bytes);
    putLe<uint32_t>(buf, p.status_bits);
    putLe<uint32_t>(buf, n);
    std::array<uint8_t, kArmModelIdBytes> model_buf{};
    const std::size_t copy_len = std::min(p.model_id.size(), kArmModelIdBytes);
    if (copy_len > 0u) std::memcpy(model_buf.data(), p.model_id.data(), copy_len);
    for (uint8_t b : model_buf) putLe<uint8_t>(buf, b);
    putLe<uint32_t>(buf, p.digital_in_bits);
    putLe<uint32_t>(buf, p.digital_out_bits);
    for (uint32_t i = 0; i < n; ++i) putLe<double>(buf, p.pos_rad[i]);
    for (uint32_t i = 0; i < n; ++i) putLe<double>(buf, i < p.vel_rad_s.size() ? p.vel_rad_s[i] : 0.0);
    for (uint32_t i = 0; i < n; ++i) putLe<double>(buf, i < p.effort_nm.size() ? p.effort_nm[i] : 0.0);
}

std::vector<uint8_t> encodeArmState(const Gzs1Origin &origin, const ArmStatePayload &p)
{
    std::vector<uint8_t> buf;
    encodeArmStateInto(origin, p, buf);
    return buf;
}

std::vector<uint8_t> encodeArmCmd(const Gzs1Origin &origin, const ArmCmdPayload &p)
{
    const uint32_t n             = static_cast<uint32_t>(p.target_rad.size());
    const uint32_t payload_bytes = static_cast<uint32_t>(kArmCmdPayloadHeaderBytes + 8u * n);
    std::vector<uint8_t> buf;
    writeHeader(buf, origin, Gzs1MessageType::ArmCmd, payload_bytes);
    putLe<uint32_t>(buf, static_cast<uint32_t>(p.kind));
    putLe<uint32_t>(buf, n);
    putLe<double>(buf, p.scalar);
    for (double q : p.target_rad) putLe<double>(buf, q);
    return buf;
}

void encodeGripperStateInto(const Gzs1Origin &origin, const GripperStatePayload &p, std::vector<uint8_t> &buf)
{
    writeHeader(buf, origin, Gzs1MessageType::GripperState, static_cast<uint32_t>(kGripperStatePayloadBytes));
    putLe<uint32_t>(buf, p.status_bits);
    putLe<uint32_t>(buf, static_cast<uint32_t>(p.kind));
    putLe<double>(buf, p.position_norm);
    putLe<double>(buf, p.position_phys);
    putLe<double>(buf, p.velocity_phys);
    putLe<double>(buf, p.effort_phys);
    putLe<double>(buf, p.min_phys);
    putLe<double>(buf, p.max_phys);
}

std::vector<uint8_t> encodeGripperState(const Gzs1Origin &origin, const GripperStatePayload &p)
{
    std::vector<uint8_t> buf;
    encodeGripperStateInto(origin, p, buf);
    return buf;
}

std::vector<uint8_t> encodeGripperCmd(const Gzs1Origin &origin, const GripperCmdPayload &p)
{
    std::vector<uint8_t> buf;
    writeHeader(buf, origin, Gzs1MessageType::GripperCmd, static_cast<uint32_t>(kGripperCmdPayloadBytes));
    putLe<uint32_t>(buf, static_cast<uint32_t>(p.kind));
    putLe<uint32_t>(buf, 0u);
    putLe<double>(buf, p.target);
    putLe<double>(buf, p.speed_fraction);
    putLe<double>(buf, p.effort_fraction);
    return buf;
}

std::optional<DecodedFrame<WheelCmdPayload>> decodeWheelCmd(const uint8_t *data, std::size_t size, std::string &why)
{
    DecodedFrame<WheelCmdPayload> out;
    std::size_t                   off = 0;
    if (!parseHeader(data, size, Gzs1MessageType::WheelCmd, out.header, off, why)) return std::nullopt;
    if (out.header.payload_bytes != kWheelCmdPayloadBytes)
    {
        why = "payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected 40)";
        return std::nullopt;
    }
    uint8_t enable_byte = 0;
    uint8_t pad[3]{};
    if (!getLe(data, size, off, enable_byte) || !getLe(data, size, off, pad[0]) || !getLe(data, size, off, pad[1]) ||
        !getLe(data, size, off, pad[2]) || !getLe(data, size, off, out.payload.watchdog_ms) ||
        !getLe(data, size, off, out.payload.left_vel_rad_s) || !getLe(data, size, off, out.payload.right_vel_rad_s) ||
        !getLe(data, size, off, out.payload.accel_limit_rad_s2) ||
        !getLe(data, size, off, out.payload.decel_limit_rad_s2))
    {
        why = "truncated wheel_cmd payload size=" + std::to_string(size);
        return std::nullopt;
    }
    if (!gazebo_sim::validateWheelCmdValues(enable_byte, out.payload.left_vel_rad_s, out.payload.right_vel_rad_s,
                                            out.payload.accel_limit_rad_s2, out.payload.decel_limit_rad_s2,
                                            gazebo_sim::kMaxWheelSpeedRadS, why))
    {
        return std::nullopt;
    }
    out.payload.enable = enable_byte == 1u;
    return out;
}

std::optional<DecodedFrame<WheelStatePayload>> decodeWheelState(const uint8_t *data, std::size_t size, std::string &why)
{
    DecodedFrame<WheelStatePayload> out;
    std::size_t                     off = 0;
    if (!parseHeader(data, size, Gzs1MessageType::WheelState, out.header, off, why)) return std::nullopt;
    if (out.header.payload_bytes != kWheelStatePayloadBytes)
    {
        why = "wheel_state payload size != 64";
        return std::nullopt;
    }
    uint8_t enable_byte = 0;
    uint8_t pad[3]{};
    if (!getLe(data, size, off, out.payload.left_pos_rad) || !getLe(data, size, off, out.payload.right_pos_rad) ||
        !getLe(data, size, off, out.payload.left_vel_rad_s) || !getLe(data, size, off, out.payload.right_vel_rad_s) ||
        !getLe(data, size, off, out.payload.left_effort_nm) || !getLe(data, size, off, out.payload.right_effort_nm) ||
        !getLe(data, size, off, out.payload.bus_voltage_v) || !getLe(data, size, off, enable_byte) ||
        !getLe(data, size, off, pad[0]) || !getLe(data, size, off, pad[1]) || !getLe(data, size, off, pad[2]) ||
        !getLe(data, size, off, out.payload.fault_mask))
    {
        why = "truncated wheel_state payload";
        return std::nullopt;
    }
    if (enable_byte > 1u)
    {
        why = "enabled byte > 1";
        return std::nullopt;
    }
    if (!std::isfinite(out.payload.left_pos_rad) || !std::isfinite(out.payload.right_pos_rad) ||
        !std::isfinite(out.payload.left_vel_rad_s) || !std::isfinite(out.payload.right_vel_rad_s) ||
        !std::isfinite(out.payload.left_effort_nm) || !std::isfinite(out.payload.right_effort_nm) ||
        !std::isfinite(out.payload.bus_voltage_v))
    {
        why = "wheel_state non-finite scalar field";
        return std::nullopt;
    }
    out.payload.enabled = enable_byte == 1u;
    return out;
}

std::optional<DecodedFrame<LidarScanPayload>> decodeLidarScan(const uint8_t *data, std::size_t size, std::string &why)
{
    DecodedFrame<LidarScanPayload> out;
    std::size_t                    off = 0;
    if (!parseHeader(data, size, Gzs1MessageType::LidarScan, out.header, off, why)) return std::nullopt;
    if (out.header.payload_bytes < kLidarScanPayloadHeaderBytes)
    {
        why = "lidar_scan payload < 48";
        return std::nullopt;
    }
    uint32_t n  = 0;
    uint32_t ic = 0;
    uint32_t tc = 0;
    if (!getLe(data, size, off, out.payload.scan_start_ns) || !getLe(data, size, off, out.payload.scan_end_ns) ||
        !getLe(data, size, off, out.payload.angle_min_rad) || !getLe(data, size, off, out.payload.angle_increment_rad) ||
        !getLe(data, size, off, out.payload.range_min_m) || !getLe(data, size, off, out.payload.range_max_m) ||
        !getLe(data, size, off, out.payload.sweep_direction) || !getLe(data, size, off, n) ||
        !getLe(data, size, off, ic) || !getLe(data, size, off, tc))
    {
        why = "truncated lidar_scan header";
        return std::nullopt;
    }
    if (out.payload.scan_end_ns < out.payload.scan_start_ns)
    {
        why = "scan_end_ns < scan_start_ns";
        return std::nullopt;
    }
    if (!std::isfinite(out.payload.angle_min_rad) || !std::isfinite(out.payload.angle_increment_rad) ||
        !std::isfinite(out.payload.range_min_m) || !std::isfinite(out.payload.range_max_m))
    {
        why = "lidar_scan non-finite scalar metadata";
        return std::nullopt;
    }
    if (out.payload.sweep_direction != 1 && out.payload.sweep_direction != -1)
    {
        why = "invalid sweep_direction";
        return std::nullopt;
    }
    if (n > kGzs1MaxScanBeams)
    {
        why = "beam_count > 65535";
        return std::nullopt;
    }
    if ((ic != 0u && ic != n) || (tc != 0u && tc != n))
    {
        why = "invalid intensity/offset count";
        return std::nullopt;
    }
    const std::size_t expected = kLidarScanPayloadHeaderBytes + 4u * (static_cast<std::size_t>(n) + ic + tc);
    if (out.header.payload_bytes != expected)
    {
        why = "lidar_scan payload size mismatch";
        return std::nullopt;
    }
    out.payload.ranges_m.resize(n);
    out.payload.intensities.resize(ic);
    out.payload.beam_time_offset_us.resize(tc);
    for (uint32_t k = 0; k < n; ++k) getLe(data, size, off, out.payload.ranges_m[k]);
    for (uint32_t k = 0; k < ic; ++k) getLe(data, size, off, out.payload.intensities[k]);
    for (uint32_t k = 0; k < tc; ++k) getLe(data, size, off, out.payload.beam_time_offset_us[k]);
    return out;
}

std::optional<DecodedFrame<ImuSamplePayload>> decodeImuSample(const uint8_t *data, std::size_t size, std::string &why)
{
    DecodedFrame<ImuSamplePayload> out;
    std::size_t                    off = 0;
    if (!parseHeader(data, size, Gzs1MessageType::ImuSample, out.header, off, why)) return std::nullopt;
    if (out.header.payload_bytes != kImuSamplePayloadBytes)
    {
        why = "imu_sample payload size != 88";
        return std::nullopt;
    }
    uint32_t reserved = 0;
    for (double &v : out.payload.accel_mps2) getLe(data, size, off, v);
    for (double &v : out.payload.gyro_rad_s) getLe(data, size, off, v);
    for (double &v : out.payload.quat_xyzw) getLe(data, size, off, v);
    if (!getLe(data, size, off, out.payload.flags) || !getLe(data, size, off, reserved))
    {
        why = "truncated imu_sample payload";
        return std::nullopt;
    }
    for (double v : out.payload.accel_mps2)
    {
        if (!std::isfinite(v)) { why = "imu_sample non-finite accel_mps2"; return std::nullopt; }
    }
    for (double v : out.payload.gyro_rad_s)
    {
        if (!std::isfinite(v)) { why = "imu_sample non-finite gyro_rad_s"; return std::nullopt; }
    }
    for (double v : out.payload.quat_xyzw)
    {
        if (!std::isfinite(v)) { why = "imu_sample non-finite quat_xyzw"; return std::nullopt; }
    }
    return out;
}

std::optional<DecodedFrame<LiftFramePayload>> decodeLiftFrame(const uint8_t *data, std::size_t size, std::string &why)
{
    DecodedFrame<LiftFramePayload> out;
    std::size_t                    off = 0;
    if (!parseHeader(data, size, Gzs1MessageType::LiftFrame, out.header, off, why)) return std::nullopt;
    if (out.header.payload_bytes != kLiftFramePayloadBytes)
    {
        why = "lift_frame payload size != 16";
        return std::nullopt;
    }
    uint8_t pad[3]{};
    if (!getLe(data, size, off, out.payload.can_id) || !getLe(data, size, off, out.payload.dlc) ||
        !getLe(data, size, off, pad[0]) || !getLe(data, size, off, pad[1]) || !getLe(data, size, off, pad[2]))
    {
        why = "truncated lift_frame header";
        return std::nullopt;
    }
    if (out.payload.dlc > 8u)
    {
        why = "dlc > 8";
        return std::nullopt;
    }
    for (uint8_t &b : out.payload.data) getLe(data, size, off, b);
    return out;
}

std::optional<DecodedFrame<ArmStatePayload>> decodeArmState(const uint8_t *data, std::size_t size, std::string &why)
{
    DecodedFrame<ArmStatePayload> out;
    std::size_t                   off = 0;
    if (!parseHeader(data, size, Gzs1MessageType::ArmState, out.header, off, why)) return std::nullopt;
    if (out.header.payload_bytes < kArmStatePayloadHeaderBytes)
    {
        why = "arm_state payload < 32";
        return std::nullopt;
    }
    uint32_t n = 0;
    std::array<uint8_t, kArmModelIdBytes> model_buf{};
    if (!getLe(data, size, off, out.payload.status_bits) || !getLe(data, size, off, n))
    {
        why = "truncated arm_state header";
        return std::nullopt;
    }
    for (uint8_t &b : model_buf)
    {
        if (!getLe(data, size, off, b))
        {
            why = "truncated arm_state model_id";
            return std::nullopt;
        }
    }
    if (!getLe(data, size, off, out.payload.digital_in_bits) || !getLe(data, size, off, out.payload.digital_out_bits))
    {
        why = "truncated arm_state dio";
        return std::nullopt;
    }
    if ((out.payload.status_bits & ~kArmStatusKnownMask) != 0u)
    {
        why = "arm_state unknown status_bits";
        return std::nullopt;
    }
    if (n == 0u || n > kMaxArmJoints)
    {
        why = "arm_state joint_count outside 1..12";
        return std::nullopt;
    }
    const std::size_t expected = kArmStatePayloadHeaderBytes + 24u * static_cast<std::size_t>(n);
    if (out.header.payload_bytes != expected)
    {
        why = "arm_state payload size mismatch";
        return std::nullopt;
    }
    std::size_t model_len = 0;
    while (model_len < kArmModelIdBytes && model_buf[model_len] != 0u) ++model_len;
    out.payload.model_id.assign(reinterpret_cast<const char *>(model_buf.data()), model_len);
    out.payload.pos_rad.resize(n);
    out.payload.vel_rad_s.resize(n);
    out.payload.effort_nm.resize(n);
    for (uint32_t i = 0; i < n; ++i)
    {
        getLe(data, size, off, out.payload.pos_rad[i]);
        if (!std::isfinite(out.payload.pos_rad[i])) { why = "arm_state non-finite pos_rad"; return std::nullopt; }
    }
    for (uint32_t i = 0; i < n; ++i)
    {
        getLe(data, size, off, out.payload.vel_rad_s[i]);
        if (!std::isfinite(out.payload.vel_rad_s[i])) { why = "arm_state non-finite vel_rad_s"; return std::nullopt; }
    }
    for (uint32_t i = 0; i < n; ++i)
    {
        getLe(data, size, off, out.payload.effort_nm[i]);
        if (!std::isfinite(out.payload.effort_nm[i])) { why = "arm_state non-finite effort_nm"; return std::nullopt; }
    }
    return out;
}

std::optional<DecodedFrame<ArmCmdPayload>> decodeArmCmd(const uint8_t *data, std::size_t size, std::string &why)
{
    DecodedFrame<ArmCmdPayload> out;
    std::size_t                 off = 0;
    if (!parseHeader(data, size, Gzs1MessageType::ArmCmd, out.header, off, why)) return std::nullopt;
    if (out.header.payload_bytes < kArmCmdPayloadHeaderBytes)
    {
        why = "arm_cmd payload < 16";
        return std::nullopt;
    }
    uint32_t raw_kind = 0;
    uint32_t n        = 0;
    if (!getLe(data, size, off, raw_kind) || !getLe(data, size, off, n) || !getLe(data, size, off, out.payload.scalar))
    {
        why = "truncated arm_cmd header";
        return std::nullopt;
    }
    if (raw_kind < static_cast<uint32_t>(ArmCmdKind::Enable) ||
        raw_kind > static_cast<uint32_t>(ArmCmdKind::SetMode))
    {
        why = "arm_cmd kind=" + std::to_string(raw_kind) + " outside 1..7";
        return std::nullopt;
    }
    out.payload.kind = static_cast<ArmCmdKind>(raw_kind);
    if (!std::isfinite(out.payload.scalar))
    {
        why = "arm_cmd non-finite scalar";
        return std::nullopt;
    }
    if (out.payload.kind == ArmCmdKind::MoveJoints)
    {
        if (n == 0u || n > kMaxArmJoints)
        {
            why = "arm_cmd MOVE_JOINTS joint_count outside 1..12";
            return std::nullopt;
        }
        if (out.payload.scalar <= 0.0 || out.payload.scalar > 1.0)
        {
            why = "arm_cmd MOVE_JOINTS scalar outside (0, 1]";
            return std::nullopt;
        }
    }
    else
    {
        if (n != 0u)
        {
            why = "arm_cmd non-move kind requires joint_count=0";
            return std::nullopt;
        }
        if (out.payload.kind == ArmCmdKind::SpeedOverride && (out.payload.scalar <= 0.0 || out.payload.scalar > 1.0))
        {
            why = "arm_cmd SPEED_OVERRIDE scalar outside (0, 1]";
            return std::nullopt;
        }
        if (out.payload.kind == ArmCmdKind::SetMode && out.payload.scalar != 0.0 && out.payload.scalar != 1.0)
        {
            why = "arm_cmd SET_MODE scalar must be 0.0 or 1.0";
            return std::nullopt;
        }
    }
    const std::size_t expected = kArmCmdPayloadHeaderBytes + 8u * static_cast<std::size_t>(n);
    if (out.header.payload_bytes != expected)
    {
        why = "arm_cmd payload size mismatch";
        return std::nullopt;
    }
    out.payload.target_rad.resize(n);
    for (uint32_t i = 0; i < n; ++i)
    {
        getLe(data, size, off, out.payload.target_rad[i]);
        if (!std::isfinite(out.payload.target_rad[i])) { why = "arm_cmd non-finite target_rad"; return std::nullopt; }
    }
    return out;
}

std::optional<DecodedFrame<GripperStatePayload>> decodeGripperState(const uint8_t *data, std::size_t size,
                                                                    std::string &why)
{
    DecodedFrame<GripperStatePayload> out;
    std::size_t                       off = 0;
    if (!parseHeader(data, size, Gzs1MessageType::GripperState, out.header, off, why)) return std::nullopt;
    if (out.header.payload_bytes != kGripperStatePayloadBytes)
    {
        why = "gripper_state payload size != 56";
        return std::nullopt;
    }
    uint32_t raw_kind = 0;
    if (!getLe(data, size, off, out.payload.status_bits) || !getLe(data, size, off, raw_kind) ||
        !getLe(data, size, off, out.payload.position_norm) || !getLe(data, size, off, out.payload.position_phys) ||
        !getLe(data, size, off, out.payload.velocity_phys) || !getLe(data, size, off, out.payload.effort_phys) ||
        !getLe(data, size, off, out.payload.min_phys) || !getLe(data, size, off, out.payload.max_phys))
    {
        why = "truncated gripper_state payload";
        return std::nullopt;
    }
    if ((out.payload.status_bits & ~kGripperStatusKnownMask) != 0u)
    {
        why = "gripper_state unknown status_bits";
        return std::nullopt;
    }
    if (raw_kind > static_cast<uint32_t>(GripperKind::RevoluteJaw))
    {
        why = "gripper_state kind outside 0..1";
        return std::nullopt;
    }
    out.payload.kind = static_cast<GripperKind>(raw_kind);
    if (!std::isfinite(out.payload.position_norm) || out.payload.position_norm < 0.0 || out.payload.position_norm > 1.0 ||
        !std::isfinite(out.payload.position_phys) || !std::isfinite(out.payload.velocity_phys) ||
        !std::isfinite(out.payload.effort_phys) || !std::isfinite(out.payload.min_phys) ||
        !std::isfinite(out.payload.max_phys) || out.payload.max_phys <= out.payload.min_phys)
    {
        why = "gripper_state invalid or non-finite values";
        return std::nullopt;
    }
    return out;
}

std::optional<DecodedFrame<GripperCmdPayload>> decodeGripperCmd(const uint8_t *data, std::size_t size, std::string &why)
{
    DecodedFrame<GripperCmdPayload> out;
    std::size_t                     off = 0;
    if (!parseHeader(data, size, Gzs1MessageType::GripperCmd, out.header, off, why)) return std::nullopt;
    if (out.header.payload_bytes != kGripperCmdPayloadBytes)
    {
        why = "gripper_cmd payload size != 32";
        return std::nullopt;
    }
    uint32_t raw_kind = 0;
    uint32_t reserved = 0;
    if (!getLe(data, size, off, raw_kind) || !getLe(data, size, off, reserved) ||
        !getLe(data, size, off, out.payload.target) || !getLe(data, size, off, out.payload.speed_fraction) ||
        !getLe(data, size, off, out.payload.effort_fraction))
    {
        why = "truncated gripper_cmd payload";
        return std::nullopt;
    }
    if (raw_kind < static_cast<uint32_t>(GripperCmdKind::Enable) ||
        raw_kind > static_cast<uint32_t>(GripperCmdKind::ClearFault))
    {
        why = "gripper_cmd kind=" + std::to_string(raw_kind) + " outside 1..7";
        return std::nullopt;
    }
    if (reserved != 0u)
    {
        why = "gripper_cmd reserved must be 0";
        return std::nullopt;
    }
    out.payload.kind = static_cast<GripperCmdKind>(raw_kind);
    if (!std::isfinite(out.payload.target) || !std::isfinite(out.payload.speed_fraction) ||
        !std::isfinite(out.payload.effort_fraction))
    {
        why = "gripper_cmd non-finite field";
        return std::nullopt;
    }
    if (out.payload.kind == GripperCmdKind::MoveNorm)
    {
        if (out.payload.target < 0.0 || out.payload.target > 1.0)
        {
            why = "gripper_cmd MOVE_NORM target outside [0, 1]";
            return std::nullopt;
        }
        if (out.payload.speed_fraction <= 0.0 || out.payload.speed_fraction > 1.0)
        {
            why = "gripper_cmd MOVE_NORM speed_fraction outside (0, 1]";
            return std::nullopt;
        }
        if (out.payload.effort_fraction <= 0.0 || out.payload.effort_fraction > 1.0)
        {
            why = "gripper_cmd MOVE_NORM effort_fraction outside (0, 1]";
            return std::nullopt;
        }
    }
    else if (out.payload.kind == GripperCmdKind::MovePhys)
    {
        if (out.payload.speed_fraction <= 0.0 || out.payload.speed_fraction > 1.0 ||
            out.payload.effort_fraction <= 0.0 || out.payload.effort_fraction > 1.0)
        {
            why = "gripper_cmd MOVE_PHYS speed/effort fraction outside (0, 1]";
            return std::nullopt;
        }
    }
    else if (out.payload.kind == GripperCmdKind::SetEffortLimit)
    {
        if (out.payload.effort_fraction <= 0.0 || out.payload.effort_fraction > 1.0)
        {
            why = "gripper_cmd SET_EFFORT_LIMIT effort_fraction outside (0, 1]";
            return std::nullopt;
        }
    }
    return out;
}

bool isAllowedBindHost(const std::string &host, std::string &why)
{
    if (host == "127.0.0.1" || host == "::1" || host == "[::1]") return true;
    why = "non-loopback bind_host '" + host + "' is forbidden (allowed: 127.0.0.1, ::1, [::1])";
    return false;
}

WheelCmdDrainSelector::WheelCmdDrainSelector(int64_t now_mono_ns, uint32_t default_watchdog_ms,
                                             int64_t min_stamp_mono_ns)
    : now_mono_ns_(now_mono_ns),
      default_watchdog_ms_(default_watchdog_ms),
      min_stamp_mono_ns_(min_stamp_mono_ns)
{}

bool WheelCmdDrainSelector::consider(const DecodedFrame<WheelCmdPayload> &frame, std::string &why)
{
    const auto wd        = gazebo_sim::clampWatchdogMs(frame.payload.watchdog_ms, default_watchdog_ms_);
    const auto freshness = gazebo_sim::checkWireCommandFreshness(
        frame.header.stamp_mono_ns, now_mono_ns_, wd.effective_ms, why);
    if (!freshness.fresh) return false;
    if (frame.header.stamp_mono_ns < min_stamp_mono_ns_)
    {
        why = "out-of-order stamp_mono_ns=" + std::to_string(frame.header.stamp_mono_ns) +
              " precedes last_forwarded=" + std::to_string(min_stamp_mono_ns_);
        return false;
    }
    if (!newest_ || frame.header.stamp_mono_ns >= newest_->header.stamp_mono_ns)
    {
        newest_ = frame;
    }
    return true;
}

}  // namespace gazebo_sim_bridge
