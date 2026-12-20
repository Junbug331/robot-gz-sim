#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <cmath>
#include <cstring>
#include <sstream>
#include <iomanip>

namespace gazebo_sim_link
{

namespace
{

void putU8(std::vector<uint8_t> &out, uint8_t v) { out.push_back(v); }

void putU16(std::vector<uint8_t> &out, uint16_t v)
{
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
}

void putU32(std::vector<uint8_t> &out, uint32_t v)
{
    for (int shift = 0; shift < 32; shift += 8) out.push_back(static_cast<uint8_t>((v >> shift) & 0xFFu));
}

void putI32(std::vector<uint8_t> &out, int32_t v)
{
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof bits);
    putU32(out, bits);
}

void putU64(std::vector<uint8_t> &out, uint64_t v)
{
    for (int shift = 0; shift < 64; shift += 8) out.push_back(static_cast<uint8_t>((v >> shift) & 0xFFu));
}

void putI64(std::vector<uint8_t> &out, int64_t v)
{
    uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof bits);
    putU64(out, bits);
}

void putF32(std::vector<uint8_t> &out, float v)
{
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof bits);
    putU32(out, bits);
}

void putF64(std::vector<uint8_t> &out, double v)
{
    uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof bits);
    putU64(out, bits);
}

uint16_t getU16(const uint8_t *p)
{
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

uint32_t getU32(const uint8_t *p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

int32_t getI32(const uint8_t *p)
{
    const uint32_t bits = getU32(p);
    int32_t        v    = 0;
    std::memcpy(&v, &bits, sizeof v);
    return v;
}

uint64_t getU64(const uint8_t *p)
{
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v |= static_cast<uint64_t>(p[i]) << (i * 8);
    return v;
}

int64_t getI64(const uint8_t *p)
{
    const uint64_t bits = getU64(p);
    int64_t        v    = 0;
    std::memcpy(&v, &bits, sizeof v);
    return v;
}

float getF32(const uint8_t *p)
{
    const uint32_t bits = getU32(p);
    float          v    = 0.0f;
    std::memcpy(&v, &bits, sizeof v);
    return v;
}

double getF64(const uint8_t *p)
{
    const uint64_t bits = getU64(p);
    double         v    = 0.0;
    std::memcpy(&v, &bits, sizeof v);
    return v;
}

std::string hexU32(uint32_t v)
{
    std::ostringstream oss;
    oss << "0x" << std::uppercase << std::hex << std::setw(8) << std::setfill('0') << v;
    return oss.str();
}

void writeHeader(std::vector<uint8_t> &out, const FrameOrigin &origin, MessageType type, uint32_t payload_bytes)
{
    putU32(out, kMagic);
    putU16(out, kVersion);
    putU16(out, static_cast<uint16_t>(type));
    putU16(out, origin.sensor_id);
    putU16(out, origin.flags);
    putU32(out, origin.seq);
    putI64(out, origin.stamp_mono_ns);
    putU32(out, payload_bytes);
    putU32(out, 0u);
}

bool decodeHeader(const uint8_t *frame, std::size_t size, MessageType expected_type, Header &header,
                  std::string &refusal)
{
    if (!frame || size < kHeaderBytes)
    {
        refusal = "frame size=" + std::to_string(size) + " is shorter than GZS1 header (" +
                  std::to_string(kHeaderBytes) + " bytes)";
        return false;
    }
    header.magic         = getU32(frame + 0);
    header.version       = getU16(frame + 4);
    header.type          = getU16(frame + 6);
    header.sensor_id     = getU16(frame + 8);
    header.flags         = getU16(frame + 10);
    header.seq           = getU32(frame + 12);
    header.stamp_mono_ns = getI64(frame + 16);
    header.payload_bytes = getU32(frame + 24);
    header.reserved      = getU32(frame + 28);

    if (header.magic != kMagic)
    {
        refusal = "magic=" + hexU32(header.magic) + " does not match GZS1 (" + hexU32(kMagic) + ")";
        return false;
    }
    if (header.version != kVersion)
    {
        refusal = "version=" + std::to_string(header.version) + " is not supported (expected " +
                  std::to_string(kVersion) + ")";
        return false;
    }
    if (header.type != static_cast<uint16_t>(expected_type))
    {
        refusal = "type=" + std::to_string(header.type) + " does not match expected " +
                  std::string(messageTypeName(expected_type)) + " (" +
                  std::to_string(static_cast<uint16_t>(expected_type)) + ")";
        return false;
    }
    const std::size_t actual_payload = size - kHeaderBytes;
    if (header.payload_bytes != actual_payload)
    {
        refusal = "header payload_bytes=" + std::to_string(header.payload_bytes) +
                  " disagrees with frame payload size=" + std::to_string(actual_payload);
        return false;
    }
    return true;
}

}  // namespace

const char *messageTypeName(MessageType type)
{
    switch (type)
    {
    case MessageType::WheelState: return "GZ_WHEEL_STATE";
    case MessageType::LidarScan: return "GZ_LIDAR_SCAN";
    case MessageType::ImuSample: return "GZ_IMU_SAMPLE";
    case MessageType::LiftFrame: return "GZ_LIFT_FRAME";
    case MessageType::ArmState: return "GZ_ARM_STATE";
    case MessageType::WheelCmd: return "GZ_WHEEL_CMD";
    case MessageType::ArmCmd: return "GZ_ARM_CMD";
    case MessageType::CameraFrame: return "GZ_CAMERA_FRAME";
    case MessageType::CameraRep: return "GZ_CAMERA_REP";
    case MessageType::CameraReq: return "GZ_CAMERA_REQ";
    case MessageType::GripperState: return "GZ_GRIPPER_STATE";
    case MessageType::GripperCmd: return "GZ_GRIPPER_CMD";
    }
    return "GZ_UNKNOWN";
}

std::optional<uint16_t> frameType(const uint8_t *frame, std::size_t size)
{
    if (!frame || size < kHeaderBytes) return std::nullopt;
    if (getU32(frame + 0) != kMagic || getU16(frame + 4) != kVersion) return std::nullopt;
    return getU16(frame + 6);
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const WheelStateMsg &payload)
{
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + kWheelStatePayloadBytes);
    writeHeader(out, origin, MessageType::WheelState, static_cast<uint32_t>(kWheelStatePayloadBytes));
    putF64(out, payload.left_pos_rad);
    putF64(out, payload.right_pos_rad);
    putF64(out, payload.left_vel_rad_s);
    putF64(out, payload.right_vel_rad_s);
    putF64(out, payload.left_effort_nm);
    putF64(out, payload.right_effort_nm);
    putF64(out, payload.bus_voltage_v);
    putU8(out, payload.enabled ? 1u : 0u);
    putU8(out, 0u);
    putU8(out, 0u);
    putU8(out, 0u);
    putU32(out, payload.fault_mask);
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const WheelCmdMsg &payload)
{
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + kWheelCmdPayloadBytes);
    writeHeader(out, origin, MessageType::WheelCmd, static_cast<uint32_t>(kWheelCmdPayloadBytes));
    putU8(out, payload.enable ? 1u : 0u);
    putU8(out, 0u);
    putU8(out, 0u);
    putU8(out, 0u);
    putU32(out, payload.watchdog_ms);
    putF64(out, payload.left_vel_rad_s);
    putF64(out, payload.right_vel_rad_s);
    putF64(out, payload.accel_limit_rad_s2);
    putF64(out, payload.decel_limit_rad_s2);
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const LidarScanMsg &payload)
{
    const uint32_t beam_count      = static_cast<uint32_t>(payload.ranges_m.size());
    const uint32_t intensity_count = static_cast<uint32_t>(payload.intensities.size());
    const uint32_t offset_count    = static_cast<uint32_t>(payload.beam_time_offset_us.size());
    const std::size_t payload_bytes =
        kLidarScanPayloadHeaderBytes + 4u * (static_cast<std::size_t>(beam_count) + intensity_count + offset_count);

    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + payload_bytes);
    writeHeader(out, origin, MessageType::LidarScan, static_cast<uint32_t>(payload_bytes));
    putI64(out, payload.scan_start_ns);
    putI64(out, payload.scan_end_ns);
    putF32(out, payload.angle_min_rad);
    putF32(out, payload.angle_increment_rad);
    putF32(out, payload.range_min_m);
    putF32(out, payload.range_max_m);
    putI32(out, payload.sweep_direction);
    putU32(out, beam_count);
    putU32(out, intensity_count);
    putU32(out, offset_count);
    for (float r : payload.ranges_m) putF32(out, r);
    for (float i : payload.intensities) putF32(out, i);
    for (int32_t dt : payload.beam_time_offset_us) putI32(out, dt);
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const ImuSampleMsg &payload)
{
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + kImuSamplePayloadBytes);
    writeHeader(out, origin, MessageType::ImuSample, static_cast<uint32_t>(kImuSamplePayloadBytes));
    for (double a : payload.accel_mps2) putF64(out, a);
    for (double g : payload.gyro_rad_s) putF64(out, g);
    for (double q : payload.quat_xyzw) putF64(out, q);
    putU32(out, payload.flags);
    putU32(out, 0u);
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const LiftFrameMsg &payload)
{
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + kLiftFramePayloadBytes);
    writeHeader(out, origin, MessageType::LiftFrame, static_cast<uint32_t>(kLiftFramePayloadBytes));
    putU32(out, payload.can_id);
    putU8(out, payload.dlc);
    putU8(out, 0u);
    putU8(out, 0u);
    putU8(out, 0u);
    for (uint8_t b : payload.data) putU8(out, b);
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const ArmStateMsg &payload)
{
    const uint32_t    n             = static_cast<uint32_t>(payload.pos_rad.size());
    const std::size_t payload_bytes = kArmStatePayloadHeaderBytes + 24u * static_cast<std::size_t>(n);
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + payload_bytes);
    writeHeader(out, origin, MessageType::ArmState, static_cast<uint32_t>(payload_bytes));
    putU32(out, payload.status_bits);
    putU32(out, n);
    std::array<uint8_t, kArmModelIdBytes> model_buf{};
    const std::size_t copy_len = std::min(payload.model_id.size(), kArmModelIdBytes);
    if (copy_len > 0u) std::memcpy(model_buf.data(), payload.model_id.data(), copy_len);
    for (uint8_t b : model_buf) putU8(out, b);
    putU32(out, payload.digital_in_bits);
    putU32(out, payload.digital_out_bits);
    for (std::size_t i = 0; i < n; ++i) putF64(out, payload.pos_rad[i]);
    for (std::size_t i = 0; i < n; ++i) putF64(out, i < payload.vel_rad_s.size() ? payload.vel_rad_s[i] : 0.0);
    for (std::size_t i = 0; i < n; ++i) putF64(out, i < payload.effort_nm.size() ? payload.effort_nm[i] : 0.0);
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const ArmCmdMsg &payload)
{
    const uint32_t    n             = static_cast<uint32_t>(payload.target_rad.size());
    const std::size_t payload_bytes = kArmCmdPayloadHeaderBytes + 8u * static_cast<std::size_t>(n);
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + payload_bytes);
    writeHeader(out, origin, MessageType::ArmCmd, static_cast<uint32_t>(payload_bytes));
    putU32(out, static_cast<uint32_t>(payload.kind));
    putU32(out, n);
    putF64(out, payload.scalar);
    for (double q : payload.target_rad) putF64(out, q);
    return out;
}

std::optional<Decoded<WheelStateMsg>> decodeWheelState(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<WheelStateMsg> out;
    if (!decodeHeader(frame, size, MessageType::WheelState, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes != kWheelStatePayloadBytes)
    {
        refusal = "GZ_WHEEL_STATE payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected " +
                  std::to_string(kWheelStatePayloadBytes) + ")";
        return std::nullopt;
    }
    const uint8_t *p = frame + kHeaderBytes;
    const uint8_t  enabled_byte = p[56];
    if (enabled_byte > 1u)
    {
        refusal = "GZ_WHEEL_STATE enabled=" + std::to_string(enabled_byte) + " is not 0 or 1";
        return std::nullopt;
    }
    out.payload.left_pos_rad    = getF64(p + 0);
    out.payload.right_pos_rad   = getF64(p + 8);
    out.payload.left_vel_rad_s  = getF64(p + 16);
    out.payload.right_vel_rad_s = getF64(p + 24);
    out.payload.left_effort_nm  = getF64(p + 32);
    out.payload.right_effort_nm = getF64(p + 40);
    out.payload.bus_voltage_v   = getF64(p + 48);
    const auto checkFinite = [&](double val, const char *name) -> bool {
        if (!std::isfinite(val))
        {
            refusal = std::string("GZ_WHEEL_STATE ") + name + " is non-finite";
            return false;
        }
        return true;
    };
    if (!checkFinite(out.payload.left_pos_rad, "left_pos_rad") ||
        !checkFinite(out.payload.right_pos_rad, "right_pos_rad") ||
        !checkFinite(out.payload.left_vel_rad_s, "left_vel_rad_s") ||
        !checkFinite(out.payload.right_vel_rad_s, "right_vel_rad_s") ||
        !checkFinite(out.payload.left_effort_nm, "left_effort_nm") ||
        !checkFinite(out.payload.right_effort_nm, "right_effort_nm") ||
        !checkFinite(out.payload.bus_voltage_v, "bus_voltage_v"))
    {
        return std::nullopt;
    }
    out.payload.enabled         = (enabled_byte == 1u);
    out.payload.fault_mask      = getU32(p + 60);
    return out;
}

std::optional<Decoded<WheelCmdMsg>> decodeWheelCmd(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<WheelCmdMsg> out;
    if (!decodeHeader(frame, size, MessageType::WheelCmd, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes != kWheelCmdPayloadBytes)
    {
        refusal = "GZ_WHEEL_CMD payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected " +
                  std::to_string(kWheelCmdPayloadBytes) + ")";
        return std::nullopt;
    }
    const uint8_t *p           = frame + kHeaderBytes;
    const uint8_t  enable_byte = p[0];
    if (enable_byte > 1u)
    {
        refusal = "GZ_WHEEL_CMD enable=" + std::to_string(enable_byte) + " is not 0 or 1";
        return std::nullopt;
    }
    out.payload.enable             = (enable_byte == 1u);
    out.payload.watchdog_ms        = getU32(p + 4);
    out.payload.left_vel_rad_s     = getF64(p + 8);
    out.payload.right_vel_rad_s    = getF64(p + 16);
    out.payload.accel_limit_rad_s2 = getF64(p + 24);
    out.payload.decel_limit_rad_s2 = getF64(p + 32);
    const auto checkFinite = [&](double val, const char *name) -> bool {
        if (!std::isfinite(val))
        {
            refusal = std::string("GZ_WHEEL_CMD ") + name + " is non-finite";
            return false;
        }
        return true;
    };
    if (!checkFinite(out.payload.left_vel_rad_s, "left_vel_rad_s") ||
        !checkFinite(out.payload.right_vel_rad_s, "right_vel_rad_s") ||
        !checkFinite(out.payload.accel_limit_rad_s2, "accel_limit_rad_s2") ||
        !checkFinite(out.payload.decel_limit_rad_s2, "decel_limit_rad_s2"))
    {
        return std::nullopt;
    }
    return out;
}

std::optional<Decoded<LidarScanMsg>> decodeLidarScan(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<LidarScanMsg> out;
    if (!decodeHeader(frame, size, MessageType::LidarScan, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes < kLidarScanPayloadHeaderBytes)
    {
        refusal = "GZ_LIDAR_SCAN payload_bytes=" + std::to_string(out.header.payload_bytes) +
                  " is shorter than fixed header (" + std::to_string(kLidarScanPayloadHeaderBytes) + " bytes)";
        return std::nullopt;
    }
    const uint8_t *p                = frame + kHeaderBytes;
    out.payload.scan_start_ns       = getI64(p + 0);
    out.payload.scan_end_ns         = getI64(p + 8);
    out.payload.angle_min_rad       = getF32(p + 16);
    out.payload.angle_increment_rad = getF32(p + 20);
    out.payload.range_min_m         = getF32(p + 24);
    out.payload.range_max_m         = getF32(p + 28);
    out.payload.sweep_direction     = getI32(p + 32);
    const uint32_t beam_count       = getU32(p + 36);
    const uint32_t intensity_count  = getU32(p + 40);
    const uint32_t offset_count     = getU32(p + 44);

    if (out.payload.sweep_direction != 1 && out.payload.sweep_direction != -1)
    {
        refusal = "GZ_LIDAR_SCAN sweep_direction=" + std::to_string(out.payload.sweep_direction) + " is not +1 or -1";
        return std::nullopt;
    }
    if (!std::isfinite(out.payload.angle_min_rad))
    {
        refusal = "GZ_LIDAR_SCAN angle_min_rad is non-finite";
        return std::nullopt;
    }
    if (!std::isfinite(out.payload.angle_increment_rad) || out.payload.angle_increment_rad < 0.0f)
    {
        refusal = "GZ_LIDAR_SCAN angle_increment_rad=" + std::to_string(out.payload.angle_increment_rad) +
                  " must be finite and >= 0";
        return std::nullopt;
    }
    if (!std::isfinite(out.payload.range_min_m))
    {
        refusal = "GZ_LIDAR_SCAN range_min_m is non-finite";
        return std::nullopt;
    }
    if (!std::isfinite(out.payload.range_max_m))
    {
        refusal = "GZ_LIDAR_SCAN range_max_m is non-finite";
        return std::nullopt;
    }
    if (out.payload.scan_end_ns < out.payload.scan_start_ns)
    {
        refusal = "GZ_LIDAR_SCAN scan_end_ns=" + std::to_string(out.payload.scan_end_ns) +
                  " precedes scan_start_ns=" + std::to_string(out.payload.scan_start_ns);
        return std::nullopt;
    }
    if (beam_count > kMaxScanBeams)
    {
        refusal = "GZ_LIDAR_SCAN beam_count=" + std::to_string(beam_count) + " exceeds max " +
                  std::to_string(kMaxScanBeams);
        return std::nullopt;
    }
    if (intensity_count != 0u && intensity_count != beam_count)
    {
        refusal = "GZ_LIDAR_SCAN intensity_count=" + std::to_string(intensity_count) +
                  " must be 0 or beam_count=" + std::to_string(beam_count);
        return std::nullopt;
    }
    if (offset_count != 0u && offset_count != beam_count)
    {
        refusal = "GZ_LIDAR_SCAN offset_count=" + std::to_string(offset_count) +
                  " must be 0 or beam_count=" + std::to_string(beam_count);
        return std::nullopt;
    }
    const std::size_t expected_payload =
        kLidarScanPayloadHeaderBytes + 4u * (static_cast<std::size_t>(beam_count) + intensity_count + offset_count);
    if (out.header.payload_bytes != expected_payload)
    {
        refusal = "GZ_LIDAR_SCAN payload_bytes=" + std::to_string(out.header.payload_bytes) + " disagrees with counts "
                  "(expected " + std::to_string(expected_payload) + ")";
        return std::nullopt;
    }

    const uint8_t *cursor = p + kLidarScanPayloadHeaderBytes;
    out.payload.ranges_m.resize(beam_count);
    for (uint32_t i = 0; i < beam_count; ++i, cursor += 4) out.payload.ranges_m[i] = getF32(cursor);
    out.payload.intensities.resize(intensity_count);
    for (uint32_t i = 0; i < intensity_count; ++i, cursor += 4) out.payload.intensities[i] = getF32(cursor);
    out.payload.beam_time_offset_us.resize(offset_count);
    for (uint32_t i = 0; i < offset_count; ++i, cursor += 4) out.payload.beam_time_offset_us[i] = getI32(cursor);
    return out;
}

std::optional<Decoded<ImuSampleMsg>> decodeImuSample(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<ImuSampleMsg> out;
    if (!decodeHeader(frame, size, MessageType::ImuSample, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes != kImuSamplePayloadBytes)
    {
        refusal = "GZ_IMU_SAMPLE payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected " +
                  std::to_string(kImuSamplePayloadBytes) + ")";
        return std::nullopt;
    }
    const uint8_t *p = frame + kHeaderBytes;
    for (std::size_t i = 0; i < 3; ++i)
    {
        out.payload.accel_mps2[i] = getF64(p + i * 8);
        if (!std::isfinite(out.payload.accel_mps2[i]))
        {
            refusal = "GZ_IMU_SAMPLE accel_mps2[" + std::to_string(i) + "] is non-finite";
            return std::nullopt;
        }
    }
    for (std::size_t i = 0; i < 3; ++i)
    {
        out.payload.gyro_rad_s[i] = getF64(p + 24 + i * 8);
        if (!std::isfinite(out.payload.gyro_rad_s[i]))
        {
            refusal = "GZ_IMU_SAMPLE gyro_rad_s[" + std::to_string(i) + "] is non-finite";
            return std::nullopt;
        }
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
        out.payload.quat_xyzw[i] = getF64(p + 48 + i * 8);
        if (!std::isfinite(out.payload.quat_xyzw[i]))
        {
            refusal = "GZ_IMU_SAMPLE quat_xyzw[" + std::to_string(i) + "] is non-finite";
            return std::nullopt;
        }
    }
    out.payload.flags = getU32(p + 80);
    return out;
}

std::optional<Decoded<LiftFrameMsg>> decodeLiftFrame(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<LiftFrameMsg> out;
    if (!decodeHeader(frame, size, MessageType::LiftFrame, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes != kLiftFramePayloadBytes)
    {
        refusal = "GZ_LIFT_FRAME payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected " +
                  std::to_string(kLiftFramePayloadBytes) + ")";
        return std::nullopt;
    }
    const uint8_t *p = frame + kHeaderBytes;
    out.payload.can_id = getU32(p + 0);
    out.payload.dlc    = p[4];
    if (out.payload.dlc > 8u)
    {
        refusal = "GZ_LIFT_FRAME dlc=" + std::to_string(out.payload.dlc) + " exceeds CAN max 8";
        return std::nullopt;
    }
    std::memcpy(out.payload.data.data(), p + 8, 8);
    return out;
}

std::optional<Decoded<ArmStateMsg>> decodeArmState(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<ArmStateMsg> out;
    if (!decodeHeader(frame, size, MessageType::ArmState, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes < kArmStatePayloadHeaderBytes)
    {
        refusal = "GZ_ARM_STATE payload_bytes=" + std::to_string(out.header.payload_bytes) +
                  " is shorter than fixed header (" + std::to_string(kArmStatePayloadHeaderBytes) + " bytes)";
        return std::nullopt;
    }
    const uint8_t *p           = frame + kHeaderBytes;
    const uint32_t status_bits = getU32(p + 0);
    const uint32_t n           = getU32(p + 4);
    if ((status_bits & ~kArmStatusKnownMask) != 0u)
    {
        refusal = "GZ_ARM_STATE status_bits=" + hexU32(status_bits) + " has unknown bits";
        return std::nullopt;
    }
    if (n == 0u || n > kMaxArmJoints)
    {
        refusal = "GZ_ARM_STATE joint_count=" + std::to_string(n) + " outside 1.." + std::to_string(kMaxArmJoints);
        return std::nullopt;
    }
    const std::size_t expected_payload = kArmStatePayloadHeaderBytes + 24u * static_cast<std::size_t>(n);
    if (out.header.payload_bytes != expected_payload)
    {
        refusal = "GZ_ARM_STATE payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected " +
                  std::to_string(expected_payload) + ")";
        return std::nullopt;
    }
    out.payload.status_bits = status_bits;
    std::size_t model_len   = 0;
    while (model_len < kArmModelIdBytes && p[8 + model_len] != 0u) ++model_len;
    out.payload.model_id.assign(reinterpret_cast<const char *>(p + 8), model_len);
    out.payload.digital_in_bits  = getU32(p + 24);
    out.payload.digital_out_bits = getU32(p + 28);

    const uint8_t *cursor = p + kArmStatePayloadHeaderBytes;
    out.payload.pos_rad.resize(n);
    out.payload.vel_rad_s.resize(n);
    out.payload.effort_nm.resize(n);
    for (uint32_t i = 0; i < n; ++i, cursor += 8)
    {
        out.payload.pos_rad[i] = getF64(cursor);
        if (!std::isfinite(out.payload.pos_rad[i]))
        {
            refusal = "GZ_ARM_STATE pos_rad[" + std::to_string(i) + "] is non-finite";
            return std::nullopt;
        }
    }
    for (uint32_t i = 0; i < n; ++i, cursor += 8)
    {
        out.payload.vel_rad_s[i] = getF64(cursor);
        if (!std::isfinite(out.payload.vel_rad_s[i]))
        {
            refusal = "GZ_ARM_STATE vel_rad_s[" + std::to_string(i) + "] is non-finite";
            return std::nullopt;
        }
    }
    for (uint32_t i = 0; i < n; ++i, cursor += 8)
    {
        out.payload.effort_nm[i] = getF64(cursor);
        if (!std::isfinite(out.payload.effort_nm[i]))
        {
            refusal = "GZ_ARM_STATE effort_nm[" + std::to_string(i) + "] is non-finite";
            return std::nullopt;
        }
    }
    return out;
}

std::optional<Decoded<ArmCmdMsg>> decodeArmCmd(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<ArmCmdMsg> out;
    if (!decodeHeader(frame, size, MessageType::ArmCmd, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes < kArmCmdPayloadHeaderBytes)
    {
        refusal = "GZ_ARM_CMD payload_bytes=" + std::to_string(out.header.payload_bytes) +
                  " is shorter than fixed header (" + std::to_string(kArmCmdPayloadHeaderBytes) + " bytes)";
        return std::nullopt;
    }
    const uint8_t *p        = frame + kHeaderBytes;
    const uint32_t raw_kind = getU32(p + 0);
    const uint32_t n        = getU32(p + 4);
    const double   scalar   = getF64(p + 8);
    if (raw_kind < static_cast<uint32_t>(ArmCmdKind::Enable) ||
        raw_kind > static_cast<uint32_t>(ArmCmdKind::SetMode))
    {
        refusal = "GZ_ARM_CMD kind=" + std::to_string(raw_kind) + " outside 1..7";
        return std::nullopt;
    }
    const ArmCmdKind kind = static_cast<ArmCmdKind>(raw_kind);
    if (!std::isfinite(scalar))
    {
        refusal = "GZ_ARM_CMD scalar is non-finite";
        return std::nullopt;
    }
    if (kind == ArmCmdKind::MoveJoints)
    {
        if (n == 0u || n > kMaxArmJoints)
        {
            refusal = "GZ_ARM_CMD MOVE_JOINTS joint_count=" + std::to_string(n) + " outside 1.." +
                      std::to_string(kMaxArmJoints);
            return std::nullopt;
        }
        if (scalar <= 0.0 || scalar > 1.0)
        {
            refusal = "GZ_ARM_CMD MOVE_JOINTS scalar=" + std::to_string(scalar) + " outside (0, 1]";
            return std::nullopt;
        }
    }
    else
    {
        if (n != 0u)
        {
            refusal = "GZ_ARM_CMD kind=" + std::to_string(raw_kind) + " requires joint_count=0 (got " +
                      std::to_string(n) + ")";
            return std::nullopt;
        }
        if (kind == ArmCmdKind::SpeedOverride && (scalar <= 0.0 || scalar > 1.0))
        {
            refusal = "GZ_ARM_CMD SPEED_OVERRIDE scalar=" + std::to_string(scalar) + " outside (0, 1]";
            return std::nullopt;
        }
        if (kind == ArmCmdKind::SetMode && scalar != 0.0 && scalar != 1.0)
        {
            refusal = "GZ_ARM_CMD SET_MODE scalar=" + std::to_string(scalar) + " must be 0.0 (automatic) or 1.0 (manual)";
            return std::nullopt;
        }
    }
    const std::size_t expected_payload = kArmCmdPayloadHeaderBytes + 8u * static_cast<std::size_t>(n);
    if (out.header.payload_bytes != expected_payload)
    {
        refusal = "GZ_ARM_CMD payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected " +
                  std::to_string(expected_payload) + ")";
        return std::nullopt;
    }
    out.payload.kind   = kind;
    out.payload.scalar = scalar;
    out.payload.target_rad.resize(n);
    const uint8_t *cursor = p + kArmCmdPayloadHeaderBytes;
    for (uint32_t i = 0; i < n; ++i, cursor += 8)
    {
        out.payload.target_rad[i] = getF64(cursor);
        if (!std::isfinite(out.payload.target_rad[i]))
        {
            refusal = "GZ_ARM_CMD target_rad[" + std::to_string(i) + "] is non-finite";
            return std::nullopt;
        }
    }
    return out;
}

namespace
{

constexpr std::size_t kCameraCatalogEntryFixedBytes = 32u;

std::string fourccText(uint32_t fourcc)
{
    std::string text;
    for (int shift = 0; shift < 32; shift += 8)
    {
        const char c = static_cast<char>((fourcc >> shift) & 0xFFu);
        text += (c >= 32 && c < 127) ? c : '?';
    }
    return text;
}

bool cameraOpOf(uint8_t byte, CameraOp &op, const char *message, std::string &refusal)
{
    if (byte > static_cast<uint8_t>(CameraOp::Set))
    {
        refusal = std::string(message) + " op=" + std::to_string(byte) + " is not catalog (0), get (1) or set (2)";
        return false;
    }
    op = static_cast<CameraOp>(byte);
    return true;
}

}  // namespace

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const CameraFrameMsg &payload)
{
    const auto           jpeg_bytes = static_cast<uint32_t>(payload.jpeg.size());
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + kCameraFramePayloadHeaderBytes + jpeg_bytes);
    writeHeader(out, origin, MessageType::CameraFrame,
                static_cast<uint32_t>(kCameraFramePayloadHeaderBytes) + jpeg_bytes);
    putU32(out, payload.width_px);
    putU32(out, payload.height_px);
    putU32(out, payload.fourcc);
    putU32(out, jpeg_bytes);
    out.insert(out.end(), payload.jpeg.begin(), payload.jpeg.end());
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const CameraReqMsg &payload)
{
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + kCameraReqPayloadBytes);
    writeHeader(out, origin, MessageType::CameraReq, static_cast<uint32_t>(kCameraReqPayloadBytes));
    putU8(out, static_cast<uint8_t>(payload.op));
    putU8(out, 0u);
    putU8(out, 0u);
    putU8(out, 0u);
    putU32(out, payload.cid);
    putI32(out, payload.value);
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const CameraRepMsg &payload)
{
    std::vector<uint8_t> body;
    putU8(body, static_cast<uint8_t>(payload.op));
    putU8(body, payload.ok ? 1u : 0u);
    putU16(body, 0u);
    putI32(body, payload.value);
    putU32(body, static_cast<uint32_t>(payload.text.size()));
    putU32(body, static_cast<uint32_t>(payload.cameras.size()));
    body.insert(body.end(), payload.text.begin(), payload.text.end());
    for (const CameraCatalogEntry &camera : payload.cameras)
    {
        putI32(body, camera.device_id);
        putU16(body, camera.sensor_id);
        putU16(body, 0u);
        putU32(body, camera.width_px);
        putU32(body, camera.height_px);
        putU32(body, camera.fourcc);
        putF64(body, camera.rate_hz);
        putU32(body, static_cast<uint32_t>(camera.frame_endpoint.size()));
        body.insert(body.end(), camera.frame_endpoint.begin(), camera.frame_endpoint.end());
    }
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + body.size());
    writeHeader(out, origin, MessageType::CameraRep, static_cast<uint32_t>(body.size()));
    out.insert(out.end(), body.begin(), body.end());
    return out;
}

std::optional<CameraFrameView> decodeCameraFrame(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    CameraFrameView out;
    if (!decodeHeader(frame, size, MessageType::CameraFrame, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes < kCameraFramePayloadHeaderBytes)
    {
        refusal = "GZ_CAMERA_FRAME payload_bytes=" + std::to_string(out.header.payload_bytes) +
                  " is shorter than its " + std::to_string(kCameraFramePayloadHeaderBytes) + "-byte frame header";
        return std::nullopt;
    }
    const uint8_t *p = frame + kHeaderBytes;
    out.width_px     = getU32(p + 0);
    out.height_px    = getU32(p + 4);
    out.fourcc       = getU32(p + 8);
    out.jpeg_bytes   = getU32(p + 12);
    if (out.header.payload_bytes != kCameraFramePayloadHeaderBytes + out.jpeg_bytes)
    {
        refusal = "GZ_CAMERA_FRAME payload_bytes=" + std::to_string(out.header.payload_bytes) + " is not 16 + jpeg_bytes=" +
                  std::to_string(out.jpeg_bytes);
        return std::nullopt;
    }
    if (out.jpeg_bytes == 0u || out.jpeg_bytes > kMaxCameraJpegBytes)
    {
        refusal = "GZ_CAMERA_FRAME jpeg_bytes=" + std::to_string(out.jpeg_bytes) + " is outside 1.." +
                  std::to_string(kMaxCameraJpegBytes);
        return std::nullopt;
    }
    if (out.fourcc != kFourccMjpg)
    {
        refusal = "GZ_CAMERA_FRAME fourcc=" + fourccText(out.fourcc) + " is not MJPG";
        return std::nullopt;
    }
    if (out.width_px == 0u || out.height_px == 0u)
    {
        refusal = "GZ_CAMERA_FRAME size=" + std::to_string(out.width_px) + "x" + std::to_string(out.height_px) +
                  " is empty";
        return std::nullopt;
    }
    out.jpeg = p + kCameraFramePayloadHeaderBytes;
    return out;
}

std::optional<Decoded<CameraReqMsg>> decodeCameraReq(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<CameraReqMsg> out;
    if (!decodeHeader(frame, size, MessageType::CameraReq, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes != kCameraReqPayloadBytes)
    {
        refusal = "GZ_CAMERA_REQ payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected " +
                  std::to_string(kCameraReqPayloadBytes) + ")";
        return std::nullopt;
    }
    const uint8_t *p = frame + kHeaderBytes;
    if (!cameraOpOf(p[0], out.payload.op, "GZ_CAMERA_REQ", refusal)) return std::nullopt;
    out.payload.cid   = getU32(p + 4);
    out.payload.value = getI32(p + 8);
    return out;
}

std::optional<Decoded<CameraRepMsg>> decodeCameraRep(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<CameraRepMsg> out;
    if (!decodeHeader(frame, size, MessageType::CameraRep, out.header, refusal)) return std::nullopt;
    const std::size_t payload = out.header.payload_bytes;
    if (payload < kCameraRepPayloadHeaderBytes)
    {
        refusal = "GZ_CAMERA_REP payload_bytes=" + std::to_string(payload) + " is shorter than its " +
                  std::to_string(kCameraRepPayloadHeaderBytes) + "-byte reply header";
        return std::nullopt;
    }
    const uint8_t *p = frame + kHeaderBytes;
    if (!cameraOpOf(p[0], out.payload.op, "GZ_CAMERA_REP", refusal)) return std::nullopt;
    if (p[1] > 1u)
    {
        refusal = "GZ_CAMERA_REP ok=" + std::to_string(p[1]) + " is not a boolean byte";
        return std::nullopt;
    }
    out.payload.ok          = p[1] == 1u;
    out.payload.value       = getI32(p + 4);
    const uint32_t text     = getU32(p + 8);
    const uint32_t cameras  = getU32(p + 12);
    if (text > kMaxCameraTextBytes || cameras > kMaxCameraCatalogEntries)
    {
        refusal = "GZ_CAMERA_REP text_bytes=" + std::to_string(text) + " cameras=" + std::to_string(cameras) +
                  " exceed " + std::to_string(kMaxCameraTextBytes) + " / " + std::to_string(kMaxCameraCatalogEntries);
        return std::nullopt;
    }
    std::size_t at = kCameraRepPayloadHeaderBytes;
    if (payload - at < text)
    {
        refusal = "GZ_CAMERA_REP text_bytes=" + std::to_string(text) + " runs past its payload";
        return std::nullopt;
    }
    out.payload.text.assign(reinterpret_cast<const char *>(p + at), text);
    at += text;
    for (uint32_t i = 0; i < cameras; ++i)
    {
        if (payload - at < kCameraCatalogEntryFixedBytes)
        {
            refusal = "GZ_CAMERA_REP camera " + std::to_string(i) + " runs past its payload";
            return std::nullopt;
        }
        CameraCatalogEntry camera;
        camera.device_id         = getI32(p + at + 0);
        camera.sensor_id         = getU16(p + at + 4);
        camera.width_px          = getU32(p + at + 8);
        camera.height_px         = getU32(p + at + 12);
        camera.fourcc            = getU32(p + at + 16);
        camera.rate_hz           = getF64(p + at + 20);
        const uint32_t endpoint  = getU32(p + at + 28);
        at += kCameraCatalogEntryFixedBytes;
        if (endpoint == 0u || endpoint > kMaxCameraEndpointBytes || payload - at < endpoint)
        {
            refusal = "GZ_CAMERA_REP camera " + std::to_string(i) + " endpoint_bytes=" + std::to_string(endpoint) +
                      " is empty, over " + std::to_string(kMaxCameraEndpointBytes) + " or past its payload";
            return std::nullopt;
        }
        camera.frame_endpoint.assign(reinterpret_cast<const char *>(p + at), endpoint);
        at += endpoint;
        if (!std::isfinite(camera.rate_hz) || camera.rate_hz <= 0.0 || camera.width_px == 0u ||
            camera.height_px == 0u || camera.fourcc != kFourccMjpg)
        {
            refusal = "GZ_CAMERA_REP camera " + std::to_string(camera.device_id) + " rate_hz=" +
                      std::to_string(camera.rate_hz) + " size=" + std::to_string(camera.width_px) + "x" +
                      std::to_string(camera.height_px) + " fourcc=" + fourccText(camera.fourcc) +
                      ": a camera streams MJPG at a positive rate and size";
            return std::nullopt;
        }
        out.payload.cameras.push_back(std::move(camera));
    }
    if (at != payload)
    {
        refusal = "GZ_CAMERA_REP payload_bytes=" + std::to_string(payload) + " holds " + std::to_string(payload - at) +
                  " bytes after its last camera";
        return std::nullopt;
    }
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const GripperStateMsg &payload)
{
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + kGripperStatePayloadBytes);
    writeHeader(out, origin, MessageType::GripperState, static_cast<uint32_t>(kGripperStatePayloadBytes));
    putU32(out, payload.status_bits);
    putU32(out, static_cast<uint32_t>(payload.kind));
    putF64(out, payload.position_norm);
    putF64(out, payload.position_phys);
    putF64(out, payload.velocity_phys);
    putF64(out, payload.effort_phys);
    putF64(out, payload.min_phys);
    putF64(out, payload.max_phys);
    return out;
}

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const GripperCmdMsg &payload)
{
    std::vector<uint8_t> out;
    out.reserve(kHeaderBytes + kGripperCmdPayloadBytes);
    writeHeader(out, origin, MessageType::GripperCmd, static_cast<uint32_t>(kGripperCmdPayloadBytes));
    putU32(out, static_cast<uint32_t>(payload.kind));
    putU32(out, 0u);
    putF64(out, payload.target);
    putF64(out, payload.speed_fraction);
    putF64(out, payload.effort_fraction);
    return out;
}

std::optional<Decoded<GripperStateMsg>> decodeGripperState(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<GripperStateMsg> out;
    if (!decodeHeader(frame, size, MessageType::GripperState, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes != kGripperStatePayloadBytes)
    {
        refusal = "GZ_GRIPPER_STATE payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected " +
                  std::to_string(kGripperStatePayloadBytes) + ")";
        return std::nullopt;
    }
    const uint8_t *p           = frame + kHeaderBytes;
    const uint32_t status_bits = getU32(p + 0);
    const uint32_t raw_kind    = getU32(p + 4);
    if ((status_bits & ~kGripperStatusKnownMask) != 0u)
    {
        refusal = "GZ_GRIPPER_STATE status_bits=" + hexU32(status_bits) + " has unknown bits";
        return std::nullopt;
    }
    if (raw_kind > static_cast<uint32_t>(GripperKind::RevoluteJaw))
    {
        refusal = "GZ_GRIPPER_STATE kind=" + std::to_string(raw_kind) + " outside 0..1";
        return std::nullopt;
    }
    out.payload.status_bits   = status_bits;
    out.payload.kind          = static_cast<GripperKind>(raw_kind);
    out.payload.position_norm = getF64(p + 8);
    out.payload.position_phys = getF64(p + 16);
    out.payload.velocity_phys = getF64(p + 24);
    out.payload.effort_phys   = getF64(p + 32);
    out.payload.min_phys      = getF64(p + 40);
    out.payload.max_phys      = getF64(p + 48);
    if (!std::isfinite(out.payload.position_norm) || out.payload.position_norm < 0.0 || out.payload.position_norm > 1.0)
    {
        refusal = "GZ_GRIPPER_STATE position_norm out of [0, 1] or non-finite";
        return std::nullopt;
    }
    if (!std::isfinite(out.payload.position_phys) || !std::isfinite(out.payload.velocity_phys) ||
        !std::isfinite(out.payload.effort_phys) || !std::isfinite(out.payload.min_phys) ||
        !std::isfinite(out.payload.max_phys) || out.payload.max_phys <= out.payload.min_phys)
    {
        refusal = "GZ_GRIPPER_STATE physical telemetry non-finite or max_phys <= min_phys";
        return std::nullopt;
    }
    return out;
}

std::optional<Decoded<GripperCmdMsg>> decodeGripperCmd(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    Decoded<GripperCmdMsg> out;
    if (!decodeHeader(frame, size, MessageType::GripperCmd, out.header, refusal)) return std::nullopt;
    if (out.header.payload_bytes != kGripperCmdPayloadBytes)
    {
        refusal = "GZ_GRIPPER_CMD payload_bytes=" + std::to_string(out.header.payload_bytes) + " (expected " +
                  std::to_string(kGripperCmdPayloadBytes) + ")";
        return std::nullopt;
    }
    const uint8_t *p        = frame + kHeaderBytes;
    const uint32_t raw_kind = getU32(p + 0);
    const uint32_t reserved = getU32(p + 4);
    if (raw_kind < static_cast<uint32_t>(GripperCmdKind::Enable) ||
        raw_kind > static_cast<uint32_t>(GripperCmdKind::ClearFault))
    {
        refusal = "GZ_GRIPPER_CMD kind=" + std::to_string(raw_kind) + " outside 1..7";
        return std::nullopt;
    }
    if (reserved != 0u)
    {
        refusal = "GZ_GRIPPER_CMD reserved=" + std::to_string(reserved) + " must be 0";
        return std::nullopt;
    }
    out.payload.kind            = static_cast<GripperCmdKind>(raw_kind);
    out.payload.target          = getF64(p + 8);
    out.payload.speed_fraction  = getF64(p + 16);
    out.payload.effort_fraction = getF64(p + 24);
    if (!std::isfinite(out.payload.target) || !std::isfinite(out.payload.speed_fraction) ||
        !std::isfinite(out.payload.effort_fraction))
    {
        refusal = "GZ_GRIPPER_CMD contains non-finite double field";
        return std::nullopt;
    }
    if (out.payload.kind == GripperCmdKind::MoveNorm)
    {
        if (out.payload.target < 0.0 || out.payload.target > 1.0)
        {
            refusal = "GZ_GRIPPER_CMD MOVE_NORM target outside [0, 1]";
            return std::nullopt;
        }
        if (out.payload.speed_fraction <= 0.0 || out.payload.speed_fraction > 1.0)
        {
            refusal = "GZ_GRIPPER_CMD MOVE_NORM speed_fraction outside (0, 1]";
            return std::nullopt;
        }
        if (out.payload.effort_fraction <= 0.0 || out.payload.effort_fraction > 1.0)
        {
            refusal = "GZ_GRIPPER_CMD MOVE_NORM effort_fraction outside (0, 1]";
            return std::nullopt;
        }
    }
    else if (out.payload.kind == GripperCmdKind::MovePhys)
    {
        if (out.payload.speed_fraction <= 0.0 || out.payload.speed_fraction > 1.0)
        {
            refusal = "GZ_GRIPPER_CMD MOVE_PHYS speed_fraction outside (0, 1]";
            return std::nullopt;
        }
        if (out.payload.effort_fraction <= 0.0 || out.payload.effort_fraction > 1.0)
        {
            refusal = "GZ_GRIPPER_CMD MOVE_PHYS effort_fraction outside (0, 1]";
            return std::nullopt;
        }
    }
    else if (out.payload.kind == GripperCmdKind::SetEffortLimit)
    {
        if (out.payload.effort_fraction <= 0.0 || out.payload.effort_fraction > 1.0)
        {
            refusal = "GZ_GRIPPER_CMD SET_EFFORT_LIMIT effort_fraction outside (0, 1]";
            return std::nullopt;
        }
    }
    return out;
}

}  // namespace gazebo_sim_link
