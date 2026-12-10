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
    putU16(out, 0u);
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
    if (!std::isfinite(out.payload.angle_increment_rad) || out.payload.angle_increment_rad < 0.0f)
    {
        refusal = "GZ_LIDAR_SCAN angle_increment_rad=" + std::to_string(out.payload.angle_increment_rad) +
                  " must be finite and >= 0";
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
    for (std::size_t i = 0; i < 3; ++i) out.payload.accel_mps2[i] = getF64(p + i * 8);
    for (std::size_t i = 0; i < 3; ++i) out.payload.gyro_rad_s[i] = getF64(p + 24 + i * 8);
    for (std::size_t i = 0; i < 4; ++i) out.payload.quat_xyzw[i] = getF64(p + 48 + i * 8);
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
        raw_kind > static_cast<uint32_t>(ArmCmdKind::SpeedOverride))
    {
        refusal = "GZ_ARM_CMD kind=" + std::to_string(raw_kind) + " outside 1..6";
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

}  // namespace gazebo_sim_link
