#pragma once

// GZS1 wire format (sim/gazebo_sim/PROTOCOL.md): one little-endian ZeroMQ frame per message,
// 32-byte header followed by the message payload. Decoders validate magic, version, type, length,
// and enum/range invariants and report the offending field and value on refusal.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace gazebo_sim_link
{

inline constexpr uint32_t    kMagic        = 0x31535A47u;  ///< ASCII "GZS1" in little-endian
inline constexpr uint16_t    kVersion      = 1u;
inline constexpr std::size_t kHeaderBytes  = 32u;
inline constexpr uint32_t    kMaxScanBeams = 65535u;

inline constexpr std::size_t kWheelStatePayloadBytes     = 64u;
inline constexpr std::size_t kWheelCmdPayloadBytes       = 40u;
inline constexpr std::size_t kLidarScanPayloadHeaderBytes = 48u;
inline constexpr std::size_t kImuSamplePayloadBytes      = 88u;
inline constexpr std::size_t kLiftFramePayloadBytes      = 16u;
inline constexpr std::size_t kArmStatePayloadHeaderBytes = 32u;
inline constexpr std::size_t kArmCmdPayloadHeaderBytes   = 16u;
inline constexpr std::size_t kArmModelIdBytes            = 16u;
inline constexpr uint32_t    kMaxArmJoints               = 12u;

enum class MessageType : uint16_t
{
    WheelState = 1,
    LidarScan  = 2,
    ImuSample  = 3,
    LiftFrame  = 4,
    ArmState   = 5,
    WheelCmd   = 101,
    ArmCmd     = 102,
};

/// Wire name of `type` ("GZ_WHEEL_STATE", ...).
const char *messageTypeName(MessageType type);

struct Header
{
    uint32_t magic         = kMagic;
    uint16_t version       = kVersion;
    uint16_t type          = 0;
    uint16_t sensor_id     = 0;
    uint16_t flags         = 0;
    uint32_t seq           = 0;
    int64_t  stamp_mono_ns = 0;  ///< CLOCK_MONOTONIC nanoseconds
    uint32_t payload_bytes = 0;
    uint32_t reserved      = 0;
};

struct FrameOrigin
{
    uint16_t sensor_id     = 0;
    uint32_t seq           = 0;
    int64_t  stamp_mono_ns = 0;
};

enum class WheelSide : std::size_t
{
    Left  = 0,
    Right = 1,
};

/// GZ_WHEEL_STATE payload: wheel-shaft units in the drive-axis sign.
struct WheelStateMsg
{
    double   left_pos_rad    = 0.0;
    double   right_pos_rad   = 0.0;
    double   left_vel_rad_s  = 0.0;
    double   right_vel_rad_s = 0.0;
    double   left_effort_nm  = 0.0;
    double   right_effort_nm = 0.0;
    double   bus_voltage_v   = 0.0;
    bool     enabled         = false;
    uint32_t fault_mask      = 0;
};

/// GZ_WHEEL_CMD payload: wheel-shaft velocity targets, enable, ramp limits, and watchdog.
struct WheelCmdMsg
{
    bool     enable             = false;
    double   left_vel_rad_s     = 0.0;
    double   right_vel_rad_s    = 0.0;
    double   accel_limit_rad_s2 = 0.0;
    double   decel_limit_rad_s2 = 0.0;
    uint32_t watchdog_ms        = 0;
};

/// GZ_LIDAR_SCAN payload: beam i has bearing angle_min_rad + i * sweep_direction * angle_increment_rad.
struct LidarScanMsg
{
    int64_t              scan_start_ns       = 0;
    int64_t              scan_end_ns         = 0;
    float                angle_min_rad       = 0.0f;
    float                angle_increment_rad = 0.0f;  ///< non-negative step magnitude
    int32_t              sweep_direction     = 1;     ///< +1 CCW, -1 CW
    float                range_min_m         = 0.0f;
    float                range_max_m         = 0.0f;
    std::vector<float>   ranges_m;                    ///< 0 = no return
    std::vector<float>   intensities;                 ///< empty or ranges_m.size()
    std::vector<int32_t> beam_time_offset_us;         ///< empty or ranges_m.size(), offset from scan_start_ns
};

inline constexpr uint32_t kImuFlagOrientationValid = 1u << 0;

/// GZ_IMU_SAMPLE payload: device axes as mounted; accel is specific force (+9.81 m/s^2 upward at rest).
struct ImuSampleMsg
{
    std::array<double, 3> accel_mps2{};
    std::array<double, 3> gyro_rad_s{};
    std::array<double, 4> quat_xyzw{0.0, 0.0, 0.0, 1.0};  ///< [qx, qy, qz, qw] in z-up world
    uint32_t              flags = 0;                       ///< kImuFlagOrientationValid
};

/// GZ_LIFT_FRAME payload: raw 8-byte OrgoLift CAN frame (TX 0x607, RX 0x587) for CI when vcan0 is absent.
struct LiftFrameMsg
{
    uint32_t               can_id = 0;
    uint8_t                dlc    = 0;  ///< 0..8
    std::array<uint8_t, 8> data{};
};

inline constexpr uint32_t kArmStatusReady   = 1u << 0;
inline constexpr uint32_t kArmStatusEnabled = 1u << 1;
inline constexpr uint32_t kArmStatusMoving  = 1u << 2;
inline constexpr uint32_t kArmStatusFault   = 1u << 3;
inline constexpr uint32_t kArmStatusKnownMask =
    kArmStatusReady | kArmStatusEnabled | kArmStatusMoving | kArmStatusFault;

enum class ArmCmdKind : uint32_t
{
    Enable        = 1,
    Disable       = 2,
    Stop          = 3,
    MoveJoints    = 4,
    ClearFault    = 5,
    SpeedOverride = 6,
};

/// GZ_ARM_STATE payload: joint-space manipulator state published at 50 Hz.
struct ArmStateMsg
{
    uint32_t            status_bits      = 0;
    std::string         model_id;
    uint32_t            digital_in_bits  = 0;
    uint32_t            digital_out_bits = 0;
    std::vector<double> pos_rad;
    std::vector<double> vel_rad_s;
    std::vector<double> effort_nm;
};

/// GZ_ARM_CMD payload: joint-space manipulator command.
struct ArmCmdMsg
{
    ArmCmdKind          kind   = ArmCmdKind::Stop;
    double              scalar = 0.0;
    std::vector<double> target_rad;
};

template <typename Payload>
struct Decoded
{
    Header  header;
    Payload payload;
};

std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const WheelStateMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const WheelCmdMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const LidarScanMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const ImuSampleMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const LiftFrameMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const ArmStateMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const ArmCmdMsg &payload);

std::optional<Decoded<WheelStateMsg>> decodeWheelState(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<WheelCmdMsg>>   decodeWheelCmd(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<LidarScanMsg>>  decodeLidarScan(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<ImuSampleMsg>>  decodeImuSample(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<LiftFrameMsg>>  decodeLiftFrame(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<ArmStateMsg>>   decodeArmState(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<ArmCmdMsg>>     decodeArmCmd(const uint8_t *frame, std::size_t size, std::string &refusal);

std::optional<uint16_t> frameType(const uint8_t *frame, std::size_t size);

}  // namespace gazebo_sim_link
