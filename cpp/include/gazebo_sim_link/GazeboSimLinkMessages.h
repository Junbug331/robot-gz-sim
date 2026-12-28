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
inline constexpr std::size_t kCameraFramePayloadHeaderBytes = 16u;
inline constexpr uint32_t    kMaxCameraJpegBytes            = 2u * 1024u * 1024u;  ///< 2 MiB
inline constexpr std::size_t kCameraReqPayloadBytes         = 12u;
inline constexpr std::size_t kCameraRepPayloadHeaderBytes   = 16u;
inline constexpr uint32_t    kMaxCameraCatalogEntries       = 16u;
inline constexpr uint32_t    kMaxCameraTextBytes            = 1024u;
inline constexpr uint32_t    kMaxCameraEndpointBytes        = 256u;
inline constexpr std::size_t kGripperStatePayloadBytes      = 56u;
inline constexpr std::size_t kGripperCmdPayloadBytes        = 32u;

enum class MessageType : uint16_t
{
    WheelState   = 1,
    LidarScan    = 2,
    ImuSample    = 3,
    LiftFrame    = 4,
    ArmState     = 5,
    CameraFrame  = 6,
    CameraRep    = 7,
    GripperState = 10,
    WheelCmd     = 101,
    ArmCmd       = 102,
    CameraReq    = 103,
    GripperCmd   = 104,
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

inline constexpr uint16_t kHeaderFlagAcquisitionTimeValid = 1u << 0;
inline constexpr uint16_t kHeaderFlagSimTime              = 1u << 1;

struct FrameOrigin
{
    uint16_t sensor_id     = 0;
    uint32_t seq           = 0;
    int64_t  stamp_mono_ns = 0;
    uint16_t flags         = 0;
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

inline constexpr uint32_t kArmStatusReady          = 1u << 0;
inline constexpr uint32_t kArmStatusEnabled        = 1u << 1;
inline constexpr uint32_t kArmStatusMoving         = 1u << 2;
inline constexpr uint32_t kArmStatusFault          = 1u << 3;
inline constexpr uint32_t kArmStatusManualMode     = 1u << 4;
inline constexpr uint32_t kArmStatusEStop          = 1u << 5;
inline constexpr uint32_t kArmStatusProtectiveStop = 1u << 6;
inline constexpr uint32_t kArmStatusKnownMask =
    kArmStatusReady | kArmStatusEnabled | kArmStatusMoving | kArmStatusFault |
    kArmStatusManualMode | kArmStatusEStop | kArmStatusProtectiveStop;

enum class ArmCmdKind : uint32_t
{
    Enable        = 1,
    Disable       = 2,
    Stop          = 3,
    MoveJoints    = 4,
    ClearFault    = 5,
    SpeedOverride = 6,
    SetMode       = 7,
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

inline constexpr uint32_t kGripperStatusReady         = 1u << 0;
inline constexpr uint32_t kGripperStatusEnabled       = 1u << 1;
inline constexpr uint32_t kGripperStatusMoving        = 1u << 2;
inline constexpr uint32_t kGripperStatusFault         = 1u << 3;
inline constexpr uint32_t kGripperStatusObjectGrasped = 1u << 4;
inline constexpr uint32_t kGripperStatusKnownMask =
    kGripperStatusReady | kGripperStatusEnabled | kGripperStatusMoving |
    kGripperStatusFault | kGripperStatusObjectGrasped;

enum class GripperKind : uint32_t
{
    PrismaticParallel = 0,
    RevoluteJaw       = 1,
};

enum class GripperCmdKind : uint32_t
{
    Enable         = 1,
    Disable        = 2,
    Stop           = 3,
    MoveNorm       = 4,
    MovePhys       = 5,
    SetEffortLimit = 6,
    ClearFault     = 7,
};

/// GZ_GRIPPER_STATE payload: 1-DOF parallel or revolute jaw gripper telemetry published at 50 Hz.
struct GripperStateMsg
{
    uint32_t    status_bits   = 0;
    GripperKind kind          = GripperKind::PrismaticParallel;
    double      position_norm = 0.0;
    double      position_phys = 0.0;
    double      velocity_phys = 0.0;
    double      effort_phys   = 0.0;
    double      min_phys      = 0.0;
    double      max_phys      = 0.0;
};

/// GZ_GRIPPER_CMD payload: gripper command sent on tcp://127.0.0.1:26585.
struct GripperCmdMsg
{
    GripperCmdKind kind            = GripperCmdKind::Stop;
    double         target          = 0.0;
    double         speed_fraction  = 1.0;
    double         effort_fraction = 1.0;
};

/// "MJPG" as a little-endian four-character code.
inline constexpr uint32_t kFourccMjpg = 0x47504A4Du;

/// GZ_CAMERA_FRAME payload as the simulator sends it: one camera's frame as JPEG bytes.
struct CameraFrameMsg
{
    uint32_t             width_px  = 0;
    uint32_t             height_px = 0;
    uint32_t             fourcc    = kFourccMjpg;
    std::vector<uint8_t> jpeg;
};

/// A decoded GZ_CAMERA_FRAME that holds no bytes of its own: `jpeg` points into the frame it was decoded from and is
/// valid only while that frame is.
struct CameraFrameView
{
    Header         header;
    uint32_t       width_px   = 0;
    uint32_t       height_px  = 0;
    uint32_t       fourcc     = 0;
    const uint8_t *jpeg       = nullptr;
    uint32_t       jpeg_bytes = 0;
};

enum class CameraOp : uint8_t
{
    Catalog = 0,  ///< every simulated camera and its frame endpoint
    Get     = 1,  ///< one control of camera `sensor_id`, by its V4L2 control id
    Set     = 2,  ///< the same, set to `value` and read back
};

/// GZ_CAMERA_REQ payload (client -> simulator, REQ/REP).
struct CameraReqMsg
{
    CameraOp op    = CameraOp::Catalog;
    uint32_t cid   = 0;   ///< V4L2 control id (Get, Set)
    int32_t  value = 0;   ///< Set
};

/// One simulated camera of the catalog.
struct CameraCatalogEntry
{
    int32_t     device_id = -1;  ///< its camera_devices id in the robot profile
    uint16_t    sensor_id = 0;   ///< GZS1 sensor_id of its frames (a control request names the device_id)
    uint32_t    width_px  = 0;
    uint32_t    height_px = 0;
    uint32_t    fourcc    = kFourccMjpg;
    double      rate_hz   = 0.0;
    std::string frame_endpoint;  ///< where its GZ_CAMERA_FRAME stream is published
};

/// GZ_CAMERA_REP payload (simulator -> client).
struct CameraRepMsg
{
    CameraOp                        op    = CameraOp::Catalog;
    bool                            ok    = false;
    int32_t                         value = 0;  ///< Get, Set: the value the camera holds
    std::string                     text;       ///< why not ok
    std::vector<CameraCatalogEntry> cameras;    ///< Catalog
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
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const CameraFrameMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const CameraReqMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const CameraRepMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const GripperStateMsg &payload);
std::vector<uint8_t> encodeFrame(const FrameOrigin &origin, const GripperCmdMsg &payload);

std::optional<Decoded<WheelStateMsg>>   decodeWheelState(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<WheelCmdMsg>>     decodeWheelCmd(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<LidarScanMsg>>    decodeLidarScan(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<ImuSampleMsg>>    decodeImuSample(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<LiftFrameMsg>>    decodeLiftFrame(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<ArmStateMsg>>     decodeArmState(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<ArmCmdMsg>>       decodeArmCmd(const uint8_t *frame, std::size_t size, std::string &refusal);
/// No copy of the JPEG bytes: the view points into `frame`.
std::optional<CameraFrameView>          decodeCameraFrame(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<CameraReqMsg>>    decodeCameraReq(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<CameraRepMsg>>    decodeCameraRep(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<GripperStateMsg>> decodeGripperState(const uint8_t *frame, std::size_t size, std::string &refusal);
std::optional<Decoded<GripperCmdMsg>>   decodeGripperCmd(const uint8_t *frame, std::size_t size, std::string &refusal);

std::optional<uint16_t> frameType(const uint8_t *frame, std::size_t size);

}  // namespace gazebo_sim_link
