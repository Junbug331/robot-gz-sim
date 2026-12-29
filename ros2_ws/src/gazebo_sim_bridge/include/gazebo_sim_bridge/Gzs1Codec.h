#pragma once

// Simulator-side GZS1 binary wire codec matching sim/robot-gz-sim/PROTOCOL.md and
// GazeboSimLinkMessages.h byte-for-byte (verified against golden_frames.json in C++ GTest).

#include "gazebo_sim_policy/PluginWireCodec.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "gazebo_sim_policy/LidarAcquisitionTiming.h"
#include "gazebo_sim_policy/SimRateScaler.h"
#include "gazebo_sim_policy/SimStepProtocol.h"

namespace gazebo_sim_bridge
{

inline constexpr uint32_t    kGzs1Magic                   = 0x31535A47u;  // "GZS1" LE
inline constexpr uint16_t    kGzs1Version                 = 1u;
inline constexpr std::size_t kGzs1HeaderBytes             = 32u;
inline constexpr uint32_t    kGzs1MaxScanBeams                   = 65535u;
inline constexpr uint16_t    kGzs1HeaderFlagAcquisitionTimeValid = gazebo_sim::kGzs1HeaderFlagAcquisitionTimeValid;
inline constexpr uint16_t    kGzs1HeaderFlagSimTime              = gazebo_sim::kGzs1HeaderFlagSimTime;
inline constexpr uint16_t    kGzs1HeaderFlagSimShutdown          = gazebo_sim::kGzs1HeaderFlagSimShutdown;
inline constexpr std::size_t kWheelStatePayloadBytes      = 64u;
inline constexpr std::size_t kWheelCmdPayloadBytes        = 40u;
inline constexpr std::size_t kLidarScanPayloadHeaderBytes = 48u;
inline constexpr std::size_t kImuSamplePayloadBytes       = 88u;
inline constexpr std::size_t kLiftFramePayloadBytes       = 16u;
inline constexpr std::size_t kArmStatePayloadHeaderBytes  = 32u;
inline constexpr std::size_t kArmCmdPayloadHeaderBytes    = 16u;
inline constexpr std::size_t kArmModelIdBytes             = 16u;
inline constexpr uint32_t    kMaxArmJoints                = 12u;
inline constexpr std::size_t kGripperStatePayloadBytes    = 56u;
inline constexpr std::size_t kGripperCmdPayloadBytes      = 32u;
inline constexpr uint32_t    kImuFlagOrientationValid     = 1u << 0;
inline constexpr uint32_t    kArmStatusReady              = 1u << 0;
inline constexpr uint32_t    kArmStatusEnabled            = 1u << 1;
inline constexpr uint32_t    kArmStatusMoving             = 1u << 2;
inline constexpr uint32_t    kArmStatusFault              = 1u << 3;
inline constexpr uint32_t    kArmStatusManualMode         = 1u << 4;
inline constexpr uint32_t    kArmStatusEStop              = 1u << 5;
inline constexpr uint32_t    kArmStatusProtectiveStop     = 1u << 6;
inline constexpr uint32_t    kArmStatusKnownMask =
    kArmStatusReady | kArmStatusEnabled | kArmStatusMoving | kArmStatusFault |
    kArmStatusManualMode | kArmStatusEStop | kArmStatusProtectiveStop;
inline constexpr uint32_t    kGripperStatusReady          = 1u << 0;
inline constexpr uint32_t    kGripperStatusEnabled        = 1u << 1;
inline constexpr uint32_t    kGripperStatusMoving         = 1u << 2;
inline constexpr uint32_t    kGripperStatusFault          = 1u << 3;
inline constexpr uint32_t    kGripperStatusObjectGrasped  = 1u << 4;
inline constexpr uint32_t    kGripperStatusKnownMask =
    kGripperStatusReady | kGripperStatusEnabled | kGripperStatusMoving |
    kGripperStatusFault | kGripperStatusObjectGrasped;

enum class Gzs1MessageType : uint16_t
{
    WheelState   = 1,
    LidarScan    = 2,
    ImuSample    = 3,
    LiftFrame    = 4,
    ArmState     = 5,
    GripperState = 10,
    WheelCmd     = 101,
    ArmCmd       = 102,
    GripperCmd   = 104,
};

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

struct Gzs1Origin
{
    uint16_t sensor_id     = 0;
    uint32_t seq           = 0;
    int64_t  stamp_mono_ns = 0;
    uint16_t flags         = 0;
};

struct Gzs1Header
{
    uint32_t magic         = kGzs1Magic;
    uint16_t version       = kGzs1Version;
    uint16_t type          = 0;
    uint16_t sensor_id     = 0;
    uint16_t flags         = 0;
    uint32_t seq           = 0;
    int64_t  stamp_mono_ns = 0;
    uint32_t payload_bytes = 0;
    uint32_t reserved      = 0;
};

struct WheelStatePayload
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

struct WheelCmdPayload
{
    bool     enable             = false;
    uint32_t watchdog_ms        = 0;
    double   left_vel_rad_s     = 0.0;
    double   right_vel_rad_s    = 0.0;
    double   accel_limit_rad_s2 = 0.0;
    double   decel_limit_rad_s2 = 0.0;
};

struct LidarScanPayload
{
    int64_t              scan_start_ns       = 0;
    int64_t              scan_end_ns         = 0;
    float                angle_min_rad       = 0.0f;
    float                angle_increment_rad = 0.0f;
    float                range_min_m         = 0.0f;
    float                range_max_m         = 0.0f;
    int32_t              sweep_direction     = 1;
    std::vector<float>   ranges_m;
    std::vector<float>   intensities;
    std::vector<int32_t> beam_time_offset_us;
};

struct ImuSamplePayload
{
    std::array<double, 3> accel_mps2{};
    std::array<double, 3> gyro_rad_s{};
    std::array<double, 4> quat_xyzw{0.0, 0.0, 0.0, 1.0};
    uint32_t              flags = 0;
};

struct LiftFramePayload
{
    uint32_t               can_id = 0;
    uint8_t                dlc    = 0;
    std::array<uint8_t, 8> data{};
};

struct ArmStatePayload
{
    uint32_t            status_bits      = 0;
    std::string         model_id;
    uint32_t            digital_in_bits  = 0;
    uint32_t            digital_out_bits = 0;
    std::vector<double> pos_rad;
    std::vector<double> vel_rad_s;
    std::vector<double> effort_nm;
};

struct ArmCmdPayload
{
    ArmCmdKind          kind   = ArmCmdKind::Stop;
    double              scalar = 0.0;
    std::vector<double> target_rad;
};

struct GripperStatePayload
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

struct GripperCmdPayload
{
    GripperCmdKind kind            = GripperCmdKind::Stop;
    double         target          = 0.0;
    double         speed_fraction  = 1.0;
    double         effort_fraction = 1.0;
};

template <typename T>
struct DecodedFrame
{
    Gzs1Header header;
    T          payload;
};

void encodeWheelStateInto(const Gzs1Origin &origin, const WheelStatePayload &p, std::vector<uint8_t> &buf);
void encodeLidarScanInto(const Gzs1Origin &origin, const LidarScanPayload &p, std::vector<uint8_t> &buf);
void encodeImuSampleInto(const Gzs1Origin &origin, const ImuSamplePayload &p, std::vector<uint8_t> &buf);
void encodeArmStateInto(const Gzs1Origin &origin, const ArmStatePayload &p, std::vector<uint8_t> &buf);
void encodeGripperStateInto(const Gzs1Origin &origin, const GripperStatePayload &p, std::vector<uint8_t> &buf);

std::vector<uint8_t> encodeWheelState(const Gzs1Origin &origin, const WheelStatePayload &p);
std::vector<uint8_t> encodeWheelCmd(const Gzs1Origin &origin, const WheelCmdPayload &p);
std::vector<uint8_t> encodeLidarScan(const Gzs1Origin &origin, const LidarScanPayload &p);
std::vector<uint8_t> encodeImuSample(const Gzs1Origin &origin, const ImuSamplePayload &p);
std::vector<uint8_t> encodeLiftFrame(const Gzs1Origin &origin, const LiftFramePayload &p);
std::vector<uint8_t> encodeArmState(const Gzs1Origin &origin, const ArmStatePayload &p);
std::vector<uint8_t> encodeArmCmd(const Gzs1Origin &origin, const ArmCmdPayload &p);
std::vector<uint8_t> encodeGripperState(const Gzs1Origin &origin, const GripperStatePayload &p);
std::vector<uint8_t> encodeGripperCmd(const Gzs1Origin &origin, const GripperCmdPayload &p);

std::optional<DecodedFrame<WheelCmdPayload>>     decodeWheelCmd(const uint8_t *data, std::size_t size, std::string &why);
std::optional<DecodedFrame<WheelStatePayload>>   decodeWheelState(const uint8_t *data, std::size_t size, std::string &why);
std::optional<DecodedFrame<LidarScanPayload>>    decodeLidarScan(const uint8_t *data, std::size_t size, std::string &why);
std::optional<DecodedFrame<ImuSamplePayload>>    decodeImuSample(const uint8_t *data, std::size_t size, std::string &why);
std::optional<DecodedFrame<LiftFramePayload>>    decodeLiftFrame(const uint8_t *data, std::size_t size, std::string &why);
std::optional<DecodedFrame<ArmStatePayload>>     decodeArmState(const uint8_t *data, std::size_t size, std::string &why);
std::optional<DecodedFrame<ArmCmdPayload>>       decodeArmCmd(const uint8_t *data, std::size_t size, std::string &why);
std::optional<DecodedFrame<GripperStatePayload>> decodeGripperState(const uint8_t *data, std::size_t size, std::string &why);
std::optional<DecodedFrame<GripperCmdPayload>>   decodeGripperCmd(const uint8_t *data, std::size_t size, std::string &why);

bool isAllowedBindHost(const std::string &host, std::string &why);

class WheelCmdDrainSelector
{
public:
    WheelCmdDrainSelector(int64_t now_mono_ns, uint32_t default_watchdog_ms, int64_t min_stamp_mono_ns);

    bool consider(const DecodedFrame<WheelCmdPayload> &frame, std::string &why);

    const std::optional<DecodedFrame<WheelCmdPayload>> &newest() const { return newest_; }

private:
    int64_t                                      now_mono_ns_         = 0;
    uint32_t                                     default_watchdog_ms_ = 400u;
    int64_t                                      min_stamp_mono_ns_   = 0;
    std::optional<DecodedFrame<WheelCmdPayload>> newest_;
};

class WheelStateForwarder
{
public:
    void forwardInto(const gazebo_sim::PluginWheelStatePacket &raw, int64_t stamp_ns,
                     std::vector<uint8_t> &out_buf, double sim_rate_scale = 1.0, uint16_t header_flags = 0u)
    {
        WheelStatePayload p;
        p.left_pos_rad    = raw.left_pos_rad;
        p.right_pos_rad   = raw.right_pos_rad;
        p.left_vel_rad_s  = gazebo_sim::scaleWheelVelForHostClock(raw.left_vel_rad_s, sim_rate_scale);
        p.right_vel_rad_s = gazebo_sim::scaleWheelVelForHostClock(raw.right_vel_rad_s, sim_rate_scale);
        p.left_effort_nm  = raw.left_effort_nm;
        p.right_effort_nm = raw.right_effort_nm;
        p.bus_voltage_v   = raw.bus_voltage_v;
        p.enabled         = raw.enabled_byte != 0u;
        p.fault_mask      = raw.fault_mask;
        encodeWheelStateInto({0u, ++seq_, stamp_ns, header_flags}, p, out_buf);
    }

    std::vector<uint8_t> forward(const gazebo_sim::PluginWheelStatePacket &raw, int64_t stamp_ns,
                                 double sim_rate_scale = 1.0, uint16_t header_flags = 0u)
    {
        std::vector<uint8_t> buf;
        forwardInto(raw, stamp_ns, buf, sim_rate_scale, header_flags);
        return buf;
    }

    uint32_t currentSeq() const noexcept { return seq_.load(std::memory_order_acquire); }

private:
    std::atomic<uint32_t> seq_{0};
};

}  // namespace gazebo_sim_bridge
