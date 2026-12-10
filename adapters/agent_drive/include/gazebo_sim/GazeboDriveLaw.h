#pragma once

// Drive law and ramp limits for GazeboMotorStack derived from the motor file's motor_type and
// gazebo: block (stale gate, whole-unit quantization, fault decoder, CiA402 statusword/registers,
// velocity clamp, DC bus rail fallback, and wheel-shaft accel/decel limits for GZ_WHEEL_CMD).

#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>

namespace agent_drive::gazebo_sim
{

// Simulator diagnostic bits carried in GZ_WHEEL_STATE.fault_mask (DiffDriveFidelityPlugin); kept
// strictly separate from native vendor drive fault codes.
inline constexpr uint32_t kGzs1DiagWheelSlipBit      = 1u << 0;
inline constexpr uint32_t kGzs1DiagEncoderDropoutBit = 1u << 1;
inline constexpr uint32_t kGzs1DiagMask              = kGzs1DiagWheelSlipBit | kGzs1DiagEncoderDropoutBit;

struct GazeboWholeUnitDrive
{
    double  command_units_per_motor_rev  = 0.0;
    int32_t max_command_units            = 0;
    int32_t min_command_units            = 0;
    int32_t wire_min_limit               = std::numeric_limits<int16_t>::min();
    int32_t wire_max_limit               = std::numeric_limits<int16_t>::max();
    double  velocity_units_per_motor_rev = 0.0;
    double  counts_per_motor_rev         = 0.0;
    double  gear_ratio                   = 1.0;
};

struct GazeboCia402Words
{
    uint16_t operation_enabled  = 0;
    uint16_t switch_on_disabled = 0;
    uint16_t fault              = 0;
};

inline constexpr GazeboCia402Words kMoonsWords{0x0237, 0x0250, 0x0218};

struct GazeboPublishedRegisters
{
    GazeboCia402Words words;
    int8_t            mode_display = 0;
};

struct GazeboDriveRamp
{
    double      accel_rad_s2 = 0.0;
    double      decel_rad_s2 = 0.0;
    std::string source;
};

struct GazeboDriveLaw
{
    static constexpr std::chrono::milliseconds kStaleFloor{100};

    std::optional<std::chrono::milliseconds> stale_after{std::chrono::milliseconds(150)};
    std::string                              stale_source = "Gazebo default: motor file states no gate";
    std::optional<std::chrono::milliseconds> bus_voltage_stale_after;
    std::optional<GazeboWholeUnitDrive>      whole_units;
    std::string                              fault_vendor;
    std::optional<GazeboPublishedRegisters>  published_registers;
    bool                                     cia402_statusword                       = true;
    bool                                     relative_position_baseline              = false;
    bool                                     reset_accumulated_position_on_configure = true;
    bool                                     rebaseline_position_on_activate         = false;
    bool                                     latch_native_faults                     = false;
    bool                                     latch_bus_unhealthy_fault               = false;
    std::optional<double>                    wire_speed_limit_radps;
    std::string                              wire_speed_limit_source;
    std::optional<double>                    velocity_limit_radps;
    std::string                              velocity_limit_source = "this drive states no velocity limit";
    std::optional<double>                    bus_voltage_v;
    std::string                              bus_voltage_source = "drive reports no configured bus rail";

    double      commandedWheelRadps(double wheel_radps) const;
    double      reportedWheelRadps(double wheel_radps) const;
    double      reportedWheelRad(double wheel_rad) const;
    int32_t     encoderCountOf(double wheel_rad) const;
    double      wheelRadFromCountDelta(int32_t delta_counts) const;
    std::string faultWords(uint32_t code) const;
    std::string registersText(uint16_t statusword) const;
    std::string describe() const;
};

/// Reads motor_type's drive law from `motor_yaml` and raises any non-zero stale gate below kStaleFloor.
GazeboDriveLaw driveLawFromYaml(const std::string &motor_type, const YAML::Node &motor_yaml, double gear_ratio);

/// Reads motor_type's accel/decel drive ramp in wheel-shaft rad/s^2 from `motor_yaml`.
std::optional<GazeboDriveRamp> wheelDriveRampFromYaml(const std::string &motor_type, const YAML::Node &motor_yaml,
                                                      double gear_ratio, std::string &why_none);

}  // namespace agent_drive::gazebo_sim
