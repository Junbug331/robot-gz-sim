#include "gazebo_sim/GazeboDriveLaw.h"

#include "gazebo_sim_policy/WheelCommandPolicy.h"
#include "leadshine/leadshine_calib_yaml.hpp"
#include "moons/moons_calib_yaml.hpp"
#include "motor_abstract/units.hpp"
#include "motor_factory/motor_capabilities.hpp"
#include "vesc/vesc_actuator.hpp"
#include "vesc/vesc_calib_yaml.hpp"
#include "vesc/vesc_protocol.hpp"
#include "vesc/vesc_units.hpp"
#include "zlac/zlac_units.hpp"

#include <spdlog/fmt/fmt.h>
#include <yaml_read/yaml_read.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace agent_drive::gazebo_sim
{

namespace
{

constexpr double                   kTwoPi                 = 6.283185307179586476925286766559;
constexpr uint32_t                 kZlacAdapterStaleMs    = 300;
constexpr int32_t                  kZlacAdapterMaxCmd     = 60;
constexpr uint32_t                 kMoonsDefaultSyncHz    = 50;
constexpr uint32_t                 kMoonsStaleSyncPeriods = 3;
constexpr GazeboPublishedRegisters kZlacRegisters{{0x1427, 0x1460, 0x1408}, 3};

template <typename T>
T numberOr(const YAML::Node &block, const char *key, T fallback)
{
    return block && block[key] ? block[key].as<T>() : fallback;
}

double inWholeUnits(double wheel, double units_per_motor_rev, double gear_ratio)
{
    const double per_wheel_unit = units_per_motor_rev * gear_ratio / kTwoPi;
    return std::round(wheel * per_wheel_unit) / per_wheel_unit;
}

struct SimWheelSpeedCeiling
{
    double      limit_rad_s = ::gazebo_sim::kMaxWheelSpeedRadS;
    std::string source;
};

SimWheelSpeedCeiling readSimWheelSpeedCeiling(const YAML::Node &motor_yaml)
{
    SimWheelSpeedCeiling ceiling;
    const double         wire_max = ::gazebo_sim::kMaxWheelSpeedRadS;
    const yaml_read::Section gazebo = yaml_read::Section(motor_yaml)["gazebo"];
    const yaml_read::Section key    = gazebo["max_wheel_speed_rad_s"];
    if (!key.present())
    {
        ceiling.limit_rad_s = wire_max;
        ceiling.source      = fmt::format("GZS1 wire ceiling {:.6g} rad/s", wire_max);
        return ceiling;
    }
    const double configured = key.require<double>();
    if (!std::isfinite(configured) || !(configured > 0.0))
        key.refuse("must be a positive finite number of rad/s");
    if (configured > wire_max)
    {
        ceiling.limit_rad_s = wire_max;
        ceiling.source      = fmt::format("gazebo.max_wheel_speed_rad_s {:.6g} rad/s capped to wire ceiling {:.6g} rad/s",
                                          configured, wire_max);
    }
    else
    {
        ceiling.limit_rad_s = configured;
        ceiling.source      = fmt::format("gazebo.max_wheel_speed_rad_s {:.6g} rad/s", configured);
    }
    return ceiling;
}

void reconcileWireSpeedLimit(GazeboDriveLaw &law, const SimWheelSpeedCeiling &ceiling)
{
    law.wire_speed_limit_radps  = ceiling.limit_rad_s;
    law.wire_speed_limit_source = ceiling.source;
    if (law.whole_units && law.whole_units->command_units_per_motor_rev > 0.0 && law.whole_units->gear_ratio > 0.0)
    {
        GazeboWholeUnitDrive &d              = *law.whole_units;
        const double          per_wheel_unit = d.command_units_per_motor_rev * d.gear_ratio / kTwoPi;
        const double          raw_max        = std::floor(ceiling.limit_rad_s * per_wheel_unit);
        int32_t               max_sim_units =
            raw_max >= static_cast<double>(d.wire_max_limit)
                ? d.wire_max_limit
                : (raw_max <= 0.0 ? 0 : static_cast<int32_t>(raw_max));
        // Guard against 1-ULP IEEE-754 overshoot so decoded speed strictly satisfies |v| <= ceiling on both signs.
        while (max_sim_units > 0 && static_cast<double>(max_sim_units) / per_wheel_unit > ceiling.limit_rad_s)
            --max_sim_units;

        const bool    has_native_clamp = d.max_command_units > 0;
        const int32_t effective_units =
            has_native_clamp ? std::min(d.max_command_units, max_sim_units) : max_sim_units;
        const double effective_radps = static_cast<double>(effective_units) / per_wheel_unit;
        law.wire_speed_limit_radps   = effective_radps;
        d.max_command_units          = effective_units;
        law.wire_speed_limit_source =
            fmt::format("{} ({} cmd units/s = {:.6f} rad/s)", ceiling.source, effective_units, effective_radps);

        if (law.velocity_limit_radps && effective_radps < *law.velocity_limit_radps)
        {
            law.velocity_limit_radps = effective_radps;
            law.velocity_limit_source += fmt::format("; capped to {} ({} cmd units/s = {:.6f} rad/s)",
                                                     ceiling.source, effective_units, effective_radps);
        }
        return;
    }
    if (law.velocity_limit_radps && ceiling.limit_rad_s < *law.velocity_limit_radps)
    {
        law.velocity_limit_radps = ceiling.limit_rad_s;
        law.velocity_limit_source += fmt::format("; capped to {}", ceiling.source);
    }
}

GazeboDriveLaw zlacLaw(const YAML::Node &motor_yaml, double gear_ratio)
{
    const YAML::Node zlac     = motor_yaml["zlac"];
    GazeboDriveLaw   law;
    const uint32_t   stale_ms = numberOr<uint32_t>(zlac, "feedback_stale_ms", kZlacAdapterStaleMs);
    law.stale_after           = stale_ms == 0 ? std::nullopt : std::optional(std::chrono::milliseconds(stale_ms));
    law.stale_source          = zlac && zlac["feedback_stale_ms"] ? "zlac.feedback_stale_ms"
                                                                  : "zlac adapter default (zlac.feedback_stale_ms absent)";
    GazeboWholeUnitDrive drive;
    drive.command_units_per_motor_rev  = numberOr<double>(zlac, "cmd_units_per_motor_rev", 60.0);
    drive.max_command_units            = numberOr<int32_t>(zlac, "max_cmd_vel", kZlacAdapterMaxCmd);
    drive.wire_min_limit               = std::numeric_limits<int16_t>::min();
    drive.wire_max_limit               = std::numeric_limits<int16_t>::max();
    drive.velocity_units_per_motor_rev = numberOr<bool>(zlac, "use_drive_velocity", true)
                                             ? 60.0 * zlac::kVelocityFeedbackPerRpm
                                             : 0.0;
    drive.counts_per_motor_rev         = numberOr<double>(zlac, "counts_per_motor_rev", 4096.0);
    drive.gear_ratio                   = gear_ratio;
    law.whole_units                             = drive;
    law.fault_vendor                            = "zlac_can";
    law.published_registers                     = kZlacRegisters;
    law.relative_position_baseline              = true;
    law.reset_accumulated_position_on_configure = false;
    law.rebaseline_position_on_activate         = false;

    ::motor::ActuatorCalib clamp;
    clamp.max_cmd_vel             = drive.max_command_units;
    clamp.cmd_units_per_motor_rev = drive.command_units_per_motor_rev;
    clamp.gear_ratio              = gear_ratio > 0.0 ? 1.0 / gear_ratio : 0.0;
    law.velocity_limit_radps      = ::motor::clamped_wheel_speed_rad_s(clamp, std::numeric_limits<int16_t>::max());
    law.velocity_limit_source =
        ::motor::clamped_wheel_speed_source("zlac.max_cmd_vel", clamp, std::numeric_limits<int16_t>::max());

    const double rail_v = numberOr<double>(motor_yaml["gazebo"], "drive_bus_voltage_v", 0.0);
    if (std::isfinite(rail_v) && rail_v > 0.0)
    {
        law.bus_voltage_v      = rail_v;
        law.bus_voltage_source = "gazebo.drive_bus_voltage_v";
    }
    else
        law.bus_voltage_source = "gazebo.drive_bus_voltage_v unset (uses wire bus_voltage_v if positive)";
    return law;
}

GazeboDriveLaw moonsLaw(const YAML::Node &motor_yaml, double gear_ratio)
{
    if (!std::isfinite(gear_ratio) || !(gear_ratio > 0.0))
        throw std::runtime_error("moons calib: gear_ratio must be a positive finite number");
    const ::motor::ActuatorCalib calib = moons::load_calib_from_yaml(motor_yaml["moons"]);

    GazeboDriveLaw       law;
    GazeboWholeUnitDrive drive;
    drive.command_units_per_motor_rev           = calib.cmd_units_per_motor_rev;
    drive.max_command_units                     = calib.max_cmd_vel;
    drive.min_command_units                     = 0;
    drive.wire_min_limit                        = std::numeric_limits<int32_t>::min();
    drive.wire_max_limit                        = std::numeric_limits<int32_t>::max();
    drive.velocity_units_per_motor_rev          = calib.cmd_units_per_motor_rev;
    drive.counts_per_motor_rev                  = calib.counts_per_motor_rev;
    drive.gear_ratio                            = gear_ratio;
    law.whole_units                             = drive;
    law.cia402_statusword                       = true;
    law.relative_position_baseline              = true;
    law.reset_accumulated_position_on_configure = true;
    law.rebaseline_position_on_activate         = true;
    law.velocity_limit_source =
        "moons: no velocity clamp is configured (its motor file block reads no max_cmd_vel) and the "
        "drive's own maximum speed (0x607F / 0x6080) is neither written nor read";
    const YAML::Node can        = motor_yaml["can"];
    const YAML::Node gazebo     = motor_yaml["gazebo"];
    const bool       from_can   = can && can["pdo_cyclic"];
    const YAML::Node timing     = from_can ? can : gazebo;
    const char      *block_name = from_can ? "can" : "gazebo";
    if (!numberOr<bool>(timing, "pdo_cyclic", false)) return law;
    const uint32_t sync_hz = std::max<uint32_t>(1, numberOr<uint32_t>(timing, "sync_hz", kMoonsDefaultSyncHz));
    const uint32_t sync_ms = std::max<uint32_t>(1, 1000 / sync_hz);
    const uint32_t stated  = numberOr<uint32_t>(timing, "pdo_stale_ms", 0);
    law.stale_after        = std::chrono::milliseconds(stated == 0 ? kMoonsStaleSyncPeriods * sync_ms : stated);
    law.stale_source       = stated == 0 ? fmt::format("{}.pdo_stale_ms 0 = 3 SYNC periods of {}.sync_hz {}",
                                                       block_name, block_name, sync_hz)
                                         : fmt::format("{}.pdo_stale_ms", block_name);
    return law;
}

GazeboDriveLaw leadshineLaw(const YAML::Node &motor_yaml, double gear_ratio)
{
    if (!std::isfinite(gear_ratio) || !(gear_ratio > 0.0))
        throw std::runtime_error("leadshine calib: gear_ratio must be a positive finite number");
    const ::motor::ActuatorCalib calib = leadshine::load_calib_from_yaml(motor_yaml["leadshine"]);

    GazeboDriveLaw law;
    law.stale_source = "Gazebo default (leadshine uses blocking SDO reads, no stale-gate key)";
    GazeboWholeUnitDrive drive;
    drive.command_units_per_motor_rev  = calib.cmd_units_per_motor_rev;
    drive.max_command_units            = calib.max_cmd_vel;
    drive.min_command_units            = 0;
    drive.wire_min_limit               = std::numeric_limits<int32_t>::min();
    drive.wire_max_limit               = std::numeric_limits<int32_t>::max();
    drive.velocity_units_per_motor_rev = calib.cmd_units_per_motor_rev;
    drive.counts_per_motor_rev         = calib.counts_per_motor_rev;
    drive.gear_ratio                   = gear_ratio;
    law.whole_units                    = drive;
    law.cia402_statusword                       = true;
    law.relative_position_baseline              = true;
    law.reset_accumulated_position_on_configure = true;
    law.rebaseline_position_on_activate         = true;
    law.velocity_limit_source =
        "leadshine: no velocity clamp is configured (its motor file block reads no max_cmd_vel) and the "
        "drive's own maximum speed (0x607F / 0x6080) is neither written nor read";
    return law;
}

GazeboDriveLaw vescLaw(const YAML::Node &motor_yaml, double gear_ratio)
{
    if (!std::isfinite(gear_ratio) || !(gear_ratio > 0.0))
        throw std::runtime_error("vesc calib: gear_ratio must be a positive finite number");
    const YAML::Node vesc_node = motor_yaml["vesc"];
    vesc::VescCalib  calib     = vesc::load_calib_from_yaml(vesc_node);
    calib.base.gear_ratio      = 1.0 / gear_ratio;

    GazeboDriveLaw law;
    law.stale_after  = calib.stale_ms == 0 ? std::nullopt : std::optional(std::chrono::milliseconds(calib.stale_ms));
    law.stale_source = vesc_node && vesc_node["stale_ms"] ? "vesc.stale_ms"
                                                          : "vesc adapter default (vesc.stale_ms absent)";

    GazeboWholeUnitDrive drive;
    drive.command_units_per_motor_rev  = calib.base.cmd_units_per_motor_rev;
    drive.max_command_units            = calib.base.max_cmd_vel;
    drive.min_command_units            = calib.min_erpm;
    drive.wire_min_limit               = std::numeric_limits<int32_t>::min();
    drive.wire_max_limit               = std::numeric_limits<int32_t>::max();
    drive.velocity_units_per_motor_rev = calib.base.cmd_units_per_motor_rev;
    drive.counts_per_motor_rev         = calib.base.counts_per_motor_rev;
    drive.gear_ratio                   = gear_ratio;
    law.whole_units                    = drive;
    law.fault_vendor                   = "vesc_can";
    law.cia402_statusword                       = false;
    law.relative_position_baseline              = true;
    law.reset_accumulated_position_on_configure = false;
    law.rebaseline_position_on_activate         = false;
    law.latch_native_faults                     = true;
    law.latch_bus_unhealthy_fault               = true;
    law.bus_voltage_stale_after                 = std::chrono::milliseconds(1000);
    law.velocity_limit_radps           = vesc::wheel_speed_limit_rad_s(calib);
    law.velocity_limit_source          = vesc::wheel_speed_limit_source(calib);
    return law;
}

std::optional<double> rampCmdUnitsPerS2(const yaml_read::Section &block, const std::string &key, uint32_t fallback,
                                        std::string &shown)
{
    const auto ramp = block[key].read<uint32_t>();
    if (ramp.status == yaml_read::ReadStatus::Malformed) return std::nullopt;
    const double value = ramp.ok() ? static_cast<double>(ramp.value) : static_cast<double>(fallback);
    shown              = fmt::format("{}{}", value, ramp.ok() ? "" : " (default)");
    if (!(value > 0.0)) return std::nullopt;
    return value;
}

}  // namespace

double GazeboDriveLaw::commandedWheelRadps(double wheel_radps) const
{
    if (!whole_units || !(whole_units->command_units_per_motor_rev > 0.0) || !(whole_units->gear_ratio > 0.0))
    {
        if (wire_speed_limit_radps && *wire_speed_limit_radps > 0.0)
            return std::clamp(wheel_radps, -*wire_speed_limit_radps, *wire_speed_limit_radps);
        return wheel_radps;
    }
    const GazeboWholeUnitDrive &d              = *whole_units;
    const double                per_wheel_unit = d.command_units_per_motor_rev * d.gear_ratio / kTwoPi;
    const double                wire_min       = static_cast<double>(d.wire_min_limit);
    const double                wire_max       = static_cast<double>(d.wire_max_limit);
    const double                lo =
        d.max_command_units > 0 ? std::max(-static_cast<double>(d.max_command_units), wire_min) : wire_min;
    const double                hi =
        d.max_command_units > 0 ? std::min(static_cast<double>(d.max_command_units), wire_max) : wire_max;
    const double clamped = std::clamp(wheel_radps * per_wheel_unit, lo, hi);
    double       wire    = std::round(clamped);
    if (wire != 0.0 && d.min_command_units > 0 && std::fabs(wire) < static_cast<double>(d.min_command_units))
    {
        const double raised = std::min(static_cast<double>(d.min_command_units), hi);
        wire                = wire > 0.0 ? raised : std::max(-raised, lo);
    }
    return wire / per_wheel_unit;
}

double GazeboDriveLaw::reportedWheelRadps(double wheel_radps) const
{
    if (!whole_units || whole_units->velocity_units_per_motor_rev <= 0.0) return wheel_radps;
    return inWholeUnits(wheel_radps, whole_units->velocity_units_per_motor_rev, whole_units->gear_ratio);
}

double GazeboDriveLaw::reportedWheelRad(double wheel_rad) const
{
    if (!whole_units || whole_units->counts_per_motor_rev <= 0.0) return wheel_rad;
    return inWholeUnits(wheel_rad, whole_units->counts_per_motor_rev, whole_units->gear_ratio);
}

int32_t GazeboDriveLaw::encoderCountOf(double wheel_rad) const
{
    if (!whole_units || !(whole_units->counts_per_motor_rev > 0.0) || !(whole_units->gear_ratio > 0.0)) return 0;
    const double  per_rad = whole_units->counts_per_motor_rev * whole_units->gear_ratio / kTwoPi;
    const int64_t counts  = static_cast<int64_t>(std::llround(wheel_rad * per_rad));
    return static_cast<int32_t>(static_cast<uint32_t>(counts));
}

double GazeboDriveLaw::wheelRadFromCountDelta(int32_t delta_counts) const
{
    if (!whole_units || !(whole_units->counts_per_motor_rev > 0.0) || !(whole_units->gear_ratio > 0.0)) return 0.0;
    const double per_rad = whole_units->counts_per_motor_rev * whole_units->gear_ratio / kTwoPi;
    return static_cast<double>(delta_counts) / per_rad;
}

std::string GazeboDriveLaw::faultWords(uint32_t code) const
{
    if (code == 0) return {};
    if (fault_vendor == "zlac_can") return zlac::decode_fault(static_cast<uint16_t>(code & 0xFFFF));
    if (fault_vendor == "vesc_can")
    {
        if (code == ::motor::kBusUnhealthyFault) return {};
        if (code == vesc::kFaultAppTimeout)
            return "VESC app timeout tripped: setpoints stopped reaching the controller and it applied its timeout "
                   "brake current";
        if (code == vesc::kFaultKillSwitch) return "VESC kill switch active";
        if (code == vesc::kFaultRebooted)
            return "VESC rebooted: a fault reset re-applies its RAM-only app settings";
        if (code <= 0xFFu) return vesc::faultName(static_cast<uint8_t>(code));
        return fmt::format("unknown VESC fault 0x{:08X}", code);
    }
    return fmt::format("Gazebo Sim drive fault bits 0x{:X}", code);
}

std::string GazeboDriveLaw::registersText(uint16_t statusword) const
{
    if (!published_registers) return {};
    return fmt::format("0x6041 half=0x{:04X} [{}] mode 0x6061={}", statusword,
                       zlac::state_name(zlac::decode_state(statusword)), published_registers->mode_display);
}

std::string GazeboDriveLaw::describe() const
{
    const std::string gate = stale_after ? fmt::format("{} ms", stale_after->count()) : std::string("off");
    std::string       text = fmt::format("stale gate {} ({})", gate, stale_source);
    if (whole_units)
    {
        const char *wire_type =
            whole_units->wire_max_limit == std::numeric_limits<int16_t>::max() ? "int16" : "int32";
        text += fmt::format("; commands in 1/{} motor rev, clamp {}, min {}, {}; velocity in 1/{} motor rev; position "
                            "in 1/{} motor rev; gear {}",
                            whole_units->command_units_per_motor_rev, whole_units->max_command_units,
                            whole_units->min_command_units, wire_type, whole_units->velocity_units_per_motor_rev,
                            whole_units->counts_per_motor_rev, whole_units->gear_ratio);
    }
    else
        text += "; continuous commands and feedback";
    text += fault_vendor.empty() ? "; fault words: Gazebo's" : "; fault words: " + fault_vendor + "'s table";
    if (published_registers)
        text += fmt::format("; registers 0x6041 0x{:04X} enabled / 0x{:04X} disabled / 0x{:04X} fault, 0x6061 {}",
                            published_registers->words.operation_enabled, published_registers->words.switch_on_disabled,
                            published_registers->words.fault, published_registers->mode_display);
    else if (cia402_statusword)
        text += "; reads carry CiA402 statusword, no registers published";
    else
        text += "; reads carry statusword 0 (non-CiA402), no registers published";
    text += velocity_limit_radps
                ? fmt::format("; speed limit {:.4f} rad/s ({})", *velocity_limit_radps, velocity_limit_source)
                : "; speed limit: " + velocity_limit_source;
    if (wire_speed_limit_radps)
    {
        text += wire_speed_limit_source.empty()
                    ? fmt::format("; Gazebo sender clamp {:.6f} rad/s", *wire_speed_limit_radps)
                    : fmt::format("; Gazebo sender clamp {:.6f} rad/s ({})", *wire_speed_limit_radps,
                                  wire_speed_limit_source);
    }
    text += bus_voltage_v ? fmt::format("; bus {:.2f} V ({})", *bus_voltage_v, bus_voltage_source)
                          : "; bus voltage: " + bus_voltage_source;
    if (bus_voltage_stale_after)
        text += fmt::format("; bus voltage stale gate {} ms", bus_voltage_stale_after->count());
    return text;
}

GazeboDriveLaw driveLawFromYaml(const std::string &motor_type, const YAML::Node &motor_yaml, double gear_ratio)
{
    const SimWheelSpeedCeiling ceiling   = readSimWheelSpeedCeiling(motor_yaml);
    const std::string          canonical = ::motor::canonicalMotorType(motor_type);
    GazeboDriveLaw             law       = canonical == "zlac_can"    ? zlacLaw(motor_yaml, gear_ratio)
                                           : canonical == "moons_can" ? moonsLaw(motor_yaml, gear_ratio)
                                           : canonical == "leadshine" ? leadshineLaw(motor_yaml, gear_ratio)
                                           : canonical == "vesc_can"  ? vescLaw(motor_yaml, gear_ratio)
                                                                      : GazeboDriveLaw{};
    reconcileWireSpeedLimit(law, ceiling);
    if (!law.bus_voltage_v)
    {
        const double rail_v = numberOr<double>(motor_yaml["gazebo"], "drive_bus_voltage_v", 0.0);
        if (std::isfinite(rail_v) && rail_v > 0.0)
        {
            law.bus_voltage_v      = rail_v;
            law.bus_voltage_source = "gazebo.drive_bus_voltage_v";
        }
    }
    if (law.stale_after && *law.stale_after < GazeboDriveLaw::kStaleFloor)
    {
        law.stale_source += fmt::format(" = {} ms, raised to Gazebo floor ({} ms)", law.stale_after->count(),
                                        GazeboDriveLaw::kStaleFloor.count());
        law.stale_after = GazeboDriveLaw::kStaleFloor;
    }
    return law;
}

std::optional<GazeboDriveRamp> wheelDriveRampFromYaml(const std::string &motor_type, const YAML::Node &motor_yaml,
                                                      double gear_ratio, std::string &why_none)
{
    const std::string                         canonical = ::motor::canonicalMotorType(motor_type);
    const std::optional<::motor::DriveRampKeys> keys    = ::motor::driveRampKeys(canonical);
    if (!keys)
    {
        why_none = ::motor::driveRampSource(canonical);
        return std::nullopt;
    }
    if (keys->decel_key.empty())
    {
        why_none = fmt::format("motor_type '{}' states no deceleration key", motor_type);
        return std::nullopt;
    }
    if (!std::isfinite(gear_ratio) || !(gear_ratio > 0.0))
    {
        why_none = fmt::format("gear_ratio {} is not a number > 0", gear_ratio);
        return std::nullopt;
    }
    const yaml_read::Section block = yaml_read::Section(motor_yaml)[keys->block];
    const auto               units = block[keys->units_per_rev_key].read<double>();
    if (!units.ok() || !std::isfinite(units.value) || !(units.value > 0.0))
    {
        why_none = fmt::format("{}.{} is not a number > 0", keys->block, keys->units_per_rev_key);
        return std::nullopt;
    }
    std::string                 accel_shown;
    std::string                 decel_shown;
    const std::optional<double> accel = rampCmdUnitsPerS2(block, keys->ramp_key, keys->ramp_default, accel_shown);
    const std::optional<double> decel = rampCmdUnitsPerS2(block, keys->decel_key, keys->decel_default, decel_shown);
    if (!accel || !decel)
    {
        why_none = fmt::format("{}.{} or {}.{} is not a number > 0", keys->block, keys->ramp_key, keys->block,
                               keys->decel_key);
        return std::nullopt;
    }
    const double    cmd_units_to_wheel_rad = 2.0 * M_PI / units.value / gear_ratio;
    GazeboDriveRamp ramp;
    ramp.accel_rad_s2 = *accel * cmd_units_to_wheel_rad;
    ramp.decel_rad_s2 = *decel * cmd_units_to_wheel_rad;
    ramp.source = fmt::format("{0}.{1}={2}, {0}.{3}={4} cmd units/s^2, {0}.{5}={6} cmd units/rev, gear_ratio {7}",
                              keys->block, keys->ramp_key, accel_shown, keys->decel_key, decel_shown,
                              keys->units_per_rev_key, units.value, gear_ratio);
    return ramp;
}

}  // namespace agent_drive::gazebo_sim
