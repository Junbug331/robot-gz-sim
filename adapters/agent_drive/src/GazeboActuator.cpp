#include "gazebo_sim/GazeboActuator.h"

#include "motor_abstract/velocity_dispatch.hpp"

#include <spdlog/fmt/fmt.h>
#include <spdlog/spdlog.h>

#include <cmath>

namespace agent_drive::gazebo_sim
{

namespace
{

double msOld(std::chrono::steady_clock::time_point stamp, std::chrono::steady_clock::time_point now)
{
    return std::chrono::duration<double, std::milli>(now - stamp).count();
}

}  // namespace

uint16_t cia402StatuswordOf(const gazebo_sim_link::WheelStateMsg &state, const GazeboCia402Words &words)
{
    if ((state.fault_mask & ~kGzs1DiagMask) != 0) return words.fault;
    return state.enabled ? words.operation_enabled : words.switch_on_disabled;
}

GazeboActuator::GazeboActuator(GazeboWheelLink &link, gazebo_sim_link::WheelSide side, bool invert_direction,
                               const GazeboDriveLaw &law)
    : link_(link), side_(side), invert_direction_(invert_direction), law_(law)
{}

const char *GazeboActuator::sideName() const
{
    return side_ == gazebo_sim_link::WheelSide::Left ? "left" : "right";
}

void GazeboActuator::resetPositionBaseline()
{
    have_pos_baseline_     = false;
    prev_encoder_counts_   = 0;
    accumulated_wheel_rad_ = 0.0;
    prev_pos_seq_          = 0;
}

void GazeboActuator::rebaselinePosition()
{
    have_pos_baseline_ = false;
    prev_pos_seq_      = 0;
}

void GazeboActuator::injectNativeDriveFault(uint32_t vendor_fault_code)
{
    if (vendor_fault_code == 0) return;
    if (latched_native_fault_ == 0)
    {
        bus_unhealthy_latched_ = false;
        latched_native_fault_  = vendor_fault_code;
        last_fault_            = vendor_fault_code;
        spdlog::warn("[MotorDrive] vendor=gazebo wheel={}: native fault latched: {} (0x{:08X})", sideName(),
                     fault_text(vendor_fault_code), vendor_fault_code);
    }
}

bool GazeboActuator::on_configure()
{
    if (state_ != ::motor::Lifecycle::UNCONFIGURED && state_ != ::motor::Lifecycle::INACTIVE)
    {
        spdlog::error("[MotorDrive] vendor=gazebo wheel={}: configure refused in state {}", sideName(),
                      ::motor::lifecycle_name(state_));
        return false;
    }
    if (law_.reset_accumulated_position_on_configure)
        resetPositionBaseline();
    else
        rebaselinePosition();
    latched_native_fault_  = 0;
    bus_unhealthy_latched_ = false;
    last_fault_            = 0;
    state_                 = ::motor::Lifecycle::INACTIVE;
    spdlog::info("[MotorDrive] vendor=gazebo wheel={}: configured invert_direction={} (wire = {:+.0f} x wheel)",
                 sideName(), invert_direction_, sign());
    return true;
}

bool GazeboActuator::on_activate()
{
    if (state_ == ::motor::Lifecycle::ACTIVE) return true;
    if (state_ != ::motor::Lifecycle::INACTIVE)
    {
        spdlog::error("[MotorDrive] vendor=gazebo wheel={}: activate refused in state {}", sideName(),
                      ::motor::lifecycle_name(state_));
        return false;
    }
    const auto sent_at = std::chrono::steady_clock::now();
    if (!link_.requestEnable(side_, true))
    {
        link_.requestEnable(side_, false);
        spdlog::error("[MotorDrive] vendor=gazebo wheel={}: activate failed: enable command not delivered", sideName());
        return false;
    }
    if (!link_.awaitDriveEnable(true, sent_at, kEnableConfirmTimeout))
    {
        link_.requestEnable(side_, false);
        spdlog::error("[MotorDrive] vendor=gazebo wheel={}: activate failed: drive enable not confirmed", sideName());
        return false;
    }
    if (law_.rebaseline_position_on_activate) rebaselinePosition();
    latched_native_fault_  = 0;
    bus_unhealthy_latched_ = false;
    last_fault_            = 0;
    state_                 = ::motor::Lifecycle::ACTIVE;
    spdlog::info("[MotorDrive] vendor=gazebo wheel={}: active (confirmed by GZ_WHEEL_STATE){}", sideName(),
                 registersNote());
    return true;
}

bool GazeboActuator::on_deactivate()
{
    if (state_ == ::motor::Lifecycle::FINALIZED) return true;
    const auto sent_at = std::chrono::steady_clock::now();
    const bool sent    = link_.requestEnable(side_, false);
    if (state_ == ::motor::Lifecycle::ACTIVE) state_ = ::motor::Lifecycle::INACTIVE;
    if (!sent)
    {
        spdlog::error("[MotorDrive] vendor=gazebo wheel={}: deactivate unacknowledged: disable not delivered",
                      sideName());
        return false;
    }
    return link_.awaitDriveEnable(false, sent_at, kEnableConfirmTimeout);
}

bool GazeboActuator::on_shutdown()
{
    link_.requestEnable(side_, false);
    state_ = ::motor::Lifecycle::FINALIZED;
    return true;
}

bool GazeboActuator::read(::motor::JointState &out)
{
    const auto newest = link_.newest();
    const auto now    = std::chrono::steady_clock::now();
    if (!newest || (law_.stale_after && now - newest->stamp > *law_.stale_after))
    {
        if (law_.latch_bus_unhealthy_fault && latched_native_fault_ == 0) bus_unhealthy_latched_ = true;
        if (!law_.latch_native_faults || latched_native_fault_ == 0)
            last_fault_ = ::motor::kBusUnhealthyFault;
        else
            last_fault_ = latched_native_fault_;
        out.fault_code     = last_fault_;
        out.position_rad   = accumulated_wheel_rad_;
        out.velocity_rad_s = 0.0;
        out.stamp          = newest ? newest->stamp : now;
        if (!stale_logged_)
            spdlog::warn("[MotorDrive] vendor=gazebo wheel={}: read failed: {} (limit {} ms)", sideName(),
                         newest ? fmt::format("GZ_WHEEL_STATE seq={} is {:.0f} ms old", newest->seq,
                                              msOld(newest->stamp, now))
                                : std::string("no GZ_WHEEL_STATE received"),
                         law_.stale_after ? law_.stale_after->count() : 0);
        stale_logged_ = true;
        return false;
    }
    if (stale_logged_)
        spdlog::info("[MotorDrive] vendor=gazebo wheel={}: GZ_WHEEL_STATE fresh again (seq={}, {:.0f} ms old)",
                     sideName(), newest->seq, msOld(newest->stamp, now));
    stale_logged_ = false;

    const gazebo_sim_link::WheelStateMsg &s        = newest->state;
    const uint32_t                        sim_diag = s.fault_mask & kGzs1DiagMask;
    sim_diag_bits_.store(sim_diag);
    if (sim_diag != last_sim_diag_bits_)
    {
        spdlog::warn("[MotorDrive] vendor=gazebo wheel={}: sim diagnostic bits 0x{:X} -> 0x{:X} "
                     "(wheel_slip={} encoder_dropout={})",
                     sideName(), last_sim_diag_bits_, sim_diag, (sim_diag & kGzs1DiagWheelSlipBit) != 0,
                     (sim_diag & kGzs1DiagEncoderDropoutBit) != 0);
        last_sim_diag_bits_ = sim_diag;
    }

    uint32_t active_fault = 0;
    if (law_.latch_native_faults || law_.latch_bus_unhealthy_fault)
    {
        // GZS1 fault_mask carries simulator diagnostic bits, never native VESC fault codes;
        // latched native or bus-unhealthy faults stay pending until clear_fault() / on_activate().
        active_fault = latched_native_fault_ != 0
                           ? latched_native_fault_
                           : (bus_unhealthy_latched_ ? ::motor::kBusUnhealthyFault : 0u);
    }
    else
    {
        const uint32_t wire_drive_fault = s.fault_mask & ~kGzs1DiagMask;
        active_fault                    = latched_native_fault_ != 0 ? latched_native_fault_ : wire_drive_fault;
        if (active_fault != last_fault_bits_)
            spdlog::warn("[MotorDrive] vendor=gazebo wheel={}: drive fault bits 0x{:X} -> 0x{:X}", sideName(),
                         last_fault_bits_, active_fault);
        last_fault_bits_ = active_fault;
    }
    last_fault_ = active_fault;
    contact_.store(true);

    const double raw_pos    = side_ == gazebo_sim_link::WheelSide::Left ? s.left_pos_rad : s.right_pos_rad;
    const double raw_vel    = side_ == gazebo_sim_link::WheelSide::Left ? s.left_vel_rad_s : s.right_vel_rad_s;
    const double signed_pos = sign() * raw_pos;
    if (law_.relative_position_baseline && law_.whole_units && law_.whole_units->counts_per_motor_rev > 0.0)
    {
        const int32_t raw_counts = law_.encoderCountOf(signed_pos);
        if (!have_pos_baseline_)
        {
            prev_encoder_counts_ = raw_counts;
            have_pos_baseline_   = true;
            prev_pos_seq_        = newest->seq;
        }
        else if (newest->seq != prev_pos_seq_)
        {
            const uint32_t udelta = static_cast<uint32_t>(raw_counts) - static_cast<uint32_t>(prev_encoder_counts_);
            const int32_t  delta  = static_cast<int32_t>(udelta);
            accumulated_wheel_rad_ += law_.wheelRadFromCountDelta(delta);
            prev_encoder_counts_ = raw_counts;
            prev_pos_seq_        = newest->seq;
        }
    }
    else
    {
        accumulated_wheel_rad_ = law_.reportedWheelRad(signed_pos);
    }

    out.position_rad   = accumulated_wheel_rad_;
    out.velocity_rad_s = law_.reportedWheelRadps(sign() * raw_vel);
    out.fault_code     = active_fault;
    gazebo_sim_link::WheelStateMsg status_state = s;
    status_state.fault_mask                     = active_fault;
    if (law_.published_registers)
    {
        published_statusword_.store(cia402StatuswordOf(status_state, law_.published_registers->words));
        out.statusword = 0;
    }
    else
        out.statusword = law_.cia402_statusword ? cia402StatuswordOf(status_state) : 0;
    out.stamp = newest->stamp;
    return true;
}

std::optional<GazeboWheelStateSample> GazeboActuator::freshState() const
{
    auto newest = link_.newest();
    if (newest && law_.stale_after && std::chrono::steady_clock::now() - newest->stamp > *law_.stale_after)
        return std::nullopt;
    return newest;
}

std::string GazeboActuator::registersNote() const
{
    const auto newest = link_.newest();
    if (!law_.published_registers || !newest) return {};
    return " " + law_.registersText(cia402StatuswordOf(newest->state, law_.published_registers->words));
}

bool GazeboActuator::read_bus_voltage(double &volts)
{
    const auto newest       = link_.newest();
    const auto voltage_gate = law_.bus_voltage_stale_after ? law_.bus_voltage_stale_after : law_.stale_after;
    if (!newest || (voltage_gate && std::chrono::steady_clock::now() - newest->stamp > *voltage_gate)) return false;
    if (std::isfinite(newest->state.bus_voltage_v) && newest->state.bus_voltage_v > 0.0)
    {
        volts = newest->state.bus_voltage_v;
        return true;
    }
    if (law_.bus_voltage_v)
    {
        volts = *law_.bus_voltage_v;
        return true;
    }
    return false;
}

bool GazeboActuator::raw_drive_registers(uint16_t &statusword, int8_t &mode_display) const
{
    const int32_t published = published_statusword_.load();
    if (!law_.published_registers || published < 0) return false;
    statusword   = static_cast<uint16_t>(published);
    mode_display = law_.published_registers->mode_display;
    return true;
}

bool GazeboActuator::write_velocity(double rad_per_s)
{
    if (state_ != ::motor::Lifecycle::ACTIVE) return false;
    if (!std::isfinite(rad_per_s))
    {
        spdlog::error("[MotorDrive] vendor=gazebo wheel={}: velocity {} rad/s refused: not finite", sideName(),
                      rad_per_s);
        return false;
    }
    if (!::motor::VelocityDispatchScope::permitted()) return false;
    // A latched native VESC fault releases motor output until clear_fault() or re-activation.
    if (law_.latch_native_faults && latched_native_fault_ != 0) rad_per_s = 0.0;
    return link_.commandVelocity(side_, sign() * law_.commandedWheelRadps(rad_per_s));
}

bool GazeboActuator::clear_fault()
{
    if (law_.latch_bus_unhealthy_fault && !freshState())
    {
        if (latched_native_fault_ == 0) bus_unhealthy_latched_ = true;
        if (last_fault_ == 0) last_fault_ = ::motor::kBusUnhealthyFault;
        spdlog::warn("[MotorDrive] vendor=gazebo wheel={}: clear_fault refused while GZ_WHEEL_STATE is stale "
                     "(fault 0x{:X} stays latched)",
                     sideName(), last_fault_);
        return false;
    }
    if (last_fault_ != 0 || latched_native_fault_ != 0 || bus_unhealthy_latched_)
        spdlog::info("[MotorDrive] vendor=gazebo wheel={}: fault 0x{:X} cleared on host", sideName(),
                     latched_native_fault_ != 0 ? latched_native_fault_ : last_fault_);
    latched_native_fault_  = 0;
    bus_unhealthy_latched_ = false;
    last_fault_            = 0;
    return true;
}

std::string GazeboActuator::fault_text(uint32_t code) const
{
    if (code == 0) return {};
    if (code == ::motor::kBusUnhealthyFault) return "Gazebo Sim wheel state missing or stale (GZS1 link)";
    return law_.faultWords(code);
}

}  // namespace agent_drive::gazebo_sim
