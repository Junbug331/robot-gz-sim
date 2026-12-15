#pragma once

// One Gazebo Sim wheel drive behind ::motor::AbstractActuator.
// Wire speaks wheel-shaft rad/s in the drive-axis sign; sign = invert_direction ? -1 : +1.

#include "gazebo_sim/GazeboDriveLaw.h"
#include "gazebo_sim/GazeboWheelLink.h"
#include "motor_abstract/actuator.hpp"

#include <atomic>
#include <chrono>
#include <string>

namespace agent_drive::gazebo_sim
{

/// Maps GZ_WHEEL_STATE enabled/fault bits to a CiA402 statusword (0x6041).
uint16_t cia402StatuswordOf(const gazebo_sim_link::WheelStateMsg &state, const GazeboCia402Words &words = kMoonsWords);

class GazeboActuator final : public ::motor::AbstractActuator
{
public:
    static constexpr std::chrono::milliseconds kEnableConfirmTimeout{500};

    GazeboActuator(GazeboWheelLink &link, gazebo_sim_link::WheelSide side, bool invert_direction,
                   const GazeboDriveLaw &law);

    bool on_configure() override;
    bool on_activate() override;
    bool on_deactivate() override;
    bool on_shutdown() override;

    bool                  read(::motor::JointState &out) override;
    bool position_shares_velocity_scale() const noexcept override { return true; }
    bool                  has_device_contact() const noexcept override { return contact_.load(); }
    bool                  write_velocity(double rad_per_s) override;
    bool                  clear_fault() override;
    std::string           fault_text(uint32_t code) const override;
    std::optional<double> velocity_limit_rad_s() const override { return law_.velocity_limit_radps; }
    std::string           velocity_limit_source() const override { return law_.velocity_limit_source; }
    bool                  read_bus_voltage(double &volts) override;
    bool                  raw_drive_registers(uint16_t &statusword, int8_t &mode_display) const override;

    /// Simulator diagnostic bits from GZ_WHEEL_STATE.fault_mask (bit 0 = slip, bit 1 = encoder dropout).
    uint32_t simDiagnosticBits() const noexcept { return sim_diag_bits_.load(); }
    /// Latches a confirmed native vendor drive fault code separately from simulator diagnostic bits.
    void injectNativeDriveFault(uint32_t vendor_fault_code);

private:
    const char                           *sideName() const;
    std::optional<GazeboWheelStateSample> freshState() const;
    std::string                           registersNote() const;
    double                                sign() const { return invert_direction_ ? -1.0 : 1.0; }
    void                                  resetPositionBaseline();
    void                                  rebaselinePosition();

    GazeboWheelLink                 &link_;
    const gazebo_sim_link::WheelSide side_;
    const bool                       invert_direction_;
    const GazeboDriveLaw            &law_;
    std::atomic<bool>                contact_{false};
    bool                             stale_logged_          = false;
    uint32_t                         last_fault_bits_       = 0;
    std::atomic<uint32_t>            sim_diag_bits_{0};
    uint32_t                         last_sim_diag_bits_    = 0;
    uint32_t                         latched_native_fault_  = 0;
    bool                             bus_unhealthy_latched_ = false;
    bool                             have_pos_baseline_     = false;
    int32_t                          prev_encoder_counts_   = 0;
    double                           accumulated_wheel_rad_ = 0.0;
    uint32_t                         prev_pos_seq_          = 0;
    std::atomic<int32_t>             published_statusword_{-1};
};

}  // namespace agent_drive::gazebo_sim
