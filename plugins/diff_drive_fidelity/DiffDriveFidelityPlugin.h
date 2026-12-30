#pragma once

// Gazebo Harmonic differential-drive fidelity plugin: applies motor ramp, first-order velocity lag,
// deadband, and command watchdog to DART wheel joints while modeling wheel radius asymmetry,
// effective wheelbase scrub, encoder quantization, and speed/yaw-proportional slip noise.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <random>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/msgs/bytes.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include "DiffDriveEncoderModel.h"
#include "DiffDriveFidelityConfig.h"
#include "gazebo_sim_policy/BatteryDischargeModel.h"
#include "gazebo_sim_policy/MotorCommandDelayLine.h"
#include "gazebo_sim_policy/SporadicDropoutModel.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"
#include "gazebo_sim_policy/WheelSpeedTorqueController.h"

namespace gazebo_sim
{

class DiffDriveFidelityPlugin final
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemPreUpdate,
      public gz::sim::ISystemPostUpdate,
      public gz::sim::ISystemReset
{
public:
    DiffDriveFidelityPlugin()           = default;
    ~DiffDriveFidelityPlugin() override = default;

    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &event_mgr) override;

    void PreUpdate(const gz::sim::UpdateInfo &info,
                   gz::sim::EntityComponentManager &ecm) override;

    void PostUpdate(const gz::sim::UpdateInfo &info,
                    const gz::sim::EntityComponentManager &ecm) override;

    void Reset(const gz::sim::UpdateInfo &info,
               gz::sim::EntityComponentManager &ecm) override;

    bool     lastAppliedEnabled() const { return last_applied_enabled_; }
    bool     useTorqueControl() const { return cfg_.use_torque_control; }
    double   lastTorqueLeftNm() const { return last_torque_left_nm_; }
    double   lastTorqueRightNm() const { return last_torque_right_nm_; }
    uint64_t wheelCmdRefusalLogCount() const { return refusal_log_count_.load(); }
    uint64_t publishedWheelStateCount() const { return published_state_count_; }
    uint32_t lastPublishedFaultMask() const { return last_published_fault_mask_; }
    uint32_t resolvedNoiseSeed() const { return cfg_.noise_seed; }

private:
    friend struct DiffDriveFidelityPluginTestAccess;

    void handleWheelCmd(const gz::msgs::Bytes &msg);
    void handleWheelFault(const gz::msgs::StringMsg &msg);
    struct CommandState
    {
        bool     enable             = false;
        double   left_vel_rad_s     = 0.0;
        double   right_vel_rad_s    = 0.0;
        double   accel_limit_rad_s2 = 0.0;
        double   decel_limit_rad_s2 = 0.0;
        uint32_t watchdog_ms        = 0u;
        int64_t  stamp_mono_ns      = 0;
        bool     received           = false;
    };

    struct WheelFaultState
    {
        double   slip_multiplier      = 1.0;
        bool     encoder_dropout      = false;
        bool     stream_silence       = false;
        int64_t  expire_sim_ns        = 0;
        uint32_t native_fault_mask    = 0u;
        int64_t  native_expire_sim_ns = 0;
    };

    static int64_t steadyNowNs();
    BatteryDischargeConfig   buildBatteryConfig() const;
    StandstillHoldConfig     buildHoldConfig() const;
    WheelTorqueControlConfig buildTorqueControlConfig() const;
    AsyncWheelClockConfig    buildAsyncClockConfig() const;
    SporadicDropoutConfig    buildWheelDropoutConfig() const;
    void   clearHoldForceCmds(gz::sim::EntityComponentManager &ecm);
    void   clearVelocityCmds(gz::sim::EntityComponentManager &ecm);
    void   resetState(gz::sim::EntityComponentManager *ecm);
    void   onWheelCmd(const gz::msgs::Bytes &msg);
    void   onWheelFault(const gz::msgs::StringMsg &msg);
    void   onFaultVoltageSag(const gz::msgs::StringMsg &msg);
    void   onFaultEncoderDropout(const gz::msgs::StringMsg &msg);
    void   onFaultOvertempStop(const gz::msgs::StringMsg &msg);
    bool   tryHandleLiveDriveFaultPayload(const std::string &payload);
    void   onHoldCmd(const gz::msgs::StringMsg &msg);
    void   onResetMsg(const gz::msgs::Empty &msg);
    void   warnWheelCmdRefused(const std::string &detail);
    double stepAxisVelocity(double current, double target, double accel_lim, double decel_lim, double dt_s) const;
    void   publishWheelState(int64_t sim_ns, double pub_dt_s, bool enabled, uint32_t fault_mask,
                             double left_vel_rad_s, double right_vel_rad_s);
    void   publishGroundTruth(int64_t sim_ns, const gz::math::Pose3d &pose, double dt_s);

    DiffDriveFidelityConfig cfg_;

    gz::sim::Model  model_{gz::sim::kNullEntity};
    gz::sim::Entity left_joint_{gz::sim::kNullEntity};
    gz::sim::Entity right_joint_{gz::sim::kNullEntity};
    gz::sim::Entity base_link_{gz::sim::kNullEntity};

    int64_t  state_period_ns_       = 10000000;
    int64_t  last_state_ns_         = 0;
    int64_t  last_cmd_sim_ns_       = 0;
    uint32_t last_clamped_req_ms_   = 0u;
    bool     cmd_arrived_flag_      = false;
    bool     sim_paused_            = false;
    bool     last_applied_enabled_      = false;
    bool     was_active_                = false;
    bool     oversized_step_active_     = false;
    uint64_t published_state_count_     = 0u;
    uint32_t last_published_fault_mask_ = 0u;

    double ramped_left_rad_s_   = 0.0;
    double ramped_right_rad_s_  = 0.0;
    double applied_left_rad_s_  = 0.0;
    double applied_right_rad_s_ = 0.0;
    double prev_bat_left_rad_s_  = 0.0;
    double prev_bat_right_rad_s_ = 0.0;
    bool   last_hold_engaged_            = false;
    double last_hold_left_nm_            = 0.0;
    double last_hold_right_nm_           = 0.0;
    double last_torque_left_nm_          = 0.0;
    double last_torque_right_nm_         = 0.0;
    double last_published_bus_voltage_v_ = 48.0;
    bool   battery_undervoltage_         = false;

    std::mt19937                     turn_slip_rng_;
    std::normal_distribution<double> turn_slip_norm_{0.0, 1.0};
    bool                             turn_slip_ou_init_         = false;
    double                           turn_slip_ou_m_per_rad_    = 0.0;
    double                           turn_slip_total_wheel_rad_ = 0.0;

    DiffDriveEncoderModel      encoder_model_;
    GroundTruthJsonFormatter   gt_formatter_;
    BatteryDischargeModel      battery_model_;
    StandstillHoldController   standstill_hold_;
    WheelSpeedTorqueController wheel_torque_ctrl_;
    MotorCommandDelayLine      cmd_delay_line_;
    SporadicDropoutModel       wheel_dropout_;

    std::mutex      cmd_mutex_;
    CommandState    pending_cmd_;
    CommandState    active_cmd_;
    std::mutex      refusal_log_mutex_;
    SteadyRateLimiter cmd_refusal_limiter_{std::chrono::seconds(2)};
    std::atomic<uint64_t> refusal_log_count_{0u};
    std::atomic<int64_t>  last_sim_ns_atomic_{0};
    std::atomic<bool>     pending_reset_{false};
    std::atomic<bool>     explicit_hold_cmd_{false};
    std::atomic<double>   fault_voltage_sag_v_{0.0};
    std::atomic<bool>     fault_encoder_dropout_{false};
    std::atomic<bool>     fault_overtemp_stop_{false};

    std::mutex      fault_mutex_;
    WheelFaultState fault_;
    bool            pending_fault_duration_        = false;
    double          pending_fault_dur_s_           = 0.0;
    bool            pending_native_fault_duration_ = false;
    double          pending_native_fault_dur_s_    = 0.0;

    gz::transport::Node            node_;
    gz::transport::Node::Publisher state_pub_;
    gz::transport::Node::Publisher gt_pub_;
    gz::msgs::Bytes                state_msg_;
    gz::msgs::StringMsg            gt_msg_;
};

}  // namespace gazebo_sim
