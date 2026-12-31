#pragma once

// Gazebo Harmonic System plugin driving a 6-axis manipulator via synchronized trapezoidal
// velocity control over /gazebo_sim/arm_cmd and publishing 50 Hz state on /gazebo_sim/arm_state.

#include "ArmSelfCollisionGuard.h"
#include "gazebo_sim_policy/ArmJointTorqueController.h"
#include "gazebo_sim_policy/ArmKinematicsAndEncoderModel.h"
#include "gazebo_sim_policy/ArmTrajectoryController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include <gz/msgs/bytes.pb.h>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace gazebo_sim
{

class Gzs1ArmPlugin final : public gz::sim::System,
                            public gz::sim::ISystemConfigure,
                            public gz::sim::ISystemPreUpdate,
                            public gz::sim::ISystemPostUpdate,
                            public gz::sim::ISystemReset
{
public:
    void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &event_mgr) override;
    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;
    void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) override;
    void Reset(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;

private:
    void           onArmCmd(const gz::msgs::Bytes &msg);
    static int64_t steadyNowNs();

    gz::sim::Model               model_{gz::sim::kNullEntity};
    std::string                  model_id_     = "arm";
    std::string                  cmd_topic_    = "/gazebo_sim/arm_cmd";
    std::string                  state_topic_  = "/gazebo_sim/arm_state";
    double                       state_rate_hz_ = 50.0;
    int64_t                      state_period_ns_ = 20000000LL;
    int64_t                      next_state_sim_ns_ = 0;
    int64_t                      last_sim_ns_       = 0;
    bool                         configured_   = false;
    std::vector<gz::sim::Entity> joints_;
    ArmControllerConfig          cfg_;
    ArmTrajectoryController      controller_;
    bool                         use_torque_control_      = false;
    bool                         freewheel_when_disabled_ = false;
    bool                         prev_freewheel_          = false;
    bool                         prev_safety_stop_        = false;
    ArmJointTorqueConfig         torque_cfg_{};
    ArmJointTorqueController     torque_ctrl_{};
    std::vector<double>          last_effort_nm_;
    ArmJointSensorConfig         sensor_cfg_;
    ArmJointSensorModel          sensor_model_{};
    uint32_t                     rng_seed_ = 0u;
    std::vector<double>          joint_zero_offset_rad_;
    bool                         has_joint_zero_offset_        = false;
    bool                         enable_self_collision_guard_  = false;
    bool                         self_collision_protective_stop_ = false;
    ArmSelfCollisionGuard        self_collision_guard_{};

    std::mutex                      cmd_mutex_;
    bool                            sim_paused_ = false;
    bool                            use_sim_time_clock_ = false;
    bool                            lockstep_preserve_cmd_on_pause_ = false;
    std::atomic<int64_t>            last_sim_ns_atomic_{0};
    std::deque<PluginArmCmdPacket>  pending_cmds_;

    gz::transport::Node            node_;
    gz::transport::Node::Publisher state_pub_;
};

}  // namespace gazebo_sim
