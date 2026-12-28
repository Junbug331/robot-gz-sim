#pragma once

// Gazebo Jetty / Harmonic System plugin driving a 1-DOF revolute jaw or symmetric 2-finger
// parallel prismatic gripper via effort-clamped JointForceCmd over /gazebo_sim/gripper_cmd
// and publishing 50 Hz state on /gazebo_sim/gripper_state.

#include "gazebo_sim_policy/GripperForceController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

#include <gz/msgs/bytes.pb.h>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace gazebo_sim
{

class Gzs1GripperPlugin final : public gz::sim::System,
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
    void           onGripperCmd(const gz::msgs::Bytes &msg);
    static int64_t steadyNowNs();

    gz::sim::Model  model_{gz::sim::kNullEntity};
    std::string     cmd_topic_       = "/gazebo_sim/gripper_cmd";
    std::string     state_topic_     = "/gazebo_sim/gripper_state";
    double          state_rate_hz_   = 50.0;
    int64_t         state_period_ns_ = 20000000LL;
    int64_t         next_state_sim_ns_ = 0;
    int64_t         last_sim_ns_       = 0;
    bool            configured_      = false;

    gz::sim::Entity primary_joint_{gz::sim::kNullEntity};
    gz::sim::Entity mimic_joint_{gz::sim::kNullEntity};

    GripperControllerConfig cfg_;
    GripperForceController  controller_;
    GripperStepOutput       last_out_;

    std::mutex                         cmd_mutex_;
    bool                               sim_paused_ = false;
    bool                               use_sim_time_clock_ = false;
    bool                               lockstep_preserve_cmd_on_pause_ = false;
    std::atomic<int64_t>               last_sim_ns_atomic_{0};
    std::deque<PluginGripperCmdPacket> pending_cmds_;

    gz::transport::Node            node_;
    gz::transport::Node::Publisher state_pub_;
};

}  // namespace gazebo_sim
