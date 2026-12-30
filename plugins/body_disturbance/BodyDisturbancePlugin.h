#pragma once

// Opt-in Gazebo Jetty system plugin applying real physical external wrenches (push/shove with
// locked wheels, or stationary body lean without travel) to a robot's base_link via DART so the
// native Gazebo IMU sensor naturally measures genuine linear acceleration, angular rate, and
// rotated gravity. Zero runtime cost when idle (single atomic check, lazy velocity enable).

#include <atomic>
#include <mutex>
#include <string>

#include <gz/msgs/stringmsg.pb.h>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include "gazebo_sim_policy/BodyDisturbancePolicy.h"

namespace gazebo_sim
{

class BodyDisturbancePlugin final
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemPreUpdate,
      public gz::sim::ISystemReset
{
public:
    BodyDisturbancePlugin()           = default;
    ~BodyDisturbancePlugin() override = default;

    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &event_mgr) override;

    void PreUpdate(const gz::sim::UpdateInfo &info,
                   gz::sim::EntityComponentManager &ecm) override;

    void Reset(const gz::sim::UpdateInfo &info,
               gz::sim::EntityComponentManager &ecm) override;

private:
    void onDisturbanceMsg(const gz::msgs::StringMsg &msg);
    BodyDisturbanceInertia resolveInertia(const gz::sim::EntityComponentManager &ecm) const;

    gz::sim::Model  model_{gz::sim::kNullEntity};
    gz::sim::Entity base_link_{gz::sim::kNullEntity};
    std::string     base_link_name_{"base_link"};
    std::string     topic_{"/gazebo_sim/disturbance"};
    bool            velocity_checks_enabled_ = false;
    double          last_sim_s_              = 0.0;

    BodyDisturbanceController controller_;

    std::mutex             cmd_mtx_;
    BodyDisturbanceCommand pending_cmd_{};
    std::atomic<bool>      has_pending_{false};
    std::atomic<bool>      active_hint_{false};

    gz::transport::Node node_;
};

}  // namespace gazebo_sim
