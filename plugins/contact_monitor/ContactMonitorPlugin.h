#pragma once

// Lightweight world-level Gazebo Jetty contact telemetry system.
// Attaches gz::sim::components::ContactSensorData ONLY to non-static, non-ground-rolling
// collision bodies (chassis, rear_box, deck, front_module, handle, arm, bumper, rolltainer
// frames; excluding wheel/caster rolling treads and ground planes) so normal driving has
// near-zero overhead, and publishes both gz.msgs.Contacts on /world/<world>/physics/contacts
// and compact JSON gz.msgs.StringMsg on /gazebo_sim/contacts.

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/sim/Entity.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include "gazebo_sim_policy/ContactMonitorPolicy.h"

namespace gazebo_sim
{

class ContactMonitorPlugin final
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemPreUpdate,
      public gz::sim::ISystemPostUpdate,
      public gz::sim::ISystemReset
{
public:
    ContactMonitorPlugin()           = default;
    ~ContactMonitorPlugin() override = default;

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

private:
    struct TrackedCollision
    {
        std::string     scoped_name;
        gz::sim::Entity top_model_entity{gz::sim::kNullEntity};
    };

    static gz::sim::Entity findTopLevelModel(gz::sim::Entity entity,
                                             const gz::sim::EntityComponentManager &ecm);
    static bool            isStaticModel(gz::sim::Entity model_entity,
                                         const gz::sim::EntityComponentManager &ecm);
    static double          extractContactForceN(const gz::msgs::Contact &c, bool is_body1) noexcept;
    void                   tryTrackCollision(gz::sim::Entity col_entity,
                                             gz::sim::EntityComponentManager &ecm);
    void                   syncWheelCasterSensorData(gz::sim::EntityComponentManager &ecm);
    std::string            resolveCollisionName(gz::sim::Entity col_entity,
                                                const std::string &fallback_name,
                                                const gz::sim::EntityComponentManager &ecm);
    void                   resetTelemetryState();

    std::string world_name_{"default"};
    std::string world_contacts_topic_;
    std::string json_contacts_topic_{"/gazebo_sim/contacts"};
    std::string wheel_caster_json_topic_{"/gazebo_sim/wheel_caster_contacts"};
    double      publish_rate_hz_{50.0};
    int64_t     publish_period_ns_{20000000LL};
    double      heartbeat_rate_hz_{2.0};
    int64_t     heartbeat_period_ns_{500000000LL};
    std::size_t max_json_contacts_{kDefaultMaxContactsPerJson};

    bool                                                       initial_scan_done_{false};
    bool                                                       wc_sensor_data_attached_{false};
    std::unordered_map<gz::sim::Entity, TrackedCollision>      tracked_collisions_;
    std::unordered_map<gz::sim::Entity, TrackedCollision>      tracked_load_collisions_;
    std::unordered_map<gz::sim::Entity, TrackedCollision>      tracked_wheel_caster_collisions_;
    std::unordered_set<gz::sim::Entity>                        wc_owned_sensor_data_;
    std::unordered_map<gz::sim::Entity, std::string>           name_cache_;
    std::unordered_map<gz::sim::Entity, gz::sim::Entity>       top_model_cache_;

    uint64_t                    contact_seq_{0u};
    uint64_t                    body_hb_seq_{0u};
    int64_t                     body_last_hb_sim_ns_{-1};
    int64_t                     last_sim_ns_{0};
    int64_t                     last_pub_sim_ns_{-1};
    bool                        had_contacts_{false};
    std::vector<ContactPairKey> prev_active_pairs_;
    std::vector<ContactPairKey> cur_active_pairs_;
    std::vector<ContactEventRecord> records_scratch_;

    uint64_t                    wc_contact_seq_{0u};
    uint64_t                    wc_hb_seq_{0u};
    int64_t                     wc_last_hb_sim_ns_{-1};
    int64_t                     wc_last_pub_sim_ns_{-1};
    bool                        wc_had_contacts_{false};
    std::vector<ContactPairKey> wc_prev_active_pairs_;
    std::vector<ContactPairKey> wc_cur_active_pairs_;
    std::vector<ContactEventRecord> wc_records_scratch_;
    gz::msgs::StringMsg         contacts_json_msg_;
    gz::msgs::StringMsg         wc_json_msg_;

    gz::transport::Node            node_;
    gz::transport::Node::Publisher world_contacts_pub_;
    gz::transport::Node::Publisher json_contacts_pub_;
    gz::transport::Node::Publisher wheel_caster_json_pub_;
};

}  // namespace gazebo_sim
