#include "gazebo_sim_policy/CasterCantTorque.h"

#include <cmath>
#include <string>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/ChildLinkName.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/Element.hh>

namespace gazebo_sim
{

class CasterCantTorquePlugin final
    : public gz::sim::System
    , public gz::sim::ISystemConfigure
    , public gz::sim::ISystemPreUpdate
{
public:
    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &) override
    {
        model_ = gz::sim::Model(entity);
        if (!model_.Valid(ecm) || !sdf)
            return;

        constexpr double kDegToRad = M_PI / 180.0;
        if (sdf->HasElement("caster"))
        {
            for (auto elem = sdf->FindElement("caster"); elem; elem = elem->GetNextElement("caster"))
            {
                const std::string joint_name = elem->Get<std::string>("joint", "").first;
                if (joint_name.empty())
                    continue;
                const gz::sim::Entity joint_ent = model_.JointByName(ecm, joint_name);
                if (joint_ent == gz::sim::kNullEntity)
                    continue;

                double initial_yaw_rad = 0.0;
                if (const auto *child_name = ecm.Component<gz::sim::components::ChildLinkName>(joint_ent))
                {
                    const gz::sim::Entity child_ent = model_.LinkByName(ecm, child_name->Data());
                    if (child_ent != gz::sim::kNullEntity)
                    {
                        if (const auto *pose = ecm.Component<gz::sim::components::Pose>(child_ent))
                            initial_yaw_rad = pose->Data().Rot().Yaw();
                    }
                }

                // In rolltainer_real_rack_sdf.py the caster wheel trails along -X of caster_i_swivel,
                // so trailing-arm direction in rack frame at q=0 is initial_yaw_rad + pi.
                Entry entry;
                entry.joint                  = joint_ent;
                entry.spec.ml_kgm            = elem->Get<double>("ml_kgm", 0.03375).first;
                entry.spec.tilt_rad          = elem->Get<double>("tilt_deg", 0.0).first * kDegToRad;
                entry.spec.dir_rad           = elem->Get<double>("dir_deg", 0.0).first * kDegToRad;
                entry.spec.initial_trail_rad = initial_yaw_rad + M_PI;

                if (!ecm.Component<gz::sim::components::JointPosition>(joint_ent))
                    ecm.CreateComponent(joint_ent, gz::sim::components::JointPosition({0.0}));
                entries_.push_back(entry);
            }
        }
    }

    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
    {
        if (info.paused || entries_.empty())
            return;
        for (const auto &entry : entries_)
        {
            const auto *pos = ecm.Component<gz::sim::components::JointPosition>(entry.joint);
            if (!pos || pos->Data().empty())
                continue;
            const double tau = policy::computeCasterCantTorqueNm(entry.spec, pos->Data()[0]);
            if (auto *cmd = ecm.Component<gz::sim::components::JointForceCmd>(entry.joint))
            {
                if (cmd->Data().empty())
                    cmd->Data().push_back(tau);
                else
                    cmd->Data()[0] += tau;
            }
            else
            {
                ecm.CreateComponent(entry.joint, gz::sim::components::JointForceCmd({tau}));
            }
        }
    }

private:
    struct Entry
    {
        gz::sim::Entity        joint{gz::sim::kNullEntity};
        policy::CasterCantSpec spec{};
    };

    gz::sim::Model     model_{gz::sim::kNullEntity};
    std::vector<Entry> entries_;
};

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::CasterCantTorquePlugin,
              gz::sim::System,
              gazebo_sim::CasterCantTorquePlugin::ISystemConfigure,
              gazebo_sim::CasterCantTorquePlugin::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::CasterCantTorquePlugin, "gazebo_sim::CasterCantTorquePlugin")
