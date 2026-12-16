#include <gazebo_sim_policy/WalkingPersonTrajectory.h>

#include <chrono>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/Kinematic.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>
#include <spdlog/spdlog.h>

namespace gazebo_sim
{
namespace
{

bool collectWaypointsFromElement(const sdf::ElementPtr &parent, std::vector<WalkingWaypoint2D> &out)
{
    for (auto wp_el = parent->FindElement("waypoint"); wp_el; wp_el = wp_el->GetNextElement("waypoint"))
    {
        WalkingWaypoint2D wp{};
        const std::string raw = wp_el->Get<std::string>();
        if (!parseWalkingWaypointLine(raw, wp))
        {
            spdlog::error("[Gazebo/WalkingPerson] invalid <waypoint> '{}'", raw);
            return false;
        }
        out.push_back(wp);
    }
    return true;
}

}  // namespace

class WalkingPersonPlugin final : public gz::sim::System,
                                  public gz::sim::ISystemConfigure,
                                  public gz::sim::ISystemPreUpdate,
                                  public gz::sim::ISystemReset
{
public:
    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &) override
    {
        model_ = gz::sim::Model(entity);
        if (!model_.Valid(ecm))
        {
            spdlog::error("[Gazebo/WalkingPerson] plugin must be attached to a <model>");
            return;
        }

        WalkingPersonConfig cfg{};
        cfg.speed_mps = sdf->Get<double>("speed_mps", cfg.speed_mps).first;
        cfg.stride_length_m = sdf->Get<double>("stride_length_m", cfg.stride_length_m).first;
        cfg.max_leg_swing_rad = sdf->Get<double>("max_leg_swing_rad", cfg.max_leg_swing_rad).first;
        cfg.max_arm_swing_rad = sdf->Get<double>("max_arm_swing_rad", cfg.max_arm_swing_rad).first;
        cfg.gait_taper_m = sdf->Get<double>("gait_taper_m", cfg.gait_taper_m).first;
        cfg.z_m = sdf->Get<double>("z_m", cfg.z_m).first;
        cfg.loop = sdf->Get<bool>("loop", cfg.loop).first;
        update_rate_hz_ = sdf->Get<double>("update_rate_hz", update_rate_hz_).first;
        if (!std::isfinite(update_rate_hz_) || update_rate_hz_ < 0.0) update_rate_hz_ = 50.0;
        min_update_dt_s_ = update_rate_hz_ > 0.0 ? (1.0 / update_rate_hz_) : 0.0;
        // Spread multi-worker kinematic updates evenly across the update period to avoid
        // synchronous DART skeleton-reset spikes when many workers share one world.
        uint32_t name_hash = 2166136261u;
        for (unsigned char c : model_.Name(ecm))
        {
            name_hash ^= c;
            name_hash *= 16777619u;
        }
        phase_offset_s_ = min_update_dt_s_ > 0.0
                              ? (static_cast<double>(name_hash % 10u) * 0.1 * min_update_dt_s_)
                              : 0.0;

        auto sdf_mut = std::const_pointer_cast<sdf::Element>(sdf);
        if (auto wps_el = sdf_mut->FindElement("waypoints"))
        {
            if (!collectWaypointsFromElement(wps_el, cfg.waypoints))
            {
                return;
            }
        }
        if (!collectWaypointsFromElement(sdf_mut, cfg.waypoints))
        {
            return;
        }

        if (!trajectory_.configure(cfg))
        {
            spdlog::error("[Gazebo/WalkingPerson] invalid trajectory: {}", trajectory_.error());
            return;
        }

        left_hip_ = model_.JointByName(ecm, sdf->Get<std::string>("left_hip_joint", "left_hip_joint").first);
        right_hip_ = model_.JointByName(ecm, sdf->Get<std::string>("right_hip_joint", "right_hip_joint").first);
        left_shoulder_ = model_.JointByName(
            ecm, sdf->Get<std::string>("left_shoulder_joint", "left_shoulder_joint").first);
        right_shoulder_ = model_.JointByName(
            ecm, sdf->Get<std::string>("right_shoulder_joint", "right_shoulder_joint").first);

        model_links_ = model_.Links(ecm);
        kinematic_toggle_topic_ = sdf->Get<std::string>("kinematic_toggle_topic", "").first;
        if (!kinematic_toggle_topic_.empty())
        {
            if (!model_links_.empty())
            {
                const auto initial = gz::sim::Link(model_links_.front()).Kinematic(ecm);
                initial_kinematic_ = initial.value_or(true);
            }
            node_.Subscribe(kinematic_toggle_topic_, &WalkingPersonPlugin::onKinematicToggle, this);
        }

        sim_time_s_ = 0.0;
        last_apply_sim_s_ = -phase_offset_s_;
        has_last_sample_ = false;
        configured_ = true;
        applySample(trajectory_.sample(0.0), ecm, /*force=*/true);
        last_apply_sim_s_ = -phase_offset_s_;

        spdlog::info("[Gazebo/WalkingPerson] configured model={} waypoints={} speed_mps={:.2f} period_s={:.2f} loop={} kinematic_toggle_topic={}",
                     model_.Name(ecm),
                     cfg.waypoints.size(),
                     cfg.speed_mps,
                     trajectory_.totalPeriodSec(),
                     cfg.loop,
                     kinematic_toggle_topic_.empty() ? "<none>" : kinematic_toggle_topic_);
    }

    void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override
    {
        if (!configured_) return;
        sim_time_s_ = 0.0;
        last_apply_sim_s_ = -phase_offset_s_;
        has_last_sample_ = false;
        {
            std::lock_guard<std::mutex> lock(toggle_mutex_);
            has_pending_kinematic_ = false;
        }
        if (kinematic_toggled_ && !model_links_.empty())
        {
            for (const auto link_ent : model_links_)
            {
                gz::sim::Link(link_ent).SetKinematic(ecm, initial_kinematic_);
            }
            kinematic_toggled_ = false;
        }
        applySample(trajectory_.sample(0.0), ecm, /*force=*/true);
        last_apply_sim_s_ = -phase_offset_s_;
    }

    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
    {
        if (!configured_) return;
        applyPendingKinematicToggle(ecm);
        if (info.paused) return;
        const double dt_s = std::chrono::duration<double>(info.dt).count();
        if (std::isfinite(dt_s) && dt_s > 0.0)
        {
            sim_time_s_ += dt_s;
        }
        if (min_update_dt_s_ > 0.0 && has_last_sample_ &&
            (sim_time_s_ - last_apply_sim_s_) < (min_update_dt_s_ - 1e-9))
        {
            return;
        }
        applySample(trajectory_.sample(sim_time_s_), ecm, /*force=*/false);
    }

private:
    void onKinematicToggle(const gz::msgs::Boolean &msg)
    {
        std::lock_guard<std::mutex> lock(toggle_mutex_);
        pending_kinematic_ = msg.data();
        has_pending_kinematic_ = true;
    }

    void applyPendingKinematicToggle(gz::sim::EntityComponentManager &ecm)
    {
        bool desired = true;
        {
            std::lock_guard<std::mutex> lock(toggle_mutex_);
            if (!has_pending_kinematic_) return;
            desired = pending_kinematic_;
            has_pending_kinematic_ = false;
        }
        for (const auto link_ent : model_links_)
        {
            gz::sim::Link(link_ent).SetKinematic(ecm, desired);
        }
        kinematic_toggled_ = (desired != initial_kinematic_);
        spdlog::info("[Gazebo/WalkingPerson] model={} SetKinematic({}) on {} links",
                     model_.Name(ecm), desired, model_links_.size());
    }
    void applySample(const WalkingPersonSample &s, gz::sim::EntityComponentManager &ecm, bool force)
    {
        last_apply_sim_s_ = sim_time_s_;
        bool drifted = false;
        if (!force && has_last_sample_ && walkingPersonSampleMatches(s, last_sample_))
        {
            const gz::math::Pose3d world_T_person = gz::sim::worldPose(model_.Entity(), ecm);
            drifted = walkingPersonPoseDrifted(
                s,
                world_T_person.Pos().X(),
                world_T_person.Pos().Y(),
                world_T_person.Pos().Z(),
                world_T_person.Rot().Yaw());
            if (!drifted)
            {
                return;
            }
        }
        last_sample_ = s;
        has_last_sample_ = true;
        const gz::math::Pose3d world_T_cmd(s.x_m, s.y_m, s.z_m, 0.0, 0.0, s.yaw_rad);
        model_.SetWorldPoseCmd(ecm, world_T_cmd);
        if (drifted)
        {
            for (const auto link_ent : model_links_)
            {
                gz::sim::Link link(link_ent);
                link.SetLinearVelocity(ecm, gz::math::Vector3d::Zero);
                link.SetAngularVelocity(ecm, gz::math::Vector3d::Zero);
            }
        }
        if (left_hip_ != gz::sim::kNullEntity)
        {
            ecm.SetComponentData<gz::sim::components::JointPositionReset>(left_hip_, {s.left_hip_rad});
        }
        if (right_hip_ != gz::sim::kNullEntity)
        {
            ecm.SetComponentData<gz::sim::components::JointPositionReset>(right_hip_, {s.right_hip_rad});
        }
        if (left_shoulder_ != gz::sim::kNullEntity)
        {
            ecm.SetComponentData<gz::sim::components::JointPositionReset>(left_shoulder_, {s.left_shoulder_rad});
        }
        if (right_shoulder_ != gz::sim::kNullEntity)
        {
            ecm.SetComponentData<gz::sim::components::JointPositionReset>(right_shoulder_, {s.right_shoulder_rad});
        }
    }

    gz::sim::Model model_{gz::sim::kNullEntity};
    gz::sim::Entity left_hip_{gz::sim::kNullEntity};
    gz::sim::Entity right_hip_{gz::sim::kNullEntity};
    gz::sim::Entity left_shoulder_{gz::sim::kNullEntity};
    gz::sim::Entity right_shoulder_{gz::sim::kNullEntity};
    WalkingPersonTrajectory trajectory_{};
    double sim_time_s_ = 0.0;
    double update_rate_hz_ = 50.0;
    double min_update_dt_s_ = 0.02;
    double phase_offset_s_ = 0.0;
    double last_apply_sim_s_ = -1.0;
    WalkingPersonSample last_sample_{};
    bool has_last_sample_ = false;
    bool configured_ = false;
    std::string kinematic_toggle_topic_;
    std::vector<gz::sim::Entity> model_links_;
    bool initial_kinematic_ = true;
    bool kinematic_toggled_ = false;
    std::mutex toggle_mutex_;
    bool has_pending_kinematic_ = false;
    bool pending_kinematic_ = true;
    gz::transport::Node node_;
};

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::WalkingPersonPlugin,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate,
              gz::sim::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::WalkingPersonPlugin, "gazebo_sim::WalkingPersonPlugin")
