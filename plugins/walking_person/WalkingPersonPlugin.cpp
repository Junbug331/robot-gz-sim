#include <gazebo_sim_policy/WalkingPersonTrajectory.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <locale>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Actor.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/Kinematic.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Static.hh>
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
        cfg.yield_enabled = sdf->Get<bool>("yield_enabled", cfg.yield_enabled).first;
        cfg.yield_stop_radius_m = sdf->Get<double>("yield_stop_radius_m", cfg.yield_stop_radius_m).first;
        cfg.yield_detour_offset_m = sdf->Get<double>("yield_detour_offset_m", cfg.yield_detour_offset_m).first;
        cfg.yield_robot_half_length_m =
            sdf->Get<double>("yield_robot_half_length_m", cfg.yield_robot_half_length_m).first;
        cfg.yield_robot_half_width_m =
            sdf->Get<double>("yield_robot_half_width_m", cfg.yield_robot_half_width_m).first;
        cfg.yield_wait_before_detour_s =
            sdf->Get<double>("yield_wait_before_detour_s", cfg.yield_wait_before_detour_s).first;
        cfg.yield_corridor_half_width_m =
            sdf->Get<double>("yield_corridor_half_width_m", cfg.yield_corridor_half_width_m).first;
        cfg.yield_person_radius_m = sdf->Get<double>("yield_person_radius_m", cfg.yield_person_radius_m).first;
        cfg.yield_safety_margin_m = sdf->Get<double>("yield_safety_margin_m", cfg.yield_safety_margin_m).first;
        cfg.yield_decel_mps2 = sdf->Get<double>("yield_decel_mps2", cfg.yield_decel_mps2).first;
        cfg.yield_accel_mps2 = sdf->Get<double>("yield_accel_mps2", cfg.yield_accel_mps2).first;
        cfg.yield_lateral_speed_mps =
            sdf->Get<double>("yield_lateral_speed_mps", cfg.yield_lateral_speed_mps).first;
        cfg.trigger_robot_within_m = sdf->Get<double>("trigger_robot_within_m", cfg.trigger_robot_within_m).first;
        cfg.trigger_robot_min_abs_yaw_rate_rad_s =
            sdf->Get<double>("trigger_robot_min_abs_yaw_rate_rad_s", cfg.trigger_robot_min_abs_yaw_rate_rad_s).first;
        cfg.trigger_robot_max_speed_mps =
            sdf->Get<double>("trigger_robot_max_speed_mps", cfg.trigger_robot_max_speed_mps).first;
        if (sdf->HasElement("trigger_robot_min_x_m"))
        {
            cfg.trigger_robot_min_x_m = sdf->Get<double>("trigger_robot_min_x_m", cfg.trigger_robot_min_x_m).first;
        }
        if (sdf->HasElement("trigger_robot_max_x_m"))
        {
            cfg.trigger_robot_max_x_m = sdf->Get<double>("trigger_robot_max_x_m", cfg.trigger_robot_max_x_m).first;
        }
        cfg.trigger_hold_s = sdf->Get<double>("trigger_hold_s", cfg.trigger_hold_s).first;
        const std::string yield_models_csv = sdf->Get<std::string>("yield_robot_models", "").first;
        cfg.yield_robot_models = parseYieldRobotModelNames(yield_models_csv);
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

        if (!trajectory_.configure(cfg) || !yield_controller_.configure(cfg))
        {
            spdlog::error("[Gazebo/WalkingPerson] invalid trajectory: {}", trajectory_.error());
            return;
        }
        cfg_ = cfg;
        reactive_mode_ = cfg.yield_enabled || hasWalkingPersonEventTrigger(cfg);
        if (reactive_mode_)
        {
            tracked_robot_entities_.reserve(8);
            robot_scratch_.reserve(8);
        }

        left_hip_ = model_.JointByName(ecm, sdf->Get<std::string>("left_hip_joint", "left_hip_joint").first);
        right_hip_ = model_.JointByName(ecm, sdf->Get<std::string>("right_hip_joint", "right_hip_joint").first);
        left_shoulder_ = model_.JointByName(
            ecm, sdf->Get<std::string>("left_shoulder_joint", "left_shoulder_joint").first);
        right_shoulder_ = model_.JointByName(
            ecm, sdf->Get<std::string>("right_shoulder_joint", "right_shoulder_joint").first);

        model_links_ = model_.Links(ecm);
        model_name_ = model_.Name(ecm);
        sync_paired_actor_ = sdf->Get<bool>("sync_paired_actor", true).first;
        actor_name_ = sdf->Get<std::string>("actor_name", model_name_ + "_actor").first;
        actor_z_offset_m_ = sdf->Get<double>("actor_z_offset_m", 0.900).first;
        if (!std::isfinite(actor_z_offset_m_)) actor_z_offset_m_ = 0.900;
        actor_walk_anim_ = sdf->Get<std::string>("actor_walk_anim", "walk").first;
        actor_stand_anim_ = sdf->Get<std::string>("actor_stand_anim", "stand").first;
        actor_walk_period_s_ = sdf->Get<double>("actor_walk_period_s", 1.083333).first;
        if (!std::isfinite(actor_walk_period_s_) || actor_walk_period_s_ <= 0.0) actor_walk_period_s_ = 1.083333;
        actor_stand_period_s_ = sdf->Get<double>("actor_stand_period_s", 2.0).first;
        if (!std::isfinite(actor_stand_period_s_) || actor_stand_period_s_ <= 0.0) actor_stand_period_s_ = 2.0;
        actor_initial_scan_done_ = false;
        actor_resolved_ = false;
        actor_force_next_sync_ = false;
        actor_.ResetEntity(gz::sim::kNullEntity);
        world_T_actor_origin_ = gz::math::Pose3d::Zero;
        actor_walk_time_s_ = 0.0;
        actor_stand_time_s_ = 0.0;
        last_actor_anim_time_s_ = 0.0;
        last_actor_sync_sim_s_ = 0.0;
        has_last_actor_anim_ = false;
        last_actor_anim_.clear();
        publish_truth_ = sdf->Get<bool>("publish_truth", false).first;
        truth_id_ = sdf->Get<std::string>("truth_id", model_name_).first;
        if (truth_id_.empty()) truth_id_ = model_name_;
        truth_role_ = sdf->Get<std::string>("truth_role", "person").first;
        if (truth_role_.empty()) truth_role_ = "person";
        truth_topic_ = sdf->Get<std::string>("truth_topic", "/gazebo_sim/person_truth").first;
        const double truth_rate_hz = sdf->Get<double>("truth_rate_hz", 20.0).first;
        truth_period_s_ = (std::isfinite(truth_rate_hz) && truth_rate_hz > 0.0) ? (1.0 / truth_rate_hz) : 0.05;
        if (publish_truth_ && !truth_topic_.empty())
        {
            truth_pub_ = node_.Advertise<gz::msgs::StringMsg>(truth_topic_);
        }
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
        last_step_sim_s_ = 0.0;
        last_apply_sim_s_ = -phase_offset_s_;
        last_truth_pub_sim_s_ = -1.0;
        has_last_sample_ = false;
        initial_robot_scan_done_ = false;
        tracked_robot_entities_.clear();
        prev_robot_poses_.clear();
        trigger_logged_ = false;
        configured_ = true;
        const WalkingPersonSample init_sample =
            reactive_mode_ ? yield_controller_.currentSample() : trajectory_.sample(0.0);
        syncPairedActorLookup(ecm);
        applySample(init_sample, ecm, /*force=*/true);
        publishPersonTruth(init_sample, ecm, /*force=*/true);
        last_apply_sim_s_ = -phase_offset_s_;

        spdlog::info(
            "[Gazebo/WalkingPerson] configured model={} waypoints={} speed_mps={:.2f} period_s={:.2f} "
            "loop={} yield_enabled={} trigger_robot_within_m={:.2f} kinematic_toggle_topic={}",
            model_.Name(ecm),
            cfg.waypoints.size(),
            cfg.speed_mps,
            trajectory_.totalPeriodSec(),
            cfg.loop,
            cfg.yield_enabled,
            cfg.trigger_robot_within_m,
            kinematic_toggle_topic_.empty() ? "<none>" : kinematic_toggle_topic_);
    }

    void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override
    {
        if (!configured_) return;
        sim_time_s_ = 0.0;
        last_step_sim_s_ = 0.0;
        last_apply_sim_s_ = -phase_offset_s_;
        last_truth_pub_sim_s_ = -1.0;
        has_last_sample_ = false;
        initial_robot_scan_done_ = false;
        tracked_robot_entities_.clear();
        prev_robot_poses_.clear();
        trigger_logged_ = false;
        actor_walk_time_s_ = 0.0;
        actor_stand_time_s_ = 0.0;
        last_actor_anim_time_s_ = 0.0;
        last_actor_sync_sim_s_ = 0.0;
        has_last_actor_anim_ = false;
        last_actor_anim_.clear();
        actor_force_next_sync_ = actor_resolved_;
        yield_controller_.reset();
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
        const WalkingPersonSample init_sample =
            reactive_mode_ ? yield_controller_.currentSample() : trajectory_.sample(0.0);
        syncPairedActorLookup(ecm);
        applySample(init_sample, ecm, /*force=*/true);
        publishPersonTruth(init_sample, ecm, /*force=*/true);
        last_apply_sim_s_ = -phase_offset_s_;
    }

    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
    {
        if (!configured_) return;
        applyPendingKinematicToggle(ecm);
        syncPairedActorLookup(ecm);
        if (reactive_mode_)
        {
            syncTrackedRobots(ecm);
        }
        if (info.paused) return;
        const double dt_s = std::chrono::duration<double>(info.dt).count();
        if (std::isfinite(dt_s) && dt_s > 0.0)
        {
            sim_time_s_ += dt_s;
        }
        if (min_update_dt_s_ > 0.0 && has_last_sample_ && !actor_force_next_sync_ &&
            (sim_time_s_ - last_apply_sim_s_) < (min_update_dt_s_ - 1e-9))
        {
            return;
        }
        WalkingPersonSample sample{};
        if (reactive_mode_)
        {
            collectRobotObstacles(ecm);
            const double step_dt_s = sim_time_s_ - last_step_sim_s_;
            last_step_sim_s_ = sim_time_s_;
            const bool was_triggered = yield_controller_.triggered();
            sample = yield_controller_.step(step_dt_s, robot_scratch_);
            if (!was_triggered && yield_controller_.triggered() && !trigger_logged_)
            {
                trigger_logged_ = true;
                spdlog::info(
                    "[Gazebo/WalkingPerson] model={} event trigger latched at sim_time_s={:.3f} robots={}",
                    model_name_, sim_time_s_, robot_scratch_.size());
            }
        }
        else
        {
            sample = trajectory_.sample(sim_time_s_);
        }
        applySample(sample, ecm, /*force=*/false);
        publishPersonTruth(sample, ecm, /*force=*/false);
    }

private:
    void tryTrackRobotModel(gz::sim::Entity model_ent,
                            const std::string &model_name,
                            const gz::sim::EntityComponentManager &ecm)
    {
        if (model_ent == model_.Entity() || model_ent == gz::sim::kNullEntity) return;
        if (const auto *st = ecm.Component<gz::sim::components::Static>(model_ent); st && st->Data())
        {
            return;
        }
        if (!matchesYieldRobotModelName(model_name, cfg_.yield_robot_models)) return;
        if (std::find(tracked_robot_entities_.begin(), tracked_robot_entities_.end(), model_ent) ==
            tracked_robot_entities_.end())
        {
            tracked_robot_entities_.push_back(model_ent);
        }
    }

    void syncTrackedRobots(const gz::sim::EntityComponentManager &ecm)
    {
        if (!initial_robot_scan_done_)
        {
            initial_robot_scan_done_ = true;
            ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
                [this, &ecm](const gz::sim::Entity &ent,
                             const gz::sim::components::Model *,
                             const gz::sim::components::Name *name_comp) {
                    if (name_comp)
                    {
                        tryTrackRobotModel(ent, name_comp->Data(), ecm);
                    }
                    return true;
                });
        }
        else
        {
            ecm.EachNew<gz::sim::components::Model, gz::sim::components::Name>(
                [this, &ecm](const gz::sim::Entity &ent,
                             const gz::sim::components::Model *,
                             const gz::sim::components::Name *name_comp) {
                    if (name_comp)
                    {
                        tryTrackRobotModel(ent, name_comp->Data(), ecm);
                    }
                    return true;
                });
        }

        ecm.EachRemoved<gz::sim::components::Model>(
            [this](const gz::sim::Entity &ent, const gz::sim::components::Model *) {
                tracked_robot_entities_.erase(
                    std::remove(tracked_robot_entities_.begin(), tracked_robot_entities_.end(), ent),
                    tracked_robot_entities_.end());
                prev_robot_poses_.erase(ent);
                return true;
            });
    }

    void collectRobotObstacles(const gz::sim::EntityComponentManager &ecm)
    {
        constexpr double kTwoPi = 6.28318530717958647692;
        robot_scratch_.clear();
        for (const auto robot_ent : tracked_robot_entities_)
        {
            const gz::math::Pose3d world_T_robot = gz::sim::worldPose(robot_ent, ecm);
            RobotObstacle2D obs{};
            obs.world_t_robot_x_m = world_T_robot.Pos().X();
            obs.world_t_robot_y_m = world_T_robot.Pos().Y();
            obs.world_yaw_robot_rad = world_T_robot.Rot().Yaw();
            obs.half_length_m = cfg_.yield_robot_half_length_m;
            obs.half_width_m = cfg_.yield_robot_half_width_m;
            if (isRobotObstacleValid(obs))
            {
                const auto prev_it = prev_robot_poses_.find(robot_ent);
                if (prev_it != prev_robot_poses_.end())
                {
                    const double dt_s = sim_time_s_ - prev_it->second.sim_time_s;
                    if (dt_s > 1e-4)
                    {
                        obs.world_vx_mps = (obs.world_t_robot_x_m - prev_it->second.world_t_robot_x_m) / dt_s;
                        obs.world_vy_mps = (obs.world_t_robot_y_m - prev_it->second.world_t_robot_y_m) / dt_s;
                        obs.world_yaw_rate_rad_s =
                            std::remainder(obs.world_yaw_robot_rad - prev_it->second.world_yaw_robot_rad, kTwoPi) /
                            dt_s;
                    }
                }
                prev_robot_poses_[robot_ent] = PrevRobotPose{
                    obs.world_t_robot_x_m, obs.world_t_robot_y_m, obs.world_yaw_robot_rad, sim_time_s_};
                robot_scratch_.push_back(obs);
            }
        }
    }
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
    void syncPairedActorLookup(const gz::sim::EntityComponentManager &ecm)
    {
        if (!sync_paired_actor_ || actor_name_.empty() || actor_resolved_) return;
        auto tryBind = [this, &ecm](const gz::sim::Entity &ent,
                                    const gz::sim::components::Actor *,
                                    const gz::sim::components::Name *name_comp) {
            if (!name_comp || name_comp->Data() != actor_name_) return true;
            gz::sim::Actor candidate(ent);
            if (!candidate.Valid(ecm)) return true;
            actor_ = candidate;
            world_T_actor_origin_ = actor_.Pose(ecm).value_or(gz::math::Pose3d::Zero);
            actor_resolved_ = true;
            actor_force_next_sync_ = true;
            spdlog::info("[Gazebo/WalkingPerson] model={} paired actor='{}' bound for exact TrajectoryPose sync "
                         "(z_offset_m={:.3f})",
                         model_name_, actor_name_, actor_z_offset_m_);
            return false;
        };
        if (!actor_initial_scan_done_)
        {
            actor_initial_scan_done_ = true;
            ecm.Each<gz::sim::components::Actor, gz::sim::components::Name>(tryBind);
        }
        else
        {
            ecm.EachNew<gz::sim::components::Actor, gz::sim::components::Name>(tryBind);
        }
    }

    void applyActorSync(const WalkingPersonSample &s, gz::sim::EntityComponentManager &ecm, bool force)
    {
        if (!actor_resolved_ || !actor_.Valid(ecm)) return;
        if (!std::isfinite(s.x_m) || !std::isfinite(s.y_m) ||
            !std::isfinite(s.z_m) || !std::isfinite(s.yaw_rad))
        {
            return;
        }
        const bool do_force = force || actor_force_next_sync_;
        actor_force_next_sync_ = false;
        const double anim_dt_s = std::max(0.0, sim_time_s_ - last_actor_sync_sim_s_);
        last_actor_sync_sim_s_ = sim_time_s_;
        if (!s.paused)
        {
            actor_walk_time_s_ += anim_dt_s;
        }
        const auto anim_state = computeActorAnimState(
            s.paused, actor_walk_time_s_, actor_stand_time_s_, actor_walk_period_s_, actor_stand_period_s_);
        const std::string &desired_anim = anim_state.use_walk_anim ? actor_walk_anim_ : actor_stand_anim_;
        const gz::math::Pose3d world_T_actor(s.x_m, s.y_m, s.z_m + actor_z_offset_m_, 0.0, 0.0, s.yaw_rad);
        const gz::math::Pose3d actor_origin_T_actor = world_T_actor_origin_.Inverse() * world_T_actor;
        actor_.SetTrajectoryPose(ecm, actor_origin_T_actor);
        const bool anim_changed = !has_last_actor_anim_ || desired_anim != last_actor_anim_;
        if (do_force || anim_changed)
        {
            actor_.SetAnimationName(ecm, desired_anim);
            last_actor_anim_ = desired_anim;
            has_last_actor_anim_ = true;
        }
        if (do_force || anim_changed || !s.paused)
        {
            actor_.SetAnimationTime(
                ecm,
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(anim_state.anim_time_s)));
            last_actor_anim_time_s_ = anim_state.anim_time_s;
        }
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
                if (actor_force_next_sync_)
                {
                    applyActorSync(s, ecm, /*force=*/true);
                }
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
        applyActorSync(s, ecm, force);
    }

    void publishPersonTruth(const WalkingPersonSample &s,
                            const gz::sim::EntityComponentManager &ecm,
                            bool force)
    {
        if (!publish_truth_ || !truth_pub_) return;
        if (!force && last_truth_pub_sim_s_ >= 0.0 &&
            (sim_time_s_ - last_truth_pub_sim_s_) < (truth_period_s_ - 1e-9))
        {
            return;
        }
        last_truth_pub_sim_s_ = sim_time_s_;
        const int64_t sim_ns = static_cast<int64_t>(std::llround(sim_time_s_ * 1e9));
        const double world_vx_mps = s.paused ? 0.0 : (s.speed_mps * std::cos(s.yaw_rad));
        const double world_vy_mps = s.paused ? 0.0 : (s.speed_mps * std::sin(s.yaw_rad));
        std::ostringstream oss;
        oss.imbue(std::locale::classic());
        oss << std::fixed << std::setprecision(4)
            << "{\"sim_time_ns\":" << sim_ns
            << ",\"id\":\"" << truth_id_
            << "\",\"model\":\"" << model_name_
            << "\",\"role\":\"" << truth_role_
            << "\",\"x\":" << s.x_m
            << ",\"y\":" << s.y_m
            << ",\"z\":" << s.z_m
            << ",\"yaw\":" << s.yaw_rad
            << ",\"vx\":" << world_vx_mps
            << ",\"vy\":" << world_vy_mps
            << ",\"speed_mps\":" << (s.paused ? 0.0 : s.speed_mps)
            << ",\"paused\":" << (s.paused ? "true" : "false")
            << ",\"actor_synced\":" << (actor_resolved_ ? "true" : "false");
        if (actor_resolved_ && actor_.Valid(ecm))
        {
            const gz::math::Pose3d world_T_actor_cmd(
                s.x_m, s.y_m, s.z_m + actor_z_offset_m_, 0.0, 0.0, s.yaw_rad);
            oss << ",\"actor_x\":" << world_T_actor_cmd.Pos().X()
                << ",\"actor_y\":" << world_T_actor_cmd.Pos().Y()
                << ",\"actor_z\":" << world_T_actor_cmd.Pos().Z()
                << ",\"actor_yaw\":" << world_T_actor_cmd.Rot().Yaw()
                << ",\"actor_anim\":\"" << last_actor_anim_
                << "\",\"actor_anim_time_s\":" << last_actor_anim_time_s_;
            if (const auto actor_world = actor_.WorldPose(ecm); actor_world.has_value())
            {
                oss << ",\"actor_world_x\":" << actor_world->Pos().X()
                    << ",\"actor_world_y\":" << actor_world->Pos().Y()
                    << ",\"actor_world_z\":" << actor_world->Pos().Z()
                    << ",\"actor_world_yaw\":" << actor_world->Rot().Yaw();
            }
        }
        oss << '}';
        gz::msgs::StringMsg msg;
        msg.set_data(oss.str());
        truth_pub_.Publish(msg);
    }

    gz::sim::Model model_{gz::sim::kNullEntity};
    std::string model_name_;
    bool sync_paired_actor_ = true;
    std::string actor_name_;
    double actor_z_offset_m_ = 0.900;
    std::string actor_walk_anim_{"walk"};
    std::string actor_stand_anim_{"stand"};
    double actor_walk_period_s_ = 1.083333;
    double actor_stand_period_s_ = 2.0;
    bool actor_initial_scan_done_ = false;
    bool actor_resolved_ = false;
    bool actor_force_next_sync_ = false;
    gz::sim::Actor actor_{gz::sim::kNullEntity};
    gz::math::Pose3d world_T_actor_origin_{gz::math::Pose3d::Zero};
    double actor_walk_time_s_ = 0.0;
    double actor_stand_time_s_ = 0.0;
    double last_actor_anim_time_s_ = 0.0;
    double last_actor_sync_sim_s_ = 0.0;
    bool has_last_actor_anim_ = false;
    std::string last_actor_anim_;
    bool publish_truth_ = false;
    std::string truth_id_;
    std::string truth_role_{"person"};
    std::string truth_topic_{"/gazebo_sim/person_truth"};
    double truth_period_s_ = 0.05;
    double last_truth_pub_sim_s_ = -1.0;
    gz::transport::Node::Publisher truth_pub_;
    gz::sim::Entity left_hip_{gz::sim::kNullEntity};
    gz::sim::Entity right_hip_{gz::sim::kNullEntity};
    gz::sim::Entity left_shoulder_{gz::sim::kNullEntity};
    gz::sim::Entity right_shoulder_{gz::sim::kNullEntity};
    WalkingPersonConfig cfg_{};
    WalkingPersonTrajectory trajectory_{};
    WalkingPersonYieldController yield_controller_{};
    struct PrevRobotPose
    {
        double world_t_robot_x_m = 0.0;
        double world_t_robot_y_m = 0.0;
        double world_yaw_robot_rad = 0.0;
        double sim_time_s = 0.0;
    };

    bool reactive_mode_ = false;
    bool initial_robot_scan_done_ = false;
    bool trigger_logged_ = false;
    std::vector<gz::sim::Entity> tracked_robot_entities_;
    std::unordered_map<gz::sim::Entity, PrevRobotPose> prev_robot_poses_;
    std::vector<RobotObstacle2D> robot_scratch_;
    double sim_time_s_ = 0.0;
    double last_step_sim_s_ = 0.0;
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
