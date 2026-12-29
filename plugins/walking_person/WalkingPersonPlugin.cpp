#include "WalkingPersonPlugin.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/Kinematic.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Static.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Sphere.hh>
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

void WalkingPersonPlugin::Configure(const gz::sim::Entity &entity,
                                    const std::shared_ptr<const sdf::Element> &sdf,
                                    gz::sim::EntityComponentManager &ecm,
                                    gz::sim::EventManager &)
{
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm))
    {
        spdlog::error("[Gazebo/WalkingPerson] plugin must be attached to a <model>");
        return;
    }

    WalkingPersonConfig cfg{};
    cfg.speed_mps         = sdf->Get<double>("speed_mps", cfg.speed_mps).first;
    cfg.stride_length_m   = sdf->Get<double>("stride_length_m", cfg.stride_length_m).first;
    cfg.max_leg_swing_rad = sdf->Get<double>("max_leg_swing_rad", cfg.max_leg_swing_rad).first;
    cfg.max_arm_swing_rad = sdf->Get<double>("max_arm_swing_rad", cfg.max_arm_swing_rad).first;
    cfg.gait_taper_m      = sdf->Get<double>("gait_taper_m", cfg.gait_taper_m).first;
    cfg.z_m               = sdf->Get<double>("z_m", cfg.z_m).first;
    cfg.loop              = sdf->Get<bool>("loop", cfg.loop).first;
    cfg.corner_radius_m     = sdf->Get<double>("corner_radius_m", cfg.corner_radius_m).first;
    cfg.accel_mps2          = sdf->Get<double>("accel_mps2", cfg.accel_mps2).first;
    cfg.decel_mps2          = sdf->Get<double>("decel_mps2", cfg.decel_mps2).first;
    cfg.turn_180_duration_s = sdf->Get<double>("turn_180_duration_s", cfg.turn_180_duration_s).first;

    cfg.yield_enabled                = sdf->Get<bool>("yield_enabled", cfg.yield_enabled).first;
    cfg.stop_on_robot_ahead          = sdf->Get<bool>("stop_on_robot_ahead", cfg.stop_on_robot_ahead).first;
    cfg.stop_ahead_distance_m        = sdf->Get<double>("stop_ahead_distance_m", cfg.stop_ahead_distance_m).first;
    cfg.stop_release_hysteresis_m =
        sdf->Get<double>("stop_release_hysteresis_m", cfg.stop_release_hysteresis_m).first;
    cfg.yield_stop_radius_m          = sdf->Get<double>("yield_stop_radius_m", cfg.yield_stop_radius_m).first;
    cfg.yield_detour_offset_m        = sdf->Get<double>("yield_detour_offset_m", cfg.yield_detour_offset_m).first;
    cfg.yield_robot_half_length_m    = sdf->Get<double>("yield_robot_half_length_m", cfg.yield_robot_half_length_m).first;
    cfg.yield_robot_half_width_m     = sdf->Get<double>("yield_robot_half_width_m", cfg.yield_robot_half_width_m).first;
    cfg.yield_wait_before_detour_s   = sdf->Get<double>("yield_wait_before_detour_s", cfg.yield_wait_before_detour_s).first;
    cfg.yield_corridor_half_width_m  = sdf->Get<double>("yield_corridor_half_width_m", cfg.yield_corridor_half_width_m).first;
    cfg.yield_person_radius_m        = sdf->Get<double>("yield_person_radius_m", cfg.yield_person_radius_m).first;
    cfg.yield_safety_margin_m        = sdf->Get<double>("yield_safety_margin_m", cfg.yield_safety_margin_m).first;
    cfg.yield_decel_mps2             = sdf->Get<double>("yield_decel_mps2", cfg.yield_decel_mps2).first;
    cfg.yield_accel_mps2             = sdf->Get<double>("yield_accel_mps2", cfg.yield_accel_mps2).first;
    cfg.yield_lateral_speed_mps      = sdf->Get<double>("yield_lateral_speed_mps", cfg.yield_lateral_speed_mps).first;
    cfg.trigger_robot_within_m       = sdf->Get<double>("trigger_robot_within_m", cfg.trigger_robot_within_m).first;
    cfg.trigger_robot_min_abs_yaw_rate_rad_s =
        sdf->Get<double>("trigger_robot_min_abs_yaw_rate_rad_s", cfg.trigger_robot_min_abs_yaw_rate_rad_s).first;
    cfg.trigger_robot_max_speed_mps  = sdf->Get<double>("trigger_robot_max_speed_mps", cfg.trigger_robot_max_speed_mps).first;
    if (sdf->HasElement("trigger_robot_min_x_m"))
        cfg.trigger_robot_min_x_m = sdf->Get<double>("trigger_robot_min_x_m", cfg.trigger_robot_min_x_m).first;
    if (sdf->HasElement("trigger_robot_max_x_m"))
        cfg.trigger_robot_max_x_m = sdf->Get<double>("trigger_robot_max_x_m", cfg.trigger_robot_max_x_m).first;
    if (sdf->HasElement("trigger_robot_min_y_m"))
        cfg.trigger_robot_min_y_m = sdf->Get<double>("trigger_robot_min_y_m", cfg.trigger_robot_min_y_m).first;
    if (sdf->HasElement("trigger_robot_max_y_m"))
        cfg.trigger_robot_max_y_m = sdf->Get<double>("trigger_robot_max_y_m", cfg.trigger_robot_max_y_m).first;
    cfg.trigger_hold_s          = sdf->Get<double>("trigger_hold_s", cfg.trigger_hold_s).first;
    cfg.trigger_distance_m      = sdf->Get<double>("trigger_distance_m", cfg.trigger_distance_m).first;
    cfg.trigger_line_is_segment = sdf->Get<bool>("trigger_line_is_segment", cfg.trigger_line_is_segment).first;
    cfg.trigger_line_crossing   = sdf->Get<bool>("trigger_line_crossing", cfg.trigger_line_crossing).first;
    cfg.trigger_min_sim_s       = sdf->Get<double>("trigger_min_sim_s", cfg.trigger_min_sim_s).first;
    cfg.preserve_yaw            = sdf->Get<bool>("preserve_yaw", cfg.preserve_yaw).first;
    if (sdf->HasElement("trigger_line_side"))
    {
        std::string side_tok = sdf->Get<std::string>("trigger_line_side", "any").first;
        std::transform(side_tok.begin(), side_tok.end(), side_tok.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (side_tok == "positive" || side_tok == "left" || side_tok == "+1")
            cfg.trigger_line_cross_dir = 1;
        else if (side_tok == "negative" || side_tok == "right" || side_tok == "-1")
            cfg.trigger_line_cross_dir = -1;
        else
            cfg.trigger_line_cross_dir = 0;
    }
    if (sdf->HasElement("trigger_point_xy"))
    {
        const std::string raw = sdf->Get<std::string>("trigger_point_xy", "").first;
        if (!parsePoint2DLine(raw, cfg.trigger_point_x_m, cfg.trigger_point_y_m))
        {
            spdlog::error("[Gazebo/WalkingPerson] invalid <trigger_point_xy> '{}'", raw);
            return;
        }
        cfg.has_trigger_point = true;
    }
    if (sdf->HasElement("trigger_line_xy"))
    {
        const std::string raw = sdf->Get<std::string>("trigger_line_xy", "").first;
        if (!parseLine2DLine(raw, cfg.trigger_line_x1_m, cfg.trigger_line_y1_m,
                             cfg.trigger_line_x2_m, cfg.trigger_line_y2_m))
        {
            spdlog::error("[Gazebo/WalkingPerson] invalid <trigger_line_xy> '{}'", raw);
            return;
        }
        cfg.has_trigger_line = true;
    }
    cfg.trigger_robot_models = parseOptionalModelNameCsv(sdf->Get<std::string>("trigger_robot_model", "").first);
    const std::string raw_yield_models = sdf->Get<std::string>("yield_robot_models", "").first;
    explicit_yield_models_             = !parseOptionalModelNameCsv(raw_yield_models).empty();
    cfg.yield_robot_models             = parseYieldRobotModelNames(raw_yield_models);

    update_rate_hz_ = sdf->Get<double>("update_rate_hz", update_rate_hz_).first;
    if (!std::isfinite(update_rate_hz_) || update_rate_hz_ < 0.0) update_rate_hz_ = 50.0;
    min_update_dt_s_ = update_rate_hz_ > 0.0 ? (1.0 / update_rate_hz_) : 0.0;

    uint32_t name_hash = 2166136261u;
    for (unsigned char c : model_.Name(ecm))
    {
        name_hash ^= c;
        name_hash *= 16777619u;
    }
    phase_offset_s_ =
        min_update_dt_s_ > 0.0 ? (static_cast<double>(name_hash % 10u) * 0.1 * min_update_dt_s_) : 0.0;

    auto sdf_mut = std::const_pointer_cast<sdf::Element>(sdf);
    if (auto wps_el = sdf_mut->FindElement("waypoints"))
    {
        if (!collectWaypointsFromElement(wps_el, cfg.waypoints)) return;
    }
    if (!collectWaypointsFromElement(sdf_mut, cfg.waypoints)) return;

    if (!trajectory_.configure(cfg) || !yield_controller_.configure(cfg))
    {
        spdlog::error("[Gazebo/WalkingPerson] invalid trajectory: {}", trajectory_.error());
        return;
    }
    cfg_           = cfg;
    reactive_mode_ = cfg.yield_enabled || cfg.stop_on_robot_ahead || hasWalkingPersonEventTrigger(cfg);
    person_extents_scanned_ = false;
    if (reactive_mode_)
    {
        tracked_robot_entities_.reserve(8);
        robot_scratch_.reserve(8);
    }

    left_hip_       = model_.JointByName(ecm, sdf->Get<std::string>("left_hip_joint", "left_hip_joint").first);
    right_hip_      = model_.JointByName(ecm, sdf->Get<std::string>("right_hip_joint", "right_hip_joint").first);
    left_shoulder_  = model_.JointByName(ecm, sdf->Get<std::string>("left_shoulder_joint", "left_shoulder_joint").first);
    right_shoulder_ = model_.JointByName(ecm, sdf->Get<std::string>("right_shoulder_joint", "right_shoulder_joint").first);

    model_links_                  = model_.Links(ecm);
    model_name_                   = model_.Name(ecm);
    sync_paired_actor_            = sdf->Get<bool>("sync_paired_actor", true).first;
    actor_name_                   = sdf->Get<std::string>("actor_name", model_name_ + "_actor").first;
    actor_z_offset_m_             = sdf->Get<double>("actor_z_offset_m", 0.0).first;
    if (!std::isfinite(actor_z_offset_m_)) actor_z_offset_m_ = 0.0;
    actor_walk_anim_              = sdf->Get<std::string>("actor_walk_anim", "walk").first;
    actor_stand_anim_             = sdf->Get<std::string>("actor_stand_anim", "stand").first;
    actor_bend_anim_              = sdf->Get<std::string>("actor_bend_anim", "").first;
    actor_crouch_anim_            = sdf->Get<std::string>("actor_crouch_anim", "").first;
    actor_walk_period_s_          = sdf->Get<double>("actor_walk_period_s", 1.083333).first;
    if (!std::isfinite(actor_walk_period_s_) || actor_walk_period_s_ <= 0.0) actor_walk_period_s_ = 1.083333;
    actor_stand_period_s_         = sdf->Get<double>("actor_stand_period_s", 2.0).first;
    if (!std::isfinite(actor_stand_period_s_) || actor_stand_period_s_ <= 0.0) actor_stand_period_s_ = 2.0;
    actor_bend_period_s_          = sdf->Get<double>("actor_bend_period_s", 1.0).first;
    if (!std::isfinite(actor_bend_period_s_) || actor_bend_period_s_ <= 0.0) actor_bend_period_s_ = 1.0;
    actor_crouch_period_s_        = sdf->Get<double>("actor_crouch_period_s", 1.0).first;
    if (!std::isfinite(actor_crouch_period_s_) || actor_crouch_period_s_ <= 0.0) actor_crouch_period_s_ = 1.0;
    actor_bend_pelvis_drop_m_     = sdf->Get<double>("actor_bend_pelvis_drop_m", 0.1099).first;
    if (!std::isfinite(actor_bend_pelvis_drop_m_)) actor_bend_pelvis_drop_m_ = 0.1099;
    actor_crouch_pelvis_drop_m_   = sdf->Get<double>("actor_crouch_pelvis_drop_m", 0.4028).first;
    if (!std::isfinite(actor_crouch_pelvis_drop_m_)) actor_crouch_pelvis_drop_m_ = 0.4028;
    actor_bend_pelvis_shift_x_m_  = sdf->Get<double>("actor_bend_pelvis_shift_x_m", -0.0493).first;
    if (!std::isfinite(actor_bend_pelvis_shift_x_m_)) actor_bend_pelvis_shift_x_m_ = -0.0493;
    actor_crouch_pelvis_shift_x_m_= sdf->Get<double>("actor_crouch_pelvis_shift_x_m", -0.1336).first;
    if (!std::isfinite(actor_crouch_pelvis_shift_x_m_)) actor_crouch_pelvis_shift_x_m_ = -0.1336;
    actor_nominal_walk_speed_mps_ = sdf->Get<double>("actor_nominal_walk_speed_mps", 1.20).first;
    if (!std::isfinite(actor_nominal_walk_speed_mps_) || actor_nominal_walk_speed_mps_ < 0.0)
        actor_nominal_walk_speed_mps_ = 1.20;

    actor_initial_scan_done_ = false;
    actor_resolved_          = false;
    actor_force_next_sync_   = false;
    actor_.ResetEntity(gz::sim::kNullEntity);
    world_T_actor_origin_    = gz::math::Pose3d::Zero;
    actor_walk_time_s_       = 0.0;
    actor_stand_time_s_      = 0.0;
    last_actor_anim_time_s_  = 0.0;
    last_actor_sync_sim_s_   = 0.0;
    has_last_actor_anim_     = false;
    last_actor_anim_.clear();

    publish_truth_              = sdf->Get<bool>("publish_truth", cfg.stop_on_robot_ahead).first;
    publish_body_clearance_     = sdf->Get<bool>("publish_body_clearance", true).first;
    body_clearance_max_range_m_ = sdf->Get<double>("body_clearance_max_range_m", 0.0).first;
    if (!std::isfinite(body_clearance_max_range_m_) || body_clearance_max_range_m_ < 0.0)
        body_clearance_max_range_m_ = 0.0;
    truth_id_               = sdf->Get<std::string>("truth_id", model_name_).first;
    if (truth_id_.empty()) truth_id_ = model_name_;
    truth_role_             = sdf->Get<std::string>("truth_role", "person").first;
    if (truth_role_.empty()) truth_role_ = "person";
    truth_topic_            = sdf->Get<std::string>("truth_topic", "/gazebo_sim/person_truth").first;
    const double truth_rate_hz = sdf->Get<double>("truth_rate_hz", 50.0).first;
    truth_period_s_            = (std::isfinite(truth_rate_hz) && truth_rate_hz > 0.0) ? (1.0 / truth_rate_hz) : 0.02;
    truth_json_buf_.reserve(768u);
    if (publish_truth_ && !truth_topic_.empty())
    {
        truth_pub_ = node_.Advertise<gz::msgs::StringMsg>(truth_topic_);
    }
    if (reactive_mode_ || (publish_truth_ && publish_body_clearance_))
    {
        tracked_robot_entities_.reserve(8);
        robot_scratch_.reserve(8);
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
    trigger_arm_topic_ = sdf->Get<std::string>("trigger_arm_topic", "").first;
    if (!trigger_arm_topic_.empty())
    {
        yield_controller_.setInitialTriggerArmed(false);
        node_.Subscribe(trigger_arm_topic_, &WalkingPersonPlugin::onTriggerArm, this);
    }
    if (cfg_.preserve_yaw)
    {
        const auto init_p = gz::sim::worldPose(model_.Entity(), ecm);
        initial_yaw_rad_  = init_p.Rot().Yaw();
        has_initial_yaw_  = std::isfinite(initial_yaw_rad_);
    }

    sim_time_s_              = 0.0;
    last_step_sim_s_         = 0.0;
    last_apply_sim_s_        = -phase_offset_s_;
    last_truth_pub_sim_s_    = -1.0;
    has_last_sample_         = false;
    has_pending_truth_       = false;
    force_next_truth_        = true;
    initial_robot_scan_done_  = false;
    person_extents_scanned_   = false;
    person_colliders_scanned_ = false;
    person_colliders_.clear();
    tracked_robot_entities_.clear();
    prev_robot_poses_.clear();
    trigger_logged_    = false;
    first_step_logged_ = false;
    configured_        = true;

    const WalkingPersonSample init_sample =
        reactive_mode_ ? yield_controller_.currentSample() : trajectory_.sample(0.0);
    syncPairedActorLookup(ecm);
    applySample(init_sample, ecm, /*force=*/true);
    pending_truth_sample_ = init_sample;
    has_pending_truth_    = true;
    publishPersonTruth(init_sample, 0LL, ecm, /*force=*/true);
    last_apply_sim_s_ = -phase_offset_s_;

    spdlog::info(
        "[Gazebo/WalkingPerson] configured model={} waypoints={} speed_mps={:.2f} period_s={:.2f} "
        "corner_r={:.2f} accel={:.2f} decel={:.2f} loop={} yield={} stop_ahead={}({:.2f}m) trigger_r={:.2f} "
        "trigger_dist={:.3f} trigger_target={} rate_hz={:.1f}",
        model_name_, cfg.waypoints.size(), cfg.speed_mps, trajectory_.totalPeriodSec(),
        cfg.corner_radius_m, cfg.accel_mps2, cfg.decel_mps2, cfg.loop, cfg.yield_enabled,
        cfg.stop_on_robot_ahead, cfg.stop_ahead_distance_m,
        cfg.trigger_robot_within_m, cfg.trigger_distance_m,
        cfg.has_trigger_point ? "point" : (cfg.has_trigger_line ? (cfg.trigger_line_is_segment ? "segment" : "line") : "none"),
        update_rate_hz_);
}

void WalkingPersonPlugin::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm)
{
    if (!configured_) return;
    sim_time_s_              = 0.0;
    last_step_sim_s_         = 0.0;
    last_apply_sim_s_        = -phase_offset_s_;
    last_truth_pub_sim_s_    = -1.0;
    has_last_sample_         = false;
    has_pending_truth_       = false;
    force_next_truth_        = true;
    initial_robot_scan_done_  = false;
    person_extents_scanned_   = false;
    person_colliders_scanned_ = false;
    person_colliders_.clear();
    tracked_robot_entities_.clear();
    prev_robot_poses_.clear();
    trigger_logged_         = false;
    first_step_logged_      = false;
    actor_walk_time_s_      = 0.0;
    actor_stand_time_s_     = 0.0;
    last_actor_anim_time_s_ = 0.0;
    last_actor_sync_sim_s_  = 0.0;
    has_last_actor_anim_    = false;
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
    pending_truth_sample_ = init_sample;
    has_pending_truth_    = true;
    publishPersonTruth(init_sample, 0LL, ecm, /*force=*/true);
    last_apply_sim_s_ = -phase_offset_s_;
}

void WalkingPersonPlugin::PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm)
{
    if (!configured_) return;
    applyPendingKinematicToggle(ecm);
    applyPendingTriggerArm();
    syncPairedActorLookup(ecm);
    if (reactive_mode_ || (publish_truth_ && publish_body_clearance_)) syncTrackedRobots(ecm);
    if (info.paused) return;

    const double dt_s        = std::chrono::duration<double>(info.dt).count();
    const double world_sim_s = std::chrono::duration<double>(info.simTime).count();
    sim_time_s_              = resolveWalkingPersonSimTimeSec(sim_time_s_, dt_s, world_sim_s, reactive_mode_);

    const bool waiting_for_trigger = reactive_mode_ && !yield_controller_.triggered();
    if (!shouldRunWalkingPersonPreUpdate(sim_time_s_, last_apply_sim_s_, min_update_dt_s_, has_last_sample_,
                                         actor_force_next_sync_, publish_truth_, force_next_truth_,
                                         last_truth_pub_sim_s_, truth_period_s_, waiting_for_trigger))
    {
        return;
    }

    WalkingPersonSample sample{};
    if (reactive_mode_)
    {
        collectRobotObstacles(ecm);
        const double step_dt_s   = sim_time_s_ - last_step_sim_s_;
        last_step_sim_s_         = sim_time_s_;
        const bool was_triggered = yield_controller_.triggered();
        sample                   = yield_controller_.step(step_dt_s, robot_scratch_);
        if (!was_triggered && yield_controller_.triggered())
        {
            // Publish person_truth on the exact 1 ms simulation tick the trigger latches.
            force_next_truth_ = true;
        }
        if (!was_triggered && yield_controller_.triggered() && !trigger_logged_)
        {
            trigger_logged_ = true;
            const auto &rec = yield_controller_.triggerRecord();
            const char *target_kind =
                cfg_.has_trigger_point ? "point"
                                       : (cfg_.has_trigger_line ? (cfg_.trigger_line_is_segment ? "segment" : "line")
                                                                : "person");
            spdlog::info(
                "[Gazebo/WalkingPerson] model={} event trigger latched at sim_time_s={:.3f} "
                "robot={} robot_xy=({:.4f},{:.4f}) target={} trigger_distance_m={:.4f} "
                "distance_m={:.4f} person_robot_distance_m={:.4f} robots={}",
                model_name_, sim_time_s_, rec.robot_name.empty() ? "unknown" : rec.robot_name,
                rec.robot_x_m, rec.robot_y_m, target_kind, cfg_.trigger_distance_m,
                rec.target_distance_m, rec.person_robot_distance_m, robot_scratch_.size());
        }
        if (!first_step_logged_ && yield_controller_.firstStepRecord().valid && hasWalkingPersonEventTrigger(cfg_))
        {
            first_step_logged_ = true;
            const auto &frec   = yield_controller_.firstStepRecord();
            const char *target_kind =
                cfg_.has_trigger_point ? "point"
                                       : (cfg_.has_trigger_line ? (cfg_.trigger_line_is_segment ? "segment" : "line")
                                                                : "person");
            spdlog::info(
                "[Gazebo/WalkingPerson] model={} first_step sim_time_s={:.3f} robot={} "
                "robot_xy=({:.4f},{:.4f}) target={} first_step_distance_m={:.4f} "
                "person_robot_distance_m={:.4f}",
                model_name_, sim_time_s_, frec.robot_name.empty() ? "unknown" : frec.robot_name,
                frec.robot_x_m, frec.robot_y_m, target_kind, frec.target_distance_m,
                frec.person_robot_distance_m);
        }
    }
    else
    {
        sample = trajectory_.sample(sim_time_s_);
    }

    applySample(sample, ecm, /*force=*/false);
    pending_truth_sample_ = sample;
    has_pending_truth_    = true;
}

void WalkingPersonPlugin::PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm)
{
    if (!configured_ || !publish_truth_ || info.paused || !has_pending_truth_) return;
    const int64_t render_sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    publishPersonTruth(pending_truth_sample_, render_sim_ns, ecm, force_next_truth_);
    force_next_truth_ = false;
}

void WalkingPersonPlugin::scanModelColliders(gz::sim::Entity model_ent,
                                             const gz::sim::EntityComponentManager &ecm,
                                             std::vector<BodyPrimitive> &out) const
{
    out.clear();
    if (model_ent == gz::sim::kNullEntity) return;
    auto owningModelOf = [&ecm](gz::sim::Entity ent) -> gz::sim::Entity {
        gz::sim::Entity cur = ent;
        for (int depth = 0; depth < 16; ++depth)
        {
            if (ecm.EntityHasComponentType(cur, gz::sim::components::Model::typeId)) return cur;
            const auto *parent_comp = ecm.Component<gz::sim::components::ParentEntity>(cur);
            if (!parent_comp) return gz::sim::kNullEntity;
            cur = parent_comp->Data();
        }
        return gz::sim::kNullEntity;
    };
    auto owningLinkOf = [&ecm](gz::sim::Entity ent) -> gz::sim::Entity {
        gz::sim::Entity cur = ent;
        for (int depth = 0; depth < 8; ++depth)
        {
            if (ecm.EntityHasComponentType(cur, gz::sim::components::Link::typeId)) return cur;
            const auto *parent_comp = ecm.Component<gz::sim::components::ParentEntity>(cur);
            if (!parent_comp) return gz::sim::kNullEntity;
            cur = parent_comp->Data();
        }
        return gz::sim::kNullEntity;
    };

    ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
        [&](const gz::sim::Entity &col_ent, const gz::sim::components::Collision *,
            const gz::sim::components::Geometry *geom_comp) -> bool {
            if (!geom_comp || owningModelOf(col_ent) != model_ent) return true;
            const gz::sim::Entity link_ent = owningLinkOf(col_ent);
            if (link_ent == gz::sim::kNullEntity) return true;

            BodyPrimitive prim{};
            prim.link_ent = link_ent;
            if (const auto *lname = ecm.Component<gz::sim::components::Name>(link_ent))
            {
                const std::string &ln = lname->Data();
                if (ln.find("leg") != std::string::npos)
                    prim.part = BodyPrimitive::Part::Legs;
                else if (ln.find("arm") != std::string::npos)
                    prim.part = BodyPrimitive::Part::Arms;
                else
                    prim.part = BodyPrimitive::Part::Trunk;
            }
            if (const auto *pose_comp = ecm.Component<gz::sim::components::Pose>(col_ent))
                prim.link_T_col = pose_comp->Data();

            const sdf::Geometry &geom = geom_comp->Data();
            if (geom.Type() == sdf::GeometryType::BOX && geom.BoxShape())
            {
                const gz::math::Vector3d he = geom.BoxShape()->Size() * 0.5;
                if (he.X() <= 0.0 || he.Y() <= 0.0 || he.Z() <= 0.0) return true;
                prim.kind = BodyPrimitive::Kind::Box;
                prim.dim0 = he.X();
                prim.dim1 = he.Y();
                prim.dim2 = he.Z();
                out.push_back(prim);
            }
            else if (geom.Type() == sdf::GeometryType::CYLINDER && geom.CylinderShape())
            {
                const double r  = geom.CylinderShape()->Radius();
                const double hl = geom.CylinderShape()->Length() * 0.5;
                if (r <= 0.0 || hl <= 0.0) return true;
                prim.kind = BodyPrimitive::Kind::Cylinder;
                prim.dim0 = r;
                prim.dim1 = hl;
                out.push_back(prim);
            }
            else if (geom.Type() == sdf::GeometryType::SPHERE && geom.SphereShape())
            {
                const double r = geom.SphereShape()->Radius();
                if (r <= 0.0) return true;
                prim.kind = BodyPrimitive::Kind::Sphere;
                prim.dim0 = r;
                out.push_back(prim);
            }
            return true;
        });
}

void WalkingPersonPlugin::prepareTrackedRobotObbCache(TrackedRobot &tracked,
                                                      const gz::sim::EntityComponentManager &ecm) const
{
    tracked.obb_links.clear();
    tracked.obb_sig_scratch.clear();
    tracked.obb_cache.clear();
    tracked.obb_cache_eligible = false;
    if (tracked.entity == gz::sim::kNullEntity || tracked.colliders.empty()) return;

    for (const auto &prim : tracked.colliders)
    {
        const auto *parent_comp = ecm.Component<gz::sim::components::ParentEntity>(prim.link_ent);
        if (!parent_comp || parent_comp->Data() != tracked.entity) return;

        auto it = std::find_if(tracked.obb_links.begin(), tracked.obb_links.end(),
                               [&](const CachedObbLink &cl) { return cl.link_ent == prim.link_ent; });
        const bool centered_sym = (prim.link_T_col.Pos().Length() <= 1e-6) &&
                                  (prim.kind == BodyPrimitive::Kind::Cylinder || prim.kind == BodyPrimitive::Kind::Sphere);
        if (it == tracked.obb_links.end())
        {
            CachedObbLink cl{};
            cl.link_ent  = prim.link_ent;
            cl.axis_only = centered_sym;
            cl.col_rot   = prim.link_T_col.Rot();
            cl.is_sphere = (prim.kind == BodyPrimitive::Kind::Sphere);
            tracked.obb_links.push_back(cl);
        }
        else if (it->axis_only)
        {
            // Multiple primitives on one link stay axis_only only if all are centered spheres.
            if (!centered_sym || prim.kind != BodyPrimitive::Kind::Sphere)
            {
                it->axis_only = false;
            }
        }
    }
    tracked.obb_sig_scratch.reserve(tracked.obb_links.size());
    tracked.obb_cache_eligible = !tracked.obb_links.empty();
}

bool WalkingPersonPlugin::resolveTrackedRobotObb2D(TrackedRobot &tracked,
                                                   const gz::math::Pose3d &world_T_model,
                                                   const gz::sim::EntityComponentManager &ecm,
                                                   double &center_x_m,
                                                   double &center_y_m,
                                                   double &half_length_m,
                                                   double &half_width_m) const
{
    if (!tracked.colliders_scanned)
    {
        scanModelColliders(tracked.entity, ecm, tracked.colliders);
        tracked.colliders_scanned = !tracked.colliders.empty();
        if (tracked.colliders_scanned) prepareTrackedRobotObbCache(tracked, ecm);
    }
    if (!tracked.obb_cache_eligible)
    {
        return computeTrueBodyObb2D(tracked.entity, world_T_model, tracked.colliders, ecm,
                                    center_x_m, center_y_m, half_length_m, half_width_m);
    }

    const double roll  = world_T_model.Rot().Roll();
    const double pitch = world_T_model.Rot().Pitch();
    tracked.obb_sig_scratch.clear();
    bool sigs_ok = true;
    for (const auto &cl : tracked.obb_links)
    {
        const auto *pose_comp = ecm.Component<gz::sim::components::Pose>(cl.link_ent);
        if (!pose_comp)
        {
            sigs_ok = false;
            break;
        }
        const gz::math::Pose3d &model_T_link = pose_comp->Data();
        RobotObbLinkSignature   sig{};
        sig.x         = model_T_link.Pos().X();
        sig.y         = model_T_link.Pos().Y();
        sig.z         = model_T_link.Pos().Z();
        sig.axis_only = cl.axis_only;
        if (cl.axis_only)
        {
            if (!cl.is_sphere)
            {
                const gz::math::Vector3d ax =
                    (model_T_link.Rot() * cl.col_rot).RotateVector(gz::math::Vector3d::UnitZ);
                sig.r0 = ax.X();
                sig.r1 = ax.Y();
                sig.r2 = ax.Z();
            }
            sig.r3 = 0.0;
        }
        else
        {
            sig.r0 = model_T_link.Rot().X();
            sig.r1 = model_T_link.Rot().Y();
            sig.r2 = model_T_link.Rot().Z();
            sig.r3 = model_T_link.Rot().W();
        }
        tracked.obb_sig_scratch.push_back(sig);
    }

    if (sigs_ok && tracked.obb_cache.canReuse(roll, pitch, tracked.obb_sig_scratch))
    {
        const RobotObb2D &obb = tracked.obb_cache.cachedObb();
        center_x_m            = obb.center_x_m;
        center_y_m            = obb.center_y_m;
        half_length_m         = obb.half_length_m;
        half_width_m          = obb.half_width_m;
        return true;
    }

    if (!computeTrueBodyObb2D(tracked.entity, world_T_model, tracked.colliders, ecm,
                              center_x_m, center_y_m, half_length_m, half_width_m))
    {
        return false;
    }
    if (sigs_ok)
    {
        tracked.obb_cache.store(roll, pitch, tracked.obb_sig_scratch,
                                RobotObb2D{center_x_m, center_y_m, half_length_m, half_width_m});
    }
    return true;
}

bool WalkingPersonPlugin::computeTrueBodyObb2D(gz::sim::Entity model_ent,
                                               const gz::math::Pose3d &world_T_model,
                                               const std::vector<BodyPrimitive> &prims,
                                               const gz::sim::EntityComponentManager &ecm,
                                               double &center_x_m,
                                               double &center_y_m,
                                               double &half_length_m,
                                               double &half_width_m) const
{
    if (model_ent == gz::sim::kNullEntity || prims.empty()) return false;
    const double yaw = world_T_model.Rot().Yaw();
    if (!std::isfinite(yaw)) return false;
    const gz::math::Pose3d world_T_yaw(world_T_model.Pos().X(), world_T_model.Pos().Y(), 0.0, 0.0, 0.0, yaw);
    const gz::math::Pose3d yaw_T_world = world_T_yaw.Inverse();

    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();

    auto expandPt = [&](const gz::math::Vector3d &p) {
        if (!std::isfinite(p.X()) || !std::isfinite(p.Y())) return;
        min_x = std::min(min_x, p.X());
        max_x = std::max(max_x, p.X());
        min_y = std::min(min_y, p.Y());
        max_y = std::max(max_y, p.Y());
    };

    for (const auto &prim : prims)
    {
        const gz::math::Pose3d world_T_link = gz::sim::worldPose(prim.link_ent, ecm);
        const gz::math::Pose3d yaw_T_col    = yaw_T_world * (world_T_link * prim.link_T_col);
        if (prim.kind == BodyPrimitive::Kind::Box)
        {
            const gz::math::Matrix3d R(yaw_T_col.Rot());
            const double ex = std::abs(R(0, 0)) * prim.dim0 + std::abs(R(0, 1)) * prim.dim1 + std::abs(R(0, 2)) * prim.dim2;
            const double ey = std::abs(R(1, 0)) * prim.dim0 + std::abs(R(1, 1)) * prim.dim1 + std::abs(R(1, 2)) * prim.dim2;
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() - ex, yaw_T_col.Pos().Y() - ey, 0.0));
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() + ex, yaw_T_col.Pos().Y() + ey, 0.0));
        }
        else if (prim.kind == BodyPrimitive::Kind::Cylinder)
        {
            // Cylinder local Z axis in robot yaw frame: exact XY projection half-extents.
            const gz::math::Vector3d axis_z = yaw_T_col.Rot().RotateVector(gz::math::Vector3d::UnitZ);
            const double             ex =
                std::abs(axis_z.X()) * prim.dim1 + prim.dim0 * std::sqrt(std::max(0.0, 1.0 - axis_z.X() * axis_z.X()));
            const double             ey =
                std::abs(axis_z.Y()) * prim.dim1 + prim.dim0 * std::sqrt(std::max(0.0, 1.0 - axis_z.Y() * axis_z.Y()));
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() - ex, yaw_T_col.Pos().Y() - ey, 0.0));
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() + ex, yaw_T_col.Pos().Y() + ey, 0.0));
        }
        else if (prim.kind == BodyPrimitive::Kind::Sphere)
        {
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() - prim.dim0, yaw_T_col.Pos().Y() - prim.dim0, 0.0));
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() + prim.dim0, yaw_T_col.Pos().Y() + prim.dim0, 0.0));
        }
    }

    if (!std::isfinite(min_x) || !std::isfinite(max_x) || !std::isfinite(min_y) || !std::isfinite(max_y))
        return false;
    const double hl = 0.5 * (max_x - min_x);
    const double hw = 0.5 * (max_y - min_y);
    if (hl <= 1e-4 || hw <= 1e-4) return false;
    center_x_m    = 0.5 * (min_x + max_x);
    center_y_m    = 0.5 * (min_y + max_y);
    half_length_m = hl;
    half_width_m  = hw;
    return true;
}

void WalkingPersonPlugin::refreshPersonBodyExtents(const gz::sim::EntityComponentManager &ecm)
{
    if (!person_colliders_scanned_)
    {
        scanModelColliders(model_.Entity(), ecm, person_colliders_);
        person_colliders_scanned_ = !person_colliders_.empty();
    }
    if (!cfg_.stop_on_robot_ahead || person_extents_scanned_ || person_colliders_.empty()) return;
    person_extents_scanned_ = true;
    const gz::math::Pose3d world_T_person = gz::sim::worldPose(model_.Entity(), ecm);
    double cx = 0.0, cy = 0.0, hl = 0.0, hw = 0.0;
    if (computeTrueBodyObb2D(model_.Entity(), world_T_person, person_colliders_, ecm, cx, cy, hl, hw))
    {
        const double front_ext = std::max(hl + cx, hl);
        const double half_w    = std::max(hw + std::abs(cy), hw);
        yield_controller_.setPersonBodyExtents(front_ext, half_w);
    }
}

WalkingPersonPlugin::BodyPartClearances WalkingPersonPlugin::computeBodyPartClearances(
    const gz::sim::EntityComponentManager &ecm)
{
    BodyPartClearances out{};
    if (!publish_body_clearance_ || tracked_robot_entities_.empty()) return out;
    if (!person_colliders_scanned_)
    {
        scanModelColliders(model_.Entity(), ecm, person_colliders_);
        person_colliders_scanned_ = !person_colliders_.empty();
    }
    if (person_colliders_.empty()) return out;

    double min_trunk = std::numeric_limits<double>::infinity();
    double min_legs  = std::numeric_limits<double>::infinity();
    double min_arms  = std::numeric_limits<double>::infinity();

    const gz::math::Pose3d world_T_person = gz::sim::worldPose(model_.Entity(), ecm);
    const double           max_range_sq   =
        (body_clearance_max_range_m_ > 0.0) ? (body_clearance_max_range_m_ * body_clearance_max_range_m_) : 0.0;

    for (auto &tracked : tracked_robot_entities_)
    {
        const gz::math::Pose3d world_T_robot = gz::sim::worldPose(tracked.entity, ecm);
        if (max_range_sq > 0.0)
        {
            const double dx = world_T_robot.Pos().X() - world_T_person.Pos().X();
            const double dy = world_T_robot.Pos().Y() - world_T_person.Pos().Y();
            if (dx * dx + dy * dy > max_range_sq) continue;
        }
        RobotObstacle2D        obs{};
        obs.world_t_robot_x_m   = world_T_robot.Pos().X();
        obs.world_t_robot_y_m   = world_T_robot.Pos().Y();
        obs.world_yaw_robot_rad = world_T_robot.Rot().Yaw();
        obs.half_length_m       = cfg_.yield_robot_half_length_m;
        obs.half_width_m        = cfg_.yield_robot_half_width_m;
        double cx = 0.0, cy = 0.0, hl = 0.0, hw = 0.0;
        if (resolveTrackedRobotObb2D(tracked, world_T_robot, ecm, cx, cy, hl, hw))
        {
            obs.body_center_x_m = cx;
            obs.body_center_y_m = cy;
            obs.half_length_m   = hl;
            obs.half_width_m    = hw;
        }
        if (!isRobotObstacleValid(obs)) continue;

        for (const auto &prim : person_colliders_)
        {
            const gz::math::Pose3d world_T_link = gz::sim::worldPose(prim.link_ent, ecm);
            const gz::math::Pose3d world_T_col  = world_T_link * prim.link_T_col;
            double                 d_m          = std::numeric_limits<double>::infinity();
            if (prim.kind == BodyPrimitive::Kind::Cylinder)
            {
                const gz::math::Vector3d axis_z = world_T_col.Rot().RotateVector(gz::math::Vector3d::UnitZ);
                const gz::math::Vector3d p0     = world_T_col.Pos() - axis_z * prim.dim1;
                const gz::math::Vector3d p1     = world_T_col.Pos() + axis_z * prim.dim1;
                d_m = segmentToRobotObbSignedDist2D(p0.X(), p0.Y(), p1.X(), p1.Y(), prim.dim0, obs);
            }
            else if (prim.kind == BodyPrimitive::Kind::Sphere)
            {
                d_m = signedDistanceToRobotObb2D(world_T_col.Pos().X(), world_T_col.Pos().Y(), obs) - prim.dim0;
            }
            else if (prim.kind == BodyPrimitive::Kind::Box)
            {
                const double r_eq = std::hypot(prim.dim0, prim.dim1);
                d_m = signedDistanceToRobotObb2D(world_T_col.Pos().X(), world_T_col.Pos().Y(), obs) - r_eq;
            }
            if (!std::isfinite(d_m)) continue;
            if (prim.part == BodyPrimitive::Part::Legs)
                min_legs = std::min(min_legs, d_m);
            else if (prim.part == BodyPrimitive::Part::Arms)
                min_arms = std::min(min_arms, d_m);
            else
                min_trunk = std::min(min_trunk, d_m);
        }
    }

    if (std::isfinite(min_trunk) && std::isfinite(min_legs) && std::isfinite(min_arms))
    {
        out.valid   = true;
        out.trunk_m = min_trunk;
        out.legs_m  = min_legs;
        out.arms_m  = min_arms;
        out.min_m   = std::min(min_trunk, std::min(min_legs, min_arms));
    }
    return out;
}

void WalkingPersonPlugin::tryTrackRobotModel(gz::sim::Entity model_ent,
                                             const std::string &model_name,
                                             const gz::sim::EntityComponentManager &ecm)
{
    if (model_ent == model_.Entity() || model_ent == gz::sim::kNullEntity) return;
    if (const auto *st = ecm.Component<gz::sim::components::Static>(model_ent); st && st->Data()) return;
    bool matches_yield = matchesYieldRobotModelName(model_name, cfg_.yield_robot_models);
    if (!matches_yield && (cfg_.stop_on_robot_ahead || (publish_truth_ && publish_body_clearance_)) &&
        !explicit_yield_models_)
    {
        // General robot detection: any non-static model with drive wheel joints works without name registration.
        const gz::sim::Model cand(model_ent);
        if (cand.JointByName(ecm, "left_wheel_joint") != gz::sim::kNullEntity ||
            cand.JointByName(ecm, "wheel_left_joint") != gz::sim::kNullEntity)
        {
            matches_yield = true;
        }
    }
    const bool matches_trig =
        !cfg_.trigger_robot_models.empty() && matchesYieldRobotModelName(model_name, cfg_.trigger_robot_models);
    if (!matches_yield && !matches_trig) return;
    const bool already = std::any_of(tracked_robot_entities_.begin(), tracked_robot_entities_.end(),
                                     [model_ent](const TrackedRobot &r) { return r.entity == model_ent; });
    if (!already)
    {
        TrackedRobot tr{};
        tr.entity = model_ent;
        tr.name   = model_name;
        if (cfg_.stop_on_robot_ahead || (publish_truth_ && publish_body_clearance_))
        {
            scanModelColliders(model_ent, ecm, tr.colliders);
            tr.colliders_scanned = !tr.colliders.empty();
            if (tr.colliders_scanned) prepareTrackedRobotObbCache(tr, ecm);
        }
        tracked_robot_entities_.push_back(std::move(tr));
    }
}

void WalkingPersonPlugin::syncTrackedRobots(const gz::sim::EntityComponentManager &ecm)
{
    if (!initial_robot_scan_done_)
    {
        initial_robot_scan_done_ = true;
        ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
            [this, &ecm](const gz::sim::Entity &ent, const gz::sim::components::Model *,
                         const gz::sim::components::Name *name_comp) {
                if (name_comp) tryTrackRobotModel(ent, name_comp->Data(), ecm);
                return true;
            });
    }
    else
    {
        ecm.EachNew<gz::sim::components::Model, gz::sim::components::Name>(
            [this, &ecm](const gz::sim::Entity &ent, const gz::sim::components::Model *,
                         const gz::sim::components::Name *name_comp) {
                if (name_comp) tryTrackRobotModel(ent, name_comp->Data(), ecm);
                return true;
            });
    }

    ecm.EachRemoved<gz::sim::components::Model>(
        [this](const gz::sim::Entity &ent, const gz::sim::components::Model *) {
            tracked_robot_entities_.erase(
                std::remove_if(tracked_robot_entities_.begin(), tracked_robot_entities_.end(),
                               [ent](const TrackedRobot &r) { return r.entity == ent; }),
                tracked_robot_entities_.end());
            prev_robot_poses_.erase(ent);
            return true;
        });
}

void WalkingPersonPlugin::collectRobotObstacles(const gz::sim::EntityComponentManager &ecm)
{
    constexpr double kTwoPi = 6.28318530717958647692;
    refreshPersonBodyExtents(ecm);
    robot_scratch_.clear();
    for (auto &tracked : tracked_robot_entities_)
    {
        const gz::sim::Entity  robot_ent     = tracked.entity;
        const gz::math::Pose3d world_T_robot = gz::sim::worldPose(robot_ent, ecm);
        RobotObstacle2D        obs{};
        obs.world_t_robot_x_m   = world_T_robot.Pos().X();
        obs.world_t_robot_y_m   = world_T_robot.Pos().Y();
        obs.world_yaw_robot_rad = world_T_robot.Rot().Yaw();
        obs.half_length_m       = cfg_.yield_robot_half_length_m;
        obs.half_width_m        = cfg_.yield_robot_half_width_m;
        obs.model_name          = tracked.name;
        if (cfg_.stop_on_robot_ahead)
        {
            double cx = 0.0, cy = 0.0, hl = 0.0, hw = 0.0;
            if (resolveTrackedRobotObb2D(tracked, world_T_robot, ecm, cx, cy, hl, hw))
            {
                obs.body_center_x_m = cx;
                obs.body_center_y_m = cy;
                obs.half_length_m   = hl;
                obs.half_width_m    = hw;
            }
        }
        if (!isRobotObstacleValid(obs)) continue;

        const auto prev_it = prev_robot_poses_.find(robot_ent);
        if (prev_it != prev_robot_poses_.end())
        {
            const double dt_s = sim_time_s_ - prev_it->second.sim_time_s;
            if (dt_s > 1e-4)
            {
                obs.world_vx_mps         = (obs.world_t_robot_x_m - prev_it->second.world_t_robot_x_m) / dt_s;
                obs.world_vy_mps         = (obs.world_t_robot_y_m - prev_it->second.world_t_robot_y_m) / dt_s;
                obs.world_yaw_rate_rad_s =
                    std::remainder(obs.world_yaw_robot_rad - prev_it->second.world_yaw_robot_rad, kTwoPi) / dt_s;
            }
        }
        prev_robot_poses_[robot_ent] =
            PrevRobotPose{obs.world_t_robot_x_m, obs.world_t_robot_y_m, obs.world_yaw_robot_rad, sim_time_s_};
        robot_scratch_.push_back(obs);
    }
}

void WalkingPersonPlugin::onKinematicToggle(const gz::msgs::Boolean &msg)
{
    std::lock_guard<std::mutex> lock(toggle_mutex_);
    pending_kinematic_     = msg.data();
    has_pending_kinematic_ = true;
}

void WalkingPersonPlugin::applyPendingKinematicToggle(gz::sim::EntityComponentManager &ecm)
{
    bool desired = true;
    {
        std::lock_guard<std::mutex> lock(toggle_mutex_);
        if (!has_pending_kinematic_) return;
        desired                = pending_kinematic_;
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

void WalkingPersonPlugin::onTriggerArm(const gz::msgs::Boolean &msg)
{
    std::lock_guard<std::mutex> lock(toggle_mutex_);
    pending_arm_     = msg.data();
    has_pending_arm_ = true;
}

void WalkingPersonPlugin::applyPendingTriggerArm()
{
    bool desired = true;
    {
        std::lock_guard<std::mutex> lock(toggle_mutex_);
        if (!has_pending_arm_) return;
        desired          = pending_arm_;
        has_pending_arm_ = false;
    }
    yield_controller_.setTriggerArmed(desired);
    spdlog::info("[Gazebo/WalkingPerson] model={} trigger_armed={}", model_name_, desired);
}

void WalkingPersonPlugin::syncPairedActorLookup(const gz::sim::EntityComponentManager &ecm)
{
    if (!sync_paired_actor_ || actor_name_.empty() || actor_resolved_) return;
    auto tryBind = [this, &ecm](const gz::sim::Entity &ent, const gz::sim::components::Actor *,
                                const gz::sim::components::Name *name_comp) {
        if (!name_comp || name_comp->Data() != actor_name_) return true;
        gz::sim::Actor candidate(ent);
        if (!candidate.Valid(ecm)) return true;
        actor_                 = candidate;
        world_T_actor_origin_  = actor_.Pose(ecm).value_or(gz::math::Pose3d::Zero);
        actor_resolved_        = true;
        actor_force_next_sync_ = true;
        spdlog::info("[Gazebo/WalkingPerson] model={} paired actor='{}' bound (z_offset_m={:.3f})",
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

void WalkingPersonPlugin::applyActorSync(const WalkingPersonSample &s,
                                         gz::sim::EntityComponentManager &ecm,
                                         bool force)
{
    if (!actor_resolved_ || !actor_.Valid(ecm)) return;
    if (!std::isfinite(s.x_m) || !std::isfinite(s.y_m) || !std::isfinite(s.z_m) || !std::isfinite(s.yaw_rad)) return;

    const bool   do_force  = force || actor_force_next_sync_;
    actor_force_next_sync_ = false;
    const double anim_dt_s = std::max(0.0, sim_time_s_ - last_actor_sync_sim_s_);
    last_actor_sync_sim_s_ = sim_time_s_;

    std::string desired_anim;
    double      desired_anim_time_s = 0.0;
    bool        animate_continuous  = false;
    if (s.posture == WalkingPosture::Bend && !actor_bend_anim_.empty())
    {
        desired_anim        = actor_bend_anim_;
        desired_anim_time_s = std::clamp(s.posture_progress, 0.0, 1.0) * actor_bend_period_s_;
        animate_continuous  = true;
    }
    else if (s.posture == WalkingPosture::Crouch && !actor_crouch_anim_.empty())
    {
        desired_anim        = actor_crouch_anim_;
        desired_anim_time_s = std::clamp(s.posture_progress, 0.0, 1.0) * actor_crouch_period_s_;
        animate_continuous  = true;
    }
    else if (s.turning)
    {
        actor_walk_time_s_ += anim_dt_s * 0.40;
        desired_anim        = actor_walk_anim_;
        desired_anim_time_s = wrapAnimTimeSec(actor_walk_time_s_, actor_walk_period_s_);
        animate_continuous  = true;
    }
    else
    {
        if (!s.paused)
        {
            const double anim_scale = computeActorWalkAnimScale(s.speed_mps, actor_nominal_walk_speed_mps_);
            actor_walk_time_s_ += anim_dt_s * anim_scale;
        }
        const auto anim_state = computeActorAnimState(
            s.paused, actor_walk_time_s_, actor_stand_time_s_, actor_walk_period_s_, actor_stand_period_s_);
        desired_anim        = anim_state.use_walk_anim ? actor_walk_anim_ : actor_stand_anim_;
        desired_anim_time_s = anim_state.anim_time_s;
        animate_continuous  = !s.paused;
    }

    const WalkingActorCommandPose actor_cmd = computeWalkingActorCommandPose(
        s, actor_z_offset_m_, actor_bend_pelvis_drop_m_, actor_bend_pelvis_shift_x_m_,
        actor_crouch_pelvis_drop_m_, actor_crouch_pelvis_shift_x_m_);
    const gz::math::Pose3d world_T_actor(actor_cmd.x_m, actor_cmd.y_m, actor_cmd.z_m, 0.0, 0.0, actor_cmd.yaw_rad);
    const gz::math::Pose3d actor_origin_T_actor = world_T_actor_origin_.Inverse() * world_T_actor;
    actor_.SetTrajectoryPose(ecm, actor_origin_T_actor);

    const bool anim_changed = !has_last_actor_anim_ || desired_anim != last_actor_anim_;
    if (do_force || anim_changed)
    {
        actor_.SetAnimationName(ecm, desired_anim);
        last_actor_anim_     = desired_anim;
        has_last_actor_anim_ = true;
    }
    if (do_force || anim_changed || animate_continuous)
    {
        actor_.SetAnimationTime(
            ecm, std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                     std::chrono::duration<double>(desired_anim_time_s)));
        last_actor_anim_time_s_ = desired_anim_time_s;
    }
}

void WalkingPersonPlugin::applySample(const WalkingPersonSample &s,
                                      gz::sim::EntityComponentManager &ecm,
                                      bool force)
{
    last_apply_sim_s_ = sim_time_s_;
    bool drifted      = false;
    if (!force && has_last_sample_ && walkingPersonSampleMatches(s, last_sample_))
    {
        const gz::math::Pose3d world_T_person = gz::sim::worldPose(model_.Entity(), ecm);
        drifted                               = walkingPersonPoseDrifted(
            s, world_T_person.Pos().X(), world_T_person.Pos().Y(), world_T_person.Pos().Z(),
            world_T_person.Rot().Yaw());
        if (!drifted)
        {
            if (actor_force_next_sync_) applyActorSync(s, ecm, /*force=*/true);
            return;
        }
    }
    last_sample_     = s;
    has_last_sample_ = true;

    // Anchor waist pitch around hip height (0.86 m) and keep rigid leg colliders clear of ground_plane during Bend/Crouch.
    WalkingPersonSample effective_s = s;
    if (cfg_.preserve_yaw && has_initial_yaw_)
    {
        effective_s.yaw_rad = initial_yaw_rad_;
    }
    const WalkingColliderPose col_pose = computeWalkingColliderPose(effective_s);
    const gz::math::Pose3d    world_T_cmd(col_pose.x_m, col_pose.y_m, col_pose.z_m,
                                          0.0, col_pose.torso_pitch_rad, col_pose.yaw_rad);
    model_.SetWorldPoseCmd(ecm, world_T_cmd);
    const bool posture_active =
        (s.posture != WalkingPosture::Stand) || (std::abs(s.torso_pitch_rad) > 1e-6) || (s.pelvis_drop_m > 1e-6);
    if (drifted || posture_active)
    {
        for (const auto link_ent : model_links_)
        {
            gz::sim::Link link(link_ent);
            link.SetLinearVelocity(ecm, gz::math::Vector3d::Zero);
            link.SetAngularVelocity(ecm, gz::math::Vector3d::Zero);
        }
    }
    // Keep joint resets strictly inside SDF revolute limits (-0.70..+0.70 rad) so DART never fires a
    // joint-limit recoil impulse into kinematic legs during deep Bend/Crouch dwells.
    constexpr double kSafeJointLimitRad = 0.68;
    if (left_hip_ != gz::sim::kNullEntity)
        ecm.SetComponentData<gz::sim::components::JointPositionReset>(
            left_hip_, {std::clamp(s.left_hip_rad, -kSafeJointLimitRad, kSafeJointLimitRad)});
    if (right_hip_ != gz::sim::kNullEntity)
        ecm.SetComponentData<gz::sim::components::JointPositionReset>(
            right_hip_, {std::clamp(s.right_hip_rad, -kSafeJointLimitRad, kSafeJointLimitRad)});
    if (left_shoulder_ != gz::sim::kNullEntity)
        ecm.SetComponentData<gz::sim::components::JointPositionReset>(
            left_shoulder_, {std::clamp(s.left_shoulder_rad, -kSafeJointLimitRad, kSafeJointLimitRad)});
    if (right_shoulder_ != gz::sim::kNullEntity)
        ecm.SetComponentData<gz::sim::components::JointPositionReset>(
            right_shoulder_, {std::clamp(s.right_shoulder_rad, -kSafeJointLimitRad, kSafeJointLimitRad)});
    applyActorSync(s, ecm, force);
}

void WalkingPersonPlugin::publishPersonTruth(const WalkingPersonSample &s,
                                             int64_t render_sim_ns,
                                             const gz::sim::EntityComponentManager &ecm,
                                             bool force)
{
    if (!publish_truth_ || !truth_pub_) return;
    if (!force && last_truth_pub_sim_s_ >= 0.0 &&
        (sim_time_s_ - last_truth_pub_sim_s_) < (truth_period_s_ - 1e-9))
    {
        return;
    }
    last_truth_pub_sim_s_      = sim_time_s_;
    const int64_t sim_ns       = (render_sim_ns > 0) ? render_sim_ns
                                                     : static_cast<int64_t>(std::llround(sim_time_s_ * 1e9));
    const double  world_vx_mps = s.paused ? 0.0 : (s.speed_mps * std::cos(s.yaw_rad));
    const double  world_vy_mps = s.paused ? 0.0 : (s.speed_mps * std::sin(s.yaw_rad));

    char buf[768];
    int  n = std::snprintf(
        buf, sizeof(buf),
        "{\"sim_time_ns\":%lld,\"id\":\"%s\",\"model\":\"%s\",\"role\":\"%s\","
        "\"x\":%.4f,\"y\":%.4f,\"z\":%.4f,\"yaw\":%.4f,\"vx\":%.4f,\"vy\":%.4f,"
        "\"speed_mps\":%.4f,\"paused\":%s,\"actor_synced\":%s",
        static_cast<long long>(sim_ns), truth_id_.c_str(), model_name_.c_str(), truth_role_.c_str(),
        s.x_m, s.y_m, s.z_m, s.yaw_rad, world_vx_mps, world_vy_mps,
        s.paused ? 0.0 : s.speed_mps, s.paused ? "true" : "false", actor_resolved_ ? "true" : "false");
    if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf)) return;

    truth_json_buf_.assign(buf, static_cast<std::size_t>(n));
    if (actor_resolved_ && actor_.Valid(ecm))
    {
        const WalkingActorCommandPose actor_cmd = computeWalkingActorCommandPose(
            s, actor_z_offset_m_, actor_bend_pelvis_drop_m_, actor_bend_pelvis_shift_x_m_,
            actor_crouch_pelvis_drop_m_, actor_crouch_pelvis_shift_x_m_);
        const gz::math::Pose3d world_T_actor_cmd(
            actor_cmd.x_m, actor_cmd.y_m, actor_cmd.z_m, 0.0, 0.0, actor_cmd.yaw_rad);
        int m = std::snprintf(
            buf, sizeof(buf),
            ",\"actor_x\":%.4f,\"actor_y\":%.4f,\"actor_z\":%.4f,\"actor_yaw\":%.4f,"
            "\"actor_anim\":\"%s\",\"actor_anim_time_s\":%.4f,\"actor_render_sim_time_ns\":%lld",
            world_T_actor_cmd.Pos().X(), world_T_actor_cmd.Pos().Y(), world_T_actor_cmd.Pos().Z(),
            world_T_actor_cmd.Rot().Yaw(), last_actor_anim_.c_str(), last_actor_anim_time_s_,
            static_cast<long long>(sim_ns));
        if (m > 0 && static_cast<std::size_t>(m) < sizeof(buf))
            truth_json_buf_.append(buf, static_cast<std::size_t>(m));

        // Read post-step actor WorldPose (updated by Gazebo's Actor system before PostUpdate).
        if (const auto actor_world = actor_.WorldPose(ecm); actor_world.has_value())
        {
            int k = std::snprintf(
                buf, sizeof(buf),
                ",\"actor_world_x\":%.4f,\"actor_world_y\":%.4f,\"actor_world_z\":%.4f,\"actor_world_yaw\":%.4f",
                actor_world->Pos().X(), actor_world->Pos().Y(), actor_world->Pos().Z(), actor_world->Rot().Yaw());
            if (k > 0 && static_cast<std::size_t>(k) < sizeof(buf))
                truth_json_buf_.append(buf, static_cast<std::size_t>(k));
        }
    }
    if (reactive_mode_ && hasWalkingPersonEventTrigger(cfg_))
    {
        const auto &frec = yield_controller_.firstStepRecord();
        int         tlen = 0;
        if (frec.valid)
        {
            tlen = std::snprintf(
                buf, sizeof(buf),
                ",\"trigger_latched\":true,\"first_step_distance_m\":%.4f,\"first_step_person_robot_distance_m\":%.4f",
                frec.target_distance_m, frec.person_robot_distance_m);
        }
        else
        {
            tlen = std::snprintf(
                buf, sizeof(buf),
                ",\"trigger_latched\":%s",
                yield_controller_.triggered() ? "true" : "false");
        }
        if (tlen > 0 && static_cast<std::size_t>(tlen) < sizeof(buf))
            truth_json_buf_.append(buf, static_cast<std::size_t>(tlen));
    }
    if (cfg_.stop_on_robot_ahead || cfg_.yield_enabled)
    {
        const WalkingYieldState yst        = yield_controller_.yieldState();
        const bool              is_waiting = (yst == WalkingYieldState::Yielding);
        const int               ylen       = std::snprintf(
            buf, sizeof(buf),
            ",\"yield_state\":\"%s\",\"waiting_for_robot\":%s",
            walkingYieldStateName(yst), is_waiting ? "true" : "false");
        if (ylen > 0 && static_cast<std::size_t>(ylen) < sizeof(buf))
            truth_json_buf_.append(buf, static_cast<std::size_t>(ylen));
    }
    if (publish_body_clearance_)
    {
        const BodyPartClearances clr = computeBodyPartClearances(ecm);
        if (clr.valid)
        {
            const int clen = std::snprintf(
                buf, sizeof(buf),
                ",\"clearance_trunk_m\":%.4f,\"clearance_legs_m\":%.4f,\"clearance_arms_m\":%.4f,\"clearance_min_m\":%.4f",
                clr.trunk_m, clr.legs_m, clr.arms_m, clr.min_m);
            if (clen > 0 && static_cast<std::size_t>(clen) < sizeof(buf))
                truth_json_buf_.append(buf, static_cast<std::size_t>(clen));
        }
    }
    if (s.posture != WalkingPosture::Stand)
    {
        const int plen = std::snprintf(
            buf, sizeof(buf),
            ",\"posture\":\"%s\",\"posture_progress\":%.4f",
            walkingPostureName(s.posture), s.posture_progress);
        if (plen > 0 && static_cast<std::size_t>(plen) < sizeof(buf))
            truth_json_buf_.append(buf, static_cast<std::size_t>(plen));
    }
    truth_json_buf_.push_back('}');

    gz::msgs::StringMsg msg;
    msg.set_data(truth_json_buf_);
    truth_pub_.Publish(msg);
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::WalkingPersonPlugin,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate,
              gz::sim::ISystemPostUpdate,
              gz::sim::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::WalkingPersonPlugin, "gazebo_sim::WalkingPersonPlugin")
