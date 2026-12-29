#pragma once

// Gazebo Jetty system plugin driving a kinematic humanoid collision model,
// its paired visual <actor> via exact TrajectoryPose sync, speed-matched gait
// playback, reactive yield/event triggers, and PostUpdate render-tick truth.

#include <gazebo_sim_policy/RobotObbCache.h>
#include <gazebo_sim_policy/WalkingPersonTrajectory.h>

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/sim/Actor.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace gazebo_sim
{

class WalkingPersonPlugin final : public gz::sim::System,
                                  public gz::sim::ISystemConfigure,
                                  public gz::sim::ISystemPreUpdate,
                                  public gz::sim::ISystemPostUpdate,
                                  public gz::sim::ISystemReset
{
public:
    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &event_mgr) override;

    void Reset(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;

    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;

    void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) override;

private:
    struct BodyPrimitive
    {
        enum class Kind : uint8_t
        {
            Box = 0,
            Cylinder = 1,
            Sphere = 2,
        };
        enum class Part : uint8_t
        {
            Trunk = 0,
            Legs  = 1,
            Arms  = 2,
        };
        gz::sim::Entity  link_ent = gz::sim::kNullEntity;
        gz::math::Pose3d link_T_col{gz::math::Pose3d::Zero};
        Kind             kind     = Kind::Box;
        Part             part     = Part::Trunk;
        double           dim0     = 0.0;  // Box hx | Cylinder r | Sphere r
        double           dim1     = 0.0;  // Box hy | Cylinder hl | 0
        double           dim2     = 0.0;  // Box hz | 0 | 0
    };

    struct BodyPartClearances
    {
        bool   valid   = false;
        double trunk_m = 0.0;
        double legs_m  = 0.0;
        double arms_m  = 0.0;
        double min_m   = 0.0;
    };

    struct CachedObbLink
    {
        gz::sim::Entity        link_ent  = gz::sim::kNullEntity;
        bool                   axis_only = false;
        gz::math::Quaterniond  col_rot{gz::math::Quaterniond::Identity};
        bool                   is_sphere = false;
    };

    struct TrackedRobot
    {
        gz::sim::Entity                    entity = gz::sim::kNullEntity;
        std::string                        name;
        std::vector<BodyPrimitive>         colliders;
        bool                               colliders_scanned = false;
        bool                               obb_cache_eligible = false;
        std::vector<CachedObbLink>         obb_links;
        std::vector<RobotObbLinkSignature> obb_sig_scratch;
        RobotObbCache                      obb_cache;
    };

    struct PrevRobotPose
    {
        double world_t_robot_x_m   = 0.0;
        double world_t_robot_y_m   = 0.0;
        double world_yaw_robot_rad = 0.0;
        double sim_time_s          = 0.0;
    };

    void tryTrackRobotModel(gz::sim::Entity model_ent,
                            const std::string &model_name,
                            const gz::sim::EntityComponentManager &ecm);
    void scanModelColliders(gz::sim::Entity model_ent,
                            const gz::sim::EntityComponentManager &ecm,
                            std::vector<BodyPrimitive> &out) const;
    void prepareTrackedRobotObbCache(TrackedRobot &tracked, const gz::sim::EntityComponentManager &ecm) const;
    bool resolveTrackedRobotObb2D(TrackedRobot &tracked,
                                  const gz::math::Pose3d &world_T_model,
                                  const gz::sim::EntityComponentManager &ecm,
                                  double &center_x_m,
                                  double &center_y_m,
                                  double &half_length_m,
                                  double &half_width_m) const;
    bool computeTrueBodyObb2D(gz::sim::Entity model_ent,
                              const gz::math::Pose3d &world_T_model,
                              const std::vector<BodyPrimitive> &prims,
                              const gz::sim::EntityComponentManager &ecm,
                              double &center_x_m,
                              double &center_y_m,
                              double &half_length_m,
                              double &half_width_m) const;
    void refreshPersonBodyExtents(const gz::sim::EntityComponentManager &ecm);
    BodyPartClearances computeBodyPartClearances(const gz::sim::EntityComponentManager &ecm);
    void syncTrackedRobots(const gz::sim::EntityComponentManager &ecm);
    void collectRobotObstacles(const gz::sim::EntityComponentManager &ecm);
    void onKinematicToggle(const gz::msgs::Boolean &msg);
    void applyPendingKinematicToggle(gz::sim::EntityComponentManager &ecm);
    void onTriggerArm(const gz::msgs::Boolean &msg);
    void applyPendingTriggerArm();
    void syncPairedActorLookup(const gz::sim::EntityComponentManager &ecm);
    void applyActorSync(const WalkingPersonSample &s, gz::sim::EntityComponentManager &ecm, bool force);
    void applySample(const WalkingPersonSample &s, gz::sim::EntityComponentManager &ecm, bool force);
    void publishPersonTruth(const WalkingPersonSample &s,
                            int64_t render_sim_ns,
                            const gz::sim::EntityComponentManager &ecm,
                            bool force);

    gz::sim::Model  model_{gz::sim::kNullEntity};
    std::string     model_name_;
    bool            sync_paired_actor_            = true;
    std::string     actor_name_;
    double          actor_z_offset_m_             = 0.0;
    std::string     actor_walk_anim_{"walk"};
    std::string     actor_stand_anim_{"stand"};
    std::string     actor_bend_anim_;
    std::string     actor_crouch_anim_;
    double          actor_walk_period_s_          = 1.083333;
    double          actor_stand_period_s_         = 2.0;
    double          actor_bend_period_s_          = 1.0;
    double          actor_crouch_period_s_        = 1.0;
    double          actor_bend_pelvis_drop_m_     = 0.1099;
    double          actor_crouch_pelvis_drop_m_   = 0.4028;
    double          actor_bend_pelvis_shift_x_m_  = -0.0493;
    double          actor_crouch_pelvis_shift_x_m_= -0.1336;
    double          actor_nominal_walk_speed_mps_ = 1.20;
    bool            actor_initial_scan_done_      = false;
    bool            actor_resolved_               = false;
    bool            actor_force_next_sync_        = false;
    gz::sim::Actor  actor_{gz::sim::kNullEntity};
    gz::math::Pose3d world_T_actor_origin_{gz::math::Pose3d::Zero};
    double          actor_walk_time_s_            = 0.0;
    double          actor_stand_time_s_           = 0.0;
    double          last_actor_anim_time_s_       = 0.0;
    double          last_actor_sync_sim_s_        = 0.0;
    bool            has_last_actor_anim_          = false;
    std::string     last_actor_anim_;

    bool                           publish_truth_              = false;
    bool                           publish_body_clearance_     = true;
    double                         body_clearance_max_range_m_ = 0.0;
    std::string                    truth_id_;
    std::string                    truth_role_{"person"};
    std::string                    truth_topic_{"/gazebo_sim/person_truth"};
    double                         truth_period_s_         = 0.02;
    double                         last_truth_pub_sim_s_ = -1.0;
    WalkingPersonSample            pending_truth_sample_{};
    bool                           has_pending_truth_    = false;
    bool                           force_next_truth_     = false;
    std::string                    truth_json_buf_;
    gz::transport::Node::Publisher truth_pub_;

    gz::sim::Entity left_hip_{gz::sim::kNullEntity};
    gz::sim::Entity right_hip_{gz::sim::kNullEntity};
    gz::sim::Entity left_shoulder_{gz::sim::kNullEntity};
    gz::sim::Entity right_shoulder_{gz::sim::kNullEntity};

    WalkingPersonConfig                                cfg_{};
    WalkingPersonTrajectory                            trajectory_{};
    WalkingPersonYieldController                       yield_controller_{};
    bool                                               reactive_mode_           = false;
    bool                                               explicit_yield_models_   = false;
    bool                                               person_extents_scanned_  = false;
    bool                                               person_colliders_scanned_= false;
    std::vector<BodyPrimitive>                         person_colliders_;
    bool                                               initial_robot_scan_done_ = false;
    bool                                               trigger_logged_          = false;
    bool                                               first_step_logged_       = false;
    std::vector<TrackedRobot>                          tracked_robot_entities_;
    std::unordered_map<gz::sim::Entity, PrevRobotPose> prev_robot_poses_;
    std::vector<RobotObstacle2D>                       robot_scratch_;

    double              sim_time_s_       = 0.0;
    double              last_step_sim_s_  = 0.0;
    double              update_rate_hz_   = 50.0;
    double              min_update_dt_s_  = 0.02;
    double              phase_offset_s_   = 0.0;
    double              last_apply_sim_s_ = -1.0;
    WalkingPersonSample last_sample_{};
    bool                has_last_sample_  = false;
    bool                configured_       = false;

    std::string                  kinematic_toggle_topic_;
    std::vector<gz::sim::Entity> model_links_;
    bool                         initial_kinematic_     = true;
    bool                         kinematic_toggled_     = false;
    std::mutex                   toggle_mutex_;
    bool                         has_pending_kinematic_ = false;
    bool                         pending_kinematic_     = true;
    std::string                  trigger_arm_topic_;
    bool                         has_pending_arm_       = false;
    bool                         pending_arm_           = true;
    bool                         has_initial_yaw_       = false;
    double                       initial_yaw_rad_       = 0.0;
    gz::transport::Node          node_;
};

}  // namespace gazebo_sim
