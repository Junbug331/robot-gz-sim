#include "gazebo_sim_policy/CameraCableGeometry.h"

#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocityReset.hh>
#include <sdf/Element.hh>

namespace gazebo_sim
{
namespace
{

CableVec3 toCableVec(const gz::math::Vector3d &v)
{
    return {v.X(), v.Y(), v.Z()};
}

gz::math::Vector3d toGzVec(const CableVec3 &v)
{
    return {v.x, v.y, v.z};
}

}  // namespace

class CameraCablePlugin final
    : public gz::sim::System
    , public gz::sim::ISystemConfigure
    , public gz::sim::ISystemPreUpdate
    , public gz::sim::ISystemReset
{
public:
    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &) override
    {
        model_ = gz::sim::Model(entity);
        if (!model_.Valid(ecm) || !sdf) return;

        mode_ = sdf->Get<std::string>("mode", "loose").first;
        base_link_name_ = sdf->Get<std::string>("base_link", "base_link").first;
        camera_link_name_ = sdf->Get<std::string>("camera_link", "wrist_d435_link").first;
        joint_prefix_ = sdf->Get<std::string>("joint_prefix", "camera_cable").first;
        link_prefix_ = sdf->Get<std::string>("link_prefix", "wrist_camera_cable_black_seg").first;

        loose_params_.num_segments = std::max(2, sdf->Get<int>("num_segments", 8).first);
        loose_params_.seg_length_m = std::max(0.02, sdf->Get<double>("seg_length_m", 0.115).first);
        loose_params_.floor_clearance_m = std::max(0.001, sdf->Get<double>("floor_clearance_m", 0.004).first);
        loose_params_.gravity_sag_m = std::max(0.0, sdf->Get<double>("gravity_sag_m", 0.006).first);
        loose_params_.lateral_bias_y_m = sdf->Get<double>("lateral_bias_y_m", 0.0022).first;
        loose_params_.exit_bias_m = std::max(0.0, sdf->Get<double>("exit_bias_m", 0.006).first);

        tether_params_.rest_slack_m = std::max(0.05, sdf->Get<double>("tether_rest_slack_m", 0.28).first);
        tether_params_.stiffness_n_per_m = std::max(0.0, sdf->Get<double>("tether_stiffness_n_per_m", 3.5).first);
        tether_params_.damping_n_s_per_m = std::max(0.0, sdf->Get<double>("tether_damping_n_s_per_m", 0.25).first);
        tether_params_.max_force_n = std::max(0.0, sdf->Get<double>("tether_max_force_n", 0.35).first);
        tether_params_.keepout_force_n = std::max(0.0, sdf->Get<double>("keepout_force_n", 0.25).first);

        anchor_in_base_ = sdf->Get<gz::math::Vector3d>("anchor_in_base", {-0.195, 0.105, 0.065}).first;
        cam_port_in_cam_ = sdf->Get<gz::math::Vector3d>("cam_port_in_camera", {-0.011, -0.070, 0.0}).first;
        cam_exit_dir_in_cam_ = sdf->Get<gz::math::Vector3d>("cam_exit_dir_in_camera", {0.0, -1.0, 0.0}).first;

        base_link_ = model_.LinkByName(ecm, base_link_name_);
        camera_link_ = model_.LinkByName(ecm, camera_link_name_);
        if (base_link_ == gz::sim::kNullEntity || camera_link_ == gz::sim::kNullEntity)
        {
            gzwarn << "[CameraCablePlugin] missing base_link or camera_link on model '"
                   << model_.Name(ecm) << "'; disabling plugin" << std::endl;
            return;
        }

        const int n = loose_params_.num_segments;
        yaw_joints_.reserve(static_cast<std::size_t>(n));
        pitch_joints_.reserve(static_cast<std::size_t>(n));
        seg_links_.reserve(static_cast<std::size_t>(n));

        for (int i = 0; i < n; ++i)
        {
            const std::string yj_name = joint_prefix_ + "_yaw_" + std::to_string(i);
            const std::string pj_name = joint_prefix_ + "_pitch_" + std::to_string(i);
            const std::string lk_name = link_prefix_ + "_" + std::to_string(i);
            const gz::sim::Entity yj = model_.JointByName(ecm, yj_name);
            const gz::sim::Entity pj = model_.JointByName(ecm, pj_name);
            const gz::sim::Entity lk = model_.LinkByName(ecm, lk_name);
            if (yj == gz::sim::kNullEntity || pj == gz::sim::kNullEntity || lk == gz::sim::kNullEntity)
            {
                gzwarn << "[CameraCablePlugin] missing cable entity at seg " << i << " on model '"
                       << model_.Name(ecm) << "'; disabling plugin" << std::endl;
                yaw_joints_.clear();
                pitch_joints_.clear();
                seg_links_.clear();
                return;
            }
            yaw_joints_.push_back(yj);
            pitch_joints_.push_back(pj);
            seg_links_.push_back(lk);
        }

        if (mode_ == "loose_contact")
        {
            for (const auto lk_ent : seg_links_)
            {
                gz::sim::Link(lk_ent).EnableVelocityChecks(ecm, true);
            }
        }
        else
        {
            nodes_.reserve(static_cast<std::size_t>(n + 1));
            angles_.reserve(static_cast<std::size_t>(n));
        }

        configured_ = true;
        gzmsg << "[CameraCablePlugin] ready on model=" << model_.Name(ecm)
              << " mode=" << mode_ << " segments=" << n << std::endl;
    }

    void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
    {
        nodes_.clear();
        contact_initialized_ = false;
        last_sim_s_ = -1.0;
    }

    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
    {
        if (!configured_ || info.paused) return;

        const double sim_s = std::chrono::duration<double>(info.simTime).count();
        if (!std::isfinite(sim_s)) return;
        if (last_sim_s_ >= 0.0 && sim_s < last_sim_s_)
        {
            nodes_.clear();
            contact_initialized_ = false;
        }
        last_sim_s_ = sim_s;

        const gz::math::Pose3d world_T_base = gz::sim::worldPose(base_link_, ecm);
        const gz::math::Pose3d world_T_cam = gz::sim::worldPose(camera_link_, ecm);
        const gz::math::Pose3d base_T_world = world_T_base.Inverse();

        if (mode_ == "loose")
        {
            stepKinematicLoose(world_T_base, base_T_world, world_T_cam, ecm);
        }
        else if (mode_ == "loose_contact")
        {
            stepDynamicLooseContact(world_T_base, base_T_world, world_T_cam, ecm);
        }
    }

private:
    void stepKinematicLoose(const gz::math::Pose3d &world_T_base,
                            const gz::math::Pose3d &base_T_world,
                            const gz::math::Pose3d &world_T_cam,
                            gz::sim::EntityComponentManager &ecm)
    {
        const gz::math::Vector3d p_cam_world = world_T_cam.CoordPositionAdd(cam_port_in_cam_);
        const gz::math::Vector3d p_cam_base = base_T_world.CoordPositionAdd(p_cam_world);
        const gz::math::Vector3d e_dir_world = world_T_cam.Rot().RotateVector(cam_exit_dir_in_cam_);
        const gz::math::Vector3d e_dir_base = base_T_world.Rot().RotateVector(e_dir_world);
        const gz::math::Vector3d g_dir_base = base_T_world.Rot().RotateVector({0.0, 0.0, -1.0});
        const double floor_z_base = -world_T_base.Pos().Z();

        solveLooseCableNodes(toCableVec(anchor_in_base_),
                             toCableVec(p_cam_base),
                             toCableVec(e_dir_base),
                             floor_z_base,
                             toCableVec(g_dir_base),
                             loose_params_,
                             nodes_);
        solveChainGimbalAngles(nodes_, angles_);

        const std::size_t n = std::min(angles_.size(), yaw_joints_.size());
        for (std::size_t i = 0; i < n; ++i)
        {
            ecm.SetComponentData<gz::sim::components::JointPositionReset>(yaw_joints_[i], {angles_[i].yaw_rad});
            ecm.SetComponentData<gz::sim::components::JointPositionReset>(pitch_joints_[i], {angles_[i].pitch_rad});
            ecm.SetComponentData<gz::sim::components::JointVelocityReset>(yaw_joints_[i], {0.0});
            ecm.SetComponentData<gz::sim::components::JointVelocityReset>(pitch_joints_[i], {0.0});
        }
    }

    void stepDynamicLooseContact(const gz::math::Pose3d &world_T_base,
                                 const gz::math::Pose3d &base_T_world,
                                 const gz::math::Pose3d &world_T_cam,
                                 gz::sim::EntityComponentManager &ecm)
    {
        if (!contact_initialized_)
        {
            // Initialize passive hanging chain along the floor-clamped, chassis-clear catenary
            // reversed from camera port -> floor beside left wheel (zero underground penetration!).
            const gz::math::Pose3d cam_T_world = world_T_cam.Inverse();
            const gz::math::Vector3d p_cam_world = world_T_cam.CoordPositionAdd(cam_port_in_cam_);
            const gz::math::Vector3d p_cam_base = base_T_world.CoordPositionAdd(p_cam_world);
            const gz::math::Vector3d e_dir_world = world_T_cam.Rot().RotateVector(cam_exit_dir_in_cam_);
            const gz::math::Vector3d e_dir_base = base_T_world.Rot().RotateVector(e_dir_world);
            const gz::math::Vector3d g_dir_base = base_T_world.Rot().RotateVector({0.0, 0.0, -1.0});
            const double floor_z_base = -world_T_base.Pos().Z();

            LooseCableParams init_p = loose_params_;
            init_p.floor_clearance_m = std::max(0.018, loose_params_.floor_clearance_m);
            std::vector<CableVec3> nodes_base;
            solveLooseCableNodes(toCableVec(anchor_in_base_),
                                 toCableVec(p_cam_base),
                                 toCableVec(e_dir_base),
                                 floor_z_base,
                                 toCableVec(g_dir_base),
                                 init_p,
                                 nodes_base);

            // Reverse node order (camera port -> hanging tail) and express in camera_link frame.
            nodes_.clear();
            nodes_.reserve(nodes_base.size());
            for (std::size_t idx = nodes_base.size(); idx > 0u; --idx)
            {
                const gz::math::Vector3d pb = toGzVec(nodes_base[idx - 1u]);
                const gz::math::Vector3d pw = world_T_base.CoordPositionAdd(pb);
                const gz::math::Vector3d pc = cam_T_world.CoordPositionAdd(pw);
                nodes_.push_back(toCableVec(pc));
            }
            solveChainGimbalAngles(nodes_, angles_);
            const std::size_t cnt = std::min(angles_.size(), yaw_joints_.size());
            for (std::size_t i = 0; i < cnt; ++i)
            {
                ecm.SetComponentData<gz::sim::components::JointPositionReset>(yaw_joints_[i], {angles_[i].yaw_rad});
                ecm.SetComponentData<gz::sim::components::JointPositionReset>(pitch_joints_[i], {angles_[i].pitch_rad});
                ecm.SetComponentData<gz::sim::components::JointVelocityReset>(yaw_joints_[i], {0.0});
                ecm.SetComponentData<gz::sim::components::JointVelocityReset>(pitch_joints_[i], {0.0});
            }
            contact_initialized_ = true;
            return;
        }

        const gz::math::Vector3d p_anchor_world = world_T_base.CoordPositionAdd(anchor_in_base_);
        const gz::math::Vector3d base_y_world = world_T_base.Rot().RotateVector({0.0, 1.0, 0.0});

        // Apply bounded Pi-port tether to the bottom tail link and soft chassis keep-out to all hanging links.
        for (std::size_t i = 0; i < seg_links_.size(); ++i)
        {
            const gz::sim::Entity lk_ent = seg_links_[i];
            gz::sim::Link link(lk_ent);
            const gz::math::Pose3d world_T_seg = gz::sim::worldPose(lk_ent, ecm);
            const gz::math::Vector3d tip_local{loose_params_.seg_length_m * 0.5, 0.0, 0.0};
            const gz::math::Vector3d p_seg_world = world_T_seg.CoordPositionAdd(tip_local);
            const gz::math::Vector3d p_seg_base = base_T_world.CoordPositionAdd(p_seg_world);
            const gz::math::Vector3d v_seg_world =
                link.WorldLinearVelocity(ecm).value_or(gz::math::Vector3d::Zero);

            const bool is_tail = (i + 1u == seg_links_.size());
            CableTetherParams tp = tether_params_;
            if (!is_tail)
            {
                // Intermediate segments only receive soft chassis keep-out, never tail tether pull.
                tp.stiffness_n_per_m = 0.0;
                tp.max_force_n = 0.0;
            }
            const CableVec3 f_world = computeCableTetherForce(toCableVec(p_seg_world),
                                                              toCableVec(v_seg_world),
                                                              toCableVec(p_anchor_world),
                                                              toCableVec(p_seg_base),
                                                              toCableVec(base_y_world),
                                                              tp);
            if (cableNormSq(f_world) > 1e-10)
            {
                link.AddWorldForce(ecm, toGzVec(f_world));
            }
        }
    }

    gz::sim::Model               model_{gz::sim::kNullEntity};
    std::string                  mode_{"loose"};
    std::string                  base_link_name_{"base_link"};
    std::string                  camera_link_name_{"wrist_d435_link"};
    std::string                  joint_prefix_{"camera_cable"};
    std::string                  link_prefix_{"wrist_camera_cable_black_seg"};
    gz::math::Vector3d           anchor_in_base_{-0.195, 0.105, 0.065};
    gz::math::Vector3d           cam_port_in_cam_{-0.011, -0.070, 0.0};
    gz::math::Vector3d           cam_exit_dir_in_cam_{0.0, -1.0, 0.0};
    LooseCableParams             loose_params_{};
    CableTetherParams            tether_params_{};
    gz::sim::Entity              base_link_{gz::sim::kNullEntity};
    gz::sim::Entity              camera_link_{gz::sim::kNullEntity};
    std::vector<gz::sim::Entity> yaw_joints_;
    std::vector<gz::sim::Entity> pitch_joints_;
    std::vector<gz::sim::Entity> seg_links_;
    std::vector<CableVec3>       nodes_;
    std::vector<GimbalAngle>     angles_;
    bool                         configured_{false};
    bool                         contact_initialized_{false};
    double                       last_sim_s_{-1.0};
};

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::CameraCablePlugin,
              gz::sim::System,
              gazebo_sim::CameraCablePlugin::ISystemConfigure,
              gazebo_sim::CameraCablePlugin::ISystemPreUpdate,
              gazebo_sim::CameraCablePlugin::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::CameraCablePlugin, "gazebo_sim::CameraCablePlugin")
