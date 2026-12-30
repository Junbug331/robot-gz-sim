#include "BodyDisturbancePlugin.h"

#include <chrono>
#include <cmath>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Inertial.hh>

namespace gazebo_sim
{

void BodyDisturbancePlugin::Configure(const gz::sim::Entity &entity,
                                      const std::shared_ptr<const sdf::Element> &sdf,
                                      gz::sim::EntityComponentManager &ecm,
                                      gz::sim::EventManager &)
{
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm))
    {
        gzerr << "[BodyDisturbancePlugin] must be attached to a valid model entity" << std::endl;
        return;
    }
    if (sdf)
    {
        base_link_name_ = sdf->Get<std::string>("base_link", base_link_name_).first;
        topic_          = sdf->Get<std::string>("topic", topic_).first;
    }
    base_link_ = model_.LinkByName(ecm, base_link_name_);
    if (base_link_ == gz::sim::kNullEntity)
    {
        gzerr << "[BodyDisturbancePlugin] link '" << base_link_name_ << "' not found in model '"
              << model_.Name(ecm) << "'" << std::endl;
        return;
    }

    node_.Subscribe(topic_, &BodyDisturbancePlugin::onDisturbanceMsg, this);
    gzmsg << "[BodyDisturbancePlugin] ready on model=" << model_.Name(ecm)
          << " link=" << base_link_name_ << " topic=" << topic_ << std::endl;
}

void BodyDisturbancePlugin::onDisturbanceMsg(const gz::msgs::StringMsg &msg)
{
    BodyDisturbanceCommand parsed{};
    std::string            why;
    if (!parseBodyDisturbanceCommand(msg.data(), parsed, why))
    {
        gzwarn << "[BodyDisturbancePlugin] rejected payload '" << msg.data() << "': " << why << std::endl;
        return;
    }
    {
        std::lock_guard<std::mutex> lock(cmd_mtx_);
        pending_cmd_ = parsed;
    }
    has_pending_.store(true, std::memory_order_release);
    active_hint_.store(true, std::memory_order_release);
}

BodyDisturbanceInertia BodyDisturbancePlugin::resolveInertia(const gz::sim::EntityComponentManager &ecm) const
{
    BodyDisturbanceInertia out{};
    const auto            *inertial = ecm.Component<gz::sim::components::Inertial>(base_link_);
    if (inertial)
    {
        const double m = inertial->Data().MassMatrix().Mass();
        if (std::isfinite(m) && m > 0.5) out.mass_kg = m;
        const auto moi = inertial->Data().MassMatrix().DiagonalMoments();
        if (std::isfinite(moi.X()) && moi.X() > 0.01) out.ixx = moi.X();
        if (std::isfinite(moi.Y()) && moi.Y() > 0.01) out.iyy = moi.Y();
        if (std::isfinite(moi.Z()) && moi.Z() > 0.01) out.izz = moi.Z();
    }
    return out;
}

void BodyDisturbancePlugin::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &)
{
    {
        std::lock_guard<std::mutex> lock(cmd_mtx_);
        pending_cmd_ = BodyDisturbanceCommand{};
    }
    has_pending_.store(false, std::memory_order_release);
    active_hint_.store(false, std::memory_order_release);
    controller_.reset();
    last_sim_s_ = 0.0;
}

void BodyDisturbancePlugin::PreUpdate(const gz::sim::UpdateInfo &info,
                                      gz::sim::EntityComponentManager &ecm)
{
    if (info.paused || base_link_ == gz::sim::kNullEntity) return;
    if (!active_hint_.load(std::memory_order_acquire)) return;

    const double sim_s = std::chrono::duration<double>(info.simTime).count();
    const double dt_s  = std::chrono::duration<double>(info.dt).count();
    if (!std::isfinite(sim_s) || !std::isfinite(dt_s) || dt_s <= 0.0) return;

    if (last_sim_s_ > 0.0 && sim_s < last_sim_s_)
    {
        controller_.reset();
    }
    last_sim_s_ = sim_s;

    if (has_pending_.exchange(false, std::memory_order_acq_rel))
    {
        BodyDisturbanceCommand cmd{};
        {
            std::lock_guard<std::mutex> lock(cmd_mtx_);
            cmd = pending_cmd_;
        }
        controller_.start(cmd);
        if (controller_.active() && !velocity_checks_enabled_)
        {
            gz::sim::Link(base_link_).EnableVelocityChecks(ecm, true);
            velocity_checks_enabled_ = true;
        }
        gzmsg << "[BodyDisturbancePlugin] sim_s=" << sim_s
              << " kind=" << static_cast<int>(cmd.kind)
              << " dur=" << cmd.duration_s << "s" << std::endl;
    }

    if (!controller_.active())
    {
        active_hint_.store(false, std::memory_order_release);
        return;
    }

    gz::sim::Link link(base_link_);
    const gz::math::Pose3d world_T_link = gz::sim::worldPose(base_link_, ecm);
    const auto             lin_v        = link.WorldLinearVelocity(ecm).value_or(gz::math::Vector3d::Zero);
    const auto             ang_v        = link.WorldAngularVelocity(ecm).value_or(gz::math::Vector3d::Zero);

    BodyDisturbancePoseState ps{};
    ps.x_m   = world_T_link.Pos().X();
    ps.y_m   = world_T_link.Pos().Y();
    ps.z_m   = world_T_link.Pos().Z();
    ps.roll  = world_T_link.Rot().Roll();
    ps.pitch = world_T_link.Rot().Pitch();
    ps.yaw   = world_T_link.Rot().Yaw();
    ps.vx_w  = lin_v.X();
    ps.vy_w  = lin_v.Y();
    ps.vz_w  = lin_v.Z();
    ps.wx_w  = ang_v.X();
    ps.wy_w  = ang_v.Y();
    ps.wz_w  = ang_v.Z();

    const BodyDisturbanceInertia inertia = resolveInertia(ecm);
    const BodyDisturbanceWrench  w       = controller_.step(sim_s, dt_s, inertia, ps);
    if (!w.active)
    {
        active_hint_.store(false, std::memory_order_release);
        return;
    }

    link.AddWorldWrench(ecm,
                        gz::math::Vector3d(w.fx_w, w.fy_w, w.fz_w),
                        gz::math::Vector3d(w.tx_w, w.ty_w, w.tz_w),
                        gz::math::Vector3d(0.0, 0.0, w.app_offset_z_m));
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::BodyDisturbancePlugin,
              gz::sim::System,
              gazebo_sim::BodyDisturbancePlugin::ISystemConfigure,
              gazebo_sim::BodyDisturbancePlugin::ISystemPreUpdate,
              gazebo_sim::BodyDisturbancePlugin::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::BodyDisturbancePlugin, "gazebo_sim::BodyDisturbancePlugin")
