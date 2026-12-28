#include "Gzs1GripperPlugin.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocity.hh>

namespace gazebo_sim
{

int64_t Gzs1GripperPlugin::steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void Gzs1GripperPlugin::Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                                  gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &)
{
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm))
    {
        gzerr << "[Gzs1GripperPlugin] must be attached to a valid model entity" << std::endl;
        return;
    }

    std::string primary_joint_name = "gripper_left_joint";
    std::string mimic_joint_name;

    if (sdf)
    {
        if (sdf->HasElement("cmd_topic")) cmd_topic_ = sdf->Get<std::string>("cmd_topic");
        if (sdf->HasElement("state_topic")) state_topic_ = sdf->Get<std::string>("state_topic");
        if (sdf->HasElement("primary_joint")) primary_joint_name = sdf->Get<std::string>("primary_joint");
        if (sdf->HasElement("mimic_joint")) mimic_joint_name = sdf->Get<std::string>("mimic_joint");
        if (sdf->HasElement("kind"))
        {
            const std::string k = sdf->Get<std::string>("kind");
            if (k == "revolute_jaw" || k == "1")
                cfg_.kind = kPluginGripperKindRevoluteJaw;
            else
                cfg_.kind = kPluginGripperKindPrismaticParallel;
        }
        if (sdf->HasElement("joint_closed")) cfg_.joint_closed = sdf->Get<double>("joint_closed");
        if (sdf->HasElement("joint_open")) cfg_.joint_open = sdf->Get<double>("joint_open");
        if (sdf->HasElement("init_joint")) cfg_.init_joint = sdf->Get<double>("init_joint");
        if (sdf->HasElement("mimic_multiplier")) cfg_.mimic_multiplier = sdf->Get<double>("mimic_multiplier");
        if (sdf->HasElement("min_phys")) cfg_.min_phys = sdf->Get<double>("min_phys");
        if (sdf->HasElement("max_phys")) cfg_.max_phys = sdf->Get<double>("max_phys");
        if (sdf->HasElement("max_speed_joint")) cfg_.max_speed_joint = sdf->Get<double>("max_speed_joint");
        if (sdf->HasElement("max_effort_phys")) cfg_.max_effort_phys = sdf->Get<double>("max_effort_phys");
        if (sdf->HasElement("kp")) cfg_.kp = sdf->Get<double>("kp");
        if (sdf->HasElement("kd")) cfg_.kd = sdf->Get<double>("kd");
        if (sdf->HasElement("sync_kp")) cfg_.sync_kp = sdf->Get<double>("sync_kp");
        if (sdf->HasElement("settling_eps_joint")) cfg_.settling_eps_joint = sdf->Get<double>("settling_eps_joint");
        if (sdf->HasElement("moving_vel_eps")) cfg_.moving_vel_eps = sdf->Get<double>("moving_vel_eps");
        if (sdf->HasElement("stall_pos_err_joint")) cfg_.stall_pos_err_joint = sdf->Get<double>("stall_pos_err_joint");
        if (sdf->HasElement("stall_vel_eps_joint")) cfg_.stall_vel_eps_joint = sdf->Get<double>("stall_vel_eps_joint");
        if (sdf->HasElement("stall_min_gap_joint")) cfg_.stall_min_gap_joint = sdf->Get<double>("stall_min_gap_joint");
        if (sdf->HasElement("stall_effort_fraction"))
            cfg_.stall_effort_fraction = sdf->Get<double>("stall_effort_fraction");
        if (sdf->HasElement("stall_debounce_s")) cfg_.stall_debounce_s = sdf->Get<double>("stall_debounce_s");
        if (sdf->HasElement("state_rate_hz")) state_rate_hz_ = std::max(1.0, sdf->Get<double>("state_rate_hz"));
    }

    primary_joint_ = model_.JointByName(ecm, primary_joint_name);
    if (primary_joint_ == gz::sim::kNullEntity)
    {
        gzerr << "[Gzs1GripperPlugin] missing primary_joint '" << primary_joint_name << "' in model '"
              << model_.Name(ecm) << "'" << std::endl;
        return;
    }

    cfg_.has_mimic_joint = !mimic_joint_name.empty();
    if (cfg_.has_mimic_joint)
    {
        mimic_joint_ = model_.JointByName(ecm, mimic_joint_name);
        if (mimic_joint_ == gz::sim::kNullEntity)
        {
            gzerr << "[Gzs1GripperPlugin] missing mimic_joint '" << mimic_joint_name << "' in model '"
                  << model_.Name(ecm) << "'" << std::endl;
            return;
        }
    }

    std::string why;
    if (!controller_.configure(cfg_, why))
    {
        gzerr << "[Gzs1GripperPlugin] invalid config: " << why << std::endl;
        return;
    }

    const auto init_joint = [&](gz::sim::Entity je, double q0) {
        if (!ecm.EntityHasComponentType(je, gz::sim::components::JointPosition::typeId))
            ecm.CreateComponent(je, gz::sim::components::JointPosition({q0}));
        if (!ecm.EntityHasComponentType(je, gz::sim::components::JointVelocity::typeId))
            ecm.CreateComponent(je, gz::sim::components::JointVelocity({0.0}));
        ecm.SetComponentData<gz::sim::components::JointPositionReset>(je, {q0});
        ecm.SetComponentData<gz::sim::components::JointForceCmd>(je, {0.0});
    };
    init_joint(primary_joint_, cfg_.init_joint);
    if (cfg_.has_mimic_joint)
    {
        init_joint(mimic_joint_, cfg_.init_joint * cfg_.mimic_multiplier);
    }

    last_out_ = controller_.step(0.0, cfg_.init_joint, 0.0, cfg_.init_joint * cfg_.mimic_multiplier, 0.0);
    state_period_ns_   = static_cast<int64_t>(std::llround(1e9 / state_rate_hz_));
    next_state_sim_ns_ = 0;
    last_sim_ns_       = 0;
    last_sim_ns_atomic_.store(0, std::memory_order_release);
    use_sim_time_clock_             = (std::getenv("GAZEBO_SIM_USE_SIM_TIME_CLOCK") != nullptr &&
                                       std::string(std::getenv("GAZEBO_SIM_USE_SIM_TIME_CLOCK")) == "1");
    lockstep_preserve_cmd_on_pause_ = (std::getenv("GAZEBO_SIM_LOCKSTEP") != nullptr &&
                                       std::string(std::getenv("GAZEBO_SIM_LOCKSTEP")) == "1");
    if (sdf && sdf->HasElement("use_sim_time_clock")) use_sim_time_clock_ = sdf->Get<bool>("use_sim_time_clock");
    if (sdf && sdf->HasElement("lockstep_preserve_cmd_on_pause"))
        lockstep_preserve_cmd_on_pause_ = sdf->Get<bool>("lockstep_preserve_cmd_on_pause");
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        sim_paused_ = false;
        pending_cmds_.clear();
    }
    state_pub_         = node_.Advertise<gz::msgs::Bytes>(state_topic_);
    node_.Subscribe(cmd_topic_, &Gzs1GripperPlugin::onGripperCmd, this);
    configured_ = true;

    gzmsg << "[Gzs1GripperPlugin] configured model=" << model_.Name(ecm) << " kind=" << cfg_.kind
          << " primary=" << primary_joint_name
          << (cfg_.has_mimic_joint ? (" mimic=" + mimic_joint_name) : "")
          << " max_effort=" << cfg_.max_effort_phys << " kp=" << cfg_.kp << " kd=" << cfg_.kd
          << " state_rate_hz=" << state_rate_hz_ << std::endl;
}

void Gzs1GripperPlugin::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm)
{
    if (!configured_) return;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        sim_paused_ = false;
        pending_cmds_.clear();
    }
    controller_.resetToInit();
    next_state_sim_ns_ = 0;
    last_sim_ns_       = 0;
    last_sim_ns_atomic_.store(0, std::memory_order_release);
    ecm.SetComponentData<gz::sim::components::JointPositionReset>(primary_joint_, {cfg_.init_joint});
    ecm.SetComponentData<gz::sim::components::JointForceCmd>(primary_joint_, {0.0});
    if (cfg_.has_mimic_joint)
    {
        ecm.SetComponentData<gz::sim::components::JointPositionReset>(
            mimic_joint_, {cfg_.init_joint * cfg_.mimic_multiplier});
        ecm.SetComponentData<gz::sim::components::JointForceCmd>(mimic_joint_, {0.0});
    }
    last_out_ = controller_.step(0.0, cfg_.init_joint, 0.0, cfg_.init_joint * cfg_.mimic_multiplier, 0.0);
}

void Gzs1GripperPlugin::onGripperCmd(const gz::msgs::Bytes &msg)
{
    PluginGripperCmdPacket pkt;
    std::string            why;
    if (!decodePluginGripperCmd(msg.data(), pkt, why))
    {
        gzwarn << "[Gzs1GripperPlugin] refused gripper_cmd: " << why << std::endl;
        return;
    }
    int64_t fresh_now_ns = steadyNowNs();
    if (use_sim_time_clock_)
    {
        const int64_t s_ns = last_sim_ns_atomic_.load(std::memory_order_acquire);
        fresh_now_ns       = s_ns > 0 ? s_ns : pkt.stamp_mono_ns;
    }
    if (!checkGripperCmdFreshness(pkt.stamp_mono_ns, fresh_now_ns, why))
    {
        gzwarn << "[Gzs1GripperPlugin] dropped gripper_cmd: " << why << std::endl;
        return;
    }
    bool dropped_paused = false;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        if (sim_paused_ && !lockstep_preserve_cmd_on_pause_)
        {
            dropped_paused = true;
        }
        else
        {
            if (pending_cmds_.size() >= 64u) pending_cmds_.pop_front();
            pending_cmds_.push_back(pkt);
        }
    }
    if (dropped_paused)
    {
        gzwarn << "[Gzs1GripperPlugin] dropped gripper_cmd while simulation is paused" << std::endl;
    }
}

void Gzs1GripperPlugin::PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm)
{
    if (!configured_) return;
    const int64_t sim_ns_pre = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (sim_ns_pre > 0) last_sim_ns_atomic_.store(sim_ns_pre, std::memory_order_release);
    if (info.paused)
    {
        if (lockstep_preserve_cmd_on_pause_) return;
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        sim_paused_ = true;
        pending_cmds_.clear();
        return;
    }

    double q_p = cfg_.init_joint;
    double v_p = 0.0;
    if (const auto *pos = ecm.Component<gz::sim::components::JointPosition>(primary_joint_);
        pos && !pos->Data().empty())
        q_p = pos->Data()[0];
    if (const auto *vel = ecm.Component<gz::sim::components::JointVelocity>(primary_joint_);
        vel && !vel->Data().empty())
        v_p = vel->Data()[0];

    double q_m = q_p * cfg_.mimic_multiplier;
    double v_m = v_p * cfg_.mimic_multiplier;
    if (cfg_.has_mimic_joint)
    {
        if (const auto *pos = ecm.Component<gz::sim::components::JointPosition>(mimic_joint_);
            pos && !pos->Data().empty())
            q_m = pos->Data()[0];
        if (const auto *vel = ecm.Component<gz::sim::components::JointVelocity>(mimic_joint_);
            vel && !vel->Data().empty())
            v_m = vel->Data()[0];
    }

    std::deque<PluginGripperCmdPacket> cmds;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        if (sim_paused_)
        {
            sim_paused_ = false;
            pending_cmds_.clear();
        }
        else
        {
            cmds.swap(pending_cmds_);
        }
    }

    const double q_eff = cfg_.has_mimic_joint ? 0.5 * (q_p + q_m / cfg_.mimic_multiplier) : q_p;
    for (const auto &pkt : cmds)
    {
        std::string why;
        if (!controller_.applyCommand(pkt.kind, pkt.target, pkt.speed_fraction, pkt.effort_fraction, q_eff,
                                      pkt.stamp_mono_ns, why))
        {
            gzwarn << "[Gzs1GripperPlugin] rejected gripper command kind=" << pkt.kind << ": " << why << std::endl;
        }
    }

    const double dt_s = std::chrono::duration<double>(info.dt).count();
    last_out_         = controller_.step(dt_s, q_p, v_p, q_m, v_m);

    ecm.SetComponentData<gz::sim::components::JointForceCmd>(primary_joint_, {last_out_.primary_effort});
    if (cfg_.has_mimic_joint)
    {
        ecm.SetComponentData<gz::sim::components::JointForceCmd>(mimic_joint_, {last_out_.mimic_effort});
    }
}

void Gzs1GripperPlugin::PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm)
{
    if (!configured_ || info.paused) return;
    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (sim_ns < last_sim_ns_)
    {
        next_state_sim_ns_ = sim_ns;
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        pending_cmds_.clear();
    }
    last_sim_ns_ = sim_ns;
    if (sim_ns < next_state_sim_ns_) return;
    next_state_sim_ns_ = sim_ns + state_period_ns_;

    double q_p = cfg_.init_joint;
    double v_p = 0.0;
    if (const auto *pos = ecm.Component<gz::sim::components::JointPosition>(primary_joint_);
        pos && !pos->Data().empty())
        q_p = pos->Data()[0];
    if (const auto *vel = ecm.Component<gz::sim::components::JointVelocity>(primary_joint_);
        vel && !vel->Data().empty())
        v_p = vel->Data()[0];

    double q_m = q_p * cfg_.mimic_multiplier;
    double v_m = v_p * cfg_.mimic_multiplier;
    if (cfg_.has_mimic_joint)
    {
        if (const auto *pos = ecm.Component<gz::sim::components::JointPosition>(mimic_joint_);
            pos && !pos->Data().empty())
            q_m = pos->Data()[0];
        if (const auto *vel = ecm.Component<gz::sim::components::JointVelocity>(mimic_joint_);
            vel && !vel->Data().empty())
            v_m = vel->Data()[0];
    }

    const double q_eff = cfg_.has_mimic_joint ? 0.5 * (q_p + q_m / cfg_.mimic_multiplier) : q_p;
    const double v_eff = cfg_.has_mimic_joint ? 0.5 * (v_p + v_m / cfg_.mimic_multiplier) : v_p;

    PluginGripperStatePacket pkt;
    pkt.sim_ns        = sim_ns;
    pkt.status_bits   = last_out_.status_bits;
    pkt.kind          = cfg_.kind;
    pkt.position_norm = controller_.jointToNorm(q_eff);
    pkt.position_phys = controller_.jointToPhys(q_eff);
    pkt.velocity_phys = controller_.jointVelToPhysVel(v_eff);
    pkt.effort_phys   = last_out_.effort_phys;
    pkt.min_phys      = cfg_.min_phys;
    pkt.max_phys      = cfg_.max_phys;

    gz::msgs::Bytes out;
    out.set_data(encodePluginGripperState(pkt));
    state_pub_.Publish(out);
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::Gzs1GripperPlugin,
              gz::sim::System,
              gazebo_sim::Gzs1GripperPlugin::ISystemConfigure,
              gazebo_sim::Gzs1GripperPlugin::ISystemPreUpdate,
              gazebo_sim::Gzs1GripperPlugin::ISystemPostUpdate,
              gazebo_sim::Gzs1GripperPlugin::ISystemReset)
