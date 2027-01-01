#include "Gzs1ArmPlugin.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <sstream>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>

namespace gazebo_sim
{
namespace
{

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

std::vector<std::string> splitWords(const std::string &s)
{
    std::istringstream       iss(s);
    std::vector<std::string> out;
    std::string              tok;
    while (iss >> tok) out.push_back(tok);
    return out;
}

std::vector<double> parseDegList(const std::string &s, std::size_t n, double fallback_deg)
{
    std::istringstream  iss(s);
    std::vector<double> out;
    double              v = 0.0;
    while (iss >> v) out.push_back(v * kDegToRad);
    if (out.size() != n) out.assign(n, fallback_deg * kDegToRad);
    return out;
}

std::vector<double> parseDoubleList(const std::string &s, std::size_t n, double fallback)
{
    std::istringstream  iss(s);
    std::vector<double> out;
    double              v = 0.0;
    while (iss >> v) out.push_back(v);
    if (out.size() == 1u && n > 1u) out.assign(n, out[0]);
    if (out.size() != n) out.assign(n, fallback);
    return out;
}

bool parseStrictDegList(const std::string &s, std::size_t n, double max_abs_deg, std::vector<double> &out,
                        std::string &why)
{
    std::istringstream iss(s);
    out.clear();
    std::string tok;
    while (iss >> tok)
    {
        char  *end = nullptr;
        double v   = std::strtod(tok.c_str(), &end);
        if (end == tok.c_str() || *end != '\0' || !std::isfinite(v) || std::abs(v) > max_abs_deg)
        {
            why = "invalid angle token '" + tok + "' (must be finite in [-" + std::to_string(max_abs_deg) + ", " +
                  std::to_string(max_abs_deg) + "] deg)";
            return false;
        }
        out.push_back(v * kDegToRad);
    }
    if (out.size() != n)
    {
        why = "expected " + std::to_string(n) + " values, got " + std::to_string(out.size());
        return false;
    }
    return true;
}

}  // namespace

int64_t Gzs1ArmPlugin::steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void Gzs1ArmPlugin::Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                              gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &)
{
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm))
    {
        gzerr << "[Gzs1ArmPlugin] must be attached to a valid model entity" << std::endl;
        return;
    }

    std::vector<std::string> joint_names = {"arm_j1", "arm_j2", "arm_j3", "arm_j4", "arm_j5", "arm_j6"};
    std::string              init_deg_str = "0 -90 110 -110 -90 0";
    std::string              min_deg_str  = "-175 -175 -175 -175 -175 -175";
    std::string              max_deg_str  = "175 175 175 175 175 175";
    std::string              vel_deg_str  = "180 180 180 180 180 180";
    std::string              acc_deg_str  = "180 180 180 180 180 180";

    std::string self_collision_profile;
    double      self_collision_margin_m = 0.002;
    std::string torque_kp_str;
    std::string torque_kd_str;
    std::string torque_ki_str;
    std::string max_effort_str;
    std::string joint_zero_offset_deg_str;
    bool        limits_in_reported_frame = false;
    if (sdf)
    {
        if (sdf->HasElement("model_id")) model_id_ = sdf->Get<std::string>("model_id");
        if (sdf->HasElement("cmd_topic")) cmd_topic_ = sdf->Get<std::string>("cmd_topic");
        if (sdf->HasElement("state_topic")) state_topic_ = sdf->Get<std::string>("state_topic");
        if (sdf->HasElement("joint_names"))
        {
            const auto parsed = splitWords(sdf->Get<std::string>("joint_names"));
            if (!parsed.empty()) joint_names = parsed;
        }
        if (sdf->HasElement("init_pos_deg")) init_deg_str = sdf->Get<std::string>("init_pos_deg");
        if (sdf->HasElement("joint_zero_offset_deg"))
            joint_zero_offset_deg_str = sdf->Get<std::string>("joint_zero_offset_deg");
        if (sdf->HasElement("joint_limits_in_reported_frame"))
            limits_in_reported_frame = sdf->Get<bool>("joint_limits_in_reported_frame");
        if (sdf->HasElement("min_deg")) min_deg_str = sdf->Get<std::string>("min_deg");
        if (sdf->HasElement("max_deg")) max_deg_str = sdf->Get<std::string>("max_deg");
        if (sdf->HasElement("max_vel_deg_s")) vel_deg_str = sdf->Get<std::string>("max_vel_deg_s");
        if (sdf->HasElement("max_accel_deg_s2")) acc_deg_str = sdf->Get<std::string>("max_accel_deg_s2");
        if (sdf->HasElement("kp")) cfg_.kp = std::max(1.0, sdf->Get<double>("kp"));
        if (sdf->HasElement("overtravel_deg"))
            cfg_.overtravel_rad = std::max(0.0, sdf->Get<double>("overtravel_deg")) * kDegToRad;
        if (sdf->HasElement("use_torque_control")) use_torque_control_ = sdf->Get<bool>("use_torque_control");
        if (sdf->HasElement("freewheel_when_disabled"))
            freewheel_when_disabled_ = sdf->Get<bool>("freewheel_when_disabled");
        if (sdf->HasElement("torque_kp")) torque_kp_str = sdf->Get<std::string>("torque_kp");
        if (sdf->HasElement("torque_kd")) torque_kd_str = sdf->Get<std::string>("torque_kd");
        if (sdf->HasElement("torque_ki")) torque_ki_str = sdf->Get<std::string>("torque_ki");
        if (sdf->HasElement("max_effort_nm")) max_effort_str = sdf->Get<std::string>("max_effort_nm");
        if (sdf->HasElement("settling_pos_eps_rad"))
            cfg_.settling_pos_eps_rad = std::max(0.0, sdf->Get<double>("settling_pos_eps_rad"));
        if (sdf->HasElement("max_following_error_rad"))
            cfg_.max_following_error_rad = std::max(0.0, sdf->Get<double>("max_following_error_rad"));
        if (sdf->HasElement("following_error_debounce_s"))
            cfg_.following_error_debounce_s = std::max(0.0, sdf->Get<double>("following_error_debounce_s"));
        if (sdf->HasElement("state_rate_hz")) state_rate_hz_ = std::max(1.0, sdf->Get<double>("state_rate_hz"));
        if (sdf->HasElement("joint_pos_noise_std_rad"))
            sensor_cfg_.pos_noise_std_rad = std::max(0.0, sdf->Get<double>("joint_pos_noise_std_rad"));
        if (sdf->HasElement("joint_vel_noise_std_rad_s"))
            sensor_cfg_.vel_noise_std_rad_s = std::max(0.0, sdf->Get<double>("joint_vel_noise_std_rad_s"));
        if (sdf->HasElement("joint_backlash_half_rad"))
            sensor_cfg_.backlash_half_rad = std::max(0.0, sdf->Get<double>("joint_backlash_half_rad"));
        if (sdf->HasElement("joint_encoder_ticks_per_rev"))
            sensor_cfg_.encoder_ticks_per_rev = sdf->Get<unsigned int>("joint_encoder_ticks_per_rev");
        if (sdf->HasElement("joint_stationary_vel_eps_rad_s"))
            sensor_cfg_.stationary_vel_eps_rad_s = std::max(0.0, sdf->Get<double>("joint_stationary_vel_eps_rad_s"));
        if (sdf->HasElement("rng_seed")) rng_seed_ = sdf->Get<unsigned int>("rng_seed");
        if (sdf->HasElement("enable_self_collision_guard"))
            enable_self_collision_guard_ = sdf->Get<bool>("enable_self_collision_guard");
        if (sdf->HasElement("self_collision_profile"))
            self_collision_profile = sdf->Get<std::string>("self_collision_profile");
        if (sdf->HasElement("self_collision_margin_m"))
            self_collision_margin_m = std::max(0.0, sdf->Get<double>("self_collision_margin_m"));
    }

    const std::size_t n = joint_names.size();
    joints_.clear();
    joints_.reserve(n);
    for (const std::string &jname : joint_names)
    {
        const gz::sim::Entity je = model_.JointByName(ecm, jname);
        if (je == gz::sim::kNullEntity)
        {
            gzerr << "[Gzs1ArmPlugin] missing joint '" << jname << "' in model '" << model_.Name(ecm) << "'"
                  << std::endl;
            return;
        }
        joints_.push_back(je);
    }

    cfg_.init_pos_rad     = parseDegList(init_deg_str, n, 0.0);
    cfg_.min_rad          = parseDegList(min_deg_str, n, -175.0);
    cfg_.max_rad          = parseDegList(max_deg_str, n, 175.0);
    cfg_.max_vel_rad_s    = parseDegList(vel_deg_str, n, 180.0);
    cfg_.max_accel_rad_s2 = parseDegList(acc_deg_str, n, 180.0);
    joint_zero_offset_rad_.assign(n, 0.0);
    has_joint_zero_offset_ = false;
    if (!joint_zero_offset_deg_str.empty())
    {
        std::string off_why;
        if (!parseStrictDegList(joint_zero_offset_deg_str, n, 180.0, joint_zero_offset_rad_, off_why))
        {
            gzerr << "[Gzs1ArmPlugin] invalid joint_zero_offset_deg: " << off_why << std::endl;
            return;
        }
        for (double v : joint_zero_offset_rad_)
        {
            if (std::abs(v) > 1e-12) has_joint_zero_offset_ = true;
        }
        if (has_joint_zero_offset_)
        {
            const double over = std::max(0.0, cfg_.overtravel_rad);
            for (std::size_t i = 0; i < n; ++i)
            {
                if (limits_in_reported_frame)
                {
                    // Shift soft stops with the zero offset so limits stay symmetric about reported zero.
                    cfg_.min_rad[i] -= joint_zero_offset_rad_[i];
                    cfg_.max_rad[i] -= joint_zero_offset_rad_[i];
                }
                cfg_.init_pos_rad[i] -= joint_zero_offset_rad_[i];
                if (cfg_.init_pos_rad[i] < cfg_.min_rad[i] - over - 1e-6 ||
                    cfg_.init_pos_rad[i] > cfg_.max_rad[i] + over + 1e-6)
                {
                    gzerr << "[Gzs1ArmPlugin] init_pos_deg minus joint_zero_offset_deg places joint " << i
                          << " outside physical limits [" << (cfg_.min_rad[i] - over) / kDegToRad << ", "
                          << (cfg_.max_rad[i] + over) / kDegToRad << "] deg" << std::endl;
                    return;
                }
            }
        }
    }
    controller_.configure(cfg_);
    prev_freewheel_   = false;
    prev_safety_stop_ = false;
    last_effort_nm_.assign(n, 0.0);
    if (use_torque_control_)
    {
        torque_cfg_.kp            = parseDoubleList(torque_kp_str, n, 20.0);
        torque_cfg_.kd            = parseDoubleList(torque_kd_str, n, 0.5);
        torque_cfg_.ki            = parseDoubleList(torque_ki_str, n, 20.0);
        torque_cfg_.max_effort_nm = parseDoubleList(max_effort_str, n, 5.0);
        std::string torque_why;
        if (!torque_ctrl_.configure(torque_cfg_, torque_why))
        {
            gzerr << "[Gzs1ArmPlugin] invalid torque control config: " << torque_why << std::endl;
            return;
        }
    }
    self_collision_protective_stop_ = false;
    if (enable_self_collision_guard_)
    {
        const std::string profile_key = self_collision_profile.empty() ? model_id_ : self_collision_profile;
        self_collision_guard_.configureByName(profile_key, self_collision_margin_m);
    }
    const char *seed_source = "explicit";
    if (rng_seed_ == 0u)
    {
        uint32_t env_seed = 0u;
        if (parseEnvSeed32("GAZEBO_SIM_SEED_ARM", env_seed))
        {
            rng_seed_   = env_seed;
            seed_source = "launch";
        }
        else
        {
            bool from_entropy = false;
            rng_seed_         = resolveSeed32(0u, &from_entropy);
            seed_source       = from_entropy ? "entropy" : "explicit";
        }
    }
    std::string sensor_why;
    if (!sensor_model_.configure(n, sensor_cfg_, sensor_why, rng_seed_))
    {
        gzerr << "[Gzs1ArmPlugin] invalid joint sensor config: " << sensor_why << std::endl;
        return;
    }

    for (std::size_t i = 0; i < n; ++i)
    {
        const double q0 = cfg_.init_pos_rad[i];
        if (!ecm.EntityHasComponentType(joints_[i], gz::sim::components::JointPosition::typeId))
            ecm.CreateComponent(joints_[i], gz::sim::components::JointPosition({q0}));
        if (!ecm.EntityHasComponentType(joints_[i], gz::sim::components::JointVelocity::typeId))
            ecm.CreateComponent(joints_[i], gz::sim::components::JointVelocity({0.0}));
        ecm.SetComponentData<gz::sim::components::JointPositionReset>(joints_[i], {q0});
        if (use_torque_control_)
        {
            if (ecm.EntityHasComponentType(joints_[i], gz::sim::components::JointVelocityCmd::typeId))
                ecm.RemoveComponent<gz::sim::components::JointVelocityCmd>(joints_[i]);
            ecm.SetComponentData<gz::sim::components::JointForceCmd>(joints_[i], {0.0});
        }
        else
        {
            ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(joints_[i], {0.0});
        }
    }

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
    node_.Subscribe(cmd_topic_, &Gzs1ArmPlugin::onArmCmd, this);
    configured_ = true;

    gzmsg << "[Gzs1ArmPlugin] configured model=" << model_.Name(ecm) << " model_id=" << model_id_
          << " joints=" << n << " mode=" << (use_torque_control_ ? "torque" : "velocity") << " kp=" << cfg_.kp
          << " state_rate_hz=" << state_rate_hz_ << " rng_seed=" << rng_seed_ << "(" << seed_source << ")"
          << (has_joint_zero_offset_ ? (" joint_zero_offset_deg=\"" + joint_zero_offset_deg_str + "\"") : "")
          << std::endl;
}

void Gzs1ArmPlugin::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm)
{
    if (!configured_) return;
    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        sim_paused_ = false;
        pending_cmds_.clear();
    }
    controller_.resetToInit();
    prev_freewheel_   = false;
    prev_safety_stop_ = false;
    if (use_torque_control_) torque_ctrl_.reset();
    last_effort_nm_.assign(joints_.size(), 0.0);
    self_collision_protective_stop_ = false;
    sensor_model_.reset(rng_seed_);
    next_state_sim_ns_ = 0;
    last_sim_ns_       = 0;
    last_sim_ns_atomic_.store(0, std::memory_order_release);
    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
        ecm.SetComponentData<gz::sim::components::JointPositionReset>(joints_[i], {cfg_.init_pos_rad[i]});
        if (use_torque_control_)
        {
            if (ecm.EntityHasComponentType(joints_[i], gz::sim::components::JointVelocityCmd::typeId))
                ecm.RemoveComponent<gz::sim::components::JointVelocityCmd>(joints_[i]);
            ecm.SetComponentData<gz::sim::components::JointForceCmd>(joints_[i], {0.0});
        }
        else
        {
            ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(joints_[i], {0.0});
        }
    }
}

void Gzs1ArmPlugin::onArmCmd(const gz::msgs::Bytes &msg)
{
    PluginArmCmdPacket pkt;
    std::string        why;
    if (!decodePluginArmCmd(msg.data(), pkt, why))
    {
        gzwarn << "[Gzs1ArmPlugin] refused arm_cmd: " << why << std::endl;
        return;
    }
    int64_t fresh_now_ns = steadyNowNs();
    if (use_sim_time_clock_)
    {
        const int64_t s_ns = last_sim_ns_atomic_.load(std::memory_order_acquire);
        fresh_now_ns       = s_ns > 0 ? s_ns : pkt.stamp_mono_ns;
    }
    if (!checkArmCmdFreshness(pkt.stamp_mono_ns, fresh_now_ns, why))
    {
        gzwarn << "[Gzs1ArmPlugin] dropped arm_cmd: " << why << std::endl;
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
            pending_cmds_.push_back(std::move(pkt));
        }
    }
    if (dropped_paused)
    {
        gzwarn << "[Gzs1ArmPlugin] dropped arm_cmd while simulation is paused" << std::endl;
    }
}

void Gzs1ArmPlugin::PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm)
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
    const std::size_t   n = joints_.size();
    std::vector<double> q_meas(n, 0.0);
    std::vector<double> q_vel(n, 0.0);
    for (std::size_t i = 0; i < n; ++i)
    {
        if (const auto *pos = ecm.Component<gz::sim::components::JointPosition>(joints_[i]);
            pos && !pos->Data().empty())
            q_meas[i] = pos->Data()[0];
        if (const auto *vel = ecm.Component<gz::sim::components::JointVelocity>(joints_[i]);
            vel && !vel->Data().empty())
            q_vel[i] = vel->Data()[0];
    }

    std::deque<PluginArmCmdPacket> cmds;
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
    for (const auto &pkt : cmds)
    {
        std::string         why;
        std::vector<double> target_phys;
        const auto         &target_for_ctrl = [&]() -> const std::vector<double> & {
            if (has_joint_zero_offset_ && pkt.kind == kPluginArmCmdMoveJoints && pkt.target_rad.size() == n)
            {
                target_phys.resize(n);
                for (std::size_t i = 0; i < n; ++i) target_phys[i] = pkt.target_rad[i] - joint_zero_offset_rad_[i];
                return target_phys;
            }
            return pkt.target_rad;
        }();
        if (enable_self_collision_guard_ && pkt.kind == kPluginArmCmdClearFault)
        {
            self_collision_protective_stop_ = false;
        }
        if (enable_self_collision_guard_ && self_collision_protective_stop_ &&
            (pkt.kind == kPluginArmCmdEnable || pkt.kind == kPluginArmCmdMoveJoints))
        {
            gzwarn << "[Gzs1ArmPlugin] rejected arm command kind=" << pkt.kind
                   << ": self-collision protective stop is latched (clear fault first)" << std::endl;
            continue;
        }
        if (enable_self_collision_guard_ && pkt.kind == kPluginArmCmdMoveJoints)
        {
            ArmSelfCollisionResult col_res;
            if (!self_collision_guard_.checkJointPath(q_meas, target_for_ctrl, 16u, col_res))
            {
                gzwarn << "[Gzs1ArmPlugin] rejected self-colliding arm target: " << col_res.link_a << " <-> "
                       << col_res.link_b << " clearance=" << col_res.min_clearance_m << " m" << std::endl;
                continue;
            }
        }
        if (!controller_.applyCommand(pkt.kind, pkt.scalar, target_for_ctrl, q_meas, why))
        {
            gzwarn << "[Gzs1ArmPlugin] rejected arm command kind=" << pkt.kind << ": " << why << std::endl;
        }
    }

    if (enable_self_collision_guard_ && controller_.enabled() && !self_collision_protective_stop_)
    {
        ArmSelfCollisionResult col_res;
        if (!self_collision_guard_.checkJointPositions(q_meas, col_res))
        {
            self_collision_protective_stop_ = true;
            std::string stop_why;
            controller_.applyCommand(kPluginArmCmdStop, 0.0, {}, q_meas, stop_why);
            gzwarn << "[Gzs1ArmPlugin] self-collision protective stop latched: " << col_res.link_a << " <-> "
                   << col_res.link_b << " clearance=" << col_res.min_clearance_m << " m" << std::endl;
        }
    }

    const double        dt_s = std::chrono::duration<double>(info.dt).count();
    std::vector<double> v_cmd;
    controller_.step(dt_s, q_meas, q_vel, v_cmd);
    if (use_torque_control_)
    {
        const bool freewheel = freewheel_when_disabled_ && !controller_.enabled() && !controller_.braking();
        if (freewheel)
        {
            if (!prev_freewheel_) torque_ctrl_.reset();
            prev_freewheel_   = true;
            prev_safety_stop_ = false;
            last_effort_nm_.assign(n, 0.0);
            for (std::size_t i = 0; i < n; ++i)
            {
                ecm.SetComponentData<gz::sim::components::JointForceCmd>(joints_[i], {0.0});
            }
        }
        else
        {
            if (prev_freewheel_) torque_ctrl_.reset();
            prev_freewheel_        = false;
            const bool safety_stop = controller_.protectiveStop() || controller_.eStop() || controller_.fault() ||
                                     self_collision_protective_stop_;
            if (safety_stop && !prev_safety_stop_) torque_ctrl_.reset();
            prev_safety_stop_ = safety_stop;

            torque_ctrl_.step(dt_s, controller_.qRef(), controller_.qDotRef(), q_meas, q_vel, last_effort_nm_);
            for (std::size_t i = 0; i < n; ++i)
            {
                ecm.SetComponentData<gz::sim::components::JointForceCmd>(joints_[i], {last_effort_nm_[i]});
            }
        }
    }
    else
    {
        for (std::size_t i = 0; i < n; ++i)
        {
            ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(joints_[i], {v_cmd[i]});
        }
    }
}

void Gzs1ArmPlugin::PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm)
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

    const std::size_t    n = joints_.size();
    PluginArmStatePacket pkt;
    pkt.sim_ns      = sim_ns;
    pkt.status_bits = controller_.statusBits();
    if (self_collision_protective_stop_) pkt.status_bits |= kPluginArmStatusProtectiveStop;
    pkt.model_id    = model_id_;
    pkt.pos_rad.assign(n, 0.0);
    pkt.vel_rad_s.assign(n, 0.0);
    if (use_torque_control_ && last_effort_nm_.size() == n)
    {
        pkt.effort_nm = last_effort_nm_;
    }
    else
    {
        // Velocity-servo mode does not populate JointForce constraint torque; effort_nm stays 0.0.
        pkt.effort_nm.assign(n, 0.0);
    }
    std::vector<double> phys_pos(n, 0.0);
    std::vector<double> phys_vel(n, 0.0);
    for (std::size_t i = 0; i < n; ++i)
    {
        if (const auto *pos = ecm.Component<gz::sim::components::JointPosition>(joints_[i]);
            pos && !pos->Data().empty())
            phys_pos[i] = pos->Data()[0];
        if (has_joint_zero_offset_) phys_pos[i] += joint_zero_offset_rad_[i];
        if (const auto *vel = ecm.Component<gz::sim::components::JointVelocity>(joints_[i]);
            vel && !vel->Data().empty())
            phys_vel[i] = vel->Data()[0];
    }
    sensor_model_.measure(phys_pos, phys_vel, pkt.pos_rad, pkt.vel_rad_s);

    gz::msgs::Bytes out;
    out.set_data(encodePluginArmState(pkt));
    state_pub_.Publish(out);
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::Gzs1ArmPlugin,
              gz::sim::System,
              gazebo_sim::Gzs1ArmPlugin::ISystemConfigure,
              gazebo_sim::Gzs1ArmPlugin::ISystemPreUpdate,
              gazebo_sim::Gzs1ArmPlugin::ISystemPostUpdate,
              gazebo_sim::Gzs1ArmPlugin::ISystemReset)
