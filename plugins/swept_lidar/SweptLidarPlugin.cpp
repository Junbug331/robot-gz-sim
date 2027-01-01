#include "SweptLidarPlugin.h"

#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"
#include "gazebo_sim_policy/ThreadSignalStack.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <memory>
#include <ostream>
#include <sstream>
#include <unistd.h>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>

namespace gazebo_sim
{
namespace
{

constexpr double   kPi                       = 3.14159265358979323846;
constexpr double   kDegToRad                 = kPi / 180.0;
constexpr double   kRadToDeg                 = 180.0 / kPi;
constexpr uint64_t kLidarRotorJitterSeedSalt = 0x524F544FULL;

}  // namespace

SweptLidarPlugin::~SweptLidarPlugin()
{
    {
        std::lock_guard<std::mutex> lock(marker_mutex_);
        marker_stop_ = true;
    }
    marker_wake_.notify_one();
    if (marker_worker_.joinable()) marker_worker_.join();

    {
        std::lock_guard<std::mutex> lock(ghost_log_mutex_);
        ghost_log_stop_ = true;
    }
    ghost_log_wake_.notify_one();
    if (ghost_log_worker_.joinable()) ghost_log_worker_.join();
}

void SweptLidarPlugin::Configure(const gz::sim::Entity &entity,
                                 const std::shared_ptr<const sdf::Element> &sdf,
                                 gz::sim::EntityComponentManager &ecm,
                                 gz::sim::EventManager &)
{
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm))
    {
        gzerr << "[SweptLidarPlugin] must be attached to a valid model entity" << std::endl;
        return;
    }

    noise_cfg_                   = SweptLidarNoiseConfig{};
    noise_cfg_.range_noise_std_m = 0.01;
    ghost_cfg_                   = SweptLidarGhostConfig{};
    uint32_t requested_seed           = 0u;
    bool     sdf_had_seed             = false;
    bool     has_explicit_frame_prefix = false;
    if (sdf)
    {
        if (sdf->HasElement("link_name")) link_name_ = sdf->Get<std::string>("link_name");
        if (sdf->HasElement("topic")) gz_topic_ = sdf->Get<std::string>("topic");
        if (sdf->HasElement("swept_topic")) swept_topic_ = sdf->Get<std::string>("swept_topic");
        if (sdf->HasElement("fault_topic")) fault_topic_ = sdf->Get<std::string>("fault_topic");
        if (sdf->HasElement("ghost_topic")) ghost_topic_ = sdf->Get<std::string>("ghost_topic");
        if (sdf->HasElement("ghost_log_path")) ghost_log_path_ = sdf->Get<std::string>("ghost_log_path");
        if (sdf->HasElement("reset_topic")) reset_topic_ = sdf->Get<std::string>("reset_topic");
        if (sdf->HasElement("marker_ns_prefix")) marker_ns_prefix_ = sdf->Get<std::string>("marker_ns_prefix");
        if (sdf->HasElement("frame_prefix"))
        {
            frame_prefix_             = sdf->Get<std::string>("frame_prefix");
            has_explicit_frame_prefix = true;
        }
        if (sdf->HasElement("self_occlude_collision_pattern"))
            self_occlude_collision_pattern_ = sdf->Get<std::string>("self_occlude_collision_pattern");
        if (sdf->HasElement("occlude_own_link_patterns"))
            occlude_own_link_patterns_ = sdf->Get<std::string>("occlude_own_link_patterns");
        else if (sdf->HasElement("occlude_own_links"))
            occlude_own_link_patterns_ = sdf->Get<std::string>("occlude_own_links");
        if (sdf->HasElement("low_remission_pattern"))
            low_remission_pattern_ = sdf->Get<std::string>("low_remission_pattern");
        if (sdf->HasElement("sensor_id")) sensor_id_ = static_cast<uint16_t>(sdf->Get<unsigned int>("sensor_id"));
        if (sdf->HasElement("noise_seed"))
        {
            requested_seed = sdf->Get<unsigned int>("noise_seed");
            sdf_had_seed   = true;
        }
        if (sdf->HasElement("scan_phase_offset_ns"))
            scan_phase_offset_ns_ = static_cast<int64_t>(sdf->Get<uint64_t>("scan_phase_offset_ns"));
        if (sdf->HasElement("fov_min_deg")) fov_min_deg_ = sdf->Get<double>("fov_min_deg");
        if (sdf->HasElement("fov_max_deg")) fov_max_deg_ = sdf->Get<double>("fov_max_deg");
        if (sdf->HasElement("scan_start_device_deg"))
        {
            const double seam = sdf->Get<double>("scan_start_device_deg");
            if (std::isfinite(seam) && seam >= 0.0 && seam < 360.0)
            {
                has_scan_start_device_deg_ = true;
                scan_start_device_deg_     = seam;
            }
            else
            {
                gzerr << "[SweptLidarPlugin] ignoring invalid scan_start_device_deg=" << seam
                      << " (expected finite value in [0, 360))" << std::endl;
            }
        }
        if (sdf->HasElement("num_beams")) num_beams_ = std::max<uint32_t>(2u, sdf->Get<unsigned int>("num_beams"));
        if (sdf->HasElement("scan_rate_hz")) scan_rate_hz_ = std::max(0.5, sdf->Get<double>("scan_rate_hz"));
        if (sdf->HasElement("sweep_direction")) sweep_direction_ = sdf->Get<int>("sweep_direction") < 0 ? -1 : 1;
        if (sdf->HasElement("min_range_m")) min_range_m_ = std::max(0.01, sdf->Get<double>("min_range_m"));
        if (sdf->HasElement("max_range_m")) max_range_m_ = std::max(min_range_m_ + 0.1, sdf->Get<double>("max_range_m"));
        parseSweptLidarNoiseFromSdf(*sdf, min_range_m_, noise_cfg_);
        parseSweptLidarGhostFromSdf(*sdf, ghost_cfg_);
        if (sdf->HasElement("continuous_beam_interp"))
            continuous_beam_interp_ = sdf->Get<bool>("continuous_beam_interp");
        if (sdf->HasElement("dropout_prob")) dropout_prob_ = std::clamp(sdf->Get<double>("dropout_prob"), 0.0, 1.0);
        if (sdf->HasElement("upside_down")) upside_down_ = sdf->Get<bool>("upside_down");
        if (sdf->HasElement("slices_per_rev"))
            slices_per_rev_ = std::clamp<uint32_t>(sdf->Get<unsigned int>("slices_per_rev"), 1u, num_beams_);
        if (sdf->HasElement("sim_view_deg"))
        {
            std::istringstream iss(sdf->Get<std::string>("sim_view_deg"));
            double             v0 = 0.0;
            double             v1 = 0.0;
            if (iss >> v0 >> v1)
            {
                has_sim_view_     = true;
                sim_view_min_deg_ = v0;
                sim_view_max_deg_ = v1;
            }
        }
    }

    if (!has_explicit_frame_prefix && !marker_ns_prefix_.empty())
    {
        frame_prefix_ = marker_ns_prefix_ + "/";
    }

    sensor_link_ = model_.LinkByName(ecm, link_name_);
    if (sensor_link_ == gz::sim::kNullEntity)
    {
        gzerr << "[SweptLidarPlugin] link '" << link_name_ << "' not found in model '" << model_.Name(ecm) << "'"
              << std::endl;
        return;
    }

    fov_span_deg_        = fov_max_deg_ - fov_min_deg_;
    const double fov_span_rad = fov_span_deg_ * kDegToRad;
    full_circle_              = std::abs(fov_span_deg_) >= 359.5;
    if (has_scan_start_device_deg_ && full_circle_ && sweep_direction_ < 0)
    {
        double dev_deg = -std::fmod(scan_start_device_deg_, 360.0);
        if (dev_deg <= -180.0) dev_deg += 360.0;
        if (dev_deg > 180.0) dev_deg -= 360.0;
        if (std::abs(dev_deg) < 1e-12) dev_deg = 0.0;
        angle_min_rad_ = static_cast<float>(dev_deg * kDegToRad);
    }
    else
    {
        angle_min_rad_ = static_cast<float>((sweep_direction_ > 0 ? fov_min_deg_ : fov_max_deg_) * kDegToRad);
    }
    angle_increment_rad_      = static_cast<float>(
        std::abs(fov_span_rad) / static_cast<double>(full_circle_ ? num_beams_ : (num_beams_ - 1u)));
    scan_period_ns_          = static_cast<int64_t>(std::llround(1e9 / scan_rate_hz_));
    active_sweep_ns_         = computeActiveSweepNsForPeriod(scan_period_ns_, fov_span_deg_, full_circle_);
    current_scan_period_ns_  = scan_period_ns_;
    current_active_sweep_ns_ = active_sweep_ns_;

    noise_cfg_.min_range_m = min_range_m_;
    noise_cfg_.max_range_m = max_range_m_;
    active_range_bias_m_   = 0.0;
    active_sweep_jitter_m_ = 0.0;
    pose_history_.reset();

    constexpr uint32_t kLegacySingleRobotLidar1Seed = 1398228305u;
    const std::string  env_seed_var                 = "GAZEBO_SIM_SEED_LIDAR_" + std::to_string(sensor_id_);
    uint32_t           env_seed                     = 0u;
    const bool         has_env_seed                 = parseEnvSeed32(env_seed_var.c_str(), env_seed);
    const char        *seed_source                  = "explicit";
    if (sdf_had_seed && requested_seed != 0u &&
        !(has_env_seed && requested_seed == kLegacySingleRobotLidar1Seed))
    {
        noise_seed_ = requested_seed;
        seed_source = "explicit";
    }
    else if (has_env_seed)
    {
        noise_seed_ = env_seed;
        seed_source = "launch";
    }
    else
    {
        bool from_entropy = false;
        noise_seed_       = resolveSeed32(0u, &from_entropy);
        seed_source       = from_entropy ? "entropy" : "explicit";
    }
    rng_.seed(noise_seed_);
    ghost_rng_.seed(deriveSensorSeed(noise_seed_, kLidarGhostSeedSalt));
    short_echo_rng_.seed(deriveSensorSeed(noise_seed_, kLidarShortEchoSeedSalt));
    glass_rng_.seed(deriveSensorSeed(noise_seed_, kLidarGlassSpecularSeedSalt));
    rotor_rng_.seed(deriveSensorSeed(noise_seed_, kLidarRotorJitterSeedSalt));
    rotor_dist_.reset();
    ghost_tracker_.reset();
    range_scatter_hump_state_.reset();
    edge_spot_state_.reset();
    signal_dropout_state_.reset();
    short_echo_state_.reset();
    glass_specular_state_.reset();
    have_last_scan_pose_    = false;
    last_scan_pose_         = gz::math::Pose3d{};
    last_scan_pose_sim_ns_  = 0;
    have_glass_last_pose_   = false;
    glass_last_pose_        = gz::math::Pose3d{};
    glass_last_pose_sim_ns_ = 0;
    if (ghost_log_path_.empty())
    {
        if (const char *env_log = std::getenv("GAZEBO_SIM_LIDAR_GHOST_LOG"); env_log && *env_log)
        {
            ghost_log_path_ = env_log;
        }
    }
    ranges_buf_.assign(num_beams_, 0.0f);
    intensities_buf_.assign(num_beams_, 0.0f);
    cos_incidences_buf_.assign(num_beams_, -1.0f);
    low_remission_buf_.assign(num_beams_, 0u);
    close_occluded_buf_.assign(num_beams_, 0u);
    offsets_us_buf_.assign(num_beams_, 0);

    std::vector<double> beam_cos(num_beams_);
    std::vector<double> beam_sin(num_beams_);
    beam_inside_view_.assign(num_beams_, 0u);
    for (uint32_t i = 0; i < num_beams_; ++i)
    {
        const double dev_bearing = static_cast<double>(angle_min_rad_) +
                                   static_cast<double>(i) * static_cast<double>(sweep_direction_) *
                                       static_cast<double>(angle_increment_rad_);
        const double bias_rad =
            evaluateBeamBearingBiasRad(noise_cfg_, dev_bearing, static_cast<double>(angle_min_rad_));
        const double distorted_dev = (bias_rad != 0.0) ? (dev_bearing + bias_rad) : dev_bearing;
        const double phys_bearing  = upside_down_ ? -distorted_dev : distorted_dev;
        beam_cos[i]                = std::cos(phys_bearing);
        beam_sin[i]                = std::sin(phys_bearing);
        beam_inside_view_[i]       = beamInsideSimView(phys_bearing) ? 1u : 0u;
    }

    SweptRaycasterConfig ray_cfg{};
    ray_cfg.self_owner_id                  = static_cast<uint64_t>(model_.Entity());
    ray_cfg.num_beams                      = num_beams_;
    ray_cfg.slices_per_rev                 = slices_per_rev_;
    ray_cfg.scan_period_ns                 = scan_period_ns_;
    ray_cfg.active_sweep_ns                = active_sweep_ns_;
    ray_cfg.full_circle                    = full_circle_;
    ray_cfg.continuous_beam_interp         = continuous_beam_interp_;
    ray_cfg.min_range_m                    = min_range_m_;
    ray_cfg.max_range_m                    = max_range_m_;
    ray_cfg.self_occlude_collision_pattern = self_occlude_collision_pattern_;
    ray_cfg.sensor_link_name               = link_name_;
    ray_cfg.occlude_own_link_tokens        = parseDelimitedPatterns(occlude_own_link_patterns_);
    ray_cfg.low_remission_tokens           = parsePipePatterns(low_remission_pattern_);
    ray_cfg.noise_cfg                      = noise_cfg_;
    ray_cfg.texture_seed                   = noise_seed_;
    raycaster_.configure(ray_cfg, beam_cos, beam_sin, beam_inside_view_);
    invalidateSweptWorldCache();

    laser_pub_ = node_.Advertise<gz::msgs::LaserScan>(gz_topic_);
    swept_pub_ = node_.Advertise<gz::msgs::Bytes>(swept_topic_);
    node_.Subscribe(fault_topic_, &SweptLidarPlugin::onFaultMessage, this);
    if (!ghost_topic_.empty()) node_.Subscribe(ghost_topic_, &SweptLidarPlugin::onGhostMessage, this);
    if (!reset_topic_.empty()) node_.Subscribe(reset_topic_, &SweptLidarPlugin::onResetMessage, this);

    if (!ghost_log_path_.empty())
    {
        ghost_log_worker_ = std::thread([this] {
            const gazebo_sim::ThreadSignalStack signal_stack;
            if (!signal_stack.installed())
            {
                gzwarn << "[SweptLidarPlugin] ghost log worker has no alternate signal stack: "
                       << signal_stack.error() << std::endl;
            }
            runGhostLogWorker();
        });
    }

    const auto is_env_truthy = [](const char *val) -> bool {
        return val != nullptr && (val[0] == '1' || val[0] == 't' || val[0] == 'T' || val[0] == 'y' || val[0] == 'Y');
    };
    marker_disabled_headless_ =
        is_env_truthy(std::getenv("GAZEBO_SIM_HEADLESS")) &&
        !is_env_truthy(std::getenv("GAZEBO_SIM_FORCE_LIDAR_MARKERS"));
    if (!marker_disabled_headless_)
    {
        marker_worker_ = std::thread([this] {
            const gazebo_sim::ThreadSignalStack signal_stack;
            if (!signal_stack.installed())
            {
                gzwarn << "[SweptLidarPlugin] marker worker has no alternate signal stack: " << signal_stack.error()
                       << std::endl;
            }
            runMarkerWorker();
        });
    }

    gzmsg << "[SweptLidarPlugin] id=" << sensor_id_ << " link=" << link_name_
          << " beams=" << num_beams_ << " rate=" << scan_rate_hz_ << "Hz slices=" << slices_per_rev_
          << " sweep=" << sweep_direction_ << " upside_down=" << upside_down_
          << " scan_start_device_deg="
          << (has_scan_start_device_deg_ ? std::to_string(scan_start_device_deg_) : std::string("default"))
          << " angle_min_deg=" << (static_cast<double>(angle_min_rad_) * kRadToDeg)
          << " noise_seed=" << noise_seed_ << "(" << seed_source << ")"
          << " sig_drop_s0=" << noise_cfg_.signal_dropout_s0
          << " burst_drop=" << noise_cfg_.burst_dropout_prob
          << " mp_prob=" << noise_cfg_.multipath_behind_prob
          << " mp_tbl=" << noise_cfg_.multipath_behind_range_table.size()
          << " short_echo=" << (noise_cfg_.shortEchoEnabled() ? 1 : 0)
          << "(d=" << noise_cfg_.short_echo_diffuse_prob
          << ",s=" << noise_cfg_.short_echo_specular_prob
          << ",off=" << noise_cfg_.short_echo_offset_m << ")"
          << " edge_spot=" << (noise_cfg_.edge_spot_enabled ? 1 : 0)
          << "(peak=" << noise_cfg_.edge_spot_peak_prob
          << ",bcorr=" << noise_cfg_.edge_spot_beam_corr
          << ",brmid=" << noise_cfg_.edge_spot_beam_corr_ratio_mid
          << ",phasor_P=" << noise_cfg_.edge_spot_phasor_period_m << ")"
          << " glass_r0=" << noise_cfg_.glass_specular_r0_m
          << " topic=" << gz_topic_ << " swept=" << swept_topic_ << std::endl;
}

void SweptLidarPlugin::onFaultMessage(const gz::msgs::StringMsg &msg)
{
    std::istringstream iss(msg.data());
    int                target_id = -1;
    double             dropout   = -1.0;
    int                silence   = 0;
    double             dur_s     = 0.0;
    if (!(iss >> target_id >> dropout >> silence >> dur_s))
    {
        gzwarn << "[SweptLidarPlugin] refused lidar fault message payload='" << msg.data()
               << "' (expected '<sensor_id> <dropout> <silence> <duration_s>')" << std::endl;
        return;
    }
    if (!std::isfinite(dropout))
    {
        gzwarn << "[SweptLidarPlugin] refused lidar fault: dropout=" << dropout << std::endl;
        return;
    }
    std::string dur_why;
    if (!validateFaultDurationS(dur_s, dur_why))
    {
        gzwarn << "[SweptLidarPlugin] refused lidar fault: " << dur_why << std::endl;
        return;
    }
    if (target_id >= 0 && static_cast<uint16_t>(target_id) != sensor_id_) return;

    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_state_.dropout_override = dropout;
        fault_state_.silence          = silence != 0;
        pending_fault_duration_       = dur_s > 0.0;
        pending_fault_dur_s_          = dur_s;
        if (dur_s <= 0.0) fault_state_.expire_sim_ns = 0;
    }
    gzmsg << "[SweptLidarPlugin] fault update id=" << sensor_id_
          << " dropout=" << dropout << " silence=" << silence << " duration_s=" << dur_s << std::endl;
}

bool SweptLidarPlugin::enqueueGhostCommand(const std::string &payload, std::string *error)
{
    LidarGhostCommand cmd{};
    std::string       why;
    if (!parseLidarGhostCommand(payload, cmd, why))
    {
        if (error) *error = why;
        gzwarn << "[SweptLidarPlugin] refused lidar ghost message payload='" << payload << "': " << why << std::endl;
        return false;
    }
    if (cmd.target_sensor_id >= 0 && static_cast<uint16_t>(cmd.target_sensor_id) != sensor_id_) return true;
    {
        std::lock_guard<std::mutex> lock(ghost_cmd_mutex_);
        pending_ghost_cmds_.push_back(std::move(cmd));
    }
    return true;
}

void SweptLidarPlugin::onGhostMessage(const gz::msgs::StringMsg &msg)
{
    enqueueGhostCommand(msg.data());
}

void SweptLidarPlugin::flushGhostLogForTest()
{
    if (ghost_log_path_.empty()) return;
    std::unique_lock<std::mutex> lock(ghost_log_mutex_);
    ghost_log_flushed_.wait_for(lock, std::chrono::seconds(2),
                                [this] { return ghost_log_pending_.empty() && !ghost_log_writing_; });
}

void SweptLidarPlugin::onResetMessage(const gz::msgs::Empty &)
{
    pending_reset_.store(true, std::memory_order_release);
}

bool SweptLidarPlugin::beamInsideSimView(double bearing_rad) const
{
    if (!has_sim_view_) return true;
    const double raw_span = sim_view_max_deg_ - sim_view_min_deg_;
    if (raw_span >= 360.0 - 1e-9) return true;
    const double deg  = bearing_rad * kRadToDeg;
    double       span = std::fmod(raw_span, 360.0);
    if (span < 0.0) span += 360.0;
    double rel = std::fmod(deg - sim_view_min_deg_, 360.0);
    if (rel < 0.0) rel += 360.0;
    return rel <= span + 1e-9;
}

void SweptLidarPlugin::armNextRevolutionTiming()
{
    if (noise_cfg_.period_jitter_std_s > 0.0)
    {
        if (noise_cfg_.bounded_period_jitter)
        {
            next_phase_jitter_ns_ = computeBoundedCrystalPhaseOffsetNs(
                scan_period_ns_, noise_cfg_.period_jitter_std_s, rotor_dist_(rotor_rng_));
            const int64_t next_start_ns =
                std::max<int64_t>(0LL, nominal_scan_start_sim_ns_ + scan_period_ns_ + next_phase_jitter_ns_);
            current_scan_period_ns_ = std::max<int64_t>(1000000LL, next_start_ns - scan_start_sim_ns_);
        }
        else
        {
            current_scan_period_ns_ =
                computeJitteredScanPeriodNs(scan_period_ns_, noise_cfg_.period_jitter_std_s, rotor_dist_(rotor_rng_));
        }
        current_active_sweep_ns_ = computeActiveSweepNsForPeriod(current_scan_period_ns_, fov_span_deg_, full_circle_);
    }
    else
    {
        next_phase_jitter_ns_    = 0;
        current_scan_period_ns_  = scan_period_ns_;
        current_active_sweep_ns_ = active_sweep_ns_;
    }
    raycaster_.setCurrentRevolutionTiming(current_scan_period_ns_, current_active_sweep_ns_);
}

void SweptLidarPlugin::resetState()
{
    scan_active_               = false;
    scan_start_sim_ns_         = 0;
    nominal_scan_start_sim_ns_ = 0;
    current_phase_jitter_ns_   = 0;
    next_phase_jitter_ns_      = 0;
    next_slice_idx_            = 0;
    last_sim_ns_             = 0;
    last_scan_start_sim_ns_  = 0;
    last_scan_end_sim_ns_    = 0;
    acq_tracker_.resetAll();
    pose_history_.reset();
    active_range_bias_m_     = 0.0;
    active_sweep_jitter_m_   = 0.0;
    current_scan_period_ns_  = scan_period_ns_;
    current_active_sweep_ns_ = active_sweep_ns_;
    rng_.seed(noise_seed_);
    ghost_rng_.seed(deriveSensorSeed(noise_seed_, kLidarGhostSeedSalt));
    short_echo_rng_.seed(deriveSensorSeed(noise_seed_, kLidarShortEchoSeedSalt));
    glass_rng_.seed(deriveSensorSeed(noise_seed_, kLidarGlassSpecularSeedSalt));
    rotor_rng_.seed(deriveSensorSeed(noise_seed_, kLidarRotorJitterSeedSalt));
    ghost_tracker_.reset();
    range_scatter_hump_state_.reset();
    edge_spot_state_.reset();
    signal_dropout_state_.reset();
    short_echo_state_.reset();
    glass_specular_state_.reset();
    have_last_scan_pose_    = false;
    last_scan_pose_         = gz::math::Pose3d{};
    last_scan_pose_sim_ns_  = 0;
    have_glass_last_pose_   = false;
    glass_last_pose_        = gz::math::Pose3d{};
    glass_last_pose_sim_ns_ = 0;
    {
        std::lock_guard<std::mutex> lock(ghost_cmd_mutex_);
        pending_ghost_cmds_.clear();
    }
    raycaster_.reset();
    raycaster_.setCurrentRevolutionTiming(current_scan_period_ns_, current_active_sweep_ns_);
    invalidateSweptWorldCache();
    noise_dist_.reset();
    rotor_dist_.reset();
    unit_dist_.reset();
    ranges_buf_.assign(num_beams_, 0.0f);
    intensities_buf_.assign(num_beams_, 0.0f);
    cos_incidences_buf_.assign(num_beams_, -1.0f);
    low_remission_buf_.assign(num_beams_, 0u);
    close_occluded_buf_.assign(num_beams_, 0u);
    offsets_us_buf_.assign(num_beams_, 0);
    {
        std::lock_guard<std::mutex> lock(marker_mutex_);
        marker_ranges_.clear();
    }
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_state_            = LidarFaultState{};
        pending_fault_duration_ = false;
        pending_fault_dur_s_    = 0.0;
    }
}

void SweptLidarPlugin::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &)
{
    resetState();
}

void SweptLidarPlugin::PostUpdate(const gz::sim::UpdateInfo &info,
                                  const gz::sim::EntityComponentManager &ecm)
{
    if (sensor_link_ == gz::sim::kNullEntity) return;
    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    noteSweptEcmTopologyChanges(ecm, sim_ns, info.paused, this);
    if (info.paused || sim_ns <= 0)
    {
        if (info.paused) acq_tracker_.onPauseOrReset(last_sim_ns_);
        return;
    }

    if (pending_reset_.exchange(false, std::memory_order_acq_rel)) resetState();
    if (sim_ns < last_sim_ns_)
    {
        gzmsg << "[SweptLidarPlugin] sim time rewound id=" << sensor_id_
              << " (" << sim_ns << " < " << last_sim_ns_ << "); resetting scan timing" << std::endl;
        resetState();
    }
    last_sim_ns_ = sim_ns;
    const int64_t tick_mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count();
    acq_tracker_.onPhysicsTick(sim_ns, tick_mono_ns);

    double active_dropout  = dropout_prob_;
    bool   silenced        = false;
    bool   fault_expired   = false;
    double expired_dropout = -1.0;
    bool   expired_silence = false;
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (pending_fault_duration_)
        {
            fault_state_.expire_sim_ns = sim_ns + static_cast<int64_t>(std::llround(pending_fault_dur_s_ * 1e9));
            pending_fault_duration_    = false;
        }
        if (fault_state_.expire_sim_ns > 0 && sim_ns >= fault_state_.expire_sim_ns)
        {
            fault_expired   = true;
            expired_dropout = fault_state_.dropout_override;
            expired_silence = fault_state_.silence;
            fault_state_    = LidarFaultState{};
        }
        if (fault_state_.dropout_override >= 0.0) active_dropout = fault_state_.dropout_override;
        silenced = fault_state_.silence;
    }
    if (fault_expired)
    {
        gzmsg << "[SweptLidarPlugin] lidar fault timer expired id=" << sensor_id_
              << " at sim_ns=" << sim_ns << " (cleared dropout=" << expired_dropout
              << " silence=" << (expired_silence ? 1 : 0) << ")" << std::endl;
    }

    const bool       use_causal_se3     = continuous_beam_interp_ && slices_per_rev_ > 1u;
    bool             have_world_T_lidar = false;
    gz::math::Pose3d world_T_lidar{};
    if (use_causal_se3)
    {
        world_T_lidar      = gz::sim::worldPose(sensor_link_, ecm);
        have_world_T_lidar = true;
        pose_history_.push(
            sim_ns,
            {world_T_lidar.Pos().X(), world_T_lidar.Pos().Y(), world_T_lidar.Pos().Z()},
            {world_T_lidar.Rot().X(), world_T_lidar.Rot().Y(), world_T_lidar.Rot().Z(), world_T_lidar.Rot().W()});
    }

    if (!scan_active_)
    {
        scan_active_               = true;
        nominal_scan_start_sim_ns_ = sim_ns + scan_phase_offset_ns_;
        if (noise_cfg_.bounded_period_jitter && noise_cfg_.period_jitter_std_s > 0.0)
        {
            current_phase_jitter_ns_ = computeBoundedCrystalPhaseOffsetNs(
                scan_period_ns_, noise_cfg_.period_jitter_std_s, rotor_dist_(rotor_rng_));
            scan_start_sim_ns_ = std::max<int64_t>(0LL, nominal_scan_start_sim_ns_ + current_phase_jitter_ns_);
        }
        else
        {
            current_phase_jitter_ns_ = 0;
            scan_start_sim_ns_       = nominal_scan_start_sim_ns_;
        }
        next_slice_idx_ = 0;
        armNextRevolutionTiming();
    }

    const int64_t first_due_ns = scan_start_sim_ns_ + raycaster_.sliceDueOffsetNs(0u);
    if (next_slice_idx_ == 0u && current_scan_period_ns_ > 0 && sim_ns - first_due_ns >= current_scan_period_ns_)
    {
        if (noise_cfg_.bounded_period_jitter && noise_cfg_.period_jitter_std_s > 0.0 && scan_period_ns_ > 0)
        {
            const int64_t skip = (sim_ns - first_due_ns) / scan_period_ns_;
            nominal_scan_start_sim_ns_ += skip * scan_period_ns_;
            scan_start_sim_ns_ = std::max<int64_t>(0LL, nominal_scan_start_sim_ns_ + current_phase_jitter_ns_);
        }
        else
        {
            scan_start_sim_ns_ += ((sim_ns - first_due_ns) / current_scan_period_ns_) * current_scan_period_ns_;
        }
    }
    acq_tracker_.armOrLatchSweepStart(scan_start_sim_ns_);

    int64_t target_ns = scan_start_sim_ns_ + raycaster_.sliceDueOffsetNs(next_slice_idx_);
    if (sim_ns < target_ns) return;

    const SweptWorldSnapshot snapshot = acquireSweptWorldSnapshot(ecm, sim_ns, this);
    if (!have_world_T_lidar) world_T_lidar = gz::sim::worldPose(sensor_link_, ecm);
    const int64_t slice_min_sim_ns = scan_start_sim_ns_ + raycaster_.sliceFirstBeamOffsetNs(next_slice_idx_);
    raycaster_.prepareSliceColliders(
        snapshot, world_T_lidar, use_causal_se3 ? &pose_history_ : nullptr, slice_min_sim_ns, sim_ns);

    bool published_this_tick = false;
    do
    {
        const int64_t sample_ns = target_ns;
        const int32_t offset_us =
            slices_per_rev_ == 1u ? 0 : static_cast<int32_t>((sample_ns - scan_start_sim_ns_) / 1000LL);
        const double scan_shared_bias_m =
            (std::isfinite(active_range_bias_m_) ? active_range_bias_m_ : 0.0) +
            (std::isfinite(active_sweep_jitter_m_) ? active_sweep_jitter_m_ : 0.0);
        if (next_slice_idx_ == 0u && noise_cfg_.glassSpecularEnabled())
        {
            double g_v_mps  = 0.0;
            double g_w_rad  = 0.0;
            double g_dt_s   = 0.0;
            if (have_glass_last_pose_ && sample_ns > glass_last_pose_sim_ns_)
            {
                const double dt_s = static_cast<double>(sample_ns - glass_last_pose_sim_ns_) * 1e-9;
                if (dt_s > 1e-4 && dt_s < 5.0)
                {
                    const double dx   = world_T_lidar.Pos().X() - glass_last_pose_.Pos().X();
                    const double dy   = world_T_lidar.Pos().Y() - glass_last_pose_.Pos().Y();
                    const double dyaw = wrapPiSwept(world_T_lidar.Rot().Yaw() - glass_last_pose_.Rot().Yaw());
                    g_v_mps           = std::hypot(dx, dy) / dt_s;
                    g_w_rad           = std::abs(dyaw) / dt_s;
                    g_dt_s            = dt_s;
                }
            }
            have_glass_last_pose_   = true;
            glass_last_pose_        = world_T_lidar;
            glass_last_pose_sim_ns_ = sample_ns;
            stepGlassSpecularScan(noise_cfg_, glass_specular_state_, glass_rng_, g_v_mps, g_w_rad, g_dt_s);
        }
        raycaster_.castSlice(next_slice_idx_, offset_us, scan_start_sim_ns_, world_T_lidar,
                             use_causal_se3 ? &pose_history_ : nullptr, active_dropout, scan_shared_bias_m,
                             *snapshot.static_grid, rng_, noise_dist_, unit_dist_,
                             ranges_buf_, intensities_buf_, offsets_us_buf_, &cos_incidences_buf_, &low_remission_buf_,
                             &close_occluded_buf_,
                             noise_cfg_.glassSpecularEnabled() ? glass_specular_state_.log_thresh : 0.0,
                             noise_cfg_.glassSpecularEnabled() ? &glass_rng_ : nullptr);
        if (++next_slice_idx_ == slices_per_rev_)
        {
            const double applied_range_bias_m = noise_cfg_.range_bias_m + scan_shared_bias_m;
            if (noise_cfg_.range_bias_rw_std > 0.0 && current_scan_period_ns_ > 0)
            {
                active_range_bias_m_ = stepRangeBiasDrift(
                    active_range_bias_m_, noise_cfg_, static_cast<double>(current_scan_period_ns_) * 1e-9,
                    noise_dist_(rng_));
            }
            active_sweep_jitter_m_ = (noise_cfg_.range_sweep_jitter_std_m > 0.0)
                                         ? (noise_dist_(rng_) * noise_cfg_.range_sweep_jitter_std_m)
                                         : 0.0;
            gz::math::Pose3d world_T_scan_end = world_T_lidar;
            if (use_causal_se3)
            {
                StampedSe3Pose world_T_end_se3{};
                if (pose_history_.sample(sample_ns, world_T_end_se3))
                {
                    world_T_scan_end = gz::math::Pose3d(
                        world_T_end_se3.world_t_lidar[0],
                        world_T_end_se3.world_t_lidar[1],
                        world_T_end_se3.world_t_lidar[2],
                        world_T_end_se3.world_q_lidar_xyzw[3],
                        world_T_end_se3.world_q_lidar_xyzw[0],
                        world_T_end_se3.world_q_lidar_xyzw[1],
                        world_T_end_se3.world_q_lidar_xyzw[2]);
                }
            }
            double scan_linear_speed_mps    = 0.0;
            double scan_angular_speed_radps = 0.0;
            double scan_pose_dt_s           = 0.0;
            if (have_last_scan_pose_ && sample_ns > last_scan_pose_sim_ns_)
            {
                const double dt_s = static_cast<double>(sample_ns - last_scan_pose_sim_ns_) * 1e-9;
                if (dt_s > 1e-4 && dt_s < 5.0)
                {
                    const double dx   = world_T_scan_end.Pos().X() - last_scan_pose_.Pos().X();
                    const double dy   = world_T_scan_end.Pos().Y() - last_scan_pose_.Pos().Y();
                    const double dyaw = wrapPiSwept(world_T_scan_end.Rot().Yaw() - last_scan_pose_.Rot().Yaw());
                    scan_linear_speed_mps    = std::hypot(dx, dy) / dt_s;
                    scan_angular_speed_radps = std::abs(dyaw) / dt_s;
                    scan_pose_dt_s           = dt_s;
                }
            }
            have_last_scan_pose_   = true;
            last_scan_pose_        = world_T_scan_end;
            last_scan_pose_sim_ns_ = sample_ns;

            if (noise_cfg_.floor_tilt_rad > 0.0)
            {
                pre_dropout_ranges_scratch_ = ranges_buf_;
            }
            applyRangeScatterHumpPass(noise_cfg_, ranges_buf_, range_scatter_hump_state_, rng_, &intensities_buf_,
                                      scan_linear_speed_mps, scan_angular_speed_radps, scan_pose_dt_s);
            applyBaselineDropoutPass(noise_cfg_, ranges_buf_, rng_, &intensities_buf_);
            edge_hits_scratch_.clear();
            if (!noise_cfg_.edge_spot_enabled)
            {
                applyEdgeVeilingPass(noise_cfg_, ranges_buf_, rng_,
                                     ghost_log_path_.empty() ? nullptr : &edge_hits_scratch_,
                                     &intensities_buf_, &orig_ranges_scratch_);
                applyEdgeStrayPass(noise_cfg_, ranges_buf_, rng_, &intensities_buf_, &orig_ranges_scratch_);
            }
            applyFiniteSpotEdgePass(noise_cfg_, static_cast<double>(angle_increment_rad_), ranges_buf_, edge_spot_state_,
                                    rng_, &intensities_buf_, scan_linear_speed_mps, scan_angular_speed_radps);
            applyGrazingAndClutterPass(noise_cfg_, static_cast<double>(angle_increment_rad_), ranges_buf_, rng_,
                                       &intensities_buf_, &cos_incidences_buf_, &orig_ranges_scratch_);
            applyHeavyTailAndBurstDropoutPass(noise_cfg_, ranges_buf_, rng_, &intensities_buf_);
            applySignalMarginDropoutPass(noise_cfg_, ranges_buf_, signal_dropout_state_, rng_, &intensities_buf_,
                                         &cos_incidences_buf_, &low_remission_buf_, scan_linear_speed_mps,
                                         scan_angular_speed_radps);
            applyMultipathBehindPass(noise_cfg_, ranges_buf_, rng_, &intensities_buf_);
            short_echo_hits_scratch_.clear();
            applyShortEchoPass(noise_cfg_, ranges_buf_, short_echo_state_, short_echo_rng_, &intensities_buf_,
                               &cos_incidences_buf_, &low_remission_buf_, scan_linear_speed_mps,
                               scan_angular_speed_radps,
                               ghost_log_path_.empty() ? nullptr : &short_echo_hits_scratch_);
            applyTiltedFloorPlanePass(noise_cfg_, static_cast<double>(angle_min_rad_),
                                      static_cast<double>(angle_increment_rad_), sweep_direction_,
                                      ranges_buf_, rng_, &intensities_buf_,
                                      noise_cfg_.floor_tilt_rad > 0.0 ? &pre_dropout_ranges_scratch_ : nullptr,
                                      &close_occluded_buf_);

            cmds_this_scan_scratch_.clear();
            {
                std::lock_guard<std::mutex> lock(ghost_cmd_mutex_);
                if (!pending_ghost_cmds_.empty()) cmds_this_scan_scratch_.swap(pending_ghost_cmds_);
            }
            const bool log_ghosts = !ghost_log_path_.empty();
            ghost_events_scratch_.clear();
            const SweptPose2D          world_pose_2d{
                world_T_scan_end.Pos().X(), world_T_scan_end.Pos().Y(), world_T_scan_end.Rot().Yaw()};
            const LidarScanGeometry2D scan_geom{
                num_beams_,
                static_cast<double>(angle_min_rad_),
                static_cast<double>(angle_increment_rad_),
                sweep_direction_,
                upside_down_,
                min_range_m_,
                max_range_m_,
                &beam_inside_view_,
            };
            const uint64_t next_scan_seq = published_scan_count_ + 1u;
            if (log_ghosts && !edge_hits_scratch_.empty())
            {
                ghost_events_scratch_.reserve(edge_hits_scratch_.size());
                for (const EdgeVeilingHit &eh : edge_hits_scratch_)
                {
                    double wx = 0.0;
                    double wy = 0.0;
                    lidarPointToWorld2D(world_pose_2d, lidarBeamPhysBearingRad(scan_geom, eh.beam_idx),
                                        eh.mixed_range_m, wx, wy);
                    LidarGhostEvent ev{};
                    ev.sim_ns              = sample_ns;
                    ev.scan_seq            = next_scan_seq;
                    ev.sensor_id           = sensor_id_;
                    ev.link_name           = link_name_;
                    ev.kind                = LidarGhostKind::EdgeVeiling;
                    ev.tag                 = "edge_veiling";
                    ev.ghost_id            = 0u;
                    ev.sweep_k             = 1u;
                    ev.lifetime_sweeps     = 1u;
                    ev.beam_idx            = eh.beam_idx;
                    ev.lidar_bearing_rad   = lidarBeamDeviceBearingRad(scan_geom, eh.beam_idx);
                    ev.range_m             = eh.mixed_range_m;
                    ev.true_range_m        = eh.orig_range_m;
                    ev.intensity           = intensities_buf_[eh.beam_idx];
                    ev.world_pt_x_m        = wx;
                    ev.world_pt_y_m        = wy;
                    ev.world_t_lidar_x_m   = world_pose_2d.x_m;
                    ev.world_t_lidar_y_m   = world_pose_2d.y_m;
                    ev.world_yaw_lidar_rad = world_pose_2d.yaw_rad;
                    ghost_events_scratch_.push_back(std::move(ev));
                }
            }
            if (log_ghosts && !short_echo_hits_scratch_.empty())
            {
                ghost_events_scratch_.reserve(ghost_events_scratch_.size() + short_echo_hits_scratch_.size());
                for (const ShortEchoHit &sh : short_echo_hits_scratch_)
                {
                    double wx = 0.0;
                    double wy = 0.0;
                    lidarPointToWorld2D(world_pose_2d, lidarBeamPhysBearingRad(scan_geom, sh.beam_idx),
                                        sh.ghost_range_m, wx, wy);
                    LidarGhostEvent ev{};
                    ev.sim_ns              = sample_ns;
                    ev.scan_seq            = next_scan_seq;
                    ev.sensor_id           = sensor_id_;
                    ev.link_name           = link_name_;
                    ev.kind                = LidarGhostKind::ShortEcho;
                    ev.tag                 = "short_echo";
                    ev.ghost_id            = 0u;
                    ev.sweep_k             = 1u;
                    ev.lifetime_sweeps     = 1u;
                    ev.beam_idx            = sh.beam_idx;
                    ev.lidar_bearing_rad   = lidarBeamDeviceBearingRad(scan_geom, sh.beam_idx);
                    ev.range_m             = sh.ghost_range_m;
                    ev.true_range_m        = sh.true_range_m;
                    ev.intensity           = intensities_buf_[sh.beam_idx];
                    ev.world_pt_x_m        = wx;
                    ev.world_pt_y_m        = wy;
                    ev.world_t_lidar_x_m   = world_pose_2d.x_m;
                    ev.world_t_lidar_y_m   = world_pose_2d.y_m;
                    ev.world_yaw_lidar_rad = world_pose_2d.yaw_rad;
                    ghost_events_scratch_.push_back(std::move(ev));
                }
            }
            ghost_tracker_.stepScan(ghost_cfg_, scan_geom, world_pose_2d, sample_ns, next_scan_seq, sensor_id_,
                                    link_name_, cmds_this_scan_scratch_, ghost_rng_, ranges_buf_, intensities_buf_,
                                    log_ghosts ? &ghost_events_scratch_ : nullptr);
            if (log_ghosts && !ghost_events_scratch_.empty())
            {
                {
                    std::lock_guard<std::mutex> lock(ghost_log_mutex_);
                    ghost_log_pending_.insert(ghost_log_pending_.end(),
                                              std::make_move_iterator(ghost_events_scratch_.begin()),
                                              std::make_move_iterator(ghost_events_scratch_.end()));
                }
                ghost_log_wake_.notify_one();
            }
            publishCompletedScan(sample_ns, tick_mono_ns, silenced, world_T_scan_end, applied_range_bias_m);
            if (noise_cfg_.bounded_period_jitter && noise_cfg_.period_jitter_std_s > 0.0)
            {
                nominal_scan_start_sim_ns_ =
                    advanceSweptScanStartNs(nominal_scan_start_sim_ns_, scan_period_ns_, sim_ns);
                current_phase_jitter_ns_ = next_phase_jitter_ns_;
                scan_start_sim_ns_       = std::max<int64_t>(
                    scan_start_sim_ns_ + 1000000LL, nominal_scan_start_sim_ns_ + current_phase_jitter_ns_);
            }
            else
            {
                scan_start_sim_ns_ = advanceSweptScanStartNs(scan_start_sim_ns_, current_scan_period_ns_, sim_ns);
            }
            next_slice_idx_ = 0u;
            armNextRevolutionTiming();
            acq_tracker_.armOrLatchSweepStart(scan_start_sim_ns_);
            published_this_tick = true;
            if (slices_per_rev_ == 1u) return;
        }
        target_ns = scan_start_sim_ns_ + raycaster_.sliceDueOffsetNs(next_slice_idx_);
    } while (target_ns <= sim_ns && (!published_this_tick || next_slice_idx_ + 1u < slices_per_rev_));
}

void SweptLidarPlugin::publishCompletedScan(int64_t scan_end_sim_ns, int64_t tick_mono_ns, bool silenced,
                                            const gz::math::Pose3d &world_T_lidar, double applied_range_bias_m)
{
    const int64_t                start_ns = slices_per_rev_ == 1u ? scan_end_sim_ns : scan_start_sim_ns_;
    const LidarAcquisitionBounds acq      = acq_tracker_.completeSweep(start_ns, scan_end_sim_ns, tick_mono_ns);
    if (silenced) return;

    if (laser_pub_.HasConnections())
    {
        const std::string scan_frame_id =
            (!frame_prefix_.empty() && link_name_.rfind(frame_prefix_, 0) != 0)
                ? (frame_prefix_ + link_name_)
                : link_name_;
        laser_pub_.Publish(buildSweptLaserScanMsg(
            scan_end_sim_ns, scan_frame_id, angle_min_rad_, angle_increment_rad_, sweep_direction_,
            num_beams_, min_range_m_, max_range_m_, ranges_buf_, intensities_buf_, upside_down_));
    }

    if (!marker_disabled_headless_)
    {
        std::lock_guard<std::mutex> lock(marker_mutex_);
        if (marker_active_)
        {
            world_T_marker_lidar_ = world_T_lidar;
            marker_ranges_        = ranges_buf_;
        }
    }

    last_scan_start_sim_ns_ = start_ns;
    last_scan_end_sim_ns_   = scan_end_sim_ns;
    buildSweptLidarWirePacketInto(
        sensor_id_, start_ns, scan_end_sim_ns, angle_min_rad_, angle_increment_rad_,
        min_range_m_, max_range_m_, sweep_direction_, num_beams_, ranges_buf_, intensities_buf_, offsets_us_buf_,
        *swept_wire_msg_scratch_.mutable_data(),
        acq.valid, acq.acq_start_mono_ns, acq.acq_end_mono_ns, true, applied_range_bias_m);
    swept_pub_.Publish(swept_wire_msg_scratch_);
    ++published_scan_count_;
}

void SweptLidarPlugin::runMarkerWorker()
{
    using Clock = std::chrono::steady_clock;
    std::unique_ptr<gz::transport::Node> pub_node;
    auto                                 next_discovery = Clock::time_point::min();
    std::vector<float>                   ranges;
    std::unique_lock<std::mutex>         lock(marker_mutex_);
    while (!marker_stop_)
    {
        if (Clock::now() >= next_discovery)
        {
            lock.unlock();
            const bool active = sharedSweptMarkerServicePresent();
            next_discovery    = Clock::now() + std::chrono::milliseconds(1500);
            lock.lock();
            marker_active_ = active;
        }
        if (marker_active_ && !marker_ranges_.empty() && !marker_stop_)
        {
            const gz::math::Pose3d world_T_lidar = world_T_marker_lidar_;
            ranges.clear();
            ranges.swap(marker_ranges_);
            lock.unlock();
            if (!pub_node) pub_node = std::make_unique<gz::transport::Node>();
            publishSweptLidarMarker(*pub_node, marker_ns_prefix_, sensor_id_, num_beams_, angle_min_rad_,
                                    angle_increment_rad_, sweep_direction_, upside_down_, world_T_lidar, ranges);
            lock.lock();
        }
        marker_wake_.wait_for(lock, std::chrono::milliseconds(200), [this] { return marker_stop_; });
    }
}

void SweptLidarPlugin::runGhostLogWorker()
{
    int                          fd = -1;
    std::vector<LidarGhostEvent> batch;
    std::unique_lock<std::mutex> lock(ghost_log_mutex_);
    while (true)
    {
        ghost_log_wake_.wait(lock, [this] { return ghost_log_stop_ || !ghost_log_pending_.empty(); });
        if (ghost_log_pending_.empty())
        {
            if (ghost_log_stop_) break;
            continue;
        }
        batch.clear();
        batch.swap(ghost_log_pending_);
        ghost_log_writing_ = true;
        lock.unlock();

        if (fd < 0)
        {
            fd = ::open(ghost_log_path_.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
        }
        if (fd >= 0)
        {
            for (const LidarGhostEvent &ev : batch)
            {
                const std::string line = formatLidarGhostEventJsonl(ev);
                const ssize_t     rc   = ::write(fd, line.data(), line.size());
                (void)rc;
            }
        }

        lock.lock();
        ghost_log_writing_ = false;
        if (ghost_log_pending_.empty()) ghost_log_flushed_.notify_all();
        if (ghost_log_stop_ && ghost_log_pending_.empty()) break;
    }
    if (fd >= 0) ::close(fd);
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::SweptLidarPlugin,
              gz::sim::System,
              gazebo_sim::SweptLidarPlugin::ISystemConfigure,
              gazebo_sim::SweptLidarPlugin::ISystemPostUpdate,
              gazebo_sim::SweptLidarPlugin::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::SweptLidarPlugin, "gazebo_sim::SweptLidarPlugin")
