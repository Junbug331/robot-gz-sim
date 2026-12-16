#include "SweptLidarPlugin.h"

#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"
#include "gazebo_sim_policy/ThreadSignalStack.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <ostream>
#include <sstream>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>

namespace gazebo_sim
{
namespace
{

constexpr double kPi       = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

}  // namespace

SweptLidarPlugin::~SweptLidarPlugin()
{
    {
        std::lock_guard<std::mutex> lock(marker_mutex_);
        marker_stop_ = true;
    }
    marker_wake_.notify_one();
    if (marker_worker_.joinable()) marker_worker_.join();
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

    noise_cfg_                 = SweptLidarNoiseConfig{};
    noise_cfg_.range_noise_std_m = 0.01;
    uint32_t requested_seed    = 0u;
    bool     sdf_had_seed      = false;
    if (sdf)
    {
        if (sdf->HasElement("link_name")) link_name_ = sdf->Get<std::string>("link_name");
        if (sdf->HasElement("topic")) gz_topic_ = sdf->Get<std::string>("topic");
        if (sdf->HasElement("swept_topic")) swept_topic_ = sdf->Get<std::string>("swept_topic");
        if (sdf->HasElement("fault_topic")) fault_topic_ = sdf->Get<std::string>("fault_topic");
        if (sdf->HasElement("reset_topic")) reset_topic_ = sdf->Get<std::string>("reset_topic");
        if (sdf->HasElement("marker_ns_prefix")) marker_ns_prefix_ = sdf->Get<std::string>("marker_ns_prefix");
        if (sdf->HasElement("self_occlude_collision_pattern"))
            self_occlude_collision_pattern_ = sdf->Get<std::string>("self_occlude_collision_pattern");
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
        if (sdf->HasElement("num_beams")) num_beams_ = std::max<uint32_t>(2u, sdf->Get<unsigned int>("num_beams"));
        if (sdf->HasElement("scan_rate_hz")) scan_rate_hz_ = std::max(0.5, sdf->Get<double>("scan_rate_hz"));
        if (sdf->HasElement("sweep_direction")) sweep_direction_ = sdf->Get<int>("sweep_direction") < 0 ? -1 : 1;
        if (sdf->HasElement("min_range_m")) min_range_m_ = std::max(0.01, sdf->Get<double>("min_range_m"));
        if (sdf->HasElement("max_range_m")) max_range_m_ = std::max(min_range_m_ + 0.1, sdf->Get<double>("max_range_m"));
        parseSweptLidarNoiseFromSdf(*sdf, min_range_m_, noise_cfg_);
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

    sensor_link_ = model_.LinkByName(ecm, link_name_);
    if (sensor_link_ == gz::sim::kNullEntity)
    {
        gzerr << "[SweptLidarPlugin] link '" << link_name_ << "' not found in model '" << model_.Name(ecm) << "'"
              << std::endl;
        return;
    }

    const double fov_span_deg = fov_max_deg_ - fov_min_deg_;
    const double fov_span_rad = fov_span_deg * kDegToRad;
    full_circle_              = std::abs(fov_span_deg) >= 359.5;
    angle_min_rad_            = static_cast<float>((sweep_direction_ > 0 ? fov_min_deg_ : fov_max_deg_) * kDegToRad);
    angle_increment_rad_      = static_cast<float>(
        std::abs(fov_span_rad) / static_cast<double>(full_circle_ ? num_beams_ : (num_beams_ - 1u)));
    scan_period_ns_  = static_cast<int64_t>(std::llround(1e9 / scan_rate_hz_));
    active_sweep_ns_ = full_circle_ ? scan_period_ns_ : std::llround(scan_period_ns_ * (std::abs(fov_span_deg) / 360.0));

    noise_cfg_.min_range_m = min_range_m_;
    noise_cfg_.max_range_m = max_range_m_;
    active_range_bias_m_   = 0.0;
    have_prev_slice_pose_  = false;
    prev_slice_sim_ns_     = 0;
    world_twist_lidar_     = SweptTwist2D{};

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
    ranges_buf_.assign(num_beams_, 0.0f);
    intensities_buf_.assign(num_beams_, 0.0f);
    offsets_us_buf_.assign(num_beams_, 0);

    std::vector<double>  beam_cos(num_beams_);
    std::vector<double>  beam_sin(num_beams_);
    std::vector<uint8_t> beam_inside_view(num_beams_);
    for (uint32_t i = 0; i < num_beams_; ++i)
    {
        const double dev_bearing = static_cast<double>(angle_min_rad_) +
                                   static_cast<double>(i) * static_cast<double>(sweep_direction_) *
                                       static_cast<double>(angle_increment_rad_);
        const double phys_bearing = upside_down_ ? -dev_bearing : dev_bearing;
        beam_cos[i]               = std::cos(phys_bearing);
        beam_sin[i]               = std::sin(phys_bearing);
        beam_inside_view[i]       = beamInsideSimView(phys_bearing) ? 1u : 0u;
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
    ray_cfg.low_remission_tokens           = parsePipePatterns(low_remission_pattern_);
    ray_cfg.noise_cfg                      = noise_cfg_;
    raycaster_.configure(ray_cfg, beam_cos, beam_sin, beam_inside_view);
    invalidateSweptWorldCache();

    laser_pub_ = node_.Advertise<gz::msgs::LaserScan>(gz_topic_);
    swept_pub_ = node_.Advertise<gz::msgs::Bytes>(swept_topic_);
    node_.Subscribe(fault_topic_, &SweptLidarPlugin::onFaultMessage, this);
    if (!reset_topic_.empty()) node_.Subscribe(reset_topic_, &SweptLidarPlugin::onResetMessage, this);

    marker_worker_ = std::thread([this] {
        const gazebo_sim::ThreadSignalStack signal_stack;
        if (!signal_stack.installed())
        {
            gzwarn << "[SweptLidarPlugin] marker worker has no alternate signal stack: " << signal_stack.error()
                   << std::endl;
        }
        runMarkerWorker();
    });

    gzmsg << "[SweptLidarPlugin] id=" << sensor_id_ << " link=" << link_name_
          << " beams=" << num_beams_ << " rate=" << scan_rate_hz_ << "Hz slices=" << slices_per_rev_
          << " sweep=" << sweep_direction_ << " upside_down=" << upside_down_
          << " noise_seed=" << noise_seed_ << "(" << seed_source << ")"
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

    std::lock_guard<std::mutex> lock(fault_mutex_);
    fault_state_.dropout_override = dropout;
    fault_state_.silence          = silence != 0;
    pending_fault_duration_       = dur_s > 0.0;
    pending_fault_dur_s_          = dur_s;
    if (dur_s <= 0.0) fault_state_.expire_sim_ns = 0;
    gzmsg << "[SweptLidarPlugin] fault update id=" << sensor_id_
          << " dropout=" << dropout << " silence=" << silence << " duration_s=" << dur_s << std::endl;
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

void SweptLidarPlugin::resetState()
{
    scan_active_          = false;
    scan_start_sim_ns_    = 0;
    next_slice_idx_       = 0;
    last_sim_ns_          = 0;
    have_prev_slice_pose_ = false;
    prev_slice_sim_ns_    = 0;
    world_T_prev_lidar_   = gz::math::Pose3d{};
    world_twist_lidar_    = SweptTwist2D{};
    active_range_bias_m_  = 0.0;
    rng_.seed(noise_seed_);
    raycaster_.reset();
    invalidateSweptWorldCache();
    noise_dist_.reset();
    unit_dist_.reset();
    ranges_buf_.assign(num_beams_, 0.0f);
    intensities_buf_.assign(num_beams_, 0.0f);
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
    if (info.paused || sim_ns <= 0) return;

    if (pending_reset_.exchange(false, std::memory_order_acq_rel)) resetState();
    if (sim_ns < last_sim_ns_)
    {
        gzmsg << "[SweptLidarPlugin] sim time rewound id=" << sensor_id_
              << " (" << sim_ns << " < " << last_sim_ns_ << "); resetting scan timing" << std::endl;
        resetState();
    }
    last_sim_ns_ = sim_ns;

    double active_dropout = dropout_prob_;
    bool   silenced       = false;
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (pending_fault_duration_)
        {
            fault_state_.expire_sim_ns = sim_ns + static_cast<int64_t>(std::llround(pending_fault_dur_s_ * 1e9));
            pending_fault_duration_    = false;
        }
        if (fault_state_.expire_sim_ns > 0 && sim_ns >= fault_state_.expire_sim_ns)
        {
            gzmsg << "[SweptLidarPlugin] lidar fault timer expired id=" << sensor_id_
                  << " at sim_ns=" << sim_ns << " (cleared dropout=" << fault_state_.dropout_override
                  << " silence=" << (fault_state_.silence ? 1 : 0) << ")" << std::endl;
            fault_state_ = LidarFaultState{};
        }
        if (fault_state_.dropout_override >= 0.0) active_dropout = fault_state_.dropout_override;
        silenced = fault_state_.silence;
    }

    if (!scan_active_)
    {
        scan_active_       = true;
        scan_start_sim_ns_ = sim_ns + scan_phase_offset_ns_;
        next_slice_idx_    = 0;
    }

    const int64_t first_due_ns = scan_start_sim_ns_ + raycaster_.sliceOffsetNs(0u);
    if (next_slice_idx_ == 0u && scan_period_ns_ > 0 && sim_ns - first_due_ns >= scan_period_ns_)
    {
        scan_start_sim_ns_ += ((sim_ns - first_due_ns) / scan_period_ns_) * scan_period_ns_;
    }

    bool             have_world_T_lidar = false;
    gz::math::Pose3d world_T_lidar{};
    if (continuous_beam_interp_ && slices_per_rev_ > 1u)
    {
        world_T_lidar      = gz::sim::worldPose(sensor_link_, ecm);
        have_world_T_lidar = true;
        if (have_prev_slice_pose_ && sim_ns > prev_slice_sim_ns_)
        {
            const double dt_s = static_cast<double>(sim_ns - prev_slice_sim_ns_) * 1e-9;
            if (dt_s > 1e-6 && dt_s < 0.25)
            {
                world_twist_lidar_.vx_world_mps = (world_T_lidar.Pos().X() - world_T_prev_lidar_.Pos().X()) / dt_s;
                world_twist_lidar_.vy_world_mps = (world_T_lidar.Pos().Y() - world_T_prev_lidar_.Pos().Y()) / dt_s;
                world_twist_lidar_.wz_rad_s =
                    wrapPiSwept(world_T_lidar.Rot().Yaw() - world_T_prev_lidar_.Rot().Yaw()) / dt_s;
            }
            else
            {
                world_twist_lidar_ = SweptTwist2D{};
            }
            world_T_prev_lidar_ = world_T_lidar;
            prev_slice_sim_ns_  = sim_ns;
        }
        else if (!have_prev_slice_pose_)
        {
            world_T_prev_lidar_   = world_T_lidar;
            prev_slice_sim_ns_    = sim_ns;
            have_prev_slice_pose_ = true;
            world_twist_lidar_    = SweptTwist2D{};
        }
    }

    int64_t target_ns = scan_start_sim_ns_ + raycaster_.sliceOffsetNs(next_slice_idx_);
    if (sim_ns < target_ns) return;

    const SweptWorldSnapshot snapshot = acquireSweptWorldSnapshot(ecm, sim_ns, this);
    if (!have_world_T_lidar) world_T_lidar = gz::sim::worldPose(sensor_link_, ecm);
    raycaster_.prepareSliceColliders(snapshot, world_T_lidar);

    const SweptTwist2D slice_twist =
        (continuous_beam_interp_ && slices_per_rev_ > 1u) ? world_twist_lidar_ : SweptTwist2D{};

    bool published_this_tick = false;
    do
    {
        const int64_t sample_ns = target_ns;
        const int32_t offset_us =
            slices_per_rev_ == 1u ? 0 : static_cast<int32_t>((sample_ns - scan_start_sim_ns_) / 1000LL);
        const int64_t pose_offset_ns = sim_ns - scan_start_sim_ns_;
        raycaster_.castSlice(next_slice_idx_, offset_us, pose_offset_ns, world_T_lidar, slice_twist, active_dropout,
                             active_range_bias_m_, *snapshot.static_grid, rng_, noise_dist_, unit_dist_,
                             ranges_buf_, intensities_buf_, offsets_us_buf_);
        if (++next_slice_idx_ == slices_per_rev_)
        {
            if (noise_cfg_.range_bias_rw_std > 0.0 && scan_period_ns_ > 0)
            {
                active_range_bias_m_ = stepRangeBiasDrift(
                    active_range_bias_m_, noise_cfg_, static_cast<double>(scan_period_ns_) * 1e-9, noise_dist_(rng_));
            }
            applyEdgeVeilingPass(noise_cfg_, ranges_buf_, rng_);
            applyGrazingAndClutterPass(noise_cfg_, static_cast<double>(angle_increment_rad_), ranges_buf_, rng_);
            applyHeavyTailAndBurstDropoutPass(noise_cfg_, ranges_buf_, rng_);
            publishCompletedScan(sample_ns, silenced, world_T_lidar);
            scan_start_sim_ns_  = advanceSweptScanStartNs(scan_start_sim_ns_, scan_period_ns_, sim_ns);
            next_slice_idx_     = 0u;
            published_this_tick = true;
            if (slices_per_rev_ == 1u) return;
        }
        target_ns = scan_start_sim_ns_ + raycaster_.sliceOffsetNs(next_slice_idx_);
    } while (target_ns <= sim_ns && (!published_this_tick || next_slice_idx_ + 1u < slices_per_rev_));
}

void SweptLidarPlugin::publishCompletedScan(int64_t scan_end_sim_ns, bool silenced,
                                            const gz::math::Pose3d &world_T_lidar)
{
    if (silenced) return;

    if (laser_pub_.HasConnections())
    {
        laser_pub_.Publish(buildSweptLaserScanMsg(
            scan_end_sim_ns, link_name_, angle_min_rad_, angle_increment_rad_, sweep_direction_,
            num_beams_, min_range_m_, max_range_m_, ranges_buf_, intensities_buf_));
    }

    {
        std::lock_guard<std::mutex> lock(marker_mutex_);
        if (marker_active_)
        {
            world_T_marker_lidar_ = world_T_lidar;
            marker_ranges_        = ranges_buf_;
        }
    }

    const int64_t start_ns = slices_per_rev_ == 1u ? scan_end_sim_ns : scan_start_sim_ns_;
    gz::msgs::Bytes raw;
    raw.set_data(buildSweptLidarWirePacket(
        sensor_id_, start_ns, scan_end_sim_ns, angle_min_rad_, angle_increment_rad_,
        min_range_m_, max_range_m_, sweep_direction_, num_beams_, ranges_buf_, intensities_buf_, offsets_us_buf_));
    swept_pub_.Publish(raw);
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

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::SweptLidarPlugin,
              gz::sim::System,
              gazebo_sim::SweptLidarPlugin::ISystemConfigure,
              gazebo_sim::SweptLidarPlugin::ISystemPostUpdate,
              gazebo_sim::SweptLidarPlugin::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::SweptLidarPlugin, "gazebo_sim::SweptLidarPlugin")
