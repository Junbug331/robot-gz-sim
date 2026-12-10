#include "SweptLidarPlugin.h"
#include "PrimitiveRayIntersect.h"
#include "gazebo_sim_policy/FaultPolicy.h"
#include "gazebo_sim_policy/ThreadSignalStack.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <ostream>
#include <sstream>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Sphere.hh>

namespace gazebo_sim
{
namespace
{

constexpr double kPi        = 3.14159265358979323846;
constexpr double kDegToRad  = kPi / 180.0;
constexpr double kRadToDeg  = 180.0 / kPi;
constexpr uint32_t kSweptMagic = 0x54505753u;  // "SWPT" internal plugin->bridge packet

template <typename T>
void appendLe(std::string &buf, const T &val)
{
    const std::size_t old = buf.size();
    buf.resize(old + sizeof(T));
    std::memcpy(&buf[old], &val, sizeof(T));
}

gz::sim::Entity owningModelOf(gz::sim::Entity entity, const gz::sim::EntityComponentManager &ecm)
{
    gz::sim::Entity cur = entity;
    for (int depth = 0; depth < 16; ++depth)
    {
        if (ecm.EntityHasComponentType(cur, gz::sim::components::Model::typeId)) return cur;
        const auto *parent = ecm.Component<gz::sim::components::ParentEntity>(cur);
        if (!parent) return gz::sim::kNullEntity;
        cur = parent->Data();
    }
    return gz::sim::kNullEntity;
}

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

    if (sdf)
    {
        if (sdf->HasElement("link_name")) link_name_ = sdf->Get<std::string>("link_name");
        if (sdf->HasElement("topic")) gz_topic_ = sdf->Get<std::string>("topic");
        if (sdf->HasElement("swept_topic")) swept_topic_ = sdf->Get<std::string>("swept_topic");
        if (sdf->HasElement("fault_topic")) fault_topic_ = sdf->Get<std::string>("fault_topic");
        if (sdf->HasElement("sensor_id")) sensor_id_ = static_cast<uint16_t>(sdf->Get<unsigned int>("sensor_id"));
        if (sdf->HasElement("fov_min_deg")) fov_min_deg_ = sdf->Get<double>("fov_min_deg");
        if (sdf->HasElement("fov_max_deg")) fov_max_deg_ = sdf->Get<double>("fov_max_deg");
        if (sdf->HasElement("num_beams")) num_beams_ = std::max<uint32_t>(2u, sdf->Get<unsigned int>("num_beams"));
        if (sdf->HasElement("scan_rate_hz")) scan_rate_hz_ = std::max(0.5, sdf->Get<double>("scan_rate_hz"));
        if (sdf->HasElement("sweep_direction"))
            sweep_direction_ = sdf->Get<int>("sweep_direction") < 0 ? -1 : 1;
        if (sdf->HasElement("min_range_m")) min_range_m_ = std::max(0.01, sdf->Get<double>("min_range_m"));
        if (sdf->HasElement("max_range_m")) max_range_m_ = std::max(min_range_m_ + 0.1, sdf->Get<double>("max_range_m"));
        if (sdf->HasElement("range_noise_std_m")) range_noise_std_m_ = std::max(0.0, sdf->Get<double>("range_noise_std_m"));
        if (sdf->HasElement("range_noise_per_m")) range_noise_per_m_ = std::max(0.0, sdf->Get<double>("range_noise_per_m"));
        if (sdf->HasElement("edge_veiling_prob"))
            edge_veiling_prob_ = std::clamp(sdf->Get<double>("edge_veiling_prob"), 0.0, 1.0);
        if (sdf->HasElement("edge_jump_m")) edge_jump_m_ = std::max(0.05, sdf->Get<double>("edge_jump_m"));
        if (sdf->HasElement("continuous_beam_interp"))
            continuous_beam_interp_ = sdf->Get<bool>("continuous_beam_interp");
        if (sdf->HasElement("dropout_prob")) dropout_prob_ = std::clamp(sdf->Get<double>("dropout_prob"), 0.0, 1.0);
        if (sdf->HasElement("upside_down")) upside_down_ = sdf->Get<bool>("upside_down");
        if (sdf->HasElement("slices_per_rev"))
            slices_per_rev_ = std::clamp<uint32_t>(sdf->Get<unsigned int>("slices_per_rev"), 1u, num_beams_);
        if (sdf->HasElement("sim_view_deg"))
        {
            std::istringstream iss(sdf->Get<std::string>("sim_view_deg"));
            double v0 = 0.0;
            double v1 = 0.0;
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
    full_circle_ = std::abs(fov_span_deg) >= 359.5;
    angle_min_rad_ = static_cast<float>((sweep_direction_ > 0 ? fov_min_deg_ : fov_max_deg_) * kDegToRad);
    angle_increment_rad_ = static_cast<float>(
        std::abs(fov_span_rad) / static_cast<double>(full_circle_ ? num_beams_ : (num_beams_ - 1u)));
    scan_period_ns_  = static_cast<int64_t>(std::llround(1e9 / scan_rate_hz_));
    active_sweep_ns_ = full_circle_ ? scan_period_ns_ : std::llround(scan_period_ns_ * (std::abs(fov_span_deg) / 360.0));

    noise_cfg_.min_range_m       = min_range_m_;
    noise_cfg_.max_range_m       = max_range_m_;
    noise_cfg_.range_noise_std_m = range_noise_std_m_;
    noise_cfg_.range_noise_per_m = range_noise_per_m_;
    noise_cfg_.edge_veiling_prob = edge_veiling_prob_;
    noise_cfg_.edge_jump_m       = edge_jump_m_;
    have_prev_slice_pose_        = false;
    prev_slice_sim_ns_           = 0;

    ranges_buf_.assign(num_beams_, 0.0f);
    intensities_buf_.assign(num_beams_, 0.0f);
    offsets_us_buf_.assign(num_beams_, 0);

    laser_pub_ = node_.Advertise<gz::msgs::LaserScan>(gz_topic_);
    swept_pub_ = node_.Advertise<gz::msgs::Bytes>(swept_topic_);
    node_.Subscribe(fault_topic_, &SweptLidarPlugin::onFaultMessage, this);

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
          << " topic=" << gz_topic_ << " swept=" << swept_topic_ << std::endl;
}

void SweptLidarPlugin::onFaultMessage(const gz::msgs::StringMsg &msg)
{
    // Text protocol: "<sensor_id> <dropout_override_or_neg1> <silence_0_or_1> <duration_s>"
    std::istringstream iss(msg.data());
    int    target_id = -1;
    double dropout   = -1.0;
    int    silence   = 0;
    double dur_s     = 0.0;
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

void SweptLidarPlugin::collectColliders(const gz::sim::EntityComponentManager &ecm,
                                        std::vector<ColliderSnapshot> &out) const
{
    out.clear();
    ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
        [&](const gz::sim::Entity &col_ent,
            const gz::sim::components::Collision *,
            const gz::sim::components::Geometry *geom_comp) -> bool {
            if (owningModelOf(col_ent, ecm) == model_.Entity()) return true;
            const sdf::Geometry &g = geom_comp->Data();
            ColliderSnapshot snap;
            if (g.Type() == sdf::GeometryType::BOX && g.BoxShape())
            {
                snap.kind = PrimitiveKind::Box;
                snap.dims = g.BoxShape()->Size() * 0.5;
            }
            else if (g.Type() == sdf::GeometryType::CYLINDER && g.CylinderShape())
            {
                snap.kind = PrimitiveKind::Cylinder;
                snap.dims = {g.CylinderShape()->Radius(), g.CylinderShape()->Length() * 0.5, 0.0};
            }
            else if (g.Type() == sdf::GeometryType::SPHERE && g.SphereShape())
            {
                snap.kind = PrimitiveKind::Sphere;
                snap.dims = {g.SphereShape()->Radius(), 0.0, 0.0};
            }
            else
            {
                return true;
            }
            snap.inv_world_pose = gz::sim::worldPose(col_ent, ecm).Inverse();
            out.push_back(snap);
            return true;
        });
}

double SweptLidarPlugin::castRay(const gz::math::Vector3d &origin_w,
                                 const gz::math::Vector3d &dir_w,
                                 const std::vector<ColliderSnapshot> &colliders) const
{
    double best = max_range_m_ + 1.0;
    for (const ColliderSnapshot &col : colliders)
    {
        const gz::math::Vector3d o_c = col.inv_world_pose.Pos() + col.inv_world_pose.Rot().RotateVector(origin_w);
        const gz::math::Vector3d d_c = col.inv_world_pose.Rot().RotateVector(dir_w);
        double hit = best;
        bool ok    = false;
        switch (col.kind)
        {
            case PrimitiveKind::Box:
                ok = intersectBox(o_c, d_c, col.dims, min_range_m_, std::min(best, max_range_m_), hit);
                break;
            case PrimitiveKind::Cylinder:
                ok = intersectCylinder(o_c, d_c, col.dims.X(), col.dims.Y(),
                                       min_range_m_, std::min(best, max_range_m_), hit);
                break;
            case PrimitiveKind::Sphere:
                ok = intersectSphere(o_c, d_c, col.dims.X(), min_range_m_, std::min(best, max_range_m_), hit);
                break;
        }
        if (ok && hit < best) best = hit;
    }
    return best <= max_range_m_ ? best : 0.0;
}

bool SweptLidarPlugin::beamInsideSimView(double bearing_rad) const
{
    if (!has_sim_view_) return true;
    const double raw_span = sim_view_max_deg_ - sim_view_min_deg_;
    if (raw_span >= 360.0 - 1e-9) return true;
    const double deg = bearing_rad * kRadToDeg;
    double span = std::fmod(raw_span, 360.0);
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
    prev_slice_pose_      = gz::math::Pose3d{};
    rng_.seed(0x53574550u);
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
    if (info.paused || sensor_link_ == gz::sim::kNullEntity) return;
    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (sim_ns <= 0) return;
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
        scan_start_sim_ns_ = sim_ns;
        next_slice_idx_    = 0;
    }

    // Skip whole missed revolutions after a simulation time jump.
    const int64_t first_due_ns = scan_start_sim_ns_ + sliceOffsetNs(0);
    if (!full_circle_ && next_slice_idx_ == 0 && scan_period_ns_ > 0 &&
        sim_ns - first_due_ns >= scan_period_ns_)
    {
        scan_start_sim_ns_ += ((sim_ns - first_due_ns) / scan_period_ns_) * scan_period_ns_;
    }

    int64_t target_ns = scan_start_sim_ns_ + sliceOffsetNs(next_slice_idx_);
    if (sim_ns < target_ns) return;

    collectColliders(ecm, colliders_scratch_);
    const gz::math::Pose3d lidar_pose = gz::sim::worldPose(sensor_link_, ecm);
    SweptTwist2D slice_twist{};
    if (have_prev_slice_pose_ && sim_ns > prev_slice_sim_ns_)
    {
        const double dt_s = static_cast<double>(sim_ns - prev_slice_sim_ns_) * 1e-9;
        if (dt_s > 1e-6 && dt_s < 0.25)
        {
            slice_twist.vx_world_mps = (lidar_pose.Pos().X() - prev_slice_pose_.Pos().X()) / dt_s;
            slice_twist.vy_world_mps = (lidar_pose.Pos().Y() - prev_slice_pose_.Pos().Y()) / dt_s;
            slice_twist.wz_rad_s     = wrapPiSwept(lidar_pose.Rot().Yaw() - prev_slice_pose_.Rot().Yaw()) / dt_s;
        }
    }
    prev_slice_pose_      = lidar_pose;
    prev_slice_sim_ns_    = sim_ns;
    have_prev_slice_pose_ = true;

    bool published_this_tick = false;
    do
    {
        const int64_t sample_ns = full_circle_ ? sim_ns : target_ns;
        const int32_t offset_us = slices_per_rev_ == 1u ? 0 : (sample_ns - scan_start_sim_ns_) / 1000;
        castSlice(next_slice_idx_, offset_us, lidar_pose, slice_twist, active_dropout);
        if (++next_slice_idx_ == slices_per_rev_)
        {
            applyEdgeVeilingPass(noise_cfg_, ranges_buf_, rng_);
            publishCompletedScan(sample_ns, silenced, lidar_pose);
            scan_start_sim_ns_ = std::max(scan_start_sim_ns_ + scan_period_ns_, sample_ns);
            next_slice_idx_ = 0;
            published_this_tick = true;
            if (full_circle_ || slices_per_rev_ == 1u) return;
            if (scan_period_ns_ > 0 && sim_ns - scan_start_sim_ns_ >= scan_period_ns_)
            {
                scan_start_sim_ns_ += ((sim_ns - scan_start_sim_ns_) / scan_period_ns_) * scan_period_ns_;
            }
        }
        target_ns = scan_start_sim_ns_ + sliceOffsetNs(next_slice_idx_);
    } while (!full_circle_ && target_ns <= sim_ns &&
             (!published_this_tick || next_slice_idx_ + 1u < slices_per_rev_));
}

int64_t SweptLidarPlugin::sliceOffsetNs(uint32_t slice) const
{
    if (slices_per_rev_ == 1u) return scan_period_ns_;
    if (full_circle_) return slice * std::max<int64_t>(1000000, scan_period_ns_ / slices_per_rev_);
    return std::llround(static_cast<double>(slice) * active_sweep_ns_ / (slices_per_rev_ - 1u));
}

void SweptLidarPlugin::castSlice(uint32_t slice, int32_t offset_us, const gz::math::Pose3d &lidar_pose,
                                 const SweptTwist2D &twist, double active_dropout)
{
    const SweptPose2D ref_2d{lidar_pose.Pos().X(), lidar_pose.Pos().Y(), lidar_pose.Rot().Yaw()};
    const double origin_z = lidar_pose.Pos().Z();
    const double slice_t_s = static_cast<double>(offset_us) * 1e-6;
    const int64_t scan_span_ns = slices_per_rev_ == 1u ? 0 : sliceOffsetNs(slices_per_rev_ - 1u);
    const int64_t cur_slice_ns = static_cast<int64_t>(offset_us) * 1000LL;
    const int64_t next_slice_ns =
        (slice + 1u < slices_per_rev_) ? sliceOffsetNs(slice + 1u) : scan_span_ns;
    const uint32_t i_begin = (static_cast<uint64_t>(slice) * num_beams_) / slices_per_rev_;
    const uint32_t i_end = ((static_cast<uint64_t>(slice) + 1u) * num_beams_) / slices_per_rev_;
    for (uint32_t i = i_begin; i < i_end; ++i)
    {
        const double dev_bearing = static_cast<double>(angle_min_rad_) +
                                   static_cast<double>(i) * static_cast<double>(sweep_direction_) *
                                       static_cast<double>(angle_increment_rad_);
        const double phys_bearing = upside_down_ ? -dev_bearing : dev_bearing;
        const int32_t beam_us = (!continuous_beam_interp_ || slices_per_rev_ == 1u)
                                    ? offset_us
                                    : computeSliceBeamOffsetUs(
                                          i, i_begin, i_end, cur_slice_ns, next_slice_ns, scan_span_ns);
        offsets_us_buf_[i] = beam_us;

        if (!beamInsideSimView(phys_bearing) || (active_dropout > 0.0 && unit_dist_(rng_) < active_dropout))
        {
            ranges_buf_[i]      = 0.0f;
            intensities_buf_[i] = 0.0f;
            continue;
        }
        const double dt_beam_s = (!continuous_beam_interp_ || slices_per_rev_ == 1u)
                                     ? 0.0
                                     : (static_cast<double>(beam_us) * 1e-6 - slice_t_s);
        const SweptPose2D beam_2d = interpolateSweptPose2D(ref_2d, twist, dt_beam_s);
        const gz::math::Vector3d beam_origin(beam_2d.x_m, beam_2d.y_m, origin_z);
        const gz::math::Quaterniond d_yaw_q(0.0, 0.0, twist.wz_rad_s * dt_beam_s);
        const gz::math::Vector3d dir_local(std::cos(phys_bearing), std::sin(phys_bearing), 0.0);
        const gz::math::Vector3d dir_w = (d_yaw_q * lidar_pose.Rot()).RotateVector(dir_local);
        double range = castRay(beam_origin, dir_w, colliders_scratch_);
        if (range > 0.0 && (noise_cfg_.range_noise_std_m > 0.0 || noise_cfg_.range_noise_per_m > 0.0))
        {
            range = applyRangeNoise(noise_cfg_, range, noise_dist_(rng_));
        }
        ranges_buf_[i]      = static_cast<float>(range);
        intensities_buf_[i] = range > 0.0 ? 200.0f : 0.0f;
    }
}

void SweptLidarPlugin::publishCompletedScan(int64_t scan_end_sim_ns, bool silenced,
                                            const gz::math::Pose3d &lidar_pose)
{
    if (silenced) return;

    gz::msgs::LaserScan vis;
    vis.mutable_header()->mutable_stamp()->set_sec(scan_end_sim_ns / 1000000000);
    vis.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(scan_end_sim_ns % 1000000000));
    auto *frame_data = vis.mutable_header()->add_data();
    frame_data->set_key("frame_id");
    frame_data->add_value(link_name_);
    vis.set_frame(link_name_);
    vis.set_angle_min(angle_min_rad_);
    vis.set_angle_step(static_cast<double>(sweep_direction_) * static_cast<double>(angle_increment_rad_));
    vis.set_angle_max(angle_min_rad_ + static_cast<double>(num_beams_ - 1u) * vis.angle_step());
    vis.set_count(num_beams_);
    vis.set_range_min(min_range_m_);
    vis.set_range_max(max_range_m_);
    vis.set_vertical_count(1);
    for (uint32_t i = 0; i < num_beams_; ++i)
    {
        vis.add_ranges(ranges_buf_[i] > 0.0f ? ranges_buf_[i] : std::numeric_limits<double>::infinity());
        vis.add_intensities(intensities_buf_[i]);
    }
    laser_pub_.Publish(vis);

    {
        std::lock_guard<std::mutex> lock(marker_mutex_);
        if (marker_active_)
        {
            marker_pose_ = lidar_pose;
            marker_ranges_ = ranges_buf_;
        }
    }

    std::string pkt;
    pkt.reserve(64 + num_beams_ * 12);
    appendLe(pkt, kSweptMagic);
    appendLe(pkt, sensor_id_);
    const uint16_t pad = 0;
    appendLe(pkt, pad);
    const int64_t start_ns = slices_per_rev_ == 1u ? scan_end_sim_ns : scan_start_sim_ns_;
    appendLe(pkt, start_ns);
    appendLe(pkt, scan_end_sim_ns);
    appendLe(pkt, angle_min_rad_);
    appendLe(pkt, angle_increment_rad_);
    const float rmin = static_cast<float>(min_range_m_);
    const float rmax = static_cast<float>(max_range_m_);
    appendLe(pkt, rmin);
    appendLe(pkt, rmax);
    appendLe(pkt, sweep_direction_);
    appendLe(pkt, num_beams_);
    const std::size_t bytes_f = num_beams_ * sizeof(float);
    const std::size_t bytes_i = num_beams_ * sizeof(int32_t);
    const std::size_t off0    = pkt.size();
    pkt.resize(off0 + 2 * bytes_f + bytes_i);
    std::memcpy(&pkt[off0], ranges_buf_.data(), bytes_f);
    std::memcpy(&pkt[off0 + bytes_f], intensities_buf_.data(), bytes_f);
    std::memcpy(&pkt[off0 + 2 * bytes_f], offsets_us_buf_.data(), bytes_i);

    gz::msgs::Bytes raw;
    raw.set_data(std::move(pkt));
    swept_pub_.Publish(raw);
    ++published_scan_count_;
}

void SweptLidarPlugin::runMarkerWorker()
{
    using Clock = std::chrono::steady_clock;
    gz::transport::Node node;
    auto next_discovery = Clock::time_point::min();
    std::vector<float> ranges;
    std::unique_lock<std::mutex> lock(marker_mutex_);
    while (!marker_stop_)
    {
        if (Clock::now() >= next_discovery)
        {
            lock.unlock();
            std::vector<std::string> services;
            node.ServiceList(services);
            next_discovery = Clock::now() + std::chrono::seconds(2);
            lock.lock();
            marker_active_ = std::find(services.begin(), services.end(), "/marker") != services.end();
        }
        if (marker_active_ && !marker_ranges_.empty() && !marker_stop_)
        {
            const auto pose = marker_pose_;
            ranges.clear();
            ranges.swap(marker_ranges_);
            lock.unlock();
            publishMarker(node, pose, ranges);
            lock.lock();
        }
        marker_wake_.wait_for(lock, std::chrono::milliseconds(200), [this] { return marker_stop_; });
    }
}

void SweptLidarPlugin::publishMarker(gz::transport::Node &node, const gz::math::Pose3d &lidar_pose,
                                     const std::vector<float> &ranges) const
{
    gz::msgs::Marker rays;
    rays.set_ns("swept_lidar_" + std::to_string(sensor_id_));
    rays.set_id(1);
    rays.set_action(gz::msgs::Marker::ADD_MODIFY);
    rays.set_type(gz::msgs::Marker::LINE_LIST);
    rays.set_visibility(gz::msgs::Marker::GUI);
    rays.mutable_pose()->mutable_orientation()->set_w(1.0);
    rays.mutable_scale()->set_x(1.0);
    rays.mutable_scale()->set_y(1.0);
    rays.mutable_scale()->set_z(1.0);
    auto *mat = rays.mutable_material();
    auto *amb = mat->mutable_ambient();
    amb->set_r(0.05f);
    amb->set_g(0.95f);
    amb->set_b(0.35f);
    amb->set_a(0.95f);
    *mat->mutable_diffuse()  = *amb;
    *mat->mutable_emissive() = *amb;
    const gz::math::Vector3d origin_w = lidar_pose.Pos();
    const uint32_t           stride   = std::max<uint32_t>(1u, num_beams_ / 120u);
    for (uint32_t i = 0; i < num_beams_; i += stride)
    {
        const float range = ranges[i];
        if (range <= 0.0f) continue;
        const double dev_bearing  = static_cast<double>(angle_min_rad_) +
                                    static_cast<double>(i) * static_cast<double>(sweep_direction_) *
                                        static_cast<double>(angle_increment_rad_);
        const double phys_bearing = upside_down_ ? -dev_bearing : dev_bearing;
        const gz::math::Vector3d dir_w =
            lidar_pose.Rot().RotateVector(gz::math::Vector3d(std::cos(phys_bearing), std::sin(phys_bearing), 0.0));
        const gz::math::Vector3d hit_w = origin_w + dir_w * static_cast<double>(range);
        auto *p0 = rays.add_point();
        p0->set_x(origin_w.X());
        p0->set_y(origin_w.Y());
        p0->set_z(origin_w.Z());
        auto *p1 = rays.add_point();
        p1->set_x(hit_w.X());
        p1->set_y(hit_w.Y());
        p1->set_z(hit_w.Z());
    }
    node.Request("/marker", rays);
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::SweptLidarPlugin,
              gz::sim::System,
              gazebo_sim::SweptLidarPlugin::ISystemConfigure,
              gazebo_sim::SweptLidarPlugin::ISystemPostUpdate,
              gazebo_sim::SweptLidarPlugin::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::SweptLidarPlugin, "gazebo_sim::SweptLidarPlugin")
