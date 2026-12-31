#include "SweptLidarRaycaster.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>

#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/marker.pb.h>

namespace gazebo_sim
{

void SweptLidarRaycaster::configure(const SweptRaycasterConfig &cfg, const std::vector<double> &beam_cos,
                                    const std::vector<double> &beam_sin,
                                    const std::vector<uint8_t> &beam_inside_view)
{
    cfg_                           = cfg;
    self_occlude_collision_tokens_ = parseDelimitedPatterns(cfg_.self_occlude_collision_pattern);
    beam_cos_                      = beam_cos;
    beam_sin_                      = beam_sin;
    beam_inside_view_              = beam_inside_view;
    reset();
}

void SweptLidarRaycaster::reset()
{
    cached_static_build_seq_         = 0u;
    cached_dynamic_topology_seq_     = 0u;
    cached_static_has_low_remission_ = false;
    slice_has_low_remission_         = false;
    cached_static_is_low_remission_.clear();
    cached_dyn_is_self_occluder_.clear();
    cached_dyn_is_low_remission_.clear();
    dynamic_colliders_scratch_.clear();
    self_occluders_scratch_.clear();
    glass_colliders_scratch_.clear();
    grid_scratch_.reset();
}

void SweptLidarRaycaster::setCurrentRevolutionTiming(int64_t rev_period_ns, int64_t rev_active_sweep_ns)
{
    cfg_.scan_period_ns  = rev_period_ns;
    cfg_.active_sweep_ns = rev_active_sweep_ns;
}

int64_t SweptLidarRaycaster::sliceOffsetNs(uint32_t slice) const
{
    return computeSweptSliceOffsetNs(slice, cfg_.slices_per_rev, cfg_.scan_period_ns,
                                     cfg_.active_sweep_ns, cfg_.full_circle, cfg_.num_beams);
}

int64_t SweptLidarRaycaster::sliceDueOffsetNs(uint32_t slice) const
{
    if (cfg_.continuous_beam_interp && cfg_.slices_per_rev > 1u)
    {
        return computeCausalSliceDueOffsetNs(slice, cfg_.slices_per_rev, cfg_.scan_period_ns,
                                             cfg_.active_sweep_ns, cfg_.full_circle, cfg_.num_beams);
    }
    return sliceOffsetNs(slice);
}

int64_t SweptLidarRaycaster::sliceFirstBeamOffsetNs(uint32_t slice) const
{
    if (!cfg_.continuous_beam_interp || cfg_.slices_per_rev <= 1u || cfg_.num_beams <= 1u)
    {
        return sliceOffsetNs(slice);
    }
    const uint32_t clamped_slice = std::min(slice, cfg_.slices_per_rev - 1u);
    const uint32_t i_begin       = static_cast<uint32_t>(
        (static_cast<uint64_t>(clamped_slice) * static_cast<uint64_t>(cfg_.num_beams)) / cfg_.slices_per_rev);
    return computeBeamOffsetNs(i_begin, cfg_.num_beams, cfg_.active_sweep_ns, cfg_.full_circle);
}

void SweptLidarRaycaster::prepareSliceColliders(const SweptWorldSnapshot &snapshot,
                                                const gz::math::Pose3d &world_T_lidar,
                                                const SweptLidarPoseHistory<> *pose_history,
                                                int64_t slice_min_sim_ns,
                                                int64_t slice_max_sim_ns)
{
    const gz::math::Vector3d world_axis_x = world_T_lidar.Rot().RotateVector(gz::math::Vector3d::UnitX);
    const gz::math::Vector3d world_axis_y = world_T_lidar.Rot().RotateVector(gz::math::Vector3d::UnitY);
    const double             max_abs_dir_z = std::hypot(world_axis_x.Z(), world_axis_y.Z());
    const double             z_tol         = cfg_.max_range_m * max_abs_dir_z + 0.01;
    double                   z_lo          = world_T_lidar.Pos().Z() - z_tol;
    double                   z_hi          = world_T_lidar.Pos().Z() + z_tol;
    if (pose_history != nullptr && !pose_history->empty() && slice_max_sim_ns >= slice_min_sim_ns)
    {
        pose_history->expandZBandOverRange(slice_min_sim_ns, slice_max_sim_ns, cfg_.max_range_m, z_lo, z_hi);
    }

    if (snapshot.static_grid)
    {
        snapshot.static_grid->prepareSliceScratch(z_lo, z_hi, grid_scratch_, cfg_.self_owner_id);
    }

    const bool track_low_remission =
        ((cfg_.noise_cfg.low_remission_max_range_m > 0.0 &&
          cfg_.noise_cfg.low_remission_max_range_m < cfg_.max_range_m) ||
         cfg_.noise_cfg.low_remission_dropout_prob > 0.0 ||
         cfg_.noise_cfg.signal_dropout_s0 > 0.0 ||
         cfg_.noise_cfg.shortEchoEnabled()) &&
        !cfg_.low_remission_tokens.empty();

    if (track_low_remission)
    {
        if (cached_static_build_seq_ != snapshot.static_build_seq)
        {
            cached_static_is_low_remission_.clear();
            cached_static_has_low_remission_ = false;
            if (snapshot.static_colliders && snapshot.static_names)
            {
                const std::size_t n = std::min(snapshot.static_colliders->size(), snapshot.static_names->size());
                cached_static_is_low_remission_.assign(n, 0u);
                for (std::size_t idx = 0u; idx < n; ++idx)
                {
                    if (matchesAnyPatternCaseInsensitive((*snapshot.static_names)[idx], cfg_.low_remission_tokens))
                    {
                        cached_static_is_low_remission_[idx] = 1u;
                        cached_static_has_low_remission_     = true;
                    }
                }
            }
            cached_static_build_seq_ = snapshot.static_build_seq;
        }
    }
    else
    {
        cached_static_has_low_remission_ = false;
    }

    if (cached_dynamic_topology_seq_ != snapshot.dynamic_topology_seq)
    {
        const std::size_t n_dyn = snapshot.dynamic_names ? snapshot.dynamic_names->size() : 0u;
        cached_dyn_is_self_occluder_.assign(n_dyn, 0u);
        cached_dyn_is_low_remission_.assign(n_dyn, 0u);
        for (std::size_t idx = 0u; idx < n_dyn; ++idx)
        {
            const std::string &col_name = (*snapshot.dynamic_names)[idx];
            const std::string  empty_str;
            const std::string &link_name =
                (snapshot.dynamic_link_names && idx < snapshot.dynamic_link_names->size())
                    ? (*snapshot.dynamic_link_names)[idx]
                    : empty_str;
            const bool is_lumped = col_name.find("_fixed_joint_lump__") != std::string::npos;
            const bool is_sensor_link =
                !is_lumped && !cfg_.sensor_link_name.empty() && link_name == cfg_.sensor_link_name;
            const bool match_pocket =
                !is_sensor_link && !self_occlude_collision_tokens_.empty() &&
                matchesAnyPatternCaseInsensitive(col_name, self_occlude_collision_tokens_);
            const bool match_own_link =
                !cfg_.occlude_own_link_tokens.empty() &&
                shouldOccludeOwnLink(link_name, col_name, cfg_.sensor_link_name, cfg_.occlude_own_link_tokens);
            if (match_pocket || match_own_link)
            {
                cached_dyn_is_self_occluder_[idx] = 1u;
            }
            if (track_low_remission && snapshot.dynamic_full_names && idx < snapshot.dynamic_full_names->size() &&
                matchesAnyPatternCaseInsensitive((*snapshot.dynamic_full_names)[idx], cfg_.low_remission_tokens))
            {
                cached_dyn_is_low_remission_[idx] = 1u;
            }
        }
        cached_dynamic_topology_seq_ = snapshot.dynamic_topology_seq;
    }

    dynamic_colliders_scratch_.clear();
    self_occluders_scratch_.clear();
    bool any_dyn_low_remission = false;
    if (snapshot.dynamic_colliders && !snapshot.dynamic_colliders->empty())
    {
        const auto &shared_dyn = *snapshot.dynamic_colliders;
        for (std::size_t idx = 0u; idx < shared_dyn.size(); ++idx)
        {
            RayCollider col = shared_dyn[idx];
            if (col.max_z < z_lo || col.min_z > z_hi) continue;
            if (col.owner_id == cfg_.self_owner_id)
            {
                if (idx < cached_dyn_is_self_occluder_.size() && cached_dyn_is_self_occluder_[idx] != 0u)
                {
                    self_occluders_scratch_.push_back(col);
                }
                continue;
            }
            if (track_low_remission && idx < cached_dyn_is_low_remission_.size() &&
                cached_dyn_is_low_remission_[idx] != 0u)
            {
                col.flags |= kRayColliderFlagLowRemission;
                any_dyn_low_remission = true;
            }
            dynamic_colliders_scratch_.push_back(col);
        }
    }
    slice_has_low_remission_ = track_low_remission && (cached_static_has_low_remission_ || any_dyn_low_remission);
    glass_colliders_scratch_.clear();
    if (cfg_.noise_cfg.glassSpecularEnabled() && snapshot.static_glass_colliders &&
        !snapshot.static_glass_colliders->empty())
    {
        for (const RayCollider &col : *snapshot.static_glass_colliders)
        {
            if (col.max_z < z_lo || col.min_z > z_hi) continue;
            if (cfg_.self_owner_id != 0u && col.owner_id == cfg_.self_owner_id) continue;
            glass_colliders_scratch_.push_back(col);
        }
    }
    if (snapshot.static_grid)
    {
        snapshot.static_grid->prepareDynamicScratch(dynamic_colliders_scratch_, cfg_.self_owner_id, grid_scratch_);
    }
}

void SweptLidarRaycaster::castSlice(uint32_t slice, int32_t offset_us, int64_t scan_start_sim_ns,
                                    const gz::math::Pose3d &world_T_lidar,
                                    const SweptLidarPoseHistory<> *pose_history, double active_dropout,
                                    double active_range_bias_m, const RayGrid2D &static_grid,
                                    std::mt19937 &rng, std::normal_distribution<double> &noise_dist,
                                    std::uniform_real_distribution<double> &unit_dist,
                                    std::vector<float> &ranges_buf, std::vector<float> &intensities_buf,
                                    std::vector<int32_t> &offsets_us_buf,
                                    std::vector<float> *cos_incidences_buf,
                                    std::vector<uint8_t> *low_remission_buf,
                                    std::vector<uint8_t> *close_occluded_buf,
                                    double glass_log_thresh,
                                    std::mt19937 *glass_rng)
{
    const bool     interp  = cfg_.continuous_beam_interp && cfg_.slices_per_rev > 1u;
    const uint32_t i_begin = (static_cast<uint64_t>(slice) * cfg_.num_beams) / cfg_.slices_per_rev;
    const uint32_t i_end   = ((static_cast<uint64_t>(slice) + 1u) * cfg_.num_beams) / cfg_.slices_per_rev;
    const bool     have_pose_history = interp && pose_history != nullptr && !pose_history->empty();

    const int64_t first_beam_sim_ns =
        have_pose_history
            ? (scan_start_sim_ns +
               computeBeamOffsetNs(i_begin, cfg_.num_beams, cfg_.active_sweep_ns, cfg_.full_circle))
            : scan_start_sim_ns;
    const uint32_t last_beam_idx = (i_end > i_begin) ? (i_end - 1u) : i_begin;
    const int64_t  last_beam_sim_ns =
        have_pose_history
            ? (scan_start_sim_ns +
               computeBeamOffsetNs(last_beam_idx, cfg_.num_beams, cfg_.active_sweep_ns, cfg_.full_circle))
            : scan_start_sim_ns;

    const bool has_motion =
        have_pose_history && pose_history->hasMotionOverRange(first_beam_sim_ns, last_beam_sim_ns);

    // Self-occluder colliders are sampled in snapshot at the current tick pose (world_T_lidar),
    // so robot-rigid self-occlusion queries always use that same tick pose.
    const RayVec3                self_world_origin_pt{
        world_T_lidar.Pos().X(), world_T_lidar.Pos().Y(), world_T_lidar.Pos().Z()};
    const gz::math::Quaterniond &self_world_q_lidar = world_T_lidar.Rot();

    // When stationary across the slice, sample the exact slice pose once so RayGrid2D keeps its
    // shared-origin acceleration path while still reflecting the exact causal slice pose.
    RayVec3               stationary_world_origin_pt = self_world_origin_pt;
    std::array<double, 4> stationary_world_q_xyzw{
        self_world_q_lidar.X(), self_world_q_lidar.Y(), self_world_q_lidar.Z(), self_world_q_lidar.W()};
    if (have_pose_history && !has_motion)
    {
        StampedSe3Pose world_T_slice{};
        if (pose_history->sample(first_beam_sim_ns, world_T_slice))
        {
            stationary_world_origin_pt = {
                world_T_slice.world_t_lidar[0], world_T_slice.world_t_lidar[1], world_T_slice.world_t_lidar[2]};
            stationary_world_q_xyzw = world_T_slice.world_q_lidar_xyzw;
        }
    }

    const bool shared_origin = !has_motion;
    const bool has_cos_buf =
        cos_incidences_buf != nullptr && cos_incidences_buf->size() >= cfg_.num_beams;
    const bool has_low_buf =
        low_remission_buf != nullptr && low_remission_buf->size() >= cfg_.num_beams;
    const bool has_close_occ_buf =
        close_occluded_buf != nullptr && close_occluded_buf->size() >= cfg_.num_beams;
    const bool do_glass_specular = cfg_.noise_cfg.glassSpecularEnabled() && !glass_colliders_scratch_.empty();
    std::uniform_real_distribution<double> glass_unit_dist(0.0, 1.0);
    const bool need_hit_info =
        cfg_.noise_cfg.physical_intensity_scaling || slice_has_low_remission_ ||
        (has_cos_buf && (cfg_.noise_cfg.grazing_noise_scale_m > 0.0 || cfg_.noise_cfg.grazing_dropout_prob > 0.0 ||
                         cfg_.noise_cfg.signal_dropout_s0 > 0.0 || cfg_.noise_cfg.shortEchoEnabled()));
    const double beam_jitter_rad = cfg_.noise_cfg.beam_angle_jitter_rad;

    // Hoist planar 2D sensor basis vectors once per slice to avoid redundant full 3D quaternion
    // rotations on every stationary beam and every self-occluder ray.
    const std::array<double, 3> stationary_axis_x =
        rotateVecByQuatXyzw(stationary_world_q_xyzw, {1.0, 0.0, 0.0});
    const std::array<double, 3> stationary_axis_y =
        rotateVecByQuatXyzw(stationary_world_q_xyzw, {0.0, 1.0, 0.0});
    const bool               has_self_occluders = !self_occluders_scratch_.empty();
    const gz::math::Vector3d self_axis_x =
        has_self_occluders ? self_world_q_lidar.RotateVector(gz::math::Vector3d::UnitX) : gz::math::Vector3d::UnitX;
    const gz::math::Vector3d self_axis_y =
        has_self_occluders ? self_world_q_lidar.RotateVector(gz::math::Vector3d::UnitY) : gz::math::Vector3d::UnitY;

    for (uint32_t i = i_begin; i < i_end; ++i)
    {
        const int64_t beam_offset_ns =
            !interp ? (static_cast<int64_t>(offset_us) * 1000LL)
                    : computeBeamOffsetNs(i, cfg_.num_beams, cfg_.active_sweep_ns, cfg_.full_circle);
        const int32_t beam_us = !interp ? offset_us : static_cast<int32_t>(beam_offset_ns / 1000LL);
        offsets_us_buf[i]     = beam_us;

        if (!beam_inside_view_[i] || (active_dropout > 0.0 && unit_dist(rng) < active_dropout))
        {
            ranges_buf[i]      = 0.0f;
            intensities_buf[i] = 0.0f;
            if (has_cos_buf) (*cos_incidences_buf)[i] = -1.0f;
            if (has_low_buf) (*low_remission_buf)[i] = 0u;
            if (has_close_occ_buf) (*close_occluded_buf)[i] = beam_inside_view_[i] ? 0u : 1u;
            continue;
        }
        double lidar_dir_x = beam_cos_[i];
        double lidar_dir_y = beam_sin_[i];
        if (beam_jitter_rad > 0.0)
        {
            const double delta_yaw_rad = beam_jitter_rad * noise_dist(rng);
            const double c_j           = std::cos(delta_yaw_rad);
            const double s_j           = std::sin(delta_yaw_rad);
            lidar_dir_x                = c_j * beam_cos_[i] - s_j * beam_sin_[i];
            lidar_dir_y                = s_j * beam_cos_[i] + c_j * beam_sin_[i];
        }
        const std::array<double, 3> lidar_dir_arr{lidar_dir_x, lidar_dir_y, 0.0};
        RayVec3                     world_origin_pt = stationary_world_origin_pt;
        std::array<double, 3>       world_dir_arr{};
        bool                        sampled_moving = false;
        if (has_motion)
        {
            StampedSe3Pose world_T_beam_lidar{};
            if (pose_history->sample(scan_start_sim_ns + beam_offset_ns, world_T_beam_lidar))
            {
                world_origin_pt = {
                    world_T_beam_lidar.world_t_lidar[0],
                    world_T_beam_lidar.world_t_lidar[1],
                    world_T_beam_lidar.world_t_lidar[2],
                };
                world_dir_arr  = rotateVecByQuatXyzw(world_T_beam_lidar.world_q_lidar_xyzw, lidar_dir_arr);
                sampled_moving = true;
            }
        }
        if (!sampled_moving)
        {
            world_dir_arr = {
                stationary_axis_x[0] * lidar_dir_x + stationary_axis_y[0] * lidar_dir_y,
                stationary_axis_x[1] * lidar_dir_x + stationary_axis_y[1] * lidar_dir_y,
                stationary_axis_x[2] * lidar_dir_x + stationary_axis_y[2] * lidar_dir_y,
            };
        }
        double     self_hit = 0.0;
        RayHitInfo self_hit_info{};
        if (has_self_occluders)
        {
            const RayVec3 self_world_dir{
                self_axis_x.X() * lidar_dir_x + self_axis_y.X() * lidar_dir_y,
                self_axis_x.Y() * lidar_dir_x + self_axis_y.Y() * lidar_dir_y,
                self_axis_x.Z() * lidar_dir_x + self_axis_y.Z() * lidar_dir_y,
            };
            self_hit = castRayCulled(
                self_world_origin_pt, self_world_dir,
                1e-4, cfg_.max_range_m, self_occluders_scratch_, need_hit_info ? &self_hit_info : nullptr);
        }
        double     range             = 0.0;
        bool       hit_self_occluder = false;
        bool       close_occluded    = false;
        RayHitInfo hit_info{};
        if (self_hit > 0.0 && self_hit < cfg_.min_range_m)
        {
            range          = 0.0;
            close_occluded = true;
        }
        else
        {
            const double world_max = (self_hit > 0.0) ? std::min(cfg_.max_range_m, self_hit) : cfg_.max_range_m;
            range = static_grid.castRayFast(
                world_origin_pt, {world_dir_arr[0], world_dir_arr[1], world_dir_arr[2]},
                cfg_.min_range_m, world_max, dynamic_colliders_scratch_, cfg_.self_owner_id,
                shared_origin, grid_scratch_, need_hit_info ? &hit_info : nullptr);
            if (self_hit > 0.0 && (range <= 0.0 || self_hit < range))
            {
                range             = self_hit;
                hit_self_occluder = true;
                hit_info          = self_hit_info;
            }
            if (has_close_occ_buf && cfg_.noise_cfg.floor_tilt_rad > 0.0 && range <= 0.0)
            {
                const double near_hit = static_grid.castRayFast(
                    world_origin_pt, {world_dir_arr[0], world_dir_arr[1], world_dir_arr[2]},
                    1e-4, cfg_.min_range_m, dynamic_colliders_scratch_, cfg_.self_owner_id,
                    shared_origin, grid_scratch_, nullptr);
                if (near_hit > 0.0) close_occluded = true;
            }
        }
        bool  hit_glass_specular       = false;
        float glass_specular_intensity = 0.0f;
        if (do_glass_specular && !close_occluded)
        {
            const RayVec3 world_dir_pt{world_dir_arr[0], world_dir_arr[1], world_dir_arr[2]};
            const double  glass_max = (range > 0.0) ? range : cfg_.max_range_m;
            RayHitInfo    glass_hit_info{};
            const double  glass_hit = castRayCulled(
                world_origin_pt, world_dir_pt, cfg_.min_range_m, glass_max, glass_colliders_scratch_, &glass_hit_info);
            if (glass_hit > 0.0 && (range <= 0.0 || glass_hit < range) && glass_hit_info.has_normal &&
                glass_hit_info.hit_collider_idx < glass_colliders_scratch_.size())
            {
                const double cos_broad = computeGlassPaneBroadFaceCosIncidence(
                    glass_colliders_scratch_[glass_hit_info.hit_collider_idx], world_dir_pt,
                    glass_hit_info.cos_incidence);
                const double u01_glass = (glass_rng != nullptr && cfg_.noise_cfg.glass_specular_thru_dropout > 0.0)
                                             ? glass_unit_dist(*glass_rng)
                                             : 1.0;
                const GlassSpecularResult gres =
                    evaluateGlassSpecularHit(cfg_.noise_cfg, glass_hit, cos_broad, glass_log_thresh, u01_glass);
                if (gres.decision == GlassSpecularDecision::Reflect)
                {
                    range                    = glass_hit;
                    hit_self_occluder        = false;
                    hit_info                 = glass_hit_info;
                    hit_info.cos_incidence   = cos_broad;
                    hit_glass_specular       = true;
                    glass_specular_intensity = gres.intensity;
                }
                else if (gres.decision == GlassSpecularDecision::Drop && range > 0.0)
                {
                    range             = 0.0;
                    hit_self_occluder = false;
                    hit_info          = RayHitInfo{};
                }
            }
        }
        bool hit_low_remission = false;
        if (range > 0.0 && !hit_self_occluder && !hit_glass_specular && slice_has_low_remission_)
        {
            hit_low_remission = hit_info.hit_is_dynamic
                                    ? ((hit_info.hit_flags & kRayColliderFlagLowRemission) != 0u)
                                    : (hit_info.hit_collider_idx < cached_static_is_low_remission_.size() &&
                                       cached_static_is_low_remission_[hit_info.hit_collider_idx] != 0u);
            if (hit_low_remission)
            {
                range = applyLowRemissionRangeLimit(cfg_.noise_cfg, range, true);
                if (range > 0.0 && cfg_.noise_cfg.low_remission_dropout_prob > 0.0)
                {
                    range = applyLowRemissionDropout(cfg_.noise_cfg, range, true, unit_dist(rng));
                }
            }
        }
        if (range > 0.0 && cfg_.noise_cfg.wall_texture_std_m > 0.0)
        {
            const double hit_wx_m = world_origin_pt.x + world_dir_arr[0] * range;
            const double hit_wy_m = world_origin_pt.y + world_dir_arr[1] * range;
            const double textured =
                range + evaluateWorldSurfaceTextureM(hit_wx_m, hit_wy_m, cfg_.noise_cfg.wall_texture_std_m,
                                                     cfg_.noise_cfg.wall_texture_corr_len_m, cfg_.texture_seed);
            if (std::isfinite(textured) && textured >= cfg_.min_range_m && textured <= cfg_.max_range_m)
            {
                range = textured;
            }
        }
        if (range > 0.0 &&
            (cfg_.noise_cfg.range_noise_std_m > 0.0 || cfg_.noise_cfg.range_noise_per_m > 0.0 ||
             cfg_.noise_cfg.range_bias_m != 0.0 || active_range_bias_m != 0.0))
        {
            const double z_sample = cfg_.noise_cfg.range_scatter_hump_enabled ? 0.0 : noise_dist(rng);
            range = applyRangeNoise(cfg_.noise_cfg, range, z_sample, active_range_bias_m);
        }
        const double hit_cos_inc =
            (range > 0.0 && hit_info.has_normal && hit_info.cos_incidence >= 0.0) ? hit_info.cos_incidence : -1.0;
        if (has_cos_buf)
        {
            (*cos_incidences_buf)[i] = hit_cos_inc >= 0.0 ? static_cast<float>(hit_cos_inc) : -1.0f;
        }
        if (has_low_buf)
        {
            (*low_remission_buf)[i] = hit_low_remission ? 1u : 0u;
        }
        if (has_close_occ_buf)
        {
            (*close_occluded_buf)[i] = close_occluded ? 1u : 0u;
        }
        ranges_buf[i]      = static_cast<float>(range);
        intensities_buf[i] =
            (hit_glass_specular && range > 0.0)
                ? glass_specular_intensity
                : computeScaledRemissionIntensity(cfg_.noise_cfg, range, hit_cos_inc, hit_low_remission);
    }
}

namespace
{

constexpr uint32_t kSweptMagic = 0x54505753u;  // "SWPT" internal plugin->bridge packet

template <typename T>
void appendLe(std::string &buf, const T &val)
{
    const std::size_t old = buf.size();
    buf.resize(old + sizeof(T));
    std::memcpy(&buf[old], &val, sizeof(T));
}

}  // namespace

bool sharedSweptMarkerServicePresent()
{
    using Clock = std::chrono::steady_clock;
    static std::mutex          mu;
    static Clock::time_point   next_check = Clock::time_point::min();
    static bool                cached     = false;
    static gz::transport::Node probe_node;

    std::lock_guard<std::mutex> lock(mu);
    const auto                  now = Clock::now();
    if (now >= next_check)
    {
        std::vector<std::string> services;
        probe_node.ServiceList(services);
        cached     = std::find(services.begin(), services.end(), "/marker") != services.end();
        next_check = now + std::chrono::milliseconds(1500);
    }
    return cached;
}

void publishSweptLidarMarker(gz::transport::Node &node, const std::string &marker_ns_prefix, uint16_t sensor_id,
                             uint32_t num_beams, float angle_min_rad, float angle_increment_rad,
                             int32_t sweep_direction, bool upside_down,
                             const gz::math::Pose3d &world_T_lidar, const std::vector<float> &ranges)
{
    gz::msgs::Marker  rays;
    const std::string ns = marker_ns_prefix.empty()
                               ? ("swept_lidar_" + std::to_string(sensor_id))
                               : (marker_ns_prefix + "_swept_lidar_" + std::to_string(sensor_id));
    rays.set_ns(ns);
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
    const gz::math::Vector3d world_origin_pt = world_T_lidar.Pos();
    const uint32_t           stride          = std::max<uint32_t>(1u, num_beams / 120u);
    for (uint32_t i = 0; i < num_beams; i += stride)
    {
        const float range = ranges[i];
        if (range <= 0.0f) continue;
        const double dev_bearing  = static_cast<double>(angle_min_rad) +
                                    static_cast<double>(i) * static_cast<double>(sweep_direction) *
                                        static_cast<double>(angle_increment_rad);
        const double phys_bearing = upside_down ? -dev_bearing : dev_bearing;
        const gz::math::Vector3d lidar_dir_vec(std::cos(phys_bearing), std::sin(phys_bearing), 0.0);
        const gz::math::Vector3d world_dir_vec = world_T_lidar.Rot().RotateVector(lidar_dir_vec);
        const gz::math::Vector3d world_hit_pt  = world_origin_pt + world_dir_vec * static_cast<double>(range);
        auto *start_pt = rays.add_point();
        start_pt->set_x(world_origin_pt.X());
        start_pt->set_y(world_origin_pt.Y());
        start_pt->set_z(world_origin_pt.Z());
        auto *end_pt = rays.add_point();
        end_pt->set_x(world_hit_pt.X());
        end_pt->set_y(world_hit_pt.Y());
        end_pt->set_z(world_hit_pt.Z());
    }
    node.Request("/marker", rays);
}

void parseSweptLidarNoiseFromSdf(const sdf::Element &sdf, double min_range_m, SweptLidarNoiseConfig &noise_cfg)
{
    if (sdf.HasElement("range_noise_std_m"))
        noise_cfg.range_noise_std_m = std::max(0.0, sdf.Get<double>("range_noise_std_m"));
    if (sdf.HasElement("range_noise_per_m"))
        noise_cfg.range_noise_per_m = std::max(0.0, sdf.Get<double>("range_noise_per_m"));
    if (sdf.HasElement("wall_texture_std_m"))
        noise_cfg.wall_texture_std_m = std::max(0.0, sdf.Get<double>("wall_texture_std_m"));
    if (sdf.HasElement("wall_texture_corr_len_m"))
        noise_cfg.wall_texture_corr_len_m = std::max(0.02, sdf.Get<double>("wall_texture_corr_len_m"));
    if (sdf.HasElement("range_scatter_hump_enabled"))
        noise_cfg.range_scatter_hump_enabled = sdf.Get<bool>("range_scatter_hump_enabled");
    if (sdf.HasElement("range_scatter_hump_peak_std_m"))
        noise_cfg.range_scatter_hump_peak_std_m = std::max(0.0, sdf.Get<double>("range_scatter_hump_peak_std_m"));
    if (sdf.HasElement("range_scatter_hump_peak_range_m"))
        noise_cfg.range_scatter_hump_peak_range_m = std::max(0.05, sdf.Get<double>("range_scatter_hump_peak_range_m"));
    if (sdf.HasElement("range_scatter_hump_log_width"))
        noise_cfg.range_scatter_hump_log_width = std::max(0.02, sdf.Get<double>("range_scatter_hump_log_width"));
    if (sdf.HasElement("range_scatter_hump_floor_std_m"))
        noise_cfg.range_scatter_hump_floor_std_m = std::max(0.0, sdf.Get<double>("range_scatter_hump_floor_std_m"));
    if (sdf.HasElement("range_scatter_hump_r2_coeff"))
        noise_cfg.range_scatter_hump_r2_coeff = std::max(0.0, sdf.Get<double>("range_scatter_hump_r2_coeff"));
    if (sdf.HasElement("range_scatter_hump_patch_log_std"))
        noise_cfg.range_scatter_hump_patch_log_std = std::max(0.0, sdf.Get<double>("range_scatter_hump_patch_log_std"));
    if (sdf.HasElement("range_scatter_hump_spatial_corr"))
        noise_cfg.range_scatter_hump_spatial_corr =
            std::clamp(sdf.Get<double>("range_scatter_hump_spatial_corr"), 0.0, 0.999);
    if (sdf.HasElement("range_bias_m")) noise_cfg.range_bias_m = sdf.Get<double>("range_bias_m");
    if (sdf.HasElement("range_sweep_jitter_std_m"))
        noise_cfg.range_sweep_jitter_std_m = std::max(0.0, sdf.Get<double>("range_sweep_jitter_std_m"));
    if (sdf.HasElement("range_bias_rw_std"))
        noise_cfg.range_bias_rw_std = std::max(0.0, sdf.Get<double>("range_bias_rw_std"));
    if (sdf.HasElement("range_bias_corr_time_s"))
        noise_cfg.range_bias_corr_time_s = std::max(0.0, sdf.Get<double>("range_bias_corr_time_s"));
    if (sdf.HasElement("edge_veiling_prob"))
        noise_cfg.edge_veiling_prob = std::clamp(sdf.Get<double>("edge_veiling_prob"), 0.0, 1.0);
    if (sdf.HasElement("edge_jump_m")) noise_cfg.edge_jump_m = std::max(0.05, sdf.Get<double>("edge_jump_m"));
    if (sdf.HasElement("heavy_tail_prob"))
        noise_cfg.heavy_tail_prob = std::clamp(sdf.Get<double>("heavy_tail_prob"), 0.0, 1.0);
    if (sdf.HasElement("heavy_tail_std_m"))
        noise_cfg.heavy_tail_std_m = std::max(0.0, sdf.Get<double>("heavy_tail_std_m"));
    if (sdf.HasElement("burst_dropout_prob"))
        noise_cfg.burst_dropout_prob = std::clamp(sdf.Get<double>("burst_dropout_prob"), 0.0, 1.0);
    if (sdf.HasElement("burst_dropout_max_len"))
        noise_cfg.burst_dropout_max_len = std::clamp<uint32_t>(sdf.Get<unsigned int>("burst_dropout_max_len"), 1u, 16u);
    if (sdf.HasElement("low_remission_max_range_m"))
    {
        const double val = sdf.Get<double>("low_remission_max_range_m");
        noise_cfg.low_remission_max_range_m = (std::isfinite(val) && val > 0.0) ? std::max(min_range_m, val) : 0.0;
    }
    if (sdf.HasElement("grazing_noise_scale_m"))
        noise_cfg.grazing_noise_scale_m = std::max(0.0, sdf.Get<double>("grazing_noise_scale_m"));
    if (sdf.HasElement("grazing_grad_threshold"))
        noise_cfg.grazing_grad_threshold = std::max(1e-3, sdf.Get<double>("grazing_grad_threshold"));
    if (sdf.HasElement("grazing_dropout_prob"))
        noise_cfg.grazing_dropout_prob = std::clamp(sdf.Get<double>("grazing_dropout_prob"), 0.0, 1.0);
    if (sdf.HasElement("stray_clutter_prob"))
        noise_cfg.stray_clutter_prob = std::clamp(sdf.Get<double>("stray_clutter_prob"), 0.0, 1.0);
    if (sdf.HasElement("stray_clutter_min_range_m"))
        noise_cfg.stray_clutter_min_range_m = std::max(0.05, sdf.Get<double>("stray_clutter_min_range_m"));
    if (sdf.HasElement("stray_clutter_max_range_m"))
        noise_cfg.stray_clutter_max_range_m =
            std::max(noise_cfg.stray_clutter_min_range_m + 0.05, sdf.Get<double>("stray_clutter_max_range_m"));
    if (sdf.HasElement("normal_intensity"))
        noise_cfg.normal_intensity = static_cast<float>(std::max(0.0, sdf.Get<double>("normal_intensity")));
    if (sdf.HasElement("low_remission_intensity"))
        noise_cfg.low_remission_intensity =
            static_cast<float>(std::max(0.0, sdf.Get<double>("low_remission_intensity")));
    if (sdf.HasElement("beam_angle_jitter_rad"))
        noise_cfg.beam_angle_jitter_rad = std::clamp(sdf.Get<double>("beam_angle_jitter_rad"), 0.0, 0.1);
    if (sdf.HasElement("bearing_scale_error"))
    {
        const double val = sdf.Get<double>("bearing_scale_error");
        noise_cfg.bearing_scale_error = std::isfinite(val) ? std::clamp(val, -0.1, 0.1) : 0.0;
    }
    if (sdf.HasElement("beam_bearing_bias_deg"))
    {
        std::vector<BearingBiasKnot> knots;
        if (parseBeamBearingBiasKnots(sdf.Get<std::string>("beam_bearing_bias_deg"), knots))
        {
            noise_cfg.beam_bearing_bias_knots = std::move(knots);
        }
    }
    if (sdf.HasElement("physical_intensity_scaling"))
        noise_cfg.physical_intensity_scaling = sdf.Get<bool>("physical_intensity_scaling");
    if (sdf.HasElement("intensity_cos_floor"))
        noise_cfg.intensity_cos_floor = std::clamp(sdf.Get<double>("intensity_cos_floor"), 0.01, 1.0);
    if (sdf.HasElement("intensity_range_atten_k"))
        noise_cfg.intensity_range_atten_k = std::max(0.0, sdf.Get<double>("intensity_range_atten_k"));
    if (sdf.HasElement("baseline_dropout_prob"))
        noise_cfg.baseline_dropout_prob = std::clamp(sdf.Get<double>("baseline_dropout_prob"), 0.0, 1.0);
    if (sdf.HasElement("low_remission_dropout_prob"))
        noise_cfg.low_remission_dropout_prob = std::clamp(sdf.Get<double>("low_remission_dropout_prob"), 0.0, 1.0);
    if (sdf.HasElement("signal_dropout_s0"))
        noise_cfg.signal_dropout_s0 = std::clamp(sdf.Get<double>("signal_dropout_s0"), 0.0, 1.0);
    if (sdf.HasElement("signal_dropout_r_sat_m"))
        noise_cfg.signal_dropout_r_sat_m = std::max(0.1, sdf.Get<double>("signal_dropout_r_sat_m"));
    if (sdf.HasElement("signal_dropout_slope"))
        noise_cfg.signal_dropout_slope = std::clamp(sdf.Get<double>("signal_dropout_slope"), 0.2, 20.0);
    if (sdf.HasElement("signal_dropout_spatial_corr"))
        noise_cfg.signal_dropout_spatial_corr = std::clamp(sdf.Get<double>("signal_dropout_spatial_corr"), 0.0, 0.99);
    if (sdf.HasElement("signal_dropout_rest_corr"))
        noise_cfg.signal_dropout_rest_corr = std::clamp(sdf.Get<double>("signal_dropout_rest_corr"), 0.0, 0.999);
    if (sdf.HasElement("edge_stray_prob"))
        noise_cfg.edge_stray_prob = std::clamp(sdf.Get<double>("edge_stray_prob"), 0.0, 1.0);
    if (sdf.HasElement("edge_stray_jump_m"))
        noise_cfg.edge_stray_jump_m = std::max(0.05, sdf.Get<double>("edge_stray_jump_m"));
    if (sdf.HasElement("edge_stray_offset_min_m"))
        noise_cfg.edge_stray_offset_min_m = std::max(0.01, sdf.Get<double>("edge_stray_offset_min_m"));
    if (sdf.HasElement("edge_stray_offset_max_m"))
        noise_cfg.edge_stray_offset_max_m =
            std::max(noise_cfg.edge_stray_offset_min_m, sdf.Get<double>("edge_stray_offset_max_m"));
    if (sdf.HasElement("stray_min_range_m"))
        noise_cfg.stray_min_range_m = std::max(0.0, sdf.Get<double>("stray_min_range_m"));
    if (noise_cfg.edge_stray_offset_max_m < noise_cfg.edge_stray_offset_min_m)
        noise_cfg.edge_stray_offset_max_m = noise_cfg.edge_stray_offset_min_m;
    if (sdf.HasElement("edge_spot_enabled"))
        noise_cfg.edge_spot_enabled = sdf.Get<bool>("edge_spot_enabled");
    if (sdf.HasElement("edge_spot_half_div_rad"))
        noise_cfg.edge_spot_half_div_rad = std::clamp(sdf.Get<double>("edge_spot_half_div_rad"), 0.0, 0.2);
    if (sdf.HasElement("edge_spot_half_aperture_m"))
        noise_cfg.edge_spot_half_aperture_m = std::clamp(sdf.Get<double>("edge_spot_half_aperture_m"), 0.0, 0.1);
    if (sdf.HasElement("edge_spot_jump_m"))
        noise_cfg.edge_spot_jump_m = std::max(0.05, sdf.Get<double>("edge_spot_jump_m"));
    if (sdf.HasElement("edge_spot_u_cutoff"))
        noise_cfg.edge_spot_u_cutoff = std::clamp(sdf.Get<double>("edge_spot_u_cutoff"), 0.1, 4.0);
    if (sdf.HasElement("edge_spot_peak_prob"))
        noise_cfg.edge_spot_peak_prob = std::clamp(sdf.Get<double>("edge_spot_peak_prob"), 0.0, 1.0);
    if (sdf.HasElement("edge_spot_sigma_u"))
        noise_cfg.edge_spot_sigma_u = std::clamp(sdf.Get<double>("edge_spot_sigma_u"), 0.05, 4.0);
    if (sdf.HasElement("edge_spot_temporal_corr"))
        noise_cfg.edge_spot_temporal_corr = std::clamp(sdf.Get<double>("edge_spot_temporal_corr"), 0.0, 0.999);
    if (sdf.HasElement("edge_spot_val_temporal_corr"))
        noise_cfg.edge_spot_val_temporal_corr = std::clamp(sdf.Get<double>("edge_spot_val_temporal_corr"), 0.0, 0.999);
    if (sdf.HasElement("edge_spot_spatial_val_corr"))
        noise_cfg.edge_spot_spatial_val_corr = std::clamp(sdf.Get<double>("edge_spot_spatial_val_corr"), 0.0, 1.0);
    if (sdf.HasElement("edge_spot_short_prob_near"))
        noise_cfg.edge_spot_short_prob_near = std::clamp(sdf.Get<double>("edge_spot_short_prob_near"), 0.0, 1.0);
    if (sdf.HasElement("edge_spot_short_decay_r_m"))
        noise_cfg.edge_spot_short_decay_r_m = std::max(0.1, sdf.Get<double>("edge_spot_short_decay_r_m"));
    if (sdf.HasElement("edge_spot_short_walk_min_m"))
        noise_cfg.edge_spot_short_walk_min_m = std::max(0.0, sdf.Get<double>("edge_spot_short_walk_min_m"));
    if (sdf.HasElement("edge_spot_short_walk_max_m"))
        noise_cfg.edge_spot_short_walk_max_m =
            std::max(noise_cfg.edge_spot_short_walk_min_m, sdf.Get<double>("edge_spot_short_walk_max_m"));
    if (noise_cfg.edge_spot_short_walk_max_m < noise_cfg.edge_spot_short_walk_min_m)
        noise_cfg.edge_spot_short_walk_max_m = noise_cfg.edge_spot_short_walk_min_m;
    if (sdf.HasElement("edge_spot_refl_log_mean"))
        noise_cfg.edge_spot_refl_log_mean = std::clamp(sdf.Get<double>("edge_spot_refl_log_mean"), -6.0, 6.0);
    if (sdf.HasElement("edge_spot_refl_log_std"))
        noise_cfg.edge_spot_refl_log_std = std::clamp(sdf.Get<double>("edge_spot_refl_log_std"), 0.0, 6.0);
    if (sdf.HasElement("edge_spot_short_motion_v_mps"))
        noise_cfg.edge_spot_short_motion_v_mps = std::max(0.0, sdf.Get<double>("edge_spot_short_motion_v_mps"));
    if (sdf.HasElement("edge_spot_short_motion_w_radps"))
        noise_cfg.edge_spot_short_motion_w_radps = std::max(0.0, sdf.Get<double>("edge_spot_short_motion_w_radps"));
    if (sdf.HasElement("edge_spot_stationary_prob_scale"))
        noise_cfg.edge_spot_stationary_prob_scale =
            std::clamp(sdf.Get<double>("edge_spot_stationary_prob_scale"), 0.0, 1.0);
    if (sdf.HasElement("edge_spot_beam_corr"))
        noise_cfg.edge_spot_beam_corr = std::clamp(sdf.Get<double>("edge_spot_beam_corr"), 0.0, 0.9999);
    if (sdf.HasElement("edge_spot_val_beam_corr"))
    {
        const double v = sdf.Get<double>("edge_spot_val_beam_corr");
        noise_cfg.edge_spot_val_beam_corr = (v < 0.0) ? -1.0 : std::clamp(v, 0.0, 0.99999);
    }
    if (sdf.HasElement("edge_spot_beam_corr_ratio_mid"))
        noise_cfg.edge_spot_beam_corr_ratio_mid = std::max(0.0, sdf.Get<double>("edge_spot_beam_corr_ratio_mid"));
    if (sdf.HasElement("edge_spot_beam_corr_ratio_width"))
        noise_cfg.edge_spot_beam_corr_ratio_width = std::max(0.01, sdf.Get<double>("edge_spot_beam_corr_ratio_width"));
    if (sdf.HasElement("edge_spot_range_power"))
        noise_cfg.edge_spot_range_power = std::clamp(sdf.Get<double>("edge_spot_range_power"), 0.0, 4.0);
    if (sdf.HasElement("edge_spot_short_step_peak_m"))
        noise_cfg.edge_spot_short_step_peak_m = std::max(0.0, sdf.Get<double>("edge_spot_short_step_peak_m"));
    if (sdf.HasElement("edge_spot_short_step_sigma_m"))
        noise_cfg.edge_spot_short_step_sigma_m = std::max(0.05, sdf.Get<double>("edge_spot_short_step_sigma_m"));
    if (sdf.HasElement("edge_spot_phasor_period_m"))
        noise_cfg.edge_spot_phasor_period_m = std::max(0.0, sdf.Get<double>("edge_spot_phasor_period_m"));
    if (sdf.HasElement("edge_spot_phasor_phase_offset_rad"))
        noise_cfg.edge_spot_phasor_phase_offset_rad =
            std::clamp(sdf.Get<double>("edge_spot_phasor_phase_offset_rad"), -3.14159, 3.14159);
    if (sdf.HasElement("edge_spot_phasor_mark_rssi_mean"))
        noise_cfg.edge_spot_phasor_mark_rssi_mean =
            std::clamp(sdf.Get<double>("edge_spot_phasor_mark_rssi_mean"), 0.0, 32000.0);
    if (sdf.HasElement("edge_spot_phasor_mark_rssi_std"))
        noise_cfg.edge_spot_phasor_mark_rssi_std =
            std::clamp(sdf.Get<double>("edge_spot_phasor_mark_rssi_std"), 0.0, 16000.0);
    if (sdf.HasElement("edge_spot_phasor_coarse_overlap_m"))
        noise_cfg.edge_spot_phasor_coarse_overlap_m =
            std::max(0.0, sdf.Get<double>("edge_spot_phasor_coarse_overlap_m"));
    if (sdf.HasElement("edge_spot_phasor_coarse_width_m"))
        noise_cfg.edge_spot_phasor_coarse_width_m =
            std::max(0.01, sdf.Get<double>("edge_spot_phasor_coarse_width_m"));
    if (sdf.HasElement("edge_spot_phasor_fg_near_lock"))
        noise_cfg.edge_spot_phasor_fg_near_lock =
            std::clamp(sdf.Get<double>("edge_spot_phasor_fg_near_lock"), 0.0, 1.0);
    if (sdf.HasElement("edge_spot_phasor_fg_far_lock"))
        noise_cfg.edge_spot_phasor_fg_far_lock =
            std::clamp(sdf.Get<double>("edge_spot_phasor_fg_far_lock"), 0.0, 0.49);
    if (sdf.HasElement("edge_spot_phasor_cancel_drop_amp"))
        noise_cfg.edge_spot_phasor_cancel_drop_amp =
            std::clamp(sdf.Get<double>("edge_spot_phasor_cancel_drop_amp"), 0.0, 0.5);
    if (sdf.HasElement("edge_spot_phasor_iq_sigma"))
        noise_cfg.edge_spot_phasor_iq_sigma =
            std::clamp(sdf.Get<double>("edge_spot_phasor_iq_sigma"), 0.0, 0.25);
    if (sdf.HasElement("edge_spot_phasor_coarse_centroid_fallback"))
        noise_cfg.edge_spot_phasor_coarse_centroid_fallback =
            sdf.Get<bool>("edge_spot_phasor_coarse_centroid_fallback");
    if (sdf.HasElement("edge_spot_motion_linear_s"))
        noise_cfg.edge_spot_motion_linear_s = sdf.Get<bool>("edge_spot_motion_linear_s");
    if (sdf.HasElement("edge_spot_beam_spatial_corr"))
        noise_cfg.edge_spot_beam_spatial_corr =
            std::clamp(sdf.Get<double>("edge_spot_beam_spatial_corr"), 0.0, 0.999);
    if (sdf.HasElement("edge_spot_val_beam_spatial_corr"))
    {
        const double v = sdf.Get<double>("edge_spot_val_beam_spatial_corr");
        noise_cfg.edge_spot_val_beam_spatial_corr = (v < 0.0) ? -1.0 : std::clamp(v, 0.0, 0.999);
    }
    if (sdf.HasElement("multipath_behind_prob"))
        noise_cfg.multipath_behind_prob = std::clamp(sdf.Get<double>("multipath_behind_prob"), 0.0, 1.0);
    if (sdf.HasElement("multipath_behind_range_table"))
    {
        std::vector<MultipathRangeKnot> knots;
        if (parseMultipathRangeTable(sdf.Get<std::string>("multipath_behind_range_table"), knots))
        {
            noise_cfg.multipath_behind_range_table = std::move(knots);
        }
    }
    if (sdf.HasElement("multipath_behind_min_m"))
        noise_cfg.multipath_behind_min_m = std::max(0.05, sdf.Get<double>("multipath_behind_min_m"));
    if (sdf.HasElement("multipath_behind_max_m"))
        noise_cfg.multipath_behind_max_m =
            std::max(noise_cfg.multipath_behind_min_m, sdf.Get<double>("multipath_behind_max_m"));
    if (noise_cfg.multipath_behind_max_m < noise_cfg.multipath_behind_min_m)
        noise_cfg.multipath_behind_max_m = noise_cfg.multipath_behind_min_m;
    if (sdf.HasElement("multipath_intensity_scale"))
        noise_cfg.multipath_intensity_scale = std::clamp(sdf.Get<double>("multipath_intensity_scale"), 0.01, 1.0);
    if (sdf.HasElement("short_echo_offset_m"))
        noise_cfg.short_echo_offset_m = std::max(0.05, sdf.Get<double>("short_echo_offset_m"));
    if (sdf.HasElement("short_echo_offset_std_m"))
        noise_cfg.short_echo_offset_std_m = std::max(0.0, sdf.Get<double>("short_echo_offset_std_m"));
    if (sdf.HasElement("short_echo_unit_offset_std_m"))
        noise_cfg.short_echo_unit_offset_std_m = std::max(0.0, sdf.Get<double>("short_echo_unit_offset_std_m"));
    if (sdf.HasElement("short_echo_min_range_m"))
        noise_cfg.short_echo_min_range_m = std::max(0.0, sdf.Get<double>("short_echo_min_range_m"));
    if (sdf.HasElement("short_echo_diffuse_prob"))
        noise_cfg.short_echo_diffuse_prob = std::clamp(sdf.Get<double>("short_echo_diffuse_prob"), 0.0, 1.0);
    if (sdf.HasElement("short_echo_specular_prob"))
        noise_cfg.short_echo_specular_prob = std::clamp(sdf.Get<double>("short_echo_specular_prob"), 0.0, 1.0);
    if (sdf.HasElement("short_echo_specular_half_deg"))
        noise_cfg.short_echo_specular_half_deg = std::clamp(sdf.Get<double>("short_echo_specular_half_deg"), 0.05, 45.0);
    if (sdf.HasElement("short_echo_specular_slope_deg"))
        noise_cfg.short_echo_specular_slope_deg = std::clamp(sdf.Get<double>("short_echo_specular_slope_deg"), 0.01, 20.0);
    if (sdf.HasElement("short_echo_specular_min_range_m"))
        noise_cfg.short_echo_specular_min_range_m = std::max(0.0, sdf.Get<double>("short_echo_specular_min_range_m"));
    if (sdf.HasElement("short_echo_specular_max_range_m"))
        noise_cfg.short_echo_specular_max_range_m =
            std::max(noise_cfg.short_echo_specular_min_range_m + 0.1, sdf.Get<double>("short_echo_specular_max_range_m"));
    if (sdf.HasElement("short_echo_spatial_corr"))
        noise_cfg.short_echo_spatial_corr = std::clamp(sdf.Get<double>("short_echo_spatial_corr"), 0.0, 0.99);
    if (sdf.HasElement("short_echo_temporal_corr"))
        noise_cfg.short_echo_temporal_corr = std::clamp(sdf.Get<double>("short_echo_temporal_corr"), 0.0, 0.999);
    if (sdf.HasElement("short_echo_intensity_scale"))
        noise_cfg.short_echo_intensity_scale = std::clamp(sdf.Get<double>("short_echo_intensity_scale"), 0.1, 5.0);
    if (sdf.HasElement("period_jitter_std_s"))
        noise_cfg.period_jitter_std_s = std::clamp(sdf.Get<double>("period_jitter_std_s"), 0.0, 0.05);
    if (sdf.HasElement("bounded_period_jitter"))
        noise_cfg.bounded_period_jitter = sdf.Get<bool>("bounded_period_jitter");
    if (sdf.HasElement("floor_tilt_rad"))
        noise_cfg.floor_tilt_rad = std::clamp(sdf.Get<double>("floor_tilt_rad"), 0.0, 0.35);
    if (sdf.HasElement("floor_tilt_az_deg"))
        noise_cfg.floor_tilt_az_deg = sdf.Get<double>("floor_tilt_az_deg");
    if (sdf.HasElement("floor_height_m"))
        noise_cfg.floor_height_m = std::clamp(sdf.Get<double>("floor_height_m"), 0.01, 2.0);
    if (sdf.HasElement("floor_max_range_m"))
        noise_cfg.floor_max_range_m = std::clamp(sdf.Get<double>("floor_max_range_m"), 0.2, 25.0);
    if (sdf.HasElement("floor_hit_prob"))
        noise_cfg.floor_hit_prob = std::clamp(sdf.Get<double>("floor_hit_prob"), 0.0, 1.0);
    if (sdf.HasElement("floor_intensity"))
        noise_cfg.floor_intensity = static_cast<float>(std::max(0.0, sdf.Get<double>("floor_intensity")));
    if (sdf.HasElement("floor_range_noise_m"))
        noise_cfg.floor_range_noise_m = std::clamp(sdf.Get<double>("floor_range_noise_m"), 0.0, 0.25);
    if (sdf.HasElement("floor_min_bearing_deg"))
        noise_cfg.floor_min_bearing_deg = sdf.Get<double>("floor_min_bearing_deg");
    if (sdf.HasElement("floor_max_bearing_deg"))
        noise_cfg.floor_max_bearing_deg = sdf.Get<double>("floor_max_bearing_deg");
    if (sdf.HasElement("glass_specular_r0_m"))
        noise_cfg.glass_specular_r0_m = std::clamp(sdf.Get<double>("glass_specular_r0_m"), 0.0, 25.0);
    if (sdf.HasElement("glass_specular_sigma_deg"))
        noise_cfg.glass_specular_sigma_deg = std::clamp(sdf.Get<double>("glass_specular_sigma_deg"), 0.5, 90.0);
    if (sdf.HasElement("glass_specular_threshold_std"))
        noise_cfg.glass_specular_threshold_std =
            std::clamp(sdf.Get<double>("glass_specular_threshold_std"), 0.0, 5.0);
    if (sdf.HasElement("glass_specular_thru_dropout"))
        noise_cfg.glass_specular_thru_dropout =
            std::clamp(sdf.Get<double>("glass_specular_thru_dropout"), 0.0, 1.0);
    if (sdf.HasElement("glass_specular_peak_intensity"))
        noise_cfg.glass_specular_peak_intensity =
            static_cast<float>(std::clamp(sdf.Get<double>("glass_specular_peak_intensity"), 0.0, 255.0));
}

void parseSweptLidarGhostFromSdf(const sdf::Element &sdf, SweptLidarGhostConfig &ghost_cfg)
{
    if (sdf.HasElement("lone_ghost_rate_per_scan"))
        ghost_cfg.lone_ghost_rate_per_scan = std::clamp(sdf.Get<double>("lone_ghost_rate_per_scan"), 0.0, 20.0);
    if (sdf.HasElement("lone_ghost_min_range_m"))
        ghost_cfg.lone_ghost_min_range_m = std::max(0.05, sdf.Get<double>("lone_ghost_min_range_m"));
    if (sdf.HasElement("lone_ghost_max_range_m"))
        ghost_cfg.lone_ghost_max_range_m =
            std::max(ghost_cfg.lone_ghost_min_range_m + 0.05, sdf.Get<double>("lone_ghost_max_range_m"));
    if (sdf.HasElement("lone_ghost_min_bearing_deg"))
        ghost_cfg.lone_ghost_min_bearing_deg = sdf.Get<double>("lone_ghost_min_bearing_deg");
    if (sdf.HasElement("lone_ghost_max_bearing_deg"))
        ghost_cfg.lone_ghost_max_bearing_deg =
            std::max(ghost_cfg.lone_ghost_min_bearing_deg, sdf.Get<double>("lone_ghost_max_bearing_deg"));
    if (sdf.HasElement("lone_ghost_min_sweeps"))
        ghost_cfg.lone_ghost_min_sweeps = std::clamp<uint32_t>(sdf.Get<unsigned int>("lone_ghost_min_sweeps"), 1u, 1000u);
    if (sdf.HasElement("lone_ghost_max_sweeps"))
        ghost_cfg.lone_ghost_max_sweeps = std::clamp<uint32_t>(
            sdf.Get<unsigned int>("lone_ghost_max_sweeps"), ghost_cfg.lone_ghost_min_sweeps, 1000u);
    if (sdf.HasElement("lone_ghost_open_clearance_m"))
        ghost_cfg.lone_ghost_open_clearance_m = std::max(0.0, sdf.Get<double>("lone_ghost_open_clearance_m"));
    if (sdf.HasElement("lone_ghost_intensity"))
        ghost_cfg.lone_ghost_intensity = static_cast<float>(std::max(0.0, sdf.Get<double>("lone_ghost_intensity")));
    if (sdf.HasElement("lone_ghost_world_anchored"))
        ghost_cfg.lone_ghost_world_anchored = sdf.Get<bool>("lone_ghost_world_anchored");
}

gz::msgs::LaserScan buildSweptLaserScanMsg(int64_t scan_end_sim_ns, const std::string &link_name,
                                           float angle_min_rad, float angle_increment_rad, int32_t sweep_direction,
                                           uint32_t num_beams, double min_range_m, double max_range_m,
                                           const std::vector<float> &ranges_buf,
                                           const std::vector<float> &intensities_buf,
                                           bool upside_down)
{
    gz::msgs::LaserScan vis;
    vis.mutable_header()->mutable_stamp()->set_sec(scan_end_sim_ns / 1000000000LL);
    vis.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(scan_end_sim_ns % 1000000000LL));
    auto *frame_data = vis.mutable_header()->add_data();
    frame_data->set_key("frame_id");
    frame_data->add_value(link_name);
    vis.set_frame(link_name);

    const double signed_step   = static_cast<double>(sweep_direction) * static_cast<double>(angle_increment_rad);
    const double last_idx      = static_cast<double>(num_beams > 0u ? (num_beams - 1u) : 0u);
    bool         reverse_beams = false;
    if (upside_down)
    {
        const double phys_step = -signed_step;
        const double abs_inc   = std::abs(static_cast<double>(angle_increment_rad));
        if (phys_step < 0.0)
        {
            const double dev_end = static_cast<double>(angle_min_rad) + last_idx * signed_step;
            vis.set_angle_min(-dev_end);
            vis.set_angle_step(abs_inc);
            vis.set_angle_max(-static_cast<double>(angle_min_rad));
            reverse_beams = true;
        }
        else
        {
            const double out_min = -static_cast<double>(angle_min_rad);
            vis.set_angle_min(out_min);
            vis.set_angle_step(abs_inc);
            vis.set_angle_max(out_min + last_idx * abs_inc);
        }
    }
    else
    {
        vis.set_angle_min(angle_min_rad);
        vis.set_angle_step(signed_step);
        vis.set_angle_max(angle_min_rad + last_idx * signed_step);
    }

    vis.set_count(num_beams);
    vis.set_range_min(min_range_m);
    vis.set_range_max(max_range_m);
    vis.set_vertical_count(1);
    for (uint32_t i = 0u; i < num_beams; ++i)
    {
        const uint32_t src = reverse_beams ? (num_beams - 1u - i) : i;
        vis.add_ranges(ranges_buf[src] > 0.0f ? ranges_buf[src] : std::numeric_limits<double>::infinity());
        vis.add_intensities(intensities_buf[src]);
    }
    return vis;
}

void buildSweptLidarWirePacketInto(uint16_t sensor_id, int64_t start_sim_ns, int64_t end_sim_ns,
                                   float angle_min_rad, float angle_increment_rad, double min_range_m,
                                   double max_range_m, int32_t sweep_direction, uint32_t num_beams,
                                   const std::vector<float> &ranges_buf,
                                   const std::vector<float> &intensities_buf,
                                   const std::vector<int32_t> &offsets_us_buf,
                                   std::string &pkt,
                                   bool acq_mono_valid,
                                   int64_t acq_start_mono_ns,
                                   int64_t acq_end_mono_ns,
                                   bool has_range_bias_m,
                                   double applied_range_bias_m)
{
    const bool     has_acq  = acq_mono_valid && acq_start_mono_ns > 0 && acq_end_mono_ns >= acq_start_mono_ns;
    const bool     has_bias = has_range_bias_m && std::isfinite(applied_range_bias_m);
    const uint16_t flags    = static_cast<uint16_t>(
        (has_acq ? kSweptPktFlagHasAcqMonoNs : 0u) | (has_bias ? kSweptPktFlagHasRangeBiasM : 0u));
    pkt.clear();
    const std::size_t need = 88u + static_cast<std::size_t>(num_beams) * 12u;
    if (pkt.capacity() < need) pkt.reserve(need);
    appendLe(pkt, kSweptMagic);
    appendLe(pkt, sensor_id);
    appendLe(pkt, flags);
    appendLe(pkt, start_sim_ns);
    appendLe(pkt, end_sim_ns);
    appendLe(pkt, angle_min_rad);
    appendLe(pkt, angle_increment_rad);
    const float rmin = static_cast<float>(min_range_m);
    const float rmax = static_cast<float>(max_range_m);
    appendLe(pkt, rmin);
    appendLe(pkt, rmax);
    appendLe(pkt, sweep_direction);
    appendLe(pkt, num_beams);
    const std::size_t bytes_f = num_beams * sizeof(float);
    const std::size_t bytes_i = num_beams * sizeof(int32_t);
    const std::size_t off0    = pkt.size();
    pkt.resize(off0 + 2 * bytes_f + bytes_i);
    std::memcpy(&pkt[off0], ranges_buf.data(), bytes_f);
    std::memcpy(&pkt[off0 + bytes_f], intensities_buf.data(), bytes_f);
    std::memcpy(&pkt[off0 + 2 * bytes_f], offsets_us_buf.data(), bytes_i);
    if (has_acq)
    {
        appendLe(pkt, acq_start_mono_ns);
        appendLe(pkt, acq_end_mono_ns);
    }
    if (has_bias)
    {
        appendLe(pkt, applied_range_bias_m);
    }
}

std::string buildSweptLidarWirePacket(uint16_t sensor_id, int64_t start_sim_ns, int64_t end_sim_ns,
                                      float angle_min_rad, float angle_increment_rad, double min_range_m,
                                      double max_range_m, int32_t sweep_direction, uint32_t num_beams,
                                      const std::vector<float> &ranges_buf,
                                      const std::vector<float> &intensities_buf,
                                      const std::vector<int32_t> &offsets_us_buf,
                                      bool acq_mono_valid,
                                      int64_t acq_start_mono_ns,
                                      int64_t acq_end_mono_ns,
                                      bool has_range_bias_m,
                                      double applied_range_bias_m)
{
    std::string pkt;
    buildSweptLidarWirePacketInto(
        sensor_id, start_sim_ns, end_sim_ns, angle_min_rad, angle_increment_rad, min_range_m, max_range_m,
        sweep_direction, num_beams, ranges_buf, intensities_buf, offsets_us_buf, pkt,
        acq_mono_valid, acq_start_mono_ns, acq_end_mono_ns, has_range_bias_m, applied_range_bias_m);
    return pkt;
}

}  // namespace gazebo_sim
