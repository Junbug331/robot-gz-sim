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
#include <unordered_set>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/components/World.hh>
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

bool extractPrimitiveShape(const sdf::Geometry &g, RayPrimitiveKind &kind, RayVec3 &dims)
{
    if (g.Type() == sdf::GeometryType::BOX && g.BoxShape())
    {
        const gz::math::Vector3d h = g.BoxShape()->Size() * 0.5;
        kind                       = RayPrimitiveKind::Box;
        dims                       = {h.X(), h.Y(), h.Z()};
        return true;
    }
    if (g.Type() == sdf::GeometryType::CYLINDER && g.CylinderShape())
    {
        kind = RayPrimitiveKind::Cylinder;
        dims = {g.CylinderShape()->Radius(), g.CylinderShape()->Length() * 0.5, 0.0};
        return true;
    }
    if (g.Type() == sdf::GeometryType::SPHERE && g.SphereShape())
    {
        kind = RayPrimitiveKind::Sphere;
        dims = {g.SphereShape()->Radius(), 0.0, 0.0};
        return true;
    }
    return false;
}

// Process-wide shared static/dynamic collider cache keyed by ECM pointer and sim_ns.
// Every SweptLidarPlugin instance in a multi-robot world shares one static RayGrid2D and one
// per-step dynamic collider pose snapshot instead of rebuilding and calling worldPose() N times.
struct SharedWorldCache
{
    struct DynamicEntry
    {
        gz::sim::Entity  entity      = gz::sim::kNullEntity;
        gz::sim::Entity  parent_link = gz::sim::kNullEntity;
        gz::sim::Entity  owner_model = gz::sim::kNullEntity;
        std::string      collision_name;
        std::string      full_name;
        gz::math::Pose3d col_local_pose{};
        bool             direct_link_child = false;
        RayPrimitiveKind kind              = RayPrimitiveKind::Box;
        RayVec3          dims{};
        bool             has_cached        = false;
        gz::math::Pose3d last_world_pose{};
        RayCollider      cached_collider{};
    };

    std::mutex                                      mutex;
    const gz::sim::EntityComponentManager          *ecm                    = nullptr;
    uint64_t                                        built_epoch            = 0;
    bool                                            dirty                  = true;
    int64_t                                         dirty_check_sim_ns     = -1;
    int64_t                                         pending_removal_sim_ns = -1;
    const SweptLidarPlugin                         *dirty_check_caller     = nullptr;
    std::shared_ptr<const RayGrid2D>                static_grid;
    std::shared_ptr<const std::vector<RayCollider>> static_colliders;
    std::shared_ptr<const std::vector<std::string>> static_names;
    uint64_t                                        static_build_seq   = 0u;
    std::vector<DynamicEntry>                       dynamic_entries;
    int64_t                                         dynamic_sim_ns     = -1;
    const SweptLidarPlugin                         *dynamic_updater    = nullptr;
    std::shared_ptr<const std::vector<RayCollider>> dynamic_colliders;
    std::shared_ptr<const std::vector<std::string>> dynamic_names;
    std::shared_ptr<const std::vector<std::string>> dynamic_full_names;
};

struct WorldSnapshot
{
    std::shared_ptr<const RayGrid2D>                static_grid;
    std::shared_ptr<const std::vector<RayCollider>> static_colliders;
    std::shared_ptr<const std::vector<std::string>> static_names;
    uint64_t                                        static_build_seq = 0u;
    std::shared_ptr<const std::vector<RayCollider>> dynamic_colliders;
    std::shared_ptr<const std::vector<std::string>> dynamic_names;
    std::shared_ptr<const std::vector<std::string>> dynamic_full_names;
};

SharedWorldCache &sharedWorldCache()
{
    static SharedWorldCache cache;
    return cache;
}

std::atomic<uint64_t> g_scene_config_epoch{1};

void invalidateSharedWorldCache()
{
    g_scene_config_epoch.fetch_add(1, std::memory_order_acq_rel);
}

void noteEcmTopologyChanges(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns,
                            const SweptLidarPlugin *caller)
{
    auto &cache = sharedWorldCache();
    std::lock_guard<std::mutex> lock(cache.mutex);
    const uint64_t epoch = g_scene_config_epoch.load(std::memory_order_acquire);
    if (cache.ecm != &ecm || cache.built_epoch != epoch)
    {
        cache.dirty                  = true;
        cache.pending_removal_sim_ns = -1;
        return;
    }
    // Any removal observed on an earlier sim step completes during ProcessRemoveEntityRequests()
    // after PostUpdate, so force a post-removal rebuild once sim time advances past that step.
    if (cache.pending_removal_sim_ns >= 0 && sim_ns != cache.pending_removal_sim_ns)
    {
        cache.dirty                  = true;
        cache.pending_removal_sim_ns = -1;
    }
    if (cache.dirty && cache.pending_removal_sim_ns == sim_ns) return;
    if (cache.dirty_check_sim_ns == sim_ns && cache.dirty_check_caller != caller) return;
    cache.dirty_check_sim_ns = sim_ns;
    cache.dirty_check_caller = caller;

    bool added   = false;
    bool removed = false;
    ecm.EachRemoved<gz::sim::components::Collision, gz::sim::components::Geometry>(
        [&](const gz::sim::Entity &, const gz::sim::components::Collision *,
            const gz::sim::components::Geometry *) -> bool {
            removed = true;
            return false;
        });
    if (!removed)
    {
        ecm.EachRemoved<gz::sim::components::Model>(
            [&](const gz::sim::Entity &, const gz::sim::components::Model *) -> bool {
                removed = true;
                return false;
            });
    }
    if (!removed && !cache.dirty)
    {
        ecm.EachNew<gz::sim::components::Collision, gz::sim::components::Geometry>(
            [&](const gz::sim::Entity &, const gz::sim::components::Collision *,
                const gz::sim::components::Geometry *) -> bool {
                added = true;
                return false;
            });
    }
    if (removed)
    {
        cache.dirty                  = true;
        cache.pending_removal_sim_ns = sim_ns;
    }
    else if (added)
    {
        cache.dirty = true;
    }
}

WorldSnapshot
acquireWorldSnapshot(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns,
                     const SweptLidarPlugin *caller)
{
    auto &cache = sharedWorldCache();
    std::lock_guard<std::mutex> lock(cache.mutex);
    const uint64_t epoch = g_scene_config_epoch.load(std::memory_order_acquire);
    if (cache.pending_removal_sim_ns >= 0 && sim_ns != cache.pending_removal_sim_ns)
    {
        cache.dirty                  = true;
        cache.pending_removal_sim_ns = -1;
    }
    if (cache.dirty || cache.ecm != &ecm || cache.built_epoch != epoch || !cache.static_grid)
    {
        // Entities queued via RequestRemoveEntity() remain visible to ecm.Each() during the same
        // step's PostUpdate until ProcessRemoveEntityRequests() runs; exclude them immediately
        // and retain dirty=true until a subsequent step confirms post-deletion topology.
        std::unordered_set<gz::sim::Entity> removed_cols;
        std::unordered_set<gz::sim::Entity> removed_models;
        ecm.EachRemoved<gz::sim::components::Collision, gz::sim::components::Geometry>(
            [&](const gz::sim::Entity &col_ent, const gz::sim::components::Collision *,
                const gz::sim::components::Geometry *) -> bool {
                removed_cols.insert(col_ent);
                return true;
            });
        ecm.EachRemoved<gz::sim::components::Model>(
            [&](const gz::sim::Entity &model_ent, const gz::sim::components::Model *) -> bool {
                removed_models.insert(model_ent);
                return true;
            });

        auto static_cols  = std::make_shared<std::vector<RayCollider>>();
        auto static_names = std::make_shared<std::vector<std::string>>();
        cache.dynamic_entries.clear();
        ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
            [&](const gz::sim::Entity &col_ent,
                const gz::sim::components::Collision *,
                const gz::sim::components::Geometry *geom_comp) -> bool {
                if (!removed_cols.empty() && removed_cols.count(col_ent) != 0u) return true;
                const gz::sim::Entity owner = owningModelOf(col_ent, ecm);
                if (!removed_models.empty() && removed_models.count(owner) != 0u) return true;
                RayPrimitiveKind      kind  = RayPrimitiveKind::Box;
                RayVec3               dims{};
                if (!extractPrimitiveShape(geom_comp->Data(), kind, dims)) return true;

                std::string col_name;
                if (const auto *name_comp = ecm.Component<gz::sim::components::Name>(col_ent))
                {
                    col_name = name_comp->Data();
                }
                std::string owner_name;
                if (const auto *owner_name_comp = ecm.Component<gz::sim::components::Name>(owner))
                {
                    owner_name = owner_name_comp->Data();
                }
                const std::string full_name =
                    owner_name.empty() ? col_name : (col_name.empty() ? owner_name : (owner_name + "/" + col_name));

                const auto *static_comp = ecm.Component<gz::sim::components::Static>(owner);
                if (static_comp && static_comp->Data())
                {
                    const gz::math::Pose3d wp  = gz::sim::worldPose(col_ent, ecm);
                    const gz::math::Pose3d inv = wp.Inverse();
                    RayCollider            col = makeRayColliderFromWorldAndInverse(
                        kind,
                        {wp.Pos().X(), wp.Pos().Y(), wp.Pos().Z()},
                        {wp.Rot().X(), wp.Rot().Y(), wp.Rot().Z(), wp.Rot().W()},
                        {inv.Pos().X(), inv.Pos().Y(), inv.Pos().Z()},
                        {inv.Rot().X(), inv.Rot().Y(), inv.Rot().Z(), inv.Rot().W()},
                        dims);
                    col.owner_id = static_cast<uint64_t>(owner);
                    static_cols->push_back(col);
                    static_names->push_back(full_name);
                }
                else
                {
                    SharedWorldCache::DynamicEntry entry{};
                    entry.entity         = col_ent;
                    entry.owner_model    = owner;
                    entry.collision_name = std::move(col_name);
                    entry.full_name      = full_name;
                    entry.kind           = kind;
                    entry.dims           = dims;
                    const auto *p_col = ecm.Component<gz::sim::components::ParentEntity>(col_ent);
                    if (p_col && ecm.EntityHasComponentType(p_col->Data(), gz::sim::components::Link::typeId))
                    {
                        const auto *p_link  = ecm.Component<gz::sim::components::ParentEntity>(p_col->Data());
                        const auto *p_model = ecm.Component<gz::sim::components::ParentEntity>(owner);
                        if (p_link && p_link->Data() == owner && p_model &&
                            ecm.EntityHasComponentType(p_model->Data(), gz::sim::components::World::typeId))
                        {
                            entry.parent_link       = p_col->Data();
                            entry.direct_link_child = true;
                            if (const auto *cpose = ecm.Component<gz::sim::components::Pose>(col_ent))
                            {
                                entry.col_local_pose = cpose->Data();
                            }
                        }
                    }
                    cache.dynamic_entries.push_back(entry);
                }
                return true;
            });

        auto grid = std::make_shared<RayGrid2D>();
        grid->build(*static_cols, 2.0);
        cache.static_grid      = std::move(grid);
        cache.static_colliders = std::move(static_cols);
        cache.static_names     = std::move(static_names);
        ++cache.static_build_seq;
        cache.ecm              = &ecm;
        cache.built_epoch      = epoch;
        const bool had_pending_removal =
            !removed_cols.empty() || !removed_models.empty() || (cache.pending_removal_sim_ns == sim_ns);
        if (had_pending_removal)
        {
            cache.pending_removal_sim_ns = sim_ns;
            cache.dirty                  = true;
        }
        else
        {
            cache.dirty = false;
        }
        cache.dynamic_sim_ns = -1;
        cache.dynamic_colliders.reset();
        cache.dynamic_names.reset();
        cache.dynamic_full_names.reset();
    }

    if (!cache.dynamic_colliders || cache.dynamic_sim_ns != sim_ns || cache.dynamic_updater == caller)
    {
        auto dyn            = std::make_shared<std::vector<RayCollider>>();
        auto dyn_names      = std::make_shared<std::vector<std::string>>();
        auto dyn_full_names = std::make_shared<std::vector<std::string>>();
        dyn->reserve(cache.dynamic_entries.size());
        dyn_names->reserve(cache.dynamic_entries.size());
        dyn_full_names->reserve(cache.dynamic_entries.size());
        for (auto &entry : cache.dynamic_entries)
        {
            gz::math::Pose3d wp;
            if (entry.direct_link_child)
            {
                const auto *mp = ecm.Component<gz::sim::components::Pose>(entry.owner_model);
                const auto *lp = ecm.Component<gz::sim::components::Pose>(entry.parent_link);
                const gz::math::Pose3d model_p = mp ? mp->Data() : gz::math::Pose3d::Zero;
                const gz::math::Pose3d link_p  = lp ? lp->Data() : gz::math::Pose3d::Zero;
                wp                             = model_p * link_p * entry.col_local_pose;
            }
            else
            {
                wp = gz::sim::worldPose(entry.entity, ecm);
            }
            if (!entry.has_cached || wp != entry.last_world_pose)
            {
                const gz::math::Pose3d inv = wp.Inverse();
                RayCollider            col = makeRayColliderFromWorldAndInverse(
                    entry.kind,
                    {wp.Pos().X(), wp.Pos().Y(), wp.Pos().Z()},
                    {wp.Rot().X(), wp.Rot().Y(), wp.Rot().Z(), wp.Rot().W()},
                    {inv.Pos().X(), inv.Pos().Y(), inv.Pos().Z()},
                    {inv.Rot().X(), inv.Rot().Y(), inv.Rot().Z(), inv.Rot().W()},
                    entry.dims);
                col.owner_id          = static_cast<uint64_t>(entry.owner_model);
                entry.last_world_pose = wp;
                entry.cached_collider = col;
                entry.has_cached      = true;
            }
            dyn->push_back(entry.cached_collider);
            dyn_names->push_back(entry.collision_name);
            dyn_full_names->push_back(entry.full_name);
        }
        cache.dynamic_colliders  = std::move(dyn);
        cache.dynamic_names      = std::move(dyn_names);
        cache.dynamic_full_names = std::move(dyn_full_names);
        cache.dynamic_sim_ns     = sim_ns;
        cache.dynamic_updater    = caller;
    }

    return {cache.static_grid, cache.static_colliders, cache.static_names, cache.static_build_seq,
            cache.dynamic_colliders, cache.dynamic_names, cache.dynamic_full_names};
}

// Single shared /marker service discovery probe across all SweptLidarPlugin instances so an
// 8-robot (16-LiDAR) fleet does not launch 16 concurrent gz-transport ServiceList() sweeps.
bool sharedMarkerServicePresent()
{
    using Clock = std::chrono::steady_clock;
    static std::mutex          mu;
    static Clock::time_point   next_check = Clock::time_point::min();
    static bool                cached     = false;
    static gz::transport::Node probe_node;

    std::lock_guard<std::mutex> lock(mu);
    const auto now = Clock::now();
    if (now >= next_check)
    {
        std::vector<std::string> services;
        probe_node.ServiceList(services);
        cached     = std::find(services.begin(), services.end(), "/marker") != services.end();
        next_check = now + std::chrono::milliseconds(1500);
    }
    return cached;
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

    uint32_t    requested_seed   = 0u;
    bool        sdf_had_seed     = false;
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
        if (sdf->HasElement("sweep_direction"))
            sweep_direction_ = sdf->Get<int>("sweep_direction") < 0 ? -1 : 1;
        if (sdf->HasElement("min_range_m")) min_range_m_ = std::max(0.01, sdf->Get<double>("min_range_m"));
        if (sdf->HasElement("max_range_m")) max_range_m_ = std::max(min_range_m_ + 0.1, sdf->Get<double>("max_range_m"));
        if (sdf->HasElement("range_noise_std_m")) range_noise_std_m_ = std::max(0.0, sdf->Get<double>("range_noise_std_m"));
        if (sdf->HasElement("range_noise_per_m")) range_noise_per_m_ = std::max(0.0, sdf->Get<double>("range_noise_per_m"));
        if (sdf->HasElement("range_bias_m")) range_bias_m_ = sdf->Get<double>("range_bias_m");
        if (sdf->HasElement("range_bias_rw_std")) range_bias_rw_std_ = std::max(0.0, sdf->Get<double>("range_bias_rw_std"));
        if (sdf->HasElement("range_bias_corr_time_s"))
            range_bias_corr_time_s_ = std::max(0.0, sdf->Get<double>("range_bias_corr_time_s"));
        if (sdf->HasElement("edge_veiling_prob"))
            edge_veiling_prob_ = std::clamp(sdf->Get<double>("edge_veiling_prob"), 0.0, 1.0);
        if (sdf->HasElement("edge_jump_m")) edge_jump_m_ = std::max(0.05, sdf->Get<double>("edge_jump_m"));
        if (sdf->HasElement("heavy_tail_prob"))
            heavy_tail_prob_ = std::clamp(sdf->Get<double>("heavy_tail_prob"), 0.0, 1.0);
        if (sdf->HasElement("heavy_tail_std_m"))
            heavy_tail_std_m_ = std::max(0.0, sdf->Get<double>("heavy_tail_std_m"));
        if (sdf->HasElement("burst_dropout_prob"))
            burst_dropout_prob_ = std::clamp(sdf->Get<double>("burst_dropout_prob"), 0.0, 1.0);
        if (sdf->HasElement("burst_dropout_max_len"))
            burst_dropout_max_len_ = std::clamp<uint32_t>(sdf->Get<unsigned int>("burst_dropout_max_len"), 1u, 16u);
        if (sdf->HasElement("low_remission_max_range_m"))
        {
            const double val = sdf->Get<double>("low_remission_max_range_m");
            low_remission_max_range_m_ = (std::isfinite(val) && val > 0.0) ? std::max(min_range_m_, val) : 0.0;
        }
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
    noise_cfg_.range_bias_m      = range_bias_m_;
    noise_cfg_.range_bias_rw_std = range_bias_rw_std_;
    noise_cfg_.range_bias_corr_time_s = range_bias_corr_time_s_;
    active_range_bias_m_         = 0.0;
    noise_cfg_.edge_veiling_prob     = edge_veiling_prob_;
    noise_cfg_.edge_jump_m           = edge_jump_m_;
    noise_cfg_.heavy_tail_prob       = heavy_tail_prob_;
    noise_cfg_.heavy_tail_std_m      = heavy_tail_std_m_;
    noise_cfg_.burst_dropout_prob        = burst_dropout_prob_;
    noise_cfg_.burst_dropout_max_len     = burst_dropout_max_len_;
    noise_cfg_.low_remission_max_range_m = low_remission_max_range_m_;
    low_remission_tokens_                = parsePipePatterns(low_remission_pattern_);
    have_prev_slice_pose_                = false;
    prev_slice_sim_ns_                   = 0;
    latest_twist_                        = SweptTwist2D{};
    cached_static_build_seq_             = 0u;
    cached_static_low_remission_.clear();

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
    beam_cos_.resize(num_beams_);
    beam_sin_.resize(num_beams_);
    beam_inside_view_.resize(num_beams_);
    for (uint32_t i = 0; i < num_beams_; ++i)
    {
        const double dev_bearing = static_cast<double>(angle_min_rad_) +
                                   static_cast<double>(i) * static_cast<double>(sweep_direction_) *
                                       static_cast<double>(angle_increment_rad_);
        const double phys_bearing = upside_down_ ? -dev_bearing : dev_bearing;
        beam_cos_[i]              = std::cos(phys_bearing);
        beam_sin_[i]              = std::sin(phys_bearing);
        beam_inside_view_[i]      = beamInsideSimView(phys_bearing) ? 1u : 0u;
    }
    invalidateSharedWorldCache();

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

void SweptLidarPlugin::onResetMessage(const gz::msgs::Empty &)
{
    pending_reset_.store(true, std::memory_order_release);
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
    latest_twist_            = SweptTwist2D{};
    cached_static_build_seq_ = 0u;
    cached_static_low_remission_.clear();
    low_remission_colliders_scratch_.clear();
    active_range_bias_m_  = 0.0;
    rng_.seed(noise_seed_);
    invalidateSharedWorldCache();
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
    noteEcmTopologyChanges(ecm, sim_ns, this);
    if (sim_ns <= 0) return;
    if (pending_reset_.exchange(false, std::memory_order_acq_rel))
    {
        resetState();
    }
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

    // Skip whole missed revolutions after a simulation time jump.
    const int64_t first_due_ns = scan_start_sim_ns_ + sliceOffsetNs(0);
    if (!full_circle_ && next_slice_idx_ == 0 && scan_period_ns_ > 0 &&
        sim_ns - first_due_ns >= scan_period_ns_)
    {
        scan_start_sim_ns_ += ((sim_ns - first_due_ns) / scan_period_ns_) * scan_period_ns_;
    }

    bool             have_lidar_pose = false;
    gz::math::Pose3d lidar_pose{};
    if (continuous_beam_interp_ && slices_per_rev_ > 1u)
    {
        lidar_pose      = gz::sim::worldPose(sensor_link_, ecm);
        have_lidar_pose = true;
        if (have_prev_slice_pose_ && sim_ns > prev_slice_sim_ns_)
        {
            const double dt_s = static_cast<double>(sim_ns - prev_slice_sim_ns_) * 1e-9;
            if (dt_s > 1e-6 && dt_s < 0.25)
            {
                latest_twist_.vx_world_mps = (lidar_pose.Pos().X() - prev_slice_pose_.Pos().X()) / dt_s;
                latest_twist_.vy_world_mps = (lidar_pose.Pos().Y() - prev_slice_pose_.Pos().Y()) / dt_s;
                latest_twist_.wz_rad_s     = wrapPiSwept(lidar_pose.Rot().Yaw() - prev_slice_pose_.Rot().Yaw()) / dt_s;
            }
            else
            {
                latest_twist_ = SweptTwist2D{};
            }
            prev_slice_pose_   = lidar_pose;
            prev_slice_sim_ns_ = sim_ns;
        }
        else if (!have_prev_slice_pose_)
        {
            prev_slice_pose_      = lidar_pose;
            prev_slice_sim_ns_    = sim_ns;
            have_prev_slice_pose_ = true;
            latest_twist_         = SweptTwist2D{};
        }
    }

    int64_t target_ns = scan_start_sim_ns_ + sliceOffsetNs(next_slice_idx_);
    if (sim_ns < target_ns) return;

    const WorldSnapshot snapshot          = acquireWorldSnapshot(ecm, sim_ns, this);
    const auto         &static_grid       = snapshot.static_grid;
    const auto         &shared_dyn        = snapshot.dynamic_colliders;
    const auto         &shared_names      = snapshot.dynamic_names;
    const auto         &shared_full_names = snapshot.dynamic_full_names;
    if (!have_lidar_pose) lidar_pose = gz::sim::worldPose(sensor_link_, ecm);

    const gz::math::Vector3d c0            = lidar_pose.Rot().RotateVector(gz::math::Vector3d::UnitX);
    const gz::math::Vector3d c1            = lidar_pose.Rot().RotateVector(gz::math::Vector3d::UnitY);
    const double             max_abs_dir_z = std::hypot(c0.Z(), c1.Z());
    const double             z_tol         = max_range_m_ * max_abs_dir_z + 0.01;
    const double             z_lo          = lidar_pose.Pos().Z() - z_tol;
    const double             z_hi          = lidar_pose.Pos().Z() + z_tol;

    const bool track_low_remission =
        noise_cfg_.low_remission_max_range_m > 0.0 && noise_cfg_.low_remission_max_range_m < max_range_m_ &&
        !low_remission_tokens_.empty();
    low_remission_colliders_scratch_.clear();
    if (track_low_remission)
    {
        if (cached_static_build_seq_ != snapshot.static_build_seq)
        {
            cached_static_low_remission_.clear();
            if (snapshot.static_colliders && snapshot.static_names)
            {
                const std::size_t n = std::min(snapshot.static_colliders->size(), snapshot.static_names->size());
                for (std::size_t idx = 0; idx < n; ++idx)
                {
                    if (matchesAnyPatternCaseInsensitive((*snapshot.static_names)[idx], low_remission_tokens_))
                    {
                        cached_static_low_remission_.push_back((*snapshot.static_colliders)[idx]);
                    }
                }
            }
            cached_static_build_seq_ = snapshot.static_build_seq;
        }
        for (const RayCollider &col : cached_static_low_remission_)
        {
            if (col.max_z < z_lo || col.min_z > z_hi) continue;
            low_remission_colliders_scratch_.push_back(col);
        }
    }

    // Filter shared dynamic colliders by owning model (exclude self except opt-in self-occluders) and slice Z-band.
    dynamic_colliders_scratch_.clear();
    self_occluders_scratch_.clear();
    if (shared_dyn && !shared_dyn->empty())
    {
        const uint64_t self_owner = static_cast<uint64_t>(model_.Entity());
        for (std::size_t idx = 0; idx < shared_dyn->size(); ++idx)
        {
            const RayCollider &col = (*shared_dyn)[idx];
            if (col.max_z < z_lo || col.min_z > z_hi) continue;
            if (col.owner_id == self_owner)
            {
                if (!self_occlude_collision_pattern_.empty() && shared_names && idx < shared_names->size() &&
                    (*shared_names)[idx].find(self_occlude_collision_pattern_) != std::string::npos)
                {
                    self_occluders_scratch_.push_back(col);
                }
                continue;
            }
            dynamic_colliders_scratch_.push_back(col);
            if (track_low_remission && shared_full_names && idx < shared_full_names->size() &&
                matchesAnyPatternCaseInsensitive((*shared_full_names)[idx], low_remission_tokens_))
            {
                low_remission_colliders_scratch_.push_back(col);
            }
        }
    }

    const SweptTwist2D slice_twist = (continuous_beam_interp_ && slices_per_rev_ > 1u) ? latest_twist_ : SweptTwist2D{};

    bool published_this_tick = false;
    do
    {
        const int64_t sample_ns      = full_circle_ ? sim_ns : target_ns;
        const int32_t offset_us      = slices_per_rev_ == 1u ? 0 : (sample_ns - scan_start_sim_ns_) / 1000;
        const int64_t pose_offset_ns = sim_ns - scan_start_sim_ns_;
        castSlice(next_slice_idx_, offset_us, pose_offset_ns, lidar_pose, slice_twist, active_dropout, *static_grid);
        if (++next_slice_idx_ == slices_per_rev_)
        {
            if (noise_cfg_.range_bias_rw_std > 0.0 && scan_period_ns_ > 0)
            {
                active_range_bias_m_ = stepRangeBiasDrift(
                    active_range_bias_m_, noise_cfg_, static_cast<double>(scan_period_ns_) * 1e-9, noise_dist_(rng_));
            }
            applyEdgeVeilingPass(noise_cfg_, ranges_buf_, rng_);
            applyHeavyTailAndBurstDropoutPass(noise_cfg_, ranges_buf_, rng_);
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

void SweptLidarPlugin::castSlice(uint32_t slice, int32_t offset_us, int64_t pose_offset_ns,
                                 const gz::math::Pose3d &lidar_pose, const SweptTwist2D &twist, double active_dropout,
                                 const RayGrid2D &static_grid)
{
    const uint64_t    self_owner   = static_cast<uint64_t>(model_.Entity());
    const bool        interp       = continuous_beam_interp_ && slices_per_rev_ > 1u;
    const bool        has_motion   =
        interp && (twist.vx_world_mps != 0.0 || twist.vy_world_mps != 0.0 || twist.wz_rad_s != 0.0);
    const SweptPose2D ref_2d{lidar_pose.Pos().X(), lidar_pose.Pos().Y(), lidar_pose.Rot().Yaw()};
    const double      origin_z     = lidar_pose.Pos().Z();
    const int64_t     scan_span_ns = slices_per_rev_ == 1u ? 0 : sliceOffsetNs(slices_per_rev_ - 1u);
    const int64_t     cur_slice_ns = static_cast<int64_t>(offset_us) * 1000LL;
    const int64_t     next_slice_ns =
        (slice + 1u < slices_per_rev_) ? sliceOffsetNs(slice + 1u) : scan_span_ns;
    const double max_interp_dt_s = std::clamp(
        2.0 * static_cast<double>(scan_period_ns_) * 1e-9 / static_cast<double>(std::max<uint32_t>(1u, slices_per_rev_)) +
            0.002,
        0.005, 0.05);
    const uint32_t i_begin = (static_cast<uint64_t>(slice) * num_beams_) / slices_per_rev_;
    const uint32_t i_end   = ((static_cast<uint64_t>(slice) + 1u) * num_beams_) / slices_per_rev_;
    const RayVec3  static_origin{lidar_pose.Pos().X(), lidar_pose.Pos().Y(), origin_z};
    const gz::math::Quaterniond &base_rot = lidar_pose.Rot();

    for (uint32_t i = i_begin; i < i_end; ++i)
    {
        const int32_t beam_us = !interp
                                    ? offset_us
                                    : computeSliceBeamOffsetUs(
                                          i, i_begin, i_end, cur_slice_ns, next_slice_ns, scan_span_ns);
        offsets_us_buf_[i] = beam_us;

        if (!beam_inside_view_[i] || (active_dropout > 0.0 && unit_dist_(rng_) < active_dropout))
        {
            ranges_buf_[i]      = 0.0f;
            intensities_buf_[i] = 0.0f;
            continue;
        }
        const gz::math::Vector3d dir_local(beam_cos_[i], beam_sin_[i], 0.0);
        const gz::math::Vector3d static_dir_w = base_rot.RotateVector(dir_local);
        RayVec3                  origin_w     = static_origin;
        gz::math::Vector3d       dir_w        = static_dir_w;
        if (has_motion)
        {
            const double dt_beam_s = computeClampedBeamDtS(beam_us, pose_offset_ns, max_interp_dt_s);
            if (dt_beam_s != 0.0)
            {
                const SweptPose2D beam_2d = interpolateSweptPose2D(ref_2d, twist, dt_beam_s);
                origin_w                  = {beam_2d.x_m, beam_2d.y_m, origin_z};
                const gz::math::Quaterniond d_yaw_q(0.0, 0.0, twist.wz_rad_s * dt_beam_s);
                dir_w = (d_yaw_q * base_rot).RotateVector(dir_local);
            }
        }
        double self_hit = 0.0;
        if (!self_occluders_scratch_.empty())
        {
            // Self-occluders move rigidly with sensor_link_ at lidar_pose, so test in the rigid frame.
            self_hit = castRayCulled(static_origin, {static_dir_w.X(), static_dir_w.Y(), static_dir_w.Z()},
                                     1e-4, max_range_m_, self_occluders_scratch_);
        }
        double range             = 0.0;
        bool   hit_self_occluder = false;
        if (self_hit > 0.0 && self_hit < min_range_m_)
        {
            // Blocked by sensor mount/shroud inside close blind zone -> invalid dropout.
            range = 0.0;
        }
        else
        {
            const double world_max = (self_hit > 0.0) ? std::min(max_range_m_, self_hit) : max_range_m_;
            range = static_grid.castRay(origin_w, {dir_w.X(), dir_w.Y(), dir_w.Z()},
                                        min_range_m_, world_max, dynamic_colliders_scratch_, self_owner);
            if (self_hit > 0.0 && (range <= 0.0 || self_hit < range))
            {
                range             = self_hit;
                hit_self_occluder = true;
            }
        }
        bool hit_low_remission = false;
        if (range > 0.0 && !hit_self_occluder && noise_cfg_.low_remission_max_range_m > 0.0 &&
            !low_remission_colliders_scratch_.empty())
        {
            const double low_hit = castRayCulled(origin_w, {dir_w.X(), dir_w.Y(), dir_w.Z()},
                                                 min_range_m_, range + 1e-4, low_remission_colliders_scratch_);
            if (low_hit > 0.0 && std::abs(low_hit - range) <= 1e-3)
            {
                hit_low_remission = true;
                range             = applyLowRemissionRangeLimit(noise_cfg_, range, true);
            }
        }
        if (range > 0.0 &&
            (noise_cfg_.range_noise_std_m > 0.0 || noise_cfg_.range_noise_per_m > 0.0 ||
             noise_cfg_.range_bias_m != 0.0 || active_range_bias_m_ != 0.0))
        {
            range = applyRangeNoise(noise_cfg_, range, noise_dist_(rng_), active_range_bias_m_);
        }
        ranges_buf_[i]      = static_cast<float>(range);
        intensities_buf_[i] = range > 0.0 ? (hit_low_remission ? 40.0f : 200.0f) : 0.0f;
    }
}

void SweptLidarPlugin::publishCompletedScan(int64_t scan_end_sim_ns, bool silenced,
                                            const gz::math::Pose3d &lidar_pose)
{
    if (silenced) return;

    if (laser_pub_.HasConnections())
    {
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
    }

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
    std::unique_ptr<gz::transport::Node> pub_node;
    auto next_discovery = Clock::time_point::min();
    std::vector<float> ranges;
    std::unique_lock<std::mutex> lock(marker_mutex_);
    while (!marker_stop_)
    {
        if (Clock::now() >= next_discovery)
        {
            lock.unlock();
            const bool active = sharedMarkerServicePresent();
            next_discovery    = Clock::now() + std::chrono::milliseconds(1500);
            lock.lock();
            marker_active_ = active;
        }
        if (marker_active_ && !marker_ranges_.empty() && !marker_stop_)
        {
            const auto pose = marker_pose_;
            ranges.clear();
            ranges.swap(marker_ranges_);
            lock.unlock();
            if (!pub_node) pub_node = std::make_unique<gz::transport::Node>();
            publishMarker(*pub_node, pose, ranges);
            lock.lock();
        }
        marker_wake_.wait_for(lock, std::chrono::milliseconds(200), [this] { return marker_stop_; });
    }
}

void SweptLidarPlugin::publishMarker(gz::transport::Node &node, const gz::math::Pose3d &lidar_pose,
                                     const std::vector<float> &ranges) const
{
    gz::msgs::Marker rays;
    const std::string ns = marker_ns_prefix_.empty()
                               ? ("swept_lidar_" + std::to_string(sensor_id_))
                               : (marker_ns_prefix_ + "_swept_lidar_" + std::to_string(sensor_id_));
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
