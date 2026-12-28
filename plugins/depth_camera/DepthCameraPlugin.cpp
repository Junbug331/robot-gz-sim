#include "DepthCameraPlugin.h"

#include <gazebo_sim_policy/RngSeedPolicy.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/image.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/components/World.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Plane.hh>
#include <sdf/Sphere.hh>
#include <spdlog/spdlog.h>

namespace gazebo_sim
{
namespace
{

gz::sim::Entity owningModelOf(gz::sim::Entity entity, const gz::sim::EntityComponentManager &ecm)
{
    gz::sim::Entity cur = entity;
    while (cur != gz::sim::kNullEntity)
    {
        if (ecm.EntityHasComponentType(cur, gz::sim::components::Model::typeId)) return cur;
        const auto *parent = ecm.Component<gz::sim::components::ParentEntity>(cur);
        if (!parent) return gz::sim::kNullEntity;
        cur = parent->Data();
    }
    return gz::sim::kNullEntity;
}

DepthPose3 toDepthPose3(const gz::math::Pose3d &p)
{
    DepthPose3 out{};
    out.pos = {p.Pos().X(), p.Pos().Y(), p.Pos().Z()};
    const auto &q = p.Rot();
    const double xx = q.X() * q.X(), yy = q.Y() * q.Y(), zz = q.Z() * q.Z();
    const double xy = q.X() * q.Y(), xz = q.X() * q.Z(), yz = q.Y() * q.Z();
    const double wx = q.W() * q.X(), wy = q.W() * q.Y(), wz = q.W() * q.Z();
    out.rot.m[0][0] = 1.0 - 2.0 * (yy + zz);
    out.rot.m[0][1] = 2.0 * (xy - wz);
    out.rot.m[0][2] = 2.0 * (xz + wy);
    out.rot.m[1][0] = 2.0 * (xy + wz);
    out.rot.m[1][1] = 1.0 - 2.0 * (xx + zz);
    out.rot.m[1][2] = 2.0 * (yz - wx);
    out.rot.m[2][0] = 2.0 * (xz - wy);
    out.rot.m[2][1] = 2.0 * (yz + wx);
    out.rot.m[2][2] = 1.0 - 2.0 * (xx + yy);
    return out;
}

std::string formatHeaderDouble(double val)
{
    char      buf[64];
    const int n = std::snprintf(buf, sizeof(buf), "%.17g", val);
    if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf)) return {};
    return std::string(buf, static_cast<std::size_t>(n));
}

bool extractDepthPrimitiveShape(const sdf::Geometry &g, DepthPrimitiveKind &kind, DepthVec3 &dims)
{
    if (g.Type() == sdf::GeometryType::BOX && g.BoxShape())
    {
        kind = DepthPrimitiveKind::Box;
        const auto s = g.BoxShape()->Size();
        dims = {0.5 * s.X(), 0.5 * s.Y(), 0.5 * s.Z()};
        return true;
    }
    if (g.Type() == sdf::GeometryType::CYLINDER && g.CylinderShape())
    {
        kind = DepthPrimitiveKind::Cylinder;
        dims = {g.CylinderShape()->Radius(), 0.5 * g.CylinderShape()->Length(), 0.0};
        return true;
    }
    if (g.Type() == sdf::GeometryType::SPHERE && g.SphereShape())
    {
        kind = DepthPrimitiveKind::Sphere;
        dims = {g.SphereShape()->Radius(), 0.0, 0.0};
        return true;
    }
    if (g.Type() == sdf::GeometryType::PLANE && g.PlaneShape())
    {
        kind = DepthPrimitiveKind::Plane;
        const auto s = g.PlaneShape()->Size();
        dims = {0.5 * s.X(), 0.5 * s.Y(), 0.0};
        return true;
    }
    return false;
}

struct CachedDepthPrimitive
{
    gz::sim::Entity owner_model = gz::sim::kNullEntity;
    DepthPrimitive  prim{};
};

// Process-wide static/dynamic depth primitive cache shared across all DepthCameraPlugin
// instances on the same ECM. Static world-child models are transformed once per topology
// change; dynamic models refresh exact gz::sim::worldPose() once per sim_ns.
struct SharedDepthWorldCache
{
    struct DynamicEntry
    {
        gz::sim::Entity    entity      = gz::sim::kNullEntity;
        gz::sim::Entity    owner_model = gz::sim::kNullEntity;
        DepthPrimitiveKind kind        = DepthPrimitiveKind::Box;
        DepthVec3          dims{};
        bool               has_cached  = false;
        gz::math::Pose3d   last_world_pose{};
        DepthPrimitive     cached_prim{};
    };

    std::mutex                                               mutex;
    const gz::sim::EntityComponentManager                   *ecm                    = nullptr;
    uint64_t                                                 built_epoch            = 0;
    bool                                                     dirty                  = true;
    bool                                                     pending_removal_paused = false;
    int64_t                                                  dirty_check_sim_ns     = -1;
    int64_t                                                  pending_removal_sim_ns = -1;
    const DepthCameraPlugin                                 *dirty_check_caller     = nullptr;
    std::shared_ptr<const std::vector<CachedDepthPrimitive>> static_primitives;
    std::vector<DynamicEntry>                                dynamic_entries;
    int64_t                                                  dynamic_sim_ns         = -1;
    const DepthCameraPlugin                                 *dynamic_updater        = nullptr;
    std::shared_ptr<const std::vector<CachedDepthPrimitive>> dynamic_primitives;
};

struct DepthWorldSnapshot
{
    std::shared_ptr<const std::vector<CachedDepthPrimitive>> static_primitives;
    std::shared_ptr<const std::vector<CachedDepthPrimitive>> dynamic_primitives;
};

SharedDepthWorldCache &sharedDepthWorldCache()
{
    static SharedDepthWorldCache cache;
    return cache;
}

std::atomic<uint64_t> g_depth_scene_config_epoch{1};

void invalidateSharedDepthWorldCache()
{
    g_depth_scene_config_epoch.fetch_add(1, std::memory_order_acq_rel);
}

void noteEcmTopologyChanges(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns, bool paused,
                            const DepthCameraPlugin *caller)
{
    auto &cache = sharedDepthWorldCache();
    std::lock_guard<std::mutex> lock(cache.mutex);
    const uint64_t epoch = g_depth_scene_config_epoch.load(std::memory_order_acquire);
    if (cache.ecm != &ecm || cache.built_epoch != epoch)
    {
        cache.dirty                  = true;
        cache.pending_removal_sim_ns = -1;
        cache.pending_removal_paused = false;
        return;
    }
    if (!paused && cache.pending_removal_sim_ns >= 0 && sim_ns != cache.pending_removal_sim_ns)
    {
        cache.dirty                  = true;
        cache.pending_removal_sim_ns = -1;
    }
    if (!paused && cache.pending_removal_paused)
    {
        cache.dirty                  = true;
        cache.pending_removal_paused = false;
    }
    if (!paused && cache.dirty && cache.pending_removal_sim_ns == sim_ns) return;
    if (!paused && cache.dirty_check_sim_ns == sim_ns && cache.dirty_check_caller != caller) return;
    if (!paused)
    {
        cache.dirty_check_sim_ns = sim_ns;
        cache.dirty_check_caller = caller;
    }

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
        cache.dirty = true;
        if (paused)
            cache.pending_removal_paused = true;
        else
            cache.pending_removal_sim_ns = sim_ns;
    }
    else if (added)
    {
        cache.dirty = true;
    }
}

DepthWorldSnapshot acquireDepthWorldSnapshot(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns,
                                             const DepthCameraPlugin *caller)
{
    auto &cache = sharedDepthWorldCache();
    std::lock_guard<std::mutex> lock(cache.mutex);
    const uint64_t epoch = g_depth_scene_config_epoch.load(std::memory_order_acquire);
    if (cache.pending_removal_sim_ns >= 0 && sim_ns != cache.pending_removal_sim_ns)
    {
        cache.dirty                  = true;
        cache.pending_removal_sim_ns = -1;
    }
    if (cache.pending_removal_paused)
    {
        cache.dirty                  = true;
        cache.pending_removal_paused = false;
    }

    if (cache.dirty || cache.ecm != &ecm || cache.built_epoch != epoch || !cache.static_primitives)
    {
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

        auto static_prims = std::make_shared<std::vector<CachedDepthPrimitive>>();
        cache.dynamic_entries.clear();
        ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
            [&](const gz::sim::Entity &col_ent,
                const gz::sim::components::Collision *,
                const gz::sim::components::Geometry *geom_comp) -> bool {
                if (!removed_cols.empty() && removed_cols.count(col_ent) != 0u) return true;
                const gz::sim::Entity owner = owningModelOf(col_ent, ecm);
                if (!removed_models.empty() && removed_models.count(owner) != 0u) return true;

                DepthPrimitiveKind kind = DepthPrimitiveKind::Box;
                DepthVec3          dims{};
                if (!extractDepthPrimitiveShape(geom_comp->Data(), kind, dims)) return true;

                bool is_static_world_model = false;
                if (owner != gz::sim::kNullEntity)
                {
                    const auto *static_comp = ecm.Component<gz::sim::components::Static>(owner);
                    if (static_comp && static_comp->Data())
                    {
                        const auto *p_model = ecm.Component<gz::sim::components::ParentEntity>(owner);
                        if (p_model && ecm.EntityHasComponentType(p_model->Data(), gz::sim::components::World::typeId))
                        {
                            is_static_world_model = true;
                        }
                    }
                }

                if (is_static_world_model)
                {
                    DepthPrimitive prim{};
                    prim.kind = kind;
                    prim.dims = dims;
                    prim.pose = toDepthPose3(gz::sim::worldPose(col_ent, ecm));
                    static_prims->push_back({owner, prim});
                }
                else
                {
                    SharedDepthWorldCache::DynamicEntry entry{};
                    entry.entity      = col_ent;
                    entry.owner_model = owner;
                    entry.kind        = kind;
                    entry.dims        = dims;
                    cache.dynamic_entries.push_back(entry);
                }
                return true;
            });

        cache.static_primitives = std::move(static_prims);
        cache.ecm               = &ecm;
        cache.built_epoch       = epoch;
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
        cache.dynamic_primitives.reset();
    }

    if (!cache.dynamic_primitives || cache.dynamic_sim_ns != sim_ns || cache.dynamic_updater == caller)
    {
        bool any_changed = !cache.dynamic_primitives ||
                           cache.dynamic_primitives->size() != cache.dynamic_entries.size();
        for (auto &entry : cache.dynamic_entries)
        {
            const gz::math::Pose3d wp = gz::sim::worldPose(entry.entity, ecm);
            if (!entry.has_cached || wp != entry.last_world_pose)
            {
                entry.cached_prim.kind = entry.kind;
                entry.cached_prim.dims = entry.dims;
                entry.cached_prim.pose = toDepthPose3(wp);
                entry.last_world_pose  = wp;
                entry.has_cached       = true;
                any_changed            = true;
            }
        }
        if (any_changed)
        {
            auto dyn = std::make_shared<std::vector<CachedDepthPrimitive>>();
            dyn->reserve(cache.dynamic_entries.size());
            for (const auto &entry : cache.dynamic_entries)
            {
                dyn->push_back({entry.owner_model, entry.cached_prim});
            }
            cache.dynamic_primitives = std::move(dyn);
        }
        cache.dynamic_sim_ns  = sim_ns;
        cache.dynamic_updater = caller;
    }

    return {cache.static_primitives, cache.dynamic_primitives};
}

}  // namespace

void DepthCameraPlugin::Configure(const gz::sim::Entity &entity,
                                  const std::shared_ptr<const sdf::Element> &sdf,
                                  gz::sim::EntityComponentManager &ecm,
                                  gz::sim::EventManager &)
{
    if (!sdf)
    {
        spdlog::error("[Gazebo/DepthCamera] missing SDF element");
        return;
    }
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm))
    {
        spdlog::error("[Gazebo/DepthCamera] plugin must be attached to a <model>");
        return;
    }

    const std::string link_name = sdf->Get<std::string>("link_name", "front_depth_link").first;
    link_entity_ = model_.LinkByName(ecm, link_name);
    if (link_entity_ == gz::sim::kNullEntity)
    {
        spdlog::error("[Gazebo/DepthCamera] link '{}' not found on model '{}'", link_name, model_.Name(ecm));
        return;
    }

    topic_ = sdf->Get<std::string>("topic", "/depth_0/image").first;
    rate_hz_ = sdf->Get<double>("rate_hz", 30.0).first;
    if (!std::isfinite(rate_hz_) || rate_hz_ <= 0.0)
    {
        spdlog::error("[Gazebo/DepthCamera] invalid rate_hz={}", rate_hz_);
        return;
    }
    period_s_ = 1.0 / rate_hz_;

    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    DepthCameraConfig cfg{};
    cfg.cols = sdf->Get<unsigned int>("cols", 64u).first;
    cfg.rows = sdf->Get<unsigned int>("rows", 48u).first;
    cfg.fov_h_rad = sdf->Get<double>("fov_h_deg", 75.0).first * kDegToRad;
    cfg.fov_v_rad = sdf->Get<double>("fov_v_deg", 62.0).first * kDegToRad;
    cfg.min_depth_m = sdf->Get<double>("min_depth_m", 0.32).first;
    cfg.max_depth_m = sdf->Get<double>("max_depth_m", 6.0).first;
    cfg.noise_std_m = sdf->Get<double>("noise_std_m", 0.005).first;

    const std::string lens_kind = sdf->Get<std::string>("lens_model", "pinhole").first;
    if (lens_kind == "standard" || lens_kind == "fisheye")
    {
        cfg.use_lens_model = true;
        cfg.lens = CameraLensConfig::fromPinholeFov(cfg.cols, cfg.rows, cfg.fov_h_rad, cfg.fov_v_rad);
        cfg.lens.kind = (lens_kind == "fisheye") ? CameraLensKind::Fisheye : CameraLensKind::Standard;
        if (sdf->HasElement("fx")) cfg.lens.fx = sdf->Get<double>("fx");
        if (sdf->HasElement("fy")) cfg.lens.fy = sdf->Get<double>("fy");
        if (sdf->HasElement("cx")) cfg.lens.cx = sdf->Get<double>("cx");
        if (sdf->HasElement("cy")) cfg.lens.cy = sdf->Get<double>("cy");
        if (sdf->HasElement("dist_coeffs"))
        {
            std::istringstream iss(sdf->Get<std::string>("dist_coeffs"));
            double val = 0.0;
            std::size_t idx = 0u;
            while (iss >> val)
            {
                if (cfg.lens.kind == CameraLensKind::Fisheye)
                {
                    if (idx < cfg.lens.fisheye_k.size()) cfg.lens.fisheye_k[idx] = val;
                }
                else if (idx < cfg.lens.standard_dist.size())
                {
                    cfg.lens.standard_dist[idx] = val;
                }
                ++idx;
            }
        }
    }
    else if (lens_kind != "pinhole")
    {
        spdlog::error("[Gazebo/DepthCamera] unsupported lens_model='{}' (expected pinhole|standard|fisheye)",
                      lens_kind);
        return;
    }

    std::string err;
    DepthRealismConfig realism_cfg{};
    const std::string realism_preset = sdf->Get<std::string>("depth_realism_preset", "none").first;
    if (!resolveDepthRealismPreset(realism_preset, realism_cfg, err))
    {
        spdlog::error("[Gazebo/DepthCamera] invalid realism preset for '{}': {}", topic_, err);
        return;
    }
    if (sdf->HasElement("depth_quad_noise_coeff"))
    {
        realism_cfg.quad_noise_coeff = sdf->Get<double>("depth_quad_noise_coeff");
    }
    if (sdf->HasElement("depth_edge_dropout_prob"))
    {
        realism_cfg.edge_dropout_prob = sdf->Get<double>("depth_edge_dropout_prob");
    }
    if (sdf->HasElement("depth_edge_jump_m"))
    {
        realism_cfg.edge_jump_m = sdf->Get<double>("depth_edge_jump_m");
    }
    if (sdf->HasElement("depth_edge_noise_std_m"))
    {
        realism_cfg.edge_noise_std_m = sdf->Get<double>("depth_edge_noise_std_m");
    }
    if (sdf->HasElement("depth_glare_dropout_prob"))
    {
        realism_cfg.glare_dropout_prob = sdf->Get<double>("depth_glare_dropout_prob");
    }
    if (!validateDepthRealismConfig(realism_cfg, err))
    {
        spdlog::error("[Gazebo/DepthCamera] invalid realism config for '{}': {}", topic_, err);
        return;
    }

    if (!raycaster_.configure(cfg, err))
    {
        spdlog::error("[Gazebo/DepthCamera] invalid config for '{}': {}", topic_, err);
        return;
    }
    if (!cfg.use_lens_model)
    {
        pinhole_valid_  = true;
        pinhole_fx_str_ = formatHeaderDouble(0.5 * static_cast<double>(cfg.cols) / std::tan(0.5 * cfg.fov_h_rad));
        pinhole_fy_str_ = formatHeaderDouble(0.5 * static_cast<double>(cfg.rows) / std::tan(0.5 * cfg.fov_v_rad));
        pinhole_cx_str_ = formatHeaderDouble(0.5 * static_cast<double>(cfg.cols) - 0.5);
        pinhole_cy_str_ = formatHeaderDouble(0.5 * static_cast<double>(cfg.rows) - 0.5);
    }

    pub_ = node_.Advertise<gz::msgs::Image>(topic_);
    const uint32_t requested_seed = static_cast<uint32_t>(sdf->Get<unsigned int>("rng_seed", 0u).first);
    bool           from_entropy   = false;
    rng_seed_                     = resolveSeed32(requested_seed, &from_entropy);
    realism_seed_                 = deriveSensorSeed(rng_seed_, 0x44343335ULL);
    rng_.seed(rng_seed_);
    realism_rng_.seed(realism_seed_);
    realism_cfg_               = realism_cfg;
    accum_s_                   = period_s_;
    last_sim_ns_               = 0;
    last_dynamic_snapshot_ptr_ = nullptr;
    published_frame_count_     = 0u;
    img_msg_scratch_.Clear();
    img_msg_initialized_       = false;
    configured_                = true;
    invalidateSharedDepthWorldCache();
    spdlog::info("[Gazebo/DepthCamera] configured link={} topic={} {}x{} @ {:.1f} Hz range=[{:.2f}, {:.2f}] m "
                 "realism={} quad={:.4f} edge_drop={:.3f}(jump={:.2f}m,std={:.3f}m) glare_drop={:.3f} "
                 "rng_seed={}({})",
                 link_name, topic_, cfg.cols, cfg.rows, rate_hz_, cfg.min_depth_m, cfg.max_depth_m,
                 realism_preset, realism_cfg_.quad_noise_coeff, realism_cfg_.edge_dropout_prob,
                 realism_cfg_.edge_jump_m, realism_cfg_.edge_noise_std_m, realism_cfg_.glare_dropout_prob,
                 rng_seed_, from_entropy ? "entropy" : "explicit");
}

void DepthCameraPlugin::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &)
{
    accum_s_                   = period_s_;
    last_sim_ns_               = 0;
    last_dynamic_snapshot_ptr_ = nullptr;
    rng_.seed(rng_seed_);
    realism_rng_.seed(realism_seed_);
    depth_mm_.clear();
    realism_orig_scratch_.clear();
    primitives_.clear();
    invalidateSharedDepthWorldCache();
}

void DepthCameraPlugin::PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm)
{
    if (!configured_) return;
    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    noteEcmTopologyChanges(ecm, sim_ns, info.paused, this);
    if (info.paused) return;

    if (sim_ns < last_sim_ns_)
    {
        accum_s_ = period_s_;
    }
    last_sim_ns_ = sim_ns;

    if (!pub_.HasConnections())
    {
        accum_s_ = period_s_;
        return;
    }

    const double dt_s = std::chrono::duration<double>(info.dt).count();
    if (std::isfinite(dt_s) && dt_s > 0.0)
    {
        accum_s_ += dt_s;
    }
    if (accum_s_ + 1e-9 < period_s_) return;
    accum_s_ = std::fmod(accum_s_, period_s_);

    const auto capture_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    collectPrimitives(ecm, sim_ns);
    const DepthPose3 world_T_sensor = toDepthPose3(gz::sim::worldPose(link_entity_, ecm));
    raycaster_.renderDepthMm(world_T_sensor, primitives_, depth_mm_, &rng_, &raycaster_scratch_);
    if (realism_cfg_.enabled())
    {
        applyDepthRealismPostPass(depth_mm_, raycaster_.config().cols, raycaster_.config().rows,
                                  raycaster_.config().min_depth_m, raycaster_.config().max_depth_m,
                                  realism_cfg_, &realism_rng_, &realism_orig_scratch_);
    }

    if (!img_msg_initialized_)
    {
        img_msg_scratch_.Clear();
        auto *capture = img_msg_scratch_.mutable_header()->add_data();
        capture->set_key("capture_steady_ns");
        capture->add_value("0");
        if (pinhole_valid_)
        {
            const auto add_kv = [this](const char *key, const std::string &val) {
                auto *kv = img_msg_scratch_.mutable_header()->add_data();
                kv->set_key(key);
                kv->add_value(val);
            };
            add_kv("pinhole_fx", pinhole_fx_str_);
            add_kv("pinhole_fy", pinhole_fy_str_);
            add_kv("pinhole_cx", pinhole_cx_str_);
            add_kv("pinhole_cy", pinhole_cy_str_);
        }
        img_msg_scratch_.set_width(raycaster_.config().cols);
        img_msg_scratch_.set_height(raycaster_.config().rows);
        img_msg_scratch_.set_step(raycaster_.config().cols * static_cast<uint32_t>(sizeof(uint16_t)));
        img_msg_scratch_.set_pixel_format_type(gz::msgs::PixelFormatType::L_INT16);
        img_msg_initialized_ = true;
    }
    img_msg_scratch_.mutable_header()->mutable_stamp()->set_sec(sim_ns / 1000000000LL);
    img_msg_scratch_.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(sim_ns % 1000000000LL));
    char cap_buf[32];
    const int cap_n = std::snprintf(cap_buf, sizeof(cap_buf), "%lld", static_cast<long long>(capture_ns));
    if (cap_n > 0 && static_cast<std::size_t>(cap_n) < sizeof(cap_buf))
    {
        img_msg_scratch_.mutable_header()->mutable_data(0)->mutable_value(0)->assign(
            cap_buf, static_cast<std::size_t>(cap_n));
    }
    const std::size_t img_bytes = depth_mm_.size() * sizeof(uint16_t);
    auto *img_data = img_msg_scratch_.mutable_data();
    img_data->resize(img_bytes);
    if (img_bytes > 0u)
    {
        std::memcpy(img_data->data(), depth_mm_.data(), img_bytes);
    }
    pub_.Publish(img_msg_scratch_);
    ++published_frame_count_;
}

void DepthCameraPlugin::collectPrimitives(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns)
{
    const DepthWorldSnapshot snapshot = acquireDepthWorldSnapshot(ecm, sim_ns, this);
    last_dynamic_snapshot_ptr_        = snapshot.dynamic_primitives.get();
    primitives_.clear();
    const std::size_t static_n = snapshot.static_primitives ? snapshot.static_primitives->size() : 0u;
    const std::size_t dyn_n    = snapshot.dynamic_primitives ? snapshot.dynamic_primitives->size() : 0u;
    primitives_.reserve(static_n + dyn_n);
    const gz::sim::Entity self_model = model_.Entity();
    if (snapshot.static_primitives)
    {
        for (const auto &item : *snapshot.static_primitives)
        {
            if (item.owner_model != self_model) primitives_.push_back(item.prim);
        }
    }
    if (snapshot.dynamic_primitives)
    {
        for (const auto &item : *snapshot.dynamic_primitives)
        {
            if (item.owner_model != self_model) primitives_.push_back(item.prim);
        }
    }
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::DepthCameraPlugin,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPostUpdate,
              gz::sim::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::DepthCameraPlugin, "gazebo_sim::DepthCameraPlugin")
