#include "SweptLidarWorldCache.h"

#include <gazebo_sim_policy/SweptLidarNoiseModel.h>

#include <atomic>
#include <mutex>
#include <unordered_set>
#include <utility>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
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

gz::sim::Entity owningModelOf(gz::sim::Entity entity, const gz::sim::EntityComponentManager &ecm)
{
    gz::sim::Entity cur = entity;
    for (int depth = 0; depth < 16; ++depth)
    {
        if (ecm.EntityHasComponentType(cur, gz::sim::components::Model::typeId)) return cur;
        const auto *parent_comp = ecm.Component<gz::sim::components::ParentEntity>(cur);
        if (!parent_comp) return gz::sim::kNullEntity;
        cur = parent_comp->Data();
    }
    return gz::sim::kNullEntity;
}

gz::sim::Entity owningLinkOf(gz::sim::Entity entity, const gz::sim::EntityComponentManager &ecm)
{
    gz::sim::Entity cur = entity;
    for (int depth = 0; depth < 8; ++depth)
    {
        if (ecm.EntityHasComponentType(cur, gz::sim::components::Link::typeId)) return cur;
        const auto *parent_comp = ecm.Component<gz::sim::components::ParentEntity>(cur);
        if (!parent_comp) return gz::sim::kNullEntity;
        cur = parent_comp->Data();
    }
    return gz::sim::kNullEntity;
}

bool extractPrimitiveShape(const sdf::Geometry &geom, RayPrimitiveKind &kind, RayVec3 &dims)
{
    if (geom.Type() == sdf::GeometryType::BOX && geom.BoxShape())
    {
        const gz::math::Vector3d box_half_extents = geom.BoxShape()->Size() * 0.5;
        kind                                      = RayPrimitiveKind::Box;
        dims                                      = {box_half_extents.X(), box_half_extents.Y(), box_half_extents.Z()};
        return true;
    }
    if (geom.Type() == sdf::GeometryType::CYLINDER && geom.CylinderShape())
    {
        kind = RayPrimitiveKind::Cylinder;
        dims = {geom.CylinderShape()->Radius(), geom.CylinderShape()->Length() * 0.5, 0.0};
        return true;
    }
    if (geom.Type() == sdf::GeometryType::SPHERE && geom.SphereShape())
    {
        kind = RayPrimitiveKind::Sphere;
        dims = {geom.SphereShape()->Radius(), 0.0, 0.0};
        return true;
    }
    return false;
}

RayCollider buildColliderFromWorldPose(RayPrimitiveKind kind, const gz::math::Pose3d &world_T_col,
                                       const RayVec3 &dims, gz::sim::Entity owner_model)
{
    const gz::math::Pose3d col_T_world = world_T_col.Inverse();
    RayCollider            col         = makeRayColliderFromWorldAndInverse(
        kind,
        {world_T_col.Pos().X(), world_T_col.Pos().Y(), world_T_col.Pos().Z()},
        {world_T_col.Rot().X(), world_T_col.Rot().Y(), world_T_col.Rot().Z(), world_T_col.Rot().W()},
        {col_T_world.Pos().X(), col_T_world.Pos().Y(), col_T_world.Pos().Z()},
        {col_T_world.Rot().X(), col_T_world.Rot().Y(), col_T_world.Rot().Z(), col_T_world.Rot().W()},
        dims);
    col.owner_id = static_cast<uint64_t>(owner_model);
    return col;
}

struct SharedWorldCache
{
    struct DynamicEntry
    {
        gz::sim::Entity  entity      = gz::sim::kNullEntity;
        gz::sim::Entity  parent_link = gz::sim::kNullEntity;
        gz::sim::Entity  owner_model = gz::sim::kNullEntity;
        gz::math::Pose3d link_T_col{};
        bool             direct_link_child = false;
        RayPrimitiveKind kind              = RayPrimitiveKind::Box;
        RayVec3          dims{};
        bool             has_cached        = false;
        gz::math::Pose3d last_world_T_col{};
        RayCollider      cached_collider{};
    };

    std::mutex                                      mutex;
    const gz::sim::EntityComponentManager          *ecm                    = nullptr;
    uint64_t                                        built_epoch            = 0u;
    bool                                            dirty                  = true;
    bool                                            pending_removal_paused = false;
    int64_t                                         dirty_check_sim_ns     = -1;
    int64_t                                         pending_removal_sim_ns = -1;
    const void                                     *dirty_check_caller     = nullptr;
    std::shared_ptr<const RayGrid2D>                static_grid;
    std::shared_ptr<const std::vector<RayCollider>> static_colliders;
    std::shared_ptr<const std::vector<std::string>> static_names;
    std::shared_ptr<const std::vector<RayCollider>> static_glass_colliders;
    uint64_t                                        static_build_seq     = 0u;
    uint64_t                                        dynamic_topology_seq = 0u;
    std::vector<DynamicEntry>                       dynamic_entries;
    std::shared_ptr<const std::vector<std::string>> dynamic_names;
    std::shared_ptr<const std::vector<std::string>> dynamic_full_names;
    std::shared_ptr<const std::vector<std::string>> dynamic_link_names;
    int64_t                                         dynamic_sim_ns  = -1;
    const void                                     *dynamic_updater = nullptr;
    std::shared_ptr<std::vector<RayCollider>>       dynamic_colliders;
};

SharedWorldCache &sharedWorldCache()
{
    static SharedWorldCache cache;
    return cache;
}

std::atomic<uint64_t> g_scene_config_epoch{1u};

void rebuildStaticAndDynamicTopology(SharedWorldCache &cache, const gz::sim::EntityComponentManager &ecm,
                                     int64_t sim_ns, uint64_t epoch)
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

    auto static_cols       = std::make_shared<std::vector<RayCollider>>();
    auto static_names      = std::make_shared<std::vector<std::string>>();
    auto static_glass_cols = std::make_shared<std::vector<RayCollider>>();
    auto dyn_names         = std::make_shared<std::vector<std::string>>();
    auto dyn_full_names = std::make_shared<std::vector<std::string>>();
    auto dyn_link_names = std::make_shared<std::vector<std::string>>();
    cache.dynamic_entries.clear();

    ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
        [&](const gz::sim::Entity &col_ent,
            const gz::sim::components::Collision *,
            const gz::sim::components::Geometry *geom_comp) -> bool {
            if (!removed_cols.empty() && removed_cols.count(col_ent) != 0u) return true;
            const gz::sim::Entity owner = owningModelOf(col_ent, ecm);
            if (!removed_models.empty() && removed_models.count(owner) != 0u) return true;

            RayPrimitiveKind kind = RayPrimitiveKind::Box;
            RayVec3          dims{};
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
            if (isLidarTransparentCollisionName(full_name))
            {
                if (static_comp && static_comp->Data())
                {
                    const gz::math::Pose3d world_T_col = gz::sim::worldPose(col_ent, ecm);
                    static_glass_cols->push_back(buildColliderFromWorldPose(kind, world_T_col, dims, owner));
                }
                return true;
            }

            if (static_comp && static_comp->Data())
            {
                const gz::math::Pose3d world_T_col = gz::sim::worldPose(col_ent, ecm);
                static_cols->push_back(buildColliderFromWorldPose(kind, world_T_col, dims, owner));
                static_names->push_back(full_name);
            }
            else
            {
                SharedWorldCache::DynamicEntry entry{};
                entry.entity      = col_ent;
                entry.owner_model = owner;
                entry.kind        = kind;
                entry.dims        = dims;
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
                        if (const auto *col_pose_comp = ecm.Component<gz::sim::components::Pose>(col_ent))
                        {
                            entry.link_T_col = col_pose_comp->Data();
                        }
                    }
                }
                std::string           link_name;
                const gz::sim::Entity parent_link_ent = owningLinkOf(col_ent, ecm);
                if (parent_link_ent != gz::sim::kNullEntity)
                {
                    if (const auto *link_name_comp = ecm.Component<gz::sim::components::Name>(parent_link_ent))
                    {
                        link_name = link_name_comp->Data();
                    }
                }
                cache.dynamic_entries.push_back(entry);
                dyn_names->push_back(std::move(col_name));
                dyn_full_names->push_back(full_name);
                dyn_link_names->push_back(std::move(link_name));
            }
            return true;
        });

    auto grid = std::make_shared<RayGrid2D>();
    grid->build(*static_cols, 2.0);
    cache.static_grid            = std::move(grid);
    cache.static_colliders       = std::move(static_cols);
    cache.static_names           = std::move(static_names);
    cache.static_glass_colliders = std::move(static_glass_cols);
    cache.dynamic_names          = std::move(dyn_names);
    cache.dynamic_full_names = std::move(dyn_full_names);
    cache.dynamic_link_names = std::move(dyn_link_names);
    ++cache.static_build_seq;
    ++cache.dynamic_topology_seq;
    cache.ecm         = &ecm;
    cache.built_epoch = epoch;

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
}

void refreshDynamicColliders(SharedWorldCache &cache, const gz::sim::EntityComponentManager &ecm,
                             int64_t sim_ns, const void *caller_tag)
{
    const bool can_update_in_place =
        cache.dynamic_colliders &&
        cache.dynamic_colliders.use_count() == 1 &&
        cache.dynamic_colliders->size() == cache.dynamic_entries.size();
    bool any_changed = !can_update_in_place;
    for (std::size_t idx = 0u; idx < cache.dynamic_entries.size(); ++idx)
    {
        auto            &entry = cache.dynamic_entries[idx];
        gz::math::Pose3d world_T_col;
        if (entry.direct_link_child)
        {
            const auto *model_comp = ecm.Component<gz::sim::components::Pose>(entry.owner_model);
            const auto *link_comp  = ecm.Component<gz::sim::components::Pose>(entry.parent_link);
            const gz::math::Pose3d world_T_model = model_comp ? model_comp->Data() : gz::math::Pose3d::Zero;
            const gz::math::Pose3d model_T_link  = link_comp ? link_comp->Data() : gz::math::Pose3d::Zero;
            world_T_col                          = world_T_model * model_T_link * entry.link_T_col;
        }
        else
        {
            world_T_col = gz::sim::worldPose(entry.entity, ecm);
        }
        if (!entry.has_cached || world_T_col != entry.last_world_T_col)
        {
            entry.cached_collider  = buildColliderFromWorldPose(entry.kind, world_T_col, entry.dims, entry.owner_model);
            entry.last_world_T_col = world_T_col;
            entry.has_cached       = true;
            if (can_update_in_place)
            {
                (*cache.dynamic_colliders)[idx] = entry.cached_collider;
            }
            else
            {
                any_changed = true;
            }
        }
    }

    if (!can_update_in_place && any_changed)
    {
        auto dyn = std::make_shared<std::vector<RayCollider>>();
        dyn->reserve(cache.dynamic_entries.size());
        for (const auto &entry : cache.dynamic_entries)
        {
            dyn->push_back(entry.cached_collider);
        }
        cache.dynamic_colliders = std::move(dyn);
    }
    cache.dynamic_sim_ns  = sim_ns;
    cache.dynamic_updater = caller_tag;
}

}  // namespace

void invalidateSweptWorldCache()
{
    g_scene_config_epoch.fetch_add(1u, std::memory_order_acq_rel);
}

void noteSweptEcmTopologyChanges(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns, bool paused,
                                 const void *caller_tag)
{
    auto                       &cache = sharedWorldCache();
    std::lock_guard<std::mutex> lock(cache.mutex);
    const uint64_t              epoch = g_scene_config_epoch.load(std::memory_order_acquire);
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
    if (!paused && cache.dirty_check_sim_ns == sim_ns && cache.dirty_check_caller != caller_tag) return;
    if (!paused)
    {
        cache.dirty_check_sim_ns = sim_ns;
        cache.dirty_check_caller = caller_tag;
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

SweptWorldSnapshot acquireSweptWorldSnapshot(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns,
                                             const void *caller_tag)
{
    auto                       &cache = sharedWorldCache();
    std::lock_guard<std::mutex> lock(cache.mutex);
    const uint64_t              epoch = g_scene_config_epoch.load(std::memory_order_acquire);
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
    if (cache.dirty || cache.ecm != &ecm || cache.built_epoch != epoch || !cache.static_grid)
    {
        rebuildStaticAndDynamicTopology(cache, ecm, sim_ns, epoch);
    }
    if (!cache.dynamic_colliders || cache.dynamic_sim_ns != sim_ns || cache.dynamic_updater == caller_tag)
    {
        refreshDynamicColliders(cache, ecm, sim_ns, caller_tag);
    }

    return {cache.static_grid, cache.static_colliders, cache.static_names, cache.static_glass_colliders,
            cache.static_build_seq, cache.dynamic_colliders, cache.dynamic_names, cache.dynamic_full_names,
            cache.dynamic_link_names, cache.dynamic_topology_seq};
}

}  // namespace gazebo_sim
