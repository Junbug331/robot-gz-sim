#pragma once

#include <gazebo_sim_policy/PrimitiveRaycaster.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>

namespace gazebo_sim
{

struct SweptWorldSnapshot
{
    std::shared_ptr<const RayGrid2D>                static_grid;
    std::shared_ptr<const std::vector<RayCollider>> static_colliders;
    std::shared_ptr<const std::vector<std::string>> static_names;
    std::shared_ptr<const std::vector<RayCollider>> static_glass_colliders;
    uint64_t                                        static_build_seq = 0u;
    std::shared_ptr<const std::vector<RayCollider>> dynamic_colliders;
    std::shared_ptr<const std::vector<std::string>> dynamic_names;
    std::shared_ptr<const std::vector<std::string>> dynamic_full_names;
    std::shared_ptr<const std::vector<std::string>> dynamic_link_names;
    uint64_t                                        dynamic_topology_seq = 0u;
};

// Invalidate the shared static/dynamic collider cache across all SweptLidarPlugin instances.
void invalidateSweptWorldCache();

// Record ECM collision/model additions and removals (including while paused) so deleted entities
// are never retained as permanent ghosts in the shared RayGrid2D cache.
void noteSweptEcmTopologyChanges(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns, bool paused,
                                 const void *caller_tag);

// Acquire an immutable snapshot of static and dynamic colliders for the current simulation step.
// Dynamic names are built once per topology change; dynamic collider poses refresh incrementally.
SweptWorldSnapshot acquireSweptWorldSnapshot(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns,
                                             const void *caller_tag);

}  // namespace gazebo_sim
