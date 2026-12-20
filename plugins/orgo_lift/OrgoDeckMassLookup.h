#pragma once

// Recursive model inertial mass lookup helper for OrgoDeckPlugin.

#include <cmath>
#include <unordered_set>

#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>

namespace gazebo_sim
{

inline constexpr int kMaxModelMassLookupDepth = 32;

namespace detail
{

inline double computeModelMassKgRecursive(gz::sim::Entity model_ent,
                                          const gz::sim::EntityComponentManager &ecm,
                                          std::unordered_set<gz::sim::Entity> &visited,
                                          int depth)
{
    if (model_ent == gz::sim::kNullEntity || depth >= kMaxModelMassLookupDepth) return 0.0;
    if (!visited.insert(model_ent).second) return 0.0;

    double total_kg = 0.0;
    for (const gz::sim::Entity link_ent : ecm.ChildrenByComponents(model_ent, gz::sim::components::Link()))
    {
        const auto *inertial = ecm.Component<gz::sim::components::Inertial>(link_ent);
        if (!inertial) continue;
        const double m = inertial->Data().MassMatrix().Mass();
        if (std::isfinite(m) && m > 0.0) total_kg += m;
    }
    for (const gz::sim::Entity child_model : ecm.ChildrenByComponents(model_ent, gz::sim::components::Model()))
    {
        total_kg += computeModelMassKgRecursive(child_model, ecm, visited, depth + 1);
    }
    return total_kg;
}

}  // namespace detail

inline double computeModelMassKg(gz::sim::Entity model_ent, const gz::sim::EntityComponentManager &ecm)
{
    std::unordered_set<gz::sim::Entity> visited;
    return detail::computeModelMassKgRecursive(model_ent, ecm, visited, 0);
}

}  // namespace gazebo_sim
