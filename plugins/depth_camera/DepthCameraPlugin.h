#pragma once

#include "DepthRealismModel.h"

#include <gazebo_sim_policy/DepthCameraRaycaster.h>

#include <cstdint>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace gazebo_sim
{

class DepthCameraPlugin final : public gz::sim::System,
                                public gz::sim::ISystemConfigure,
                                public gz::sim::ISystemPostUpdate,
                                public gz::sim::ISystemReset
{
public:
    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &event_mgr) override;

    void Reset(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;

    void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) override;

    uint64_t                     publishedFrameCount() const { return published_frame_count_; }
    const std::vector<uint16_t> &lastDepthMm() const { return depth_mm_; }
    std::size_t                  lastPrimitiveCount() const { return primitives_.size(); }
    const DepthRealismConfig    &realismConfig() const { return realism_cfg_; }
    bool                         hasConnections() const { return pub_.HasConnections(); }
    const void                  *lastDynamicSnapshotPtr() const { return last_dynamic_snapshot_ptr_; }

private:
    void collectPrimitives(const gz::sim::EntityComponentManager &ecm, int64_t sim_ns);

    gz::sim::Model                model_{gz::sim::kNullEntity};
    gz::sim::Entity               link_entity_{gz::sim::kNullEntity};
    gz::transport::Node           node_;
    gz::transport::Node::Publisher pub_;
    DepthCameraRaycaster          raycaster_;
    DepthRaycasterScratch         raycaster_scratch_;
    std::vector<DepthPrimitive>   primitives_;
    std::vector<uint16_t>         depth_mm_;
    std::vector<uint16_t>         realism_orig_scratch_;
    DepthRealismConfig            realism_cfg_{};
    uint64_t                      published_frame_count_ = 0u;
    uint32_t                      rng_seed_              = 0u;
    uint32_t                      realism_seed_          = 0u;
    std::mt19937                  rng_{};
    std::mt19937                  realism_rng_{};
    std::string                   topic_;
    double                        rate_hz_        = 30.0;
    double                        period_s_       = 1.0 / 30.0;
    double                        accum_s_        = 0.0;
    int64_t                       last_sim_ns_    = 0;
    const void                   *last_dynamic_snapshot_ptr_ = nullptr;
    bool                          pinhole_valid_  = false;
    std::string                   pinhole_fx_str_;
    std::string                   pinhole_fy_str_;
    std::string                   pinhole_cx_str_;
    std::string                   pinhole_cy_str_;
    bool                          configured_     = false;
};

}  // namespace gazebo_sim
