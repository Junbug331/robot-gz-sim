#pragma once

#include "SweptLidarWorldCache.h"

#include <gazebo_sim_policy/LidarAcquisitionTiming.h>
#include <gazebo_sim_policy/LidarSurfaceTextureModel.h>
#include <gazebo_sim_policy/PrimitiveRaycaster.h>
#include <gazebo_sim_policy/SweptLidarGhostModel.h>
#include <gazebo_sim_policy/SweptLidarNoiseModel.h>
#include <gazebo_sim_policy/SweptLidarPoseHistory.h>

#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/laserscan.pb.h>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace gazebo_sim
{

struct SweptRaycasterConfig
{
    uint64_t                 self_owner_id   = 0u;
    uint32_t                 num_beams       = 720u;
    uint32_t                 slices_per_rev  = 20u;
    int64_t                  scan_period_ns  = 100000000LL;
    int64_t                  active_sweep_ns = 100000000LL;
    bool                     full_circle     = true;
    bool                     continuous_beam_interp = false;
    double                   min_range_m     = 0.05;
    double                   max_range_m     = 25.0;
    std::string              self_occlude_collision_pattern;
    std::string              sensor_link_name;
    std::vector<std::string> occlude_own_link_tokens;
    std::vector<std::string> low_remission_tokens;
    SweptLidarNoiseConfig    noise_cfg{};
    uint32_t                 texture_seed = 0u;
};

// Per-plugin slice raycaster with precomputed collider pattern flags, Z-band filtering, and
// bit-identical accelerated RayGrid2D queries.
class SweptLidarRaycaster
{
public:
    void configure(const SweptRaycasterConfig &cfg, const std::vector<double> &beam_cos,
                   const std::vector<double> &beam_sin, const std::vector<uint8_t> &beam_inside_view);

    void reset();

    void setCurrentRevolutionTiming(int64_t rev_period_ns, int64_t rev_active_sweep_ns);

    void prepareSliceColliders(const SweptWorldSnapshot &snapshot,
                               const gz::math::Pose3d &world_T_lidar,
                               const SweptLidarPoseHistory<> *pose_history = nullptr,
                               int64_t slice_min_sim_ns = 0,
                               int64_t slice_max_sim_ns = 0);

    void castSlice(uint32_t slice, int32_t offset_us, int64_t scan_start_sim_ns,
                   const gz::math::Pose3d &world_T_lidar,
                   const SweptLidarPoseHistory<> *pose_history,
                   double active_dropout, double active_range_bias_m, const RayGrid2D &static_grid,
                   std::mt19937 &rng, std::normal_distribution<double> &noise_dist,
                   std::uniform_real_distribution<double> &unit_dist,
                   std::vector<float> &ranges_buf, std::vector<float> &intensities_buf,
                   std::vector<int32_t> &offsets_us_buf,
                   std::vector<float> *cos_incidences_buf = nullptr,
                   std::vector<uint8_t> *low_remission_buf = nullptr,
                   std::vector<uint8_t> *close_occluded_buf = nullptr,
                   double glass_log_thresh = 0.0,
                   std::mt19937 *glass_rng = nullptr);

    int64_t sliceOffsetNs(uint32_t slice) const;
    int64_t sliceDueOffsetNs(uint32_t slice) const;
    int64_t sliceFirstBeamOffsetNs(uint32_t slice) const;

private:
    SweptRaycasterConfig     cfg_{};
    std::vector<std::string> self_occlude_collision_tokens_;
    std::vector<double>      beam_cos_;
    std::vector<double>      beam_sin_;
    std::vector<uint8_t>     beam_inside_view_;
    uint64_t                 cached_static_build_seq_         = 0u;
    uint64_t                 cached_dynamic_topology_seq_     = 0u;
    bool                     cached_static_has_low_remission_ = false;
    bool                     slice_has_low_remission_         = false;
    std::vector<uint8_t>     cached_static_is_low_remission_;
    std::vector<uint8_t>     cached_dyn_is_self_occluder_;
    std::vector<uint8_t>     cached_dyn_is_low_remission_;
    std::vector<RayCollider> dynamic_colliders_scratch_;
    std::vector<RayCollider> self_occluders_scratch_;
    std::vector<RayCollider> glass_colliders_scratch_;
    RayGrid2DScratch         grid_scratch_;
};

bool sharedSweptMarkerServicePresent();

void publishSweptLidarMarker(gz::transport::Node &node, const std::string &marker_ns_prefix, uint16_t sensor_id,
                             uint32_t num_beams, float angle_min_rad, float angle_increment_rad,
                             int32_t sweep_direction, bool upside_down,
                             const gz::math::Pose3d &world_T_lidar, const std::vector<float> &ranges);

void parseSweptLidarNoiseFromSdf(const sdf::Element &sdf, double min_range_m, SweptLidarNoiseConfig &noise_cfg);

void parseSweptLidarGhostFromSdf(const sdf::Element &sdf, SweptLidarGhostConfig &ghost_cfg);

gz::msgs::LaserScan buildSweptLaserScanMsg(int64_t scan_end_sim_ns, const std::string &link_name,
                                           float angle_min_rad, float angle_increment_rad, int32_t sweep_direction,
                                           uint32_t num_beams, double min_range_m, double max_range_m,
                                           const std::vector<float> &ranges_buf,
                                           const std::vector<float> &intensities_buf,
                                           bool upside_down = false);

void buildSweptLidarWirePacketInto(uint16_t sensor_id, int64_t start_sim_ns, int64_t end_sim_ns,
                                   float angle_min_rad, float angle_increment_rad, double min_range_m,
                                   double max_range_m, int32_t sweep_direction, uint32_t num_beams,
                                   const std::vector<float> &ranges_buf,
                                   const std::vector<float> &intensities_buf,
                                   const std::vector<int32_t> &offsets_us_buf,
                                   std::string &pkt,
                                   bool acq_mono_valid = false,
                                   int64_t acq_start_mono_ns = 0,
                                   int64_t acq_end_mono_ns = 0,
                                   bool has_range_bias_m = false,
                                   double applied_range_bias_m = 0.0);

std::string buildSweptLidarWirePacket(uint16_t sensor_id, int64_t start_sim_ns, int64_t end_sim_ns,
                                      float angle_min_rad, float angle_increment_rad, double min_range_m,
                                      double max_range_m, int32_t sweep_direction, uint32_t num_beams,
                                      const std::vector<float> &ranges_buf,
                                      const std::vector<float> &intensities_buf,
                                      const std::vector<int32_t> &offsets_us_buf,
                                      bool acq_mono_valid = false,
                                      int64_t acq_start_mono_ns = 0,
                                      int64_t acq_end_mono_ns = 0,
                                      bool has_range_bias_m = false,
                                      double applied_range_bias_m = 0.0);

}  // namespace gazebo_sim
