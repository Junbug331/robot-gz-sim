#pragma once

// Gazebo Harmonic system plugin for swept 2D LiDAR simulation under 500-1000 Hz DART physics.
// Splits each revolution into configurable angular sub-sectors (slices_per_rev) raycast live against
// moving ego pose and moving world collisions, emitting both gz::msgs::LaserScan (for GUI
// VisualizeLidar) and a per-beam timed binary packet for gazebo_sim_link_bridge (GZS1).

#include <gazebo_sim_policy/PrimitiveRaycaster.h>
#include <gazebo_sim_policy/SweptLidarNoiseModel.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/bytes.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/marker.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace gazebo_sim
{

class SweptLidarPlugin final
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemPostUpdate,
      public gz::sim::ISystemReset
{
public:
    SweptLidarPlugin()           = default;
    ~SweptLidarPlugin() override;

    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &event_mgr) override;

    void PostUpdate(const gz::sim::UpdateInfo &info,
                    const gz::sim::EntityComponentManager &ecm) override;

    void Reset(const gz::sim::UpdateInfo &info,
               gz::sim::EntityComponentManager &ecm) override;

    uint64_t                    publishedScanCount() const { return published_scan_count_; }
    const std::vector<float>   &lastRangesM() const { return ranges_buf_; }
    const std::vector<float>   &lastIntensities() const { return intensities_buf_; }
    const std::vector<int32_t> &lastOffsetsUs() const { return offsets_us_buf_; }
    uint32_t                    resolvedNoiseSeed() const { return noise_seed_; }

private:
    struct LidarFaultState
    {
        double  dropout_override = -1.0;
        bool    silence          = false;
        int64_t expire_sim_ns    = 0;  // 0 = persistent until cleared
    };

    void resetState();
    int64_t sliceOffsetNs(uint32_t slice) const;
    void castSlice(uint32_t slice, int32_t offset_us, int64_t pose_offset_ns, const gz::math::Pose3d &lidar_pose,
                   const SweptTwist2D &twist, double active_dropout, const RayGrid2D &static_grid);
    void onFaultMessage(const gz::msgs::StringMsg &msg);
    void onResetMessage(const gz::msgs::Empty &msg);
    bool beamInsideSimView(double bearing_rad) const;
    void publishCompletedScan(int64_t scan_end_sim_ns, bool silenced, const gz::math::Pose3d &lidar_pose);

    void runMarkerWorker();
    void publishMarker(gz::transport::Node &node, const gz::math::Pose3d &lidar_pose,
                       const std::vector<float> &ranges) const;

    gz::sim::Model  model_{gz::sim::kNullEntity};
    gz::sim::Entity sensor_link_{gz::sim::kNullEntity};
    std::string     link_name_{"lidar_0_link"};
    std::string     gz_topic_{"/lidar_0/scan"};
    std::string     swept_topic_{"/lidar_0/swept"};
    std::string     fault_topic_{"/gazebo_sim/fault/lidar"};
    std::string     reset_topic_;
    std::string     marker_ns_prefix_;
    std::string     self_occlude_collision_pattern_;
    std::string     low_remission_pattern_{"dark|black|rubber|tire|mat"};
    std::vector<std::string> low_remission_tokens_;
    uint16_t        sensor_id_ = 0;
    uint32_t        noise_seed_ = 0u;
    int64_t         scan_phase_offset_ns_ = 0;
    std::atomic<bool> pending_reset_{false};

    double   fov_min_deg_       = -180.0;
    double   fov_max_deg_       = 180.0;
    uint32_t num_beams_         = 720;
    double   scan_rate_hz_      = 10.0;
    int32_t  sweep_direction_   = 1;
    double   min_range_m_       = 0.05;
    double   max_range_m_       = 25.0;
    double   range_noise_std_m_ = 0.01;
    double   range_noise_per_m_       = 0.0;
    double   range_bias_m_            = 0.0;
    double   range_bias_rw_std_       = 0.0;
    double   range_bias_corr_time_s_  = 120.0;
    double   active_range_bias_m_     = 0.0;
    double   edge_veiling_prob_       = 0.0;
    double   edge_jump_m_             = 0.25;
    double   heavy_tail_prob_         = 0.0;
    double   heavy_tail_std_m_        = 0.012;
    double   burst_dropout_prob_       = 0.0;
    uint32_t burst_dropout_max_len_    = 4u;
    double   low_remission_max_range_m_ = 0.0;
    bool     continuous_beam_interp_   = false;
    SweptLidarNoiseConfig noise_cfg_{};
    double   dropout_prob_      = 0.0;
    bool     upside_down_       = false;
    bool     has_sim_view_      = false;
    double   sim_view_min_deg_  = -180.0;
    double   sim_view_max_deg_  = 180.0;
    uint32_t slices_per_rev_    = 20;

    float   angle_min_rad_       = 0.0f;
    float   angle_increment_rad_ = 0.0f;
    int64_t scan_period_ns_      = 100000000;
    int64_t active_sweep_ns_     = 100000000;
    bool    full_circle_         = true;

    bool                 scan_active_        = false;
    int64_t              scan_start_sim_ns_  = 0;
    uint32_t             next_slice_idx_       = 0;
    int64_t              last_sim_ns_          = 0;
    bool                 have_prev_slice_pose_ = false;
    int64_t              prev_slice_sim_ns_    = 0;
    gz::math::Pose3d     prev_slice_pose_{};
    SweptTwist2D         latest_twist_{};
    uint64_t             published_scan_count_ = 0u;
    std::vector<float>                ranges_buf_;
    std::vector<float>                intensities_buf_;
    std::vector<int32_t>              offsets_us_buf_;
    std::vector<double>               beam_cos_;
    std::vector<double>               beam_sin_;
    std::vector<uint8_t>              beam_inside_view_;
    std::vector<RayCollider>          dynamic_colliders_scratch_;
    std::vector<RayCollider>          self_occluders_scratch_;
    uint64_t                          cached_static_build_seq_ = 0u;
    std::vector<RayCollider>          cached_static_low_remission_;
    std::vector<RayCollider>          low_remission_colliders_scratch_;

    std::mt19937                    rng_{};
    std::normal_distribution<double> noise_dist_{0.0, 1.0};
    std::uniform_real_distribution<double> unit_dist_{0.0, 1.0};

    std::mutex                      fault_mutex_;
    LidarFaultState                 fault_state_;
    bool                            pending_fault_duration_ = false;
    double                          pending_fault_dur_s_    = 0.0;

    gz::transport::Node            node_;
    gz::transport::Node::Publisher laser_pub_;
    gz::transport::Node::Publisher swept_pub_;

    std::mutex              marker_mutex_;
    std::condition_variable marker_wake_;
    bool                    marker_stop_ = false;
    bool                    marker_active_ = false;
    gz::math::Pose3d        marker_pose_;
    std::vector<float>      marker_ranges_;
    std::thread             marker_worker_;
};

}  // namespace gazebo_sim
