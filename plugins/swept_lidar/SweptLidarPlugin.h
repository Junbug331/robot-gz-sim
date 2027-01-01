#pragma once

// Gazebo system plugin for swept 2D LiDAR simulation under 500-1000 Hz DART physics.
// Splits each revolution into configurable angular sub-sectors (slices_per_rev) raycast live against
// moving ego pose and moving world collisions, emitting both gz::msgs::LaserScan and a per-beam
// timed binary packet for gazebo_sim_link_bridge (GZS1).

#include "SweptLidarRaycaster.h"
#include "SweptLidarWorldCache.h"

#include <gazebo_sim_policy/SweptLidarGhostModel.h>
#include <gazebo_sim_policy/SweptLidarNoiseModel.h>
#include <gazebo_sim_policy/SweptLidarPoseHistory.h>
#include <gazebo_sim_policy/SweptLidarShortEcho.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <gz/math/Pose3.hh>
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
    SweptLidarPlugin() = default;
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
    int64_t                     lastScanStartSimNs() const { return last_scan_start_sim_ns_; }
    int64_t                     lastScanEndSimNs() const { return last_scan_end_sim_ns_; }
    const std::vector<float>   &lastRangesM() const { return ranges_buf_; }
    const std::vector<float>   &lastIntensities() const { return intensities_buf_; }
    const std::vector<int32_t> &lastOffsetsUs() const { return offsets_us_buf_; }
    uint32_t                    resolvedNoiseSeed() const { return noise_seed_; }
    bool                        enqueueGhostCommand(const std::string &payload, std::string *error = nullptr);
    void                        flushGhostLogForTest();

private:
    struct LidarFaultState
    {
        double  dropout_override = -1.0;
        bool    silence          = false;
        int64_t expire_sim_ns    = 0;  // 0 = persistent until cleared
    };

    void    resetState();
    void    armNextRevolutionTiming();
    void    onFaultMessage(const gz::msgs::StringMsg &msg);
    void    onGhostMessage(const gz::msgs::StringMsg &msg);
    void    onResetMessage(const gz::msgs::Empty &msg);
    bool    beamInsideSimView(double bearing_rad) const;
    void    publishCompletedScan(int64_t scan_end_sim_ns, int64_t tick_mono_ns, bool silenced,
                                 const gz::math::Pose3d &world_T_lidar, double applied_range_bias_m);
    void    runMarkerWorker();
    void    runGhostLogWorker();

    gz::sim::Model  model_{gz::sim::kNullEntity};
    gz::sim::Entity sensor_link_{gz::sim::kNullEntity};
    std::string     link_name_{"lidar_0_link"};
    std::string     gz_topic_{"/lidar_0/scan"};
    std::string     swept_topic_{"/lidar_0/swept"};
    std::string     fault_topic_{"/gazebo_sim/fault/lidar"};
    std::string     ghost_topic_{"/gazebo_sim/fault/lidar_ghost"};
    std::string     ghost_log_path_;
    std::string     reset_topic_;
    std::string     marker_ns_prefix_;
    std::string     frame_prefix_;
    std::string     self_occlude_collision_pattern_;
    std::string     occlude_own_link_patterns_;
    std::string     low_remission_pattern_{"dark|black|rubber|tire|mat"};
    uint16_t        sensor_id_            = 0;
    uint32_t        noise_seed_           = 0u;
    int64_t         scan_phase_offset_ns_ = 0;
    std::atomic<bool> pending_reset_{false};

    double                fov_min_deg_            = -180.0;
    double                fov_max_deg_            = 180.0;
    bool                  has_scan_start_device_deg_ = false;
    double                scan_start_device_deg_     = 0.0;
    uint32_t              num_beams_              = 720;
    double                scan_rate_hz_           = 10.0;
    int32_t               sweep_direction_        = 1;
    double                min_range_m_            = 0.05;
    double                max_range_m_            = 25.0;
    double                active_range_bias_m_    = 0.0;
    double                active_sweep_jitter_m_  = 0.0;
    bool                  continuous_beam_interp_ = false;
    SweptLidarNoiseConfig noise_cfg_{};
    SweptLidarGhostConfig    ghost_cfg_{};
    RangeScatterHumpState    range_scatter_hump_state_{};
    FiniteSpotEdgeState      edge_spot_state_{};
    SignalMarginDropoutState signal_dropout_state_{};
    ShortEchoState           short_echo_state_{};
    GlassSpecularState       glass_specular_state_{};
    double                dropout_prob_           = 0.0;
    bool                  upside_down_            = false;
    bool                  has_sim_view_           = false;
    double                sim_view_min_deg_       = -180.0;
    double                sim_view_max_deg_       = 180.0;
    uint32_t              slices_per_rev_         = 20;

    float   angle_min_rad_           = 0.0f;
    float   angle_increment_rad_     = 0.0f;
    double  fov_span_deg_            = 360.0;
    int64_t scan_period_ns_          = 100000000;
    int64_t active_sweep_ns_         = 100000000;
    int64_t current_scan_period_ns_  = 100000000;
    int64_t current_active_sweep_ns_ = 100000000;
    bool    full_circle_             = true;

    bool                    scan_active_                = false;
    int64_t                 scan_start_sim_ns_          = 0;
    int64_t                 nominal_scan_start_sim_ns_  = 0;
    int64_t                 current_phase_jitter_ns_    = 0;
    int64_t                 next_phase_jitter_ns_       = 0;
    uint32_t                next_slice_idx_             = 0;
    int64_t                 last_sim_ns_          = 0;
    LidarAcquisitionTracker acq_tracker_{};
    SweptLidarPoseHistory<> pose_history_{};
    uint64_t             published_scan_count_   = 0u;
    int64_t              last_scan_start_sim_ns_ = 0;
    int64_t              last_scan_end_sim_ns_   = 0;
    bool                 have_last_scan_pose_    = false;
    gz::math::Pose3d     last_scan_pose_{};
    int64_t              last_scan_pose_sim_ns_  = 0;
    bool                 have_glass_last_pose_   = false;
    gz::math::Pose3d     glass_last_pose_{};
    int64_t              glass_last_pose_sim_ns_ = 0;
    std::vector<float>   ranges_buf_;
    std::vector<float>   orig_ranges_scratch_;
    std::vector<float>   pre_dropout_ranges_scratch_;
    std::vector<float>   intensities_buf_;
    std::vector<float>   cos_incidences_buf_;
    std::vector<uint8_t> low_remission_buf_;
    std::vector<uint8_t> close_occluded_buf_;
    std::vector<int32_t> offsets_us_buf_;
    std::vector<uint8_t> beam_inside_view_;
    std::vector<EdgeVeilingHit>    edge_hits_scratch_;
    std::vector<ShortEchoHit>      short_echo_hits_scratch_;
    std::vector<LidarGhostCommand> cmds_this_scan_scratch_;
    std::vector<LidarGhostEvent>   ghost_events_scratch_;
    gz::msgs::Bytes                swept_wire_msg_scratch_;
    SweptLidarRaycaster  raycaster_;

    std::mt19937                           rng_{};
    std::mt19937                           ghost_rng_{};
    std::mt19937                           short_echo_rng_{};
    std::mt19937                           glass_rng_{};
    std::mt19937                           rotor_rng_{};
    std::normal_distribution<double>       noise_dist_{0.0, 1.0};
    std::normal_distribution<double>       rotor_dist_{0.0, 1.0};
    std::uniform_real_distribution<double> unit_dist_{0.0, 1.0};
    SweptLidarGhostTracker                 ghost_tracker_;
    std::mutex                             ghost_cmd_mutex_;
    std::vector<LidarGhostCommand>         pending_ghost_cmds_;

    std::mutex                   ghost_log_mutex_;
    std::condition_variable      ghost_log_wake_;
    std::condition_variable      ghost_log_flushed_;
    bool                         ghost_log_stop_    = false;
    bool                         ghost_log_writing_ = false;
    std::vector<LidarGhostEvent> ghost_log_pending_;
    std::thread                  ghost_log_worker_;

    std::mutex      fault_mutex_;
    LidarFaultState fault_state_;
    bool            pending_fault_duration_ = false;
    double          pending_fault_dur_s_    = 0.0;

    gz::transport::Node            node_;
    gz::transport::Node::Publisher laser_pub_;
    gz::transport::Node::Publisher swept_pub_;

    std::mutex              marker_mutex_;
    std::condition_variable marker_wake_;
    bool                    marker_disabled_headless_ = false;
    bool                    marker_stop_   = false;
    bool                    marker_active_ = false;
    gz::math::Pose3d        world_T_marker_lidar_{};
    std::vector<float>      marker_ranges_;
    std::thread             marker_worker_;
};

}  // namespace gazebo_sim
