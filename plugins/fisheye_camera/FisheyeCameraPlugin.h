#pragma once

// Gazebo System plugin remapping raw equidistant/rectilinear GPU frames through
// FisheyeCameraRemap and publishing RGB8 Image and CameraInfo envelopes.
// Uses a 3-slot preallocated frame ring so the gz-transport receive callback never
// performs a multi-megabyte buffer copy while holding work_mtx_.

#include <gazebo_sim_policy/CameraAutoExposureAwb.h>
#include <gazebo_sim_policy/FisheyeCameraRemap.h>

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace gazebo_sim
{

class FisheyeCameraPlugin final : public gz::sim::System,
                                  public gz::sim::ISystemConfigure,
                                  public gz::sim::ISystemPostUpdate,
                                  public gz::sim::ISystemReset
{
public:
    ~FisheyeCameraPlugin() override;

    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &event_mgr) override;

    void PostUpdate(const gz::sim::UpdateInfo &info,
                    const gz::sim::EntityComponentManager &ecm) override;

    void Reset(const gz::sim::UpdateInfo &info,
               gz::sim::EntityComponentManager &ecm) override;

    double latestYawRateRadps() const noexcept { return latest_yaw_rate_radps_.load(std::memory_order_relaxed); }

private:
    void onRawImage(const gz::msgs::Image &msg);
    void runWorkerLoop();

    gz::transport::Node            node_;
    gz::transport::Node::Publisher img_pub_;
    gz::transport::Node::Publisher info_pub_;
    std::string                    input_topic_;
    std::string                    output_topic_;
    std::string                    info_topic_;
    std::string                    frame_id_;

    // Triple-buffered frame slots: producer fills slots_[write_idx_] lock-free,
    // swaps write_idx_ <-> ready_idx_ in O(1) under work_mtx_, and consumer swaps
    // ready_idx_ <-> read_idx_ in O(1) before remapping lock-free.
    std::array<gz::msgs::Image, 3> frame_slots_;
    std::size_t                    write_idx_     = 0u;
    std::size_t                    ready_idx_     = 1u;
    std::size_t                    read_idx_      = 2u;
    std::mutex                     work_mtx_;
    std::condition_variable        work_cv_;
    bool                           shutting_down_ = false;
    bool                           has_pending_   = false;
    std::thread                    worker_;
    FisheyeCameraRemap             remap_;
    CameraAutoExposureAwb          ae_awb_;
    gz::msgs::Image                out_img_;
    gz::msgs::CameraInfo           out_info_;

    gz::sim::Entity                model_entity_{gz::sim::kNullEntity};
    gz::sim::Entity                track_link_{gz::sim::kNullEntity};
    bool                           motion_blur_enabled_ = false;
    bool                           has_prev_yaw_        = false;
    double                         prev_yaw_rad_        = 0.0;
    int64_t                        last_yaw_sim_ns_     = 0;
    std::atomic<double>            latest_yaw_rate_radps_{0.0};
};

}  // namespace gazebo_sim
