#pragma once

// GZS1 depth ISdkCamera adapter (PORT_CONTRACT.md, PROTOCOL.md type 8 encoding_id=2):
// subscribes to fixed loopback GZS1 TCP depth endpoints (127.0.0.1:26575 -> camera -5 front,
// 127.0.0.1:26576 -> camera -6 rear) and serves coherent axial-Z millimeter snapshots carrying
// the simulator's actual rectified pinhole intrinsics and monotonic exposure timestamps.

#include "camera_abstract/SdkCamera.h"
#include "gazebo_sim_link/GazeboSimLinkSockets.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace agent_drive::gazebo_sim
{

inline constexpr int         kFrontDepthCameraId        = -5;
inline constexpr int         kRearDepthCameraId         = -6;
inline constexpr uint16_t    kFrontDepthSensorId        = 0u;
inline constexpr uint16_t    kRearDepthSensorId         = 1u;
inline constexpr const char *kDefaultFrontDepthEndpoint = "tcp://127.0.0.1:26575";
inline constexpr const char *kDefaultRearDepthEndpoint  = "tcp://127.0.0.1:26576";

/// Fixed identity binding one GZS1 depth endpoint and wire sensor_id to one collisionDepthId mount.
struct GazeboDepthEndpoint
{
    int         camera_id = kFrontDepthCameraId;
    uint16_t    sensor_id = kFrontDepthSensorId;
    std::string endpoint  = kDefaultFrontDepthEndpoint;
};

/// Depth-only ISdkCamera backed by one fixed GZS1 type-8 (encoding_id=2) PUB endpoint.
/// Construction leaves the handle closed without opening sockets, spawning threads, or waiting.
class GazeboDepthSdkCamera final : public camera::ISdkCamera
{
public:
    explicit GazeboDepthSdkCamera(GazeboDepthEndpoint endpoint);
    ~GazeboDepthSdkCamera() override;

    GazeboDepthSdkCamera(const GazeboDepthSdkCamera &)            = delete;
    GazeboDepthSdkCamera &operator=(const GazeboDepthSdkCamera &) = delete;

    camera::SdkCameraSlots slots(const std::vector<int> &active, bool rgbd_enabled) const override;
    int                    extraDisplaySlot(const std::vector<int> &active, bool rgbd_enabled) const override;
    bool                   needsReopen(bool want_depth) const override;
    bool                   isOpen() const override;
    bool                   open(bool want_depth) override;
    void                   close() override;
    void                   tick(rovi::AgentDriveBridge &bridge, camera::SdkCameraSlots slots) override;
    void                   setStopCheck(std::function<bool()> stopped) override;
    std::string            staleFramesText(camera::SdkCameraSlots slots) const override;
    void                   reportPresence(rovi::AgentDriveBridge &bridge) override;
    int                    collisionDepthId() const override { return endpoint_.camera_id; }
    bool                   latestDepth(collision::DepthImage &out) override;

    const GazeboDepthEndpoint &endpointConfig() const { return endpoint_; }
    uint64_t                   refusedCount() const { return refused_.total(); }

private:
    bool isStopped() const;
    void readerLoop();
    void onFrame(const uint8_t *bytes, std::size_t size);
    void resetPerOpenStateLocked();

    const GazeboDepthEndpoint endpoint_;

    mutable std::mutex lifecycle_mtx_;
    mutable std::mutex stop_mtx_;
    mutable std::mutex frame_mtx_;

    std::atomic<bool> open_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> reader_failed_{false};

    std::function<bool()>                             stop_check_;
    std::unique_ptr<gazebo_sim_link::FrameSubscriber> subscriber_;
    std::thread                                       reader_thread_;

    std::optional<collision::DepthImage> pending_;
    uint64_t                             local_seq_                = 0u;
    std::optional<uint32_t>              last_wire_seq_;
    int64_t                              last_accepted_capture_ns_ = 0;
    collision::DepthStreamNotes          stream_{};
    gazebo_sim_link::RefusalCount        refused_;
};

/// Constructs closed front (-5, sensor_id=0) and rear (-6, sensor_id=1) GZS1 depth ISdkCamera handles.
std::vector<std::unique_ptr<camera::ISdkCamera>> makeGazeboDepthSdkCameras(
    std::string front_endpoint = kDefaultFrontDepthEndpoint,
    std::string rear_endpoint  = kDefaultRearDepthEndpoint);

/// Compile-time detection for CameraSource::sdk_cameras (allows building cleanly both before and after
/// the CameraSource::sdk_cameras member lands in agent_drive).
template <typename SourceT, typename = void>
struct HasSdkCamerasMember : std::false_type
{
};

template <typename SourceT>
struct HasSdkCamerasMember<SourceT, std::void_t<decltype(std::declval<SourceT &>().sdk_cameras)>> : std::true_type
{
};

template <typename SourceT, typename FactoryT>
void assignSdkCamerasIfSupported(SourceT &source, FactoryT &&factory)
{
    if constexpr (HasSdkCamerasMember<SourceT>::value)
    {
        source.sdk_cameras = std::forward<FactoryT>(factory);
    }
    else
    {
        (void)source;
        (void)factory;
    }
}

}  // namespace agent_drive::gazebo_sim
