#pragma once

// Camera source "gazebo" (camera_abstract/CameraSource.h): the robot's cameras as the simulator renders them, read over
// the GZS1 link (PROTOCOL.md: GZ_CAMERA_FRAME, GZ_CAMERA_REQ / GZ_CAMERA_REP). The simulator's catalog says which
// camera_devices ids it renders and where each one's frames are published; nothing of it is in the robot profile.
// A frame reaches the camera loop as the camera's own JPEG bytes, stamped by the camera loop when the read returns, as
// a USB camera's is. Every wait is bounded (GazeboCameraTimes) so a stopped simulator never holds a camera's stop.

#include "camera_abstract/CameraControls.h"
#include "camera_abstract/CameraSource.h"
#include "camera_abstract/CaptureBackend.h"
#include "gazebo_sim_link/GazeboSimLinkMessages.h"
#include "gazebo_sim_link/GazeboSimLinkSockets.h"

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace agent_drive::gazebo_sim
{

inline constexpr const char *kGazeboCameraSourceName = "gazebo";
inline constexpr const char *kDefaultCameraEndpoint  = "tcp://127.0.0.1:26590";  ///< catalog and controls (REQ/REP)

/// The longest each step waits for the simulator.
struct GazeboCameraTimes
{
    std::chrono::milliseconds catalog{250};  ///< the catalog request of an open
    std::chrono::milliseconds read{250};     ///< a read with no valid frame before it fails (an outage); also the
                                             ///< oldest render-to-read age of a frame handed on
    std::chrono::milliseconds control{100};  ///< one control get or set
    std::chrono::seconds      stats{10};     ///< between two stream lines of a camera
};

/// One camera's stream: open asks the catalog for the camera's frame endpoint and subscribes to it (newest frame only),
/// read hands on the next whole frame. One grabber thread's object.
class GazeboCameraCapture final : public camera::CaptureBackend
{
public:
    explicit GazeboCameraCapture(std::string endpoint = kDefaultCameraEndpoint, GazeboCameraTimes times = {});
    ~GazeboCameraCapture() override;

    bool open(const camera::CaptureRequest &request) override;
    bool read(cv::Mat &frame) override;
    void close() override;
    bool        jpegBytes() const override { return true; }
    double      negotiatedFps() const override { return entry_ ? entry_->rate_hz : 0.0; }
    int         negotiatedWidth() const override { return entry_ ? static_cast<int>(entry_->width_px) : 0; }
    int         negotiatedHeight() const override { return entry_ ? static_cast<int>(entry_->height_px) : 0; }
    std::string negotiatedFourcc() const override { return entry_ ? "MJPG" : std::string(); }

    /// Frames lost between two frames handed on (by their sequence numbers), and frames refused, since construction.
    uint64_t seqGaps() const { return seq_gaps_; }
    uint64_t refused() const { return refused_.total(); }
    /// Whole frames dropped because they took longer than a stall (GazeboCameraTimes::read) from render to read.
    uint64_t staleDropped() const { return stale_dropped_; }

private:
    void onFrame(const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival, cv::Mat &frame,
                 bool &took);
    void sayOnce(const std::string &why);
    void sayStats(std::chrono::steady_clock::time_point now);

    const std::string                                 endpoint_;
    const GazeboCameraTimes                           times_;
    int                                               device_id_ = -1;
    std::optional<gazebo_sim_link::CameraCatalogEntry> entry_;
    std::unique_ptr<gazebo_sim_link::FrameSubscriber> frames_;
    std::optional<uint32_t>                           last_seq_;
    uint64_t                                          seq_gaps_ = 0;
    uint64_t                                          stale_dropped_ = 0;
    bool                                              stale_   = false;   ///< the newest frame was dropped as stale
    bool                                              stalled_ = false;   ///< the last read got no frame
    gazebo_sim_link::RefusalCount                     refused_;
    std::set<std::string>                             said_;   ///< open failures already said since the last open
    bool                                              opened_once_ = false;
    std::chrono::steady_clock::time_point             stats_since_{};
    uint64_t                                          stats_frames_ = 0;
    uint64_t                                          stats_gaps_   = 0;
    std::vector<double>                               lag_ms_;
    std::vector<uint32_t>                             bytes_;
};

/// One camera's controls through the simulator, by V4L2 control id (the simulator answers as a UVC camera does).
/// Construction asks nothing; after one unanswered request every later call fails at once.
class GazeboCameraControls final : public camera::ICameraControls
{
public:
    GazeboCameraControls(std::string endpoint, int camera_id, GazeboCameraTimes times = {});

    std::string                        identity() const override;
    std::vector<camera::CameraControl> list() const override;
    bool                               get(std::uint32_t id, int &value) const override;
    std::string                        set(std::uint32_t id, int value) override;

    bool dead() const { return !dead_why_.empty(); }

private:
    bool ask(const gazebo_sim_link::CameraReqMsg &request, gazebo_sim_link::CameraRepMsg &reply,
             std::string &why) const;

    const std::string       endpoint_;
    const int               camera_id_;
    const GazeboCameraTimes times_;
    mutable std::string     dead_why_;   ///< why it stopped asking; empty while it asks
};

/// The camera source "gazebo" reading the catalog and controls at `endpoint`.
camera::CameraSource makeGazeboCameraSource(const std::string &endpoint = kDefaultCameraEndpoint,
                                            GazeboCameraTimes times = {});

}  // namespace agent_drive::gazebo_sim
