#include "gazebo_sim/GazeboCamera.h"
#include "gazebo_sim/GazeboDepthSdkCamera.h"

#include <linux/videodev2.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <atomic>
#include <cstring>
#include <utility>

namespace agent_drive::gazebo_sim
{

namespace
{

namespace gzl = gazebo_sim_link;
using Clock    = std::chrono::steady_clock;

constexpr std::int64_t              kMaxFrameMessageBytes = 4 * 1024 * 1024;  ///< ZMQ_MAXMSGSIZE of a frame stream
constexpr std::chrono::milliseconds kReceiveSlice{50};                        ///< one receive pass of a read
constexpr int64_t kStampAheadNs  = 1'000'000'000LL;     ///< a render stamp at most 1 s past its arrival
constexpr int64_t kStampBehindNs = 3'600'000'000'000LL; ///< and at most 1 h before it

/// The `fraction` quantile of `values` (nearest rank); 0 when empty.
template <typename T>
T quantile(std::vector<T> values, double fraction)
{
    if (values.empty()) return T{};
    const auto at = static_cast<std::size_t>(fraction * static_cast<double>(values.size() - 1));
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(at), values.end());
    return values[at];
}

std::string catalogIds(const std::vector<gzl::CameraCatalogEntry> &cameras)
{
    std::string ids;
    for (const auto &camera : cameras) ids += (ids.empty() ? "" : ", ") + std::to_string(camera.device_id);
    return ids.empty() ? "none" : ids;
}

}  // namespace

GazeboCameraCapture::GazeboCameraCapture(std::string endpoint, GazeboCameraTimes times)
    : endpoint_(std::move(endpoint)), times_(times)
{
}

GazeboCameraCapture::~GazeboCameraCapture() { close(); }

bool GazeboCameraCapture::open(const camera::CaptureRequest &request)
{
    close();
    device_id_ = request.device_id;
    std::vector<uint8_t> reply;
    std::string          why;
    if (!gzl::RequestClient(endpoint_).request(gzl::encodeFrame({}, gzl::CameraReqMsg{}), times_.catalog, reply, why))
    {
        sayOnce("the catalog " + why);
        return false;
    }
    const auto catalog = gzl::decodeCameraRep(reply.data(), reply.size(), why);
    if (!catalog || catalog->payload.op != gzl::CameraOp::Catalog || !catalog->payload.ok)
    {
        sayOnce("the catalog at " + endpoint_ + " is unusable: " +
                (catalog ? (catalog->payload.text.empty() ? std::string("not a catalog") : catalog->payload.text) : why));
        return false;
    }
    const auto &cameras = catalog->payload.cameras;
    const auto  found   = std::find_if(cameras.begin(), cameras.end(),
                                       [&](const gzl::CameraCatalogEntry &camera) { return camera.device_id == device_id_; });
    if (found == cameras.end())
    {
        sayOnce("the simulator's catalog at " + endpoint_ + " has no camera " + std::to_string(device_id_) +
                " (it has " + catalogIds(cameras) + ")");
        return false;
    }
    auto frames = std::make_unique<gzl::FrameSubscriber>(
        found->frame_endpoint, gzl::FrameSubscriber::Options{1, kMaxFrameMessageBytes, true});
    if (!frames->open(why))
    {
        sayOnce("its stream " + found->frame_endpoint + " did not open: " + why);
        return false;
    }
    entry_  = *found;
    frames_ = std::move(frames);
    said_.clear();
    last_seq_.reset();
    stats_since_ = Clock::now();
    if (!opened_once_)
        spdlog::info("[Camera-Gazebo] camera_source gazebo: camera {} is sensor {} at {} ({}x{} MJPG, {:.1f} Hz)",
                     device_id_, entry_->sensor_id, entry_->frame_endpoint, entry_->width_px, entry_->height_px,
                     entry_->rate_hz);
    opened_once_ = true;
    return true;
}

bool GazeboCameraCapture::read(cv::Mat &frame)
{
    if (!frames_) return false;
    const Clock::time_point deadline = Clock::now() + times_.read;
    const std::atomic<bool> never_stop{false};
    bool                    took = false;
    for (Clock::time_point now = Clock::now(); !took && now < deadline; now = Clock::now())
    {
        const auto  slice = std::min(kReceiveSlice, std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now));
        std::string failure;
        const bool  ok = frames_->receivePass(
            std::max(slice, std::chrono::milliseconds(1)), gzl::Delivery::NewestPerPass,
            [&](const uint8_t *bytes, std::size_t size, Clock::time_point arrival) {
                onFrame(bytes, size, arrival, frame, took);
            },
            never_stop, failure);
        if (!ok)
        {
            if (refused_.note())
                spdlog::warn("[Camera-Gazebo] camera {}: stream {} failed: {}", device_id_, frames_->endpoint(), failure);
            return false;
        }
    }
    // A read that only dropped stale frames is said by the stale line, not as a stall.
    const bool stalled = !took && !stale_;
    if (stalled && !stalled_)
        spdlog::warn("[Camera-Gazebo] camera_source gazebo: camera {}: no frame from {} in {} ms", device_id_,
                     frames_->endpoint(), times_.read.count());
    else if (took && stalled_)
        spdlog::info("[Camera-Gazebo] camera_source gazebo: camera {}: {} sends frames again", device_id_,
                     frames_->endpoint());
    stalled_ = stalled;
    sayStats(Clock::now());
    return took;
}

void GazeboCameraCapture::onFrame(const uint8_t *bytes, std::size_t size, Clock::time_point arrival, cv::Mat &frame,
                                  bool &took)
{
    std::string why;
    const auto  view = gzl::decodeCameraFrame(bytes, size, why);
    if (view && view->header.sensor_id != entry_->sensor_id)
        why = "sensor_id=" + std::to_string(view->header.sensor_id) + " is not camera " + std::to_string(device_id_) +
              "'s sensor " + std::to_string(entry_->sensor_id);
    if (!view || !why.empty())
    {
        if (refused_.note())
            spdlog::warn("[Camera-Gazebo] camera {}: frame refused ({} so far): {}", device_id_, refused_.total(), why);
        return;
    }
    // The render stamp is this host's CLOCK_MONOTONIC (PROTOCOL.md): one far from the arrival is no such stamp.
    const int64_t arrival_ns = gzl::monotonicNsFromSteady(arrival);
    const int64_t stamp_ns   = view->header.stamp_mono_ns;
    if (stamp_ns > arrival_ns + kStampAheadNs || stamp_ns < arrival_ns - kStampBehindNs)
    {
        if (refused_.note())
            spdlog::warn("[Camera-Gazebo] camera {}: frame refused ({} so far): stamp_mono_ns={} is not this host's "
                         "monotonic clock (arrival {})", device_id_, refused_.total(), stamp_ns, arrival_ns);
        return;
    }
    // Only a sequence step forward counts lost frames; a step back is the simulator's new sequence after a restart.
    const uint32_t seq = view->header.seq;
    if (last_seq_)
    {
        const int64_t step = static_cast<int64_t>(seq) - static_cast<int64_t>(*last_seq_);
        if (step > 1)
        {
            seq_gaps_ += static_cast<uint64_t>(step - 1);
            stats_gaps_ += static_cast<uint64_t>(step - 1);
        }
        else if (step <= 0)
            spdlog::info("[Camera-Gazebo] camera {}: sequence restarted at {} after {}: the simulator restarted",
                         device_id_, seq, *last_seq_);
    }
    last_seq_ = seq;
    // A frame older than a stall is no camera frame: a USB camera hands on at most its buffer ring's age.
    const auto lag = std::chrono::nanoseconds(arrival_ns - stamp_ns);
    if (lag > times_.read)
    {
        ++stale_dropped_;
        if (!stale_)
            spdlog::warn("[Camera-Gazebo] camera {}: dropping frames older than {} ms from render to read (this one {:.1f} "
                         "ms, from {})", device_id_, times_.read.count(),
                         std::chrono::duration<double, std::milli>(lag).count(), frames_->endpoint());
        stale_ = true;
        return;
    }
    if (stale_)
        spdlog::info("[Camera-Gazebo] camera {}: frames are fresh again after {} stale ones dropped", device_id_,
                     stale_dropped_);
    stale_ = false;
    frame.create(1, static_cast<int>(view->jpeg_bytes), CV_8UC1);
    std::memcpy(frame.data, view->jpeg, view->jpeg_bytes);
    took = true;
    ++stats_frames_;
    lag_ms_.push_back(std::chrono::duration<double, std::milli>(lag).count());
    bytes_.push_back(view->jpeg_bytes);
}

void GazeboCameraCapture::sayStats(Clock::time_point now)
{
    if (now - stats_since_ < times_.stats) return;
    const double seconds = std::chrono::duration<double>(now - stats_since_).count();
    spdlog::info("[Camera-Gazebo] camera {}: {} frames in {:.1f} s, render-to-read lag p50 {:.1f} ms p95 {:.1f} ms, {} "
                 "lost by sequence, {} refused in all, JPEG bytes p50 {} max {}",
                 device_id_, stats_frames_, seconds, quantile(lag_ms_, 0.5), quantile(lag_ms_, 0.95), stats_gaps_,
                 refused_.total(), quantile(bytes_, 0.5), bytes_.empty() ? 0u : *std::max_element(bytes_.begin(), bytes_.end()));
    stats_since_  = now;
    stats_frames_ = stats_gaps_ = 0;
    lag_ms_.clear();
    bytes_.clear();
}

void GazeboCameraCapture::close()
{
    frames_.reset();
    entry_.reset();
}

void GazeboCameraCapture::sayOnce(const std::string &why)
{
    if (!said_.insert(why).second) return;
    spdlog::warn("[Camera-Gazebo] camera_source gazebo: camera {} not opened: {}", device_id_, why);
}

GazeboCameraControls::GazeboCameraControls(std::string endpoint, int camera_id, GazeboCameraTimes times)
    : endpoint_(std::move(endpoint)), camera_id_(camera_id), times_(times)
{
}

std::string GazeboCameraControls::identity() const { return "gazebo:camera" + std::to_string(camera_id_); }

bool GazeboCameraControls::ask(const gzl::CameraReqMsg &request, gzl::CameraRepMsg &reply, std::string &why) const
{
    if (!dead_why_.empty())
    {
        why = dead_why_;
        return false;
    }
    std::vector<uint8_t> bytes;
    gzl::FrameOrigin    origin;
    origin.sensor_id = static_cast<uint16_t>(camera_id_);
    if (!gzl::RequestClient(endpoint_).request(gzl::encodeFrame(origin, request), times_.control, bytes, why))
    {
        dead_why_ = "simulator camera controls " + why;
        why       = dead_why_;
        spdlog::warn("[Camera-Gazebo] camera_source gazebo: camera {} controls stop asking: {} (bound {} ms)",
                     camera_id_, dead_why_, times_.control.count());
        return false;
    }
    const auto decoded = gzl::decodeCameraRep(bytes.data(), bytes.size(), why);
    if (!decoded || decoded->payload.op != request.op)
    {
        dead_why_ = "simulator camera controls at " + endpoint_ + " answered no reply to op " +
                    std::to_string(static_cast<int>(request.op)) + (decoded ? std::string() : ": " + why);
        why       = dead_why_;
        spdlog::warn("[Camera-Gazebo] camera_source gazebo: camera {} controls stop asking: {}", camera_id_, dead_why_);
        return false;
    }
    reply = decoded->payload;
    return true;
}

bool GazeboCameraControls::get(std::uint32_t id, int &value) const
{
    gzl::CameraRepMsg reply;
    std::string        why;
    if (!ask({gzl::CameraOp::Get, id, 0}, reply, why) || !reply.ok) return false;
    value = reply.value;
    return true;
}

std::string GazeboCameraControls::set(std::uint32_t id, int value)
{
    gzl::CameraRepMsg reply;
    std::string        why;
    if (!ask({gzl::CameraOp::Set, id, value}, reply, why)) return why;
    if (!reply.ok) return reply.text.empty() ? "the simulator refused control " + std::to_string(id) : reply.text;
    return {};
}

std::vector<camera::CameraControl> GazeboCameraControls::list() const
{
    std::vector<camera::CameraControl> controls;
    camera::CameraControl mode;
    mode.id    = V4L2_CID_EXPOSURE_AUTO;
    mode.name  = "auto_exposure";
    mode.label = "Auto Exposure";
    mode.kind  = camera::ControlKind::Menu;
    mode.role  = camera::ControlRole::ExposureMode;
    mode.min   = V4L2_EXPOSURE_MANUAL;
    mode.max   = V4L2_EXPOSURE_APERTURE_PRIORITY;
    mode.def   = V4L2_EXPOSURE_APERTURE_PRIORITY;
    mode.menu  = {{V4L2_EXPOSURE_MANUAL, "Manual Mode"}, {V4L2_EXPOSURE_APERTURE_PRIORITY, "Aperture Priority Mode"}};
    camera::CameraControl time;
    time.id          = V4L2_CID_EXPOSURE_ABSOLUTE;
    time.name        = "exposure_time_absolute";
    time.label       = "Exposure Time, Absolute";
    time.role        = camera::ControlRole::ExposureTime;
    time.min         = 1;
    time.max         = 10000;
    time.governed_by = V4L2_CID_EXPOSURE_AUTO;
    time.active_when = V4L2_EXPOSURE_MANUAL;
    for (camera::CameraControl *control : {&mode, &time})
        if (get(control->id, control->value)) controls.push_back(*control);
    return controls;
}

camera::CameraSource makeGazeboCameraSource(const std::string &endpoint, GazeboCameraTimes times)
{
    camera::CameraSource source;
    source.name     = kGazeboCameraSourceName;
    source.endpoint = endpoint;
    source.capture  = [endpoint, times] {
        return std::unique_ptr<camera::CaptureBackend>(std::make_unique<GazeboCameraCapture>(endpoint, times));
    };
    source.controls = [endpoint, times](int camera_id, const std::string &,
                                        std::string &why) -> std::unique_ptr<camera::ICameraControls> {
        if (camera_id < 0 || camera_id > 65535)
        {
            why = "camera " + std::to_string(camera_id) + " is no simulated camera id";
            return nullptr;
        }
        return std::make_unique<GazeboCameraControls>(endpoint, camera_id, times);
    };
    assignSdkCamerasIfSupported(source, [] { return makeGazeboDepthSdkCameras(); });
    return source;
}

}  // namespace agent_drive::gazebo_sim
