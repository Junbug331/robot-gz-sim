#include "gazebo_sim/GazeboDepthSdkCamera.h"

#include "gazebo_sim_link/GazeboSimLinkExtMessages.h"
#include "time/ProtocolClock.h"

#include <spdlog/spdlog.h>
#include <thread_signal_stack/thread_signal_stack.h>

#include <cmath>
#include <limits>
#include <utility>

namespace agent_drive::gazebo_sim
{
namespace
{

namespace gzl = gazebo_sim_link;

constexpr std::int64_t              kMaxDepthMessageBytes   = 16 * 1024 * 1024;
constexpr std::chrono::milliseconds kReaderPollSlice{10};
constexpr int64_t                   kMaxPlausibleClockLagNs = 3'600'000'000'000LL;  ///< 1 h max monotonic lag
constexpr double                    kDepthScaleMetersPerMm  = 0.001;

bool isAllowedLoopbackEndpoint(const std::string &ep)
{
    return ep.rfind("tcp://127.0.0.1:", 0) == 0 || ep.rfind("inproc://", 0) == 0;
}

}  // namespace

GazeboDepthSdkCamera::GazeboDepthSdkCamera(GazeboDepthEndpoint endpoint) : endpoint_(std::move(endpoint)) {}

GazeboDepthSdkCamera::~GazeboDepthSdkCamera() { close(); }

camera::SdkCameraSlots GazeboDepthSdkCamera::slots(const std::vector<int> &, bool) const { return {}; }

int GazeboDepthSdkCamera::extraDisplaySlot(const std::vector<int> &, bool) const { return -1; }

bool GazeboDepthSdkCamera::needsReopen(bool want_depth) const
{
    return (open_.load(std::memory_order_acquire) && !want_depth) ||
           reader_failed_.load(std::memory_order_acquire);
}

bool GazeboDepthSdkCamera::isOpen() const { return open_.load(std::memory_order_acquire); }

bool GazeboDepthSdkCamera::isStopped() const
{
    std::function<bool()> cb;
    {
        std::lock_guard<std::mutex> lock(stop_mtx_);
        cb = stop_check_;
    }
    return cb ? cb() : false;
}

void GazeboDepthSdkCamera::resetPerOpenStateLocked()
{
    pending_.reset();
    local_seq_                = 0u;
    last_wire_seq_.reset();
    last_accepted_capture_ns_ = 0;
    stream_                   = {};
}

bool GazeboDepthSdkCamera::open(bool want_depth)
{
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mtx_);
    if (!want_depth)
    {
        spdlog::warn("[Camera-Gazebo] depth camera {}: open(want_depth=false) refused (depth-only device)",
                     endpoint_.camera_id);
        return false;
    }
    if (isStopped()) return false;
    if (open_.load(std::memory_order_acquire)) return true;

    if (endpoint_.camera_id > -3 || endpoint_.camera_id < -10)
    {
        spdlog::error("[Camera-Gazebo] depth camera {}: camera_id outside SDK depth range [-10..-3]",
                      endpoint_.camera_id);
        return false;
    }
    if (!isAllowedLoopbackEndpoint(endpoint_.endpoint))
    {
        spdlog::error("[Camera-Gazebo] depth camera {}: non-loopback endpoint '{}' refused", endpoint_.camera_id,
                      endpoint_.endpoint);
        return false;
    }

    auto subscriber = std::make_unique<gzl::FrameSubscriber>(
        endpoint_.endpoint, gzl::FrameSubscriber::Options{2, kMaxDepthMessageBytes, true});
    std::string why;
    if (!subscriber->open(why))
    {
        spdlog::warn("[Camera-Gazebo] depth camera {}: failed to open {}: {}", endpoint_.camera_id, endpoint_.endpoint,
                     why);
        return false;
    }

    {
        std::lock_guard<std::mutex> frame_lock(frame_mtx_);
        resetPerOpenStateLocked();
    }
    subscriber_ = std::move(subscriber);
    stop_requested_.store(false, std::memory_order_release);
    reader_failed_.store(false, std::memory_order_release);
    open_.store(true, std::memory_order_release);
    reader_thread_ = std::thread([this] {
        const agent_drive::ThreadSignalStack signal_stack;
        readerLoop();
    });
    spdlog::info("[Camera-Gazebo] depth camera {} opened on {} (expected sensor_id={})", endpoint_.camera_id,
                 endpoint_.endpoint, endpoint_.sensor_id);
    return true;
}

void GazeboDepthSdkCamera::close()
{
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mtx_);
    const bool was_open = open_.exchange(false, std::memory_order_acq_rel);
    stop_requested_.store(true, std::memory_order_release);
    reader_failed_.store(false, std::memory_order_release);
    if (reader_thread_.joinable()) reader_thread_.join();
    if (subscriber_)
    {
        subscriber_->close();
        subscriber_.reset();
    }
    {
        std::lock_guard<std::mutex> frame_lock(frame_mtx_);
        resetPerOpenStateLocked();
    }
    if (was_open)
    {
        spdlog::info("[Camera-Gazebo] depth camera {} closed ({})", endpoint_.camera_id, endpoint_.endpoint);
    }
}

void GazeboDepthSdkCamera::tick(rovi::AgentDriveBridge &, camera::SdkCameraSlots) {}

void GazeboDepthSdkCamera::setStopCheck(std::function<bool()> stopped)
{
    std::lock_guard<std::mutex> lock(stop_mtx_);
    stop_check_ = std::move(stopped);
}

std::string GazeboDepthSdkCamera::staleFramesText(camera::SdkCameraSlots slots) const
{
    return "Gazebo depth camera " + std::to_string(endpoint_.camera_id) + " (" + endpoint_.endpoint +
           ") has no fresh frames color_slot=" + std::to_string(slots.color) +
           " depth_slot=" + std::to_string(slots.depth);
}

void GazeboDepthSdkCamera::reportPresence(rovi::AgentDriveBridge &) {}

bool GazeboDepthSdkCamera::latestDepth(collision::DepthImage &out)
{
    if (!open_.load(std::memory_order_acquire)) return false;

    std::optional<collision::DepthImage> candidate;
    {
        std::lock_guard<std::mutex> frame_lock(frame_mtx_);
        if (!pending_.has_value()) return false;
        candidate = std::move(pending_);
        pending_.reset();
    }

    const time::TimePoint now = time::now();
    if (candidate->captured <= time::TimePoint{} || candidate->captured > candidate->received ||
        candidate->received > now || !std::isfinite(candidate->stream.latency_s) || candidate->stream.latency_s < 0.0)
    {
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: refusing snapshot failing monotonic clock invariant",
                         endpoint_.camera_id);
        }
        return false;
    }

    out = std::move(*candidate);
    return true;
}

void GazeboDepthSdkCamera::readerLoop()
{
    std::string failure;
    while (!stop_requested_.load(std::memory_order_acquire) && !isStopped())
    {
        const bool ok = subscriber_->receivePass(
            kReaderPollSlice, gzl::Delivery::NewestPerPass,
            [this](const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point) {
                onFrame(bytes, size);
            },
            stop_requested_, failure);
        if (!ok)
        {
            reader_failed_.store(true, std::memory_order_release);
            if (refused_.note())
            {
                spdlog::warn("[Camera-Gazebo] depth camera {} ({}): receive failed: {}", endpoint_.camera_id,
                             endpoint_.endpoint, failure);
            }
            return;
        }
    }
}

void GazeboDepthSdkCamera::onFrame(const uint8_t *bytes, std::size_t size)
{
    const time::TimePoint received    = time::now();
    const int64_t         received_ns = gzl::monotonicNsFromSteady(received);

    std::string why;
    auto        decoded = gzl::decodeDepthFrame(bytes, size, why);
    if (!decoded)
    {
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: frame refused ({} so far): {}", endpoint_.camera_id,
                         refused_.total(), why);
        }
        return;
    }

    if (decoded->header.sensor_id != endpoint_.sensor_id)
    {
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: frame refused ({} so far): wire sensor_id={} != expected {}",
                         endpoint_.camera_id, refused_.total(), decoded->header.sensor_id, endpoint_.sensor_id);
        }
        return;
    }

    const auto &payload = decoded->payload;
    if (payload.encoding_id != gzl::kDepthEncoding16UC1MmPinhole || !payload.intrinsics.has_value() ||
        !payload.intrinsics->valid())
    {
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: frame refused ({} so far): missing valid rectified pinhole "
                         "intrinsics (encoding_id={})",
                         endpoint_.camera_id, refused_.total(), payload.encoding_id);
        }
        return;
    }

    if (payload.width == 0u || payload.height == 0u ||
        payload.width > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
        payload.height > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
        payload.data_mm.size() != static_cast<std::size_t>(payload.width) * static_cast<std::size_t>(payload.height))
    {
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: frame refused ({} so far): invalid depth image dimensions",
                         endpoint_.camera_id, refused_.total());
        }
        return;
    }

    const int64_t capture_ns = payload.capture_mono_ns;
    const int64_t bridge_ns  = decoded->header.stamp_mono_ns;
    if (capture_ns <= 0 || bridge_ns <= 0 || capture_ns > bridge_ns || received_ns <= 0)
    {
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: frame refused ({} so far): invalid monotonic stamps "
                         "capture={} bridge={} received={}",
                         endpoint_.camera_id, refused_.total(), capture_ns, bridge_ns, received_ns);
        }
        return;
    }

    if (capture_ns > received_ns || bridge_ns > received_ns)
    {
        {
            std::lock_guard<std::mutex> frame_lock(frame_mtx_);
            ++stream_.disagreements;
            ++stream_.undated;
        }
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: frame refused ({} so far): capture={} or bridge={} is after "
                         "receipt={}",
                         endpoint_.camera_id, refused_.total(), capture_ns, bridge_ns, received_ns);
        }
        return;
    }

    if (received_ns - capture_ns > kMaxPlausibleClockLagNs)
    {
        {
            std::lock_guard<std::mutex> frame_lock(frame_mtx_);
            ++stream_.undated;
        }
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: frame refused ({} so far): capture={} is >1h behind "
                         "receipt={} (clock mismatch)",
                         endpoint_.camera_id, refused_.total(), capture_ns, received_ns);
        }
        return;
    }

    const time::TimePoint captured  = gzl::steadyFromMonotonicNs(capture_ns);
    const double          latency_s = time::secondsSince(captured, received);
    if (!std::isfinite(latency_s) || latency_s < 0.0)
    {
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: frame refused ({} so far): invalid latency_s={}",
                         endpoint_.camera_id, refused_.total(), latency_s);
        }
        return;
    }

    std::lock_guard<std::mutex> frame_lock(frame_mtx_);
    if (stop_requested_.load(std::memory_order_acquire)) return;

    const uint32_t wire_seq = decoded->header.seq;
    if (last_wire_seq_.has_value() && wire_seq == *last_wire_seq_)
    {
        ++stream_.repeats;
        return;
    }

    if (last_accepted_capture_ns_ > 0 && capture_ns <= last_accepted_capture_ns_)
    {
        ++stream_.clock_steps;
        ++stream_.undated;
        if (refused_.note())
        {
            spdlog::warn("[Camera-Gazebo] depth camera {}: frame refused ({} so far): non-advancing capture_mono_ns={} "
                         "<= previous {}",
                         endpoint_.camera_id, refused_.total(), capture_ns, last_accepted_capture_ns_);
        }
        return;
    }

    if (last_wire_seq_.has_value())
    {
        const int64_t step = static_cast<int64_t>(wire_seq) - static_cast<int64_t>(*last_wire_seq_);
        if (step > 1)
        {
            ++stream_.gaps;
            stream_.missed += static_cast<uint64_t>(step - 1);
        }
        else if (step <= 0)
        {
            ++stream_.renumbered;
            spdlog::info("[Camera-Gazebo] depth camera {}: wire sequence restarted at {} after {}",
                         endpoint_.camera_id, wire_seq, *last_wire_seq_);
        }
    }

    last_wire_seq_            = wire_seq;
    last_accepted_capture_ns_ = capture_ns;
    ++local_seq_;
    ++stream_.readings;
    stream_.baseline  = 1u;
    stream_.latency_s = latency_s;
    stream_.dated_by  = (capture_ns < bridge_ns) ? "gzs1_capture_steady_ns" : "gzs1_bridge_receipt_steady_ns";

    collision::DepthImage image;
    image.width          = static_cast<int>(payload.width);
    image.height         = static_cast<int>(payload.height);
    image.data           = std::move(decoded->payload.data_mm);
    image.scale_m        = kDepthScaleMetersPerMm;
    image.fx             = payload.intrinsics->fx;
    image.fy             = payload.intrinsics->fy;
    image.cx             = payload.intrinsics->cx;
    image.cy             = payload.intrinsics->cy;
    image.seq            = local_seq_;
    image.received       = received;
    image.capture        = collision::CaptureTime::Dated;
    image.captured       = captured;
    image.colour_T_depth = std::nullopt;
    image.stream         = stream_;

    pending_ = std::move(image);
}

std::vector<std::unique_ptr<camera::ISdkCamera>> makeGazeboDepthSdkCameras(std::string front_endpoint,
                                                                           std::string rear_endpoint)
{
    std::vector<std::unique_ptr<camera::ISdkCamera>> cameras;
    cameras.reserve(2u);
    cameras.push_back(std::make_unique<GazeboDepthSdkCamera>(
        GazeboDepthEndpoint{kFrontDepthCameraId, kFrontDepthSensorId, std::move(front_endpoint)}));
    cameras.push_back(std::make_unique<GazeboDepthSdkCamera>(
        GazeboDepthEndpoint{kRearDepthCameraId, kRearDepthSensorId, std::move(rear_endpoint)}));
    return cameras;
}

}  // namespace agent_drive::gazebo_sim
