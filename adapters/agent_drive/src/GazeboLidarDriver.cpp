#include "gazebo_sim/GazeboLidarDriver.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace agent_drive::gazebo_sim
{

namespace
{

constexpr int64_t kLateScanUs = 200000;

double radToDeg(double rad) { return rad * 180.0 / M_PI; }

}  // namespace

std::optional<lidar::ScanData> scanDataFromMessage(const gazebo_sim_link::Decoded<gazebo_sim_link::LidarScanMsg> &scan,
                                                   int64_t arrival_us, bool &stamp_clamped, std::string &refusal)
{
    const gazebo_sim_link::LidarScanMsg &msg   = scan.payload;
    const std::size_t                    beams = msg.ranges_m.size();
    if (beams == 0 || beams > std::numeric_limits<uint16_t>::max())
    {
        refusal = "count=" + std::to_string(beams) + " is not 1..65535 beams";
        return std::nullopt;
    }
    if (!std::isfinite(msg.angle_min_rad) || !std::isfinite(msg.angle_increment_rad) ||
        !(msg.angle_increment_rad >= 0.0f) || (msg.sweep_direction != 1 && msg.sweep_direction != -1))
    {
        refusal = "angle_min_rad=" + std::to_string(msg.angle_min_rad) +
                  " angle_increment_rad=" + std::to_string(msg.angle_increment_rad) +
                  " sweep_direction=" + std::to_string(msg.sweep_direction) + ": invalid scan geometry";
        return std::nullopt;
    }
    if (msg.scan_end_ns < msg.scan_start_ns)
    {
        refusal = "scan_end_ns=" + std::to_string(msg.scan_end_ns) +
                  " < scan_start_ns=" + std::to_string(msg.scan_start_ns);
        return std::nullopt;
    }
    if (!msg.intensities.empty() && msg.intensities.size() != beams)
    {
        refusal = "intensity_count=" + std::to_string(msg.intensities.size()) + " differs from count=" +
                  std::to_string(beams);
        return std::nullopt;
    }
    if (!msg.beam_time_offset_us.empty() && msg.beam_time_offset_us.size() != beams)
    {
        refusal = "offset_count=" + std::to_string(msg.beam_time_offset_us.size()) + " differs from count=" +
                  std::to_string(beams);
        return std::nullopt;
    }
    const int64_t stamp_us = scan.header.stamp_mono_ns / 1000;
    if (stamp_us <= 0)
    {
        refusal = "stamp_mono_ns=" + std::to_string(scan.header.stamp_mono_ns) + " is not a CLOCK_MONOTONIC instant";
        return std::nullopt;
    }

    const double signed_step = static_cast<double>(msg.sweep_direction) * static_cast<double>(msg.angle_increment_rad);
    int64_t      beam_span_us = 0;
    float        time_inc_s   = 0.0f;
    if (beams > 1)
    {
        if (!msg.beam_time_offset_us.empty())
        {
            beam_span_us = std::max<int64_t>(0, static_cast<int64_t>(msg.beam_time_offset_us.back()) -
                                                    static_cast<int64_t>(msg.beam_time_offset_us.front()));
            time_inc_s = static_cast<float>(static_cast<double>(beam_span_us) * 1e-6 / static_cast<double>(beams - 1));
        }
        else if (msg.scan_end_ns > msg.scan_start_ns)
        {
            const int64_t span_ns = msg.scan_end_ns - msg.scan_start_ns;
            beam_span_us          = span_ns / 1000;
            time_inc_s = static_cast<float>(static_cast<double>(span_ns) * 1e-9 / static_cast<double>(beams - 1));
        }
    }

    lidar::ScanData out;
    out.scan_counter = static_cast<uint16_t>(scan.header.seq);
    if (time_inc_s > 0.0f && msg.angle_increment_rad > 0.0f)
    {
        const double period_s = static_cast<double>(time_inc_s) * (2.0 * M_PI / static_cast<double>(msg.angle_increment_rad));
        if (std::isfinite(period_s) && period_s > 0.0) out.scan_frequency_hz = 1.0 / period_s;
    }
    out.start_angle_rad  = msg.angle_min_rad;
    out.angular_step_rad = signed_step;
    out.time_increment_s = time_inc_s;
    out.num_points       = static_cast<uint16_t>(beams);
    out.ranges_m.resize(beams);
    out.angles_rad.resize(beams);
    out.intensities = msg.intensities;

    const bool clockwise_revolution =
        signed_step < 0.0 && std::abs(static_cast<double>(beams) * -signed_step - 2.0 * M_PI) < -signed_step * 0.5;
    for (std::size_t i = 0; i < beams; ++i)
    {
        const float range = msg.ranges_m[i];
        out.ranges_m[i]   = std::isfinite(range) && range > 0.0f ? range : 0.0f;
        const double bearing = static_cast<double>(msg.angle_min_rad) + static_cast<double>(i) * signed_step;
        float        angle   = static_cast<float>(clockwise_revolution ? std::remainder(bearing, 2.0 * M_PI) : bearing);
        if (clockwise_revolution && angle <= std::nextafter(-static_cast<float>(M_PI), 0.0f))
            angle = static_cast<float>(M_PI);
        out.angles_rad[i] = angle;
    }
    const double last_angle_rad = static_cast<double>(msg.angle_min_rad) + static_cast<double>(beams - 1) * signed_step;
    out.angle_min_rad           = std::min<double>(msg.angle_min_rad, last_angle_rad);
    out.angle_max_rad           = std::max<double>(msg.angle_min_rad, last_angle_rad);
    if (clockwise_revolution)
    {
        const auto extrema = std::minmax_element(out.angles_rad.begin(), out.angles_rad.end());
        out.angle_min_rad  = *extrema.first;
        out.angle_max_rad  = *extrema.second;
    }

    stamp_clamped              = stamp_us > arrival_us;
    const int64_t last_beam_us = stamp_clamped ? arrival_us : stamp_us;
    out.rx_steady_us           = last_beam_us;
    out.receive_timing_checked = true;
    out.receive_earliest_us    = std::max<int64_t>(1, arrival_us - beam_span_us);
    out.receive_latest_us      = arrival_us;
    out.delivery_steady_us     = arrival_us;
    return out;
}

GazeboLidarDriver::GazeboLidarDriver(std::string endpoint, std::string id)
    : id_(std::move(id)), subscriber_(std::move(endpoint))
{}

GazeboLidarDriver::~GazeboLidarDriver() { disconnect(); }

void GazeboLidarDriver::setStopCheck(lidar::StopCheck stop_check) { stop_check_ = std::move(stop_check); }

void GazeboLidarDriver::wakeWaits() {}

bool GazeboLidarDriver::connect()
{
    if (stop_check_ && stop_check_())
    {
        spdlog::info("[LiDAR-Gazebo] {}: connect cancelled by stop check", id_);
        return false;
    }
    std::string reason;
    if (!subscriber_.open(reason))
    {
        spdlog::error("[LiDAR-Gazebo] {}: stream {} refused by ZeroMQ: {}", id_, subscriber_.endpoint(), reason);
        return false;
    }
    spdlog::info("[LiDAR-Gazebo] {}: stream {} opened (simulator binds it; scans start when it publishes)", id_,
                 subscriber_.endpoint());
    return true;
}

void GazeboLidarDriver::disconnect()
{
    stopScanning();
    subscriber_.close();
}

bool GazeboLidarDriver::isConnected() const { return subscriber_.isOpen(); }

bool GazeboLidarDriver::startScanning(lidar::ScanCallback callback)
{
    if (stop_check_ && stop_check_())
    {
        spdlog::info("[LiDAR-Gazebo] {}: startScanning cancelled by stop check", id_);
        return false;
    }
    if (subscriber_.isRunning())
    {
        spdlog::error("[LiDAR-Gazebo] {}: startScanning while scanning: refused", id_);
        return false;
    }
    callback_          = std::move(callback);
    const bool started = subscriber_.start(
        [this](const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival) {
            onFrame(bytes, size, arrival);
        },
        gazebo_sim_link::Delivery::NewestPerPass,
        [this](const std::string &reason) {
            spdlog::error("[LiDAR-Gazebo] {}: receive thread on {} ended: {}", id_, subscriber_.endpoint(), reason);
        });
    if (!started)
    {
        spdlog::error("[LiDAR-Gazebo] {}: startScanning refused: stream {} is not open", id_, subscriber_.endpoint());
        return false;
    }
    spdlog::info("[LiDAR-Gazebo] {}: scanning {} (newest GZ_LIDAR_SCAN of every receive pass)", id_,
                 subscriber_.endpoint());
    return true;
}

void GazeboLidarDriver::stopScanning()
{
    if (!subscriber_.isRunning() && !callback_) return;
    subscriber_.stop();
    callback_ = nullptr;
    spdlog::info("[LiDAR-Gazebo] {}: stopped after {} scans ({} frames dropped, {} stamps clamped to arrival)", id_,
                 delivered_.load(), refused_.total(), clamped_.total());
}

std::string GazeboLidarDriver::stampSource() const
{
    return "Gazebo simulator CLOCK_MONOTONIC instant of the last beam (host steady clock)";
}

void GazeboLidarDriver::onFrame(const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival)
{
    const int64_t arrival_us =
        std::chrono::duration_cast<std::chrono::microseconds>(arrival.time_since_epoch()).count();
    std::string                    refusal;
    const auto                     decoded       = gazebo_sim_link::decodeLidarScan(bytes, size, refusal);
    bool                           stamp_clamped = false;
    std::optional<lidar::ScanData> scan;
    if (decoded) scan = scanDataFromMessage(*decoded, arrival_us, stamp_clamped, refusal);
    if (!scan)
    {
        if (refused_.note())
            spdlog::warn("[LiDAR-Gazebo] {}: frame dropped: {} (dropped so far: {})", id_, refusal, refused_.total());
        return;
    }
    if (stamp_clamped && clamped_.note())
        spdlog::warn("[LiDAR-Gazebo] {}: scan stamp {} us is after arrival {} us; clamped to arrival (so far: {})", id_,
                     decoded->header.stamp_mono_ns / 1000, arrival_us, clamped_.total());
    const int64_t delay_us = arrival_us - scan->rx_steady_us;
    if (delivered_.fetch_add(1) == 0)
        spdlog::info(
            "[LiDAR-Gazebo] {}: first scan beams={} start_deg={:.3f} step_deg={:.4f} freq_hz={:.2f} "
            "range_m=[{:.2f}, {:.2f}] sensor_id={} delay_ms={:.1f}",
            id_, scan->num_points, radToDeg(scan->start_angle_rad), radToDeg(scan->angular_step_rad),
            scan->scan_frequency_hz, decoded->payload.range_min_m, decoded->payload.range_max_m,
            decoded->header.sensor_id, delay_us / 1000.0);
    else if (delay_us > kLateScanUs && late_.note())
        spdlog::warn(
            "[LiDAR-Gazebo] {}: scan seq={} arrived {:.1f} ms after its last beam (limit {:.1f} ms; late so far: {})",
            id_, decoded->header.seq, delay_us / 1000.0, kLateScanUs / 1000.0, late_.total());
    if (callback_) callback_(std::move(*scan));
}

std::unique_ptr<lidar::LidarDriver> makeGazeboLidarDriver(const std::string &ip, int port, const std::string &id)
{
    return std::make_unique<GazeboLidarDriver>("tcp://" + ip + ":" + std::to_string(port), id);
}

}  // namespace agent_drive::gazebo_sim
