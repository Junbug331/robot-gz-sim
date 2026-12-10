#include "gazebo_sim/GazeboSerialDeviceBridge.h"

#include "gazebo_sim/GazeboWt901WireEncoder.h"

#include <spdlog/fmt/fmt.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <utility>

namespace agent_drive::gazebo_sim
{

namespace
{

constexpr double      kSweepSlackMs     = 20.0;
constexpr std::size_t kReaderBytesShown = 32;

double msBetween(std::chrono::steady_clock::time_point from, std::chrono::steady_clock::time_point to)
{
    return std::chrono::duration<double, std::milli>(to - from).count();
}

std::string hexBytes(const std::vector<uint8_t> &bytes)
{
    std::string text;
    for (std::size_t i = 0; i < bytes.size() && i < kReaderBytesShown; ++i)
        text += fmt::format("{}{:02X}", i ? " " : "", bytes[i]);
    if (bytes.size() > kReaderBytesShown) text += " ...";
    return text;
}

double scanPeriodSeconds(const gazebo_sim_link::LidarScanMsg &scan)
{
    if (scan.ranges_m.size() < 2 || scan.scan_end_ns <= scan.scan_start_ns || !(scan.angle_increment_rad > 0.0f))
        return 0.0;
    const double increment_s =
        static_cast<double>(scan.scan_end_ns - scan.scan_start_ns) * 1e-9 / static_cast<double>(scan.ranges_m.size() - 1);
    return increment_s * (2.0 * M_PI / static_cast<double>(scan.angle_increment_rad));
}

}  // namespace

const char *serialProtocolName(GazeboSerialProtocol protocol)
{
    return protocol == GazeboSerialProtocol::Stl27l ? "stl27l" : "wt901";
}

std::optional<GazeboSerialDeviceSpec> parseSerialDeviceSpec(const std::string &text, std::string &refusal)
{
    const std::size_t first  = text.find(',');
    const std::size_t second = first == std::string::npos ? std::string::npos : text.find(',', first + 1);
    if (second == std::string::npos || text.find(',', second + 1) != std::string::npos)
    {
        refusal = "device '" + text + "' is not <protocol>,<feed endpoint>,<link path>";
        return std::nullopt;
    }
    GazeboSerialDeviceSpec spec;
    const std::string      protocol = text.substr(0, first);
    if (protocol == "stl27l")
        spec.protocol = GazeboSerialProtocol::Stl27l;
    else if (protocol == "wt901")
        spec.protocol = GazeboSerialProtocol::Wt901;
    else
    {
        refusal = "device '" + text + "': protocol '" + protocol + "' is not stl27l or wt901";
        return std::nullopt;
    }
    spec.feed_endpoint = text.substr(first + 1, second - first - 1);
    spec.link_path     = text.substr(second + 1);
    if (spec.feed_endpoint.rfind("tcp://", 0) != 0)
    {
        refusal = "device '" + text + "': feed '" + spec.feed_endpoint + "' is not a tcp:// endpoint";
        return std::nullopt;
    }
    spec.name = spec.link_path.substr(spec.link_path.find_last_of('/') + 1);
    return spec;
}

void saySerial(GazeboSerialProtocol protocol, spdlog::level::level_enum level, const std::string &text)
{
    if (protocol == GazeboSerialProtocol::Stl27l)
        spdlog::log(level, "[LiDAR-GazeboSerial] {}", text);
    else
        spdlog::log(level, "[IMU-GazeboSerial] {}", text);
}

void GazeboSerialDeviceBridge::say(spdlog::level::level_enum level, const std::string &text) const
{
    saySerial(spec_.protocol, level, spec_.name + ": " + text);
}

GazeboSerialDeviceBridge::GazeboSerialDeviceBridge(GazeboSerialDeviceSpec spec)
    : spec_(std::move(spec)), pty_(spec_.link_root, spec_.link_path), feed_(spec_.feed_endpoint)
{}

GazeboSerialDeviceBridge::~GazeboSerialDeviceBridge() { stop(); }

bool GazeboSerialDeviceBridge::start(std::string &reason)
{
    if (!pty_.open(reason)) return false;
    if (!feed_.open(reason))
    {
        reason = "feed " + spec_.feed_endpoint + " refused by ZeroMQ: " + reason;
        pty_.close();
        return false;
    }
    window_start_      = std::chrono::steady_clock::now();
    const bool started = feed_.start(
        [this](const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival) {
            onFrame(bytes, size, arrival);
        },
        gazebo_sim_link::Delivery::EveryFrame,
        [this](const std::string &failure) {
            say(spdlog::level::err, fmt::format("feed {} ended: {}", spec_.feed_endpoint, failure));
        });
    if (!started)
    {
        reason = "feed " + spec_.feed_endpoint + " did not start";
        stop();
        return false;
    }
    say(spdlog::level::info, fmt::format("{} on {} -> {} (feed {})", serialProtocolName(spec_.protocol),
                                         spec_.link_path, pty_.slavePath(), spec_.feed_endpoint));
    return true;
}

void GazeboSerialDeviceBridge::stop()
{
    feed_.close();
    if (pty_.isOpen())
        say(spdlog::level::info, fmt::format("closed {} after {} frames", spec_.link_path, total_frames_));
    pty_.close();
}

bool GazeboSerialDeviceBridge::encode(const uint8_t *bytes, std::size_t size, std::vector<uint8_t> &out,
                                      int64_t &stamp_mono_ns, double &period_s)
{
    std::string refusal;
    if (spec_.protocol == GazeboSerialProtocol::Wt901)
    {
        const auto sample = gazebo_sim_link::decodeImuSample(bytes, size, refusal);
        if (sample)
        {
            GazeboWt901WireCounts counts;
            out           = encodeWt901Sample(sample->payload, counts);
            stamp_mono_ns = sample->header.stamp_mono_ns;
            period_s      = 0.0;
            if (counts.clamped_values && refusals_.note())
                say(spdlog::level::warn,
                    fmt::format("sample seq={} has {} value(s) beyond 16 g / 2000 deg/s, clamped to range end",
                                sample->header.seq, counts.clamped_values));
            return true;
        }
    }
    else
    {
        const auto scan = gazebo_sim_link::decodeLidarScan(bytes, size, refusal);
        GazeboStl27lTurnReport              report;
        std::optional<std::vector<uint8_t>> encoded;
        if (scan) encoded = stl27l_.encodeTurn(scan->payload, scan->header.stamp_mono_ns, report, refusal);
        if (encoded)
        {
            out           = std::move(*encoded);
            stamp_mono_ns = scan->header.stamp_mono_ns;
            period_s      = scanPeriodSeconds(scan->payload);
            if (report.grid_changed && placeholder_warnings_.note())
                say(spdlog::level::warn,
                    fmt::format("turn seq={} beam grid changed from placeholder grid (so far: {})", scan->header.seq,
                                placeholder_warnings_.total()));
            if (report.frames_with_wrap_moved && refusals_.note())
                say(spdlog::level::warn,
                    fmt::format("turn seq={}: {} frame(s) shifted 360/0 wrap by one point", scan->header.seq,
                                report.frames_with_wrap_moved));
            if (report.placeholder_returns && placeholder_warnings_.note())
                say(spdlog::level::warn,
                    fmt::format("turn seq={}: {} placeholder beam(s) carried a return (so far: {})", scan->header.seq,
                                report.placeholder_returns, placeholder_warnings_.total()));
            std::lock_guard<std::mutex> lock(mutex_);
            window_.placeholders += report.placeholders_sent;
            window_.placeholder_returns += report.placeholder_returns;
            return true;
        }
    }
    if (refusals_.note())
        say(spdlog::level::warn, fmt::format("frame dropped: {} (dropped so far: {})", refusal, refusals_.total()));
    std::lock_guard<std::mutex> lock(mutex_);
    ++window_.refused;
    return false;
}

void GazeboSerialDeviceBridge::onFrame(const uint8_t *bytes, std::size_t size,
                                       std::chrono::steady_clock::time_point arrival)
{
    std::vector<uint8_t> out;
    int64_t              stamp_mono_ns = 0;
    double               period_s      = 0.0;
    if (!encode(bytes, size, out, stamp_mono_ns, period_s)) return;
    deliver(out, stamp_mono_ns, period_s, arrival);
}

void GazeboSerialDeviceBridge::deliver(const std::vector<uint8_t> &out, int64_t stamp_mono_ns, double period_s,
                                       std::chrono::steady_clock::time_point arrival)
{
    const std::size_t written    = pty_.write(out.data(), out.size());
    const auto        written_at = std::chrono::steady_clock::now();
    const double      delay_ms   = msBetween(gazebo_sim_link::steadyFromMonotonicNs(stamp_mono_ns), written_at);
    const double      gap_ms     = last_arrival_ ? msBetween(*last_arrival_, arrival) : 0.0;
    last_arrival_                = arrival;
    if (total_frames_++ == 0)
        say(spdlog::level::info,
            fmt::format("first frame: {} bytes written {:.1f} ms after its data instant", written, delay_ms));
    if (written < out.size() && drop_warnings_.note())
        say(spdlog::level::warn, fmt::format("reader buffer full: {} of {} bytes dropped (drops so far: {})",
                                             out.size() - written, out.size(), drop_warnings_.total()));
    std::lock_guard<std::mutex> lock(mutex_);
    ++window_.frames;
    window_.bytes_written += written;
    window_.bytes_dropped += out.size() - written;
    window_.delay_sum_ms += delay_ms;
    window_.delay_max_ms       = std::max(window_.delay_max_ms, delay_ms);
    window_.arrival_gap_max_ms = std::max(window_.arrival_gap_max_ms, gap_ms);
    if (period_s > 0.0 && gap_ms > period_s * 1000.0 + kSweepSlackMs) ++window_.late_arrivals;
}

void GazeboSerialDeviceBridge::serviceReader()
{
    std::vector<uint8_t> received;
    if (pty_.readFromReader(received) == 0) return;
    reader_bytes_ += received.size();
    say(spdlog::level::info,
        fmt::format("reader sent {} byte(s) toward device (ignored by simulated {}): {}", received.size(),
                    serialProtocolName(spec_.protocol), hexBytes(received)));
}

void GazeboSerialDeviceBridge::logHealthIfDue(std::chrono::steady_clock::time_point now)
{
    Window window;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (now - window_start_ < kHealthPeriod) return;
        window        = window_;
        window_       = {};
        window_start_ = now;
    }
    const double mean_delay_ms = window.frames ? window.delay_sum_ms / static_cast<double>(window.frames) : 0.0;
    std::string  lidar_part;
    if (spec_.protocol == GazeboSerialProtocol::Stl27l)
        lidar_part = fmt::format(" arrival_gap_max_ms={:.1f} late_turns={} placeholders={} placeholder_returns={}",
                                 window.arrival_gap_max_ms, window.late_arrivals, window.placeholders,
                                 window.placeholder_returns);
    const auto counts = fmt::format(
        "frames={} bytes={} dropped_bytes={} refused={} write_delay_ms mean={:.2f} max={:.2f}{} reader_bytes_total={}",
        window.frames, window.bytes_written, window.bytes_dropped, window.refused, mean_delay_ms, window.delay_max_ms,
        lidar_part, reader_bytes_);
    if (window.bytes_dropped || window.refused || window.late_arrivals || window.placeholder_returns)
        say(spdlog::level::warn, "health " + counts);
    else
        say(spdlog::level::info, "health " + counts);
}

}  // namespace agent_drive::gazebo_sim
