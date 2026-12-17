#include "gazebo_sim_link/Stl27lPacketPacer.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace gazebo_sim_link
{

namespace
{

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

double deviceDegOfBearing(double bearing_rad)
{
    double deg = std::fmod(-bearing_rad * kRadToDeg, 360.0);
    if (deg < 0.0) deg += 360.0;
    if (deg >= 360.0) deg -= 360.0;
    return deg;
}

uint16_t toHundredthsDeg(double device_deg)
{
    long v = std::lround(device_deg * 100.0) % 36000L;
    if (v < 0L) v += 36000L;
    return static_cast<uint16_t>(v);
}

void putLeU16(uint8_t *dst, uint16_t val)
{
    dst[0] = static_cast<uint8_t>(val & 0xFFu);
    dst[1] = static_cast<uint8_t>((val >> 8) & 0xFFu);
}

struct EncodedPoint
{
    double   device_deg  = 0.0;
    uint16_t distance_mm = 0u;
    uint8_t  intensity   = 0u;
    int64_t  mono_ns     = 0;
    int64_t  offset_ns   = 0;
};

}  // namespace

uint8_t stl27lCrc8(const uint8_t *bytes, std::size_t count)
{
    uint8_t crc = 0x00u;
    for (std::size_t i = 0; i < count; ++i)
    {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80u) ? static_cast<uint8_t>((crc << 1) ^ 0x4Du) : static_cast<uint8_t>(crc << 1);
    }
    return crc;
}

bool validateStl27lPacket(const uint8_t *bytes, std::size_t size, std::string &refusal)
{
    if (!bytes || size != kStl27lPacketBytes)
    {
        refusal = "STL-27L packet size=" + std::to_string(size) + " (expected " + std::to_string(kStl27lPacketBytes) +
                  ")";
        return false;
    }
    if (bytes[0] != kStl27lHeaderByte)
    {
        refusal = "STL-27L header byte=" + std::to_string(bytes[0]) + " (expected 0x54)";
        return false;
    }
    if (bytes[1] != kStl27lVerLenByte)
    {
        refusal = "STL-27L ver_len byte=" + std::to_string(bytes[1]) + " (expected 0x2C)";
        return false;
    }
    const uint8_t expected_crc = stl27lCrc8(bytes, kStl27lPacketBytes - 1u);
    if (bytes[kStl27lPacketBytes - 1u] != expected_crc)
    {
        refusal = "STL-27L crc8 mismatch: got " + std::to_string(bytes[kStl27lPacketBytes - 1u]) + " expected " +
                  std::to_string(expected_crc);
        return false;
    }
    return true;
}

bool encodeStl27lPackets(const LidarScanMsg &scan, int64_t last_beam_mono_ns,
                         std::vector<Stl27lPacket> &out_packets, Stl27lEncodeReport &report, std::string &refusal)
{
    out_packets.clear();
    report = {};

    const std::size_t beams = scan.ranges_m.size();
    if (beams < kStl27lPointsPerPacket)
    {
        refusal = "beam_count=" + std::to_string(beams) + " is fewer than one 12-point STL-27L packet";
        return false;
    }
    if (!std::isfinite(scan.angle_min_rad) || !std::isfinite(scan.angle_increment_rad) ||
        !(scan.angle_increment_rad > 0.0f) || (scan.sweep_direction != 1 && scan.sweep_direction != -1))
    {
        refusal = "invalid STL-27L scan geometry";
        return false;
    }
    if (scan.sweep_direction != -1)
    {
        refusal = "sweep_direction=" + std::to_string(scan.sweep_direction) +
                  ": STL-27L requires clockwise sweep (sweep_direction=-1)";
        return false;
    }
    if (scan.scan_end_ns <= scan.scan_start_ns)
    {
        refusal = "scan_end_ns=" + std::to_string(scan.scan_end_ns) +
                  " <= scan_start_ns=" + std::to_string(scan.scan_start_ns);
        return false;
    }
    if (!scan.intensities.empty() && scan.intensities.size() != beams)
    {
        refusal = "intensity_count=" + std::to_string(scan.intensities.size()) + " != beam_count=" +
                  std::to_string(beams);
        return false;
    }
    if (!scan.beam_time_offset_us.empty() && scan.beam_time_offset_us.size() != beams)
    {
        refusal = "offset_count=" + std::to_string(scan.beam_time_offset_us.size()) + " != beam_count=" +
                  std::to_string(beams);
        return false;
    }

    const double signed_step_rad = static_cast<double>(scan.sweep_direction) * static_cast<double>(scan.angle_increment_rad);
    const double step_deg        = -signed_step_rad * kRadToDeg;
    const int64_t span_ns        = scan.scan_end_ns - scan.scan_start_ns;
    const double  increment_ns   = static_cast<double>(span_ns) / static_cast<double>(beams - 1u);
    const double  scan_period_s  = (increment_ns * 1e-9) * (360.0 / step_deg);
    if (!std::isfinite(scan_period_s) || !(scan_period_s > 0.0))
    {
        refusal = "derived scan_period_s is not positive";
        return false;
    }

    const std::size_t rem          = beams % kStl27lPointsPerPacket;
    const std::size_t pad_points   = (rem == 0u) ? 0u : (kStl27lPointsPerPacket - rem);
    const std::size_t total_points = beams + pad_points;

    std::vector<EncodedPoint> points;
    points.reserve(total_points);
    for (std::size_t i = 0; i < beams; ++i)
    {
        EncodedPoint sample{};
        sample.device_deg =
            deviceDegOfBearing(static_cast<double>(scan.angle_min_rad) + static_cast<double>(i) * signed_step_rad);
        const float r = scan.ranges_m[i];
        if (std::isfinite(r) && r > 0.0f)
        {
            const long mm = std::lround(static_cast<double>(r) * 1000.0);
            if (mm > 0xFFFFL)
                ++report.ranges_out_of_wire;
            else if (mm > 0L)
                sample.distance_mm = static_cast<uint16_t>(mm);
        }
        if (!scan.intensities.empty())
        {
            const float inten = scan.intensities[i];
            sample.intensity =
                std::isfinite(inten) ? static_cast<uint8_t>(std::clamp(std::lround(inten), 0L, 255L)) : 0u;
        }
        if (!scan.beam_time_offset_us.empty())
        {
            sample.offset_ns = std::max<int64_t>(0LL, static_cast<int64_t>(scan.beam_time_offset_us[i]) * 1000LL);
            sample.mono_ns   = scan.scan_start_ns + sample.offset_ns;
        }
        else
        {
            sample.offset_ns = std::llround(static_cast<double>(i) * increment_ns);
            sample.mono_ns   = last_beam_mono_ns -
                             std::llround((static_cast<double>(beams - 1u) - static_cast<double>(i)) * increment_ns);
        }
        points.push_back(sample);
    }

    for (std::size_t j = 0; j < pad_points; ++j)
    {
        EncodedPoint sample{};
        const double bearing_rad =
            static_cast<double>(scan.angle_min_rad) + static_cast<double>(beams + j) * signed_step_rad;
        sample.device_deg = deviceDegOfBearing(bearing_rad);
        sample.offset_ns  = span_ns + std::llround(static_cast<double>(j + 1u) * increment_ns);
        sample.mono_ns    = last_beam_mono_ns + std::llround(static_cast<double>(j + 1u) * increment_ns);
        points.push_back(sample);
    }

    const uint16_t speed_deg_s =
        static_cast<uint16_t>(std::clamp(std::lround(360.0 / scan_period_s), 0L, 0xFFFFL));
    const std::size_t packet_count = total_points / kStl27lPointsPerPacket;
    out_packets.reserve(packet_count);

    for (std::size_t p = 0; p < packet_count; ++p)
    {
        const EncodedPoint *chunk = &points[p * kStl27lPointsPerPacket];
        Stl27lPacket        pkt{};
        uint8_t            *b = pkt.bytes.data();
        b[0]                  = kStl27lHeaderByte;
        b[1]                  = kStl27lVerLenByte;
        putLeU16(b + 2, speed_deg_s);
        putLeU16(b + 4, toHundredthsDeg(chunk[0].device_deg));
        for (std::size_t k = 0; k < kStl27lPointsPerPacket; ++k)
        {
            putLeU16(b + 6u + k * 3u, chunk[k].distance_mm);
            b[6u + k * 3u + 2u] = chunk[k].intensity;
        }
        putLeU16(b + 42, toHundredthsDeg(chunk[kStl27lPointsPerPacket - 1u].device_deg));
        const int64_t ts_ms = chunk[kStl27lPointsPerPacket - 1u].mono_ns / 1000000LL;
        const auto    ts_wrapped =
            static_cast<uint16_t>(((ts_ms % kStl27lTimestampWrapMs) + kStl27lTimestampWrapMs) %
                                  kStl27lTimestampWrapMs);
        putLeU16(b + 44, ts_wrapped);
        b[46]                         = stl27lCrc8(b, kStl27lPacketBytes - 1u);
        pkt.offset_from_scan_start_ns = chunk[kStl27lPointsPerPacket - 1u].offset_ns;
        out_packets.push_back(pkt);
    }

    report.packets            = packet_count;
    report.beams_encoded      = beams;
    report.padded_points      = pad_points;
    report.revolution_span_ns = span_ns;
    return true;
}

Stl27lPacketPacer::Stl27lPacketPacer(Stl27lPacerConfig cfg, PacketSink sink)
    : cfg_(cfg), sink_(std::move(sink))
{
    if (cfg_.max_queued_scans == 0u) cfg_.max_queued_scans = 1u;
    if (!std::isfinite(cfg_.pacing_time_scale) || cfg_.pacing_time_scale <= 0.0) cfg_.pacing_time_scale = 1.0;
    if (cfg_.max_revolution_span_ns <= 0) cfg_.max_revolution_span_ns = 500000000LL;
}

Stl27lPacketPacer::~Stl27lPacketPacer() { stop(); }

void Stl27lPacketPacer::start()
{
    if (cfg_.mode == Stl27lPacingMode::Burst)
    {
        running_.store(true, std::memory_order_release);
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (worker_.joinable()) return;
    stop_requested_ = false;
    running_.store(true, std::memory_order_release);
    worker_ = std::thread(&Stl27lPacketPacer::workerLoop, this);
}

void Stl27lPacketPacer::stop()
{
    std::thread to_join;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_requested_ = true;
        queue_.clear();
        ++clear_epoch_;
        running_.store(false, std::memory_order_release);
        cv_.notify_all();
        if (worker_.joinable()) to_join = std::move(worker_);
    }
    if (to_join.joinable()) to_join.join();
}

void Stl27lPacketPacer::clear()
{
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.clear();
    ++clear_epoch_;
    cv_.notify_all();
}

void Stl27lPacketPacer::setPaused(bool paused)
{
    std::lock_guard<std::mutex> lock(mutex_);
    paused_ = paused;
    cv_.notify_all();
}

bool Stl27lPacketPacer::enqueueScan(const LidarScanMsg &scan, int64_t last_beam_mono_ns, Stl27lEncodeReport &report,
                                    std::string &refusal)
{
    std::vector<Stl27lPacket> packets;
    if (!encodeStl27lPackets(scan, last_beam_mono_ns, packets, report, refusal)) return false;
    return enqueuePackets(std::move(packets));
}

bool Stl27lPacketPacer::enqueuePackets(std::vector<Stl27lPacket> packets)
{
    if (packets.empty() || !sink_) return false;
    if (cfg_.mode == Stl27lPacingMode::Burst)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++stats_.scans_enqueued;
        }
        deliverBurst(packets);
        return true;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_requested_) return false;
        if (!worker_.joinable())
        {
            running_.store(true, std::memory_order_release);
            worker_ = std::thread(&Stl27lPacketPacer::workerLoop, this);
        }
        while (queue_.size() >= cfg_.max_queued_scans)
        {
            queue_.pop_front();
            ++stats_.scans_dropped_overflow;
        }
        queue_.push_back(QueuedScan{std::move(packets)});
        ++stats_.scans_enqueued;
    }
    cv_.notify_one();
    return true;
}

Stl27lPacerStats Stl27lPacketPacer::stats() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void Stl27lPacketPacer::deliverBurst(const std::vector<Stl27lPacket> &packets)
{
    const auto t0              = std::chrono::steady_clock::now();
    uint64_t   packets_written = 0;
    uint64_t   bytes_written   = 0;
    uint64_t   short_writes    = 0;
    for (const auto &pkt : packets)
    {
        const std::size_t n = sink_(pkt.bytes.data(), pkt.bytes.size());
        ++packets_written;
        bytes_written += n;
        if (n < pkt.bytes.size()) ++short_writes;
    }
    const auto    t1      = std::chrono::steady_clock::now();
    const int64_t span_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();

    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.scans_completed;
    stats_.packets_written += packets_written;
    stats_.bytes_written += bytes_written;
    stats_.short_writes += short_writes;
    stats_.last_delivery_span_ns = span_ns;
}

void Stl27lPacketPacer::workerLoop()
{
    while (true)
    {
        QueuedScan scan;
        uint64_t   epoch = 0u;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this]() { return stop_requested_ || (!paused_ && !queue_.empty()); });
            if (stop_requested_) return;
            scan  = std::move(queue_.front());
            queue_.pop_front();
            epoch = clear_epoch_;
        }

        if (scan.packets.empty()) continue;

        const int64_t base_offset_ns = scan.packets.front().offset_from_scan_start_ns;
        const auto    scan_t0        = std::chrono::steady_clock::now();
        std::chrono::steady_clock::time_point first_write_tp{};
        std::chrono::steady_clock::time_point last_write_tp{};
        bool     wrote_any       = false;
        bool     aborted         = false;
        uint64_t packets_written = 0;
        uint64_t bytes_written   = 0;
        uint64_t short_writes    = 0;

        for (std::size_t i = 0; i < scan.packets.size(); ++i)
        {
            const int64_t raw_rel_ns = std::max<int64_t>(0LL, scan.packets[i].offset_from_scan_start_ns - base_offset_ns);
            const int64_t scaled_ns =
                std::min<int64_t>(cfg_.max_revolution_span_ns,
                                  static_cast<int64_t>(std::llround(static_cast<double>(raw_rel_ns) * cfg_.pacing_time_scale)));
            const auto target_tp = scan_t0 + std::chrono::nanoseconds(scaled_ns);

            {
                std::unique_lock<std::mutex> lock(mutex_);
                while (paused_ && !stop_requested_ && clear_epoch_ == epoch)
                {
                    cv_.wait(lock);
                }
                if (stop_requested_ || clear_epoch_ != epoch)
                {
                    aborted = true;
                    break;
                }
                if (i > 0u && scaled_ns > 0LL)
                {
                    cv_.wait_until(lock, target_tp,
                                   [this, epoch]() { return stop_requested_ || paused_ || clear_epoch_ != epoch; });
                    while (paused_ && !stop_requested_ && clear_epoch_ == epoch)
                    {
                        cv_.wait(lock);
                    }
                    if (stop_requested_ || clear_epoch_ != epoch)
                    {
                        aborted = true;
                        break;
                    }
                }
            }

            // Sink is invoked with mutex_ strictly unlocked so readers/writers never deadlock or block enqueues.
            const auto        now_tp = std::chrono::steady_clock::now();
            const std::size_t n      = sink_(scan.packets[i].bytes.data(), scan.packets[i].bytes.size());
            if (!wrote_any)
            {
                first_write_tp = now_tp;
                wrote_any      = true;
            }
            last_write_tp = now_tp;
            ++packets_written;
            bytes_written += n;
            if (n < scan.packets[i].bytes.size()) ++short_writes;
        }

        const int64_t span_ns =
            wrote_any ? std::chrono::duration_cast<std::chrono::nanoseconds>(last_write_tp - first_write_tp).count()
                      : 0LL;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!aborted) ++stats_.scans_completed;
            stats_.packets_written += packets_written;
            stats_.bytes_written += bytes_written;
            stats_.short_writes += short_writes;
            if (wrote_any) stats_.last_delivery_span_ns = span_ns;
        }
    }
}

}  // namespace gazebo_sim_link
