#pragma once

// Independent LDROBOT STL-27L 47-byte packet encoder and opt-in intra-revolution packet pacer
// for GZS1 GZ_LIDAR_SCAN frames. Pure C++17, ROS-free and Gazebo-free.
// Supports synchronous Burst mode (deterministic unit tests / legacy callers) and Paced mode
// (dedicated non-blocking pacing queue & worker thread with zero lock-holding across sleeps or writes).

#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace gazebo_sim_link
{

inline constexpr std::size_t kStl27lPointsPerPacket  = 12u;
inline constexpr std::size_t kStl27lPacketBytes      = 47u;
inline constexpr uint8_t     kStl27lHeaderByte       = 0x54u;
inline constexpr uint8_t     kStl27lVerLenByte       = 0x2Cu;
inline constexpr uint16_t    kStl27lTimestampWrapMs  = 30000u;

struct Stl27lPacket
{
    std::array<uint8_t, kStl27lPacketBytes> bytes{};
    int64_t                                 offset_from_scan_start_ns = 0;
};

struct Stl27lEncodeReport
{
    std::size_t packets            = 0;
    std::size_t beams_encoded      = 0;
    std::size_t padded_points      = 0;
    std::size_t ranges_out_of_wire = 0;
    int64_t     revolution_span_ns = 0;
};

/// CRC8 poly 0x4D, init 0x00, MSB-first over `count` bytes (first 46 bytes of an STL-27L packet).
uint8_t stl27lCrc8(const uint8_t *bytes, std::size_t count);

/// Validates header (0x54, 0x2C), length (47 bytes), and CRC8 of one encoded STL-27L packet.
bool validateStl27lPacket(const uint8_t *bytes, std::size_t size, std::string &refusal);

/// Encodes one clockwise GZ_LIDAR_SCAN revolution into 47-byte STL-27L packets with intra-revolution timestamps.
bool encodeStl27lPackets(const LidarScanMsg &scan, int64_t last_beam_mono_ns,
                         std::vector<Stl27lPacket> &out_packets, Stl27lEncodeReport &report, std::string &refusal);

enum class Stl27lPacingMode
{
    Burst,  ///< Synchronous immediate delivery on caller thread (zero worker thread, zero sleep)
    Paced,  ///< Dedicated worker thread paces packets across the revolution period without holding mutexes
};

struct Stl27lPacerConfig
{
    Stl27lPacingMode mode                  = Stl27lPacingMode::Burst;
    std::size_t      max_queued_scans      = 2u;        ///< Bounded queue cap; drops oldest scan on overflow
    double           pacing_time_scale     = 1.0;       ///< Scales intra-revolution spacing (> 0, e.g. 1.0 real-time)
    int64_t          max_revolution_span_ns = 500000000LL;  ///< Upper clamp on paced revolution duration (500 ms)
};

struct Stl27lPacerStats
{
    uint64_t scans_enqueued         = 0;
    uint64_t scans_dropped_overflow = 0;
    uint64_t scans_completed        = 0;
    uint64_t packets_written        = 0;
    uint64_t bytes_written          = 0;
    uint64_t short_writes           = 0;
    int64_t  last_delivery_span_ns  = 0;
};

class Stl27lPacketPacer
{
public:
    /// Sink invoked per 47-byte packet; returns number of bytes accepted (matching POSIX write / PTY endpoint).
    using PacketSink = std::function<std::size_t(const uint8_t *bytes, std::size_t size)>;

    Stl27lPacketPacer(Stl27lPacerConfig cfg, PacketSink sink);
    ~Stl27lPacketPacer();

    Stl27lPacketPacer(const Stl27lPacketPacer &)            = delete;
    Stl27lPacketPacer &operator=(const Stl27lPacketPacer &) = delete;

    /// Starts the pacing worker thread (no-op in Burst mode). Idempotent.
    void start();

    /// Signals stop, wakes any sleeping worker immediately, and joins thread. Idempotent.
    void stop();

    /// Drops any queued or in-flight revolution packets cleanly (for reset/restart).
    void clear();

    /// Pauses or resumes packet emission in Paced mode without losing thread responsiveness to stop().
    void setPaused(bool paused);

    /// Encodes a GZ_LIDAR_SCAN and enqueues/writes its 47-byte STL-27L packets.
    bool enqueueScan(const LidarScanMsg &scan, int64_t last_beam_mono_ns, Stl27lEncodeReport &report,
                     std::string &refusal);

    /// Enqueues pre-encoded packets (or delivers synchronously in Burst mode).
    bool enqueuePackets(std::vector<Stl27lPacket> packets);

    Stl27lPacingMode mode() const { return cfg_.mode; }
    bool             isRunning() const { return running_.load(std::memory_order_acquire); }
    Stl27lPacerStats stats() const;

private:
    struct QueuedScan
    {
        std::vector<Stl27lPacket> packets;
    };

    void workerLoop();
    void deliverBurst(const std::vector<Stl27lPacket> &packets);

    Stl27lPacerConfig       cfg_{};
    PacketSink              sink_;
    std::atomic<bool>       running_{false};
    mutable std::mutex      mutex_;
    std::condition_variable cv_;
    bool                    stop_requested_ = false;
    bool                    paused_         = false;
    uint64_t                clear_epoch_    = 0u;
    std::deque<QueuedScan>  queue_;
    Stl27lPacerStats        stats_{};
    std::thread             worker_;
};

}  // namespace gazebo_sim_link
