// Unit tests for Stl27lPacketPacer: 47-byte LDROBOT STL-27L packet framing, CRC8 integrity,
// synchronous Burst backwards compatibility, Paced intra-revolution packet spacing,
// re-entrant sink lock-freedom, queue overflow handling, pause/resume, and prompt shutdown.

#include "gazebo_sim_link/Stl27lPacketPacer.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace gazebo_sim_link
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

LidarScanMsg makeStl27lScan(std::size_t beams, int64_t start_ns, int64_t period_ns)
{
    LidarScanMsg scan{};
    scan.scan_start_ns       = start_ns;
    scan.scan_end_ns         = start_ns + period_ns;
    scan.angle_min_rad       = 0.0f;
    scan.angle_increment_rad = static_cast<float>((2.0 * kPi) / static_cast<double>(beams));
    scan.sweep_direction     = -1;  // CW (STL-27L)
    scan.range_min_m         = 0.03f;
    scan.range_max_m         = 25.0f;
    scan.ranges_m.resize(beams);
    scan.intensities.resize(beams);
    scan.beam_time_offset_us.resize(beams);
    const double dt_us = static_cast<double>(period_ns / 1000LL) / static_cast<double>(beams - 1u);
    for (std::size_t i = 0; i < beams; ++i)
    {
        scan.ranges_m[i]            = 1.25f + 0.001f * static_cast<float>(i % 200u);
        scan.intensities[i]         = static_cast<float>((i * 3u) % 255u);
        scan.beam_time_offset_us[i] = static_cast<int32_t>(std::llround(static_cast<double>(i) * dt_us));
    }
    return scan;
}

TEST(Stl27lPacketPacerTest, EncodesValid47BytePacketsWithCrc8AndRefusesBadGeometry)
{
    // Match real Smart Cart STL-27L (2160 beams @ 10 Hz -> 180 47-byte packets, 100 ms revolution).
    const auto                scan = makeStl27lScan(2160u, 10000000000LL, 100000000LL);
    std::vector<Stl27lPacket> packets;
    Stl27lEncodeReport        report{};
    std::string               refusal;
    ASSERT_TRUE(encodeStl27lPackets(scan, 10100000000LL, packets, report, refusal)) << refusal;
    ASSERT_EQ(packets.size(), 180u);
    EXPECT_EQ(report.packets, 180u);
    EXPECT_EQ(report.beams_encoded, 2160u);
    EXPECT_EQ(report.padded_points, 0u);
    EXPECT_EQ(report.revolution_span_ns, 100000000LL);

    int64_t prev_off = -1;
    for (std::size_t i = 0; i < packets.size(); ++i)
    {
        std::string pkt_refusal;
        ASSERT_TRUE(validateStl27lPacket(packets[i].bytes.data(), packets[i].bytes.size(), pkt_refusal))
            << "packet " << i << ": " << pkt_refusal;
        EXPECT_GE(packets[i].offset_from_scan_start_ns, prev_off);
        prev_off = packets[i].offset_from_scan_start_ns;

        // Flip one byte and verify CRC catches corruption.
        auto corrupt = packets[i].bytes;
        corrupt[10] ^= 0xFFu;
        EXPECT_FALSE(validateStl27lPacket(corrupt.data(), corrupt.size(), pkt_refusal));
    }
    EXPECT_GE(packets.back().offset_from_scan_start_ns - packets.front().offset_from_scan_start_ns, 98000000LL);

    // Non-multiple of 12 (2183 beams as measured on real Smart Cart recordings) pads cleanly to 182 packets.
    const auto real_like = makeStl27lScan(2183u, 20000000000LL, 101090000LL);
    ASSERT_TRUE(encodeStl27lPackets(real_like, 20101090000LL, packets, report, refusal)) << refusal;
    EXPECT_EQ(packets.size(), 182u);
    EXPECT_EQ(report.padded_points, 1u);

    // CCW sweep must be refused for STL-27L.
    auto bad_ccw            = scan;
    bad_ccw.sweep_direction = +1;
    EXPECT_FALSE(encodeStl27lPackets(bad_ccw, 10100000000LL, packets, report, refusal));
    EXPECT_NE(refusal.find("clockwise"), std::string::npos);
}

TEST(Stl27lPacketPacerTest, BurstModeDeliversAllPacketsSynchronouslyWithoutThreads)
{
    const auto scan = makeStl27lScan(2160u, 10000000000LL, 100000000LL);

    std::vector<std::array<uint8_t, kStl27lPacketBytes>> received;
    Stl27lPacerConfig                                    cfg{};
    cfg.mode = Stl27lPacingMode::Burst;
    Stl27lPacketPacer pacer(cfg, [&](const uint8_t *bytes, std::size_t size) -> std::size_t {
        if (size == kStl27lPacketBytes)
        {
            std::array<uint8_t, kStl27lPacketBytes> pkt{};
            std::copy(bytes, bytes + size, pkt.begin());
            received.push_back(pkt);
        }
        return size;
    });

    Stl27lEncodeReport report{};
    std::string        refusal;
    ASSERT_TRUE(pacer.enqueueScan(scan, 10100000000LL, report, refusal)) << refusal;
    EXPECT_EQ(received.size(), 180u);
    const auto st = pacer.stats();
    EXPECT_EQ(st.scans_enqueued, 1u);
    EXPECT_EQ(st.scans_completed, 1u);
    EXPECT_EQ(st.packets_written, 180u);
    EXPECT_EQ(st.bytes_written, 180u * kStl27lPacketBytes);
    EXPECT_EQ(st.short_writes, 0u);
    // Burst delivery completes well under 15 ms (non-paced).
    EXPECT_LT(st.last_delivery_span_ns, 15000000LL);
}

TEST(Stl27lPacketPacerTest, PacedModeSpreadsPacketsAcrossRevolutionWithExactBytesAndCrc)
{
    // Real Smart Cart STL-27L cadence (~101.09 ms / 2183 beams -> 182 packets, ~0.555 ms/pkt).
    const auto                scan = makeStl27lScan(2183u, 10000000000LL, 101090000LL);
    std::vector<Stl27lPacket> expected_packets;
    Stl27lEncodeReport        enc_rep{};
    std::string               refusal;
    ASSERT_TRUE(encodeStl27lPackets(scan, 10101090000LL, expected_packets, enc_rep, refusal)) << refusal;

    std::mutex                                           rx_mtx;
    std::vector<std::array<uint8_t, kStl27lPacketBytes>> rx_bytes;
    std::vector<std::chrono::steady_clock::time_point>   rx_times;

    Stl27lPacerConfig cfg{};
    cfg.mode              = Stl27lPacingMode::Paced;
    cfg.max_queued_scans  = 2u;
    cfg.pacing_time_scale = 1.0;

    Stl27lPacketPacer *pacer_ptr = nullptr;
    Stl27lPacketPacer  pacer(cfg, [&](const uint8_t *bytes, std::size_t size) -> std::size_t {
        // Re-entrant stats() read inside sink proves mutex_ is NOT held during sink invocation.
        if (pacer_ptr) (void)pacer_ptr->stats();
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lk(rx_mtx);
        if (size == kStl27lPacketBytes)
        {
            std::array<uint8_t, kStl27lPacketBytes> pkt{};
            std::copy(bytes, bytes + size, pkt.begin());
            rx_bytes.push_back(pkt);
            rx_times.push_back(now);
        }
        return size;
    });
    pacer_ptr = &pacer;
    pacer.start();

    ASSERT_TRUE(pacer.enqueueScan(scan, 10101090000LL, enc_rep, refusal)) << refusal;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
    while (pacer.stats().scans_completed < 1u && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    pacer.stop();

    ASSERT_EQ(rx_bytes.size(), expected_packets.size());
    for (std::size_t i = 0; i < expected_packets.size(); ++i)
    {
        EXPECT_EQ(rx_bytes[i], expected_packets[i].bytes) << "byte mismatch at packet " << i;
        std::string pkt_why;
        ASSERT_TRUE(validateStl27lPacket(rx_bytes[i].data(), rx_bytes[i].size(), pkt_why)) << pkt_why;
        if (i > 0u) EXPECT_GE(rx_times[i], rx_times[i - 1u]);
    }

    // Delivery span must match ~100 ms revolution rather than collapsing into a < 5 ms burst.
    const double span_ms =
        std::chrono::duration<double, std::milli>(rx_times.back() - rx_times.front()).count();
    EXPECT_GE(span_ms, 85.0);
    EXPECT_LE(span_ms, 220.0);

    // Mid-revolution progress: halfway packet should arrive near ~50 ms (not 0 ms and not 100 ms).
    const double mid_ms =
        std::chrono::duration<double, std::milli>(rx_times[rx_times.size() / 2u] - rx_times.front()).count();
    EXPECT_GE(mid_ms, 30.0);
    EXPECT_LE(mid_ms, span_ms - 25.0);
}

TEST(Stl27lPacketPacerTest, MidRevolutionStopJoinsPromptlyWithoutHangingAndRefusesLateEnqueue)
{
    const auto scan = makeStl27lScan(2160u, 10000000000LL, 250000000LL);  // 250 ms slow revolution

    std::atomic<uint64_t> rx_count{0};
    Stl27lPacerConfig     cfg{};
    cfg.mode             = Stl27lPacingMode::Paced;
    cfg.max_queued_scans = 2u;

    Stl27lPacketPacer pacer(cfg, [&](const uint8_t *, std::size_t size) -> std::size_t {
        rx_count.fetch_add(1, std::memory_order_relaxed);
        return size;
    });
    pacer.start();

    Stl27lEncodeReport rep{};
    std::string        refusal;
    ASSERT_TRUE(pacer.enqueueScan(scan, 10250000000LL, rep, refusal)) << refusal;

    // Wait until a few packets have streamed, then stop mid-revolution.
    const auto wait_start = std::chrono::steady_clock::now();
    while (rx_count.load(std::memory_order_relaxed) < 5u &&
           std::chrono::steady_clock::now() - wait_start < std::chrono::milliseconds(150))
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    const auto stop_t0 = std::chrono::steady_clock::now();
    pacer.stop();
    const double stop_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - stop_t0).count();

    EXPECT_LT(stop_ms, 80.0);
    EXPECT_FALSE(pacer.isRunning());
    EXPECT_LT(rx_count.load(std::memory_order_relaxed), 180u);
    // Late enqueue after stop() is refused cleanly (never respawns worker thread).
    EXPECT_FALSE(pacer.enqueueScan(scan, 10500000000LL, rep, refusal));
}

TEST(Stl27lPacketPacerTest, BoundedQueueDropsOldestScanOnOverflow)
{
    const auto scan = makeStl27lScan(2160u, 10000000000LL, 100000000LL);

    Stl27lPacerConfig cfg{};
    cfg.mode             = Stl27lPacingMode::Paced;
    cfg.max_queued_scans = 2u;

    Stl27lPacketPacer pacer(cfg, [](const uint8_t *, std::size_t size) -> std::size_t { return size; });
    pacer.setPaused(true);
    pacer.start();

    Stl27lEncodeReport rep{};
    std::string        refusal;
    for (int i = 0; i < 5; ++i)
    {
        ASSERT_TRUE(pacer.enqueueScan(scan, 10100000000LL + i * 100000000LL, rep, refusal)) << refusal;
    }

    const auto st = pacer.stats();
    EXPECT_EQ(st.scans_enqueued, 5u);
    EXPECT_EQ(st.scans_dropped_overflow, 3u);
    pacer.clear();
    pacer.stop();
}

TEST(Stl27lPacketPacerTest, PaddedScanWithShiftedLastBeamMonoNsKeepsMonotonicNonJumpingTimestamps)
{
    auto readPacketTimestampMs = [](const Stl27lPacket &pkt) -> uint16_t {
        return static_cast<uint16_t>(static_cast<uint16_t>(pkt.bytes[44]) |
                                     (static_cast<uint16_t>(pkt.bytes[45]) << 8));
    };
    auto wrappedForwardDeltaMs = [](uint16_t prev_ms, uint16_t curr_ms) -> int {
        return (static_cast<int>(curr_ms) - static_cast<int>(prev_ms) + static_cast<int>(kStl27lTimestampWrapMs)) %
               static_cast<int>(kStl27lTimestampWrapMs);
    };

    // 2183 beams -> 182 packets with 1 padded point in final packet; shift last_beam_mono_ns by +490 s from scan_end_ns.
    const int64_t scan_start_ns     = 10000000000LL;
    const int64_t period_ns         = 101090000LL;
    const int64_t last_beam_mono_ns = 500000000000LL;

    for (bool with_offsets : {true, false})
    {
        auto scan = makeStl27lScan(2183u, scan_start_ns, period_ns);
        if (!with_offsets) scan.beam_time_offset_us.clear();

        std::vector<Stl27lPacket> packets;
        Stl27lEncodeReport        report{};
        std::string               refusal;
        ASSERT_TRUE(encodeStl27lPackets(scan, last_beam_mono_ns, packets, report, refusal)) << refusal;
        ASSERT_EQ(packets.size(), 182u);
        ASSERT_EQ(report.padded_points, 1u);

        int total_advance_ms = 0;
        for (std::size_t i = 1u; i < packets.size(); ++i)
        {
            const uint16_t prev_ts = readPacketTimestampMs(packets[i - 1u]);
            const uint16_t curr_ts = readPacketTimestampMs(packets[i]);
            const int      dt_ms   = wrappedForwardDeltaMs(prev_ts, curr_ts);
            EXPECT_GE(dt_ms, 0) << "with_offsets=" << with_offsets << " pkt=" << i;
            EXPECT_LE(dt_ms, 3) << "timestamp domain jump at pkt=" << i << " (prev=" << prev_ts
                                << " curr=" << curr_ts << " with_offsets=" << with_offsets << ")";
            total_advance_ms += dt_ms;
        }
        EXPECT_NEAR(total_advance_ms, 101, 2) << "with_offsets=" << with_offsets;

        const uint16_t expected_end_ts =
            static_cast<uint16_t>((last_beam_mono_ns / 1000000LL) % kStl27lTimestampWrapMs);
        const int end_err = wrappedForwardDeltaMs(expected_end_ts, readPacketTimestampMs(packets.back()));
        EXPECT_LE(end_err, 2) << "final padded packet not anchored to last_beam_mono_ns";
    }
}

}  // namespace
}  // namespace gazebo_sim_link
