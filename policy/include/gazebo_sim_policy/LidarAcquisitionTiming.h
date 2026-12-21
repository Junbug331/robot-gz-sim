#pragma once

// Pure-math, ROS-free and Gazebo-free LiDAR acquisition-time tracker and relay validator.
//
// SweptLidarPlugin runs in the same Linux kernel CLOCK_MONOTONIC domain as GazeboSimLinkBridge
// and downstream controllers. Recording an unbroken ring of physics-tick (sim_ns, mono_ns)
// instants directly inside PostUpdate eliminates /clock receipt latency and mid-sweep RTF
// estimation error, yielding a mathematically conservative lower bound on earliest physical beam
// acquisition time (within one physics step) and an unclamped completion instant prior to IPC.

#include "gazebo_sim_policy/SimRateScaler.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace gazebo_sim
{

// Internal "SWPT" packet header flags (uint16_t pad at byte offset 6).
// Optional trailers immediately follow beam_time_offset_us[n] in bit order:
//   bit 0 (kSweptPktFlagHasAcqMonoNs):  16 bytes (int64_t acq_start_mono_ns, int64_t acq_end_mono_ns)
//   bit 1 (kSweptPktFlagHasRangeBiasM):  8 bytes (double applied_range_bias_m, meters, IEEE-754 LE)
inline constexpr uint16_t kSweptPktFlagHasAcqMonoNs  = 1u << 0;
inline constexpr uint16_t kSweptPktFlagHasRangeBiasM = 1u << 1;

// External GZS1 32-byte header flag (uint16_t flags at byte offset 10) for GZ_LIDAR_SCAN:
// set ONLY when scan_start_ns is a verified conservative lower bound on earliest physical beam
// acquisition and scan_end_ns == header.stamp_mono_ns is the unclamped sweep completion instant
// in host CLOCK_MONOTONIC nanoseconds. Cleared (0) on old images, pauses, resets, unbracketed
// sweeps, post-IPC paths, or any clamped/invalid timestamp.
inline constexpr uint16_t kGzs1HeaderFlagAcquisitionTimeValid = 1u << 0;

struct LidarAcquisitionBounds
{
    bool    valid             = false;
    int64_t acq_start_mono_ns = 0;
    int64_t acq_end_mono_ns   = 0;
};

class LidarAcquisitionTracker
{
public:
    static constexpr std::size_t kRingCapacity = 16u;

    void onPauseOrReset(int64_t last_sim_ns = 0)
    {
        ring_count_               = 0u;
        ring_head_                = 0u;
        latched_for_start_sim_ns_ = -1;
        latched_start_mono_ns_    = 0;
        latched_valid_            = false;
        if (last_sim_ns > invalidated_until_start_gt_sim_ns_)
        {
            invalidated_until_start_gt_sim_ns_ = last_sim_ns;
        }
    }

    void resetAll()
    {
        ring_count_                        = 0u;
        ring_head_                         = 0u;
        latched_for_start_sim_ns_          = -1;
        latched_start_mono_ns_             = 0;
        latched_valid_                     = false;
        invalidated_until_start_gt_sim_ns_ = 0;
    }

    void onPhysicsTick(int64_t sim_ns, int64_t tick_mono_ns)
    {
        if (sim_ns <= 0 || tick_mono_ns <= 0)
        {
            onPauseOrReset(ring_count_ > 0u ? newestTick().sim_ns : 0);
            return;
        }
        if (ring_count_ > 0u)
        {
            const TickStamp prev = newestTick();
            if (sim_ns <= prev.sim_ns || tick_mono_ns < prev.mono_ns)
            {
                // World reset, sim-time rewind, duplicate tick, or non-monotonic clock.
                const int64_t prior_sim = sim_ns < prev.sim_ns ? 0 : prev.sim_ns;
                onPauseOrReset(prior_sim);
                if (sim_ns < prev.sim_ns)
                {
                    invalidated_until_start_gt_sim_ns_ = 0;
                }
            }
        }
        pushTick({sim_ns, tick_mono_ns});
    }

    // Latch conservative lower bound for a sweep starting at scan_start_sim_ns as soon as
    // physics time reaches or passes scan_start_sim_ns.
    void armOrLatchSweepStart(int64_t scan_start_sim_ns)
    {
        if (scan_start_sim_ns <= 0 || ring_count_ == 0u) return;
        if (latched_for_start_sim_ns_ == scan_start_sim_ns) return;
        const TickStamp latest = newestTick();
        if (latest.sim_ns < scan_start_sim_ns) return;

        latched_for_start_sim_ns_ = scan_start_sim_ns;
        latched_start_mono_ns_    = 0;
        latched_valid_            = false;

        if (scan_start_sim_ns <= invalidated_until_start_gt_sim_ns_) return;

        // Search backward through unbroken post-pause/reset ticks for latest tick <= scan_start_sim_ns.
        for (std::size_t back = 0u; back < ring_count_; ++back)
        {
            const TickStamp e = tickFromBack(back);
            if (e.sim_ns <= scan_start_sim_ns)
            {
                latched_start_mono_ns_ = e.mono_ns;
                latched_valid_         = (e.mono_ns > 0);
                return;
            }
        }
        // Unbracketed (scan_start_sim_ns precedes oldest tick in unbroken ring): fail closed.
    }

    LidarAcquisitionBounds completeSweep(int64_t scan_start_sim_ns, int64_t scan_end_sim_ns, int64_t tick_mono_ns)
    {
        armOrLatchSweepStart(scan_start_sim_ns);

        LidarAcquisitionBounds out{};
        if (latched_valid_ && latched_for_start_sim_ns_ == scan_start_sim_ns &&
            latched_start_mono_ns_ > 0 && tick_mono_ns >= latched_start_mono_ns_ &&
            scan_start_sim_ns > 0 && scan_end_sim_ns >= scan_start_sim_ns)
        {
            out.valid             = true;
            out.acq_start_mono_ns = latched_start_mono_ns_;
            out.acq_end_mono_ns   = tick_mono_ns;
        }

        // Clear per-sweep latch while keeping the unbroken tick ring so the next revolution's
        // sub-tick scan_start_sim_ns can still bracket cleanly against [prev_tick, curr_tick].
        latched_for_start_sim_ns_ = -1;
        latched_start_mono_ns_    = 0;
        latched_valid_            = false;
        return out;
    }

private:
    struct TickStamp
    {
        int64_t sim_ns  = 0;
        int64_t mono_ns = 0;
    };

    void pushTick(const TickStamp &t)
    {
        const std::size_t idx = (ring_head_ + ring_count_) % kRingCapacity;
        if (ring_count_ < kRingCapacity)
        {
            ring_[idx] = t;
            ++ring_count_;
        }
        else
        {
            ring_[ring_head_] = t;
            ring_head_        = (ring_head_ + 1u) % kRingCapacity;
        }
    }

    TickStamp newestTick() const { return tickFromBack(0u); }

    TickStamp tickFromBack(std::size_t back) const
    {
        const std::size_t offset = ring_count_ - 1u - back;
        return ring_[(ring_head_ + offset) % kRingCapacity];
    }

    std::array<TickStamp, kRingCapacity> ring_{};
    std::size_t                          ring_head_                         = 0u;
    std::size_t                          ring_count_                        = 0u;
    int64_t                              latched_for_start_sim_ns_          = -1;
    int64_t                              latched_start_mono_ns_             = 0;
    bool                                 latched_valid_                     = false;
    int64_t                              invalidated_until_start_gt_sim_ns_ = 0;
};

struct RelayLidarTiming
{
    bool     valid         = false;
    uint16_t header_flags  = 0u;
    int64_t  scan_start_ns = 0;
    int64_t  scan_end_ns   = 0;
    int64_t  stamp_mono_ns = 0;
};

// Pure relay-side validator called BEFORE taking any publish mutex.
// Never clamps a future acquisition timestamp and marks it valid: any out-of-range,
// future, unbracketed, or legacy (no-trailer) packet falls back with header_flags = 0.
inline RelayLidarTiming resolveRelayLidarAcquisitionTiming(bool has_acq_trailer,
                                                           int64_t acq_start_mono_ns,
                                                           int64_t acq_end_mono_ns,
                                                           int64_t recv_mono_ns,
                                                           int64_t sim_start_ns,
                                                           int64_t sim_end_ns,
                                                           double sim_rate,
                                                           int64_t max_age_ns = 5000000000LL)
{
    RelayLidarTiming out{};
    const bool acq_ok = has_acq_trailer && recv_mono_ns > 0 && acq_start_mono_ns > 0 &&
                        acq_end_mono_ns >= acq_start_mono_ns && acq_end_mono_ns <= recv_mono_ns &&
                        (recv_mono_ns - acq_start_mono_ns) <= max_age_ns;
    if (acq_ok)
    {
        out.valid         = true;
        out.header_flags  = kGzs1HeaderFlagAcquisitionTimeValid;
        out.scan_start_ns = acq_start_mono_ns;
        out.scan_end_ns   = acq_end_mono_ns;
        out.stamp_mono_ns = acq_end_mono_ns;
        return out;
    }

    const int64_t sim_dur_ns  = sim_end_ns >= sim_start_ns ? (sim_end_ns - sim_start_ns) : 0;
    const int64_t host_dur_ns = scaleScanDurationNsForHostClock(sim_dur_ns, sim_rate);
    out.valid                 = false;
    out.header_flags          = 0u;
    out.scan_end_ns           = recv_mono_ns;
    out.scan_start_ns         = recv_mono_ns > host_dur_ns ? (recv_mono_ns - host_dur_ns) : 0;
    out.stamp_mono_ns         = recv_mono_ns;
    return out;
}

// Scale per-beam simulated microsecond offsets into [0, floor((acq_end_ns - acq_start_ns)/1000)]
// so beam 0 remains 0 us and beam N-1 never exceeds the floored host acquisition span.
inline void scaleBeamOffsetsUsToAcqSpan(std::vector<int32_t> &offsets_us,
                                        int64_t sim_start_ns,
                                        int64_t sim_end_ns,
                                        int64_t acq_start_mono_ns,
                                        int64_t acq_end_mono_ns)
{
    const int64_t acq_span_ns = acq_end_mono_ns >= acq_start_mono_ns ? (acq_end_mono_ns - acq_start_mono_ns) : 0;
    const int64_t max_us      = acq_span_ns / 1000LL;  // conservative floor
    if (max_us <= 0)
    {
        std::fill(offsets_us.begin(), offsets_us.end(), int32_t{0});
        return;
    }
    const int64_t sim_span_ns = sim_end_ns > sim_start_ns ? (sim_end_ns - sim_start_ns) : 0;
    if (sim_span_ns <= 0)
    {
        for (int32_t &off : offsets_us)
        {
            const int64_t clamped = std::clamp<int64_t>(off, 0LL, max_us);
            off                   = static_cast<int32_t>(clamped);
        }
        return;
    }
    const double scale = static_cast<double>(acq_span_ns) / static_cast<double>(sim_span_ns);
    for (int32_t &off : offsets_us)
    {
        if (off <= 0)
        {
            off = 0;
            continue;
        }
        const int64_t scaled = static_cast<int64_t>(std::llround(static_cast<double>(off) * scale));
        off                  = static_cast<int32_t>(std::clamp<int64_t>(scaled, 0LL, max_us));
    }
}

}  // namespace gazebo_sim
