#pragma once

// Monotonic sim-clock anchor mapping, cumulative wheel-encoder tracker, and opt-in diagnostic
// fault-bit mapper for GZS1 GZ_WHEEL_STATE + GZ_SIM_CLOCK streams.
// Pure C++17, ROS-free and Gazebo-free; preserves 100% GZS1 v1 wire compatibility.

#include "gazebo_sim_link/GazeboSimLinkExtMessages.h"
#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

namespace gazebo_sim_link
{

inline constexpr uint32_t kWheelDiagSlipBit           = 1u << 0;
inline constexpr uint32_t kWheelDiagEncoderDropoutBit = 1u << 1;
inline constexpr uint32_t kWheelDiagMask              = kWheelDiagSlipBit | kWheelDiagEncoderDropoutBit;

struct WheelFaultMapConfig
{
    bool     forward_wheel_slip               = false;  ///< Default false: keep slip bit isolated in sim_diag_bits
    bool     forward_encoder_dropout          = false;  ///< Default false: keep dropout bit isolated in sim_diag_bits
    uint32_t slip_mapped_fault_bit            = 0u;     ///< Target fault bit when forward_wheel_slip is true
    uint32_t encoder_dropout_mapped_fault_bit = 0u;     ///< Target fault bit when forward_encoder_dropout is true
    uint32_t reserved_vendor_fault_mask       = 0u;     ///< Vendor fault bits that mapped diag bits must never collide with
};

struct WheelFaultReport
{
    uint32_t raw_fault_mask        = 0u;
    uint32_t native_drive_faults   = 0u;
    uint32_t sim_diag_bits         = 0u;
    uint32_t forwarded_diag_faults = 0u;
    uint32_t reported_fault_code   = 0u;
    bool     wheel_slip_active     = false;
    bool     encoder_dropout_active = false;
};

class WheelFaultMapper
{
public:
    WheelFaultMapper() = default;

    /// Validates and applies fault-mapping configuration. Refuses colliding or zero target bits.
    bool configure(const WheelFaultMapConfig &cfg, std::string &refusal);

    const WheelFaultMapConfig &config() const { return cfg_; }

    /// Splits raw GZ_WHEEL_STATE fault_mask into native faults, isolated diag bits, and optional forwarded bits.
    WheelFaultReport map(uint32_t raw_fault_mask) const;

private:
    WheelFaultMapConfig cfg_{};
};

struct SimClockAnchorConfig
{
    std::size_t max_anchors          = 64u;
    int64_t     rtf_window_ns        = 100000000LL;  ///< 100 ms host span for RTF estimation
    int64_t     min_rtf_span_ns      = 10000000LL;   ///< 10 ms minimum host span before updating RTF
    int64_t     max_extrapolation_ns = 100000000LL;  ///< 100 ms cap on forward extrapolation between ticks
    double      min_rtf              = 0.05;
    double      max_rtf              = 4.0;
};

class SimClockAnchorTracker
{
public:
    SimClockAnchorTracker() = default;
    explicit SimClockAnchorTracker(const SimClockAnchorConfig &cfg);

    void reset();

    /// Ingests one (stamp_mono_ns, sim_time_ns, paused) observation from GZ_SIM_CLOCK.
    bool ingest(int64_t stamp_mono_ns, int64_t sim_time_ns, bool paused);
    bool ingest(const Decoded<SimClockMsg> &frame);

    /// Maps a GZS1 host CLOCK_MONOTONIC timestamp onto the monotonic simulator timeline.
    std::optional<int64_t> mapMonoToSimNs(int64_t wire_mono_ns);

    bool     hasAnchors() const { return !anchors_.empty(); }
    bool     paused() const { return paused_; }
    double   estimatedRtf() const { return rtf_est_; }
    int64_t  latestSimNs() const { return last_sim_ns_; }
    uint64_t resetCount() const { return reset_count_; }

private:
    struct Anchor
    {
        int64_t mono_ns = 0;
        int64_t sim_ns  = 0;
    };

    SimClockAnchorConfig cfg_{};
    std::deque<Anchor>   anchors_;
    bool                 has_last_           = false;
    bool                 paused_             = false;
    int64_t              last_mono_ns_       = 0;
    int64_t              last_sim_ns_        = 0;
    int64_t              last_mapped_sim_ns_ = 0;
    bool                 has_mapped_         = false;
    double               rtf_est_            = 1.0;
    uint64_t             reset_count_        = 0u;
};

enum class WheelClockSource
{
    ExplicitSimTime = 0,
    SimClockAnchor,
    HostMonotonicFallback,
};

struct WheelStateTrackerConfig
{
    double              encoder_ticks_per_rev = 0.0;  ///< 0 = exact double pos_rad deltas; > 0 = signed int32 tick wraparound
    WheelFaultMapConfig fault_map{};
};

struct TrackedWheelState
{
    uint32_t         seq                      = 0u;
    int64_t          sim_time_ns              = 0;
    int64_t          stamp_mono_ns            = 0;
    double           dt_sim_s                 = 0.0;
    double           left_pos_rad             = 0.0;
    double           right_pos_rad            = 0.0;
    double           d_left_rad               = 0.0;
    double           d_right_rad              = 0.0;
    double           left_vel_from_enc_rad_s  = 0.0;
    double           right_vel_from_enc_rad_s = 0.0;
    double           wire_left_vel_rad_s      = 0.0;
    double           wire_right_vel_rad_s     = 0.0;
    double           bus_voltage_v            = 0.0;
    bool             enabled                  = false;
    bool             duplicate_seq            = false;
    WheelClockSource clock_source             = WheelClockSource::HostMonotonicFallback;
    WheelFaultReport faults{};
};

class WheelStateTracker
{
public:
    WheelStateTracker() = default;

    bool configure(const WheelStateTrackerConfig &cfg, std::string &refusal);
    void reset();

    /// Updates cumulative wheel encoder state, monotonic sim_time_ns, and mapped faults from one GZ_WHEEL_STATE frame.
    bool update(const Decoded<WheelStateMsg> &frame, SimClockAnchorTracker *clock_tracker,
                std::optional<int64_t> explicit_sim_time_ns, TrackedWheelState &out, std::string &refusal);

    bool                     hasSample() const { return has_sample_; }
    const TrackedWheelState &latest() const { return last_state_; }

    /// Evaluates staleness in the tracker's active clock domain (sim time when SimClock active).
    bool isStale(int64_t current_clock_ns, int64_t stale_threshold_ns) const;

private:
    WheelStateTrackerConfig cfg_{};
    WheelFaultMapper        fault_mapper_{};
    bool                    has_sample_              = false;
    uint32_t                last_seq_                = 0u;
    uint64_t                last_clock_reset_count_  = 0u;
    int64_t                 last_time_ns_            = 0;
    double                  prev_raw_left_rad_       = 0.0;
    double                  prev_raw_right_rad_      = 0.0;
    int32_t                 prev_left_ticks_         = 0;
    int32_t                 prev_right_ticks_        = 0;
    double                  accum_left_rad_          = 0.0;
    double                  accum_right_rad_         = 0.0;
    TrackedWheelState       last_state_{};
};

}  // namespace gazebo_sim_link
