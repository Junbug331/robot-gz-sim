#include "gazebo_sim_link/WheelStateClockAndFaultTracker.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace gazebo_sim_link
{

namespace
{

constexpr double kTwoPi = 6.28318530717958647692;

int32_t radToSignedTicks32(double pos_rad, double ticks_per_rev)
{
    const double scaled  = pos_rad * (ticks_per_rev / kTwoPi);
    const int64_t ticks  = std::llround(scaled);
    return static_cast<int32_t>(static_cast<uint32_t>(ticks));
}

}  // namespace

bool WheelFaultMapper::configure(const WheelFaultMapConfig &cfg, std::string &refusal)
{
    if (cfg.forward_wheel_slip)
    {
        if (cfg.slip_mapped_fault_bit == 0u)
        {
            refusal = "forward_wheel_slip requires non-zero slip_mapped_fault_bit";
            return false;
        }
        if ((cfg.slip_mapped_fault_bit & kWheelDiagMask) != 0u)
        {
            refusal = "slip_mapped_fault_bit collides with kWheelDiagMask (0x03)";
            return false;
        }
        if ((cfg.slip_mapped_fault_bit & cfg.reserved_vendor_fault_mask) != 0u)
        {
            refusal = "slip_mapped_fault_bit collides with reserved_vendor_fault_mask";
            return false;
        }
    }
    if (cfg.forward_encoder_dropout)
    {
        if (cfg.encoder_dropout_mapped_fault_bit == 0u)
        {
            refusal = "forward_encoder_dropout requires non-zero encoder_dropout_mapped_fault_bit";
            return false;
        }
        if ((cfg.encoder_dropout_mapped_fault_bit & kWheelDiagMask) != 0u)
        {
            refusal = "encoder_dropout_mapped_fault_bit collides with kWheelDiagMask (0x03)";
            return false;
        }
        if ((cfg.encoder_dropout_mapped_fault_bit & cfg.reserved_vendor_fault_mask) != 0u)
        {
            refusal = "encoder_dropout_mapped_fault_bit collides with reserved_vendor_fault_mask";
            return false;
        }
    }
    if (cfg.forward_wheel_slip && cfg.forward_encoder_dropout &&
        (cfg.slip_mapped_fault_bit & cfg.encoder_dropout_mapped_fault_bit) != 0u)
    {
        refusal = "slip_mapped_fault_bit and encoder_dropout_mapped_fault_bit must be disjoint";
        return false;
    }
    cfg_ = cfg;
    return true;
}

WheelFaultReport WheelFaultMapper::map(uint32_t raw_fault_mask) const
{
    WheelFaultReport out{};
    out.raw_fault_mask         = raw_fault_mask;
    out.native_drive_faults    = raw_fault_mask & ~kWheelDiagMask;
    out.sim_diag_bits          = raw_fault_mask & kWheelDiagMask;
    out.wheel_slip_active      = (out.sim_diag_bits & kWheelDiagSlipBit) != 0u;
    out.encoder_dropout_active = (out.sim_diag_bits & kWheelDiagEncoderDropoutBit) != 0u;
    if (cfg_.forward_wheel_slip && out.wheel_slip_active)
        out.forwarded_diag_faults |= cfg_.slip_mapped_fault_bit;
    if (cfg_.forward_encoder_dropout && out.encoder_dropout_active)
        out.forwarded_diag_faults |= cfg_.encoder_dropout_mapped_fault_bit;
    out.reported_fault_code = out.native_drive_faults | out.forwarded_diag_faults;
    return out;
}

SimClockAnchorTracker::SimClockAnchorTracker(const SimClockAnchorConfig &cfg) : cfg_(cfg)
{
    if (cfg_.max_anchors < 2u) cfg_.max_anchors = 2u;
    if (cfg_.rtf_window_ns <= 0) cfg_.rtf_window_ns = 100000000LL;
    if (cfg_.min_rtf_span_ns <= 0) cfg_.min_rtf_span_ns = 10000000LL;
    if (cfg_.max_extrapolation_ns < 0) cfg_.max_extrapolation_ns = 0;
    if (!std::isfinite(cfg_.min_rtf) || cfg_.min_rtf <= 0.0) cfg_.min_rtf = 0.05;
    if (!std::isfinite(cfg_.max_rtf) || cfg_.max_rtf < cfg_.min_rtf) cfg_.max_rtf = 4.0;
}

void SimClockAnchorTracker::reset()
{
    anchors_.clear();
    has_last_           = false;
    paused_             = false;
    last_mono_ns_       = 0;
    last_sim_ns_        = 0;
    last_mapped_sim_ns_ = 0;
    has_mapped_         = false;
    rtf_est_            = 1.0;
    ++reset_count_;
}

bool SimClockAnchorTracker::ingest(int64_t stamp_mono_ns, int64_t sim_time_ns, bool paused)
{
    if (stamp_mono_ns <= 0 || sim_time_ns < 0) return false;

    if (!has_last_)
    {
        has_last_     = true;
        paused_       = paused;
        last_mono_ns_ = stamp_mono_ns;
        last_sim_ns_  = sim_time_ns;
        anchors_.push_back({stamp_mono_ns, sim_time_ns});
        return true;
    }

    if (stamp_mono_ns <= last_mono_ns_) return false;

    if (sim_time_ns < last_sim_ns_)
    {
        // Backward sim_time_ns indicates a simulator world reset; re-anchor cleanly.
        anchors_.clear();
        ++reset_count_;
        paused_       = paused;
        last_mono_ns_ = stamp_mono_ns;
        last_sim_ns_  = sim_time_ns;
        has_mapped_   = false;
        anchors_.push_back({stamp_mono_ns, sim_time_ns});
        return true;
    }

    if (paused || sim_time_ns == last_sim_ns_)
    {
        paused_       = true;
        last_mono_ns_ = stamp_mono_ns;
        last_sim_ns_  = sim_time_ns;
        // Keep the paused anchor so historical frames before the pause still interpolate cleanly.
        anchors_.push_back({stamp_mono_ns, sim_time_ns});
        while (anchors_.size() > cfg_.max_anchors) anchors_.pop_front();
        return true;
    }

    const bool was_paused = paused_;
    paused_               = false;
    last_mono_ns_         = stamp_mono_ns;
    last_sim_ns_          = sim_time_ns;
    if (was_paused)
    {
        // On resume from pause, anchor fresh slope from the resume point so pause wall time does not drag RTF down.
        anchors_.clear();
    }
    anchors_.push_back({stamp_mono_ns, sim_time_ns});
    while (anchors_.size() > cfg_.max_anchors) anchors_.pop_front();

    // Find oldest anchor within rtf_window_ns to estimate smoothed RTF = d_sim / d_mono.
    const int64_t cutoff = stamp_mono_ns - cfg_.rtf_window_ns;
    std::size_t   ref_i  = 0u;
    while (ref_i + 1u < anchors_.size() && anchors_[ref_i + 1u].mono_ns <= cutoff) ++ref_i;

    const int64_t d_mono = stamp_mono_ns - anchors_[ref_i].mono_ns;
    const int64_t d_sim  = sim_time_ns - anchors_[ref_i].sim_ns;
    if (d_mono >= cfg_.min_rtf_span_ns && d_sim > 0)
    {
        const double raw_rtf = static_cast<double>(d_sim) / static_cast<double>(d_mono);
        if (std::isfinite(raw_rtf))
        {
            const double clamped = std::clamp(raw_rtf, cfg_.min_rtf, cfg_.max_rtf);
            rtf_est_             = (std::abs(clamped - 1.0) <= 1e-9) ? 1.0 : clamped;
        }
    }
    return true;
}

bool SimClockAnchorTracker::ingest(const Decoded<SimClockMsg> &frame)
{
    return ingest(frame.header.stamp_mono_ns, frame.payload.sim_time_ns, frame.payload.paused);
}

std::optional<int64_t> SimClockAnchorTracker::mapMonoToSimNs(int64_t wire_mono_ns)
{
    if (anchors_.empty() || wire_mono_ns <= 0) return std::nullopt;

    int64_t mapped_sim_ns = anchors_.back().sim_ns;
    if (wire_mono_ns >= anchors_.back().mono_ns)
    {
        if (!paused_)
        {
            const int64_t dt_mono = wire_mono_ns - anchors_.back().mono_ns;
            const int64_t dt_sim =
                std::min<int64_t>(cfg_.max_extrapolation_ns,
                                  static_cast<int64_t>(std::llround(static_cast<double>(dt_mono) * rtf_est_)));
            mapped_sim_ns = anchors_.back().sim_ns + std::max<int64_t>(0LL, dt_sim);
        }
    }
    else if (wire_mono_ns <= anchors_.front().mono_ns)
    {
        const int64_t dt_back = anchors_.front().mono_ns - wire_mono_ns;
        const int64_t dt_sim  = static_cast<int64_t>(std::llround(static_cast<double>(dt_back) * rtf_est_));
        mapped_sim_ns         = std::max<int64_t>(0LL, anchors_.front().sim_ns - dt_sim);
    }
    else
    {
        // Piecewise-linear interpolation between bracketing (mono_ns, sim_ns) anchors.
        for (std::size_t i = 1u; i < anchors_.size(); ++i)
        {
            if (wire_mono_ns <= anchors_[i].mono_ns)
            {
                const Anchor &a0     = anchors_[i - 1u];
                const Anchor &a1     = anchors_[i];
                const int64_t d_mono = a1.mono_ns - a0.mono_ns;
                const int64_t d_sim  = a1.sim_ns - a0.sim_ns;
                if (d_mono > 0 && d_sim >= 0)
                {
                    const double frac = static_cast<double>(wire_mono_ns - a0.mono_ns) / static_cast<double>(d_mono);
                    mapped_sim_ns     = a0.sim_ns + static_cast<int64_t>(std::llround(frac * static_cast<double>(d_sim)));
                }
                else
                {
                    mapped_sim_ns = a1.sim_ns;
                }
                break;
            }
        }
    }

    if (has_mapped_ && mapped_sim_ns < last_mapped_sim_ns_) mapped_sim_ns = last_mapped_sim_ns_;
    last_mapped_sim_ns_ = mapped_sim_ns;
    has_mapped_         = true;
    return mapped_sim_ns;
}

bool WheelStateTracker::configure(const WheelStateTrackerConfig &cfg, std::string &refusal)
{
    if (!std::isfinite(cfg.encoder_ticks_per_rev) || cfg.encoder_ticks_per_rev < 0.0)
    {
        refusal = "encoder_ticks_per_rev must be finite and >= 0";
        return false;
    }
    if (!fault_mapper_.configure(cfg.fault_map, refusal)) return false;
    cfg_ = cfg;
    reset();
    return true;
}

void WheelStateTracker::reset()
{
    has_sample_             = false;
    last_seq_               = 0u;
    last_clock_reset_count_ = 0u;
    last_time_ns_           = 0;
    prev_raw_left_rad_      = 0.0;
    prev_raw_right_rad_     = 0.0;
    prev_left_ticks_        = 0;
    prev_right_ticks_       = 0;
    accum_left_rad_         = 0.0;
    accum_right_rad_        = 0.0;
    last_state_             = {};
}

bool WheelStateTracker::update(const Decoded<WheelStateMsg> &frame, SimClockAnchorTracker *clock_tracker,
                               std::optional<int64_t> explicit_sim_time_ns, TrackedWheelState &out,
                               std::string &refusal)
{
    const WheelStateMsg &p = frame.payload;
    if (!std::isfinite(p.left_pos_rad) || !std::isfinite(p.right_pos_rad) || !std::isfinite(p.left_vel_rad_s) ||
        !std::isfinite(p.right_vel_rad_s) || !std::isfinite(p.bus_voltage_v))
    {
        refusal = "GZ_WHEEL_STATE contains non-finite numeric fields";
        return false;
    }
    if (explicit_sim_time_ns.has_value() && *explicit_sim_time_ns < 0)
    {
        refusal = "explicit_sim_time_ns must be >= 0";
        return false;
    }

    const bool world_reset =
        clock_tracker && has_sample_ && (clock_tracker->resetCount() != last_clock_reset_count_);

    int64_t          resolved_time_ns = frame.header.stamp_mono_ns;
    WheelClockSource clock_src        = WheelClockSource::HostMonotonicFallback;
    if (explicit_sim_time_ns.has_value())
    {
        resolved_time_ns = *explicit_sim_time_ns;
        clock_src        = WheelClockSource::ExplicitSimTime;
    }
    else if (clock_tracker && clock_tracker->hasAnchors())
    {
        const auto mapped = clock_tracker->mapMonoToSimNs(frame.header.stamp_mono_ns);
        if (mapped.has_value())
        {
            resolved_time_ns = *mapped;
            clock_src        = WheelClockSource::SimClockAnchor;
        }
    }

    if (has_sample_ && !world_reset && frame.header.seq == last_seq_)
    {
        out               = last_state_;
        out.duplicate_seq = true;
        out.d_left_rad    = 0.0;
        out.d_right_rad   = 0.0;
        out.dt_sim_s      = 0.0;
        return true;
    }

    double  d_left_rad  = 0.0;
    double  d_right_rad = 0.0;
    int64_t dt_ns       = 0LL;

    if (!has_sample_ || world_reset)
    {
        if (cfg_.encoder_ticks_per_rev > 0.0)
        {
            prev_left_ticks_  = radToSignedTicks32(p.left_pos_rad, cfg_.encoder_ticks_per_rev);
            prev_right_ticks_ = radToSignedTicks32(p.right_pos_rad, cfg_.encoder_ticks_per_rev);
            accum_left_rad_   = static_cast<double>(prev_left_ticks_) * (kTwoPi / cfg_.encoder_ticks_per_rev);
            accum_right_rad_  = static_cast<double>(prev_right_ticks_) * (kTwoPi / cfg_.encoder_ticks_per_rev);
        }
        else
        {
            prev_raw_left_rad_  = p.left_pos_rad;
            prev_raw_right_rad_ = p.right_pos_rad;
            accum_left_rad_     = p.left_pos_rad;
            accum_right_rad_    = p.right_pos_rad;
        }
        has_sample_   = true;
        last_time_ns_ = resolved_time_ns;
    }
    else
    {
        if (resolved_time_ns < last_time_ns_)
        {
            // Explicit sim time jumped backward (world reset): re-baseline cleanly.
            if (cfg_.encoder_ticks_per_rev > 0.0)
            {
                prev_left_ticks_  = radToSignedTicks32(p.left_pos_rad, cfg_.encoder_ticks_per_rev);
                prev_right_ticks_ = radToSignedTicks32(p.right_pos_rad, cfg_.encoder_ticks_per_rev);
                accum_left_rad_   = static_cast<double>(prev_left_ticks_) * (kTwoPi / cfg_.encoder_ticks_per_rev);
                accum_right_rad_  = static_cast<double>(prev_right_ticks_) * (kTwoPi / cfg_.encoder_ticks_per_rev);
            }
            else
            {
                prev_raw_left_rad_  = p.left_pos_rad;
                prev_raw_right_rad_ = p.right_pos_rad;
                accum_left_rad_     = p.left_pos_rad;
                accum_right_rad_    = p.right_pos_rad;
            }
            last_time_ns_ = resolved_time_ns;
        }
        else
        {
            dt_ns         = resolved_time_ns - last_time_ns_;
            last_time_ns_ = resolved_time_ns;
            if (cfg_.encoder_ticks_per_rev > 0.0)
            {
                const int32_t cur_l = radToSignedTicks32(p.left_pos_rad, cfg_.encoder_ticks_per_rev);
                const int32_t cur_r = radToSignedTicks32(p.right_pos_rad, cfg_.encoder_ticks_per_rev);
                const int32_t dl_t  = static_cast<int32_t>(static_cast<uint32_t>(cur_l) - static_cast<uint32_t>(prev_left_ticks_));
                const int32_t dr_t  = static_cast<int32_t>(static_cast<uint32_t>(cur_r) - static_cast<uint32_t>(prev_right_ticks_));
                d_left_rad          = static_cast<double>(dl_t) * (kTwoPi / cfg_.encoder_ticks_per_rev);
                d_right_rad         = static_cast<double>(dr_t) * (kTwoPi / cfg_.encoder_ticks_per_rev);
                accum_left_rad_ += d_left_rad;
                accum_right_rad_ += d_right_rad;
                prev_left_ticks_  = cur_l;
                prev_right_ticks_ = cur_r;
            }
            else
            {
                d_left_rad          = p.left_pos_rad - prev_raw_left_rad_;
                d_right_rad         = p.right_pos_rad - prev_raw_right_rad_;
                accum_left_rad_    += d_left_rad;
                accum_right_rad_   += d_right_rad;
                prev_raw_left_rad_  = p.left_pos_rad;
                prev_raw_right_rad_ = p.right_pos_rad;
            }
        }
    }

    last_seq_ = frame.header.seq;
    if (clock_tracker) last_clock_reset_count_ = clock_tracker->resetCount();

    const double dt_sim_s = static_cast<double>(dt_ns) * 1e-9;

    out                          = {};
    out.seq                      = frame.header.seq;
    out.sim_time_ns              = last_time_ns_;
    out.stamp_mono_ns            = frame.header.stamp_mono_ns;
    out.dt_sim_s                 = dt_sim_s;
    out.left_pos_rad             = accum_left_rad_;
    out.right_pos_rad            = accum_right_rad_;
    out.d_left_rad               = d_left_rad;
    out.d_right_rad              = d_right_rad;
    out.left_vel_from_enc_rad_s  = (dt_sim_s > 0.0) ? (d_left_rad / dt_sim_s) : 0.0;
    out.right_vel_from_enc_rad_s = (dt_sim_s > 0.0) ? (d_right_rad / dt_sim_s) : 0.0;
    out.wire_left_vel_rad_s      = p.left_vel_rad_s;
    out.wire_right_vel_rad_s     = p.right_vel_rad_s;
    out.bus_voltage_v            = p.bus_voltage_v;
    out.enabled                  = p.enabled;
    out.duplicate_seq            = false;
    out.clock_source             = clock_src;
    out.faults                   = fault_mapper_.map(p.fault_mask);

    last_state_ = out;
    return true;
}

bool WheelStateTracker::isStale(int64_t current_clock_ns, int64_t stale_threshold_ns) const
{
    if (!has_sample_ || stale_threshold_ns <= 0) return !has_sample_;
    return (current_clock_ns - last_time_ns_) > stale_threshold_ns;
}

}  // namespace gazebo_sim_link
