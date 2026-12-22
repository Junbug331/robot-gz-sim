#pragma once

// Pure-math, zero-allocation fixed-capacity command transport delay line for differential-drive
// motor controllers (models CAN/PDO/USB fieldbus + drive internal command-reception latency).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace gazebo_sim
{

inline constexpr double kMaxMotorCmdDelayS = 0.25;

struct DelayedWheelCommand
{
    bool   active         = false;
    bool   coast          = false;
    double left_vel_rad_s = 0.0;
    double right_vel_rad_s = 0.0;
    double accel_rad_s2   = 0.0;
    double decel_rad_s2   = 0.0;
};

class MotorCommandDelayLine
{
public:
    static constexpr std::size_t kCapacity = 256u;

    void configure(double delay_s)
    {
        if (!std::isfinite(delay_s) || delay_s <= 0.0)
        {
            delay_ns_ = 0;
        }
        else
        {
            const double clamped = std::clamp(delay_s, 0.0, kMaxMotorCmdDelayS);
            delay_ns_            = static_cast<int64_t>(std::llround(clamped * 1e9));
        }
        reset();
    }

    void reset()
    {
        head_        = 0u;
        count_       = 0u;
        has_last_    = false;
        last_sim_ns_ = 0;
        current_     = DelayedWheelCommand{};
    }

    int64_t delayNs() const { return delay_ns_; }
    double  delayS() const { return static_cast<double>(delay_ns_) * 1e-9; }

    // Push the command observed at sim_ns and return the command effective after delay_ns_.
    // Zero-delay mode passes the command straight through in O(1) with zero buffering.
    DelayedWheelCommand step(int64_t sim_ns, const DelayedWheelCommand &in)
    {
        if (delay_ns_ <= 0)
        {
            current_ = in;
            return in;
        }
        if (has_last_ && sim_ns < last_sim_ns_)
        {
            reset();
        }
        has_last_    = true;
        last_sim_ns_ = sim_ns;

        if (count_ == kCapacity)
        {
            // Evict oldest buffered slot without dynamic allocation.
            current_ = ring_[head_].cmd;
            head_    = (head_ + 1u) % kCapacity;
            --count_;
        }
        const std::size_t tail = (head_ + count_) % kCapacity;
        ring_[tail]            = Entry{sim_ns, in};
        ++count_;

        const int64_t release_cutoff = sim_ns - delay_ns_;
        while (count_ > 0u && ring_[head_].sim_ns <= release_cutoff)
        {
            current_ = ring_[head_].cmd;
            head_    = (head_ + 1u) % kCapacity;
            --count_;
        }
        return current_;
    }

private:
    struct Entry
    {
        int64_t             sim_ns = 0;
        DelayedWheelCommand cmd{};
    };

    int64_t                      delay_ns_    = 0;
    std::array<Entry, kCapacity> ring_{};
    std::size_t                  head_        = 0u;
    std::size_t                  count_       = 0u;
    bool                         has_last_    = false;
    int64_t                      last_sim_ns_ = 0;
    DelayedWheelCommand          current_{};
};

}  // namespace gazebo_sim
