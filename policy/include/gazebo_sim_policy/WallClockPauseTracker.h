#pragma once

// Pure C++17 host wall-clock pause detector for simulator bridge streams (ROS-free, Gazebo-free).
// Detects host CPU/scheduler stalls > threshold_s (default 0.10 s) while simulation time is
// actively advancing, ignoring startup before sim_ready and intentional Gazebo pauses/resets.

#include <cmath>
#include <cstdint>

namespace gazebo_sim
{

struct WallClockPauseEvent
{
    bool     detected      = false;
    double   pause_s       = 0.0;
    double   at_sim_s      = 0.0;
    uint64_t count         = 0u;
    double   max_pause_s   = 0.0;
    double   total_pause_s = 0.0;
};

struct WallClockPauseSummary
{
    uint64_t count         = 0u;
    double   max_pause_s   = 0.0;
    double   total_pause_s = 0.0;
};

class WallClockPauseTracker
{
public:
    explicit WallClockPauseTracker(double threshold_s = 0.10) noexcept
        : threshold_s_((std::isfinite(threshold_s) && threshold_s > 0.0) ? threshold_s : 0.10)
    {}

    void reset() noexcept
    {
        armed_         = false;
        last_sim_ns_   = 0;
        last_mono_ns_  = 0;
        count_         = 0u;
        max_pause_s_   = 0.0;
        total_pause_s_ = 0.0;
    }

    WallClockPauseEvent update(int64_t sim_ns, int64_t mono_ns, bool sim_ready) noexcept
    {
        WallClockPauseEvent ev{};
        ev.count         = count_;
        ev.max_pause_s   = max_pause_s_;
        ev.total_pause_s = total_pause_s_;
        if (!sim_ready || sim_ns <= 0 || mono_ns <= 0) return ev;

        if (!armed_)
        {
            armed_        = true;
            last_sim_ns_  = sim_ns;
            last_mono_ns_ = mono_ns;
            return ev;
        }
        if (sim_ns < last_sim_ns_)
        {
            // World reset or clock rewind: re-anchor cleanly without false pause.
            last_sim_ns_  = sim_ns;
            last_mono_ns_ = mono_ns;
            return ev;
        }
        if (sim_ns == last_sim_ns_)
        {
            // Intentional Gazebo pause (sim clock stationary): advance wall anchor only.
            last_mono_ns_ = mono_ns;
            return ev;
        }

        const double wall_dt_s = static_cast<double>(mono_ns - last_mono_ns_) * 1e-9;
        last_sim_ns_           = sim_ns;
        last_mono_ns_          = mono_ns;
        if (std::isfinite(wall_dt_s) && wall_dt_s > threshold_s_)
        {
            ++count_;
            total_pause_s_ += wall_dt_s;
            if (wall_dt_s > max_pause_s_) max_pause_s_ = wall_dt_s;
            ev.detected      = true;
            ev.pause_s       = wall_dt_s;
            ev.at_sim_s      = static_cast<double>(sim_ns) * 1e-9;
            ev.count         = count_;
            ev.max_pause_s   = max_pause_s_;
            ev.total_pause_s = total_pause_s_;
        }
        return ev;
    }

    WallClockPauseSummary summary() const noexcept
    {
        return WallClockPauseSummary{count_, max_pause_s_, total_pause_s_};
    }

    double thresholdSec() const noexcept { return threshold_s_; }

private:
    double   threshold_s_   = 0.10;
    bool     armed_         = false;
    int64_t  last_sim_ns_   = 0;
    int64_t  last_mono_ns_  = 0;
    uint64_t count_         = 0u;
    double   max_pause_s_   = 0.0;
    double   total_pause_s_ = 0.0;
};

}  // namespace gazebo_sim
