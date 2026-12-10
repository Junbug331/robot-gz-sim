#pragma once

// Shared simulator wheel-command safety policy used by Gzs1Codec, GazeboSimLinkBridge,
// and DiffDriveFidelityPlugin.
// Post-watchdog stop bound is derived by computePostWatchdogStopBoundS() from the configured
// wheel speed ceiling, stop ramp, first-order ZOH motor lag, and physics step size.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <sstream>
#include <string>

namespace gazebo_sim
{

inline constexpr uint32_t kMinWatchdogMs         = 50u;
inline constexpr uint32_t kMaxWatchdogMs         = 2000u;
inline constexpr double   kMaxWheelSpeedRadS     = 40.0;  // Global hard ceiling across robots; each robot xacro sets its tighter max_wheel_speed_rad_s.
inline constexpr double   kMaxPhysicsStepS       = 0.1;
inline constexpr int64_t  kMaxFutureStampSkewNs  = 50000000LL;
inline constexpr double   kDefaultStopZeroThresh = 1e-3;

struct WatchdogClampResult
{
    uint32_t effective_ms = 400u;
    uint32_t requested_ms = 0u;
    bool     clamped      = false;
};

struct WireFreshnessResult
{
    bool    fresh  = false;
    int64_t age_ns = 0;
};

inline std::string formatPolicyDouble(double value)
{
    std::ostringstream oss;
    oss << value;
    return oss.str();
}

inline WatchdogClampResult clampWatchdogMs(uint32_t requested_ms, uint32_t default_ms)
{
    const uint32_t safe_default = std::clamp(default_ms, kMinWatchdogMs, kMaxWatchdogMs);
    if (requested_ms == 0u) return {safe_default, 0u, false};
    const uint32_t effective = std::clamp(requested_ms, kMinWatchdogMs, kMaxWatchdogMs);
    return {effective, requested_ms, effective != requested_ms};
}

inline bool isWatchdogLive(bool received, int64_t sim_ns, int64_t last_cmd_sim_ns, uint32_t effective_wd_ms)
{
    if (!received) return false;
    const int64_t age_ns = sim_ns - last_cmd_sim_ns;
    if (age_ns < 0) return false;
    return age_ns <= static_cast<int64_t>(effective_wd_ms) * 1000000LL;
}

inline bool isStepDtOversized(double dt_s)
{
    return !std::isfinite(dt_s) || dt_s > kMaxPhysicsStepS;
}

inline bool validateWheelCmdValues(uint8_t enable_byte, double left_vel_rad_s, double right_vel_rad_s,
                                   double accel_limit_rad_s2, double decel_limit_rad_s2,
                                   double max_wheel_speed_rad_s, std::string &why)
{
    if (enable_byte > 1u)
    {
        why = "enable=" + std::to_string(enable_byte) + " (expected 0 or 1)";
        return false;
    }
    if (!std::isfinite(left_vel_rad_s))
    {
        why = "left_vel_rad_s=" + formatPolicyDouble(left_vel_rad_s) + " (non-finite)";
        return false;
    }
    if (!std::isfinite(right_vel_rad_s))
    {
        why = "right_vel_rad_s=" + formatPolicyDouble(right_vel_rad_s) + " (non-finite)";
        return false;
    }
    if (!std::isfinite(accel_limit_rad_s2))
    {
        why = "accel_limit_rad_s2=" + formatPolicyDouble(accel_limit_rad_s2) + " (non-finite)";
        return false;
    }
    if (!std::isfinite(decel_limit_rad_s2))
    {
        why = "decel_limit_rad_s2=" + formatPolicyDouble(decel_limit_rad_s2) + " (non-finite)";
        return false;
    }
    if (accel_limit_rad_s2 < 0.0)
    {
        why = "accel_limit_rad_s2=" + formatPolicyDouble(accel_limit_rad_s2) + " (negative)";
        return false;
    }
    if (decel_limit_rad_s2 < 0.0)
    {
        why = "decel_limit_rad_s2=" + formatPolicyDouble(decel_limit_rad_s2) + " (negative)";
        return false;
    }
    const double effective_max =
        (std::isfinite(max_wheel_speed_rad_s) && max_wheel_speed_rad_s > 0.0)
            ? std::min(max_wheel_speed_rad_s, kMaxWheelSpeedRadS)
            : kMaxWheelSpeedRadS;
    if (std::abs(left_vel_rad_s) > effective_max)
    {
        why = "left_vel_rad_s=" + formatPolicyDouble(left_vel_rad_s) +
              " exceeds max_wheel_speed_rad_s=" + formatPolicyDouble(effective_max);
        return false;
    }
    if (std::abs(right_vel_rad_s) > effective_max)
    {
        why = "right_vel_rad_s=" + formatPolicyDouble(right_vel_rad_s) +
              " exceeds max_wheel_speed_rad_s=" + formatPolicyDouble(effective_max);
        return false;
    }
    return true;
}

// Analytical upper bound on post-watchdog wheel stop time in simulation seconds.
// Derivation:
//   1. Linear deceleration from max_wheel_speed_rad_s at stop_decel_rad_s2 rounded up to whole
//      physics steps of size step_dt_s:
//        ramp_s = ceil(max_wheel_speed_rad_s / (stop_decel_rad_s2 * step_dt_s)) * step_dt_s.
//   2. With exact ZOH first-order lag alpha = 1 - exp(-step_dt_s / tau_motor_s), the steady
//      tracking lag behind a ramp of slope d is d * step_dt_s / (exp(step_dt_s / tau) - 1) <= d * tau,
//      capped by max_wheel_speed_rad_s. Once the ramped command reaches 0, the applied speed decays
//      by exp(-step_dt_s / tau_motor_s) per step to zero_thresh_rad_s:
//        tail_s = ceil((tau_motor_s * ln(tail_start / zero_thresh_rad_s)) / step_dt_s) * step_dt_s.
inline double computePostWatchdogStopBoundS(double max_wheel_speed_rad_s, double stop_decel_rad_s2,
                                            double tau_motor_s, double step_dt_s,
                                            double zero_thresh_rad_s = kDefaultStopZeroThresh)
{
    if (!std::isfinite(max_wheel_speed_rad_s) || max_wheel_speed_rad_s <= 0.0 ||
        !std::isfinite(stop_decel_rad_s2) || stop_decel_rad_s2 <= 0.0 ||
        !std::isfinite(step_dt_s) || step_dt_s <= 0.0 ||
        !std::isfinite(tau_motor_s) || tau_motor_s < 0.0 ||
        !std::isfinite(zero_thresh_rad_s) || zero_thresh_rad_s <= 0.0)
    {
        return 0.0;
    }
    const double ramp_steps = std::ceil(max_wheel_speed_rad_s / (stop_decel_rad_s2 * step_dt_s));
    const double ramp_s     = ramp_steps * step_dt_s;
    double       tail_s     = 0.0;
    if (tau_motor_s > 0.0)
    {
        const double tail_start = std::min(max_wheel_speed_rad_s, stop_decel_rad_s2 * tau_motor_s);
        if (tail_start > zero_thresh_rad_s)
        {
            const double continuous_tail_s = tau_motor_s * std::log(tail_start / zero_thresh_rad_s);
            tail_s                         = std::ceil(continuous_tail_s / step_dt_s) * step_dt_s;
        }
    }
    return ramp_s + tail_s;
}

inline WireFreshnessResult checkWireCommandFreshness(int64_t stamp_mono_ns, int64_t now_mono_ns,
                                                     uint32_t effective_wd_ms, std::string &why)
{
    if (stamp_mono_ns <= 0)
    {
        why = "stamp_mono_ns=" + std::to_string(stamp_mono_ns) + " (must be > 0)";
        return {false, 0};
    }
    const int64_t age_ns = now_mono_ns - stamp_mono_ns;
    if (age_ns < -kMaxFutureStampSkewNs)
    {
        why = "stamp_mono_ns=" + std::to_string(stamp_mono_ns) + " leads steady clock by " +
              std::to_string((-age_ns) / 1000000LL) + " ms";
        return {false, age_ns};
    }
    const int64_t clamped_age_ns = std::max<int64_t>(0, age_ns);
    const int64_t limit_ns       = static_cast<int64_t>(effective_wd_ms) * 1000000LL;
    if (clamped_age_ns > limit_ns)
    {
        why = "stale wire command age_ms=" + std::to_string(clamped_age_ns / 1000000LL) +
              " exceeds watchdog_ms=" + std::to_string(effective_wd_ms) +
              " (stamp_mono_ns=" + std::to_string(stamp_mono_ns) + ")";
        return {false, clamped_age_ns};
    }
    return {true, clamped_age_ns};
}

// Steady-clock rate limiter for simulator refusal logs (wall clock only, independent of sim time).
class SteadyRateLimiter
{
public:
    using Clock = std::chrono::steady_clock;

    explicit SteadyRateLimiter(Clock::duration interval) : interval_(interval) {}

    [[nodiscard]] bool admit(Clock::time_point now)
    {
        if (admitted_at_ && (now - *admitted_at_) < interval_)
        {
            ++suppressed_count_;
            return false;
        }
        admitted_at_ = now;
        return true;
    }

    [[nodiscard]] bool admit() { return admit(Clock::now()); }

    uint64_t takeSuppressedCount()
    {
        const uint64_t count = suppressed_count_;
        suppressed_count_    = 0u;
        return count;
    }

private:
    Clock::duration                  interval_;
    std::optional<Clock::time_point> admitted_at_;
    uint64_t                         suppressed_count_ = 0u;
};

}  // namespace gazebo_sim
