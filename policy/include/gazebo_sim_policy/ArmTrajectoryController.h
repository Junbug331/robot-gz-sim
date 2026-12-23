#pragma once

// Pure C++17 synchronized trapezoidal joint-space trajectory controller and wire freshness policy
// for Gzs1ArmPlugin (ROS-free and Gazebo-free so host and container ctest share one implementation).

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace gazebo_sim
{

inline constexpr uint32_t kPluginArmStatusReady          = 1u << 0;
inline constexpr uint32_t kPluginArmStatusEnabled        = 1u << 1;
inline constexpr uint32_t kPluginArmStatusMoving         = 1u << 2;
inline constexpr uint32_t kPluginArmStatusFault          = 1u << 3;
inline constexpr uint32_t kPluginArmStatusManualMode     = 1u << 4;
inline constexpr uint32_t kPluginArmStatusEStop          = 1u << 5;
inline constexpr uint32_t kPluginArmStatusProtectiveStop = 1u << 6;

inline constexpr uint32_t kPluginArmCmdEnable        = 1u;
inline constexpr uint32_t kPluginArmCmdDisable       = 2u;
inline constexpr uint32_t kPluginArmCmdStop          = 3u;
inline constexpr uint32_t kPluginArmCmdMoveJoints    = 4u;
inline constexpr uint32_t kPluginArmCmdClearFault    = 5u;
inline constexpr uint32_t kPluginArmCmdSpeedOverride = 6u;
inline constexpr uint32_t kPluginArmCmdSetMode       = 7u;

inline constexpr int64_t kArmCmdMaxAheadNs = 50000000LL;   ///< 50 ms design choice
inline constexpr int64_t kArmCmdMaxStaleNs = 500000000LL;  ///< 500 ms design choice

inline bool checkArmCmdFreshness(int64_t stamp_mono_ns, int64_t now_mono_ns, std::string &why)
{
    if (stamp_mono_ns <= 0)
    {
        why = "non-positive stamp_mono_ns=" + std::to_string(stamp_mono_ns);
        return false;
    }
    const int64_t age_ns = now_mono_ns - stamp_mono_ns;
    if (age_ns < -kArmCmdMaxAheadNs)
    {
        why = "arm command stamp leads host clock by " + std::to_string((-age_ns) / 1000000LL) + " ms (> 50 ms)";
        return false;
    }
    if (age_ns > kArmCmdMaxStaleNs)
    {
        why = "stale arm command age=" + std::to_string(age_ns / 1000000LL) + " ms (> 500 ms)";
        return false;
    }
    return true;
}

struct ArmControllerConfig
{
    std::vector<double> init_pos_rad;
    std::vector<double> min_rad;
    std::vector<double> max_rad;
    std::vector<double> max_vel_rad_s;
    std::vector<double> max_accel_rad_s2;
    double              kp                         = 25.0;   ///< [1/s]
    double              moving_vel_eps             = 0.01;   ///< [rad/s]
    double              settling_pos_eps_rad       = 0.005;  ///< [rad] (~0.29 deg; keeps MOVING high until settled)
    double              max_following_error_rad    = 0.20;   ///< [rad] (~11.5 deg; 0 disables protective collision stop)
    double              following_error_debounce_s = 0.05;   ///< [s] sustained tracking error before protective stop
    double              overtravel_rad             = 0.0;    ///< [rad] allowed resting overtravel past [min_rad, max_rad] (e.g. 6 deg on SO-ARM101)
};

class ArmTrajectoryController
{
public:
    void configure(const ArmControllerConfig &cfg)
    {
        cfg_ = cfg;
        const std::size_t n = cfg_.init_pos_rad.size();
        q_ref_              = cfg_.init_pos_rad;
        q_dot_ref_.assign(n, 0.0);
        q_start_ = q_ref_;
        dq_.assign(n, 0.0);
        enabled_            = false;
        fault_              = false;
        manual_mode_        = false;
        e_stop_             = false;
        protective_stop_    = false;
        moving_to_goal_     = false;
        braking_            = false;
        has_pending_goal_   = false;
        last_moving_        = false;
        brake_scale_        = 2.0;
        override_           = 1.0;
        speed_fraction_     = 1.0;
        s_                  = 1.0;
        s_dot_              = 0.0;
        v_s_base_           = 0.0;
        a_s_                = 0.0;
        following_err_time_ = 0.0;
    }

    void resetToInit() { configure(cfg_); }

    void setEmergencyStop(bool active, const std::vector<double> &q_meas = {})
    {
        e_stop_ = active;
        if (active)
        {
            enabled_            = false;
            has_pending_goal_   = false;
            following_err_time_ = 0.0;
            beginBrake(2.0, q_meas);
        }
    }

    bool applyCommand(uint32_t kind, double scalar, const std::vector<double> &target_rad,
                      const std::vector<double> &q_meas, std::string &why)
    {
        const std::size_t n = cfg_.init_pos_rad.size();
        if (n == 0u || q_meas.size() != n)
        {
            why = "controller not configured or joint measurement size mismatch";
            return false;
        }
        switch (kind)
        {
        case kPluginArmCmdEnable:
            if (e_stop_)
            {
                why = "cannot enable while emergency stop is active";
                return false;
            }
            if (protective_stop_)
            {
                why = "cannot enable while protective stop is active (clear fault first)";
                return false;
            }
            if (fault_)
            {
                why = "cannot enable while fault is latched";
                return false;
            }
            if (!enabled_)
            {
                const double over = std::max(0.0, cfg_.overtravel_rad);
                if (over > 0.0)
                {
                    for (std::size_t i = 0; i < n; ++i)
                    {
                        if (!std::isfinite(q_meas[i]) || q_meas[i] < cfg_.min_rad[i] - over - 1e-6 ||
                            q_meas[i] > cfg_.max_rad[i] + over + 1e-6)
                        {
                            why = "joint " + std::to_string(i) + " rests outside overtravel limits";
                            return false;
                        }
                    }
                }
                enabled_            = true;
                moving_to_goal_     = false;
                braking_            = false;
                has_pending_goal_   = false;
                following_err_time_ = 0.0;
                snapRefToMeasured(q_meas);
                q_dot_ref_.assign(n, 0.0);
                s_     = 1.0;
                s_dot_ = 0.0;
            }
            return true;

        case kPluginArmCmdDisable:
            enabled_            = false;
            has_pending_goal_   = false;
            following_err_time_ = 0.0;
            beginBrake(2.0, q_meas);
            return true;

        case kPluginArmCmdStop:
            has_pending_goal_   = false;
            following_err_time_ = 0.0;
            beginBrake(2.0, q_meas);
            return true;

        case kPluginArmCmdClearFault:
            if (e_stop_)
            {
                why = "cannot clear fault while emergency stop is active";
                return false;
            }
            fault_              = false;
            protective_stop_    = false;
            following_err_time_ = 0.0;
            if (!moving_to_goal_ && !braking_)
            {
                snapRefToMeasured(q_meas);
                q_dot_ref_.assign(n, 0.0);
            }
            return true;

        case kPluginArmCmdSpeedOverride:
            if (!std::isfinite(scalar) || scalar <= 0.0 || scalar > 1.0)
            {
                why = "speed override outside (0, 1]";
                return false;
            }
            override_ = scalar;
            return true;

        case kPluginArmCmdSetMode:
            if (!std::isfinite(scalar) || (scalar != 0.0 && scalar != 1.0))
            {
                why = "operating mode scalar must be 0.0 (automatic) or 1.0 (manual)";
                return false;
            }
            if (moving_to_goal_ || braking_)
            {
                why = "cannot switch operating mode while arm is moving";
                return false;
            }
            manual_mode_ = (scalar >= 0.5);
            return true;

        case kPluginArmCmdMoveJoints:
        {
            if (e_stop_)
            {
                why = "emergency stop is active";
                return false;
            }
            if (protective_stop_)
            {
                why = "protective stop is active (clear fault first)";
                return false;
            }
            if (!enabled_)
            {
                why = "arm is disabled";
                return false;
            }
            if (fault_)
            {
                why = "arm fault is latched";
                return false;
            }
            if (target_rad.size() != n)
            {
                why = "target joint count mismatch";
                return false;
            }
            if (!std::isfinite(scalar) || scalar <= 0.0 || scalar > 1.0)
            {
                why = "speed fraction outside (0, 1]";
                return false;
            }
            // Closed interval [min_rad, max_rad] when inside limits (exact limit accepted, limit + 1e-6
            // latches FAULT). When overtravel_rad > 0 and a joint already rests within overtravel_rad
            // past its soft limit, it may hold there or move back inward, never further outward.
            const double over = std::max(0.0, cfg_.overtravel_rad);
            for (std::size_t i = 0; i < n; ++i)
            {
                double low_ok  = cfg_.min_rad[i];
                double high_ok = cfg_.max_rad[i];
                if (over > 0.0)
                {
                    const double min_ext = cfg_.min_rad[i] - over;
                    const double max_ext = cfg_.max_rad[i] + over;
                    const double at_lo   = std::min(q_meas[i], q_ref_[i]);
                    const double at_hi   = std::max(q_meas[i], q_ref_[i]);
                    if (at_lo < cfg_.min_rad[i] && at_lo >= min_ext - 1e-6)
                        low_ok = std::max(min_ext, at_lo) - 1e-6;
                    if (at_hi > cfg_.max_rad[i] && at_hi <= max_ext + 1e-6)
                        high_ok = std::min(max_ext, at_hi) + 1e-6;
                }
                if (!std::isfinite(target_rad[i]) || target_rad[i] < low_ok || target_rad[i] > high_ok)
                {
                    fault_              = true;
                    has_pending_goal_   = false;
                    following_err_time_ = 0.0;
                    beginBrake(2.0, q_meas);
                    why = "joint " + std::to_string(i) + " target out of limits (fault latched)";
                    return false;
                }
            }

            double max_cur_vel = 0.0;
            for (double v : q_dot_ref_) max_cur_vel = std::max(max_cur_vel, std::abs(v));
            if (max_cur_vel <= 1e-9)
            {
                has_pending_goal_ = false;
                startSegment(target_rad, scalar, 0.0);
                return true;
            }

            // Re-target while moving: carry current path velocity forward when collinear in the
            // same direction and within the braking envelope; otherwise smoothly brake at a_max
            // to zero velocity before launching the new segment (never step q_dot_ref to 0).
            std::vector<double> dq_new(n, 0.0);
            double              dq_norm2  = 0.0;
            double              dot_vq    = 0.0;
            double              t_acc_max = 0.0;
            for (std::size_t i = 0; i < n; ++i)
            {
                dq_new[i] = target_rad[i] - q_ref_[i];
                dq_norm2 += dq_new[i] * dq_new[i];
                dot_vq += q_dot_ref_[i] * dq_new[i];
                if (cfg_.max_accel_rad_s2[i] > 0.0)
                    t_acc_max = std::max(t_acc_max, std::abs(dq_new[i]) / cfg_.max_accel_rad_s2[i]);
            }
            if (dq_norm2 > 1e-18 && t_acc_max > 1e-9)
            {
                const double s_dot_proj = dot_vq / dq_norm2;
                double       max_perp   = 0.0;
                for (std::size_t i = 0; i < n; ++i)
                    max_perp = std::max(max_perp, std::abs(q_dot_ref_[i] - dq_new[i] * s_dot_proj));
                const double a_s_new   = 1.0 / t_acc_max;
                const double max_sd_ok = std::sqrt(2.0 * a_s_new);
                if (s_dot_proj >= 0.0 && max_perp <= 1e-6 && s_dot_proj <= max_sd_ok * 0.99)
                {
                    has_pending_goal_ = false;
                    startSegment(target_rad, scalar, s_dot_proj);
                    return true;
                }
            }
            pending_target_rad_     = target_rad;
            pending_speed_fraction_ = scalar;
            has_pending_goal_       = true;
            beginBrake(1.0, q_meas);
            return true;
        }

        default:
            why = "unknown arm command kind=" + std::to_string(kind);
            return false;
        }
    }

    void step(double dt_s, const std::vector<double> &q_meas, const std::vector<double> &q_vel_meas,
              std::vector<double> &v_cmd_out)
    {
        const std::size_t n = cfg_.init_pos_rad.size();
        v_cmd_out.assign(n, 0.0);
        if (n == 0u || dt_s <= 0.0 || q_meas.size() != n) return;

        const bool motion_allowed = enabled_ && !fault_ && !e_stop_ && !protective_stop_;

        if (braking_)
        {
            bool any_moving = false;
            for (std::size_t i = 0; i < n; ++i)
            {
                const double dv = brake_scale_ * cfg_.max_accel_rad_s2[i] * dt_s;
                if (std::abs(q_dot_ref_[i]) <= dv)
                {
                    q_dot_ref_[i] = 0.0;
                }
                else
                {
                    q_dot_ref_[i] += (q_dot_ref_[i] > 0.0 ? -dv : dv);
                    any_moving = true;
                }
                const double over = std::max(0.0, cfg_.overtravel_rad);
                q_ref_[i] =
                    std::clamp(q_ref_[i] + q_dot_ref_[i] * dt_s, cfg_.min_rad[i] - over, cfg_.max_rad[i] + over);
            }
            if (!any_moving)
            {
                braking_ = false;
                if (has_pending_goal_ && motion_allowed)
                {
                    has_pending_goal_ = false;
                    startSegment(pending_target_rad_, pending_speed_fraction_, 0.0);
                }
                else
                {
                    // Hold where the joint actually came to rest (no residual creep after stop/disable/fault).
                    snapRefToMeasured(q_meas);
                }
            }
        }
        else if (moving_to_goal_)
        {
            const double rem     = std::max(0.0, 1.0 - s_);
            const double ds_step = a_s_ * dt_s;
            const double v_s_cap = v_s_base_ * override_;
            // Discrete-time braking curve for Euler integration s_{k+1} = s_k + s_dot_{k+1} * dt
            // so s_dot reaches 0 at s = 1 without exceeding acceleration a_s on the final step.
            const double disc    = 1.0 + (ds_step > 0.0 ? (8.0 * rem / (ds_step * dt_s)) : 0.0);
            const double v_brake = 0.5 * ds_step * (std::sqrt(disc) - 1.0);
            const double v_des   = std::min(v_s_cap, v_brake);
            const double next_sd = std::max(0.0, s_dot_ + std::clamp(v_des - s_dot_, -ds_step, ds_step));

            if (rem <= next_sd * dt_s && s_dot_ <= ds_step + 1e-12)
            {
                s_              = 1.0;
                s_dot_          = 0.0;
                moving_to_goal_ = false;
            }
            else
            {
                s_dot_ = next_sd;
                s_     = std::min(1.0, s_ + s_dot_ * dt_s);
            }
            for (std::size_t i = 0; i < n; ++i)
            {
                q_ref_[i]     = q_start_[i] + dq_[i] * s_;
                q_dot_ref_[i] = dq_[i] * s_dot_;
            }
        }
        else
        {
            for (std::size_t i = 0; i < n; ++i) q_dot_ref_[i] = 0.0;
        }

        // Sustained following-error collision / obstruction guard: halts immediately and latches protective stop.
        if (motion_allowed && cfg_.max_following_error_rad > 0.0)
        {
            double max_err = 0.0;
            for (std::size_t i = 0; i < n; ++i) max_err = std::max(max_err, std::abs(q_ref_[i] - q_meas[i]));
            if (max_err > cfg_.max_following_error_rad)
            {
                following_err_time_ += dt_s;
                if (following_err_time_ >= cfg_.following_error_debounce_s)
                {
                    protective_stop_  = true;
                    moving_to_goal_   = false;
                    braking_          = false;
                    has_pending_goal_ = false;
                    s_                = 1.0;
                    s_dot_            = 0.0;
                    snapRefToMeasured(q_meas);
                    q_dot_ref_.assign(n, 0.0);
                }
            }
            else
            {
                following_err_time_ = 0.0;
            }
        }
        else
        {
            following_err_time_ = 0.0;
        }

        for (std::size_t i = 0; i < n; ++i)
        {
            const double err = q_ref_[i] - q_meas[i];
            const double raw = q_dot_ref_[i] + cfg_.kp * err;
            v_cmd_out[i]     = std::clamp(raw, -cfg_.max_vel_rad_s[i], cfg_.max_vel_rad_s[i]);
        }

        last_moving_ = moving_to_goal_ || braking_;
        if (!last_moving_ && enabled_ && !fault_ && !e_stop_ && !protective_stop_)
        {
            for (std::size_t i = 0; i < n; ++i)
            {
                const bool vel_active = q_vel_meas.size() == n && std::abs(q_vel_meas[i]) > cfg_.moving_vel_eps;
                const bool pos_settling =
                    cfg_.settling_pos_eps_rad > 0.0 && std::abs(q_ref_[i] - q_meas[i]) > cfg_.settling_pos_eps_rad;
                if (vel_active || pos_settling)
                {
                    last_moving_ = true;
                    break;
                }
            }
        }
    }

    uint32_t statusBits() const
    {
        uint32_t bits = kPluginArmStatusReady;
        if (enabled_) bits |= kPluginArmStatusEnabled;
        if (last_moving_) bits |= kPluginArmStatusMoving;
        if (fault_) bits |= kPluginArmStatusFault;
        if (manual_mode_) bits |= kPluginArmStatusManualMode;
        if (e_stop_) bits |= kPluginArmStatusEStop;
        if (protective_stop_) bits |= kPluginArmStatusProtectiveStop;
        return bits;
    }

    bool                       enabled() const { return enabled_; }
    bool                       fault() const { return fault_; }
    bool                       manualMode() const { return manual_mode_; }
    bool                       eStop() const { return e_stop_; }
    bool                       protectiveStop() const { return protective_stop_; }
    bool                       moving() const { return last_moving_; }
    bool                       braking() const { return braking_; }
    const std::vector<double> &qRef() const { return q_ref_; }
    const std::vector<double> &qDotRef() const { return q_dot_ref_; }

private:
    void snapRefToMeasured(const std::vector<double> &q_meas)
    {
        const std::size_t n = cfg_.init_pos_rad.size();
        if (q_meas.size() != n) return;
        const double over = std::max(0.0, cfg_.overtravel_rad);
        for (std::size_t i = 0; i < n; ++i)
        {
            if (std::isfinite(q_meas[i]))
                q_ref_[i] = std::clamp(q_meas[i], cfg_.min_rad[i] - over, cfg_.max_rad[i] + over);
        }
    }

    void startSegment(const std::vector<double> &target_rad, double scalar, double init_s_dot)
    {
        const std::size_t n = cfg_.init_pos_rad.size();
        q_start_            = q_ref_;
        dq_.resize(n);
        double t_vel_max = 0.0;
        double t_acc_max = 0.0;
        for (std::size_t i = 0; i < n; ++i)
        {
            dq_[i]            = target_rad[i] - q_start_[i];
            const double dist = std::abs(dq_[i]);
            if (cfg_.max_vel_rad_s[i] > 0.0)
                t_vel_max = std::max(t_vel_max, dist / (scalar * cfg_.max_vel_rad_s[i]));
            if (cfg_.max_accel_rad_s2[i] > 0.0)
                t_acc_max = std::max(t_acc_max, dist / cfg_.max_accel_rad_s2[i]);
        }
        if (t_vel_max <= 1e-9 || t_acc_max <= 1e-9)
        {
            q_ref_ = target_rad;
            q_dot_ref_.assign(n, 0.0);
            moving_to_goal_ = false;
            braking_        = false;
            s_              = 1.0;
            s_dot_          = 0.0;
            return;
        }
        speed_fraction_ = scalar;
        v_s_base_       = 1.0 / t_vel_max;
        a_s_            = 1.0 / t_acc_max;
        s_              = 0.0;
        s_dot_          = std::max(0.0, init_s_dot);
        moving_to_goal_ = true;
        braking_        = false;
    }

    void beginBrake(double scale, const std::vector<double> &q_meas)
    {
        moving_to_goal_ = false;
        brake_scale_    = scale;
        bool has_vel    = false;
        for (double v : q_dot_ref_)
        {
            if (std::abs(v) > 1e-9) has_vel = true;
        }
        braking_ = has_vel;
        s_       = 1.0;
        s_dot_   = 0.0;
        if (!braking_)
        {
            q_dot_ref_.assign(cfg_.init_pos_rad.size(), 0.0);
            if (has_pending_goal_ && enabled_ && !fault_ && !e_stop_ && !protective_stop_)
            {
                has_pending_goal_ = false;
                startSegment(pending_target_rad_, pending_speed_fraction_, 0.0);
            }
            else
            {
                snapRefToMeasured(q_meas);
            }
        }
    }

    ArmControllerConfig cfg_;
    std::vector<double> q_ref_;
    std::vector<double> q_dot_ref_;
    std::vector<double> q_start_;
    std::vector<double> dq_;
    std::vector<double> pending_target_rad_;
    bool                enabled_                = false;
    bool                fault_                  = false;
    bool                manual_mode_            = false;
    bool                e_stop_                 = false;
    bool                protective_stop_        = false;
    bool                moving_to_goal_         = false;
    bool                braking_                = false;
    bool                has_pending_goal_       = false;
    bool                last_moving_            = false;
    double              brake_scale_            = 2.0;
    double              pending_speed_fraction_ = 1.0;
    double              override_               = 1.0;
    double              speed_fraction_         = 1.0;
    double              s_                      = 1.0;
    double              s_dot_                  = 0.0;
    double              v_s_base_               = 0.0;
    double              a_s_                    = 0.0;
    double              following_err_time_     = 0.0;
};

}  // namespace gazebo_sim
