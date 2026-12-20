#pragma once

// Pure C++17 effort-clamped PD gripper controller with symmetric 2-finger mimic support,
// contact-stall OBJECT_GRASPED detection, and wire command freshness policy.
// ROS-free and Gazebo-free so host ctest and Gzs1GripperPlugin share one implementation.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace gazebo_sim
{

inline constexpr uint32_t kPluginGripperStatusReady         = 1u << 0;
inline constexpr uint32_t kPluginGripperStatusEnabled       = 1u << 1;
inline constexpr uint32_t kPluginGripperStatusMoving        = 1u << 2;
inline constexpr uint32_t kPluginGripperStatusFault         = 1u << 3;
inline constexpr uint32_t kPluginGripperStatusObjectGrasped = 1u << 4;
inline constexpr uint32_t kPluginGripperStatusKnownMask =
    kPluginGripperStatusReady | kPluginGripperStatusEnabled | kPluginGripperStatusMoving |
    kPluginGripperStatusFault | kPluginGripperStatusObjectGrasped;

inline constexpr uint32_t kPluginGripperKindPrismaticParallel = 0u;
inline constexpr uint32_t kPluginGripperKindRevoluteJaw       = 1u;

inline constexpr uint32_t kPluginGripperCmdEnable         = 1u;
inline constexpr uint32_t kPluginGripperCmdDisable        = 2u;
inline constexpr uint32_t kPluginGripperCmdStop           = 3u;
inline constexpr uint32_t kPluginGripperCmdMoveNorm       = 4u;
inline constexpr uint32_t kPluginGripperCmdMovePhys       = 5u;
inline constexpr uint32_t kPluginGripperCmdSetEffortLimit = 6u;
inline constexpr uint32_t kPluginGripperCmdClearFault     = 7u;

inline constexpr int64_t kGripperCmdMaxAheadNs = 50000000LL;   ///< 50 ms clock-lead tolerance
inline constexpr int64_t kGripperCmdMaxStaleNs = 500000000LL;  ///< 500 ms staleness guard

inline bool checkGripperCmdFreshness(int64_t stamp_mono_ns, int64_t now_mono_ns, std::string &why)
{
    if (stamp_mono_ns <= 0)
    {
        why = "non-positive gripper stamp_mono_ns=" + std::to_string(stamp_mono_ns);
        return false;
    }
    const int64_t age_ns = now_mono_ns - stamp_mono_ns;
    if (age_ns < -kGripperCmdMaxAheadNs)
    {
        why = "gripper command stamp leads host clock by " + std::to_string((-age_ns) / 1000000LL) + " ms (> 50 ms)";
        return false;
    }
    if (age_ns > kGripperCmdMaxStaleNs)
    {
        why = "stale gripper command age=" + std::to_string(age_ns / 1000000LL) + " ms (> 500 ms)";
        return false;
    }
    return true;
}

struct GripperControllerConfig
{
    uint32_t kind = kPluginGripperKindPrismaticParallel;

    // Joint-space travel [closed, open] for the primary (and symmetric mimic) joint.
    double joint_closed       = -0.010;  ///< [m] or [rad]
    double joint_open         = 0.019;   ///< [m] or [rad]
    double init_joint         = 0.019;   ///< initial joint position (default open)
    bool   has_mimic_joint    = false;   ///< true for symmetric 2-finger parallel grippers
    double mimic_multiplier   = 1.0;     ///< +1.0 when both joints open in the positive axis direction

    // Physical wire span [closed, open] (total jaw span [m] for prismatic, angle [rad] for revolute).
    double min_phys           = 0.020;   ///< [m] or [rad] at position_norm = 0.0
    double max_phys           = 0.078;   ///< [m] or [rad] at position_norm = 1.0

    double max_speed_joint    = 0.05;    ///< [m/s] or [rad/s] per joint
    double max_effort_phys    = 12.0;    ///< [N] or [N*m] per joint
    double kp                 = 1000.0;  ///< [N/m] or [N*m/rad]
    double kd                 = 5.0;     ///< [N*s/m] or [N*m*s/rad]
    double sync_kp            = 250.0;   ///< symmetric centering gain between primary & mimic joints

    double settling_eps_joint = 0.0005;  ///< [m] or [rad]
    double moving_vel_eps     = 0.002;   ///< [m/s] or [rad/s]

    // Contact-stall grasp detection thresholds (joint space).
    double stall_pos_err_joint   = 0.0015;  ///< blocked gap above target [m] or [rad]
    double stall_vel_eps_joint   = 0.005;   ///< near-zero speed while obstructed [m/s] or [rad/s]
    double stall_min_gap_joint   = 0.0015;  ///< clearance above joint_closed to reject empty hard-stop
    double stall_effort_fraction = 0.35;    ///< min fraction of active effort limit during stall
    double stall_debounce_s      = 0.08;    ///< sustained stall duration to latch OBJECT_GRASPED
};

struct GripperStepOutput
{
    double primary_effort = 0.0;
    double mimic_effort   = 0.0;
    double position_norm  = 1.0;
    double position_phys  = 0.0;
    double velocity_phys  = 0.0;
    double effort_phys    = 0.0;
    uint32_t status_bits  = kPluginGripperStatusReady;
};

class GripperForceController
{
public:
    bool configure(const GripperControllerConfig &cfg, std::string &why)
    {
        if (cfg.kind != kPluginGripperKindPrismaticParallel && cfg.kind != kPluginGripperKindRevoluteJaw)
        {
            why = "unsupported gripper kind=" + std::to_string(cfg.kind);
            return false;
        }
        if (!std::isfinite(cfg.joint_closed) || !std::isfinite(cfg.joint_open) ||
            std::abs(cfg.joint_open - cfg.joint_closed) <= 1e-9)
        {
            why = "joint_open must differ from joint_closed";
            return false;
        }
        if (cfg.has_mimic_joint &&
            (!std::isfinite(cfg.mimic_multiplier) || std::abs(cfg.mimic_multiplier) <= 1e-6))
        {
            why = "mimic_multiplier must be finite with |mimic_multiplier| > 1e-6 when has_mimic_joint is true";
            return false;
        }
        if (!std::isfinite(cfg.min_phys) || !std::isfinite(cfg.max_phys) || cfg.max_phys <= cfg.min_phys)
        {
            why = "max_phys must be finite and > min_phys";
            return false;
        }
        if (!std::isfinite(cfg.max_speed_joint) || cfg.max_speed_joint <= 0.0 ||
            !std::isfinite(cfg.max_effort_phys) || cfg.max_effort_phys <= 0.0)
        {
            why = "max_speed_joint and max_effort_phys must be finite and > 0";
            return false;
        }
        if (!std::isfinite(cfg.kp) || cfg.kp <= 0.0 || !std::isfinite(cfg.kd) || cfg.kd < 0.0)
        {
            why = "kp must be > 0 and kd >= 0";
            return false;
        }
        cfg_        = cfg;
        configured_ = true;
        resetToInit();
        return true;
    }

    void resetToInit()
    {
        const double q0          = clampJoint(cfg_.init_joint);
        q_ref_                   = q0;
        q_goal_                  = q0;
        speed_fraction_          = 1.0;
        effort_fraction_         = 1.0;
        enabled_                 = false;
        fault_                   = false;
        moving_                  = false;
        closing_                 = false;
        object_grasped_          = false;
        stall_accum_s_           = 0.0;
        last_effort_phys_        = 0.0;
        last_cmd_stamp_mono_ns_  = 0;
    }

    bool applyCommand(uint32_t kind, double target, double speed_fraction, double effort_fraction,
                      double q_meas, int64_t stamp_mono_ns, std::string &why)
    {
        if (!configured_)
        {
            why = "gripper controller not configured";
            return false;
        }
        if (stamp_mono_ns > 0)
        {
            if (last_cmd_stamp_mono_ns_ > 0 && stamp_mono_ns < last_cmd_stamp_mono_ns_)
            {
                why = "out-of-order gripper command stamp_mono_ns=" + std::to_string(stamp_mono_ns) +
                      " < last=" + std::to_string(last_cmd_stamp_mono_ns_);
                return false;
            }
            last_cmd_stamp_mono_ns_ = stamp_mono_ns;
        }
        if (!std::isfinite(q_meas)) q_meas = q_ref_;

        switch (kind)
        {
        case kPluginGripperCmdEnable:
            if (fault_)
            {
                why = "cannot enable gripper while fault is latched (clear fault first)";
                return false;
            }
            if (!enabled_)
            {
                enabled_        = true;
                q_ref_          = clampJoint(q_meas);
                q_goal_         = q_ref_;
                moving_         = false;
                closing_        = false;
                object_grasped_ = false;
                stall_accum_s_  = 0.0;
            }
            return true;

        case kPluginGripperCmdDisable:
        case kPluginGripperCmdStop:
            // Both STOP and DISABLE immediately zero grasp effort, release latch, and require
            // a fresh ENABLE before accepting subsequent MOVE_NORM / MOVE_PHYS commands.
            enabled_          = false;
            moving_           = false;
            closing_          = false;
            object_grasped_   = false;
            stall_accum_s_    = 0.0;
            last_effort_phys_ = 0.0;
            q_ref_            = clampJoint(q_meas);
            q_goal_           = q_ref_;
            return true;

        case kPluginGripperCmdClearFault:
            fault_            = false;
            moving_           = false;
            closing_          = false;
            object_grasped_   = false;
            stall_accum_s_    = 0.0;
            last_effort_phys_ = 0.0;
            q_ref_            = clampJoint(q_meas);
            q_goal_           = q_ref_;
            return true;

        case kPluginGripperCmdSetEffortLimit:
            if (!std::isfinite(effort_fraction) || effort_fraction <= 0.0 || effort_fraction > 1.0)
            {
                why = "SET_EFFORT_LIMIT effort_fraction outside (0, 1]";
                return false;
            }
            effort_fraction_ = effort_fraction;
            return true;

        case kPluginGripperCmdMoveNorm:
        case kPluginGripperCmdMovePhys:
        {
            if (fault_)
            {
                why = "gripper fault is latched";
                return false;
            }
            if (!enabled_)
            {
                why = "gripper is disabled (send ENABLE first)";
                return false;
            }
            if (!std::isfinite(speed_fraction) || speed_fraction <= 0.0 || speed_fraction > 1.0)
            {
                why = "gripper speed_fraction outside (0, 1]";
                return false;
            }
            if (!std::isfinite(effort_fraction) || effort_fraction <= 0.0 || effort_fraction > 1.0)
            {
                why = "gripper effort_fraction outside (0, 1]";
                return false;
            }
            if (!std::isfinite(target))
            {
                fault_            = true;
                enabled_          = false;
                moving_           = false;
                object_grasped_   = false;
                last_effort_phys_ = 0.0;
                why               = "non-finite gripper target (fault latched)";
                return false;
            }

            double norm = 0.0;
            if (kind == kPluginGripperCmdMoveNorm)
            {
                if (target < -1e-9 || target > 1.0 + 1e-9)
                {
                    fault_            = true;
                    enabled_          = false;
                    moving_           = false;
                    object_grasped_   = false;
                    last_effort_phys_ = 0.0;
                    why               = "MOVE_NORM target outside [0, 1] (fault latched)";
                    return false;
                }
                norm = std::clamp(target, 0.0, 1.0);
            }
            else
            {
                if (target < cfg_.min_phys - 1e-6 || target > cfg_.max_phys + 1e-6)
                {
                    fault_            = true;
                    enabled_          = false;
                    moving_           = false;
                    object_grasped_   = false;
                    last_effort_phys_ = 0.0;
                    why               = "MOVE_PHYS target outside [min_phys, max_phys] (fault latched)";
                    return false;
                }
                norm = std::clamp((target - cfg_.min_phys) / (cfg_.max_phys - cfg_.min_phys), 0.0, 1.0);
            }

            const double new_goal  = normToJoint(norm);
            const double cur_clamped = clampJoint(q_meas);
            const double dir_sign  = (cfg_.joint_open > cfg_.joint_closed) ? 1.0 : -1.0;
            const double delta_open = (new_goal - cur_clamped) * dir_sign;

            q_ref_           = cur_clamped;
            q_goal_          = new_goal;
            speed_fraction_  = speed_fraction;
            effort_fraction_ = effort_fraction;
            closing_         = delta_open < -cfg_.settling_eps_joint;
            if (!closing_)
            {
                object_grasped_ = false;
                stall_accum_s_  = 0.0;
            }
            moving_ = std::abs(q_goal_ - cur_clamped) > cfg_.settling_eps_joint;
            return true;
        }

        default:
            why = "unknown gripper command kind=" + std::to_string(kind);
            return false;
        }
    }

    GripperStepOutput step(double dt_s, double q_primary, double v_primary,
                           double q_mimic = 0.0, double v_mimic = 0.0)
    {
        GripperStepOutput out;
        if (!configured_) return out;

        if (!std::isfinite(q_primary)) q_primary = cfg_.init_joint;
        if (!std::isfinite(v_primary)) v_primary = 0.0;
        if (!std::isfinite(q_mimic)) q_mimic = q_primary * cfg_.mimic_multiplier;
        if (!std::isfinite(v_mimic)) v_mimic = 0.0;

        // Average primary + mimic measurement when symmetric 2-finger mode is active.
        const double q_eff = cfg_.has_mimic_joint
                                 ? 0.5 * (q_primary + q_mimic / cfg_.mimic_multiplier)
                                 : q_primary;
        const double v_eff = cfg_.has_mimic_joint
                                 ? 0.5 * (v_primary + v_mimic / cfg_.mimic_multiplier)
                                 : v_primary;

        if (!enabled_ || fault_ || dt_s <= 0.0)
        {
            out.primary_effort = 0.0;
            out.mimic_effort   = 0.0;
            last_effort_phys_  = 0.0;
            if (!enabled_ || fault_)
            {
                moving_         = false;
                object_grasped_ = false;
                stall_accum_s_  = 0.0;
            }
            fillTelemetry(q_eff, v_eff, 0.0, out);
            return out;
        }

        const double v_max     = speed_fraction_ * cfg_.max_speed_joint;
        const double max_step  = v_max * dt_s;
        const double rem       = q_goal_ - q_ref_;
        double       v_ref     = 0.0;
        if (std::abs(rem) <= max_step)
        {
            q_ref_ = q_goal_;
            v_ref  = 0.0;
        }
        else
        {
            v_ref  = (rem > 0.0) ? v_max : -v_max;
            q_ref_ = clampJoint(q_ref_ + v_ref * dt_s);
        }

        const double eff_limit = effort_fraction_ * cfg_.max_effort_phys;
        const double u_p_raw   = cfg_.kp * (q_ref_ - q_primary) + cfg_.kd * (v_ref - v_primary);

        double u_primary = u_p_raw;
        double u_mimic   = 0.0;
        if (cfg_.has_mimic_joint)
        {
            const double q_m_target = q_ref_ * cfg_.mimic_multiplier;
            const double v_m_target = v_ref * cfg_.mimic_multiplier;
            const double q_m_equiv  = q_mimic / cfg_.mimic_multiplier;
            const double sync_err   = q_primary - q_m_equiv;
            const double sync_u     = cfg_.sync_kp * sync_err;
            u_primary               = u_p_raw - sync_u;
            u_mimic                 = cfg_.kp * (q_m_target - q_mimic) + cfg_.kd * (v_m_target - v_mimic) +
                                      sync_u * cfg_.mimic_multiplier;
            u_mimic                 = std::clamp(u_mimic, -eff_limit, eff_limit);
        }
        u_primary = std::clamp(u_primary, -eff_limit, eff_limit);

        const double dir_sign         = (cfg_.joint_open > cfg_.joint_closed) ? 1.0 : -1.0;
        const double gap_above_closed = (q_eff - cfg_.joint_closed) * dir_sign;
        const double err_blocked      = (q_eff - q_goal_) * dir_sign;
        const double closing_effort   = -u_primary * dir_sign;

        if (closing_)
        {
            const bool obstructed =
                (gap_above_closed > cfg_.stall_min_gap_joint) &&
                (err_blocked > cfg_.stall_pos_err_joint) &&
                (std::abs(v_eff) < cfg_.stall_vel_eps_joint) &&
                (closing_effort >= cfg_.stall_effort_fraction * eff_limit);
            if (obstructed)
            {
                stall_accum_s_ += dt_s;
                if (stall_accum_s_ >= cfg_.stall_debounce_s)
                {
                    object_grasped_ = true;
                }
            }
            else if (gap_above_closed <= cfg_.stall_min_gap_joint || err_blocked <= cfg_.settling_eps_joint)
            {
                // Object slipped out or jaws reached empty closed goal.
                object_grasped_ = false;
                stall_accum_s_  = 0.0;
            }
            else if (!object_grasped_)
            {
                stall_accum_s_ = std::max(0.0, stall_accum_s_ - dt_s);
            }
        }
        else
        {
            object_grasped_ = false;
            stall_accum_s_  = 0.0;
        }

        const bool ramp_active = std::abs(q_goal_ - q_ref_) > 1e-9;
        const bool pos_err     = std::abs(q_goal_ - q_eff) > cfg_.settling_eps_joint;
        const bool vel_active  = std::abs(v_eff) > cfg_.moving_vel_eps;
        moving_                = !object_grasped_ && (ramp_active || pos_err || vel_active);

        out.primary_effort = u_primary;
        out.mimic_effort   = u_mimic;
        const double reported_effort = cfg_.has_mimic_joint ? (0.5 * (std::abs(u_primary) + std::abs(u_mimic)))
                                                            : std::abs(u_primary);
        last_effort_phys_ = reported_effort;
        fillTelemetry(q_eff, v_eff, reported_effort, out);
        return out;
    }

    uint32_t statusBits() const
    {
        uint32_t bits = kPluginGripperStatusReady;
        if (enabled_) bits |= kPluginGripperStatusEnabled;
        if (moving_) bits |= kPluginGripperStatusMoving;
        if (fault_) bits |= kPluginGripperStatusFault;
        if (object_grasped_) bits |= kPluginGripperStatusObjectGrasped;
        return bits;
    }

    const GripperControllerConfig &config() const { return cfg_; }
    bool   enabled() const { return enabled_; }
    bool   fault() const { return fault_; }
    bool   moving() const { return moving_; }
    bool   objectGrasped() const { return object_grasped_; }
    double effortFraction() const { return effort_fraction_; }
    double qGoal() const { return q_goal_; }
    double qRef() const { return q_ref_; }

    double jointToNorm(double q) const
    {
        return std::clamp((q - cfg_.joint_closed) / (cfg_.joint_open - cfg_.joint_closed), 0.0, 1.0);
    }

    double normToJoint(double norm) const
    {
        const double c = std::clamp(norm, 0.0, 1.0);
        return cfg_.joint_closed + c * (cfg_.joint_open - cfg_.joint_closed);
    }

    double jointToPhys(double q) const
    {
        return cfg_.min_phys + jointToNorm(q) * (cfg_.max_phys - cfg_.min_phys);
    }

    double jointVelToPhysVel(double v_joint) const
    {
        return v_joint * (cfg_.max_phys - cfg_.min_phys) / (cfg_.joint_open - cfg_.joint_closed);
    }

private:
    double clampJoint(double q) const
    {
        const double lo = std::min(cfg_.joint_closed, cfg_.joint_open);
        const double hi = std::max(cfg_.joint_closed, cfg_.joint_open);
        return std::clamp(q, lo, hi);
    }

    void fillTelemetry(double q_eff, double v_eff, double eff_phys, GripperStepOutput &out) const
    {
        out.position_norm = jointToNorm(q_eff);
        out.position_phys = jointToPhys(q_eff);
        out.velocity_phys = jointVelToPhysVel(v_eff);
        out.effort_phys   = eff_phys;
        out.status_bits   = statusBits();
    }

    GripperControllerConfig cfg_{};
    bool                    configured_             = false;
    double                  q_ref_                  = 0.0;
    double                  q_goal_                 = 0.0;
    double                  speed_fraction_         = 1.0;
    double                  effort_fraction_        = 1.0;
    bool                    enabled_                = false;
    bool                    fault_                  = false;
    bool                    moving_                 = false;
    bool                    closing_                = false;
    bool                    object_grasped_         = false;
    double                  stall_accum_s_          = 0.0;
    double                  last_effort_phys_       = 0.0;
    int64_t                 last_cmd_stamp_mono_ns_ = 0;
};

}  // namespace gazebo_sim
