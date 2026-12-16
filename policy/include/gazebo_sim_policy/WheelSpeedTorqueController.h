#pragma once

// Pure-math, ROS-free and Gazebo-free PI wheel speed-to-torque controller with conditional
// anti-windup, symmetric torque saturation, and velocity-opposing passive mechanical drag bias.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace gazebo_sim
{

struct WheelTorqueControlConfig
{
    bool   enabled              = false;  // Opt-in; false preserves kinematic JointVelocityCmd mode.
    double kp_nm_per_rad_s      = 4.5;    // Proportional speed gain [N*m / (rad/s)].
    double ki_nm_per_rad        = 14.0;   // Integral speed gain [N*m / rad].
    double max_wheel_torque_nm  = 35.0;   // Symmetric motor torque ceiling per wheel [N*m].
    double drag_bias_left_nm    = 0.0;    // Passive rolling/gearbox resistive drag on left wheel [N*m].
    double drag_bias_right_nm   = 0.0;    // Passive rolling/gearbox resistive drag on right wheel [N*m].
    double drag_vel_ramp_rad_s  = 0.20;   // Smooth sign ramp width around zero speed [rad/s].
    double idle_stop_vel_rad_s  = 0.02;   // Rest speed band for disabled reset and smooth armed bleed [rad/s].
    double standstill_integrator_tau_s = 0.20;  // Smooth armed standstill integrator decay time constant [s] (0 = off).
};

enum class WheelDriveMode : uint8_t
{
    Driven      = 0,  // Active PI wheel-speed tracking (enabled == true).
    ActiveBrake = 1,  // Active PI braking toward target (watchdog expired or fault halted).
    Coast       = 2,  // Disabled-drive freewheel coasting: zero active PI torque, passive drag only.
};

struct WheelTorqueControlOutput
{
    double left_torque_nm  = 0.0;
    double right_torque_nm = 0.0;
    bool   left_saturated  = false;
    bool   right_saturated = false;
};

inline bool validateWheelTorqueControlConfig(const WheelTorqueControlConfig &cfg, std::string &why)
{
    auto finite = [](double v) { return std::isfinite(v); };
    if (!finite(cfg.kp_nm_per_rad_s) || cfg.kp_nm_per_rad_s < 0.0)
    {
        why = "kp_nm_per_rad_s must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.ki_nm_per_rad) || cfg.ki_nm_per_rad < 0.0)
    {
        why = "ki_nm_per_rad must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.max_wheel_torque_nm) || cfg.max_wheel_torque_nm <= 0.0)
    {
        why = "max_wheel_torque_nm must be finite and > 0";
        return false;
    }
    if (!finite(cfg.drag_bias_left_nm) || cfg.drag_bias_left_nm < 0.0)
    {
        why = "drag_bias_left_nm must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.drag_bias_right_nm) || cfg.drag_bias_right_nm < 0.0)
    {
        why = "drag_bias_right_nm must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.drag_vel_ramp_rad_s) || cfg.drag_vel_ramp_rad_s <= 0.0)
    {
        why = "drag_vel_ramp_rad_s must be finite and > 0";
        return false;
    }
    if (!finite(cfg.idle_stop_vel_rad_s) || cfg.idle_stop_vel_rad_s < 0.0)
    {
        why = "idle_stop_vel_rad_s must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.standstill_integrator_tau_s) || cfg.standstill_integrator_tau_s < 0.0)
    {
        why = "standstill_integrator_tau_s must be finite and >= 0";
        return false;
    }
    return true;
}

class WheelSpeedTorqueController
{
public:
    WheelSpeedTorqueController() = default;
    explicit WheelSpeedTorqueController(const WheelTorqueControlConfig &cfg) : cfg_(cfg) {}

    void reset(const WheelTorqueControlConfig &cfg)
    {
        cfg_ = cfg;
        resetState();
    }

    void resetState()
    {
        left_integrator_nm_  = 0.0;
        right_integrator_nm_ = 0.0;
    }

    // Compute one physics step of per-wheel torque commands for Driven, ActiveBrake, or Coast mode.
    WheelTorqueControlOutput step(WheelDriveMode mode, double target_left_rad_s, double target_right_rad_s,
                                  double meas_left_rad_s, double meas_right_rad_s, double dt_s)
    {
        WheelTorqueControlOutput out;
        if (!cfg_.enabled || !std::isfinite(dt_s) || dt_s <= 0.0 ||
            !std::isfinite(cfg_.max_wheel_torque_nm) || cfg_.max_wheel_torque_nm <= 0.0)
        {
            return out;
        }

        out.left_torque_nm = stepAxis(mode, target_left_rad_s, meas_left_rad_s, cfg_.drag_bias_left_nm,
                                      dt_s, left_integrator_nm_, out.left_saturated);
        out.right_torque_nm = stepAxis(mode, target_right_rad_s, meas_right_rad_s, cfg_.drag_bias_right_nm,
                                       dt_s, right_integrator_nm_, out.right_saturated);
        return out;
    }

    // Legacy 2-mode overload: enabled=true -> Driven, enabled=false -> ActiveBrake.
    WheelTorqueControlOutput step(bool enabled, double target_left_rad_s, double target_right_rad_s,
                                  double meas_left_rad_s, double meas_right_rad_s, double dt_s)
    {
        return step(enabled ? WheelDriveMode::Driven : WheelDriveMode::ActiveBrake,
                    target_left_rad_s, target_right_rad_s, meas_left_rad_s, meas_right_rad_s, dt_s);
    }

    double leftIntegratorNm() const { return left_integrator_nm_; }
    double rightIntegratorNm() const { return right_integrator_nm_; }
    const WheelTorqueControlConfig &config() const { return cfg_; }

private:
    double stepAxis(WheelDriveMode mode, double target_vel, double meas_vel, double drag_bias_nm,
                    double dt_s, double &integrator_nm, bool &saturated) const
    {
        if (!std::isfinite(meas_vel) || (mode != WheelDriveMode::Coast && !std::isfinite(target_vel)))
        {
            integrator_nm = 0.0;
            saturated     = false;
            return 0.0;
        }

        const double max_t      = cfg_.max_wheel_torque_nm;
        const double ramp       = std::max(1e-6, cfg_.drag_vel_ramp_rad_s);
        const double drag_scale = std::clamp(meas_vel / ramp, -1.0, 1.0);
        const double drag_nm    = std::max(0.0, drag_bias_nm) * drag_scale;

        if (mode == WheelDriveMode::Coast)
        {
            integrator_nm      = 0.0;
            const double u_raw = -drag_nm;
            const double u_out = std::clamp(u_raw, -max_t, max_t);
            saturated          = std::abs(u_raw) > max_t;
            return u_out;
        }

        const bool   enabled = (mode == WheelDriveMode::Driven);
        const double kp      = std::max(0.0, cfg_.kp_nm_per_rad_s);
        const double ki      = std::max(0.0, cfg_.ki_nm_per_rad);
        const double err     = target_vel - meas_vel;
        const double p_term  = kp * err;

        if (!enabled && std::abs(target_vel) <= 1e-9 && std::abs(meas_vel) <= cfg_.idle_stop_vel_rad_s)
        {
            integrator_nm      = 0.0;
            const double u_raw = p_term - drag_nm;
            const double u_out = std::clamp(u_raw, -max_t, max_t);
            saturated          = std::abs(u_raw) > max_t;
            return u_out;
        }

        // Smoothly bleed leftover docking/turn integrator torque to zero while armed at rest so
        // there is no sudden step kick during lift lowering and no stale preload left for leave/lift.
        // Weight w(v) -> 0 as |meas_vel| -> idle_stop_vel_rad_s, bounding sustained-load speed < idle_stop_vel_rad_s.
        double i_base = integrator_nm;
        if (enabled && std::abs(target_vel) <= 1e-9 && cfg_.standstill_integrator_tau_s > 0.0)
        {
            const double band = std::max(1e-6, cfg_.idle_stop_vel_rad_s);
            const double w    = std::clamp(1.0 - std::abs(meas_vel) / band, 0.0, 1.0);
            if (w > 0.0)
            {
                i_base *= std::exp(-w * dt_s / cfg_.standstill_integrator_tau_s);
            }
        }

        const double i_candidate = std::clamp(i_base + ki * err * dt_s, -max_t, max_t);
        const double u_candidate = p_term + i_candidate - drag_nm;

        // Conditional integration anti-windup: freeze integrator while saturated in the error direction.
        const bool pushing_high = (u_candidate > max_t) && (err > 0.0);
        const bool pushing_low  = (u_candidate < -max_t) && (err < 0.0);
        if (!pushing_high && !pushing_low)
        {
            integrator_nm = i_candidate;
        }

        const double u_raw = p_term + integrator_nm - drag_nm;
        const double u_out = std::clamp(u_raw, -max_t, max_t);
        saturated          = std::abs(u_raw) > max_t;
        return u_out;
    }

    WheelTorqueControlConfig cfg_{};
    double                   left_integrator_nm_  = 0.0;
    double                   right_integrator_nm_ = 0.0;
};

}  // namespace gazebo_sim
