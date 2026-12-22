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
    bool   enabled                     = false;  // Opt-in; false preserves kinematic JointVelocityCmd mode.
    double kp_nm_per_rad_s             = 4.5;    // Proportional speed gain [N*m / (rad/s)].
    double ki_nm_per_rad               = 14.0;   // Integral speed gain [N*m / rad].
    double max_wheel_torque_nm         = 35.0;   // Peak motoring torque ceiling per wheel [N*m].
    double max_brake_torque_nm         = 0.0;    // Optional regen/plugging braking torque ceiling [N*m] (<=0 uses max_wheel_torque_nm).
    double no_load_wheel_rad_s         = 0.0;    // Optional BLDC back-EMF no-load speed [rad/s] (<=0 disables speed-dependent torque roll-off).
    double tau_current_s               = 0.0;    // Optional electrical current-loop lag [s] (<=0 disables).
    double integrator_limit_nm         = 0.0;    // Optional PI integrator clamp [N*m] (<=0 uses max_wheel_torque_nm).
    double drag_bias_left_nm           = 0.0;    // Passive rolling/gearbox resistive drag on left wheel [N*m].
    double drag_bias_right_nm          = 0.0;    // Passive rolling/gearbox resistive drag on right wheel [N*m].
    double drag_vel_ramp_rad_s         = 0.20;   // Smooth sign ramp width around zero speed [rad/s].
    double idle_stop_vel_rad_s         = 0.02;   // Rest speed band for disabled reset and smooth armed bleed [rad/s].
    double standstill_integrator_tau_s = 0.20;   // Smooth armed standstill integrator decay time constant [s] (0 = off).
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
    if (!finite(cfg.max_brake_torque_nm) || cfg.max_brake_torque_nm < 0.0)
    {
        why = "max_brake_torque_nm must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.no_load_wheel_rad_s) || cfg.no_load_wheel_rad_s < 0.0)
    {
        why = "no_load_wheel_rad_s must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.tau_current_s) || cfg.tau_current_s < 0.0)
    {
        why = "tau_current_s must be finite and >= 0";
        return false;
    }
    if (!finite(cfg.integrator_limit_nm) || cfg.integrator_limit_nm < 0.0)
    {
        why = "integrator_limit_nm must be finite and >= 0";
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
        left_integrator_nm_      = 0.0;
        right_integrator_nm_     = 0.0;
        left_applied_torque_nm_  = 0.0;
        right_applied_torque_nm_ = 0.0;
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
                                      dt_s, left_integrator_nm_, left_applied_torque_nm_, out.left_saturated);
        out.right_torque_nm = stepAxis(mode, target_right_rad_s, meas_right_rad_s, cfg_.drag_bias_right_nm,
                                       dt_s, right_integrator_nm_, right_applied_torque_nm_, out.right_saturated);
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
                    double dt_s, double &integrator_nm, double &applied_torque_nm, bool &saturated) const
    {
        if (!std::isfinite(meas_vel) || (mode != WheelDriveMode::Coast && !std::isfinite(target_vel)))
        {
            integrator_nm     = 0.0;
            applied_torque_nm = 0.0;
            saturated         = false;
            return 0.0;
        }

        const double max_drive_t = cfg_.max_wheel_torque_nm;
        const double max_brake_t = (std::isfinite(cfg_.max_brake_torque_nm) && cfg_.max_brake_torque_nm > 0.0)
                                       ? cfg_.max_brake_torque_nm
                                       : max_drive_t;
        // Physical BLDC back-EMF torque-speed envelope during motoring; full torque stays available when braking.
        double drive_envelope_t = max_drive_t;
        if (std::isfinite(cfg_.no_load_wheel_rad_s) && cfg_.no_load_wheel_rad_s > 0.0)
        {
            const double bemf_scale = std::clamp(1.0 - std::abs(meas_vel) / cfg_.no_load_wheel_rad_s, 0.15, 1.0);
            drive_envelope_t        = max_drive_t * bemf_scale;
        }
        const double max_pos_t = (meas_vel < -1e-4) ? max_brake_t : drive_envelope_t;
        const double max_neg_t = (meas_vel > 1e-4) ? max_brake_t : drive_envelope_t;
        const double max_int_t = (std::isfinite(cfg_.integrator_limit_nm) && cfg_.integrator_limit_nm > 0.0)
                                     ? std::min(cfg_.integrator_limit_nm, std::max(max_drive_t, max_brake_t))
                                     : std::max(max_drive_t, max_brake_t);

        const double ramp       = std::max(1e-6, cfg_.drag_vel_ramp_rad_s);
        const double drag_scale = std::clamp(meas_vel / ramp, -1.0, 1.0);
        const double drag_nm    = std::max(0.0, drag_bias_nm) * drag_scale;

        if (mode == WheelDriveMode::Coast)
        {
            integrator_nm      = 0.0;
            applied_torque_nm  = 0.0;
            const double u_raw = -drag_nm;
            const double u_out = std::clamp(u_raw, -max_neg_t, max_pos_t);
            saturated          = (u_raw > max_pos_t) || (u_raw < -max_neg_t);
            return u_out;
        }

        const bool   enabled = (mode == WheelDriveMode::Driven);
        const double kp      = std::max(0.0, cfg_.kp_nm_per_rad_s);
        const double ki      = std::max(0.0, cfg_.ki_nm_per_rad);
        const double err     = target_vel - meas_vel;
        const double p_term  = kp * err;

        double u_cmd = 0.0;
        if (!enabled && std::abs(target_vel) <= 1e-9 && std::abs(meas_vel) <= cfg_.idle_stop_vel_rad_s)
        {
            integrator_nm      = 0.0;
            const double u_raw = p_term - drag_nm;
            u_cmd              = std::clamp(u_raw, -max_neg_t, max_pos_t);
            saturated          = (u_raw > max_pos_t) || (u_raw < -max_neg_t);
        }
        else
        {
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

            const double i_candidate = std::clamp(i_base + ki * err * dt_s, -max_int_t, max_int_t);
            const double u_candidate = p_term + i_candidate - drag_nm;

            // Conditional integration anti-windup: freeze integrator while saturated in the error direction.
            const bool pushing_high = (u_candidate > max_pos_t) && (err > 0.0);
            const bool pushing_low  = (u_candidate < -max_neg_t) && (err < 0.0);
            if (!pushing_high && !pushing_low)
            {
                integrator_nm = i_candidate;
            }

            const double u_raw = p_term + integrator_nm - drag_nm;
            u_cmd              = std::clamp(u_raw, -max_neg_t, max_pos_t);
            saturated          = (u_raw > max_pos_t) || (u_raw < -max_neg_t);
        }

        if (std::isfinite(cfg_.tau_current_s) && cfg_.tau_current_s > 1e-6)
        {
            const double alpha = 1.0 - std::exp(-dt_s / cfg_.tau_current_s);
            applied_torque_nm += alpha * (u_cmd - applied_torque_nm);
            return std::clamp(applied_torque_nm, -max_neg_t, max_pos_t);
        }
        applied_torque_nm = u_cmd;
        return u_cmd;
    }

    WheelTorqueControlConfig cfg_{};
    double                   left_integrator_nm_      = 0.0;
    double                   right_integrator_nm_     = 0.0;
    double                   left_applied_torque_nm_  = 0.0;
    double                   right_applied_torque_nm_ = 0.0;
};

}  // namespace gazebo_sim
