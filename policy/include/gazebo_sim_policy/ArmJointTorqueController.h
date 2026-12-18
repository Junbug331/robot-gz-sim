#pragma once

// Effort-clamped per-joint PID torque servo for Gzs1ArmPlugin physics torque control.
// Tracks (q_ref, q_dot_ref) from ArmTrajectoryController with conditional anti-windup so
// steady-state gravity torque holds without droop and obstacle contact clamps cleanly at
// the actuator stall limit instead of winding up the integrator.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace gazebo_sim
{

struct ArmJointTorqueConfig
{
    std::vector<double> kp;                         // N*m / rad (>= 0)
    std::vector<double> kd;                         // N*m*s / rad (>= 0)
    std::vector<double> ki;                         // N*m / (rad*s) (>= 0)
    std::vector<double> max_effort_nm;              // N*m (> 0)
    double              integrator_clamp_fraction = 0.85;
    double              max_dt_s                  = 0.05;
};

class ArmJointTorqueController
{
public:
    bool configure(const ArmJointTorqueConfig &cfg, std::string &why)
    {
        const std::size_t n = cfg.max_effort_nm.size();
        if (n == 0u)
        {
            why = "max_effort_nm must be non-empty";
            return false;
        }
        if (cfg.kp.size() != n || cfg.kd.size() != n || cfg.ki.size() != n)
        {
            why = "kp, kd, ki, and max_effort_nm must have equal joint counts";
            return false;
        }
        if (!std::isfinite(cfg.integrator_clamp_fraction) || cfg.integrator_clamp_fraction < 0.0 ||
            cfg.integrator_clamp_fraction > 1.0)
        {
            why = "integrator_clamp_fraction must be finite in [0, 1]";
            return false;
        }
        if (!std::isfinite(cfg.max_dt_s) || cfg.max_dt_s <= 0.0)
        {
            why = "max_dt_s must be finite and positive";
            return false;
        }
        for (std::size_t i = 0; i < n; ++i)
        {
            if (!std::isfinite(cfg.kp[i]) || cfg.kp[i] < 0.0 || !std::isfinite(cfg.kd[i]) || cfg.kd[i] < 0.0 ||
                !std::isfinite(cfg.ki[i]) || cfg.ki[i] < 0.0)
            {
                why = "joint PID gains must be finite and non-negative";
                return false;
            }
            if (!std::isfinite(cfg.max_effort_nm[i]) || cfg.max_effort_nm[i] <= 0.0)
            {
                why = "max_effort_nm entries must be finite and positive";
                return false;
            }
        }
        cfg_ = cfg;
        i_term_.assign(n, 0.0);
        configured_ = true;
        why.clear();
        return true;
    }

    void reset() { std::fill(i_term_.begin(), i_term_.end(), 0.0); }

    bool configured() const { return configured_; }

    const std::vector<double> &integratorTerms() const { return i_term_; }

    void step(double dt_s, const std::vector<double> &q_ref, const std::vector<double> &q_dot_ref,
              const std::vector<double> &q_meas, const std::vector<double> &q_vel_meas,
              std::vector<double> &tau_out)
    {
        const std::size_t n = cfg_.max_effort_nm.size();
        tau_out.assign(n, 0.0);
        if (!configured_ || n == 0u || q_ref.size() != n || q_meas.size() != n) return;

        const double dt = (std::isfinite(dt_s) && dt_s > 0.0) ? std::min(dt_s, cfg_.max_dt_s) : 0.0;
        const bool   has_qd_ref  = (q_dot_ref.size() == n);
        const bool   has_qd_meas = (q_vel_meas.size() == n);

        for (std::size_t i = 0; i < n; ++i)
        {
            if (!std::isfinite(q_ref[i]) || !std::isfinite(q_meas[i]))
            {
                tau_out[i] = 0.0;
                continue;
            }
            const double qd_ref  = (has_qd_ref && std::isfinite(q_dot_ref[i])) ? q_dot_ref[i] : 0.0;
            const double qd_meas = (has_qd_meas && std::isfinite(q_vel_meas[i])) ? q_vel_meas[i] : 0.0;

            const double err_q   = q_ref[i] - q_meas[i];
            const double err_v   = qd_ref - qd_meas;
            const double max_tau = cfg_.max_effort_nm[i];

            const double p_term  = cfg_.kp[i] * err_q;
            const double d_term  = cfg_.kd[i] * err_v;
            const double tau_pre = p_term + d_term + i_term_[i];

            // Conditional anti-windup: freeze integration when output is saturated in the error direction.
            const bool sat_hi = (tau_pre >= max_tau) && (err_q > 0.0);
            const bool sat_lo = (tau_pre <= -max_tau) && (err_q < 0.0);
            if (dt > 0.0 && cfg_.ki[i] > 0.0 && !sat_hi && !sat_lo)
            {
                const double i_lim = cfg_.integrator_clamp_fraction * max_tau;
                i_term_[i]         = std::clamp(i_term_[i] + cfg_.ki[i] * err_q * dt, -i_lim, i_lim);
            }

            tau_out[i] = std::clamp(p_term + d_term + i_term_[i], -max_tau, max_tau);
        }
    }

private:
    ArmJointTorqueConfig cfg_{};
    std::vector<double>  i_term_;
    bool                 configured_ = false;
};

}  // namespace gazebo_sim
