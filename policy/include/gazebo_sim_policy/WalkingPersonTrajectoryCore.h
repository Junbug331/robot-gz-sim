#pragma once

// Pure C++17 deterministic kinematic waypoint trajectory and gait oscillator
// for WalkingPersonPlugin (ROS-free and Gazebo-free).
// Supports both legacy exact straight-segment schedules (corner_radius_m=0,
// accel_mps2=0, decel_mps2=0) and realistic C1 circular-arc corner fillets with
// smooth trapezoidal acceleration/deceleration ramps across straight and curved legs.

#include "gazebo_sim_policy/WalkingPersonTypes.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace gazebo_sim
{

class WalkingPersonTrajectory
{
public:
    WalkingPersonTrajectory() = default;

    explicit WalkingPersonTrajectory(const WalkingPersonConfig &cfg)
    {
        configure(cfg);
    }

    bool configure(const WalkingPersonConfig &cfg)
    {
        valid_          = false;
        error_.clear();
        phases_.clear();
        total_period_s_ = 0.0;
        loop_           = cfg.loop;
        cfg_            = cfg;

        if (!std::isfinite(cfg.speed_mps) || cfg.speed_mps <= 0.0)
        {
            error_ = "speed_mps must be finite and > 0";
            return false;
        }
        if (!std::isfinite(cfg.stride_length_m) || cfg.stride_length_m <= 0.0)
        {
            error_ = "stride_length_m must be finite and > 0";
            return false;
        }
        if (!std::isfinite(cfg.max_leg_swing_rad) || cfg.max_leg_swing_rad < 0.0 ||
            !std::isfinite(cfg.max_arm_swing_rad) || cfg.max_arm_swing_rad < 0.0 ||
            !std::isfinite(cfg.gait_taper_m) || cfg.gait_taper_m < 0.0 ||
            !std::isfinite(cfg.corner_radius_m) || cfg.corner_radius_m < 0.0 ||
            !std::isfinite(cfg.accel_mps2) || cfg.accel_mps2 < 0.0 ||
            !std::isfinite(cfg.decel_mps2) || cfg.decel_mps2 < 0.0 ||
            !std::isfinite(cfg.turn_180_duration_s) || cfg.turn_180_duration_s < 0.0 ||
            !std::isfinite(cfg.z_m))
        {
            error_ = "gait, corner_radius, accel/decel, and z parameters must be finite and non-negative";
            return false;
        }
        if (!std::isfinite(cfg.yield_stop_radius_m) || cfg.yield_stop_radius_m < 0.0 ||
            !std::isfinite(cfg.stop_ahead_distance_m) || cfg.stop_ahead_distance_m < 0.0 ||
            !std::isfinite(cfg.stop_release_hysteresis_m) || cfg.stop_release_hysteresis_m < 0.0 ||
            !std::isfinite(cfg.person_front_extent_m) || cfg.person_front_extent_m < 0.0 ||
            !std::isfinite(cfg.person_half_width_m) || cfg.person_half_width_m < 0.0 ||
            !std::isfinite(cfg.yield_detour_offset_m) || cfg.yield_detour_offset_m < 0.0 ||
            !std::isfinite(cfg.yield_robot_half_length_m) || cfg.yield_robot_half_length_m <= 0.0 ||
            !std::isfinite(cfg.yield_robot_half_width_m) || cfg.yield_robot_half_width_m <= 0.0 ||
            !std::isfinite(cfg.yield_wait_before_detour_s) || cfg.yield_wait_before_detour_s < 0.0 ||
            !std::isfinite(cfg.yield_corridor_half_width_m) || cfg.yield_corridor_half_width_m < 0.0 ||
            !std::isfinite(cfg.yield_person_radius_m) || cfg.yield_person_radius_m <= 0.0 ||
            !std::isfinite(cfg.yield_safety_margin_m) || cfg.yield_safety_margin_m < 0.0 ||
            !std::isfinite(cfg.yield_decel_mps2) || cfg.yield_decel_mps2 <= 0.0 ||
            !std::isfinite(cfg.yield_accel_mps2) || cfg.yield_accel_mps2 <= 0.0 ||
            !std::isfinite(cfg.yield_lateral_speed_mps) || cfg.yield_lateral_speed_mps <= 0.0 ||
            !std::isfinite(cfg.trigger_robot_within_m) || cfg.trigger_robot_within_m < 0.0 ||
            !std::isfinite(cfg.trigger_distance_m) || cfg.trigger_distance_m < 0.0)
        {
            error_ = "yield and trigger parameters must be finite and within valid bounds";
            return false;
        }
        if (cfg.has_trigger_point && cfg.has_trigger_line)
        {
            error_ = "cannot specify both trigger_point_xy and trigger_line_xy";
            return false;
        }
        if (cfg.has_trigger_point && (!std::isfinite(cfg.trigger_point_x_m) || !std::isfinite(cfg.trigger_point_y_m)))
        {
            error_ = "trigger_point_xy coordinates must be finite";
            return false;
        }
        if (cfg.has_trigger_line &&
            (!std::isfinite(cfg.trigger_line_x1_m) || !std::isfinite(cfg.trigger_line_y1_m) ||
             !std::isfinite(cfg.trigger_line_x2_m) || !std::isfinite(cfg.trigger_line_y2_m) ||
             std::hypot(cfg.trigger_line_x2_m - cfg.trigger_line_x1_m,
                        cfg.trigger_line_y2_m - cfg.trigger_line_y1_m) <= 1e-9))
        {
            error_ = "trigger_line_xy endpoints must be finite and distinct";
            return false;
        }
        if (cfg.trigger_distance_m > 0.0 && !cfg.has_trigger_point && !cfg.has_trigger_line)
        {
            error_ = "trigger_distance_m > 0 requires trigger_point_xy or trigger_line_xy";
            return false;
        }
        if (cfg.waypoints.size() < 2)
        {
            error_ = "at least two waypoints are required";
            return false;
        }
        for (std::size_t i = 0; i < cfg.waypoints.size(); ++i)
        {
            const auto &wp = cfg.waypoints[i];
            if (!std::isfinite(wp.x_m) || !std::isfinite(wp.y_m) ||
                !std::isfinite(wp.pause_s) || wp.pause_s < 0.0 ||
                !std::isfinite(wp.segment_speed_mps) || wp.segment_speed_mps < 0.0 ||
                (wp.has_dwell_yaw && !std::isfinite(wp.dwell_yaw_rad)))
            {
                error_ = "waypoint " + std::to_string(i) + " has invalid coordinate, yaw, pause_s, or speed";
                return false;
            }
        }

        const std::size_t n         = cfg.waypoints.size();
        const std::size_t seg_count = cfg.loop ? n : (n - 1);
        double            first_yaw = 0.0;
        bool              has_move  = false;
        for (std::size_t i = 0; i < seg_count; ++i)
        {
            const auto  &a  = cfg.waypoints[i];
            const auto  &b  = cfg.waypoints[(i + 1) % n];
            const double dx = b.x_m - a.x_m;
            const double dy = b.y_m - a.y_m;
            if (std::hypot(dx, dy) > 1e-9)
            {
                first_yaw = std::atan2(dy, dx);
                has_move  = true;
                break;
            }
        }
        if (!has_move)
        {
            error_ = "waypoints define zero total travel distance";
            return false;
        }

        // Precompute circular corner fillets at non-paused interior corners when corner_radius_m > 0.
        struct Fillet
        {
            bool   active      = false;
            double trim_m      = 0.0;
            double radius_m    = 0.0;
            double cx_m        = 0.0;
            double cy_m        = 0.0;
            double ang_start   = 0.0;
            double ang_delta   = 0.0;
            double entry_x_m   = 0.0;
            double entry_y_m   = 0.0;
            double exit_x_m    = 0.0;
            double exit_y_m    = 0.0;
            double speed_mps   = 0.0;
        };
        std::vector<Fillet> fillets(n);
        constexpr double    kPi    = 3.14159265358979323846;
        constexpr double    kTwoPi = 6.28318530717958647692;

        if (cfg.corner_radius_m > 1e-4 && n >= 3)
        {
            for (std::size_t k = 0; k < n; ++k)
            {
                if (!cfg.loop && (k == 0 || k == n - 1)) continue;
                const auto &wp_cur = cfg.waypoints[k];
                if (wp_cur.pause_s > 0.0) continue;

                const std::size_t prev_idx = (k + n - 1) % n;
                const std::size_t next_idx = (k + 1) % n;
                const auto       &wp_prev  = cfg.waypoints[prev_idx];
                const auto       &wp_next  = cfg.waypoints[next_idx];
                const double      dx_in    = wp_cur.x_m - wp_prev.x_m;
                const double      dy_in    = wp_cur.y_m - wp_prev.y_m;
                const double      dx_out   = wp_next.x_m - wp_cur.x_m;
                const double      dy_out   = wp_next.y_m - wp_cur.y_m;
                const double      len_in   = std::hypot(dx_in, dy_in);
                const double      len_out  = std::hypot(dx_out, dy_out);
                if (len_in <= 1e-6 || len_out <= 1e-6) continue;

                const double yaw_in  = std::atan2(dy_in, dx_in);
                const double yaw_out = std::atan2(dy_out, dx_out);
                const double d_yaw   = std::remainder(yaw_out - yaw_in, kTwoPi);
                const double abs_dy  = std::abs(d_yaw);
                if (abs_dy < 0.02 || abs_dy > (kPi - 0.05)) continue;  // straight or ~180 deg U-turn

                const double half_turn = 0.5 * abs_dy;
                const double tan_half  = std::tan(half_turn);
                if (tan_half <= 1e-6) continue;
                const double max_trim = 0.45 * std::min(len_in, len_out);
                const double trim_m   = std::min(cfg.corner_radius_m * tan_half, max_trim);
                const double radius_m = trim_m / tan_half;
                if (radius_m < 0.02 || trim_m < 1e-4) continue;

                const double u_in_x  = dx_in / len_in;
                const double u_in_y  = dy_in / len_in;
                const double u_out_x = dx_out / len_out;
                const double u_out_y = dy_out / len_out;
                const double sign    = (d_yaw > 0.0) ? 1.0 : -1.0;

                // Entry point lies trim_m before vertex; exit lies trim_m after vertex.
                Fillet f{};
                f.active    = true;
                f.trim_m    = trim_m;
                f.radius_m  = radius_m;
                f.entry_x_m = wp_cur.x_m - u_in_x * trim_m;
                f.entry_y_m = wp_cur.y_m - u_in_y * trim_m;
                f.exit_x_m  = wp_cur.x_m + u_out_x * trim_m;
                f.exit_y_m  = wp_cur.y_m + u_out_y * trim_m;
                // Center lies radius_m perpendicular to incoming tangent toward turn side.
                const double n_x = -sign * u_in_y;
                const double n_y = sign * u_in_x;
                f.cx_m           = f.entry_x_m + n_x * radius_m;
                f.cy_m           = f.entry_y_m + n_y * radius_m;
                f.ang_start      = std::atan2(f.entry_y_m - f.cy_m, f.entry_x_m - f.cx_m);
                f.ang_delta      = d_yaw;
                const double v_in  = (wp_prev.segment_speed_mps > 0.0) ? wp_prev.segment_speed_mps : cfg.speed_mps;
                const double v_out = (wp_cur.segment_speed_mps > 0.0) ? wp_cur.segment_speed_mps : cfg.speed_mps;
                f.speed_mps        = std::min(v_in, v_out);
                fillets[k]         = f;
            }
        }

        // Assemble geometric phases (Pause, Turn, Line, Arc) before computing smooth velocity profiles.
        auto maybePushTurn = [&](double x_m, double y_m, double from_yaw, double to_yaw) {
            if (cfg.turn_180_duration_s <= 1e-6) return;
            double d_yaw = std::remainder(to_yaw - from_yaw, kTwoPi);
            if (std::abs(std::abs(d_yaw) - kPi) < 1e-3) d_yaw = kPi;  // deterministic +CCW for exact 180 deg
            if (std::abs(d_yaw) <= 0.05) return;
            Phase tp{};
            tp.kind          = PhaseKind::Turn;
            tp.x0_m          = x_m;
            tp.y0_m          = y_m;
            tp.x1_m          = x_m;
            tp.y1_m          = y_m;
            tp.yaw_start_rad = from_yaw;
            tp.yaw_delta_rad = d_yaw;
            tp.yaw_rad       = std::remainder(from_yaw + d_yaw, kTwoPi);
            tp.duration_s    = cfg.turn_180_duration_s * (std::abs(d_yaw) / kPi);
            phases_.push_back(tp);
        };

        double current_yaw = first_yaw;
        for (std::size_t i = 0; i < seg_count; ++i)
        {
            const std::size_t next_i = (i + 1) % n;
            const auto       &a      = cfg.waypoints[i];
            const auto       &b      = cfg.waypoints[next_i];
            const double      raw_dx = b.x_m - a.x_m;
            const double      raw_dy = b.y_m - a.y_m;
            const double      raw_l  = std::hypot(raw_dx, raw_dy);
            const double      s_yaw  = (raw_l > 1e-9) ? std::atan2(raw_dy, raw_dx) : current_yaw;

            if (a.pause_s > 0.0)
            {
                const double dwell_yaw = a.has_dwell_yaw ? a.dwell_yaw_rad : ((i == 0) ? s_yaw : current_yaw);
                if (!phases_.empty()) maybePushTurn(a.x_m, a.y_m, current_yaw, dwell_yaw);
                Phase p{};
                p.kind                 = PhaseKind::Pause;
                p.duration_s           = a.pause_s;
                p.x0_m                 = a.x_m;
                p.y0_m                 = a.y_m;
                p.x1_m                 = a.x_m;
                p.y1_m                 = a.y_m;
                p.yaw_rad              = dwell_yaw;
                p.posture              = a.posture;
                p.posture_transition_s = a.posture_transition_s;
                phases_.push_back(p);
                current_yaw = dwell_yaw;
            }

            if (raw_l > 1e-9)
            {
                const double sx0 = fillets[i].active ? fillets[i].exit_x_m : a.x_m;
                const double sy0 = fillets[i].active ? fillets[i].exit_y_m : a.y_m;
                const double sx1 = fillets[next_i].active ? fillets[next_i].entry_x_m : b.x_m;
                const double sy1 = fillets[next_i].active ? fillets[next_i].entry_y_m : b.y_m;
                const double l_m = std::hypot(sx1 - sx0, sy1 - sy0);
                const double v_c = (a.segment_speed_mps > 0.0) ? a.segment_speed_mps : cfg.speed_mps;
                if (l_m > 1e-9)
                {
                    const double seg_yaw = std::atan2(sy1 - sy0, sx1 - sx0);
                    if (!fillets[i].active && !phases_.empty()) maybePushTurn(sx0, sy0, current_yaw, seg_yaw);
                    Phase p{};
                    p.kind         = PhaseKind::Line;
                    p.x0_m         = sx0;
                    p.y0_m         = sy0;
                    p.x1_m         = sx1;
                    p.y1_m         = sy1;
                    p.yaw_rad      = seg_yaw;
                    p.length_m     = l_m;
                    p.v_cruise_mps = v_c;
                    phases_.push_back(p);
                    current_yaw = p.yaw_rad;
                }
            }

            if (fillets[next_i].active)
            {
                const auto &f = fillets[next_i];
                Phase       p{};
                p.kind         = PhaseKind::Arc;
                p.cx_m         = f.cx_m;
                p.cy_m         = f.cy_m;
                p.radius_m     = f.radius_m;
                p.ang_start    = f.ang_start;
                p.ang_delta    = f.ang_delta;
                p.length_m     = f.radius_m * std::abs(f.ang_delta);
                p.v_cruise_mps = f.speed_mps;
                p.yaw_rad      = std::remainder(
                    f.ang_start + f.ang_delta + ((f.ang_delta >= 0.0) ? (0.5 * kPi) : (-0.5 * kPi)), kTwoPi);
                phases_.push_back(p);
                current_yaw = p.yaw_rad;
            }
        }

        const double last_yaw =
            cfg.waypoints.back().has_dwell_yaw ? cfg.waypoints.back().dwell_yaw_rad : current_yaw;
        if (!cfg.loop && cfg.waypoints.back().pause_s > 0.0)
        {
            const auto &last = cfg.waypoints.back();
            if (!phases_.empty()) maybePushTurn(last.x_m, last.y_m, current_yaw, last_yaw);
            Phase p{};
            p.kind                 = PhaseKind::Pause;
            p.duration_s           = last.pause_s;
            p.x0_m                 = last.x_m;
            p.y0_m                 = last.y_m;
            p.x1_m                 = last.x_m;
            p.y1_m                 = last.y_m;
            p.yaw_rad              = last_yaw;
            p.posture              = last.posture;
            p.posture_transition_s = last.posture_transition_s;
            phases_.push_back(p);
            current_yaw = last_yaw;
        }
        else if (cfg.loop && !fillets[0].active && !phases_.empty())
        {
            maybePushTurn(cfg.waypoints.front().x_m, cfg.waypoints.front().y_m, current_yaw, first_yaw);
        }

        // Assign boundary speeds & trapezoidal accel/decel timing across all moving phases.
        const bool        use_ramps = (cfg.accel_mps2 > 1e-6) || (cfg.decel_mps2 > 1e-6);
        const std::size_t np        = phases_.size();
        auto isStationaryKind = [](PhaseKind k) { return k == PhaseKind::Pause || k == PhaseKind::Turn; };
        for (std::size_t i = 0; i < np; ++i)
        {
            Phase &p = phases_[i];
            if (isStationaryKind(p.kind)) continue;
            const PhaseKind prev_kind = (i > 0) ? phases_[i - 1].kind
                                                : (cfg.loop ? phases_.back().kind : PhaseKind::Pause);
            const PhaseKind next_kind = (i + 1 < np) ? phases_[i + 1].kind
                                                     : (cfg.loop ? phases_.front().kind : PhaseKind::Pause);
            const bool touches_turn = (prev_kind == PhaseKind::Turn) || (next_kind == PhaseKind::Turn);
            if (!use_ramps && !touches_turn)
            {
                p.v_start_mps = p.v_cruise_mps;
                p.v_peak_mps  = p.v_cruise_mps;
                p.v_end_mps   = p.v_cruise_mps;
                p.t_acc_s     = 0.0;
                p.t_dec_s     = 0.0;
                p.duration_s  = p.length_m / p.v_cruise_mps;
                continue;
            }
            const bool prev_moves = !isStationaryKind(prev_kind);
            const bool next_moves = !isStationaryKind(next_kind);
            const double prev_v =
                prev_moves ? ((i > 0) ? phases_[i - 1].v_cruise_mps : phases_.back().v_cruise_mps) : 0.0;
            const double next_v =
                next_moves ? ((i + 1 < np) ? phases_[i + 1].v_cruise_mps : phases_.front().v_cruise_mps) : 0.0;

            const double eff_acc = (cfg.accel_mps2 > 1e-6) ? cfg.accel_mps2 : (prev_kind == PhaseKind::Turn ? 1.8 : 0.0);
            const double eff_dec = (cfg.decel_mps2 > 1e-6) ? cfg.decel_mps2 : (next_kind == PhaseKind::Turn ? 1.8 : 0.0);
            p.v_start_mps = prev_moves ? std::min(p.v_cruise_mps, prev_v) : 0.0;
            p.v_end_mps   = next_moves ? std::min(p.v_cruise_mps, next_v) : 0.0;
            if (eff_acc <= 1e-6) p.v_start_mps = p.v_cruise_mps;
            if (eff_dec <= 1e-6) p.v_end_mps = p.v_cruise_mps;
            computeTrapezoid_(p, eff_acc, eff_dec);
        }

        double t_cursor    = 0.0;
        double walk_dist_m = 0.0;
        for (auto &p : phases_)
        {
            p.t_start_s         = t_cursor;
            p.walk_dist_start_m = walk_dist_m;
            t_cursor += p.duration_s;
            if (!isStationaryKind(p.kind)) walk_dist_m += p.length_m;
        }

        total_period_s_ = t_cursor;
        final_x_m_      = cfg.waypoints.back().x_m;
        final_y_m_      = cfg.waypoints.back().y_m;
        final_yaw_rad_  = last_yaw;
        valid_          = (total_period_s_ > 0.0 && !phases_.empty());
        if (!valid_) error_ = "trajectory has zero total duration";
        return valid_;
    }

    bool                       valid() const { return valid_; }
    const std::string         &error() const { return error_; }
    double                     totalPeriodSec() const { return total_period_s_; }
    const WalkingPersonConfig &config() const { return cfg_; }

    WalkingPersonSample sample(double sim_time_s) const
    {
        WalkingPersonSample out{};
        out.z_m = cfg_.z_m;
        if (!valid_)
        {
            out.paused   = true;
            out.finished = true;
            return out;
        }

        double t = (std::isfinite(sim_time_s) && sim_time_s > 0.0) ? sim_time_s : 0.0;
        if (loop_)
        {
            t = std::fmod(t, total_period_s_);
            if (t < 0.0) t += total_period_s_;
        }
        else if (t >= total_period_s_)
        {
            out.x_m       = final_x_m_;
            out.y_m       = final_y_m_;
            out.yaw_rad   = final_yaw_rad_;
            out.speed_mps = 0.0;
            out.paused    = true;
            out.finished  = true;
            return out;
        }

        const Phase *active = &phases_.back();
        for (const auto &p : phases_)
        {
            if (t < p.t_start_s + p.duration_s)
            {
                active = &p;
                break;
            }
        }

        constexpr double kPi    = 3.14159265358979323846;
        constexpr double kTwoPi = 6.28318530717958647692;
        const double     local_t = std::clamp(t - active->t_start_s, 0.0, active->duration_s);
        if (active->kind == PhaseKind::Turn && active->duration_s > 0.0)
        {
            const double u       = std::clamp(local_t / active->duration_s, 0.0, 1.0);
            const double ease    = 0.5 * (1.0 - std::cos(kPi * u));
            const double env     = std::sin(kPi * u);
            const double step_s  = std::sin(kTwoPi * 1.8 * local_t) * env;
            out.x_m              = active->x0_m;
            out.y_m              = active->y0_m;
            out.yaw_rad          = std::remainder(active->yaw_start_rad + active->yaw_delta_rad * ease, kTwoPi);
            out.speed_mps        = 0.0;
            out.paused           = false;
            out.turning          = true;
            out.finished         = false;
            out.left_hip_rad     = 0.18 * step_s;
            out.right_hip_rad    = -0.18 * step_s;
            out.left_shoulder_rad  = -0.10 * step_s;
            out.right_shoulder_rad = 0.10 * step_s;
            return out;
        }
        if (active->kind == PhaseKind::Pause || active->duration_s <= 0.0)
        {
            out.x_m       = active->x0_m;
            out.y_m       = active->y0_m;
            out.yaw_rad   = active->yaw_rad;
            out.speed_mps = 0.0;
            out.paused    = true;
            out.finished  = false;
            if (active->posture != WalkingPosture::Stand && active->duration_s > 0.0)
            {
                const double t_tr = std::min(active->posture_transition_s, 0.45 * active->duration_s);
                double       prog = 1.0;
                if (t_tr > 1e-6)
                {
                    if (local_t < t_tr)
                        prog = 0.5 * (1.0 - std::cos(kPi * (local_t / t_tr)));
                    else if (local_t > active->duration_s - t_tr)
                        prog = 0.5 * (1.0 - std::cos(kPi * ((active->duration_s - local_t) / t_tr)));
                }
                prog                 = std::clamp(prog, 0.0, 1.0);
                out.posture          = active->posture;
                out.posture_progress = prog;
                if (active->posture == WalkingPosture::Bend)
                {
                    // Bend forward at waist (~68 deg) with slight knee flex; legs remain vertical, arms reach down.
                    out.torso_pitch_rad    = 1.18 * prog;
                    out.pelvis_drop_m      = 0.05 * prog;
                    out.left_hip_rad       = -1.18 * prog;
                    out.right_hip_rad      = -1.18 * prog;
                    out.left_shoulder_rad  = -0.95 * prog;
                    out.right_shoulder_rad = -0.95 * prog;
                }
                else if (active->posture == WalkingPosture::Crouch)
                {
                    // Squat/crouch down (~0.42 m pelvis drop, ~28 deg torso lean).
                    out.torso_pitch_rad    = 0.48 * prog;
                    out.pelvis_drop_m      = 0.42 * prog;
                    out.left_hip_rad       = -0.65 * prog;
                    out.right_hip_rad      = -0.65 * prog;
                    out.left_shoulder_rad  = -0.35 * prog;
                    out.right_shoulder_rad = -0.35 * prog;
                }
            }
            return out;
        }

        double dist_along = 0.0;
        double inst_v     = active->v_peak_mps;
        evalTrapezoid_(*active, local_t, dist_along, inst_v);
        const double alpha = (active->length_m > 1e-12) ? std::clamp(dist_along / active->length_m, 0.0, 1.0) : 0.0;
        if (active->kind == PhaseKind::Arc)
        {
            const double ang = active->ang_start + active->ang_delta * alpha;
            out.x_m          = active->cx_m + active->radius_m * std::cos(ang);
            out.y_m          = active->cy_m + active->radius_m * std::sin(ang);
            const double t_y = ang + ((active->ang_delta >= 0.0) ? (0.5 * kPi) : (-0.5 * kPi));
            out.yaw_rad      = std::remainder(t_y, kTwoPi);
        }
        else
        {
            out.x_m     = active->x0_m + (active->x1_m - active->x0_m) * alpha;
            out.y_m     = active->y0_m + (active->y1_m - active->y0_m) * alpha;
            out.yaw_rad = active->yaw_rad;
        }
        out.speed_mps = inst_v;
        out.paused    = false;
        out.finished  = false;

        const double dist_to_end = active->length_m - dist_along;
        double       envelope    = 1.0;
        if (cfg_.gait_taper_m > 1e-9)
        {
            const double edge_m = std::min(dist_along, dist_to_end);
            if (edge_m < cfg_.gait_taper_m)
            {
                envelope = 0.5 * (1.0 - std::cos(kPi * edge_m / cfg_.gait_taper_m));
            }
        }
        if (active->v_cruise_mps > 1e-6)
        {
            envelope *= std::clamp(inst_v / active->v_cruise_mps, 0.15, 1.0);
        }

        const double phase_rad  = kTwoPi * (active->walk_dist_start_m + dist_along) / cfg_.stride_length_m;
        const double s          = std::sin(phase_rad) * envelope;
        out.left_hip_rad        = cfg_.max_leg_swing_rad * s;
        out.right_hip_rad       = -cfg_.max_leg_swing_rad * s;
        out.left_shoulder_rad   = -cfg_.max_arm_swing_rad * s;
        out.right_shoulder_rad  = cfg_.max_arm_swing_rad * s;
        return out;
    }

private:
    enum class PhaseKind
    {
        Pause,
        Turn,
        Line,
        Arc,
    };

    struct Phase
    {
        PhaseKind      kind                 = PhaseKind::Pause;
        double         t_start_s            = 0.0;
        double         duration_s           = 0.0;
        double         x0_m                 = 0.0;
        double         y0_m                 = 0.0;
        double         x1_m                 = 0.0;
        double         y1_m                 = 0.0;
        double         cx_m                 = 0.0;
        double         cy_m                 = 0.0;
        double         radius_m             = 0.0;
        double         ang_start            = 0.0;
        double         ang_delta            = 0.0;
        double         yaw_rad              = 0.0;
        double         yaw_start_rad        = 0.0;
        double         yaw_delta_rad        = 0.0;
        WalkingPosture posture              = WalkingPosture::Stand;
        double         posture_transition_s = 0.8;
        double         length_m             = 0.0;
        double    v_start_mps       = 0.0;
        double    v_cruise_mps      = 0.0;
        double    v_peak_mps        = 0.0;
        double    v_end_mps         = 0.0;
        double    t_acc_s           = 0.0;
        double    t_cruise_s        = 0.0;
        double    t_dec_s           = 0.0;
        double    s_acc_m           = 0.0;
        double    s_cruise_m        = 0.0;
        double    acc_eff_mps2      = 0.0;
        double    dec_eff_mps2      = 0.0;
        double    walk_dist_start_m = 0.0;
    };

    static void computeTrapezoid_(Phase &p, double a_max, double d_max)
    {
        const double v0 = p.v_start_mps;
        const double v1 = p.v_end_mps;
        const double vc = p.v_cruise_mps;
        const double L  = p.length_m;

        const double s_acc_full = (a_max > 1e-6 && vc > v0) ? ((vc * vc - v0 * v0) / (2.0 * a_max)) : 0.0;
        const double s_dec_full = (d_max > 1e-6 && vc > v1) ? ((vc * vc - v1 * v1) / (2.0 * d_max)) : 0.0;

        if (s_acc_full + s_dec_full <= L)
        {
            p.v_peak_mps   = vc;
            p.acc_eff_mps2 = (s_acc_full > 0.0) ? a_max : 0.0;
            p.dec_eff_mps2 = (s_dec_full > 0.0) ? d_max : 0.0;
            p.t_acc_s      = (p.acc_eff_mps2 > 0.0) ? ((vc - v0) / p.acc_eff_mps2) : 0.0;
            p.t_dec_s      = (p.dec_eff_mps2 > 0.0) ? ((vc - v1) / p.dec_eff_mps2) : 0.0;
            p.s_acc_m      = s_acc_full;
            p.s_cruise_m   = L - s_acc_full - s_dec_full;
            p.t_cruise_s   = (vc > 1e-9) ? (p.s_cruise_m / vc) : 0.0;
            p.duration_s   = p.t_acc_s + p.t_cruise_s + p.t_dec_s;
            return;
        }

        // Triangular profile when segment is shorter than full accel + decel distance.
        double vp = vc;
        if (a_max > 1e-6 && d_max > 1e-6)
        {
            const double num = 2.0 * a_max * d_max * L + d_max * v0 * v0 + a_max * v1 * v1;
            const double den = a_max + d_max;
            vp               = std::sqrt(std::max(0.0, num / den));
            vp               = std::clamp(vp, std::min(v0, v1), vc);
        }
        else if (a_max > 1e-6)
        {
            vp = std::min(vc, std::sqrt(std::max(0.0, v0 * v0 + 2.0 * a_max * L)));
        }
        else if (d_max > 1e-6)
        {
            vp = std::min(vc, std::sqrt(std::max(0.0, v1 * v1 + 2.0 * d_max * L)));
        }
        p.v_peak_mps   = std::max(vp, 1e-4);
        p.acc_eff_mps2 = (a_max > 1e-6 && p.v_peak_mps > v0) ? a_max : 0.0;
        p.dec_eff_mps2 = (d_max > 1e-6 && p.v_peak_mps > v1) ? d_max : 0.0;
        p.t_acc_s      = (p.acc_eff_mps2 > 0.0) ? ((p.v_peak_mps - v0) / p.acc_eff_mps2) : 0.0;
        p.t_dec_s      = (p.dec_eff_mps2 > 0.0) ? ((p.v_peak_mps - v1) / p.dec_eff_mps2) : 0.0;
        p.s_acc_m      = v0 * p.t_acc_s + 0.5 * p.acc_eff_mps2 * p.t_acc_s * p.t_acc_s;
        const double s_dec = p.v_peak_mps * p.t_dec_s - 0.5 * p.dec_eff_mps2 * p.t_dec_s * p.t_dec_s;
        p.s_cruise_m   = std::max(0.0, L - p.s_acc_m - s_dec);
        p.t_cruise_s   = p.s_cruise_m / p.v_peak_mps;
        p.duration_s   = p.t_acc_s + p.t_cruise_s + p.t_dec_s;
        if (p.duration_s <= 1e-9)
        {
            p.duration_s = L / std::max(vc, 1e-4);
            p.t_acc_s    = 0.0;
            p.t_dec_s    = 0.0;
            p.t_cruise_s = p.duration_s;
            p.s_acc_m    = 0.0;
            p.s_cruise_m = L;
        }
    }

    static void evalTrapezoid_(const Phase &p, double local_t, double &s_out, double &v_out)
    {
        if (p.t_acc_s == 0.0 && p.t_dec_s == 0.0)
        {
            const double alpha = (p.duration_s > 1e-12) ? (local_t / p.duration_s) : 0.0;
            s_out              = p.length_m * alpha;
            v_out              = p.v_peak_mps;
            return;
        }
        if (local_t <= p.t_acc_s)
        {
            s_out = p.v_start_mps * local_t + 0.5 * p.acc_eff_mps2 * local_t * local_t;
            v_out = p.v_start_mps + p.acc_eff_mps2 * local_t;
            return;
        }
        const double t_after_acc = local_t - p.t_acc_s;
        if (t_after_acc <= p.t_cruise_s)
        {
            s_out = p.s_acc_m + p.v_peak_mps * t_after_acc;
            v_out = p.v_peak_mps;
            return;
        }
        const double td = std::clamp(t_after_acc - p.t_cruise_s, 0.0, p.t_dec_s);
        s_out           = std::min(p.length_m, p.s_acc_m + p.s_cruise_m + p.v_peak_mps * td - 0.5 * p.dec_eff_mps2 * td * td);
        v_out           = std::max(p.v_end_mps, p.v_peak_mps - p.dec_eff_mps2 * td);
    }

    WalkingPersonConfig cfg_{};
    std::vector<Phase>  phases_;
    double              total_period_s_ = 0.0;
    double              final_x_m_      = 0.0;
    double              final_y_m_      = 0.0;
    double              final_yaw_rad_  = 0.0;
    bool                loop_           = true;
    bool                valid_          = false;
    std::string         error_;
};

struct WalkingActorCommandPose
{
    double x_m     = 0.0;
    double y_m     = 0.0;
    double z_m     = 0.0;
    double yaw_rad = 0.0;
};

// Single source of truth for the actor world pose commanded during Bend/Crouch posture transitions.
// Shared by WalkingPersonPlugin::applyActorSync() and publishPersonTruth() so actor_x/y/z stays
// aligned with actor_.SetTrajectoryPose() and post-step actor_world_x/y/z.
inline WalkingActorCommandPose computeWalkingActorCommandPose(const WalkingPersonSample &s,
                                                              double actor_z_offset_m,
                                                              double bend_pelvis_drop_m,
                                                              double bend_pelvis_shift_x_m,
                                                              double crouch_pelvis_drop_m,
                                                              double crouch_pelvis_shift_x_m)
{
    constexpr double kPi  = 3.14159265358979323846;
    double           dz_m = 0.0;
    double           dx_m = 0.0;
    if (s.posture == WalkingPosture::Bend || s.posture == WalkingPosture::Crouch)
    {
        const double prog = std::clamp(s.posture_progress, 0.0, 1.0);
        const double ease = 0.5 * (1.0 - std::cos(kPi * prog));
        if (s.posture == WalkingPosture::Bend)
        {
            dz_m = -bend_pelvis_drop_m * ease;
            dx_m = bend_pelvis_shift_x_m * ease;
        }
        else
        {
            dz_m = -crouch_pelvis_drop_m * ease;
            dx_m = crouch_pelvis_shift_x_m * ease;
        }
    }
    WalkingActorCommandPose out{};
    out.x_m     = s.x_m + dx_m * std::cos(s.yaw_rad);
    out.y_m     = s.y_m + dx_m * std::sin(s.yaw_rad);
    out.z_m     = s.z_m + actor_z_offset_m + dz_m;
    out.yaw_rad = s.yaw_rad;
    return out;
}

}  // namespace gazebo_sim
