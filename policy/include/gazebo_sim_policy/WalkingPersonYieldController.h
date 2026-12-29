#pragma once

// Reactive obstacle-yield, lateral detour, and proximity step-out controller
// layered over WalkingPersonTrajectoryCore.h (ROS-free and Gazebo-free).

#include "gazebo_sim_policy/WalkingPersonTrajectoryCore.h"

#include <unordered_map>

namespace gazebo_sim
{

enum class WalkingYieldState
{
    Nominal = 0,
    Yielding = 1,
    Detouring = 2,
};

inline const char *walkingYieldStateName(WalkingYieldState st) noexcept
{
    switch (st)
    {
        case WalkingYieldState::Yielding:
            return "waiting";
        case WalkingYieldState::Detouring:
            return "detouring";
        case WalkingYieldState::Nominal:
        default:
            return "nominal";
    }
}

// Stateful reactive controller layering opt-in obstacle yield, smooth lateral detour,
// path rejoin, and proximity step-out trigger over WalkingPersonTrajectory.
class WalkingPersonYieldController
{
public:
    WalkingPersonYieldController() = default;

    explicit WalkingPersonYieldController(const WalkingPersonConfig &cfg)
    {
        configure(cfg);
    }

    bool configure(const WalkingPersonConfig &cfg)
    {
        cfg_ = cfg;
        if (!trajectory_.configure(cfg))
        {
            valid_ = false;
            return false;
        }
        valid_ = true;
        reset();
        return true;
    }

    bool valid() const { return valid_; }
    const std::string &error() const { return trajectory_.error(); }
    double totalPeriodSec() const { return trajectory_.totalPeriodSec(); }
    WalkingYieldState yieldState() const { return yield_state_; }
    bool triggered() const { return triggered_; }
    bool triggerArmed() const { return trigger_armed_; }
    void setTriggerArmed(bool armed) noexcept { trigger_armed_ = armed; }
    const WalkingPersonTriggerRecord &triggerRecord() const { return trigger_record_; }
    const WalkingPersonTriggerRecord &firstStepRecord() const { return first_step_record_; }
    double lateralOffsetMeters() const { return lateral_offset_m_; }
    double pathTimeSec() const { return path_time_s_; }

    void reset()
    {
        sim_time_s_ = 0.0;
        path_time_s_ = 0.0;
        current_speed_mps_ = 0.0;
        lateral_offset_m_ = 0.0;
        target_lateral_offset_m_ = 0.0;
        detour_sign_ = 1.0;
        wait_elapsed_s_ = 0.0;
        gait_dist_m_ = 0.0;
        yield_state_ = WalkingYieldState::Nominal;
        triggered_ = !hasWalkingPersonEventTrigger(cfg_);
        trigger_armed_ = initial_trigger_armed_;
        trigger_hold_elapsed_s_ = 0.0;
        prev_line_sides_.clear();
        trigger_record_ = WalkingPersonTriggerRecord{};
        first_step_record_ = WalkingPersonTriggerRecord{};
        last_sample_ = trajectory_.sample(0.0);
        world_pt_person_x_m_ = last_sample_.x_m;
        world_pt_person_y_m_ = last_sample_.y_m;
        world_yaw_person_rad_ = last_sample_.yaw_rad;
        if (!triggered_)
        {
            last_sample_.speed_mps = 0.0;
            last_sample_.paused = true;
            last_sample_.finished = false;
            last_sample_.left_hip_rad = 0.0;
            last_sample_.right_hip_rad = 0.0;
            last_sample_.left_shoulder_rad = 0.0;
            last_sample_.right_shoulder_rad = 0.0;
        }
    }

    void setInitialTriggerArmed(bool armed) noexcept
    {
        initial_trigger_armed_ = armed;
        trigger_armed_         = armed;
    }

    void setPersonBodyExtents(double front_extent_m, double half_width_m) noexcept
    {
        if (std::isfinite(front_extent_m) && front_extent_m > 0.0) cfg_.person_front_extent_m = front_extent_m;
        if (std::isfinite(half_width_m) && half_width_m > 0.0) cfg_.person_half_width_m = half_width_m;
    }

    WalkingPersonSample currentSample() const { return last_sample_; }

    WalkingPersonSample step(double dt_s, const std::vector<RobotObstacle2D> &robots)
    {
        if (!valid_)
        {
            return trajectory_.sample(0.0);
        }
        if (!std::isfinite(dt_s) || dt_s <= 0.0)
        {
            return last_sample_;
        }

        // Non-reactive fast path preserves exact bit-for-bit trajectory timing.
        if (!cfg_.yield_enabled && !cfg_.stop_on_robot_ahead && !hasWalkingPersonEventTrigger(cfg_))
        {
            sim_time_s_ += dt_s;
            last_sample_ = trajectory_.sample(sim_time_s_);
            world_pt_person_x_m_ = last_sample_.x_m;
            world_pt_person_y_m_ = last_sample_.y_m;
            world_yaw_person_rad_ = last_sample_.yaw_rad;
            return last_sample_;
        }

        // Sub-step large dt values so fast leaps never tunnel through a robot footprint.
        const double clamped_dt_s = std::min(dt_s, 1.0);
        constexpr double kMaxSubstepSec = 0.05;
        const int n_steps = std::max(1, static_cast<int>(std::ceil(clamped_dt_s / kMaxSubstepSec)));
        const double sub_dt_s = clamped_dt_s / static_cast<double>(n_steps);
        for (int i = 0; i < n_steps; ++i)
        {
            stepSingle_(sub_dt_s, robots);
        }
        return last_sample_;
    }

private:
    struct PathFrameInterval
    {
        double s_min_m = 0.0;
        double s_max_m = 0.0;
        double d_min_m = 0.0;
        double d_max_m = 0.0;
    };

    static PathFrameInterval projectRobotObbInPathFrame_(double world_pt_nom_x_m,
                                                         double world_pt_nom_y_m,
                                                         double world_pt_person_x_m,
                                                         double world_pt_person_y_m,
                                                         double world_vec_fwd_x,
                                                         double world_vec_fwd_y,
                                                         double world_vec_left_x,
                                                         double world_vec_left_y,
                                                         const RobotObstacle2D &obs)
    {
        const double cos_r = std::cos(obs.world_yaw_robot_rad);
        const double sin_r = std::sin(obs.world_yaw_robot_rad);
        const double s_person_m = (world_pt_person_x_m - world_pt_nom_x_m) * world_vec_fwd_x +
                                  (world_pt_person_y_m - world_pt_nom_y_m) * world_vec_fwd_y;

        PathFrameInterval out{};
        out.s_min_m = std::numeric_limits<double>::infinity();
        out.s_max_m = -std::numeric_limits<double>::infinity();
        out.d_min_m = std::numeric_limits<double>::infinity();
        out.d_max_m = -std::numeric_limits<double>::infinity();

        constexpr double kSigns[2] = {-1.0, 1.0};
        for (double sx : kSigns)
        {
            const double robot_pt_c_x_m = obs.body_center_x_m + sx * obs.half_length_m;
            for (double sy : kSigns)
            {
                const double robot_pt_c_y_m = obs.body_center_y_m + sy * obs.half_width_m;
                // world_pt_corner = world_t_robot + world_R_robot * robot_pt_corner
                const double world_pt_c_x_m =
                    obs.world_t_robot_x_m + cos_r * robot_pt_c_x_m - sin_r * robot_pt_c_y_m;
                const double world_pt_c_y_m =
                    obs.world_t_robot_y_m + sin_r * robot_pt_c_x_m + cos_r * robot_pt_c_y_m;
                const double rel_x_m = world_pt_c_x_m - world_pt_nom_x_m;
                const double rel_y_m = world_pt_c_y_m - world_pt_nom_y_m;
                const double s_m = rel_x_m * world_vec_fwd_x + rel_y_m * world_vec_fwd_y - s_person_m;
                const double d_m = rel_x_m * world_vec_left_x + rel_y_m * world_vec_left_y;
                out.s_min_m = std::min(out.s_min_m, s_m);
                out.s_max_m = std::max(out.s_max_m, s_m);
                out.d_min_m = std::min(out.d_min_m, d_m);
                out.d_max_m = std::max(out.d_max_m, d_m);
            }
        }
        return out;
    }

    static double slewYawRad_(double current_yaw_rad, double target_yaw_rad, double max_delta_rad)
    {
        constexpr double kTwoPi = 6.28318530717958647692;
        const double diff_rad = std::remainder(target_yaw_rad - current_yaw_rad, kTwoPi);
        const double step_rad = std::clamp(diff_rad, -max_delta_rad, max_delta_rad);
        return std::remainder(current_yaw_rad + step_rad, kTwoPi);
    }

    static bool violatesAnyRobotBarrier_(double cur_world_x_m,
                                         double cur_world_y_m,
                                         double cand_world_x_m,
                                         double cand_world_y_m,
                                         double r_clear_m,
                                         const std::vector<RobotObstacle2D> &robots)
    {
        for (const auto &obs : robots)
        {
            if (!isRobotObstacleValid(obs)) continue;
            const double cur_dist_m = signedDistanceToRobotObb2D(cur_world_x_m, cur_world_y_m, obs);
            const double cand_dist_m = signedDistanceToRobotObb2D(cand_world_x_m, cand_world_y_m, obs);
            if (cand_dist_m < r_clear_m && cand_dist_m < cur_dist_m - 1e-9)
            {
                return true;
            }
        }
        return false;
    }

    void captureFirstStepRecord_(const std::vector<RobotObstacle2D> &robots)
    {
        if (first_step_record_.valid || !triggered_) return;
        if (last_sample_.paused || last_sample_.speed_mps <= 1e-9) return;
        const RobotObstacle2D *best_obs = nullptr;
        double                 best_dist_m = std::numeric_limits<double>::infinity();
        for (const auto &obs : robots)
        {
            if (!isRobotObstacleValid(obs)) continue;
            if (!cfg_.trigger_robot_models.empty() &&
                !matchesYieldRobotModelName(obs.model_name, cfg_.trigger_robot_models))
            {
                continue;
            }
            const double d = robotTriggerTargetDistanceM(world_pt_person_x_m_, world_pt_person_y_m_, obs, cfg_);
            if (std::isfinite(d) && d < best_dist_m)
            {
                best_dist_m = d;
                best_obs = &obs;
            }
        }
        if (best_obs != nullptr)
        {
            first_step_record_.valid = true;
            first_step_record_.target_distance_m = best_dist_m;
            first_step_record_.person_robot_distance_m =
                std::hypot(best_obs->world_t_robot_x_m - world_pt_person_x_m_,
                           best_obs->world_t_robot_y_m - world_pt_person_y_m_);
            first_step_record_.robot_x_m = best_obs->world_t_robot_x_m;
            first_step_record_.robot_y_m = best_obs->world_t_robot_y_m;
            first_step_record_.robot_name.assign(best_obs->model_name.data(), best_obs->model_name.size());
        }
        else if (trigger_record_.valid)
        {
            first_step_record_ = trigger_record_;
        }
    }

    void stepSingle_(double dt_s, const std::vector<RobotObstacle2D> &robots)
    {
        sim_time_s_ += dt_s;
        if (!triggered_)
        {
            const RobotObstacle2D *matched_obs = nullptr;
            double                 matched_dist_m = std::numeric_limits<double>::infinity();
            const bool             min_sim_ok =
                !(std::isfinite(cfg_.trigger_min_sim_s) && cfg_.trigger_min_sim_s > 0.0) ||
                (sim_time_s_ + 1e-9 >= cfg_.trigger_min_sim_s);

            for (const auto &obs : robots)
            {
                if (!isRobotObstacleValid(obs)) continue;
                if (!cfg_.trigger_robot_models.empty() &&
                    !matchesYieldRobotModelName(obs.model_name, cfg_.trigger_robot_models))
                {
                    continue;
                }

                bool line_crossed = true;
                if (cfg_.trigger_line_crossing && cfg_.has_trigger_line)
                {
                    double seg_t = 0.0;
                    const double cur_signed = pointToLineSignedDistance2D(
                        obs.world_t_robot_x_m, obs.world_t_robot_y_m,
                        cfg_.trigger_line_x1_m, cfg_.trigger_line_y1_m,
                        cfg_.trigger_line_x2_m, cfg_.trigger_line_y2_m,
                        &seg_t);
                    line_crossed = false;
                    if (std::isfinite(cur_signed))
                    {
                        const std::string key(obs.model_name.data(), obs.model_name.size());
                        auto it = prev_line_sides_.find(key);
                        if (it != prev_line_sides_.end())
                        {
                            const double prev_signed = it->second;
                            const bool in_span = !cfg_.trigger_line_is_segment || (seg_t >= -1e-6 && seg_t <= 1.0 + 1e-6);
                            const bool crossed_pos = (prev_signed < 0.0 && cur_signed >= 0.0);
                            const bool crossed_neg = (prev_signed > 0.0 && cur_signed <= 0.0);
                            if (in_span)
                            {
                                if (cfg_.trigger_line_cross_dir > 0)
                                    line_crossed = crossed_pos;
                                else if (cfg_.trigger_line_cross_dir < 0)
                                    line_crossed = crossed_neg;
                                else
                                    line_crossed = crossed_pos || crossed_neg;
                            }
                        }
                        prev_line_sides_[key] = cur_signed;
                    }
                }

                if (!trigger_armed_ || !min_sim_ok || !line_crossed) continue;

                if (robotMatchesWalkingTrigger(world_pt_person_x_m_, world_pt_person_y_m_, obs, cfg_))
                {
                    const double d = robotTriggerTargetDistanceM(world_pt_person_x_m_, world_pt_person_y_m_, obs, cfg_);
                    if (std::isfinite(d) && d < matched_dist_m)
                    {
                        matched_dist_m = d;
                        matched_obs = &obs;
                    }
                }
            }
            if (matched_obs != nullptr)
            {
                const double required_hold_s =
                    (std::isfinite(cfg_.trigger_hold_s) && cfg_.trigger_hold_s > 0.0) ? cfg_.trigger_hold_s : 0.0;
                trigger_hold_elapsed_s_ += dt_s;
                if (trigger_hold_elapsed_s_ + 1e-9 >= required_hold_s)
                {
                    triggered_ = true;
                    trigger_record_.valid = true;
                    trigger_record_.target_distance_m = matched_dist_m;
                    trigger_record_.person_robot_distance_m =
                        std::hypot(matched_obs->world_t_robot_x_m - world_pt_person_x_m_,
                                   matched_obs->world_t_robot_y_m - world_pt_person_y_m_);
                    trigger_record_.robot_x_m = matched_obs->world_t_robot_x_m;
                    trigger_record_.robot_y_m = matched_obs->world_t_robot_y_m;
                    trigger_record_.robot_name.assign(matched_obs->model_name.data(), matched_obs->model_name.size());
                }
            }
            else
            {
                trigger_hold_elapsed_s_ = 0.0;
            }
            if (!triggered_)
            {
                last_sample_.x_m = world_pt_person_x_m_;
                last_sample_.y_m = world_pt_person_y_m_;
                last_sample_.z_m = cfg_.z_m;
                last_sample_.yaw_rad = world_yaw_person_rad_;
                last_sample_.speed_mps = 0.0;
                last_sample_.paused = true;
                last_sample_.finished = false;
                last_sample_.left_hip_rad = 0.0;
                last_sample_.right_hip_rad = 0.0;
                last_sample_.left_shoulder_rad = 0.0;
                last_sample_.right_shoulder_rad = 0.0;
                return;
            }
        }

        if (!cfg_.yield_enabled && !cfg_.stop_on_robot_ahead)
        {
            path_time_s_ += dt_s;
            last_sample_ = trajectory_.sample(path_time_s_);
            world_pt_person_x_m_ = last_sample_.x_m;
            world_pt_person_y_m_ = last_sample_.y_m;
            world_yaw_person_rad_ = last_sample_.yaw_rad;
            captureFirstStepRecord_(robots);
            return;
        }

        if (cfg_.stop_on_robot_ahead)
        {
            stepStopWait_(dt_s, robots);
            return;
        }

        const WalkingPersonSample nom = trajectory_.sample(path_time_s_);
        const double dist_to_nom_m = std::hypot(nom.x_m - world_pt_person_x_m_, nom.y_m - world_pt_person_y_m_);
        if (nom.finished && std::abs(lateral_offset_m_) < 1e-3 && dist_to_nom_m < 1e-3)
        {
            current_speed_mps_ = 0.0;
            yield_state_ = WalkingYieldState::Nominal;
            last_sample_ = nom;
            world_pt_person_x_m_ = nom.x_m;
            world_pt_person_y_m_ = nom.y_m;
            world_yaw_person_rad_ = nom.yaw_rad;
            return;
        }

        const double world_vec_fwd_x = std::cos(nom.yaw_rad);
        const double world_vec_fwd_y = std::sin(nom.yaw_rad);
        const double world_vec_left_x = -world_vec_fwd_y;
        const double world_vec_left_y = world_vec_fwd_x;

        const double r_clear_m = cfg_.yield_person_radius_m + cfg_.yield_safety_margin_m;
        const double stop_buffer_m = r_clear_m + 0.18;
        const double lookahead_m = std::max(cfg_.yield_stop_radius_m, stop_buffer_m + 0.35);
        const double d_cur_m = (world_pt_person_x_m_ - nom.x_m) * world_vec_left_x +
                               (world_pt_person_y_m_ - nom.y_m) * world_vec_left_y;

        // Nominal dwell pause or in-place turn: advance timer without snapping back into an occupying robot.
        if ((nom.paused || nom.turning) && !nom.finished)
        {
            bool robot_occupies_nom = false;
            for (const auto &obs : robots)
            {
                if (!isRobotObstacleValid(obs)) continue;
                if (signedDistanceToRobotObb2D(nom.x_m, nom.y_m, obs) < r_clear_m + 0.10)
                {
                    robot_occupies_nom = true;
                    break;
                }
            }
            path_time_s_ += dt_s;
            current_speed_mps_ = 0.0;
            if (!robot_occupies_nom && std::abs(lateral_offset_m_) < 1e-3 && dist_to_nom_m < 1e-3)
            {
                world_yaw_person_rad_ =
                    nom.turning ? nom.yaw_rad : slewYawRad_(world_yaw_person_rad_, nom.yaw_rad, 4.5 * dt_s);
                last_sample_ = nom;
                last_sample_.yaw_rad = world_yaw_person_rad_;
                return;
            }
            if (robot_occupies_nom)
            {
                last_sample_.x_m = world_pt_person_x_m_;
                last_sample_.y_m = world_pt_person_y_m_;
                last_sample_.z_m = cfg_.z_m;
                last_sample_.yaw_rad = world_yaw_person_rad_;
                last_sample_.speed_mps = 0.0;
                last_sample_.paused = true;
                last_sample_.finished = false;
                last_sample_.left_hip_rad = 0.0;
                last_sample_.right_hip_rad = 0.0;
                last_sample_.left_shoulder_rad = 0.0;
                last_sample_.right_shoulder_rad = 0.0;
                return;
            }
        }

        bool blocked_on_cur_lane = false;
        double min_s_front_cur_m = std::numeric_limits<double>::infinity();
        bool any_robot_near_nominal = false;
        double union_d_min_m = std::numeric_limits<double>::infinity();
        double union_d_max_m = -std::numeric_limits<double>::infinity();

        for (const auto &obs : robots)
        {
            if (!isRobotObstacleValid(obs)) continue;
            const PathFrameInterval iv = projectRobotObbInPathFrame_(
                nom.x_m,
                nom.y_m,
                world_pt_person_x_m_,
                world_pt_person_y_m_,
                world_vec_fwd_x,
                world_vec_fwd_y,
                world_vec_left_x,
                world_vec_left_y,
                obs);

            if (iv.s_max_m >= -r_clear_m && iv.s_min_m <= lookahead_m &&
                d_cur_m >= (iv.d_min_m - r_clear_m) && d_cur_m <= (iv.d_max_m + r_clear_m))
            {
                blocked_on_cur_lane = true;
                min_s_front_cur_m = std::min(min_s_front_cur_m, iv.s_min_m);
            }

            if (iv.s_max_m >= -(r_clear_m + 0.30) && iv.s_min_m <= lookahead_m)
            {
                const double lo_band = std::min(0.0, d_cur_m) - 0.05;
                const double hi_band = std::max(0.0, d_cur_m) + 0.05;
                if ((iv.d_max_m + r_clear_m) >= lo_band && (iv.d_min_m - r_clear_m) <= hi_band)
                {
                    any_robot_near_nominal = true;
                    union_d_min_m = std::min(union_d_min_m, iv.d_min_m);
                    union_d_max_m = std::max(union_d_max_m, iv.d_max_m);
                }
            }
        }

        auto speedFromClearance = [&](double s_front_m) -> double {
            if (s_front_m <= stop_buffer_m) return 0.0;
            const double span_m = std::max(1e-3, lookahead_m - stop_buffer_m);
            const double frac = std::clamp((s_front_m - stop_buffer_m) / span_m, 0.0, 1.0);
            return cfg_.speed_mps * frac;
        };

        double target_speed_mps = cfg_.speed_mps;
        switch (yield_state_)
        {
            case WalkingYieldState::Nominal:
                if (blocked_on_cur_lane)
                {
                    yield_state_ = WalkingYieldState::Yielding;
                    target_speed_mps = speedFromClearance(min_s_front_cur_m);
                }
                else
                {
                    target_lateral_offset_m_ = 0.0;
                    wait_elapsed_s_ = 0.0;
                }
                break;

            case WalkingYieldState::Yielding:
                if (!blocked_on_cur_lane)
                {
                    wait_elapsed_s_ = 0.0;
                    target_lateral_offset_m_ = 0.0;
                    yield_state_ = WalkingYieldState::Nominal;
                    target_speed_mps = cfg_.speed_mps;
                }
                else
                {
                    target_speed_mps = speedFromClearance(min_s_front_cur_m);
                    if (current_speed_mps_ <= 0.05)
                    {
                        wait_elapsed_s_ += dt_s;
                    }
                    if (wait_elapsed_s_ >= cfg_.yield_wait_before_detour_s && any_robot_near_nominal)
                    {
                        const double d_left_req =
                            std::max(cfg_.yield_detour_offset_m, union_d_max_m + r_clear_m + 0.12);
                        const double d_right_req =
                            std::min(-cfg_.yield_detour_offset_m, union_d_min_m - r_clear_m - 0.12);
                        const bool has_corridor = (cfg_.yield_corridor_half_width_m > 0.0);
                        const bool left_ok = !has_corridor || (d_left_req <= cfg_.yield_corridor_half_width_m + 1e-9);
                        const bool right_ok =
                            !has_corridor || (-d_right_req <= cfg_.yield_corridor_half_width_m + 1e-9);
                        if (left_ok || right_ok)
                        {
                            if (left_ok && right_ok)
                            {
                                detour_sign_ = (std::abs(d_left_req) <= std::abs(d_right_req)) ? 1.0 : -1.0;
                            }
                            else
                            {
                                detour_sign_ = left_ok ? 1.0 : -1.0;
                            }
                            target_lateral_offset_m_ = (detour_sign_ > 0.0) ? d_left_req : d_right_req;
                            yield_state_ = WalkingYieldState::Detouring;
                            target_speed_mps = 0.0;
                        }
                    }
                }
                break;

            case WalkingYieldState::Detouring:
                if (any_robot_near_nominal)
                {
                    const double req_offset_m =
                        (detour_sign_ > 0.0)
                            ? std::max(cfg_.yield_detour_offset_m, union_d_max_m + r_clear_m + 0.12)
                            : std::min(-cfg_.yield_detour_offset_m, union_d_min_m - r_clear_m - 0.12);
                    if (cfg_.yield_corridor_half_width_m <= 0.0 ||
                        std::abs(req_offset_m) <= cfg_.yield_corridor_half_width_m + 1e-9)
                    {
                        target_lateral_offset_m_ = req_offset_m;
                    }
                    if (blocked_on_cur_lane && min_s_front_cur_m <= stop_buffer_m + 0.15)
                    {
                        target_speed_mps = 0.0;
                    }
                    else if (blocked_on_cur_lane)
                    {
                        target_speed_mps = speedFromClearance(min_s_front_cur_m);
                    }
                    else
                    {
                        target_speed_mps = cfg_.speed_mps;
                    }
                }
                else
                {
                    target_lateral_offset_m_ = 0.0;
                    target_speed_mps = cfg_.speed_mps;
                    if (std::abs(lateral_offset_m_) < 1e-3 && std::abs(d_cur_m) < 0.02)
                    {
                        lateral_offset_m_ = 0.0;
                        wait_elapsed_s_ = 0.0;
                        yield_state_ = WalkingYieldState::Nominal;
                    }
                }
                break;
        }

        if (nom.finished || nom.paused)
        {
            target_speed_mps = 0.0;
        }

        if (target_speed_mps < current_speed_mps_)
        {
            current_speed_mps_ = std::max(target_speed_mps, current_speed_mps_ - cfg_.yield_decel_mps2 * dt_s);
        }
        else
        {
            current_speed_mps_ = std::min(target_speed_mps, current_speed_mps_ + cfg_.yield_accel_mps2 * dt_s);
        }

        const double max_d_lat_m = cfg_.yield_lateral_speed_mps * dt_s;
        const double cand_lateral_offset_m =
            lateral_offset_m_ + std::clamp(target_lateral_offset_m_ - lateral_offset_m_, -max_d_lat_m, max_d_lat_m);

        double cand_path_time_s = path_time_s_ + dt_s * (current_speed_mps_ / cfg_.speed_mps);
        const WalkingPersonSample cand_nom = trajectory_.sample(cand_path_time_s);
        const double cand_left_x = -std::sin(cand_nom.yaw_rad);
        const double cand_left_y = std::cos(cand_nom.yaw_rad);
        const double desired_world_x_m = cand_nom.x_m + cand_lateral_offset_m * cand_left_x;
        const double desired_world_y_m = cand_nom.y_m + cand_lateral_offset_m * cand_left_y;

        const double max_step_m = std::max(cfg_.speed_mps, cfg_.yield_lateral_speed_mps) * 1.35 * dt_s;
        auto clampWorldStep = [&](double dst_x_m, double dst_y_m, double &out_x_m, double &out_y_m) {
            double dx_m = dst_x_m - world_pt_person_x_m_;
            double dy_m = dst_y_m - world_pt_person_y_m_;
            const double dist_m = std::hypot(dx_m, dy_m);
            if (dist_m > max_step_m && dist_m > 1e-9)
            {
                const double scale = max_step_m / dist_m;
                dx_m *= scale;
                dy_m *= scale;
            }
            out_x_m = world_pt_person_x_m_ + dx_m;
            out_y_m = world_pt_person_y_m_ + dy_m;
        };

        double cand_world_x_m = world_pt_person_x_m_;
        double cand_world_y_m = world_pt_person_y_m_;
        clampWorldStep(desired_world_x_m, desired_world_y_m, cand_world_x_m, cand_world_y_m);

        double next_lateral_offset_m = cand_lateral_offset_m;
        if (violatesAnyRobotBarrier_(
                world_pt_person_x_m_, world_pt_person_y_m_, cand_world_x_m, cand_world_y_m, r_clear_m, robots))
        {
            // Fallback to lateral-only sidestep at fixed path_time_s_ before halting.
            double lat_only_x_m = world_pt_person_x_m_;
            double lat_only_y_m = world_pt_person_y_m_;
            clampWorldStep(nom.x_m + cand_lateral_offset_m * world_vec_left_x,
                           nom.y_m + cand_lateral_offset_m * world_vec_left_y,
                           lat_only_x_m,
                           lat_only_y_m);
            cand_path_time_s = path_time_s_;
            current_speed_mps_ = 0.0;
            if (!violatesAnyRobotBarrier_(
                    world_pt_person_x_m_, world_pt_person_y_m_, lat_only_x_m, lat_only_y_m, r_clear_m, robots))
            {
                cand_world_x_m = lat_only_x_m;
                cand_world_y_m = lat_only_y_m;
            }
            else
            {
                cand_world_x_m = world_pt_person_x_m_;
                cand_world_y_m = world_pt_person_y_m_;
                next_lateral_offset_m = lateral_offset_m_;
            }
        }

        const double actual_dx_m = cand_world_x_m - world_pt_person_x_m_;
        const double actual_dy_m = cand_world_y_m - world_pt_person_y_m_;
        const double actual_dist_m = std::hypot(actual_dx_m, actual_dy_m);
        const double actual_speed_mps = (dt_s > 1e-9) ? (actual_dist_m / dt_s) : 0.0;

        world_pt_person_x_m_ = cand_world_x_m;
        world_pt_person_y_m_ = cand_world_y_m;
        path_time_s_ = cand_path_time_s;
        lateral_offset_m_ = next_lateral_offset_m;
        gait_dist_m_ += actual_dist_m;

        const double desired_yaw_rad =
            (actual_dist_m > 1e-5) ? std::atan2(actual_dy_m, actual_dx_m) : cand_nom.yaw_rad;
        world_yaw_person_rad_ = slewYawRad_(world_yaw_person_rad_, desired_yaw_rad, 4.5 * dt_s);

        WalkingPersonSample out{};
        out.x_m = world_pt_person_x_m_;
        out.y_m = world_pt_person_y_m_;
        out.z_m = cfg_.z_m;
        out.yaw_rad = world_yaw_person_rad_;
        out.speed_mps = actual_speed_mps;
        out.paused = (actual_speed_mps < 0.02);
        out.finished = (cand_nom.finished && std::abs(lateral_offset_m_) < 1e-3 &&
                        std::hypot(cand_nom.x_m - world_pt_person_x_m_, cand_nom.y_m - world_pt_person_y_m_) < 1e-3);

        const double speed_ratio = std::clamp(actual_speed_mps / cfg_.speed_mps, 0.0, 1.0);
        if (speed_ratio >= 0.02)
        {
            constexpr double kTwoPi = 6.28318530717958647692;
            const double phase_rad = kTwoPi * gait_dist_m_ / cfg_.stride_length_m;
            const double s = std::sin(phase_rad) * speed_ratio;
            out.left_hip_rad = cfg_.max_leg_swing_rad * s;
            out.right_hip_rad = -cfg_.max_leg_swing_rad * s;
            out.left_shoulder_rad = -cfg_.max_arm_swing_rad * s;
            out.right_shoulder_rad = cfg_.max_arm_swing_rad * s;
        }
        last_sample_ = out;
        captureFirstStepRecord_(robots);
    }

    // Pure stop-and-wait mode: stop on the person's own walking line when any robot's true body
    // stands within stop_ahead_distance_m ahead, wait without detouring, and walk on when free.
    void stepStopWait_(double dt_s, const std::vector<RobotObstacle2D> &robots)
    {
        const WalkingPersonSample nom = trajectory_.sample(path_time_s_);
        if (nom.finished)
        {
            current_speed_mps_ = 0.0;
            yield_state_ = WalkingYieldState::Nominal;
            last_sample_ = nom;
            world_pt_person_x_m_ = nom.x_m;
            world_pt_person_y_m_ = nom.y_m;
            world_yaw_person_rad_ = nom.yaw_rad;
            return;
        }
        if (nom.paused || nom.turning)
        {
            path_time_s_ += dt_s;
            current_speed_mps_ = 0.0;
            yield_state_ = WalkingYieldState::Nominal;
            last_sample_ = nom;
            world_pt_person_x_m_ = nom.x_m;
            world_pt_person_y_m_ = nom.y_m;
            world_yaw_person_rad_ = nom.yaw_rad;
            return;
        }

        const double fwd_x = std::cos(nom.yaw_rad);
        const double fwd_y = std::sin(nom.yaw_rad);
        const double left_x = -fwd_y;
        const double left_y = fwd_x;
        const double p_front =
            (cfg_.person_front_extent_m > 0.0) ? cfg_.person_front_extent_m : cfg_.yield_person_radius_m;
        const double p_half_w =
            (cfg_.person_half_width_m > 0.0) ? cfg_.person_half_width_m : cfg_.yield_person_radius_m;

        double min_gap_s_m = std::numeric_limits<double>::infinity();
        for (const auto &obs : robots)
        {
            if (!isRobotObstacleValid(obs)) continue;
            const PathFrameInterval iv = projectRobotObbInPathFrame_(
                nom.x_m, nom.y_m, nom.x_m, nom.y_m, fwd_x, fwd_y, left_x, left_y, obs);
            const bool on_line =
                (iv.s_max_m >= -p_front) && (iv.d_min_m <= p_half_w) && (iv.d_max_m >= -p_half_w);
            if (!on_line) continue;
            min_gap_s_m = std::min(min_gap_s_m, iv.s_min_m - p_front);
        }

        const double decel = cfg_.yield_decel_mps2;
        const double brake_dist_m = (current_speed_mps_ * current_speed_mps_) / (2.0 * decel);
        const bool was_waiting = (yield_state_ == WalkingYieldState::Yielding);
        const double stop_thresh_m =
            cfg_.stop_ahead_distance_m + std::max(brake_dist_m, was_waiting ? cfg_.stop_release_hysteresis_m : 0.0);
        const bool blocked = std::isfinite(min_gap_s_m) && (min_gap_s_m <= stop_thresh_m);

        const double ref_speed_mps = (nom.speed_mps > 1e-3) ? nom.speed_mps : cfg_.speed_mps;
        if (blocked)
        {
            yield_state_ = WalkingYieldState::Yielding;
            if (min_gap_s_m <= 0.02)
            {
                current_speed_mps_ = 0.0;
            }
            else
            {
                const double eff_decel = (min_gap_s_m < cfg_.stop_ahead_distance_m) ? (2.0 * decel) : decel;
                current_speed_mps_ = std::max(0.0, current_speed_mps_ - eff_decel * dt_s);
            }
            if (current_speed_mps_ > 0.0)
            {
                path_time_s_ += dt_s * (current_speed_mps_ / ref_speed_mps);
            }
        }
        else
        {
            yield_state_ = WalkingYieldState::Nominal;
            const double target_speed_mps = ref_speed_mps;
            current_speed_mps_ = std::min(target_speed_mps, current_speed_mps_ + cfg_.yield_accel_mps2 * dt_s);
            if (current_speed_mps_ >= target_speed_mps - 1e-6)
            {
                path_time_s_ += dt_s;
            }
            else
            {
                path_time_s_ += dt_s * (current_speed_mps_ / ref_speed_mps);
            }
        }

        const WalkingPersonSample next_nom = trajectory_.sample(path_time_s_);
        const double step_dist_m = std::hypot(next_nom.x_m - world_pt_person_x_m_, next_nom.y_m - world_pt_person_y_m_);
        const double actual_speed_mps = (dt_s > 1e-9) ? (step_dist_m / dt_s) : 0.0;
        world_pt_person_x_m_ = next_nom.x_m;
        world_pt_person_y_m_ = next_nom.y_m;
        world_yaw_person_rad_ = next_nom.yaw_rad;
        gait_dist_m_ += step_dist_m;

        WalkingPersonSample out{};
        out.x_m = world_pt_person_x_m_;
        out.y_m = world_pt_person_y_m_;
        out.z_m = cfg_.z_m;
        out.yaw_rad = world_yaw_person_rad_;
        out.speed_mps = (blocked && current_speed_mps_ < 0.02) ? 0.0 : actual_speed_mps;
        out.paused = (out.speed_mps < 0.02);
        out.finished = next_nom.finished;

        const double speed_ratio = std::clamp(out.speed_mps / cfg_.speed_mps, 0.0, 1.0);
        if (!out.paused && speed_ratio >= 0.02)
        {
            constexpr double kTwoPi = 6.28318530717958647692;
            const double phase_rad = kTwoPi * gait_dist_m_ / cfg_.stride_length_m;
            const double s = std::sin(phase_rad) * speed_ratio;
            out.left_hip_rad = cfg_.max_leg_swing_rad * s;
            out.right_hip_rad = -cfg_.max_leg_swing_rad * s;
            out.left_shoulder_rad = -cfg_.max_arm_swing_rad * s;
            out.right_shoulder_rad = cfg_.max_arm_swing_rad * s;
        }
        last_sample_ = out;
        captureFirstStepRecord_(robots);
    }

    WalkingPersonConfig cfg_{};
    WalkingPersonTrajectory trajectory_{};
    bool valid_ = false;
    double sim_time_s_ = 0.0;
    double path_time_s_ = 0.0;
    double current_speed_mps_ = 0.0;
    double lateral_offset_m_ = 0.0;
    double target_lateral_offset_m_ = 0.0;
    double detour_sign_ = 1.0;
    double wait_elapsed_s_ = 0.0;
    double gait_dist_m_ = 0.0;
    double world_pt_person_x_m_ = 0.0;
    double world_pt_person_y_m_ = 0.0;
    double world_yaw_person_rad_ = 0.0;
    WalkingYieldState yield_state_ = WalkingYieldState::Nominal;
    bool triggered_ = true;
    bool initial_trigger_armed_ = true;
    bool trigger_armed_ = true;
    double trigger_hold_elapsed_s_ = 0.0;
    std::unordered_map<std::string, double> prev_line_sides_;
    WalkingPersonTriggerRecord trigger_record_{};
    WalkingPersonTriggerRecord first_step_record_{};
    WalkingPersonSample last_sample_{};
};

}  // namespace gazebo_sim
