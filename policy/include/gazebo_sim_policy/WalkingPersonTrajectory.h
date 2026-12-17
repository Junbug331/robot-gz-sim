#pragma once

// Pure C++17 deterministic kinematic waypoint trajectory and gait oscillator
// for WalkingPersonPlugin (ROS-free and Gazebo-free so host and simulator
// ctest share one implementation).

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace gazebo_sim
{

struct WalkingWaypoint2D
{
    double x_m = 0.0;
    double y_m = 0.0;
    double pause_s = 0.0;
    bool has_dwell_yaw = false;
    double dwell_yaw_rad = 0.0;
};

// Parse `<waypoint>` text in 2-field (`x y`), 3-field (`x y pause_s`),
// or 4-field (`x y yaw_rad dwell_s`) format.
inline bool parseWalkingWaypointLine(const std::string &text, WalkingWaypoint2D &out)
{
    std::istringstream iss(text);
    std::vector<double> vals;
    vals.reserve(4);
    double v = 0.0;
    while (iss >> v)
    {
        if (!std::isfinite(v) || vals.size() >= 4)
        {
            return false;
        }
        vals.push_back(v);
    }
    if (!iss.eof() || vals.size() < 2)
    {
        return false;
    }
    if (vals.size() == 2)
    {
        out = WalkingWaypoint2D{vals[0], vals[1], 0.0, false, 0.0};
        return true;
    }
    if (vals.size() == 3)
    {
        if (vals[2] < 0.0) return false;
        out = WalkingWaypoint2D{vals[0], vals[1], vals[2], false, 0.0};
        return true;
    }
    if (vals[3] < 0.0) return false;
    out = WalkingWaypoint2D{vals[0], vals[1], vals[3], true, vals[2]};
    return true;
}

struct WalkingPersonConfig
{
    double speed_mps = 1.0;
    double stride_length_m = 1.30;
    double max_leg_swing_rad = 0.35;
    double max_arm_swing_rad = 0.25;
    double gait_taper_m = 0.15;
    double z_m = 0.0;
    bool loop = true;
    std::vector<WalkingWaypoint2D> waypoints;

    // Opt-in reactive pedestrian yield, detour, and proximity step-out parameters.
    bool yield_enabled = false;
    double yield_stop_radius_m = 1.15;
    double yield_detour_offset_m = 0.95;
    double yield_robot_half_length_m = 0.68;
    double yield_robot_half_width_m = 0.36;
    double yield_wait_before_detour_s = 1.5;
    double yield_corridor_half_width_m = 0.0;
    double yield_person_radius_m = 0.32;
    double yield_safety_margin_m = 0.12;
    double yield_decel_mps2 = 2.5;
    double yield_accel_mps2 = 1.8;
    double yield_lateral_speed_mps = 0.75;
    double trigger_robot_within_m = 0.0;
    std::vector<std::string> yield_robot_models;
};

struct RobotObstacle2D
{
    double world_t_robot_x_m = 0.0;
    double world_t_robot_y_m = 0.0;
    double world_yaw_robot_rad = 0.0;
    double half_length_m = 0.68;
    double half_width_m = 0.36;
};

inline std::vector<std::string> defaultYieldRobotModelNames()
{
    return {
        "lifter_amr",
        "trolley_cart",
        "moons",
        "leadshine1",
        "generic_diff_drive",
        "ulamr_a600_vesc",
        "smart_cart",
        "kt_cart",
        "leadshine2",
        "leadshine3",
        "arm_amr",
        "dual_lidar_amr",
        "compact_amr_wb474",
        "compact_amr_wb461",
        "tb3_burger_omx",
        "tb3_pi_omx",
        "tb3_pi_so101",
    };
}

// Parse comma-separated robot model names; returns default list when empty.
inline std::vector<std::string> parseYieldRobotModelNames(const std::string &csv)
{
    std::vector<std::string> out;
    std::size_t start = 0;
    while (start <= csv.size())
    {
        const std::size_t comma = csv.find(',', start);
        const std::size_t end = (comma == std::string::npos) ? csv.size() : comma;
        std::size_t b = start;
        std::size_t e = end;
        while (b < e && std::isspace(static_cast<unsigned char>(csv[b]))) ++b;
        while (e > b && std::isspace(static_cast<unsigned char>(csv[e - 1]))) --e;
        if (e > b)
        {
            out.emplace_back(csv.substr(b, e - b));
        }
        if (comma == std::string::npos) break;
        start = comma + 1;
    }
    if (out.empty())
    {
        return defaultYieldRobotModelNames();
    }
    return out;
}

inline bool matchesYieldRobotModelName(const std::string &model_name,
                                       const std::vector<std::string> &allowed_names)
{
    if (model_name.empty()) return false;
    for (const auto &allowed : allowed_names)
    {
        if (allowed.empty()) continue;
        if (model_name == allowed) return true;
        if (model_name.size() > allowed.size() + 1 &&
            model_name.compare(0, allowed.size(), allowed) == 0 &&
            (model_name[allowed.size()] == '_' || model_name[allowed.size()] == '-'))
        {
            return true;
        }
    }
    return false;
}

inline bool isRobotObstacleValid(const RobotObstacle2D &obs)
{
    return std::isfinite(obs.world_t_robot_x_m) &&
           std::isfinite(obs.world_t_robot_y_m) &&
           std::isfinite(obs.world_yaw_robot_rad) &&
           std::isfinite(obs.half_length_m) && obs.half_length_m > 0.0 &&
           std::isfinite(obs.half_width_m) && obs.half_width_m > 0.0;
}

// Signed Euclidean distance from world_pt_query to rotated robot OBB (<= 0 inside footprint).
inline double signedDistanceToRobotObb2D(double world_pt_query_x_m,
                                         double world_pt_query_y_m,
                                         const RobotObstacle2D &obs)
{
    const double world_dx_m = world_pt_query_x_m - obs.world_t_robot_x_m;
    const double world_dy_m = world_pt_query_y_m - obs.world_t_robot_y_m;
    const double cos_yaw = std::cos(obs.world_yaw_robot_rad);
    const double sin_yaw = std::sin(obs.world_yaw_robot_rad);
    // robot_pt_query = robot_R_world * (world_pt_query - world_t_robot)
    const double robot_pt_query_x_m = cos_yaw * world_dx_m + sin_yaw * world_dy_m;
    const double robot_pt_query_y_m = -sin_yaw * world_dx_m + cos_yaw * world_dy_m;
    const double excess_x_m = std::abs(robot_pt_query_x_m) - obs.half_length_m;
    const double excess_y_m = std::abs(robot_pt_query_y_m) - obs.half_width_m;
    if (excess_x_m > 0.0 || excess_y_m > 0.0)
    {
        return std::hypot(std::max(excess_x_m, 0.0), std::max(excess_y_m, 0.0));
    }
    return std::max(excess_x_m, excess_y_m);
}

struct WalkingPersonSample
{
    double x_m = 0.0;
    double y_m = 0.0;
    double z_m = 0.0;
    double yaw_rad = 0.0;
    double speed_mps = 0.0;
    double left_hip_rad = 0.0;
    double right_hip_rad = 0.0;
    double left_shoulder_rad = 0.0;
    double right_shoulder_rad = 0.0;
    bool paused = false;
    bool finished = false;
};

inline bool walkingPersonSampleMatches(const WalkingPersonSample &a,
                                       const WalkingPersonSample &b,
                                       double eps = 1e-6)
{
    return std::abs(a.x_m - b.x_m) < eps &&
           std::abs(a.y_m - b.y_m) < eps &&
           std::abs(a.z_m - b.z_m) < eps &&
           std::abs(a.yaw_rad - b.yaw_rad) < eps &&
           std::abs(a.left_hip_rad - b.left_hip_rad) < eps &&
           std::abs(a.right_hip_rad - b.right_hip_rad) < eps &&
           std::abs(a.left_shoulder_rad - b.left_shoulder_rad) < eps &&
           std::abs(a.right_shoulder_rad - b.right_shoulder_rad) < eps;
}

inline bool walkingPersonPoseDrifted(const WalkingPersonSample &cmd,
                                     double actual_world_x_m,
                                     double actual_world_y_m,
                                     double actual_world_z_m,
                                     double actual_world_yaw_rad,
                                     double pos_tol_m = 1e-4,
                                     double yaw_tol_rad = 1e-4)
{
    if (!std::isfinite(actual_world_x_m) || !std::isfinite(actual_world_y_m) ||
        !std::isfinite(actual_world_z_m) || !std::isfinite(actual_world_yaw_rad))
    {
        return true;
    }
    const double dx_m = actual_world_x_m - cmd.x_m;
    const double dy_m = actual_world_y_m - cmd.y_m;
    const double dz_m = actual_world_z_m - cmd.z_m;
    if ((dx_m * dx_m + dy_m * dy_m + dz_m * dz_m) > (pos_tol_m * pos_tol_m))
    {
        return true;
    }
    constexpr double kTwoPi = 6.28318530717958647692;
    const double dyaw_rad = std::remainder(actual_world_yaw_rad - cmd.yaw_rad, kTwoPi);
    return std::abs(dyaw_rad) > yaw_tol_rad;
}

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
        valid_ = false;
        error_.clear();
        phases_.clear();
        total_period_s_ = 0.0;
        loop_ = cfg.loop;
        cfg_ = cfg;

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
            !std::isfinite(cfg.z_m))
        {
            error_ = "gait and z parameters must be finite and non-negative";
            return false;
        }
        if (!std::isfinite(cfg.yield_stop_radius_m) || cfg.yield_stop_radius_m < 0.0 ||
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
            !std::isfinite(cfg.trigger_robot_within_m) || cfg.trigger_robot_within_m < 0.0)
        {
            error_ = "yield and trigger parameters must be finite and within valid bounds";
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
                (wp.has_dwell_yaw && !std::isfinite(wp.dwell_yaw_rad)))
            {
                error_ = "waypoint " + std::to_string(i) + " has non-finite coordinate/yaw or negative pause_s";
                return false;
            }
        }

        // Determine the first non-zero segment yaw so initial dwell faces the outgoing path.
        double current_yaw_rad = 0.0;
        bool has_nonzero_segment = false;
        const std::size_t n = cfg.waypoints.size();
        const std::size_t seg_count = cfg.loop ? n : (n - 1);
        for (std::size_t i = 0; i < seg_count; ++i)
        {
            const auto &a = cfg.waypoints[i];
            const auto &b = cfg.waypoints[(i + 1) % n];
            const double dx = b.x_m - a.x_m;
            const double dy = b.y_m - a.y_m;
            if (std::hypot(dx, dy) > 1e-9)
            {
                current_yaw_rad = std::atan2(dy, dx);
                has_nonzero_segment = true;
                break;
            }
        }
        if (!has_nonzero_segment)
        {
            error_ = "waypoints define zero total travel distance";
            return false;
        }

        double t_cursor = 0.0;
        double walk_dist_m = 0.0;
        for (std::size_t i = 0; i < seg_count; ++i)
        {
            const auto &a = cfg.waypoints[i];
            const auto &b = cfg.waypoints[(i + 1) % n];
            const double dx = b.x_m - a.x_m;
            const double dy = b.y_m - a.y_m;
            const double len_m = std::hypot(dx, dy);
            const double seg_yaw_rad = (len_m > 1e-9) ? std::atan2(dy, dx) : current_yaw_rad;

            if (a.pause_s > 0.0)
            {
                Phase p{};
                p.t_start_s = t_cursor;
                p.duration_s = a.pause_s;
                p.x0_m = a.x_m;
                p.y0_m = a.y_m;
                p.x1_m = a.x_m;
                p.y1_m = a.y_m;
                p.yaw_rad = a.has_dwell_yaw ? a.dwell_yaw_rad : ((i == 0) ? seg_yaw_rad : current_yaw_rad);
                p.length_m = 0.0;
                p.walk_dist_start_m = walk_dist_m;
                p.paused = true;
                phases_.push_back(p);
                t_cursor += a.pause_s;
            }

            if (len_m > 1e-9)
            {
                Phase p{};
                p.t_start_s = t_cursor;
                p.duration_s = len_m / cfg.speed_mps;
                p.x0_m = a.x_m;
                p.y0_m = a.y_m;
                p.x1_m = b.x_m;
                p.y1_m = b.y_m;
                p.yaw_rad = seg_yaw_rad;
                p.length_m = len_m;
                p.walk_dist_start_m = walk_dist_m;
                p.paused = false;
                phases_.push_back(p);
                t_cursor += p.duration_s;
                walk_dist_m += len_m;
                current_yaw_rad = seg_yaw_rad;
            }
        }

        const double last_yaw_rad = cfg.waypoints.back().has_dwell_yaw
                                        ? cfg.waypoints.back().dwell_yaw_rad
                                        : current_yaw_rad;
        if (!cfg.loop && cfg.waypoints.back().pause_s > 0.0)
        {
            const auto &last = cfg.waypoints.back();
            Phase p{};
            p.t_start_s = t_cursor;
            p.duration_s = last.pause_s;
            p.x0_m = last.x_m;
            p.y0_m = last.y_m;
            p.x1_m = last.x_m;
            p.y1_m = last.y_m;
            p.yaw_rad = last_yaw_rad;
            p.length_m = 0.0;
            p.walk_dist_start_m = walk_dist_m;
            p.paused = true;
            phases_.push_back(p);
            t_cursor += last.pause_s;
        }

        total_period_s_ = t_cursor;
        final_x_m_ = cfg.waypoints.back().x_m;
        final_y_m_ = cfg.waypoints.back().y_m;
        final_yaw_rad_ = last_yaw_rad;
        valid_ = (total_period_s_ > 0.0 && !phases_.empty());
        if (!valid_)
        {
            error_ = "trajectory has zero total duration";
        }
        return valid_;
    }

    bool valid() const { return valid_; }
    const std::string &error() const { return error_; }
    double totalPeriodSec() const { return total_period_s_; }
    const WalkingPersonConfig &config() const { return cfg_; }

    WalkingPersonSample sample(double sim_time_s) const
    {
        WalkingPersonSample out{};
        out.z_m = cfg_.z_m;
        if (!valid_)
        {
            out.paused = true;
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
            out.x_m = final_x_m_;
            out.y_m = final_y_m_;
            out.yaw_rad = final_yaw_rad_;
            out.speed_mps = 0.0;
            out.paused = true;
            out.finished = true;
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

        const double local_t = std::clamp(t - active->t_start_s, 0.0, active->duration_s);
        out.yaw_rad = active->yaw_rad;
        if (active->paused || active->duration_s <= 0.0)
        {
            out.x_m = active->x0_m;
            out.y_m = active->y0_m;
            out.speed_mps = 0.0;
            out.paused = true;
            out.finished = false;
            return out;
        }

        const double alpha = local_t / active->duration_s;
        out.x_m = active->x0_m + (active->x1_m - active->x0_m) * alpha;
        out.y_m = active->y0_m + (active->y1_m - active->y0_m) * alpha;
        out.speed_mps = cfg_.speed_mps;
        out.paused = false;
        out.finished = false;

        // Smooth cosine taper at segment ends so limb angles start/end at neutral 0 rad.
        const double dist_along_seg = active->length_m * alpha;
        const double dist_to_end = active->length_m - dist_along_seg;
        double envelope = 1.0;
        if (cfg_.gait_taper_m > 1e-9)
        {
            const double edge_m = std::min(dist_along_seg, dist_to_end);
            if (edge_m < cfg_.gait_taper_m)
            {
                constexpr double kPi = 3.14159265358979323846;
                envelope = 0.5 * (1.0 - std::cos(kPi * edge_m / cfg_.gait_taper_m));
            }
        }

        constexpr double kTwoPi = 6.28318530717958647692;
        const double phase_rad = kTwoPi * (active->walk_dist_start_m + dist_along_seg) / cfg_.stride_length_m;
        const double s = std::sin(phase_rad) * envelope;
        out.left_hip_rad = cfg_.max_leg_swing_rad * s;
        out.right_hip_rad = -cfg_.max_leg_swing_rad * s;
        out.left_shoulder_rad = -cfg_.max_arm_swing_rad * s;
        out.right_shoulder_rad = cfg_.max_arm_swing_rad * s;
        return out;
    }

private:
    struct Phase
    {
        double t_start_s = 0.0;
        double duration_s = 0.0;
        double x0_m = 0.0;
        double y0_m = 0.0;
        double x1_m = 0.0;
        double y1_m = 0.0;
        double yaw_rad = 0.0;
        double length_m = 0.0;
        double walk_dist_start_m = 0.0;
        bool paused = false;
    };

    WalkingPersonConfig cfg_{};
    std::vector<Phase> phases_;
    double total_period_s_ = 0.0;
    double final_x_m_ = 0.0;
    double final_y_m_ = 0.0;
    double final_yaw_rad_ = 0.0;
    bool loop_ = true;
    bool valid_ = false;
    std::string error_;
};

enum class WalkingYieldState
{
    Nominal = 0,
    Yielding = 1,
    Detouring = 2,
};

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
        triggered_ = !(cfg_.trigger_robot_within_m > 0.0);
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
        if (!cfg_.yield_enabled && cfg_.trigger_robot_within_m <= 0.0)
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
            const double robot_pt_c_x_m = sx * obs.half_length_m;
            for (double sy : kSigns)
            {
                const double robot_pt_c_y_m = sy * obs.half_width_m;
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

    void stepSingle_(double dt_s, const std::vector<RobotObstacle2D> &robots)
    {
        if (!triggered_)
        {
            for (const auto &obs : robots)
            {
                if (!isRobotObstacleValid(obs)) continue;
                const double dist_m = std::hypot(obs.world_t_robot_x_m - world_pt_person_x_m_,
                                                 obs.world_t_robot_y_m - world_pt_person_y_m_);
                if (dist_m <= cfg_.trigger_robot_within_m)
                {
                    triggered_ = true;
                    break;
                }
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

        if (!cfg_.yield_enabled)
        {
            path_time_s_ += dt_s;
            last_sample_ = trajectory_.sample(path_time_s_);
            world_pt_person_x_m_ = last_sample_.x_m;
            world_pt_person_y_m_ = last_sample_.y_m;
            world_yaw_person_rad_ = last_sample_.yaw_rad;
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

        // Nominal dwell pause: advance dwell timer without snapping back into an occupying robot.
        if (nom.paused && !nom.finished)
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
                world_yaw_person_rad_ = slewYawRad_(world_yaw_person_rad_, nom.yaw_rad, 4.5 * dt_s);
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
    WalkingPersonSample last_sample_{};
};

}  // namespace gazebo_sim
