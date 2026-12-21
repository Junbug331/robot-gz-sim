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
    double segment_speed_mps = 0.0;  // 0.0 => inherit WalkingPersonConfig::speed_mps
};

// Parse `<waypoint>` text in 2-field (`x y`), 3-field (`x y pause_s`),
// 4-field (`x y yaw_rad dwell_s`), or 5-field (`x y yaw_rad dwell_s speed_mps`) format.
inline bool parseWalkingWaypointLine(const std::string &text, WalkingWaypoint2D &out)
{
    std::istringstream iss(text);
    std::vector<double> vals;
    vals.reserve(5);
    double v = 0.0;
    while (iss >> v)
    {
        if (!std::isfinite(v) || vals.size() >= 5)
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
        out = WalkingWaypoint2D{vals[0], vals[1], 0.0, false, 0.0, 0.0};
        return true;
    }
    if (vals.size() == 3)
    {
        if (vals[2] < 0.0) return false;
        out = WalkingWaypoint2D{vals[0], vals[1], vals[2], false, 0.0, 0.0};
        return true;
    }
    if (vals[3] < 0.0) return false;
    if (vals.size() == 4)
    {
        out = WalkingWaypoint2D{vals[0], vals[1], vals[3], true, vals[2], 0.0};
        return true;
    }
    if (vals[4] <= 0.0) return false;
    out = WalkingWaypoint2D{vals[0], vals[1], vals[3], true, vals[2], vals[4]};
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
    double trigger_robot_min_abs_yaw_rate_rad_s = 0.0;
    double trigger_robot_max_speed_mps = 0.0;
    double trigger_robot_min_x_m = -std::numeric_limits<double>::infinity();
    double trigger_robot_max_x_m = std::numeric_limits<double>::infinity();
    double trigger_hold_s = 0.0;
    std::vector<std::string> yield_robot_models;
};

struct RobotObstacle2D
{
    double world_t_robot_x_m = 0.0;
    double world_t_robot_y_m = 0.0;
    double world_yaw_robot_rad = 0.0;
    double half_length_m = 0.68;
    double half_width_m = 0.36;
    double world_vx_mps = 0.0;
    double world_vy_mps = 0.0;
    double world_yaw_rate_rad_s = 0.0;
};

inline bool hasWalkingPersonEventTrigger(const WalkingPersonConfig &cfg)
{
    return (cfg.trigger_robot_within_m > 0.0) ||
           (cfg.trigger_robot_min_abs_yaw_rate_rad_s > 0.0) ||
           (cfg.trigger_robot_max_speed_mps > 0.0) ||
           std::isfinite(cfg.trigger_robot_min_x_m) ||
           std::isfinite(cfg.trigger_robot_max_x_m);
}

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

inline bool robotMatchesWalkingTrigger(double world_pt_person_x_m,
                                       double world_pt_person_y_m,
                                       const RobotObstacle2D &obs,
                                       const WalkingPersonConfig &cfg)
{
    if (!isRobotObstacleValid(obs)) return false;
    if (cfg.trigger_robot_within_m > 0.0)
    {
        const double dist_m = std::hypot(obs.world_t_robot_x_m - world_pt_person_x_m,
                                         obs.world_t_robot_y_m - world_pt_person_y_m);
        if (!std::isfinite(dist_m) || dist_m > cfg.trigger_robot_within_m) return false;
    }
    if (std::isfinite(cfg.trigger_robot_min_x_m) && obs.world_t_robot_x_m < cfg.trigger_robot_min_x_m)
    {
        return false;
    }
    if (std::isfinite(cfg.trigger_robot_max_x_m) && obs.world_t_robot_x_m > cfg.trigger_robot_max_x_m)
    {
        return false;
    }
    if (cfg.trigger_robot_min_abs_yaw_rate_rad_s > 0.0)
    {
        if (!std::isfinite(obs.world_yaw_rate_rad_s) ||
            std::abs(obs.world_yaw_rate_rad_s) < cfg.trigger_robot_min_abs_yaw_rate_rad_s)
        {
            return false;
        }
    }
    if (cfg.trigger_robot_max_speed_mps > 0.0)
    {
        if (!std::isfinite(obs.world_vx_mps) || !std::isfinite(obs.world_vy_mps) ||
            std::hypot(obs.world_vx_mps, obs.world_vy_mps) > cfg.trigger_robot_max_speed_mps)
        {
            return false;
        }
    }
    return true;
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

struct WalkingPersonActorAnimState
{
    bool use_walk_anim = false;
    double anim_time_s = 0.0;
};

inline double wrapAnimTimeSec(double time_s, double period_s)
{
    if (!std::isfinite(time_s) || time_s <= 0.0) return 0.0;
    if (!std::isfinite(period_s) || period_s <= 0.0) return time_s;
    const double wrapped = std::fmod(time_s, period_s);
    return (wrapped < 0.0) ? (wrapped + period_s) : wrapped;
}

inline WalkingPersonActorAnimState computeActorAnimState(bool paused,
                                                         double walk_time_s,
                                                         double stand_time_s,
                                                         double walk_period_s,
                                                         double stand_period_s)
{
    if (paused)
    {
        return WalkingPersonActorAnimState{false, wrapAnimTimeSec(stand_time_s, stand_period_s)};
    }
    return WalkingPersonActorAnimState{true, wrapAnimTimeSec(walk_time_s, walk_period_s)};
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
                !std::isfinite(wp.segment_speed_mps) || wp.segment_speed_mps < 0.0 ||
                (wp.has_dwell_yaw && !std::isfinite(wp.dwell_yaw_rad)))
            {
                error_ = "waypoint " + std::to_string(i) + " has non-finite coordinate/yaw, negative pause_s, or invalid speed";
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
                const double seg_speed_mps = (a.segment_speed_mps > 0.0) ? a.segment_speed_mps : cfg.speed_mps;
                Phase p{};
                p.t_start_s = t_cursor;
                p.duration_s = len_m / seg_speed_mps;
                p.x0_m = a.x_m;
                p.y0_m = a.y_m;
                p.x1_m = b.x_m;
                p.y1_m = b.y_m;
                p.yaw_rad = seg_yaw_rad;
                p.length_m = len_m;
                p.speed_mps = seg_speed_mps;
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
        out.speed_mps = active->speed_mps;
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
        double speed_mps = 0.0;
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


}  // namespace gazebo_sim
