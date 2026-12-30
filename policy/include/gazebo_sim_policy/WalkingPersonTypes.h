#pragma once

// Shared data types, waypoint parser, event-trigger matcher, robot OBB distance,
// and actor animation helpers for WalkingPersonTrajectory and WalkingPersonPlugin.
// Pure C++17, ROS-free and Gazebo-free.

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace gazebo_sim
{

enum class WalkingPosture
{
    Stand  = 0,
    Bend   = 1,
    Crouch = 2,
};

inline const char *walkingPostureName(WalkingPosture p) noexcept
{
    switch (p)
    {
        case WalkingPosture::Bend:
            return "bend";
        case WalkingPosture::Crouch:
            return "crouch";
        case WalkingPosture::Stand:
        default:
            return "stand";
    }
}

inline bool parseWalkingPostureToken(std::string_view tok, WalkingPosture &out) noexcept
{
    if (tok == "stand")
    {
        out = WalkingPosture::Stand;
        return true;
    }
    if (tok == "bend")
    {
        out = WalkingPosture::Bend;
        return true;
    }
    if (tok == "crouch")
    {
        out = WalkingPosture::Crouch;
        return true;
    }
    return false;
}

struct WalkingWaypoint2D
{
    double         x_m                  = 0.0;
    double         y_m                  = 0.0;
    double         pause_s              = 0.0;
    bool           has_dwell_yaw        = false;
    double         dwell_yaw_rad        = 0.0;
    double         segment_speed_mps    = 0.0;  // 0.0 => inherit WalkingPersonConfig::speed_mps
    WalkingPosture posture              = WalkingPosture::Stand;
    double         posture_transition_s = 0.8;
};

// Parse `<waypoint>` text in 2-field (`x y`), 3-field (`x y pause_s`),
// 4-field (`x y yaw_rad dwell_s`), 5-field (`x y yaw_rad dwell_s speed_mps`),
// or 6/7-field (`x y yaw_rad dwell_s speed_mps bend|crouch|stand [transition_s]`) format.
inline bool parseWalkingWaypointLine(const std::string &text, WalkingWaypoint2D &out)
{
    std::istringstream       iss(text);
    std::vector<std::string> toks;
    toks.reserve(7);
    std::string tok;
    while (iss >> tok)
    {
        if (toks.size() >= 7) return false;
        toks.push_back(tok);
    }
    if (toks.size() < 2) return false;

    auto parseFinite = [](const std::string &s, double &dst) -> bool {
        std::istringstream s_in(s);
        double             v = 0.0;
        std::string        rem;
        if (!(s_in >> v) || (s_in >> rem) || !std::isfinite(v)) return false;
        dst = v;
        return true;
    };

    const std::size_t n_num = std::min<std::size_t>(toks.size(), 5u);
    double            vals[5]{};
    for (std::size_t i = 0; i < n_num; ++i)
    {
        if (!parseFinite(toks[i], vals[i])) return false;
    }

    if (toks.size() == 2)
    {
        out = WalkingWaypoint2D{vals[0], vals[1], 0.0, false, 0.0, 0.0, WalkingPosture::Stand, 0.8};
        return true;
    }
    if (toks.size() == 3)
    {
        if (vals[2] < 0.0) return false;
        out = WalkingWaypoint2D{vals[0], vals[1], vals[2], false, 0.0, 0.0, WalkingPosture::Stand, 0.8};
        return true;
    }
    if (vals[3] < 0.0) return false;
    if (toks.size() == 4)
    {
        out = WalkingWaypoint2D{vals[0], vals[1], vals[3], true, vals[2], 0.0, WalkingPosture::Stand, 0.8};
        return true;
    }
    if (vals[4] <= 0.0) return false;
    WalkingPosture posture = WalkingPosture::Stand;
    double         trans_s = 0.8;
    if (toks.size() >= 6)
    {
        if (!parseWalkingPostureToken(toks[5], posture)) return false;
    }
    if (toks.size() == 7)
    {
        if (!parseFinite(toks[6], trans_s) || trans_s <= 0.0) return false;
    }
    out = WalkingWaypoint2D{vals[0], vals[1], vals[3], true, vals[2], vals[4], posture, trans_s};
    return true;
}

inline bool parsePoint2DLine(const std::string &text, double &x_m, double &y_m)
{
    std::istringstream iss(text);
    double             x = 0.0;
    double             y = 0.0;
    if (!(iss >> x >> y)) return false;
    std::string extra;
    if (iss >> extra) return false;
    if (!std::isfinite(x) || !std::isfinite(y)) return false;
    x_m = x;
    y_m = y;
    return true;
}

inline bool parseLine2DLine(const std::string &text, double &x1_m, double &y1_m, double &x2_m, double &y2_m)
{
    std::istringstream iss(text);
    double             x1 = 0.0;
    double             y1 = 0.0;
    double             x2 = 0.0;
    double             y2 = 0.0;
    if (!(iss >> x1 >> y1 >> x2 >> y2)) return false;
    std::string extra;
    if (iss >> extra) return false;
    if (!std::isfinite(x1) || !std::isfinite(y1) || !std::isfinite(x2) || !std::isfinite(y2)) return false;
    if (std::hypot(x2 - x1, y2 - y1) <= 1e-9) return false;
    x1_m = x1;
    y1_m = y1;
    x2_m = x2;
    y2_m = y2;
    return true;
}

inline double pointToLineDistance2D(double px_m,
                                    double py_m,
                                    double x1_m,
                                    double y1_m,
                                    double x2_m,
                                    double y2_m,
                                    bool   is_segment) noexcept
{
    const double vx = x2_m - x1_m;
    const double vy = y2_m - y1_m;
    const double len = std::hypot(vx, vy);
    if (!std::isfinite(len) || len <= 1e-9) return std::numeric_limits<double>::quiet_NaN();
    const double dx = px_m - x1_m;
    const double dy = py_m - y1_m;
    if (!is_segment)
    {
        return std::abs(dx * vy - dy * vx) / len;
    }
    const double t = std::clamp((dx * vx + dy * vy) / (len * len), 0.0, 1.0);
    return std::hypot(px_m - (x1_m + t * vx), py_m - (y1_m + t * vy));
}

// Signed perpendicular distance from (px_m, py_m) to the directed line (x1, y1) -> (x2, y2).
// Positive on the left of the directed line, negative on the right.
inline double pointToLineSignedDistance2D(double px_m,
                                          double py_m,
                                          double x1_m,
                                          double y1_m,
                                          double x2_m,
                                          double y2_m,
                                          double *out_segment_t = nullptr) noexcept
{
    const double vx  = x2_m - x1_m;
    const double vy  = y2_m - y1_m;
    const double len = std::hypot(vx, vy);
    if (!std::isfinite(len) || len <= 1e-9) return std::numeric_limits<double>::quiet_NaN();
    const double dx = px_m - x1_m;
    const double dy = py_m - y1_m;
    if (out_segment_t != nullptr)
    {
        *out_segment_t = (dx * vx + dy * vy) / (len * len);
    }
    return (vx * dy - vy * dx) / len;
}

struct WalkingPersonConfig
{
    double speed_mps         = 1.0;
    double stride_length_m   = 1.30;
    double max_leg_swing_rad = 0.35;
    double max_arm_swing_rad = 0.25;
    double gait_taper_m      = 0.15;
    double z_m               = 0.0;
    bool   loop              = true;

    // Opt-in realistic human corner rounding, smooth accel/decel, and human-time turns.
    // All default to 0.0 so legacy worlds preserve bit-exact piecewise-linear timing.
    double corner_radius_m      = 0.0;
    double accel_mps2           = 0.0;
    double decel_mps2           = 0.0;
    double turn_180_duration_s  = 0.0;  // e.g. 2.1 s (PMC5088107 / PMC5820648); 0.0 = legacy instant turn

    std::vector<WalkingWaypoint2D> waypoints;

    // Opt-in reactive pedestrian yield, detour, and event-trigger parameters.
    bool   yield_enabled                        = false;
    // Opt-in pure stop-and-wait rule: stop when a robot's true body stands within
    // stop_ahead_distance_m ahead on the person's walking line, wait, and walk on when free.
    bool   stop_on_robot_ahead                  = false;
    double stop_ahead_distance_m                = 0.40;
    double stop_release_hysteresis_m            = 0.05;
    double person_front_extent_m                = 0.0;  // 0.0 => auto from model colliders / yield_person_radius_m
    double person_half_width_m                  = 0.0;  // 0.0 => auto from model colliders / yield_person_radius_m
    double yield_stop_radius_m                  = 1.15;
    double yield_detour_offset_m                = 0.95;
    double yield_robot_half_length_m            = 0.68;
    double yield_robot_half_width_m             = 0.36;
    double yield_wait_before_detour_s           = 1.5;
    double yield_corridor_half_width_m          = 0.0;
    double yield_person_radius_m                = 0.32;
    double yield_safety_margin_m                = 0.12;
    double yield_decel_mps2                     = 2.5;
    double yield_accel_mps2                     = 1.8;
    double yield_lateral_speed_mps              = 0.75;
    double trigger_robot_within_m               = 0.0;
    double trigger_robot_min_abs_yaw_rate_rad_s = 0.0;
    double trigger_robot_max_speed_mps          = 0.0;
    double trigger_robot_min_x_m                = -std::numeric_limits<double>::infinity();
    double trigger_robot_max_x_m                = std::numeric_limits<double>::infinity();
    double trigger_robot_min_y_m                = -std::numeric_limits<double>::infinity();
    double trigger_robot_max_y_m                = std::numeric_limits<double>::infinity();
    double trigger_hold_s                       = 0.0;
    // Opt-in distance-to-point/line start trigger (default OFF: trigger_distance_m == 0.0).
    double trigger_distance_m                   = 0.0;
    bool   has_trigger_point                    = false;
    double trigger_point_x_m                    = 0.0;
    double trigger_point_y_m                    = 0.0;
    bool   has_trigger_line                     = false;
    double trigger_line_x1_m                    = 0.0;
    double trigger_line_y1_m                    = 0.0;
    double trigger_line_x2_m                    = 0.0;
    double trigger_line_y2_m                    = 0.0;
    bool   trigger_line_is_segment              = false;
    // Opt-in exact 1-step line-crossing trigger (fires on the exact simulated step a robot
    // crosses the directed line (x1,y1)->(x2,y2), with zero band-distance lead).
    bool   trigger_line_crossing                = false;
    // 0 = either direction, +1 = negative->positive (right->left), -1 = positive->negative (left->right).
    int    trigger_line_cross_dir               = 0;
    // Optional minimum simulated time [s] before any event trigger may latch.
    double trigger_min_sim_s                    = 0.0;
    // Optional fixed yaw: keep initial waypoint yaw while translating along waypoints.
    bool   preserve_yaw                         = false;
    std::vector<std::string> trigger_robot_models;
    std::vector<std::string> yield_robot_models;
};

struct RobotObstacle2D
{
    double world_t_robot_x_m   = 0.0;
    double world_t_robot_y_m   = 0.0;
    double world_yaw_robot_rad = 0.0;
    double half_length_m       = 0.68;
    double half_width_m        = 0.36;
    double world_vx_mps        = 0.0;
    double world_vy_mps        = 0.0;
    double world_yaw_rate_rad_s = 0.0;
    std::string_view model_name{};
    // Center offset of the robot's true collision 2D OBB in the robot frame [m].
    // Default (0, 0) preserves symmetric legacy boxes; ECM true-body extraction sets exact offset.
    double body_center_x_m     = 0.0;
    double body_center_y_m     = 0.0;
};

struct WalkingPersonTriggerRecord
{
    bool        valid                   = false;
    double      target_distance_m       = 0.0;
    double      person_robot_distance_m = 0.0;
    double      robot_x_m               = 0.0;
    double      robot_y_m               = 0.0;
    std::string robot_name;
};

inline bool hasDistanceTargetTrigger(const WalkingPersonConfig &cfg) noexcept
{
    return (cfg.trigger_distance_m > 0.0) && (cfg.has_trigger_point || cfg.has_trigger_line);
}

inline bool hasWalkingPersonEventTrigger(const WalkingPersonConfig &cfg)
{
    return hasDistanceTargetTrigger(cfg) ||
           (cfg.trigger_line_crossing && cfg.has_trigger_line) ||
           (cfg.trigger_robot_within_m > 0.0) ||
           (cfg.trigger_robot_min_abs_yaw_rate_rad_s > 0.0) ||
           (cfg.trigger_robot_max_speed_mps > 0.0) ||
           std::isfinite(cfg.trigger_robot_min_x_m) ||
           std::isfinite(cfg.trigger_robot_max_x_m) ||
           std::isfinite(cfg.trigger_robot_min_y_m) ||
           std::isfinite(cfg.trigger_robot_max_y_m);
}

inline std::vector<std::string> defaultYieldRobotModelNames()
{
    return {
        "lifter_amr",        "trolley_cart",      "moons",          "leadshine1",
        "generic_diff_drive","ulamr_a600_vesc",   "smart_cart",     "kt_cart",
        "leadshine2",        "leadshine3",        "arm_amr",        "dual_lidar_amr",
        "compact_amr_wb474", "compact_amr_wb461", "tb3_burger_omx", "tb3_pi_omx",
        "tb3_pi_so101",      "tb3_pi_tim571_so101",
    };
}

inline std::vector<std::string> parseOptionalModelNameCsv(const std::string &csv)
{
    std::vector<std::string> out;
    std::size_t              start = 0;
    while (start <= csv.size())
    {
        const std::size_t comma = csv.find(',', start);
        const std::size_t end   = (comma == std::string::npos) ? csv.size() : comma;
        std::size_t       b     = start;
        std::size_t       e     = end;
        while (b < e && std::isspace(static_cast<unsigned char>(csv[b]))) ++b;
        while (e > b && std::isspace(static_cast<unsigned char>(csv[e - 1]))) --e;
        if (e > b) out.emplace_back(csv.substr(b, e - b));
        if (comma == std::string::npos) break;
        start = comma + 1;
    }
    return out;
}

inline std::vector<std::string> parseYieldRobotModelNames(const std::string &csv)
{
    auto out = parseOptionalModelNameCsv(csv);
    return out.empty() ? defaultYieldRobotModelNames() : out;
}

inline bool matchesYieldRobotModelName(std::string_view model_name,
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
           std::isfinite(obs.body_center_x_m) &&
           std::isfinite(obs.body_center_y_m) &&
           std::isfinite(obs.half_length_m) && obs.half_length_m > 0.0 &&
           std::isfinite(obs.half_width_m) && obs.half_width_m > 0.0;
}

inline double robotTriggerTargetDistanceM(double world_pt_person_x_m,
                                          double world_pt_person_y_m,
                                          const RobotObstacle2D &obs,
                                          const WalkingPersonConfig &cfg) noexcept
{
    if (!isRobotObstacleValid(obs)) return std::numeric_limits<double>::quiet_NaN();
    if (cfg.has_trigger_point)
    {
        return std::hypot(obs.world_t_robot_x_m - cfg.trigger_point_x_m,
                          obs.world_t_robot_y_m - cfg.trigger_point_y_m);
    }
    if (cfg.has_trigger_line)
    {
        return pointToLineDistance2D(obs.world_t_robot_x_m,
                                     obs.world_t_robot_y_m,
                                     cfg.trigger_line_x1_m,
                                     cfg.trigger_line_y1_m,
                                     cfg.trigger_line_x2_m,
                                     cfg.trigger_line_y2_m,
                                     cfg.trigger_line_is_segment);
    }
    return std::hypot(obs.world_t_robot_x_m - world_pt_person_x_m,
                      obs.world_t_robot_y_m - world_pt_person_y_m);
}

inline bool robotMatchesWalkingTrigger(double world_pt_person_x_m,
                                       double world_pt_person_y_m,
                                       const RobotObstacle2D &obs,
                                       const WalkingPersonConfig &cfg)
{
    if (!isRobotObstacleValid(obs)) return false;
    if (!cfg.trigger_robot_models.empty())
    {
        if (!matchesYieldRobotModelName(obs.model_name, cfg.trigger_robot_models)) return false;
    }
    if (hasDistanceTargetTrigger(cfg))
    {
        const double dist_m = robotTriggerTargetDistanceM(world_pt_person_x_m, world_pt_person_y_m, obs, cfg);
        if (!std::isfinite(dist_m) || dist_m > cfg.trigger_distance_m) return false;
    }
    if (cfg.trigger_robot_within_m > 0.0)
    {
        const double dist_m = std::hypot(obs.world_t_robot_x_m - world_pt_person_x_m,
                                         obs.world_t_robot_y_m - world_pt_person_y_m);
        if (!std::isfinite(dist_m) || dist_m > cfg.trigger_robot_within_m) return false;
    }
    if (std::isfinite(cfg.trigger_robot_min_x_m) && obs.world_t_robot_x_m < cfg.trigger_robot_min_x_m) return false;
    if (std::isfinite(cfg.trigger_robot_max_x_m) && obs.world_t_robot_x_m > cfg.trigger_robot_max_x_m) return false;
    if (std::isfinite(cfg.trigger_robot_min_y_m) && obs.world_t_robot_y_m < cfg.trigger_robot_min_y_m) return false;
    if (std::isfinite(cfg.trigger_robot_max_y_m) && obs.world_t_robot_y_m > cfg.trigger_robot_max_y_m) return false;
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
    const double world_dx_m       = world_pt_query_x_m - obs.world_t_robot_x_m;
    const double world_dy_m       = world_pt_query_y_m - obs.world_t_robot_y_m;
    const double cos_yaw          = std::cos(obs.world_yaw_robot_rad);
    const double sin_yaw          = std::sin(obs.world_yaw_robot_rad);
    const double robot_pt_q_x_m   = cos_yaw * world_dx_m + sin_yaw * world_dy_m;
    const double robot_pt_q_y_m   = -sin_yaw * world_dx_m + cos_yaw * world_dy_m;
    const double excess_x_m       = std::abs(robot_pt_q_x_m - obs.body_center_x_m) - obs.half_length_m;
    const double excess_y_m       = std::abs(robot_pt_q_y_m - obs.body_center_y_m) - obs.half_width_m;
    if (excess_x_m > 0.0 || excess_y_m > 0.0)
    {
        return std::hypot(std::max(excess_x_m, 0.0), std::max(excess_y_m, 0.0));
    }
    return std::max(excess_x_m, excess_y_m);
}

// Exact 2D signed distance from a horizontal capsule (segment p0-p1 inflated by radius_m)
// to a rotated robot 2D OBB (negative = horizontal overlap in meters).
inline double segmentToRobotObbSignedDist2D(double world_x0_m,
                                            double world_y0_m,
                                            double world_x1_m,
                                            double world_y1_m,
                                            double radius_m,
                                            const RobotObstacle2D &obs) noexcept
{
    const double cos_y = std::cos(obs.world_yaw_robot_rad);
    const double sin_y = std::sin(obs.world_yaw_robot_rad);
    auto toBox = [&](double wx, double wy, double &bx, double &by) {
        const double dx = wx - obs.world_t_robot_x_m;
        const double dy = wy - obs.world_t_robot_y_m;
        bx              = cos_y * dx + sin_y * dy - obs.body_center_x_m;
        by              = -sin_y * dx + cos_y * dy - obs.body_center_y_m;
    };
    double ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0;
    toBox(world_x0_m, world_y0_m, ax, ay);
    toBox(world_x1_m, world_y1_m, bx, by);

    const double hl = obs.half_length_m;
    const double hw = obs.half_width_m;
    auto ptSignedDist = [&](double px, double py) -> double {
        const double ex = std::abs(px) - hl;
        const double ey = std::abs(py) - hw;
        if (ex > 0.0 || ey > 0.0) return std::hypot(std::max(ex, 0.0), std::max(ey, 0.0));
        return std::max(ex, ey);
    };

    const double vx = bx - ax;
    const double vy = by - ay;
    const double vv = vx * vx + vy * vy;
    if (vv <= 1e-12) return ptSignedDist(ax, ay) - radius_m;

    // Candidate parameter t in [0, 1] where minimum signed distance to the AABB can occur:
    // endpoints, center axes (x=0, y=0), box boundary crossings (x=+-hl, y=+-hw), and corner projections.
    double best = std::min(ptSignedDist(ax, ay), ptSignedDist(bx, by));
    auto evalT = [&](double t) {
        if (!std::isfinite(t)) return;
        const double tc = std::clamp(t, 0.0, 1.0);
        best            = std::min(best, ptSignedDist(ax + tc * vx, ay + tc * vy));
    };
    if (std::abs(vx) > 1e-12)
    {
        evalT(-ax / vx);
        evalT((hl - ax) / vx);
        evalT((-hl - ax) / vx);
    }
    if (std::abs(vy) > 1e-12)
    {
        evalT(-ay / vy);
        evalT((hw - ay) / vy);
        evalT((-hw - ay) / vy);
    }
    constexpr double kSigns[2] = {-1.0, 1.0};
    for (double sx : kSigns)
    {
        for (double sy : kSigns)
        {
            const double cx = sx * hl;
            const double cy = sy * hw;
            evalT(((cx - ax) * vx + (cy - ay) * vy) / vv);
        }
    }
    return best - radius_m;
}

struct WalkingPersonActorAnimState
{
    bool   use_walk_anim = false;
    double anim_time_s   = 0.0;
};

inline double wrapAnimTimeSec(double time_s, double period_s)
{
    if (!std::isfinite(time_s) || time_s <= 0.0) return 0.0;
    if (!std::isfinite(period_s) || period_s <= 0.0) return time_s;
    const double wrapped = std::fmod(time_s, period_s);
    return (wrapped < 0.0) ? (wrapped + period_s) : wrapped;
}

inline WalkingPersonActorAnimState computeActorAnimState(bool   paused,
                                                         double walk_time_s,
                                                         double stand_time_s,
                                                         double walk_period_s,
                                                         double stand_period_s)
{
    if (paused) return WalkingPersonActorAnimState{false, wrapAnimTimeSec(stand_time_s, stand_period_s)};
    return WalkingPersonActorAnimState{true, wrapAnimTimeSec(walk_time_s, walk_period_s)};
}

// Compute animation playback rate multiplier matching ground speed to walk.dae stride speed.
// When nominal_walk_speed_mps <= 0.0, preserves legacy 1.0x rate.
inline double computeActorWalkAnimScale(double speed_mps, double nominal_walk_speed_mps) noexcept
{
    if (!std::isfinite(nominal_walk_speed_mps) || nominal_walk_speed_mps <= 1e-6) return 1.0;
    if (!std::isfinite(speed_mps) || speed_mps <= 0.0) return 0.0;
    return std::clamp(speed_mps / nominal_walk_speed_mps, 0.15, 4.5);
}

struct WalkingPersonSample
{
    double         x_m                = 0.0;
    double         y_m                = 0.0;
    double         z_m                = 0.0;
    double         yaw_rad            = 0.0;
    double         speed_mps          = 0.0;
    double         left_hip_rad       = 0.0;
    double         right_hip_rad      = 0.0;
    double         left_shoulder_rad  = 0.0;
    double         right_shoulder_rad = 0.0;
    bool           paused             = false;
    bool           finished           = false;
    bool           turning            = false;
    WalkingPosture posture            = WalkingPosture::Stand;
    double         posture_progress   = 0.0;
    double         torso_pitch_rad    = 0.0;
    double         pelvis_drop_m      = 0.0;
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
           std::abs(a.right_shoulder_rad - b.right_shoulder_rad) < eps &&
           a.turning == b.turning &&
           a.posture == b.posture &&
           std::abs(a.posture_progress - b.posture_progress) < eps &&
           std::abs(a.torso_pitch_rad - b.torso_pitch_rad) < eps &&
           std::abs(a.pelvis_drop_m - b.pelvis_drop_m) < eps;
}

inline bool walkingPersonPoseDrifted(const WalkingPersonSample &cmd,
                                     double actual_world_x_m,
                                     double actual_world_y_m,
                                     double actual_world_z_m,
                                     double actual_world_yaw_rad,
                                     double pos_tol_m   = 1e-4,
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
    if ((dx_m * dx_m + dy_m * dy_m + dz_m * dz_m) > (pos_tol_m * pos_tol_m)) return true;
    constexpr double kTwoPi   = 6.28318530717958647692;
    const double     dyaw_rad = std::remainder(actual_world_yaw_rad - cmd.yaw_rad, kTwoPi);
    return std::abs(dyaw_rad) > yaw_tol_rad;
}

// Resolve walker simulation clock: lock non-reactive scheduled trajectories directly to Gazebo's
// authoritative world simTime (when > 0) so startup or phase offsets never accumulate constant lag,
// while preserving dt integration for reactive/event-triggered walkers and synthetic unit tests.
inline double resolveWalkingPersonSimTimeSec(double current_sim_time_s,
                                             double dt_s,
                                             double world_sim_time_s,
                                             bool   reactive_mode) noexcept
{
    if (!reactive_mode && std::isfinite(world_sim_time_s) && world_sim_time_s > 0.0)
    {
        return world_sim_time_s;
    }
    if (std::isfinite(dt_s) && dt_s > 0.0)
    {
        return current_sim_time_s + dt_s;
    }
    return current_sim_time_s;
}

// Return true when PreUpdate should evaluate and apply a fresh walker sample on this tick.
// Forces a fresh sample whenever PostUpdate truth publication is due so person_truth, physical pose,
// and paired 3D actor pose share the exact same 1 ms simulation tick (zero truth-staleness lag).
inline bool shouldRunWalkingPersonPreUpdate(double sim_time_s,
                                            double last_apply_sim_s,
                                            double min_update_dt_s,
                                            bool   has_last_sample,
                                            bool   actor_force_next_sync,
                                            bool   publish_truth,
                                            bool   force_next_truth,
                                            double last_truth_pub_sim_s,
                                            double truth_period_s,
                                            bool   waiting_for_trigger = false) noexcept
{
    if (waiting_for_trigger || !has_last_sample || actor_force_next_sync || min_update_dt_s <= 0.0) return true;
    const bool truth_due = publish_truth &&
                           (force_next_truth || last_truth_pub_sim_s < 0.0 ||
                            (sim_time_s - last_truth_pub_sim_s) >= (truth_period_s - 1e-9));
    if (truth_due) return true;
    return (sim_time_s - last_apply_sim_s) >= (min_update_dt_s - 1e-9);
}

struct WalkingColliderPose
{
    double x_m             = 0.0;
    double y_m             = 0.0;
    double z_m             = 0.0;
    double torso_pitch_rad = 0.0;
    double yaw_rad         = 0.0;
};

// Compute the kinematic collision-model root pose for a WalkingPersonSample while keeping rigid
// leg cylinders (length leg_length_m, radius leg_radius_m, hung from hip_height_m) clear of
// ground_plane (z >= s.z_m + min_leg_clearance_m) during Bend/Crouch dwells.
// For Stand/Walk (pelvis_drop_m <= 0), returns the exact unmodified root pose.
inline WalkingColliderPose computeWalkingColliderPose(const WalkingPersonSample &s,
                                                      double hip_height_m        = 0.86,
                                                      double leg_length_m        = 0.84,
                                                      double leg_radius_m        = 0.065,
                                                      double min_leg_clearance_m = 0.045,
                                                      double max_hip_joint_rad   = 0.68) noexcept
{
    const double eff_left_hip_rad  = std::clamp(s.left_hip_rad, -max_hip_joint_rad, max_hip_joint_rad);
    const double eff_right_hip_rad = std::clamp(s.right_hip_rad, -max_hip_joint_rad, max_hip_joint_rad);
    double       eff_pelvis_drop_m = std::max(0.0, s.pelvis_drop_m);
    double       extra_lift_m      = 0.0;
    if (eff_pelvis_drop_m > 0.0 || std::abs(s.torso_pitch_rad) > 1e-6)
    {
        const double max_leg_tilt_rad =
            std::max(std::abs(s.torso_pitch_rad + eff_left_hip_rad),
                     std::abs(s.torso_pitch_rad + eff_right_hip_rad));
        const double leg_reach_z_m =
            leg_length_m * std::cos(max_leg_tilt_rad) + leg_radius_m * std::sin(max_leg_tilt_rad);
        const double required_hip_z_m = leg_reach_z_m + min_leg_clearance_m;
        const double max_safe_drop_m  = std::max(0.0, hip_height_m - required_hip_z_m);
        eff_pelvis_drop_m             = std::min(eff_pelvis_drop_m, max_safe_drop_m);
        if (required_hip_z_m > hip_height_m)
        {
            extra_lift_m = required_hip_z_m - hip_height_m;
        }
    }

    WalkingColliderPose out{};
    out.x_m             = s.x_m;
    out.y_m             = s.y_m;
    out.z_m             = s.z_m - eff_pelvis_drop_m + extra_lift_m;
    out.torso_pitch_rad = s.torso_pitch_rad;
    out.yaw_rad         = s.yaw_rad;
    if (std::abs(s.torso_pitch_rad) > 1e-6)
    {
        const double dx_local_m = -hip_height_m * std::sin(s.torso_pitch_rad);
        const double dz_local_m = hip_height_m * (1.0 - std::cos(s.torso_pitch_rad));
        out.x_m += dx_local_m * std::cos(s.yaw_rad);
        out.y_m += dx_local_m * std::sin(s.yaw_rad);
        out.z_m += dz_local_m;
    }
    return out;
}

}  // namespace gazebo_sim
