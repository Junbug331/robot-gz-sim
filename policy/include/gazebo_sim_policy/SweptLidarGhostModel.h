#pragma once

// Pure C++17, ROS-free and Gazebo-free lone open-space ghost & edge-veiling event model
// for SweptLidarPlugin. Default configuration is OFF (zero RNG draws, zero overhead).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "gazebo_sim_policy/SweptLidarNoiseModel.h"

namespace gazebo_sim
{

inline constexpr uint64_t kLidarGhostSeedSalt = 0x47485354ULL;  // "GHST"

struct SweptLidarGhostConfig
{
    double   lone_ghost_rate_per_scan    = 0.0;      // Poisson mean spawns per scan (0.0 = disabled)
    double   lone_ghost_min_range_m      = 0.25;     // Min ghost range [m]
    double   lone_ghost_max_range_m      = 4.0;      // Max ghost range [m]
    double   lone_ghost_min_bearing_deg  = -180.0;   // Sensor-frame lower bearing bound [deg]
    double   lone_ghost_max_bearing_deg  = 180.0;    // Sensor-frame upper bearing bound [deg]
    uint32_t lone_ghost_min_sweeps       = 1u;       // Min integer sweep lifetime
    uint32_t lone_ghost_max_sweeps       = 2u;       // Max integer sweep lifetime
    double   lone_ghost_open_clearance_m = 0.30;     // Required margin in front of real obstacle [m]
    float    lone_ghost_intensity        = 46500.0f; // Emitted intensity (rig .93 TiM571 event: 46582/46021)
    bool     lone_ghost_world_anchored   = true;     // Reproject fixed world point across multi-sweep lifetimes

    bool validate(std::string &error) const
    {
        if (!std::isfinite(lone_ghost_rate_per_scan) || lone_ghost_rate_per_scan < 0.0 ||
            lone_ghost_rate_per_scan > 20.0)
        {
            error = "lone_ghost_rate_per_scan must be finite in [0, 20]";
            return false;
        }
        if (!std::isfinite(lone_ghost_min_range_m) || !std::isfinite(lone_ghost_max_range_m) ||
            lone_ghost_min_range_m <= 0.0 || lone_ghost_max_range_m <= lone_ghost_min_range_m)
        {
            error = "lone_ghost range bounds must be finite with 0 < min < max";
            return false;
        }
        if (!std::isfinite(lone_ghost_min_bearing_deg) || !std::isfinite(lone_ghost_max_bearing_deg) ||
            lone_ghost_max_bearing_deg < lone_ghost_min_bearing_deg)
        {
            error = "lone_ghost bearing bounds must be finite with min <= max";
            return false;
        }
        if (lone_ghost_min_sweeps == 0u || lone_ghost_max_sweeps < lone_ghost_min_sweeps ||
            lone_ghost_max_sweeps > 1000u)
        {
            error = "lone_ghost sweep bounds must satisfy 1 <= min <= max <= 1000";
            return false;
        }
        if (!std::isfinite(lone_ghost_open_clearance_m) || lone_ghost_open_clearance_m < 0.0)
        {
            error = "lone_ghost_open_clearance_m must be finite and >= 0";
            return false;
        }
        if (!std::isfinite(lone_ghost_intensity) || lone_ghost_intensity < 0.0f)
        {
            error = "lone_ghost_intensity must be finite and >= 0";
            return false;
        }
        return true;
    }
};

enum class LidarGhostKind : uint8_t
{
    LoneStochastic       = 0u,
    ScheduledBeam        = 1u,
    ScheduledWorld       = 2u,
    ScheduledRandomAhead = 3u,
    EdgeVeiling          = 4u,
    ShortEcho            = 5u,
};

inline const char *lidarGhostKindName(LidarGhostKind kind)
{
    switch (kind)
    {
        case LidarGhostKind::LoneStochastic: return "lone_ghost";
        case LidarGhostKind::ScheduledBeam: return "scheduled_beam";
        case LidarGhostKind::ScheduledWorld: return "scheduled_world";
        case LidarGhostKind::ScheduledRandomAhead: return "scheduled_random_ahead";
        case LidarGhostKind::EdgeVeiling: return "edge_veiling";
        case LidarGhostKind::ShortEcho: return "short_echo";
    }
    return "unknown";
}

enum class LidarGhostCommandMode : uint8_t
{
    None        = 0u,
    Clear       = 1u,
    Beam        = 2u,
    World       = 3u,
    RandomAhead = 4u,
};

struct LidarGhostCommand
{
    int                   target_sensor_id = -1;  // -1 = all sensors
    LidarGhostCommandMode mode             = LidarGhostCommandMode::None;
    double                range_m          = 0.5;
    double                bearing_deg      = 0.0;
    double                world_pt_x_m     = 0.0;
    double                world_pt_y_m     = 0.0;
    double                min_range_m      = 0.25;
    double                max_range_m      = 4.0;
    double                min_bearing_deg  = -45.0;
    double                max_bearing_deg  = 45.0;
    double                clearance_m      = 0.30;
    uint32_t              sweeps           = 1u;
    float                 intensity        = -1.0f;  // < 0 => use config default
    bool                  world_anchored   = true;
    std::string           tag;
};

struct ActiveLoneGhost
{
    uint64_t       ghost_id        = 0u;
    LidarGhostKind kind            = LidarGhostKind::LoneStochastic;
    std::string    tag;
    bool           world_anchored  = true;
    double         world_pt_x_m    = 0.0;
    double         world_pt_y_m    = 0.0;
    uint32_t       beam_idx        = 0u;
    double         range_m         = 0.0;
    float          intensity       = 46500.0f;
    uint32_t       sweeps_emitted  = 0u;
    uint32_t       lifetime_sweeps = 1u;
};

struct LidarGhostEvent
{
    int64_t        sim_ns              = 0;
    uint64_t       scan_seq            = 0u;
    uint16_t       sensor_id           = 0u;
    std::string    link_name;
    LidarGhostKind kind                = LidarGhostKind::LoneStochastic;
    std::string    tag;
    uint64_t       ghost_id            = 0u;
    uint32_t       sweep_k             = 1u;
    uint32_t       lifetime_sweeps     = 1u;
    uint32_t       beam_idx            = 0u;
    double         lidar_bearing_rad   = 0.0;
    double         range_m             = 0.0;
    double         true_range_m        = 0.0;
    float          intensity           = 0.0f;
    double         world_pt_x_m        = 0.0;
    double         world_pt_y_m        = 0.0;
    double         world_t_lidar_x_m   = 0.0;
    double         world_t_lidar_y_m   = 0.0;
    double         world_yaw_lidar_rad = 0.0;
};

struct LidarScanGeometry2D
{
    uint32_t                    num_beams           = 0u;
    double                      angle_min_rad       = 0.0;
    double                      angle_increment_rad = 0.0;
    int32_t                     sweep_direction     = 1;
    bool                        upside_down         = false;
    double                      min_range_m         = 0.05;
    double                      max_range_m         = 25.0;
    const std::vector<uint8_t> *beam_inside_view    = nullptr;
};

inline bool parseLidarGhostCommand(const std::string &payload, LidarGhostCommand &out, std::string &error)
{
    out = LidarGhostCommand{};
    std::istringstream iss(payload);
    std::string        tok;
    bool               has_range   = false;
    bool               has_bearing = false;
    bool               has_x       = false;
    bool               has_y       = false;

    auto parseDouble = [](const std::string &s, double &v) -> bool {
        try
        {
            std::size_t pos = 0;
            v               = std::stod(s, &pos);
            return pos == s.size() && std::isfinite(v);
        }
        catch (...)
        {
            return false;
        }
    };
    auto parseInt = [](const std::string &s, long long &v) -> bool {
        try
        {
            std::size_t pos = 0;
            v               = std::stoll(s, &pos, 10);
            return pos == s.size();
        }
        catch (...)
        {
            return false;
        }
    };

    while (iss >> tok)
    {
        if (tok == "clear")
        {
            out.mode = LidarGhostCommandMode::Clear;
            continue;
        }
        const std::size_t eq = tok.find('=');
        if (eq == std::string::npos || eq == 0u || eq + 1u >= tok.size())
        {
            error = "invalid token '" + tok + "' (expected key=value)";
            return false;
        }
        const std::string key = tok.substr(0u, eq);
        const std::string val = tok.substr(eq + 1u);

        if (key == "sensor_id")
        {
            long long v = 0;
            if (!parseInt(val, v) || v < -1 || v > 65535)
            {
                error = "invalid sensor_id=" + val;
                return false;
            }
            out.target_sensor_id = static_cast<int>(v);
        }
        else if (key == "mode")
        {
            if (val == "beam") out.mode = LidarGhostCommandMode::Beam;
            else if (val == "world") out.mode = LidarGhostCommandMode::World;
            else if (val == "random_ahead") out.mode = LidarGhostCommandMode::RandomAhead;
            else if (val == "clear") out.mode = LidarGhostCommandMode::Clear;
            else
            {
                error = "unknown mode=" + val;
                return false;
            }
        }
        else if (key == "range")
        {
            if (!parseDouble(val, out.range_m) || out.range_m <= 0.0)
            {
                error = "invalid range=" + val;
                return false;
            }
            has_range = true;
        }
        else if (key == "bearing_deg")
        {
            if (!parseDouble(val, out.bearing_deg))
            {
                error = "invalid bearing_deg=" + val;
                return false;
            }
            has_bearing = true;
        }
        else if (key == "x")
        {
            if (!parseDouble(val, out.world_pt_x_m))
            {
                error = "invalid x=" + val;
                return false;
            }
            has_x = true;
        }
        else if (key == "y")
        {
            if (!parseDouble(val, out.world_pt_y_m))
            {
                error = "invalid y=" + val;
                return false;
            }
            has_y = true;
        }
        else if (key == "min_r")
        {
            if (!parseDouble(val, out.min_range_m) || out.min_range_m <= 0.0)
            {
                error = "invalid min_r=" + val;
                return false;
            }
        }
        else if (key == "max_r")
        {
            if (!parseDouble(val, out.max_range_m) || out.max_range_m <= 0.0)
            {
                error = "invalid max_r=" + val;
                return false;
            }
        }
        else if (key == "min_bearing_deg")
        {
            if (!parseDouble(val, out.min_bearing_deg))
            {
                error = "invalid min_bearing_deg=" + val;
                return false;
            }
        }
        else if (key == "max_bearing_deg")
        {
            if (!parseDouble(val, out.max_bearing_deg))
            {
                error = "invalid max_bearing_deg=" + val;
                return false;
            }
        }
        else if (key == "clearance_m")
        {
            if (!parseDouble(val, out.clearance_m) || out.clearance_m < 0.0)
            {
                error = "invalid clearance_m=" + val;
                return false;
            }
        }
        else if (key == "sweeps")
        {
            long long v = 0;
            if (!parseInt(val, v) || v < 1 || v > 1000)
            {
                error = "invalid sweeps=" + val + " (expected 1..1000)";
                return false;
            }
            out.sweeps = static_cast<uint32_t>(v);
        }
        else if (key == "intensity")
        {
            double v = 0.0;
            if (!parseDouble(val, v) || v < 0.0)
            {
                error = "invalid intensity=" + val;
                return false;
            }
            out.intensity = static_cast<float>(v);
        }
        else if (key == "world_anchored")
        {
            if (val == "1" || val == "true") out.world_anchored = true;
            else if (val == "0" || val == "false") out.world_anchored = false;
            else
            {
                error = "invalid world_anchored=" + val;
                return false;
            }
        }
        else if (key == "tag")
        {
            out.tag.clear();
            out.tag.reserve(val.size());
            for (char c : val)
            {
                if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                    c == '_' || c == '-' || c == '.')
                {
                    out.tag.push_back(c);
                }
            }
        }
        else
        {
            error = "unknown key '" + key + "'";
            return false;
        }
    }

    if (out.mode == LidarGhostCommandMode::None)
    {
        error = "missing mode (beam|world|random_ahead|clear)";
        return false;
    }
    if (out.mode == LidarGhostCommandMode::Beam && (!has_range || !has_bearing))
    {
        error = "mode=beam requires range=<m> and bearing_deg=<deg>";
        return false;
    }
    if (out.mode == LidarGhostCommandMode::World && (!has_x || !has_y))
    {
        error = "mode=world requires x=<m> and y=<m>";
        return false;
    }
    if (out.mode == LidarGhostCommandMode::RandomAhead)
    {
        if (out.max_range_m <= out.min_range_m)
        {
            error = "mode=random_ahead requires max_r > min_r";
            return false;
        }
        if (out.max_bearing_deg < out.min_bearing_deg)
        {
            error = "mode=random_ahead requires max_bearing_deg >= min_bearing_deg";
            return false;
        }
    }
    return true;
}

inline double lidarBeamDeviceBearingRad(const LidarScanGeometry2D &geom, uint32_t beam_idx)
{
    return geom.angle_min_rad +
           static_cast<double>(beam_idx) * static_cast<double>(geom.sweep_direction) * geom.angle_increment_rad;
}

inline double lidarBeamPhysBearingRad(const LidarScanGeometry2D &geom, uint32_t beam_idx)
{
    const double dev = lidarBeamDeviceBearingRad(geom, beam_idx);
    return geom.upside_down ? -dev : dev;
}

inline void lidarPointToWorld2D(const SweptPose2D &world_T_lidar, double phys_bearing_rad, double range_m,
                                double &world_pt_x_m, double &world_pt_y_m)
{
    const double world_ang = world_T_lidar.yaw_rad + phys_bearing_rad;
    world_pt_x_m           = world_T_lidar.x_m + range_m * std::cos(world_ang);
    world_pt_y_m           = world_T_lidar.y_m + range_m * std::sin(world_ang);
}

inline bool findNearestBeamForDeviceBearing(const LidarScanGeometry2D &geom, double dev_bearing_rad,
                                            uint32_t &out_beam_idx)
{
    if (geom.num_beams == 0u || geom.angle_increment_rad <= 0.0) return false;
    const double dir   = static_cast<double>(geom.sweep_direction >= 0 ? 1 : -1);
    const double step  = dir * geom.angle_increment_rad;
    const double span  = static_cast<double>(geom.num_beams - 1u) * geom.angle_increment_rad;
    const double raw_d = dev_bearing_rad - geom.angle_min_rad;
    double       delta = raw_d * dir;
    constexpr double kTwoPi = 6.28318530717958647692;
    while (delta < -0.5 * geom.angle_increment_rad) delta += kTwoPi;
    while (delta > span + 0.5 * geom.angle_increment_rad && delta - kTwoPi >= -0.5 * geom.angle_increment_rad)
    {
        delta -= kTwoPi;
    }
    if (delta < -0.5 * geom.angle_increment_rad || delta > span + 0.5 * geom.angle_increment_rad) return false;
    const long long idx = std::llround(delta / std::abs(step));
    if (idx < 0 || static_cast<uint64_t>(idx) >= geom.num_beams) return false;
    out_beam_idx = static_cast<uint32_t>(idx);
    if (geom.beam_inside_view && out_beam_idx < geom.beam_inside_view->size() &&
        (*geom.beam_inside_view)[out_beam_idx] == 0u)
    {
        return false;
    }
    return true;
}

inline bool worldPointToLidarBeam(const LidarScanGeometry2D &geom, const SweptPose2D &world_T_lidar,
                                  double world_pt_x_m, double world_pt_y_m,
                                  uint32_t &out_beam_idx, double &out_range_m, double &out_dev_bearing_rad)
{
    const double dx = world_pt_x_m - world_T_lidar.x_m;
    const double dy = world_pt_y_m - world_T_lidar.y_m;
    const double r  = std::hypot(dx, dy);
    if (!std::isfinite(r) || r < geom.min_range_m || r > geom.max_range_m) return false;
    const double phys_bearing_rad = wrapPiSwept(std::atan2(dy, dx) - world_T_lidar.yaw_rad);
    const double dev_bearing_rad  = geom.upside_down ? -phys_bearing_rad : phys_bearing_rad;
    if (!findNearestBeamForDeviceBearing(geom, dev_bearing_rad, out_beam_idx)) return false;
    out_range_m         = r;
    out_dev_bearing_rad = lidarBeamDeviceBearingRad(geom, out_beam_idx);
    return true;
}

class SweptLidarGhostTracker
{
public:
    void reset()
    {
        active_ghosts_.clear();
        next_ghost_id_ = 1u;
    }

    std::size_t activeCount() const { return active_ghosts_.size(); }

    void stepScan(const SweptLidarGhostConfig &cfg,
                  const LidarScanGeometry2D &geom,
                  const SweptPose2D &world_T_lidar,
                  int64_t sim_ns,
                  uint64_t scan_seq,
                  uint16_t sensor_id,
                  const std::string &link_name,
                  const std::vector<LidarGhostCommand> &pending_cmds,
                  std::mt19937 &ghost_rng,
                  std::vector<float> &ranges_buf,
                  std::vector<float> &intensities_buf,
                  std::vector<LidarGhostEvent> *events_out)
    {
        if (cfg.lone_ghost_rate_per_scan <= 0.0 && pending_cmds.empty() && active_ghosts_.empty()) return;
        if (geom.num_beams == 0u || ranges_buf.size() != geom.num_beams ||
            intensities_buf.size() != geom.num_beams)
        {
            return;
        }

        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

        auto spawnOpenSpaceRandom = [&](LidarGhostKind kind, double min_r, double max_r,
                                        double min_b_deg, double max_b_deg, double clearance_m,
                                        uint32_t sweeps, float intensity, bool world_anchored,
                                        const std::string &tag) {
            const double lo_r = std::max(geom.min_range_m, min_r);
            const double hi_r = std::min(geom.max_range_m, max_r);
            if (hi_r <= lo_r) return;
            std::vector<uint32_t> cand_beams;
            cand_beams.reserve(geom.num_beams);
            for (uint32_t i = 0u; i < geom.num_beams; ++i)
            {
                if (geom.beam_inside_view && i < geom.beam_inside_view->size() &&
                    (*geom.beam_inside_view)[i] == 0u)
                {
                    continue;
                }
                const double b_deg = lidarBeamDeviceBearingRad(geom, i) / kDegToRad;
                if (b_deg >= min_b_deg - 1e-9 && b_deg <= max_b_deg + 1e-9)
                {
                    cand_beams.push_back(i);
                }
            }
            if (cand_beams.empty()) return;

            std::uniform_int_distribution<std::size_t> u_idx(0u, cand_beams.size() - 1u);
            std::uniform_real_distribution<double>     u_r(lo_r, hi_r);
            for (int attempt = 0; attempt < 32; ++attempt)
            {
                const uint32_t b_idx  = cand_beams[u_idx(ghost_rng)];
                const double   cand_r = u_r(ghost_rng);
                const double   true_r = static_cast<double>(ranges_buf[b_idx]);
                if (true_r > 0.0 && true_r < cand_r + clearance_m) continue;

                ActiveLoneGhost g{};
                g.ghost_id        = next_ghost_id_++;
                g.kind            = kind;
                g.tag             = tag;
                g.world_anchored  = world_anchored;
                g.beam_idx        = b_idx;
                g.range_m         = cand_r;
                g.intensity       = intensity;
                g.lifetime_sweeps = std::max<uint32_t>(1u, sweeps);
                const double phys = lidarBeamPhysBearingRad(geom, b_idx);
                lidarPointToWorld2D(world_T_lidar, phys, cand_r, g.world_pt_x_m, g.world_pt_y_m);
                active_ghosts_.push_back(std::move(g));
                return;
            }
        };

        for (const LidarGhostCommand &cmd : pending_cmds)
        {
            if (cmd.mode == LidarGhostCommandMode::Clear)
            {
                active_ghosts_.clear();
                continue;
            }
            const float eff_intensity = (cmd.intensity >= 0.0f) ? cmd.intensity : cfg.lone_ghost_intensity;
            if (cmd.mode == LidarGhostCommandMode::Beam)
            {
                uint32_t b_idx = 0u;
                if (!findNearestBeamForDeviceBearing(geom, cmd.bearing_deg * kDegToRad, b_idx)) continue;
                if (cmd.range_m < geom.min_range_m || cmd.range_m > geom.max_range_m) continue;
                ActiveLoneGhost g{};
                g.ghost_id        = next_ghost_id_++;
                g.kind            = LidarGhostKind::ScheduledBeam;
                g.tag             = cmd.tag;
                g.world_anchored  = cmd.world_anchored;
                g.beam_idx        = b_idx;
                g.range_m         = cmd.range_m;
                g.intensity       = eff_intensity;
                g.lifetime_sweeps = std::max<uint32_t>(1u, cmd.sweeps);
                const double phys = lidarBeamPhysBearingRad(geom, b_idx);
                lidarPointToWorld2D(world_T_lidar, phys, cmd.range_m, g.world_pt_x_m, g.world_pt_y_m);
                active_ghosts_.push_back(std::move(g));
            }
            else if (cmd.mode == LidarGhostCommandMode::World)
            {
                ActiveLoneGhost g{};
                g.ghost_id        = next_ghost_id_++;
                g.kind            = LidarGhostKind::ScheduledWorld;
                g.tag             = cmd.tag;
                g.world_anchored  = true;
                g.world_pt_x_m    = cmd.world_pt_x_m;
                g.world_pt_y_m    = cmd.world_pt_y_m;
                g.intensity       = eff_intensity;
                g.lifetime_sweeps = std::max<uint32_t>(1u, cmd.sweeps);
                active_ghosts_.push_back(std::move(g));
            }
            else if (cmd.mode == LidarGhostCommandMode::RandomAhead)
            {
                spawnOpenSpaceRandom(LidarGhostKind::ScheduledRandomAhead, cmd.min_range_m, cmd.max_range_m,
                                     cmd.min_bearing_deg, cmd.max_bearing_deg, cmd.clearance_m, cmd.sweeps,
                                     eff_intensity, cmd.world_anchored, cmd.tag);
            }
        }

        if (cfg.lone_ghost_rate_per_scan > 0.0)
        {
            std::poisson_distribution<uint32_t> pois(cfg.lone_ghost_rate_per_scan);
            const uint32_t                      n_new = std::min<uint32_t>(20u, pois(ghost_rng));
            std::uniform_int_distribution<uint32_t> u_sweeps(
                std::max<uint32_t>(1u, cfg.lone_ghost_min_sweeps),
                std::max<uint32_t>(std::max<uint32_t>(1u, cfg.lone_ghost_min_sweeps), cfg.lone_ghost_max_sweeps));
            for (uint32_t k = 0u; k < n_new; ++k)
            {
                spawnOpenSpaceRandom(LidarGhostKind::LoneStochastic, cfg.lone_ghost_min_range_m,
                                     cfg.lone_ghost_max_range_m, cfg.lone_ghost_min_bearing_deg,
                                     cfg.lone_ghost_max_bearing_deg, cfg.lone_ghost_open_clearance_m,
                                     u_sweeps(ghost_rng), cfg.lone_ghost_intensity, cfg.lone_ghost_world_anchored,
                                     "stochastic");
            }
        }

        std::vector<ActiveLoneGhost> survivors;
        survivors.reserve(active_ghosts_.size());
        for (ActiveLoneGhost &g : active_ghosts_)
        {
            uint32_t emit_beam = g.beam_idx;
            double   emit_r    = g.range_m;
            double   emit_dev  = 0.0;
            bool     visible   = false;

            if (g.world_anchored)
            {
                visible = worldPointToLidarBeam(geom, world_T_lidar, g.world_pt_x_m, g.world_pt_y_m,
                                                emit_beam, emit_r, emit_dev);
            }
            else if (emit_beam < geom.num_beams &&
                     (!geom.beam_inside_view || emit_beam >= geom.beam_inside_view->size() ||
                      (*geom.beam_inside_view)[emit_beam] != 0u) &&
                     emit_r >= geom.min_range_m && emit_r <= geom.max_range_m)
            {
                emit_dev = lidarBeamDeviceBearingRad(geom, emit_beam);
                visible  = true;
            }

            if (visible)
            {
                const double true_r    = static_cast<double>(ranges_buf[emit_beam]);
                const bool   force_out = (g.kind == LidarGhostKind::ScheduledBeam);
                if (force_out || true_r <= 0.0 || emit_r < true_r)
                {
                    ranges_buf[emit_beam]      = static_cast<float>(emit_r);
                    intensities_buf[emit_beam] = g.intensity;
                    if (events_out)
                    {
                        double wx = g.world_pt_x_m;
                        double wy = g.world_pt_y_m;
                        if (!g.world_anchored)
                        {
                            lidarPointToWorld2D(world_T_lidar, lidarBeamPhysBearingRad(geom, emit_beam), emit_r, wx, wy);
                        }
                        LidarGhostEvent ev{};
                        ev.sim_ns              = sim_ns;
                        ev.scan_seq            = scan_seq;
                        ev.sensor_id           = sensor_id;
                        ev.link_name           = link_name;
                        ev.kind                = g.kind;
                        ev.tag                 = g.tag;
                        ev.ghost_id            = g.ghost_id;
                        ev.sweep_k             = g.sweeps_emitted + 1u;
                        ev.lifetime_sweeps     = g.lifetime_sweeps;
                        ev.beam_idx            = emit_beam;
                        ev.lidar_bearing_rad   = emit_dev;
                        ev.range_m             = emit_r;
                        ev.true_range_m        = true_r;
                        ev.intensity           = g.intensity;
                        ev.world_pt_x_m        = wx;
                        ev.world_pt_y_m        = wy;
                        ev.world_t_lidar_x_m   = world_T_lidar.x_m;
                        ev.world_t_lidar_y_m   = world_T_lidar.y_m;
                        ev.world_yaw_lidar_rad = world_T_lidar.yaw_rad;
                        events_out->push_back(std::move(ev));
                    }
                }
            }

            ++g.sweeps_emitted;
            if (g.sweeps_emitted < g.lifetime_sweeps)
            {
                survivors.push_back(std::move(g));
            }
        }
        active_ghosts_.swap(survivors);
    }

private:
    std::vector<ActiveLoneGhost> active_ghosts_;
    uint64_t                     next_ghost_id_ = 1u;
};

inline std::string escapeJsonGhostString(const std::string &in)
{
    std::string out;
    out.reserve(in.size());
    for (char c : in)
    {
        if (c == '"' || c == '\\')
        {
            out.push_back('\\');
            out.push_back(c);
        }
        else if (static_cast<unsigned char>(c) >= 0x20u)
        {
            out.push_back(c);
        }
    }
    return out;
}

inline std::string formatLidarGhostEventJsonl(const LidarGhostEvent &ev)
{
    std::ostringstream oss;
    oss << std::fixed;
    oss << "{\"sim_ns\":" << ev.sim_ns
        << ",\"scan_seq\":" << ev.scan_seq
        << ",\"sensor_id\":" << ev.sensor_id
        << ",\"link_name\":\"" << escapeJsonGhostString(ev.link_name) << "\""
        << ",\"kind\":\"" << lidarGhostKindName(ev.kind) << "\""
        << ",\"tag\":\"" << escapeJsonGhostString(ev.tag) << "\""
        << ",\"ghost_id\":" << ev.ghost_id
        << ",\"sweep_k\":" << ev.sweep_k
        << ",\"lifetime_sweeps\":" << ev.lifetime_sweeps
        << ",\"beam_idx\":" << ev.beam_idx
        << ",\"bearing_sensor_rad\":" << std::setprecision(6) << ev.lidar_bearing_rad
        << ",\"range_m\":" << std::setprecision(4) << ev.range_m
        << ",\"true_range_m\":" << std::setprecision(4) << ev.true_range_m
        << ",\"intensity\":" << std::setprecision(1) << ev.intensity
        << ",\"world_x_m\":" << std::setprecision(4) << ev.world_pt_x_m
        << ",\"world_y_m\":" << std::setprecision(4) << ev.world_pt_y_m
        << ",\"lidar_world_x_m\":" << std::setprecision(4) << ev.world_t_lidar_x_m
        << ",\"lidar_world_y_m\":" << std::setprecision(4) << ev.world_t_lidar_y_m
        << ",\"lidar_world_yaw_rad\":" << std::setprecision(6) << ev.world_yaw_lidar_rad
        << "}\n";
    return oss.str();
}

}  // namespace gazebo_sim
