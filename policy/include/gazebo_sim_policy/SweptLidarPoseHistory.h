#pragma once

// Pure C++17 causal 3D SE(3) pose history and SLERP interpolator for swept 2D LiDAR
// motion distortion. ROS-free and Gazebo-free so host unit tests and SweptLidarPlugin
// share one exact implementation.

#include <gazebo_sim_policy/SweptLidarNoiseModel.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace gazebo_sim
{

struct StampedSe3Pose
{
    int64_t               sim_ns = 0;
    std::array<double, 3> world_t_lidar{0.0, 0.0, 0.0};
    std::array<double, 4> world_q_lidar_xyzw{0.0, 0.0, 0.0, 1.0};
};

// Exact emission time offset [ns] of beam `beam_idx` from scan_start_sim_ns.
inline int64_t computeBeamOffsetNs(uint32_t beam_idx,
                                   uint32_t num_beams,
                                   int64_t active_sweep_ns,
                                   bool full_circle)
{
    if (num_beams <= 1u || active_sweep_ns <= 0) return 0;
    const uint32_t denom = full_circle ? num_beams : (num_beams - 1u);
    const double   frac  = static_cast<double>(std::min(beam_idx, denom)) / static_cast<double>(denom);
    return static_cast<int64_t>(std::llround(frac * static_cast<double>(active_sweep_ns)));
}

// Causal due offset [ns] for slice `slice` when continuous per-beam interpolation is enabled:
// fires at the exact emission timestamp of the slice's last beam (i_end - 1), guaranteeing
// every beam i in [i_begin, i_end) has t_beam(i) <= sim_ns (zero future peeking).
// For the final slice (slice == slices_per_rev - 1), i_end - 1 == num_beams - 1, so the due
// offset equals computeSweptScanSpanNs(num_beams, active_sweep_ns, full_circle) exactly.
inline int64_t computeCausalSliceDueOffsetNs(uint32_t slice,
                                             uint32_t slices_per_rev,
                                             int64_t scan_period_ns,
                                             int64_t active_sweep_ns,
                                             bool full_circle,
                                             uint32_t num_beams)
{
    if (slices_per_rev <= 1u) return std::max<int64_t>(0, scan_period_ns);
    if (num_beams <= 1u)
    {
        return computeSweptSliceOffsetNs(slice, slices_per_rev, scan_period_ns,
                                         active_sweep_ns, full_circle, num_beams);
    }
    const uint32_t clamped_slice = std::min(slice, slices_per_rev - 1u);
    const uint32_t i_begin       = static_cast<uint32_t>(
        (static_cast<uint64_t>(clamped_slice) * static_cast<uint64_t>(num_beams)) / slices_per_rev);
    const uint32_t i_end = static_cast<uint32_t>(
        (static_cast<uint64_t>(clamped_slice + 1u) * static_cast<uint64_t>(num_beams)) / slices_per_rev);
    const uint32_t last_beam = (i_end > i_begin) ? (i_end - 1u) : std::min(i_begin, num_beams - 1u);
    return computeBeamOffsetNs(last_beam, num_beams, active_sweep_ns, full_circle);
}

inline std::array<double, 4> normalizeQuatXyzw(const std::array<double, 4> &q_xyzw)
{
    const double norm_sq = q_xyzw[0] * q_xyzw[0] + q_xyzw[1] * q_xyzw[1] +
                           q_xyzw[2] * q_xyzw[2] + q_xyzw[3] * q_xyzw[3];
    if (!std::isfinite(norm_sq) || norm_sq <= 1e-30) return {0.0, 0.0, 0.0, 1.0};
    const double inv_norm = 1.0 / std::sqrt(norm_sq);
    return {q_xyzw[0] * inv_norm, q_xyzw[1] * inv_norm, q_xyzw[2] * inv_norm, q_xyzw[3] * inv_norm};
}

inline std::array<double, 4> slerpQuatXyzw(const std::array<double, 4> &world_q_a_xyzw,
                                           const std::array<double, 4> &world_q_b_xyzw,
                                           double u)
{
    const double                alpha = std::clamp(u, 0.0, 1.0);
    const std::array<double, 4> qa    = normalizeQuatXyzw(world_q_a_xyzw);
    std::array<double, 4>       qb    = normalizeQuatXyzw(world_q_b_xyzw);
    double                      dot   = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3];
    if (dot < 0.0)
    {
        qb  = {-qb[0], -qb[1], -qb[2], -qb[3]};
        dot = -dot;
    }
    dot = std::clamp(dot, -1.0, 1.0);
    if (dot > 0.9999995)
    {
        return normalizeQuatXyzw({
            qa[0] + alpha * (qb[0] - qa[0]),
            qa[1] + alpha * (qb[1] - qa[1]),
            qa[2] + alpha * (qb[2] - qa[2]),
            qa[3] + alpha * (qb[3] - qa[3]),
        });
    }
    const double theta   = std::acos(dot);
    const double inv_sin = 1.0 / std::sin(theta);
    const double wa      = std::sin((1.0 - alpha) * theta) * inv_sin;
    const double wb      = std::sin(alpha * theta) * inv_sin;
    return normalizeQuatXyzw({
        wa * qa[0] + wb * qb[0],
        wa * qa[1] + wb * qb[1],
        wa * qa[2] + wb * qb[2],
        wa * qa[3] + wb * qb[3],
    });
}

inline std::array<double, 3> rotateVecByQuatXyzw(const std::array<double, 4> &world_q_lidar_xyzw,
                                                 const std::array<double, 3> &lidar_vec)
{
    const double qx = world_q_lidar_xyzw[0];
    const double qy = world_q_lidar_xyzw[1];
    const double qz = world_q_lidar_xyzw[2];
    const double qw = world_q_lidar_xyzw[3];
    const double vx = lidar_vec[0];
    const double vy = lidar_vec[1];
    const double vz = lidar_vec[2];

    const double tx = 2.0 * (qy * vz - qz * vy);
    const double ty = 2.0 * (qz * vx - qx * vz);
    const double tz = 2.0 * (qx * vy - qy * vx);

    return {
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    };
}

// Fixed-capacity 3D SE(3) pose ring buffer (zero heap allocations per physics tick).
// Default 256 samples holds 256 ms at 1 kHz DART physics, covering even 5 Hz (200 ms) sweeps.
template <std::size_t Capacity = 256u>
class SweptLidarPoseHistory
{
    static_assert(Capacity >= 2u, "SweptLidarPoseHistory requires Capacity >= 2");

public:
    void reset()
    {
        head_  = 0u;
        count_ = 0u;
    }

    std::size_t size() const { return count_; }
    bool        empty() const { return count_ == 0u; }

    void push(int64_t sim_ns,
              const std::array<double, 3> &world_t_lidar,
              const std::array<double, 4> &world_q_lidar_xyzw)
    {
        std::array<double, 4> world_q_unit = normalizeQuatXyzw(world_q_lidar_xyzw);
        if (count_ > 0u)
        {
            StampedSe3Pose &latest = ring_[indexOf(count_ - 1u)];
            if (sim_ns < latest.sim_ns) return;
            const double dot = world_q_unit[0] * latest.world_q_lidar_xyzw[0] +
                               world_q_unit[1] * latest.world_q_lidar_xyzw[1] +
                               world_q_unit[2] * latest.world_q_lidar_xyzw[2] +
                               world_q_unit[3] * latest.world_q_lidar_xyzw[3];
            if (dot < 0.0)
            {
                world_q_unit = {-world_q_unit[0], -world_q_unit[1], -world_q_unit[2], -world_q_unit[3]};
            }
            if (sim_ns == latest.sim_ns)
            {
                latest.world_t_lidar      = world_t_lidar;
                latest.world_q_lidar_xyzw = world_q_unit;
                return;
            }
        }
        if (count_ < Capacity)
        {
            const std::size_t slot = indexOf(count_);
            ring_[slot]            = StampedSe3Pose{sim_ns, world_t_lidar, world_q_unit};
            ++count_;
        }
        else
        {
            ring_[head_] = StampedSe3Pose{sim_ns, world_t_lidar, world_q_unit};
            head_        = (head_ + 1u) % Capacity;
        }
    }

    bool sample(int64_t query_sim_ns, StampedSe3Pose &world_T_out) const
    {
        if (count_ == 0u) return false;
        const StampedSe3Pose &oldest = ring_[indexOf(0u)];
        if (count_ == 1u || query_sim_ns <= oldest.sim_ns)
        {
            world_T_out        = oldest;
            world_T_out.sim_ns = query_sim_ns;
            return true;
        }
        const StampedSe3Pose &latest = ring_[indexOf(count_ - 1u)];
        if (query_sim_ns >= latest.sim_ns)
        {
            world_T_out        = latest;
            world_T_out.sim_ns = query_sim_ns;
            return true;
        }
        // Reverse scan: causal slice queries always sit within the newest few ticks (~O(1)).
        for (std::size_t idx = count_ - 1u; idx >= 1u; --idx)
        {
            const StampedSe3Pose &world_T_a = ring_[indexOf(idx - 1u)];
            const StampedSe3Pose &world_T_b = ring_[indexOf(idx)];
            if (world_T_a.sim_ns <= query_sim_ns && query_sim_ns <= world_T_b.sim_ns)
            {
                const int64_t dt_ns = world_T_b.sim_ns - world_T_a.sim_ns;
                const double  u     = (dt_ns > 0)
                                          ? (static_cast<double>(query_sim_ns - world_T_a.sim_ns) /
                                             static_cast<double>(dt_ns))
                                          : 0.0;
                world_T_out.sim_ns        = query_sim_ns;
                world_T_out.world_t_lidar = {
                    world_T_a.world_t_lidar[0] + u * (world_T_b.world_t_lidar[0] - world_T_a.world_t_lidar[0]),
                    world_T_a.world_t_lidar[1] + u * (world_T_b.world_t_lidar[1] - world_T_a.world_t_lidar[1]),
                    world_T_a.world_t_lidar[2] + u * (world_T_b.world_t_lidar[2] - world_T_a.world_t_lidar[2]),
                };
                world_T_out.world_q_lidar_xyzw =
                    slerpQuatXyzw(world_T_a.world_q_lidar_xyzw, world_T_b.world_q_lidar_xyzw, u);
                return true;
            }
        }
        world_T_out        = latest;
        world_T_out.sim_ns = query_sim_ns;
        return true;
    }

    // Returns true if translation or orientation changed across samples bracketing [t_min_ns, t_max_ns].
    bool hasMotionOverRange(int64_t t_min_ns, int64_t t_max_ns) const
    {
        if (count_ < 2u) return false;
        const std::size_t     first_idx = firstBracketingIndex(t_min_ns);
        const StampedSe3Pose &ref       = ring_[indexOf(first_idx)];
        for (std::size_t idx = first_idx + 1u; idx < count_; ++idx)
        {
            const StampedSe3Pose &cur = ring_[indexOf(idx)];
            if (std::abs(cur.world_t_lidar[0] - ref.world_t_lidar[0]) > 1e-12 ||
                std::abs(cur.world_t_lidar[1] - ref.world_t_lidar[1]) > 1e-12 ||
                std::abs(cur.world_t_lidar[2] - ref.world_t_lidar[2]) > 1e-12)
            {
                return true;
            }
            const double dot = std::abs(cur.world_q_lidar_xyzw[0] * ref.world_q_lidar_xyzw[0] +
                                        cur.world_q_lidar_xyzw[1] * ref.world_q_lidar_xyzw[1] +
                                        cur.world_q_lidar_xyzw[2] * ref.world_q_lidar_xyzw[2] +
                                        cur.world_q_lidar_xyzw[3] * ref.world_q_lidar_xyzw[3]);
            if (dot < 1.0 - 1e-12) return true;
            if (cur.sim_ns >= t_max_ns) break;
        }
        return false;
    }

    // Expands [z_lo_inout, z_hi_inout] to cover the Z envelope of all rays emitted across [t_min_ns, t_max_ns],
    // ensuring 3D roll/pitch tilt or heave during a slice is never prematurely Z-culled.
    void expandZBandOverRange(int64_t t_min_ns, int64_t t_max_ns, double max_range_m,
                              double &z_lo_inout, double &z_hi_inout) const
    {
        if (count_ == 0u) return;
        const std::size_t first_idx = firstBracketingIndex(t_min_ns);
        for (std::size_t idx = first_idx; idx < count_; ++idx)
        {
            const StampedSe3Pose &cur = ring_[indexOf(idx)];
            const auto            world_axis_x = rotateVecByQuatXyzw(cur.world_q_lidar_xyzw, {1.0, 0.0, 0.0});
            const auto            world_axis_y = rotateVecByQuatXyzw(cur.world_q_lidar_xyzw, {0.0, 1.0, 0.0});
            const double          max_abs_dir_z = std::hypot(world_axis_x[2], world_axis_y[2]);
            const double          z_tol         = max_range_m * max_abs_dir_z + 0.01;
            z_lo_inout = std::min(z_lo_inout, cur.world_t_lidar[2] - z_tol);
            z_hi_inout = std::max(z_hi_inout, cur.world_t_lidar[2] + z_tol);
            if (cur.sim_ns >= t_max_ns) break;
        }
    }

private:
    std::size_t indexOf(std::size_t logical_idx) const { return (head_ + logical_idx) % Capacity; }

    std::size_t firstBracketingIndex(int64_t t_min_ns) const
    {
        for (std::size_t idx = count_ - 1u; idx >= 1u; --idx)
        {
            if (ring_[indexOf(idx - 1u)].sim_ns <= t_min_ns) return idx - 1u;
        }
        return 0u;
    }

    std::array<StampedSe3Pose, Capacity> ring_{};
    std::size_t                          head_  = 0u;
    std::size_t                          count_ = 0u;
};

}  // namespace gazebo_sim
