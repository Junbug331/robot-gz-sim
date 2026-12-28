#pragma once

// Pure C++17, ROS-free and Gazebo-free 2D body OBB cache policy for tracked robots.
// Avoids recomputing per-link 2D oriented bounding boxes on every 50 Hz person tick while
// automatically invalidating on model roll/pitch changes, caster swivels, or arm motion.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace gazebo_sim
{

struct RobotObb2D
{
    double center_x_m    = 0.0;
    double center_y_m    = 0.0;
    double half_length_m = 0.0;
    double half_width_m  = 0.0;
};

// Compact per-link pose signature in model frame.
// - When `axis_only == false`: (r0, r1, r2, r3) stores the unit quaternion (qx, qy, qz, qw) of model_T_link.
// - When `axis_only == true` (centered symmetric cylinder/sphere link, e.g. drive wheel):
//   (r0, r1, r2) stores the cylinder symmetry axis in model frame (or (0,0,0) for centered sphere),
//   making the signature invariant to wheel spin about its own axle while detecting any swivel/tilt.
struct RobotObbLinkSignature
{
    double x         = 0.0;
    double y         = 0.0;
    double z         = 0.0;
    double r0        = 0.0;
    double r1        = 0.0;
    double r2        = 0.0;
    double r3        = 1.0;
    bool   axis_only = false;
};

class RobotObbCache
{
public:
    static constexpr double kAttitudeTolRad = 1e-4;
    static constexpr double kPosTolM        = 1e-5;
    static constexpr double kAxisTol        = 1e-5;
    static constexpr double kQuatDotMin     = 1.0 - 1e-9;

    void clear()
    {
        valid_ = false;
        link_sigs_.clear();
        cached_obb_   = RobotObb2D{};
        cached_roll_  = 0.0;
        cached_pitch_ = 0.0;
    }

    bool valid() const noexcept { return valid_; }
    const RobotObb2D &cachedObb() const noexcept { return cached_obb_; }
    uint64_t hitCount() const noexcept { return hits_; }
    uint64_t missCount() const noexcept { return misses_; }

    // Returns true if the cached OBB is mathematically invariant for the current model attitude
    // (roll, pitch) and current model-frame link signatures.
    bool canReuse(double roll_rad, double pitch_rad, const std::vector<RobotObbLinkSignature> &current_sigs) noexcept
    {
        if (!valid_ || !std::isfinite(roll_rad) || !std::isfinite(pitch_rad) ||
            current_sigs.size() != link_sigs_.size())
        {
            ++misses_;
            return false;
        }
        if (std::abs(roll_rad - cached_roll_) > kAttitudeTolRad ||
            std::abs(pitch_rad - cached_pitch_) > kAttitudeTolRad)
        {
            ++misses_;
            return false;
        }
        const bool need_z = (std::abs(roll_rad) > kAttitudeTolRad || std::abs(pitch_rad) > kAttitudeTolRad);
        for (std::size_t i = 0u; i < current_sigs.size(); ++i)
        {
            const RobotObbLinkSignature &a = current_sigs[i];
            const RobotObbLinkSignature &b = link_sigs_[i];
            if (a.axis_only != b.axis_only)
            {
                ++misses_;
                return false;
            }
            if (std::abs(a.x - b.x) > kPosTolM || std::abs(a.y - b.y) > kPosTolM)
            {
                ++misses_;
                return false;
            }
            if (need_z && std::abs(a.z - b.z) > kPosTolM)
            {
                ++misses_;
                return false;
            }
            if (a.axis_only)
            {
                if (std::abs(a.r0 - b.r0) > kAxisTol || std::abs(a.r1 - b.r1) > kAxisTol ||
                    std::abs(a.r2 - b.r2) > kAxisTol)
                {
                    ++misses_;
                    return false;
                }
            }
            else
            {
                const double dot = std::abs(a.r0 * b.r0 + a.r1 * b.r1 + a.r2 * b.r2 + a.r3 * b.r3);
                if (dot < kQuatDotMin)
                {
                    ++misses_;
                    return false;
                }
            }
        }
        ++hits_;
        return true;
    }

    void store(double roll_rad, double pitch_rad, const std::vector<RobotObbLinkSignature> &sigs,
               const RobotObb2D &obb)
    {
        if (!std::isfinite(roll_rad) || !std::isfinite(pitch_rad) ||
            !std::isfinite(obb.center_x_m) || !std::isfinite(obb.center_y_m) ||
            !std::isfinite(obb.half_length_m) || !std::isfinite(obb.half_width_m))
        {
            valid_ = false;
            return;
        }
        cached_roll_  = roll_rad;
        cached_pitch_ = pitch_rad;
        link_sigs_    = sigs;
        cached_obb_   = obb;
        valid_        = true;
    }

private:
    bool                               valid_        = false;
    double                             cached_roll_  = 0.0;
    double                             cached_pitch_ = 0.0;
    std::vector<RobotObbLinkSignature> link_sigs_;
    RobotObb2D                         cached_obb_{};
    uint64_t                           hits_         = 0u;
    uint64_t                           misses_       = 0u;
};

}  // namespace gazebo_sim
