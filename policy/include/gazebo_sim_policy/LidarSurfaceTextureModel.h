#pragma once

// Pure C++17, ROS-free and Gazebo-free world-anchored 2D spatial surface-texture model for 2D LiDAR.
// Models physical wall micro-roughness / waviness as a deterministic C^1 cubic-Hermite lattice field
// evaluated at the beam's true world hit point (wx, wy).
//
// Physical properties:
//   - At standstill, (wx, wy) is fixed -> temporal scan-to-scan scatter stays at the sensor's pure
//     white-noise floor (e.g. ~1.2 mm for STL-27L) while odd-vs-even wall profiles agree (r > 0.90).
//   - Along any wall (standing or driving), spatial roughness adds wall_texture_std_m in quadrature
//     with white noise (e.g. sqrt(1.2^2 + 2.4^2) ~ 2.7-3.0 mm) with smooth spatial correlation length
//     wall_texture_corr_len_m (~0.25-0.30 m).
//   - Zero heap allocations, O(1) arithmetic, zero RNG stream consumption, exact 0.0 when disabled.

#include <cmath>
#include <cstdint>

namespace gazebo_sim
{

namespace detail
{

inline double hashLattice2dUniformSigned(int64_t ix, int64_t iy, uint32_t seed) noexcept
{
    uint64_t h = static_cast<uint64_t>(ix) * 0x9E3779B185EBCA87ULL;
    h ^= static_cast<uint64_t>(iy) * 0xC2B2AE3D27D4EB4FULL;
    h ^= static_cast<uint64_t>(seed) * 0x165667B19E3779F9ULL;
    h ^= (h >> 30u);
    h *= 0xBF58476D1CE4E5B9ULL;
    h ^= (h >> 27u);
    h *= 0x94D049BB133111EBULL;
    h ^= (h >> 31u);
    // Map top 53 bits to [-1.0, +1.0) uniformly.
    constexpr double kInv53 = 1.0 / 9007199254740992.0;  // 2^-53
    const double u01 = static_cast<double>(h >> 11u) * kInv53;
    return 2.0 * u01 - 1.0;
}

}  // namespace detail

// Evaluate deterministic zero-mean, unit-variance C^1 2D world-anchored texture value at (wx, wy).
// Returns exact 0.0 when wall_texture_std_m <= 0.0 or inputs are non-finite.
inline double evaluateWorldSurfaceTextureM(double world_hit_x_m,
                                           double world_hit_y_m,
                                           double wall_texture_std_m,
                                           double wall_texture_corr_len_m,
                                           uint32_t seed) noexcept
{
    if (!std::isfinite(wall_texture_std_m) || wall_texture_std_m <= 0.0) return 0.0;
    if (!std::isfinite(wall_texture_corr_len_m) || wall_texture_corr_len_m <= 0.0) return 0.0;
    if (!std::isfinite(world_hit_x_m) || !std::isfinite(world_hit_y_m)) return 0.0;

    const double inv_l = 1.0 / wall_texture_corr_len_m;
    const double gx    = world_hit_x_m * inv_l;
    const double gy    = world_hit_y_m * inv_l;
    const double fx0   = std::floor(gx);
    const double fy0   = std::floor(gy);
    const int64_t ix   = static_cast<int64_t>(fx0);
    const int64_t iy   = static_cast<int64_t>(fy0);
    const double tx    = gx - fx0;
    const double ty    = gy - fy0;

    // Cubic Hermite C^1 smoothstep s(t) = 3t^2 - 2t^3.
    const double sx = tx * tx * (3.0 - 2.0 * tx);
    const double sy = ty * ty * (3.0 - 2.0 * ty);

    const double u00 = detail::hashLattice2dUniformSigned(ix, iy, seed);
    const double u10 = detail::hashLattice2dUniformSigned(ix + 1, iy, seed);
    const double u01 = detail::hashLattice2dUniformSigned(ix, iy + 1, seed);
    const double u11 = detail::hashLattice2dUniformSigned(ix + 1, iy + 1, seed);

    const double row0 = u00 + sx * (u10 - u00);
    const double row1 = u01 + sx * (u11 - u01);
    const double raw  = row0 + sy * (row1 - row0);

    // Exact analytical unit-variance normalization for 2D bilinear cubic-Hermite of Uniform[-1, 1]:
    // Var(raw) = (1/3) * (26/35)^2 = 676 / 3675 -> 1 / sqrt(Var) = (35 * sqrt(3)) / 26.
    constexpr double kUnitStdScale = 2.3316068563427586;
    return wall_texture_std_m * (raw * kUnitStdScale);
}

}  // namespace gazebo_sim
