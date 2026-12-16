#pragma once

// Pure C++17, ROS-free and Gazebo-free RNG seed resolution and SplitMix64 per-sensor
// derivation. Seed 0 draws fresh non-zero OS entropy; explicit seeds > 0 replay exactly.

#include <atomic>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <random>

namespace gazebo_sim
{

enum class SensorSeedStream : uint64_t
{
    Wheel     = 1u,
    Lidar0    = 2u,
    Lidar1    = 3u,
    ImuModel  = 4u,
    ImuJitter = 5u,
    Depth0    = 6u,
    Depth1    = 7u,
    D455Front = 8u,
    D455Back  = 9u,
    Arm       = 10u,
    Camera0   = 11u,
    Camera1   = 12u,
};

inline uint64_t splitMix64Next(uint64_t &state) noexcept
{
    state += 0x9E3779B97F4A7C15ULL;
    uint64_t z = state;
    z          = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z          = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

// Derive an independent non-zero 32-bit sensor seed from a master seed and stream index.
inline uint32_t deriveSensorSeed(uint32_t master_seed, uint64_t stream_index) noexcept
{
    uint64_t state = (static_cast<uint64_t>(master_seed) << 32) ^
                     (stream_index * 0x9E3779B97F4A7C15ULL);
    uint32_t seed = static_cast<uint32_t>(splitMix64Next(state) >> 32);
    if (seed == 0u) seed = static_cast<uint32_t>(splitMix64Next(state));
    return seed != 0u ? seed : 1u;
}

inline uint32_t deriveSensorSeed(uint32_t master_seed, SensorSeedStream stream) noexcept
{
    return deriveSensorSeed(master_seed, static_cast<uint64_t>(stream));
}

// Draw a non-zero 32-bit seed from OS entropy mixed with monotonic clock and call counter.
inline uint32_t drawEntropySeed32()
{
    static std::atomic<uint64_t> call_counter{1u};
    std::random_device           rd;
    const uint64_t               r0 = static_cast<uint64_t>(rd());
    const uint64_t               r1 = static_cast<uint64_t>(rd());
    const uint64_t               t  = static_cast<uint64_t>(
        std::chrono::steady_clock::now().time_since_epoch().count());
    const uint64_t c     = call_counter.fetch_add(1u, std::memory_order_relaxed);
    uint64_t       state = ((r0 << 32) ^ r1) ^ (t * 0xD1B54A32D192ED03ULL) ^ (c * 0x9E3779B97F4A7C15ULL);
    uint32_t       seed  = static_cast<uint32_t>(splitMix64Next(state) >> 32);
    if (seed == 0u) seed = static_cast<uint32_t>(splitMix64Next(state));
    return seed != 0u ? seed : 1u;
}

// Resolve a configured seed: 0 draws OS entropy; any non-zero value is returned verbatim.
inline uint32_t resolveSeed32(uint32_t requested_seed, bool *was_entropy = nullptr)
{
    if (requested_seed != 0u)
    {
        if (was_entropy) *was_entropy = false;
        return requested_seed;
    }
    if (was_entropy) *was_entropy = true;
    return drawEntropySeed32();
}

// Parse an optional positive uint32 seed from an environment variable.
inline bool parseEnvSeed32(const char *env_name, uint32_t &out_seed) noexcept
{
    if (!env_name || !*env_name) return false;
    const char *raw = std::getenv(env_name);
    if (!raw || !*raw) return false;
    const std::size_t len = std::strlen(raw);
    uint64_t          val = 0u;
    const auto        res = std::from_chars(raw, raw + len, val, 10);
    if (res.ec != std::errc{} || res.ptr != raw + len || val == 0u || val > 0xFFFFFFFFULL) return false;
    out_seed = static_cast<uint32_t>(val);
    return true;
}

}  // namespace gazebo_sim
