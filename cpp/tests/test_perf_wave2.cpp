#include <gazebo_sim_policy/FisheyeCameraRemap.h>
#include <gazebo_sim_policy/JsonFastAppend.h>
#include <gazebo_sim_policy/ParallelRowPool.h>
#include <gazebo_sim_policy/PluginWireCodec.h>
#include <gazebo_sim_policy/PrimitiveRaycaster.h>
#include <gazebo_sim_policy/RobotObbCache.h>
#include <gazebo_sim_policy/StereoDepthNoiseModel.h>
#include <gazebo_sim_policy/SweptLidarPoseHistory.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

namespace
{

std::atomic<bool>     g_count_allocs{false};
std::atomic<uint64_t> g_alloc_count{0u};

struct ScopedAllocCounter
{
    ScopedAllocCounter()
    {
        g_alloc_count.store(0u, std::memory_order_relaxed);
        g_count_allocs.store(true, std::memory_order_release);
    }
    ~ScopedAllocCounter()
    {
        g_count_allocs.store(false, std::memory_order_release);
    }
    uint64_t count() const { return g_alloc_count.load(std::memory_order_acquire); }
};

}  // namespace

void *operator new(std::size_t size)
{
    if (g_count_allocs.load(std::memory_order_acquire))
    {
        g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    }
    if (size == 0u) size = 1u;
    void *p = std::malloc(size);
    if (!p) throw std::bad_alloc();
    return p;
}

void operator delete(void *p) noexcept
{
    std::free(p);
}

void operator delete(void *p, std::size_t) noexcept
{
    std::free(p);
}

namespace gazebo_sim
{
namespace
{

FisheyeRemapConfig makeFullHdFisheyeConfig(bool ir_enabled, bool chromatic_key, bool led_falloff, double noise_std)
{
    FisheyeRemapConfig cfg{};
    cfg.output_width               = 1920u;
    cfg.output_height              = 1080u;
    cfg.calib_width                = 1920u;
    cfg.calib_height               = 1080u;
    cfg.fx                         = 450.015;
    cfg.fy                         = 450.202;
    cfg.cx                         = 1003.161;
    cfg.cy                         = 595.683;
    cfg.fisheye_k                  = {-0.028212, 0.010529, -0.016584, 0.007508};
    cfg.src_width                  = 704u;
    cfg.src_height                 = 704u;
    cfg.src_cutoff_rad             = 1.56;
    cfg.src_f                      = 1.0 / cfg.src_cutoff_rad;
    cfg.image_circle_radius_px     = 560.0;
    cfg.vignette_feather_px        = 24.0;
    cfg.barrel_rim_outer_px        = 640.0;
    cfg.barrel_rim_feather_px      = 20.0;
    cfg.barrel_rim_gain            = 0.25;
    cfg.natural_vignette_strength  = 0.20;
    cfg.ir_bandpass_enabled        = ir_enabled;
    cfg.ir_chromatic_key_enabled   = chromatic_key;
    cfg.ir_coaxial_led_falloff_power = led_falloff ? 2.5 : 0.0;
    cfg.noise_stddev               = noise_std;
    cfg.noise_seed                 = 424242u;
    return cfg;
}

std::vector<uint8_t> makeSyntheticSourceRgb(uint32_t w, uint32_t h)
{
    std::vector<uint8_t> img(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 3u);
    for (uint32_t y = 0u; y < h; ++y)
    {
        for (uint32_t x = 0u; x < w; ++x)
        {
            const std::size_t off = (static_cast<std::size_t>(y) * w + x) * 3u;
            img[off + 0u]         = static_cast<uint8_t>((x * 3u + y) & 0xFFu);
            img[off + 1u]         = static_cast<uint8_t>((x + y * 2u) & 0xFFu);
            img[off + 2u]         = static_cast<uint8_t>((x * 5u + y * 3u) & 0xFFu);
        }
    }
    return img;
}

TEST(PerfWave2Test, ParallelRowPoolHandlesEdgeCasesAndConcurrentCallers)
{
    ParallelRowPool pool(4u);

    // 0 items and 1 item.
    std::atomic<uint32_t> hits{0u};
    pool.parallelFor(0u, 1u, [&](uint32_t, uint32_t) { hits.fetch_add(1u); });
    EXPECT_EQ(hits.load(), 0u);

    pool.parallelFor(1u, 1u, [&](uint32_t b, uint32_t e) { hits.fetch_add(e - b); });
    EXPECT_EQ(hits.load(), 1u);

    // Non-divisible size covered exactly once.
    constexpr uint32_t     kN = 137u;
    std::vector<uint32_t>  seen(kN, 0u);
    pool.parallelFor(kN, 7u, [&](uint32_t b, uint32_t e) {
        for (uint32_t i = b; i < e; ++i) seen[i] += 1u;
    });
    for (uint32_t i = 0u; i < kN; ++i) EXPECT_EQ(seen[i], 1u) << "at index " << i;

    // Concurrent callers (second caller gracefully executes inline without deadlock).
    std::vector<uint32_t> a(256u, 0u);
    std::vector<uint32_t> b(256u, 0u);
    std::thread t1([&]() {
        for (int iter = 0; iter < 50; ++iter)
        {
            pool.parallelFor(256u, 8u, [&](uint32_t lo, uint32_t hi) {
                for (uint32_t i = lo; i < hi; ++i) a[i] += 1u;
            });
        }
    });
    std::thread t2([&]() {
        for (int iter = 0; iter < 50; ++iter)
        {
            pool.parallelFor(256u, 8u, [&](uint32_t lo, uint32_t hi) {
                for (uint32_t i = lo; i < hi; ++i) b[i] += 1u;
            });
        }
    });
    t1.join();
    t2.join();
    for (uint32_t i = 0u; i < 256u; ++i)
    {
        EXPECT_EQ(a[i], 50u);
        EXPECT_EQ(b[i], 50u);
    }
}

TEST(PerfWave2Test, FisheyeParallelMatchesSequentialBitForBitAndSpeedsUp)
{
    const auto src = makeSyntheticSourceRgb(704u, 704u);

    struct ModeCase
    {
        const char *name;
        bool        ir;
        bool        chroma;
        bool        led;
        double      noise;
    };
    const ModeCase cases[] = {
        {"rgb_clean", false, false, false, 0.0},
        {"rgb_noise", false, false, false, 0.015},
        {"ir_legacy_clean", true, false, false, 0.0},
        {"ir_legacy_noise_led", true, false, true, 0.015},
        {"ir_chroma_clean", true, true, false, 0.0},
        {"ir_chroma_noise_led", true, true, true, 0.015},
    };

    std::vector<uint8_t> dst_seq(1920u * 1080u * 3u);
    std::vector<uint8_t> dst_par(1920u * 1080u * 3u);
    for (const auto &mc : cases)
    {
        const auto cfg = makeFullHdFisheyeConfig(mc.ir, mc.chroma, mc.led, mc.noise);
        FisheyeCameraRemap r_seq, r_par;
        std::string        why;
        ASSERT_TRUE(r_seq.configure(cfg, why)) << mc.name << ": " << why;
        ASSERT_TRUE(r_par.configure(cfg, why)) << mc.name << ": " << why;
        r_seq.setMaxThreads(1u);
        r_par.setMaxThreads(0u);

        // Verify 2 consecutive frames stay bit-for-bit identical (noise_state_ advances identically).
        for (int f = 0; f < 2; ++f)
        {
            ASSERT_TRUE(r_seq.remapRgb8(src.data(), 704u, 704u, dst_seq.data()));
            ASSERT_TRUE(r_par.remapRgb8(src.data(), 704u, 704u, dst_par.data()));
            EXPECT_EQ(dst_par, dst_seq) << "bit mismatch in mode=" << mc.name << " frame=" << f;
        }
    }

    // Benchmark 1080p IR chromatic-key + noise + LED falloff (Smart-Cart follower config).
    const auto         bench_cfg = makeFullHdFisheyeConfig(true, true, true, 0.015);
    FisheyeCameraRemap bench_seq, bench_par;
    std::string        why;
    ASSERT_TRUE(bench_seq.configure(bench_cfg, why)) << why;
    ASSERT_TRUE(bench_par.configure(bench_cfg, why)) << why;
    bench_seq.setMaxThreads(1u);
    bench_par.setMaxThreads(0u);

    // Warmup
    ASSERT_TRUE(bench_seq.remapRgb8(src.data(), 704u, 704u, dst_seq.data()));
    ASSERT_TRUE(bench_par.remapRgb8(src.data(), 704u, 704u, dst_par.data()));

    constexpr int kFrames = 12;
    const auto    t0      = std::chrono::steady_clock::now();
    for (int i = 0; i < kFrames; ++i)
    {
        ASSERT_TRUE(bench_seq.remapRgb8(src.data(), 704u, 704u, dst_seq.data()));
    }
    const auto t1 = std::chrono::steady_clock::now();
    for (int i = 0; i < kFrames; ++i)
    {
        ASSERT_TRUE(bench_par.remapRgb8(src.data(), 704u, 704u, dst_par.data()));
    }
    const auto   t2     = std::chrono::steady_clock::now();
    const double ms_seq = std::chrono::duration<double, std::milli>(t1 - t0).count() / kFrames;
    const double ms_par = std::chrono::duration<double, std::milli>(t2 - t1).count() / kFrames;
    std::printf("[BENCH] FisheyeRemap1080p: seq=%.2f ms/frame, par=%.2f ms/frame (speedup=%.2fx, threads=%u, bit_diff=0)\n",
                ms_seq, ms_par, ms_seq / std::max(ms_par, 1e-6), sharedParallelRowPool().threadCount());
}

// Legacy double-precision std::mt19937 + std::normal_distribution baseline for benchmark comparison.
void legacyStereoDepth2D(const float *raw_depth_m, uint32_t width, uint32_t height,
                         const StereoDepthNoiseConfig &cfg, std::mt19937 &rng, std::vector<uint16_t> &out_mm)
{
    const std::size_t count = static_cast<std::size_t>(width) * height;
    out_mm.resize(count);
    const double                           quad_coeff = cfg.subpixel_rms_px / (cfg.focal_length_px * cfg.baseline_m);
    const double                           floor_sq   = cfg.floor_noise_std_m * cfg.floor_noise_std_m;
    const double                           inv_max_z  = 1.0 / cfg.max_depth_m;
    std::normal_distribution<double>       normal(0.0, 1.0);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::uniform_real_distribution<double> ufrac(cfg.edge_flying_min_frac, cfg.edge_flying_max_frac);
    std::normal_distribution<double>       edge_norm(0.0, 1.0);

    for (uint32_t r = 0u; r < height; ++r)
    {
        const std::size_t row_off = static_cast<std::size_t>(r) * width;
        for (uint32_t c = 0u; c < width; ++c)
        {
            const std::size_t idx   = row_off + c;
            const double      z_raw = static_cast<double>(raw_depth_m[idx]);
            if (!std::isfinite(z_raw) || z_raw < cfg.min_depth_m || z_raw > cfg.max_depth_m)
            {
                out_mm[idx] = 0u;
                continue;
            }
            const double quad  = z_raw * z_raw * quad_coeff;
            const double sigma = std::sqrt(floor_sq + quad * quad);
            const double noisy = z_raw + sigma * normal(rng);
            if (!std::isfinite(noisy) || noisy < cfg.min_depth_m || noisy > cfg.max_depth_m)
            {
                out_mm[idx] = 0u;
                continue;
            }
            uint16_t     px_mm = static_cast<uint16_t>(std::clamp(std::round(noisy * 1000.0), 1.0, 65535.0));
            const double ratio = z_raw * inv_max_z;
            if (u01(rng) < cfg.far_dropout_prob * ratio * ratio)
            {
                out_mm[idx] = 0u;
                continue;
            }
            if (u01(rng) < cfg.glare_dropout_prob)
            {
                out_mm[idx] = 0u;
                continue;
            }
            double max_far_z = 0.0;
            bool   any_edge  = false;
            auto   check_nb  = [&](std::size_t nb_idx) {
                const double z_nb = static_cast<double>(raw_depth_m[nb_idx]);
                if (std::isfinite(z_nb) && z_nb >= cfg.min_depth_m && z_nb <= cfg.max_depth_m)
                {
                    const double dz = z_nb - z_raw;
                    if (dz >= cfg.edge_jump_m)
                    {
                        max_far_z = std::max(max_far_z, z_nb);
                        any_edge  = true;
                    }
                    else if (-dz >= cfg.edge_jump_m)
                    {
                        any_edge = true;
                    }
                }
            };
            if (c > 0u) check_nb(idx - 1u);
            if (c + 1u < width) check_nb(idx + 1u);
            if (r > 0u) check_nb(idx - width);
            if (r + 1u < height) check_nb(idx + width);
            bool replaced = false;
            if (max_far_z > 0.0)
            {
                const double u = u01(rng);
                if (u < cfg.edge_dropout_prob)
                {
                    px_mm    = 0u;
                    replaced = true;
                }
                else if (u < cfg.edge_dropout_prob + cfg.edge_flying_pixel_prob)
                {
                    const double z_mix = z_raw + ufrac(rng) * (max_far_z - z_raw);
                    if (std::isfinite(z_mix) && z_mix >= cfg.min_depth_m && z_mix <= cfg.max_depth_m)
                    {
                        px_mm    = static_cast<uint16_t>(std::clamp(std::round(z_mix * 1000.0), 1.0, 65535.0));
                        replaced = true;
                    }
                }
            }
            if (any_edge && !replaced)
            {
                const double z_noisy = static_cast<double>(px_mm) * 0.001 + cfg.edge_noise_std_m * edge_norm(rng);
                px_mm = (std::isfinite(z_noisy) && z_noisy >= cfg.min_depth_m && z_noisy <= cfg.max_depth_m)
                            ? static_cast<uint16_t>(std::clamp(std::round(z_noisy * 1000.0), 1.0, 65535.0))
                            : 0u;
            }
            out_mm[idx] = px_mm;
        }
    }
}

TEST(PerfWave2Test, StereoDepthFastFloatMatchesDistributionAndParallelIsBitIdentical)
{
    constexpr uint32_t kW = 848u;
    constexpr uint32_t kH = 480u;
    std::vector<float> raw(kW * kH, 4.2f);
    for (uint32_t r = 40u; r < 440u; ++r)
    {
        for (uint32_t c = 100u; c < 420u; ++c) raw[r * kW + c] = 1.2f;
    }
    raw[0] = std::numeric_limits<float>::quiet_NaN();
    raw[1] = std::numeric_limits<float>::infinity();
    raw[2] = -1.0f;

    StereoDepthNoiseConfig cfg{};
    cfg.edge_dropout_prob      = 0.12;
    cfg.edge_flying_pixel_prob = 0.25;
    cfg.edge_noise_std_m       = 0.02;
    cfg.glare_dropout_prob     = 0.02;
    cfg.far_dropout_prob       = 0.10;
    std::string why;
    ASSERT_TRUE(cfg.validate(why)) << why;

    std::vector<uint16_t> out_seq, out_par, out_leg;
    std::mt19937          rng_seq(123456u), rng_par(123456u), rng_leg(123456u);

    ASSERT_TRUE(applyStereoDepthNoise2DToMm(raw.data(), kW, kH, cfg, &rng_seq, out_seq, why, /*max_threads=*/1u)) << why;
    ASSERT_TRUE(applyStereoDepthNoise2DToMm(raw.data(), kW, kH, cfg, &rng_par, out_par, why, /*max_threads=*/0u)) << why;
    EXPECT_EQ(out_par, out_seq) << "1-thread vs parallel 2D stereo depth must be bit-identical";
    EXPECT_EQ(out_par[0], 0u);
    EXPECT_EQ(out_par[1], 0u);
    EXPECT_EQ(out_par[2], 0u);

    // 1D bit-identical check too.
    StereoDepthNoiseConfig cfg1d{};
    std::vector<uint16_t>  o1_seq, o1_par;
    std::mt19937           r1a(777u), r1b(777u);
    ASSERT_TRUE(applyStereoDepthNoiseToMm(raw.data(), raw.size(), cfg1d, &r1a, o1_seq, why, 1u)) << why;
    ASSERT_TRUE(applyStereoDepthNoiseToMm(raw.data(), raw.size(), cfg1d, &r1b, o1_par, why, 0u)) << why;
    EXPECT_EQ(o1_par, o1_seq);

    // Statistical parity against legacy double/mt19937 on interior foreground (1.2 m) and background (4.2 m).
    legacyStereoDepth2D(raw.data(), kW, kH, cfg, rng_leg, out_leg);
    auto statsRegion = [&](const std::vector<uint16_t> &img, uint32_t r0, uint32_t r1, uint32_t c0, uint32_t c1,
                           double &mean_m, double &std_m, double &drop_rate) {
        double      sum = 0.0;
        std::size_t n = 0u, tot = 0u;
        for (uint32_t r = r0; r < r1; ++r)
        {
            for (uint32_t c = c0; c < c1; ++c)
            {
                ++tot;
                const uint16_t mm = img[r * kW + c];
                if (mm > 0u)
                {
                    sum += static_cast<double>(mm) * 0.001;
                    ++n;
                }
            }
        }
        drop_rate = 1.0 - static_cast<double>(n) / static_cast<double>(tot);
        mean_m    = sum / static_cast<double>(n);
        double v  = 0.0;
        for (uint32_t r = r0; r < r1; ++r)
        {
            for (uint32_t c = c0; c < c1; ++c)
            {
                const uint16_t mm = img[r * kW + c];
                if (mm > 0u)
                {
                    const double d = static_cast<double>(mm) * 0.001 - mean_m;
                    v += d * d;
                }
            }
        }
        std_m = std::sqrt(v / static_cast<double>(n));
    };

    double fm_fast, fs_fast, fd_fast, fm_leg, fs_leg, fd_leg;
    double bm_fast, bs_fast, bd_fast, bm_leg, bs_leg, bd_leg;
    statsRegion(out_par, 60u, 420u, 120u, 400u, fm_fast, fs_fast, fd_fast);
    statsRegion(out_leg, 60u, 420u, 120u, 400u, fm_leg, fs_leg, fd_leg);
    statsRegion(out_par, 60u, 420u, 460u, 820u, bm_fast, bs_fast, bd_fast);
    statsRegion(out_leg, 60u, 420u, 460u, 820u, bm_leg, bs_leg, bd_leg);
    EXPECT_NEAR(fm_fast, fm_leg, 0.0005);
    EXPECT_NEAR(fs_fast, fs_leg, 0.0003);
    EXPECT_NEAR(fd_fast, fd_leg, 0.003);
    EXPECT_NEAR(bm_fast, bm_leg, 0.001);
    EXPECT_NEAR(bs_fast, bs_leg, 0.001);
    EXPECT_NEAR(bd_fast, bd_leg, 0.004);

    // Benchmark 848x480 D455 frame.
    constexpr int kFrames = 10;
    const auto    t0      = std::chrono::steady_clock::now();
    for (int i = 0; i < kFrames; ++i) legacyStereoDepth2D(raw.data(), kW, kH, cfg, rng_leg, out_leg);
    const auto t1 = std::chrono::steady_clock::now();
    for (int i = 0; i < kFrames; ++i)
        ASSERT_TRUE(applyStereoDepthNoise2DToMm(raw.data(), kW, kH, cfg, &rng_seq, out_seq, why, 1u));
    const auto t2 = std::chrono::steady_clock::now();
    for (int i = 0; i < kFrames; ++i)
        ASSERT_TRUE(applyStereoDepthNoise2DToMm(raw.data(), kW, kH, cfg, &rng_par, out_par, why, 0u));
    const auto   t3      = std::chrono::steady_clock::now();
    const double ms_leg  = std::chrono::duration<double, std::milli>(t1 - t0).count() / kFrames;
    const double ms_1t   = std::chrono::duration<double, std::milli>(t2 - t1).count() / kFrames;
    const double ms_par  = std::chrono::duration<double, std::milli>(t3 - t2).count() / kFrames;
    std::printf("[BENCH] StereoDepth848x480: legacy=%.2f ms/frame, fast_1t=%.2f ms/frame, fast_par=%.2f ms/frame "
                "(speedup=%.2fx, par_bit_diff=0)\n",
                ms_leg, ms_1t, ms_par, ms_leg / std::max(ms_par, 1e-6));
}

TEST(PerfWave2Test, RobotObbCacheHitsOnRigidLiftWheelSpinAndInvalidatesOnSwivelArmTilt)
{
    RobotObbCache cache;
    // Simulate lifter_amr: base_link (box), lift_deck_link (box moving in Z), left/right wheels (axis_only cylinders).
    std::vector<RobotObbLinkSignature> sigs = {
        {0.0, 0.0, 0.12, 0.0, 0.0, 0.0, 1.0, false},       // base_link
        {0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 1.0, false},       // lift_deck_link
        {0.0, 0.3085, 0.085, 0.0, 1.0, 0.0, 0.0, true},    // left_wheel (cylinder axis along +Y)
        {0.0, -0.3085, 0.085, 0.0, 1.0, 0.0, 0.0, true},   // right_wheel (cylinder axis along +Y)
    };
    const RobotObb2D obb{0.01, 0.0, 0.45, 0.34};

    EXPECT_FALSE(cache.canReuse(0.0, 0.0, sigs));
    cache.store(0.0, 0.0, sigs, obb);
    EXPECT_TRUE(cache.canReuse(0.0, 0.0, sigs));

    // Lift deck moves up in Z while robot is level -> XY OBB is invariant -> cache HIT!
    sigs[1].z = 0.40;
    EXPECT_TRUE(cache.canReuse(0.0, 0.0, sigs));

    // Sign-flipped equivalent quaternion (-q == q) -> cache HIT!
    sigs[0].r3 = -1.0;
    EXPECT_TRUE(cache.canReuse(0.0, 0.0, sigs));
    sigs[0].r3 = 1.0;

    // Caster swivel rotates cylinder axle away from +Y -> cache MISS!
    sigs[2].r0 = 0.3;
    sigs[2].r1 = 0.9539;
    EXPECT_FALSE(cache.canReuse(0.0, 0.0, sigs));
    sigs[2].r0 = 0.0;
    sigs[2].r1 = 1.0;
    EXPECT_TRUE(cache.canReuse(0.0, 0.0, sigs));

    // Arm joint moves link in X -> cache MISS!
    sigs[1].x = 0.05;
    EXPECT_FALSE(cache.canReuse(0.0, 0.0, sigs));
    sigs[1].x = 0.0;

    // Robot tilts on ramp (pitch = 0.05 rad) -> cache MISS!
    EXPECT_FALSE(cache.canReuse(0.0, 0.05, sigs));
    cache.store(0.0, 0.05, sigs, obb);
    EXPECT_TRUE(cache.canReuse(0.0, 0.05, sigs));
    // While tilted, Z motion DOES change XY projection -> cache MISS!
    sigs[1].z = 0.45;
    EXPECT_FALSE(cache.canReuse(0.0, 0.05, sigs));
}

TEST(PerfWave2Test, DiffDriveWheelWireAndGtJsonByteIdenticalAndZeroAlloc)
{
    PluginWheelStatePacket pkt{};
    pkt.sim_ns          = 987654321000LL;
    pkt.left_pos_rad    = 12.3456789;
    pkt.right_pos_rad   = -9.8765432;
    pkt.left_vel_rad_s  = 3.21;
    pkt.right_vel_rad_s = 3.19;
    pkt.left_effort_nm  = 1.5;
    pkt.right_effort_nm = 1.4;
    pkt.bus_voltage_v   = 47.8;
    pkt.enabled_byte    = 1u;
    pkt.fault_mask      = 0u;

    const std::string legacy_wire = encodePluginWheelState(pkt);
    std::string       fast_wire;
    fast_wire.reserve(kWheelStatePacketBytes);
    encodePluginWheelStateInto(pkt, fast_wire);
    EXPECT_EQ(fast_wire, legacy_wire);
    PluginWheelStatePacket decoded{};
    ASSERT_TRUE(decodePluginWheelState(fast_wire, decoded));
    EXPECT_EQ(decoded.sim_ns, pkt.sim_ns);
    EXPECT_DOUBLE_EQ(decoded.left_pos_rad, pkt.left_pos_rad);

    auto formatGtLegacy = [](int64_t sim_ns, double x, double y, double z, double yaw,
                             double qx, double qy, double qz, double qw, double vx, double vy, double wz) {
        char buf[512];
        const int n = std::snprintf(
            buf, sizeof(buf),
            "{\"sim_time_ns\":%" PRId64
            ",\"x\":%.6f,\"y\":%.6f,\"z\":%.6f,\"yaw\":%.6f,\"qx\":%.6f,\"qy\":%.6f,\"qz\":%.6f,\"qw\":%.6f"
            ",\"vx\":%.6f,\"vy\":%.6f,\"wz\":%.6f}",
            sim_ns, x, y, z, yaw, qx, qy, qz, qw, vx, vy, wz);
        return std::string(buf, static_cast<std::size_t>(n));
    };
    auto formatGtFastInto = [](int64_t sim_ns, double x, double y, double z, double yaw,
                               double qx, double qy, double qz, double qw, double vx, double vy, double wz,
                               std::string &out) {
        out.clear();
        if (out.capacity() < 320u) out.reserve(320u);
        out.append("{\"sim_time_ns\":");
        appendInt64Fast(out, sim_ns);
        out.append(",\"x\":");
        appendFixedDoubleFast(out, x, 6);
        out.append(",\"y\":");
        appendFixedDoubleFast(out, y, 6);
        out.append(",\"z\":");
        appendFixedDoubleFast(out, z, 6);
        out.append(",\"yaw\":");
        appendFixedDoubleFast(out, yaw, 6);
        out.append(",\"qx\":");
        appendFixedDoubleFast(out, qx, 6);
        out.append(",\"qy\":");
        appendFixedDoubleFast(out, qy, 6);
        out.append(",\"qz\":");
        appendFixedDoubleFast(out, qz, 6);
        out.append(",\"qw\":");
        appendFixedDoubleFast(out, qw, 6);
        out.append(",\"vx\":");
        appendFixedDoubleFast(out, vx, 6);
        out.append(",\"vy\":");
        appendFixedDoubleFast(out, vy, 6);
        out.append(",\"wz\":");
        appendFixedDoubleFast(out, wz, 6);
        out.push_back('}');
    };

    const std::string leg_gt = formatGtLegacy(5000000000LL, 1.234567, -2.345678, 0.0, 0.5,
                                              0.0, 0.0, 0.247404, 0.968912, 0.4, -0.01, 0.05);
    std::string       fast_gt;
    fast_gt.reserve(320u);
    formatGtFastInto(5000000000LL, 1.234567, -2.345678, 0.0, 0.5,
                     0.0, 0.0, 0.247404, 0.968912, 0.4, -0.01, 0.05, fast_gt);
    EXPECT_EQ(fast_gt, leg_gt);

    uint64_t allocs = 0u;
    {
        ScopedAllocCounter counter;
        for (int i = 0; i < 200; ++i)
        {
            pkt.sim_ns += 10000000LL;
            encodePluginWheelStateInto(pkt, fast_wire);
            formatGtFastInto(pkt.sim_ns, 1.234567, -2.345678, 0.0, 0.5,
                             0.0, 0.0, 0.247404, 0.968912, 0.4, -0.01, 0.05, fast_gt);
        }
        allocs = counter.count();
    }
    EXPECT_EQ(allocs, 0u) << "DiffDrive wire + GT fast_into must perform 0 heap allocations in steady state";

    constexpr int kIters = 10000;
    std::size_t   sink_l = 0u, sink_f = 0u;
    const auto    t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kIters; ++i)
    {
        sink_l += encodePluginWheelState(pkt).size();
        sink_l += formatGtLegacy(5000000000LL + i, 1.234567, -2.345678, 0.0, 0.5,
                                 0.0, 0.0, 0.247404, 0.968912, 0.4, -0.01, 0.05).size();
    }
    const auto t1 = std::chrono::steady_clock::now();
    for (int i = 0; i < kIters; ++i)
    {
        encodePluginWheelStateInto(pkt, fast_wire);
        formatGtFastInto(5000000000LL + i, 1.234567, -2.345678, 0.0, 0.5,
                         0.0, 0.0, 0.247404, 0.968912, 0.4, -0.01, 0.05, fast_gt);
        sink_f += fast_wire.size() + fast_gt.size();
    }
    const auto   t2   = std::chrono::steady_clock::now();
    EXPECT_EQ(sink_f, sink_l);
    const double us_l = std::chrono::duration<double, std::micro>(t1 - t0).count() / kIters;
    const double us_f = std::chrono::duration<double, std::micro>(t2 - t1).count() / kIters;
    std::printf("[BENCH] DiffDriveWireAndGt: legacy=%.2f us/call, fast_into=%.2f us/call (speedup=%.2fx, allocs=0)\n",
                us_l, us_f, us_l / std::max(us_f, 1e-6));
}

TEST(PerfWave2Test, SinglePassLowRemissionRaycastMatchesTwoPassAndSpeedsUp)
{
    std::mt19937                           rng(20261228u);
    std::uniform_real_distribution<double> xy_dist(-12.0, 12.0);
    std::uniform_real_distribution<double> sz_dist(0.15, 0.65);

    std::vector<RayCollider> statics;
    std::vector<uint8_t>     static_is_low;
    std::vector<RayCollider> low_list;
    for (int i = 0; i < 120; ++i)
    {
        const double x = xy_dist(rng);
        const double y = xy_dist(rng);
        if (std::hypot(x, y) < 1.2) continue;
        RayCollider col = makeRayCollider(RayPrimitiveKind::Box, {x, y, 0.15}, {0.0, 0.0, 0.0, 1.0},
                                          {sz_dist(rng), sz_dist(rng), 0.5});
        const bool is_low = (i % 4 == 0);
        if (is_low)
        {
            col.flags |= kRayColliderFlagLowRemission;
            low_list.push_back(col);
        }
        statics.push_back(col);
        static_is_low.push_back(is_low ? 1u : 0u);
    }

    std::vector<RayCollider> dynamics;
    for (int i = 0; i < 24; ++i)
    {
        const double ang = static_cast<double>(i) * (6.283185307179586 / 24.0);
        const double r   = 1.8 + 0.4 * (i % 3);
        RayCollider  col = makeRayCollider(RayPrimitiveKind::Cylinder, {r * std::cos(ang), r * std::sin(ang), 0.15},
                                           {0.0, 0.0, 0.0, 1.0}, {0.08, 0.3, 0.0});
        col.owner_id     = 100u + static_cast<uint64_t>(i);
        const bool is_low = (i % 3 == 0);
        if (is_low)
        {
            col.flags |= kRayColliderFlagLowRemission;
            low_list.push_back(col);
        }
        dynamics.push_back(col);
    }

    RayGrid2D grid;
    grid.build(statics, 2.0);
    RayGrid2DScratch scratch;
    grid.prepareSliceScratch(0.0, 0.3, scratch, 0u);
    grid.prepareDynamicScratch(dynamics, 0u, scratch);

    // Also verify hoisted 2D basis direction matches rotateVecByQuatXyzw to < 1e-14.
    const std::array<double, 4> q_sensor = {0.02, -0.015, 0.3826834323650898, 0.9235425144928546};
    const std::array<double, 3> ax_x     = rotateVecByQuatXyzw(q_sensor, {1.0, 0.0, 0.0});
    const std::array<double, 3> ax_y     = rotateVecByQuatXyzw(q_sensor, {0.0, 1.0, 0.0});

    constexpr uint32_t   kBeams = 811u;
    std::vector<RayVec3> dirs(kBeams);
    for (uint32_t b = 0u; b < kBeams; ++b)
    {
        const double ang = -2.35619449 + static_cast<double>(b) * (4.71238898 / (kBeams - 1u));
        const double cx  = std::cos(ang);
        const double sy  = std::sin(ang);
        const auto   ref = rotateVecByQuatXyzw(q_sensor, {cx, sy, 0.0});
        const RayVec3 h{
            ax_x[0] * cx + ax_y[0] * sy,
            ax_x[1] * cx + ax_y[1] * sy,
            ax_x[2] * cx + ax_y[2] * sy,
        };
        EXPECT_NEAR(h.x, ref[0], 1e-14);
        EXPECT_NEAR(h.y, ref[1], 1e-14);
        EXPECT_NEAR(h.z, ref[2], 1e-14);
        dirs[b] = h;
    }

    // Verify 1-pass tagged hit_low_remission matches legacy 2-pass castRayCulled 100% across all 811 beams.
    const RayVec3 origin{0.0, 0.0, 0.15};
    int           low_hits_1pass = 0;
    int           low_hits_2pass = 0;
    int           mismatches     = 0;
    for (uint32_t b = 0u; b < kBeams; ++b)
    {
        RayHitInfo info{};
        const double r_fast = grid.castRayFast(origin, dirs[b], 0.05, 25.0, dynamics, 0u, true, scratch, &info);
        bool low_1pass = false;
        if (r_fast > 0.0)
        {
            low_1pass = info.hit_is_dynamic
                            ? ((info.hit_flags & kRayColliderFlagLowRemission) != 0u)
                            : (info.hit_collider_idx < static_is_low.size() && static_is_low[info.hit_collider_idx] != 0u);
        }
        bool low_2pass = false;
        if (r_fast > 0.0)
        {
            const double low_hit = castRayCulled(origin, dirs[b], 0.05, r_fast + 1e-4, low_list);
            low_2pass            = (low_hit > 0.0 && std::abs(low_hit - r_fast) <= 1e-3);
        }
        if (low_1pass) ++low_hits_1pass;
        if (low_2pass) ++low_hits_2pass;
        if (low_1pass != low_2pass) ++mismatches;
    }
    EXPECT_GT(low_hits_1pass, 50);
    EXPECT_EQ(low_hits_1pass, low_hits_2pass);
    EXPECT_EQ(mismatches, 0);

    // Benchmark 200 full 811-beam scans: legacy 2-pass vs new 1-pass.
    constexpr int kScans = 200;
    double        sum_2p = 0.0, sum_1p = 0.0;
    const auto    t0 = std::chrono::steady_clock::now();
    for (int s = 0; s < kScans; ++s)
    {
        for (uint32_t b = 0u; b < kBeams; ++b)
        {
            RayHitInfo   info{};
            const double r = grid.castRayFast(origin, dirs[b], 0.05, 25.0, dynamics, 0u, true, scratch, &info);
            if (r > 0.0)
            {
                const double lh = castRayCulled(origin, dirs[b], 0.05, r + 1e-4, low_list);
                sum_2p += (lh > 0.0 && std::abs(lh - r) <= 1e-3) ? 1.0 : r;
            }
        }
    }
    const auto t1 = std::chrono::steady_clock::now();
    for (int s = 0; s < kScans; ++s)
    {
        for (uint32_t b = 0u; b < kBeams; ++b)
        {
            RayHitInfo   info{};
            const double r = grid.castRayFast(origin, dirs[b], 0.05, 25.0, dynamics, 0u, true, scratch, &info);
            if (r > 0.0)
            {
                const bool low = info.hit_is_dynamic
                                     ? ((info.hit_flags & kRayColliderFlagLowRemission) != 0u)
                                     : (static_is_low[info.hit_collider_idx] != 0u);
                sum_1p += low ? 1.0 : r;
            }
        }
    }
    const auto t2 = std::chrono::steady_clock::now();
    EXPECT_NEAR(sum_1p, sum_2p, 1e-9);
    const double us_2p = std::chrono::duration<double, std::micro>(t1 - t0).count() / kScans;
    const double us_1p = std::chrono::duration<double, std::micro>(t2 - t1).count() / kScans;
    std::printf("[BENCH] LidarSinglePassLowRemission: legacy_2pass=%.1f us/scan, fast_1pass=%.1f us/scan "
                "(speedup=%.2fx, mismatches=%d)\n",
                us_2p, us_1p, us_2p / std::max(us_1p, 1e-6), mismatches);
}

}  // namespace
}  // namespace gazebo_sim
