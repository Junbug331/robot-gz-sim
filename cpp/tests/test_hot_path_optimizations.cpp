#include <gazebo_sim_policy/ContactMonitorPolicy.h>
#include <gazebo_sim_policy/SweptLidarNoiseModel.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <locale>
#include <new>
#include <random>
#include <sstream>
#include <string>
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

// Verbatim legacy ostringstream implementation for byte-for-byte parity + before/after benchmark.
std::string legacyFormatContactsJson(int64_t sim_ns, uint64_t contact_seq,
                                     const std::vector<ContactEventRecord> &contacts,
                                     std::size_t max_entries = kDefaultMaxContactsPerJson,
                                     uint64_t monitor_hb_seq = 0u)
{
    const std::size_t  emit_n = std::min(contacts.size(), max_entries);
    std::ostringstream js;
    js.imbue(std::locale::classic());
    js << std::fixed << std::setprecision(6)
       << "{\"sim_ns\":" << sim_ns
       << ",\"contact_seq\":" << contact_seq
       << ",\"contact_count\":" << contacts.size();
    if (monitor_hb_seq > 0u)
    {
        js << ",\"monitor_hb_seq\":" << monitor_hb_seq;
    }
    js << ",\"contacts\":[";
    std::string esc_self;
    std::string esc_other;
    for (std::size_t i = 0u; i < emit_n; ++i)
    {
        if (i > 0u) js << ',';
        const ContactEventRecord &c = contacts[i];
        esc_self.clear();
        esc_other.clear();
        appendJsonEscapedString(esc_self, c.self_name);
        appendJsonEscapedString(esc_other, c.other_name);
        js << "{\"sim_time_ns\":" << sim_ns
           << ",\"self\":" << esc_self
           << ",\"other\":" << esc_other
           << ",\"px\":" << c.world_pt_x_m
           << ",\"py\":" << c.world_pt_y_m
           << ",\"pz\":" << c.world_pt_z_m
           << ",\"nx\":" << c.world_normal_x
           << ",\"ny\":" << c.world_normal_y
           << ",\"nz\":" << c.world_normal_z
           << ",\"depth_m\":" << c.depth_m
           << ",\"force_n\":" << c.force_n << '}';
    }
    js << "]}";
    return js.str();
}

std::vector<ContactEventRecord> makeSampleContacts()
{
    std::vector<ContactEventRecord> recs;
    recs.push_back(ContactEventRecord{
        101u, 201u, "load:rolltainer_0::caster_0_wheel_link::caster_0_wheel_col",
        "ankle\"post\\1\t::col", 1.253456, -0.456789, 0.081234, 0.0, 1.0, 0.0, 0.004210, 42.5});
    recs.push_back(ContactEventRecord{
        102u, 202u, "lifter_amr::base_link::lifter_body_col",
        "warehouse::north_wall::col", -3.5, 0.0, 0.125, -1.0, 0.0, 0.0, 0.000123, 0.0});
    recs.push_back(ContactEventRecord{
        103u, 203u, "lifter_amr::lift_deck_link::lift_deck_link_collision",
        "rolltainer_0::rack_frame_link::frame_base_col", 0.012345, 0.0, 0.25, 0.0, 0.0, 1.0, 0.001, 512.75});
    return recs;
}

TEST(HotPathOptimizationTest, ContactsJsonByteIdenticalAndZeroAllocSteadyState)
{
    const auto recs = makeSampleContacts();
    const std::string legacy = legacyFormatContactsJson(1234567890123LL, 42u, recs, kDefaultMaxContactsPerJson, 9u);

    std::string fast_buf;
    fast_buf.reserve(2048u);
    formatContactsJsonInto(1234567890123LL, 42u, recs, fast_buf, kDefaultMaxContactsPerJson, 9u);
    EXPECT_EQ(fast_buf, legacy);

    // Warmup parse buffer.
    ParsedContactsEnvelope env{};
    env.gt_suffix.reserve(2048u);
    ASSERT_TRUE(parseContactsJsonEnvelope(fast_buf, env));

    uint64_t allocs_fmt = 0u;
    uint64_t allocs_parse = 0u;
    {
        ScopedAllocCounter counter;
        for (int i = 0; i < 100; ++i)
        {
            formatContactsJsonInto(1234567890123LL + i, 42u + static_cast<uint64_t>(i), recs, fast_buf,
                                   kDefaultMaxContactsPerJson, 9u);
        }
        allocs_fmt = counter.count();
    }
    {
        ScopedAllocCounter counter;
        for (int i = 0; i < 100; ++i)
        {
            const bool ok = parseContactsJsonEnvelope(fast_buf, env);
            (void)ok;
        }
        allocs_parse = counter.count();
    }
    EXPECT_EQ(allocs_fmt, 0u) << "formatContactsJsonInto must perform 0 heap allocations in steady state";
    EXPECT_EQ(allocs_parse, 0u) << "parseContactsJsonEnvelope must perform 0 heap allocations in steady state";

    // Microbenchmark: legacy ostringstream vs zero-alloc formatContactsJsonInto.
    constexpr int kIters = 4000;
    const auto t0 = std::chrono::steady_clock::now();
    std::size_t sink_legacy = 0u;
    for (int i = 0; i < kIters; ++i)
    {
        sink_legacy += legacyFormatContactsJson(1234567890123LL + i, 42u, recs, kDefaultMaxContactsPerJson, 9u).size();
    }
    const auto t1 = std::chrono::steady_clock::now();
    std::size_t sink_fast = 0u;
    for (int i = 0; i < kIters; ++i)
    {
        formatContactsJsonInto(1234567890123LL + i, 42u, recs, fast_buf, kDefaultMaxContactsPerJson, 9u);
        sink_fast += fast_buf.size();
    }
    const auto t2 = std::chrono::steady_clock::now();
    EXPECT_EQ(sink_fast, sink_legacy);
    const double us_legacy = std::chrono::duration<double, std::micro>(t1 - t0).count() / kIters;
    const double us_fast   = std::chrono::duration<double, std::micro>(t2 - t1).count() / kIters;
    std::printf("[BENCH] ContactMonitorJson: legacy=%.2f us/call, fast_into=%.2f us/call (speedup=%.2fx, allocs=0)\n",
                us_legacy, us_fast, us_legacy / std::max(us_fast, 1e-6));
}

TEST(HotPathOptimizationTest, GroundTruthMergeByteIdenticalAndZeroAllocSteadyState)
{
    const std::string base_gt =
        "{\"sim_time_ns\":5000000000,\"x\":1.234567,\"y\":-2.345678,\"z\":0.000000,"
        "\"yaw\":0.500000,\"qx\":0.0,\"qy\":0.0,\"qz\":0.247404,\"qw\":0.968912,"
        "\"vx\":0.400000,\"vy\":0.0,\"wz\":0.050000}";
    const std::string contacts_sfx = emptyContactsGtSuffix();
    const std::string wc_sfx       = emptyWheelCasterContactsGtSuffix();
    const std::array<bool, 2>   has_bias{true, true};
    const std::array<double, 2> bias_m{0.001234, -0.000567};

    ParsedPersonTruth pt{};
    pt.sim_ns = 5000000000LL;
    pt.id = "worker_0";
    pt.model = "walking_worker";
    pt.role = "target";
    pt.world_t_person_x_m = 3.25;
    pt.world_t_person_y_m = -0.15;
    pt.speed_mps = 1.1;
    pt.has_actor_world = true;
    pt.actor_world_x_m = 3.25;
    pt.actor_world_y_m = -0.15;
    pt.actor_world_z_m = 0.90;
    pt.actor_render_sim_ns = 5000000000LL;
    pt.has_yield_state = true;
    pt.yield_state = "nominal";
    pt.has_body_clearance = true;
    pt.clearance_trunk_m = 0.85;
    pt.clearance_legs_m = 0.80;
    pt.clearance_arms_m = 0.82;
    pt.clearance_min_m = 0.80;
    const std::vector<ParsedPersonTruth> people{pt};

    // Legacy multi-allocation path.
    std::string legacy_extra;
    legacy_extra.append(formatLidarRangeBiasGtSuffix(has_bias, bias_m));
    legacy_extra.append(wc_sfx);
    legacy_extra.append(formatContactMonitorHeartbeatGtSuffix(12u, 5000000000LL, 8u, 5000000000LL));
    legacy_extra.append(formatSimReadyGtSuffix(true));
    legacy_extra.append(formatWallClockPauseGtSuffix(1u, 0.234));
    legacy_extra.append(formatPeopleTruthGtSuffix(people));
    const std::string legacy_merged = mergeGroundTruthJsonSuffixes(base_gt, contacts_sfx, legacy_extra);

    // Zero-alloc path.
    std::string fast_extra;
    std::string fast_merged;
    fast_extra.reserve(2048u);
    fast_merged.reserve(4096u);
    auto run_fast = [&]() {
        fast_extra.clear();
        appendLidarRangeBiasGtSuffix(fast_extra, has_bias, bias_m);
        fast_extra.append(wc_sfx);
        appendContactMonitorHeartbeatGtSuffix(fast_extra, 12u, 5000000000LL, 8u, 5000000000LL);
        appendSimReadyGtSuffix(fast_extra, true);
        appendWallClockPauseGtSuffix(fast_extra, 1u, 0.234);
        appendPeopleTruthGtSuffix(fast_extra, people);
        mergeGroundTruthJsonSuffixesInto(base_gt, contacts_sfx, fast_extra, fast_merged);
    };
    run_fast();
    EXPECT_EQ(fast_merged, legacy_merged);

    uint64_t allocs = 0u;
    {
        ScopedAllocCounter counter;
        for (int i = 0; i < 200; ++i) run_fast();
        allocs = counter.count();
    }
    EXPECT_EQ(allocs, 0u) << "50 Hz GroundTruth suffix merge must perform 0 heap allocations in steady state";

    constexpr int kIters = 10000;
    const auto t0 = std::chrono::steady_clock::now();
    std::size_t sink_leg = 0u;
    for (int i = 0; i < kIters; ++i)
    {
        std::string ex;
        ex.append(formatLidarRangeBiasGtSuffix(has_bias, bias_m));
        ex.append(wc_sfx);
        ex.append(formatContactMonitorHeartbeatGtSuffix(12u, 5000000000LL, 8u, 5000000000LL));
        ex.append(formatSimReadyGtSuffix(true));
        ex.append(formatWallClockPauseGtSuffix(1u, 0.234));
        ex.append(formatPeopleTruthGtSuffix(people));
        sink_leg += mergeGroundTruthJsonSuffixes(base_gt, contacts_sfx, ex).size();
    }
    const auto t1 = std::chrono::steady_clock::now();
    std::size_t sink_fast = 0u;
    for (int i = 0; i < kIters; ++i)
    {
        run_fast();
        sink_fast += fast_merged.size();
    }
    const auto t2 = std::chrono::steady_clock::now();
    EXPECT_EQ(sink_fast, sink_leg);
    const double us_leg  = std::chrono::duration<double, std::micro>(t1 - t0).count() / kIters;
    const double us_fast = std::chrono::duration<double, std::micro>(t2 - t1).count() / kIters;
    std::printf("[BENCH] GroundTruthMerge: legacy=%.2f us/call, fast_into=%.2f us/call (speedup=%.2fx, allocs=0)\n",
                us_leg, us_fast, us_leg / std::max(us_fast, 1e-6));
}

TEST(HotPathOptimizationTest, SweptLidarNoisePassesBitIdenticalAndZeroAllocWithScratch)
{
    SweptLidarNoiseConfig cfg = makeSweptLidarRealismConfig("stl27l_calibrated");
    cfg.edge_veiling_prob = 0.15;
    cfg.edge_stray_prob   = 0.05;
    cfg.grazing_noise_scale_m = 0.003;
    cfg.grazing_dropout_prob  = 0.05;

    constexpr std::size_t kBeams = 720u;
    std::vector<float> base_ranges(kBeams, 3.0f);
    std::vector<float> base_intens(kBeams, 235.0f);
    std::vector<float> cos_inc(kBeams, 0.7f);
    for (std::size_t i = 0; i < kBeams; ++i)
    {
        if ((i / 25u) % 2u == 0u) base_ranges[i] = 1.2f;
        if (i % 17u == 0u) cos_inc[i] = 0.2f;
    }

    std::vector<float> r_leg = base_ranges, i_leg = base_intens;
    std::vector<float> r_opt = base_ranges, i_opt = base_intens;
    std::vector<float> orig_scratch;
    orig_scratch.reserve(kBeams);

    std::mt19937 rng_leg(20261228u);
    std::mt19937 rng_opt(20261228u);
    const double dtheta = 2.0 * 3.14159265358979323846 / static_cast<double>(kBeams);

    applyEdgeVeilingPass(cfg, r_leg, rng_leg, nullptr, &i_leg, nullptr);
    applyEdgeStrayPass(cfg, r_leg, rng_leg, &i_leg, nullptr);
    applyGrazingAndClutterPass(cfg, dtheta, r_leg, rng_leg, &i_leg, &cos_inc, nullptr);

    applyEdgeVeilingPass(cfg, r_opt, rng_opt, nullptr, &i_opt, &orig_scratch);
    applyEdgeStrayPass(cfg, r_opt, rng_opt, &i_opt, &orig_scratch);
    applyGrazingAndClutterPass(cfg, dtheta, r_opt, rng_opt, &i_opt, &cos_inc, &orig_scratch);

    EXPECT_EQ(r_opt, r_leg);
    EXPECT_EQ(i_opt, i_leg);
    EXPECT_EQ(rng_opt(), rng_leg());

    // Steady-state zero allocation check across all three passes.
    uint64_t allocs = 0u;
    {
        ScopedAllocCounter counter;
        for (int k = 0; k < 50; ++k)
        {
            r_opt.assign(base_ranges.begin(), base_ranges.end());
            i_opt.assign(base_intens.begin(), base_intens.end());
            applyEdgeVeilingPass(cfg, r_opt, rng_opt, nullptr, &i_opt, &orig_scratch);
            applyEdgeStrayPass(cfg, r_opt, rng_opt, &i_opt, &orig_scratch);
            applyGrazingAndClutterPass(cfg, dtheta, r_opt, rng_opt, &i_opt, &cos_inc, &orig_scratch);
        }
        allocs = counter.count();
    }
    EXPECT_EQ(allocs, 0u) << "SweptLidar noise passes with scratch must perform 0 heap allocations";
}

}  // namespace
}  // namespace gazebo_sim
