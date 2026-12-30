#include <gazebo_sim_policy/CameraDeliveryPolicy.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

using namespace gazebo_sim;

static int fail(const std::string &msg)
{
    std::cerr << "FAIL: " << msg << std::endl;
    return 1;
}

static double percentile(std::vector<int> v, double p)
{
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const double idx = p * static_cast<double>(v.size() - 1u);
    const auto   lo  = static_cast<std::size_t>(std::floor(idx));
    const auto   hi  = static_cast<std::size_t>(std::ceil(idx));
    return static_cast<double>(v[lo]) * (1.0 - (idx - lo)) + static_cast<double>(v[hi]) * (idx - lo);
}

int main()
{
    CameraDeliveryPolicy pol;
    std::string          why;

    // 1. Default config is pass-through (zero drops, exact base latency).
    CameraDeliveryConfig def{};
    if (!pol.configure(def, 1u, why)) return fail("default configure: " + why);
    for (int i = 0; i < 60; ++i)
    {
        const int64_t t = static_cast<int64_t>(i + 1) * 33333333LL;
        if (!pol.shouldAcceptFrame(t)) return fail("default dropped frame");
        if (pol.sampleTotalLatencyNs(26000000LL) != 26000000LL) return fail("default altered latency");
    }
    if (pol.droppedFrames() != 0u || pol.acceptedFrames() != 60u) return fail("default counts");

    // 2. Invalid bounds are refused fail-closed.
    CameraDeliveryConfig bad1{};
    bad1.rate_min_hz = 15.0;
    bad1.rate_max_hz = 11.0;
    if (pol.configure(bad1, 1u, why)) return fail("must refuse inverted rate range");

    CameraDeliveryConfig bad2{};
    bad2.extra_latency_min_s = 0.05;
    bad2.extra_latency_max_s = 0.02;
    if (pol.configure(bad2, 1u, why)) return fail("must refuse inverted latency range");

    CameraDeliveryConfig bad3{};
    bad3.extra_latency_max_s = 0.50;
    if (pol.configure(bad3, 1u, why)) return fail("must refuse latency > 0.25 s");

    // 3. Smart-Cart 12-30 demo cadence ([6.0, 19.0] Hz, tau=0.6 s -> 12.5 Hz middle, ~8.0 Hz worst tenth) + extra age (20..50 ms)
    //    over 120 s of 30 Hz frames.
    CameraDeliveryConfig sc{};
    sc.rate_min_hz         = 6.0;
    sc.rate_max_hz         = 19.0;
    sc.extra_latency_min_s = 0.020;
    sc.extra_latency_max_s = 0.050;
    sc.seed                = 42u;
    if (!pol.configure(sc, 1u, why)) return fail("smart_cart_1230 configure: " + why);

    constexpr int    kDemoSecs = 120;
    std::vector<int> bins(kDemoSecs, 0);
    int              emitted = 0;
    int64_t          lat_min = 1000000000LL;
    int64_t          lat_max = 0LL;
    for (int i = 0; i < kDemoSecs * 30; ++i)
    {
        const int64_t t = 1000000000LL + static_cast<int64_t>(i) * 33333333LL;
        if (pol.shouldAcceptFrame(t))
        {
            ++emitted;
            const int sec = std::clamp(i / 30, 0, kDemoSecs - 1);
            ++bins[static_cast<std::size_t>(sec)];
            const int64_t lat = pol.sampleTotalLatencyNs(26000000LL);
            lat_min           = std::min(lat_min, lat);
            lat_max           = std::max(lat_max, lat);
        }
    }
    std::vector<int> inner_bins(bins.begin() + 1, bins.end() - 1);
    const double     demo_mean = static_cast<double>(emitted) / static_cast<double>(kDemoSecs);
    const double     demo_med  = percentile(inner_bins, 0.50);
    const double     demo_p10  = percentile(inner_bins, 0.10);
    if (std::abs(demo_mean - 12.5) > 0.8 || std::abs(demo_med - 12.5) > 1.0)
        return fail("demo middle rate off 12.5 Hz: mean=" + std::to_string(demo_mean) + " med=" + std::to_string(demo_med));
    if (demo_p10 < 7.2 || demo_p10 > 9.5)
        return fail("demo worst-tenth rate off ~8.0 Hz: p10=" + std::to_string(demo_p10));
    if (lat_min < 46000000LL || lat_max > 76000000LL || (lat_max - lat_min) < 20000000LL)
        return fail("latency range unexpected: min=" + std::to_string(lat_min) + " max=" + std::to_string(lat_max));

    // 4. November even-spacing baseline (15.3 Hz exact on 30 Hz ticks, zero quantization drift).
    CameraDeliveryConfig nov{};
    nov.rate_min_hz = 15.3;
    nov.rate_max_hz = 15.3;
    nov.seed        = 42u;
    if (!pol.configure(nov, 1u, why)) return fail("nov configure: " + why);
    constexpr int    kNovSecs = 60;
    std::vector<int> nov_bins(kNovSecs, 0);
    int              nov_emitted = 0;
    for (int i = 0; i < kNovSecs * 30; ++i)
    {
        const int64_t t = 1000000000LL + static_cast<int64_t>(i) * 33333333LL;
        if (pol.shouldAcceptFrame(t))
        {
            ++nov_emitted;
            ++nov_bins[static_cast<std::size_t>(std::clamp(i / 30, 0, kNovSecs - 1))];
        }
    }
    std::vector<int> nov_inner(nov_bins.begin() + 1, nov_bins.end() - 1);
    const double     nov_mean = static_cast<double>(nov_emitted) / static_cast<double>(kNovSecs);
    const double     nov_p10  = percentile(nov_inner, 0.10);
    const double     nov_p90  = percentile(nov_inner, 0.90);
    if (std::abs(nov_mean - 15.3) > 0.1)
        return fail("nov even rate off 15.3 Hz: " + std::to_string(nov_mean));
    if (nov_p10 < 15.0 || nov_p90 > 16.0)
        return fail("nov spacing uneven: p10=" + std::to_string(nov_p10) + " p90=" + std::to_string(nov_p90));

    // 5. Pause recovery: a 5 s gap must emit at most 1 frame on resume (no catch-up burst).
    if (!pol.shouldAcceptFrame(100000000000LL)) return fail("pause resume frame 0 should emit");
    if (pol.shouldAcceptFrame(100033333333LL)) return fail("pause resume caused catch-up burst");

    // 6. Determinism: identical seed produces identical accept sequence & latencies.
    CameraDeliveryPolicy pol2;
    if (!pol.configure(sc, 1u, why) || !pol2.configure(sc, 1u, why)) return fail("pol2 configure");
    for (int i = 0; i < 150; ++i)
    {
        const int64_t t  = 1000000000LL + static_cast<int64_t>(i) * 33333333LL;
        const bool    a1 = pol.shouldAcceptFrame(t);
        const bool    a2 = pol2.shouldAcceptFrame(t);
        if (a1 != a2) return fail("non-deterministic accept sequence");
        if (a1 && pol.sampleTotalLatencyNs(0) != pol2.sampleTotalLatencyNs(0))
            return fail("non-deterministic latency sample");
    }

    // 7. Backward sim-time jump (world reset) resets throttle cleanly.
    if (!pol.shouldAcceptFrame(100000000LL)) return fail("reset after backward time jump failed");

    std::cout << "test_camera_delivery_policy: PASS (demo mean=" << demo_mean
              << " med=" << demo_med << " p10=" << demo_p10
              << " | nov mean=" << nov_mean << " p10=" << nov_p10 << " p90=" << nov_p90 << ")" << std::endl;
    return 0;
}
