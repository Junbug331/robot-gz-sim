#include <gazebo_sim_policy/CameraDeliveryPolicy.h>

#include <cmath>
#include <iostream>
#include <string>

using namespace gazebo_sim;

static int fail(const std::string &msg)
{
    std::cerr << "FAIL: " << msg << std::endl;
    return 1;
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

    // 3. Smart-Cart 12-30 cadence (11..15 Hz) and extra age (20..50 ms) over 10 s of 30 Hz frames.
    CameraDeliveryConfig sc{};
    sc.rate_min_hz         = 11.0;
    sc.rate_max_hz         = 15.0;
    sc.extra_latency_min_s = 0.020;
    sc.extra_latency_max_s = 0.050;
    sc.seed                = 42u;
    if (!pol.configure(sc, 1u, why)) return fail("smart_cart_1230 configure: " + why);

    int     emitted   = 0;
    int64_t lat_min   = 1000000000LL;
    int64_t lat_max   = 0LL;
    int64_t prev_emit = 0LL;
    double  dt_sum_ms = 0.0;
    int     dt_cnt    = 0;
    for (int i = 0; i < 300; ++i)  // 10.0 s at 30 Hz
    {
        const int64_t t = 1000000000LL + static_cast<int64_t>(i) * 33333333LL;
        if (pol.shouldAcceptFrame(t))
        {
            ++emitted;
            if (prev_emit > 0)
            {
                dt_sum_ms += static_cast<double>(t - prev_emit) * 1e-6;
                ++dt_cnt;
            }
            prev_emit         = t;
            const int64_t lat = pol.sampleTotalLatencyNs(26000000LL);
            lat_min           = std::min(lat_min, lat);
            lat_max           = std::max(lat_max, lat);
        }
    }
    const double mean_hz = 1000.0 / (dt_sum_ms / std::max(1, dt_cnt));
    // With 30 Hz source quantized at 33.3 ms steps, target 66.7..90.9 ms yields ~10..13.5 Hz effective
    if (mean_hz < 9.5 || mean_hz > 15.5) return fail("effective rate out of expected band: " + std::to_string(mean_hz));
    if (lat_min < 46000000LL || lat_max > 76000000LL || (lat_max - lat_min) < 15000000LL)
        return fail("latency range unexpected: min=" + std::to_string(lat_min) + " max=" + std::to_string(lat_max));

    // 4. Determinism: identical seed produces identical accept sequence & latencies.
    CameraDeliveryPolicy pol2;
    pol.reset();
    if (!pol2.configure(sc, 1u, why)) return fail("pol2 configure");
    for (int i = 0; i < 100; ++i)
    {
        const int64_t t  = 1000000000LL + static_cast<int64_t>(i) * 33333333LL;
        const bool    a1 = pol.shouldAcceptFrame(t);
        const bool    a2 = pol2.shouldAcceptFrame(t);
        if (a1 != a2) return fail("non-deterministic accept sequence");
        if (a1 && pol.sampleTotalLatencyNs(0) != pol2.sampleTotalLatencyNs(0))
            return fail("non-deterministic latency sample");
    }

    // 5. Backward sim-time jump (world reset) resets throttle cleanly.
    if (!pol.shouldAcceptFrame(100000000LL)) return fail("reset after backward time jump failed");

    std::cout << "test_camera_delivery_policy: PASS (emitted=" << emitted
              << " mean_hz=" << mean_hz
              << " lat_ms=[" << (lat_min * 1e-6) << "," << (lat_max * 1e-6) << "])" << std::endl;
    return 0;
}
