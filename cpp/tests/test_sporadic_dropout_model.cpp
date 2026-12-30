#include "gazebo_sim_policy/SporadicDropoutModel.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(SporadicDropoutModelTest, RejectsInvalidConfigs)
{
    auto expectBad = [](auto mutate) {
        SporadicDropoutConfig cfg{};
        cfg.rate_hz        = 0.025;
        cfg.min_duration_s = 0.15;
        cfg.max_duration_s = 0.27;
        mutate(cfg);
        SporadicDropoutModel m;
        std::string          why;
        EXPECT_FALSE(m.configure(cfg, why));
        EXPECT_FALSE(why.empty());
    };
    expectBad([](auto &c) { c.rate_hz = -0.01; });
    expectBad([](auto &c) { c.rate_hz = 101.0; });
    expectBad([](auto &c) { c.rate_hz = std::numeric_limits<double>::quiet_NaN(); });
    expectBad([](auto &c) { c.min_duration_s = -0.01; });
    expectBad([](auto &c) { c.min_duration_s = 61.0; });
    expectBad([](auto &c) { c.max_duration_s = 0.10; });  // < min_duration_s
    expectBad([](auto &c) { c.max_duration_s = 61.0; });
    expectBad([](auto &c) {
        c.min_duration_s = 0.0;
        c.max_duration_s = 0.0;
    });  // rate_hz > 0 requires max_duration_s > 0
}

TEST(SporadicDropoutModelTest, DisabledFastPathUsesZeroRngDrawsAndNeverTriggers)
{
    SporadicDropoutConfig cfg{};
    cfg.rate_hz        = 0.0;
    cfg.min_duration_s = 0.15;
    cfg.max_duration_s = 0.27;
    cfg.seed           = 12345u;

    SporadicDropoutModel m;
    std::string          why;
    ASSERT_TRUE(m.configure(cfg, why)) << why;
    EXPECT_FALSE(m.enabled());

    for (int i = 0; i < 10000; ++i)
    {
        EXPECT_FALSE(m.stepDt(0.01));
    }
    for (int i = 0; i < 5000; ++i)
    {
        EXPECT_FALSE(m.stepAtTime(0.01 * static_cast<double>(i)));
    }
    EXPECT_EQ(m.rngDrawCount(), 0u);
    EXPECT_EQ(m.eventCount(), 0u);
    EXPECT_FALSE(m.active());
}

TEST(SporadicDropoutModelTest, PoissonArrivalRateAndBoundedDurationMatchImuAndWheelProfiles)
{
    struct Profile
    {
        const char *name;
        double      rate_hz;
        double      min_s;
        double      max_s;
        double      dt_s;
    };
    const Profile profiles[] = {
        {"imu_hiccup", 0.025, 0.15, 0.27, 0.01},
        {"wheel_hiccup", 0.015, 0.17, 0.40, 0.02},
    };

    for (const auto &p : profiles)
    {
        SCOPED_TRACE(p.name);
        SporadicDropoutConfig cfg{};
        cfg.rate_hz        = p.rate_hz;
        cfg.min_duration_s = p.min_s;
        cfg.max_duration_s = p.max_s;
        cfg.seed           = 77777u;

        SporadicDropoutModel m;
        std::string          why;
        ASSERT_TRUE(m.configure(cfg, why)) << why;
        EXPECT_TRUE(m.enabled());

        // Simulate 20,000 s to obtain high-confidence arrival rate & duration bounds.
        const double        total_s  = 20000.0;
        const int           n_steps  = static_cast<int>(std::llround(total_s / p.dt_s));
        std::vector<double> durs;
        int                 cur_steps = 0;
        bool                prev      = false;
        double              active_s  = 0.0;
        for (int i = 0; i < n_steps; ++i)
        {
            const bool dropped = m.stepDt(p.dt_s);
            if (dropped)
            {
                ++cur_steps;
                active_s += p.dt_s;
            }
            else if (prev)
            {
                durs.push_back(static_cast<double>(cur_steps) * p.dt_s);
                cur_steps = 0;
            }
            prev = dropped;
        }

        ASSERT_GE(durs.size(), 200u);
        EXPECT_EQ(m.eventCount(), durs.size() + (prev ? 1u : 0u));

        // Observed active arrival rate over non-dropped time matches Poisson rate_hz within 15%.
        const double non_drop_s = total_s - active_s;
        const double obs_rate   = static_cast<double>(m.eventCount()) / non_drop_s;
        EXPECT_NEAR(obs_rate, p.rate_hz, 0.15 * p.rate_hz);

        // Every completed hiccup duration sits within [min_s, max_s + dt_s] (discrete dt quantization).
        double min_obs = 1e9;
        double max_obs = 0.0;
        double sum_obs = 0.0;
        for (double d : durs)
        {
            EXPECT_GE(d + 1e-9, p.min_s);
            EXPECT_LE(d, p.max_s + p.dt_s + 1e-9);
            min_obs = std::min(min_obs, d);
            max_obs = std::max(max_obs, d);
            sum_obs += d;
        }
        const double mean_obs = sum_obs / static_cast<double>(durs.size());
        const double mean_exp = 0.5 * (p.min_s + p.max_s) + 0.5 * p.dt_s;
        EXPECT_NEAR(mean_obs, mean_exp, 0.02);
        EXPECT_LT(min_obs, p.min_s + 0.03);
        EXPECT_GT(max_obs, p.max_s - 0.03);
    }
}

TEST(SporadicDropoutModelTest, ResetReplaysIdenticallyAndGuardsBackwardClockAndDiscontinuity)
{
    SporadicDropoutConfig cfg{};
    cfg.rate_hz        = 2.0;  // Fast rate to trigger quickly in unit test.
    cfg.min_duration_s = 0.20;
    cfg.max_duration_s = 0.30;
    cfg.seed           = 424242u;

    SporadicDropoutModel m;
    std::string          why;
    ASSERT_TRUE(m.configure(cfg, why)) << why;

    std::vector<uint8_t> seq1;
    for (int i = 0; i < 500; ++i)
    {
        seq1.push_back(m.stepDt(0.01) ? 1u : 0u);
    }
    ASSERT_GT(m.eventCount(), 0u);

    m.reset();
    EXPECT_EQ(m.rngDrawCount(), 0u);
    EXPECT_EQ(m.eventCount(), 0u);
    EXPECT_FALSE(m.active());

    std::vector<uint8_t> seq2;
    for (int i = 0; i < 500; ++i)
    {
        seq2.push_back(m.stepDt(0.01) ? 1u : 0u);
    }
    EXPECT_EQ(seq1, seq2);

    // Advance via stepAtTime until a dropout becomes active.
    m.reset();
    double t = 0.0;
    bool   hit = false;
    for (int i = 0; i < 1000; ++i)
    {
        t += 0.01;
        if (m.stepAtTime(t))
        {
            hit = true;
            break;
        }
    }
    ASSERT_TRUE(hit);
    ASSERT_TRUE(m.active());

    // Zero dt (paused) preserves active state without consuming remaining time.
    const double rem_before = m.remainingS();
    EXPECT_TRUE(m.stepAtTime(t));
    EXPECT_DOUBLE_EQ(m.remainingS(), rem_before);

    // Backward clock jump clears active dropout immediately.
    EXPECT_FALSE(m.stepAtTime(t - 0.5));
    EXPECT_FALSE(m.active());
    EXPECT_DOUBLE_EQ(m.remainingS(), 0.0);

    // Large positive time discontinuity (> kMaxStepDiscontinuityS) clears without triggering.
    hit = false;
    for (int i = 0; i < 1000; ++i)
    {
        t += 0.01;
        if (m.stepAtTime(t))
        {
            hit = true;
            break;
        }
    }
    ASSERT_TRUE(hit);
    EXPECT_FALSE(m.stepAtTime(t + 20.0));
    EXPECT_FALSE(m.active());

    // NaN / negative dt clears cleanly.
    EXPECT_FALSE(m.stepDt(-0.1));
    EXPECT_FALSE(m.stepDt(std::numeric_limits<double>::quiet_NaN()));
    EXPECT_FALSE(m.stepSimNs(-100));
    EXPECT_FALSE(m.active());
}

}  // namespace
}  // namespace gazebo_sim
