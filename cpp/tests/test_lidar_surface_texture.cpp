#include <gazebo_sim_policy/LidarSurfaceTextureModel.h>
#include <gazebo_sim_policy/SweptLidarTiming.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(LidarSurfaceTextureTest, DisabledOrInvalidInputsReturnExactZero)
{
    EXPECT_DOUBLE_EQ(evaluateWorldSurfaceTextureM(1.5, -2.3, 0.0, 0.25, 42u), 0.0);
    EXPECT_DOUBLE_EQ(evaluateWorldSurfaceTextureM(1.5, -2.3, -0.002, 0.25, 42u), 0.0);
    EXPECT_DOUBLE_EQ(evaluateWorldSurfaceTextureM(1.5, -2.3, 0.0024, 0.0, 42u), 0.0);
    EXPECT_DOUBLE_EQ(evaluateWorldSurfaceTextureM(1.5, -2.3, 0.0024, -0.25, 42u), 0.0);
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    const double inf  = std::numeric_limits<double>::infinity();
    EXPECT_DOUBLE_EQ(evaluateWorldSurfaceTextureM(qnan, 1.0, 0.0024, 0.25, 42u), 0.0);
    EXPECT_DOUBLE_EQ(evaluateWorldSurfaceTextureM(1.0, inf, 0.0024, 0.25, 42u), 0.0);
    EXPECT_DOUBLE_EQ(evaluateWorldSurfaceTextureM(1.0, 1.0, qnan, 0.25, 42u), 0.0);
    EXPECT_DOUBLE_EQ(evaluateWorldSurfaceTextureM(1.0, 1.0, 0.0024, inf, 42u), 0.0);

    // Config validation rejects negative std or non-positive correlation length.
    SweptLidarNoiseConfig cfg{};
    std::string err;
    EXPECT_TRUE(cfg.validate(err));
    cfg.wall_texture_std_m = -0.001;
    EXPECT_FALSE(cfg.validate(err));
    cfg.wall_texture_std_m      = 0.0024;
    cfg.wall_texture_corr_len_m = 0.0;
    EXPECT_FALSE(cfg.validate(err));
    cfg.wall_texture_corr_len_m = 0.28;
    EXPECT_TRUE(cfg.validate(err));
}

TEST(LidarSurfaceTextureTest, ZeroMeanUnitNormalizedAndSmoothAcrossCellBoundaries)
{
    constexpr double kStdM  = 0.0024;
    constexpr double kCorrM = 0.20;
    constexpr uint32_t kSeed = 20261228u;

    // 1. Sample 40,000 points across a 40m x 40m room to verify analytical unit-variance normalization.
    std::mt19937 rng(12345u);
    std::uniform_real_distribution<double> uxy(-20.0, 20.0);
    constexpr int kN = 40000;
    double sum = 0.0;
    double sum2 = 0.0;
    for (int i = 0; i < kN; ++i)
    {
        const double v = evaluateWorldSurfaceTextureM(uxy(rng), uxy(rng), kStdM, kCorrM, kSeed);
        sum += v;
        sum2 += v * v;
    }
    const double mean = sum / static_cast<double>(kN);
    const double var  = sum2 / static_cast<double>(kN) - mean * mean;
    const double sd   = std::sqrt(std::max(0.0, var));
    EXPECT_NEAR(mean, 0.0, 0.00015);
    EXPECT_NEAR(sd, kStdM, 0.00012);  // Within 5% of exact target 2.4 mm

    // 2. C^0 continuity across cell boundaries (x = n * kCorrM, y = m * kCorrM).
    for (int c = -5; c <= 5; ++c)
    {
        const double xb = static_cast<double>(c) * kCorrM;
        const double vl = evaluateWorldSurfaceTextureM(xb - 1e-6, 1.37, kStdM, kCorrM, kSeed);
        const double vr = evaluateWorldSurfaceTextureM(xb + 1e-6, 1.37, kStdM, kCorrM, kSeed);
        EXPECT_NEAR(vl, vr, 1e-7);
    }

    // 3. Spatial autocorrelation along a wall matches real Smart-Cart 3-40 cm decay curve.
    constexpr int kSteps = 10000;
    constexpr double kDs = 0.01;  // 1 cm spacing along tilted wall
    std::vector<double> prof(kSteps);
    for (int i = 0; i < kSteps; ++i)
    {
        const double s = static_cast<double>(i) * kDs;
        prof[i] = evaluateWorldSurfaceTextureM(0.8 * s + 1.2, 0.6 * s - 0.7, kStdM, kCorrM, kSeed);
    }
    auto autocorrAtM = [&](double lag_m) -> double {
        const int lag = static_cast<int>(std::llround(lag_m / kDs));
        double m0 = 0.0;
        for (double v : prof) m0 += v;
        m0 /= static_cast<double>(prof.size());
        double num = 0.0, den = 0.0;
        for (int i = 0; i < kSteps; ++i) den += (prof[i] - m0) * (prof[i] - m0);
        for (int i = 0; i + lag < kSteps; ++i) num += (prof[i] - m0) * (prof[i + lag] - m0);
        return num / std::max(den, 1e-18);
    };
    const double r03 = autocorrAtM(0.03);
    const double r10 = autocorrAtM(0.10);
    const double r15 = autocorrAtM(0.15);
    const double r40 = autocorrAtM(0.40);
    EXPECT_GT(r03, 0.80);
    EXPECT_GT(r10, 0.45);
    EXPECT_GT(r15, 0.20);
    EXPECT_LT(r15, 0.60);
    EXPECT_LT(std::abs(r40), 0.12);
}

TEST(LidarSurfaceTextureTest, StandstillTemporalStaysWhiteWhileWallProfileMatchesReal3mmAndOddEvenCorr)
{
    // Simulate 40 standing scans of a straight wall at y = 2.5 m (x from -2.0 m to +2.0 m),
    // comparing OFF (flat 3.0 mm white) vs ON (1.2 mm white + 2.4 mm world texture, L=0.28 m).
    constexpr int    kBeams = 120;
    constexpr int    kScans = 40;
    constexpr double kWallY = 2.5;
    std::vector<double> bx(kBeams);
    for (int b = 0; b < kBeams; ++b)
    {
        bx[b] = -2.0 + 4.0 * static_cast<double>(b) / static_cast<double>(kBeams - 1);
    }

    auto measureMode = [&](double white_std, double tex_std, double corr_m,
                           double &out_temp_sd_mm, double &out_wall_sd_mm, double &out_odd_even_r) {
        std::mt19937 rng(991228u);
        std::normal_distribution<double> z(0.0, 1.0);
        std::vector<std::vector<double>> scans(kScans, std::vector<double>(kBeams, 0.0));
        for (int s = 0; s < kScans; ++s)
        {
            for (int b = 0; b < kBeams; ++b)
            {
                const double tex = evaluateWorldSurfaceTextureM(bx[b], kWallY, tex_std, corr_m, 42u);
                scans[s][b]      = tex + white_std * z(rng);
            }
        }
        // 1. Standstill temporal std per beam (averaged across beams).
        double temp_var_sum = 0.0;
        for (int b = 0; b < kBeams; ++b)
        {
            double m = 0.0;
            for (int s = 0; s < kScans; ++s) m += scans[s][b];
            m /= kScans;
            double v = 0.0;
            for (int s = 0; s < kScans; ++s) v += (scans[s][b] - m) * (scans[s][b] - m);
            temp_var_sum += v / (kScans - 1);
        }
        out_temp_sd_mm = std::sqrt(temp_var_sum / kBeams) * 1000.0;

        // 2. Single-scan spatial wall residual RMS (averaged across scans).
        double wall_var_sum = 0.0;
        for (int s = 0; s < kScans; ++s)
        {
            double m = 0.0;
            for (int b = 0; b < kBeams; ++b) m += scans[s][b];
            m /= kBeams;
            double v = 0.0;
            for (int b = 0; b < kBeams; ++b) v += (scans[s][b] - m) * (scans[s][b] - m);
            wall_var_sum += v / (kBeams - 1);
        }
        out_wall_sd_mm = std::sqrt(wall_var_sum / kScans) * 1000.0;

        // 3. Odd-vs-even time-averaged wall residual correlation.
        std::vector<double> odd(kBeams, 0.0), evn(kBeams, 0.0);
        for (int b = 0; b < kBeams; ++b)
        {
            for (int s = 0; s < kScans; s += 2) odd[b] += scans[s][b];
            for (int s = 1; s < kScans; s += 2) evn[b] += scans[s][b];
            odd[b] /= (kScans / 2);
            evn[b] /= (kScans / 2);
        }
        double mo = 0.0, me = 0.0;
        for (int b = 0; b < kBeams; ++b) { mo += odd[b]; me += evn[b]; }
        mo /= kBeams; me /= kBeams;
        double num = 0.0, do2 = 0.0, de2 = 0.0;
        for (int b = 0; b < kBeams; ++b)
        {
            num += (odd[b] - mo) * (evn[b] - me);
            do2 += (odd[b] - mo) * (odd[b] - mo);
            de2 += (evn[b] - me) * (evn[b] - me);
        }
        out_odd_even_r = num / std::sqrt(std::max(do2 * de2, 1e-18));
    };

    double off_temp = 0.0, off_wall = 0.0, off_oe = 0.0;
    double on_temp  = 0.0, on_wall  = 0.0, on_oe  = 0.0;
    measureMode(0.0030, 0.0,    0.20, off_temp, off_wall, off_oe);
    measureMode(0.0012, 0.0024, 0.20, on_temp,  on_wall,  on_oe);

    std::printf("[WALL_TEX] OFF (3.0mm flat): temp=%.2fmm wall=%.2fmm odd_even_r=%+.3f\n", off_temp, off_wall, off_oe);
    std::printf("[WALL_TEX] ON  (1.2+2.4mm) : temp=%.2fmm wall=%.2fmm odd_even_r=%+.3f\n", on_temp,  on_wall,  on_oe);

    // OFF: standstill temporal is 3.0 mm (2.5x too noisy) and odd_even_r ~ 0 (no real wall texture).
    EXPECT_NEAR(off_temp, 3.0, 0.25);
    EXPECT_LT(std::abs(off_oe), 0.35);

    // ON: standstill temporal drops to ~1.2 mm (real 0.85-1.51 mm), wall scatter stays ~2.7 mm, odd_even_r > +0.90!
    EXPECT_NEAR(on_temp, 1.2, 0.15);
    EXPECT_GT(on_wall, 2.1);
    EXPECT_LT(on_wall, 3.3);
    EXPECT_GT(on_oe, 0.90);
}

}  // namespace
}  // namespace gazebo_sim
