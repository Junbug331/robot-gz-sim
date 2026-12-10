#include "gazebo_sim_policy/CameraLensDistortion.h"
#include "gazebo_sim_policy/DepthCameraRaycaster.h"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

TEST(CameraLensDistortionTest, ZeroDistortionStandardMatchesPinholeExactly)
{
    const double fov_h = 75.0 * kPi / 180.0;
    const double fov_v = 62.0 * kPi / 180.0;
    const auto   cfg   = CameraLensConfig::fromPinholeFov(64u, 48u, fov_h, fov_v);

    CameraLensModel lens;
    std::string     why;
    ASSERT_TRUE(lens.configure(cfg, why)) << why;

    for (uint32_t r = 0; r < 48u; r += 7u)
    {
        for (uint32_t c = 0; c < 64u; c += 9u)
        {
            const double u = static_cast<double>(c) + 0.5;
            const double v = static_cast<double>(r) + 0.5;
            double       xn = 0.0, yn = 0.0;
            ASSERT_TRUE(lens.undistort(u, v, xn, yn));
            double u2 = 0.0, v2 = 0.0;
            ASSERT_TRUE(lens.project(xn * 2.5, yn * 2.5, 2.5, u2, v2));
            EXPECT_NEAR(u2, u, 1e-11);
            EXPECT_NEAR(v2, v, 1e-11);
        }
    }
}

TEST(CameraLensDistortionTest, StandardBrownConrady8TermProjectUndistortRoundTrip)
{
    // Realistic 8-term rational Brown-Conrady camera (barrel k1 < 0 + tangential p1, p2 + rational k4..k6).
    CameraLensConfig cfg{};
    cfg.kind          = CameraLensKind::Standard;
    cfg.width         = 640u;
    cfg.height        = 480u;
    cfg.fx            = 385.0;
    cfg.fy            = 385.0;
    cfg.cx            = 319.5;
    cfg.cy            = 239.5;
    cfg.standard_dist = {-0.24, 0.08, 0.0015, -0.0012, -0.012, 0.05, 0.01, -0.002};

    CameraLensModel lens;
    std::string     why;
    ASSERT_TRUE(lens.configure(cfg, why)) << why;
    EXPECT_GT(lens.fieldAngleRad(), 0.7);

    // Barrel distortion pulls corner points inward compared to ideal pinhole.
    double u_bar = 0.0, v_bar = 0.0;
    ASSERT_TRUE(lens.project(0.5, 0.4, 1.0, u_bar, v_bar));
    const double u_pin = cfg.fx * 0.5 + cfg.cx;
    const double v_pin = cfg.fy * 0.4 + cfg.cy;
    EXPECT_LT(std::hypot(u_bar - cfg.cx, v_bar - cfg.cy), std::hypot(u_pin - cfg.cx, v_pin - cfg.cy));

    // Round-trip over grid inside 60% of valid field.
    const double max_r = 0.6 * lens.fieldRn();
    for (int iy = -5; iy <= 5; ++iy)
    {
        for (int ix = -5; ix <= 5; ++ix)
        {
            const double xn = (static_cast<double>(ix) / 5.0) * max_r * 0.65;
            const double yn = (static_cast<double>(iy) / 5.0) * max_r * 0.65;
            double       u = 0.0, v = 0.0;
            ASSERT_TRUE(lens.project(xn, yn, 1.0, u, v));
            double xn2 = 0.0, yn2 = 0.0;
            ASSERT_TRUE(lens.undistort(u, v, xn2, yn2));
            EXPECT_NEAR(xn2, xn, 1e-8);
            EXPECT_NEAR(yn2, yn, 1e-8);
        }
    }
}

TEST(CameraLensDistortionTest, FisheyeKannalaBrandtRoundTripOutTo80Deg)
{
    CameraLensConfig cfg{};
    cfg.kind      = CameraLensKind::Fisheye;
    cfg.width     = 640u;
    cfg.height    = 480u;
    cfg.fx        = 220.0;
    cfg.fy        = 220.0;
    cfg.cx        = 320.0;
    cfg.cy        = 240.0;
    cfg.fisheye_k = {-0.015, 0.004, -0.0008, 0.0001};

    CameraLensModel lens;
    std::string     why;
    ASSERT_TRUE(lens.configure(cfg, why)) << why;
    EXPECT_GT(lens.fieldAngleRad(), 80.0 * kPi / 180.0);

    for (double deg : {0.0, 15.0, 35.0, 60.0, 75.0, 80.0})
    {
        const double theta = deg * kPi / 180.0;
        const double r     = std::tan(theta);
        for (double az : {0.0, 0.7, 2.3, -1.9})
        {
            const double xn = r * std::cos(az);
            const double yn = r * std::sin(az);
            double       u = 0.0, v = 0.0;
            ASSERT_TRUE(lens.project(xn, yn, 1.0, u, v));
            if (deg >= 35.0)
            {
                // Equidistant fisheye compresses radius strongly relative to pinhole tan(theta).
                EXPECT_LT(std::hypot(u - cfg.cx, v - cfg.cy), cfg.fx * r);
            }
            double xn2 = 0.0, yn2 = 0.0;
            ASSERT_TRUE(lens.undistort(u, v, xn2, yn2));
            EXPECT_NEAR(xn2, xn, 1e-7);
            EXPECT_NEAR(yn2, yn, 1e-7);
        }
    }
}

TEST(CameraLensDistortionTest, FoldBoundaryDetectionRejectsFoldedPixels)
{
    // Folding fisheye: d(theta_d)/d(theta) = 1 + 3 * (-0.45) * theta^2 = 0 at theta = sqrt(1 / 1.35) ~= 0.8607 rad.
    CameraLensConfig fcfg{};
    fcfg.kind      = CameraLensKind::Fisheye;
    fcfg.width     = 320u;
    fcfg.height    = 240u;
    fcfg.fx        = 150.0;
    fcfg.fy        = 150.0;
    fcfg.cx        = 160.0;
    fcfg.cy        = 120.0;
    fcfg.fisheye_k = {-0.45, 0.0, 0.0, 0.0};

    CameraLensModel flens;
    std::string     why;
    ASSERT_TRUE(flens.configure(fcfg, why)) << why;
    const double expected_fold = std::sqrt(1.0 / 1.35);
    EXPECT_NEAR(flens.fieldAngleRad(), expected_fold, 1e-3);

    // Pixel outside valid distorted circle must be refused by undistort.
    double xn = 0.0, yn = 0.0;
    EXPECT_FALSE(flens.undistort(fcfg.cx + fcfg.fx * (flens.validDistortedRadius() + 0.05), fcfg.cy, xn, yn));
    EXPECT_TRUE(flens.undistort(fcfg.cx + fcfg.fx * (flens.validDistortedRadius() * 0.5), fcfg.cy, xn, yn));

    // Folding standard lens: r * (1 - 0.5 * r^2) folds at r = sqrt(2/3) ~= 0.8165.
    CameraLensConfig scfg = fcfg;
    scfg.kind             = CameraLensKind::Standard;
    scfg.standard_dist    = {-0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    CameraLensModel slens;
    ASSERT_TRUE(slens.configure(scfg, why)) << why;
    EXPECT_NEAR(slens.fieldRn(), std::sqrt(2.0 / 3.0), 2e-3);
    EXPECT_FALSE(slens.undistort(scfg.cx + scfg.fx * (slens.validDistortedRadius() + 0.05), scfg.cy, xn, yn));
}

TEST(CameraLensDistortionTest, DepthCameraRaycasterSupportsPinholeStandardAndFisheye)
{
    // Planar wall perpendicular to +X at x = 2.0 m (z_opt = 2.0 m).
    DepthPrimitive wall{};
    wall.kind     = DepthPrimitiveKind::Box;
    wall.pose.pos = {2.1, 0.0, 0.0};
    wall.dims     = {0.1, 10.0, 10.0};  // Front face at x = 2.0 m.
    const std::vector<DepthPrimitive> scene{wall};
    const DepthPose3                  sensor_pose{};

    // 1. Zero-distortion Standard lens matches default pinhole raycaster identically.
    DepthCameraConfig pin_cfg{};
    pin_cfg.cols = 32u;
    pin_cfg.rows = 24u;
    DepthCameraRaycaster pin_rc;
    std::string          err;
    ASSERT_TRUE(pin_rc.configure(pin_cfg, err)) << err;
    std::vector<uint16_t> pin_mm;
    pin_rc.renderDepthMm(sensor_pose, scene, pin_mm);

    DepthCameraConfig std0_cfg = pin_cfg;
    std0_cfg.use_lens_model    = true;
    std0_cfg.lens = CameraLensConfig::fromPinholeFov(pin_cfg.cols, pin_cfg.rows, pin_cfg.fov_h_rad, pin_cfg.fov_v_rad);
    DepthCameraRaycaster std0_rc;
    ASSERT_TRUE(std0_rc.configure(std0_cfg, err)) << err;
    std::vector<uint16_t> std0_mm;
    std0_rc.renderDepthMm(sensor_pose, scene, std0_mm);
    EXPECT_EQ(std0_mm, pin_mm);

    // 2. Folding fisheye lens renders exact 2000 mm on valid pixels and 0 mm outside valid circle.
    DepthCameraConfig fish_cfg{};
    fish_cfg.cols           = 32u;
    fish_cfg.rows           = 24u;
    fish_cfg.use_lens_model = true;
    fish_cfg.lens.kind      = CameraLensKind::Fisheye;
    fish_cfg.lens.width     = 32u;
    fish_cfg.lens.height    = 24u;
    fish_cfg.lens.fx        = 12.0;
    fish_cfg.lens.fy        = 12.0;
    fish_cfg.lens.cx        = 16.0;
    fish_cfg.lens.cy        = 12.0;
    fish_cfg.lens.fisheye_k = {-0.35, 0.0, 0.0, 0.0};

    DepthCameraRaycaster fish_rc;
    ASSERT_TRUE(fish_rc.configure(fish_cfg, err)) << err;
    std::vector<uint16_t> fish_mm;
    fish_rc.renderDepthMm(sensor_pose, scene, fish_mm);

    // Center pixel hits the wall at exact axial depth 2000 mm.
    EXPECT_EQ(fish_mm[12u * 32u + 16u], 2000u);
    // Extreme corner pixel (0, 0) lies outside the valid non-folding fisheye circle -> masked to 0 mm.
    EXPECT_EQ(fish_mm[0u], 0u);
}

TEST(CameraLensDistortionTest, RejectsInvalidLensConfigs)
{
    auto checkBad = [](auto mutate) {
        CameraLensConfig c{};
        mutate(c);
        std::string     why;
        CameraLensModel m;
        EXPECT_FALSE(m.configure(c, why));
        EXPECT_FALSE(why.empty());
    };
    checkBad([](auto &c) { c.width = 0u; });
    checkBad([](auto &c) { c.height = 0u; });
    checkBad([](auto &c) { c.fx = 0.0; });
    checkBad([](auto &c) { c.fy = -100.0; });
    checkBad([](auto &c) { c.cx = std::numeric_limits<double>::quiet_NaN(); });
    checkBad([](auto &c) { c.standard_dist[0] = std::numeric_limits<double>::infinity(); });
    checkBad([](auto &c) { c.fisheye_k[1] = std::numeric_limits<double>::quiet_NaN(); });
}

}  // namespace
}  // namespace gazebo_sim
