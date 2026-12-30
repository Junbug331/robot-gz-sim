#pragma once

// Pure C++17, ROS-free and Gazebo-free camera optical lens projection, distortion,
// and undistortion model supporting:
//   - Standard (pinhole + OpenCV 8-term rational Brown-Conrady: k1, k2, p1, p2, k3, k4, k5, k6)
//   - Fisheye  (OpenCV Kannala-Brandt equidistant: k1, k2, k3, k4)
// Optical frame convention: +X right, +Y down, +Z forward.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace gazebo_sim
{

enum class CameraLensKind
{
    Standard,
    Fisheye,
};

struct CameraLensConfig
{
    CameraLensKind        kind   = CameraLensKind::Standard;
    uint32_t              width  = 640u;
    uint32_t              height = 480u;
    double                fx     = 500.0;
    double                fy     = 500.0;
    double                cx     = 320.0;
    double                cy     = 240.0;
    // Standard: [k1, k2, p1, p2, k3, k4, k5, k6] (OpenCV rational Brown-Conrady).
    std::array<double, 8> standard_dist{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    // Fisheye: [k1, k2, k3, k4] (OpenCV Kannala-Brandt equidistant).
    std::array<double, 4> fisheye_k{0.0, 0.0, 0.0, 0.0};

    static CameraLensConfig fromPinholeFov(uint32_t cols, uint32_t rows, double fov_h_rad, double fov_v_rad)
    {
        CameraLensConfig cfg{};
        cfg.kind   = CameraLensKind::Standard;
        cfg.width  = cols;
        cfg.height = rows;
        cfg.fx     = (0.5 * static_cast<double>(cols)) / std::tan(0.5 * fov_h_rad);
        cfg.fy     = (0.5 * static_cast<double>(rows)) / std::tan(0.5 * fov_v_rad);
        cfg.cx     = 0.5 * static_cast<double>(cols);
        cfg.cy     = 0.5 * static_cast<double>(rows);
        return cfg;
    }
};

inline bool validateCameraLensConfig(const CameraLensConfig &cfg, std::string &why)
{
    if (cfg.width == 0u || cfg.height == 0u)
    {
        why = "camera lens width and height must be > 0";
        return false;
    }
    if (!std::isfinite(cfg.fx) || cfg.fx <= 0.0 || !std::isfinite(cfg.fy) || cfg.fy <= 0.0)
    {
        why = "camera lens fx and fy must be finite and > 0";
        return false;
    }
    if (!std::isfinite(cfg.cx) || !std::isfinite(cfg.cy))
    {
        why = "camera lens cx and cy must be finite";
        return false;
    }
    for (double d : cfg.standard_dist)
    {
        if (!std::isfinite(d))
        {
            why = "standard_dist entries must all be finite";
            return false;
        }
    }
    for (double k : cfg.fisheye_k)
    {
        if (!std::isfinite(k))
        {
            why = "fisheye_k entries must all be finite";
            return false;
        }
    }
    return true;
}

class CameraLensModel
{
public:
    static constexpr double kMaxFisheyeAngleRad    = 89.0 * 3.14159265358979323846 / 180.0;
    static constexpr double kMaxFisheyeRayAngleRad = 110.0 * 3.14159265358979323846 / 180.0;
    static constexpr double kMaxStandardRn         = 3.0;  // atan(3.0) ~= 71.57 deg

    CameraLensModel() = default;

    bool configure(const CameraLensConfig &cfg, std::string &why)
    {
        if (!validateCameraLensConfig(cfg, why))
        {
            configured_ = false;
            return false;
        }
        cfg_ = cfg;
        computeValidField();
        configured_ = true;
        return true;
    }

    bool configured() const { return configured_; }
    const CameraLensConfig &config() const { return cfg_; }
    double fieldAngleRad() const { return field_angle_rad_; }
    double fieldRn() const { return field_rn_; }
    double validDistortedRadius() const { return valid_rd_; }

    // Forward distortion on normalized camera coordinates (xn = X/Z, yn = Y/Z).
    bool distortNormalized(double xn, double yn, double &xd, double &yd) const
    {
        if (!configured_ || !std::isfinite(xn) || !std::isfinite(yn)) return false;
        if (cfg_.kind == CameraLensKind::Standard)
        {
            const auto &d  = cfg_.standard_dist;
            const double r2 = xn * xn + yn * yn;
            const double r4 = r2 * r2;
            const double r6 = r4 * r2;
            const double den = 1.0 + d[5] * r2 + d[6] * r4 + d[7] * r6;
            if (!std::isfinite(den) || std::abs(den) < 1e-12) return false;
            const double radial = (1.0 + d[0] * r2 + d[1] * r4 + d[4] * r6) / den;
            const double two_xy = 2.0 * xn * yn;
            xd = xn * radial + d[2] * two_xy + d[3] * (r2 + 2.0 * xn * xn);
            yd = yn * radial + d[2] * (r2 + 2.0 * yn * yn) + d[3] * two_xy;
            return std::isfinite(xd) && std::isfinite(yd);
        }

        // Fisheye (Kannala-Brandt equidistant): theta = atan(r), theta_d = theta * P(theta^2).
        const double r = std::hypot(xn, yn);
        if (r < 1e-12)
        {
            xd = xn;
            yd = yn;
            return true;
        }
        const double theta   = std::atan(r);
        const double theta_d = evalFisheyeThetaD(theta);
        const double scale   = theta_d / r;
        xd                   = xn * scale;
        yd                   = yn * scale;
        return std::isfinite(xd) && std::isfinite(yd);
    }

    // Project a 3D point in optical camera frame (+X right, +Y down, +Z forward) to pixel (u, v).
    bool project(double x_opt, double y_opt, double z_opt, double &u_px, double &v_px) const
    {
        if (!configured_ || !std::isfinite(x_opt) || !std::isfinite(y_opt) || !std::isfinite(z_opt)) return false;
        if (z_opt <= 1e-6) return false;
        double xd = 0.0;
        double yd = 0.0;
        if (!distortNormalized(x_opt / z_opt, y_opt / z_opt, xd, yd)) return false;
        u_px = cfg_.fx * xd + cfg_.cx;
        v_px = cfg_.fy * yd + cfg_.cy;
        return std::isfinite(u_px) && std::isfinite(v_px);
    }

    // Invert raw pixel (u, v) to normalized undistorted coordinates (xn, yn).
    // Returns false when the pixel falls outside the valid non-folding lens field or fails to converge.
    bool undistort(double u_px, double v_px, double &xn, double &yn) const
    {
        if (!configured_ || !std::isfinite(u_px) || !std::isfinite(v_px)) return false;
        const double xd = (u_px - cfg_.cx) / cfg_.fx;
        const double yd = (v_px - cfg_.cy) / cfg_.fy;
        const double rd = std::hypot(xd, yd);

        if (cfg_.kind == CameraLensKind::Fisheye)
        {
            if (rd > valid_rd_ + 1e-12) return false;
            if (rd < 1e-12)
            {
                xn = 0.0;
                yn = 0.0;
                return true;
            }
            // Monotone on [0, field_angle_rad_]: damped Newton bracketed in [lo, hi].
            double lo    = 0.0;
            double hi    = field_angle_rad_;
            double theta = std::min(rd, hi);
            for (int iter = 0; iter < 30; ++iter)
            {
                const double f = evalFisheyeThetaD(theta) - rd;
                if (std::abs(f) < 1e-12) break;
                if (f < 0.0)
                    lo = theta;
                else
                    hi = theta;
                const double df = evalFisheyeSlope(theta);
                double next = (df > 1e-9) ? (theta - f / df) : (0.5 * (lo + hi));
                if (next <= lo || next >= hi) next = 0.5 * (lo + hi);
                theta = next;
            }
            if (theta < 0.0 || theta > field_angle_rad_ + 1e-9) return false;
            const double r = std::tan(theta);
            const double s = r / rd;
            xn             = xd * s;
            yn             = yd * s;
            return std::isfinite(xn) && std::isfinite(yn);
        }

        // Standard lens: 2D Newton iteration with analytic Jacobian, gated by non-folding field_rn_.
        if (rd > valid_rd_ + 1e-9) return false;
        double x = xd;
        double y = yd;
        const auto &d = cfg_.standard_dist;
        bool converged = false;
        for (int iter = 0; iter < 25; ++iter)
        {
            double fx_v = 0.0;
            double fy_v = 0.0;
            if (!distortNormalized(x, y, fx_v, fy_v)) return false;
            const double ex = fx_v - xd;
            const double ey = fy_v - yd;
            if (ex * ex + ey * ey < 1e-22)
            {
                converged = true;
                break;
            }
            const double r2  = x * x + y * y;
            const double r4  = r2 * r2;
            const double r6  = r4 * r2;
            const double num = 1.0 + d[0] * r2 + d[1] * r4 + d[4] * r6;
            const double den = 1.0 + d[5] * r2 + d[6] * r4 + d[7] * r6;
            if (std::abs(den) < 1e-12) return false;
            const double rad   = num / den;
            const double dnum  = d[0] + 2.0 * d[1] * r2 + 3.0 * d[4] * r4;
            const double dden  = d[5] + 2.0 * d[6] * r2 + 3.0 * d[7] * r4;
            const double drad  = (dnum * den - num * dden) / (den * den);  // d(rad)/d(r^2)
            const double j00   = rad + 2.0 * x * x * drad + 2.0 * d[2] * y + 6.0 * d[3] * x;
            const double j01   = 2.0 * x * y * drad + 2.0 * d[2] * x + 2.0 * d[3] * y;
            const double j10   = j01;
            const double j11   = rad + 2.0 * y * y * drad + 6.0 * d[2] * y + 2.0 * d[3] * x;
            const double det   = j00 * j11 - j01 * j10;
            if (!std::isfinite(det) || std::abs(det) < 1e-12) return false;
            const double dx = (j11 * ex - j01 * ey) / det;
            const double dy = (-j10 * ex + j00 * ey) / det;
            x -= dx;
            y -= dy;
            if (std::hypot(x, y) > field_rn_ * 1.5 + 1.0) return false;
        }
        if (!converged || std::hypot(x, y) > field_rn_ + 1e-9) return false;
        xn = x;
        yn = y;
        return std::isfinite(xn) && std::isfinite(yn);
    }

    // Unit ray in optical frame (+X right, +Y down, +Z forward) for pixel (u, v).
    // For fisheye lenses, solves directly for incidence angle theta (avoiding tan(theta)
    // singularity at 90 deg so wide fisheye circles up to ray_angle_rad_ work smoothly).
    bool pixelToOpticalRay(double u_px, double v_px, double &rx, double &ry, double &rz) const
    {
        if (!configured_ || !std::isfinite(u_px) || !std::isfinite(v_px)) return false;
        if (cfg_.kind == CameraLensKind::Fisheye)
        {
            const double xd = (u_px - cfg_.cx) / cfg_.fx;
            const double yd = (v_px - cfg_.cy) / cfg_.fy;
            const double rd = std::hypot(xd, yd);
            if (rd > valid_ray_rd_ + 1e-12) return false;
            if (rd < 1e-12)
            {
                rx = 0.0;
                ry = 0.0;
                rz = 1.0;
                return true;
            }
            double lo    = 0.0;
            double hi    = ray_angle_rad_;
            double theta = std::min(rd, hi);
            for (int iter = 0; iter < 30; ++iter)
            {
                const double f = evalFisheyeThetaD(theta) - rd;
                if (std::abs(f) < 1e-12) break;
                if (f < 0.0)
                    lo = theta;
                else
                    hi = theta;
                const double df   = evalFisheyeSlope(theta);
                double       next = (df > 1e-9) ? (theta - f / df) : (0.5 * (lo + hi));
                if (next <= lo || next >= hi) next = 0.5 * (lo + hi);
                theta = next;
            }
            if (theta < 0.0 || theta > ray_angle_rad_ + 1e-9) return false;
            const double sin_t = std::sin(theta);
            rx                 = (xd / rd) * sin_t;
            ry                 = (yd / rd) * sin_t;
            rz                 = std::cos(theta);
            return std::isfinite(rx) && std::isfinite(ry) && std::isfinite(rz);
        }

        double xn = 0.0;
        double yn = 0.0;
        if (!undistort(u_px, v_px, xn, yn)) return false;
        const double inv = 1.0 / std::sqrt(xn * xn + yn * yn + 1.0);
        rx               = xn * inv;
        ry               = yn * inv;
        rz               = inv;
        return true;
    }

private:
    double evalFisheyeThetaD(double theta) const
    {
        const double t2 = theta * theta;
        const double t4 = t2 * t2;
        const double t6 = t4 * t2;
        const double t8 = t4 * t4;
        const auto  &k  = cfg_.fisheye_k;
        return theta * (1.0 + k[0] * t2 + k[1] * t4 + k[2] * t6 + k[3] * t8);
    }

    double evalFisheyeSlope(double theta) const
    {
        const double t2 = theta * theta;
        const double t4 = t2 * t2;
        const double t6 = t4 * t2;
        const double t8 = t4 * t4;
        const auto  &k  = cfg_.fisheye_k;
        return 1.0 + 3.0 * k[0] * t2 + 5.0 * k[1] * t4 + 7.0 * k[2] * t6 + 9.0 * k[3] * t8;
    }

    void computeValidField()
    {
        if (cfg_.kind == CameraLensKind::Fisheye)
        {
            // Scan slope d(theta_d)/d(theta) with fine 0.001 rad steps, then bisect first root if folding.
            constexpr double kStep  = 0.001;
            double           prev_t = 0.0;
            double           max_rt = kMaxFisheyeRayAngleRad;
            for (double t = kStep; t <= kMaxFisheyeRayAngleRad; t += kStep)
            {
                if (evalFisheyeSlope(t) <= 0.0)
                {
                    double lo = prev_t;
                    double hi = t;
                    for (int i = 0; i < 40; ++i)
                    {
                        const double mid = 0.5 * (lo + hi);
                        if (evalFisheyeSlope(mid) > 0.0)
                            lo = mid;
                        else
                            hi = mid;
                    }
                    max_rt = lo;
                    break;
                }
                prev_t = t;
            }
            ray_angle_rad_   = max_rt;
            valid_ray_rd_    = evalFisheyeThetaD(max_rt);
            field_angle_rad_ = std::min(max_rt, kMaxFisheyeAngleRad);
            field_rn_        = std::tan(field_angle_rad_);
            valid_rd_        = evalFisheyeThetaD(field_angle_rad_);
            return;
        }

        // Standard: scan r * radial(r) in 0.001 steps up to kMaxStandardRn for monotonicity.
        const auto      &d     = cfg_.standard_dist;
        constexpr double kStep = 0.001;
        double           prev_r  = 0.0;
        double           prev_rd = 0.0;
        double           max_r   = kMaxStandardRn;
        double           max_rd  = 0.0;
        for (double r = kStep; r <= kMaxStandardRn + 1e-12; r += kStep)
        {
            const double r2  = r * r;
            const double r4  = r2 * r2;
            const double r6  = r4 * r2;
            const double den = 1.0 + d[5] * r2 + d[6] * r4 + d[7] * r6;
            if (!std::isfinite(den) || den <= 1e-6)
            {
                max_r  = prev_r;
                max_rd = prev_rd;
                break;
            }
            const double rd = r * (1.0 + d[0] * r2 + d[1] * r4 + d[4] * r6) / den;
            if (!std::isfinite(rd) || rd <= prev_rd)
            {
                max_r  = prev_r;
                max_rd = prev_rd;
                break;
            }
            prev_r  = r;
            prev_rd = rd;
            max_r   = r;
            max_rd  = rd;
        }
        field_rn_        = max_r;
        field_angle_rad_ = std::atan(max_r);
        valid_rd_        = max_rd;
    }

    CameraLensConfig cfg_{};
    double           field_angle_rad_ = 0.0;
    double           field_rn_        = 0.0;
    double           valid_rd_        = 0.0;
    double           ray_angle_rad_   = 0.0;
    double           valid_ray_rd_    = 0.0;
    bool             configured_      = false;
};

}  // namespace gazebo_sim
