#pragma once

// Analytic kinematic self-collision guard for simulated manipulators (arm_amr 6-DOF,
// OpenMANIPULATOR-X on TB3 Burger / Waffle Pi, SO-ARM101 on TB3 Waffle Pi).
// Pure C++17, ROS-free and Gazebo-free. Follows coordinate-convention.md strictly.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace gazebo_sim
{

enum class ArmCollisionProfile
{
    None = 0,
    ArmAmr6Dof,
    OpenManipXOnBurger,
    OpenManipXOnWafflePi,
    SoArm101OnWafflePi,
    SoArm101OnWafflePiTim571,
};

struct ArmSelfCollisionResult
{
    bool        collision       = false;
    double      min_clearance_m = std::numeric_limits<double>::infinity();
    std::string link_a;
    std::string link_b;
};

namespace arm_col_detail
{

struct Vec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Vec3 operator+(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3 &a, const Vec3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(const Vec3 &a, double s) { return {a.x * s, a.y * s, a.z * s}; }

inline double dotVec3(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double normVec3(const Vec3 &a) { return std::sqrt(dotVec3(a, a)); }

struct Se3
{
    double m[4][4] = {
        {1.0, 0.0, 0.0, 0.0},
        {0.0, 1.0, 0.0, 0.0},
        {0.0, 0.0, 1.0, 0.0},
        {0.0, 0.0, 0.0, 1.0},
    };

    static Se3 fromXyzRpy(double tx, double ty, double tz, double roll, double pitch, double yaw)
    {
        const double cr = std::cos(roll), sr = std::sin(roll);
        const double cp = std::cos(pitch), sp = std::sin(pitch);
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        Se3          a_T_b{};
        a_T_b.m[0][0] = cy * cp;
        a_T_b.m[0][1] = cy * sp * sr - sy * cr;
        a_T_b.m[0][2] = cy * sp * cr + sy * sr;
        a_T_b.m[0][3] = tx;
        a_T_b.m[1][0] = sy * cp;
        a_T_b.m[1][1] = sy * sp * sr + cy * cr;
        a_T_b.m[1][2] = sy * sp * cr - cy * sr;
        a_T_b.m[1][3] = ty;
        a_T_b.m[2][0] = -sp;
        a_T_b.m[2][1] = cp * sr;
        a_T_b.m[2][2] = cp * cr;
        a_T_b.m[2][3] = tz;
        return a_T_b;
    }

    static Se3 rotY(double angle_rad)
    {
        const double c = std::cos(angle_rad);
        const double s = std::sin(angle_rad);
        Se3          a_T_b{};
        a_T_b.m[0][0] = c;
        a_T_b.m[0][2] = s;
        a_T_b.m[2][0] = -s;
        a_T_b.m[2][2] = c;
        return a_T_b;
    }

    static Se3 rotZ(double angle_rad)
    {
        const double c = std::cos(angle_rad);
        const double s = std::sin(angle_rad);
        Se3          a_T_b{};
        a_T_b.m[0][0] = c;
        a_T_b.m[0][1] = -s;
        a_T_b.m[1][0] = s;
        a_T_b.m[1][1] = c;
        return a_T_b;
    }

    Se3 operator*(const Se3 &b_T_c) const
    {
        Se3 a_T_c{};
        for (int i = 0; i < 4; ++i)
        {
            for (int j = 0; j < 4; ++j)
            {
                double acc = 0.0;
                for (int k = 0; k < 4; ++k) acc += m[i][k] * b_T_c.m[k][j];
                a_T_c.m[i][j] = acc;
            }
        }
        return a_T_c;
    }

    Vec3 transformPoint(const Vec3 &b_pt) const
    {
        return {
            m[0][0] * b_pt.x + m[0][1] * b_pt.y + m[0][2] * b_pt.z + m[0][3],
            m[1][0] * b_pt.x + m[1][1] * b_pt.y + m[1][2] * b_pt.z + m[1][3],
            m[2][0] * b_pt.x + m[2][1] * b_pt.y + m[2][2] * b_pt.z + m[2][3],
        };
    }
};

struct BaseAabb
{
    const char *name;
    Vec3        base_pt_min;
    Vec3        base_pt_max;
};

struct BaseCapsule
{
    const char *name;
    int         chain_index;  // Sequential link index along kinematic chain (adjacent indices skipped)
    Vec3        base_pt_start;
    Vec3        base_pt_end;
    double      radius_m;
};

struct BaseVerticalCylinder
{
    const char *name;
    double      base_x_m;
    double      base_y_m;
    double      base_z_min_m;
    double      base_z_max_m;
    double      radius_m;
};

// Shortest Euclidean distance between two 3D line segments [base_pt_a0, base_pt_a1] and [base_pt_b0, base_pt_b1].
inline double segmentToSegmentDist(const Vec3 &base_pt_a0, const Vec3 &base_pt_a1, const Vec3 &base_pt_b0,
                                   const Vec3 &base_pt_b1)
{
    const Vec3   base_vec_u = base_pt_a1 - base_pt_a0;
    const Vec3   base_vec_v = base_pt_b1 - base_pt_b0;
    const Vec3   base_vec_w = base_pt_a0 - base_pt_b0;
    const double a          = dotVec3(base_vec_u, base_vec_u);
    const double b          = dotVec3(base_vec_u, base_vec_v);
    const double c          = dotVec3(base_vec_v, base_vec_v);
    const double d          = dotVec3(base_vec_u, base_vec_w);
    const double e          = dotVec3(base_vec_v, base_vec_w);
    const double denom      = a * c - b * b;

    double s_n = 0.0, s_d = denom;
    double t_n = 0.0, t_d = denom;
    constexpr double kEps = 1e-12;

    if (denom < kEps)
    {
        s_n = 0.0;
        s_d = 1.0;
        t_n = e;
        t_d = c;
    }
    else
    {
        s_n = (b * e - c * d);
        t_n = (a * e - b * d);
        if (s_n < 0.0)
        {
            s_n = 0.0;
            t_n = e;
            t_d = c;
        }
        else if (s_n > s_d)
        {
            s_n = s_d;
            t_n = e + b;
            t_d = c;
        }
    }

    if (t_n < 0.0)
    {
        t_n = 0.0;
        if (-d < 0.0)
            s_n = 0.0;
        else if (-d > a)
            s_n = s_d;
        else
        {
            s_n = -d;
            s_d = a;
        }
    }
    else if (t_n > t_d)
    {
        t_n = t_d;
        if ((-d + b) < 0.0)
            s_n = 0.0;
        else if ((-d + b) > a)
            s_n = s_d;
        else
        {
            s_n = (-d + b);
            s_d = a;
        }
    }

    const double sc         = (std::abs(s_n) < kEps || s_d < kEps) ? 0.0 : (s_n / s_d);
    const double tc         = (std::abs(t_n) < kEps || t_d < kEps) ? 0.0 : (t_n / t_d);
    const Vec3   base_vec_d = base_vec_w + (base_vec_u * sc) - (base_vec_v * tc);
    return normVec3(base_vec_d);
}

inline double pointToAabbDist(const Vec3 &base_pt, const BaseAabb &box)
{
    const double dx = std::max({box.base_pt_min.x - base_pt.x, 0.0, base_pt.x - box.base_pt_max.x});
    const double dy = std::max({box.base_pt_min.y - base_pt.y, 0.0, base_pt.y - box.base_pt_max.y});
    const double dz = std::max({box.base_pt_min.z - base_pt.z, 0.0, base_pt.z - box.base_pt_max.z});
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// Convex-function distance from segment [base_pt_s0, base_pt_s1] to AABB using golden-section minimization.
inline double segmentToAabbDist(const Vec3 &base_pt_s0, const Vec3 &base_pt_s1, const BaseAabb &box)
{
    const Vec3 base_vec_dir = base_pt_s1 - base_pt_s0;
    auto       eval         = [&](double u) { return pointToAabbDist(base_pt_s0 + base_vec_dir * u, box); };

    double lo = 0.0;
    double hi = 1.0;
    // Also check exact endpoints plus 8 uniform samples to seed bracket tightly for flat AABB faces.
    double best_d = std::min(eval(0.0), eval(1.0));
    int    best_k = (eval(0.0) <= eval(1.0)) ? 0 : 8;
    for (int k = 1; k < 8; ++k)
    {
        const double d = eval(static_cast<double>(k) / 8.0);
        if (d < best_d)
        {
            best_d = d;
            best_k = k;
        }
    }
    lo = std::max(0.0, static_cast<double>(best_k - 1) / 8.0);
    hi = std::min(1.0, static_cast<double>(best_k + 1) / 8.0);

    constexpr double kInvPhi = 0.6180339887498949;
    double           c       = hi - kInvPhi * (hi - lo);
    double           d       = lo + kInvPhi * (hi - lo);
    double           fc      = eval(c);
    double           fd      = eval(d);
    for (int iter = 0; iter < 24; ++iter)
    {
        if (fc < fd)
        {
            hi = d;
            d  = c;
            fd = fc;
            c  = hi - kInvPhi * (hi - lo);
            fc = eval(c);
        }
        else
        {
            lo = c;
            c  = d;
            fc = fd;
            d  = lo + kInvPhi * (hi - lo);
            fd = eval(d);
        }
    }
    return std::min({best_d, fc, fd});
}

inline double pointToVerticalCylinderDist(const Vec3 &base_pt, const BaseVerticalCylinder &cyl)
{
    const double dx   = base_pt.x - cyl.base_x_m;
    const double dy   = base_pt.y - cyl.base_y_m;
    const double d_r  = std::max(0.0, std::sqrt(dx * dx + dy * dy) - cyl.radius_m);
    const double d_z  = std::max({cyl.base_z_min_m - base_pt.z, 0.0, base_pt.z - cyl.base_z_max_m});
    return std::sqrt(d_r * d_r + d_z * d_z);
}

inline double segmentToVerticalCylinderDist(const Vec3 &base_pt_s0, const Vec3 &base_pt_s1,
                                            const BaseVerticalCylinder &cyl)
{
    const Vec3 base_vec_dir = base_pt_s1 - base_pt_s0;
    auto       eval         = [&](double u) { return pointToVerticalCylinderDist(base_pt_s0 + base_vec_dir * u, cyl); };

    double best_d = std::min(eval(0.0), eval(1.0));
    int    best_k = (eval(0.0) <= eval(1.0)) ? 0 : 8;
    for (int k = 1; k < 8; ++k)
    {
        const double d = eval(static_cast<double>(k) / 8.0);
        if (d < best_d)
        {
            best_d = d;
            best_k = k;
        }
    }
    double lo = std::max(0.0, static_cast<double>(best_k - 1) / 8.0);
    double hi = std::min(1.0, static_cast<double>(best_k + 1) / 8.0);

    constexpr double kInvPhi = 0.6180339887498949;
    double           c       = hi - kInvPhi * (hi - lo);
    double           d       = lo + kInvPhi * (hi - lo);
    double           fc      = eval(c);
    double           fd      = eval(d);
    for (int iter = 0; iter < 24; ++iter)
    {
        if (fc < fd)
        {
            hi = d;
            d  = c;
            fd = fc;
            c  = hi - kInvPhi * (hi - lo);
            fc = eval(c);
        }
        else
        {
            lo = c;
            c  = d;
            fc = fd;
            d  = lo + kInvPhi * (hi - lo);
            fd = eval(d);
        }
    }
    return std::min({best_d, fc, fd});
}

inline ArmSelfCollisionResult evaluateScene(const std::vector<BaseCapsule>          &arm_capsules,
                                            const std::vector<BaseAabb>             &static_aabbs,
                                            const std::vector<BaseVerticalCylinder> &static_cylinders, double margin_m)
{
    ArmSelfCollisionResult res{};
    res.min_clearance_m = std::numeric_limits<double>::infinity();

    auto notePair = [&](double clearance_m, const char *name_a, const char *name_b) {
        if (clearance_m < res.min_clearance_m)
        {
            res.min_clearance_m = clearance_m;
            res.link_a          = name_a;
            res.link_b          = name_b;
        }
    };

    for (const auto &cap : arm_capsules)
    {
        for (const auto &box : static_aabbs)
        {
            const double dist = segmentToAabbDist(cap.base_pt_start, cap.base_pt_end, box);
            notePair(dist - cap.radius_m, cap.name, box.name);
        }
        for (const auto &cyl : static_cylinders)
        {
            const double dist = segmentToVerticalCylinderDist(cap.base_pt_start, cap.base_pt_end, cyl);
            notePair(dist - cap.radius_m, cap.name, cyl.name);
        }
    }

    for (std::size_t i = 0; i < arm_capsules.size(); ++i)
    {
        for (std::size_t j = i + 1u; j < arm_capsules.size(); ++j)
        {
            if (std::abs(arm_capsules[i].chain_index - arm_capsules[j].chain_index) <= 1) continue;
            const double dist = segmentToSegmentDist(arm_capsules[i].base_pt_start, arm_capsules[i].base_pt_end,
                                                     arm_capsules[j].base_pt_start, arm_capsules[j].base_pt_end);
            notePair(dist - arm_capsules[i].radius_m - arm_capsules[j].radius_m, arm_capsules[i].name,
                     arm_capsules[j].name);
        }
    }

    res.collision = (res.min_clearance_m < margin_m);
    return res;
}

}  // namespace arm_col_detail

class ArmSelfCollisionGuard
{
public:
    void configure(ArmCollisionProfile profile, double margin_m = 0.002)
    {
        profile_  = profile;
        margin_m_ = std::max(0.0, margin_m);
    }

    void configureByName(const std::string &name, double margin_m = 0.002)
    {
        if (name == "arm" || name == "arm_amr")
            configure(ArmCollisionProfile::ArmAmr6Dof, margin_m);
        else if (name == "tb3_burger_omx")
            configure(ArmCollisionProfile::OpenManipXOnBurger, margin_m);
        else if (name == "openmanip_x" || name == "tb3_pi_omx")
            configure(ArmCollisionProfile::OpenManipXOnWafflePi, margin_m);
        else if (name == "so_arm101" || name == "tb3_pi_so101")
            configure(ArmCollisionProfile::SoArm101OnWafflePi, margin_m);
        else if (name == "tb3_pi_tim571_so101")
            configure(ArmCollisionProfile::SoArm101OnWafflePiTim571, margin_m);
        else
            configure(ArmCollisionProfile::None, margin_m);
    }

    ArmCollisionProfile profile() const { return profile_; }

    bool checkJointPositions(const std::vector<double> &q_rad, ArmSelfCollisionResult &out) const
    {
        out = {};
        if (profile_ == ArmCollisionProfile::None) return true;
        for (double q : q_rad)
        {
            if (!std::isfinite(q))
            {
                out.collision       = true;
                out.min_clearance_m = -std::numeric_limits<double>::infinity();
                out.link_a          = "invalid_joint";
                out.link_b          = "nan";
                return false;
            }
        }
        switch (profile_)
        {
        case ArmCollisionProfile::ArmAmr6Dof:
            return checkArmAmr(q_rad, out);
        case ArmCollisionProfile::OpenManipXOnBurger:
            return checkOmx(q_rad, /*is_burger=*/true, out);
        case ArmCollisionProfile::OpenManipXOnWafflePi:
            return checkOmx(q_rad, /*is_burger=*/false, out);
        case ArmCollisionProfile::SoArm101OnWafflePi:
            return checkSoArm101(q_rad, out);
        case ArmCollisionProfile::SoArm101OnWafflePiTim571:
            return checkSoArm101Tim571(q_rad, out);
        case ArmCollisionProfile::None:
            return true;
        }
        return true;
    }

    bool checkJointPath(const std::vector<double> &q_start_rad, const std::vector<double> &q_target_rad,
                        std::size_t steps, ArmSelfCollisionResult &worst) const
    {
        worst = {};
        if (profile_ == ArmCollisionProfile::None) return true;
        if (q_start_rad.size() != q_target_rad.size() || q_start_rad.empty()) return true;
        const std::size_t   n     = q_start_rad.size();
        const std::size_t   count = std::max<std::size_t>(1u, steps);
        std::vector<double> q_interp(n, 0.0);
        for (std::size_t k = 1u; k <= count; ++k)
        {
            const double alpha = static_cast<double>(k) / static_cast<double>(count);
            for (std::size_t i = 0; i < n; ++i)
                q_interp[i] = q_start_rad[i] + alpha * (q_target_rad[i] - q_start_rad[i]);
            ArmSelfCollisionResult step_res{};
            checkJointPositions(q_interp, step_res);
            if (step_res.min_clearance_m < worst.min_clearance_m) worst = step_res;
            if (step_res.collision) return false;
        }
        return !worst.collision;
    }

private:
    bool checkArmAmr(const std::vector<double> &q_rad, ArmSelfCollisionResult &out) const
    {
        using namespace arm_col_detail;
        if (q_rad.size() != 6u) return true;
        constexpr double kPi     = 3.141592653590;
        constexpr double kHalfPi = 1.570796326795;

        const Se3 base_T_armbase = Se3::fromXyzRpy(-0.260, 0.0, 0.5245, 0.0, 0.0, kPi);
        const Se3 base_T_link1   = base_T_armbase * Se3::fromXyzRpy(0.0, 0.0, 0.152, 0.0, 0.0, 0.0) * Se3::rotZ(q_rad[0]);
        const Se3 base_T_link2   = base_T_link1 * Se3::fromXyzRpy(0.0, 0.0, 0.0, kHalfPi, 0.0, 0.0) * Se3::rotZ(q_rad[1]);
        const Se3 base_T_link3   = base_T_link2 * Se3::fromXyzRpy(-0.425, 0.0, 0.0, 0.0, 0.0, 0.0) * Se3::rotZ(q_rad[2]);
        const Se3 base_T_link4   = base_T_link3 * Se3::fromXyzRpy(-0.395, 0.0, 0.102, 0.0, 0.0, 0.0) * Se3::rotZ(q_rad[3]);
        const Se3 base_T_link5   = base_T_link4 * Se3::fromXyzRpy(0.0, -0.102, 0.0, kHalfPi, 0.0, 0.0) * Se3::rotZ(q_rad[4]);
        const Se3 base_T_link6   = base_T_link5 * Se3::fromXyzRpy(0.0, 0.100, 0.0, -kHalfPi, 0.0, 0.0) * Se3::rotZ(q_rad[5]);

        // Match arm_amr.urdf.xacro collision primitives: base_link body box + arm_pedestal_link box.
        const std::vector<BaseAabb> static_aabbs = {
            {"base_link", {-0.4075, -0.3065, 0.0415}, {0.4115, 0.3215, 0.2745}},
            {"arm_pedestal_link", {-0.4000, -0.1400, 0.2745}, {-0.1200, 0.1400, 0.5245}},
        };

        // Capsule axes match arm_link2_col..arm_link6_col cylinder centerlines (shortened by radius at ends
        // so capsule end hemispheres match the URDF cylinder extents without over-inflating joint caps).
        const std::vector<BaseCapsule> arm_capsules = {
            {"arm_link2", 2, base_T_link2.transformPoint({-0.045, 0.0, 0.0}),
             base_T_link2.transformPoint({-0.380, 0.0, 0.0}), 0.045},
            {"arm_link3", 3, base_T_link3.transformPoint({-0.040, 0.0, 0.051}),
             base_T_link3.transformPoint({-0.355, 0.0, 0.051}), 0.040},
            {"arm_link4", 4, base_T_link4.transformPoint({0.0, -0.035, 0.0}),
             base_T_link4.transformPoint({0.0, -0.067, 0.0}), 0.035},
            {"arm_link5", 5, base_T_link5.transformPoint({0.0, 0.035, 0.0}),
             base_T_link5.transformPoint({0.0, 0.065, 0.0}), 0.035},
            {"arm_link6", 6, base_T_link6.transformPoint({0.0, 0.0, -0.020}),
             base_T_link6.transformPoint({0.0, 0.0, -0.020}), 0.035},
        };

        out = evaluateScene(arm_capsules, static_aabbs, {}, margin_m_);
        return !out.collision;
    }

    bool checkOmx(const std::vector<double> &q_rad, bool is_burger, ArmSelfCollisionResult &out) const
    {
        using namespace arm_col_detail;
        if (q_rad.size() != 4u) return true;

        const Se3 base_T_link1 = is_burger ? Se3::fromXyzRpy(-0.060, 0.0, 0.105, 0.0, 0.0, 0.0)
                                           : Se3::fromXyzRpy(-0.092, 0.0, 0.101, 0.0, 0.0, 0.0);
        const Se3 base_T_link2 = base_T_link1 * Se3::fromXyzRpy(0.012, 0.0, 0.017, 0.0, 0.0, 0.0) * Se3::rotZ(q_rad[0]);
        const Se3 base_T_link3 = base_T_link2 * Se3::fromXyzRpy(0.0, 0.0, 0.0595, 0.0, 0.0, 0.0) * Se3::rotY(q_rad[1]);
        const Se3 base_T_link4 = base_T_link3 * Se3::fromXyzRpy(0.024, 0.0, 0.128, 0.0, 0.0, 0.0) * Se3::rotY(q_rad[2]);
        const Se3 base_T_link5 = base_T_link4 * Se3::fromXyzRpy(0.124, 0.0, 0.0, 0.0, 0.0, 0.0) * Se3::rotY(q_rad[3]);

        const Vec3 base_t_lidar = is_burger ? Vec3{0.012, 0.0, 0.138} : Vec3{-0.024, 0.0, 0.132};
        std::vector<BaseAabb> static_aabbs =
            is_burger ? std::vector<BaseAabb>{{"base_link", {-0.1010, -0.0745, 0.0052}, {0.0370, 0.0745, 0.1050}}}
                      : std::vector<BaseAabb>{
                            {"base_link", {-0.1970, -0.1395, 0.0052}, {0.0775, 0.1395, 0.1020}},
                            {"base_link", {-0.0515, -0.0355, 0.1020}, {0.0150, 0.0355, 0.1120}},
                            {"base_link", {0.0460, -0.0135, 0.1020}, {0.0775, 0.0135, 0.1040}},
                            {"base_link", {0.0695, -0.0135, 0.1040}, {0.0775, 0.0135, 0.1190}},
                        };
        static_aabbs.push_back(
            {"lidar_0_link", base_t_lidar + Vec3{-0.0330, -0.0345, -0.0302}, base_t_lidar + Vec3{0.0610, 0.0345, -0.0098}});
        static_aabbs.push_back(
            {"lidar_0_link", base_t_lidar + Vec3{-0.0325, -0.0325, -0.0098}, base_t_lidar + Vec3{0.0480, 0.0325, 0.0000}});
        const std::vector<BaseVerticalCylinder> static_cyls = {
            {"lidar_0_link", base_t_lidar.x, base_t_lidar.y, base_t_lidar.z, base_t_lidar.z + 0.0090, 0.0320},
        };

        const std::vector<BaseCapsule> arm_capsules = {
            {"link3", 3, base_T_link3.transformPoint({0.008, 0.0, 0.018}),
             base_T_link3.transformPoint({0.008, 0.0, 0.118}), 0.016},
            {"link4", 4, base_T_link4.transformPoint({0.016, 0.0, 0.0}),
             base_T_link4.transformPoint({0.108, 0.0, 0.0}), 0.016},
            {"link5", 5, base_T_link5.transformPoint({0.022, 0.0, 0.0}),
             base_T_link5.transformPoint({0.088, 0.0, 0.0}), 0.020},
        };

        out = evaluateScene(arm_capsules, static_aabbs, static_cyls, margin_m_);
        return !out.collision;
    }

    bool checkSoArm101(const std::vector<double> &q_rad, ArmSelfCollisionResult &out) const
    {
        using namespace arm_col_detail;
        if (q_rad.size() != 5u) return true;
        constexpr double kPi     = 3.141592653590;
        constexpr double kHalfPi = 1.570796326795;

        const Se3 base_T_armbase  = Se3::fromXyzRpy(-0.165, 0.0, 0.101, 0.0, 0.0, 0.0);
        const Se3 base_T_shoulder = base_T_armbase *
                                    Se3::fromXyzRpy(0.0388353, -8.97657e-9, 0.0624, kPi, 0.0, -kPi) *
                                    Se3::rotZ(q_rad[0]);
        const Se3 base_T_upper = base_T_shoulder *
                                 Se3::fromXyzRpy(-0.0303992, -0.0182778, -0.0542, -kHalfPi, -kHalfPi, 0.0) *
                                 Se3::rotZ(q_rad[1]);
        const Se3 base_T_lower = base_T_upper * Se3::fromXyzRpy(-0.11257, -0.028, 0.0, 0.0, 0.0, kHalfPi) *
                                 Se3::rotZ(q_rad[2]);
        const Se3 base_T_wrist = base_T_lower * Se3::fromXyzRpy(-0.1349, 0.0052, 0.0, 0.0, 0.0, -kHalfPi) *
                                 Se3::rotZ(q_rad[3]);
        const Se3 base_T_gripper = base_T_wrist *
                                   Se3::fromXyzRpy(0.0, -0.0611, 0.0181, kHalfPi, 0.0486795, kPi) *
                                   Se3::rotZ(q_rad[4]);

        const Vec3 base_t_lidar = {-0.024, 0.0, 0.132};
        const std::vector<BaseAabb> static_aabbs = {
            {"base_link", {-0.1970, -0.1395, 0.0052}, {0.0775, 0.1395, 0.1020}},
            {"base_link", {-0.0515, -0.0355, 0.1020}, {0.0150, 0.0355, 0.1120}},
            {"base_link", {0.0460, -0.0135, 0.1020}, {0.0775, 0.0135, 0.1040}},
            {"base_link", {0.0695, -0.0135, 0.1040}, {0.0775, 0.0135, 0.1190}},
            {"lidar_0_link", base_t_lidar + Vec3{-0.0330, -0.0345, -0.0302}, base_t_lidar + Vec3{0.0610, 0.0345, -0.0098}},
            {"lidar_0_link", base_t_lidar + Vec3{-0.0325, -0.0325, -0.0098}, base_t_lidar + Vec3{0.0480, 0.0325, 0.0000}},
        };
        const std::vector<BaseVerticalCylinder> static_cyls = {
            {"lidar_0_link", base_t_lidar.x, base_t_lidar.y, base_t_lidar.z, base_t_lidar.z + 0.0090, 0.0320},
        };

        const std::vector<BaseCapsule> arm_capsules = {
            {"upper_arm_link", 2, base_T_upper.transformPoint({-0.020, -0.005, 0.018}),
             base_T_upper.transformPoint({-0.108, -0.005, 0.018}), 0.018},
            {"lower_arm_link", 3, base_T_lower.transformPoint({-0.022, 0.004, 0.018}),
             base_T_lower.transformPoint({-0.122, 0.004, 0.018}), 0.018},
            {"wrist_link", 4, base_T_wrist.transformPoint({0.0, -0.026, 0.024}),
             base_T_wrist.transformPoint({0.0, -0.046, 0.024}), 0.020},
            {"gripper_link", 5, base_T_gripper.transformPoint({-0.006, 0.0, -0.022}),
             base_T_gripper.transformPoint({-0.012, 0.0, -0.088}), 0.016},
        };

        out = evaluateScene(arm_capsules, static_aabbs, static_cyls, margin_m_);
        return !out.collision;
    }

    bool checkSoArm101Tim571(const std::vector<double> &q_rad, ArmSelfCollisionResult &out) const
    {
        using namespace arm_col_detail;
        if (q_rad.size() != 5u) return true;
        constexpr double kPi     = 3.141592653590;
        constexpr double kHalfPi = 1.570796326795;

        // Matches models/tb3_pi_tim571_so101/tb3_pi_tim571_so101.urdf.xacro measured pedestal & TiM571 mounts.
        const Se3 base_T_armbase  = Se3::fromXyzRpy(-0.144, 0.0, 0.186, 0.0, 0.0, 0.0);
        const Se3 base_T_shoulder = base_T_armbase *
                                    Se3::fromXyzRpy(0.0388353, -8.97657e-9, 0.0624, kPi, 0.0, -kPi) *
                                    Se3::rotZ(q_rad[0]);
        const Se3 base_T_upper = base_T_shoulder *
                                 Se3::fromXyzRpy(-0.0303992, -0.0182778, -0.0542, -kHalfPi, -kHalfPi, 0.0) *
                                 Se3::rotZ(q_rad[1]);
        const Se3 base_T_lower = base_T_upper * Se3::fromXyzRpy(-0.11257, -0.028, 0.0, 0.0, 0.0, kHalfPi) *
                                 Se3::rotZ(q_rad[2]);
        const Se3 base_T_wrist = base_T_lower * Se3::fromXyzRpy(-0.1349, 0.0052, 0.0, 0.0, 0.0, -kHalfPi) *
                                 Se3::rotZ(q_rad[3]);
        const Se3 base_T_gripper = base_T_wrist *
                                   Se3::fromXyzRpy(0.0, -0.0611, 0.0181, kHalfPi, 0.0486795, kPi) *
                                   Se3::rotZ(q_rad[4]);

        const Vec3 base_t_lidar = {0.040, 0.0, 0.1635};
        const std::vector<BaseAabb> static_aabbs = {
            {"base_link", {-0.1970, -0.1395, 0.0052}, {0.0775, 0.1395, 0.1020}},
            {"base_link", {0.0460, -0.0135, 0.1020}, {0.0775, 0.0135, 0.1040}},
            {"base_link", {0.0695, -0.0135, 0.1040}, {0.0775, 0.0135, 0.1190}},
            {"arm_pedestal_link", {-0.1760, -0.0570, 0.1010}, {-0.0820, 0.0570, 0.1860}},
            {"lidar_0_link", base_t_lidar + Vec3{-0.0300, -0.0300, -0.0630}, base_t_lidar + Vec3{0.0300, 0.0300, -0.0190}},
        };
        const std::vector<BaseVerticalCylinder> static_cyls = {
            {"lidar_0_link", base_t_lidar.x, base_t_lidar.y, base_t_lidar.z - 0.0190, base_t_lidar.z + 0.0230, 0.0290},
        };

        const std::vector<BaseCapsule> arm_capsules = {
            {"upper_arm_link", 2, base_T_upper.transformPoint({-0.020, -0.005, 0.018}),
             base_T_upper.transformPoint({-0.108, -0.005, 0.018}), 0.018},
            {"lower_arm_link", 3, base_T_lower.transformPoint({-0.022, 0.004, 0.018}),
             base_T_lower.transformPoint({-0.122, 0.004, 0.018}), 0.018},
            {"wrist_link", 4, base_T_wrist.transformPoint({0.0, -0.026, 0.024}),
             base_T_wrist.transformPoint({0.0, -0.046, 0.024}), 0.020},
            {"gripper_link", 5, base_T_gripper.transformPoint({-0.006, 0.0, -0.022}),
             base_T_gripper.transformPoint({-0.012, 0.0, -0.088}), 0.016},
        };

        out = evaluateScene(arm_capsules, static_aabbs, static_cyls, margin_m_);
        return !out.collision;
    }

    ArmCollisionProfile profile_  = ArmCollisionProfile::None;
    double              margin_m_ = 0.002;
};

}  // namespace gazebo_sim
