#pragma once

// Analytic ray-primitive intersections in primitive-local coordinates for SweptLidarPlugin.

#include <algorithm>
#include <cmath>
#include <utility>

#include <gz/math/Vector3.hh>

namespace gazebo_sim
{

inline bool intersectBox(const gz::math::Vector3d &o, const gz::math::Vector3d &d,
                         const gz::math::Vector3d &h, double t_min, double t_max, double &t_hit)
{
    double       t0    = t_min;
    double       t1    = t_max;
    const double oc[3] = {o.X(), o.Y(), o.Z()};
    const double dc[3] = {d.X(), d.Y(), d.Z()};
    const double hc[3] = {h.X(), h.Y(), h.Z()};
    for (int axis = 0; axis < 3; ++axis)
    {
        if (std::abs(dc[axis]) < 1e-12)
        {
            if (oc[axis] < -hc[axis] || oc[axis] > hc[axis]) return false;
            continue;
        }
        const double inv = 1.0 / dc[axis];
        double       ta  = (-hc[axis] - oc[axis]) * inv;
        double       tb  = (hc[axis] - oc[axis]) * inv;
        if (ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    t_hit = t0;
    return t0 >= t_min && t0 <= t_max;
}

inline bool intersectCylinder(const gz::math::Vector3d &o, const gz::math::Vector3d &d,
                              double r, double half_len, double t_min, double t_max, double &t_hit)
{
    double       best = t_max + 1.0;
    const double a    = d.X() * d.X() + d.Y() * d.Y();
    const double b    = 2.0 * (o.X() * d.X() + o.Y() * d.Y());
    const double c    = o.X() * o.X() + o.Y() * o.Y() - r * r;
    if (a > 1e-12)
    {
        const double disc = b * b - 4.0 * a * c;
        if (disc >= 0.0)
        {
            const double root = std::sqrt(disc);
            for (double t : {(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)})
            {
                if (t >= t_min && t < best)
                {
                    const double z = o.Z() + t * d.Z();
                    if (z >= -half_len && z <= half_len) best = t;
                }
            }
        }
    }
    if (std::abs(d.Z()) > 1e-12)
    {
        for (double z_cap : {-half_len, half_len})
        {
            const double t = (z_cap - o.Z()) / d.Z();
            if (t >= t_min && t < best)
            {
                const double x = o.X() + t * d.X();
                const double y = o.Y() + t * d.Y();
                if (x * x + y * y <= r * r) best = t;
            }
        }
    }
    if (best <= t_max)
    {
        t_hit = best;
        return true;
    }
    return false;
}

inline bool intersectSphere(const gz::math::Vector3d &o, const gz::math::Vector3d &d,
                            double r, double t_min, double t_max, double &t_hit)
{
    const double a    = d.SquaredLength();
    const double b    = 2.0 * o.Dot(d);
    const double c    = o.SquaredLength() - r * r;
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0 || a <= 1e-12) return false;
    const double root = std::sqrt(disc);
    const double t0   = (-b - root) / (2.0 * a);
    const double t1   = (-b + root) / (2.0 * a);
    if (t0 >= t_min && t0 <= t_max)
    {
        t_hit = t0;
        return true;
    }
    if (t1 >= t_min && t1 <= t_max)
    {
        t_hit = t1;
        return true;
    }
    return false;
}

}  // namespace gazebo_sim
