#pragma once

// Pure C++17, ROS-free and Gazebo-free physical body-disturbance controller for
// BodyDisturbancePlugin:
//   1. Open-loop C1 raised-cosine force/torque shove (`shove fx fy tz dur [body|world]`).
//   2. Closed-loop physical force/torque displacement shove (`shove_disp dx dy dyaw_deg dur [body|world]`)
//      driving rigid-body translation/yaw via DART wrenches while drive wheels remain locked/0,
//      so native Gazebo IMU accelerometer and gyro measure the genuine physical push.
//   3. Closed-loop physical body lean without horizontal travel (`lean roll_deg pitch_deg hold_s [ramp_s]`)
//      tilting base_link cleanly around the ground contact edge while pinning (x, y) to its start pose,
//      so native Gazebo IMU accelerometer and gyro measure both the lean rate and tilted gravity vector.
//
// Provenance: ASSUMED physical disturbance envelope (no real push or lean sensor recording exists yet;
// bounded to safe non-tipping physical limits until real recordings calibrate exact magnitudes).

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

namespace gazebo_sim
{

enum class BodyDisturbanceKind : uint8_t
{
    None      = 0,
    Shove     = 1,
    ShoveDisp = 2,
    Lean      = 3,
};

struct BodyDisturbanceCommand
{
    BodyDisturbanceKind kind = BodyDisturbanceKind::None;
    bool                body_frame = true;  ///< For Shove / ShoveDisp: true=robot body frame, false=world frame

    // Shove (open-loop peak force/torque, raised-cosine over duration_s)
    double fx_n  = 0.0;
    double fy_n  = 0.0;
    double tz_nm = 0.0;

    // ShoveDisp (closed-loop physical displacement/yaw over duration_s)
    double dx_m     = 0.0;
    double dy_m     = 0.0;
    double dyaw_rad = 0.0;

    // Lean (closed-loop roll/pitch tilt without travel: ramp_s up + hold_s + ramp_s down)
    double roll_rad  = 0.0;
    double pitch_rad = 0.0;
    double ramp_s    = 0.5;

    // Shared duration: pulse duration for Shove / ShoveDisp; hold duration for Lean
    double duration_s = 0.0;
};

struct BodyDisturbancePoseState
{
    double x_m   = 0.0;
    double y_m   = 0.0;
    double z_m   = 0.0;
    double roll  = 0.0;  ///< Intrinsic ZYX roll [rad]
    double pitch = 0.0;  ///< Intrinsic ZYX pitch [rad]
    double yaw   = 0.0;  ///< Intrinsic ZYX yaw [rad]
    double vx_w  = 0.0;  ///< World linear velocity X [m/s]
    double vy_w  = 0.0;  ///< World linear velocity Y [m/s]
    double vz_w  = 0.0;  ///< World linear velocity Z [m/s]
    double wx_w  = 0.0;  ///< World angular velocity X [rad/s]
    double wy_w  = 0.0;  ///< World angular velocity Y [rad/s]
    double wz_w  = 0.0;  ///< World angular velocity Z [rad/s]
};

struct BodyDisturbanceInertia
{
    double mass_kg = 25.0;
    double ixx     = 0.5;
    double iyy     = 1.2;
    double izz     = 1.6;
};

struct BodyDisturbanceWrench
{
    bool   active           = false;
    double fx_w             = 0.0;
    double fy_w             = 0.0;
    double fz_w             = 0.0;
    double tx_w             = 0.0;
    double ty_w             = 0.0;
    double tz_w             = 0.0;
    double app_offset_z_m   = 0.02;  ///< Link-frame Z application height for horizontal force (avoids pitch coupling)
};

inline double wrapAngleRad(double a) noexcept
{
    constexpr double kPi    = 3.14159265358979323846;
    constexpr double kTwoPi = 6.28318530717958647692;
    double           r      = std::fmod(a + kPi, kTwoPi);
    if (r < 0.0) r += kTwoPi;
    return r - kPi;
}

// Smooth C2 minimum-jerk scalar profile s(u) on u in [0, 1] with zero vel & accel at endpoints.
inline void evalMinJerkProfile(double t_s, double T_s, double &s, double &ds_dt, double &d2s_dt2) noexcept
{
    if (T_s <= 1e-6 || t_s <= 0.0)
    {
        s = (t_s >= T_s && T_s > 0.0) ? 1.0 : 0.0;
        ds_dt = d2s_dt2 = 0.0;
        return;
    }
    if (t_s >= T_s)
    {
        s       = 1.0;
        ds_dt   = 0.0;
        d2s_dt2 = 0.0;
        return;
    }
    const double u  = t_s / T_s;
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double om = 1.0 - u;
    s               = u3 * (10.0 - 15.0 * u + 6.0 * u2);
    ds_dt           = (30.0 * u2 * om * om) / T_s;
    d2s_dt2         = (60.0 * u * om * (1.0 - 2.0 * u)) / (T_s * T_s);
}

inline bool parseBodyDisturbanceCommand(const std::string &payload,
                                        BodyDisturbanceCommand &out,
                                        std::string &why)
{
    out = BodyDisturbanceCommand{};
    why.clear();
    std::istringstream       iss(payload);
    std::vector<std::string> toks;
    std::string              tok;
    while (iss >> tok) toks.push_back(tok);
    if (toks.empty())
    {
        why = "empty disturbance payload";
        return false;
    }
    std::string verb = toks[0];
    std::transform(verb.begin(), verb.end(), verb.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    auto parseFinite = [&](const std::string &s, double &val) -> bool {
        try
        {
            std::size_t idx = 0;
            val             = std::stod(s, &idx);
            return idx == s.size() && std::isfinite(val);
        }
        catch (...)
        {
            return false;
        }
    };
    auto parseFrame = [&](const std::string &s, bool &body_frame) -> bool {
        std::string f = s;
        std::transform(f.begin(), f.end(), f.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (f == "body")
        {
            body_frame = true;
            return true;
        }
        if (f == "world")
        {
            body_frame = false;
            return true;
        }
        return false;
    };

    if (verb == "clear" || verb == "stop" || verb == "cancel")
    {
        out.kind = BodyDisturbanceKind::None;
        return true;
    }
    if (verb == "shove")
    {
        if (toks.size() < 5 || toks.size() > 6)
        {
            why = "usage: shove <fx_n> <fy_n> <tz_nm> <duration_s> [body|world]";
            return false;
        }
        if (!parseFinite(toks[1], out.fx_n) || !parseFinite(toks[2], out.fy_n) ||
            !parseFinite(toks[3], out.tz_nm) || !parseFinite(toks[4], out.duration_s))
        {
            why = "non-finite numeric argument in shove";
            return false;
        }
        if (toks.size() == 6 && !parseFrame(toks[5], out.body_frame))
        {
            why = "invalid frame '" + toks[5] + "' (expected body|world)";
            return false;
        }
        if (out.duration_s < 0.05 || out.duration_s > 10.0)
        {
            why = "shove duration_s must be in [0.05, 10.0]";
            return false;
        }
        if (std::abs(out.fx_n) > 8000.0 || std::abs(out.fy_n) > 8000.0 || std::abs(out.tz_nm) > 4000.0)
        {
            why = "shove wrench exceeds safe envelope (|F|<=8000 N, |T|<=4000 Nm)";
            return false;
        }
        out.kind = BodyDisturbanceKind::Shove;
        return true;
    }
    if (verb == "shove_disp")
    {
        if (toks.size() < 5 || toks.size() > 6)
        {
            why = "usage: shove_disp <dx_m> <dy_m> <dyaw_deg> <duration_s> [body|world]";
            return false;
        }
        double dyaw_deg = 0.0;
        if (!parseFinite(toks[1], out.dx_m) || !parseFinite(toks[2], out.dy_m) ||
            !parseFinite(toks[3], dyaw_deg) || !parseFinite(toks[4], out.duration_s))
        {
            why = "non-finite numeric argument in shove_disp";
            return false;
        }
        if (toks.size() == 6 && !parseFrame(toks[5], out.body_frame))
        {
            why = "invalid frame '" + toks[5] + "' (expected body|world)";
            return false;
        }
        if (out.duration_s < 0.2 || out.duration_s > 5.0)
        {
            why = "shove_disp duration_s must be in [0.2, 5.0]";
            return false;
        }
        if (std::abs(out.dx_m) > 2.0 || std::abs(out.dy_m) > 2.0 || std::abs(dyaw_deg) > 90.0)
        {
            why = "shove_disp exceeds safe envelope (|dx|,|dy|<=2.0 m, |dyaw|<=90 deg)";
            return false;
        }
        constexpr double kDeg2Rad = 0.017453292519943295;
        out.dyaw_rad              = dyaw_deg * kDeg2Rad;
        out.kind                  = BodyDisturbanceKind::ShoveDisp;
        return true;
    }
    if (verb == "lean")
    {
        if (toks.size() < 4 || toks.size() > 5)
        {
            why = "usage: lean <roll_deg> <pitch_deg> <hold_s> [ramp_s]";
            return false;
        }
        double roll_deg  = 0.0;
        double pitch_deg = 0.0;
        if (!parseFinite(toks[1], roll_deg) || !parseFinite(toks[2], pitch_deg) ||
            !parseFinite(toks[3], out.duration_s))
        {
            why = "non-finite numeric argument in lean";
            return false;
        }
        out.ramp_s = 0.5;
        if (toks.size() == 5 && !parseFinite(toks[4], out.ramp_s))
        {
            why = "non-finite ramp_s in lean";
            return false;
        }
        if (std::abs(roll_deg) > 15.0 || std::abs(pitch_deg) > 15.0)
        {
            why = "lean angle exceeds safe non-tipping envelope (|roll|,|pitch|<=15 deg)";
            return false;
        }
        if (out.duration_s < 0.05 || out.duration_s > 30.0 || out.ramp_s < 0.1 || out.ramp_s > 5.0)
        {
            why = "lean hold_s must be in [0.05, 30.0] and ramp_s in [0.1, 5.0]";
            return false;
        }
        constexpr double kDeg2Rad = 0.017453292519943295;
        out.roll_rad              = roll_deg * kDeg2Rad;
        out.pitch_rad             = pitch_deg * kDeg2Rad;
        out.kind                  = BodyDisturbanceKind::Lean;
        return true;
    }

    why = "unknown disturbance verb '" + toks[0] + "' (expected shove|shove_disp|lean|clear)";
    return false;
}

class BodyDisturbanceController
{
public:
    void reset() noexcept
    {
        active_      = false;
        cmd_         = BodyDisturbanceCommand{};
        start_sim_s_ = 0.0;
        latched_     = false;
        x0_ = y0_ = yaw0_ = 0.0;
        dx_w_ = dy_w_ = 0.0;
        int_ex_ = int_ey_ = int_eyaw_ = 0.0;
        int_eroll_ = int_epitch_ = 0.0;
    }

    void start(const BodyDisturbanceCommand &cmd) noexcept
    {
        reset();
        if (cmd.kind == BodyDisturbanceKind::None) return;
        cmd_    = cmd;
        active_ = true;
    }

    bool active() const noexcept { return active_; }
    BodyDisturbanceKind activeKind() const noexcept { return active_ ? cmd_.kind : BodyDisturbanceKind::None; }

    BodyDisturbanceWrench step(double sim_s,
                               double dt_s,
                               const BodyDisturbanceInertia &inertia,
                               const BodyDisturbancePoseState &pose) noexcept
    {
        BodyDisturbanceWrench out{};
        if (!active_ || !std::isfinite(sim_s) || !std::isfinite(dt_s) || dt_s <= 0.0)
        {
            return out;
        }
        if (!latched_)
        {
            start_sim_s_ = sim_s;
            x0_          = pose.x_m;
            y0_          = pose.y_m;
            yaw0_        = pose.yaw;
            const double c0 = std::cos(yaw0_);
            const double s0 = std::sin(yaw0_);
            if (cmd_.body_frame)
            {
                dx_w_ = c0 * cmd_.dx_m - s0 * cmd_.dy_m;
                dy_w_ = s0 * cmd_.dx_m + c0 * cmd_.dy_m;
            }
            else
            {
                dx_w_ = cmd_.dx_m;
                dy_w_ = cmd_.dy_m;
            }
            latched_ = true;
        }

        const double t_rel = sim_s - start_sim_s_;
        if (t_rel < 0.0)
        {
            reset();
            return out;
        }

        const double mass = std::clamp(std::isfinite(inertia.mass_kg) ? inertia.mass_kg : 25.0, 1.0, 2000.0);
        const double ixx  = std::clamp(std::isfinite(inertia.ixx) ? inertia.ixx : 0.5, 0.02, 500.0);
        const double iyy  = std::clamp(std::isfinite(inertia.iyy) ? inertia.iyy : 1.2, 0.02, 500.0);
        const double izz  = std::clamp(std::isfinite(inertia.izz) ? inertia.izz : 1.6, 0.02, 500.0);
        const double f_cap  = 12.0 * mass * 9.81;
        const double tz_cap = 12.0 * izz * 20.0 + 3.0 * mass * 9.81 * 0.35;
        const double trp_cap = 4.0 * mass * 9.81 * 0.65;

        if (cmd_.kind == BodyDisturbanceKind::Shove)
        {
            if (t_rel >= cmd_.duration_s)
            {
                reset();
                return out;
            }
            constexpr double kTwoPi = 6.28318530717958647692;
            const double     w      = 0.5 * (1.0 - std::cos(kTwoPi * (t_rel / cmd_.duration_s)));
            const double     fx_in  = w * cmd_.fx_n;
            const double     fy_in  = w * cmd_.fy_n;
            if (cmd_.body_frame)
            {
                const double cy = std::cos(pose.yaw);
                const double sy = std::sin(pose.yaw);
                out.fx_w        = std::clamp(cy * fx_in - sy * fy_in, -f_cap, f_cap);
                out.fy_w        = std::clamp(sy * fx_in + cy * fy_in, -f_cap, f_cap);
            }
            else
            {
                out.fx_w = std::clamp(fx_in, -f_cap, f_cap);
                out.fy_w = std::clamp(fy_in, -f_cap, f_cap);
            }
            out.tz_w   = std::clamp(w * cmd_.tz_nm, -tz_cap, tz_cap);
            out.active = true;
            return out;
        }

        if (cmd_.kind == BodyDisturbanceKind::ShoveDisp)
        {
            constexpr double kSettleS = 0.15;
            const double     T        = cmd_.duration_s;
            if (t_rel >= T + kSettleS)
            {
                reset();
                return out;
            }
            double s = 1.0, ds = 0.0, d2s = 0.0;
            if (t_rel < T) evalMinJerkProfile(t_rel, T, s, ds, d2s);

            const double x_ref   = x0_ + s * dx_w_;
            const double y_ref   = y0_ + s * dy_w_;
            const double vx_ref  = ds * dx_w_;
            const double vy_ref  = ds * dy_w_;
            const double ax_ref  = d2s * dx_w_;
            const double ay_ref  = d2s * dy_w_;

            const double yaw_ref = wrapAngleRad(yaw0_ + s * cmd_.dyaw_rad);
            const double wz_ref  = ds * cmd_.dyaw_rad;
            const double az_ref  = d2s * cmd_.dyaw_rad;

            const double ex   = x_ref - pose.x_m;
            const double ey   = y_ref - pose.y_m;
            const double eyaw = wrapAngleRad(yaw_ref - pose.yaw);

            // Critically damped PD + bounded integral trim to overcome tire sliding friction cleanly.
            constexpr double kWn   = 18.0;
            constexpr double kZeta = 0.95;
            const double     kp_p  = mass * kWn * kWn;
            const double     kd_v  = 2.0 * kZeta * mass * kWn;
            const double     ki_p  = kp_p * 5.0;
            const double     i_lim = (3.5 * mass * 9.81) / std::max(1.0, ki_p);
            int_ex_                = std::clamp(int_ex_ + ex * dt_s, -i_lim, i_lim);
            int_ey_                = std::clamp(int_ey_ + ey * dt_s, -i_lim, i_lim);

            const double kp_yaw = std::max(60.0, izz * kWn * kWn);
            const double kd_yaw = 2.0 * kZeta * std::sqrt(kp_yaw * izz);
            const double ki_yaw = kp_yaw * 4.0;
            const double iy_lim = (0.5 * tz_cap) / std::max(1.0, ki_yaw);
            int_eyaw_           = std::clamp(int_eyaw_ + eyaw * dt_s, -iy_lim, iy_lim);

            // Smooth fade-out during post-trajectory settle so release is C0 smooth.
            const double fade = (t_rel <= T) ? 1.0 : std::clamp(1.0 - (t_rel - T) / kSettleS, 0.0, 1.0);
            out.fx_w          = fade * std::clamp(mass * ax_ref + kp_p * ex + ki_p * int_ex_ + kd_v * (vx_ref - pose.vx_w), -f_cap, f_cap);
            out.fy_w          = fade * std::clamp(mass * ay_ref + kp_p * ey + ki_p * int_ey_ + kd_v * (vy_ref - pose.vy_w), -f_cap, f_cap);
            out.tz_w          = fade * std::clamp(izz * az_ref + kp_yaw * eyaw + ki_yaw * int_eyaw_ + kd_yaw * (wz_ref - pose.wz_w), -tz_cap, tz_cap);
            out.active        = true;
            return out;
        }

        if (cmd_.kind == BodyDisturbanceKind::Lean)
        {
            constexpr double kSettleS = 0.15;
            const double     Tr       = cmd_.ramp_s;
            const double     Th       = cmd_.duration_s;
            const double     Ttotal   = Tr + Th + Tr;
            if (t_rel >= Ttotal + kSettleS)
            {
                reset();
                return out;
            }
            double s = 0.0, ds = 0.0, d2s = 0.0;
            if (t_rel < Tr)
            {
                evalMinJerkProfile(t_rel, Tr, s, ds, d2s);
            }
            else if (t_rel < Tr + Th)
            {
                s = 1.0;
            }
            else if (t_rel < Ttotal)
            {
                double s_dn = 0.0, ds_dn = 0.0, d2s_dn = 0.0;
                evalMinJerkProfile(t_rel - (Tr + Th), Tr, s_dn, ds_dn, d2s_dn);
                s   = 1.0 - s_dn;
                ds  = -ds_dn;
                d2s = -d2s_dn;
            }
            const double fade = (t_rel <= Ttotal) ? 1.0 : std::clamp(1.0 - (t_rel - Ttotal) / kSettleS, 0.0, 1.0);

            const double roll_ref    = s * cmd_.roll_rad;
            const double roll_dot    = ds * cmd_.roll_rad;
            const double roll_ddot   = d2s * cmd_.roll_rad;
            const double pitch_ref   = s * cmd_.pitch_rad;
            const double pitch_dot   = ds * cmd_.pitch_rad;
            const double pitch_ddot  = d2s * cmd_.pitch_rad;

            // Rotate world angular velocity into yaw-aligned body frame (small roll/pitch <= 15 deg).
            const double cy   = std::cos(pose.yaw);
            const double sy   = std::sin(pose.yaw);
            const double wx_b = cy * pose.wx_w + sy * pose.wy_w;
            const double wy_b = -sy * pose.wx_w + cy * pose.wy_w;

            const double e_roll  = roll_ref - pose.roll;
            const double e_pitch = pitch_ref - pose.pitch;
            const double kp_r    = std::max(160.0, 220.0 * ixx + 14.0 * mass);
            const double kp_p    = std::max(160.0, 220.0 * iyy + 14.0 * mass);
            const double kd_r    = 2.0 * 0.95 * std::sqrt(kp_r * std::max(0.25, ixx));
            const double kd_p    = 2.0 * 0.95 * std::sqrt(kp_p * std::max(0.25, iyy));
            const double ki_r    = 3.0 * kp_r;
            const double ki_p    = 3.0 * kp_p;
            const double ir_lim  = (0.85 * trp_cap) / std::max(1.0, ki_r);
            const double ip_lim  = (0.85 * trp_cap) / std::max(1.0, ki_p);
            int_eroll_           = std::clamp(int_eroll_ + e_roll * dt_s, -ir_lim, ir_lim);
            int_epitch_          = std::clamp(int_epitch_ + e_pitch * dt_s, -ip_lim, ip_lim);

            const double tx_b = std::clamp(ixx * roll_ddot + kp_r * e_roll + ki_r * int_eroll_ + kd_r * (roll_dot - wx_b),
                                           -trp_cap, trp_cap);
            const double ty_b = std::clamp(iyy * pitch_ddot + kp_p * e_pitch + ki_p * int_epitch_ + kd_p * (pitch_dot - wy_b),
                                           -trp_cap, trp_cap);

            // Rotate body roll/pitch torque back to world frame + softly hold yaw and horizontal (x, y) fixed.
            out.tx_w = fade * (cy * tx_b - sy * ty_b);
            out.ty_w = fade * (sy * tx_b + cy * ty_b);
            const double eyaw   = wrapAngleRad(yaw0_ - pose.yaw);
            const double kp_yaw = std::max(40.0, 120.0 * izz);
            const double kd_yaw = 2.0 * 0.9 * std::sqrt(kp_yaw * izz);
            out.tz_w            = fade * std::clamp(kp_yaw * eyaw - kd_yaw * pose.wz_w, -tz_cap, tz_cap);

            const double kp_xy = mass * 49.0;
            const double kd_xy = 2.0 * 1.0 * mass * 7.0;
            out.fx_w           = fade * std::clamp(kp_xy * (x0_ - pose.x_m) - kd_xy * pose.vx_w, -f_cap, f_cap);
            out.fy_w           = fade * std::clamp(kp_xy * (y0_ - pose.y_m) - kd_xy * pose.vy_w, -f_cap, f_cap);
            out.active         = true;
            return out;
        }

        return out;
    }

private:
    bool                   active_      = false;
    BodyDisturbanceCommand cmd_{};
    double                 start_sim_s_ = 0.0;
    bool                   latched_     = false;
    double                 x0_          = 0.0;
    double                 y0_          = 0.0;
    double                 yaw0_        = 0.0;
    double                 dx_w_        = 0.0;
    double                 dy_w_        = 0.0;
    double                 int_ex_      = 0.0;
    double                 int_ey_      = 0.0;
    double                 int_eyaw_    = 0.0;
    double                 int_eroll_   = 0.0;
    double                 int_epitch_  = 0.0;
};

}  // namespace gazebo_sim
