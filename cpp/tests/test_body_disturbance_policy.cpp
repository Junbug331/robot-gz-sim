#include <gazebo_sim_policy/BodyDisturbancePolicy.h>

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
    BodyDisturbanceCommand cmd{};
    std::string            why;

    // 1. Parser accepts valid shove, shove_disp, lean, clear; refuses out-of-envelope/NaN.
    if (!parseBodyDisturbanceCommand("shove 0 320 0 0.8 body", cmd, why) ||
        cmd.kind != BodyDisturbanceKind::Shove || !cmd.body_frame || std::abs(cmd.fy_n - 320.0) > 1e-9)
        return fail("parse valid shove: " + why);

    if (!parseBodyDisturbanceCommand("shove_disp 0.0 0.25 12.0 1.0 body", cmd, why) ||
        cmd.kind != BodyDisturbanceKind::ShoveDisp || std::abs(cmd.dy_m - 0.25) > 1e-9)
        return fail("parse valid shove_disp: " + why);

    if (!parseBodyDisturbanceCommand("lean 5.0 -2.0 2.0 0.5", cmd, why) ||
        cmd.kind != BodyDisturbanceKind::Lean || std::abs(cmd.roll_rad - 5.0 * 0.017453292519943295) > 1e-6)
        return fail("parse valid lean: " + why);

    if (!parseBodyDisturbanceCommand("clear", cmd, why) || cmd.kind != BodyDisturbanceKind::None)
        return fail("parse clear: " + why);

    if (parseBodyDisturbanceCommand("lean 25.0 0 1.0", cmd, why))
        return fail("must refuse lean > 15 deg");
    if (parseBodyDisturbanceCommand("shove_disp 5.0 0 0 1.0", cmd, why))
        return fail("must refuse shove_disp > 2.0 m");
    if (parseBodyDisturbanceCommand("shove nan 0 0 1.0", cmd, why))
        return fail("must refuse NaN");
    if (parseBodyDisturbanceCommand("bogus 1 2 3", cmd, why))
        return fail("must refuse unknown verb");

    // 2. Open-loop shove raised-cosine profile peaks at t = T/2 and ends cleanly at t = T.
    BodyDisturbanceController ctrl;
    parseBodyDisturbanceCommand("shove 0 300 40 1.0 world", cmd, why);
    ctrl.start(cmd);
    BodyDisturbanceInertia   iner{25.0, 0.425, 1.175, 1.594};
    BodyDisturbancePoseState ps{};
    auto w0   = ctrl.step(10.0, 0.001, iner, ps);
    auto wmid = ctrl.step(10.5, 0.001, iner, ps);
    auto wend = ctrl.step(11.01, 0.001, iner, ps);
    if (!w0.active || std::abs(w0.fy_w) > 1e-6) return fail("shove start should be ~0");
    if (!wmid.active || std::abs(wmid.fy_w - 300.0) > 1e-3 || std::abs(wmid.tz_w - 40.0) > 1e-3)
        return fail("shove midpoint should hit peak wrench");
    if (wend.active || ctrl.active()) return fail("shove should deactivate after duration");

    // 3. Closed-loop shove_disp tracks 0.25 m lateral push against Coulomb tire friction (170 N) on 25 kg body.
    parseBodyDisturbanceCommand("shove_disp 0.0 0.25 10.0 1.0 body", cmd, why);
    ctrl.start(cmd);
    ps = BodyDisturbancePoseState{};
    double peak_ay = 0.0;
    double peak_wz = 0.0;
    constexpr double kDt = 0.001;
    for (int step = 0; step < 1200; ++step)
    {
        const double t = 20.0 + step * kDt;
        const auto   w = ctrl.step(t, kDt, iner, ps);
        // Simulate 1D/yaw rigid-body sliding with 160 N Coulomb floor friction
        double fy_net = w.fy_w;
        if (std::abs(ps.vy_w) > 1e-4)
            fy_net -= 160.0 * (ps.vy_w > 0.0 ? 1.0 : -1.0);
        else if (std::abs(fy_net) <= 160.0)
            fy_net = 0.0;
        else
            fy_net -= 160.0 * (fy_net > 0.0 ? 1.0 : -1.0);
        const double ay = fy_net / iner.mass_kg;
        const double az = (w.tz_w - 15.0 * ps.wz_w) / iner.izz;
        peak_ay = std::max(peak_ay, std::abs(ay));
        peak_wz = std::max(peak_wz, std::abs(ps.wz_w));
        ps.vy_w += ay * kDt;
        ps.y_m += ps.vy_w * kDt;
        ps.wz_w += az * kDt;
        ps.yaw += ps.wz_w * kDt;
    }
    if (ctrl.active()) return fail("shove_disp should finish within T + settle");
    if (std::abs(ps.y_m - 0.25) > 0.015) return fail("shove_disp final y error too large: " + std::to_string(ps.y_m));
    if (std::abs(ps.yaw - 10.0 * 0.017453292519943295) > 0.03) return fail("shove_disp yaw error too large");
    if (peak_ay < 0.8 || peak_wz < 0.15) return fail("shove_disp must produce real accel & gyro rates");

    // 4. Closed-loop lean tilts to 5 deg, holds, and returns to 0 deg with non-zero roll rate and zero travel.
    parseBodyDisturbanceCommand("lean 5.0 0.0 1.0 0.5", cmd, why);
    ctrl.start(cmd);
    ps = BodyDisturbancePoseState{};
    double max_roll_deg = 0.0;
    double peak_wx      = 0.0;
    for (int step = 0; step < 2250; ++step)
    {
        const double t = 30.0 + step * kDt;
        const auto   w = ctrl.step(t, kDt, iner, ps);
        // Gravity restoring torque ~ m*g*half_w when leaning
        const double tau_grav = (ps.roll > 1e-4) ? -55.0 : (ps.roll < -1e-4 ? 55.0 : 0.0);
        const double ax       = (w.tx_w + tau_grav - 4.0 * ps.wx_w) / iner.ixx;
        ps.wx_w += ax * kDt;
        ps.roll += ps.wx_w * kDt;
        if (ps.roll < 0.0 && w.tx_w >= 0.0)
        {
            ps.roll = 0.0;
            ps.wx_w = 0.0;
        }
        max_roll_deg = std::max(max_roll_deg, ps.roll * 57.2957795);
        peak_wx      = std::max(peak_wx, std::abs(ps.wx_w));
    }
    if (ctrl.active()) return fail("lean should finish after 2*ramp + hold + settle");
    if (std::abs(max_roll_deg - 5.0) > 0.6) return fail("lean peak roll mismatch: " + std::to_string(max_roll_deg));
    if (peak_wx < 0.15) return fail("lean must produce measurable roll gyro rate");
    if (std::abs(ps.roll * 57.2957795) > 0.5) return fail("lean did not return to level");

    std::cout << "test_body_disturbance_policy: PASS (shove_y=" << ps.y_m
              << " peak_ay=" << peak_ay << " lean_peak_deg=" << max_roll_deg << ")" << std::endl;
    return 0;
}
