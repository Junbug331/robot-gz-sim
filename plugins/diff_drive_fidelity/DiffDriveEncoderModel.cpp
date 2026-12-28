#include "DiffDriveEncoderModel.h"

#include <cinttypes>
#include <cmath>
#include <cstdio>

namespace gazebo_sim
{
namespace
{

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kPi    = 3.14159265358979323846;

double wrapPi(double angle_rad)
{
    double wrapped = std::fmod(angle_rad + kPi, kTwoPi);
    if (wrapped < 0.0) wrapped += kTwoPi;
    return wrapped - kPi;
}

}  // namespace

void DiffDriveEncoderModel::reset(uint32_t seed, const AsyncWheelClockConfig &async_cfg)
{
    have_joint_pos_     = false;
    prev_phys_left_     = 0.0;
    prev_phys_right_    = 0.0;
    prev_diff_rate_rad_ = 0.0;
    accum_d_enc_left_   = 0.0;
    accum_d_enc_right_  = 0.0;
    accum_dt_s_         = 0.0;
    accum_steps_        = 0u;
    have_filt_vel_      = false;
    filt_left_vel_      = 0.0;
    filt_right_vel_     = 0.0;
    out_                = WheelEncoderOutput{};
    noise_model_.reset(seed);
    async_clock_.reset(async_cfg, seed);
}

void DiffDriveEncoderModel::step(const DiffDriveFidelityConfig &cfg, double phys_left_rad, double phys_right_rad,
                                 double dt_s, double slip_multiplier, bool encoder_dropout, int64_t sim_ns)
{
    const bool had_joint_pos = have_joint_pos_;
    if (!have_joint_pos_)
    {
        prev_phys_left_  = phys_left_rad;
        prev_phys_right_ = phys_right_rad;
        have_joint_pos_  = true;
    }

    const double d_phys_l = phys_left_rad - prev_phys_left_;
    const double d_phys_r = phys_right_rad - prev_phys_right_;
    prev_phys_left_       = phys_left_rad;
    prev_phys_right_      = phys_right_rad;

    if (encoder_dropout)
    {
        if (had_joint_pos && dt_s > 0.0)
        {
            accum_dt_s_ += dt_s;
            ++accum_steps_;
        }
        out_.enc_left_vel  = 0.0;
        out_.enc_right_vel = 0.0;
        async_clock_.step(sim_ns, dt_s, out_.enc_left_rad, out_.enc_right_rad, 0.0, 0.0, true);
        return;
    }

    DiffDriveOdomNoiseConfig ncfg{};
    ncfg.delta_r_left              = cfg.delta_r_left;
    ncfg.delta_r_right             = cfg.delta_r_right;
    ncfg.effective_wheelbase_scale = cfg.effective_wheelbase_scale;
    ncfg.slip_noise_lon_std        = cfg.slip_noise_lon_std;
    ncfg.slip_noise_yaw_std        = cfg.slip_noise_yaw_std;
    ncfg.slip_bias_lon_rw_std      = cfg.slip_bias_lon_rw_std;
    ncfg.slip_bias_yaw_rw_std      = cfg.slip_bias_yaw_rw_std;
    ncfg.slip_bias_corr_len_rad    = cfg.slip_bias_corr_len_rad;
    ncfg.start_stop_lurch_bias_rad = cfg.start_stop_lurch_bias_rad;
    ncfg.yaw_rate_slip_onset_rad_s = cfg.yaw_rate_slip_onset_rad_s;
    ncfg.yaw_rate_slip_quad        = cfg.yaw_rate_slip_quad;
    ncfg.encoder_ticks_per_rev     = cfg.encoder_ticks_per_rev;

    const double diff_rate_rad_s         = (dt_s > 1e-6) ? (0.5 * (d_phys_r - d_phys_l) / dt_s) : 0.0;
    const double abs_body_yaw_rate_rad_s =
        std::abs(2.0 * diff_rate_rad_s * cfg.wheel_radius_m / std::max(0.05, cfg.wheel_separation_m));
    const bool   spin_stop_event = (cfg.start_stop_lurch_bias_rad != 0.0) &&
                                   (std::abs(prev_diff_rate_rad_) >= 0.5) &&
                                   (std::abs(diff_rate_rad_s) < 0.05);
    prev_diff_rate_rad_ = diff_rate_rad_s;

    const DiffDriveEncoderStepResult res =
        noise_model_.step(ncfg, d_phys_l, d_phys_r, slip_multiplier, spin_stop_event, abs_body_yaw_rate_rad_s);
    out_.enc_left_rad += res.d_enc_left_rad;
    out_.enc_right_rad += res.d_enc_right_rad;
    out_.enc_left_vel  = (dt_s > 0.0) ? (res.d_enc_left_rad / dt_s) : 0.0;
    out_.enc_right_vel = (dt_s > 0.0) ? (res.d_enc_right_rad / dt_s) : 0.0;
    if (had_joint_pos && dt_s > 0.0)
    {
        accum_d_enc_left_ += res.d_enc_left_rad;
        accum_d_enc_right_ += res.d_enc_right_rad;
        accum_dt_s_ += dt_s;
        ++accum_steps_;
    }
    async_clock_.step(sim_ns, dt_s, out_.enc_left_rad, out_.enc_right_rad,
                      had_joint_pos ? res.d_enc_left_rad : 0.0,
                      had_joint_pos ? res.d_enc_right_rad : 0.0, false);
}

void DiffDriveEncoderModel::consumePublishWindow(double pub_dt_s, double &left_vel_rad_s, double &right_vel_rad_s)
{
    const double window_dt_s = (pub_dt_s > 0.0) ? pub_dt_s : accum_dt_s_;
    if (window_dt_s > 0.0 && accum_steps_ > 0u)
    {
        left_vel_rad_s  = accum_d_enc_left_ / window_dt_s;
        right_vel_rad_s = accum_d_enc_right_ / window_dt_s;
    }
    else
    {
        left_vel_rad_s  = out_.enc_left_vel;
        right_vel_rad_s = out_.enc_right_vel;
    }
    accum_d_enc_left_  = 0.0;
    accum_d_enc_right_ = 0.0;
    accum_dt_s_        = 0.0;
    accum_steps_       = 0u;
}

void DiffDriveEncoderModel::filterAndQuantizeVelocity(const DiffDriveFidelityConfig &cfg, double pub_dt_s,
                                                      double &left_vel_rad_s, double &right_vel_rad_s)
{
    if (cfg.vel_filter_tau_s > 1e-6 && pub_dt_s > 0.0)
    {
        if (!have_filt_vel_)
        {
            filt_left_vel_  = left_vel_rad_s;
            filt_right_vel_ = right_vel_rad_s;
            have_filt_vel_  = true;
        }
        else
        {
            const double alpha = 1.0 - std::exp(-pub_dt_s / cfg.vel_filter_tau_s);
            filt_left_vel_ += alpha * (left_vel_rad_s - filt_left_vel_);
            filt_right_vel_ += alpha * (right_vel_rad_s - filt_right_vel_);
        }
        left_vel_rad_s  = filt_left_vel_;
        right_vel_rad_s = filt_right_vel_;
    }
    if (cfg.vel_quant_rad_s > 1e-9)
    {
        left_vel_rad_s  = std::round(left_vel_rad_s / cfg.vel_quant_rad_s) * cfg.vel_quant_rad_s;
        right_vel_rad_s = std::round(right_vel_rad_s / cfg.vel_quant_rad_s) * cfg.vel_quant_rad_s;
    }
}

void DiffDriveEncoderModel::resolvePublishedSample(double &pos_left_rad, double &pos_right_rad,
                                                   double &vel_left_rad_s, double &vel_right_rad_s) const
{
    pos_left_rad  = out_.enc_left_rad;
    pos_right_rad = out_.enc_right_rad;
    async_clock_.applyToPublish(pos_left_rad, pos_right_rad, vel_left_rad_s, vel_right_rad_s);
}

double DiffDriveEncoderModel::quantize(uint32_t ticks_per_rev, double pos_rad) const
{
    return quantizeEncoderRad(ticks_per_rev, pos_rad);
}

void GroundTruthJsonFormatter::reset()
{
    have_pose_ = false;
}

void GroundTruthJsonFormatter::formatInto(int64_t sim_ns, const gz::math::Pose3d &pose, double dt_s, std::string &out)
{
    const double yaw = pose.Rot().Yaw();
    double       vx  = 0.0;
    double       vy  = 0.0;
    double       wz  = 0.0;
    if (have_pose_ && dt_s > 1e-6)
    {
        const double dx      = pose.Pos().X() - prev_pose_.Pos().X();
        const double dy      = pose.Pos().Y() - prev_pose_.Pos().Y();
        const double cos_yaw = std::cos(yaw);
        const double sin_yaw = std::sin(yaw);
        vx                   = (cos_yaw * dx + sin_yaw * dy) / dt_s;
        vy                   = (-sin_yaw * dx + cos_yaw * dy) / dt_s;
        wz                   = wrapPi(yaw - prev_pose_.Rot().Yaw()) / dt_s;
    }
    prev_pose_ = pose;
    have_pose_ = true;

    char      buf[512];
    const int n = std::snprintf(
        buf, sizeof(buf),
        "{\"sim_time_ns\":%" PRId64
        ",\"x\":%.6f,\"y\":%.6f,\"z\":%.6f,\"yaw\":%.6f,\"qx\":%.6f,\"qy\":%.6f,\"qz\":%.6f,\"qw\":%.6f"
        ",\"vx\":%.6f,\"vy\":%.6f,\"wz\":%.6f}",
        sim_ns, pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z(), yaw, pose.Rot().X(), pose.Rot().Y(),
        pose.Rot().Z(), pose.Rot().W(), vx, vy, wz);
    out.clear();
    if (n <= 0) return;
    if (static_cast<std::size_t>(n) < sizeof(buf))
    {
        if (out.capacity() < static_cast<std::size_t>(n)) out.reserve(static_cast<std::size_t>(n));
        out.assign(buf, static_cast<std::size_t>(n));
        return;
    }
    out.resize(static_cast<std::size_t>(n));
    std::snprintf(out.data(), out.size() + 1u,
                  "{\"sim_time_ns\":%" PRId64
                  ",\"x\":%.6f,\"y\":%.6f,\"z\":%.6f,\"yaw\":%.6f,\"qx\":%.6f,\"qy\":%.6f,\"qz\":%.6f,\"qw\":%.6f"
                  ",\"vx\":%.6f,\"vy\":%.6f,\"wz\":%.6f}",
                  sim_ns, pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z(), yaw, pose.Rot().X(), pose.Rot().Y(),
                  pose.Rot().Z(), pose.Rot().W(), vx, vy, wz);
}

std::string GroundTruthJsonFormatter::format(int64_t sim_ns, const gz::math::Pose3d &pose, double dt_s)
{
    std::string out;
    formatInto(sim_ns, pose, dt_s, out);
    return out;
}

}  // namespace gazebo_sim
