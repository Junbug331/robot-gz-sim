#pragma once

// Wheel encoder fidelity model (tire radius asymmetry, effective wheelbase scrub, slip noise,
// quantization) and ground-truth pose/twist JSON formatter for DiffDriveFidelityPlugin.

#include <cstdint>
#include <string>

#include <gz/math/Pose3.hh>

#include "DiffDriveFidelityConfig.h"
#include "gazebo_sim_policy/AsyncWheelClockModel.h"
#include "gazebo_sim_policy/DiffDriveOdomNoiseModel.h"

namespace gazebo_sim
{

struct WheelEncoderOutput
{
    double enc_left_rad  = 0.0;
    double enc_right_rad = 0.0;
    double enc_left_vel  = 0.0;
    double enc_right_vel = 0.0;
};

class DiffDriveEncoderModel
{
public:
    void reset(uint32_t seed = 0x44445256u, const AsyncWheelClockConfig &async_cfg = AsyncWheelClockConfig{});
    void step(const DiffDriveFidelityConfig &cfg, double phys_left_rad, double phys_right_rad,
              double dt_s, double slip_multiplier, bool encoder_dropout, int64_t sim_ns = 0);
    void consumePublishWindow(double pub_dt_s, double &left_vel_rad_s, double &right_vel_rad_s);
    void filterAndQuantizeVelocity(const DiffDriveFidelityConfig &cfg, double pub_dt_s,
                                   double &left_vel_rad_s, double &right_vel_rad_s);
    void resolvePublishedSample(double &pos_left_rad, double &pos_right_rad,
                                double &vel_left_rad_s, double &vel_right_rad_s) const;

    double                    quantize(uint32_t ticks_per_rev, double pos_rad) const;
    const WheelEncoderOutput &output() const { return out_; }

private:
    bool                    have_joint_pos_     = false;
    double                  prev_phys_left_     = 0.0;
    double                  prev_phys_right_    = 0.0;
    double                  prev_diff_rate_rad_ = 0.0;
    double                  accum_d_enc_left_   = 0.0;
    double                  accum_d_enc_right_  = 0.0;
    double                  accum_dt_s_         = 0.0;
    uint32_t                accum_steps_        = 0u;
    bool                    have_filt_vel_      = false;
    double                  filt_left_vel_      = 0.0;
    double                  filt_right_vel_     = 0.0;
    WheelEncoderOutput      out_;
    DiffDriveOdomNoiseModel noise_model_{0x44445256u};
    AsyncWheelClockModel    async_clock_;
};

class GroundTruthJsonFormatter
{
public:
    void        reset();
    void        formatInto(int64_t sim_ns, const gz::math::Pose3d &pose, double dt_s, std::string &out);
    std::string format(int64_t sim_ns, const gz::math::Pose3d &pose, double dt_s);

private:
    bool             have_pose_ = false;
    gz::math::Pose3d prev_pose_;
};

}  // namespace gazebo_sim
