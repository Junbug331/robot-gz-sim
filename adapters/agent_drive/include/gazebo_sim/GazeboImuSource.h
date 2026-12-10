#pragma once

// Optional IMU vendor "gazebo": consumes GZS1 GZ_IMU_SAMPLE frames directly through sensors::EmissionCore.
// Used only for the generic diff-drive rig or a physical robot with an explicit INTENDED FIDELITY.md row.

#include "gazebo_sim/GazeboSimLinkReceiver.h"
#include "gazebo_sim_link/GazeboSimLinkMessages.h"
#include "imu_driver/ImuSourceConfig.h"
#include "imu_driver/imu_abstract/AdapterCore.h"
#include "imu_driver/imu_abstract/IImuSource.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace agent_drive::gazebo_sim
{

/// Profile imu.gazebo configuration block.
struct GazeboImuConfig
{
    std::string                               endpoint = "tcp://127.0.0.1:26570";
    Eigen::Matrix3d                           b_R_imu  = Eigen::Matrix3d::Identity();
    double                                    nominal_hz = 100.0;
    sensors::StampPath                        stamp_path = sensors::StampPath::SAMPLE_CLOCK;
    std::optional<sensors::OnchipOrientation> onchip;
};

/// Reads imu.gazebo from profile YAML; throws yaml_read::ConfigError on invalid stamp_path.
GazeboImuConfig loadGazeboImuConfigFromYaml(const YAML::Node &cfg);

/// Converts GZ_IMU_SAMPLE accel/gyro into a device-frame rovi::imu::ImuSample before mount extrinsic.
rovi::imu::ImuSample deviceSampleFromMessage(const gazebo_sim_link::ImuSampleMsg &msg);

/// Computes robot-frame orientation R_robot = M_w * R_dev * b_R_imu^T from quat_xyzw ([qx, qy, qz, qw])
/// when orientation is enabled and valid; nullopt otherwise.
std::optional<Eigen::Quaterniond> robotOrientationFromMessage(const gazebo_sim_link::ImuSampleMsg &msg,
                                                              const std::optional<sensors::OnchipOrientation> &onchip,
                                                              const Eigen::Matrix3d &b_R_imu);

class GazeboImuSource final : public sensors::IImuSource
{
public:
    explicit GazeboImuSource(GazeboImuConfig config);
    ~GazeboImuSource() override;

    bool startAndWaitForData(DataCallback data_cb, std::chrono::milliseconds timeout,
                             const std::function<bool()> &init_predicate) override;
    void                      emitHealthIfDue() override;
    uint64_t                  getPacketCount() const override { return emission_.count(); }
    uint64_t                  getCrcErrors() const override { return refused_.total(); }
    const char               *vendorName() const override { return "gazebo"; }
    bool                      isStale() const override { return health_.isStale(); }
    sensors::ImuSilenceStatus silenceStatus() const override { return health_.silenceStatus(); }
    std::optional<bool>       linkPresent() const override { return subscriber_.peerConnected(); }

private:
    void onFrame(const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival);

    const GazeboImuConfig                 config_;
    sensors::HealthTracker                health_{"GazeboIMU"};
    sensors::EmissionCore                 emission_;
    gazebo_sim_link::RefusalCount         refused_;
    gazebo_sim_link::RefusalCount         clamped_;
    std::atomic<bool>                     started_{false};
    std::chrono::steady_clock::time_point open_time_{};
    std::optional<bool>                   orientation_valid_;
    GazeboSimLinkReceiver                 subscriber_;
};

}  // namespace agent_drive::gazebo_sim
