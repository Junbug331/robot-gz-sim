#pragma once

// ROS-free Gazebo Harmonic manipulator driver ("gazebo"), compiled only when BUILD_ROS_GAZEBO_SIM=ON.
// Speaks GZS1 GZ_ARM_STATE (PUB/SUB, default 127.0.0.1:26582) and GZ_ARM_CMD (PUSH/PULL, port+1).
// Enforces a strict loopback host allowlist (127.0.0.1 / ::1 only) before creating any socket.

#include "robot_manipulator/manipulator.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace gazebo_sim_link
{
class CommandSender;
class FrameSubscriber;
struct ArmStateMsg;
}  // namespace gazebo_sim_link

namespace robot_manipulator
{

/// Parse "host[:port]" (optional "tcp://" prefix) into ZMQ state/cmd loopback endpoints.
/// Accepts ONLY 127.0.0.1 and ::1 (refuses localhost, 0.0.0.0, LAN IPs, and hostnames).
bool parseGazeboArmEndpoints(const std::string &address, std::string &state_endpoint, std::string &cmd_endpoint,
                             std::string &why);

class GazeboManipulator final : public IManipulator
{
public:
    GazeboManipulator();
    ~GazeboManipulator() override;

    GazeboManipulator(const GazeboManipulator &)            = delete;
    GazeboManipulator &operator=(const GazeboManipulator &) = delete;

    DriverInfo     driverInfo() const override;
    Capabilities   capabilities() const override;
    RobotModel     model() const override;
    ControllerInfo controllerInfo() const override;

    Result connect(const ConnectParams &p) override;
    void   disconnect() override;
    bool   connected() const override;

    Result readState(State &out) override;

    Result enable(bool on) override;
    Result setMode(OperatingMode mode) override;
    Result clearFault() override;
    Result setSpeedScale(double fraction) override;

    Result stop() override;
    Result moveJoints(const JointVector &q, const MotionParams &mp) override;

    Result forwardKinematics(const JointVector &q, Pose &out) override;
    Result inverseKinematics(const Pose &target, const JointVector &seed, JointVector &out) override;

private:
    void   rxLoop();
    void   waitSlice(std::chrono::milliseconds d) const;
    Result sendArmCommand(uint32_t kind, double scalar, const JointVector &target_rad);

    mutable std::mutex                             mtx_;
    RobotModel                                     model_;
    Pose                                           tool_frame_{};
    bool                                           connected_   = false;
    double                                         speed_scale_ = 1.0;
    std::function<void(std::chrono::nanoseconds)>  wait_;

    std::unique_ptr<gazebo_sim_link::FrameSubscriber> sub_;
    std::unique_ptr<gazebo_sim_link::CommandSender>   cmd_;
    std::atomic<bool>                                 stop_rx_{false};
    std::thread                                       rx_thread_;
    std::atomic<uint32_t>                             cmd_seq_{0};

    std::mutex                            state_mtx_;
    bool                                  has_state_ = false;
    std::chrono::steady_clock::time_point last_state_arrival_{};
    uint32_t                              last_status_bits_      = 0;
    uint32_t                              last_digital_in_bits_  = 0;
    uint32_t                              last_digital_out_bits_ = 0;
    std::string                           last_model_id_;
    JointVector                           last_q_;
    JointVector                           last_qd_;
};

}  // namespace robot_manipulator
