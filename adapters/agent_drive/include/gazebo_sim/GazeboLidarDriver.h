#pragma once

// Optional LiDAR type "gazebo": consumes GZS1 GZ_LIDAR_SCAN frames directly as lidar::ScanData.
// Used only for the generic diff-drive rig or a physical robot with an explicit INTENDED FIDELITY.md row.

#include "gazebo_sim/GazeboSimLinkReceiver.h"
#include "gazebo_sim_link/GazeboSimLinkMessages.h"
#include "lidar_common.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace agent_drive::gazebo_sim
{

/// Converts GZ_LIDAR_SCAN into device-frame lidar::ScanData using beam_time_offset_us or [scan_start_ns, scan_end_ns].
/// Clamps stamps after `arrival_us` (`stamp_clamped` set) and leaves acquisition_steady_us = 0 for factory latency.
std::optional<lidar::ScanData> scanDataFromMessage(const gazebo_sim_link::Decoded<gazebo_sim_link::LidarScanMsg> &scan,
                                                   int64_t arrival_us, bool &stamp_clamped, std::string &refusal);

class GazeboLidarDriver final : public lidar::LidarDriver
{
public:
    GazeboLidarDriver(std::string endpoint, std::string id);
    ~GazeboLidarDriver() override;

    void        setStopCheck(lidar::StopCheck stop_check) override;
    void        wakeWaits() override;
    bool        connect() override;
    void        disconnect() override;
    bool        isConnected() const override;
    bool        startScanning(lidar::ScanCallback callback) override;
    void        stopScanning() override;
    std::string stampSource() const override;

private:
    void onFrame(const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival);

    const std::string             id_;
    GazeboSimLinkReceiver         subscriber_;
    lidar::StopCheck              stop_check_;
    lidar::ScanCallback           callback_;
    gazebo_sim_link::RefusalCount refused_;
    gazebo_sim_link::RefusalCount clamped_;
    gazebo_sim_link::RefusalCount late_;
    std::atomic<uint64_t>         delivered_{0};
};

/// Factory entry for LiDAR type "gazebo" at tcp://<ip>:<port>.
std::unique_ptr<lidar::LidarDriver> makeGazeboLidarDriver(const std::string &ip, int port, const std::string &id);

}  // namespace agent_drive::gazebo_sim
