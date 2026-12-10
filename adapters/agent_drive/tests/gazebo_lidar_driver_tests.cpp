// Unit tests for optional GazeboLidarDriver and lidar::makeLidarDriver("gazebo") seam.

#include "fake_gazebo_endpoint.h"
#include "gazebo_sim/GazeboLidarDriver.h"
#include "LidarFactory.h"
#include "log_capture.h"

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <mutex>
#include <thread>
#include <vector>

namespace gz   = agent_drive::gazebo_sim;
namespace fake = agent_drive::gazebo_sim::test;

namespace
{

gazebo_sim_link::LidarScanMsg fiveBeamCcw()
{
    gazebo_sim_link::LidarScanMsg msg;
    msg.scan_start_ns       = 5'000'000'000LL;
    msg.scan_end_ns         = 5'002'000'000LL;
    msg.angle_min_rad       = -0.5f;
    msg.angle_increment_rad = 0.25f;
    msg.sweep_direction     = 1;
    msg.range_min_m         = 0.05f;
    msg.range_max_m         = 25.0f;
    msg.ranges_m            = {1.5f, std::nanf(""), -2.0f, 24.75f, 3.25f};
    msg.intensities         = {35.0f, 0.0f, 0.0f, 200.0f, 255.0f};
    msg.beam_time_offset_us = {0, 500, 1000, 1500, 2000};
    return msg;
}

TEST(GazeboLidarScan, ConvertsMessageAndBeamOffsetsToScanData)
{
    gazebo_sim_link::Decoded<gazebo_sim_link::LidarScanMsg> scan{{}, fiveBeamCcw()};
    scan.header.seq           = 70001;
    scan.header.stamp_mono_ns = 5'002'000'000LL;
    bool        clamped       = true;
    std::string refusal;

    const auto out = gz::scanDataFromMessage(scan, 5'002'100, clamped, refusal);
    ASSERT_TRUE(out) << refusal;
    EXPECT_FALSE(clamped);
    EXPECT_EQ(out->num_points, 5u);
    EXPECT_EQ(out->ranges_m, (std::vector<float>{1.5f, 0.0f, 0.0f, 24.75f, 3.25f}));
    EXPECT_EQ(out->angles_rad, (std::vector<float>{-0.5f, -0.25f, 0.0f, 0.25f, 0.5f}));
    EXPECT_FLOAT_EQ(out->time_increment_s, 0.0005f);
    EXPECT_EQ(out->rx_steady_us, 5'002'000);
    EXPECT_EQ(out->acquisition_steady_us, 0);
    EXPECT_TRUE(out->receive_timing_checked);
    EXPECT_EQ(out->receive_earliest_us, 5'002'100 - 2000);
    EXPECT_EQ(out->receive_latest_us, 5'002'100);
    EXPECT_EQ(out->delivery_steady_us, 5'002'100);
    EXPECT_EQ(out->intensities, scan.payload.intensities);
}

TEST(GazeboLidarScan, ClampsFutureStampAndWrapsClockwiseFullTurn)
{
    gazebo_sim_link::Decoded<gazebo_sim_link::LidarScanMsg> scan{{}, fiveBeamCcw()};
    scan.header.stamp_mono_ns       = 9'000'000'000LL;
    scan.payload.ranges_m.assign(2160, 2.0f);
    scan.payload.intensities.clear();
    scan.payload.beam_time_offset_us.clear();
    scan.payload.angle_min_rad       = 0.0f;
    scan.payload.angle_increment_rad = static_cast<float>(2.0 * M_PI / 2160.0);
    scan.payload.sweep_direction     = -1;
    scan.payload.scan_start_ns       = 8'900'000'000LL;
    scan.payload.scan_end_ns         = 8'999'953'703LL;

    bool        clamped = false;
    std::string refusal;
    auto        out = gz::scanDataFromMessage(scan, 8'999'000, clamped, refusal);
    ASSERT_TRUE(out) << refusal;
    EXPECT_TRUE(clamped);
    EXPECT_EQ(out->rx_steady_us, 8'999'000);
    EXPECT_NEAR(out->angles_rad[540], -M_PI / 2.0, 1e-6);
    EXPECT_NEAR(out->angles_rad[1080], M_PI, 1e-6);
    lidar::mirrorScanUpsideDown(*out);
    EXPECT_NEAR(out->angles_rad[540], M_PI / 2.0, 1e-6);
}

TEST(GazeboLidarDriver, FactoryStreamsOverLoopbackAndHonorsStopCheck)
{
    // Declare callback-captured state before `driver` so ~LidarDriver() joins its receive thread first.
    std::atomic<bool>            stop{true};
    std::mutex                   mtx;
    std::vector<lidar::ScanData> scans;
    const std::thread::id        caller_tid = std::this_thread::get_id();
    std::thread::id              cb_tid     = caller_tid;
    fake::FakeStatePublisher     pub;
    fake::LogCapture             logs;

    lidar::LidarDriverSpec spec;
    spec.type        = "gazebo";
    spec.ip          = "127.0.0.1";
    spec.port        = pub.port();
    spec.id          = "lidar0";
    spec.upside_down = true;
    spec.reconnect   = false;
    auto driver      = lidar::makeLidarDriver(spec);
    ASSERT_TRUE(driver);

    driver->setStopCheck([&] { return stop.load(); });
    EXPECT_FALSE(driver->connect());

    stop.store(false);
    ASSERT_TRUE(driver->connect());
    EXPECT_TRUE(driver->isConnected());

    ASSERT_TRUE(driver->startScanning([&](lidar::ScanData s) {
        std::lock_guard<std::mutex> lock(mtx);
        cb_tid = std::this_thread::get_id();
        scans.push_back(std::move(s));
    }));

    // Malformed frame is dropped and logged; valid frame arrives mirrored (upside_down=true).
    pub.publish({0x00, 0x01, 0x02});
    auto msg        = fiveBeamCcw();
    msg.scan_end_ns = fake::monotonicNowNs();
    msg.scan_start_ns = msg.scan_end_ns - 2'000'000LL;
    const auto frame  = gazebo_sim_link::encodeFrame({0, 42, msg.scan_end_ns}, msg);
    ASSERT_TRUE(pub.publishUntil(frame, [&] {
        std::lock_guard<std::mutex> lock(mtx);
        return !scans.empty();
    }));

    driver->stopScanning();
    driver->disconnect();

    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_NE(cb_tid, caller_tid);
    ASSERT_FALSE(scans.empty());
    EXPECT_FLOAT_EQ(scans.front().angles_rad[0], 0.5f);  // upside_down negated -0.5f -> +0.5f
    EXPECT_NE(logs.text().find("[LiDAR-Gazebo]"), std::string::npos);
}

}  // namespace
