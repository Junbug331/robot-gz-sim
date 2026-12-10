// End-to-end PTY bridge tests: GazeboSerialDeviceBridge feeds real STL27LDriver and real Wt901ImuSource
// over kernel PTY symlinks from in-process loopback GZS1 publishers.

#include "gazebo_sim/GazeboSerialDeviceBridge.h"
#include "gazebo_sim/GazeboSerialPtyEndpoint.h"

#include "fake_gazebo_endpoint.h"
#include "log_capture.h"
#include "test_support/scratch_path.h"
#include "test_support/wait_budget.h"

#include "imu_driver/wt901/Wt901ImuSource.h"
#include "stl27l_driver.h"

#include <gtest/gtest.h>

#include <sys/stat.h>
#include <unistd.h>

#include <cmath>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace agent_drive::gazebo_sim
{
namespace
{

namespace ts = agent_drive::test_support;

const std::string &testRoot()
{
    static const ScratchDir  folder("gazebo_serial_links");
    static const std::string root = folder.path().string() + "/";
    return root;
}

std::string testLink(const std::string &name) { return testRoot() + "gz_" + name; }

gazebo_sim_link::LidarScanMsg fullTurnAt(float range_m, int64_t end_ns)
{
    gazebo_sim_link::LidarScanMsg scan;
    scan.scan_end_ns         = end_ns;
    scan.scan_start_ns       = end_ns - 99'953'703LL;
    scan.angle_min_rad       = 0.0f;
    scan.angle_increment_rad = static_cast<float>(2.0 * M_PI / 2160.0);
    scan.sweep_direction     = -1;
    scan.range_min_m         = 0.03f;
    scan.range_max_m         = 25.0f;
    scan.ranges_m.assign(2160, range_m);
    scan.ranges_m[0] = 0.0f;
    scan.intensities.assign(2160, 120.0f);
    return scan;
}

TEST(GazeboSerialPtyEndpoint, EnforcesRootSafetyLockingAndSymlinkGuards)
{
    EXPECT_NE(linkRootRefusal("/dev/serial/by-id/"), "");
    EXPECT_NE(linkRootRefusal("/proc/self/"), "");
    EXPECT_NE(linkRootRefusal("/sys/class/tty/"), "");
    EXPECT_NE(linkRootRefusal("relative/path/"), "");
    EXPECT_NE(linkRootRefusal("/runs/no_slash"), "");
    EXPECT_NE(linkRootRefusal("/runs/a/../b/"), "");
    EXPECT_EQ(linkRootRefusal(testRoot()), "");

    std::string             reason;
    GazeboSerialPtyEndpoint outside(testRoot(), "/dev/ttyUSB0");
    EXPECT_FALSE(outside.open(reason));

    GazeboSerialPtyEndpoint first(testRoot(), testLink("lock_test"));
    ASSERT_TRUE(first.open(reason)) << reason;
    GazeboSerialPtyEndpoint duplicate(testRoot(), testLink("lock_test"));
    EXPECT_FALSE(duplicate.open(reason));
    EXPECT_NE(reason.find("another bridge holds it"), std::string::npos);
    first.close();

    struct stat st{};
    EXPECT_NE(::lstat(testLink("lock_test").c_str(), &st), 0);
    EXPECT_NE(::lstat((testLink("lock_test") + ".lock").c_str(), &st), 0);

    {
        std::ofstream(testLink("regular_file")) << "blocked";
    }
    GazeboSerialPtyEndpoint blocked(testRoot(), testLink("regular_file"));
    EXPECT_FALSE(blocked.open(reason));
    EXPECT_NE(reason.find("not a symbolic link"), std::string::npos);
    ::unlink(testLink("regular_file").c_str());
}

TEST(GazeboSerialBridge, RealStl27lDriverReadsGzs1ScansOverPty)
{
    test::FakeStatePublisher pub;
    test::LogCapture         logs;

    std::string refusal;
    auto        spec = parseSerialDeviceSpec("stl27l," + pub.endpoint() + "," + testLink("lidar0"), refusal);
    ASSERT_TRUE(spec) << refusal;
    spec->link_root = testRoot();

    GazeboSerialDeviceBridge bridge(*spec);
    std::string              reason;
    ASSERT_TRUE(bridge.start(reason)) << reason;

    // Declare callback-captured state before `driver` so ~STL27LDriver() joins its thread first.
    std::mutex                   mtx;
    std::vector<lidar::ScanData> sweeps;
    STL27LConfig                 cfg;
    cfg.device   = spec->link_path;
    cfg.baudrate = 921600;
    cfg.id       = "lidar0";
    STL27LDriver driver(cfg);
    ASSERT_TRUE(driver.connect());

    ASSERT_TRUE(driver.startScanning([&](lidar::ScanData scan) {
        std::lock_guard<std::mutex> lock(mtx);
        sweeps.push_back(std::move(scan));
    }));

    uint32_t seq = 0;
    const bool got = ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        const int64_t now_ns = test::monotonicNowNs();
        const auto    frame  = gazebo_sim_link::encodeFrame({0, ++seq, now_ns}, fullTurnAt(3.25f, now_ns));
        pub.publish(frame);
        std::lock_guard<std::mutex> lock(mtx);
        return !sweeps.empty();
    });
    ASSERT_TRUE(got) << "real STL27LDriver did not receive a sweep over PTY";

    driver.stopScanning();
    driver.disconnect();
    bridge.stop();

    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_EQ(sweeps.front().num_points, 2160u);
    EXPECT_NEAR(sweeps.front().ranges_m[500], 3.25f, 0.002f);
    EXPECT_NE(logs.text().find("[LiDAR-GazeboSerial]"), std::string::npos);
}

TEST(GazeboSerialBridge, RealWt901ImuSourceReadsGzs1SamplesOverPty)
{
    test::FakeStatePublisher pub;
    test::LogCapture         logs;

    std::string refusal;
    auto        spec = parseSerialDeviceSpec("wt901," + pub.endpoint() + "," + testLink("imu0"), refusal);
    ASSERT_TRUE(spec) << refusal;
    spec->link_root = testRoot();

    GazeboSerialDeviceBridge bridge(*spec);
    std::string              reason;
    ASSERT_TRUE(bridge.start(reason)) << reason;

    // Declare callback-captured state before `imu` so ~Wt901ImuSource() joins its reader thread first.
    std::mutex                        mtx;
    std::vector<rovi::imu::ImuSample> samples;
    uint32_t                          seq = 0;

    sensors::Wt901Config cfg;
    cfg.port     = spec->link_path;
    cfg.baudrate = 115200;
    sensors::Wt901ImuSource imu(cfg);

    gazebo_sim_link::ImuSampleMsg msg;
    msg.accel_mps2 = {0.5, -0.25, 9.81};
    msg.gyro_rad_s = {0.1, -0.2, 0.4};
    msg.quat_xyzw  = {0.0, 0.0, 0.0, 1.0};
    msg.flags      = gazebo_sim_link::kImuFlagOrientationValid;

    const bool started = imu.startAndWaitForData(
        [&](const rovi::imu::ImuSample &s) {
            std::lock_guard<std::mutex> lock(mtx);
            samples.push_back(s);
        },
        ts::ceilingFor(ts::WaitBudget::DeviceState).ceiling,
        [&] {
            pub.publish(gazebo_sim_link::encodeFrame({0, ++seq, test::monotonicNowNs()}, msg));
            std::lock_guard<std::mutex> lock(mtx);
            return !samples.empty();
        });
    ASSERT_TRUE(started) << "real Wt901ImuSource did not receive a sample over PTY";

    bridge.stop();

    std::lock_guard<std::mutex> lock(mtx);
    ASSERT_FALSE(samples.empty());
    EXPECT_NEAR(samples.front().az, 9.81, 0.02);
    EXPECT_NEAR(samples.front().gz, 0.4, 0.005);
    EXPECT_NE(logs.text().find("[IMU-GazeboSerial]"), std::string::npos);
}

}  // namespace
}  // namespace agent_drive::gazebo_sim
