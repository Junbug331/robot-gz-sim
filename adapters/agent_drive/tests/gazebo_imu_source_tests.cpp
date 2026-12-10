// Unit tests for optional GazeboImuSource and imu_driver factory/traits seams.

#include "fake_gazebo_endpoint.h"
#include "gazebo_sim/GazeboImuSource.h"
#include "imu_driver/ImuSourceFactory.h"
#include "imu_driver/ImuSourceTraits.h"
#include "log_capture.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>
#include <yaml_read/yaml_read.h>

#include <atomic>
#include <cmath>
#include <mutex>
#include <vector>

namespace gz   = agent_drive::gazebo_sim;
namespace ts   = agent_drive::test_support;
namespace fake = agent_drive::gazebo_sim::test;

namespace
{

YAML::Node rolledProfile(const std::string &endpoint, const std::string &stamp_path = "")
{
    return YAML::Load("imu:\n"
                      "  vendor: gazebo\n"
                      "  gazebo:\n"
                      "    endpoint: " +
                      endpoint +
                      "\n"
                      "    b_T_imu: [1, 0, 0, 0,  0, -1, 0, 0,  0, 0, -1, 0,  0, 0, 0, 1]\n" +
                      (stamp_path.empty() ? std::string() : "    stamp_path: " + stamp_path + "\n"));
}

TEST(GazeboImuSource, TraitsRowIsNonSerialIdleProducer)
{
    const auto *traits = agent_drive::sensors::imuSourceTraits("gazebo");
    ASSERT_NE(traits, nullptr);
    EXPECT_EQ(traits->config_key, "gazebo");
    EXPECT_FALSE(traits->serial_device);
    EXPECT_TRUE(traits->idle_producer);
    EXPECT_FALSE(agent_drive::sensors::imuSourceHasSerialDevice("gazebo"));
}

TEST(GazeboImuSource, EmitsReframedSampleAndAsymmetricQuatXyzwOrientation)
{
    // Declare callback-captured state before `configured` so ~GazeboImuSource() joins its thread first.
    std::mutex                        mtx;
    std::vector<rovi::imu::ImuSample> samples;
    fake::FakeStatePublisher          pub;
    fake::LogCapture                  logs;

    auto configured = agent_drive::sensors::makeConfiguredImuSource(rolledProfile(pub.endpoint(), "device_clock"));
    ASSERT_TRUE(configured.source);
    EXPECT_EQ(configured.device_path, pub.endpoint());
    EXPECT_STREQ(configured.source->vendorName(), "gazebo");

    // Asymmetric device orientation: R_dev = Rz(35 deg) * Ry(-15 deg) * Rx(20 deg).
    const Eigen::Quaterniond q_dev =
        Eigen::AngleAxisd(35.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(-15.0 * M_PI / 180.0, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(20.0 * M_PI / 180.0, Eigen::Vector3d::UnitX());

    gazebo_sim_link::ImuSampleMsg msg;
    msg.gyro_rad_s = {0.125, 0.25, 0.5};
    msg.accel_mps2 = {0.5, 0.75, -9.8125};
    msg.quat_xyzw  = {q_dev.x(), q_dev.y(), q_dev.z(), q_dev.w()};
    msg.flags      = gazebo_sim_link::kImuFlagOrientationValid;

    const int64_t stamp_ns = fake::monotonicNowNs(-std::chrono::milliseconds(2));
    const auto    frame    = gazebo_sim_link::encodeFrame({0, 11, stamp_ns}, msg);

    const bool started = configured.source->startAndWaitForData(
        [&](const rovi::imu::ImuSample &s) {
            std::lock_guard<std::mutex> lock(mtx);
            samples.push_back(s);
        },
        ts::ceilingFor(ts::WaitBudget::DeviceState).ceiling,
        [&] {
            pub.publish(frame);
            std::lock_guard<std::mutex> lock(mtx);
            return !samples.empty();
        });
    ASSERT_TRUE(started);

    ASSERT_TRUE(configured.source->linkPresent().has_value());
    EXPECT_TRUE(*configured.source->linkPresent());
    configured.source.reset();

    // Expect b_R_imu = diag(1, -1, -1) applied to gyro/accel and R_robot = R_dev * b_R_imu^T.
    std::lock_guard<std::mutex> lock(mtx);
    ASSERT_FALSE(samples.empty());
    const auto &s = samples.front();
    EXPECT_DOUBLE_EQ(s.gx, 0.125);
    EXPECT_DOUBLE_EQ(s.gy, -0.25);
    EXPECT_DOUBLE_EQ(s.gz, -0.5);
    EXPECT_DOUBLE_EQ(s.ax, 0.5);
    EXPECT_DOUBLE_EQ(s.ay, -0.75);
    EXPECT_DOUBLE_EQ(s.az, 9.8125);
    ASSERT_TRUE(s.has_orientation);

    Eigen::Matrix3d b_R_imu = Eigen::Matrix3d::Identity();
    b_R_imu(1, 1)           = -1.0;
    b_R_imu(2, 2)           = -1.0;
    const Eigen::Quaterniond want_q(q_dev.toRotationMatrix() * b_R_imu.transpose());
    const Eigen::Quaterniond got_q(s.q_w, s.q_x, s.q_y, s.q_z);
    EXPECT_NEAR(std::abs(want_q.dot(got_q)), 1.0, 1e-6);
    EXPECT_NE(logs.text().find("[GazeboIMU]"), std::string::npos);
}

TEST(GazeboImuSource, StopCheckCancelsWaitForDataImmediately)
{
    std::atomic<bool>        stop{true};
    fake::FakeStatePublisher silent_pub;
    auto configured = agent_drive::sensors::makeConfiguredImuSource(rolledProfile(silent_pub.endpoint()));
    ASSERT_TRUE(configured.source);

    configured.source->setStopCheck([&] { return stop.load(); });
    const auto t0 = std::chrono::steady_clock::now();
    const bool ok = configured.source->startAndWaitForData([](const rovi::imu::ImuSample &) {},
                                                           std::chrono::milliseconds(5000), [] { return false; });
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    EXPECT_FALSE(ok);
    EXPECT_LT(elapsed_ms, 500);
}

TEST(GazeboImuSource, RefusesInvalidStampPathInsteadOfFallingBack)
{
    EXPECT_EQ(gz::loadGazeboImuConfigFromYaml(rolledProfile("tcp://127.0.0.1:26570")).stamp_path,
              agent_drive::sensors::StampPath::SAMPLE_CLOCK);
    EXPECT_EQ(gz::loadGazeboImuConfigFromYaml(rolledProfile("tcp://127.0.0.1:26570", "sample_clock")).stamp_path,
              agent_drive::sensors::StampPath::SAMPLE_CLOCK);
    EXPECT_EQ(gz::loadGazeboImuConfigFromYaml(rolledProfile("tcp://127.0.0.1:26570", "device_clock")).stamp_path,
              agent_drive::sensors::StampPath::DEVICE_CLOCK);

    try
    {
        (void)gz::loadGazeboImuConfigFromYaml(rolledProfile("tcp://127.0.0.1:26570", "arrival"));
        FAIL() << "expected yaml_read::ConfigError for invalid imu.gazebo.stamp_path";
    }
    catch (const yaml_read::ConfigError &err)
    {
        EXPECT_NE(std::string(err.what()).find("arrival"), std::string::npos);
        EXPECT_EQ(err.keyPath(), "imu.gazebo.stamp_path");
    }

    EXPECT_THROW((void)agent_drive::sensors::makeConfiguredImuSource(rolledProfile("tcp://127.0.0.1:26570", "bogus")),
                 yaml_read::ConfigError);
    EXPECT_THROW((void)gz::loadGazeboImuConfigFromYaml(
                     YAML::Load("imu:\n  vendor: gazebo\n  gazebo:\n    stamp_path: [bad]\n")),
                 yaml_read::ConfigError);
}

}  // namespace
