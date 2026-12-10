// Verifies independent Gazebo STL-27L and WT901 wire encoders against the real drivers' parsers
// (stl27l_parse.h and Wt901Driver::feedBytes) and text-pins their wire protocol constants.

#include "gazebo_sim/GazeboStl27lWireEncoder.h"
#include "gazebo_sim/GazeboWt901WireEncoder.h"

#include "imu_driver/wt901/Wt901ImuSource.h"
#include "stl27l_parse.h"
#include "wt901_driver.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace agent_drive::gazebo_sim
{
namespace
{

constexpr double kDegToRad          = M_PI / 180.0;
constexpr double kAngleToleranceRad = 0.015 * kDegToRad + 1e-6;

gazebo_sim_link::LidarScanMsg clockwiseTurn(std::size_t beams, int turn_index, bool with_offsets = false)
{
    gazebo_sim_link::LidarScanMsg scan;
    scan.scan_start_ns       = 1'000'000'000LL + static_cast<int64_t>(turn_index) * 100'000'000LL;
    scan.scan_end_ns         = scan.scan_start_ns + 99'953'703LL;
    scan.angle_min_rad       = 0.0f;
    scan.angle_increment_rad = static_cast<float>(2.0 * M_PI / static_cast<double>(beams));
    scan.sweep_direction     = -1;
    scan.range_min_m         = 0.03f;
    scan.range_max_m         = 25.0f;
    scan.ranges_m.reserve(beams);
    scan.intensities.reserve(beams);
    for (std::size_t i = 0; i < beams; ++i)
    {
        scan.ranges_m.push_back(i == 0 ? 0.0f : static_cast<float>(0.5 + 0.0037 * static_cast<double>(i) + turn_index));
        scan.intensities.push_back(static_cast<float>((i * 7 + static_cast<std::size_t>(turn_index)) % 256));
        if (with_offsets)
            scan.beam_time_offset_us.push_back(static_cast<int32_t>(i * 99954 / (beams - 1)));
    }
    return scan;
}

std::vector<lidar::ScanData> sweepsOf(const std::vector<uint8_t> &bytes, lidar::stl27l::SweepAssembler &assembler)
{
    std::vector<lidar::ScanData> sweeps;
    std::size_t                  at = 0;
    while (bytes.size() - at >= lidar::stl27l::kFrameBytes)
    {
        lidar::stl27l::Frame frame;
        if (!lidar::stl27l::parseFrame(bytes.data() + at, frame))
        {
            ADD_FAILURE() << "frame at byte " << at << " refused by real STL-27L parser";
            ++at;
            continue;
        }
        lidar::ScanData sweep;
        if (assembler.addFrame(frame, 1, sweep)) sweeps.push_back(std::move(sweep));
        at += lidar::stl27l::kFrameBytes;
    }
    EXPECT_EQ(at, bytes.size());
    return sweeps;
}

std::string readTextFile(const std::string &path)
{
    std::ifstream in(path);
    if (!in) return {};
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

TEST(GazeboStl27lWire, TurnsRoundTripThroughRealStl27lAssembler)
{
    GazeboStl27lWireEncoder       encoder;
    lidar::stl27l::SweepAssembler assembler;
    std::string                   refusal;
    GazeboStl27lTurnReport        report;

    const auto opening = encoder.encodeTurn(clockwiseTurn(2160, 0, true), 1'099'953'703LL, report, refusal);
    ASSERT_TRUE(opening) << refusal;
    EXPECT_EQ(report.beams_sent, 2159u);
    EXPECT_EQ(report.placeholders_sent, 1u);
    EXPECT_TRUE(sweepsOf(*opening, assembler).empty());

    for (int t = 1; t <= 3; ++t)
    {
        const auto scan  = clockwiseTurn(2160, t, t == 2);
        const auto bytes = encoder.encodeTurn(scan, scan.scan_end_ns, report, refusal);
        ASSERT_TRUE(bytes) << refusal;
        EXPECT_EQ(report.frames, 180u);
        EXPECT_EQ(report.placeholders_sent, 1u);
        EXPECT_EQ(report.placeholder_returns, 0u);
        EXPECT_FALSE(report.grid_changed);

        const auto sweeps = sweepsOf(*bytes, assembler);
        ASSERT_EQ(sweeps.size(), 1u);
        const auto &sweep = sweeps[0];
        ASSERT_EQ(sweep.num_points, 2160u);
        EXPECT_NEAR(sweep.scan_frequency_hz, 10.0, 0.05);
        for (std::size_t i = 0; i < 2160; ++i)
        {
            const double want_bearing =
                std::remainder(-static_cast<double>(i) * static_cast<double>(scan.angle_increment_rad), 2.0 * M_PI);
            EXPECT_LE(std::abs(std::remainder(sweep.angles_rad[i] - want_bearing, 2.0 * M_PI)), kAngleToleranceRad)
                << "beam " << i;
            if (i == 0)
            {
                EXPECT_EQ(sweep.ranges_m[i], 0.0f);
                continue;
            }
            EXPECT_NEAR(sweep.ranges_m[i], std::round(scan.ranges_m[i] * 1000.0) / 1000.0, 5e-6) << "beam " << i;
            EXPECT_EQ(sweep.intensities[i], scan.intensities[i]) << "beam " << i;
        }
    }
}

TEST(GazeboStl27lWire, RefusesCounterClockwiseOrTooFewBeams)
{
    GazeboStl27lWireEncoder encoder;
    GazeboStl27lTurnReport  report;
    std::string             refusal;

    auto ccw            = clockwiseTurn(2160, 0);
    ccw.sweep_direction = 1;
    EXPECT_FALSE(encoder.encodeTurn(ccw, ccw.scan_end_ns, report, refusal));
    EXPECT_NE(refusal.find("sweep_direction=1"), std::string::npos);

    auto tiny = clockwiseTurn(12, 0);
    tiny.ranges_m.resize(5);
    tiny.intensities.resize(5);
    EXPECT_FALSE(encoder.encodeTurn(tiny, tiny.scan_end_ns, report, refusal));
    EXPECT_NE(refusal.find("count=5"), std::string::npos);
}

TEST(GazeboWt901Wire, SampleAndAsymmetricQuaternionRoundTripThroughRealWt901Driver)
{
    // Asymmetric orientation (yaw=37 deg, pitch=-19 deg, roll=23 deg) tests qx/qy/qz/qw ordering.
    const Eigen::Quaterniond q_in =
        Eigen::AngleAxisd(37.0 * kDegToRad, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(-19.0 * kDegToRad, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(23.0 * kDegToRad, Eigen::Vector3d::UnitX());

    gazebo_sim_link::ImuSampleMsg msg;
    msg.accel_mps2 = {1.25, -2.5, 9.65};
    msg.gyro_rad_s = {0.35, -0.75, 1.2};
    msg.quat_xyzw  = {q_in.x(), q_in.y(), q_in.z(), q_in.w()};
    msg.flags      = gazebo_sim_link::kImuFlagOrientationValid;

    GazeboWt901WireCounts counts;
    const auto            bytes = encodeWt901Sample(msg, counts);
    EXPECT_EQ(counts.packets, 3u);
    EXPECT_EQ(counts.clamped_values, 0u);
    ASSERT_EQ(bytes.size(), 33u);

    Wt901Driver          driver("/dev/null", 115200);
    std::vector<uint8_t> packet_ids;
    Wt901Data            latest{};
    driver.setCallback([&](const Wt901Data &data, uint8_t id) {
        packet_ids.push_back(id);
        latest = data;
    });
    driver.feedBytes(bytes.data(), bytes.size());

    EXPECT_EQ(driver.getCrcErrors(), 0u);
    EXPECT_EQ(packet_ids, (std::vector<uint8_t>{0x51, 0x52, 0x53}));
    EXPECT_NEAR(latest.acc_x, msg.accel_mps2[0], 0.01);
    EXPECT_NEAR(latest.acc_y, msg.accel_mps2[1], 0.01);
    EXPECT_NEAR(latest.acc_z, msg.accel_mps2[2], 0.01);
    EXPECT_NEAR(latest.gyro_x * kDegToRad, msg.gyro_rad_s[0], 0.002);
    EXPECT_NEAR(latest.gyro_y * kDegToRad, msg.gyro_rad_s[1], 0.002);
    EXPECT_NEAR(latest.gyro_z * kDegToRad, msg.gyro_rad_s[2], 0.002);

    double q_out_wxyz[4] = {};
    agent_drive::sensors::wt901EulerDegToQuatWxyz(latest.roll, latest.pitch, latest.yaw, q_out_wxyz);
    const Eigen::Quaterniond q_out(q_out_wxyz[0], q_out_wxyz[1], q_out_wxyz[2], q_out_wxyz[3]);
    EXPECT_NEAR(std::abs(q_in.dot(q_out)), 1.0, 1e-4);

    // Clamping test past 16g / 2000 deg/s.
    gazebo_sim_link::ImuSampleMsg over;
    over.accel_mps2 = {200.0, 0.0, 0.0};
    over.gyro_rad_s = {0.0, -50.0, 0.0};
    over.flags      = 0;
    GazeboWt901WireCounts clamp_counts;
    const auto            clamped = encodeWt901Sample(over, clamp_counts);
    EXPECT_EQ(clamp_counts.packets, 2u);
    EXPECT_EQ(clamp_counts.clamped_values, 2u);
    EXPECT_EQ(clamped.size(), 22u);
}

TEST(GazeboSerialWireTextPin, IndependentEncodersMatchReferenceWireConstantsAsText)
{
    const std::string root     = GAZEBO_REPO_ROOT;
    const std::string gz_stl   = readTextFile(root + "/sim/robot-gz-sim/adapters/agent_drive/src/GazeboStl27lWireEncoder.cpp");
    const std::string gz_wt901 = readTextFile(root + "/sim/robot-gz-sim/adapters/agent_drive/src/GazeboWt901WireEncoder.cpp");
    ASSERT_FALSE(gz_stl.empty());
    ASSERT_FALSE(gz_wt901.empty());

    // Pin STL-27L wire protocol constants.
    for (const char *token : {"0x54", "0x2C", "0x4D", "180.0", "36000"})
    {
        EXPECT_NE(gz_stl.find(token), std::string::npos) << "missing in GazeboStl27lWireEncoder.cpp: " << token;
    }

    // Pin WT901 wire protocol constants.
    for (const char *token : {"0x55", "0x51", "0x52", "0x53", "16.0 * 9.81", "2000.0", "180.0", "32768.0"})
    {
        EXPECT_NE(gz_wt901.find(token), std::string::npos) << "missing in GazeboWt901WireEncoder.cpp: " << token;
    }
}

}  // namespace
}  // namespace agent_drive::gazebo_sim
