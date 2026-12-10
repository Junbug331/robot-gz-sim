// Standalone GZS1 wire codec byte-for-byte golden test (pure C++17 stdlib, zero external JSON/number_parse deps).

#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

using namespace gazebo_sim_link;

std::string toHex(const std::vector<uint8_t> &bytes)
{
    std::ostringstream os;
    os << std::hex << std::setfill('0');
    for (uint8_t b : bytes) os << std::setw(2) << static_cast<unsigned int>(b);
    return os.str();
}

uint8_t hexNibble(char c)
{
    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(10 + (c - 'a'));
    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(10 + (c - 'A'));
    throw std::runtime_error("invalid hex digit in golden_frames.json");
}

std::vector<uint8_t> fromHex(const std::string &hex)
{
    if (hex.size() % 2u != 0u) throw std::runtime_error("odd hex length in golden_frames.json");
    std::vector<uint8_t> out;
    out.reserve(hex.size() / 2u);
    for (std::size_t i = 0; i < hex.size(); i += 2u)
    {
        const uint8_t hi = hexNibble(hex[i]);
        const uint8_t lo = hexNibble(hex[i + 1u]);
        out.push_back(static_cast<uint8_t>((hi << 4u) | lo));
    }
    return out;
}

const std::map<std::string, std::string> &loadGoldenHexMap()
{
    static const std::map<std::string, std::string> kMap = []() {
        std::vector<std::string> candidates;
        if (const char *env = std::getenv("GZS1_GOLDEN_FRAMES_JSON"); env && *env)
        {
            candidates.emplace_back(env);
        }
#ifdef GAZEBO_SIM_GOLDEN_FRAMES
        candidates.emplace_back(GAZEBO_SIM_GOLDEN_FRAMES);
#endif
        std::string content;
        std::string opened;
        for (const std::string &path : candidates)
        {
            std::ifstream in(path);
            if (!in.is_open()) continue;
            std::ostringstream ss;
            ss << in.rdbuf();
            content = ss.str();
            opened  = path;
            break;
        }
        if (opened.empty())
        {
            throw std::runtime_error("cannot locate golden_frames.json (set GZS1_GOLDEN_FRAMES_JSON)");
        }
        if (content.find("\"GZS1\"") == std::string::npos)
        {
            throw std::runtime_error("missing GZS1 protocol marker in " + opened);
        }

        std::map<std::string, std::string> out;
        const std::regex re("\"name\"\\s*:\\s*\"([^\"]+)\"[\\s\\S]*?\"hex\"\\s*:\\s*\"([0-9a-fA-F]+)\"");
        for (auto it = std::sregex_iterator(content.begin(), content.end(), re); it != std::sregex_iterator(); ++it)
        {
            out[(*it)[1].str()] = (*it)[2].str();
        }
        if (out.size() != 7u)
        {
            throw std::runtime_error("expected 7 golden frames in " + opened + ", found " +
                                     std::to_string(out.size()));
        }
        return out;
    }();
    return kMap;
}

std::string goldenHex(const std::string &name)
{
    const auto &m  = loadGoldenHexMap();
    const auto  it = m.find(name);
    if (it == m.end()) throw std::runtime_error("missing golden frame: " + name);
    return it->second;
}

TEST(GazeboSimLinkGolden, WheelStateMatchesGoldenBytes)
{
    const FrameOrigin origin{0u, 7u, 123456789000LL};
    WheelStateMsg     msg;
    msg.left_pos_rad    = 1.25;
    msg.right_pos_rad   = -2.5;
    msg.left_vel_rad_s  = 3.0;
    msg.right_vel_rad_s = -4.0;
    msg.left_effort_nm  = 0.5;
    msg.right_effort_nm = -0.75;
    msg.bus_voltage_v   = 48.5;
    msg.enabled         = true;
    msg.fault_mask      = 4u;

    const std::string want_hex = goldenHex("wheel_state");
    EXPECT_EQ(toHex(encodeFrame(origin, msg)), want_hex);

    const auto  bytes = fromHex(want_hex);
    std::string refusal;
    const auto  dec = decodeWheelState(bytes.data(), bytes.size(), refusal);
    ASSERT_TRUE(dec.has_value()) << refusal;
    EXPECT_EQ(dec->header.version, kVersion);
    EXPECT_EQ(dec->header.sensor_id, origin.sensor_id);
    EXPECT_EQ(dec->header.seq, origin.seq);
    EXPECT_EQ(dec->header.stamp_mono_ns, origin.stamp_mono_ns);
    EXPECT_EQ(dec->header.payload_bytes, bytes.size() - kHeaderBytes);
    EXPECT_DOUBLE_EQ(dec->payload.left_pos_rad, msg.left_pos_rad);
    EXPECT_DOUBLE_EQ(dec->payload.right_pos_rad, msg.right_pos_rad);
    EXPECT_DOUBLE_EQ(dec->payload.bus_voltage_v, msg.bus_voltage_v);
    EXPECT_EQ(dec->payload.enabled, msg.enabled);
    EXPECT_EQ(dec->payload.fault_mask, msg.fault_mask);
}

TEST(GazeboSimLinkGolden, WheelCmdMatchesGoldenBytes)
{
    const FrameOrigin origin{0u, 11u, 223456789000LL};
    WheelCmdMsg       msg;
    msg.enable             = true;
    msg.watchdog_ms        = 200u;
    msg.left_vel_rad_s     = 1.5;
    msg.right_vel_rad_s    = -1.5;
    msg.accel_limit_rad_s2 = 4.0;
    msg.decel_limit_rad_s2 = 8.0;

    const std::string want_hex = goldenHex("wheel_cmd");
    EXPECT_EQ(toHex(encodeFrame(origin, msg)), want_hex);

    const auto  bytes = fromHex(want_hex);
    std::string refusal;
    const auto  dec = decodeWheelCmd(bytes.data(), bytes.size(), refusal);
    ASSERT_TRUE(dec.has_value()) << refusal;
    EXPECT_EQ(dec->header.seq, origin.seq);
    EXPECT_EQ(dec->payload.enable, msg.enable);
    EXPECT_EQ(dec->payload.watchdog_ms, msg.watchdog_ms);
    EXPECT_DOUBLE_EQ(dec->payload.left_vel_rad_s, msg.left_vel_rad_s);
    EXPECT_DOUBLE_EQ(dec->payload.accel_limit_rad_s2, msg.accel_limit_rad_s2);
}

TEST(GazeboSimLinkGolden, LidarScanMatchesGoldenBytes)
{
    const FrameOrigin origin{1u, 19u, 300099900000LL};
    LidarScanMsg      msg;
    msg.scan_start_ns       = 300000000000LL;
    msg.scan_end_ns         = 300099900000LL;
    msg.angle_min_rad       = -1.5f;
    msg.angle_increment_rad = 0.25f;
    msg.range_min_m         = 0.05f;
    msg.range_max_m         = 25.0f;
    msg.sweep_direction     = -1;
    msg.ranges_m            = {1.5f, 0.0f, 4.25f};
    msg.intensities         = {100.0f, 0.0f, 215.0f};
    msg.beam_time_offset_us = {0, 500, 1000};

    const std::string want_hex = goldenHex("lidar_scan");
    EXPECT_EQ(toHex(encodeFrame(origin, msg)), want_hex);

    const auto  bytes = fromHex(want_hex);
    std::string refusal;
    const auto  dec = decodeLidarScan(bytes.data(), bytes.size(), refusal);
    ASSERT_TRUE(dec.has_value()) << refusal;
    EXPECT_EQ(dec->header.sensor_id, origin.sensor_id);
    EXPECT_EQ(dec->payload.sweep_direction, msg.sweep_direction);
    EXPECT_EQ(dec->payload.ranges_m, msg.ranges_m);
    EXPECT_EQ(dec->payload.intensities, msg.intensities);
    EXPECT_EQ(dec->payload.beam_time_offset_us, msg.beam_time_offset_us);
}

TEST(GazeboSimLinkGolden, ImuSampleMatchesGoldenBytes)
{
    const FrameOrigin origin{0u, 23u, 400000000000LL};
    ImuSampleMsg      msg;
    msg.accel_mps2 = {0.25, -0.5, 9.75};
    msg.gyro_rad_s = {0.125, -0.25, 0.5};
    msg.quat_xyzw  = {0.0, 0.0, 0.5, 0.8660254037844386};
    msg.flags      = 1u;

    const std::string want_hex = goldenHex("imu_sample");
    EXPECT_EQ(toHex(encodeFrame(origin, msg)), want_hex);

    const auto  bytes = fromHex(want_hex);
    std::string refusal;
    const auto  dec = decodeImuSample(bytes.data(), bytes.size(), refusal);
    ASSERT_TRUE(dec.has_value()) << refusal;
    EXPECT_EQ(dec->payload.accel_mps2, msg.accel_mps2);
    EXPECT_EQ(dec->payload.gyro_rad_s, msg.gyro_rad_s);
    EXPECT_EQ(dec->payload.quat_xyzw, msg.quat_xyzw);
    EXPECT_EQ(dec->payload.flags, msg.flags);
}

TEST(GazeboSimLinkGolden, LiftFrameMatchesGoldenBytes)
{
    const FrameOrigin origin{0u, 31u, 500000000000LL};
    LiftFrameMsg      msg;
    msg.can_id = 1543u;
    msg.dlc    = 8u;
    msg.data   = {47u, 96u, 96u, 0u, 1u, 0u, 0u, 0u};

    const std::string want_hex = goldenHex("lift_frame");
    EXPECT_EQ(toHex(encodeFrame(origin, msg)), want_hex);

    const auto  bytes = fromHex(want_hex);
    std::string refusal;
    const auto  dec = decodeLiftFrame(bytes.data(), bytes.size(), refusal);
    ASSERT_TRUE(dec.has_value()) << refusal;
    EXPECT_EQ(dec->payload.can_id, msg.can_id);
    EXPECT_EQ(dec->payload.dlc, msg.dlc);
    EXPECT_EQ(dec->payload.data, msg.data);
}

TEST(GazeboSimLinkGolden, ArmStateAndCmdMatchGoldenBytes)
{
    const FrameOrigin origin_state{0u, 37u, 600000000000LL};
    ArmStateMsg       state_msg;
    state_msg.status_bits      = 3u;
    state_msg.model_id         = "arm";
    state_msg.digital_in_bits  = 0u;
    state_msg.digital_out_bits = 0u;
    state_msg.pos_rad          = {0.0, -1.5, 1.75, -1.75, -1.5, 0.25};
    state_msg.vel_rad_s        = {0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
    state_msg.effort_nm        = {1.0, 2.5, -1.5, 0.5, -0.25, 0.125};

    const std::string want_state_hex = goldenHex("arm_state");
    EXPECT_EQ(toHex(encodeFrame(origin_state, state_msg)), want_state_hex);

    const auto  state_bytes = fromHex(want_state_hex);
    std::string refusal;
    const auto  dec_state = decodeArmState(state_bytes.data(), state_bytes.size(), refusal);
    ASSERT_TRUE(dec_state.has_value()) << refusal;
    EXPECT_EQ(dec_state->payload.status_bits, state_msg.status_bits);
    EXPECT_EQ(dec_state->payload.model_id, state_msg.model_id);
    EXPECT_EQ(dec_state->payload.pos_rad, state_msg.pos_rad);
    EXPECT_EQ(dec_state->payload.vel_rad_s, state_msg.vel_rad_s);
    EXPECT_EQ(dec_state->payload.effort_nm, state_msg.effort_nm);

    const FrameOrigin origin_cmd{0u, 41u, 650000000000LL};
    ArmCmdMsg         cmd_msg;
    cmd_msg.kind       = ArmCmdKind::MoveJoints;
    cmd_msg.scalar     = 0.3;
    cmd_msg.target_rad = {0.25, -1.25, 1.5, -1.5, -1.25, 0.5};

    const std::string want_cmd_hex = goldenHex("arm_cmd");
    EXPECT_EQ(toHex(encodeFrame(origin_cmd, cmd_msg)), want_cmd_hex);

    const auto dec_cmd_bytes = fromHex(want_cmd_hex);
    const auto dec_cmd       = decodeArmCmd(dec_cmd_bytes.data(), dec_cmd_bytes.size(), refusal);
    ASSERT_TRUE(dec_cmd.has_value()) << refusal;
    EXPECT_EQ(dec_cmd->payload.kind, cmd_msg.kind);
    EXPECT_DOUBLE_EQ(dec_cmd->payload.scalar, cmd_msg.scalar);
    EXPECT_EQ(dec_cmd->payload.target_rad, cmd_msg.target_rad);
}

}  // namespace
