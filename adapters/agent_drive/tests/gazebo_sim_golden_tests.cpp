// Verifies the C++ GZS1 codec byte-for-byte against sim/robot-gz-sim/cpp/tests/golden_frames.json.

#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include "number_parse/json_number.h"
#include "number_parse/number_parse.h"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <array>
#include <cstdio>
#include <fstream>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace
{

using namespace gazebo_sim_link;
using nlohmann::json;
namespace parse = agent_drive::parse;

json loadGolden()
{
    std::ifstream in(GAZEBO_SIM_GOLDEN_FRAMES);
    if (!in) return json();
    return json::parse(in);
}

std::string hexOf(const std::vector<uint8_t> &bytes)
{
    std::string out;
    char        pair[3];
    for (uint8_t b : bytes)
    {
        std::snprintf(pair, sizeof pair, "%02x", b);
        out += pair;
    }
    return out;
}

std::vector<uint8_t> bytesOf(const std::string &hex)
{
    if (hex.size() % 2 != 0) throw std::runtime_error("odd hex length");
    std::vector<uint8_t> out;
    out.reserve(hex.size() / 2);
    for (std::size_t i = 0; i < hex.size(); i += 2)
    {
        const auto byte = parse::parseNumber<uint8_t>(std::string_view(hex).substr(i, 2), {}, parse::Radix::Hex);
        if (!byte.ok()) throw std::runtime_error(byte.describe("hex", hex.substr(i, 2)));
        out.push_back(*byte.value());
    }
    return out;
}

template <typename T>
T numberOf(const json &value, const std::string &name)
{
    const auto parsed = parse::jsonNumber<T>(value);
    if (!parsed.ok()) throw std::runtime_error(parsed.describe(name, parse::jsonText(value)));
    return *parsed.value();
}

template <typename T>
std::vector<T> numbersOf(const json &values, const std::string &name)
{
    std::vector<T> out;
    for (std::size_t i = 0; i < values.size(); ++i)
        out.push_back(numberOf<T>(values.at(i), name + "[" + std::to_string(i) + "]"));
    return out;
}

template <std::size_t N>
std::array<double, N> doublesOf(const json &values, const std::string &name)
{
    const auto            vec = numbersOf<double>(values, name);
    std::array<double, N> out{};
    if (vec.size() != N) throw std::runtime_error(name + " wrong length");
    for (std::size_t i = 0; i < N; ++i) out[i] = vec[i];
    return out;
}

TEST(GazeboSimGolden, EveryGoldenFrameMatchesEncodeAndDecode)
{
    const json doc = loadGolden();
    ASSERT_TRUE(doc.contains("frames")) << "could not load " << GAZEBO_SIM_GOLDEN_FRAMES;
    EXPECT_EQ(doc.at("protocol").get<std::string>(), "GZS1");
    EXPECT_EQ(numberOf<uint16_t>(doc.at("version"), "version"), kVersion);

    std::set<std::string> seen_types;
    for (const json &entry : doc.at("frames"))
    {
        const std::string          type_name = entry.at("type").get<std::string>();
        const FrameOrigin          origin{numberOf<uint16_t>(entry.at("sensor_id"), "sensor_id"),
                                          numberOf<uint32_t>(entry.at("seq"), "seq"),
                                          numberOf<int64_t>(entry.at("stamp_mono_ns"), "stamp_mono_ns")};
        const json                &p         = entry.at("payload");
        const std::string          want_hex  = entry.at("hex").get<std::string>();
        const std::vector<uint8_t> golden    = bytesOf(want_hex);
        std::vector<uint8_t>       encoded;
        std::optional<Header>      decoded_header;
        std::string                refusal;

        if (type_name == "GZ_WHEEL_STATE")
        {
            WheelStateMsg m;
            m.left_pos_rad    = numberOf<double>(p.at("left_pos_rad"), "left_pos_rad");
            m.right_pos_rad   = numberOf<double>(p.at("right_pos_rad"), "right_pos_rad");
            m.left_vel_rad_s  = numberOf<double>(p.at("left_vel_rad_s"), "left_vel_rad_s");
            m.right_vel_rad_s = numberOf<double>(p.at("right_vel_rad_s"), "right_vel_rad_s");
            m.left_effort_nm  = numberOf<double>(p.at("left_effort_nm"), "left_effort_nm");
            m.right_effort_nm = numberOf<double>(p.at("right_effort_nm"), "right_effort_nm");
            m.bus_voltage_v   = numberOf<double>(p.at("bus_voltage_v"), "bus_voltage_v");
            m.enabled         = p.at("enabled").get<bool>();
            m.fault_mask      = numberOf<uint32_t>(p.at("fault_mask"), "fault_mask");
            encoded           = encodeFrame(origin, m);
            const auto d      = decodeWheelState(golden.data(), golden.size(), refusal);
            ASSERT_TRUE(d) << refusal;
            decoded_header = d->header;
            EXPECT_DOUBLE_EQ(d->payload.bus_voltage_v, m.bus_voltage_v);
            EXPECT_EQ(d->payload.enabled, m.enabled);
            EXPECT_EQ(d->payload.fault_mask, m.fault_mask);
        }
        else if (type_name == "GZ_WHEEL_CMD")
        {
            WheelCmdMsg m;
            m.enable             = p.at("enable").get<bool>();
            m.watchdog_ms        = numberOf<uint32_t>(p.at("watchdog_ms"), "watchdog_ms");
            m.left_vel_rad_s     = numberOf<double>(p.at("left_vel_rad_s"), "left_vel_rad_s");
            m.right_vel_rad_s    = numberOf<double>(p.at("right_vel_rad_s"), "right_vel_rad_s");
            m.accel_limit_rad_s2 = numberOf<double>(p.at("accel_limit_rad_s2"), "accel_limit_rad_s2");
            m.decel_limit_rad_s2 = numberOf<double>(p.at("decel_limit_rad_s2"), "decel_limit_rad_s2");
            encoded              = encodeFrame(origin, m);
            const auto d         = decodeWheelCmd(golden.data(), golden.size(), refusal);
            ASSERT_TRUE(d) << refusal;
            decoded_header = d->header;
            EXPECT_EQ(d->payload.enable, m.enable);
            EXPECT_EQ(d->payload.watchdog_ms, m.watchdog_ms);
            EXPECT_DOUBLE_EQ(d->payload.accel_limit_rad_s2, m.accel_limit_rad_s2);
        }
        else if (type_name == "GZ_LIDAR_SCAN")
        {
            LidarScanMsg m;
            m.scan_start_ns       = numberOf<int64_t>(p.at("scan_start_ns"), "scan_start_ns");
            m.scan_end_ns         = numberOf<int64_t>(p.at("scan_end_ns"), "scan_end_ns");
            m.angle_min_rad       = numberOf<float>(p.at("angle_min_rad"), "angle_min_rad");
            m.angle_increment_rad = numberOf<float>(p.at("angle_increment_rad"), "angle_increment_rad");
            m.range_min_m         = numberOf<float>(p.at("range_min_m"), "range_min_m");
            m.range_max_m         = numberOf<float>(p.at("range_max_m"), "range_max_m");
            m.sweep_direction     = numberOf<int32_t>(p.at("sweep_direction"), "sweep_direction");
            m.ranges_m            = numbersOf<float>(p.at("ranges_m"), "ranges_m");
            m.intensities         = numbersOf<float>(p.at("intensities"), "intensities");
            m.beam_time_offset_us = numbersOf<int32_t>(p.at("beam_time_offset_us"), "beam_time_offset_us");
            encoded               = encodeFrame(origin, m);
            const auto d          = decodeLidarScan(golden.data(), golden.size(), refusal);
            ASSERT_TRUE(d) << refusal;
            decoded_header = d->header;
            EXPECT_EQ(d->payload.sweep_direction, m.sweep_direction);
            EXPECT_EQ(d->payload.ranges_m, m.ranges_m);
            EXPECT_EQ(d->payload.intensities, m.intensities);
            EXPECT_EQ(d->payload.beam_time_offset_us, m.beam_time_offset_us);
        }
        else if (type_name == "GZ_IMU_SAMPLE")
        {
            ImuSampleMsg m;
            m.accel_mps2 = doublesOf<3>(p.at("accel_mps2"), "accel_mps2");
            m.gyro_rad_s = doublesOf<3>(p.at("gyro_rad_s"), "gyro_rad_s");
            m.quat_xyzw  = doublesOf<4>(p.at("quat_xyzw"), "quat_xyzw");
            m.flags      = numberOf<uint32_t>(p.at("flags"), "flags");
            encoded      = encodeFrame(origin, m);
            const auto d = decodeImuSample(golden.data(), golden.size(), refusal);
            ASSERT_TRUE(d) << refusal;
            decoded_header = d->header;
            EXPECT_EQ(d->payload.accel_mps2, m.accel_mps2);
            EXPECT_EQ(d->payload.gyro_rad_s, m.gyro_rad_s);
            EXPECT_EQ(d->payload.quat_xyzw, m.quat_xyzw);
            EXPECT_EQ(d->payload.flags, m.flags);
        }
        else if (type_name == "GZ_LIFT_FRAME")
        {
            LiftFrameMsg m;
            m.can_id      = numberOf<uint32_t>(p.at("can_id"), "can_id");
            m.dlc         = numberOf<uint8_t>(p.at("dlc"), "dlc");
            const auto bs = numbersOf<uint8_t>(p.at("data"), "data");
            ASSERT_EQ(bs.size(), 8u);
            for (std::size_t i = 0; i < 8; ++i) m.data[i] = bs[i];
            encoded      = encodeFrame(origin, m);
            const auto d = decodeLiftFrame(golden.data(), golden.size(), refusal);
            ASSERT_TRUE(d) << refusal;
            decoded_header = d->header;
            EXPECT_EQ(d->payload.can_id, m.can_id);
            EXPECT_EQ(d->payload.dlc, m.dlc);
            EXPECT_EQ(d->payload.data, m.data);
        }
        else if (type_name == "GZ_ARM_STATE")
        {
            ArmStateMsg m;
            m.status_bits      = numberOf<uint32_t>(p.at("status_bits"), "status_bits");
            m.model_id         = p.at("model_id").get<std::string>();
            m.digital_in_bits  = numberOf<uint32_t>(p.at("digital_in_bits"), "digital_in_bits");
            m.digital_out_bits = numberOf<uint32_t>(p.at("digital_out_bits"), "digital_out_bits");
            m.pos_rad          = numbersOf<double>(p.at("pos_rad"), "pos_rad");
            m.vel_rad_s        = numbersOf<double>(p.at("vel_rad_s"), "vel_rad_s");
            m.effort_nm        = numbersOf<double>(p.at("effort_nm"), "effort_nm");
            encoded            = encodeFrame(origin, m);
            const auto d       = decodeArmState(golden.data(), golden.size(), refusal);
            ASSERT_TRUE(d) << refusal;
            decoded_header = d->header;
            EXPECT_EQ(d->payload.status_bits, m.status_bits);
            EXPECT_EQ(d->payload.model_id, m.model_id);
            EXPECT_EQ(d->payload.pos_rad, m.pos_rad);
            EXPECT_EQ(d->payload.vel_rad_s, m.vel_rad_s);
            EXPECT_EQ(d->payload.effort_nm, m.effort_nm);
        }
        else if (type_name == "GZ_ARM_CMD")
        {
            ArmCmdMsg m;
            m.kind       = static_cast<ArmCmdKind>(numberOf<uint32_t>(p.at("kind"), "kind"));
            m.scalar     = numberOf<double>(p.at("scalar"), "scalar");
            m.target_rad = numbersOf<double>(p.at("target_rad"), "target_rad");
            encoded      = encodeFrame(origin, m);
            const auto d = decodeArmCmd(golden.data(), golden.size(), refusal);
            ASSERT_TRUE(d) << refusal;
            decoded_header = d->header;
            EXPECT_EQ(d->payload.kind, m.kind);
            EXPECT_DOUBLE_EQ(d->payload.scalar, m.scalar);
            EXPECT_EQ(d->payload.target_rad, m.target_rad);
        }
        else
        {
            FAIL() << "unexpected golden type: " << type_name;
        }

        EXPECT_EQ(hexOf(encoded), want_hex) << type_name << " wire bytes differ from golden";
        ASSERT_TRUE(decoded_header.has_value());
        EXPECT_EQ(decoded_header->sensor_id, origin.sensor_id);
        EXPECT_EQ(decoded_header->seq, origin.seq);
        EXPECT_EQ(decoded_header->stamp_mono_ns, origin.stamp_mono_ns);
        EXPECT_EQ(decoded_header->payload_bytes, golden.size() - kHeaderBytes);
        seen_types.insert(type_name);
    }

    const std::set<std::string> expected{"GZ_WHEEL_STATE", "GZ_WHEEL_CMD", "GZ_LIDAR_SCAN", "GZ_IMU_SAMPLE",
                                         "GZ_LIFT_FRAME", "GZ_ARM_STATE", "GZ_ARM_CMD"};
    EXPECT_EQ(seen_types, expected);
}

}  // namespace
