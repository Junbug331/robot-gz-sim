// Golden-frame wire parity tests pinning simulator-side Gzs1Codec byte-for-byte against
// the single shared sim/robot-gz-sim/cpp/tests/golden_frames.json and PROTOCOL.md.

#include "gazebo_sim_bridge/Gzs1Codec.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using namespace gazebo_sim_bridge;

std::string toHex(const std::vector<uint8_t> &bytes)
{
    std::ostringstream os;
    os << std::hex << std::setfill('0');
    for (uint8_t b : bytes) os << std::setw(2) << static_cast<unsigned int>(b);
    return os.str();
}

const std::map<std::string, std::string> &loadGoldenHexMap()
{
    static const std::map<std::string, std::string> kMap = []() {
        std::vector<std::string> candidates;
        if (const char *env = std::getenv("GZS1_GOLDEN_FRAMES_JSON"); env && *env)
        {
            candidates.emplace_back(env);
        }
        candidates.emplace_back("/opt/gazebo_sim_build/golden_frames.json");
        candidates.emplace_back("/opt/gazebo_sim/golden_frames.json");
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
            throw std::runtime_error("cannot locate shared golden_frames.json (set GZS1_GOLDEN_FRAMES_JSON)");
        }
        std::map<std::string, std::string> out;
        const std::regex re("\"name\"\\s*:\\s*\"([^\"]+)\"[\\s\\S]*?\"hex\"\\s*:\\s*\"([0-9a-fA-F]+)\"");
        auto             it  = std::sregex_iterator(content.begin(), content.end(), re);
        const auto       end = std::sregex_iterator();
        for (; it != end; ++it)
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

TEST(Gzs1GoldenParity, WheelStateMatchesGoldenHexByteForByte)
{
    const Gzs1Origin        origin{0u, 7u, 123456789000LL};
    const WheelStatePayload p{1.25, -2.5, 3.0, -4.0, 0.5, -0.75, 48.5, true, 4u};
    const auto              encoded = encodeWheelState(origin, p);
    EXPECT_EQ(toHex(encoded), goldenHex("wheel_state"));

    std::string why;
    const auto  dec = decodeWheelState(encoded.data(), encoded.size(), why);
    ASSERT_TRUE(dec.has_value()) << why;
    EXPECT_EQ(dec->header.seq, 7u);
    EXPECT_DOUBLE_EQ(dec->payload.left_pos_rad, 1.25);
    EXPECT_DOUBLE_EQ(dec->payload.right_pos_rad, -2.5);
    EXPECT_DOUBLE_EQ(dec->payload.bus_voltage_v, 48.5);
    EXPECT_TRUE(dec->payload.enabled);
    EXPECT_EQ(dec->payload.fault_mask, 4u);
}

TEST(Gzs1GoldenParity, WheelCmdMatchesGoldenHexByteForByte)
{
    const Gzs1Origin      origin{0u, 11u, 223456789000LL};
    const WheelCmdPayload p{true, 200u, 1.5, -1.5, 4.0, 8.0};
    const auto            encoded = encodeWheelCmd(origin, p);
    EXPECT_EQ(toHex(encoded), goldenHex("wheel_cmd"));

    std::string why;
    const auto  dec = decodeWheelCmd(encoded.data(), encoded.size(), why);
    ASSERT_TRUE(dec.has_value()) << why;
    EXPECT_EQ(dec->header.seq, 11u);
    EXPECT_TRUE(dec->payload.enable);
    EXPECT_EQ(dec->payload.watchdog_ms, 200u);
    EXPECT_DOUBLE_EQ(dec->payload.left_vel_rad_s, 1.5);
    EXPECT_DOUBLE_EQ(dec->payload.right_vel_rad_s, -1.5);
    EXPECT_DOUBLE_EQ(dec->payload.accel_limit_rad_s2, 4.0);
    EXPECT_DOUBLE_EQ(dec->payload.decel_limit_rad_s2, 8.0);
}

TEST(Gzs1GoldenParity, LidarScanMatchesGoldenHexByteForByte)
{
    const Gzs1Origin origin{1u, 19u, 300099900000LL};
    LidarScanPayload p;
    p.scan_start_ns       = 300000000000LL;
    p.scan_end_ns         = 300099900000LL;
    p.angle_min_rad       = -1.5f;
    p.angle_increment_rad = 0.25f;
    p.range_min_m         = 0.05f;
    p.range_max_m         = 25.0f;
    p.sweep_direction     = -1;
    p.ranges_m            = {1.5f, 0.0f, 4.25f};
    p.intensities         = {100.0f, 0.0f, 215.0f};
    p.beam_time_offset_us = {0, 500, 1000};

    const auto encoded = encodeLidarScan(origin, p);
    EXPECT_EQ(toHex(encoded), goldenHex("lidar_scan"));

    std::string why;
    const auto  dec = decodeLidarScan(encoded.data(), encoded.size(), why);
    ASSERT_TRUE(dec.has_value()) << why;
    EXPECT_EQ(dec->header.sensor_id, 1u);
    EXPECT_EQ(dec->payload.sweep_direction, -1);
    EXPECT_EQ(dec->payload.beam_time_offset_us, p.beam_time_offset_us);
}

TEST(Gzs1GoldenParity, ImuSampleMatchesGoldenHexByteForByte)
{
    const Gzs1Origin origin{0u, 23u, 400000000000LL};
    ImuSamplePayload p;
    p.accel_mps2 = {0.25, -0.5, 9.75};
    p.gyro_rad_s = {0.125, -0.25, 0.5};
    p.quat_xyzw  = {0.0, 0.0, 0.5, 0.8660254037844386};
    p.flags      = kImuFlagOrientationValid;

    const auto encoded = encodeImuSample(origin, p);
    EXPECT_EQ(toHex(encoded), goldenHex("imu_sample"));

    std::string why;
    const auto  dec = decodeImuSample(encoded.data(), encoded.size(), why);
    ASSERT_TRUE(dec.has_value()) << why;
    EXPECT_DOUBLE_EQ(dec->payload.accel_mps2[2], 9.75);
    EXPECT_EQ(dec->payload.flags, kImuFlagOrientationValid);
}

TEST(Gzs1GoldenParity, LiftFrameMatchesGoldenHexByteForByte)
{
    const Gzs1Origin       origin{0u, 31u, 500000000000LL};
    const LiftFramePayload p{1543u, 8u, {47u, 96u, 96u, 0u, 1u, 0u, 0u, 0u}};
    const auto             encoded = encodeLiftFrame(origin, p);
    EXPECT_EQ(toHex(encoded), goldenHex("lift_frame"));

    std::string why;
    const auto  dec = decodeLiftFrame(encoded.data(), encoded.size(), why);
    ASSERT_TRUE(dec.has_value()) << why;
    EXPECT_EQ(dec->payload.can_id, 1543u);
    EXPECT_EQ(dec->payload.dlc, 8u);
}

TEST(Gzs1GoldenParity, ArmStateAndCmdMatchGoldenHexByteForByte)
{
    const Gzs1Origin origin_s{0u, 37u, 600000000000LL};
    ArmStatePayload  ps;
    ps.status_bits = kArmStatusReady | kArmStatusEnabled;
    ps.model_id    = "arm";
    ps.pos_rad     = {0.0, -1.5, 1.75, -1.75, -1.5, 0.25};
    ps.vel_rad_s   = {0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
    ps.effort_nm   = {1.0, 2.5, -1.5, 0.5, -0.25, 0.125};
    const auto enc_s = encodeArmState(origin_s, ps);
    EXPECT_EQ(toHex(enc_s), goldenHex("arm_state"));

    std::string why;
    const auto  dec_s = decodeArmState(enc_s.data(), enc_s.size(), why);
    ASSERT_TRUE(dec_s.has_value()) << why;
    EXPECT_EQ(dec_s->payload.model_id, "arm");
    EXPECT_EQ(dec_s->payload.pos_rad, ps.pos_rad);

    const Gzs1Origin origin_c{0u, 41u, 650000000000LL};
    ArmCmdPayload    pc;
    pc.kind       = ArmCmdKind::MoveJoints;
    pc.scalar     = 0.3;
    pc.target_rad = {0.25, -1.25, 1.5, -1.5, -1.25, 0.5};
    const auto enc_c = encodeArmCmd(origin_c, pc);
    EXPECT_EQ(toHex(enc_c), goldenHex("arm_cmd"));

    const auto dec_c = decodeArmCmd(enc_c.data(), enc_c.size(), why);
    ASSERT_TRUE(dec_c.has_value()) << why;
    EXPECT_EQ(dec_c->payload.kind, ArmCmdKind::MoveJoints);
    EXPECT_DOUBLE_EQ(dec_c->payload.scalar, 0.3);
    EXPECT_EQ(dec_c->payload.target_rad, pc.target_rad);
}

TEST(Gzs1GoldenParity, DecodersRefuseCorruptedHeadersAndRanges)
{
    std::string why;
    auto        cmd = encodeWheelCmd({0u, 1u, 1000LL}, {true, 200u, 1.0, 1.0, 0.0, 0.0});
    cmd[0]          = 'X';
    EXPECT_FALSE(decodeWheelCmd(cmd.data(), cmd.size(), why).has_value());

    auto cmd2 = encodeWheelCmd({0u, 1u, 1000LL}, {true, 200u, 1.0, 1.0, 0.0, 0.0});
    cmd2[32]  = 2u;  // invalid enable > 1
    EXPECT_FALSE(decodeWheelCmd(cmd2.data(), cmd2.size(), why).has_value());

    LidarScanPayload scan;
    scan.scan_start_ns       = 1000;
    scan.scan_end_ns         = 2000;
    scan.sweep_direction     = 0;  // invalid
    scan.ranges_m            = {1.0f};
    const auto bad_scan      = encodeLidarScan({0u, 1u, 2000LL}, scan);
    EXPECT_FALSE(decodeLidarScan(bad_scan.data(), bad_scan.size(), why).has_value());
}

TEST(Gzs1GoldenParity, DecodeWheelCmdRefusesOverSpeedNonFiniteAndNegativeRamps)
{
    std::string  why;
    const double max_w = gazebo_sim::kMaxWheelSpeedRadS;
    const auto   f_ok  = encodeWheelCmd({0u, 1u, 1000LL}, {true, 200u, max_w, -max_w, 14.0, 18.0});
    EXPECT_TRUE(decodeWheelCmd(f_ok.data(), f_ok.size(), why).has_value()) << why;

    const auto f_fast = encodeWheelCmd({0u, 2u, 1000LL}, {true, 50u, 500.0, 0.0, 1e9, 0.0});
    EXPECT_FALSE(decodeWheelCmd(f_fast.data(), f_fast.size(), why).has_value());
    EXPECT_NE(why.find("left_vel_rad_s"), std::string::npos) << why;
    EXPECT_NE(why.find("500"), std::string::npos) << why;

    why.clear();
    const double over_r   = -(max_w + 0.5);
    const auto   f_fast_r = encodeWheelCmd({0u, 3u, 1000LL}, {true, 50u, 0.0, over_r, 0.0, 0.0});
    EXPECT_FALSE(decodeWheelCmd(f_fast_r.data(), f_fast_r.size(), why).has_value());
    EXPECT_NE(why.find("right_vel_rad_s"), std::string::npos) << why;
    EXPECT_NE(why.find("-40.5"), std::string::npos) << why;

    const double qnan  = std::numeric_limits<double>::quiet_NaN();
    const double pinf  = std::numeric_limits<double>::infinity();
    why.clear();
    const auto f_nan = encodeWheelCmd({0u, 4u, 1000LL}, {true, 200u, qnan, 0.0, 0.0, 0.0});
    EXPECT_FALSE(decodeWheelCmd(f_nan.data(), f_nan.size(), why).has_value());
    EXPECT_NE(why.find("left_vel_rad_s"), std::string::npos) << why;

    why.clear();
    const auto f_inf = encodeWheelCmd({0u, 5u, 1000LL}, {true, 200u, 0.0, pinf, 0.0, 0.0});
    EXPECT_FALSE(decodeWheelCmd(f_inf.data(), f_inf.size(), why).has_value());
    EXPECT_NE(why.find("right_vel_rad_s"), std::string::npos) << why;

    why.clear();
    const auto f_neg_acc = encodeWheelCmd({0u, 6u, 1000LL}, {true, 200u, 1.0, 1.0, -2.0, 0.0});
    EXPECT_FALSE(decodeWheelCmd(f_neg_acc.data(), f_neg_acc.size(), why).has_value());
    EXPECT_NE(why.find("accel_limit_rad_s2=-2"), std::string::npos) << why;

    why.clear();
    const auto f_neg_dec = encodeWheelCmd({0u, 7u, 1000LL}, {true, 200u, 1.0, 1.0, 0.0, -3.0});
    EXPECT_FALSE(decodeWheelCmd(f_neg_dec.data(), f_neg_dec.size(), why).has_value());
    EXPECT_NE(why.find("decel_limit_rad_s2=-3"), std::string::npos) << why;
}

TEST(Gzs1GoldenParity, BindHostPolicyAllowsOnlyLoopbackAndRefusesAllOthers)
{
    std::string why;
    EXPECT_TRUE(isAllowedBindHost("127.0.0.1", why)) << why;
    EXPECT_TRUE(isAllowedBindHost("::1", why)) << why;
    EXPECT_TRUE(isAllowedBindHost("[::1]", why)) << why;

    for (const char *bad : {"", "localhost", "0.0.0.0", "*", "::", "[::]", "192.168.1.5", "127.0.0.1 "})
    {
        why.clear();
        EXPECT_FALSE(isAllowedBindHost(bad, why)) << "must refuse " << bad;
        EXPECT_NE(why.find(bad), std::string::npos) << "refusal must quote rejected value: " << why;
    }
}

TEST(Gzs1GoldenParity, WheelCmdDrainSelectorRefusesStaleAndKeepsNewestBeyond64Frames)
{
    const int64_t       now_ns = 10000000000LL;
    WheelCmdDrainSelector selector(now_ns, 400u, 0LL);
    std::string         why;

    // Queue 120 stale frames (> 400 ms old): all must be refused.
    for (int k = 0; k < 120; ++k)
    {
        DecodedFrame<WheelCmdPayload> f;
        f.header.seq           = static_cast<uint32_t>(k + 1);
        f.header.stamp_mono_ns = now_ns - 900000000LL + static_cast<int64_t>(k) * 1000000LL;
        f.payload.enable       = true;
        f.payload.left_vel_rad_s  = 8.0;
        f.payload.right_vel_rad_s = 8.0;
        why.clear();
        EXPECT_FALSE(selector.consider(f, why));
        EXPECT_NE(why.find("stale wire command"), std::string::npos) << why;
    }
    EXPECT_FALSE(selector.newest().has_value());

    // Queue 150 fresh frames (> 64): only the final frame (seq 270, enable=false) is selected.
    for (int k = 0; k < 150; ++k)
    {
        DecodedFrame<WheelCmdPayload> f;
        f.header.seq              = static_cast<uint32_t>(121 + k);
        f.header.stamp_mono_ns    = now_ns - 150000000LL + static_cast<int64_t>(k) * 1000000LL;
        f.payload.enable          = (k < 149);
        f.payload.left_vel_rad_s  = (k < 149) ? 10.0 : 0.0;
        f.payload.right_vel_rad_s = (k < 149) ? 10.0 : 0.0;
        ASSERT_TRUE(selector.consider(f, why)) << why;
    }
    ASSERT_TRUE(selector.newest().has_value());
    EXPECT_EQ(selector.newest()->header.seq, 270u);
    EXPECT_FALSE(selector.newest()->payload.enable);
    EXPECT_DOUBLE_EQ(selector.newest()->payload.left_vel_rad_s, 0.0);

    // An older out-of-order frame arriving afterwards must not replace the newer selection.
    DecodedFrame<WheelCmdPayload> older;
    older.header.seq              = 271u;
    older.header.stamp_mono_ns    = now_ns - 200000000LL;
    older.payload.enable          = true;
    older.payload.left_vel_rad_s  = 5.0;
    older.payload.right_vel_rad_s = 5.0;
    EXPECT_TRUE(selector.consider(older, why));
    EXPECT_EQ(selector.newest()->header.seq, 270u);

    // Next drain batch with min_stamp_mono_ns set to last forwarded rejects any older replay.
    WheelCmdDrainSelector next_batch(now_ns + 5000000LL, 400u, selector.newest()->header.stamp_mono_ns);
    why.clear();
    EXPECT_FALSE(next_batch.consider(older, why));
    EXPECT_NE(why.find("out-of-order"), std::string::npos) << why;
}

TEST(Gzs1BridgeCodec, ForwardsWheelVelocityWhenSimAdvancesNineMsPerTenWallMs)
{
    WheelStateForwarder forwarder;
    gazebo_sim::PluginWheelStatePacket raw;
    raw.left_vel_rad_s = 2.75;
    raw.right_vel_rad_s = -1.25;
    for (int tick = 1; tick <= 25; ++tick)
    {
        raw.sim_ns = tick * 9000000LL;
        const int64_t wall_ns = tick * 10000000LL;
        const auto bytes = forwarder.forward(raw, wall_ns);
        std::string why;
        const auto frame = decodeWheelState(bytes.data(), bytes.size(), why);
        ASSERT_TRUE(frame) << why;
        EXPECT_EQ(frame->header.stamp_mono_ns, wall_ns);
        EXPECT_EQ(frame->header.seq, static_cast<uint32_t>(tick));
        EXPECT_NEAR(frame->payload.left_vel_rad_s, raw.left_vel_rad_s, 1e-9);
        EXPECT_NEAR(frame->payload.right_vel_rad_s, raw.right_vel_rad_s, 1e-9);
    }
}

TEST(Gzs1GoldenParity, DecodersRejectNonFiniteScalarsWhileAllowingNonFiniteLidarRanges)
{
    const double qnan_d = std::numeric_limits<double>::quiet_NaN();
    const double pinf_d = std::numeric_limits<double>::infinity();
    const float  qnan_f = std::numeric_limits<float>::quiet_NaN();
    const float  pinf_f = std::numeric_limits<float>::infinity();
    std::string  why;

    // 1. decodeWheelState rejects NaN/Inf in any double field.
    const auto ws_nan = encodeWheelState({0u, 1u, 1000LL}, {qnan_d, 0.0, 0.0, 0.0, 0.0, 0.0, 48.0, true, 0u});
    EXPECT_FALSE(decodeWheelState(ws_nan.data(), ws_nan.size(), why).has_value());
    const auto ws_inf = encodeWheelState({0u, 2u, 1000LL}, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, pinf_d, true, 0u});
    EXPECT_FALSE(decodeWheelState(ws_inf.data(), ws_inf.size(), why).has_value());

    // 2. decodeImuSample rejects NaN/Inf in accel, gyro, or quat.
    ImuSamplePayload imu_bad{};
    imu_bad.accel_mps2 = {0.0, 0.0, qnan_d};
    imu_bad.gyro_rad_s = {0.0, 0.0, 0.0};
    imu_bad.quat_xyzw  = {0.0, 0.0, 0.0, 1.0};
    const auto enc_imu_nan = encodeImuSample({0u, 3u, 1000LL}, imu_bad);
    EXPECT_FALSE(decodeImuSample(enc_imu_nan.data(), enc_imu_nan.size(), why).has_value());

    imu_bad.accel_mps2 = {0.0, 0.0, 9.81};
    imu_bad.gyro_rad_s = {0.0, pinf_d, 0.0};
    const auto enc_imu_inf = encodeImuSample({0u, 4u, 1000LL}, imu_bad);
    EXPECT_FALSE(decodeImuSample(enc_imu_inf.data(), enc_imu_inf.size(), why).has_value());

    imu_bad.gyro_rad_s = {0.0, 0.0, 0.0};
    imu_bad.quat_xyzw  = {0.0, 0.0, 0.0, qnan_d};
    const auto enc_imu_q = encodeImuSample({0u, 5u, 1000LL}, imu_bad);
    EXPECT_FALSE(decodeImuSample(enc_imu_q.data(), enc_imu_q.size(), why).has_value());

    // 3. decodeLidarScan rejects NaN/Inf in scalar metadata, while keeping Inf/NaN per-beam ranges valid.
    LidarScanPayload scan_ok{};
    scan_ok.scan_start_ns       = 1000;
    scan_ok.scan_end_ns         = 2000;
    scan_ok.angle_min_rad       = -1.5f;
    scan_ok.angle_increment_rad = 0.01f;
    scan_ok.range_min_m         = 0.05f;
    scan_ok.range_max_m         = 25.0f;
    scan_ok.sweep_direction     = 1;
    scan_ok.ranges_m            = {1.0f, pinf_f, qnan_f};
    const auto enc_scan_ok      = encodeLidarScan({0u, 6u, 2000LL}, scan_ok);
    EXPECT_TRUE(decodeLidarScan(enc_scan_ok.data(), enc_scan_ok.size(), why).has_value()) << why;

    LidarScanPayload scan_bad_min = scan_ok;
    scan_bad_min.angle_min_rad    = qnan_f;
    const auto enc_bad_min        = encodeLidarScan({0u, 7u, 2000LL}, scan_bad_min);
    EXPECT_FALSE(decodeLidarScan(enc_bad_min.data(), enc_bad_min.size(), why).has_value());

    LidarScanPayload scan_bad_max = scan_ok;
    scan_bad_max.range_max_m      = pinf_f;
    const auto enc_bad_max        = encodeLidarScan({0u, 8u, 2000LL}, scan_bad_max);
    EXPECT_FALSE(decodeLidarScan(enc_bad_max.data(), enc_bad_max.size(), why).has_value());
}

}  // namespace
