#include "gazebo_sim_link/GazeboSimLinkExtMessages.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace gazebo_sim_link
{
namespace
{

TEST(GazeboSimLinkExtMessages, DepthFrameRoundTripAndTypeId)
{
    DepthFrameMsg in;
    in.width       = 4u;
    in.height      = 3u;
    in.encoding_id = kDepthEncoding16UC1Mm;
    in.data_mm     = {0u, 350u, 1200u, 4500u, 500u, 600u, 700u, 800u, 900u, 1000u, 2000u, 65535u};

    const FrameOrigin origin{1u, 42u, 123456789LL};
    const auto        frame = encodeExtFrame(origin, in);
    ASSERT_EQ(frame.size(), kHeaderBytes + kDepthFramePayloadHeaderBytes + 12u * sizeof(uint16_t));

    std::string refusal;
    const auto  decoded = decodeDepthFrame(frame.data(), frame.size(), refusal);
    ASSERT_TRUE(decoded.has_value()) << refusal;
    EXPECT_EQ(decoded->header.magic, kMagic);
    EXPECT_EQ(decoded->header.version, kVersion);
    EXPECT_EQ(decoded->header.type, static_cast<uint16_t>(ExtMessageType::DepthFrame));
    EXPECT_EQ(decoded->header.type, 8u);
    EXPECT_EQ(decoded->header.sensor_id, 1u);
    EXPECT_EQ(decoded->header.seq, 42u);
    EXPECT_EQ(decoded->header.stamp_mono_ns, 123456789LL);
    EXPECT_EQ(decoded->payload.width, 4u);
    EXPECT_EQ(decoded->payload.height, 3u);
    EXPECT_EQ(decoded->payload.encoding_id, kDepthEncoding16UC1Mm);
    EXPECT_EQ(decoded->payload.data_mm, in.data_mm);
}

TEST(GazeboSimLinkExtMessages, DepthFrameRejectsMalformedFrames)
{
    DepthFrameMsg in;
    in.width   = 2u;
    in.height  = 2u;
    in.data_mm = {100u, 200u, 300u, 400u};
    const auto valid = encodeExtFrame({0u, 1u, 10LL}, in);
    ASSERT_FALSE(valid.empty());

    std::string refusal;

    // Truncated payload
    EXPECT_FALSE(decodeDepthFrame(valid.data(), valid.size() - 2u, refusal).has_value());
    EXPECT_NE(refusal.find("payload_bytes"), std::string::npos);

    // Unknown encoding_id
    auto           bad_enc = valid;
    const uint32_t enc3    = 3u;
    std::memcpy(&bad_enc[kHeaderBytes + 8u], &enc3, sizeof(enc3));
    EXPECT_FALSE(decodeDepthFrame(bad_enc.data(), bad_enc.size(), refusal).has_value());
    EXPECT_NE(refusal.find("encoding_id"), std::string::npos);

    // Wrong type (e.g. SimClock decoded as DepthFrame)
    const auto clk = encodeExtFrame({0u, 1u, 10LL}, SimClockMsg{1000LL, false});
    EXPECT_FALSE(decodeDepthFrame(clk.data(), clk.size(), refusal).has_value());
    EXPECT_NE(refusal.find("type=9"), std::string::npos);

    // Zero dimensions refused on encode
    DepthFrameMsg zero;
    zero.width  = 0u;
    zero.height = 4u;
    EXPECT_TRUE(encodeExtFrame({0u, 1u, 10LL}, zero).empty());
}

TEST(GazeboSimLinkExtMessages, DepthFramePinholeRoundTripAndRefusals)
{
    DepthFrameMsg in;
    in.width           = 4u;
    in.height          = 3u;
    in.encoding_id     = kDepthEncoding16UC1MmPinhole;
    in.intrinsics      = DepthPinholeIntrinsics{416.25, 417.5, 319.5, 239.25};
    in.capture_mono_ns = 123450000LL;
    in.data_mm         = {0u, 350u, 1200u, 4500u, 500u, 600u, 700u, 800u, 900u, 1000u, 2000u, 65535u};

    const FrameOrigin origin{0u, 17u, 123456789LL};
    const auto        frame = encodeExtFrame(origin, in);
    ASSERT_EQ(frame.size(), kHeaderBytes + kDepthFramePinholePayloadHeaderBytes + 12u * sizeof(uint16_t));

    std::string refusal;
    const auto  decoded = decodeDepthFrame(frame.data(), frame.size(), refusal);
    ASSERT_TRUE(decoded.has_value()) << refusal;
    EXPECT_EQ(decoded->header.sensor_id, 0u);
    EXPECT_EQ(decoded->header.seq, 17u);
    EXPECT_EQ(decoded->header.stamp_mono_ns, 123456789LL);
    EXPECT_EQ(decoded->payload.encoding_id, kDepthEncoding16UC1MmPinhole);
    ASSERT_TRUE(decoded->payload.intrinsics.has_value());
    EXPECT_DOUBLE_EQ(decoded->payload.intrinsics->fx, 416.25);
    EXPECT_DOUBLE_EQ(decoded->payload.intrinsics->fy, 417.5);
    EXPECT_DOUBLE_EQ(decoded->payload.intrinsics->cx, 319.5);
    EXPECT_DOUBLE_EQ(decoded->payload.intrinsics->cy, 239.25);
    EXPECT_EQ(decoded->payload.capture_mono_ns, 123450000LL);
    EXPECT_EQ(decoded->payload.data_mm, in.data_mm);

    // Encode refuses missing/NaN/non-positive intrinsics and invalid capture_mono_ns.
    auto bad = in;
    bad.intrinsics.reset();
    EXPECT_TRUE(encodeExtFrame(origin, bad).empty());

    bad = in;
    bad.intrinsics->fx = std::numeric_limits<double>::quiet_NaN();
    EXPECT_TRUE(encodeExtFrame(origin, bad).empty());

    bad = in;
    bad.intrinsics->fy = 0.0;
    EXPECT_TRUE(encodeExtFrame(origin, bad).empty());

    bad = in;
    bad.intrinsics->cx = std::numeric_limits<double>::infinity();
    EXPECT_TRUE(encodeExtFrame(origin, bad).empty());

    bad = in;
    bad.capture_mono_ns = origin.stamp_mono_ns + 1LL;
    EXPECT_TRUE(encodeExtFrame(origin, bad).empty());

    bad = in;
    bad.capture_mono_ns = 0LL;
    EXPECT_TRUE(encodeExtFrame(origin, bad).empty());

    // Decode refuses corrupted NaN fx and capture_mono_ns > stamp_mono_ns.
    auto         corrupt_fx = frame;
    const double nan_val    = std::numeric_limits<double>::quiet_NaN();
    std::memcpy(&corrupt_fx[kHeaderBytes + 16u], &nan_val, sizeof(nan_val));
    EXPECT_FALSE(decodeDepthFrame(corrupt_fx.data(), corrupt_fx.size(), refusal).has_value());
    EXPECT_NE(refusal.find("intrinsics"), std::string::npos);

    auto          corrupt_cap = frame;
    const int64_t future_cap  = origin.stamp_mono_ns + 500LL;
    std::memcpy(&corrupt_cap[kHeaderBytes + 48u], &future_cap, sizeof(future_cap));
    EXPECT_FALSE(decodeDepthFrame(corrupt_cap.data(), corrupt_cap.size(), refusal).has_value());
    EXPECT_NE(refusal.find("capture_mono_ns"), std::string::npos);
}

TEST(GazeboSimLinkExtMessages, SimClockRoundTripAndRefusals)
{
    const SimClockMsg in{9876543210LL, true};
    const auto        frame = encodeExtFrame({0u, 7u, 55555LL}, in);
    ASSERT_EQ(frame.size(), kHeaderBytes + kSimClockPayloadBytes);

    std::string refusal;
    const auto  decoded = decodeSimClock(frame.data(), frame.size(), refusal);
    ASSERT_TRUE(decoded.has_value()) << refusal;
    EXPECT_EQ(decoded->header.type, static_cast<uint16_t>(ExtMessageType::SimClock));
    EXPECT_EQ(decoded->header.type, 9u);
    EXPECT_EQ(decoded->header.seq, 7u);
    EXPECT_EQ(decoded->header.stamp_mono_ns, 55555LL);
    EXPECT_EQ(decoded->payload.sim_time_ns, 9876543210LL);
    EXPECT_TRUE(decoded->payload.paused);

    // Invalid paused value (> 1)
    auto           bad_paused = frame;
    const uint32_t bad_p      = 2u;
    std::memcpy(&bad_paused[kHeaderBytes + 8u], &bad_p, sizeof(bad_p));
    EXPECT_FALSE(decodeSimClock(bad_paused.data(), bad_paused.size(), refusal).has_value());
    EXPECT_NE(refusal.find("paused"), std::string::npos);

    // Negative sim_time_ns refused
    auto          bad_time = frame;
    const int64_t neg      = -1LL;
    std::memcpy(&bad_time[kHeaderBytes], &neg, sizeof(neg));
    EXPECT_FALSE(decodeSimClock(bad_time.data(), bad_time.size(), refusal).has_value());
    EXPECT_NE(refusal.find("sim_time_ns"), std::string::npos);
    EXPECT_TRUE(encodeExtFrame({0u, 1u, 10LL}, SimClockMsg{-5LL, false}).empty());
}

}  // namespace
}  // namespace gazebo_sim_link
