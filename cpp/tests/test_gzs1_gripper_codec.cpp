// Standalone GZS1 codec unit tests for GZ_GRIPPER_STATE (type=10, 56 B payload),
// GZ_GRIPPER_CMD (type=104, 32 B payload), short TB3 arm wire model IDs ("openmanip_x",
// "so_arm101"), and non-move arm command joint_count=0 preservation.

#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace
{

using namespace gazebo_sim_link;

TEST(Gzs1GripperCodecTest, GripperStateRoundTripAndRefusals)
{
    FrameOrigin origin;
    origin.sensor_id     = 0u;
    origin.seq           = 42u;
    origin.stamp_mono_ns = 1700000000000LL;

    GripperStateMsg msg;
    msg.status_bits   = kGripperStatusReady | kGripperStatusEnabled | kGripperStatusObjectGrasped;
    msg.kind          = GripperKind::PrismaticParallel;
    msg.position_norm = 0.3448275;
    msg.position_phys = 0.040;
    msg.velocity_phys = 0.0;
    msg.effort_phys   = 7.25;
    msg.min_phys      = 0.020;
    msg.max_phys      = 0.078;

    const auto frame = encodeFrame(origin, msg);
    ASSERT_EQ(frame.size(), kHeaderBytes + kGripperStatePayloadBytes);
    ASSERT_EQ(frameType(frame.data(), frame.size()), static_cast<uint16_t>(MessageType::GripperState));

    std::string why;
    const auto  decoded = decodeGripperState(frame.data(), frame.size(), why);
    ASSERT_TRUE(decoded.has_value()) << why;
    EXPECT_EQ(decoded->header.seq, 42u);
    EXPECT_EQ(decoded->header.stamp_mono_ns, origin.stamp_mono_ns);
    EXPECT_EQ(decoded->payload.status_bits, msg.status_bits);
    EXPECT_EQ(decoded->payload.kind, GripperKind::PrismaticParallel);
    EXPECT_DOUBLE_EQ(decoded->payload.position_norm, msg.position_norm);
    EXPECT_DOUBLE_EQ(decoded->payload.position_phys, msg.position_phys);
    EXPECT_DOUBLE_EQ(decoded->payload.velocity_phys, msg.velocity_phys);
    EXPECT_DOUBLE_EQ(decoded->payload.effort_phys, msg.effort_phys);
    EXPECT_DOUBLE_EQ(decoded->payload.min_phys, msg.min_phys);
    EXPECT_DOUBLE_EQ(decoded->payload.max_phys, msg.max_phys);

    // Unknown status bit must be refused.
    auto bad_bits                 = frame;
    bad_bits[kHeaderBytes + 3u]   = 0x80u;
    EXPECT_FALSE(decodeGripperState(bad_bits.data(), bad_bits.size(), why).has_value());

    // Unknown gripper kind must be refused.
    auto bad_kind                 = frame;
    bad_kind[kHeaderBytes + 4u]   = 9u;
    EXPECT_FALSE(decodeGripperState(bad_kind.data(), bad_kind.size(), why).has_value());

    // Truncated frame must be refused.
    EXPECT_FALSE(decodeGripperState(frame.data(), frame.size() - 4u, why).has_value());
}

TEST(Gzs1GripperCodecTest, GripperCmdRoundTripAndRefusals)
{
    FrameOrigin origin;
    origin.sensor_id     = 0u;
    origin.seq           = 7u;
    origin.stamp_mono_ns = 1700000123456LL;

    for (const auto kind : {GripperCmdKind::Enable, GripperCmdKind::Disable, GripperCmdKind::Stop,
                            GripperCmdKind::MoveNorm, GripperCmdKind::MovePhys,
                            GripperCmdKind::SetEffortLimit, GripperCmdKind::ClearFault})
    {
        GripperCmdMsg cmd;
        cmd.kind            = kind;
        cmd.target          = 0.5;
        cmd.speed_fraction  = 0.8;
        cmd.effort_fraction = 0.6;
        const auto frame    = encodeFrame(origin, cmd);
        ASSERT_EQ(frame.size(), kHeaderBytes + kGripperCmdPayloadBytes);
        ASSERT_EQ(frameType(frame.data(), frame.size()), static_cast<uint16_t>(MessageType::GripperCmd));

        std::string why;
        const auto  dec = decodeGripperCmd(frame.data(), frame.size(), why);
        ASSERT_TRUE(dec.has_value()) << why;
        EXPECT_EQ(dec->payload.kind, kind);
        EXPECT_DOUBLE_EQ(dec->payload.target, 0.5);
        EXPECT_DOUBLE_EQ(dec->payload.speed_fraction, 0.8);
        EXPECT_DOUBLE_EQ(dec->payload.effort_fraction, 0.6);
    }

    // Invalid command kind 0 or 99 must be refused.
    GripperCmdMsg cmd;
    cmd.kind   = GripperCmdKind::Stop;
    auto frame = encodeFrame(origin, cmd);
    frame[kHeaderBytes + 0u] = 0u;
    std::string why;
    EXPECT_FALSE(decodeGripperCmd(frame.data(), frame.size(), why).has_value());
    frame[kHeaderBytes + 0u] = 99u;
    EXPECT_FALSE(decodeGripperCmd(frame.data(), frame.size(), why).has_value());

    // Non-finite target must be refused on decode.
    cmd.kind   = GripperCmdKind::MoveNorm;
    cmd.target = std::numeric_limits<double>::quiet_NaN();
    frame      = encodeFrame(origin, cmd);
    EXPECT_FALSE(decodeGripperCmd(frame.data(), frame.size(), why).has_value());
}

TEST(Gzs1GripperCodecTest, ShortTb3ArmModelIdsAndNonMoveZeroJointCount)
{
    FrameOrigin origin{0u, 1u, 1000LL};
    for (const std::string &model_id : {std::string("openmanip_x"), std::string("so_arm101")})
    {
        ASSERT_LT(model_id.size(), kArmModelIdBytes);
        ArmStateMsg st;
        st.status_bits = kArmStatusReady | kArmStatusEnabled;
        st.model_id    = model_id;
        const std::size_t n = (model_id == "openmanip_x") ? 4u : 5u;
        st.pos_rad.assign(n, 0.1);
        st.vel_rad_s.assign(n, 0.0);
        st.effort_nm.assign(n, 0.2);

        const auto frame = encodeFrame(origin, st);
        std::string why;
        const auto  dec = decodeArmState(frame.data(), frame.size(), why);
        ASSERT_TRUE(dec.has_value()) << why;
        EXPECT_EQ(dec->payload.model_id, model_id);
        EXPECT_EQ(dec->payload.pos_rad.size(), n);
    }

    // Non-move arm command preserves joint_count = 0.
    ArmCmdMsg stop_cmd;
    stop_cmd.kind = ArmCmdKind::Stop;
    const auto stop_frame = encodeFrame(origin, stop_cmd);
    std::string why;
    const auto  dec_stop = decodeArmCmd(stop_frame.data(), stop_frame.size(), why);
    ASSERT_TRUE(dec_stop.has_value()) << why;
    EXPECT_EQ(dec_stop->payload.kind, ArmCmdKind::Stop);
    EXPECT_TRUE(dec_stop->payload.target_rad.empty());
}

}  // namespace
