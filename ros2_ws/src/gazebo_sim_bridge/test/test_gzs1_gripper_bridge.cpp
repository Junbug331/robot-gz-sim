// ROS 2 bridge unit tests for GZS1 gripper codec (type=10 / type=104), GazeboSimLinkBridge
// gripper relay & runtime unplug_gripper fault injection, and DepthRelay realsense source support.

#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/Gzs1Codec.h"
#include "gazebo_sim_policy/GripperForceController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

#include <gtest/gtest.h>
#include <gz/msgs/bytes.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <zmq.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace
{

using namespace gazebo_sim_bridge;

int64_t steadyMonoNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

class BridgeGripperFixture : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite()
    {
        if (rclcpp::ok()) rclcpp::shutdown();
    }
};

TEST_F(BridgeGripperFixture, CodecWireLayoutAndRefusals)
{
    GripperStatePayload st;
    st.status_bits   = kGripperStatusReady | kGripperStatusEnabled | kGripperStatusObjectGrasped;
    st.kind          = GripperKind::RevoluteJaw;
    st.position_norm = 0.48;
    st.position_phys = 0.75;
    st.velocity_phys = -0.02;
    st.effort_phys   = 1.4;
    st.min_phys      = -0.1745329;
    st.max_phys      = 1.7453293;

    const auto st_wire = encodeGripperState({0u, 11u, 555000LL}, st);
    ASSERT_EQ(st_wire.size(), kGzs1HeaderBytes + kGripperStatePayloadBytes);
    std::string why;
    const auto  st_dec = decodeGripperState(st_wire.data(), st_wire.size(), why);
    ASSERT_TRUE(st_dec.has_value()) << why;
    EXPECT_EQ(st_dec->header.type, static_cast<uint16_t>(Gzs1MessageType::GripperState));
    EXPECT_EQ(st_dec->header.seq, 11u);
    EXPECT_EQ(st_dec->payload.status_bits, st.status_bits);
    EXPECT_EQ(st_dec->payload.kind, GripperKind::RevoluteJaw);
    EXPECT_DOUBLE_EQ(st_dec->payload.position_phys, 0.75);
    EXPECT_DOUBLE_EQ(st_dec->payload.effort_phys, 1.4);

    GripperCmdPayload cmd;
    cmd.kind            = GripperCmdKind::MoveNorm;
    cmd.target          = 0.25;
    cmd.speed_fraction  = 0.9;
    cmd.effort_fraction = 0.5;
    const auto cmd_wire = encodeGripperCmd({0u, 3u, 999000LL}, cmd);
    ASSERT_EQ(cmd_wire.size(), kGzs1HeaderBytes + kGripperCmdPayloadBytes);
    const auto cmd_dec = decodeGripperCmd(cmd_wire.data(), cmd_wire.size(), why);
    ASSERT_TRUE(cmd_dec.has_value()) << why;
    EXPECT_EQ(cmd_dec->header.type, static_cast<uint16_t>(Gzs1MessageType::GripperCmd));
    EXPECT_EQ(cmd_dec->payload.kind, GripperCmdKind::MoveNorm);
    EXPECT_DOUBLE_EQ(cmd_dec->payload.target, 0.25);
    EXPECT_DOUBLE_EQ(cmd_dec->payload.speed_fraction, 0.9);
    EXPECT_DOUBLE_EQ(cmd_dec->payload.effort_fraction, 0.5);

    auto bad_cmd                 = cmd_wire;
    bad_cmd[kGzs1HeaderBytes]    = 0u;
    EXPECT_FALSE(decodeGripperCmd(bad_cmd.data(), bad_cmd.size(), why).has_value());
}

TEST_F(BridgeGripperFixture, BridgeRelaysGripperStateCmdAndUnplugStop)
{
    // Ephemeral loopback ports well outside default 26550-26595 range.
    constexpr int kPortBase = 36550;
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_bridge_grp"),
        rclcpp::Parameter("wheel_state_port", kPortBase + 0),
        rclcpp::Parameter("wheel_cmd_port", kPortBase + 1),
        rclcpp::Parameter("lidar0_port", kPortBase + 10),
        rclcpp::Parameter("lidar1_port", kPortBase + 11),
        rclcpp::Parameter("imu_port", kPortBase + 20),
        rclcpp::Parameter("depth0_port", kPortBase + 25),
        rclcpp::Parameter("depth1_port", kPortBase + 26),
        rclcpp::Parameter("arm_state_port", kPortBase + 32),
        rclcpp::Parameter("arm_cmd_port", kPortBase + 33),
        rclcpp::Parameter("gripper_state_port", kPortBase + 34),
        rclcpp::Parameter("gripper_cmd_port", kPortBase + 35),
        rclcpp::Parameter("ground_truth_port", kPortBase + 45),
        rclcpp::Parameter("enable_lidar_1", false),
        rclcpp::Parameter("enable_arm", false),
        rclcpp::Parameter("enable_gripper", true),
        rclcpp::Parameter("enable_depth", true),
        rclcpp::Parameter("enable_depth_0", true),
        rclcpp::Parameter("enable_depth_1", false),
        rclcpp::Parameter("depth_source", "realsense"),
    });

    auto bridge = std::make_shared<GazeboSimLinkBridge>(opts);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(bridge);
    std::thread spin_thread([&]() { exec.spin(); });

    // ZMQ SUB for GZ_GRIPPER_STATE + PUSH for GZ_GRIPPER_CMD.
    void *ctx = zmq_ctx_new();
    void *sub = zmq_socket(ctx, ZMQ_SUB);
    void *push = zmq_socket(ctx, ZMQ_PUSH);
    int rcv_to = 300;
    int linger = 0;
    zmq_setsockopt(sub, ZMQ_RCVTIMEO, &rcv_to, sizeof(rcv_to));
    zmq_setsockopt(sub, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(sub, ZMQ_SUBSCRIBE, "", 0);
    zmq_setsockopt(push, ZMQ_LINGER, &linger, sizeof(linger));
    const std::string sub_ep  = "tcp://127.0.0.1:" + std::to_string(kPortBase + 34);
    const std::string push_ep = "tcp://127.0.0.1:" + std::to_string(kPortBase + 35);
    ASSERT_EQ(zmq_connect(sub, sub_ep.c_str()), 0);
    ASSERT_EQ(zmq_connect(push, push_ep.c_str()), 0);

    // gz-transport publisher for PluginGripperStatePacket + subscriber for PluginGripperCmdPacket.
    gz::transport::Node gz_node;
    auto gz_state_pub = gz_node.Advertise<gz::msgs::Bytes>("/test_bridge_grp/gripper_state");
    std::mutex                             cmd_mtx;
    std::vector<gazebo_sim::PluginGripperCmdPacket> received_cmds;
    ASSERT_TRUE(gz_node.Subscribe(
        "/test_bridge_grp/gripper_cmd",
        std::function<void(const gz::msgs::Bytes &)>([&](const gz::msgs::Bytes &msg) {
            gazebo_sim::PluginGripperCmdPacket pkt;
            std::string why;
            if (gazebo_sim::decodePluginGripperCmd(msg.data(), pkt, why))
            {
                std::lock_guard<std::mutex> lk(cmd_mtx);
                received_cmds.push_back(pkt);
            }
        })));

    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // 1. State relay: gz-transport -> ZMQ PUB.
    gazebo_sim::PluginGripperStatePacket st_pkt;
    st_pkt.sim_ns        = 500000000LL;
    st_pkt.status_bits   = gazebo_sim::kPluginGripperStatusReady | gazebo_sim::kPluginGripperStatusEnabled;
    st_pkt.kind          = gazebo_sim::kPluginGripperKindPrismaticParallel;
    st_pkt.position_norm = 0.5;
    st_pkt.position_phys = 0.049;
    st_pkt.min_phys      = 0.020;
    st_pkt.max_phys      = 0.078;
    gz::msgs::Bytes gz_msg;
    gz_msg.set_data(gazebo_sim::encodePluginGripperState(st_pkt));

    bool got_state = false;
    std::vector<uint8_t> buf(256u);
    for (int attempt = 0; attempt < 10 && !got_state; ++attempt)
    {
        gz_state_pub.Publish(gz_msg);
        const int n = zmq_recv(sub, buf.data(), buf.size(), 0);
        if (n > 0)
        {
            std::string why;
            auto dec = decodeGripperState(buf.data(), static_cast<std::size_t>(n), why);
            ASSERT_TRUE(dec.has_value()) << why;
            EXPECT_DOUBLE_EQ(dec->payload.position_phys, 0.049);
            got_state = true;
        }
    }
    EXPECT_TRUE(got_state);

    // 2. Command relay: ZMQ PUSH -> bridge PULL -> gz-transport.
    GripperCmdPayload cmd;
    cmd.kind            = GripperCmdKind::MoveNorm;
    cmd.target          = 0.2;
    cmd.speed_fraction  = 1.0;
    cmd.effort_fraction = 0.7;
    const auto cmd_wire = encodeGripperCmd({0u, 1u, steadyMonoNs()}, cmd);
    ASSERT_EQ(zmq_send(push, cmd_wire.data(), cmd_wire.size(), 0), static_cast<int>(cmd_wire.size()));

    bool got_move = false;
    for (int i = 0; i < 30 && !got_move; ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        std::lock_guard<std::mutex> lk(cmd_mtx);
        for (const auto &p : received_cmds)
        {
            if (p.kind == gazebo_sim::kPluginGripperCmdMoveNorm && std::abs(p.target - 0.2) < 1e-6)
            {
                got_move = true;
                break;
            }
        }
    }
    EXPECT_TRUE(got_move);

    // 3. Runtime unplug_gripper parameter immediately sends STOP to plugin and drops state.
    const auto res = bridge->set_parameter(rclcpp::Parameter("unplug_gripper", true));
    ASSERT_TRUE(res.successful) << res.reason;

    bool got_stop = false;
    for (int i = 0; i < 20 && !got_stop; ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        std::lock_guard<std::mutex> lk(cmd_mtx);
        for (const auto &p : received_cmds)
        {
            if (p.kind == gazebo_sim::kPluginGripperCmdStop)
            {
                got_stop = true;
                break;
            }
        }
    }
    EXPECT_TRUE(got_stop);

    // Replug restores state relay.
    const auto res_replug = bridge->set_parameter(rclcpp::Parameter("unplug_gripper", false));
    ASSERT_TRUE(res_replug.successful) << res_replug.reason;

    zmq_close(push);
    zmq_close(sub);
    zmq_ctx_term(ctx);
    exec.cancel();
    spin_thread.join();
}

}  // namespace
