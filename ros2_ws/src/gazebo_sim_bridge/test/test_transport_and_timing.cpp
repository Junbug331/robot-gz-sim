// ROS 2 integration unit tests for ImuNoiseDelayNode (entropy/explicit seeds + sub-ms release
// thread timing), D455DepthProcessorNode (QoS compatibility with SensorDataQoS & RELIABLE
// subscribers + entropy/explicit uint32 seeds), and GazeboSimLinkBridge callback-group isolation.

#include "gazebo_sim_bridge/D455DepthProcessorNode.h"
#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/Gzs1CameraCodec.h"
#include "gazebo_sim_bridge/Gzs1ExtCodec.h"
#include "gazebo_sim_bridge/ImuNoiseDelayNode.h"
#include "gazebo_sim_bridge/Ros2StandardAdapterNode.h"
#include "gazebo_sim_policy/PluginWireCodec.h"
#include "gazebo_sim_policy/SimStepProtocol.h"

#include <gtest/gtest.h>
#include <gz/msgs/model.pb.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <zmq.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{

class Ros2Fixture : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok())
        {
            rclcpp::init(0, nullptr);
        }
    }

    static void TearDownTestSuite()
    {
        if (rclcpp::ok()) rclcpp::shutdown();
    }
};

TEST_F(Ros2Fixture, ImuNoiseDelayNodeEntropySeedsExplicitReplayAndSubMsReleaseJitter)
{
    using Clock = std::chrono::steady_clock;

    // 1. Default seed=0 draws distinct non-zero entropy seeds across instances.
    rclcpp::NodeOptions opt_ent1;
    opt_ent1.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_imu_ent1/raw"),
        rclcpp::Parameter("out_topic", "/test_imu_ent1/out"),
        rclcpp::Parameter("fault_topic", "/test_imu_ent1/fault"),
        rclcpp::Parameter("noise_seed", int64_t{0}),
    });
    rclcpp::NodeOptions opt_ent2;
    opt_ent2.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_imu_ent2/raw"),
        rclcpp::Parameter("out_topic", "/test_imu_ent2/out"),
        rclcpp::Parameter("fault_topic", "/test_imu_ent2/fault"),
        rclcpp::Parameter("noise_seed", int64_t{0}),
    });
    auto node_ent1 = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(opt_ent1);
    auto node_ent2 = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(opt_ent2);
    EXPECT_NE(node_ent1->resolvedNoiseSeed(), 0u);
    EXPECT_NE(node_ent2->resolvedNoiseSeed(), 0u);
    EXPECT_NE(node_ent1->resolvedNoiseSeed(), node_ent2->resolvedNoiseSeed());
    EXPECT_NE(node_ent1->resolvedJitterSeed(), node_ent2->resolvedJitterSeed());

    // 2. Explicit seed > 0 replays deterministically and sub-ms release thread has < 0.5 ms jitter.
    rclcpp::NodeOptions opt_timing;
    opt_timing.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_imu_timing/raw"),
        rclcpp::Parameter("out_topic", "/test_imu_timing/out"),
        rclcpp::Parameter("fault_topic", "/test_imu_timing/fault"),
        rclcpp::Parameter("noise_seed", int64_t{424242}),
        rclcpp::Parameter("stamp_latency_s", 0.011),
        rclcpp::Parameter("latency_jitter_s", 0.0),
    });
    auto imu_node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(opt_timing);
    EXPECT_EQ(imu_node->resolvedNoiseSeed(), 424242u);

    auto driver = std::make_shared<rclcpp::Node>("test_imu_timing_driver");
    auto raw_pub = driver->create_publisher<sensor_msgs::msg::Imu>("/test_imu_timing/raw", rclcpp::SensorDataQoS());

    std::mutex                                  mtx;
    std::condition_variable                     cv;
    std::vector<Clock::time_point>              recv_times;
    std::vector<double>                         recv_gz;
    constexpr std::size_t                       kCount = 35u;
    auto sub = driver->create_subscription<sensor_msgs::msg::Imu>(
        "/test_imu_timing/out", rclcpp::SensorDataQoS(),
        [&](const sensor_msgs::msg::Imu::SharedPtr msg) {
            const auto now = Clock::now();
            std::lock_guard<std::mutex> lock(mtx);
            recv_times.push_back(now);
            recv_gz.push_back(msg->angular_velocity.z);
            if (recv_times.size() >= kCount) cv.notify_one();
        });

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(imu_node);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });

    // Wait briefly for discovery.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    sensor_msgs::msg::Imu sample;
    sample.linear_acceleration.z = 9.80665;
    sample.orientation.w         = 1.0;
    const auto start_tp          = Clock::now();
    for (std::size_t i = 0; i < kCount; ++i)
    {
        std::this_thread::sleep_until(start_tp + i * std::chrono::milliseconds(10));
        raw_pub->publish(sample);
    }

    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(5), [&]() { return recv_times.size() >= kCount; }))
            << "received only " << recv_times.size() << "/" << kCount << " IMU messages";
    }

    exec.cancel();
    spin_thread.join();

    // Drop the first 3 warmup samples to ignore initial DDS/Zenoh discovery latency.
    std::vector<double> dts_ms;
    for (std::size_t i = 4u; i < kCount; ++i)
    {
        dts_ms.push_back(std::chrono::duration<double, std::milli>(recv_times[i] - recv_times[i - 1u]).count());
    }
    double mean_ms = 0.0;
    for (double v : dts_ms) mean_ms += v;
    mean_ms /= static_cast<double>(dts_ms.size());
    double var_ms = 0.0;
    for (double v : dts_ms) var_ms += (v - mean_ms) * (v - mean_ms);
    const double std_ms = std::sqrt(var_ms / static_cast<double>(dts_ms.size()));
    EXPECT_NEAR(mean_ms, 10.0, 0.8);
    EXPECT_LT(std_ms, 0.5) << "IMU release interval std dev=" << std_ms << " ms";
}

TEST_F(Ros2Fixture, ImuNoiseDelayNodeBurstJitterMaintainsStrictFifoMonotonicOrder)
{
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_imu_fifo/raw"),
        rclcpp::Parameter("out_topic", "/test_imu_fifo/out"),
        rclcpp::Parameter("fault_topic", "/test_imu_fifo/fault"),
        rclcpp::Parameter("reset_topic", "/test_imu_fifo/reset"),
        rclcpp::Parameter("noise_seed", int64_t{13579}),
        rclcpp::Parameter("jitter_seed", int64_t{24680}),
        rclcpp::Parameter("stamp_latency_s", 0.012),
        rclcpp::Parameter("latency_jitter_s", 0.006),
    });
    auto imu_node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(opt);

    auto driver    = std::make_shared<rclcpp::Node>("test_imu_fifo_driver");
    auto raw_pub   = driver->create_publisher<sensor_msgs::msg::Imu>("/test_imu_fifo/raw", rclcpp::QoS(600).reliable());
    auto reset_pub = driver->create_publisher<std_msgs::msg::Empty>("/test_imu_fifo/reset", rclcpp::QoS(10).reliable());

    struct RecvSample
    {
        int64_t stamp_ns = 0;
        int64_t seq      = -1;
    };
    std::mutex              mtx;
    std::condition_variable cv;
    std::vector<RecvSample> received;
    auto sub = driver->create_subscription<sensor_msgs::msg::Imu>(
        "/test_imu_fifo/out", rclcpp::QoS(600).reliable(),
        [&](const sensor_msgs::msg::Imu::SharedPtr msg) {
            const int64_t stamp_ns = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
                                     static_cast<int64_t>(msg->header.stamp.nanosec);
            const int64_t seq = static_cast<int64_t>(std::llround(msg->angular_velocity_covariance[0]));
            std::lock_guard<std::mutex> lock(mtx);
            received.push_back(RecvSample{stamp_ns, seq});
            cv.notify_all();
        });

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(imu_node);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });

    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Push 520 jittered samples in tight bursts of 4 (0 us intra-burst gap, 2 ms inter-burst gap,
    // 6 ms jitter std dev) so negative jitter routinely follows positive jitter inside bursts.
    constexpr std::size_t kMinExpected = 500u;
    constexpr int         kBursts      = 130;
    constexpr int         kBurstSize   = 4;
    sensor_msgs::msg::Imu sample;
    sample.linear_acceleration.z = 9.80665;
    sample.orientation.w         = 1.0;
    int seq_id = 0;
    for (int b = 0; b < kBursts; ++b)
    {
        for (int k = 0; k < kBurstSize; ++k)
        {
            sample.angular_velocity_covariance[0] = static_cast<double>(seq_id++);
            raw_pub->publish(sample);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    std::vector<RecvSample> batch1;
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(5), [&]() { return received.size() >= kMinExpected; }))
            << "received only " << received.size() << "/" << kMinExpected << " jittered burst IMU samples";
        batch1 = received;
    }

    ASSERT_GE(batch1.size(), kMinExpected);
    for (std::size_t i = 1u; i < batch1.size(); ++i)
    {
        EXPECT_GT(batch1[i].stamp_ns, batch1[i - 1u].stamp_ns)
            << "backward/duplicate IMU timestamp at index " << i;
        EXPECT_GT(batch1[i].seq, batch1[i - 1u].seq)
            << "out-of-order FIFO release at index " << i << " (seq " << batch1[i].seq
            << " after " << batch1[i - 1u].seq << ")";
    }

    // Reset clears last_release_tp_ and last_out_stamp_ns_; subsequent burst resumes monotonically.
    reset_pub->publish(std_msgs::msg::Empty{});
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    {
        std::lock_guard<std::mutex> lock(mtx);
        received.clear();
    }
    for (int b = 0; b < 5; ++b)
    {
        for (int k = 0; k < 4; ++k)
        {
            sample.angular_velocity_covariance[0] = static_cast<double>(1000 + b * 4 + k);
            raw_pub->publish(sample);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    std::vector<RecvSample> batch2;
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(3), [&]() { return received.size() >= 15u; }))
            << "received only " << received.size() << "/15 post-reset IMU samples";
        batch2 = received;
    }

    exec.cancel();
    spin_thread.join();

    ASSERT_GE(batch2.size(), 15u);
    for (std::size_t i = 1u; i < batch2.size(); ++i)
    {
        EXPECT_GT(batch2[i].stamp_ns, batch2[i - 1u].stamp_ns);
        EXPECT_GT(batch2[i].seq, batch2[i - 1u].seq);
    }
}

TEST_F(Ros2Fixture, D455DepthProcessorMatchesBothBestEffortAndReliableSubscribersAndHighUint32Seeds)
{
    rclcpp::NodeOptions opt_a;
    opt_a.parameter_overrides({
        rclcpp::Parameter("topic_ns", "/test_d455_qos"),
        rclcpp::Parameter("rng_seed", int64_t{3000000000}),  // > INT32_MAX verifies uint32 range without overflow
    });
    auto proc_a = std::make_shared<gazebo_sim_bridge::D455DepthProcessorNode>(opt_a);
    EXPECT_EQ(proc_a->resolvedSeed(), 3000000000u);

    rclcpp::NodeOptions opt_ent1;
    opt_ent1.parameter_overrides({
        rclcpp::Parameter("topic_ns", "/test_d455_ent1"),
        rclcpp::Parameter("rng_seed", int64_t{0}),
    });
    rclcpp::NodeOptions opt_ent2;
    opt_ent2.parameter_overrides({
        rclcpp::Parameter("topic_ns", "/test_d455_ent2"),
        rclcpp::Parameter("rng_seed", int64_t{0}),
    });
    auto proc_e1 = std::make_shared<gazebo_sim_bridge::D455DepthProcessorNode>(opt_ent1);
    auto proc_e2 = std::make_shared<gazebo_sim_bridge::D455DepthProcessorNode>(opt_ent2);
    EXPECT_NE(proc_e1->resolvedSeed(), 0u);
    EXPECT_NE(proc_e2->resolvedSeed(), 0u);
    EXPECT_NE(proc_e1->resolvedSeed(), proc_e2->resolvedSeed());

    auto tester = std::make_shared<rclcpp::Node>("test_d455_qos_driver");
    auto raw_pub = tester->create_publisher<sensor_msgs::msg::Image>("/test_d455_qos/gz_depth_raw",
                                                                     rclcpp::SensorDataQoS());

    std::mutex              mtx;
    std::condition_variable cv;
    int                     best_effort_count = 0;
    int                     reliable_count    = 0;
    auto sub_be = tester->create_subscription<sensor_msgs::msg::Image>(
        "/test_d455_qos/depth/image_rect_raw", rclcpp::SensorDataQoS(),
        [&](const sensor_msgs::msg::Image::SharedPtr msg) {
            if (msg->encoding != "16UC1") return;
            std::lock_guard<std::mutex> lock(mtx);
            ++best_effort_count;
            cv.notify_one();
        });
    auto sub_rel = tester->create_subscription<sensor_msgs::msg::Image>(
        "/test_d455_qos/depth/image_rect_raw", rclcpp::QoS(10).reliable(),
        [&](const sensor_msgs::msg::Image::SharedPtr msg) {
            if (msg->encoding != "16UC1") return;
            std::lock_guard<std::mutex> lock(mtx);
            ++reliable_count;
            cv.notify_one();
        });

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(proc_a);
    exec.add_node(tester);
    std::thread spin_thread([&]() { exec.spin(); });

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    sensor_msgs::msg::Image raw;
    raw.width        = 16u;
    raw.height       = 12u;
    raw.encoding     = "32FC1";
    raw.is_bigendian = 0u;
    raw.step         = raw.width * sizeof(float);
    std::vector<float> px(raw.width * raw.height, 2.0f);
    raw.data.resize(px.size() * sizeof(float));
    std::memcpy(raw.data.data(), px.data(), raw.data.size());

    for (int i = 0; i < 10; ++i)
    {
        raw_pub->publish(raw);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        std::lock_guard<std::mutex> lock(mtx);
        if (best_effort_count > 0 && reliable_count > 0) break;
    }

    {
        std::unique_lock<std::mutex> lock(mtx);
        cv.wait_for(lock, std::chrono::seconds(2), [&]() { return best_effort_count > 0 && reliable_count > 0; });
    }
    exec.cancel();
    spin_thread.join();

    EXPECT_GT(best_effort_count, 0) << "SensorDataQoS (BEST_EFFORT) subscriber missed D455 depth";
    EXPECT_GT(reliable_count, 0) << "RELIABLE subscriber missed D455 depth";
}

TEST_F(Ros2Fixture, GazeboSimLinkBridgeIsolatesFiveMutuallyExclusiveCallbackGroups)
{
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_bridge_mt"),
        rclcpp::Parameter("wheel_state_port", 36550),
        rclcpp::Parameter("wheel_cmd_port", 36551),
        rclcpp::Parameter("lidar0_port", 36560),
        rclcpp::Parameter("imu_port", 36570),
        rclcpp::Parameter("ground_truth_port", 36595),
        rclcpp::Parameter("depth0_port", 36575),
        rclcpp::Parameter("depth1_port", 36576),
        rclcpp::Parameter("enable_depth", true),
        rclcpp::Parameter("depth_source", "d455"),
        rclcpp::Parameter("depth_width", 640),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(opts);

    const std::vector<rclcpp::CallbackGroup::SharedPtr> groups = {
        bridge->depthCallbackGroup(0u),
        bridge->depthCallbackGroup(1u),
        bridge->imuCallbackGroup(),
        bridge->cmdCallbackGroup(),
        bridge->serviceCallbackGroup(),
    };
    std::set<const rclcpp::CallbackGroup *> unique_ptrs;
    for (const auto &g : groups)
    {
        ASSERT_NE(g, nullptr);
        EXPECT_EQ(g->type(), rclcpp::CallbackGroupType::MutuallyExclusive);
        EXPECT_TRUE(unique_ptrs.insert(g.get()).second);
    }
}

TEST_F(Ros2Fixture, DepthRelayRequiresValidCameraInfoAndEncodesPinholeIntrinsics)
{
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_depth_pinhole"),
        rclcpp::Parameter("wheel_state_port", 37550),
        rclcpp::Parameter("wheel_cmd_port", 37551),
        rclcpp::Parameter("lidar0_port", 37560),
        rclcpp::Parameter("imu_port", 37570),
        rclcpp::Parameter("ground_truth_port", 37595),
        rclcpp::Parameter("depth0_port", 37575),
        rclcpp::Parameter("depth1_port", 37576),
        rclcpp::Parameter("enable_depth", true),
        rclcpp::Parameter("depth_source", "d455"),
        rclcpp::Parameter("depth_width", 640),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(opts);
    auto driver = std::make_shared<rclcpp::Node>("test_depth_pinhole_driver");
    auto info_pub = driver->create_publisher<sensor_msgs::msg::CameraInfo>(
        "/test_depth_pinhole/front_d455/depth/camera_info", rclcpp::QoS(2).reliable());
    auto img_pub = driver->create_publisher<sensor_msgs::msg::Image>(
        "/test_depth_pinhole/front_d455/depth/image_rect_raw", rclcpp::QoS(2).reliable());

    void *zctx = zmq_ctx_new();
    ASSERT_NE(zctx, nullptr);
    void *zsub = zmq_socket(zctx, ZMQ_SUB);
    ASSERT_NE(zsub, nullptr);
    const int linger = 0;
    zmq_setsockopt(zsub, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(zsub, ZMQ_SUBSCRIBE, "", 0);
    ASSERT_EQ(zmq_connect(zsub, "tcp://127.0.0.1:37575"), 0);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(bridge);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    sensor_msgs::msg::Image img;
    img.header.frame_id = "front_d455_depth_optical_frame";
    img.width           = 640u;
    img.height          = 480u;
    img.encoding        = "16UC1";
    img.is_bigendian    = 0u;
    img.step            = 640u * 2u;
    img.data.assign(640u * 480u * 2u, 0u);
    const uint16_t sample_mm = 1234u;
    std::memcpy(img.data.data(), &sample_mm, sizeof(sample_mm));

    // 1. Without CameraInfo, image must be dropped (no nominal-lens substitution).
    img_pub->publish(img);
    zmq_pollitem_t item{zsub, 0, ZMQ_POLLIN, 0};
    EXPECT_EQ(zmq_poll(&item, 1, 150), 0);

    // 2. With NaN CameraInfo, image must still be dropped.
    sensor_msgs::msg::CameraInfo bad_info;
    bad_info.header.frame_id = "front_d455_depth_optical_frame";
    bad_info.width           = 640u;
    bad_info.height          = 480u;
    bad_info.k               = {std::numeric_limits<double>::quiet_NaN(), 0.0, 320.0, 0.0, 415.0, 240.0, 0.0, 0.0, 1.0};
    bad_info.p               = {std::numeric_limits<double>::quiet_NaN(), 0.0, 320.0, 0.0, 0.0, 415.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    info_pub->publish(bad_info);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    img_pub->publish(img);
    EXPECT_EQ(zmq_poll(&item, 1, 150), 0);

    // 3. With valid CameraInfo, bridge emits encoding_id=2 with exact rectified pinhole intrinsics.
    sensor_msgs::msg::CameraInfo good_info;
    good_info.header.frame_id = "front_d455_depth_optical_frame";
    good_info.width           = 640u;
    good_info.height          = 480u;
    good_info.k               = {416.5, 0.0, 319.25, 0.0, 417.25, 239.75, 0.0, 0.0, 1.0};
    good_info.p               = {416.5, 0.0, 319.25, 0.0, 0.0, 417.25, 239.75, 0.0, 0.0, 0.0, 1.0, 0.0};
    info_pub->publish(good_info);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    std::vector<uint8_t> received;
    for (int i = 0; i < 10 && received.empty(); ++i)
    {
        img_pub->publish(img);
        if (zmq_poll(&item, 1, 100) > 0 && (item.revents & ZMQ_POLLIN))
        {
            zmq_msg_t msg;
            zmq_msg_init(&msg);
            if (zmq_msg_recv(&msg, zsub, ZMQ_DONTWAIT) > 0)
            {
                const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&msg));
                received.assign(ptr, ptr + zmq_msg_size(&msg));
            }
            zmq_msg_close(&msg);
        }
    }

    exec.cancel();
    spin_thread.join();
    zmq_close(zsub);
    zmq_ctx_term(zctx);

    ASSERT_EQ(received.size(), 32u + gazebo_sim_bridge::kGzs1DepthPinholePayloadHeaderBytes + 640u * 480u * 2u);
    uint32_t w = 0, h = 0, enc = 0, res = 0;
    std::memcpy(&w, received.data() + 32u, 4u);
    std::memcpy(&h, received.data() + 36u, 4u);
    std::memcpy(&enc, received.data() + 40u, 4u);
    std::memcpy(&res, received.data() + 44u, 4u);
    EXPECT_EQ(w, 640u);
    EXPECT_EQ(h, 480u);
    EXPECT_EQ(enc, gazebo_sim_bridge::kGzs1DepthEncoding16UC1MmPinhole);
    EXPECT_EQ(res, 0u);
    double fx = 0, fy = 0, cx = 0, cy = 0;
    int64_t cap_ns = 0, hdr_ns = 0;
    std::memcpy(&hdr_ns, received.data() + 16u, 8u);
    std::memcpy(&fx, received.data() + 48u, 8u);
    std::memcpy(&fy, received.data() + 56u, 8u);
    std::memcpy(&cx, received.data() + 64u, 8u);
    std::memcpy(&cy, received.data() + 72u, 8u);
    std::memcpy(&cap_ns, received.data() + 80u, 8u);
    EXPECT_DOUBLE_EQ(fx, 416.5);
    EXPECT_DOUBLE_EQ(fy, 417.25);
    EXPECT_DOUBLE_EQ(cx, 319.25);
    EXPECT_DOUBLE_EQ(cy, 239.75);
    EXPECT_GT(cap_ns, 0);
    EXPECT_LE(cap_ns, hdr_ns);
}

TEST_F(Ros2Fixture, DepthRelayHonorsCustomRosNsAndDimensionsAndRejectsInvalidParams)
{
    const auto make_opts = [](std::vector<rclcpp::Parameter> extra) {
        std::vector<rclcpp::Parameter> params = {
            rclcpp::Parameter("bind_host", "127.0.0.1"),
            rclcpp::Parameter("topic_prefix", "/test_depth_custom"),
            rclcpp::Parameter("wheel_state_port", 38550),
            rclcpp::Parameter("wheel_cmd_port", 38551),
            rclcpp::Parameter("lidar0_port", 38560),
            rclcpp::Parameter("imu_port", 38570),
            rclcpp::Parameter("ground_truth_port", 38595),
            rclcpp::Parameter("depth0_port", 38575),
            rclcpp::Parameter("depth1_port", 38576),
            rclcpp::Parameter("enable_depth", true),
        };
        params.insert(params.end(), extra.begin(), extra.end());
        rclcpp::NodeOptions opts;
        opts.parameter_overrides(params);
        return opts;
    };

    // 1. Reject invalid ROS namespaces, Gazebo topics, and depth dimensions fail-closed.
    const std::vector<std::vector<rclcpp::Parameter>> invalid_cases = {
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("depth0_ros_ns", "")},
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("depth0_ros_ns", "front/d455")},
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("depth1_ros_ns", "/back_d455")},
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("depth0_ros_ns", "same_ns"),
         rclcpp::Parameter("depth1_ros_ns", "same_ns")},
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("enable_depth_0", false),
         rclcpp::Parameter("enable_depth_1", false)},
        {rclcpp::Parameter("depth_source", "analytic"), rclcpp::Parameter("depth0_gz_topic", "depth_0/image")},
        {rclcpp::Parameter("depth_source", "analytic"), rclcpp::Parameter("depth1_gz_topic", "")},
        {rclcpp::Parameter("depth_source", "analytic"), rclcpp::Parameter("depth0_gz_topic", "/same/depth"),
         rclcpp::Parameter("depth1_gz_topic", "/same/depth")},
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("depth_height", 0)},
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("depth_height", 2049)},
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("depth_width", 0)},
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("depth_width", 4097)},
        {rclcpp::Parameter("depth_source", "d455"), rclcpp::Parameter("depth_width", 3000),
         rclcpp::Parameter("depth_height", 2000)},
    };
    for (const auto &bad : invalid_cases)
    {
        EXPECT_THROW(std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts(bad)), std::invalid_argument);
    }

    // 2. Honor custom depth0_ros_ns / depth1_ros_ns and custom 320x240 dimensions.
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts({
        rclcpp::Parameter("depth_source", "d455"),
        rclcpp::Parameter("depth0_ros_ns", "custom_front"),
        rclcpp::Parameter("depth1_ros_ns", "custom_rear"),
        rclcpp::Parameter("depth_width", 320),
        rclcpp::Parameter("depth_height", 240),
    }));
    auto driver = std::make_shared<rclcpp::Node>("test_depth_custom_driver");
    auto info0_pub = driver->create_publisher<sensor_msgs::msg::CameraInfo>(
        "/test_depth_custom/custom_front/depth/camera_info", rclcpp::QoS(2).reliable());
    auto img0_pub = driver->create_publisher<sensor_msgs::msg::Image>(
        "/test_depth_custom/custom_front/depth/image_rect_raw", rclcpp::QoS(2).reliable());
    auto info1_pub = driver->create_publisher<sensor_msgs::msg::CameraInfo>(
        "/test_depth_custom/custom_rear/depth/camera_info", rclcpp::QoS(2).reliable());
    auto img1_pub = driver->create_publisher<sensor_msgs::msg::Image>(
        "/test_depth_custom/custom_rear/depth/image_rect_raw", rclcpp::QoS(2).reliable());

    void *zctx = zmq_ctx_new();
    ASSERT_NE(zctx, nullptr);
    const auto make_sub = [&](const char *endpoint) {
        void *s = zmq_socket(zctx, ZMQ_SUB);
        EXPECT_NE(s, nullptr);
        const int linger = 0;
        zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
        zmq_setsockopt(s, ZMQ_SUBSCRIBE, "", 0);
        EXPECT_EQ(zmq_connect(s, endpoint), 0);
        return s;
    };
    void *zsub0 = make_sub("tcp://127.0.0.1:38575");
    void *zsub1 = make_sub("tcp://127.0.0.1:38576");

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(bridge);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    const auto make_info = [](const std::string &frame_id, uint32_t w, uint32_t h, double fx, double fy, double cx,
                              double cy) {
        sensor_msgs::msg::CameraInfo info;
        info.header.frame_id = frame_id;
        info.width           = w;
        info.height          = h;
        info.k               = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
        info.p               = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
        return info;
    };
    const auto make_img = [](const std::string &frame_id, uint32_t w, uint32_t h, uint16_t sample_mm) {
        sensor_msgs::msg::Image img;
        img.header.frame_id = frame_id;
        img.width           = w;
        img.height          = h;
        img.encoding        = "16UC1";
        img.is_bigendian    = 0u;
        img.step            = w * 2u;
        img.data.assign(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 2u, 0u);
        std::memcpy(img.data.data(), &sample_mm, sizeof(sample_mm));
        return img;
    };

    zmq_pollitem_t item0{zsub0, 0, ZMQ_POLLIN, 0};
    zmq_pollitem_t item1{zsub1, 0, ZMQ_POLLIN, 0};

    // Mismatched frame_id must be refused.
    info0_pub->publish(make_info("front_d455_depth_optical_frame", 320u, 240u, 210.5, 211.25, 159.5, 119.5));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    img0_pub->publish(make_img("front_d455_depth_optical_frame", 320u, 240u, 1500u));
    EXPECT_EQ(zmq_poll(&item0, 1, 150), 0);

    // Mismatched height (480 vs configured 240) must be refused.
    info0_pub->publish(make_info("custom_front_depth_optical_frame", 320u, 480u, 210.5, 211.25, 159.5, 239.5));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    img0_pub->publish(make_img("custom_front_depth_optical_frame", 320u, 480u, 1500u));
    EXPECT_EQ(zmq_poll(&item0, 1, 150), 0);

    // Matching custom_front 320x240 CameraInfo + Image relays on depth0_port.
    info0_pub->publish(make_info("custom_front_depth_optical_frame", 320u, 240u, 210.5, 211.25, 159.5, 119.5));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const auto           good_img0 = make_img("custom_front_depth_optical_frame", 320u, 240u, 2345u);
    std::vector<uint8_t> recv0;
    for (int i = 0; i < 10 && recv0.empty(); ++i)
    {
        img0_pub->publish(good_img0);
        if (zmq_poll(&item0, 1, 100) > 0 && (item0.revents & ZMQ_POLLIN))
        {
            zmq_msg_t msg;
            zmq_msg_init(&msg);
            if (zmq_msg_recv(&msg, zsub0, ZMQ_DONTWAIT) > 0)
            {
                const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&msg));
                recv0.assign(ptr, ptr + zmq_msg_size(&msg));
            }
            zmq_msg_close(&msg);
        }
    }

    // Drain any in-flight retry copy of good_img0 before testing mismatched-height drop.
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    while (zmq_poll(&item0, 1, 0) > 0 && (item0.revents & ZMQ_POLLIN))
    {
        zmq_msg_t drain;
        zmq_msg_init(&drain);
        (void)zmq_msg_recv(&drain, zsub0, ZMQ_DONTWAIT);
        zmq_msg_close(&drain);
    }

    // Mismatched image height after valid CameraInfo must still be dropped.
    img0_pub->publish(make_img("custom_front_depth_optical_frame", 320u, 239u, 2345u));
    EXPECT_EQ(zmq_poll(&item0, 1, 150), 0);

    // Matching custom_rear 320x240 CameraInfo + Image relays on depth1_port.
    info1_pub->publish(make_info("custom_rear_depth_optical_frame", 320u, 240u, 212.0, 213.0, 160.0, 120.0));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const auto           good_img1 = make_img("custom_rear_depth_optical_frame", 320u, 240u, 3456u);
    std::vector<uint8_t> recv1;
    for (int i = 0; i < 10 && recv1.empty(); ++i)
    {
        img1_pub->publish(good_img1);
        if (zmq_poll(&item1, 1, 100) > 0 && (item1.revents & ZMQ_POLLIN))
        {
            zmq_msg_t msg;
            zmq_msg_init(&msg);
            if (zmq_msg_recv(&msg, zsub1, ZMQ_DONTWAIT) > 0)
            {
                const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&msg));
                recv1.assign(ptr, ptr + zmq_msg_size(&msg));
            }
            zmq_msg_close(&msg);
        }
    }

    exec.cancel();
    spin_thread.join();
    zmq_close(zsub0);
    zmq_close(zsub1);
    zmq_ctx_term(zctx);

    const std::size_t expected_frame_bytes =
        32u + gazebo_sim_bridge::kGzs1DepthPinholePayloadHeaderBytes + 320u * 240u * 2u;
    ASSERT_EQ(recv0.size(), expected_frame_bytes);
    ASSERT_EQ(recv1.size(), expected_frame_bytes);

    const auto check_frame = [](const std::vector<uint8_t> &buf, uint16_t exp_sid, double exp_fx, double exp_fy,
                                double exp_cx, double exp_cy, uint16_t exp_px0) {
        uint16_t sid = 0;
        uint32_t w = 0, h = 0, enc = 0;
        double   fx = 0, fy = 0, cx = 0, cy = 0;
        uint16_t px0 = 0;
        std::memcpy(&sid, buf.data() + 8u, 2u);
        std::memcpy(&w, buf.data() + 32u, 4u);
        std::memcpy(&h, buf.data() + 36u, 4u);
        std::memcpy(&enc, buf.data() + 40u, 4u);
        std::memcpy(&fx, buf.data() + 48u, 8u);
        std::memcpy(&fy, buf.data() + 56u, 8u);
        std::memcpy(&cx, buf.data() + 64u, 8u);
        std::memcpy(&cy, buf.data() + 72u, 8u);
        std::memcpy(&px0, buf.data() + 32u + gazebo_sim_bridge::kGzs1DepthPinholePayloadHeaderBytes, 2u);
        EXPECT_EQ(sid, exp_sid);
        EXPECT_EQ(w, 320u);
        EXPECT_EQ(h, 240u);
        EXPECT_EQ(enc, gazebo_sim_bridge::kGzs1DepthEncoding16UC1MmPinhole);
        EXPECT_DOUBLE_EQ(fx, exp_fx);
        EXPECT_DOUBLE_EQ(fy, exp_fy);
        EXPECT_DOUBLE_EQ(cx, exp_cx);
        EXPECT_DOUBLE_EQ(cy, exp_cy);
        EXPECT_EQ(px0, exp_px0);
    };
    check_frame(recv0, 0u, 210.5, 211.25, 159.5, 119.5, 2345u);
    check_frame(recv1, 1u, 212.0, 213.0, 160.0, 120.0, 3456u);
}

TEST_F(Ros2Fixture, CameraCatalogAdvertisesSlotShiftedStreamEndpoints)
{
    const auto make_opts = [](int slot, int cam0_port, int cam1_port) {
        rclcpp::NodeOptions opts;
        opts.parameter_overrides({
            rclcpp::Parameter("bind_host", "127.0.0.1"),
            rclcpp::Parameter("topic_prefix", "/test_cam_slot"),
            rclcpp::Parameter("sim_slot", slot),
            rclcpp::Parameter("wheel_state_port", 39850),
            rclcpp::Parameter("wheel_cmd_port", 39851),
            rclcpp::Parameter("lidar0_port", 39860),
            rclcpp::Parameter("imu_port", 39870),
            rclcpp::Parameter("ground_truth_port", 39895),
            rclcpp::Parameter("camera_control_port", 39890),
            rclcpp::Parameter("camera0_port", cam0_port),
            rclcpp::Parameter("camera1_port", cam1_port),
            rclcpp::Parameter("enable_cameras", true),
            rclcpp::Parameter("enable_camera_0", true),
            rclcpp::Parameter("enable_camera_1", true),
            rclcpp::Parameter("camera0_device_id", 0),
            rclcpp::Parameter("camera1_device_id", 4),
        });
        return opts;
    };

    // Fail-closed on negative slot or advertised port overflow.
    EXPECT_THROW(std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts(-1, 39886, 39887)),
                 std::invalid_argument);
    EXPECT_THROW(std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts(300, 39886, 39887)),
                 std::invalid_argument);

    for (int slot : {1, 2})
    {
        auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts(slot, 39886, 39887));
        void *zctx  = zmq_ctx_new();
        ASSERT_NE(zctx, nullptr);

        // Container-side ZMQ PUB sockets MUST remain bound on unshifted ports (39886/39887) so the
        // container UDS relay connects normally, while shifted host ports are unbound inside the container.
        for (int bound_port : {39886, 39887})
        {
            void *probe = zmq_socket(zctx, ZMQ_PUB);
            ASSERT_NE(probe, nullptr);
            const int linger = 0;
            zmq_setsockopt(probe, ZMQ_LINGER, &linger, sizeof(linger));
            const std::string ep = "tcp://127.0.0.1:" + std::to_string(bound_port);
            EXPECT_NE(zmq_bind(probe, ep.c_str()), 0) << "expected container port bound: " << ep;
            zmq_close(probe);
        }

        // Camera catalog REP must advertise the host-relayed slot-shifted endpoints (+ slot * 100).
        void *zreq = zmq_socket(zctx, ZMQ_REQ);
        ASSERT_NE(zreq, nullptr);
        const int linger = 0;
        const int rcv_to = 2000;
        zmq_setsockopt(zreq, ZMQ_LINGER, &linger, sizeof(linger));
        zmq_setsockopt(zreq, ZMQ_RCVTIMEO, &rcv_to, sizeof(rcv_to));
        ASSERT_EQ(zmq_connect(zreq, "tcp://127.0.0.1:39890"), 0);

        std::vector<uint8_t> req_frame;
        gazebo_sim_bridge::detail::writeExtHeader(
            req_frame, {0u, 1u, 1}, gazebo_sim_bridge::kGzs1TypeCameraReq,
            static_cast<uint32_t>(gazebo_sim_bridge::kGzs1CameraReqPayloadBytes));
        req_frame.resize(req_frame.size() + gazebo_sim_bridge::kGzs1CameraReqPayloadBytes, 0u);
        ASSERT_EQ(zmq_send(zreq, req_frame.data(), req_frame.size(), 0), static_cast<int>(req_frame.size()));

        std::vector<uint8_t> rep_bytes;
        zmq_msg_t            rep_msg;
        zmq_msg_init(&rep_msg);
        if (zmq_msg_recv(&rep_msg, zreq, 0) > 0)
        {
            const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&rep_msg));
            rep_bytes.assign(ptr, ptr + zmq_msg_size(&rep_msg));
        }
        zmq_msg_close(&rep_msg);
        zmq_close(zreq);
        zmq_ctx_term(zctx);

        ASSERT_GE(rep_bytes.size(), gazebo_sim_bridge::kGzs1HeaderBytes + 16u);
        const std::size_t off0      = gazebo_sim_bridge::kGzs1HeaderBytes;
        uint32_t          text_len  = 0u;
        uint32_t          cam_count = 0u;
        std::memcpy(&text_len, rep_bytes.data() + off0 + 8u, 4u);
        std::memcpy(&cam_count, rep_bytes.data() + off0 + 12u, 4u);
        ASSERT_EQ(cam_count, 2u);

        std::size_t cur = off0 + 16u + text_len;
        const int   expected_devs[2]  = {0, 4};
        const int   expected_ports[2] = {39886 + slot * 100, 39887 + slot * 100};
        for (int idx = 0; idx < 2; ++idx)
        {
            ASSERT_GE(rep_bytes.size(), cur + 32u);
            int32_t  dev_id = -1;
            uint16_t sid    = 99u;
            uint32_t ep_len = 0u;
            std::memcpy(&dev_id, rep_bytes.data() + cur + 0u, 4u);
            std::memcpy(&sid, rep_bytes.data() + cur + 4u, 2u);
            std::memcpy(&ep_len, rep_bytes.data() + cur + 28u, 4u);
            ASSERT_GE(rep_bytes.size(), cur + 32u + ep_len);
            const std::string cam_ep(reinterpret_cast<const char *>(rep_bytes.data() + cur + 32u), ep_len);
            EXPECT_EQ(dev_id, expected_devs[idx]);
            EXPECT_EQ(sid, static_cast<uint16_t>(idx));
            EXPECT_EQ(cam_ep, "tcp://127.0.0.1:" + std::to_string(expected_ports[idx]));
            cur += 32u + ep_len;
        }
        EXPECT_EQ(cur, rep_bytes.size());
    }

    // Closed-network mode (client shares simulator container netns on slot >= 1):
    // sim_slot stays 2 for telemetry/logging, while CAMERA_OP_LIST advertises unshifted
    // container-internal ports (39886/39887) instead of host-relayed 40086/40087.
    {
        rclcpp::NodeOptions closed_opts;
        closed_opts.parameter_overrides({
            rclcpp::Parameter("bind_host", "127.0.0.1"),
            rclcpp::Parameter("topic_prefix", "/test_cam_slot_closed"),
            rclcpp::Parameter("sim_slot", 2),
            rclcpp::Parameter("camera_advertise_host_slot_ports", false),
            rclcpp::Parameter("wheel_state_port", 39850),
            rclcpp::Parameter("wheel_cmd_port", 39851),
            rclcpp::Parameter("lidar0_port", 39860),
            rclcpp::Parameter("imu_port", 39870),
            rclcpp::Parameter("ground_truth_port", 39895),
            rclcpp::Parameter("camera_control_port", 39890),
            rclcpp::Parameter("camera0_port", 39886),
            rclcpp::Parameter("camera1_port", 39887),
            rclcpp::Parameter("enable_cameras", true),
            rclcpp::Parameter("enable_camera_0", true),
            rclcpp::Parameter("enable_camera_1", true),
            rclcpp::Parameter("camera0_device_id", 0),
            rclcpp::Parameter("camera1_device_id", 4),
        });
        auto  bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(closed_opts);
        void *zctx   = zmq_ctx_new();
        ASSERT_NE(zctx, nullptr);
        void *zreq = zmq_socket(zctx, ZMQ_REQ);
        ASSERT_NE(zreq, nullptr);
        const int linger = 0;
        const int rcv_to = 2000;
        zmq_setsockopt(zreq, ZMQ_LINGER, &linger, sizeof(linger));
        zmq_setsockopt(zreq, ZMQ_RCVTIMEO, &rcv_to, sizeof(rcv_to));
        ASSERT_EQ(zmq_connect(zreq, "tcp://127.0.0.1:39890"), 0);

        std::vector<uint8_t> req_frame;
        gazebo_sim_bridge::detail::writeExtHeader(
            req_frame, {0u, 1u, 1}, gazebo_sim_bridge::kGzs1TypeCameraReq,
            static_cast<uint32_t>(gazebo_sim_bridge::kGzs1CameraReqPayloadBytes));
        req_frame.resize(req_frame.size() + gazebo_sim_bridge::kGzs1CameraReqPayloadBytes, 0u);
        ASSERT_EQ(zmq_send(zreq, req_frame.data(), req_frame.size(), 0), static_cast<int>(req_frame.size()));

        std::vector<uint8_t> rep_bytes;
        zmq_msg_t            rep_msg;
        zmq_msg_init(&rep_msg);
        if (zmq_msg_recv(&rep_msg, zreq, 0) > 0)
        {
            const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&rep_msg));
            rep_bytes.assign(ptr, ptr + zmq_msg_size(&rep_msg));
        }
        zmq_msg_close(&rep_msg);
        zmq_close(zreq);
        zmq_ctx_term(zctx);

        ASSERT_GE(rep_bytes.size(), gazebo_sim_bridge::kGzs1HeaderBytes + 16u);
        const std::size_t off0      = gazebo_sim_bridge::kGzs1HeaderBytes;
        uint32_t          text_len  = 0u;
        uint32_t          cam_count = 0u;
        std::memcpy(&text_len, rep_bytes.data() + off0 + 8u, 4u);
        std::memcpy(&cam_count, rep_bytes.data() + off0 + 12u, 4u);
        ASSERT_EQ(cam_count, 2u);
        std::size_t cur               = off0 + 16u + text_len;
        const int   expected_ports[2] = {39886, 39887};
        for (int idx = 0; idx < 2; ++idx)
        {
            ASSERT_GE(rep_bytes.size(), cur + 32u);
            uint32_t ep_len = 0u;
            std::memcpy(&ep_len, rep_bytes.data() + cur + 28u, 4u);
            ASSERT_GE(rep_bytes.size(), cur + 32u + ep_len);
            const std::string cam_ep(reinterpret_cast<const char *>(rep_bytes.data() + cur + 32u), ep_len);
            EXPECT_EQ(cam_ep, "tcp://127.0.0.1:" + std::to_string(expected_ports[idx]));
            cur += 32u + ep_len;
        }
        EXPECT_EQ(cur, rep_bytes.size());
    }
}

TEST_F(Ros2Fixture, SingleDepthAndSingleCameraSlotsDisableAbsentSlotAndRejectDuplicates)
{
    const auto make_opts = [](std::vector<rclcpp::Parameter> extra) {
        std::vector<rclcpp::Parameter> params = {
            rclcpp::Parameter("bind_host", "127.0.0.1"),
            rclcpp::Parameter("topic_prefix", "/test_single_slots"),
            rclcpp::Parameter("wheel_state_port", 39550),
            rclcpp::Parameter("wheel_cmd_port", 39551),
            rclcpp::Parameter("lidar0_port", 39560),
            rclcpp::Parameter("imu_port", 39570),
            rclcpp::Parameter("ground_truth_port", 39595),
            rclcpp::Parameter("depth0_port", 39575),
            rclcpp::Parameter("depth1_port", 39576),
            rclcpp::Parameter("camera_control_port", 39590),
            rclcpp::Parameter("camera0_port", 39586),
            rclcpp::Parameter("camera1_port", 39587),
        };
        params.insert(params.end(), extra.begin(), extra.end());
        rclcpp::NodeOptions opts;
        opts.parameter_overrides(params);
        return opts;
    };

    // 1. Reject invalid or duplicate camera configurations fail-closed.
    const std::vector<std::vector<rclcpp::Parameter>> invalid_cam_cases = {
        {rclcpp::Parameter("enable_cameras", true), rclcpp::Parameter("enable_camera_0", false),
         rclcpp::Parameter("enable_camera_1", false)},
        {rclcpp::Parameter("enable_cameras", true), rclcpp::Parameter("camera0_device_id", -1)},
        {rclcpp::Parameter("enable_cameras", true), rclcpp::Parameter("camera1_device_id", -1)},
        {rclcpp::Parameter("enable_cameras", true), rclcpp::Parameter("camera0_topic", "camera_0/image")},
        {rclcpp::Parameter("enable_cameras", true), rclcpp::Parameter("camera1_topic", "/camera 4/image")},
        {rclcpp::Parameter("enable_cameras", true), rclcpp::Parameter("camera0_device_id", 4),
         rclcpp::Parameter("camera1_device_id", 4)},
        {rclcpp::Parameter("enable_cameras", true), rclcpp::Parameter("camera0_topic", "/same/image"),
         rclcpp::Parameter("camera1_topic", "/same/image")},
    };
    for (const auto &bad : invalid_cam_cases)
    {
        EXPECT_THROW(std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts(bad)), std::invalid_argument);
    }

    // 2. Single-depth (depth0_ros_ns="back_d455", enable_depth_1=false) + single-camera
    //    (camera0_device_id=4, enable_camera_1=false) succeed with zero slot-1 collision and no phantom slot 1.
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts({
        rclcpp::Parameter("enable_depth", true),
        rclcpp::Parameter("enable_depth_0", true),
        rclcpp::Parameter("enable_depth_1", false),
        rclcpp::Parameter("depth_source", "d455"),
        rclcpp::Parameter("depth0_ros_ns", "back_d455"),
        rclcpp::Parameter("depth0_gz_topic", "/depth_1/image"),
        rclcpp::Parameter("depth_width", 320),
        rclcpp::Parameter("depth_height", 240),
        rclcpp::Parameter("enable_cameras", true),
        rclcpp::Parameter("enable_camera_0", true),
        rclcpp::Parameter("enable_camera_1", false),
        rclcpp::Parameter("camera0_device_id", 4),
        rclcpp::Parameter("camera0_topic", "/cam_main/image"),
    }));

    void *zctx = zmq_ctx_new();
    ASSERT_NE(zctx, nullptr);

    // Absent slot-1 ports must remain unbound.
    for (const char *unused_ep : {"tcp://127.0.0.1:39576", "tcp://127.0.0.1:39587"})
    {
        void *probe = zmq_socket(zctx, ZMQ_PUB);
        ASSERT_NE(probe, nullptr);
        const int linger = 0;
        zmq_setsockopt(probe, ZMQ_LINGER, &linger, sizeof(linger));
        EXPECT_EQ(zmq_bind(probe, unused_ep), 0) << "disabled slot port unexpectedly bound: " << unused_ep;
        zmq_close(probe);
    }

    // CameraOp::Catalog must return exactly 1 camera entry (device_id=4, sensor_id=0), with no phantom slot 1.
    void *zreq = zmq_socket(zctx, ZMQ_REQ);
    ASSERT_NE(zreq, nullptr);
    const int linger = 0;
    const int rcv_to = 2000;
    zmq_setsockopt(zreq, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(zreq, ZMQ_RCVTIMEO, &rcv_to, sizeof(rcv_to));
    ASSERT_EQ(zmq_connect(zreq, "tcp://127.0.0.1:39590"), 0);

    std::vector<uint8_t> req_frame;
    gazebo_sim_bridge::detail::writeExtHeader(
        req_frame, {0u, 1u, 1}, gazebo_sim_bridge::kGzs1TypeCameraReq,
        static_cast<uint32_t>(gazebo_sim_bridge::kGzs1CameraReqPayloadBytes));
    req_frame.resize(req_frame.size() + gazebo_sim_bridge::kGzs1CameraReqPayloadBytes, 0u);
    ASSERT_EQ(zmq_send(zreq, req_frame.data(), req_frame.size(), 0), static_cast<int>(req_frame.size()));

    std::vector<uint8_t> rep_bytes;
    zmq_msg_t            rep_msg;
    zmq_msg_init(&rep_msg);
    const int rep_rc = zmq_msg_recv(&rep_msg, zreq, 0);
    if (rep_rc > 0)
    {
        const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&rep_msg));
        rep_bytes.assign(ptr, ptr + zmq_msg_size(&rep_msg));
    }
    zmq_msg_close(&rep_msg);
    zmq_close(zreq);

    ASSERT_GE(rep_bytes.size(), gazebo_sim_bridge::kGzs1HeaderBytes + 16u);
    const std::size_t off0      = gazebo_sim_bridge::kGzs1HeaderBytes;
    const uint8_t     rep_op    = rep_bytes[off0 + 0u];
    const uint8_t     rep_ok    = rep_bytes[off0 + 1u];
    uint32_t          text_len  = 0u;
    uint32_t          cam_count = 0u;
    std::memcpy(&text_len, rep_bytes.data() + off0 + 8u, 4u);
    std::memcpy(&cam_count, rep_bytes.data() + off0 + 12u, 4u);
    EXPECT_EQ(rep_op, static_cast<uint8_t>(gazebo_sim_bridge::CameraOp::Catalog));
    EXPECT_EQ(rep_ok, 1u);
    ASSERT_EQ(cam_count, 1u);

    const std::size_t entry_off = off0 + 16u + text_len;
    ASSERT_GE(rep_bytes.size(), entry_off + 32u);
    int32_t  dev_id = -1;
    uint16_t sid    = 99u;
    uint32_t ep_len = 0u;
    std::memcpy(&dev_id, rep_bytes.data() + entry_off + 0u, 4u);
    std::memcpy(&sid, rep_bytes.data() + entry_off + 4u, 2u);
    std::memcpy(&ep_len, rep_bytes.data() + entry_off + 28u, 4u);
    ASSERT_EQ(rep_bytes.size(), entry_off + 32u + ep_len);
    const std::string cam_ep(reinterpret_cast<const char *>(rep_bytes.data() + entry_off + 32u), ep_len);
    EXPECT_EQ(dev_id, 4);
    EXPECT_EQ(sid, 0u);
    EXPECT_EQ(cam_ep, "tcp://127.0.0.1:39586");

    // Single-depth slot 0 (depth0_ros_ns="back_d455") relays frames cleanly on depth0_port.
    auto driver = std::make_shared<rclcpp::Node>("test_single_slots_driver");
    auto info_pub = driver->create_publisher<sensor_msgs::msg::CameraInfo>(
        "/test_single_slots/back_d455/depth/camera_info", rclcpp::QoS(2).reliable());
    auto img_pub = driver->create_publisher<sensor_msgs::msg::Image>(
        "/test_single_slots/back_d455/depth/image_rect_raw", rclcpp::QoS(2).reliable());

    void *zsub0 = zmq_socket(zctx, ZMQ_SUB);
    ASSERT_NE(zsub0, nullptr);
    zmq_setsockopt(zsub0, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(zsub0, ZMQ_SUBSCRIBE, "", 0);
    ASSERT_EQ(zmq_connect(zsub0, "tcp://127.0.0.1:39575"), 0);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(bridge);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    sensor_msgs::msg::CameraInfo info;
    info.header.frame_id = "back_d455_depth_optical_frame";
    info.width           = 320u;
    info.height          = 240u;
    info.k               = {215.0, 0.0, 160.0, 0.0, 215.0, 120.0, 0.0, 0.0, 1.0};
    info.p               = {215.0, 0.0, 160.0, 0.0, 0.0, 215.0, 120.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    info_pub->publish(info);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    sensor_msgs::msg::Image img;
    img.header.frame_id = "back_d455_depth_optical_frame";
    img.width           = 320u;
    img.height          = 240u;
    img.encoding        = "16UC1";
    img.is_bigendian    = 0u;
    img.step            = 320u * 2u;
    img.data.assign(320u * 240u * 2u, 0u);
    const uint16_t sample_mm = 1987u;
    std::memcpy(img.data.data(), &sample_mm, sizeof(sample_mm));

    zmq_pollitem_t       item0{zsub0, 0, ZMQ_POLLIN, 0};
    std::vector<uint8_t> recv0;
    for (int i = 0; i < 10 && recv0.empty(); ++i)
    {
        img_pub->publish(img);
        if (zmq_poll(&item0, 1, 100) > 0 && (item0.revents & ZMQ_POLLIN))
        {
            zmq_msg_t msg;
            zmq_msg_init(&msg);
            if (zmq_msg_recv(&msg, zsub0, ZMQ_DONTWAIT) > 0)
            {
                const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&msg));
                recv0.assign(ptr, ptr + zmq_msg_size(&msg));
            }
            zmq_msg_close(&msg);
        }
    }

    exec.cancel();
    spin_thread.join();
    zmq_close(zsub0);
    zmq_ctx_term(zctx);

    ASSERT_EQ(recv0.size(), 32u + gazebo_sim_bridge::kGzs1DepthPinholePayloadHeaderBytes + 320u * 240u * 2u);
    uint16_t depth_sid = 99u;
    uint16_t px0       = 0u;
    std::memcpy(&depth_sid, recv0.data() + 8u, 2u);
    std::memcpy(&px0, recv0.data() + 32u + gazebo_sim_bridge::kGzs1DepthPinholePayloadHeaderBytes, 2u);
    EXPECT_EQ(depth_sid, 0u);
    EXPECT_EQ(px0, sample_mm);
}

TEST_F(Ros2Fixture, GazeboSimLinkBridgeRuntimeSensorUnplugReplug)
{
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_unplug"),
        rclcpp::Parameter("wheel_state_port", 39650),
        rclcpp::Parameter("wheel_cmd_port", 39651),
        rclcpp::Parameter("lidar0_port", 39660),
        rclcpp::Parameter("lidar1_port", 39661),
        rclcpp::Parameter("imu_port", 39670),
        rclcpp::Parameter("arm_state_port", 39682),
        rclcpp::Parameter("arm_cmd_port", 39683),
        rclcpp::Parameter("ground_truth_port", 39695),
        rclcpp::Parameter("sim_clock_port", 39649),
        rclcpp::Parameter("clock_sync_port", 39694),
        rclcpp::Parameter("depth0_port", 39675),
        rclcpp::Parameter("depth1_port", 39676),
        rclcpp::Parameter("camera_control_port", 39690),
        rclcpp::Parameter("camera0_port", 39686),
        rclcpp::Parameter("camera1_port", 39687),
        rclcpp::Parameter("enable_lidar_1", true),
        rclcpp::Parameter("enable_depth", true),
        rclcpp::Parameter("enable_depth_0", true),
        rclcpp::Parameter("enable_depth_1", false),
        rclcpp::Parameter("depth_source", "d455"),
        rclcpp::Parameter("depth0_ros_ns", "front_d455"),
        rclcpp::Parameter("depth_width", 320),
        rclcpp::Parameter("depth_height", 240),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(opts);

    // All 9 unplug parameters default to false.
    for (const char *pname : {"unplug_imu", "unplug_lidar_0", "unplug_lidar_1", "unplug_depth_0",
                              "unplug_depth_1", "unplug_camera_0", "unplug_camera_1",
                              "unplug_wheels", "unplug_arm"})
    {
        ASSERT_TRUE(bridge->has_parameter(pname)) << "missing parameter: " << pname;
        EXPECT_FALSE(bridge->get_parameter(pname).as_bool()) << "expected false default: " << pname;
    }

    auto driver   = std::make_shared<rclcpp::Node>("test_unplug_driver");
    auto imu_pub  = driver->create_publisher<sensor_msgs::msg::Imu>("/test_unplug/imu", rclcpp::QoS(10).reliable());
    auto info_pub = driver->create_publisher<sensor_msgs::msg::CameraInfo>(
        "/test_unplug/front_d455/depth/camera_info", rclcpp::QoS(2).reliable());
    auto img_pub  = driver->create_publisher<sensor_msgs::msg::Image>(
        "/test_unplug/front_d455/depth/image_rect_raw", rclcpp::QoS(2).reliable());

    std::mutex               fault_mtx;
    std::condition_variable  fault_cv;
    std::vector<std::string> lidar_faults;
    auto fault_sub = driver->create_subscription<std_msgs::msg::String>(
        "/test_unplug/fault/lidar", rclcpp::QoS(10),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(fault_mtx);
            lidar_faults.push_back(msg->data);
            fault_cv.notify_all();
        });

    void *zctx = zmq_ctx_new();
    ASSERT_NE(zctx, nullptr);
    const int linger = 0;
    auto make_sub = [&](const char *ep) {
        void *s = zmq_socket(zctx, ZMQ_SUB);
        EXPECT_NE(s, nullptr);
        zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
        zmq_setsockopt(s, ZMQ_SUBSCRIBE, "", 0);
        EXPECT_EQ(zmq_connect(s, ep), 0);
        return s;
    };
    void *z_imu   = make_sub("tcp://127.0.0.1:39670");
    void *z_depth = make_sub("tcp://127.0.0.1:39675");

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3u);
    exec.add_node(bridge);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    auto drain_sock = [](void *sock) {
        int count = 0;
        while (true)
        {
            zmq_msg_t m;
            zmq_msg_init(&m);
            const int rc = zmq_msg_recv(&m, sock, ZMQ_DONTWAIT);
            zmq_msg_close(&m);
            if (rc <= 0) break;
            ++count;
        }
        return count;
    };
    auto recv_within = [](void *sock, int timeout_ms) {
        zmq_pollitem_t item{sock, 0, ZMQ_POLLIN, 0};
        if (zmq_poll(&item, 1, timeout_ms) > 0 && (item.revents & ZMQ_POLLIN))
        {
            zmq_msg_t m;
            zmq_msg_init(&m);
            const int rc = zmq_msg_recv(&m, sock, ZMQ_DONTWAIT);
            zmq_msg_close(&m);
            return rc > 0;
        }
        return false;
    };

    // 1. IMU healthy -> unplug -> silent -> replug -> recovers cleanly.
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.linear_acceleration.z = 9.81;
    imu_msg.orientation.w         = 1.0;
    bool got_imu                  = false;
    for (int i = 0; i < 10 && !got_imu; ++i)
    {
        imu_pub->publish(imu_msg);
        got_imu = recv_within(z_imu, 100);
    }
    EXPECT_TRUE(got_imu) << "IMU frame did not arrive while plugged";

    auto res = bridge->set_parameter(rclcpp::Parameter("unplug_imu", true));
    ASSERT_TRUE(res.successful);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    drain_sock(z_imu);
    for (int i = 0; i < 6; ++i)
    {
        imu_pub->publish(imu_msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_FALSE(recv_within(z_imu, 120)) << "IMU frame arrived while unplugged";

    res = bridge->set_parameter(rclcpp::Parameter("unplug_imu", false));
    ASSERT_TRUE(res.successful);
    bool recovered_imu = false;
    for (int i = 0; i < 10 && !recovered_imu; ++i)
    {
        imu_pub->publish(imu_msg);
        recovered_imu = recv_within(z_imu, 100);
    }
    EXPECT_TRUE(recovered_imu) << "IMU frame did not resume after replug";

    // 2. Depth 0 healthy -> unplug -> silent -> replug -> resumes without fresh CameraInfo.
    sensor_msgs::msg::CameraInfo info;
    info.header.frame_id = "front_d455_depth_optical_frame";
    info.width           = 320u;
    info.height          = 240u;
    info.k               = {215.0, 0.0, 160.0, 0.0, 215.0, 120.0, 0.0, 0.0, 1.0};
    info.p               = {215.0, 0.0, 160.0, 0.0, 0.0, 215.0, 120.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    info_pub->publish(info);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    sensor_msgs::msg::Image img;
    img.header.frame_id = "front_d455_depth_optical_frame";
    img.width           = 320u;
    img.height          = 240u;
    img.encoding        = "16UC1";
    img.is_bigendian    = 0u;
    img.step            = 320u * 2u;
    img.data.assign(320u * 240u * 2u, 0u);
    bool got_depth = false;
    for (int i = 0; i < 10 && !got_depth; ++i)
    {
        img_pub->publish(img);
        got_depth = recv_within(z_depth, 100);
    }
    EXPECT_TRUE(got_depth) << "Depth 0 frame did not arrive while plugged";

    ASSERT_TRUE(bridge->set_parameter(rclcpp::Parameter("unplug_depth_0", true)).successful);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    drain_sock(z_depth);
    for (int i = 0; i < 5; ++i)
    {
        img_pub->publish(img);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_FALSE(recv_within(z_depth, 120)) << "Depth 0 frame arrived while unplugged";

    ASSERT_TRUE(bridge->set_parameter(rclcpp::Parameter("unplug_depth_0", false)).successful);
    bool recovered_depth = false;
    for (int i = 0; i < 10 && !recovered_depth; ++i)
    {
        img_pub->publish(img);
        recovered_depth = recv_within(z_depth, 100);
    }
    EXPECT_TRUE(recovered_depth) << "Depth 0 frame did not resume after replug";

    // 3. LiDAR unplug/replug emits GPU composer sync messages independently per sensor_id.
    ASSERT_TRUE(bridge->set_parameter(rclcpp::Parameter("unplug_lidar_0", true)).successful);
    ASSERT_TRUE(bridge->set_parameter(rclcpp::Parameter("unplug_lidar_1", true)).successful);
    ASSERT_TRUE(bridge->set_parameter(rclcpp::Parameter("unplug_lidar_0", false)).successful);
    {
        std::unique_lock<std::mutex> lock(fault_mtx);
        ASSERT_TRUE(fault_cv.wait_for(lock, std::chrono::seconds(2), [&]() { return lidar_faults.size() >= 3u; }))
            << "received only " << lidar_faults.size() << " lidar fault messages";
        EXPECT_EQ(lidar_faults[0], "0 -1.0 1 0.0");
        EXPECT_EQ(lidar_faults[1], "1 -1.0 1 0.0");
        EXPECT_EQ(lidar_faults[2], "0 -1.0 0 0.0");
    }

    // 4. Non-boolean update is refused cleanly without altering state.
    const auto bad_res = bridge->set_parameter(rclcpp::Parameter("unplug_imu", 123));
    EXPECT_FALSE(bad_res.successful);
    EXPECT_FALSE(bridge->get_parameter("unplug_imu").as_bool());

    exec.cancel();
    spin_thread.join();
    zmq_close(z_imu);
    zmq_close(z_depth);
    zmq_ctx_term(zctx);
}

TEST_F(Ros2Fixture, ImuNoiseDelayNodeQuantizationAndNoOrientationFlag)
{
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_imu_quant/raw"),
        rclcpp::Parameter("out_topic", "/test_imu_quant/out"),
        rclcpp::Parameter("fault_topic", "/test_imu_quant/fault"),
        rclcpp::Parameter("noise_seed", int64_t{7777}),
        rclcpp::Parameter("stamp_latency_s", 0.0),
        rclcpp::Parameter("latency_jitter_s", 0.0),
        rclcpp::Parameter("accel_noise_std_mps2", 0.0082),
        rclcpp::Parameter("gyro_noise_std_rad_s", 0.00062),
        rclcpp::Parameter("accel_quant_mps2", 0.004789),
        rclcpp::Parameter("gyro_quant_rad_s", 0.0010652),
        rclcpp::Parameter("reports_orientation", false),
    });
    auto imu_node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(opt);
    auto driver   = std::make_shared<rclcpp::Node>("test_imu_quant_driver");
    auto raw_pub  = driver->create_publisher<sensor_msgs::msg::Imu>("/test_imu_quant/raw", rclcpp::SensorDataQoS());

    std::mutex                        mtx;
    std::condition_variable           cv;
    std::vector<sensor_msgs::msg::Imu> out_msgs;
    auto sub = driver->create_subscription<sensor_msgs::msg::Imu>(
        "/test_imu_quant/out", rclcpp::SensorDataQoS(),
        [&](const sensor_msgs::msg::Imu::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mtx);
            out_msgs.push_back(*msg);
            if (out_msgs.size() >= 10u) cv.notify_one();
        });

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(imu_node);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    sensor_msgs::msg::Imu sample;
    sample.linear_acceleration.x = -0.33;
    sample.linear_acceleration.y = -0.27;
    sample.linear_acceleration.z = -9.48;
    sample.angular_velocity.z    = 0.15;
    sample.orientation.w         = 1.0;
    for (int i = 0; i < 12; ++i)
    {
        sample.header.stamp.sec     = 1;
        sample.header.stamp.nanosec = static_cast<uint32_t>(i * 9415000);
        raw_pub->publish(sample);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(3), [&]() { return out_msgs.size() >= 10u; }));
    }

    for (const auto &m : out_msgs)
    {
        EXPECT_NEAR(m.linear_acceleration.z / 0.004789, std::round(m.linear_acceleration.z / 0.004789), 1e-9);
        EXPECT_NEAR(m.angular_velocity.z / 0.0010652, std::round(m.angular_velocity.z / 0.0010652), 1e-9);
        EXPECT_DOUBLE_EQ(m.orientation.x, 0.0);
        EXPECT_DOUBLE_EQ(m.orientation.y, 0.0);
        EXPECT_DOUBLE_EQ(m.orientation.z, 0.0);
        EXPECT_DOUBLE_EQ(m.orientation.w, 0.0);
    }

    exec.cancel();
    spin_thread.join();
}

TEST_F(Ros2Fixture, BridgeAlwaysTracksSimRateDisablesUnusedLidar0AndMergesContactsIntoGt)
{
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_b12_bridge"),
        rclcpp::Parameter("contacts_topic", "/test_b12_bridge/contacts"),
        rclcpp::Parameter("wheel_state_port", 40550),
        rclcpp::Parameter("wheel_cmd_port", 40551),
        rclcpp::Parameter("lidar0_port", 40560),
        rclcpp::Parameter("imu_port", 40570),
        rclcpp::Parameter("ground_truth_port", 40595),
        rclcpp::Parameter("enable_lidar_0", false),
        rclcpp::Parameter("enable_lidar_1", false),
        rclcpp::Parameter("enable_sim_clock", false),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(opts);

    // 1. With enable_lidar_0=false, port 40560 must remain completely unbound.
    void *zctx = zmq_ctx_new();
    ASSERT_NE(zctx, nullptr);
    void *probe_bind = zmq_socket(zctx, ZMQ_PUB);
    ASSERT_NE(probe_bind, nullptr);
    const int linger = 0;
    zmq_setsockopt(probe_bind, ZMQ_LINGER, &linger, sizeof(linger));
    EXPECT_EQ(zmq_bind(probe_bind, "tcp://127.0.0.1:40560"), 0)
        << "enable_lidar_0=false must not bind lidar0_port";
    zmq_close(probe_bind);

    void *imu_sub = zmq_socket(zctx, ZMQ_SUB);
    ASSERT_NE(imu_sub, nullptr);
    zmq_setsockopt(imu_sub, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(imu_sub, ZMQ_SUBSCRIBE, "", 0);
    ASSERT_EQ(zmq_connect(imu_sub, "tcp://127.0.0.1:40570"), 0);

    void *gt_sub = zmq_socket(zctx, ZMQ_SUB);
    ASSERT_NE(gt_sub, nullptr);
    zmq_setsockopt(gt_sub, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(gt_sub, ZMQ_SUBSCRIBE, "", 0);
    ASSERT_EQ(zmq_connect(gt_sub, "tcp://127.0.0.1:40595"), 0);

    auto driver  = std::make_shared<rclcpp::Node>("test_b12_driver");
    auto imu_pub = driver->create_publisher<sensor_msgs::msg::Imu>("/test_b12_bridge/imu", rclcpp::QoS(10).reliable());

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(bridge);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });

    gz::transport::Node gz_pub_node;
    auto clk_pub      = gz_pub_node.Advertise<gz::msgs::Clock>("/clock");
    auto gt_gz_pub    = gz_pub_node.Advertise<gz::msgs::StringMsg>("/test_b12_bridge/ground_truth");
    auto contacts_pub = gz_pub_node.Advertise<gz::msgs::StringMsg>("/test_b12_bridge/contacts");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // 2. Even with enable_sim_clock=false, /clock updates SimRateScaler (0.5x sim rate scales gyro by 0.5).
    for (int i = 0; i < 8; ++i)
    {
        gz::msgs::Clock cmsg;
        const int64_t sim_ns = 1000000000LL + static_cast<int64_t>(i) * 10000000LL;  // +10 ms sim per 20 ms wall = 0.5x
        cmsg.mutable_sim()->set_sec(sim_ns / 1000000000LL);
        cmsg.mutable_sim()->set_nsec(static_cast<int32_t>(sim_ns % 1000000000LL));
        clk_pub.Publish(cmsg);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    sensor_msgs::msg::Imu imu_msg;
    imu_msg.angular_velocity.z    = 1.0;
    imu_msg.linear_acceleration.z = 9.80665;
    imu_msg.orientation.w         = 1.0;
    std::vector<uint8_t> imu_frame;
    zmq_pollitem_t imu_item{imu_sub, 0, ZMQ_POLLIN, 0};
    for (int i = 0; i < 15 && imu_frame.empty(); ++i)
    {
        imu_pub->publish(imu_msg);
        if (zmq_poll(&imu_item, 1, 50) > 0 && (imu_item.revents & ZMQ_POLLIN))
        {
            zmq_msg_t zm;
            zmq_msg_init(&zm);
            if (zmq_msg_recv(&zm, imu_sub, ZMQ_DONTWAIT) > 0)
            {
                const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&zm));
                imu_frame.assign(ptr, ptr + zmq_msg_size(&zm));
            }
            zmq_msg_close(&zm);
        }
    }
    ASSERT_GE(imu_frame.size(), 32u + 88u);
    double gz_out = 0.0;
    // GZS1 IMU payload layout: accel[3] (24 B), gyro[3] (24 B) -> gyro_z at offset 32 + 40.
    std::memcpy(&gz_out, imu_frame.data() + 32u + 40u, sizeof(gz_out));
    EXPECT_LT(gz_out, 0.75) << "SimRateScaler must be active even when enable_sim_clock=false (gz_out=" << gz_out << ")";
    EXPECT_GT(gz_out, 0.25);

    // 3. Contacts telemetry merges into Ground Truth JSON on ZMQ 26595.
    gz::msgs::StringMsg cjs;
    cjs.set_data("{\"sim_ns\":2000000000,\"contact_seq\":3,\"contact_count\":1,"
                 "\"contacts\":[{\"self\":\"lifter_amr::base_link::lifter_body_col\","
                 "\"other\":\"rack::post\",\"px\":1.0,\"py\":0.0,\"pz\":0.1,"
                 "\"nx\":1.0,\"ny\":0.0,\"nz\":0.0,\"depth_m\":0.004}]}");
    contacts_pub.Publish(cjs);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    gz::msgs::StringMsg gt_msg;
    gt_msg.set_data("{\"sim_time_ns\":2000000000,\"x\":1.000000,\"y\":0.000000,\"z\":0.000000,"
                    "\"yaw\":0.000000,\"qx\":0.000000,\"qy\":0.000000,\"qz\":0.000000,\"qw\":1.000000,"
                    "\"vx\":0.000000,\"vy\":0.000000,\"wz\":0.000000}");
    std::string recv_gt;
    zmq_pollitem_t gt_item{gt_sub, 0, ZMQ_POLLIN, 0};
    for (int i = 0; i < 15 && recv_gt.empty(); ++i)
    {
        gt_gz_pub.Publish(gt_msg);
        if (zmq_poll(&gt_item, 1, 50) > 0 && (gt_item.revents & ZMQ_POLLIN))
        {
            zmq_msg_t zm;
            zmq_msg_init(&zm);
            if (zmq_msg_recv(&zm, gt_sub, ZMQ_DONTWAIT) > 0)
            {
                recv_gt.assign(static_cast<const char *>(zmq_msg_data(&zm)), zmq_msg_size(&zm));
            }
            zmq_msg_close(&zm);
        }
    }
    EXPECT_NE(recv_gt.find("\"sim_time_ns\":2000000000"), std::string::npos);
    EXPECT_NE(recv_gt.find("\"contact_count\":1"), std::string::npos);
    EXPECT_NE(recv_gt.find("\"contact_seq\":3"), std::string::npos);
    EXPECT_NE(recv_gt.find("\"other\":\"rack::post\""), std::string::npos);

    exec.cancel();
    spin_thread.join();
    zmq_close(imu_sub);
    zmq_close(gt_sub);
    zmq_ctx_term(zctx);
}

TEST_F(Ros2Fixture, ImuUsesSimTimeStampExpiresFaultsOnSimTimeAndMapsToMonoInBridge)
{
    rclcpp::NodeOptions imu_opts;
    imu_opts.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_b14/imu_raw"),
        rclcpp::Parameter("out_topic", "/test_b14/imu"),
        rclcpp::Parameter("fault_topic", "/test_b14/fault/imu"),
        rclcpp::Parameter("noise_seed", 42),
        rclcpp::Parameter("jitter_seed", 43),
        rclcpp::Parameter("accel_noise_std_mps2", 0.0),
        rclcpp::Parameter("gyro_noise_std_rad_s", 0.0),
        rclcpp::Parameter("accel_bias_rw_std", 0.0),
        rclcpp::Parameter("gyro_bias_rw_std", 0.0),
        rclcpp::Parameter("stamp_latency_s", 0.0),
        rclcpp::Parameter("latency_jitter_s", 0.0),
        rclcpp::Parameter("use_sim_time_stamp", true),
    });
    auto imu_node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(imu_opts);

    const int base_port = 27840;
    rclcpp::NodeOptions br_opts;
    br_opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_b14"),
        rclcpp::Parameter("contacts_topic", "/test_b14/contacts"),
        rclcpp::Parameter("enable_lidar_0", false),
        rclcpp::Parameter("enable_lidar_1", false),
        rclcpp::Parameter("enable_sim_clock", false),
        rclcpp::Parameter("imu_uses_sim_time_stamp", true),
        rclcpp::Parameter("wheel_state_port", base_port),
        rclcpp::Parameter("wheel_cmd_port", base_port + 1),
        rclcpp::Parameter("lidar0_port", base_port + 2),
        rclcpp::Parameter("lidar1_port", base_port + 3),
        rclcpp::Parameter("imu_port", base_port + 4),
        rclcpp::Parameter("ground_truth_port", base_port + 5),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(br_opts);
    auto driver = std::make_shared<rclcpp::Node>("test_b14_driver");

    std::mutex                          out_mtx;
    std::condition_variable             out_cv;
    std::vector<sensor_msgs::msg::Imu>  received;
    auto out_sub = driver->create_subscription<sensor_msgs::msg::Imu>(
        "/test_b14/imu", rclcpp::QoS(20).reliable(), [&](const sensor_msgs::msg::Imu::SharedPtr m) {
            std::lock_guard<std::mutex> lock(out_mtx);
            received.push_back(*m);
            out_cv.notify_all();
        });
    auto raw_pub = driver->create_publisher<sensor_msgs::msg::Imu>("/test_b14/imu_raw", rclcpp::SensorDataQoS());
    auto flt_pub = driver->create_publisher<std_msgs::msg::String>("/test_b14/fault/imu", rclcpp::QoS(10).reliable());

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
    exec.add_node(imu_node);
    exec.add_node(bridge);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });

    void *zctx    = zmq_ctx_new();
    void *imu_sub = zmq_socket(zctx, ZMQ_SUB);
    zmq_setsockopt(imu_sub, ZMQ_SUBSCRIBE, "", 0);
    ASSERT_EQ(zmq_connect(imu_sub, ("tcp://127.0.0.1:" + std::to_string(base_port + 4)).c_str()), 0);

    gz::transport::Node gz_pub_node;
    auto clk_pub = gz_pub_node.Advertise<gz::msgs::Clock>("/clock");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    auto publish_raw = [&](int64_t sim_ns) {
        sensor_msgs::msg::Imu m;
        m.header.stamp.sec     = static_cast<int32_t>(sim_ns / 1000000000LL);
        m.header.stamp.nanosec = static_cast<uint32_t>(sim_ns % 1000000000LL);
        m.linear_acceleration.z = 9.80665;
        m.orientation.w         = 1.0;
        raw_pub->publish(m);
    };
    auto wait_count = [&](std::size_t n) -> bool {
        std::unique_lock<std::mutex> lock(out_mtx);
        return out_cv.wait_for(lock, std::chrono::milliseconds(800), [&]() { return received.size() >= n; });
    };

    // 1. Outgoing ROS 2 /imu preserves exact Gazebo sim timestamp.
    publish_raw(10000000000LL);
    ASSERT_TRUE(wait_count(1u));
    {
        std::lock_guard<std::mutex> lock(out_mtx);
        EXPECT_EQ(received[0].header.stamp.sec, 10);
        EXPECT_EQ(received[0].header.stamp.nanosec, 0u);
        EXPECT_NEAR(received[0].angular_velocity.z, 0.0, 1e-9);
    }

    // 2. Timed fault (0.2 s) expires strictly on sim time, NOT wall clock.
    std_msgs::msg::String fmsg;
    fmsg.data = "0.5 0.0 0 0.2";
    flt_pub->publish(fmsg);
    std::this_thread::sleep_for(std::chrono::milliseconds(260));  // > 0.2 s wall time!

    publish_raw(10050000000LL);  // anchors fault_expire_sim_ns_ = 10.25 s
    ASSERT_TRUE(wait_count(2u));
    publish_raw(10150000000LL);  // +0.10 s sim: still active despite >260 ms wall clock
    ASSERT_TRUE(wait_count(3u));
    publish_raw(10260000000LL);  // +0.21 s sim: expired!
    ASSERT_TRUE(wait_count(4u));
    {
        std::lock_guard<std::mutex> lock(out_mtx);
        EXPECT_NEAR(received[1].angular_velocity.z, 0.5, 1e-9);
        EXPECT_NEAR(received[2].angular_velocity.z, 0.5, 1e-9);
        EXPECT_NEAR(received[3].angular_velocity.z, 0.0, 1e-9);
    }

    // 3. Timed silence fault (0.2 s) also expires in sim time.
    fmsg.data = "0.0 0.0 1 0.2";
    flt_pub->publish(fmsg);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    publish_raw(10300000000LL);  // anchored at 10.30 -> expires at 10.50; silenced
    publish_raw(10450000000LL);  // silenced
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    {
        std::lock_guard<std::mutex> lock(out_mtx);
        EXPECT_EQ(received.size(), 4u);
    }
    publish_raw(10550000000LL);  // >= 10.50 -> un-silenced!
    ASSERT_TRUE(wait_count(5u));

    // 4. Bridge maps sim-stamped ROS IMU to host monotonic CLOCK_MONOTONIC in GZS1.
    gz::msgs::Clock cmsg;
    cmsg.mutable_sim()->set_sec(10);
    cmsg.mutable_sim()->set_nsec(600000000);
    clk_pub.Publish(cmsg);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));

    // Drain any earlier GZS1 frames queued before /clock arrived.
    while (true)
    {
        zmq_msg_t drain;
        zmq_msg_init(&drain);
        const int rc = zmq_msg_recv(&drain, imu_sub, ZMQ_DONTWAIT);
        zmq_msg_close(&drain);
        if (rc < 0) break;
    }

    const int64_t now_before_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                      std::chrono::steady_clock::now().time_since_epoch())
                                      .count();
    publish_raw(10600000000LL);
    ASSERT_TRUE(wait_count(6u));

    std::vector<uint8_t> imu_frame;
    zmq_pollitem_t imu_item{imu_sub, 0, ZMQ_POLLIN, 0};
    if (zmq_poll(&imu_item, 1, 500) > 0 && (imu_item.revents & ZMQ_POLLIN))
    {
        zmq_msg_t zm;
        zmq_msg_init(&zm);
        if (zmq_msg_recv(&zm, imu_sub, ZMQ_DONTWAIT) > 0)
        {
            const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&zm));
            imu_frame.assign(ptr, ptr + zmq_msg_size(&zm));
        }
        zmq_msg_close(&zm);
    }
    ASSERT_GE(imu_frame.size(), 32u + 88u);
    int64_t gzs1_stamp_ns = 0;
    // GZS1 header: magic(4), version(2), msg_type(2), sensor_id(2), flags(2), seq(4), stamp_mono_ns(8) at offset 16.
    std::memcpy(&gzs1_stamp_ns, imu_frame.data() + 16u, sizeof(gzs1_stamp_ns));
    EXPECT_GT(gzs1_stamp_ns, now_before_ns - 1000000000LL);
    EXPECT_LT(gzs1_stamp_ns, now_before_ns + 2000000000LL);

    exec.cancel();
    spin_thread.join();
    zmq_close(imu_sub);
    zmq_ctx_term(zctx);
}

TEST_F(Ros2Fixture, CommandPollThreadDispatchesWheelCmdLowLatencyAndTearsDownCleanly)
{
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_cmd_poll"),
        rclcpp::Parameter("wheel_state_port", 39550),
        rclcpp::Parameter("wheel_cmd_port", 39551),
        rclcpp::Parameter("lidar0_port", 39560),
        rclcpp::Parameter("imu_port", 39570),
        rclcpp::Parameter("arm_state_port", 39582),
        rclcpp::Parameter("arm_cmd_port", 39583),
        rclcpp::Parameter("gripper_state_port", 39584),
        rclcpp::Parameter("gripper_cmd_port", 39585),
        rclcpp::Parameter("ground_truth_port", 39595),
        rclcpp::Parameter("enable_arm", true),
        rclcpp::Parameter("enable_gripper", true),
    });

    // Intentionally do NOT spin a ROS executor: proves zmq_poll command thread dispatches independently
    // of ROS wall-timer scheduling and achieves sub-2 ms median latency (replacing the 0..5 ms wall timer).
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(opts);

    gz::transport::Node       gz_sub_node;
    std::mutex                rx_mtx;
    std::condition_variable   rx_cv;
    std::vector<int64_t>      rx_times_ns;
    std::vector<double>       rx_left_vels;
    std::function<void(const gz::msgs::Bytes &)> on_cmd = [&](const gz::msgs::Bytes &msg) {
        gazebo_sim::PluginWheelCmdPacket pkt{};
        std::string                      why;
        if (!gazebo_sim::decodePluginWheelCmd(msg.data(), pkt, why)) return;
        const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count();
        {
            std::lock_guard<std::mutex> lock(rx_mtx);
            rx_times_ns.push_back(now_ns);
            rx_left_vels.push_back(pkt.left_vel_rad_s);
        }
        rx_cv.notify_all();
    };
    ASSERT_TRUE(gz_sub_node.Subscribe("/test_cmd_poll/wheel_cmd", on_cmd));

    void *zctx = zmq_ctx_new();
    ASSERT_NE(zctx, nullptr);
    void *push_sock = zmq_socket(zctx, ZMQ_PUSH);
    ASSERT_NE(push_sock, nullptr);
    const int linger = 0;
    zmq_setsockopt(push_sock, ZMQ_LINGER, &linger, sizeof(linger));
    ASSERT_EQ(zmq_connect(push_sock, "tcp://127.0.0.1:39551"), 0);

    // Allow ZMQ TCP handshake + gz-transport discovery to settle before measuring latency.
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    constexpr int       kFrames = 10;
    std::vector<double> latencies_ms;
    latencies_ms.reserve(kFrames);
    for (int i = 0; i < kFrames; ++i)
    {
        const std::size_t expected_count = static_cast<std::size_t>(i + 1);
        const int64_t     t_send_ns      = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::steady_clock::now().time_since_epoch())
                                          .count();
        gazebo_sim_bridge::Gzs1Origin      origin{0u, static_cast<uint32_t>(i + 1), t_send_ns};
        gazebo_sim_bridge::WheelCmdPayload payload{};
        payload.enable         = true;
        payload.watchdog_ms    = 400u;
        payload.left_vel_rad_s = 1.0 + 0.1 * static_cast<double>(i);
        payload.right_vel_rad_s = payload.left_vel_rad_s;
        const auto frame = gazebo_sim_bridge::encodeWheelCmd(origin, payload);
        ASSERT_EQ(zmq_send(push_sock, frame.data(), frame.size(), 0), static_cast<int>(frame.size()));

        std::unique_lock<std::mutex> lock(rx_mtx);
        ASSERT_TRUE(rx_cv.wait_for(lock, std::chrono::seconds(2),
                                   [&]() { return rx_times_ns.size() >= expected_count; }))
            << "timed out waiting for wheel_cmd frame " << i;
        const double dt_ms = static_cast<double>(rx_times_ns[i] - t_send_ns) * 1e-6;
        latencies_ms.push_back(dt_ms);
        EXPECT_NEAR(rx_left_vels[i], payload.left_vel_rad_s, 1e-9);
        lock.unlock();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    std::sort(latencies_ms.begin(), latencies_ms.end());
    const double median_ms = latencies_ms[latencies_ms.size() / 2u];
    EXPECT_LT(median_ms, 2.0) << "expected zmq_poll median dispatch latency < 2.0 ms, got " << median_ms << " ms";

    // Clean teardown speed check + rapid start/stop stability.
    const auto t_destroy0 = std::chrono::steady_clock::now();
    bridge.reset();
    const double destroy_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_destroy0).count();
    EXPECT_LT(destroy_ms, 500.0) << "bridge destructor took too long: " << destroy_ms << " ms";

    for (int iter = 0; iter < 3; ++iter)
    {
        auto transient = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(opts);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        transient.reset();
    }

    zmq_close(push_sock);
    zmq_ctx_term(zctx);
}

TEST_F(Ros2Fixture, ImuNoiseDelayNodeStaticBiasBoundedRwQuantizationAndDeliveryJitter)
{
    constexpr double kAccelQuant = 0.004789;
    constexpr double kGyroQuant  = 0.0010653;
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_imu_fid/raw"),
        rclcpp::Parameter("out_topic", "/test_imu_fid/out"),
        rclcpp::Parameter("fault_topic", "/test_imu_fid/fault"),
        rclcpp::Parameter("noise_seed", int64_t{54321}),
        rclcpp::Parameter("jitter_seed", int64_t{98765}),
        rclcpp::Parameter("accel_noise_std_mps2", 0.0),
        rclcpp::Parameter("gyro_noise_std_rad_s", 0.0),
        rclcpp::Parameter("accel_bias_m_s2", std::vector<double>{0.05, 0.0, 0.0}),
        rclcpp::Parameter("gyro_bias_rad_s", std::vector<double>{0.0, 0.0, 0.01}),
        rclcpp::Parameter("accel_bias_rw_std", 0.02),
        rclcpp::Parameter("gyro_bias_rw_std", 0.005),
        rclcpp::Parameter("accel_bias_rw_bound_mps2", 0.02),
        rclcpp::Parameter("gyro_bias_rw_bound_rad_s", 0.002),
        rclcpp::Parameter("accel_quant_m_s2", kAccelQuant),
        rclcpp::Parameter("gyro_quant_rad_s", kGyroQuant),
        rclcpp::Parameter("stamp_latency_s", 0.008),
        rclcpp::Parameter("delivery_jitter_std_s", 0.003),
    });
    auto imu_node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(opt);

    auto driver  = std::make_shared<rclcpp::Node>("test_imu_fid_driver");
    auto raw_pub = driver->create_publisher<sensor_msgs::msg::Imu>("/test_imu_fid/raw", rclcpp::QoS(100).reliable());

    std::mutex                        mtx;
    std::condition_variable           cv;
    std::vector<sensor_msgs::msg::Imu> received;
    auto sub = driver->create_subscription<sensor_msgs::msg::Imu>(
        "/test_imu_fid/out", rclcpp::QoS(100).reliable(),
        [&](const sensor_msgs::msg::Imu::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mtx);
            received.push_back(*msg);
            if (received.size() >= 60u) cv.notify_one();
        });

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(imu_node);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    sensor_msgs::msg::Imu sample;
    sample.linear_acceleration.z = 9.80665;
    sample.orientation.w         = 1.0;
    for (int i = 0; i < 60; ++i)
    {
        raw_pub->publish(sample);
        if (i % 3 == 2) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    std::vector<sensor_msgs::msg::Imu> out;
    {
        std::unique_lock<std::mutex> lock(mtx);
        ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(5), [&]() { return received.size() >= 60u; }))
            << "received only " << received.size() << "/60 IMU messages";
        out = received;
    }
    exec.cancel();
    spin_thread.join();

    int64_t prev_stamp_ns = -1;
    for (const auto &m : out)
    {
        const int64_t stamp_ns =
            static_cast<int64_t>(m.header.stamp.sec) * 1000000000LL + static_cast<int64_t>(m.header.stamp.nanosec);
        EXPECT_GT(stamp_ns, prev_stamp_ns);
        prev_stamp_ns = stamp_ns;

        // Static bias + bounded RW must stay within [init - bound, init + bound] (+ 1 quant step).
        EXPECT_GE(m.linear_acceleration.x, 0.05 - 0.02 - kAccelQuant);
        EXPECT_LE(m.linear_acceleration.x, 0.05 + 0.02 + kAccelQuant);
        EXPECT_GE(m.angular_velocity.z, 0.01 - 0.002 - kGyroQuant);
        EXPECT_LE(m.angular_velocity.z, 0.01 + 0.002 + kGyroQuant);

        const double aq = m.linear_acceleration.x / kAccelQuant;
        const double gq = m.angular_velocity.z / kGyroQuant;
        EXPECT_NEAR(aq, std::round(aq), 1e-6);
        EXPECT_NEAR(gq, std::round(gq), 1e-6);
    }
}

TEST_F(Ros2Fixture, InvertedSixAxisImuScalesPreNoisePreservesGravityAndAdcLsbWithoutDoubleScaling)
{
    constexpr double kGravity    = 9.80665;
    constexpr double kAccelScale = 0.9684;
    constexpr double kGyroScale  = 0.9931;
    constexpr double kAccelQuant = 0.004789;
    constexpr double kGyroQuant  = 0.0010652;
    const int        base_port   = 27940;

    rclcpp::NodeOptions imu_opts;
    imu_opts.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_inv_rate/imu_raw"),
        rclcpp::Parameter("out_topic", "/test_inv_rate/imu"),
        rclcpp::Parameter("fault_topic", "/test_inv_rate/fault/imu"),
        rclcpp::Parameter("clock_gz_topic", "/test_inv_rate/clock"),
        rclcpp::Parameter("host_clock_rate_scale", true),
        rclcpp::Parameter("noise_seed", int64_t{4242}),
        rclcpp::Parameter("jitter_seed", int64_t{4243}),
        rclcpp::Parameter("accel_noise_std_mps2", 0.0),
        rclcpp::Parameter("gyro_noise_std_rad_s", 0.0),
        rclcpp::Parameter("accel_bias_rw_std", 0.0),
        rclcpp::Parameter("gyro_bias_rw_std", 0.0),
        rclcpp::Parameter("accel_scale", kAccelScale),
        rclcpp::Parameter("gyro_scale", kGyroScale),
        rclcpp::Parameter("accel_quant_mps2", kAccelQuant),
        rclcpp::Parameter("gyro_quant_rad_s", kGyroQuant),
        rclcpp::Parameter("reports_orientation", false),
        rclcpp::Parameter("stamp_latency_s", 0.0),
        rclcpp::Parameter("latency_jitter_s", 0.0),
    });
    auto imu_node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(imu_opts);

    rclcpp::NodeOptions br_opts;
    br_opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_inv_rate"),
        rclcpp::Parameter("contacts_topic", "/test_inv_rate/contacts"),
        rclcpp::Parameter("enable_lidar_0", false),
        rclcpp::Parameter("enable_lidar_1", false),
        rclcpp::Parameter("enable_sim_clock", false),
        rclcpp::Parameter("imu_rate_scaled_upstream", true),
        rclcpp::Parameter("wheel_state_port", base_port),
        rclcpp::Parameter("wheel_cmd_port", base_port + 1),
        rclcpp::Parameter("lidar0_port", base_port + 2),
        rclcpp::Parameter("lidar1_port", base_port + 3),
        rclcpp::Parameter("imu_port", base_port + 4),
        rclcpp::Parameter("ground_truth_port", base_port + 5),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(br_opts);
    auto driver = std::make_shared<rclcpp::Node>("test_inv_rate_driver");
    auto raw_pub =
        driver->create_publisher<sensor_msgs::msg::Imu>("/test_inv_rate/imu_raw", rclcpp::SensorDataQoS());

    void *zctx    = zmq_ctx_new();
    ASSERT_NE(zctx, nullptr);
    void *imu_sub = zmq_socket(zctx, ZMQ_SUB);
    ASSERT_NE(imu_sub, nullptr);
    const int linger = 0;
    zmq_setsockopt(imu_sub, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(imu_sub, ZMQ_SUBSCRIBE, "", 0);
    ASSERT_EQ(zmq_connect(imu_sub, ("tcp://127.0.0.1:" + std::to_string(base_port + 4)).c_str()), 0);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3u);
    exec.add_node(imu_node);
    exec.add_node(bridge);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });

    gz::transport::Node gz_pub_node;
    auto                clk_pub = gz_pub_node.Advertise<gz::msgs::Clock>("/test_inv_rate/clock");
    auto                br_clk  = gz_pub_node.Advertise<gz::msgs::Clock>("/clock");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Drive BOTH clocks at 0.5x RTF (+10 ms sim per 20 ms wall) to prove single pre-noise scaling.
    for (int i = 0; i < 10; ++i)
    {
        gz::msgs::Clock cmsg;
        const int64_t   sim_ns = 1000000000LL + static_cast<int64_t>(i) * 10000000LL;
        cmsg.mutable_sim()->set_sec(sim_ns / 1000000000LL);
        cmsg.mutable_sim()->set_nsec(static_cast<int32_t>(sim_ns % 1000000000LL));
        clk_pub.Publish(cmsg);
        br_clk.Publish(cmsg);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Physical upside-down WT901 sample (180 deg roll -> world_q_imu = (1, 0, 0, 0), az = -g, gz = 1.0 rad/s).
    sensor_msgs::msg::Imu sample;
    sample.header.stamp.sec     = 1;
    sample.header.stamp.nanosec = 100000000u;
    sample.orientation.x        = 1.0;
    sample.orientation.y        = 0.0;
    sample.orientation.z        = 0.0;
    sample.orientation.w        = 0.0;
    sample.linear_acceleration.x = 0.0;
    sample.linear_acceleration.y = 0.0;
    sample.linear_acceleration.z = -kGravity;
    sample.angular_velocity.z    = 1.0;

    std::vector<uint8_t> imu_frame;
    zmq_pollitem_t       imu_item{imu_sub, 0, ZMQ_POLLIN, 0};
    for (int i = 0; i < 15 && imu_frame.empty(); ++i)
    {
        raw_pub->publish(sample);
        if (zmq_poll(&imu_item, 1, 60) > 0 && (imu_item.revents & ZMQ_POLLIN))
        {
            zmq_msg_t zm;
            zmq_msg_init(&zm);
            if (zmq_msg_recv(&zm, imu_sub, ZMQ_DONTWAIT) > 0)
            {
                const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&zm));
                imu_frame.assign(ptr, ptr + zmq_msg_size(&zm));
            }
            zmq_msg_close(&zm);
        }
    }

    exec.cancel();
    spin_thread.join();
    zmq_close(imu_sub);
    zmq_ctx_term(zctx);

    ASSERT_GE(imu_frame.size(), 32u + 88u);
    double ax = 0.0, ay = 0.0, az = 0.0, gz_out = 0.0;
    uint32_t imu_flags = 0u;
    // GZS1 IMU payload: accel[3] (0..23), gyro[3] (24..47), quat[4] (48..79), flags (80..83).
    std::memcpy(&ax, imu_frame.data() + 32u + 0u, sizeof(ax));
    std::memcpy(&ay, imu_frame.data() + 32u + 8u, sizeof(ay));
    std::memcpy(&az, imu_frame.data() + 32u + 16u, sizeof(az));
    std::memcpy(&gz_out, imu_frame.data() + 32u + 40u, sizeof(gz_out));
    std::memcpy(&imu_flags, imu_frame.data() + 32u + 80u, sizeof(imu_flags));

    // 1. Inverted static gravity has ZERO +19.29*(1-r^2) corruption: az == quant(-g * 0.9684) ~= -9.496 m/s^2.
    const double exp_az = std::round((-kGravity * kAccelScale) / kAccelQuant) * kAccelQuant;
    EXPECT_NEAR(ax, 0.0, 1e-6);
    EXPECT_NEAR(ay, 0.0, 1e-6);
    EXPECT_NEAR(az, exp_az, 0.01);
    EXPECT_EQ(imu_flags, 0u);

    // 2. Gyro scaled ONCE by ~0.5 * 0.9931 (~0.50), NOT double-scaled (~0.25).
    EXPECT_GT(gz_out, 0.35);
    EXPECT_LT(gz_out, 0.65);

    // 3. Exact 16-bit ADC quantization LSBs survive end-to-end even when r = 0.50!
    EXPECT_NEAR(az / kAccelQuant, std::round(az / kAccelQuant), 1e-6);
    EXPECT_NEAR(gz_out / kGyroQuant, std::round(gz_out / kGyroQuant), 1e-6);
}

TEST_F(Ros2Fixture, ImuNoiseDelayNodeSecondaryOutputTopicAndFramePrefix)
{
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_imu_sec/raw"),
        rclcpp::Parameter("out_topic", "/test_imu_sec/primary"),
        rclcpp::Parameter("secondary_output_topic", "/test_imu_sec/imu"),
        rclcpp::Parameter("frame_prefix", "bot_a/"),
        rclcpp::Parameter("fault_topic", "/test_imu_sec/fault"),
        rclcpp::Parameter("noise_seed", int64_t{1234}),
        rclcpp::Parameter("stamp_latency_s", 0.0),
        rclcpp::Parameter("latency_jitter_s", 0.0),
    });
    auto imu_node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(opt);
    auto driver   = std::make_shared<rclcpp::Node>("test_imu_sec_driver");
    auto raw_pub  = driver->create_publisher<sensor_msgs::msg::Imu>("/test_imu_sec/raw", rclcpp::SensorDataQoS());

    std::mutex              mtx;
    std::condition_variable cv;
    std::string             primary_frame;
    std::string             secondary_frame;
    auto sub_p = driver->create_subscription<sensor_msgs::msg::Imu>(
        "/test_imu_sec/primary", rclcpp::QoS(10).reliable(),
        [&](const sensor_msgs::msg::Imu::SharedPtr m) {
            std::lock_guard<std::mutex> lock(mtx);
            primary_frame = m->header.frame_id;
            cv.notify_all();
        });
    auto sub_s = driver->create_subscription<sensor_msgs::msg::Imu>(
        "/test_imu_sec/imu", rclcpp::QoS(10).reliable(),
        [&](const sensor_msgs::msg::Imu::SharedPtr m) {
            std::lock_guard<std::mutex> lock(mtx);
            secondary_frame = m->header.frame_id;
            cv.notify_all();
        });

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(imu_node);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    sensor_msgs::msg::Imu sample;
    sample.header.frame_id       = "imu_link";
    sample.linear_acceleration.z = 9.80665;
    sample.orientation.w         = 1.0;
    for (int i = 0; i < 10; ++i)
    {
        raw_pub->publish(sample);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        std::lock_guard<std::mutex> lock(mtx);
        if (!primary_frame.empty() && !secondary_frame.empty()) break;
    }

    exec.cancel();
    spin_thread.join();

    EXPECT_EQ(primary_frame, "bot_a/imu_link");
    EXPECT_EQ(secondary_frame, "bot_a/imu_link");
}

TEST_F(Ros2Fixture, BridgeInvertedImuGravityAndCaptureLatencyScaleUnderHalfRealTime)
{
    const int base_port = 41550;
    rclcpp::NodeOptions br_opts;
    br_opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_w2b_rtf"),
        rclcpp::Parameter("contacts_topic", "/test_w2b_rtf/contacts"),
        rclcpp::Parameter("enable_lidar_0", false),
        rclcpp::Parameter("enable_lidar_1", false),
        rclcpp::Parameter("enable_sim_clock", false),
        rclcpp::Parameter("imu_uses_sim_time_stamp", true),
        rclcpp::Parameter("imu_rate_scaled_upstream", false),
        rclcpp::Parameter("wheel_state_port", base_port),
        rclcpp::Parameter("wheel_cmd_port", base_port + 1),
        rclcpp::Parameter("lidar0_port", base_port + 2),
        rclcpp::Parameter("lidar1_port", base_port + 3),
        rclcpp::Parameter("imu_port", base_port + 4),
        rclcpp::Parameter("ground_truth_port", base_port + 5),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(br_opts);
    auto driver = std::make_shared<rclcpp::Node>("test_w2b_rtf_driver");
    auto imu_pub = driver->create_publisher<sensor_msgs::msg::Imu>(
        "/test_w2b_rtf/imu", rclcpp::QoS(10).reliable());

    void *zctx    = zmq_ctx_new();
    void *imu_sub = zmq_socket(zctx, ZMQ_SUB);
    const int linger = 0;
    zmq_setsockopt(imu_sub, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(imu_sub, ZMQ_SUBSCRIBE, "", 0);
    ASSERT_EQ(zmq_connect(imu_sub, ("tcp://127.0.0.1:" + std::to_string(base_port + 4)).c_str()), 0);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(bridge);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });

    gz::transport::Node gz_pub_node;
    auto clk_pub = gz_pub_node.Advertise<gz::msgs::Clock>("/clock");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Drive /clock at 0.5x RTF (+10 ms sim per 20 ms wall).
    int64_t last_clk_sim_ns = 10000000000LL;
    for (int i = 0; i < 10; ++i)
    {
        last_clk_sim_ns = 10000000000LL + static_cast<int64_t>(i) * 10000000LL;
        gz::msgs::Clock cmsg;
        cmsg.mutable_sim()->set_sec(last_clk_sim_ns / 1000000000LL);
        cmsg.mutable_sim()->set_nsec(static_cast<int32_t>(last_clk_sim_ns % 1000000000LL));
        clk_pub.Publish(cmsg);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Publish one more fresh clock tick right before IMU so clock_mono_ns is known.
    last_clk_sim_ns += 10000000LL;
    const int64_t clk_mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                    std::chrono::steady_clock::now().time_since_epoch())
                                    .count();
    {
        gz::msgs::Clock cmsg;
        cmsg.mutable_sim()->set_sec(last_clk_sim_ns / 1000000000LL);
        cmsg.mutable_sim()->set_nsec(static_cast<int32_t>(last_clk_sim_ns % 1000000000LL));
        clk_pub.Publish(cmsg);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));

    // Inverted stationary IMU (spawn-relative identity quat, az = -9.80665), captured 50 ms sim-time ago.
    // At RTF = 0.5, 50 ms sim-time corresponds to ~100 ms host monotonic latency.
    const int64_t         frame_sim_ns = last_clk_sim_ns - 50000000LL;
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp.sec     = static_cast<int32_t>(frame_sim_ns / 1000000000LL);
    imu_msg.header.stamp.nanosec = static_cast<uint32_t>(frame_sim_ns % 1000000000LL);
    imu_msg.linear_acceleration.z = -9.80665;
    imu_msg.orientation.w         = 1.0;

    std::vector<uint8_t> imu_frame;
    zmq_pollitem_t       imu_item{imu_sub, 0, ZMQ_POLLIN, 0};
    for (int i = 0; i < 10 && imu_frame.empty(); ++i)
    {
        imu_pub->publish(imu_msg);
        if (zmq_poll(&imu_item, 1, 60) > 0 && (imu_item.revents & ZMQ_POLLIN))
        {
            zmq_msg_t zm;
            zmq_msg_init(&zm);
            if (zmq_msg_recv(&zm, imu_sub, ZMQ_DONTWAIT) > 0)
            {
                const auto *ptr = static_cast<const uint8_t *>(zmq_msg_data(&zm));
                imu_frame.assign(ptr, ptr + zmq_msg_size(&zm));
            }
            zmq_msg_close(&zm);
        }
    }

    exec.cancel();
    spin_thread.join();
    zmq_close(imu_sub);
    zmq_ctx_term(zctx);

    ASSERT_GE(imu_frame.size(), 32u + 88u);
    int64_t gzs1_stamp_ns = 0;
    double  az_out        = 0.0;
    std::memcpy(&gzs1_stamp_ns, imu_frame.data() + 16u, sizeof(gzs1_stamp_ns));
    std::memcpy(&az_out, imu_frame.data() + 32u + 16u, sizeof(az_out));

    // 1. Inverted static gravity must remain -9.80665 (NOT corrupted toward +4.90 by hardcoded +Z gravity).
    EXPECT_NEAR(az_out, -9.80665, 0.05);

    // 2. Capture age relative to clk_mono_ns must scale by 1/RTF (~100 ms, strictly > 75 ms, < 135 ms).
    const double age_ms = static_cast<double>(clk_mono_ns - gzs1_stamp_ns) * 1e-6;
    EXPECT_GT(age_ms, 75.0) << "expected ~100 ms scaled age at RTF=0.5, got " << age_ms << " ms";
    EXPECT_LT(age_ms, 135.0) << "expected ~100 ms scaled age at RTF=0.5, got " << age_ms << " ms";
}

TEST_F(Ros2Fixture, Ros2StandardAdapterParameterizesArmOpticalDepthHalfPxGripperLiftAndShutsDownCleanly)
{
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
        rclcpp::Parameter("topic_prefix", "/test_std_w2b"),
        rclcpp::Parameter("has_depth", true),
        rclcpp::Parameter("depth_width", 64),
        rclcpp::Parameter("depth_height", 48),
        rclcpp::Parameter("depth0_frame", "wrist_d435_depth_optical_frame"),
        rclcpp::Parameter("enable_arm", true),
        rclcpp::Parameter("arm_joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}),
        rclcpp::Parameter("arm_max_joint_vel_rad_s", 4.8),
        rclcpp::Parameter("check_arm_clearance", false),
        rclcpp::Parameter("enable_gripper", true),
        rclcpp::Parameter("gripper_joint_names",
                          std::vector<std::string>{"gripper_left_joint", "gripper_right_joint"}),
        rclcpp::Parameter("gripper_joint_closed", -0.010),
        rclcpp::Parameter("gripper_joint_open", 0.019),
        rclcpp::Parameter("lift_joint", "lift_deck_joint"),
        rclcpp::Parameter("gz_lift_state_topic", "/test_std_w2b/lift_joint_state"),
        rclcpp::Parameter("initial_lift_height_m", 0.02),
    });
    auto adapter = std::make_shared<gazebo_sim_bridge::Ros2StandardAdapterNode>(opts);
    auto driver  = std::make_shared<rclcpp::Node>("test_std_w2b_driver");

    std::mutex                   mtx;
    std::condition_variable      cv;
    sensor_msgs::msg::CameraInfo got_cam_info{};
    bool                         has_cam_info = false;
    sensor_msgs::msg::JointState got_js{};
    bool                         has_full_js = false;
    bool                         got_arm_cmd = false;

    auto info_sub = driver->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/test_std_w2b/depth_0/camera_info", rclcpp::QoS(10),
        [&](const sensor_msgs::msg::CameraInfo::SharedPtr m) {
            std::lock_guard<std::mutex> lock(mtx);
            got_cam_info = *m;
            has_cam_info = true;
            cv.notify_all();
        });
    auto js_sub = driver->create_subscription<sensor_msgs::msg::JointState>(
        "/test_std_w2b/joint_states", rclcpp::QoS(10),
        [&](const sensor_msgs::msg::JointState::SharedPtr m) {
            std::lock_guard<std::mutex> lock(mtx);
            got_js = *m;
            if (m->name.size() >= 9u) has_full_js = true;
            cv.notify_all();
        });
    auto depth_pub = driver->create_publisher<sensor_msgs::msg::Image>("/test_std_w2b/depth_0/image", rclcpp::QoS(10));
    auto traj_pub  = driver->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/test_std_w2b/arm_controller/joint_trajectory", rclcpp::QoS(10));

    gz::transport::Node gz_node;
    auto wheel_pub   = gz_node.Advertise<gz::msgs::Bytes>("/test_std_w2b/wheel_state");
    auto arm_pub     = gz_node.Advertise<gz::msgs::Bytes>("/test_std_w2b/arm_state");
    auto gripper_pub = gz_node.Advertise<gz::msgs::Bytes>("/test_std_w2b/gripper_state");
    auto lift_pub    = gz_node.Advertise<gz::msgs::Model>("/test_std_w2b/lift_joint_state");
    std::function<void(const gz::msgs::Bytes &)> on_arm_cmd = [&](const gz::msgs::Bytes &m) {
        gazebo_sim::PluginArmCmdPacket pkt{};
        std::string                    why;
        if (gazebo_sim::decodePluginArmCmd(m.data(), pkt, why) && pkt.target_rad.size() == 4u)
        {
            std::lock_guard<std::mutex> lock(mtx);
            got_arm_cmd = true;
            cv.notify_all();
        }
    };
    ASSERT_TRUE(gz_node.Subscribe("/test_std_w2b/arm_cmd", on_arm_cmd));

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(adapter);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });
    struct SpinGuard
    {
        rclcpp::executors::MultiThreadedExecutor &ex;
        std::thread                              &th;
        ~SpinGuard()
        {
            ex.cancel();
            if (th.joinable()) th.join();
        }
    } spin_guard{exec, spin_thread};
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // 1. Depth CameraInfo uses configured optical frame and 0.5 px principal point (31.5, 23.5).
    sensor_msgs::msg::Image dimg;
    dimg.width  = 64u;
    dimg.height = 48u;
    for (int i = 0; i < 8; ++i)
    {
        depth_pub->publish(dimg);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        std::lock_guard<std::mutex> lock(mtx);
        if (has_cam_info) break;
    }
    {
        std::lock_guard<std::mutex> lock(mtx);
        ASSERT_TRUE(has_cam_info);
        EXPECT_EQ(got_cam_info.header.frame_id, "wrist_d435_depth_optical_frame");
        EXPECT_NEAR(got_cam_info.k[2], 31.5, 1e-9);
        EXPECT_NEAR(got_cam_info.k[5], 23.5, 1e-9);
        EXPECT_NEAR(got_cam_info.p[2], 31.5, 1e-9);
        EXPECT_NEAR(got_cam_info.p[6], 23.5, 1e-9);
    }

    // 2. Publish 4-DOF arm state, gripper state, lift state, and wheel state -> check /joint_states.
    gazebo_sim::PluginArmStatePacket arm_pkt{};
    arm_pkt.sim_ns    = 1000000000LL;
    arm_pkt.pos_rad   = {0.1, 0.2, 0.3, 0.4};
    arm_pkt.vel_rad_s = {0.0, 0.0, 0.0, 0.0};
    arm_pkt.effort_nm = {0.0, 0.0, 0.0, 0.0};
    gz::msgs::Bytes arm_msg;
    arm_msg.set_data(gazebo_sim::encodePluginArmState(arm_pkt));

    gazebo_sim::PluginGripperStatePacket grp_pkt{};
    grp_pkt.sim_ns        = 1000000000LL;
    grp_pkt.position_norm = 0.5;
    grp_pkt.min_phys      = 0.020;
    grp_pkt.max_phys      = 0.078;
    gz::msgs::Bytes grp_msg;
    grp_msg.set_data(gazebo_sim::encodePluginGripperState(grp_pkt));

    gz::msgs::Model lift_msg;
    auto           *lj = lift_msg.add_joint();
    lj->set_name("lift_deck_joint");
    lj->mutable_axis1()->set_position(0.075);
    lj->mutable_axis1()->set_velocity(0.01);

    gazebo_sim::PluginWheelStatePacket whl_pkt{};
    whl_pkt.sim_ns = 1000000000LL;
    gz::msgs::Bytes whl_msg;
    whl_msg.set_data(gazebo_sim::encodePluginWheelState(whl_pkt));

    for (int i = 0; i < 12; ++i)
    {
        arm_pub.Publish(arm_msg);
        gripper_pub.Publish(grp_msg);
        lift_pub.Publish(lift_msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        wheel_pub.Publish(whl_msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        std::lock_guard<std::mutex> lock(mtx);
        if (has_full_js) break;
    }

    {
        std::lock_guard<std::mutex> lock(mtx);
        ASSERT_TRUE(has_full_js) << "received joint count=" << got_js.name.size();
        const auto find_joint = [&](const std::string &jname) -> int {
            for (std::size_t i = 0; i < got_js.name.size(); ++i)
                if (got_js.name[i] == jname) return static_cast<int>(i);
            return -1;
        };
        EXPECT_GE(find_joint("joint1"), 0);
        EXPECT_GE(find_joint("joint4"), 0);
        const int gl_idx = find_joint("gripper_left_joint");
        const int gr_idx = find_joint("gripper_right_joint");
        const int lf_idx = find_joint("lift_deck_joint");
        ASSERT_GE(gl_idx, 0);
        ASSERT_GE(gr_idx, 0);
        ASSERT_GE(lf_idx, 0);
        EXPECT_NEAR(got_js.position[gl_idx], 0.0045, 1e-4);
        EXPECT_NEAR(got_js.position[gr_idx], 0.0045, 1e-4);
        EXPECT_NEAR(got_js.position[lf_idx], 0.075, 1e-4);
    }

    // 3. 4-DOF JointTrajectory is accepted and forwarded over gz-transport arm_cmd.
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = {"joint1", "joint2", "joint3", "joint4"};
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions           = {0.2, -0.3, 0.4, 0.1};
    pt.time_from_start.sec = 1;
    traj.points.push_back(pt);
    for (int i = 0; i < 8; ++i)
    {
        traj_pub->publish(traj);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        std::lock_guard<std::mutex> lock(mtx);
        if (got_arm_cmd) break;
    }
    EXPECT_TRUE(got_arm_cmd);

    // 4. Clean teardown while gz wheel traffic is still arriving (no SIGABRT).
    std::atomic<bool> stop_spam{false};
    std::thread spam_thread([&]() {
        while (!stop_spam.load(std::memory_order_acquire))
        {
            wheel_pub.Publish(whl_msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    exec.cancel();
    spin_thread.join();
    adapter.reset();
    stop_spam.store(true, std::memory_order_release);
    spam_thread.join();
}

TEST_F(Ros2Fixture, D455DepthProcessorZeroCopyRgbAndSubscriberGatedPointCloud)
{
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({
        rclcpp::Parameter("topic_ns", "/test_d455_zc"),
        rclcpp::Parameter("enable_aligned_depth", true),
        rclcpp::Parameter("enable_pointcloud", true),
        rclcpp::Parameter("enable_color", true),
        rclcpp::Parameter("subpixel_rms_px", 0.0),
        rclcpp::Parameter("floor_noise_std_m", 0.0),
        rclcpp::Parameter("rng_seed", int64_t{77}),
    });
    auto proc   = std::make_shared<gazebo_sim_bridge::D455DepthProcessorNode>(opt);
    auto driver = std::make_shared<rclcpp::Node>("test_d455_zc_driver");

    auto raw_pub = driver->create_publisher<sensor_msgs::msg::Image>("/test_d455_zc/gz_depth_raw",
                                                                     rclcpp::SensorDataQoS());
    auto dinfo_pub = driver->create_publisher<sensor_msgs::msg::CameraInfo>("/test_d455_zc/gz_depth_raw/camera_info",
                                                                            rclcpp::SensorDataQoS());
    auto cinfo_pub = driver->create_publisher<sensor_msgs::msg::CameraInfo>("/test_d455_zc/color/camera_info",
                                                                            rclcpp::SensorDataQoS());
    auto color_pub = driver->create_publisher<sensor_msgs::msg::Image>("/test_d455_zc/color/image_raw",
                                                                       rclcpp::SensorDataQoS());

    std::mutex                        mtx;
    std::condition_variable           cv;
    int                               depth_count = 0;
    int                               pc_count    = 0;
    sensor_msgs::msg::PointCloud2     last_pc;

    auto depth_sub = driver->create_subscription<sensor_msgs::msg::Image>(
        "/test_d455_zc/depth/image_rect_raw", rclcpp::QoS(4).reliable(),
        [&](const sensor_msgs::msg::Image::SharedPtr msg) {
            if (msg->encoding != "16UC1") return;
            std::lock_guard<std::mutex> lock(mtx);
            ++depth_count;
            cv.notify_all();
        });

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(proc);
    exec.add_node(driver);
    std::thread spin_thread([&]() { exec.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(120));

    constexpr uint32_t kW = 8u;
    constexpr uint32_t kH = 6u;
    sensor_msgs::msg::CameraInfo ci;
    ci.width  = kW;
    ci.height = kH;
    ci.k      = {200.0, 0.0, 4.0, 0.0, 200.0, 3.0, 0.0, 0.0, 1.0};
    ci.p      = {200.0, 0.0, 4.0, 0.0, 0.0, 200.0, 3.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    dinfo_pub->publish(ci);
    cinfo_pub->publish(ci);

    sensor_msgs::msg::Image color;
    color.width        = kW;
    color.height       = kH;
    color.encoding     = "rgb8";
    color.step         = kW * 3u;
    color.data.resize(kW * kH * 3u);
    for (std::size_t i = 0; i < kW * kH; ++i)
    {
        color.data[i * 3u + 0u] = 17u;
        color.data[i * 3u + 1u] = 123u;
        color.data[i * 3u + 2u] = 245u;
    }
    color_pub->publish(color);

    sensor_msgs::msg::Image raw;
    raw.width    = kW;
    raw.height   = kH;
    raw.encoding = "32FC1";
    raw.step     = kW * sizeof(float);
    std::vector<float> px(kW * kH, 2.0f);
    raw.data.resize(px.size() * sizeof(float));
    std::memcpy(raw.data.data(), px.data(), raw.data.size());

    // 1. With only raw depth subscribed, depth frames flow cleanly.
    for (int i = 0; i < 10; ++i)
    {
        raw_pub->publish(raw);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        std::lock_guard<std::mutex> lock(mtx);
        if (depth_count > 0) break;
    }
    EXPECT_GT(depth_count, 0);

    // 2. Connect PointCloud2 subscriber (0 -> 1): immediately receives colored XYZRGB cloud from zero-copy color msg.
    auto pc_sub = driver->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/test_d455_zc/depth/color/points", rclcpp::QoS(4).reliable(),
        [&](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mtx);
            last_pc = *msg;
            ++pc_count;
            cv.notify_all();
        });
    std::this_thread::sleep_for(std::chrono::milliseconds(120));

    for (int i = 0; i < 15; ++i)
    {
        dinfo_pub->publish(ci);
        cinfo_pub->publish(ci);
        color_pub->publish(color);
        raw_pub->publish(raw);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        std::lock_guard<std::mutex> lock(mtx);
        if (pc_count > 0) break;
    }

    exec.cancel();
    spin_thread.join();

    ASSERT_GT(pc_count, 0);
    EXPECT_GT(last_pc.width, 0u);
    EXPECT_EQ(last_pc.point_step, 16u);
    EXPECT_EQ(last_pc.header.frame_id, "front_d455_color_optical_frame");
    ASSERT_GE(last_pc.data.size(), 16u);
    uint32_t packed_rgb = 0u;
    std::memcpy(&packed_rgb, last_pc.data.data() + 12u, 4u);
    EXPECT_EQ(packed_rgb, gazebo_sim::packRgb8(17u, 123u, 245u));
}

TEST_F(Ros2Fixture, GazeboSimLinkBridgePreservesSweptLidarAcquisitionTime)
{
    const int           base_port = 40150;
    rclcpp::NodeOptions br_opts;
    br_opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_lidar_acq"),
        rclcpp::Parameter("enable_lidar_0", true),
        rclcpp::Parameter("enable_lidar_1", false),
        rclcpp::Parameter("enable_sim_clock", false),
        rclcpp::Parameter("wheel_state_port", base_port),
        rclcpp::Parameter("wheel_cmd_port", base_port + 1),
        rclcpp::Parameter("lidar0_port", base_port + 2),
        rclcpp::Parameter("lidar1_port", base_port + 3),
        rclcpp::Parameter("imu_port", base_port + 4),
        rclcpp::Parameter("ground_truth_port", base_port + 5),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(br_opts);

    void     *zctx = zmq_ctx_new();
    void     *sub  = zmq_socket(zctx, ZMQ_SUB);
    const int linger = 0;
    const int rcvto  = 1500;
    zmq_setsockopt(sub, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(sub, ZMQ_RCVTIMEO, &rcvto, sizeof(rcvto));
    zmq_setsockopt(sub, ZMQ_SUBSCRIBE, "", 0);
    ASSERT_EQ(zmq_connect(sub, ("tcp://127.0.0.1:" + std::to_string(base_port + 2)).c_str()), 0);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(bridge);
    std::thread spin_thread([&]() { exec.spin(); });

    gz::transport::Node gz_pub_node;
    auto swept_pub = gz_pub_node.Advertise<gz::msgs::Bytes>("/test_lidar_acq/lidar_0/swept");
    std::this_thread::sleep_for(std::chrono::milliseconds(180));

    auto make_swpt = [](bool with_trailer, int64_t acq_start_ns, int64_t acq_end_ns) {
        std::string pkt;
        auto put = [&](auto v) {
            const char *p = reinterpret_cast<const char *>(&v);
            pkt.append(p, sizeof(v));
        };
        const uint32_t magic      = 0x54505753u;
        const uint16_t sid        = 0u;
        const uint16_t flags      = with_trailer ? gazebo_sim::kSweptPktFlagHasAcqMonoNs : 0u;
        const int64_t  sim_start  = 1'000'000LL;
        const int64_t  sim_end    = 67'000'000LL;
        const float    amin       = -1.0f;
        const float    ainc       = 0.5f;
        const float    rmin       = 0.05f;
        const float    rmax       = 25.0f;
        const int32_t  sdir       = 1;
        const uint32_t n          = 3u;
        put(magic);
        put(sid);
        put(flags);
        put(sim_start);
        put(sim_end);
        put(amin);
        put(ainc);
        put(rmin);
        put(rmax);
        put(sdir);
        put(n);
        for (float r : {2.0f, 3.0f, 4.0f}) put(r);
        for (float it : {100.0f, 100.0f, 100.0f}) put(it);
        for (int32_t o : {0, 33000, 66000}) put(o);
        if (with_trailer)
        {
            put(acq_start_ns);
            put(acq_end_ns);
        }
        gz::msgs::Bytes m;
        m.set_data(pkt);
        return m;
    };

    auto recv_scan = [&](gazebo_sim_bridge::DecodedFrame<gazebo_sim_bridge::LidarScanPayload> &out) {
        std::vector<uint8_t> buf(4096u);
        const int            got = zmq_recv(sub, buf.data(), buf.size(), 0);
        if (got <= 0) return false;
        std::string why;
        auto        dec = gazebo_sim_bridge::decodeLidarScan(buf.data(), static_cast<std::size_t>(got), why);
        if (!dec) return false;
        out = std::move(*dec);
        return true;
    };

    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::steady_clock::now().time_since_epoch())
                               .count();
    // 1. Valid acquisition bounds with 40 ms pre-relay delay and 75 ms host sweep span (RTF drop).
    const int64_t acq_end_ns   = now_ns - 40'000'000LL;
    const int64_t acq_start_ns = acq_end_ns - 75'000'000LL;
    swept_pub.Publish(make_swpt(true, acq_start_ns, acq_end_ns));

    gazebo_sim_bridge::DecodedFrame<gazebo_sim_bridge::LidarScanPayload> dec1;
    ASSERT_TRUE(recv_scan(dec1));
    EXPECT_EQ(dec1.header.flags, gazebo_sim_bridge::kGzs1HeaderFlagAcquisitionTimeValid);
    EXPECT_EQ(dec1.header.stamp_mono_ns, acq_end_ns);
    EXPECT_EQ(dec1.payload.scan_start_ns, acq_start_ns);
    EXPECT_EQ(dec1.payload.scan_end_ns, acq_end_ns);
    ASSERT_EQ(dec1.payload.beam_time_offset_us.size(), 3u);
    EXPECT_EQ(dec1.payload.beam_time_offset_us[0], 0);
    EXPECT_EQ(dec1.payload.beam_time_offset_us[2], 75000);

    // 2. Legacy packet without trailer -> flags == 0 (unknown provenance).
    swept_pub.Publish(make_swpt(false, 0, 0));
    gazebo_sim_bridge::DecodedFrame<gazebo_sim_bridge::LidarScanPayload> dec2;
    ASSERT_TRUE(recv_scan(dec2));
    EXPECT_EQ(dec2.header.flags, 0u);
    EXPECT_GE(dec2.payload.scan_end_ns, now_ns);

    // 3. Future timestamp (acq_end_ns > recv_mono_ns) -> MUST NOT clamp and claim valid -> flags == 0.
    swept_pub.Publish(make_swpt(true, now_ns + 5'000'000LL, now_ns + 70'000'000LL));
    gazebo_sim_bridge::DecodedFrame<gazebo_sim_bridge::LidarScanPayload> dec3;
    ASSERT_TRUE(recv_scan(dec3));
    EXPECT_EQ(dec3.header.flags, 0u);

    exec.cancel();
    spin_thread.join();
    zmq_close(sub);
    zmq_ctx_term(zctx);
}

TEST_F(Ros2Fixture, GazeboSimLinkBridgeNativeIpcLidarEndpoint)
{
    const int base_port = 29450;
    // Reject non-ipc and path-traversal endpoints fail-closed.
    for (const std::string &bad_ep :
         {std::string("tcp://127.0.0.1:26560"), std::string("ipc://relative.ipc"),
          std::string("ipc:///tmp/../escape.ipc"), std::string("ipc:///tmp/dir/")})
    {
        rclcpp::NodeOptions bad_opts;
        bad_opts.parameter_overrides({
            rclcpp::Parameter("bind_host", "127.0.0.1"),
            rclcpp::Parameter("topic_prefix", "/test_bad_ipc"),
            rclcpp::Parameter("enable_lidar_0", true),
            rclcpp::Parameter("lidar0_ipc_endpoint", bad_ep),
            rclcpp::Parameter("wheel_state_port", base_port),
            rclcpp::Parameter("wheel_cmd_port", base_port + 1),
            rclcpp::Parameter("lidar0_port", base_port + 2),
            rclcpp::Parameter("lidar1_port", base_port + 3),
            rclcpp::Parameter("imu_port", base_port + 4),
            rclcpp::Parameter("ground_truth_port", base_port + 5),
        });
        EXPECT_THROW((void)std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(bad_opts), std::invalid_argument)
            << "bad_ep=" << bad_ep;
    }

    const std::string ipc_path = "/tmp/gzs1_test_lidar0_native_" + std::to_string(::getpid()) + ".ipc";
    const std::string ipc_ep   = "ipc://" + ipc_path;
    ::unlink(ipc_path.c_str());

    rclcpp::NodeOptions br_opts;
    br_opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_native_ipc"),
        rclcpp::Parameter("enable_lidar_0", true),
        rclcpp::Parameter("enable_lidar_1", false),
        rclcpp::Parameter("enable_sim_clock", false),
        rclcpp::Parameter("lidar0_ipc_endpoint", ipc_ep),
        rclcpp::Parameter("wheel_state_port", base_port),
        rclcpp::Parameter("wheel_cmd_port", base_port + 1),
        rclcpp::Parameter("lidar0_port", base_port + 2),
        rclcpp::Parameter("lidar1_port", base_port + 3),
        rclcpp::Parameter("imu_port", base_port + 4),
        rclcpp::Parameter("ground_truth_port", base_port + 5),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(br_opts);

    void     *zctx    = zmq_ctx_new();
    void     *sub_tcp = zmq_socket(zctx, ZMQ_SUB);
    void     *sub_ipc = zmq_socket(zctx, ZMQ_SUB);
    const int linger  = 0;
    const int rcvto   = 1500;
    for (void *s : {sub_tcp, sub_ipc})
    {
        zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
        zmq_setsockopt(s, ZMQ_RCVTIMEO, &rcvto, sizeof(rcvto));
        zmq_setsockopt(s, ZMQ_SUBSCRIBE, "", 0);
    }
    ASSERT_EQ(zmq_connect(sub_tcp, ("tcp://127.0.0.1:" + std::to_string(base_port + 2)).c_str()), 0);
    ASSERT_EQ(zmq_connect(sub_ipc, ipc_ep.c_str()), 0);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(bridge);
    std::thread spin_thread([&]() { exec.spin(); });

    gz::transport::Node gz_pub_node;
    auto                swept_pub = gz_pub_node.Advertise<gz::msgs::Bytes>("/test_native_ipc/lidar_0/swept");
    std::this_thread::sleep_for(std::chrono::milliseconds(180));

    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::steady_clock::now().time_since_epoch())
                               .count();
    const int64_t acq_end_ns   = now_ns - 15'000'000LL;
    const int64_t acq_start_ns = acq_end_ns - 50'000'000LL;
    std::string   pkt;
    auto          put = [&](auto v) {
        const char *p = reinterpret_cast<const char *>(&v);
        pkt.append(p, sizeof(v));
    };
    put(uint32_t{0x54505753u});
    put(uint16_t{0u});
    put(uint16_t{gazebo_sim::kSweptPktFlagHasAcqMonoNs});
    put(int64_t{1'000'000LL});
    put(int64_t{51'000'000LL});
    put(float{-1.0f});
    put(float{0.5f});
    put(float{0.05f});
    put(float{25.0f});
    put(int32_t{1});
    put(uint32_t{2u});
    put(float{2.5f});
    put(float{3.5f});
    put(float{100.0f});
    put(float{100.0f});
    put(int32_t{0});
    put(int32_t{50000});
    put(acq_start_ns);
    put(acq_end_ns);
    gz::msgs::Bytes msg;
    msg.set_data(pkt);
    swept_pub.Publish(msg);

    std::vector<uint8_t> buf_tcp(4096u), buf_ipc(4096u);
    const int            n_tcp = zmq_recv(sub_tcp, buf_tcp.data(), buf_tcp.size(), 0);
    const int            n_ipc = zmq_recv(sub_ipc, buf_ipc.data(), buf_ipc.size(), 0);
    ASSERT_GT(n_tcp, 0);
    ASSERT_EQ(n_ipc, n_tcp);
    buf_tcp.resize(static_cast<std::size_t>(n_tcp));
    buf_ipc.resize(static_cast<std::size_t>(n_ipc));
    EXPECT_EQ(buf_tcp, buf_ipc);

    std::string why;
    auto        dec = gazebo_sim_bridge::decodeLidarScan(buf_ipc.data(), buf_ipc.size(), why);
    ASSERT_TRUE(dec.has_value()) << why;
    EXPECT_EQ(dec->header.flags, gazebo_sim_bridge::kGzs1HeaderFlagAcquisitionTimeValid);
    EXPECT_EQ(dec->payload.scan_start_ns, acq_start_ns);
    EXPECT_EQ(dec->payload.scan_end_ns, acq_end_ns);

    exec.cancel();
    spin_thread.join();
    zmq_close(sub_tcp);
    zmq_close(sub_ipc);
    zmq_ctx_term(zctx);
    bridge.reset();
    EXPECT_NE(::access(ipc_path.c_str(), F_OK), 0);
}

TEST_F(Ros2Fixture, GazeboSimLinkBridgeGroundTruthLogsLidarRangeBiasPerSensor)
{
    const int           base_port = 40350;
    rclcpp::NodeOptions br_opts;
    br_opts.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("topic_prefix", "/test_gt_bias"),
        rclcpp::Parameter("enable_lidar_0", true),
        rclcpp::Parameter("enable_lidar_1", true),
        rclcpp::Parameter("enable_sim_clock", false),
        rclcpp::Parameter("wheel_state_port", base_port),
        rclcpp::Parameter("wheel_cmd_port", base_port + 1),
        rclcpp::Parameter("lidar0_port", base_port + 2),
        rclcpp::Parameter("lidar1_port", base_port + 3),
        rclcpp::Parameter("imu_port", base_port + 4),
        rclcpp::Parameter("ground_truth_port", base_port + 5),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(br_opts);

    void     *zctx   = zmq_ctx_new();
    void     *sub_gt = zmq_socket(zctx, ZMQ_SUB);
    void     *sub_l0 = zmq_socket(zctx, ZMQ_SUB);
    const int linger = 0;
    const int rcvto  = 1500;
    for (void *s : {sub_gt, sub_l0})
    {
        zmq_setsockopt(s, ZMQ_LINGER, &linger, sizeof(linger));
        zmq_setsockopt(s, ZMQ_RCVTIMEO, &rcvto, sizeof(rcvto));
        zmq_setsockopt(s, ZMQ_SUBSCRIBE, "", 0);
    }
    ASSERT_EQ(zmq_connect(sub_gt, ("tcp://127.0.0.1:" + std::to_string(base_port + 5)).c_str()), 0);
    ASSERT_EQ(zmq_connect(sub_l0, ("tcp://127.0.0.1:" + std::to_string(base_port + 2)).c_str()), 0);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2u);
    exec.add_node(bridge);
    std::thread spin_thread([&]() { exec.spin(); });

    gz::transport::Node gz_pub_node;
    auto gt_pub = gz_pub_node.Advertise<gz::msgs::StringMsg>("/test_gt_bias/ground_truth");
    auto l0_pub = gz_pub_node.Advertise<gz::msgs::Bytes>("/test_gt_bias/lidar_0/swept");
    auto l1_pub = gz_pub_node.Advertise<gz::msgs::Bytes>("/test_gt_bias/lidar_1/swept");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    auto make_swpt = [](uint16_t sid, uint16_t flags, int64_t sim_end_ns, int64_t acq_start_ns,
                        int64_t acq_end_ns, double bias_m) {
        std::string pkt;
        auto        put = [&](auto v) {
            const char *p = reinterpret_cast<const char *>(&v);
            pkt.append(p, sizeof(v));
        };
        put(uint32_t{0x54505753u});
        put(sid);
        put(flags);
        put(int64_t{sim_end_ns - 50'000'000LL});
        put(sim_end_ns);
        put(float{-1.0f});
        put(float{0.5f});
        put(float{0.05f});
        put(float{25.0f});
        put(int32_t{1});
        put(uint32_t{2u});
        put(float{2.5f});
        put(float{3.5f});
        put(float{100.0f});
        put(float{100.0f});
        put(int32_t{0});
        put(int32_t{50000});
        if ((flags & gazebo_sim::kSweptPktFlagHasAcqMonoNs) != 0u)
        {
            put(acq_start_ns);
            put(acq_end_ns);
        }
        if ((flags & gazebo_sim::kSweptPktFlagHasRangeBiasM) != 0u)
        {
            put(bias_m);
        }
        gz::msgs::Bytes m;
        m.set_data(pkt);
        return m;
    };

    auto send_gt_and_recv = [&](int64_t sim_ns, std::string &out_json) {
        gz::msgs::StringMsg g;
        g.set_data("{\"sim_time_ns\":" + std::to_string(sim_ns) + ",\"x\":1.000000,\"y\":2.000000}");
        gt_pub.Publish(g);
        std::vector<char> buf(4096u);
        const int         got = zmq_recv(sub_gt, buf.data(), buf.size(), 0);
        if (got <= 0) return false;
        out_json.assign(buf.data(), static_cast<std::size_t>(got));
        return true;
    };

    // 1. Before any LiDAR scan: backward-compatible empty lidar_range_bias_m object.
    std::string gt1;
    ASSERT_TRUE(send_gt_and_recv(100'000'000LL, gt1));
    EXPECT_NE(gt1.find("\"lidar_range_bias_m\":{}"), std::string::npos) << gt1;
    EXPECT_NE(gt1.find("\"contacts\":[]"), std::string::npos) << gt1;

    // 2. Sensor 0 SWPT with acq + bias trailers -> updates GT {"0":0.001234} and keeps GZ_LIDAR_SCAN exact.
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::steady_clock::now().time_since_epoch())
                               .count();
    const int64_t acq_end_ns   = now_ns - 20'000'000LL;
    const int64_t acq_start_ns = acq_end_ns - 50'000'000LL;
    const uint16_t both_flags  = static_cast<uint16_t>(
        gazebo_sim::kSweptPktFlagHasAcqMonoNs | gazebo_sim::kSweptPktFlagHasRangeBiasM);
    l0_pub.Publish(make_swpt(0u, both_flags, 200'000'000LL, acq_start_ns, acq_end_ns, 0.001234));
    {
        std::vector<uint8_t> buf(4096u);
        const int            got = zmq_recv(sub_l0, buf.data(), buf.size(), 0);
        ASSERT_GT(got, 0);
        std::string why;
        auto        dec = gazebo_sim_bridge::decodeLidarScan(buf.data(), static_cast<std::size_t>(got), why);
        ASSERT_TRUE(dec.has_value()) << why;
        EXPECT_EQ(dec->header.flags, gazebo_sim_bridge::kGzs1HeaderFlagAcquisitionTimeValid);
        EXPECT_EQ(dec->payload.scan_start_ns, acq_start_ns);
        EXPECT_EQ(dec->payload.scan_end_ns, acq_end_ns);
        ASSERT_EQ(dec->payload.ranges_m.size(), 2u);
        EXPECT_FLOAT_EQ(dec->payload.ranges_m[0], 2.5f);
        EXPECT_FLOAT_EQ(dec->payload.ranges_m[1], 3.5f);
    }
    std::string gt2;
    ASSERT_TRUE(send_gt_and_recv(210'000'000LL, gt2));
    EXPECT_NE(gt2.find("\"lidar_range_bias_m\":{\"0\":0.001234}"), std::string::npos) << gt2;

    // 3. Sensor 1 SWPT with bias trailer ONLY (no acq trailer, e.g. post-pause) -> {"0":0.001234,"1":-0.002500}.
    l1_pub.Publish(make_swpt(1u, gazebo_sim::kSweptPktFlagHasRangeBiasM, 250'000'000LL, 0, 0, -0.0025));
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    std::string gt3;
    ASSERT_TRUE(send_gt_and_recv(260'000'000LL, gt3));
    EXPECT_NE(gt3.find("\"lidar_range_bias_m\":{\"0\":0.001234,\"1\":-0.002500}"), std::string::npos) << gt3;

    // 4. Legacy sensor 0 SWPT without bias flag (flags == 0) -> no crash, keeps previous valid cache.
    l0_pub.Publish(make_swpt(0u, 0u, 300'000'000LL, 0, 0, 0.0));
    {
        std::vector<uint8_t> buf(4096u);
        ASSERT_GT(zmq_recv(sub_l0, buf.data(), buf.size(), 0), 0);
    }
    std::string gt4;
    ASSERT_TRUE(send_gt_and_recv(310'000'000LL, gt4));
    EXPECT_NE(gt4.find("\"lidar_range_bias_m\":{\"0\":0.001234,\"1\":-0.002500}"), std::string::npos) << gt4;

    // 5. Sim-time rewind (world reset) clears stale cached biases back to {}.
    std::string gt5;
    ASSERT_TRUE(send_gt_and_recv(50'000'000LL, gt5));
    EXPECT_NE(gt5.find("\"lidar_range_bias_m\":{}"), std::string::npos) << gt5;

    exec.cancel();
    spin_thread.join();
    zmq_close(sub_gt);
    zmq_close(sub_l0);
    zmq_ctx_term(zctx);
}

TEST_F(Ros2Fixture, EmbeddedDirectGzImuMatchesRosBridgedBitForBitAndSupportsFaults)
{
    // Verify that ImuNoiseDelayNode fed directly via gz::msgs::IMU + DirectImuCallback +
    // external_sim_rate produces bit-for-bit identical accel/gyro/orientation/frame_id as
    // standalone ROS sensor_msgs::msg::Imu input with the same seed.
    std::vector<sensor_msgs::msg::Imu> ros_out;
    std::vector<sensor_msgs::msg::Imu> gz_out;
    std::mutex                         out_mtx;
    std::condition_variable            out_cv;

    const std::vector<rclcpp::Parameter> common_params{
        rclcpp::Parameter("noise_seed", 4242),
        rclcpp::Parameter("jitter_seed", 7777),
        rclcpp::Parameter("stamp_latency_s", 0.0),
        rclcpp::Parameter("latency_jitter_s", 0.0),
        rclcpp::Parameter("use_sim_time_stamp", true),
        rclcpp::Parameter("host_clock_rate_scale", false),
        rclcpp::Parameter("accel_noise_std_mps2", 0.02),
        rclcpp::Parameter("gyro_noise_std_rad_s", 0.002),
        rclcpp::Parameter("accel_bias_rw_std", 0.001),
        rclcpp::Parameter("gyro_bias_rw_std", 0.0002),
        rclcpp::Parameter("frame_prefix", "bot_0/"),
    };

    rclcpp::NodeOptions ros_opts;
    auto                ros_params = common_params;
    ros_params.emplace_back("raw_topic", "/test_imu_eq/raw_ros");
    ros_params.emplace_back("out_topic", "/test_imu_eq/out_ros");
    ros_params.emplace_back("fault_topic", "/test_imu_eq/fault_ros");
    ros_opts.parameter_overrides(ros_params);
    auto ros_imu = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(ros_opts);

    std::atomic<double> ext_rate{1.0};
    rclcpp::NodeOptions gz_opts;
    auto                gz_params = common_params;
    gz_params.emplace_back("raw_gz_topic", "/test_imu_eq/raw_gz_unused");
    gz_params.emplace_back("out_topic", "/test_imu_eq/out_gz");
    gz_params.emplace_back("fault_topic", "/test_imu_eq/fault_gz");
    gz_opts.parameter_overrides(gz_params);
    auto gz_imu = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(
        gz_opts,
        [&](const sensor_msgs::msg::Imu &sample) {
            std::lock_guard<std::mutex> lock(out_mtx);
            gz_out.push_back(sample);
            out_cv.notify_all();
        },
        &ext_rate);

    auto helper = std::make_shared<rclcpp::Node>("test_imu_eq_helper");
    auto raw_pub = helper->create_publisher<sensor_msgs::msg::Imu>("/test_imu_eq/raw_ros", rclcpp::SensorDataQoS());
    auto ros_sub = helper->create_subscription<sensor_msgs::msg::Imu>(
        "/test_imu_eq/out_ros", rclcpp::QoS(20),
        [&](const sensor_msgs::msg::Imu::SharedPtr m) {
            std::lock_guard<std::mutex> lock(out_mtx);
            ros_out.push_back(*m);
            out_cv.notify_all();
        });

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(ros_imu);
    exec.add_node(gz_imu);
    exec.add_node(helper);
    std::thread spin_thread([&]() { exec.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    for (int i = 1; i <= 5; ++i)
    {
        const int64_t sim_ns = static_cast<int64_t>(i) * 10'000'000LL;
        sensor_msgs::msg::Imu rmsg;
        rmsg.header.stamp.sec       = static_cast<int32_t>(sim_ns / 1'000'000'000LL);
        rmsg.header.stamp.nanosec   = static_cast<uint32_t>(sim_ns % 1'000'000'000LL);
        rmsg.header.frame_id        = "imu_link";
        rmsg.linear_acceleration.x  = 0.1 * i;
        rmsg.linear_acceleration.y  = -0.05 * i;
        rmsg.linear_acceleration.z  = 9.80665;
        rmsg.angular_velocity.x     = 0.01;
        rmsg.angular_velocity.y     = -0.02;
        rmsg.angular_velocity.z     = 0.15 * i;
        rmsg.orientation.w          = 1.0;
        raw_pub->publish(rmsg);

        gz::msgs::IMU gmsg;
        gmsg.mutable_header()->mutable_stamp()->set_sec(sim_ns / 1'000'000'000LL);
        gmsg.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(sim_ns % 1'000'000'000LL));
        auto *kv = gmsg.mutable_header()->add_data();
        kv->set_key("frame_id");
        kv->add_value("imu_link");
        gmsg.mutable_linear_acceleration()->set_x(0.1 * i);
        gmsg.mutable_linear_acceleration()->set_y(-0.05 * i);
        gmsg.mutable_linear_acceleration()->set_z(9.80665);
        gmsg.mutable_angular_velocity()->set_x(0.01);
        gmsg.mutable_angular_velocity()->set_y(-0.02);
        gmsg.mutable_angular_velocity()->set_z(0.15 * i);
        gmsg.mutable_orientation()->set_w(1.0);
        gz_imu->injectRawGzImuForTest(gmsg);
    }

    {
        std::unique_lock<std::mutex> lock(out_mtx);
        ASSERT_TRUE(out_cv.wait_for(lock, std::chrono::seconds(3),
                                    [&]() { return ros_out.size() >= 5u && gz_out.size() >= 5u; }));
        for (std::size_t k = 0u; k < 5u; ++k)
        {
            EXPECT_EQ(gz_out[k].header.frame_id, ros_out[k].header.frame_id);
            EXPECT_EQ(gz_out[k].header.stamp.sec, ros_out[k].header.stamp.sec);
            EXPECT_EQ(gz_out[k].header.stamp.nanosec, ros_out[k].header.stamp.nanosec);
            EXPECT_DOUBLE_EQ(gz_out[k].linear_acceleration.x, ros_out[k].linear_acceleration.x);
            EXPECT_DOUBLE_EQ(gz_out[k].linear_acceleration.y, ros_out[k].linear_acceleration.y);
            EXPECT_DOUBLE_EQ(gz_out[k].linear_acceleration.z, ros_out[k].linear_acceleration.z);
            EXPECT_DOUBLE_EQ(gz_out[k].angular_velocity.x, ros_out[k].angular_velocity.x);
            EXPECT_DOUBLE_EQ(gz_out[k].angular_velocity.y, ros_out[k].angular_velocity.y);
            EXPECT_DOUBLE_EQ(gz_out[k].angular_velocity.z, ros_out[k].angular_velocity.z);
            EXPECT_DOUBLE_EQ(gz_out[k].orientation.x, ros_out[k].orientation.x);
            EXPECT_DOUBLE_EQ(gz_out[k].orientation.y, ros_out[k].orientation.y);
            EXPECT_DOUBLE_EQ(gz_out[k].orientation.z, ros_out[k].orientation.z);
            EXPECT_DOUBLE_EQ(gz_out[k].orientation.w, ros_out[k].orientation.w);
        }
    }

    // Direct fault injection silences sample 6 cleanly.
    gz_imu->handleFaultPayload("0.0 0.0 1 0.0");
    {
        gz::msgs::IMU gmsg;
        gmsg.mutable_header()->mutable_stamp()->set_sec(0);
        gmsg.mutable_header()->mutable_stamp()->set_nsec(60'000'000);
        gmsg.mutable_linear_acceleration()->set_z(9.80665);
        gmsg.mutable_orientation()->set_w(1.0);
        gz_imu->injectRawGzImuForTest(gmsg);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    {
        std::lock_guard<std::mutex> lock(out_mtx);
        EXPECT_EQ(gz_out.size(), 5u);
    }

    gz_imu->clearDirectImuCallback();
    exec.cancel();
    spin_thread.join();
}

TEST_F(Ros2Fixture, ImuNoiseDelayNodeSimTimeClockReleasesOnAdvanceSimClockWithZeroWallWait)
{
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({
        rclcpp::Parameter("raw_topic", "/test_imu_simclk/raw"),
        rclcpp::Parameter("out_topic", "/test_imu_simclk/out"),
        rclcpp::Parameter("fault_topic", "/test_imu_simclk/fault"),
        rclcpp::Parameter("noise_seed", int64_t{77777}),
        rclcpp::Parameter("jitter_seed", int64_t{88888}),
        rclcpp::Parameter("stamp_latency_s", 0.025),
        rclcpp::Parameter("latency_jitter_s", 0.0),
        rclcpp::Parameter("use_sim_time_clock", true),
        rclcpp::Parameter("use_sim_time_stamp", true),
        rclcpp::Parameter("host_clock_rate_scale", false),
        rclcpp::Parameter("accel_noise_std_mps2", 0.0),
        rclcpp::Parameter("gyro_noise_std_rad_s", 0.0),
        rclcpp::Parameter("accel_bias_rw_std", 0.0),
        rclcpp::Parameter("gyro_bias_rw_std", 0.0),
    });
    std::mutex                          mtx;
    std::vector<sensor_msgs::msg::Imu>  out;
    auto imu_node = std::make_shared<gazebo_sim_bridge::ImuNoiseDelayNode>(
        opt,
        [&](const sensor_msgs::msg::Imu &msg) {
            std::lock_guard<std::mutex> lock(mtx);
            out.push_back(msg);
        });

    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 1; i <= 10; ++i)
    {
        const int64_t sim_ns = static_cast<int64_t>(i) * 10'000'000LL;
        gz::msgs::IMU gmsg;
        gmsg.mutable_header()->mutable_stamp()->set_sec(sim_ns / 1'000'000'000LL);
        gmsg.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(sim_ns % 1'000'000'000LL));
        auto *kv = gmsg.mutable_header()->add_data();
        kv->set_key("frame_id");
        kv->add_value("imu_link");
        gmsg.mutable_linear_acceleration()->set_x(0.0);
        gmsg.mutable_linear_acceleration()->set_y(0.0);
        gmsg.mutable_linear_acceleration()->set_z(9.80665);
        gmsg.mutable_angular_velocity()->set_z(0.5 * i);
        gmsg.mutable_orientation()->set_w(1.0);
        imu_node->injectRawGzImuForTest(gmsg);
    }

    // At 100 ms sim time, samples 1..7 (due 35..95 ms) are already released, 8..10 (due 105..125 ms) wait.
    {
        std::lock_guard<std::mutex> lock(mtx);
        EXPECT_EQ(out.size(), 7u);
    }

    // Advancing sim clock to 114 ms releases sample 8 (due 105 ms), holds 9 (115 ms) and 10 (125 ms).
    imu_node->advanceSimClock(114'000'000LL);
    {
        std::lock_guard<std::mutex> lock(mtx);
        EXPECT_EQ(out.size(), 8u);
    }

    // Advancing sim clock to 125 ms releases 9 and 10 immediately with exact sim-time stamps & unscaled gyro.
    imu_node->advanceSimClock(125'000'000LL);
    const auto elapsed_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    EXPECT_LT(elapsed_ms, 50.0);
    {
        std::lock_guard<std::mutex> lock(mtx);
        ASSERT_EQ(out.size(), 10u);
        for (std::size_t k = 0u; k < 10u; ++k)
        {
            const int64_t got_ns = static_cast<int64_t>(out[k].header.stamp.sec) * 1'000'000'000LL +
                                   static_cast<int64_t>(out[k].header.stamp.nanosec);
            EXPECT_EQ(got_ns, static_cast<int64_t>(k + 1u) * 10'000'000LL);
            EXPECT_NEAR(out[k].angular_velocity.z, 0.5 * static_cast<double>(k + 1u), 1e-6);
            EXPECT_NEAR(out[k].linear_acceleration.z, 9.80665, 1e-5);
        }
    }
    imu_node->clearDirectImuCallback();
}

TEST_F(Ros2Fixture, GazeboSimLinkBridgeMultiplexesGzstStepProtocolWithGzcsClockSync)
{
    const int base_port = 29400 + (static_cast<int>(getpid()) % 400);
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("wheel_cmd_port", base_port),
        rclcpp::Parameter("wheel_state_port", base_port + 1),
        rclcpp::Parameter("lidar0_port", base_port + 2),
        rclcpp::Parameter("lidar1_port", base_port + 3),
        rclcpp::Parameter("imu_port", base_port + 4),
        rclcpp::Parameter("sim_clock_port", base_port + 5),
        rclcpp::Parameter("clock_sync_port", base_port + 6),
        rclcpp::Parameter("enable_lidar_0", false),
        rclcpp::Parameter("enable_lidar_1", false),
        rclcpp::Parameter("enable_sim_clock", true),
        rclcpp::Parameter("use_sim_time_clock", true),
        rclcpp::Parameter("lockstep_enabled", false),
        rclcpp::Parameter("step_dt_ns", int64_t{1000000}),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(opt);

    void *ctx = zmq_ctx_new();
    ASSERT_NE(ctx, nullptr);
    void *req = zmq_socket(ctx, ZMQ_REQ);
    ASSERT_NE(req, nullptr);
    const int timeout_ms = 2000;
    const int linger_ms  = 0;
    zmq_setsockopt(req, ZMQ_RCVTIMEO, &timeout_ms, sizeof(timeout_ms));
    zmq_setsockopt(req, ZMQ_SNDTIMEO, &timeout_ms, sizeof(timeout_ms));
    zmq_setsockopt(req, ZMQ_LINGER, &linger_ms, sizeof(linger_ms));
    const std::string ep = "tcp://127.0.0.1:" + std::to_string(base_port + 6);
    ASSERT_EQ(zmq_connect(req, ep.c_str()), 0);

    // 1. GZST Query succeeds even when lockstep_enabled=false.
    gazebo_sim::SimStepRequest qreq;
    qreq.op       = gazebo_sim::SimStepOp::Query;
    qreq.step_seq = 7u;
    const auto qwire = gazebo_sim::encodeSimStepRequest(qreq);
    ASSERT_EQ(zmq_send(req, qwire.data(), qwire.size(), 0), static_cast<int>(qwire.size()));
    uint8_t rep_buf[128] = {};
    const int qn = zmq_recv(req, rep_buf, sizeof(rep_buf), 0);
    ASSERT_EQ(qn, static_cast<int>(gazebo_sim::kSimStepRepBytes));
    std::string why;
    const auto qrep = gazebo_sim::decodeSimStepReply(rep_buf, static_cast<std::size_t>(qn), why);
    ASSERT_TRUE(qrep.has_value()) << why;
    EXPECT_EQ(qrep->status, gazebo_sim::SimStepStatus::Ok);
    EXPECT_EQ(qrep->step_seq, 7u);

    // 2. GZST Step when lockstep_enabled=false returns NotEnabled cleanly.
    gazebo_sim::SimStepRequest sreq;
    sreq.op       = gazebo_sim::SimStepOp::Step;
    sreq.step_seq = 8u;
    sreq.steps    = 5u;
    const auto swire = gazebo_sim::encodeSimStepRequest(sreq);
    ASSERT_EQ(zmq_send(req, swire.data(), swire.size(), 0), static_cast<int>(swire.size()));
    const int sn = zmq_recv(req, rep_buf, sizeof(rep_buf), 0);
    ASSERT_EQ(sn, static_cast<int>(gazebo_sim::kSimStepRepBytes));
    const auto srep = gazebo_sim::decodeSimStepReply(rep_buf, static_cast<std::size_t>(sn), why);
    ASSERT_TRUE(srep.has_value()) << why;
    EXPECT_EQ(srep->status, gazebo_sim::SimStepStatus::NotEnabled);
    EXPECT_EQ(srep->step_seq, 8u);

    // 3. Legacy 16-byte GZCS ClockSync request still works on the exact same port (28-byte reply).
    uint8_t cs_req[16] = {'G', 'Z', 'C', 'S', 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    ASSERT_EQ(zmq_send(req, cs_req, sizeof(cs_req), 0), 16);
    const int cn = zmq_recv(req, rep_buf, sizeof(rep_buf), 0);
    EXPECT_EQ(cn, 28);
    EXPECT_EQ(std::memcmp(rep_buf, "GZCS", 4), 0);

    zmq_close(req);
    zmq_ctx_term(ctx);
}

TEST_F(Ros2Fixture, GazeboSimLinkBridgeEmitsPausedAtZeroHeartbeatAndCleanShutdownClockFlag)
{
    const int base_port = 29900 + (static_cast<int>(getpid()) % 400);
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({
        rclcpp::Parameter("bind_host", "127.0.0.1"),
        rclcpp::Parameter("wheel_cmd_port", base_port),
        rclcpp::Parameter("wheel_state_port", base_port + 1),
        rclcpp::Parameter("lidar0_port", base_port + 2),
        rclcpp::Parameter("lidar1_port", base_port + 3),
        rclcpp::Parameter("imu_port", base_port + 4),
        rclcpp::Parameter("sim_clock_port", base_port + 5),
        rclcpp::Parameter("clock_sync_port", base_port + 6),
        rclcpp::Parameter("enable_lidar_0", false),
        rclcpp::Parameter("enable_lidar_1", false),
        rclcpp::Parameter("enable_sim_clock", true),
        rclcpp::Parameter("use_sim_time_clock", true),
        rclcpp::Parameter("wait_for_unpause", true),
        rclcpp::Parameter("lockstep_enabled", false),
    });
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(opt);

    void *ctx = zmq_ctx_new();
    ASSERT_NE(ctx, nullptr);
    void *sub = zmq_socket(ctx, ZMQ_SUB);
    ASSERT_NE(sub, nullptr);
    const int linger_ms  = 0;
    const int rcv_to_ms  = 150;
    zmq_setsockopt(sub, ZMQ_LINGER, &linger_ms, sizeof(linger_ms));
    zmq_setsockopt(sub, ZMQ_RCVTIMEO, &rcv_to_ms, sizeof(rcv_to_ms));
    zmq_setsockopt(sub, ZMQ_SUBSCRIBE, "", 0);
    const std::string ep = "tcp://127.0.0.1:" + std::to_string(base_port + 5);
    ASSERT_EQ(zmq_connect(sub, ep.c_str()), 0);

    // 1. Even with zero /clock ticks received (paused at t=0), bridge streams >= 2 paused=1 heartbeats.
    int paused_hb_count = 0;
    const auto t_hb0 = std::chrono::steady_clock::now();
    uint8_t buf[128] = {};
    while (paused_hb_count < 2 &&
           std::chrono::steady_clock::now() - t_hb0 < std::chrono::milliseconds(800))
    {
        const int n = zmq_recv(sub, buf, sizeof(buf), 0);
        if (n >= 48)
        {
            uint16_t flags = 0;
            int64_t  sim_ns = -1;
            uint32_t paused = 0;
            std::memcpy(&flags, buf + 10, sizeof(flags));
            std::memcpy(&sim_ns, buf + 32, sizeof(sim_ns));
            std::memcpy(&paused, buf + 40, sizeof(paused));
            if (paused == 1u && sim_ns == 0 && (flags & gazebo_sim_bridge::kGzs1HeaderFlagSimTime) != 0u &&
                (flags & gazebo_sim_bridge::kGzs1HeaderFlagSimShutdown) == 0u)
            {
                ++paused_hb_count;
            }
        }
    }
    EXPECT_GE(paused_hb_count, 2);

    // 1b. With wait_for_unpause=true and lockstep_enabled=false:
    //     - GZST Step must still return NotEnabled.
    //     - GZST Unpause must pass the gate (not NotEnabled; without Gazebo running it returns GazeboCallFailed).
    {
        void *req_sock = zmq_socket(ctx, ZMQ_REQ);
        ASSERT_NE(req_sock, nullptr);
        const int req_to_ms = 2000;
        zmq_setsockopt(req_sock, ZMQ_LINGER, &linger_ms, sizeof(linger_ms));
        zmq_setsockopt(req_sock, ZMQ_RCVTIMEO, &req_to_ms, sizeof(req_to_ms));
        zmq_setsockopt(req_sock, ZMQ_SNDTIMEO, &req_to_ms, sizeof(req_to_ms));
        const std::string sync_ep = "tcp://127.0.0.1:" + std::to_string(base_port + 6);
        ASSERT_EQ(zmq_connect(req_sock, sync_ep.c_str()), 0);

        gazebo_sim::SimStepRequest sreq{};
        sreq.op         = gazebo_sim::SimStepOp::Step;
        sreq.step_seq   = 11u;
        sreq.steps      = 1u;
        sreq.timeout_ms = 200u;
        const auto sbytes = gazebo_sim::encodeSimStepRequest(sreq);
        ASSERT_EQ(zmq_send(req_sock, sbytes.data(), sbytes.size(), 0), static_cast<int>(sbytes.size()));
        uint8_t srep_buf[128] = {};
        const int sn = zmq_recv(req_sock, srep_buf, sizeof(srep_buf), 0);
        ASSERT_EQ(sn, static_cast<int>(gazebo_sim::kSimStepRepBytes));
        std::string why;
        const auto srep = gazebo_sim::decodeSimStepReply(srep_buf, static_cast<std::size_t>(sn), why);
        ASSERT_TRUE(srep.has_value()) << why;
        EXPECT_EQ(srep->status, gazebo_sim::SimStepStatus::NotEnabled);

        gazebo_sim::SimStepRequest ureq{};
        ureq.op         = gazebo_sim::SimStepOp::Unpause;
        ureq.step_seq   = 12u;
        ureq.timeout_ms = 150u;
        const auto ubytes = gazebo_sim::encodeSimStepRequest(ureq);
        ASSERT_EQ(zmq_send(req_sock, ubytes.data(), ubytes.size(), 0), static_cast<int>(ubytes.size()));
        uint8_t urep_buf[128] = {};
        const int un = zmq_recv(req_sock, urep_buf, sizeof(urep_buf), 0);
        ASSERT_EQ(un, static_cast<int>(gazebo_sim::kSimStepRepBytes));
        const auto urep = gazebo_sim::decodeSimStepReply(urep_buf, static_cast<std::size_t>(un), why);
        ASSERT_TRUE(urep.has_value()) << why;
        EXPECT_NE(urep->status, gazebo_sim::SimStepStatus::NotEnabled);
        EXPECT_EQ(urep->status, gazebo_sim::SimStepStatus::GazeboCallFailed);

        zmq_close(req_sock);
    }

    // 2. Clean teardown emits a final MSG_SIM_CLOCK frame with kGzs1HeaderFlagSimShutdown set.
    const auto t_d0 = std::chrono::steady_clock::now();
    bridge.reset();
    const double destroy_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_d0).count();
    EXPECT_LT(destroy_ms, 500.0);

    bool saw_shutdown = false;
    const auto t_s0 = std::chrono::steady_clock::now();
    while (!saw_shutdown && std::chrono::steady_clock::now() - t_s0 < std::chrono::milliseconds(500))
    {
        const int n = zmq_recv(sub, buf, sizeof(buf), 0);
        if (n >= 48)
        {
            uint16_t flags  = 0;
            uint32_t paused = 0;
            std::memcpy(&flags, buf + 10, sizeof(flags));
            std::memcpy(&paused, buf + 40, sizeof(paused));
            if ((flags & gazebo_sim_bridge::kGzs1HeaderFlagSimShutdown) != 0u && paused == 1u)
            {
                saw_shutdown = true;
            }
        }
    }
    EXPECT_TRUE(saw_shutdown);

    zmq_close(sub);
    zmq_ctx_term(ctx);
}

TEST_F(Ros2Fixture, CameraDeliveryLatencyFloorEnforcesMinimumAgeAndWakesOnShutdown)
{
    const auto make_opts = [](double delay_s, int base_port, const std::string &prefix) {
        rclcpp::NodeOptions opts;
        opts.parameter_overrides({
            rclcpp::Parameter("bind_host", "127.0.0.1"),
            rclcpp::Parameter("topic_prefix", prefix),
            rclcpp::Parameter("wheel_state_port", base_port + 0),
            rclcpp::Parameter("wheel_cmd_port", base_port + 1),
            rclcpp::Parameter("lidar0_port", base_port + 2),
            rclcpp::Parameter("imu_port", base_port + 3),
            rclcpp::Parameter("ground_truth_port", base_port + 4),
            rclcpp::Parameter("camera_control_port", base_port + 5),
            rclcpp::Parameter("camera0_port", base_port + 6),
            rclcpp::Parameter("enable_cameras", true),
            rclcpp::Parameter("enable_camera_0", true),
            rclcpp::Parameter("enable_camera_1", false),
            rclcpp::Parameter("camera0_device_id", 0),
            rclcpp::Parameter("camera0_topic", "/cam_delay/image"),
            rclcpp::Parameter("camera0_delivery_latency_s", delay_s),
        });
        return opts;
    };

    // 1. Out-of-range delivery_latency_s is refused fail-closed.
    EXPECT_THROW(std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts(-0.001, 41200, "/test_cam_lat_bad1")),
                 std::invalid_argument);
    EXPECT_THROW(std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts(0.30, 41210, "/test_cam_lat_bad2")),
                 std::invalid_argument);

    // 2. Floor of 35 ms holds a fast 16x16 frame until elapsed >= 35 ms, and adds 0 ms to an already-old frame.
    auto bridge = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts(0.035, 41220, "/test_cam_lat"));
    void *ctx   = zmq_ctx_new();
    ASSERT_NE(ctx, nullptr);
    void *sub = zmq_socket(ctx, ZMQ_SUB);
    ASSERT_NE(sub, nullptr);
    const int linger = 0;
    const int rcv_to = 500;
    zmq_setsockopt(sub, ZMQ_LINGER, &linger, sizeof(linger));
    zmq_setsockopt(sub, ZMQ_RCVTIMEO, &rcv_to, sizeof(rcv_to));
    zmq_setsockopt(sub, ZMQ_SUBSCRIBE, "", 0);
    ASSERT_EQ(zmq_connect(sub, "tcp://127.0.0.1:41226"), 0);

    gz::transport::Node gz_pub_node;
    auto clk_pub = gz_pub_node.Advertise<gz::msgs::Clock>("/clock");
    auto img_pub = gz_pub_node.Advertise<gz::msgs::Image>("/test_cam_lat/cam_delay/image");
    std::this_thread::sleep_for(std::chrono::milliseconds(120));

    // Anchor /clock at t=10.000 s.
    gz::msgs::Clock clk;
    clk.mutable_sim()->set_sec(10);
    clk.mutable_sim()->set_nsec(0);
    clk_pub.Publish(clk);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));

    // Send fresh frame stamped at t=10.000 s (elapsed ~15 ms -> must wait ~20 ms more to reach >=35 ms).
    gz::msgs::Image img;
    img.set_width(16u);
    img.set_height(16u);
    img.set_step(48u);
    img.set_pixel_format_type(gz::msgs::PixelFormatType::RGB_INT8);
    img.mutable_data()->assign(16u * 16u * 3u, '\x80');
    img.mutable_header()->mutable_stamp()->set_sec(10);
    img.mutable_header()->mutable_stamp()->set_nsec(0);
    img_pub.Publish(img);

    uint8_t buf[8192] = {};
    const int n1 = zmq_recv(sub, buf, sizeof(buf), 0);
    const int64_t recv1_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    ASSERT_GT(n1, static_cast<int>(gazebo_sim_bridge::kGzs1HeaderBytes));
    int64_t stamp1_ns = 0;
    std::memcpy(&stamp1_ns, buf + 16, sizeof(stamp1_ns));
    const double age1_ms = static_cast<double>(recv1_ns - stamp1_ns) * 1e-6;
    EXPECT_GE(age1_ms, 32.0);
    EXPECT_LT(age1_ms, 120.0);

    // Advance /clock to t=10.100 s and publish a frame already stamped 60 ms earlier (t=10.040 s).
    // Floor is already exceeded -> must be emitted promptly with zero extra 35 ms sleep.
    clk.mutable_sim()->set_sec(10);
    clk.mutable_sim()->set_nsec(100000000);
    clk_pub.Publish(clk);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    img.mutable_header()->mutable_stamp()->set_sec(10);
    img.mutable_header()->mutable_stamp()->set_nsec(40000000);
    const auto t_pub2 = std::chrono::steady_clock::now();
    img_pub.Publish(img);
    const int n2 = zmq_recv(sub, buf, sizeof(buf), 0);
    const double send2_wall_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_pub2).count();
    ASSERT_GT(n2, static_cast<int>(gazebo_sim_bridge::kGzs1HeaderBytes));
    EXPECT_LT(send2_wall_ms, 25.0);

    bridge.reset();
    zmq_close(sub);
    zmq_ctx_term(ctx);

    // 3. Teardown wakes an active 200 ms latency hold immediately (< 150 ms).
    auto bridge2 = std::make_shared<gazebo_sim_bridge::GazeboSimLinkBridge>(make_opts(0.200, 41240, "/test_cam_lat2"));
    auto img_pub2 = gz_pub_node.Advertise<gz::msgs::Image>("/test_cam_lat2/cam_delay/image");
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    img.mutable_header()->mutable_stamp()->set_sec(0);
    img.mutable_header()->mutable_stamp()->set_nsec(0);
    img_pub2.Publish(img);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const auto t_d0 = std::chrono::steady_clock::now();
    bridge2.reset();
    const double destroy_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_d0).count();
    EXPECT_LT(destroy_ms, 150.0);
}

}  // namespace
