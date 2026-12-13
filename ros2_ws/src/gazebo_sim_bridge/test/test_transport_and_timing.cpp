// ROS 2 integration unit tests for ImuNoiseDelayNode (entropy/explicit seeds + sub-ms release
// thread timing), D455DepthProcessorNode (QoS compatibility with SensorDataQoS & RELIABLE
// subscribers + entropy/explicit uint32 seeds), and GazeboSimLinkBridge callback-group isolation.

#include "gazebo_sim_bridge/D455DepthProcessorNode.h"
#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/Gzs1ExtCodec.h"
#include "gazebo_sim_bridge/ImuNoiseDelayNode.h"

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <zmq.h>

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
            int   argc = 0;
            char *argv = nullptr;
            rclcpp::init(argc, &argv);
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

}  // namespace
