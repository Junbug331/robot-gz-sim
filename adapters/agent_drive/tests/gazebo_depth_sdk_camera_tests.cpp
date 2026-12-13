#include "gazebo_sim/GazeboDepthSdkCamera.h"
#include "gazebo_sim_link/GazeboSimLinkExtMessages.h"
#include "fake_gazebo_endpoint.h"
#include "collision/DepthImage.h"
#include "test_support/wait_budget.h"
#include "time/ProtocolClock.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace rovi
{
class AgentDriveBridge
{
};
}  // namespace rovi

namespace agent_drive::gazebo_sim::test
{
namespace
{

namespace gzl = gazebo_sim_link;

std::vector<uint8_t> makePinholeFrame(uint16_t sensor_id, uint32_t seq, int64_t capture_ns, int64_t bridge_ns,
                                      uint32_t width, uint32_t height, double fx, double fy, double cx, double cy,
                                      std::vector<uint16_t> pixels)
{
    gzl::DepthFrameMsg msg;
    msg.width           = width;
    msg.height          = height;
    msg.encoding_id     = gzl::kDepthEncoding16UC1MmPinhole;
    msg.intrinsics      = gzl::DepthPinholeIntrinsics{fx, fy, cx, cy};
    msg.capture_mono_ns = capture_ns;
    msg.data_mm         = std::move(pixels);
    return gzl::encodeExtFrame({sensor_id, seq, bridge_ns}, msg);
}

bool waitForDepth(GazeboDepthSdkCamera &cam, FakeStatePublisher &pub, const std::function<std::vector<uint8_t>()> &make,
                  collision::DepthImage &out)
{
    return test_support::waitFor(test_support::WaitBudget::DeviceState, [&] {
        pub.publish(make());
        return cam.latestDepth(out);
    });
}

TEST(GazeboDepthSdkCameraTest, FactoryConstructsClosedHandlesWithFixedMountIdentity)
{
    auto cameras = makeGazeboDepthSdkCameras();
    ASSERT_EQ(cameras.size(), 2u);
    ASSERT_NE(cameras[0], nullptr);
    ASSERT_NE(cameras[1], nullptr);

    EXPECT_EQ(cameras[0]->collisionDepthId(), -5);
    EXPECT_EQ(cameras[1]->collisionDepthId(), -6);
    for (auto &cam : cameras)
    {
        EXPECT_FALSE(cam->isOpen());
        EXPECT_FALSE(cam->needsReopen(true));
        EXPECT_FALSE(cam->needsReopen(false));
        const auto slots = cam->slots({-5, -6, 0}, true);
        EXPECT_EQ(slots.color, -1);
        EXPECT_EQ(slots.depth, -1);
        EXPECT_EQ(cam->extraDisplaySlot({-5}, true), -1);
        collision::DepthImage out;
        EXPECT_FALSE(cam->latestDepth(out));
        EXPECT_FALSE(cam->open(false));
        EXPECT_FALSE(cam->isOpen());
    }
}

TEST(GazeboDepthSdkCameraTest, SfinaeWiringPopulatesSdkCamerasWhenMemberExists)
{
    struct LegacySource
    {
        std::string name;
    };
    struct PortSource
    {
        std::string                                               name;
        std::function<std::vector<std::unique_ptr<camera::ISdkCamera>>()> sdk_cameras;
    };

    static_assert(!HasSdkCamerasMember<LegacySource>::value);
    static_assert(HasSdkCamerasMember<PortSource>::value);

    LegacySource legacy{"gazebo"};
    assignSdkCamerasIfSupported(legacy, [] { return makeGazeboDepthSdkCameras(); });
    EXPECT_EQ(legacy.name, "gazebo");

    PortSource port{"gazebo", {}};
    assignSdkCamerasIfSupported(port, [] { return makeGazeboDepthSdkCameras(); });
    ASSERT_TRUE(static_cast<bool>(port.sdk_cameras));
    auto handles = port.sdk_cameras();
    ASSERT_EQ(handles.size(), 2u);
    EXPECT_EQ(handles[0]->collisionDepthId(), -5);
    EXPECT_EQ(handles[1]->collisionDepthId(), -6);
    EXPECT_FALSE(handles[0]->isOpen());
    EXPECT_FALSE(handles[1]->isOpen());
}

TEST(GazeboDepthSdkCameraTest, ReceivesRectifiedPinholeDepthAndMatchesPortContractGeometry)
{
    FakeStatePublisher   pub;
    GazeboDepthSdkCamera cam({kFrontDepthCameraId, kFrontDepthSensorId, pub.endpoint()});
    ASSERT_TRUE(cam.open(true));
    EXPECT_TRUE(cam.isOpen());
    EXPECT_FALSE(cam.needsReopen(true));
    EXPECT_TRUE(cam.needsReopen(false));

    // Port contract example: pixel (3, 1), center (2, 2), fx=fy=2, Z=1.0 m -> (1.0, -0.5, 0.5) m.
    std::vector<uint16_t> pixels(4u * 4u, 0u);
    pixels[1u * 4u + 3u] = 1000u;

    uint32_t              seq = 1u;
    collision::DepthImage out;
    ASSERT_TRUE(waitForDepth(
        cam, pub,
        [&] {
            const int64_t bridge_ns  = monotonicNowNs();
            const int64_t capture_ns = bridge_ns - 2'000'000LL;
            return makePinholeFrame(kFrontDepthSensorId, seq++, capture_ns, bridge_ns, 4u, 4u, 2.0, 2.0, 2.0, 2.0,
                                    pixels);
        },
        out));

    const auto now = time::now();
    EXPECT_EQ(out.width, 4);
    EXPECT_EQ(out.height, 4);
    ASSERT_EQ(out.data.size(), 16u);
    EXPECT_EQ(out.data[1u * 4u + 3u], 1000u);
    EXPECT_DOUBLE_EQ(out.scale_m, 0.001);
    EXPECT_DOUBLE_EQ(out.fx, 2.0);
    EXPECT_DOUBLE_EQ(out.fy, 2.0);
    EXPECT_DOUBLE_EQ(out.cx, 2.0);
    EXPECT_DOUBLE_EQ(out.cy, 2.0);
    EXPECT_GE(out.seq, 1u);
    EXPECT_EQ(out.capture, collision::CaptureTime::Dated);
    EXPECT_GT(out.captured, time::TimePoint{});
    EXPECT_LE(out.captured, out.received);
    EXPECT_LE(out.received, now);
    EXPECT_FALSE(out.colour_T_depth.has_value());
    EXPECT_TRUE(std::isfinite(out.stream.latency_s));
    EXPECT_GE(out.stream.latency_s, 0.0);
    EXPECT_EQ(out.stream.dated_by, "gzs1_capture_steady_ns");

    // Verify collision frame projection formula (PORT_CONTRACT.md: stride=2 samples u=1,3 and v=1,3).
    const auto pts = collision::depthPoints(out, 2, 5.0);
    ASSERT_EQ(pts.size(), 1u);
    EXPECT_NEAR(pts[0].x(), 1.0f, 1e-5f);
    EXPECT_NEAR(pts[0].y(), -0.5f, 1e-5f);
    EXPECT_NEAR(pts[0].z(), 0.5f, 1e-5f);

    // Consumes one newest exposure; calling again without a new frame returns false (no empty clear scan).
    collision::DepthImage second;
    EXPECT_FALSE(cam.latestDepth(second));
    cam.close();
}

TEST(GazeboDepthSdkCameraTest, RejectsMalformedLegacyNaNWrongSensorIdAndFutureStamps)
{
    FakeStatePublisher   pub;
    GazeboDepthSdkCamera cam({kFrontDepthCameraId, kFrontDepthSensorId, pub.endpoint()});
    ASSERT_TRUE(cam.open(true));

    // Wait briefly for ZMQ subscription handshake by verifying a bad frame increments refusedCount.
    gzl::DepthFrameMsg legacy;
    legacy.width       = 2u;
    legacy.height      = 2u;
    legacy.encoding_id = gzl::kDepthEncoding16UC1Mm;
    legacy.data_mm     = {1000u, 1000u, 1000u, 1000u};

    ASSERT_TRUE(test_support::waitFor(test_support::WaitBudget::DeviceState, [&] {
        pub.publish(gzl::encodeExtFrame({kFrontDepthSensorId, 1u, monotonicNowNs()}, legacy));
        return cam.refusedCount() > 0u;
    }));
    collision::DepthImage out;
    EXPECT_FALSE(cam.latestDepth(out));

    // Corrupt NaN fx on wire.
    const int64_t now_ns  = monotonicNowNs();
    auto          nan_pkt = makePinholeFrame(kFrontDepthSensorId, 2u, now_ns - 1'000'000LL, now_ns, 2u, 2u, 400.0,
                                             400.0, 1.0, 1.0, {1000u, 1000u, 1000u, 1000u});
    const double  nan_val = std::numeric_limits<double>::quiet_NaN();
    std::memcpy(&nan_pkt[gzl::kHeaderBytes + 16u], &nan_val, sizeof(nan_val));
    const uint64_t before_nan = cam.refusedCount();
    ASSERT_TRUE(test_support::waitFor(test_support::WaitBudget::DeviceState, [&] {
        pub.publish(nan_pkt);
        return cam.refusedCount() > before_nan;
    }));
    EXPECT_FALSE(cam.latestDepth(out));

    // Wrong wire sensor_id (1 arriving on front endpoint expecting 0).
    const uint64_t before_sid = cam.refusedCount();
    ASSERT_TRUE(test_support::waitFor(test_support::WaitBudget::DeviceState, [&] {
        const int64_t t = monotonicNowNs();
        pub.publish(makePinholeFrame(kRearDepthSensorId, 3u, t - 1'000'000LL, t, 2u, 2u, 400.0, 400.0, 1.0, 1.0,
                                     {1000u, 1000u, 1000u, 1000u}));
        return cam.refusedCount() > before_sid;
    }));
    EXPECT_FALSE(cam.latestDepth(out));

    // Future capture_mono_ns (> receipt).
    const uint64_t before_fut = cam.refusedCount();
    ASSERT_TRUE(test_support::waitFor(test_support::WaitBudget::DeviceState, [&] {
        const int64_t fut = monotonicNowNs(std::chrono::seconds(10));
        pub.publish(makePinholeFrame(kFrontDepthSensorId, 4u, fut, fut, 2u, 2u, 400.0, 400.0, 1.0, 1.0,
                                     {1000u, 1000u, 1000u, 1000u}));
        return cam.refusedCount() > before_fut;
    }));
    EXPECT_FALSE(cam.latestDepth(out));

    // Valid frame after refusals is still delivered cleanly.
    uint32_t seq = 10u;
    ASSERT_TRUE(waitForDepth(
        cam, pub,
        [&] {
            const int64_t t = monotonicNowNs();
            return makePinholeFrame(kFrontDepthSensorId, seq++, t - 1'000'000LL, t, 2u, 2u, 421.5, 422.5, 1.0, 1.0,
                                    {1500u, 1500u, 1500u, 1500u});
        },
        out));
    EXPECT_DOUBLE_EQ(out.fx, 421.5);
    EXPECT_DOUBLE_EQ(out.fy, 422.5);
    EXPECT_GT(out.stream.disagreements, 0u);
    cam.close();
}

TEST(GazeboDepthSdkCameraTest, StaleFrameKeepsOriginalDateAndDropsRepeats)
{
    FakeStatePublisher   pub;
    GazeboDepthSdkCamera cam({kFrontDepthCameraId, kFrontDepthSensorId, pub.endpoint()});
    ASSERT_TRUE(cam.open(true));

    // Publish an exposure dated 310 ms ago: original capture timestamp must be preserved (never retimed at receipt).
    const int64_t stale_capture_ns = monotonicNowNs(-std::chrono::milliseconds(310));
    const int64_t bridge_ns        = monotonicNowNs();
    const auto    stale_frame      = makePinholeFrame(kFrontDepthSensorId, 50u, stale_capture_ns, bridge_ns, 2u, 2u,
                                                      410.0, 410.0, 1.0, 1.0, {900u, 900u, 900u, 900u});

    collision::DepthImage out;
    ASSERT_TRUE(waitForDepth(cam, pub, [&] { return stale_frame; }, out));

    const double age_s = time::secondsSince(out.captured, time::now());
    EXPECT_GE(age_s, 0.305) << "stale frame was retimed instead of keeping original capture date";
    EXPECT_EQ(gzl::monotonicNsFromSteady(out.captured), stale_capture_ns);

    // Repeating the same wire seq (50) must be dropped and never refresh the sensor.
    for (int i = 0; i < 5; ++i)
    {
        pub.publish(stale_frame);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    collision::DepthImage repeat_out;
    EXPECT_FALSE(cam.latestDepth(repeat_out));
    cam.close();
}

TEST(GazeboDepthSdkCameraTest, CloseFlushesResetsNumberingAndPreservesFixedIdentityAcrossReconnect)
{
    FakeStatePublisher   front_pub;
    FakeStatePublisher   rear_pub;
    GazeboDepthSdkCamera front({kFrontDepthCameraId, kFrontDepthSensorId, front_pub.endpoint()});
    GazeboDepthSdkCamera rear({kRearDepthCameraId, kRearDepthSensorId, rear_pub.endpoint()});

    ASSERT_TRUE(front.open(true));
    ASSERT_TRUE(rear.open(true));

    // Deliver rear BEFORE front (reverse arrival order): identities must remain fixed by endpoint.
    uint32_t              rear_seq  = 1u;
    uint32_t              front_seq = 1u;
    collision::DepthImage rear_img, front_img;
    ASSERT_TRUE(waitForDepth(
        rear, rear_pub,
        [&] {
            const int64_t t = monotonicNowNs();
            return makePinholeFrame(kRearDepthSensorId, rear_seq++, t, t, 2u, 2u, 333.0, 334.0, 1.0, 1.0,
                                    {2200u, 2200u, 2200u, 2200u});
        },
        rear_img));
    ASSERT_TRUE(waitForDepth(
        front, front_pub,
        [&] {
            const int64_t t = monotonicNowNs();
            return makePinholeFrame(kFrontDepthSensorId, front_seq++, t, t, 2u, 2u, 555.0, 556.0, 1.0, 1.0,
                                    {1100u, 1100u, 1100u, 1100u});
        },
        front_img));

    EXPECT_EQ(front.collisionDepthId(), -5);
    EXPECT_EQ(rear.collisionDepthId(), -6);
    EXPECT_DOUBLE_EQ(front_img.fx, 555.0);
    EXPECT_DOUBLE_EQ(rear_img.fx, 333.0);
    EXPECT_EQ(front_img.seq, 1u);
    EXPECT_EQ(rear_img.seq, 1u);

    // Send another front frame so it buffers inside front, then close (twice for idempotence).
    const int64_t t_pre = monotonicNowNs();
    front_pub.publish(makePinholeFrame(kFrontDepthSensorId, front_seq++, t_pre, t_pre, 2u, 2u, 555.0, 556.0, 1.0, 1.0,
                                       {1100u, 1100u, 1100u, 1100u}));
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    front.close();
    front.close();
    EXPECT_FALSE(front.isOpen());
    collision::DepthImage stale_after_close;
    EXPECT_FALSE(front.latestDepth(stale_after_close));

    // Reopen: prior exposure is flushed, seq restarts at 1, identity stays -5 / front.
    ASSERT_TRUE(front.open(true));
    EXPECT_FALSE(front.latestDepth(stale_after_close));

    collision::DepthImage reopened_img;
    ASSERT_TRUE(waitForDepth(
        front, front_pub,
        [&] {
            const int64_t t = monotonicNowNs();
            return makePinholeFrame(kFrontDepthSensorId, front_seq++, t, t, 2u, 2u, 555.0, 556.0, 1.0, 1.0,
                                    {1300u, 1300u, 1300u, 1300u});
        },
        reopened_img));
    EXPECT_EQ(reopened_img.seq, 1u);
    EXPECT_DOUBLE_EQ(reopened_img.fx, 555.0);
    EXPECT_EQ(reopened_img.data[0], 1300u);

    front.close();
    rear.close();
}

TEST(GazeboDepthSdkCameraTest, StopCheckInterruptsWaitsAndRefusesOpen)
{
    FakeStatePublisher   pub;
    GazeboDepthSdkCamera cam({kFrontDepthCameraId, kFrontDepthSensorId, pub.endpoint()});
    std::atomic<bool>    stopped{false};
    cam.setStopCheck([&] { return stopped.load(std::memory_order_acquire); });

    ASSERT_TRUE(cam.open(true));
    stopped.store(true, std::memory_order_release);
    const auto t0 = std::chrono::steady_clock::now();
    cam.close();
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    EXPECT_LT(elapsed_ms, 200);
    EXPECT_FALSE(cam.open(true));
}

TEST(GazeboDepthSdkCameraTest, ConcurrentReportPresenceAndLatestDepthAreRaceFree)
{
    FakeStatePublisher    pub;
    GazeboDepthSdkCamera  cam({kFrontDepthCameraId, kFrontDepthSensorId, pub.endpoint()});
    rovi::AgentDriveBridge bridge;
    ASSERT_TRUE(cam.open(true));

    std::atomic<bool> done{false};
    std::thread       pub_thread([&] {
        uint32_t seq = 1u;
        while (!done.load(std::memory_order_acquire))
        {
            const int64_t t = monotonicNowNs();
            pub.publish(makePinholeFrame(kFrontDepthSensorId, seq++, t, t, 4u, 3u, 400.0, 400.0, 2.0, 1.5,
                                         std::vector<uint16_t>(12u, 1250u)));
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
    std::thread presence_thread([&] {
        while (!done.load(std::memory_order_acquire))
        {
            cam.reportPresence(bridge);
            std::this_thread::yield();
        }
    });

    uint64_t prev_seq = 0u;
    int      got      = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (got < 10 && std::chrono::steady_clock::now() < deadline)
    {
        cam.tick(bridge, {});
        collision::DepthImage img;
        if (cam.latestDepth(img))
        {
            EXPECT_GT(img.seq, prev_seq);
            EXPECT_EQ(img.width, 4);
            EXPECT_EQ(img.height, 3);
            EXPECT_EQ(img.data.size(), 12u);
            prev_seq = img.seq;
            ++got;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    done.store(true, std::memory_order_release);
    pub_thread.join();
    presence_thread.join();
    cam.close();
    EXPECT_GE(got, 10);
}

}  // namespace
}  // namespace agent_drive::gazebo_sim::test
