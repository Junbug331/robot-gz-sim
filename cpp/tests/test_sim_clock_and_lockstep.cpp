#include "gazebo_sim_link/GazeboSimLinkMessages.h"
#include "gazebo_sim_policy/SimStepProtocol.h"
#include "gazebo_sim_policy/SimTimedReleaseQueue.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace
{

using namespace gazebo_sim;

TEST(SimTimedReleaseQueueTest, ReleasesInStrictFifoSimTimeOrderWithZeroWallWait)
{
    std::vector<std::pair<int, int64_t>> published;
    SimTimedReleaseQueue<int> queue(
        [&](int &&item) { published.emplace_back(item, static_cast<int64_t>(published.size())); }, 16u);

    // Push sample 1 due at t=15ms, sample 2 due at t=10ms (clamped monotonically to 15ms),
    // sample 3 due at t=25ms, while current sim time is 5ms.
    EXPECT_EQ(queue.pushAndDrain(15'000'000LL, 5'000'000LL, 1), 0u);
    EXPECT_EQ(queue.pushAndDrain(10'000'000LL, 5'000'000LL, 2), 0u);
    EXPECT_EQ(queue.pushAndDrain(25'000'000LL, 5'000'000LL, 3), 0u);
    EXPECT_EQ(queue.pendingCount(), 3u);
    EXPECT_TRUE(published.empty());

    // Advance to 14ms: nothing ready yet.
    EXPECT_EQ(queue.drainReady(14'000'000LL), 0u);
    EXPECT_EQ(queue.pendingCount(), 3u);

    // Advance to 15ms: samples 1 and 2 release in FIFO order.
    EXPECT_EQ(queue.drainReady(15'000'000LL), 2u);
    ASSERT_EQ(published.size(), 2u);
    EXPECT_EQ(published[0].first, 1);
    EXPECT_EQ(published[1].first, 2);
    EXPECT_EQ(queue.pendingCount(), 1u);

    // Advance to 25ms: sample 3 releases.
    EXPECT_EQ(queue.drainReady(25'000'000LL), 1u);
    ASSERT_EQ(published.size(), 3u);
    EXPECT_EQ(published[2].first, 3);
    EXPECT_EQ(queue.pendingCount(), 0u);
}

TEST(SimTimedReleaseQueueTest, BoundedCapacityEvictsOldestAndClearResetsMonotonicWatermark)
{
    std::vector<int> published;
    SimTimedReleaseQueue<int> queue([&](int &&item) { published.push_back(item); }, 2u);

    queue.pushAndDrain(100'000'000LL, 0LL, 10);
    queue.pushAndDrain(200'000'000LL, 0LL, 20);
    queue.pushAndDrain(300'000'000LL, 0LL, 30);  // evicts 10
    EXPECT_EQ(queue.pendingCount(), 2u);
    EXPECT_EQ(queue.drainReady(500'000'000LL), 2u);
    ASSERT_EQ(published.size(), 2u);
    EXPECT_EQ(published[0], 20);
    EXPECT_EQ(published[1], 30);

    // After clear, earlier sim times (world reset) are not clamped to 300ms.
    published.clear();
    queue.clear();
    EXPECT_EQ(queue.pushAndDrain(10'000'000LL, 10'000'000LL, 99), 1u);
    ASSERT_EQ(published.size(), 1u);
    EXPECT_EQ(published[0], 99);
}

TEST(SimStepProtocolTest, RequestAndReplyRoundTrip)
{
    SimStepRequest req;
    req.op         = SimStepOp::Step;
    req.step_seq   = 42u;
    req.steps      = 20u;
    req.timeout_ms = 5000u;
    req.flags      = kSimStepReqFlagDrainCmds;
    const auto encoded_req = encodeSimStepRequest(req);
    EXPECT_EQ(encoded_req.size(), kSimStepReqBytes);

    std::string why;
    const auto decoded_req = decodeSimStepRequest(encoded_req.data(), encoded_req.size(), why);
    ASSERT_TRUE(decoded_req.has_value()) << why;
    EXPECT_EQ(decoded_req->op, SimStepOp::Step);
    EXPECT_EQ(decoded_req->step_seq, 42u);
    EXPECT_EQ(decoded_req->steps, 20u);
    EXPECT_EQ(decoded_req->timeout_ms, 5000u);
    EXPECT_EQ(decoded_req->flags, kSimStepReqFlagDrainCmds);

    SimStepReply rep;
    rep.status         = SimStepStatus::Ok;
    rep.step_seq       = 42u;
    rep.steps_executed = 20u;
    rep.sim_time_ns    = 123'456'000'000LL;
    rep.wheel_seq      = 11u;
    rep.lidar0_seq     = 22u;
    rep.lidar1_seq     = 33u;
    rep.imu_seq        = 44u;
    rep.arm_seq        = 55u;
    rep.gripper_seq    = 66u;
    rep.depth0_seq     = 77u;
    rep.depth1_seq     = 88u;
    rep.camera0_seq    = 99u;
    rep.camera1_seq    = 100u;
    rep.wall_step_us   = 875u;
    const auto encoded_rep = encodeSimStepReply(rep);
    EXPECT_EQ(encoded_rep.size(), kSimStepRepBytes);

    const auto decoded_rep = decodeSimStepReply(encoded_rep.data(), encoded_rep.size(), why);
    ASSERT_TRUE(decoded_rep.has_value()) << why;
    EXPECT_EQ(decoded_rep->status, SimStepStatus::Ok);
    EXPECT_EQ(decoded_rep->step_seq, 42u);
    EXPECT_EQ(decoded_rep->steps_executed, 20u);
    EXPECT_EQ(decoded_rep->sim_time_ns, 123'456'000'000LL);
    EXPECT_EQ(decoded_rep->wheel_seq, 11u);
    EXPECT_EQ(decoded_rep->lidar0_seq, 22u);
    EXPECT_EQ(decoded_rep->lidar1_seq, 33u);
    EXPECT_EQ(decoded_rep->imu_seq, 44u);
    EXPECT_EQ(decoded_rep->arm_seq, 55u);
    EXPECT_EQ(decoded_rep->gripper_seq, 66u);
    EXPECT_EQ(decoded_rep->depth0_seq, 77u);
    EXPECT_EQ(decoded_rep->depth1_seq, 88u);
    EXPECT_EQ(decoded_rep->camera0_seq, 99u);
    EXPECT_EQ(decoded_rep->camera1_seq, 100u);
    EXPECT_EQ(decoded_rep->wall_step_us, 875u);
}

TEST(SimStepProtocolTest, RefusesInvalidMagicVersionStepCountAndTruncatedBuffers)
{
    std::string why;

    SimStepRequest bad_zero;
    bad_zero.op    = SimStepOp::Step;
    bad_zero.steps = 0u;
    auto wire      = encodeSimStepRequest(bad_zero);
    EXPECT_FALSE(decodeSimStepRequest(wire.data(), wire.size(), why).has_value());

    SimStepRequest bad_huge;
    bad_huge.op    = SimStepOp::Step;
    bad_huge.steps = kSimStepMaxSteps + 1u;
    wire           = encodeSimStepRequest(bad_huge);
    EXPECT_FALSE(decodeSimStepRequest(wire.data(), wire.size(), why).has_value());

    // Truncated buffer rejected.
    SimStepRequest ok_query;
    ok_query.op = SimStepOp::Query;
    wire        = encodeSimStepRequest(ok_query);
    EXPECT_FALSE(decodeSimStepRequest(wire.data(), wire.size() - 1u, why).has_value());

    // Wrong magic rejected (e.g. GZCS clock sync frame).
    wire[0] = 'G';
    wire[1] = 'Z';
    wire[2] = 'C';
    wire[3] = 'S';
    EXPECT_FALSE(decodeSimStepRequest(wire.data(), wire.size(), why).has_value());
}

TEST(SimStepProtocolTest, CommandFreshnessAndHeaderFlagAlignment)
{
    EXPECT_EQ(kGzs1HeaderFlagSimTime, gazebo_sim_link::kHeaderFlagSimTime);
    EXPECT_EQ(resolveCommandFreshnessClockNs(false, 1000LL, 2000LL), 1000LL);
    EXPECT_EQ(resolveCommandFreshnessClockNs(true, 1000LL, 2000LL), 2000LL);
}

}  // namespace
