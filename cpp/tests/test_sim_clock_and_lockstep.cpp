#include "gazebo_sim_link/GazeboSimLinkMessages.h"
#include "gazebo_sim_policy/SimStepProtocol.h"
#include "gazebo_sim_policy/SimTimedReleaseQueue.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

namespace
{

using namespace gazebo_sim::policy;

TEST(SimTimedReleaseQueueTest, ReleasesInStrictFifoSimTimeOrderWithZeroWallWait)
{
    std::vector<std::pair<int, int64_t>> published;
    SimTimedReleaseQueue<int> queue(
        16u, [&](int &&item) { published.emplace_back(item, static_cast<int64_t>(published.size())); });

    // Push sample 1 due at t=15ms, sample 2 due at t=10ms (clamped monotonically to 15ms),
    // sample 3 due at t=25ms, while current sim time is 5ms.
    EXPECT_EQ(queue.pushAndDrain(1, 15'000'000LL, 5'000'000LL), 0u);
    EXPECT_EQ(queue.pushAndDrain(2, 10'000'000LL, 5'000'000LL), 0u);
    EXPECT_EQ(queue.pushAndDrain(3, 25'000'000LL, 5'000'000LL), 0u);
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
    SimTimedReleaseQueue<int> queue(2u, [&](int &&item) { published.push_back(item); });

    queue.pushAndDrain(10, 100'000'000LL, 0LL);
    queue.pushAndDrain(20, 200'000'000LL, 0LL);
    queue.pushAndDrain(30, 300'000'000LL, 0LL);  // evicts 10
    EXPECT_EQ(queue.pendingCount(), 2u);
    EXPECT_EQ(queue.drainReady(500'000'000LL), 2u);
    ASSERT_EQ(published.size(), 2u);
    EXPECT_EQ(published[0], 20);
    EXPECT_EQ(published[1], 30);

    // After clear, earlier sim times (world reset) are not clamped to 300ms.
    published.clear();
    queue.clear();
    EXPECT_EQ(queue.pushAndDrain(99, 10'000'000LL, 10'000'000LL), 1u);
    ASSERT_EQ(published.size(), 1u);
    EXPECT_EQ(published[0], 99);
}

TEST(SimStepProtocolTest, RequestAndReplyRoundTrip)
{
    SimStepRequest req;
    req.op     = SimStepOp::Step;
    req.req_id = 42u;
    req.steps  = 20u;
    req.flags  = kSimStepFlagDrainCmds;
    const auto encoded_req = encodeSimStepRequest(req);
    EXPECT_EQ(encoded_req.size(), kSimStepRequestBytes);
    EXPECT_TRUE(isSimStepRequestMagic(encoded_req.data(), encoded_req.size()));

    SimStepRequest decoded_req;
    ASSERT_TRUE(decodeSimStepRequest(encoded_req.data(), encoded_req.size(), &decoded_req));
    EXPECT_EQ(decoded_req.op, SimStepOp::Step);
    EXPECT_EQ(decoded_req.req_id, 42u);
    EXPECT_EQ(decoded_req.steps, 20u);
    EXPECT_EQ(decoded_req.flags, kSimStepFlagDrainCmds);

    SimStepReply rep;
    rep.status              = SimStepStatus::Ok;
    rep.req_id              = 42u;
    rep.sim_time_ns         = 123'456'000'000LL;
    rep.step_dt_ns          = 1'000'000u;
    rep.wall_step_us        = 875u;
    rep.wheel_state_seq     = 11u;
    rep.imu_seq             = 22u;
    rep.lidar0_seq          = 33u;
    rep.lidar1_seq          = 44u;
    rep.sim_clock_seq       = 55u;
    rep.depth0_seq          = 66u;
    rep.depth1_seq          = 77u;
    rep.arm_state_seq       = 88u;
    rep.gripper_state_seq   = 99u;
    rep.camera0_seq         = 100u;
    rep.camera1_seq         = 101u;
    const auto encoded_rep = encodeSimStepReply(rep);
    EXPECT_EQ(encoded_rep.size(), kSimStepReplyBytes);

    SimStepReply decoded_rep;
    ASSERT_TRUE(decodeSimStepReply(encoded_rep.data(), encoded_rep.size(), &decoded_rep));
    EXPECT_EQ(decoded_rep.status, SimStepStatus::Ok);
    EXPECT_EQ(decoded_rep.req_id, 42u);
    EXPECT_EQ(decoded_rep.sim_time_ns, 123'456'000'000LL);
    EXPECT_EQ(decoded_rep.step_dt_ns, 1'000'000u);
    EXPECT_EQ(decoded_rep.wall_step_us, 875u);
    EXPECT_EQ(decoded_rep.wheel_state_seq, 11u);
    EXPECT_EQ(decoded_rep.imu_seq, 22u);
    EXPECT_EQ(decoded_rep.lidar0_seq, 33u);
    EXPECT_EQ(decoded_rep.lidar1_seq, 44u);
    EXPECT_EQ(decoded_rep.sim_clock_seq, 55u);
    EXPECT_EQ(decoded_rep.depth0_seq, 66u);
    EXPECT_EQ(decoded_rep.depth1_seq, 77u);
    EXPECT_EQ(decoded_rep.arm_state_seq, 88u);
    EXPECT_EQ(decoded_rep.gripper_state_seq, 99u);
    EXPECT_EQ(decoded_rep.camera0_seq, 100u);
    EXPECT_EQ(decoded_rep.camera1_seq, 101u);
}

TEST(SimStepProtocolTest, RefusesInvalidMagicVersionStepCountAndTruncatedBuffers)
{
    SimStepRequest bad_zero;
    bad_zero.op    = SimStepOp::Step;
    bad_zero.steps = 0u;
    auto wire      = encodeSimStepRequest(bad_zero);
    SimStepRequest out;
    EXPECT_FALSE(decodeSimStepRequest(wire.data(), wire.size(), &out));

    SimStepRequest bad_huge;
    bad_huge.op    = SimStepOp::Step;
    bad_huge.steps = kSimStepMaxStepsPerCall + 1u;
    wire           = encodeSimStepRequest(bad_huge);
    EXPECT_FALSE(decodeSimStepRequest(wire.data(), wire.size(), &out));

    // Truncated buffer rejected.
    SimStepRequest ok_query;
    ok_query.op = SimStepOp::Query;
    wire        = encodeSimStepRequest(ok_query);
    EXPECT_FALSE(decodeSimStepRequest(wire.data(), wire.size() - 1u, &out));

    // Wrong magic rejected (e.g. GZCS clock sync frame).
    wire[0] = 'G';
    wire[1] = 'Z';
    wire[2] = 'C';
    wire[3] = 'S';
    EXPECT_FALSE(isSimStepRequestMagic(wire.data(), wire.size()));
    EXPECT_FALSE(decodeSimStepRequest(wire.data(), wire.size(), &out));
}

TEST(SimStepProtocolTest, CommandFreshnessAndHeaderFlagAlignment)
{
    EXPECT_EQ(kGzs1HeaderFlagSimTime, gazebo_sim_link::kHeaderFlagSimTime);
    EXPECT_EQ(resolveCommandFreshnessClockNs(false, 1000LL, 2000LL), 1000LL);
    EXPECT_EQ(resolveCommandFreshnessClockNs(true, 1000LL, 2000LL), 2000LL);
}

}  // namespace
