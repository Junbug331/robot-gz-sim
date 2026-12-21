#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "gazebo_sim_policy/WheelCmdTracePolicy.h"

namespace gazebo_sim
{
namespace
{

TEST(WheelCmdTracePolicyTest, FormatsValidZeroDuplicateRejectedAndNonFiniteRecords)
{
    WheelCmdTraceRecord rec{};
    rec.recv_seq           = 1u;
    rec.dropped_count      = 0u;
    rec.recv_mono_ns       = 1234567890123LL;
    rec.slot               = 2;
    rec.raw_bytes          = 64u;
    rec.decoded            = true;
    rec.wire_seq           = 42u;
    rec.wire_sensor_id     = 0u;
    rec.wire_stamp_mono_ns = 1234567800000LL;
    rec.left_vel_rad_s     = 0.0;
    rec.right_vel_rad_s    = -3.25;
    rec.enable             = true;
    rec.watchdog_ms        = 400u;
    rec.outcome            = "forwarded";
    rec.reason             = "";

    const std::string line = formatWheelCmdTraceJsonLine(rec);
    EXPECT_EQ(line.back(), '\n');
    EXPECT_NE(line.find("\"recv_seq\":1"), std::string::npos);
    EXPECT_NE(line.find("\"dropped_count\":0"), std::string::npos);
    EXPECT_NE(line.find("\"recv_mono_ns\":1234567890123"), std::string::npos);
    EXPECT_NE(line.find("\"slot\":2"), std::string::npos);
    EXPECT_NE(line.find("\"decoded\":true"), std::string::npos);
    EXPECT_NE(line.find("\"wire_seq\":42"), std::string::npos);
    EXPECT_NE(line.find("\"left_vel_rad_s\":0.000000"), std::string::npos);
    EXPECT_NE(line.find("\"right_vel_rad_s\":-3.250000"), std::string::npos);
    EXPECT_NE(line.find("\"enable\":true"), std::string::npos);
    EXPECT_NE(line.find("\"outcome\":\"forwarded\""), std::string::npos);

    // Non-finite velocity and special characters in reject reason serialize as valid JSON.
    WheelCmdTraceRecord bad{};
    bad.recv_seq        = 2u;
    bad.decoded         = false;
    bad.left_vel_rad_s  = std::numeric_limits<double>::quiet_NaN();
    bad.right_vel_rad_s = std::numeric_limits<double>::infinity();
    bad.outcome         = "rejected_decode";
    bad.reason          = "bad \"magic\"\\size";
    const std::string bad_line = formatWheelCmdTraceJsonLine(bad);
    EXPECT_NE(bad_line.find("\"left_vel_rad_s\":null"), std::string::npos);
    EXPECT_NE(bad_line.find("\"right_vel_rad_s\":null"), std::string::npos);
    EXPECT_NE(bad_line.find("\"reason\":\"bad \\\"magic\\\"\\\\size\""), std::string::npos);
}

TEST(WheelCmdTracePolicyTest, RingAccountsForOverflowDropsWithoutBlocking)
{
    WheelCmdTraceRing ring(2u);

    WheelCmdTraceRecord r1{};
    r1.recv_seq = 1u;
    WheelCmdTraceRecord r2{};
    r2.recv_seq = 2u;
    WheelCmdTraceRecord r3{};
    r3.recv_seq = 3u;
    WheelCmdTraceRecord r4{};
    r4.recv_seq = 4u;

    EXPECT_TRUE(ring.push(r1));
    EXPECT_TRUE(ring.push(r2));
    EXPECT_FALSE(ring.push(r3));  // overflow drop #1
    EXPECT_EQ(ring.droppedCount(), 1u);

    std::vector<WheelCmdTraceRecord> batch;
    ring.drainTo(batch);
    ASSERT_EQ(batch.size(), 2u);
    EXPECT_EQ(batch[0].recv_seq, 1u);
    EXPECT_EQ(batch[0].dropped_count, 0u);
    EXPECT_EQ(batch[1].recv_seq, 2u);
    EXPECT_EQ(batch[1].dropped_count, 0u);

    // Next pushed record carries cumulative dropped_count = 1.
    EXPECT_TRUE(ring.push(r4));
    ring.drainTo(batch);
    ASSERT_EQ(batch.size(), 1u);
    EXPECT_EQ(batch[0].recv_seq, 4u);
    EXPECT_EQ(batch[0].dropped_count, 1u);
}

}  // namespace
}  // namespace gazebo_sim
