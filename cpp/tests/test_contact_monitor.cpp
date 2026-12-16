#include "gazebo_sim_policy/ContactMonitorPolicy.h"

#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace gazebo_sim
{
namespace
{

TEST(ContactMonitorPolicyTest, FiltersRollingWheelsCastersGroundAndInternalPockets)
{
    // Excluded: ground planes, wheels, casters, tires, internal LiDAR occluders.
    EXPECT_FALSE(shouldMonitorCollisionName(""));
    EXPECT_FALSE(shouldMonitorCollisionName("ground_plane::link::collision"));
    EXPECT_FALSE(shouldMonitorCollisionName("world::ground::col"));
    EXPECT_FALSE(shouldMonitorCollisionName("warehouse::floor::collision"));
    EXPECT_FALSE(shouldMonitorCollisionName("lifter_amr::left_wheel_link::left_wheel_link_collision"));
    EXPECT_FALSE(shouldMonitorCollisionName("lifter_amr::right_wheel_link::collision"));
    EXPECT_FALSE(shouldMonitorCollisionName("lifter_amr::front_left_caster_wheel_link::collision"));
    EXPECT_FALSE(shouldMonitorCollisionName("tb3_burger_omx::caster_back_link::collision"));
    EXPECT_FALSE(shouldMonitorCollisionName("rolltainer_0::rear_castor_tire::collision"));
    EXPECT_FALSE(shouldMonitorCollisionName("lifter_amr::base_link::lidar_0_pocket_back"));
    EXPECT_FALSE(shouldMonitorCollisionName("trolley_cart::base_link::lidar_0_shroud_left"));

    // Included: non-ground-rolling robot structures and rolltainer frames.
    EXPECT_TRUE(shouldMonitorCollisionName("lifter_amr::base_link::lifter_body_col"));
    EXPECT_TRUE(shouldMonitorCollisionName("lifter_amr::base_link::rear_electronics_box_col"));
    EXPECT_TRUE(shouldMonitorCollisionName("lifter_amr::lift_deck_link::lift_deck_link_collision"));
    EXPECT_TRUE(shouldMonitorCollisionName("lifter_amr::front_bumper_link::front_bumper_link_collision"));
    EXPECT_TRUE(shouldMonitorCollisionName("trolley_cart::base_link::deck_col"));
    EXPECT_TRUE(shouldMonitorCollisionName("trolley_cart::base_link::front_module_col"));
    EXPECT_TRUE(shouldMonitorCollisionName("trolley_cart::base_link::handle_frame_col"));
    EXPECT_TRUE(shouldMonitorCollisionName("arm_amr::arm_link3::arm_link3_col"));
    EXPECT_TRUE(shouldMonitorCollisionName("rolltainer_0::frame_link::frame_col"));
    EXPECT_TRUE(shouldMonitorCollisionName("tb3_pi_omx::base_link::tb3_base_col"));
}

TEST(ContactMonitorPolicyTest, DeduplicatesSymmetricPairsAndRejectsNonFinite)
{
    std::vector<ContactEventRecord> recs;
    recs.push_back(ContactEventRecord{
        10u, 20u, "lifter_amr::base_link::lifter_body_col", "rolltainer_0::frame::col",
        1.2, 0.3, 0.1, 1.0, 0.0, 0.0, 0.002});
    // Symmetric reverse report from the other monitored body with deeper penetration wins.
    recs.push_back(ContactEventRecord{
        20u, 10u, "rolltainer_0::frame::col", "lifter_amr::base_link::lifter_body_col",
        1.21, 0.3, 0.1, -1.0, 0.0, 0.0, 0.008});
    // Distinct pair.
    recs.push_back(ContactEventRecord{
        10u, 30u, "lifter_amr::front_bumper_link::col", "wall_north::link::col",
        2.0, 0.0, 0.08, 1.0, 0.0, 0.0, 0.004});
    // Invalid NaN entry must be discarded.
    recs.push_back(ContactEventRecord{
        10u, 40u, "lifter_amr::base_link::lifter_body_col", "bad::col",
        std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 1.0, 0.0, 0.0, 0.001});
    // Empty name entry must be discarded.
    recs.push_back(ContactEventRecord{
        10u, 50u, "", "wall::col", 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.001});

    deduplicateContacts(recs);
    ASSERT_EQ(recs.size(), 2u);
    EXPECT_EQ(makeContactPairKey(recs[0].self_entity_id, recs[0].other_entity_id), ContactPairKey({10u, 20u}));
    EXPECT_DOUBLE_EQ(recs[0].depth_m, 0.008);
    EXPECT_FALSE(recs[0].self_name.empty());
    EXPECT_FALSE(recs[0].other_name.empty());
    EXPECT_EQ(makeContactPairKey(recs[1].self_entity_id, recs[1].other_entity_id), ContactPairKey({10u, 30u}));
    EXPECT_DOUBLE_EQ(recs[1].depth_m, 0.004);
    EXPECT_FALSE(recs[1].self_name.empty());
    EXPECT_FALSE(recs[1].other_name.empty());

    // Single heap-allocated (>SSO) record must survive deduplicateContacts without self-move-assign clearing names.
    std::vector<ContactEventRecord> single;
    single.push_back(ContactEventRecord{
        11u, 22u, "lifter_amr::base_link::lifter_body_col", "front_wall::link::collision_long_name",
        2.7, -0.36, 0.14, -1.0, 0.0, 0.0, 0.0001});
    deduplicateContacts(single);
    ASSERT_EQ(single.size(), 1u);
    EXPECT_EQ(single[0].self_name, "lifter_amr::base_link::lifter_body_col");
    EXPECT_EQ(single[0].other_name, "front_wall::link::collision_long_name");
}

TEST(ContactMonitorPolicyTest, FormatsEscapedJsonAndMergesIntoGroundTruthBackwardCompatibly)
{
    std::vector<ContactEventRecord> recs;
    recs.push_back(ContactEventRecord{
        11u, 22u, "lifter_amr::base_link::lifter_body_col", "rack\"A\\1::post_col",
        1.25, -0.5, 0.12, 0.0, 1.0, 0.0, 0.0035});

    const std::string js = formatContactsJson(1234567890LL, 7u, recs);
    EXPECT_NE(js.find("\"sim_ns\":1234567890"), std::string::npos);
    EXPECT_NE(js.find("\"contact_seq\":7"), std::string::npos);
    EXPECT_NE(js.find("\"contact_count\":1"), std::string::npos);
    EXPECT_NE(js.find("\"self\":\"lifter_amr::base_link::lifter_body_col\""), std::string::npos);
    EXPECT_NE(js.find("\"other\":\"rack\\\"A\\\\1::post_col\""), std::string::npos);
    EXPECT_NE(js.find("\"depth_m\":0.003500"), std::string::npos);

    ParsedContactsEnvelope env{};
    ASSERT_TRUE(parseContactsJsonEnvelope(js, env));
    EXPECT_EQ(env.sim_ns, 1234567890LL);
    EXPECT_EQ(env.contact_seq, 7u);
    EXPECT_EQ(env.contact_count, 1u);

    const std::string legacy_gt =
        "{\"sim_time_ns\":1234567890,\"x\":1.000000,\"y\":2.000000,\"z\":0.000000,"
        "\"yaw\":0.500000,\"qx\":0.000000,\"qy\":0.000000,\"qz\":0.247404,\"qw\":0.968912,"
        "\"vx\":0.300000,\"vy\":0.000000,\"wz\":0.100000}";
    const std::string merged = mergeContactsIntoGroundTruthJson(legacy_gt, env.gt_suffix);
    EXPECT_EQ(merged.front(), '{');
    EXPECT_EQ(merged.back(), '}');
    EXPECT_NE(merged.find("\"sim_time_ns\":1234567890"), std::string::npos);
    EXPECT_NE(merged.find("\"wz\":0.100000,\"contact_count\":1,\"contact_seq\":7,\"contacts\":["), std::string::npos);

    // Empty default suffix preserves backward-compatible schema when no contacts have arrived.
    const std::string merged_empty = mergeContactsIntoGroundTruthJson(legacy_gt, emptyContactsGtSuffix());
    EXPECT_NE(merged_empty.find("\"wz\":0.100000,\"contact_count\":0,\"contact_seq\":0,\"contacts\":[]}"),
              std::string::npos);

    // Malformed payloads fail closed.
    ParsedContactsEnvelope bad{};
    EXPECT_FALSE(parseContactsJsonEnvelope("not-json", bad));
    EXPECT_FALSE(parseContactsJsonEnvelope("{\"sim_ns\":1,\"contact_seq\":1,\"contact_count\":1,\"contacts\":[", bad));
}

}  // namespace
}  // namespace gazebo_sim
