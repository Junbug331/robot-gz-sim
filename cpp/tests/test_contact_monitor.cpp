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

TEST(ContactMonitorPolicyTest, WheelAndCasterNonFloorContactsAreIndependentFromBodyContacts)
{
    // Floor classification matches rolling ground surfaces without excluding walls, crates, barriers, or pedestrians.
    EXPECT_TRUE(isFloorCollisionName("ground_plane::link::collision"));
    EXPECT_TRUE(isFloorCollisionName("world::ground::col"));
    EXPECT_TRUE(isFloorCollisionName("warehouse::floor::collision"));
    EXPECT_TRUE(isFloorCollisionName("warehouse::floor_plane::col"));
    EXPECT_TRUE(isFloorCollisionName("jetty::floor002_collider_box::col"));
    EXPECT_FALSE(isFloorCollisionName("warehouse::north_wall::col"));
    EXPECT_FALSE(isFloorCollisionName("crate_0::body::crate_col"));
    EXPECT_FALSE(isFloorCollisionName("temp_barrier::body::barrier_col"));
    EXPECT_FALSE(isFloorCollisionName("walking_worker::body::left_leg_col"));

    // Wheel and caster colliders are classified for the independent channel while excluded from body contacts.
    EXPECT_TRUE(isWheelOrCasterCollisionName("trolley_cart::left_wheel_link::left_wheel_col"));
    EXPECT_TRUE(isWheelOrCasterCollisionName("trolley_cart::front_left_caster_wheel_link::collision"));
    EXPECT_TRUE(isWheelOrCasterCollisionName("rolltainer_0::rear_castor_tire::collision"));
    EXPECT_FALSE(isWheelOrCasterCollisionName("trolley_cart::base_link::deck_col"));
    EXPECT_FALSE(isWheelOrCasterCollisionName("ground_plane::link::collision"));
    EXPECT_FALSE(isWheelOrCasterCollisionName("trolley_cart::base_link::lidar_0_shroud_left"));
    EXPECT_FALSE(shouldMonitorCollisionName("trolley_cart::left_wheel_link::left_wheel_col"));
    EXPECT_FALSE(shouldMonitorCollisionName("trolley_cart::front_left_caster_wheel_link::collision"));

    // Wheel-only and caster-only obstacle touches format with both scoped names and sim_time_ns.
    std::vector<ContactEventRecord> wc_recs;
    wc_recs.push_back(ContactEventRecord{
        101u, 201u, "trolley_cart::left_wheel_link::left_wheel_col", "crate_0::body::crate_col",
        2.10, -0.35, 0.08, 0.0, 1.0, 0.0, 0.0021});
    wc_recs.push_back(ContactEventRecord{
        102u, 202u, "trolley_cart::front_left_caster_wheel_link::collision", "walking_worker::body::left_leg_col",
        2.45, -0.22, 0.04, -1.0, 0.0, 0.0, 0.0014});
    deduplicateContacts(wc_recs);

    const std::string wc_js = formatWheelCasterContactsJson(5550000000LL, 3u, wc_recs);
    EXPECT_NE(wc_js.find("\"sim_ns\":5550000000"), std::string::npos);
    EXPECT_NE(wc_js.find("\"wheel_caster_contact_seq\":3"), std::string::npos);
    EXPECT_NE(wc_js.find("\"wheel_caster_contact_count\":2"), std::string::npos);
    EXPECT_NE(wc_js.find("\"sim_time_ns\":5550000000"), std::string::npos);
    EXPECT_NE(wc_js.find("\"self\":\"trolley_cart::left_wheel_link::left_wheel_col\""), std::string::npos);
    EXPECT_NE(wc_js.find("\"other\":\"crate_0::body::crate_col\""), std::string::npos);
    EXPECT_NE(wc_js.find("\"self\":\"trolley_cart::front_left_caster_wheel_link::collision\""), std::string::npos);
    EXPECT_NE(wc_js.find("\"other\":\"walking_worker::body::left_leg_col\""), std::string::npos);

    ParsedContactsEnvelope parsed{};
    ASSERT_TRUE(parseWheelCasterContactsJsonEnvelope(wc_js, parsed));
    EXPECT_EQ(parsed.sim_ns, 5550000000LL);
    EXPECT_EQ(parsed.contact_seq, 3u);
    EXPECT_EQ(parsed.contact_count, 2u);

    // Splicing into Ground Truth preserves body contact_count=0 independently.
    const std::string gt = "{\"sim_time_ns\":5550000000,\"x\":0.0,\"y\":0.0,\"z\":0.0,\"yaw\":0.0,\"wz\":0.0}";
    const std::string merged = mergeGroundTruthJsonSuffixes(gt, emptyContactsGtSuffix(), parsed.gt_suffix);
    EXPECT_NE(merged.find("\"contact_count\":0,\"contact_seq\":0,\"contacts\":[]"), std::string::npos);
    EXPECT_NE(merged.find("\"wheel_caster_contact_count\":2,\"wheel_caster_contact_seq\":3,\"wheel_caster_contacts\":["),
              std::string::npos);

    // Free travel default suffix emits zero wheel/caster contacts.
    const std::string merged_free =
        mergeGroundTruthJsonSuffixes(gt, emptyContactsGtSuffix(), emptyWheelCasterContactsGtSuffix());
    EXPECT_NE(merged_free.find("\"wheel_caster_contact_count\":0,\"wheel_caster_contact_seq\":0,\"wheel_caster_contacts\":[]}"),
              std::string::npos);

    // Malformed payloads fail closed.
    ParsedContactsEnvelope bad{};
    EXPECT_FALSE(parseWheelCasterContactsJsonEnvelope("{\"sim_ns\":1}", bad));
}

TEST(ContactMonitorPolicyTest, HeartbeatPreservesZeroContactSeqAndSimReadyMergesCleanly)
{
    std::vector<ContactEventRecord> empty;
    const std::string body_hb = formatContactsJson(1000000000LL, 0u, empty, kDefaultMaxContactsPerJson, 4u);
    const std::string wc_hb   = formatWheelCasterContactsJson(1000000000LL, 0u, empty, kDefaultMaxContactsPerJson, 7u);

    ParsedContactsEnvelope parsed_body{};
    ParsedContactsEnvelope parsed_wc{};
    ASSERT_TRUE(parseContactsJsonEnvelope(body_hb, parsed_body));
    ASSERT_TRUE(parseWheelCasterContactsJsonEnvelope(wc_hb, parsed_wc));
    EXPECT_EQ(parsed_body.contact_seq, 0u);
    EXPECT_EQ(parsed_body.contact_count, 0u);
    EXPECT_EQ(parsed_body.monitor_hb_seq, 4u);
    EXPECT_EQ(parsed_wc.contact_seq, 0u);
    EXPECT_EQ(parsed_wc.contact_count, 0u);
    EXPECT_EQ(parsed_wc.monitor_hb_seq, 7u);

    const std::string hb_suffix = formatContactMonitorHeartbeatGtSuffix(4u, 1000000000LL, 7u, 1000000000LL);
    EXPECT_NE(hb_suffix.find("\"contact_monitor_alive\":true"), std::string::npos);
    EXPECT_NE(hb_suffix.find("\"contact_monitor_hb_seq\":4"), std::string::npos);
    EXPECT_NE(hb_suffix.find("\"wc_monitor_alive\":true"), std::string::npos);
    EXPECT_NE(hb_suffix.find("\"wc_monitor_hb_seq\":7"), std::string::npos);
    EXPECT_EQ(formatContactMonitorHeartbeatGtSuffix(0u, 0LL, 0u, 0LL), "");
    EXPECT_EQ(formatSimReadyGtSuffix(true), ",\"sim_ready\":true");
    EXPECT_EQ(formatSimReadyGtSuffix(false), ",\"sim_ready\":false");

    // Person truth parses PostUpdate actor_world_* and actor_render_sim_time_ns when present.
    ParsedPersonTruth pt{};
    ASSERT_TRUE(parsePersonTruthJson(
        "{\"sim_time_ns\":2500000000,\"id\":\"target_worker\",\"model\":\"walking_worker\","
        "\"role\":\"target\",\"x\":4.2500,\"y\":0.0000,\"z\":0.0000,\"yaw\":0.0000,"
        "\"vx\":1.5000,\"vy\":0.0000,\"speed_mps\":1.5000,\"paused\":false,"
        "\"actor_render_sim_time_ns\":2500000000,\"actor_world_x\":4.2500,\"actor_world_y\":0.0000,"
        "\"actor_world_z\":0.9000,\"actor_world_yaw\":0.0000}",
        pt));
    ASSERT_TRUE(pt.has_actor_world);
    EXPECT_NEAR(pt.actor_world_x_m, 4.25, 1e-6);
    EXPECT_EQ(pt.actor_render_sim_ns, 2500000000LL);
    const std::string ps = formatPeopleTruthGtSuffix({pt});
    EXPECT_NE(ps.find("\"actor_world_x\":4.2500"), std::string::npos);
    EXPECT_NE(ps.find("\"actor_render_sim_time_ns\":2500000000"), std::string::npos);
}

TEST(ContactMonitorPolicyTest, LoadContactsClassifyFrameAndCastersExcludeDeckAndFloorAndFormatForceAndTime)
{
    // Load predicate covers every rolltainer link (frame, panels, casters, wheels, hubs),
    // handles Gazebo world-scoped names (even when the world itself is named 'rolltainer_pick'),
    // and never matches robot chassis, floors, or human workers whose names include 'rack'.
    EXPECT_TRUE(isLoadModelName("rolltainer_0"));
    EXPECT_TRUE(isLoadModelName("rolltainer"));
    EXPECT_FALSE(isLoadModelName("lifter_amr"));
    EXPECT_FALSE(isLoadModelName("worker_south_rack"));
    EXPECT_TRUE(isLoadCollisionName("rolltainer_0::rack_frame_link::frame_base_col"));
    EXPECT_TRUE(isLoadCollisionName("rolltainer_pick::rolltainer_0::rack_frame_link::frame_base_col"));
    EXPECT_TRUE(isLoadCollisionName("rolltainer_0::caster_0_wheel_link::caster_0_wheel_col"));
    EXPECT_TRUE(isLoadCollisionName("rolltainer_pick::rolltainer_0::caster_0_wheel_link::caster_0_wheel_col"));
    EXPECT_TRUE(isLoadCollisionName("rolltainer_0::caster_2_swivel_link::caster_2_fork_leg_l_col"));
    EXPECT_TRUE(isLoadCollisionName("rolltainer_1::caster_3_wheel_link::caster_3_tire_shoulder_col"));
    EXPECT_TRUE(isLoadCollisionName("rolltainer::frame_link::col"));
    EXPECT_FALSE(isLoadCollisionName(""));
    EXPECT_FALSE(isLoadCollisionName("ground_plane::link::collision"));
    EXPECT_FALSE(isLoadCollisionName("lifter_amr::base_link::lifter_body_col"));
    EXPECT_FALSE(isLoadCollisionName("rolltainer_pick::lifter_amr::base_link::lifter_body_col"));
    EXPECT_FALSE(isLoadCollisionName("lifter_amr::lift_deck_link::lift_deck_link_collision"));
    EXPECT_FALSE(isLoadCollisionName("rolltainer_pick::lifter_amr::lift_deck_link::lift_deck_link_collision"));
    EXPECT_FALSE(isLoadCollisionName("worker_south_rack::body::left_leg_col"));
    EXPECT_FALSE(isLoadCollisionName("jetty_worker_south_rack::body::torso_col"));

    // Lift deck exclusion matches only the lift deck link/collisions, not chassis or obstacles.
    EXPECT_TRUE(isLiftDeckCollisionName("lifter_amr::lift_deck_link::lift_deck_link_collision"));
    EXPECT_TRUE(isLiftDeckCollisionName("rolltainer_pick::lifter_amr::lift_deck_link::lift_deck_link_collision"));
    EXPECT_TRUE(isLiftDeckCollisionName("straddle_trolley_amr::lift_deck_link::lift_deck_pad"));
    EXPECT_FALSE(isLiftDeckCollisionName("lifter_amr::base_link::rear_electronics_box_col"));
    EXPECT_FALSE(isLiftDeckCollisionName("trolley_cart::base_link::deck_col"));
    EXPECT_FALSE(isLiftDeckCollisionName("ankle_post::link::col"));

    // Load naming strips leading world prefix when 4+ segments and prefixes with 'load:' idempotently.
    EXPECT_EQ(formatLoadContactName("rolltainer_0::caster_0_wheel_link::caster_0_wheel_col"),
              "load:rolltainer_0::caster_0_wheel_link::caster_0_wheel_col");
    EXPECT_EQ(formatLoadContactName("rolltainer_pick::rolltainer_0::caster_0_wheel_link::caster_0_wheel_col"),
              "load:rolltainer_0::caster_0_wheel_link::caster_0_wheel_col");
    EXPECT_EQ(formatLoadContactName("load:rolltainer_0::rack_frame_link::frame_base_col"),
              "load:rolltainer_0::rack_frame_link::frame_base_col");

    // Contacts JSON includes sim_time_ns and force_n for both load:<part> and robot body contacts,
    // and rejects negative or non-finite force_n.
    std::vector<ContactEventRecord> recs;
    recs.push_back(ContactEventRecord{
        501u, 601u,
        formatLoadContactName("rolltainer_0::caster_0_wheel_link::caster_0_wheel_col"),
        "walking_worker::body::left_leg_col",
        1.42, -0.31, 0.08, 0.0, 1.0, 0.0, 0.0042, 42.5});
    recs.push_back(ContactEventRecord{
        502u, 602u,
        formatLoadContactName("rolltainer_0::rack_frame_link::frame_base_col"),
        "bad_force::col",
        0.0, 0.0, 0.2, 1.0, 0.0, 0.0, 0.001, -1.0});
    deduplicateContacts(recs);
    ASSERT_EQ(recs.size(), 1u);

    const std::string js = formatContactsJson(9876543210LL, 12u, recs);
    EXPECT_NE(js.find("\"sim_time_ns\":9876543210"), std::string::npos);
    EXPECT_NE(js.find("\"self\":\"load:rolltainer_0::caster_0_wheel_link::caster_0_wheel_col\""), std::string::npos);
    EXPECT_NE(js.find("\"other\":\"walking_worker::body::left_leg_col\""), std::string::npos);
    EXPECT_NE(js.find("\"force_n\":42.500000"), std::string::npos);

    ParsedContactsEnvelope env{};
    ASSERT_TRUE(parseContactsJsonEnvelope(js, env));
    EXPECT_EQ(env.sim_ns, 9876543210LL);
    EXPECT_EQ(env.contact_seq, 12u);
    EXPECT_EQ(env.contact_count, 1u);
    EXPECT_NE(env.gt_suffix.find("\"force_n\":42.500000"), std::string::npos);
    EXPECT_NE(env.gt_suffix.find("\"sim_time_ns\":9876543210"), std::string::npos);
}

}  // namespace
}  // namespace gazebo_sim
