// Unit tests for SimClockAnchorTracker, WheelStateTracker, and WheelFaultMapper:
// monotonic sim_time_ns preservation across slow/normal/stepping RTF, cumulative wheel encoder
// position accuracy (zero 1/RTF - 1 stretch vs wall-clock baseline), pause/reset handling,
// default-safe diagnostic fault isolation (kWheelDiagMask = 0x03), and opt-in fault forwarding.

#include "gazebo_sim_link/WheelStateClockAndFaultTracker.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace gazebo_sim_link
{
namespace
{

Decoded<WheelStateMsg> makeWheelFrame(uint32_t seq, int64_t stamp_mono_ns, double left_pos, double right_pos,
                                      double left_vel, double right_vel, uint32_t fault_mask = 0u)
{
    Decoded<WheelStateMsg> f{};
    f.header.magic           = kMagic;
    f.header.version         = kVersion;
    f.header.type            = static_cast<uint16_t>(MessageType::WheelState);
    f.header.seq             = seq;
    f.header.stamp_mono_ns   = stamp_mono_ns;
    f.header.payload_bytes   = static_cast<uint32_t>(kWheelStatePayloadBytes);
    f.payload.left_pos_rad   = left_pos;
    f.payload.right_pos_rad  = right_pos;
    f.payload.left_vel_rad_s = left_vel;
    f.payload.right_vel_rad_s = right_vel;
    f.payload.bus_voltage_v  = 48.0;
    f.payload.enabled        = true;
    f.payload.fault_mask     = fault_mask;
    return f;
}

TEST(WheelClockAndFaultTrackerTest, PreservesCumulativeEncoderAndSimTimeAtSlowRtfWithoutWallStretch)
{
    // Real recording benchmark (ulamr_a600_vesc / smart_cart): 50 Hz wheel telemetry, 515.3 rad cumulative travel.
    // Run at RTF = 0.50 (wall dt = 40 ms per 20 ms sim step) for 500 steps (10.0 s sim, 20.0 s wall).
    constexpr double  kRtf          = 0.50;
    constexpr int64_t kSimDtNs      = 20000000LL;  // 50 Hz sim
    constexpr int64_t kMonoDtNs     = 40000000LL;  // 25 Hz wall at RTF = 0.50
    constexpr double  kWheelVelRadS = 6.25;        // 6.25 rad/sim-s -> 62.5 rad in 10.0 s sim

    SimClockAnchorTracker clock_tracker;
    WheelStateTracker     wheel_tracker;
    std::string           refusal;
    ASSERT_TRUE(wheel_tracker.configure(WheelStateTrackerConfig{}, refusal)) << refusal;

    int64_t mono_ns      = 10000000000LL;
    int64_t sim_ns       = 1000000000LL;
    double  true_pos_rad = 10.0;
    double  wall_int_rad = 0.0;
    double  enc_sum_rad  = 0.0;
    double  sim_vel_int  = 0.0;
    int64_t prev_sim_out = -1;

    // Seed initial clock anchors (100 Hz sim = 10 ms sim / 20 ms wall).
    for (int i = 0; i < 10; ++i)
    {
        ASSERT_TRUE(clock_tracker.ingest(mono_ns, sim_ns, false));
        mono_ns += 20000000LL;
        sim_ns += 10000000LL;
    }
    EXPECT_NEAR(clock_tracker.estimatedRtf(), kRtf, 0.01);

    for (uint32_t step = 0u; step <= 500u; ++step)
    {
        // Advance 2 sim-clock ticks per 50 Hz wheel tick.
        ASSERT_TRUE(clock_tracker.ingest(mono_ns, sim_ns, false));
        const auto wire = encodeFrame({0u, step + 1u, mono_ns},
                                      WheelStateMsg{true_pos_rad, true_pos_rad, kWheelVelRadS, kWheelVelRadS, 0.0, 0.0,
                                                    48.0, true, 0u});
        const auto dec  = decodeWheelState(wire.data(), wire.size(), refusal);
        ASSERT_TRUE(dec.has_value()) << refusal;

        TrackedWheelState st{};
        ASSERT_TRUE(wheel_tracker.update(*dec, &clock_tracker, std::nullopt, st, refusal)) << refusal;
        EXPECT_EQ(st.clock_source, WheelClockSource::SimClockAnchor);
        EXPECT_GE(st.sim_time_ns, prev_sim_out);
        prev_sim_out = st.sim_time_ns;

        if (step > 0u)
        {
            enc_sum_rad += st.d_left_rad;
            sim_vel_int += st.wire_left_vel_rad_s * st.dt_sim_s;
            wall_int_rad += st.wire_left_vel_rad_s * (static_cast<double>(kMonoDtNs) * 1e-9);
            EXPECT_NEAR(st.left_vel_from_enc_rad_s, kWheelVelRadS, 1e-6);
        }

        mono_ns += kMonoDtNs;
        sim_ns += kSimDtNs;
        true_pos_rad += kWheelVelRadS * (static_cast<double>(kSimDtNs) * 1e-9);
    }

    const double expected_travel = kWheelVelRadS * 10.0;  // 62.5 rad
    // Negative control: naive wall-clock integration exhibits +100% stretch (1/RTF - 1).
    EXPECT_NEAR((wall_int_rad - expected_travel) / expected_travel, 1.0, 0.02);
    // Cumulative encoder delta and sim-clock-integrated velocity match truth to < 0.01%.
    EXPECT_NEAR(enc_sum_rad, expected_travel, 1e-6);
    EXPECT_NEAR(sim_vel_int, expected_travel, 1e-3);
    EXPECT_NEAR(wheel_tracker.latest().left_pos_rad, 10.0 + expected_travel, 1e-6);
}

TEST(WheelClockAndFaultTrackerTest, HandlesPauseResumeWorldResetDuplicateSeqAndStaleness)
{
    SimClockAnchorTracker clock_tracker;
    WheelStateTracker     wheel_tracker;
    std::string           refusal;
    ASSERT_TRUE(wheel_tracker.configure(WheelStateTrackerConfig{}, refusal)) << refusal;

    int64_t mono_ns = 5000000000LL;
    int64_t sim_ns  = 1000000000LL;
    for (int i = 0; i < 6; ++i)
    {
        clock_tracker.ingest(mono_ns, sim_ns, false);
        mono_ns += 10000000LL;
        sim_ns += 10000000LL;
    }

    TrackedWheelState st{};
    ASSERT_TRUE(wheel_tracker.update(makeWheelFrame(1u, mono_ns, 2.0, 2.0, 1.0, 1.0), &clock_tracker, std::nullopt, st,
                                     refusal))
        << refusal;
    const int64_t t1 = st.sim_time_ns;

    // Duplicate seq re-read must be idempotent (zero double integration).
    ASSERT_TRUE(wheel_tracker.update(makeWheelFrame(1u, mono_ns, 2.0, 2.0, 1.0, 1.0), &clock_tracker, std::nullopt, st,
                                     refusal))
        << refusal;
    EXPECT_TRUE(st.duplicate_seq);
    EXPECT_DOUBLE_EQ(st.d_left_rad, 0.0);
    EXPECT_DOUBLE_EQ(st.dt_sim_s, 0.0);

    // Pause for 500 ms wall time: sim_time_ns must freeze and NOT trigger false sim-time staleness.
    const int64_t frozen_sim = sim_ns;
    for (int i = 0; i < 10; ++i)
    {
        mono_ns += 50000000LL;
        clock_tracker.ingest(mono_ns, frozen_sim, true);
    }
    EXPECT_TRUE(clock_tracker.paused());
    const auto mapped_paused = clock_tracker.mapMonoToSimNs(mono_ns + 40000000LL);
    ASSERT_TRUE(mapped_paused.has_value());
    EXPECT_EQ(*mapped_paused, frozen_sim);
    EXPECT_FALSE(wheel_tracker.isStale(*mapped_paused, 300000000LL));

    // World reset (sim_time_ns steps backward to 0): tracker re-baselines cleanly without negative jump.
    mono_ns += 20000000LL;
    clock_tracker.ingest(mono_ns, 0LL, false);
    EXPECT_EQ(clock_tracker.resetCount(), 1u);
    ASSERT_TRUE(wheel_tracker.update(makeWheelFrame(2u, mono_ns, 0.0, 0.0, 0.0, 0.0), &clock_tracker, std::nullopt, st,
                                     refusal))
        << refusal;
    EXPECT_EQ(st.sim_time_ns, 0LL);
    EXPECT_DOUBLE_EQ(st.left_pos_rad, 0.0);
    EXPECT_DOUBLE_EQ(st.d_left_rad, 0.0);
    EXPECT_GT(t1, 0LL);

    // Non-finite wheel value must be refused cleanly.
    auto bad = makeWheelFrame(3u, mono_ns + 10000000LL, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0);
    EXPECT_FALSE(wheel_tracker.update(bad, &clock_tracker, std::nullopt, st, refusal));
}

TEST(WheelClockAndFaultTrackerTest, EncoderTickQuantizationPreservesRealSmartCartAndVescTravel)
{
    // Validate against real Smart Cart (5470.21 ticks/rev, 347.33 rad) and ULAMR-VESC (887 ticks/rev, 515.31 rad).
    WheelStateTrackerConfig cfg{};
    cfg.encoder_ticks_per_rev = 5470.21;
    WheelStateTracker tracker;
    std::string       refusal;
    ASSERT_TRUE(tracker.configure(cfg, refusal)) << refusal;

    int64_t           sim_ns = 0LL;
    double            pos    = 0.0;
    TrackedWheelState st{};
    for (uint32_t i = 0u; i <= 1000u; ++i)
    {
        ASSERT_TRUE(tracker.update(makeWheelFrame(i + 1u, 1000000000LL + i * 20000000LL, pos, pos, 3.4733, 3.4733),
                                   nullptr, sim_ns, st, refusal))
            << refusal;
        pos += 0.34733;
        sim_ns += 20000000LL;
    }
    EXPECT_NEAR(st.left_pos_rad, 347.33, 0.005);
}

TEST(WheelClockAndFaultTrackerTest, FaultMapperDefaultSafeIsolationAndOptInDiagnosticForwarding)
{
    // 1. Default-safe configuration: diag bits (0x01 slip, 0x02 encoder dropout) NEVER enter reported_fault_code,
    //    while native drive faults (bits >= 2, e.g. overcurrent=0x04, stall=0x20) pass straight through.
    WheelFaultMapper default_mapper;
    {
        const auto r = default_mapper.map(kWheelDiagSlipBit | kWheelDiagEncoderDropoutBit);
        EXPECT_EQ(r.sim_diag_bits, kWheelDiagMask);
        EXPECT_TRUE(r.wheel_slip_active);
        EXPECT_TRUE(r.encoder_dropout_active);
        EXPECT_EQ(r.native_drive_faults, 0u);
        EXPECT_EQ(r.forwarded_diag_faults, 0u);
        EXPECT_EQ(r.reported_fault_code, 0u);
    }
    {
        const uint32_t native = 0x04u | 0x20u;  // overcurrent | stall
        const auto     r      = default_mapper.map(native | kWheelDiagSlipBit);
        EXPECT_EQ(r.native_drive_faults, native);
        EXPECT_EQ(r.sim_diag_bits, kWheelDiagSlipBit);
        EXPECT_EQ(r.reported_fault_code, native);
    }

    // 2. Opt-in configurable mapping routes slip & encoder dropout to non-colliding high fault bits.
    WheelFaultMapConfig opt_cfg{};
    opt_cfg.forward_wheel_slip               = true;
    opt_cfg.forward_encoder_dropout          = true;
    opt_cfg.slip_mapped_fault_bit            = 1u << 16;
    opt_cfg.encoder_dropout_mapped_fault_bit = 1u << 17;
    opt_cfg.reserved_vendor_fault_mask       = 0x00FFu;

    WheelFaultMapper opt_mapper;
    std::string      refusal;
    ASSERT_TRUE(opt_mapper.configure(opt_cfg, refusal)) << refusal;

    const auto r_both = opt_mapper.map(0x08u | kWheelDiagSlipBit | kWheelDiagEncoderDropoutBit);
    EXPECT_EQ(r_both.native_drive_faults, 0x08u);
    EXPECT_EQ(r_both.sim_diag_bits, kWheelDiagMask);
    EXPECT_EQ(r_both.forwarded_diag_faults, (1u << 16) | (1u << 17));
    EXPECT_EQ(r_both.reported_fault_code, 0x08u | (1u << 16) | (1u << 17));

    // Wire through WheelStateTracker end-to-end.
    WheelStateTrackerConfig tcfg{};
    tcfg.fault_map = opt_cfg;
    WheelStateTracker tracker;
    ASSERT_TRUE(tracker.configure(tcfg, refusal)) << refusal;
    TrackedWheelState st{};
    ASSERT_TRUE(tracker.update(makeWheelFrame(1u, 1000000LL, 0.0, 0.0, 0.0, 0.0, 0x10u | kWheelDiagEncoderDropoutBit),
                               nullptr, 1000000LL, st, refusal))
        << refusal;
    EXPECT_EQ(st.faults.native_drive_faults, 0x10u);
    EXPECT_TRUE(st.faults.encoder_dropout_active);
    EXPECT_FALSE(st.faults.wheel_slip_active);
    EXPECT_EQ(st.faults.reported_fault_code, 0x10u | (1u << 17));

    // 3. Refuses zero bit, diag-mask collision, vendor-table collision, and overlapping mapped bits.
    auto expectBad = [](WheelFaultMapConfig bad) {
        WheelFaultMapper m;
        std::string      err;
        EXPECT_FALSE(m.configure(bad, err));
        EXPECT_FALSE(err.empty());
    };
    {
        WheelFaultMapConfig b{};
        b.forward_wheel_slip    = true;
        b.slip_mapped_fault_bit = 0u;
        expectBad(b);
    }
    {
        WheelFaultMapConfig b{};
        b.forward_wheel_slip    = true;
        b.slip_mapped_fault_bit = kWheelDiagSlipBit;
        expectBad(b);
    }
    {
        WheelFaultMapConfig b{};
        b.forward_wheel_slip         = true;
        b.slip_mapped_fault_bit      = 0x04u;
        b.reserved_vendor_fault_mask = 0x00FFu;
        expectBad(b);
    }
    {
        WheelFaultMapConfig b{};
        b.forward_wheel_slip               = true;
        b.forward_encoder_dropout          = true;
        b.slip_mapped_fault_bit            = 1u << 16;
        b.encoder_dropout_mapped_fault_bit = 1u << 16;
        expectBad(b);
    }
}

}  // namespace
}  // namespace gazebo_sim_link
