// Unit tests for the GZS1 binary codec: literal round-trips for all message types and
// refusal checks for every header and payload invariant.

#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace
{

using namespace gazebo_sim_link;

TEST(GazeboSimLinkMessages, WheelStateRoundTrip)
{
    WheelStateMsg msg;
    msg.left_pos_rad    = 1.25;
    msg.right_pos_rad   = -2.5;
    msg.left_vel_rad_s  = 3.0;
    msg.right_vel_rad_s = -4.0;
    msg.left_effort_nm  = 0.5;
    msg.right_effort_nm = -0.75;
    msg.bus_voltage_v   = 48.5;
    msg.enabled         = true;
    msg.fault_mask      = 0x0004u;

    const auto  frame = encodeFrame({0, 7, 123456789000LL}, msg);
    std::string refusal;
    const auto  decoded = decodeWheelState(frame.data(), frame.size(), refusal);
    ASSERT_TRUE(decoded) << refusal;
    EXPECT_EQ(decoded->header.magic, kMagic);
    EXPECT_EQ(decoded->header.version, kVersion);
    EXPECT_EQ(decoded->header.seq, 7u);
    EXPECT_EQ(decoded->header.stamp_mono_ns, 123456789000LL);
    EXPECT_DOUBLE_EQ(decoded->payload.left_pos_rad, 1.25);
    EXPECT_DOUBLE_EQ(decoded->payload.right_pos_rad, -2.5);
    EXPECT_DOUBLE_EQ(decoded->payload.left_vel_rad_s, 3.0);
    EXPECT_DOUBLE_EQ(decoded->payload.right_vel_rad_s, -4.0);
    EXPECT_DOUBLE_EQ(decoded->payload.left_effort_nm, 0.5);
    EXPECT_DOUBLE_EQ(decoded->payload.right_effort_nm, -0.75);
    EXPECT_DOUBLE_EQ(decoded->payload.bus_voltage_v, 48.5);
    EXPECT_TRUE(decoded->payload.enabled);
    EXPECT_EQ(decoded->payload.fault_mask, 0x0004u);
}

TEST(GazeboSimLinkMessages, WheelCmdRoundTrip)
{
    WheelCmdMsg msg;
    msg.enable             = true;
    msg.left_vel_rad_s     = 1.5;
    msg.right_vel_rad_s    = -1.5;
    msg.accel_limit_rad_s2 = 4.0;
    msg.decel_limit_rad_s2 = 8.0;
    msg.watchdog_ms        = 200u;

    const auto  frame = encodeFrame({0, 11, 223456789000LL}, msg);
    std::string refusal;
    const auto  decoded = decodeWheelCmd(frame.data(), frame.size(), refusal);
    ASSERT_TRUE(decoded) << refusal;
    EXPECT_EQ(decoded->header.seq, 11u);
    EXPECT_TRUE(decoded->payload.enable);
    EXPECT_EQ(decoded->payload.watchdog_ms, 200u);
    EXPECT_DOUBLE_EQ(decoded->payload.left_vel_rad_s, 1.5);
    EXPECT_DOUBLE_EQ(decoded->payload.right_vel_rad_s, -1.5);
    EXPECT_DOUBLE_EQ(decoded->payload.accel_limit_rad_s2, 4.0);
    EXPECT_DOUBLE_EQ(decoded->payload.decel_limit_rad_s2, 8.0);
}

TEST(GazeboSimLinkMessages, LidarScanRoundTripWithBeamOffsets)
{
    LidarScanMsg msg;
    msg.scan_start_ns       = 300000000000LL;
    msg.scan_end_ns         = 300099900000LL;
    msg.angle_min_rad       = -1.5f;
    msg.angle_increment_rad = 0.25f;
    msg.sweep_direction     = -1;
    msg.range_min_m         = 0.05f;
    msg.range_max_m         = 25.0f;
    msg.ranges_m            = {1.5f, 0.0f, 4.25f};
    msg.intensities         = {100.0f, 0.0f, 215.0f};
    msg.beam_time_offset_us = {0, 500, 1000};

    const auto  frame = encodeFrame({1, 19, 300099900000LL}, msg);
    std::string refusal;
    const auto  decoded = decodeLidarScan(frame.data(), frame.size(), refusal);
    ASSERT_TRUE(decoded) << refusal;
    EXPECT_EQ(decoded->header.sensor_id, 1u);
    EXPECT_EQ(decoded->payload.scan_start_ns, 300000000000LL);
    EXPECT_EQ(decoded->payload.scan_end_ns, 300099900000LL);
    EXPECT_FLOAT_EQ(decoded->payload.angle_min_rad, -1.5f);
    EXPECT_FLOAT_EQ(decoded->payload.angle_increment_rad, 0.25f);
    EXPECT_EQ(decoded->payload.sweep_direction, -1);
    EXPECT_EQ(decoded->payload.ranges_m, msg.ranges_m);
    EXPECT_EQ(decoded->payload.intensities, msg.intensities);
    EXPECT_EQ(decoded->payload.beam_time_offset_us, msg.beam_time_offset_us);
}

TEST(GazeboSimLinkMessages, ImuSampleAndLiftFrameRoundTrip)
{
    ImuSampleMsg imu;
    imu.accel_mps2 = {0.25, -0.5, 9.75};
    imu.gyro_rad_s = {0.125, -0.25, 0.5};
    imu.quat_xyzw  = {0.0, 0.0, 0.5, 0.8660254037844386};
    imu.flags      = kImuFlagOrientationValid;

    const auto  imu_frame = encodeFrame({0, 23, 400000000000LL}, imu);
    std::string refusal;
    const auto  imu_dec = decodeImuSample(imu_frame.data(), imu_frame.size(), refusal);
    ASSERT_TRUE(imu_dec) << refusal;
    EXPECT_EQ(imu_dec->payload.accel_mps2, imu.accel_mps2);
    EXPECT_EQ(imu_dec->payload.gyro_rad_s, imu.gyro_rad_s);
    EXPECT_EQ(imu_dec->payload.quat_xyzw, imu.quat_xyzw);
    EXPECT_EQ(imu_dec->payload.flags, kImuFlagOrientationValid);

    LiftFrameMsg lift;
    lift.can_id = 0x607u;
    lift.dlc    = 8u;
    lift.data   = {0x2F, 0x60, 0x60, 0x00, 0x01, 0x00, 0x00, 0x00};

    const auto lift_frame = encodeFrame({0, 31, 500000000000LL}, lift);
    const auto lift_dec   = decodeLiftFrame(lift_frame.data(), lift_frame.size(), refusal);
    ASSERT_TRUE(lift_dec) << refusal;
    EXPECT_EQ(lift_dec->payload.can_id, 0x607u);
    EXPECT_EQ(lift_dec->payload.dlc, 8u);
    EXPECT_EQ(lift_dec->payload.data, lift.data);
}

TEST(GazeboSimLinkMessages, RefusesMalformedHeaderAndPayloadInvariants)
{
    std::string refusal;
    const auto  good = encodeFrame({0, 1, 1000}, WheelStateMsg{});

    // Truncated header
    EXPECT_FALSE(decodeWheelState(good.data(), 10, refusal));
    EXPECT_NE(refusal.find("size=10"), std::string::npos) << refusal;

    // Bad magic
    auto bad_magic = good;
    bad_magic[0]   = 'I';
    EXPECT_FALSE(decodeWheelState(bad_magic.data(), bad_magic.size(), refusal));
    EXPECT_NE(refusal.find("magic="), std::string::npos) << refusal;

    // Bad version
    auto bad_ver = good;
    bad_ver[4]   = 9;
    EXPECT_FALSE(decodeWheelState(bad_ver.data(), bad_ver.size(), refusal));
    EXPECT_NE(refusal.find("version=9"), std::string::npos) << refusal;

    // Wrong message type
    EXPECT_FALSE(decodeImuSample(good.data(), good.size(), refusal));
    EXPECT_NE(refusal.find("GZ_IMU_SAMPLE"), std::string::npos) << refusal;

    // Invalid enabled boolean byte
    auto bad_en       = good;
    bad_en[32 + 56]   = 2;
    EXPECT_FALSE(decodeWheelState(bad_en.data(), bad_en.size(), refusal));
    EXPECT_NE(refusal.find("enabled=2"), std::string::npos) << refusal;

    // Invalid sweep_direction
    LidarScanMsg bad_scan;
    bad_scan.sweep_direction = 0;
    bad_scan.ranges_m        = {1.0f};
    const auto bad_scan_wire = encodeFrame({0, 2, 1000}, bad_scan);
    EXPECT_FALSE(decodeLidarScan(bad_scan_wire.data(), bad_scan_wire.size(), refusal));
    EXPECT_NE(refusal.find("sweep_direction=0"), std::string::npos) << refusal;

    // Invalid lift DLC > 8
    LiftFrameMsg bad_lift;
    bad_lift.can_id          = 0x607;
    bad_lift.dlc             = 9;
    const auto bad_lift_wire = encodeFrame({0, 3, 1000}, bad_lift);
    EXPECT_FALSE(decodeLiftFrame(bad_lift_wire.data(), bad_lift_wire.size(), refusal));
    EXPECT_NE(refusal.find("dlc=9"), std::string::npos) << refusal;
}

TEST(GazeboSimLinkMessages, CameraMessagesRoundTripTheFrameIsAViewAndEveryBadFieldIsRefusedByName)
{
    std::string    refusal;
    CameraFrameMsg frame;
    frame.width_px  = 1920;
    frame.height_px = 1080;
    frame.jpeg      = {0xFF, 0xD8, 0x10, 0x20, 0xFF, 0xD9};
    const auto wire = encodeFrame({1, 77, 123456789LL}, frame);
    const auto view = decodeCameraFrame(wire.data(), wire.size(), refusal);
    ASSERT_TRUE(view) << refusal;
    EXPECT_EQ(view->header.sensor_id, 1u);
    EXPECT_EQ(view->header.seq, 77u);
    EXPECT_EQ(view->width_px, 1920u);
    EXPECT_EQ(view->jpeg, wire.data() + kHeaderBytes + kCameraFramePayloadHeaderBytes) << "no copy: a view into the frame";
    EXPECT_EQ(std::vector<uint8_t>(view->jpeg, view->jpeg + view->jpeg_bytes), frame.jpeg);

    const auto refusedFrame = [&](CameraFrameMsg bad, const std::string &named) {
        const auto bytes = encodeFrame({}, bad);
        EXPECT_FALSE(decodeCameraFrame(bytes.data(), bytes.size(), refusal)) << named;
        EXPECT_NE(refusal.find(named), std::string::npos) << refusal;
    };
    CameraFrameMsg empty = frame;
    empty.jpeg.clear();
    refusedFrame(empty, "jpeg_bytes=0");
    CameraFrameMsg huge = frame;
    huge.jpeg.assign(kMaxCameraJpegBytes + 1u, 0u);
    refusedFrame(huge, "jpeg_bytes=2097153");
    CameraFrameMsg yuyv = frame;
    yuyv.fourcc = 0x56595559u;
    refusedFrame(yuyv, "fourcc=YUYV");
    auto short_jpeg = wire;
    short_jpeg[kHeaderBytes + 12] = 2;   // jpeg_bytes no longer matches the payload
    EXPECT_FALSE(decodeCameraFrame(short_jpeg.data(), short_jpeg.size(), refusal));
    EXPECT_NE(refusal.find("is not 16 + jpeg_bytes=2"), std::string::npos) << refusal;

    const auto req = encodeFrame({4, 3, 0}, CameraReqMsg{CameraOp::Set, 0x009a0902u, 15});
    const auto req_dec = decodeCameraReq(req.data(), req.size(), refusal);
    ASSERT_TRUE(req_dec) << refusal;
    EXPECT_EQ(req_dec->header.sensor_id, 4u);
    EXPECT_EQ(req_dec->payload.op, CameraOp::Set);
    EXPECT_EQ(req_dec->payload.cid, 0x009a0902u);
    EXPECT_EQ(req_dec->payload.value, 15);
    auto bad_op = req;
    bad_op[kHeaderBytes] = 7;
    EXPECT_FALSE(decodeCameraReq(bad_op.data(), bad_op.size(), refusal));
    EXPECT_NE(refusal.find("op=7"), std::string::npos) << refusal;

    CameraRepMsg catalog;
    catalog.ok      = true;
    catalog.cameras = {{0, 0, 1920, 1080, kFourccMjpg, 30.0, "tcp://127.0.0.1:26586"},
                       {4, 1, 1920, 1080, kFourccMjpg, 30.0, "tcp://127.0.0.1:26587"}};
    const auto rep     = encodeFrame({}, catalog);
    const auto rep_dec = decodeCameraRep(rep.data(), rep.size(), refusal);
    ASSERT_TRUE(rep_dec) << refusal;
    ASSERT_EQ(rep_dec->payload.cameras.size(), 2u);
    EXPECT_EQ(rep_dec->payload.cameras[1].device_id, 4);
    EXPECT_EQ(rep_dec->payload.cameras[1].frame_endpoint, "tcp://127.0.0.1:26587");
    CameraRepMsg no_rate = catalog;
    no_rate.cameras[0].rate_hz = std::nan("");
    const auto no_rate_wire = encodeFrame({}, no_rate);
    EXPECT_FALSE(decodeCameraRep(no_rate_wire.data(), no_rate_wire.size(), refusal));
    EXPECT_NE(refusal.find("rate_hz=nan"), std::string::npos) << refusal;
}

TEST(GazeboSimLinkMessages, ArmStateAndCmdRoundTripAndRefusals)
{
    ArmStateMsg state;
    state.status_bits = kArmStatusReady | kArmStatusEnabled;
    state.model_id    = "arm";
    state.pos_rad     = {0.0, -1.5, 1.75, -1.75, -1.5, 0.25};
    state.vel_rad_s   = {0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
    state.effort_nm   = {1.0, 2.5, -1.5, 0.5, -0.25, 0.125};

    const auto  state_frame = encodeFrame({0, 37, 600000000000LL}, state);
    std::string refusal;
    const auto  state_dec = decodeArmState(state_frame.data(), state_frame.size(), refusal);
    ASSERT_TRUE(state_dec) << refusal;
    EXPECT_EQ(state_dec->payload.status_bits, state.status_bits);
    EXPECT_EQ(state_dec->payload.model_id, "arm");
    EXPECT_EQ(state_dec->payload.pos_rad, state.pos_rad);
    EXPECT_EQ(state_dec->payload.vel_rad_s, state.vel_rad_s);
    EXPECT_EQ(state_dec->payload.effort_nm, state.effort_nm);

    ArmCmdMsg cmd;
    cmd.kind       = ArmCmdKind::MoveJoints;
    cmd.scalar     = 0.3;
    cmd.target_rad = {0.25, -1.25, 1.5, -1.5, -1.25, 0.5};
    const auto cmd_frame = encodeFrame({0, 41, 650000000000LL}, cmd);
    const auto cmd_dec   = decodeArmCmd(cmd_frame.data(), cmd_frame.size(), refusal);
    ASSERT_TRUE(cmd_dec) << refusal;
    EXPECT_EQ(cmd_dec->payload.kind, ArmCmdKind::MoveJoints);
    EXPECT_DOUBLE_EQ(cmd_dec->payload.scalar, 0.3);
    EXPECT_EQ(cmd_dec->payload.target_rad, cmd.target_rad);

    // Extended status bits (ManualMode, EStop, ProtectiveStop) and SetMode command round-trip cleanly.
    ArmStateMsg ext_state = state;
    ext_state.status_bits = kArmStatusReady | kArmStatusManualMode | kArmStatusEStop | kArmStatusProtectiveStop;
    ext_state.digital_in_bits  = 0x00A5u;
    ext_state.digital_out_bits = 0x5A00u;
    const auto ext_frame       = encodeFrame({0, 38, 600000001000LL}, ext_state);
    const auto ext_dec         = decodeArmState(ext_frame.data(), ext_frame.size(), refusal);
    ASSERT_TRUE(ext_dec) << refusal;
    EXPECT_EQ(ext_dec->payload.status_bits, ext_state.status_bits);
    EXPECT_EQ(ext_dec->payload.digital_in_bits, 0x00A5u);
    EXPECT_EQ(ext_dec->payload.digital_out_bits, 0x5A00u);

    ArmCmdMsg mode_cmd;
    mode_cmd.kind   = ArmCmdKind::SetMode;
    mode_cmd.scalar = 1.0;
    const auto mode_frame = encodeFrame({0, 42, 650000001000LL}, mode_cmd);
    const auto mode_dec   = decodeArmCmd(mode_frame.data(), mode_frame.size(), refusal);
    ASSERT_TRUE(mode_dec) << refusal;
    EXPECT_EQ(mode_dec->payload.kind, ArmCmdKind::SetMode);
    EXPECT_DOUBLE_EQ(mode_dec->payload.scalar, 1.0);

    ArmCmdMsg bad_mode = mode_cmd;
    bad_mode.scalar    = 0.5;
    const auto bad_mode_wire = encodeFrame({0, 43, 650000002000LL}, bad_mode);
    EXPECT_FALSE(decodeArmCmd(bad_mode_wire.data(), bad_mode_wire.size(), refusal));

    // Refuses unknown arm status bits, zero joint_count, invalid cmd kind, and out-of-range speed scalar.
    auto bad_bits    = state_frame;
    bad_bits[32 + 0] = 0x80u;
    EXPECT_FALSE(decodeArmState(bad_bits.data(), bad_bits.size(), refusal));

    ArmStateMsg empty_state;
    empty_state.model_id = "arm";
    const auto empty_wire = encodeFrame({0, 1, 1000}, empty_state);
    EXPECT_FALSE(decodeArmState(empty_wire.data(), empty_wire.size(), refusal));

    ArmCmdMsg bad_speed = cmd;
    bad_speed.scalar    = 1.5;
    const auto bad_speed_wire = encodeFrame({0, 2, 1000}, bad_speed);
    EXPECT_FALSE(decodeArmCmd(bad_speed_wire.data(), bad_speed_wire.size(), refusal));

    ArmCmdMsg bad_stop;
    bad_stop.kind       = ArmCmdKind::Stop;
    bad_stop.target_rad = {0.0};
    const auto bad_stop_wire = encodeFrame({0, 3, 1000}, bad_stop);
    EXPECT_FALSE(decodeArmCmd(bad_stop_wire.data(), bad_stop_wire.size(), refusal));
}

TEST(GazeboSimLinkMessages, RefusesNonFiniteScalarFieldsInWheelImuAndLidarHeaders)
{
    const double non_finite_d[] = {std::numeric_limits<double>::quiet_NaN(),
                                   std::numeric_limits<double>::infinity(),
                                   -std::numeric_limits<double>::infinity()};
    const float  non_finite_f[] = {std::numeric_limits<float>::quiet_NaN(),
                                   std::numeric_limits<float>::infinity(),
                                   -std::numeric_limits<float>::infinity()};

    for (double bad_val : non_finite_d)
    {
        auto expectWheelStateRefused = [&](auto mutate, const char *field) {
            WheelStateMsg msg;
            mutate(msg, bad_val);
            const auto  wire = encodeFrame({0, 1, 1000}, msg);
            std::string refusal;
            EXPECT_FALSE(decodeWheelState(wire.data(), wire.size(), refusal)) << field;
            EXPECT_NE(refusal.find(field), std::string::npos) << refusal;
        };
        expectWheelStateRefused([](WheelStateMsg &m, double v) { m.left_pos_rad = v; }, "left_pos_rad");
        expectWheelStateRefused([](WheelStateMsg &m, double v) { m.right_pos_rad = v; }, "right_pos_rad");
        expectWheelStateRefused([](WheelStateMsg &m, double v) { m.left_vel_rad_s = v; }, "left_vel_rad_s");
        expectWheelStateRefused([](WheelStateMsg &m, double v) { m.right_vel_rad_s = v; }, "right_vel_rad_s");
        expectWheelStateRefused([](WheelStateMsg &m, double v) { m.left_effort_nm = v; }, "left_effort_nm");
        expectWheelStateRefused([](WheelStateMsg &m, double v) { m.right_effort_nm = v; }, "right_effort_nm");
        expectWheelStateRefused([](WheelStateMsg &m, double v) { m.bus_voltage_v = v; }, "bus_voltage_v");

        auto expectWheelCmdRefused = [&](auto mutate, const char *field) {
            WheelCmdMsg msg;
            mutate(msg, bad_val);
            const auto  wire = encodeFrame({0, 2, 1000}, msg);
            std::string refusal;
            EXPECT_FALSE(decodeWheelCmd(wire.data(), wire.size(), refusal)) << field;
            EXPECT_NE(refusal.find(field), std::string::npos) << refusal;
        };
        expectWheelCmdRefused([](WheelCmdMsg &m, double v) { m.left_vel_rad_s = v; }, "left_vel_rad_s");
        expectWheelCmdRefused([](WheelCmdMsg &m, double v) { m.right_vel_rad_s = v; }, "right_vel_rad_s");
        expectWheelCmdRefused([](WheelCmdMsg &m, double v) { m.accel_limit_rad_s2 = v; }, "accel_limit_rad_s2");
        expectWheelCmdRefused([](WheelCmdMsg &m, double v) { m.decel_limit_rad_s2 = v; }, "decel_limit_rad_s2");

        for (std::size_t i = 0; i < 3u; ++i)
        {
            ImuSampleMsg imu;
            imu.accel_mps2[i] = bad_val;
            const auto  wire  = encodeFrame({0, 3, 1000}, imu);
            std::string refusal;
            EXPECT_FALSE(decodeImuSample(wire.data(), wire.size(), refusal)) << "accel_mps2[" << i << "]";
            EXPECT_NE(refusal.find("accel_mps2"), std::string::npos) << refusal;
        }
        for (std::size_t i = 0; i < 3u; ++i)
        {
            ImuSampleMsg imu;
            imu.gyro_rad_s[i] = bad_val;
            const auto  wire  = encodeFrame({0, 4, 1000}, imu);
            std::string refusal;
            EXPECT_FALSE(decodeImuSample(wire.data(), wire.size(), refusal)) << "gyro_rad_s[" << i << "]";
            EXPECT_NE(refusal.find("gyro_rad_s"), std::string::npos) << refusal;
        }
        for (std::size_t i = 0; i < 4u; ++i)
        {
            ImuSampleMsg imu;
            imu.quat_xyzw[i] = bad_val;
            const auto  wire = encodeFrame({0, 5, 1000}, imu);
            std::string refusal;
            EXPECT_FALSE(decodeImuSample(wire.data(), wire.size(), refusal)) << "quat_xyzw[" << i << "]";
            EXPECT_NE(refusal.find("quat_xyzw"), std::string::npos) << refusal;
        }
    }

    for (float bad_f : non_finite_f)
    {
        auto expectLidarRefused = [&](auto mutate, const char *field) {
            LidarScanMsg scan;
            scan.scan_start_ns       = 1000;
            scan.scan_end_ns         = 2000;
            scan.angle_min_rad       = 0.0f;
            scan.angle_increment_rad = 0.01f;
            scan.range_min_m         = 0.05f;
            scan.range_max_m         = 25.0f;
            scan.sweep_direction     = -1;
            scan.ranges_m            = {1.0f};
            mutate(scan, bad_f);
            const auto  wire = encodeFrame({0, 6, 2000}, scan);
            std::string refusal;
            EXPECT_FALSE(decodeLidarScan(wire.data(), wire.size(), refusal)) << field;
            EXPECT_NE(refusal.find(field), std::string::npos) << refusal;
        };
        expectLidarRefused([](LidarScanMsg &s, float v) { s.angle_min_rad = v; }, "angle_min_rad");
        expectLidarRefused([](LidarScanMsg &s, float v) { s.angle_increment_rad = v; }, "angle_increment_rad");
        expectLidarRefused([](LidarScanMsg &s, float v) { s.range_min_m = v; }, "range_min_m");
        expectLidarRefused([](LidarScanMsg &s, float v) { s.range_max_m = v; }, "range_max_m");
    }

    // Per-beam Inf/NaN in ranges_m remains valid for no-return beams.
    LidarScanMsg no_return_scan;
    no_return_scan.scan_start_ns       = 1000;
    no_return_scan.scan_end_ns         = 2000;
    no_return_scan.angle_min_rad       = -1.5f;
    no_return_scan.angle_increment_rad = 0.25f;
    no_return_scan.range_min_m         = 0.05f;
    no_return_scan.range_max_m         = 25.0f;
    no_return_scan.sweep_direction     = -1;
    no_return_scan.ranges_m            = {1.25f, std::numeric_limits<float>::infinity(),
                                          std::numeric_limits<float>::quiet_NaN()};
    const auto  no_ret_wire = encodeFrame({0, 7, 2000}, no_return_scan);
    std::string refusal;
    const auto  no_ret_dec = decodeLidarScan(no_ret_wire.data(), no_ret_wire.size(), refusal);
    ASSERT_TRUE(no_ret_dec) << refusal;
    ASSERT_EQ(no_ret_dec->payload.ranges_m.size(), 3u);
    EXPECT_TRUE(std::isinf(no_ret_dec->payload.ranges_m[1]));
    EXPECT_TRUE(std::isnan(no_ret_dec->payload.ranges_m[2]));
}

}  // namespace
