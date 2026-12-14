// Unit tests for GazeboManipulator (loopback-only allowlist, GZS1 round-trip, 500 ms staleness,
// FR5 3-pose FK pin) and parts (a) and (b) of the ROBOT_MANIPULATOR_OBSERVE_ONLY three-part red test.

#include "gazebo_sim/arm/GazeboManipulator.h"
#include "gazebo_sim_link/GazeboSimLinkMessages.h"

#include "robot_manipulator/kinematics.h"
#include "robot_manipulator/manipulator.h"
#include "robot_manipulator/service.h"

#include <gtest/gtest.h>
#include <zmq.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

namespace
{

using namespace robot_manipulator;
using namespace gazebo_sim_link;

struct FakeArmServer
{
    zmq::context_t ctx{1};
    zmq::socket_t  pub{ctx, zmq::socket_type::pub};
    zmq::socket_t  pull{ctx, zmq::socket_type::pull};
    int            state_port = 0;

    std::atomic<bool>     stop{false};
    std::atomic<bool>     mute{false};
    std::atomic<bool>     enabled{false};
    std::atomic<bool>     moving{false};
    std::atomic<bool>     fault{false};
    std::atomic<bool>     manual_mode{false};
    std::atomic<bool>     e_stop{false};
    std::atomic<bool>     protective_stop{false};
    std::atomic<uint32_t> digital_in_bits{0u};
    std::atomic<uint32_t> digital_out_bits{0u};
    std::atomic<int>      move_count{0};
    std::atomic<int>      stop_count{0};
    std::atomic<int>      clear_count{0};
    std::atomic<int>      override_count{0};
    std::atomic<int>      mode_count{0};
    std::thread           worker;

    FakeArmServer()
    {
        pub.set(zmq::sockopt::linger, 0);
        pull.set(zmq::sockopt::linger, 0);
        for (int p = 38100; p < 38900; p += 2)
        {
            try
            {
                pub.bind("tcp://127.0.0.1:" + std::to_string(p));
                try
                {
                    pull.bind("tcp://127.0.0.1:" + std::to_string(p + 1));
                    state_port = p;
                    break;
                }
                catch (const zmq::error_t &)
                {
                    pub.unbind("tcp://127.0.0.1:" + std::to_string(p));
                }
            }
            catch (const zmq::error_t &)
            {
            }
        }
        if (state_port == 0) throw std::runtime_error("failed to bind consecutive loopback ports");

        worker = std::thread([this]() { run(); });
    }

    ~FakeArmServer()
    {
        stop.store(true);
        if (worker.joinable()) worker.join();
    }

    std::string address() const { return "127.0.0.1:" + std::to_string(state_port); }

    void run()
    {
        uint32_t            seq = 0;
        std::vector<double> q{0.0, -deg2rad(90.0), deg2rad(110.0), -deg2rad(110.0), -deg2rad(90.0), 0.0};
        while (!stop.load())
        {
            zmq::message_t msg;
            while (pull.recv(msg, zmq::recv_flags::dontwait))
            {
                std::string refusal;
                const auto  dec = decodeArmCmd(msg.data<uint8_t>(), msg.size(), refusal);
                if (!dec) continue;
                switch (dec->payload.kind)
                {
                case ArmCmdKind::Enable:
                    if (!fault.load() && !e_stop.load() && !protective_stop.load()) enabled.store(true);
                    break;
                case ArmCmdKind::Disable:
                    enabled.store(false);
                    moving.store(false);
                    break;
                case ArmCmdKind::Stop:
                    moving.store(false);
                    ++stop_count;
                    break;
                case ArmCmdKind::ClearFault:
                    if (!e_stop.load())
                    {
                        fault.store(false);
                        protective_stop.store(false);
                    }
                    ++clear_count;
                    break;
                case ArmCmdKind::SpeedOverride: ++override_count; break;
                case ArmCmdKind::SetMode:
                    if (!moving.load()) manual_mode.store(dec->payload.scalar >= 0.5);
                    ++mode_count;
                    break;
                case ArmCmdKind::MoveJoints:
                    if (enabled.load() && !fault.load() && !e_stop.load() && !protective_stop.load() &&
                        dec->payload.target_rad.size() == 6u)
                    {
                        q = dec->payload.target_rad;
                        ++move_count;
                    }
                    break;
                }
            }
            if (!mute.load())
            {
                ArmStateMsg st;
                st.status_bits = kArmStatusReady | (enabled.load() ? kArmStatusEnabled : 0u) |
                                 (moving.load() ? kArmStatusMoving : 0u) | (fault.load() ? kArmStatusFault : 0u) |
                                 (manual_mode.load() ? kArmStatusManualMode : 0u) |
                                 (e_stop.load() ? kArmStatusEStop : 0u) |
                                 (protective_stop.load() ? kArmStatusProtectiveStop : 0u);
                st.model_id         = "fr5";
                st.digital_in_bits  = digital_in_bits.load();
                st.digital_out_bits = digital_out_bits.load();
                st.pos_rad          = q;
                st.vel_rad_s        = std::vector<double>(6, 0.0);
                st.effort_nm        = std::vector<double>(6, 0.0);
                const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                           std::chrono::steady_clock::now().time_since_epoch())
                                           .count();
                const auto frame = encodeFrame({0u, ++seq, now_ns}, st);
                pub.send(zmq::buffer(frame), zmq::send_flags::dontwait);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
    }
};

TEST(GazeboArmDriver, LoopbackAllowlistAcceptsOnlyLoopbackAndRefusesRemote)
{
    std::string st, cmd, why;
    EXPECT_TRUE(parseGazeboArmEndpoints("", st, cmd, why)) << why;
    EXPECT_EQ(st, "tcp://127.0.0.1:26582");
    EXPECT_EQ(cmd, "tcp://127.0.0.1:26583");

    EXPECT_TRUE(parseGazeboArmEndpoints("127.0.0.1:27000", st, cmd, why)) << why;
    EXPECT_EQ(st, "tcp://127.0.0.1:27000");
    EXPECT_EQ(cmd, "tcp://127.0.0.1:27001");

    EXPECT_TRUE(parseGazeboArmEndpoints("[::1]:26582", st, cmd, why)) << why;
    EXPECT_EQ(st, "tcp://[::1]:26582");
    EXPECT_EQ(cmd, "tcp://[::1]:26583");

    for (const char *bad : {"localhost:26582", "0.0.0.0:26582", "192.168.58.2:26582", "192.168.0.87:26582",
                            "example.com:26582", "127.0.0.1:65535"})
    {
        why.clear();
        EXPECT_FALSE(parseGazeboArmEndpoints(bad, st, cmd, why)) << "must refuse " << bad;
    }

    GazeboManipulator drv;
    ConnectParams     cp;
    cp.address = "192.168.58.2:26582";
    cp.model   = "fr5";
    const Result r = drv.connect(cp);
    EXPECT_EQ(r.code, ErrorCode::InvalidArgument);
}

TEST(GazeboArmDriver, RoundTripCapabilitiesFkAndStaleness)
{
    FakeArmServer     srv;
    GazeboManipulator drv;

    const Capabilities caps = drv.capabilities();
    EXPECT_TRUE(caps.move_joints);
    EXPECT_TRUE(caps.stop);
    EXPECT_TRUE(caps.enable);
    EXPECT_TRUE(caps.set_mode);
    EXPECT_TRUE(caps.clear_fault);
    EXPECT_TRUE(caps.speed_scale);
    EXPECT_TRUE(caps.controller_fk);
    EXPECT_TRUE(caps.controller_ik);
    EXPECT_TRUE(caps.digital_io);
    EXPECT_TRUE(caps.live_tool_frame);
    EXPECT_TRUE(caps.simulated);

    ConnectParams cp;
    cp.address   = srv.address();
    cp.model     = "fr5";
    cp.timeout_s = 2.0;
    ASSERT_TRUE(drv.connect(cp).ok());

    State st;
    ASSERT_TRUE(drv.readState(st).ok());
    ASSERT_EQ(st.q.size(), 6u);
    EXPECT_TRUE(st.effort.empty());
    EXPECT_TRUE(st.tool_frame_valid);
    EXPECT_EQ(st.digital_in.size(), 16u);
    EXPECT_EQ(st.digital_out.size(), 16u);
    EXPECT_EQ(st.status.drives_powered, Tri::No);
    EXPECT_EQ(st.status.mode, OperatingMode::Automatic);

    // Four-pose FK pin: zero/ready/home (< 1e-4 m) + live FR5 V3.8.36 controller telemetry (< 5e-5 m).
    Pose p_zero, p_ready, p_home, p_live;
    ASSERT_TRUE(drv.forwardKinematics({0, 0, 0, 0, 0, 0}, p_zero).ok());
    EXPECT_NEAR(p_zero.p.x, -0.820000, 1e-4);
    EXPECT_NEAR(p_zero.p.y, -0.202000, 1e-4);
    EXPECT_NEAR(p_zero.p.z, 0.050000, 1e-4);

    ASSERT_TRUE(drv.forwardKinematics(
                       {0, -deg2rad(90), deg2rad(90), -deg2rad(90), -deg2rad(90), 0}, p_ready)
                    .ok());
    EXPECT_NEAR(p_ready.p.x, -0.497000, 1e-4);
    EXPECT_NEAR(p_ready.p.y, -0.102000, 1e-4);
    EXPECT_NEAR(p_ready.p.z, 0.477000, 1e-4);

    ASSERT_TRUE(drv.forwardKinematics(
                       {0, -deg2rad(90), deg2rad(110), -deg2rad(110), -deg2rad(90), 0}, p_home)
                    .ok());
    EXPECT_NEAR(p_home.p.x, -0.473179, 1e-4);
    EXPECT_NEAR(p_home.p.y, -0.102000, 1e-4);
    EXPECT_NEAR(p_home.p.z, 0.341902, 1e-4);

    ASSERT_TRUE(drv.forwardKinematics({deg2rad(89.95018005371094), deg2rad(-60.747867584228516),
                                       deg2rad(-108.55232238769531), deg2rad(5.470973968505859),
                                       deg2rad(93.43230438232422), deg2rad(-88.23696899414062)},
                                      p_live)
                    .ok());
    EXPECT_NEAR(p_live.p.x, 0.0962286148071289, 5e-5);
    EXPECT_NEAR(p_live.p.y, 0.2478350372314453, 5e-5);
    EXPECT_NEAR(p_live.p.z, 0.72190478515625, 5e-5);

    ASSERT_TRUE(drv.enable(true).ok());
    ASSERT_TRUE(drv.setMode(OperatingMode::Manual).ok());
    ASSERT_TRUE(drv.setMode(OperatingMode::Automatic).ok());
    ASSERT_TRUE(drv.setSpeedScale(0.5).ok());
    JointVector goal = st.q;
    goal[0] += 0.2;
    ASSERT_TRUE(drv.moveJoints(goal, MotionParams{0.3, 0.25}).ok());
    ASSERT_TRUE(drv.stop().ok());
    ASSERT_TRUE(drv.clearFault().ok());

    for (int i = 0; i < 40 && srv.move_count.load() == 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_GE(srv.move_count.load(), 1);
    EXPECT_GE(srv.stop_count.load(), 1);
    EXPECT_GE(srv.clear_count.load(), 1);
    EXPECT_GE(srv.override_count.load(), 1);
    EXPECT_GE(srv.mode_count.load(), 2);

    // Silence > 500 ms triggers CommError on readState.
    srv.mute.store(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(560));
    EXPECT_EQ(drv.readState(st).code, ErrorCode::CommError);
    drv.disconnect();
}

TEST(GazeboArmDriver, MoonsFr5WorkingLogicParity)
{
    FakeArmServer     srv;
    GazeboManipulator drv;

    // 1. Invalid options refused at connect.
    ConnectParams bad_soft;
    bad_soft.address                     = srv.address();
    bad_soft.model                       = "fr5";
    bad_soft.options["soft_limits_deg"]  = "-90:90,-90:90";
    EXPECT_EQ(drv.connect(bad_soft).code, ErrorCode::InvalidArgument);

    ConnectParams bad_tool;
    bad_tool.address                      = srv.address();
    bad_tool.model                        = "fr5";
    bad_tool.options["tool_frame_mm_deg"] = "0,0,100";
    EXPECT_EQ(drv.connect(bad_tool).code, ErrorCode::InvalidArgument);

    // 2. Connect with tighter soft limits and an active 100 mm Z tool frame (mirroring FR5 live tool frame).
    ConnectParams cp;
    cp.address                      = srv.address();
    cp.model                        = "fr5";
    cp.timeout_s                    = 2.0;
    cp.options["soft_limits_deg"]   = "-90:90,-150:150,-150:150,-150:150,-170:170,-170:170";
    cp.options["tool_frame_mm_deg"] = "0,0,100,0,0,0";
    ASSERT_TRUE(drv.connect(cp).ok());

    const RobotModel m = drv.model();
    EXPECT_NEAR(rad2deg(m.joints[0].lower), -90.0, 1e-6);
    EXPECT_NEAR(rad2deg(m.joints[0].upper), +90.0, 1e-6);

    // Digital I/O, tool_frame, and vendor diagnostics flow through readState().
    srv.digital_in_bits.store(0x0005u);
    srv.digital_out_bits.store(0x8002u);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    State st;
    ASSERT_TRUE(drv.readState(st).ok());
    EXPECT_TRUE(st.tool_frame_valid);
    EXPECT_NEAR(st.tool_frame.p.z, 0.100, 1e-6);
    ASSERT_EQ(st.digital_in.size(), 16u);
    ASSERT_EQ(st.digital_out.size(), 16u);
    EXPECT_TRUE(st.digital_in[0]);
    EXPECT_FALSE(st.digital_in[1]);
    EXPECT_TRUE(st.digital_in[2]);
    EXPECT_TRUE(st.digital_out[1]);
    EXPECT_TRUE(st.digital_out[15]);
    EXPECT_FALSE(st.vendor.empty());

    // Tool offset is folded into FK and TCP consistently (at zero joints flange Z points -Y in arm base: check delta).
    Pose p_zero_with_tool;
    ASSERT_TRUE(drv.forwardKinematics({0, 0, 0, 0, 0, 0}, p_zero_with_tool).ok());
    const double tool_shift = std::hypot(p_zero_with_tool.p.x - (-0.820),
                                         std::hypot(p_zero_with_tool.p.y - (-0.202), p_zero_with_tool.p.z - 0.050));
    EXPECT_NEAR(tool_shift, 0.100, 1e-4);

    // 3. Disabled move refused cleanly before touching wire.
    const int moves_before = srv.move_count.load();
    EXPECT_EQ(drv.moveJoints(st.q, MotionParams{0.2, 0.25}).code, ErrorCode::Rejected);
    EXPECT_EQ(srv.move_count.load(), moves_before);

    // 4. Enable, verify 1..100% speed floor and soft-limit refusal without faulting controller.
    ASSERT_TRUE(drv.enable(true).ok());
    EXPECT_EQ(drv.setSpeedScale(0.004).code, ErrorCode::OutOfRange);
    EXPECT_EQ(drv.moveJoints(st.q, MotionParams{0.005, 0.25}).code, ErrorCode::OutOfRange);
    JointVector over_soft = st.q;
    over_soft[0]          = deg2rad(100.0);  // inside catalog +-175 deg, outside soft_limits_deg +-90 deg
    EXPECT_EQ(drv.moveJoints(over_soft, MotionParams{0.2, 0.25}).code, ErrorCode::Rejected);
    EXPECT_EQ(srv.move_count.load(), moves_before);

    // 5. IK returns OutOfRange on unreachable target (matching FairinoDriver & SimDriver).
    Pose unreachable;
    unreachable.p = {5.0, 5.0, 5.0};
    JointVector ik_out;
    EXPECT_EQ(drv.inverseKinematics(unreachable, st.q, ik_out).code, ErrorCode::OutOfRange);

    // 6. Protective stop (collision) & fault fail-fast on enable() and moveJoints(), confirmed clear by clearFault().
    srv.protective_stop.store(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    ASSERT_TRUE(drv.readState(st).ok());
    EXPECT_EQ(st.status.protective_stopped, Tri::Yes);
    EXPECT_EQ(st.status.motion_possible, Tri::No);
    EXPECT_EQ(drv.moveJoints(st.q, MotionParams{0.2, 0.25}).code, ErrorCode::Rejected);
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_EQ(drv.enable(true).code, ErrorCode::Rejected);
    EXPECT_LT(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count(), 300);
    ASSERT_TRUE(drv.clearFault().ok());
    ASSERT_TRUE(drv.readState(st).ok());
    EXPECT_EQ(st.status.protective_stopped, Tri::No);
    EXPECT_EQ(st.status.motion_possible, Tri::Yes);

    // 7. Emergency stop blocks clearFault(), enable(), and moveJoints().
    srv.e_stop.store(true);
    srv.enabled.store(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    ASSERT_TRUE(drv.readState(st).ok());
    EXPECT_EQ(st.status.e_stopped, Tri::Yes);
    EXPECT_EQ(st.status.motion_possible, Tri::No);
    EXPECT_EQ(drv.clearFault().code, ErrorCode::Rejected);
    EXPECT_EQ(drv.enable(true).code, ErrorCode::Rejected);
    EXPECT_EQ(drv.moveJoints(st.q, MotionParams{0.2, 0.25}).code, ErrorCode::Rejected);
    srv.e_stop.store(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    ASSERT_TRUE(drv.enable(true).ok());

    // 8. Mode switch refused while moving; disconnect() sends Stop when arm is moving.
    srv.moving.store(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    EXPECT_EQ(drv.setMode(OperatingMode::Manual).code, ErrorCode::Rejected);
    EXPECT_EQ(drv.setMode(OperatingMode::Unknown).code, ErrorCode::InvalidArgument);

    const int stops_before = srv.stop_count.load();
    drv.disconnect();
    for (int i = 0; i < 30 && srv.stop_count.load() == stops_before; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_GT(srv.stop_count.load(), stops_before);
}

// Parts (a) and (b) of the three-part ROBOT_MANIPULATOR_OBSERVE_ONLY red test (Part (c) is in test_registry.cpp).
TEST(GazeboArmObservePin, SparesGazeboInOnBuildAndKeepsPhysicalDriversPinned)
{
    FakeArmServer srv;

    ServiceHost host;
    host.force_observe            = true;
    host.observe_spares_simulator = true;
    host.observe_spared_drivers   = {"gazebo"};

    // Part (b): Physical drivers stay unconditionally pinned to Observe even with observe_spared_drivers = {"gazebo"}.
    for (const char *physical : {"fairino", "universal_robots"})
    {
        ServiceConfig cfg;
        cfg.driver       = physical;
        cfg.auto_connect = false;
        EXPECT_TRUE(observePinned(host, cfg)) << physical << " must stay pinned under force_observe";

        ManipulatorService svc(cfg, host);
        EXPECT_TRUE(svc.observeForced());
        EXPECT_EQ(svc.arm(true).code, ErrorCode::MotionLocked);
        EXPECT_EQ(svc.enable(true).code, ErrorCode::MotionLocked);
        EXPECT_EQ(svc.stopMotion().code, ErrorCode::MotionLocked);
    }

    // Part (a): "gazebo" is unpinned under the tool host, refuses non-loopback, and can Arm/Enable/Move on loopback.
    ServiceConfig gz_cfg;
    gz_cfg.driver       = "gazebo";
    gz_cfg.address      = srv.address();
    gz_cfg.model        = "fr5";
    gz_cfg.auto_connect = false;
    ServiceHost unspared = host;
    unspared.observe_spared_drivers.clear();
    EXPECT_TRUE(observePinned(unspared, gz_cfg));
    EXPECT_FALSE(observePinned(host, gz_cfg));

    ManipulatorService gz_svc(gz_cfg, host);
    EXPECT_FALSE(gz_svc.observeForced());
    gz_svc.start();
    ASSERT_TRUE(gz_svc.connectNow().ok());
    for (int i = 0; i < 40 && gz_svc.state().q.empty(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_TRUE(gz_svc.arm(true).ok());
    ASSERT_TRUE(gz_svc.enable(true).ok());
    for (int i = 0; i < 40 && gz_svc.state().status.drives_powered != Tri::Yes; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    JointVector target{0.1, -deg2rad(90.0), deg2rad(110.0), -deg2rad(110.0), -deg2rad(90.0), 0.0};
    ASSERT_TRUE(gz_svc.moveJoints(target, 0.2).ok());
    for (int i = 0; i < 40 && srv.move_count.load() == 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_GE(srv.move_count.load(), 1);
    gz_svc.stop();
}

}  // namespace
