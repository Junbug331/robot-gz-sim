// Unit tests for optional GazeboMotorStack, GazeboDriveLaw, GazeboActuator, and motor_backend seam.

#include "fake_gazebo_endpoint.h"
#include "gazebo_sim/GazeboActuator.h"
#include "gazebo_sim/GazeboDriveLaw.h"
#include "gazebo_sim/GazeboMotorStack.h"
#include "gazebo_sim_policy/WheelCommandPolicy.h"
#include "motor_backend/MotorBackend.h"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace gz   = agent_drive::gazebo_sim;
namespace mb   = agent_drive::motor_backend;
namespace ts   = agent_drive::test_support;
namespace fake = agent_drive::gazebo_sim::test;

namespace
{

class FakeGazeboDrives
{
public:
    FakeGazeboDrives() : thread_([this] { run(); }) {}
    ~FakeGazeboDrives()
    {
        stop_.store(true);
        thread_.join();
    }

    std::string stateEndpoint() const { return state_.endpoint(); }
    std::string commandEndpoint() const { return commands_.endpoint(); }

    void setState(double lp, double rp, double lv, double rv, double bus_v = 0.0, uint32_t fault = 0)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        state_msg_.left_pos_rad    = lp;
        state_msg_.right_pos_rad   = rp;
        state_msg_.left_vel_rad_s  = lv;
        state_msg_.right_vel_rad_s = rv;
        state_msg_.bus_voltage_v   = bus_v;
        state_msg_.fault_mask      = fault;
    }

    void setStampAge(std::chrono::milliseconds age) { stamp_age_ms_.store(age.count()); }
    void silence() { silent_.store(true); }
    std::vector<gazebo_sim_link::WheelCmdMsg> commands() { std::lock_guard<std::mutex> lock(mtx_); return received_; }
    std::size_t commandCount() { std::lock_guard<std::mutex> lock(mtx_); return received_.size(); }

private:
    void run()
    {
        while (!stop_.load())
        {
            while (auto frame = commands_.receive(std::chrono::milliseconds(5)))
            {
                std::string refusal;
                const auto  cmd = gazebo_sim_link::decodeWheelCmd(frame->data(), frame->size(), refusal);
                if (!cmd) continue;
                std::lock_guard<std::mutex> lock(mtx_);
                received_.push_back(cmd->payload);
                state_msg_.enabled = cmd->payload.enable;
            }
            if (!silent_.load())
            {
                gazebo_sim_link::WheelStateMsg msg;
                {
                    std::lock_guard<std::mutex> lock(mtx_);
                    msg = state_msg_;
                }
                const int64_t stamp = fake::monotonicNowNs(-std::chrono::milliseconds(stamp_age_ms_.load()));
                state_.publish(gazebo_sim_link::encodeFrame({0, ++seq_, stamp}, msg));
            }
        }
    }

    fake::FakeStatePublisher                  state_;
    fake::FakeCommandSink                     commands_;
    std::mutex                                mtx_;
    gazebo_sim_link::WheelStateMsg            state_msg_;
    std::vector<gazebo_sim_link::WheelCmdMsg> received_;
    std::atomic<int64_t>                      stamp_age_ms_{0};
    std::atomic<bool>                         silent_{false};
    std::atomic<bool>                         stop_{false};
    uint32_t                                  seq_ = 0;
    std::thread                               thread_;
};

YAML::Node gazeboMotorYaml(const std::string &state, const std::string &command, uint32_t watchdog_ms = 300)
{
    return YAML::Load("gazebo:\n  state_endpoint: " + state + "\n  command_endpoint: " + command +
                      "\n  watchdog_ms: " + std::to_string(watchdog_ms) + "\n");
}

void assertBaselineDeltaAndReconnect(const std::string &motor_type, const YAML::Node &vendor_cfg, double gear_ratio,
                                     double counts_per_motor_rev, double max_speed, double init_l, double init_r,
                                     double inc_l, double inc_r, double bus_v, bool expect_velocity_limit)
{
    FakeGazeboDrives drives;
    drives.setState(init_l, init_r, 0.0, 0.0, bus_v, 0);
    YAML::Node live_cfg = YAML::Clone(vendor_cfg);
    live_cfg["gazebo"]["state_endpoint"]        = drives.stateEndpoint();
    live_cfg["gazebo"]["command_endpoint"]      = drives.commandEndpoint();
    live_cfg["gazebo"]["watchdog_ms"]           = 400;
    live_cfg["gazebo"]["max_wheel_speed_rad_s"] = max_speed;
    auto stack = gz::buildGazeboMotorStack(motor_type, live_cfg, gear_ratio, false, false);
    ASSERT_TRUE(stack && stack->connect() && stack->left->on_configure() && stack->right->on_configure());
    EXPECT_TRUE(stack->left->position_shares_velocity_scale() && stack->right->position_shares_velocity_scale());
    ASSERT_TRUE(stack->left->on_activate() && stack->right->on_activate());
    if (expect_velocity_limit)
    {
        ASSERT_TRUE(stack->left->velocity_limit_rad_s().has_value());
        EXPECT_LE(*stack->left->velocity_limit_rad_s(), max_speed);
    }
    else
    {
        EXPECT_FALSE(stack->left->velocity_limit_rad_s().has_value());
    }

    ::motor::JointState left{}, right{};
    ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
    EXPECT_DOUBLE_EQ(left.position_rad, 0.0);
    EXPECT_DOUBLE_EQ(right.position_rad, 0.0);

    drives.setState(init_l + inc_l, init_r + inc_r, 0.0, 0.0, bus_v, 0);
    const double per_rad   = counts_per_motor_rev * gear_ratio / (2.0 * M_PI);
    const double exp_left  = static_cast<double>(std::llround((init_l + inc_l) * per_rad) - std::llround(init_l * per_rad)) / per_rad;
    const double exp_right = static_cast<double>(std::llround((init_r + inc_r) * per_rad) - std::llround(init_r * per_rad)) / per_rad;
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        return stack->left->read(left) && stack->right->read(right) && std::fabs(left.position_rad) > 0.01 &&
               std::fabs(right.position_rad) > 0.01;
    }));
    EXPECT_NEAR(left.position_rad, exp_left, 1e-9);
    EXPECT_NEAR(right.position_rad, exp_right, 1e-9);
    stack->left->on_deactivate();
    stack->right->on_deactivate();
    stack.reset();

    drives.setState(init_l + 50.0, init_r - 50.0, 0.0, 0.0, bus_v, 0);
    auto reconnected = gz::buildGazeboMotorStack(motor_type, live_cfg, gear_ratio, false, false);
    ASSERT_TRUE(reconnected && reconnected->connect() && reconnected->left->on_configure() &&
                reconnected->right->on_configure());
    ASSERT_TRUE(reconnected->left->read(left) && reconnected->right->read(right));
    EXPECT_DOUBLE_EQ(left.position_rad, 0.0);
    EXPECT_DOUBLE_EQ(right.position_rad, 0.0);
}

void assertActivateDiscardsCoastAndPreservesAccumulated(const std::string &motor_type, const YAML::Node &vendor_cfg,
                                                        double gear_ratio, double counts_per_motor_rev,
                                                        double max_speed, double init_l, double init_r, double drive_l,
                                                        double drive_r, double coast_l, double coast_r, double after_l,
                                                        double after_r)
{
    FakeGazeboDrives drives;
    drives.setState(init_l, init_r, 0.0, 0.0, 48.0, 0);
    YAML::Node live_cfg = YAML::Clone(vendor_cfg);
    live_cfg["gazebo"]["state_endpoint"]        = drives.stateEndpoint();
    live_cfg["gazebo"]["command_endpoint"]      = drives.commandEndpoint();
    live_cfg["gazebo"]["watchdog_ms"]           = 400;
    live_cfg["gazebo"]["max_wheel_speed_rad_s"] = max_speed;

    auto stack = gz::buildGazeboMotorStack(motor_type, live_cfg, gear_ratio, false, false);
    ASSERT_TRUE(stack && stack->connect() && stack->left->on_configure() && stack->right->on_configure());
    ASSERT_TRUE(stack->left->on_activate() && stack->right->on_activate());

    ::motor::JointState left{};
    ::motor::JointState right{};
    ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
    EXPECT_DOUBLE_EQ(left.position_rad, 0.0);
    EXPECT_DOUBLE_EQ(right.position_rad, 0.0);

    const double per_rad = counts_per_motor_rev * gear_ratio / (2.0 * M_PI);
    auto         deltaRad = [per_rad](double from, double to) {
        return static_cast<double>(std::llround(to * per_rad) - std::llround(from * per_rad)) / per_rad;
    };

    const double pos_l1 = init_l + drive_l;
    const double pos_r1 = init_r + drive_r;
    drives.setState(pos_l1, pos_r1, 0.0, 0.0, 48.5, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return stack->left->read_bus_voltage(v) && std::fabs(v - 48.5) < 1e-6;
    }));
    ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
    const double exp_l1 = deltaRad(init_l, pos_l1);
    const double exp_r1 = deltaRad(init_r, pos_r1);
    EXPECT_NEAR(left.position_rad, exp_l1, 1e-9);
    EXPECT_NEAR(right.position_rad, exp_r1, 1e-9);

    ASSERT_TRUE(stack->left->on_deactivate() && stack->right->on_deactivate());

    // Wheel coasting while deactivated is discarded on re-activation while accumulated position is preserved.
    const double pos_l2 = pos_l1 + coast_l;
    const double pos_r2 = pos_r1 + coast_r;
    drives.setState(pos_l2, pos_r2, 0.0, 0.0, 49.0, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return stack->left->read_bus_voltage(v) && std::fabs(v - 49.0) < 1e-6;
    }));
    ASSERT_TRUE(stack->left->on_activate() && stack->right->on_activate());
    ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
    EXPECT_NEAR(left.position_rad, exp_l1, 1e-9);
    EXPECT_NEAR(right.position_rad, exp_r1, 1e-9);

    const double pos_l3 = pos_l2 + after_l;
    const double pos_r3 = pos_r2 + after_r;
    drives.setState(pos_l3, pos_r3, 0.0, 0.0, 48.0, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return stack->left->read_bus_voltage(v) && std::fabs(v - 48.0) < 1e-6;
    }));
    ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
    EXPECT_NEAR(left.position_rad, exp_l1 + deltaRad(pos_l2, pos_l3), 1e-9);
    EXPECT_NEAR(right.position_rad, exp_r1 + deltaRad(pos_r2, pos_r3), 1e-9);

    ASSERT_TRUE(stack->left->on_deactivate() && stack->right->on_deactivate());
}

TEST(GazeboMotorStack, SelectsGazeboBlockAndRefusesMalformedConfig)
{
    EXPECT_FALSE(gz::motorFileSelectsGazebo(YAML::Load("can:\n  interface: can0\n")));
    EXPECT_TRUE(gz::motorFileSelectsGazebo(YAML::Load("gazebo: true\n")));
    EXPECT_NE(gz::gazeboMotorConfigRefusal(YAML::Load("gazebo: true\n")), "");
    EXPECT_NE(gz::gazeboMotorConfigRefusal(YAML::Load("gazebo:\n  state_endpoint: tcp://127.0.0.1:1\n")), "");

    const YAML::Node bare = gazeboMotorYaml("tcp://127.0.0.1:26550", "tcp://127.0.0.1:26551");
    EXPECT_EQ(gz::gazeboMotorConfigRefusal(bare), "");
    EXPECT_EQ(gz::gazeboMotorConfigRefusal(bare, "zlac_can"), "");
    EXPECT_EQ(gz::gazeboMotorConfigRefusal(bare, ""), "");

    YAML::Node moons_valid = YAML::Clone(bare);
    moons_valid["moons"]["counts_per_motor_rev"]    = 10000;
    moons_valid["moons"]["cmd_units_per_motor_rev"] = 10000;
    const mb::MotorBackend selected = mb::selectMotorBackend("moons_can", moons_valid);
    EXPECT_FALSE(selected.uses_can_bus);
    ASSERT_TRUE(selected.build_stack);
    EXPECT_EQ(selected.refusal(moons_valid), "");
    EXPECT_TRUE(static_cast<bool>(selected.build_stack("moons_can", moons_valid, 10.0, false, false)));
    EXPECT_NE(selected.refusal(YAML::Load("gazebo: true\n")), "");

    for (const auto &[type, expected_token] : std::vector<std::pair<std::string, std::string>>{
             {"moons_can", "moons calib"},
             {"leadshine", "leadshine calib"},
             {"leadshine_can", "leadshine calib"},
             {"vesc_can", "pole_pairs"}})
    {
        EXPECT_NE(gz::gazeboMotorConfigRefusal(bare, type).find(expected_token), std::string::npos) << type;
        const mb::MotorBackend missing = mb::selectMotorBackend(type, bare);
        EXPECT_FALSE(missing.uses_can_bus) << type;
        ASSERT_TRUE(missing.refusal) << type;
        ASSERT_TRUE(missing.build_stack) << type;
        const std::string why = missing.refusal(bare);
        EXPECT_NE(why.find(expected_token), std::string::npos) << type << " -> " << why;
        EXPECT_THROW(missing.build_stack(type, bare, 10.0, false, false), std::runtime_error) << type;
    }

    for (const std::string &accepted_type : {"zlac_can", ""})
    {
        const mb::MotorBackend accepted = mb::selectMotorBackend(accepted_type, bare);
        EXPECT_FALSE(accepted.uses_can_bus) << accepted_type;
        ASSERT_TRUE(accepted.refusal) << accepted_type;
        ASSERT_TRUE(accepted.build_stack) << accepted_type;
        EXPECT_EQ(accepted.refusal(bare), "") << accepted_type;
        EXPECT_TRUE(static_cast<bool>(accepted.build_stack(accepted_type, bare, 1.0, false, false))) << accepted_type;
    }
    EXPECT_TRUE(mb::selectMotorBackend("moons_can", YAML::Load("can:\n  interface: can0\n")).uses_can_bus);
}

TEST(GazeboMotorStack, DrivesEnableVelocityRampWatchdogVoltageAndStaleFault)
{
    FakeGazeboDrives drives;
    drives.setState(1.5, 2.5, -0.5, 0.75, 48.25, 0);

    YAML::Node cfg = gazeboMotorYaml(drives.stateEndpoint(), drives.commandEndpoint(), 350);
    cfg["zlac"]["counts_per_motor_rev"]    = 4096;
    cfg["zlac"]["cmd_units_per_motor_rev"] = 60;
    cfg["zlac"]["max_cmd_vel"]             = 480;
    cfg["zlac"]["use_drive_velocity"]      = true;
    cfg["zlac"]["feedback_stale_ms"]       = 150;

    const auto law = gz::driveLawFromYaml("zlac_can", cfg, 1.3355);
    EXPECT_NE(law.describe().find("Gazebo sender clamp 37.637950 rad/s ("), std::string::npos);
    auto stack = gz::buildGazeboMotorStack("zlac_can", cfg, 1.3355, /*invert_right=*/false, /*invert_left=*/true);
    ASSERT_TRUE(stack);
    ASSERT_TRUE(stack->left->velocity_limit_rad_s().has_value());
    EXPECT_NEAR(*stack->left->velocity_limit_rad_s(), 480.0 * 2.0 * M_PI / (60.0 * 1.3355), 1e-6);
    ASSERT_TRUE(stack->connect());

    ::motor::JointState left{};
    ::motor::JointState right{};
    ASSERT_TRUE(stack->left->read(left));
    ASSERT_TRUE(stack->right->read(right));
    EXPECT_DOUBLE_EQ(left.position_rad, 0.0);
    EXPECT_NEAR(left.velocity_rad_s, 0.5, 0.02);
    EXPECT_DOUBLE_EQ(right.position_rad, 0.0);
    EXPECT_NEAR(right.velocity_rad_s, 0.75, 0.02);
    EXPECT_TRUE(stack->left->has_device_contact());

    const double per_rad = 4096.0 * 1.3355 / (2.0 * M_PI);
    auto         deltaRad = [per_rad](double from, double to) {
        return static_cast<double>(std::llround(to * per_rad) - std::llround(from * per_rad)) / per_rad;
    };

    // Inverted left accumulates negative delta while non-inverted right accumulates positive delta.
    drives.setState(1.9, 3.1, -0.5, 0.75, 48.5, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return stack->left->read_bus_voltage(v) && std::fabs(v - 48.5) < 1e-6;
    }));
    ASSERT_TRUE(stack->left->read(left));
    ASSERT_TRUE(stack->right->read(right));
    const double exp_left  = deltaRad(-1.5, -1.9);
    const double exp_right = deltaRad(2.5, 3.1);
    EXPECT_NEAR(left.position_rad, exp_left, 1e-9);
    EXPECT_NEAR(right.position_rad, exp_right, 1e-9);

    double volts = 0.0;
    ASSERT_TRUE(stack->left->read_bus_voltage(volts));
    EXPECT_DOUBLE_EQ(volts, 48.5);

    uint16_t statusword   = 0;
    int8_t   mode_display = 0;
    ASSERT_TRUE(stack->left->raw_drive_registers(statusword, mode_display));
    EXPECT_EQ(statusword, 0x1460u);  // switch_on_disabled
    EXPECT_EQ(mode_display, 3);

    // Reconfigure preserves accumulated wheel angle while discarding encoder motion before the post-configure read.
    drives.setState(5.0, 7.0, 0.0, 0.0, 48.25, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return stack->left->read_bus_voltage(v) && std::fabs(v - 48.25) < 1e-6;
    }));
    ASSERT_TRUE(stack->left->on_configure());
    ASSERT_TRUE(stack->right->on_configure());
    ASSERT_TRUE(stack->left->read(left));
    ASSERT_TRUE(stack->right->read(right));
    EXPECT_NEAR(left.position_rad, exp_left, 1e-9);
    EXPECT_NEAR(right.position_rad, exp_right, 1e-9);

    drives.setState(5.2, 7.3, 0.0, 0.0, 48.75, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return stack->left->read_bus_voltage(v) && std::fabs(v - 48.75) < 1e-6;
    }));
    ASSERT_TRUE(stack->left->read(left));
    ASSERT_TRUE(stack->right->read(right));
    EXPECT_NEAR(left.position_rad, exp_left + deltaRad(-5.0, -5.2), 1e-9);
    EXPECT_NEAR(right.position_rad, exp_right + deltaRad(7.0, 7.3), 1e-9);

    ASSERT_TRUE(stack->left->on_activate());
    ASSERT_TRUE(stack->right->on_activate());
    ASSERT_TRUE(stack->left->write_velocity(1.25));
    ASSERT_TRUE(stack->right->write_velocity(2.0));

    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return drives.commandCount() >= 4; }));
    const auto cmds = drives.commands();
    EXPECT_TRUE(cmds.back().enable);
    EXPECT_EQ(cmds.back().watchdog_ms, 350u);
    EXPECT_DOUBLE_EQ(cmds.back().accel_limit_rad_s2, 0.0);  // zlac_can states no wheel-shaft ramp in driveRampKeys
    EXPECT_DOUBLE_EQ(cmds.back().decel_limit_rad_s2, 0.0);
    EXPECT_LT(cmds.back().left_vel_rad_s, 0.0);             // inverted left wheel
    EXPECT_GT(cmds.back().right_vel_rad_s, 0.0);

    // Wire bus_voltage_v == 0 falls back to gazebo.drive_bus_voltage_v when configured, else false.
    drives.setState(1.5, 2.5, 0.0, 0.0, 0.0, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return !stack->left->read_bus_voltage(v);
    }));

    // Stale state fails read() with kBusUnhealthyFault.
    drives.setStampAge(std::chrono::milliseconds(400));
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return !stack->left->read(left); }));
    EXPECT_EQ(stack->left->read_fault_code(), ::motor::kBusUnhealthyFault);

    drives.setStampAge(std::chrono::milliseconds(0));
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return stack->left->read(left); }));
    ASSERT_TRUE(stack->left->on_deactivate());
}

TEST(GazeboMotorStack, CarriesWheelShaftDriveRampForMoonsMotorType)
{
    FakeGazeboDrives drives;
    drives.setState(0.0, 0.0, 0.0, 0.0, 24.0, 0);

    YAML::Node cfg = gazeboMotorYaml(drives.stateEndpoint(), drives.commandEndpoint(), 275);
    cfg["moons"]["counts_per_motor_rev"]    = 20000;
    cfg["moons"]["cmd_units_per_motor_rev"] = 20000;
    cfg["moons"]["profile_acceleration"]    = 40000;
    cfg["moons"]["profile_deceleration"]    = 60000;
    cfg["gazebo"]["max_wheel_speed_rad_s"]  = 24.0855;
    cfg["gazebo"]["pdo_cyclic"]             = true;
    cfg["gazebo"]["sync_hz"]                = 50;
    cfg["gazebo"]["pdo_stale_ms"]           = 0;

    const gz::GazeboDriveLaw moons_law = gz::driveLawFromYaml("moons_can", cfg, /*gear_ratio=*/10.0);
    ASSERT_TRUE(moons_law.whole_units.has_value());
    ASSERT_TRUE(moons_law.stale_after.has_value());
    EXPECT_EQ(moons_law.stale_after->count(), 100);  // 3 SYNC periods @ 50 Hz = 60 ms raised to 100 ms Gazebo floor
    EXPECT_NE(moons_law.stale_source.find("60 ms"), std::string::npos);
    EXPECT_FALSE(moons_law.velocity_limit_radps.has_value());
    EXPECT_NE(moons_law.velocity_limit_source.find("no velocity clamp is configured"), std::string::npos);
    ASSERT_TRUE(moons_law.wire_speed_limit_radps.has_value());
    const double per_unit        = 20000.0 * 10.0 / (2.0 * M_PI);
    const double floored_units   = std::floor(24.0855 * per_unit);
    const double expected_cap    = floored_units / per_unit;
    EXPECT_DOUBLE_EQ(floored_units, 766665.0);
    EXPECT_NEAR(*moons_law.wire_speed_limit_radps, expected_cap, 1e-9);
    EXPECT_LE(*moons_law.wire_speed_limit_radps, 24.0855);
    EXPECT_DOUBLE_EQ(moons_law.commandedWheelRadps(30.0), *moons_law.wire_speed_limit_radps);
    EXPECT_DOUBLE_EQ(moons_law.commandedWheelRadps(-30.0), -*moons_law.wire_speed_limit_radps);
    std::string why;
    EXPECT_TRUE(gazebo_sim::validateWheelCmdValues(
        1u, moons_law.commandedWheelRadps(30.0), moons_law.commandedWheelRadps(-30.0), 0.0, 0.0, 24.0855, why))
        << why;
    const std::string moons_desc = moons_law.describe();
    EXPECT_NE(moons_desc.find("commands in 1/20000 motor rev"), std::string::npos) << moons_desc;
    EXPECT_NE(moons_desc.find("int32"), std::string::npos) << moons_desc;
    EXPECT_NE(moons_desc.find("Gazebo sender clamp 24.085491 rad/s (gazebo.max_wheel_speed_rad_s 24.0855 rad/s "
                              "(766665 cmd units/s"),
              std::string::npos)
        << moons_desc;

    // Missing or non-positive MOONS calibration scales are refused (with or without explicit motor_type).
    for (const auto &[bad_yaml, bad_key] : std::vector<std::pair<std::string, std::string>>{
             {"motor_type: moons_can\nmoons:\n  cmd_units_per_motor_rev: 20000\n", "counts_per_motor_rev"},
             {"motor_type: moons_can\nmoons:\n  counts_per_motor_rev: 20000\n", "cmd_units_per_motor_rev"},
             {"motor_type: moons_can\nmoons:\n  counts_per_motor_rev: 0\n  cmd_units_per_motor_rev: 20000\n",
              "counts_per_motor_rev"},
             {"moons:\n  counts_per_motor_rev: 20000\n  cmd_units_per_motor_rev: 0\n", "cmd_units_per_motor_rev"}})
    {
        YAML::Node bad = YAML::Load(bad_yaml);
        bad["gazebo"]  = gazeboMotorYaml("tcp://127.0.0.1:26550", "tcp://127.0.0.1:26551")["gazebo"];
        EXPECT_NE(gz::gazeboMotorConfigRefusal(bad).find(bad_key), std::string::npos);
        EXPECT_THROW(gz::buildGazeboMotorStack("moons_can", bad, 10.0, false, false), std::runtime_error);
    }

    auto stack = gz::buildGazeboMotorStack("moons_can", cfg, /*gear_ratio=*/10.0, false, false);
    ASSERT_TRUE(stack);
    EXPECT_FALSE(stack->left->velocity_limit_rad_s().has_value());
    ASSERT_TRUE(stack->connect());
    ASSERT_TRUE(stack->left->on_configure());
    ASSERT_TRUE(stack->left->on_activate());
    ASSERT_TRUE(stack->left->write_velocity(1.0));

    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return drives.commandCount() >= 2; }));
    const auto cmds = drives.commands();
    // wheel rad/s^2 = cmd_units/s^2 * (2*pi / cmd_units_per_motor_rev / gear_ratio)
    EXPECT_NEAR(cmds.back().accel_limit_rad_s2, 40000.0 * 2.0 * M_PI / 20000.0 / 10.0, 1e-9);
    EXPECT_NEAR(cmds.back().decel_limit_rad_s2, 60000.0 * 2.0 * M_PI / 20000.0 / 10.0, 1e-9);
    EXPECT_EQ(cmds.back().watchdog_ms, 275u);

    // 130 ms sample age exceeds the 100 ms Gazebo PDO stale floor (would stay fresh under the 150 ms default).
    ::motor::JointState left{};
    ASSERT_TRUE(stack->left->read(left));
    drives.setStampAge(std::chrono::milliseconds(130));
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return !stack->left->read(left); }));
    EXPECT_EQ(stack->left->read_fault_code(), ::motor::kBusUnhealthyFault);
    drives.setStampAge(std::chrono::milliseconds(0));
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return stack->left->read(left); }));

    ASSERT_TRUE(stack->left->on_deactivate());

    assertBaselineDeltaAndReconnect("moons_can", cfg, 10.0, 20000.0, 24.0855, 8.125, -4.375, 0.030, -0.045, 48.0, false);
    assertActivateDiscardsCoastAndPreservesAccumulated("moons_can", cfg, 10.0, 20000.0, 24.0855, 8.125, -4.375, 0.030,
                                                       -0.045, 4.5, -3.5, 0.025, 0.020);
}

TEST(GazeboMotorStack, FutureWheelStateStampIsClampedToArrivalAndStillGoesStale)
{
    FakeGazeboDrives drives;
    drives.setState(0.5, 0.5, 0.1, 0.1, 48.0, 0);
    // Negative age puts stamp_mono_ns 5 s in the future relative to host steady_clock.
    drives.setStampAge(std::chrono::milliseconds(-5000));

    YAML::Node cfg = gazeboMotorYaml(drives.stateEndpoint(), drives.commandEndpoint(), 300);
    cfg["zlac"]["feedback_stale_ms"] = 150;

    auto stack = gz::buildGazeboMotorStack("zlac_can", cfg, 1.0, false, false);
    ASSERT_TRUE(stack);
    ASSERT_TRUE(stack->connect());

    ::motor::JointState left{};
    ASSERT_TRUE(stack->left->read(left));
    EXPECT_LE(left.stamp, std::chrono::steady_clock::now());

    // After silence, the clamped stamp must go stale within the 150 ms gate rather than staying fresh for 5 s.
    drives.silence();
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return !stack->left->read(left); }));
    EXPECT_EQ(stack->left->read_fault_code(), ::motor::kBusUnhealthyFault);
}

TEST(GazeboMotorStack, LeadshineDriveLawQuantizesInt32CommandsAndFeedbackWithCanonicalType)
{
    const YAML::Node cfg = YAML::Load("leadshine:\n"
                                      "  counts_per_motor_rev: 131072\n"
                                      "  cmd_units_per_motor_rev: 10000\n"
                                      "  profile_acceleration: 200000\n"
                                      "  profile_deceleration: 300000\n"
                                      "gazebo:\n"
                                      "  max_wheel_speed_rad_s: 16.660\n");

    const gz::GazeboDriveLaw legacy    = gz::driveLawFromYaml("leadshine_can", cfg, 18.8569);
    const gz::GazeboDriveLaw canonical = gz::driveLawFromYaml("leadshine", cfg, 18.8569);
    ASSERT_TRUE(legacy.whole_units.has_value());
    ASSERT_TRUE(canonical.whole_units.has_value());
    ASSERT_TRUE(legacy.stale_after.has_value());
    EXPECT_EQ(legacy.stale_after->count(), 150);
    EXPECT_TRUE(legacy.cia402_statusword);
    EXPECT_FALSE(legacy.published_registers.has_value());
    EXPECT_FALSE(legacy.velocity_limit_radps.has_value());
    EXPECT_FALSE(canonical.velocity_limit_radps.has_value());
    EXPECT_NE(legacy.velocity_limit_source.find("no velocity clamp is configured"), std::string::npos);
    ASSERT_NE(legacy.describe().find("Gazebo sender clamp 16.659976 rad/s (gazebo.max_wheel_speed_rad_s 16.66 rad/s "
                                     "(499994 cmd units/s"), std::string::npos) << legacy.describe();

    // 16.660 rad/s floors to 499994 cmd units/s (> int16 max 32767) so decoded speed stays <= 16.660 on both signs.
    const double pos_boundary = legacy.commandedWheelRadps(16.660);
    const double neg_boundary = canonical.commandedWheelRadps(-16.660);
    ASSERT_TRUE(legacy.wire_speed_limit_radps.has_value());
    EXPECT_DOUBLE_EQ(*legacy.wire_speed_limit_radps, pos_boundary);
    EXPECT_NEAR(pos_boundary, 16.659975682524, 1e-9);
    EXPECT_NEAR(neg_boundary, -16.659975682524, 1e-9);
    std::string why;
    EXPECT_TRUE(gazebo_sim::validateWheelCmdValues(1u, pos_boundary, neg_boundary, 6.6641, 9.9961, 16.660, why))
        << why;
    EXPECT_TRUE(gazebo_sim::validateWheelCmdValues(
        1u, legacy.commandedWheelRadps(25.0), canonical.commandedWheelRadps(-25.0), 6.6641, 9.9961, 16.660, why))
        << why;

    // Explicit int32 saturation bounds preserve representable INT32_MIN (-2147483648) and INT32_MAX (2147483647).
    {
        gz::GazeboDriveLaw       unclamped;
        gz::GazeboWholeUnitDrive d{10000.0, 0, 0, std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max(),
                                   10000.0, 131072.0, 18.8569};
        unclamped.whole_units = d;
        const double per_unit = d.command_units_per_motor_rev * d.gear_ratio / (2.0 * M_PI);
        EXPECT_NEAR(unclamped.commandedWheelRadps(-1e9) * per_unit, static_cast<double>(std::numeric_limits<int32_t>::min()), 1e-6);
        EXPECT_NEAR(unclamped.commandedWheelRadps(1e9) * per_unit, static_cast<double>(std::numeric_limits<int32_t>::max()), 1e-6);
    }

    // Whole-unit feedback quantization: 0.00008 rad/s -> 2 cmd units/s; 0.00001 rad -> 4 encoder counts.
    EXPECT_NEAR(legacy.reportedWheelRadps(0.00008), 0.000066640702, 1e-12);
    EXPECT_NEAR(legacy.reportedWheelRad(0.00001), 0.000010168564, 1e-12);

    std::string why_none;
    const auto  ramp = gz::wheelDriveRampFromYaml("leadshine_can", cfg, 18.8569, why_none);
    ASSERT_TRUE(ramp.has_value()) << why_none;
    EXPECT_NEAR(ramp->accel_rad_s2, 6.664070241853, 1e-9);
    EXPECT_NEAR(ramp->decel_rad_s2, 9.996105362779, 1e-9);

    // Calibration validation contract: missing or nonpositive Leadshine scales must be refused (fail closed).
    for (const auto &[bad_yaml, bad_key] : std::vector<std::pair<std::string, std::string>>{
             {"motor_type: leadshine_can\nleadshine:\n  counts_per_motor_rev: 131072\n", "cmd_units_per_motor_rev"},
             {"motor_type: leadshine_can\nleadshine:\n  counts_per_motor_rev: 0\n  cmd_units_per_motor_rev: 10000\n",
              "counts_per_motor_rev"}})
    {
        YAML::Node bad = YAML::Load(bad_yaml);
        bad["gazebo"]  = gazeboMotorYaml("tcp://127.0.0.1:26550", "tcp://127.0.0.1:26551")["gazebo"];
        EXPECT_NE(gz::gazeboMotorConfigRefusal(bad).find(bad_key), std::string::npos);
        EXPECT_THROW(gz::buildGazeboMotorStack("leadshine_can", bad, 18.8569, false, false), std::runtime_error);
    }
    assertBaselineDeltaAndReconnect("leadshine_can", cfg, 18.8569, 131072.0, 16.660, 12.345, -7.890, 0.025, -0.050, 48.0,
                                    false);
    assertActivateDiscardsCoastAndPreservesAccumulated("leadshine_can", cfg, 18.8569, 131072.0, 16.660, 12.345, -7.890,
                                                       0.025, -0.050, 3.5, -2.5, 0.040, 0.030);
}

TEST(GazeboMotorStack, VescDriveLawAppliesErpmFloorClampTachometerAndFaultWords)
{
    const YAML::Node cfg = YAML::Load(
        "vesc:\n  pole_pairs: 10\n  max_erpm: 84000\n  min_erpm: 900\n  stale_ms: 50\ngazebo:\n  max_wheel_speed_rad_s: 40.0\n");

    const gz::GazeboDriveLaw law = gz::driveLawFromYaml("vesc_can", cfg, 14.6394);
    ASSERT_TRUE(law.whole_units.has_value() && law.stale_after.has_value() && law.velocity_limit_radps.has_value());
    EXPECT_EQ(law.stale_after->count(), 100);  // 50 ms raised to Gazebo 100 ms floor
    EXPECT_FALSE(law.cia402_statusword);
    EXPECT_FALSE(law.published_registers.has_value());
    EXPECT_LE(*law.velocity_limit_radps, 40.0);
    EXPECT_NEAR(*law.velocity_limit_radps, 39.999721756227, 1e-9);
    EXPECT_NE(law.describe().find("Gazebo sender clamp 39.999722 rad/s ("), std::string::npos);
    EXPECT_NE(law.describe().find("bus voltage stale gate 1000 ms"), std::string::npos);

    // Half-away-from-zero rounding: sub-0.5-ERPM stays 0 (release); >=0.5 ERPM rounds to >=1 and raises to +-900 ERPM;
    // >wire ceiling clamps to largest ERPM decoding <= 40.0 rad/s (55918 ERPM).
    const double erpm_per_rad_s = 600.0 * 14.6394 / (2.0 * M_PI);
    EXPECT_DOUBLE_EQ(law.commandedWheelRadps(0.0), 0.0);
    EXPECT_DOUBLE_EQ(law.commandedWheelRadps(0.49 / erpm_per_rad_s), 0.0);
    EXPECT_NEAR(law.commandedWheelRadps(0.50 / erpm_per_rad_s), 0.643795371448, 1e-9);
    EXPECT_NEAR(law.commandedWheelRadps(0.1), 0.643795371448, 1e-9);
    EXPECT_NEAR(law.commandedWheelRadps(-0.1), -0.643795371448, 1e-9);
    const double pos_cap = law.commandedWheelRadps(70.0);
    const double neg_cap = law.commandedWheelRadps(-70.0);
    EXPECT_NEAR(pos_cap, 39.999721756227, 1e-9);
    EXPECT_NEAR(neg_cap, -39.999721756227, 1e-9);
    std::string why;
    EXPECT_TRUE(gazebo_sim::validateWheelCmdValues(1u, law.commandedWheelRadps(40.0), law.commandedWheelRadps(-40.0),
                                                   0.0, 0.0, 40.0, why))
        << why;
    EXPECT_TRUE(gazebo_sim::validateWheelCmdValues(1u, pos_cap, neg_cap, 0.0, 0.0, 40.0, why)) << why;

    // Tachometer position quantization: 6 * 10 = 60 steps/motor rev -> 0.025 rad rounds to 3 steps.
    EXPECT_NEAR(law.reportedWheelRad(0.025), 0.021459845715, 1e-9);
    EXPECT_EQ(law.faultWords(4u), "ABS_OVER_CURRENT");
    EXPECT_EQ(law.faultWords(0x02000000u), "VESC kill switch active");

    YAML::Node no_stale = YAML::Clone(cfg);
    no_stale["vesc"]["stale_ms"] = 0;
    EXPECT_FALSE(gz::driveLawFromYaml("vesc_can", no_stale, 14.6394).stale_after.has_value());

    // Calibration validation contract: missing/invalid pole_pairs and contradictory min_erpm > max_erpm refused.
    for (const auto &[bad_yaml, bad_key] : std::vector<std::pair<std::string, std::string>>{
             {"motor_type: vesc_can\nvesc:\n  max_erpm: 84000\n", "pole_pairs"},
             {"motor_type: vesc_can\nvesc:\n  pole_pairs: 0\n  max_erpm: 84000\n", "pole_pairs"},
             {"motor_type: vesc_can\nvesc:\n  pole_pairs: 10\n  min_erpm: 2000\n  max_erpm: 1000\n", "min_erpm"}})
    {
        YAML::Node bad = YAML::Load(bad_yaml);
        bad["gazebo"]  = gazeboMotorYaml("tcp://127.0.0.1:26550", "tcp://127.0.0.1:26551")["gazebo"];
        EXPECT_NE(gz::gazeboMotorConfigRefusal(bad).find(bad_key), std::string::npos);
        EXPECT_THROW(gz::buildGazeboMotorStack("vesc_can", bad, 14.6394, false, false), std::runtime_error);
    }

    // Live VESC stack: simulator diagnostic fault_mask=0x3 (slip+dropout) must NOT become VESC OVER_VOLTAGE/DRV;
    // native VESC fault injection latches and releases output until cleared; baseline/delta/reconnect match hardware.
    {
        FakeGazeboDrives drives;
        drives.setState(5.25, -3.75, 0.0, 0.0, 56.9, 0x3u);
        YAML::Node live_cfg = YAML::Clone(cfg);
        live_cfg["gazebo"]["state_endpoint"]   = drives.stateEndpoint();
        live_cfg["gazebo"]["command_endpoint"] = drives.commandEndpoint();
        live_cfg["gazebo"]["watchdog_ms"]      = 300;
        auto stack = gz::buildGazeboMotorStack("vesc_can", live_cfg, 14.6394, false, false);
        ASSERT_TRUE(stack && stack->connect() && stack->left->on_configure() && stack->right->on_configure());
        ASSERT_TRUE(stack->left->on_activate() && stack->right->on_activate());

        ::motor::JointState left{};
        ASSERT_TRUE(stack->left->read(left));
        EXPECT_EQ(left.fault_code, 0u);
        EXPECT_EQ(stack->left->read_fault_code(), 0u);
        const std::string fault_str = stack->left->fault_text(left.fault_code);
        EXPECT_EQ(fault_str, "");
        EXPECT_NE(fault_str, "OVER_VOLTAGE");
        EXPECT_NE(fault_str, "UNDER_VOLTAGE");
        EXPECT_NE(fault_str, "DRV");
        auto *left_act = dynamic_cast<gz::GazeboActuator *>(stack->left.get());
        ASSERT_NE(left_act, nullptr);
        EXPECT_EQ(left_act->simDiagnosticBits(), 0x3u);

        drives.setState(5.25, -3.75, 0.0, 0.0, 56.9, 0u);
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState,
                                [&] { return stack->left->read(left) && left_act->simDiagnosticBits() == 0u; }));
        left_act->injectNativeDriveFault(4u);  // ABS_OVER_CURRENT
        ASSERT_TRUE(stack->left->read(left));
        EXPECT_EQ(left.fault_code, 4u);
        EXPECT_EQ(stack->left->fault_text(left.fault_code), "ABS_OVER_CURRENT");
        const std::size_t before_latched = drives.commandCount();
        ASSERT_TRUE(stack->left->write_velocity(5.0));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return drives.commandCount() > before_latched; }));
        EXPECT_DOUBLE_EQ(drives.commands().back().left_vel_rad_s, 0.0);

        ASSERT_TRUE(stack->left->clear_fault() && stack->left->read(left));
        EXPECT_EQ(left.fault_code, 0u);
        const std::size_t after_clear = drives.commandCount();
        ASSERT_TRUE(stack->left->write_velocity(5.0));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return drives.commandCount() > after_clear; }));
        EXPECT_GT(drives.commands().back().left_vel_rad_s, 4.0);

        // Stale telemetry latches kBusUnhealthyFault across fresh resume while independent 1000 ms voltage gate holds.
        drives.setStampAge(std::chrono::milliseconds(250));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return !stack->left->read(left); }));
        EXPECT_EQ(left.fault_code, ::motor::kBusUnhealthyFault);
        EXPECT_EQ(stack->left->read_fault_code(), ::motor::kBusUnhealthyFault);
        double volts = 0.0;
        ASSERT_TRUE(stack->left->read_bus_voltage(volts));
        EXPECT_DOUBLE_EQ(volts, 56.9);
        EXPECT_FALSE(stack->left->clear_fault());
        EXPECT_EQ(stack->left->read_fault_code(), ::motor::kBusUnhealthyFault);

        // Stamp age 800 ms stays within the 1000 ms bus-voltage gate while motion read() stays stale.
        drives.setState(5.25, -3.75, 0.0, 0.0, 56.8, 0u);
        drives.setStampAge(std::chrono::milliseconds(800));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
            double v = 0.0;
            return stack->left->read_bus_voltage(v) && std::fabs(v - 56.8) < 1e-6;
        }));
        EXPECT_FALSE(stack->left->read(left));

        // Stamp age past 1000 ms fails the independent bus-voltage freshness gate.
        drives.setState(5.25, -3.75, 0.0, 0.0, 56.9, 0u);
        drives.setStampAge(std::chrono::milliseconds(1200));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
            double v = 0.0;
            return !stack->left->read_bus_voltage(v);
        }));

        // Fresh telemetry resumes read() == true with kBusUnhealthyFault still latched and commands unzeroed.
        drives.setStampAge(std::chrono::milliseconds(0));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return stack->left->read(left); }));
        EXPECT_EQ(left.fault_code, ::motor::kBusUnhealthyFault);
        EXPECT_EQ(stack->left->read_fault_code(), ::motor::kBusUnhealthyFault);
        ASSERT_TRUE(stack->left->read_bus_voltage(volts));
        EXPECT_DOUBLE_EQ(volts, 56.9);
        const std::size_t before_bus_fault_cmd = drives.commandCount();
        ASSERT_TRUE(stack->left->write_velocity(5.0));
        ASSERT_TRUE(
            ts::waitFor(ts::WaitBudget::DeviceState, [&] { return drives.commandCount() > before_bus_fault_cmd; }));
        EXPECT_GT(drives.commands().back().left_vel_rad_s, 4.0);

        ASSERT_TRUE(stack->left->clear_fault() && stack->left->read(left));
        EXPECT_EQ(left.fault_code, 0u);
        EXPECT_EQ(stack->left->read_fault_code(), 0u);

        // A second stale gap is also cleared by on_deactivate() + on_activate().
        drives.setStampAge(std::chrono::milliseconds(250));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return !stack->left->read(left); }));
        drives.setStampAge(std::chrono::milliseconds(0));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return stack->left->read(left); }));
        EXPECT_EQ(left.fault_code, ::motor::kBusUnhealthyFault);
        ASSERT_TRUE(stack->left->on_deactivate() && stack->left->on_activate());
        ASSERT_TRUE(stack->left->read(left));
        EXPECT_EQ(left.fault_code, 0u);
        EXPECT_EQ(stack->left->read_fault_code(), 0u);

        // A confirmed native VESC fault supersedes a latched kBusUnhealthyFault and zeroes motor output.
        drives.setStampAge(std::chrono::milliseconds(250));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return !stack->left->read(left); }));
        drives.setStampAge(std::chrono::milliseconds(0));
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] { return stack->left->read(left); }));
        EXPECT_EQ(left.fault_code, ::motor::kBusUnhealthyFault);
        left_act->injectNativeDriveFault(4u);
        ASSERT_TRUE(stack->left->read(left));
        EXPECT_EQ(left.fault_code, 4u);
        EXPECT_EQ(stack->left->read_fault_code(), 4u);
        EXPECT_EQ(stack->left->fault_text(left.fault_code), "ABS_OVER_CURRENT");
        const std::size_t before_superseded = drives.commandCount();
        ASSERT_TRUE(stack->left->write_velocity(5.0));
        ASSERT_TRUE(
            ts::waitFor(ts::WaitBudget::DeviceState, [&] { return drives.commandCount() > before_superseded; }));
        EXPECT_DOUBLE_EQ(drives.commands().back().left_vel_rad_s, 0.0);
        ASSERT_TRUE(stack->left->clear_fault() && stack->left->read(left));
        EXPECT_EQ(left.fault_code, 0u);

        stack->left->on_deactivate();
        stack->right->on_deactivate();
    }
    assertBaselineDeltaAndReconnect("vesc_can", cfg, 14.6394, 60.0, 40.0, 5.25, -3.75, 0.025, -0.050, 56.9, true);
}

TEST(GazeboMotorStack, VescReconfigurePreservesAccumulatedPositionAndDiscardsMotion)
{
    FakeGazeboDrives drives;
    drives.setState(5.25, -3.75, 0.0, 0.0, 56.9, 0);

    YAML::Node cfg = gazeboMotorYaml(drives.stateEndpoint(), drives.commandEndpoint(), 300);
    cfg["vesc"]["pole_pairs"]              = 10;
    cfg["vesc"]["max_erpm"]                = 84000;
    cfg["vesc"]["min_erpm"]                = 900;
    cfg["vesc"]["stale_ms"]                = 50;
    cfg["gazebo"]["max_wheel_speed_rad_s"] = 40.0;

    auto stack = gz::buildGazeboMotorStack("vesc_can", cfg, 14.6394, false, false);
    ASSERT_TRUE(stack && stack->connect() && stack->left->on_configure() && stack->right->on_configure());
    ASSERT_TRUE(stack->left->on_activate() && stack->right->on_activate());

    ::motor::JointState left{};
    ::motor::JointState right{};
    ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
    EXPECT_DOUBLE_EQ(left.position_rad, 0.0);
    EXPECT_DOUBLE_EQ(right.position_rad, 0.0);

    const double per_rad = 60.0 * 14.6394 / (2.0 * M_PI);
    auto         deltaRad = [per_rad](double from, double to) {
        return static_cast<double>(std::llround(to * per_rad) - std::llround(from * per_rad)) / per_rad;
    };

    drives.setState(5.50, -4.05, 0.0, 0.0, 57.1, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return stack->left->read_bus_voltage(v) && std::fabs(v - 57.1) < 1e-6;
    }));
    ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
    const double exp_l1 = deltaRad(5.25, 5.50);
    const double exp_r1 = deltaRad(-3.75, -4.05);
    ASSERT_GT(std::fabs(exp_l1), 0.1);
    ASSERT_GT(std::fabs(exp_r1), 0.1);
    EXPECT_NEAR(left.position_rad, exp_l1, 1e-9);
    EXPECT_NEAR(right.position_rad, exp_r1, 1e-9);

    ASSERT_TRUE(stack->left->on_deactivate() && stack->right->on_deactivate());

    // Motion before post-configure read is discarded while accumulated wheel angle is preserved.
    drives.setState(9.50, -8.25, 0.0, 0.0, 57.3, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return stack->left->read_bus_voltage(v) && std::fabs(v - 57.3) < 1e-6;
    }));
    ASSERT_TRUE(stack->left->on_configure() && stack->right->on_configure());
    ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
    EXPECT_NEAR(left.position_rad, exp_l1, 1e-9);
    EXPECT_NEAR(right.position_rad, exp_r1, 1e-9);

    drives.setState(9.70, -8.50, 0.0, 0.0, 56.9, 0);
    ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
        double v = 0.0;
        return stack->left->read_bus_voltage(v) && std::fabs(v - 56.9) < 1e-6;
    }));
    ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
    EXPECT_NEAR(left.position_rad, exp_l1 + deltaRad(9.50, 9.70), 1e-9);
    EXPECT_NEAR(right.position_rad, exp_r1 + deltaRad(-8.25, -8.50), 1e-9);
}

TEST(GazeboMotorStack, ShutdownDisablesAndPreservesAccumulatedPosition)
{
    struct VendorCase
    {
        std::string motor_type;
        std::string vendor_yaml;
        double      gear_ratio;
        double      counts_per_motor_rev;
    };

    const std::vector<VendorCase> cases = {
        {"zlac_can", "zlac:\n  counts_per_motor_rev: 4096\n  cmd_units_per_motor_rev: 60\n  max_cmd_vel: 480\n",
         1.3355, 4096.0},
        {"moons_can", "moons:\n  counts_per_motor_rev: 10000\n  cmd_units_per_motor_rev: 10000\n", 9.9609, 10000.0},
        {"leadshine", "leadshine:\n  counts_per_motor_rev: 131072\n  cmd_units_per_motor_rev: 10000\n", 18.8569,
         131072.0},
        {"vesc_can", "vesc:\n  pole_pairs: 10\n  max_erpm: 84000\n  min_erpm: 900\n", 14.6394, 60.0},
    };

    for (const VendorCase &vc : cases)
    {
        SCOPED_TRACE(vc.motor_type);
        FakeGazeboDrives drives;
        drives.setState(2.0, -1.5, 0.0, 0.0, 48.0, 0);

        YAML::Node cfg                         = YAML::Load(vc.vendor_yaml);
        cfg["gazebo"]["state_endpoint"]        = drives.stateEndpoint();
        cfg["gazebo"]["command_endpoint"]      = drives.commandEndpoint();
        cfg["gazebo"]["watchdog_ms"]           = 400;
        cfg["gazebo"]["max_wheel_speed_rad_s"] = 25.0;

        auto stack = gz::buildGazeboMotorStack(vc.motor_type, cfg, vc.gear_ratio, false, false);
        ASSERT_TRUE(stack && stack->connect() && stack->left->on_configure() && stack->right->on_configure());
        ASSERT_TRUE(stack->left->on_activate() && stack->right->on_activate());

        ::motor::JointState left{};
        ::motor::JointState right{};
        ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
        EXPECT_DOUBLE_EQ(left.position_rad, 0.0);
        EXPECT_DOUBLE_EQ(right.position_rad, 0.0);

        drives.setState(2.35, -1.90, 0.0, 0.0, 48.5, 0);
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
            double v = 0.0;
            return stack->left->read_bus_voltage(v) && std::fabs(v - 48.5) < 1e-6;
        }));
        ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
        const double per_rad = vc.counts_per_motor_rev * vc.gear_ratio / (2.0 * M_PI);
        const double exp_l =
            static_cast<double>(std::llround(2.35 * per_rad) - std::llround(2.0 * per_rad)) / per_rad;
        const double exp_r =
            static_cast<double>(std::llround(-1.90 * per_rad) - std::llround(-1.5 * per_rad)) / per_rad;
        ASSERT_GT(std::fabs(exp_l), 0.1);
        ASSERT_GT(std::fabs(exp_r), 0.1);
        EXPECT_NEAR(left.position_rad, exp_l, 1e-9);
        EXPECT_NEAR(right.position_rad, exp_r, 1e-9);

        const std::size_t before_shutdown = drives.commandCount();
        ASSERT_TRUE(stack->left->on_shutdown());
        ASSERT_TRUE(stack->right->on_shutdown());
        EXPECT_EQ(stack->left->state(), ::motor::Lifecycle::FINALIZED);
        EXPECT_EQ(stack->right->state(), ::motor::Lifecycle::FINALIZED);
        ASSERT_TRUE(ts::waitFor(ts::WaitBudget::DeviceState, [&] {
            const auto cmds = drives.commands();
            return cmds.size() > before_shutdown && !cmds.back().enable;
        }));

        ASSERT_TRUE(stack->left->read(left) && stack->right->read(right));
        EXPECT_NEAR(left.position_rad, exp_l, 1e-9);
        EXPECT_NEAR(right.position_rad, exp_r, 1e-9);
    }
}

}  // namespace
