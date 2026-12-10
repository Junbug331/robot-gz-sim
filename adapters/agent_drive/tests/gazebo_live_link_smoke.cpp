// Live hardware-mode link smoke against the isolated --network=none Gazebo simulator
// through the host loopback UDS relay (127.0.0.1:26550..26570).
// Exercises all four real agent_drive C++ hardware-mode client paths:
//   1. lidar::makeLidarDriver("gazebo") -> live swept ScanData on 127.0.0.1:26560
//   2. sensors::makeConfiguredImuSource(main.yaml) -> live IMU samples on 127.0.0.1:26570
//   3. motor_backend::selectMotorBackend(motor.yaml) -> live wheel cmd/state on 127.0.0.1:26550..26551
//   4. Optional real STL27LDriver + Wt901ImuSource reading PTY symlinks served by gazebo_serial_bridge

#include "LidarFactory.h"
#include "imu_driver/ImuSourceFactory.h"
#include "imu_driver/wt901/Wt901ImuSource.h"
#include "motor_backend/MotorBackend.h"
#include "stl27l_driver.h"
#include "test_support/wait_budget.h"

#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <mutex>
#include <string>
#include <vector>

namespace ts = agent_drive::test_support;
namespace mb = agent_drive::motor_backend;

namespace
{

constexpr std::size_t kMinSweepPoints = 360;  // >= 50% of 720-beam 360 deg revolution (FIDELITY.md B-L4)

bool checkDirectLidar(const YAML::Node &main_cfg)
{
    const YAML::Node       l0 = main_cfg["lidar"]["lidar_0"];
    lidar::LidarDriverSpec spec;
    spec.type        = l0["type"].as<std::string>("gazebo");
    spec.ip          = l0["lidar_ip"] ? l0["lidar_ip"].as<std::string>() : l0["ip"].as<std::string>("127.0.0.1");
    spec.port        = l0["lidar_port"] ? l0["lidar_port"].as<int>() : l0["port"].as<int>(26560);
    spec.id          = "lidar0";
    spec.upside_down = l0["upside_down"].as<bool>(false);
    spec.reconnect   = true;

    std::mutex                   mtx;
    std::vector<lidar::ScanData> scans;
    auto                         driver = lidar::makeLidarDriver(spec);
    if (!driver || !driver->connect())
    {
        spdlog::error("[GazeboLiveSmoke] LidarFactory('gazebo') connect failed");
        return false;
    }
    if (!driver->startScanning([&](lidar::ScanData s) {
            std::lock_guard<std::mutex> lock(mtx);
            scans.push_back(std::move(s));
        }))
    {
        spdlog::error("[GazeboLiveSmoke] LidarFactory('gazebo') startScanning failed");
        driver->disconnect();
        return false;
    }

    const bool got = ts::waitFor(ts::WaitBudget::LinkUp, [&] {
        std::lock_guard<std::mutex> lock(mtx);
        return scans.size() >= 3;
    });
    driver->stopScanning();
    driver->disconnect();
    if (!got)
    {
        spdlog::error("[GazeboLiveSmoke] timed out waiting for 3 live GazeboLidarDriver scans");
        return false;
    }

    const auto &s     = scans.back();
    int         valid = 0;
    for (float r : s.ranges_m)
    {
        if (r > 0.2f && r < 25.0f) ++valid;
    }
    const int64_t span_us = s.receive_latest_us - s.receive_earliest_us;
    const bool    pass    = s.num_points >= kMinSweepPoints && valid >= 100 && span_us > 0;
    spdlog::info("[GazeboLiveSmoke] DirectLidar {} scans={} num_points={} valid_beams={} span_us={}",
                 pass ? "PASS" : "FAIL", scans.size(), s.num_points, valid, span_us);
    return pass;
}

bool checkDirectImu(const YAML::Node &main_cfg)
{
    std::mutex                        mtx;
    std::vector<rovi::imu::ImuSample> samples;
    auto configured = agent_drive::sensors::makeConfiguredImuSource(main_cfg);
    if (!configured.source)
    {
        spdlog::error("[GazeboLiveSmoke] makeConfiguredImuSource(gazebo) returned null");
        return false;
    }
    const bool ok = configured.source->startAndWaitForData(
        [&](const rovi::imu::ImuSample &s) {
            std::lock_guard<std::mutex> lock(mtx);
            samples.push_back(s);
        },
        ts::ceilingFor(ts::WaitBudget::LinkUp).ceiling,
        [&] {
            std::lock_guard<std::mutex> lock(mtx);
            return samples.size() >= 10;
        });
    configured.source.reset();
    if (!ok)
    {
        spdlog::error("[GazeboLiveSmoke] timed out waiting for 10 live GazeboImuSource samples");
        return false;
    }
    double sum_az = 0.0;
    for (const auto &s : samples) sum_az += s.az;
    const double mean_az   = sum_az / static_cast<double>(samples.size());
    const bool   invert_z  = main_cfg["imu_yaw_gyro_invert"] && main_cfg["imu_yaw_gyro_invert"].as<bool>(false);
    const double target_az = invert_z ? -9.81 : 9.81;
    const bool   pass      = std::fabs(mean_az - target_az) < 1.5;
    spdlog::info("[GazeboLiveSmoke] DirectImu {} samples={} mean_az={:.3f} target_az={:.2f}",
                 pass ? "PASS" : "FAIL", samples.size(), mean_az, target_az);
    return pass;
}

bool checkDirectMotor(const YAML::Node &main_cfg, const YAML::Node &motor_cfg)
{
    const std::string motor_type = main_cfg["motor_type"] ? main_cfg["motor_type"].as<std::string>() : "zlac_can";
    const double      gear_ratio = main_cfg["gear_ratio"] ? main_cfg["gear_ratio"].as<double>() : 1.0;
    const mb::MotorBackend backend = mb::selectMotorBackend(motor_type, motor_cfg);
    if (!backend.build_stack || backend.uses_can_bus)
    {
        spdlog::error("[GazeboLiveSmoke] selectMotorBackend did not select gazebo backend");
        return false;
    }
    auto stack = backend.build_stack(motor_type, motor_cfg, gear_ratio, false, false);
    if (!stack || !stack->left || !stack->right || !stack->connect())
    {
        spdlog::error("[GazeboLiveSmoke] GazeboMotorStack connect failed");
        return false;
    }
    if (!stack->left->on_configure() || !stack->right->on_configure() || !stack->left->on_activate() ||
        !stack->right->on_activate())
    {
        spdlog::error("[GazeboLiveSmoke] GazeboMotorStack configure/activate failed");
        return false;
    }

    ::motor::JointState left0{};
    ::motor::JointState right0{};
    const bool          got_state = ts::waitFor(ts::WaitBudget::LinkUp, [&] {
        return stack->left->read(left0) && stack->right->read(right0);
    });
    if (!got_state)
    {
        spdlog::error("[GazeboLiveSmoke] timed out waiting for live GZ_WHEEL_STATE");
        return false;
    }

    ::motor::JointState left_now{};
    ::motor::JointState right_now{};
    const bool          moved = ts::waitFor(ts::WaitBudget::LinkUp, [&] {
        stack->left->write_velocity(4.0);
        stack->right->write_velocity(4.0);
        return stack->left->read(left_now) && stack->right->read(right_now) &&
               std::fabs(left_now.position_rad - left0.position_rad) > 0.05 &&
               std::fabs(left_now.velocity_rad_s) > 0.5;
    });
    stack->left->write_velocity(0.0);
    stack->right->write_velocity(0.0);
    stack->left->on_deactivate();
    stack->right->on_deactivate();
    stack->left->on_shutdown();
    stack->right->on_shutdown();

    const double delta_rad = std::fabs(left_now.position_rad - left0.position_rad);
    spdlog::info("[GazeboLiveSmoke] DirectMotor {} got_state={} moved={} delta_pos_rad={:.4f} vel_rad_s={:.3f}",
                 moved ? "PASS" : "FAIL", got_state, moved, delta_rad, left_now.velocity_rad_s);
    return got_state && moved;
}

bool checkRealSerialPtyDrivers(const std::string &stl27l_pty, const std::string &wt901_pty)
{
    if (!stl27l_pty.empty())
    {
        std::mutex                   mtx;
        std::vector<lidar::ScanData> sweeps;
        STL27LConfig                 cfg;
        cfg.device   = stl27l_pty;
        cfg.baudrate = 921600;
        cfg.id       = "lidar0_pty";
        STL27LDriver driver(cfg);
        if (!driver.connect() || !driver.startScanning([&](lidar::ScanData s) {
                std::lock_guard<std::mutex> lock(mtx);
                sweeps.push_back(std::move(s));
            }))
        {
            spdlog::error("[GazeboLiveSmoke] real STL27LDriver failed to start on {}", stl27l_pty);
            return false;
        }
        const bool got = ts::waitFor(ts::WaitBudget::LinkUp, [&] {
            std::lock_guard<std::mutex> lock(mtx);
            return sweeps.size() >= 2;
        });
        driver.stopScanning();
        driver.disconnect();
        if (!got)
        {
            spdlog::error("[GazeboLiveSmoke] real STL27LDriver timed out on {}", stl27l_pty);
            return false;
        }
        const bool pass = sweeps.back().num_points >= kMinSweepPoints;
        spdlog::info("[GazeboLiveSmoke] RealStl27lPty {} sweeps={} num_points={}",
                     pass ? "PASS" : "FAIL", sweeps.size(), sweeps.back().num_points);
        if (!pass) return false;
    }

    if (!wt901_pty.empty())
    {
        std::mutex                        mtx;
        std::vector<rovi::imu::ImuSample> samples;
        agent_drive::sensors::Wt901Config cfg;
        cfg.port     = wt901_pty;
        cfg.baudrate = 115200;
        {
            agent_drive::sensors::Wt901ImuSource src(cfg);
            const bool                           ok = src.startAndWaitForData(
                [&](const rovi::imu::ImuSample &s) {
                    std::lock_guard<std::mutex> lock(mtx);
                    samples.push_back(s);
                },
                ts::ceilingFor(ts::WaitBudget::LinkUp).ceiling,
                [&] {
                    std::lock_guard<std::mutex> lock(mtx);
                    return samples.size() >= 10;
                });
            if (!ok)
            {
                spdlog::error("[GazeboLiveSmoke] real Wt901ImuSource timed out on {}", wt901_pty);
                return false;
            }
        }
        double sum_az = 0.0;
        for (const auto &s : samples) sum_az += s.az;
        const double mean_az = sum_az / static_cast<double>(samples.size());
        const bool   pass    = std::fabs(mean_az - 9.81) < 1.5;
        spdlog::info("[GazeboLiveSmoke] RealWt901Pty {} samples={} mean_az={:.3f}",
                     pass ? "PASS" : "FAIL", samples.size(), mean_az);
        if (!pass) return false;
    }
    return true;
}

}  // namespace

int main(int argc, char **argv)
{
    std::string config_dir;
    std::string stl27l_pty;
    std::string wt901_pty;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--config-dir" && i + 1 < argc)
            config_dir = argv[++i];
        else if (arg == "--stl27l-pty" && i + 1 < argc)
            stl27l_pty = argv[++i];
        else if (arg == "--wt901-pty" && i + 1 < argc)
            wt901_pty = argv[++i];
        else
        {
            spdlog::error("[GazeboLiveSmoke] unknown argument '{}'", arg);
            return 2;
        }
    }
    if (config_dir.empty())
    {
        spdlog::error("[GazeboLiveSmoke] --config-dir <sim/robot-gz-sim/adapters/agent_drive/config/gazebo_generic> is required");
        return 2;
    }

    const YAML::Node main_cfg  = YAML::LoadFile(config_dir + "/main.yaml");
    const YAML::Node motor_cfg = YAML::LoadFile(config_dir + "/motor.yaml");

    const bool ok_lidar  = checkDirectLidar(main_cfg);
    const bool ok_imu    = checkDirectImu(main_cfg);
    const bool ok_motor  = checkDirectMotor(main_cfg, motor_cfg);
    const bool ok_serial = checkRealSerialPtyDrivers(stl27l_pty, wt901_pty);

    const bool all_ok = ok_lidar && ok_imu && ok_motor && ok_serial;
    spdlog::info("[GazeboLiveSmoke] VERDICT: {} (lidar={} imu={} motor={} serial_pty={})",
                 all_ok ? "PASS" : "FAIL", ok_lidar, ok_imu, ok_motor, ok_serial);
    return all_ok ? 0 : 1;
}
