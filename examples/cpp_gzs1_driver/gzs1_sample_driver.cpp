// Standalone ROS-free, Gazebo-free C++17 sample consumer linking only gazebo_sim_link_client.
// Drives wheels forward over GZ_WHEEL_CMD (26551), verifies live GZ_WHEEL_STATE (26550),
// GZ_LIDAR_SCAN (26560), and GZ_IMU_SAMPLE (26570), then issues a clean zero-velocity brake.

#include "gazebo_sim_link/GazeboSimLinkMessages.h"
#include "gazebo_sim_link/GazeboSimLinkSockets.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <locale>
#include <sstream>
#include <string>
#include <thread>

namespace
{

bool parseFiniteDouble(const char *raw, double &out)
{
    if (!raw || raw[0] == '\0') return false;
    std::istringstream iss(raw);
    iss.imbue(std::locale::classic());
    double v = 0.0;
    if (!(iss >> v) || !iss.eof() || !std::isfinite(v)) return false;
    out = v;
    return true;
}

struct SampleOptions
{
    std::string host        = "127.0.0.1";
    double      timeout_s   = 15.0;
    double      drive_rad_s = 4.0;
    double      drive_s     = 1.2;
    bool        show_help   = false;
};

void printUsage(std::ostream &os, const char *prog)
{
    os << "Usage: " << (prog ? prog : "gzs1_sample_driver")
       << " [--host 127.0.0.1] [--timeout-s 15.0] [--drive-rad-s 4.0] [--drive-s 1.2]\n"
       << "Standalone ROS-free C++17 GZS1 sample consumer driving wheels on ports 26550/26551/26560/26570.\n";
}

bool parseArgs(int argc, char **argv, SampleOptions &opt)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help")
        {
            opt.show_help = true;
            return true;
        }
        auto needVal = [&](const char *flag) -> const char * {
            if (i + 1 >= argc)
            {
                std::cerr << "missing value for " << flag << "\n";
                return nullptr;
            }
            return argv[++i];
        };
        if (arg == "--host")
        {
            const char *v = needVal("--host");
            if (!v) return false;
            opt.host = v;
        }
        else if (arg == "--timeout-s")
        {
            const char *v = needVal("--timeout-s");
            if (!v || !parseFiniteDouble(v, opt.timeout_s)) return false;
        }
        else if (arg == "--drive-rad-s")
        {
            const char *v = needVal("--drive-rad-s");
            if (!v || !parseFiniteDouble(v, opt.drive_rad_s)) return false;
        }
        else if (arg == "--drive-s")
        {
            const char *v = needVal("--drive-s");
            if (!v || !parseFiniteDouble(v, opt.drive_s)) return false;
        }
        else
        {
            std::cerr << "unknown argument: " << arg << "\n";
            return false;
        }
    }
    return opt.timeout_s > 0.0 && opt.drive_s > 0.0 && !opt.host.empty();
}

}  // namespace

int main(int argc, char **argv)
{
    SampleOptions opt;
    if (!parseArgs(argc, argv, opt))
    {
        printUsage(std::cerr, argc > 0 ? argv[0] : nullptr);
        return 2;
    }
    if (opt.show_help)
    {
        printUsage(std::cout, argc > 0 ? argv[0] : nullptr);
        return 0;
    }

    const auto ep = [&](int port) { return "tcp://" + opt.host + ":" + std::to_string(port); };
    gazebo_sim_link::FrameSubscriber wheel_sub(ep(26550));
    gazebo_sim_link::CommandSender   wheel_cmd(ep(26551));
    gazebo_sim_link::FrameSubscriber lidar_sub(ep(26560));
    gazebo_sim_link::FrameSubscriber imu_sub(ep(26570));

    std::string reason;
    if (!wheel_sub.open(reason) || !wheel_cmd.open(reason) || !lidar_sub.open(reason) || !imu_sub.open(reason))
    {
        std::cerr << "socket open failed: " << reason << "\n";
        return 1;
    }

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<int64_t>(opt.timeout_s * 1000.0));
    const std::atomic<bool> stop{false};

    uint64_t wheel_frames = 0;
    uint64_t lidar_frames = 0;
    uint64_t imu_frames   = 0;
    std::size_t last_beams = 0;
    double   first_left_rad  = 0.0;
    double   first_right_rad = 0.0;
    double   last_left_rad   = 0.0;
    double   last_right_rad  = 0.0;
    double   last_left_vel   = 0.0;
    double   last_right_vel  = 0.0;

    auto poll_once = [&]() {
        std::string fail;
        wheel_sub.receivePass(
            std::chrono::milliseconds(10), gazebo_sim_link::Delivery::NewestPerPass,
            [&](const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point) {
                std::string why;
                const auto  dec = gazebo_sim_link::decodeWheelState(bytes, size, why);
                if (!dec) return;
                if (wheel_frames == 0)
                {
                    first_left_rad  = dec->payload.left_pos_rad;
                    first_right_rad = dec->payload.right_pos_rad;
                }
                last_left_rad  = dec->payload.left_pos_rad;
                last_right_rad = dec->payload.right_pos_rad;
                last_left_vel  = dec->payload.left_vel_rad_s;
                last_right_vel = dec->payload.right_vel_rad_s;
                ++wheel_frames;
            },
            stop, fail);
        lidar_sub.receivePass(
            std::chrono::milliseconds(5), gazebo_sim_link::Delivery::NewestPerPass,
            [&](const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point) {
                std::string why;
                const auto  dec = gazebo_sim_link::decodeLidarScan(bytes, size, why);
                if (!dec) return;
                last_beams = dec->payload.ranges_m.size();
                ++lidar_frames;
            },
            stop, fail);
        imu_sub.receivePass(
            std::chrono::milliseconds(5), gazebo_sim_link::Delivery::NewestPerPass,
            [&](const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point) {
                std::string why;
                const auto  dec = gazebo_sim_link::decodeImuSample(bytes, size, why);
                if (!dec) return;
                ++imu_frames;
            },
            stop, fail);
    };

    if (!wheel_cmd.waitConnected(std::chrono::milliseconds(static_cast<int64_t>(opt.timeout_s * 500.0))))
    {
        std::cerr << "timed out waiting for GZ_WHEEL_CMD peer on " << ep(26551) << "\n";
        return 1;
    }

    while (std::chrono::steady_clock::now() < deadline &&
           (wheel_frames == 0 || lidar_frames == 0 || imu_frames == 0))
    {
        poll_once();
    }
    if (wheel_frames == 0 || lidar_frames == 0 || imu_frames == 0)
    {
        std::cerr << "missing initial streams: wheel=" << wheel_frames << " lidar=" << lidar_frames
                  << " imu=" << imu_frames << "\n";
        return 1;
    }

    uint32_t seq = 0;
    auto send_wheel = [&](double vel_rad_s) {
        gazebo_sim_link::WheelCmdMsg cmd;
        cmd.enable          = true;
        cmd.left_vel_rad_s  = vel_rad_s;
        cmd.right_vel_rad_s = vel_rad_s;
        cmd.watchdog_ms     = 400u;
        const int64_t now_ns = gazebo_sim_link::monotonicNsFromSteady(std::chrono::steady_clock::now());
        wheel_cmd.send(gazebo_sim_link::encodeFrame({0u, ++seq, now_ns}, cmd));
    };

    const double start_l = last_left_rad;
    const double start_r = last_right_rad;
    const auto drive_end = std::chrono::steady_clock::now() +
                           std::chrono::milliseconds(static_cast<int64_t>(opt.drive_s * 1000.0));
    while (std::chrono::steady_clock::now() < drive_end)
    {
        send_wheel(opt.drive_rad_s);
        poll_once();
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    const double delta_rad = 0.5 * ((last_left_rad - start_l) + (last_right_rad - start_r));

    // Issue clean zero-velocity brake frames before exiting.
    const auto brake_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
    while (std::chrono::steady_clock::now() < brake_end)
    {
        send_wheel(0.0);
        poll_once();
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    std::cout << "GZS1_SAMPLE_DRIVER wheel_frames=" << wheel_frames << " lidar_frames=" << lidar_frames
              << " beams=" << last_beams << " imu_frames=" << imu_frames
              << " start_l=" << first_left_rad << " start_r=" << first_right_rad
              << " delta_rad=" << delta_rad << " final_lv=" << last_left_vel
              << " final_rv=" << last_right_vel << "\n";

    if (delta_rad <= 0.25 || last_beams == 0 || std::abs(last_left_vel) > 0.5 || std::abs(last_right_vel) > 0.5)
    {
        std::cerr << "GZS1_SAMPLE_DRIVER=FAIL\n";
        return 1;
    }
    std::cout << "GZS1_SAMPLE_DRIVER=PASS\n";
    return 0;
}
