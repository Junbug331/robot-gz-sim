// Exposes Gazebo Sim GZS1 streams on PTY symlinks speaking STL-27L and WT901 wire protocols.
// Usage: gazebo_serial_bridge --link-root <dir/> --device <stl27l|wt901>,<tcp://...>,<link path> [--device ...]

#include "gazebo_sim/GazeboSerialDeviceBridge.h"
#include "gazebo_sim/GazeboSerialPtyEndpoint.h"

#include <spdlog/fmt/fmt.h>
#include <spdlog/spdlog.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace
{

std::atomic<bool> g_stop{false};

void requestStop(int) { g_stop.store(true); }

constexpr std::chrono::milliseconds kServicePeriod{50};

}  // namespace

int main(int argc, char **argv)
{
    using agent_drive::gazebo_sim::GazeboSerialDeviceBridge;
    using agent_drive::gazebo_sim::GazeboSerialDeviceSpec;
    using agent_drive::gazebo_sim::GazeboSerialProtocol;
    using agent_drive::gazebo_sim::saySerial;

    std::vector<GazeboSerialDeviceSpec> specs;
    std::string                         link_root;
    for (int i = 1; i < argc; ++i)
    {
        const std::string flag = argv[i];
        std::string       refusal;
        if ((flag != "--device" && flag != "--link-root") || i + 1 >= argc)
        {
            saySerial(GazeboSerialProtocol::Stl27l, spdlog::level::err,
                      fmt::format("argument '{}' refused: usage gazebo_serial_bridge --link-root <dir/> --device "
                                  "<stl27l|wt901>,<tcp feed>,<link path> [--device ...]",
                                  flag));
            return 2;
        }
        const std::string text = argv[++i];
        if (flag == "--link-root")
        {
            link_root = text;
            continue;
        }
        const auto spec = agent_drive::gazebo_sim::parseSerialDeviceSpec(text, refusal);
        if (!spec)
        {
            saySerial(text.rfind("wt901", 0) == 0 ? GazeboSerialProtocol::Wt901 : GazeboSerialProtocol::Stl27l,
                      spdlog::level::err, refusal);
            return 2;
        }
        specs.push_back(*spec);
    }
    if (specs.empty())
    {
        saySerial(GazeboSerialProtocol::Stl27l, spdlog::level::err, "no --device given: nothing to simulate");
        return 2;
    }
    const std::string root_refusal = agent_drive::gazebo_sim::linkRootRefusal(link_root);
    if (!root_refusal.empty())
    {
        saySerial(specs.front().protocol, spdlog::level::err, "--link-root refused: " + root_refusal);
        return 2;
    }

    std::vector<std::unique_ptr<GazeboSerialDeviceBridge>> devices;
    for (auto &spec : specs)
    {
        spec.link_root = link_root;
        devices.push_back(std::make_unique<GazeboSerialDeviceBridge>(spec));
    }

    std::signal(SIGTERM, requestStop);
    std::signal(SIGINT, requestStop);
    std::signal(SIGHUP, requestStop);
    std::signal(SIGPIPE, SIG_IGN);

    std::string summary;
    for (const auto &device : devices)
    {
        std::string reason;
        if (!device->start(reason))
        {
            device->say(spdlog::level::err, "start refused: " + reason);
            devices.clear();
            return 1;
        }
        summary += (summary.empty() ? "" : ", ") + device->spec().name + " " + device->spec().link_path;
    }
    for (const auto &device : devices)
        device->say(spdlog::level::info, fmt::format("ready: {} device(s): {}", devices.size(), summary));

    while (!g_stop.load())
    {
        std::this_thread::sleep_for(kServicePeriod);
        const auto now = std::chrono::steady_clock::now();
        for (const auto &device : devices)
        {
            device->serviceReader();
            device->logHealthIfDue(now);
        }
    }
    for (const auto &device : devices) device->say(spdlog::level::info, "stop requested: closing");
    devices.clear();
    return 0;
}
