#pragma once

// Background receive loop over a gazebo_sim_link::FrameSubscriber with ThreadSignalStack installed.

#include "gazebo_sim_link/GazeboSimLinkSockets.h"

#include <atomic>
#include <chrono>
#include <functional>
#include <string>
#include <thread>

namespace agent_drive::gazebo_sim
{

class GazeboSimLinkReceiver
{
public:
    using FrameHandler   = gazebo_sim_link::FrameSubscriber::FrameHandler;
    using FailureHandler = std::function<void(const std::string &)>;

    static constexpr std::chrono::milliseconds kPollPeriod{50};

    explicit GazeboSimLinkReceiver(std::string endpoint);
    ~GazeboSimLinkReceiver();
    GazeboSimLinkReceiver(const GazeboSimLinkReceiver &)            = delete;
    GazeboSimLinkReceiver &operator=(const GazeboSimLinkReceiver &) = delete;

    bool open(std::string &reason);
    bool start(FrameHandler on_frame, gazebo_sim_link::Delivery delivery, FailureHandler on_failure);
    void stop();
    void close();

    bool               isOpen() const { return subscriber_.isOpen(); }
    bool               isRunning() const { return running_.load(); }
    bool               peerConnected() const { return subscriber_.peerConnected(); }
    const std::string &endpoint() const { return subscriber_.endpoint(); }

private:
    void run(const FrameHandler &on_frame, gazebo_sim_link::Delivery delivery, const FailureHandler &on_failure);

    gazebo_sim_link::FrameSubscriber subscriber_;
    std::atomic<bool>                stop_requested_{false};
    std::atomic<bool>                running_{false};
    std::thread                      thread_;
};

}  // namespace agent_drive::gazebo_sim
