#include "gazebo_sim/GazeboSimLinkReceiver.h"

#include <thread_signal_stack/thread_signal_stack.h>

#include <utility>

namespace agent_drive::gazebo_sim
{

GazeboSimLinkReceiver::GazeboSimLinkReceiver(std::string endpoint) : subscriber_(std::move(endpoint)) {}

GazeboSimLinkReceiver::~GazeboSimLinkReceiver() { close(); }

bool GazeboSimLinkReceiver::open(std::string &reason) { return subscriber_.open(reason); }

bool GazeboSimLinkReceiver::start(FrameHandler on_frame, gazebo_sim_link::Delivery delivery, FailureHandler on_failure)
{
    if (!subscriber_.isOpen() || thread_.joinable()) return false;
    stop_requested_.store(false);
    running_.store(true);
    thread_ = std::thread([this, on_frame = std::move(on_frame), delivery, on_failure = std::move(on_failure)] {
        const agent_drive::ThreadSignalStack signal_stack;
        run(on_frame, delivery, on_failure);
        running_.store(false);
    });
    return true;
}

void GazeboSimLinkReceiver::stop()
{
    stop_requested_.store(true);
    if (thread_.joinable()) thread_.join();
}

void GazeboSimLinkReceiver::close()
{
    stop();
    subscriber_.close();
}

void GazeboSimLinkReceiver::run(const FrameHandler &on_frame, gazebo_sim_link::Delivery delivery,
                                const FailureHandler &on_failure)
{
    std::string failure;
    while (!stop_requested_.load())
    {
        if (subscriber_.receivePass(kPollPeriod, delivery, on_frame, stop_requested_, failure)) continue;
        if (on_failure) on_failure(failure);
        return;
    }
}

}  // namespace agent_drive::gazebo_sim
