#pragma once

// Ringbuffer tap on the default spdlog logger for sim/robot-gz-sim/adapters/agent_drive tests.

#include "test_support/record_capture.h"

#include <spdlog/sinks/ringbuffer_sink.h>
#include <spdlog/spdlog.h>

#include <memory>
#include <string>

namespace agent_drive::gazebo_sim::test
{

class LogCapture
{
public:
    LogCapture() { agent_drive::test_support::tapDefaultLogger(sink_); }
    ~LogCapture() { agent_drive::test_support::untapDefaultLogger(sink_); }
    LogCapture(const LogCapture &)            = delete;
    LogCapture &operator=(const LogCapture &) = delete;

    std::string text() const
    {
        std::string joined;
        for (const std::string &line : sink_->last_formatted()) joined += line;
        return joined;
    }

private:
    std::shared_ptr<spdlog::sinks::ringbuffer_sink_mt> sink_ =
        std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(2000);
};

}  // namespace agent_drive::gazebo_sim::test
