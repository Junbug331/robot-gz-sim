#pragma once

// In-process loopback ZeroMQ PUB / PULL fakes for sim/robot-gz-sim/adapters/agent_drive unit tests.
// Always binds kernel-assigned ephemeral ports (tcp://127.0.0.1:*) to avoid port collisions.

#include "gazebo_sim_link/GazeboSimLinkMessages.h"
#include "test_support/wait_budget.h"

#include <number_parse/number_parse.h>
#include <zmq.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace agent_drive::gazebo_sim::test
{

inline std::string boundEndpoint(zmq::socket_t &socket) { return socket.get(zmq::sockopt::last_endpoint); }

class FakeStatePublisher
{
public:
    explicit FakeStatePublisher() : socket_(context_, zmq::socket_type::pub)
    {
        socket_.set(zmq::sockopt::linger, 0);
        socket_.bind("tcp://127.0.0.1:*");
        endpoint_ = boundEndpoint(socket_);
    }

    const std::string &endpoint() const { return endpoint_; }

    int port() const
    {
        const std::string text   = endpoint_.substr(endpoint_.rfind(':') + 1);
        const auto        parsed = agent_drive::parse::parseNumber<int>(text, {1, 65535});
        if (!parsed.ok()) throw std::runtime_error(parsed.describe("bound port", text));
        return *parsed.value();
    }

    void publish(const std::vector<uint8_t> &frame) { socket_.send(zmq::buffer(frame), zmq::send_flags::none); }

    bool publishUntil(const std::vector<uint8_t> &frame, const std::function<bool()> &seen)
    {
        return test_support::waitFor(test_support::WaitBudget::DeviceState, [&] {
            if (seen()) return true;
            publish(frame);
            return seen();
        });
    }

private:
    zmq::context_t context_{1};
    zmq::socket_t  socket_;
    std::string    endpoint_;
};

class FakeCommandSink
{
public:
    explicit FakeCommandSink() : socket_(context_, zmq::socket_type::pull)
    {
        socket_.set(zmq::sockopt::linger, 0);
        socket_.bind("tcp://127.0.0.1:*");
        endpoint_ = boundEndpoint(socket_);
    }

    const std::string &endpoint() const { return endpoint_; }

    std::optional<std::vector<uint8_t>> receive(std::chrono::milliseconds timeout)
    {
        zmq::pollitem_t item{socket_.handle(), 0, ZMQ_POLLIN, 0};
        if (zmq::poll(&item, 1, timeout) == 0) return std::nullopt;
        zmq::message_t message;
        if (!socket_.recv(message, zmq::recv_flags::dontwait)) return std::nullopt;
        const auto *bytes = message.data<uint8_t>();
        return std::vector<uint8_t>(bytes, bytes + message.size());
    }

private:
    zmq::context_t context_{1};
    zmq::socket_t  socket_;
    std::string    endpoint_;
};

inline int64_t monotonicNowNs(std::chrono::nanoseconds offset = std::chrono::nanoseconds(0))
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               (std::chrono::steady_clock::now() + offset).time_since_epoch())
        .count();
}

}  // namespace agent_drive::gazebo_sim::test
