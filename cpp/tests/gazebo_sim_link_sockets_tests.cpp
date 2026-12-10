// Unit tests for GazeboSimLinkSockets on loopback TCP and per-process IPC endpoints.

#include "gazebo_sim_link/GazeboSimLinkSockets.h"

#include <gtest/gtest.h>
#include <zmq.hpp>
#include <zmq_addon.hpp>

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <initializer_list>
#include <string>
#include <vector>

namespace
{

using gazebo_sim_link::CommandSender;
using gazebo_sim_link::Delivery;
using gazebo_sim_link::FrameSubscriber;
using gazebo_sim_link::SendResult;
using Clock = std::chrono::steady_clock;

constexpr std::chrono::milliseconds kPassTimeout{20};
constexpr std::chrono::milliseconds kConnectDeadline{2000};

class UnboundEndpoint
{
public:
    explicit UnboundEndpoint(const char *name)
        : path_(std::filesystem::temp_directory_path() /
                ("gazebo_sim_link_test_" + std::to_string(::getpid()) + "_" + std::to_string(++count_) + "_" + name)),
          endpoint_("ipc://" + path_.string())
    {
        std::filesystem::remove(path_);
    }
    ~UnboundEndpoint() { std::filesystem::remove(path_); }
    UnboundEndpoint(const UnboundEndpoint &)            = delete;
    UnboundEndpoint &operator=(const UnboundEndpoint &) = delete;

    const std::string &endpoint() const { return endpoint_; }

private:
    static inline int           count_ = 0;
    const std::filesystem::path path_;
    const std::string           endpoint_;
};

std::vector<std::string> onePass(FrameSubscriber &subscriber, Delivery delivery, const std::atomic<bool> &stop)
{
    std::vector<std::string> frames;
    std::string              failure;
    const bool               ok = subscriber.receivePass(
        kPassTimeout, delivery,
        [&frames](const uint8_t *bytes, std::size_t size, Clock::time_point) {
            frames.emplace_back(reinterpret_cast<const char *>(bytes), size);
        },
        stop, failure);
    EXPECT_TRUE(ok) << failure;
    return frames;
}

void queueFrames(zmq::socket_t &publisher, FrameSubscriber &subscriber, std::initializer_list<std::string> frames)
{
    publisher.set(zmq::sockopt::rcvtimeo, static_cast<int>(kConnectDeadline.count()));
    zmq::message_t subscription;
    ASSERT_TRUE(publisher.recv(subscription, zmq::recv_flags::none)) << "no subscription at " << subscriber.endpoint();
    ASSERT_EQ(subscription.to_string(), std::string(1, '\x01')) << "expected subscribe-all";

    const std::atomic<bool> keep_reading{false};
    const auto              connect_deadline = Clock::now() + kConnectDeadline;
    while (!subscriber.peerConnected() && Clock::now() < connect_deadline)
    {
        ASSERT_TRUE(onePass(subscriber, Delivery::EveryFrame, keep_reading).empty());
    }
    ASSERT_TRUE(subscriber.peerConnected()) << subscriber.endpoint();

    std::vector<zmq::const_buffer> parts;
    for (const auto &frame : frames) parts.push_back(zmq::buffer(frame));
    const auto sent = zmq::send_multipart(publisher, parts);
    ASSERT_TRUE(sent.has_value() && *sent == parts.size());

    publisher.set(zmq::sockopt::linger, static_cast<int>(kConnectDeadline.count()));
    publisher.close();
    const std::atomic<bool> stop{true};
    const auto              disconnect_deadline = Clock::now() + kConnectDeadline;
    while (subscriber.peerConnected() && Clock::now() < disconnect_deadline)
    {
        ASSERT_TRUE(onePass(subscriber, Delivery::EveryFrame, stop).empty());
    }
    ASSERT_FALSE(subscriber.peerConnected());
}

TEST(GazeboSimLinkSockets, EveryFrameAndNewestPerPass)
{
    zmq::context_t context;
    {
        zmq::socket_t publisher(context, zmq::socket_type::xpub);
        publisher.bind("tcp://127.0.0.1:*");
        FrameSubscriber subscriber(publisher.get(zmq::sockopt::last_endpoint));
        std::string     reason;
        ASSERT_TRUE(subscriber.open(reason)) << reason;
        ASSERT_NO_FATAL_FAILURE(queueFrames(publisher, subscriber, {"A", "B", "C"}));
        const std::atomic<bool> keep_reading{false};
        EXPECT_EQ(onePass(subscriber, Delivery::EveryFrame, keep_reading), (std::vector<std::string>{"A", "B", "C"}));
    }
    {
        zmq::socket_t publisher(context, zmq::socket_type::xpub);
        publisher.bind("tcp://127.0.0.1:*");
        FrameSubscriber subscriber(publisher.get(zmq::sockopt::last_endpoint));
        std::string     reason;
        ASSERT_TRUE(subscriber.open(reason)) << reason;
        ASSERT_NO_FATAL_FAILURE(queueFrames(publisher, subscriber, {"A", "B", "C"}));
        const std::atomic<bool> keep_reading{false};
        EXPECT_EQ(onePass(subscriber, Delivery::NewestPerPass, keep_reading), (std::vector<std::string>{"C"}));
    }
}

TEST(GazeboSimLinkSockets, CommandSenderQueuesOnlyWhenConnected)
{
    zmq::context_t        context;
    const UnboundEndpoint unbound("sender");
    const std::string    &endpoint = unbound.endpoint();
    CommandSender         sender(endpoint);
    std::string           reason;
    ASSERT_TRUE(sender.open(reason)) << reason;
    EXPECT_FALSE(sender.waitConnected(std::chrono::milliseconds(100)));
    EXPECT_EQ(sender.send({1, 2, 3}), SendResult::NotDelivered) << sender.lastError();

    zmq::socket_t receiver(context, zmq::socket_type::pull);
    receiver.bind(endpoint);
    ASSERT_TRUE(sender.waitConnected(kConnectDeadline)) << "no connection to " << endpoint;
    ASSERT_EQ(sender.send({4, 5, 6}), SendResult::Sent) << sender.lastError();
    zmq::message_t message;
    receiver.set(zmq::sockopt::rcvtimeo, static_cast<int>(kConnectDeadline.count()));
    ASSERT_TRUE(receiver.recv(message, zmq::recv_flags::none));
    EXPECT_EQ(std::vector<uint8_t>(message.data<uint8_t>(), message.data<uint8_t>() + message.size()),
              (std::vector<uint8_t>{4, 5, 6}));
}

TEST(GazeboSimLinkSockets, MonotonicClockRoundTrip)
{
    const int64_t ns = 987654321000LL;
    EXPECT_EQ(gazebo_sim_link::monotonicNsFromSteady(gazebo_sim_link::steadyFromMonotonicNs(ns)), ns);
}

}  // namespace
