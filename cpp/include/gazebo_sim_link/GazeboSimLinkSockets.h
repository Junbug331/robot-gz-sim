#pragma once

// ZeroMQ client sockets for the GZS1 sim link. The simulator binds every endpoint and the client
// connects, so either process may start first and ZeroMQ reconnects after a simulator restart.
// These classes own no threads and emit no logs; callers drive receivePass() and log failures.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace gazebo_sim_link
{

/// Rate-limits repeated refusal logs: logs the first occurrence, then every 1000th.
class RefusalCount
{
public:
    bool     note();
    uint64_t total() const { return total_.load(std::memory_order_relaxed); }

private:
    std::atomic<uint64_t> total_{0};
};

enum class Delivery
{
    EveryFrame,     ///< deliver every queued frame in arrival order (sample streams)
    NewestPerPass,  ///< drop older queued frames unread, deliver newest only (scan/state streams)
};

/// Non-owning SUB socket polled pass by pass by its caller.
class FrameSubscriber
{
public:
    using FrameHandler =
        std::function<void(const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival)>;

    static constexpr int kMaxFramesPerPass = 1000;

    /// The receive side of the socket; the defaults are every sample and state stream's.
    struct Options
    {
        int          receive_queue_frames = 1000;  ///< ZMQ_RCVHWM
        std::int64_t max_message_bytes    = -1;    ///< ZMQ_MAXMSGSIZE: a larger message drops the connection; -1: none
        bool         conflate             = false; ///< ZMQ_CONFLATE: keep only the newest message, drop the rest unread
    };

    explicit FrameSubscriber(std::string endpoint);
    FrameSubscriber(std::string endpoint, Options options);
    ~FrameSubscriber();
    FrameSubscriber(const FrameSubscriber &)            = delete;
    FrameSubscriber &operator=(const FrameSubscriber &) = delete;

    bool open(std::string &reason);
    bool receivePass(std::chrono::milliseconds timeout, Delivery delivery, const FrameHandler &on_frame,
                     const std::atomic<bool> &stop, std::string &failure);
    void close();

    bool               isOpen() const;
    const std::string &endpoint() const { return endpoint_; }
    bool               peerConnected() const { return connected_peers_.load() > 0; }

private:
    struct Socket;
    void readMonitorEvents();

    const std::string       endpoint_;
    const Options           options_;
    std::unique_ptr<Socket> socket_;
    std::atomic<int>        connected_peers_{0};
};

enum class SendResult
{
    Sent,          ///< queued to a connected simulator peer
    NotDelivered,  ///< no connected peer or HWM full; dropped (ZMQ_IMMEDIATE)
    Failed,        ///< socket closed or ZeroMQ error (see lastError)
};

/// Thread-safe PUSH socket with ZMQ_IMMEDIATE=1 so commands are never queued for an offline peer.
class CommandSender
{
public:
    explicit CommandSender(std::string endpoint);
    ~CommandSender();
    CommandSender(const CommandSender &)            = delete;
    CommandSender &operator=(const CommandSender &) = delete;

    bool       open(std::string &reason);
    bool       waitConnected(std::chrono::milliseconds timeout);
    SendResult send(const std::vector<uint8_t> &frame);
    void       close();

    bool               isOpen() const;
    std::string        lastError() const;
    const std::string &endpoint() const { return endpoint_; }

private:
    struct Socket;

    const std::string       endpoint_;
    mutable std::mutex      mutex_;
    std::unique_ptr<Socket> socket_;
    std::string             last_error_;
};

/// One request and its reply over a REQ socket made for that request alone and closed after it (linger 0), so a lost
/// reply never holds the next request and a close never waits for an absent peer. Not thread-safe; one per caller.
class RequestClient
{
public:
    explicit RequestClient(std::string endpoint);

    /// Sends `frame` and waits up to `timeout` for the reply; false with `failure` when none came in time.
    bool request(const std::vector<uint8_t> &frame, std::chrono::milliseconds timeout, std::vector<uint8_t> &reply,
                 std::string &failure);

    const std::string &endpoint() const { return endpoint_; }

private:
    const std::string endpoint_;
};

std::chrono::steady_clock::time_point steadyFromMonotonicNs(int64_t stamp_mono_ns);
int64_t                               monotonicNsFromSteady(std::chrono::steady_clock::time_point instant);

}  // namespace gazebo_sim_link
