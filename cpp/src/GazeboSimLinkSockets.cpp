#include "gazebo_sim_link/GazeboSimLinkSockets.h"

#include <zmq.hpp>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <utility>

namespace gazebo_sim_link
{

namespace
{

constexpr uint64_t    kRefusalLogEvery    = 1000;
constexpr int         kSendQueueFrames    = 100;
constexpr const char *kMonitorEndpoint    = "inproc://gazebo-sim-link-subscriber-monitor";

bool interrupted(const zmq::error_t &error) { return error.num() == EINTR; }

}  // namespace

bool RefusalCount::note()
{
    const uint64_t count = total_.fetch_add(1, std::memory_order_relaxed) + 1;
    return count == 1 || count % kRefusalLogEvery == 0;
}

struct FrameSubscriber::Socket
{
    zmq::context_t context{1};
    zmq::socket_t  socket{context, zmq::socket_type::sub};
    zmq::socket_t  monitor{context, zmq::socket_type::pair};
};

FrameSubscriber::FrameSubscriber(std::string endpoint) : FrameSubscriber(std::move(endpoint), Options{}) {}

FrameSubscriber::FrameSubscriber(std::string endpoint, Options options)
    : endpoint_(std::move(endpoint)), options_(options)
{
}

FrameSubscriber::~FrameSubscriber() { close(); }

bool FrameSubscriber::open(std::string &reason)
{
    if (socket_) return true;
    try
    {
        auto socket = std::make_unique<Socket>();
        socket->socket.set(zmq::sockopt::linger, 0);
        socket->socket.set(zmq::sockopt::rcvhwm, options_.receive_queue_frames);
        socket->socket.set(zmq::sockopt::maxmsgsize, options_.max_message_bytes);
        if (options_.conflate) socket->socket.set(zmq::sockopt::conflate, true);
        socket->socket.set(zmq::sockopt::subscribe, "");
        if (zmq_socket_monitor(socket->socket.handle(), kMonitorEndpoint,
                               ZMQ_EVENT_CONNECTED | ZMQ_EVENT_DISCONNECTED) != 0)
            throw zmq::error_t();
        socket->monitor.set(zmq::sockopt::linger, 0);
        socket->monitor.connect(kMonitorEndpoint);
        socket->socket.connect(endpoint_);
        connected_peers_.store(0);
        socket_ = std::move(socket);
        return true;
    }
    catch (const zmq::error_t &error)
    {
        reason = error.what();
        return false;
    }
}

void FrameSubscriber::close()
{
    socket_.reset();
    connected_peers_.store(0);
}

void FrameSubscriber::readMonitorEvents()
{
    zmq::socket_t &monitor = socket_->monitor;
    for (;;)
    {
        zmq::message_t event;
        if (!monitor.recv(event, zmq::recv_flags::dontwait)) return;
        uint16_t id = 0;
        if (event.size() >= sizeof id) std::memcpy(&id, event.data(), sizeof id);
        while (event.more())
        {
            zmq::message_t rest;
            if (!monitor.recv(rest, zmq::recv_flags::dontwait)) break;
            if (!rest.more()) break;
        }
        if (id == ZMQ_EVENT_CONNECTED) connected_peers_.fetch_add(1);
        if (id == ZMQ_EVENT_DISCONNECTED && connected_peers_.load() > 0) connected_peers_.fetch_sub(1);
    }
}

bool FrameSubscriber::isOpen() const { return socket_ != nullptr; }

bool FrameSubscriber::receivePass(std::chrono::milliseconds timeout, Delivery delivery, const FrameHandler &on_frame,
                                  const std::atomic<bool> &stop, std::string &failure)
{
    if (!socket_)
    {
        failure = "the subscriber to " + endpoint_ + " is not open";
        return false;
    }
    zmq::socket_t  &socket = socket_->socket;
    zmq::pollitem_t items[] = {{socket.handle(), 0, ZMQ_POLLIN, 0}, {socket_->monitor.handle(), 0, ZMQ_POLLIN, 0}};
    try
    {
        if (zmq::poll(items, 2, timeout) == 0) return true;
        if (items[1].revents & ZMQ_POLLIN) readMonitorEvents();
        if (!(items[0].revents & ZMQ_POLLIN)) return true;
        zmq::message_t                        newest;
        std::chrono::steady_clock::time_point newest_arrival{};
        bool                                  holds_newest = false;
        for (int read = 0; read < kMaxFramesPerPass && !stop.load(); ++read)
        {
            zmq::message_t message;
            if (!socket.recv(message, zmq::recv_flags::dontwait)) break;
            const auto arrival = std::chrono::steady_clock::now();
            if (delivery == Delivery::EveryFrame)
            {
                on_frame(message.data<uint8_t>(), message.size(), arrival);
                continue;
            }
            newest.move(message);
            newest_arrival = arrival;
            holds_newest   = true;
        }
        if (holds_newest) on_frame(newest.data<uint8_t>(), newest.size(), newest_arrival);
        return true;
    }
    catch (const zmq::error_t &error)
    {
        if (interrupted(error)) return true;
        failure = std::string("ZeroMQ: ") + error.what();
        return false;
    }
    catch (const std::exception &error)
    {
        failure = std::string("frame handler: ") + error.what();
        return false;
    }
}

struct CommandSender::Socket
{
    zmq::context_t context{1};
    zmq::socket_t  socket{context, zmq::socket_type::push};
};

CommandSender::CommandSender(std::string endpoint) : endpoint_(std::move(endpoint)) {}

CommandSender::~CommandSender() { close(); }

bool CommandSender::open(std::string &reason)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (socket_) return true;
    try
    {
        auto socket = std::make_unique<Socket>();
        socket->socket.set(zmq::sockopt::linger, 0);
        socket->socket.set(zmq::sockopt::sndhwm, kSendQueueFrames);
        socket->socket.set(zmq::sockopt::immediate, true);
        socket->socket.connect(endpoint_);
        socket_ = std::move(socket);
        return true;
    }
    catch (const zmq::error_t &error)
    {
        reason = error.what();
        return false;
    }
}

bool CommandSender::waitConnected(std::chrono::milliseconds timeout)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!socket_) return false;
    zmq::pollitem_t item{socket_->socket.handle(), 0, ZMQ_POLLOUT, 0};
    const auto      deadline = std::chrono::steady_clock::now() + timeout;
    while (true)
    {
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        try
        {
            return zmq::poll(&item, 1, std::max(remaining, std::chrono::milliseconds(0))) > 0;
        }
        catch (const zmq::error_t &error)
        {
            if (!interrupted(error)) return false;
        }
    }
}

SendResult CommandSender::send(const std::vector<uint8_t> &frame)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!socket_)
    {
        last_error_ = "the command socket to " + endpoint_ + " is not open";
        return SendResult::Failed;
    }
    try
    {
        if (socket_->socket.send(zmq::buffer(frame), zmq::send_flags::dontwait))
        {
            last_error_.clear();
            return SendResult::Sent;
        }
        last_error_ = "no simulator peer is connected to " + endpoint_ + ", or its queue is full";
        return SendResult::NotDelivered;
    }
    catch (const zmq::error_t &error)
    {
        last_error_ = std::string("ZeroMQ refused the send to ") + endpoint_ + ": " + error.what();
        return SendResult::Failed;
    }
}

void CommandSender::close()
{
    std::lock_guard<std::mutex> lock(mutex_);
    socket_.reset();
}

bool CommandSender::isOpen() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return socket_ != nullptr;
}

std::string CommandSender::lastError() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return last_error_;
}

RequestClient::RequestClient(std::string endpoint) : endpoint_(std::move(endpoint)) {}

bool RequestClient::request(const std::vector<uint8_t> &frame, std::chrono::milliseconds timeout,
                            std::vector<uint8_t> &reply, std::string &failure)
{
    try
    {
        zmq::context_t context{1};
        zmq::socket_t  socket{context, zmq::socket_type::req};
        socket.set(zmq::sockopt::linger, 0);
        socket.connect(endpoint_);
        if (!socket.send(zmq::buffer(frame), zmq::send_flags::dontwait))
        {
            failure = "the request to " + endpoint_ + " could not be queued";
            return false;
        }
        zmq::pollitem_t item{socket.handle(), 0, ZMQ_POLLIN, 0};
        const auto      deadline = std::chrono::steady_clock::now() + timeout;
        for (;;)
        {
            const auto left =
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
            if (left.count() <= 0 || zmq::poll(&item, 1, left) == 0)
            {
                failure = "no answer from " + endpoint_ + " in " + std::to_string(timeout.count()) + " ms";
                return false;
            }
            zmq::message_t message;
            if (!socket.recv(message, zmq::recv_flags::dontwait)) continue;
            reply.assign(message.data<uint8_t>(), message.data<uint8_t>() + message.size());
            return true;
        }
    }
    catch (const zmq::error_t &error)
    {
        if (interrupted(error)) failure = "interrupted waiting for " + endpoint_;
        else failure = std::string("ZeroMQ: ") + error.what();
        return false;
    }
}

std::chrono::steady_clock::time_point steadyFromMonotonicNs(int64_t stamp_mono_ns)
{
    return std::chrono::steady_clock::time_point(
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::nanoseconds(stamp_mono_ns)));
}

int64_t monotonicNsFromSteady(std::chrono::steady_clock::time_point instant)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(instant.time_since_epoch()).count();
}

}  // namespace gazebo_sim_link
