#pragma once

// Pure C++17, ROS-free and Gazebo-free simulated-time FIFO release queue for delayed sensor
// streams (e.g., IMU transport latency + delivery jitter) under fast-forward or lockstep clocks.
//
// Unlike TimedReleaseQueue (which sleeps on std::chrono::steady_clock), SimTimedReleaseQueue
// holds items until simulated time reaches each item's release_sim_ns and drains them
// synchronously when advance(current_sim_ns) is called. This guarantees identical simulated
// transport latency and jitter ordering across 1x, 5x, 10x, and lockstep execution with zero
// wall-clock sleeps and zero background threads.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <utility>
#include <vector>

namespace gazebo_sim
{

template <typename T>
class SimTimedReleaseQueue final
{
public:
    using PublishFn = std::function<void(T &&)>;

    explicit SimTimedReleaseQueue(PublishFn publish_fn, std::size_t max_queue_size = 512u)
        : publish_fn_(std::move(publish_fn)), max_queue_size_(max_queue_size > 0u ? max_queue_size : 1u)
    {
        if (!publish_fn_)
        {
            throw std::invalid_argument("SimTimedReleaseQueue: publish_fn must not be empty");
        }
    }

    SimTimedReleaseQueue(const SimTimedReleaseQueue &)            = delete;
    SimTimedReleaseQueue &operator=(const SimTimedReleaseQueue &) = delete;
    SimTimedReleaseQueue(SimTimedReleaseQueue &&)                 = delete;
    SimTimedReleaseQueue &operator=(SimTimedReleaseQueue &&)      = delete;

    // Enqueue an item scheduled for release at release_sim_ns and immediately flush any items
    // whose release time is already <= current_sim_ns (invoking publish_fn_ OUTSIDE the lock).
    std::size_t pushAndDrain(int64_t release_sim_ns, int64_t current_sim_ns, T item)
    {
        std::vector<T> ready;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (stopped_) return 0u;
            if (!queue_.empty() && release_sim_ns < queue_.back().release_sim_ns)
            {
                release_sim_ns = queue_.back().release_sim_ns;
            }
            queue_.push_back(Entry{release_sim_ns, std::move(item)});
            if (queue_.size() > max_queue_size_)
            {
                queue_.pop_front();
            }
            extractReadyLocked(current_sim_ns, ready);
        }
        for (auto &out : ready) publish_fn_(std::move(out));
        return ready.size();
    }

    // Drain all queued items with release_sim_ns <= current_sim_ns in FIFO order.
    std::size_t drainReady(int64_t current_sim_ns)
    {
        std::vector<T> ready;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (stopped_ || queue_.empty()) return 0u;
            extractReadyLocked(current_sim_ns, ready);
        }
        for (auto &out : ready) publish_fn_(std::move(out));
        return ready.size();
    }

    void clear()
    {
        std::lock_guard<std::mutex> lock(mtx_);
        queue_.clear();
    }

    void stop()
    {
        std::lock_guard<std::mutex> lock(mtx_);
        stopped_ = true;
        queue_.clear();
    }

    std::size_t pendingCount() const
    {
        std::lock_guard<std::mutex> lock(mtx_);
        return queue_.size();
    }

    int64_t nextReleaseSimNs() const
    {
        std::lock_guard<std::mutex> lock(mtx_);
        return queue_.empty() ? -1 : queue_.front().release_sim_ns;
    }

private:
    struct Entry
    {
        int64_t release_sim_ns = 0;
        T       item;
    };

    void extractReadyLocked(int64_t current_sim_ns, std::vector<T> &ready)
    {
        while (!queue_.empty() && queue_.front().release_sim_ns <= current_sim_ns)
        {
            ready.push_back(std::move(queue_.front().item));
            queue_.pop_front();
        }
    }

    PublishFn          publish_fn_;
    std::size_t        max_queue_size_ = 512u;
    mutable std::mutex mtx_;
    bool               stopped_ = false;
    std::deque<Entry>  queue_;
};

}  // namespace gazebo_sim
