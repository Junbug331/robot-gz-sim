#pragma once

// Pure C++17, ROS-free and Gazebo-free monotonic deadline release queue backed by a dedicated
// condition_variable::wait_until thread so delayed sensor samples publish at their exact
// scheduled instant without wall-timer polling quantization.

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace gazebo_sim
{

template <typename T>
class TimedReleaseQueue final
{
public:
    using Clock     = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;
    using PublishFn = std::function<void(T &&)>;

    explicit TimedReleaseQueue(PublishFn publish_fn, std::size_t max_queue_size = 512u)
        : publish_fn_(std::move(publish_fn)), max_queue_size_(max_queue_size > 0u ? max_queue_size : 1u)
    {
        if (!publish_fn_)
        {
            throw std::invalid_argument("TimedReleaseQueue: publish_fn must not be empty");
        }
        worker_ = std::thread([this]() { runLoop(); });
    }

    ~TimedReleaseQueue()
    {
        stop();
    }

    TimedReleaseQueue(const TimedReleaseQueue &)            = delete;
    TimedReleaseQueue &operator=(const TimedReleaseQueue &) = delete;
    TimedReleaseQueue(TimedReleaseQueue &&)                 = delete;
    TimedReleaseQueue &operator=(TimedReleaseQueue &&)      = delete;

    void push(TimePoint release_at, T item)
    {
        bool wake = false;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (stop_) return;
            // Preserve FIFO serial wire order and keep queue_.front().release_at the earliest deadline.
            if (!queue_.empty() && release_at < queue_.back().release_at)
            {
                release_at = queue_.back().release_at;
            }
            wake = queue_.empty() || queue_.size() >= max_queue_size_;
            queue_.push_back(Entry{release_at, std::move(item)});
            if (queue_.size() > max_queue_size_)
            {
                queue_.pop_front();
            }
        }
        if (wake) cv_.notify_one();
    }

    void clear()
    {
        {
            std::lock_guard<std::mutex> lock(mtx_);
            queue_.clear();
        }
        cv_.notify_one();
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (stop_) return;
            stop_ = true;
            queue_.clear();
        }
        cv_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

    std::size_t pendingCount() const
    {
        std::lock_guard<std::mutex> lock(mtx_);
        return queue_.size();
    }

private:
    struct Entry
    {
        TimePoint release_at;
        T         item;
    };

    void runLoop()
    {
        std::unique_lock<std::mutex> lock(mtx_);
        while (!stop_)
        {
            if (queue_.empty())
            {
                cv_.wait(lock, [this]() { return stop_ || !queue_.empty(); });
                continue;
            }
            const TimePoint next_release = queue_.front().release_at;
            const TimePoint now          = Clock::now();
            if (next_release > now)
            {
                cv_.wait_until(lock, next_release, [this, next_release]() {
                    return stop_ || queue_.empty() || queue_.front().release_at < next_release;
                });
                continue;
            }
            T item = std::move(queue_.front().item);
            queue_.pop_front();
            lock.unlock();
            publish_fn_(std::move(item));
            lock.lock();
        }
    }

    PublishFn               publish_fn_;
    std::size_t             max_queue_size_ = 512u;
    mutable std::mutex      mtx_;
    std::condition_variable cv_;
    bool                    stop_ = false;
    std::deque<Entry>       queue_;
    std::thread             worker_;
};

}  // namespace gazebo_sim
