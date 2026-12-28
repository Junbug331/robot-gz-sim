#pragma once

// Reusable bounded RAII thread pool for lock-free row-band / range-band parallel execution
// in hot image/depth pipelines (FisheyeCameraRemap, StereoDepthNoiseModel).
// Header-only, pure C++17, ROS-free and Gazebo-free.

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace gazebo_sim
{

class ParallelRowPool
{
public:
    static uint32_t defaultThreadCount() noexcept
    {
        const uint32_t hw = std::thread::hardware_concurrency();
        if (hw <= 1u) return 1u;
        return std::min<uint32_t>(hw, 4u);
    }

    explicit ParallelRowPool(uint32_t max_threads = defaultThreadCount())
    {
        const uint32_t clamped = std::max<uint32_t>(1u, std::min<uint32_t>(max_threads, 8u));
        const uint32_t n_workers = clamped - 1u;
        workers_.reserve(n_workers);
        for (uint32_t i = 0u; i < n_workers; ++i)
        {
            workers_.emplace_back([this]() { workerLoop(); });
        }
    }

    ~ParallelRowPool()
    {
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            stop_ = true;
            ++epoch_;
        }
        cv_work_.notify_all();
        for (std::thread &t : workers_)
        {
            if (t.joinable()) t.join();
        }
    }

    ParallelRowPool(const ParallelRowPool &)            = delete;
    ParallelRowPool &operator=(const ParallelRowPool &) = delete;
    ParallelRowPool(ParallelRowPool &&)                 = delete;
    ParallelRowPool &operator=(ParallelRowPool &&)      = delete;

    uint32_t threadCount() const noexcept { return static_cast<uint32_t>(workers_.size()) + 1u; }

    // Execute `fn(begin, end)` across [0, total_items) in disjoint chunks of at least `min_chunk`.
    // Zero heap allocations per call. If the pool is single-threaded, work is small, or another
    // thread is already dispatching on this pool, executes cleanly inline on the caller thread
    // (never blocks or deadlocks on nested/concurrent callers).
    template <typename Fn>
    void parallelFor(uint32_t total_items, uint32_t min_chunk, Fn &&fn)
    {
        if (total_items == 0u) return;
        const uint32_t safe_min_chunk = std::max<uint32_t>(1u, min_chunk);
        if (workers_.empty() || total_items <= safe_min_chunk)
        {
            fn(0u, total_items);
            return;
        }
        if (!dispatch_mutex_.try_lock())
        {
            fn(0u, total_items);
            return;
        }
        std::unique_lock<std::mutex> dispatch_guard(dispatch_mutex_, std::adopt_lock);

        const uint32_t n_threads   = static_cast<uint32_t>(workers_.size()) + 1u;
        const uint32_t target_bins = n_threads * 2u;
        const uint32_t chunk       = std::max(safe_min_chunk, (total_items + target_bins - 1u) / target_bins);

        auto invoke_trampoline = [](void *ctx, uint32_t b, uint32_t e) {
            (*static_cast<typename std::remove_reference<Fn>::type *>(ctx))(b, e);
        };

        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            task_fn_     = invoke_trampoline;
            task_ctx_    = static_cast<void *>(&fn);
            total_items_ = total_items;
            chunk_size_  = chunk;
            next_item_.store(0u, std::memory_order_relaxed);
            active_workers_.store(static_cast<uint32_t>(workers_.size()), std::memory_order_relaxed);
            ++epoch_;
        }
        cv_work_.notify_all();

        // Caller participates directly in draining chunks so it never sits idle.
        drainChunks();

        // Wait for all workers to finish their current chunks before returning.
        if (active_workers_.load(std::memory_order_acquire) != 0u)
        {
            std::unique_lock<std::mutex> lock(done_mutex_);
            cv_done_.wait(lock, [this]() { return active_workers_.load(std::memory_order_acquire) == 0u; });
        }
    }

private:
    using TrampolineFn = void (*)(void *, uint32_t, uint32_t);

    void drainChunks()
    {
        const TrampolineFn fn    = task_fn_;
        void              *ctx   = task_ctx_;
        const uint32_t     total = total_items_;
        const uint32_t     step  = chunk_size_;
        while (true)
        {
            const uint32_t begin = next_item_.fetch_add(step, std::memory_order_relaxed);
            if (begin >= total) break;
            const uint32_t end = std::min(begin + step, total);
            fn(ctx, begin, end);
        }
    }

    void workerLoop()
    {
        uint64_t seen_epoch = 0u;
        while (true)
        {
            {
                std::unique_lock<std::mutex> lock(queue_mutex_);
                cv_work_.wait(lock, [this, seen_epoch]() { return stop_ || epoch_ != seen_epoch; });
                if (stop_) return;
                seen_epoch = epoch_;
            }
            drainChunks();
            if (active_workers_.fetch_sub(1u, std::memory_order_acq_rel) == 1u)
            {
                std::lock_guard<std::mutex> lock(done_mutex_);
                cv_done_.notify_one();
            }
        }
    }

    std::vector<std::thread> workers_;
    std::mutex               dispatch_mutex_;
    std::mutex               queue_mutex_;
    std::mutex               done_mutex_;
    std::condition_variable  cv_work_;
    std::condition_variable  cv_done_;

    uint64_t              epoch_          = 0u;
    bool                  stop_           = false;
    TrampolineFn          task_fn_        = nullptr;
    void                 *task_ctx_       = nullptr;
    uint32_t              total_items_    = 0u;
    uint32_t              chunk_size_     = 1u;
    std::atomic<uint32_t> next_item_{0u};
    std::atomic<uint32_t> active_workers_{0u};
};

inline ParallelRowPool &sharedParallelRowPool()
{
    static ParallelRowPool pool;
    return pool;
}

}  // namespace gazebo_sim
