#pragma once

#include "city_tsp/scratchpad.hpp"

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <stop_token>
#include <thread>
#include <vector>

namespace city_tsp {

/// A fixed pool of `std::jthread` workers used for map precomputation and for
/// batch routing. Every worker owns its own `SearchScratchpad`, so route
/// computations never take a lock.
class StarThreadPool {
public:
    /// Leaves one core free for the operating system and the calling thread.
    [[nodiscard]] static unsigned default_worker_count() noexcept;

    explicit StarThreadPool(unsigned workers = default_worker_count());
    ~StarThreadPool();

    StarThreadPool(const StarThreadPool&) = delete;
    StarThreadPool& operator=(const StarThreadPool&) = delete;
    StarThreadPool(StarThreadPool&&) = delete;
    StarThreadPool& operator=(StarThreadPool&&) = delete;

    [[nodiscard]] unsigned size() const noexcept;

    /// Runs `fn(worker, index)` for every index in `[0, count)`. Indices are
    /// distributed dynamically across the pool; the call blocks until all of
    /// them are processed and rethrows the first exception, if any.
    void run_batch(std::size_t count,
                   const std::function<void(unsigned, std::size_t)>& fn);

    /// Scratchpad owned by worker `worker`. Valid for the lifetime of the pool.
    [[nodiscard]] SearchScratchpad& worker_scratchpad(unsigned worker);

private:
    struct Worker {
        std::jthread thread;
        std::unique_ptr<SearchScratchpad> scratchpad;
    };

    void worker_loop(std::stop_token stop, unsigned worker);
    [[nodiscard]] bool on_worker_thread() const noexcept;

    std::vector<Worker> workers_;
    std::mutex mutex_;
    std::condition_variable_any cv_;
    std::deque<std::function<void()>> tasks_;
};

} // namespace city_tsp
