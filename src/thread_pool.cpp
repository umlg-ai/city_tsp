#include "city_tsp/thread_pool.hpp"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <stop_token>
#include <thread>
#include <utility>
#include <vector>

namespace city_tsp {
namespace {

thread_local const StarThreadPool* g_pool_thread = nullptr;

} // namespace

unsigned StarThreadPool::default_worker_count() noexcept {
    const unsigned hardware = std::thread::hardware_concurrency();
    return std::max(1U, hardware > 1U ? hardware - 1U : 1U);
}

StarThreadPool::StarThreadPool(unsigned workers) {
    const unsigned target = std::max(1U, workers);
    workers_.reserve(target);
    for (unsigned i = 0; i < target; ++i) {
        Worker worker;
        worker.scratchpad = std::make_unique<SearchScratchpad>();
        worker.thread = std::jthread(
            [this, i](std::stop_token stop) { worker_loop(stop, i); });
        workers_.push_back(std::move(worker));
    }
}

StarThreadPool::~StarThreadPool() {
    for (Worker& worker : workers_) {
        worker.thread.request_stop();
    }
    cv_.notify_all();
    // jthread destructors join the workers.
}

unsigned StarThreadPool::size() const noexcept {
    return static_cast<unsigned>(workers_.size());
}

SearchScratchpad& StarThreadPool::worker_scratchpad(unsigned worker) {
    return *workers_[worker % workers_.size()].scratchpad;
}

bool StarThreadPool::on_worker_thread() const noexcept {
    return g_pool_thread == this;
}

void StarThreadPool::worker_loop(std::stop_token stop, unsigned worker) {
    (void)worker;
    g_pool_thread = this;
    for (;;) {
        std::function<void()> task;
        {
            std::unique_lock lock(mutex_);
            cv_.wait(lock, stop, [this] { return !tasks_.empty(); });
            if (tasks_.empty()) {
                if (stop.stop_requested()) {
                    break;
                }
                continue;
            }
            task = std::move(tasks_.front());
            tasks_.pop_front();
        }
        task();
    }
    g_pool_thread = nullptr;
}

namespace {

struct BatchState {
    std::atomic<std::size_t> next{0};
    std::mutex mutex;
    std::condition_variable cv;
    std::size_t finished = 0;
    std::exception_ptr error;
};

} // namespace

void StarThreadPool::run_batch(
    std::size_t count,
    const std::function<void(unsigned, std::size_t)>& fn) {
    if (count == 0) {
        return;
    }

    // Nested batches are executed inline: a worker that waits for the pool
    // while holding its own slot would deadlock on a single-worker pool.
    if (on_worker_thread()) {
        for (std::size_t i = 0; i < count; ++i) {
            fn(0, i);
        }
        return;
    }

    auto state = std::make_shared<BatchState>();
    const unsigned active = static_cast<unsigned>(
        std::min<std::size_t>(workers_.size(), count));

    {
        std::lock_guard lock(mutex_);
        for (unsigned worker = 0; worker < active; ++worker) {
            tasks_.push_back([this, state, &fn, worker, count] {
                try {
                    for (;;) {
                        const std::size_t index =
                            state->next.fetch_add(1, std::memory_order_relaxed);
                        if (index >= count) {
                            break;
                        }
                        fn(worker, index);
                    }
                } catch (...) {
                    std::lock_guard guard(state->mutex);
                    if (!state->error) {
                        state->error = std::current_exception();
                    }
                }
                {
                    std::lock_guard guard(state->mutex);
                    ++state->finished;
                }
                state->cv.notify_one();
            });
        }
    }
    cv_.notify_all();

    std::unique_lock lock(state->mutex);
    state->cv.wait(lock, [&state, active] {
        return state->finished == active;
    });
    if (state->error) {
        std::rethrow_exception(state->error);
    }
}

} // namespace city_tsp
