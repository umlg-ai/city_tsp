#pragma once

#include "city_tsp/map.hpp"
#include "city_tsp/packet.hpp"
#include "city_tsp/types.hpp"

#include <coroutine>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <queue>
#include <string>
#include <utility>
#include <vector>

namespace city_tsp {

/// Minimal stackless coroutine generator.
template <typename T>
class Generator {
public:
    struct promise_type {
        T current{};
        std::exception_ptr error;
        std::uint64_t yields = 0;

        Generator get_return_object() noexcept {
            return Generator{std::coroutine_handle<promise_type>::from_promise(*this)};
        }
        std::suspend_always initial_suspend() noexcept { return {}; }
        std::suspend_always final_suspend() noexcept { return {}; }
        void return_void() noexcept {}
        void unhandled_exception() noexcept { error = std::current_exception(); }
        std::suspend_always yield_value(T value) {
            current = std::move(value);
            ++yields;
            return {};
        }
    };

    explicit Generator(std::coroutine_handle<promise_type> handle) noexcept
        : handle_(handle) {}
    Generator(Generator&& other) noexcept
        : handle_(std::exchange(other.handle_, nullptr)) {}

    Generator& operator=(Generator&& other) noexcept {
        if (this != &other) {
            if (handle_) {
                handle_.destroy();
            }
            handle_ = std::exchange(other.handle_, nullptr);
        }
        return *this;
    }

    Generator(const Generator&) = delete;
    Generator& operator=(const Generator&) = delete;

    ~Generator() {
        if (handle_) {
            handle_.destroy();
        }
    }

    /// Resumes until the next co_yield. Returns false when the coroutine is done.
    bool next() {
        if (!handle_ || handle_.done()) {
            return false;
        }
        resume();
        return !handle_.done();
    }

    void resume() {
        if (!handle_ || handle_.done()) {
            return;
        }
        handle_.resume();
        if (handle_.promise().error) {
            std::rethrow_exception(handle_.promise().error);
        }
    }

    [[nodiscard]] bool done() const noexcept { return !handle_ || handle_.done(); }
    [[nodiscard]] const T& value() const { return handle_.promise().current; }
    [[nodiscard]] std::uint64_t yield_count() const noexcept {
        return handle_ ? handle_.promise().yields : 0;
    }

private:
    std::coroutine_handle<promise_type> handle_;
};

/// Awaited when a solar-system coroutine runs out of local work. The router
/// resumes the frame explicitly when a gate of the system is touched.
struct PauseAwaiter {
    [[nodiscard]] bool await_ready() const noexcept { return false; }
    void await_suspend(std::coroutine_handle<>) const noexcept {}
    void await_resume() const noexcept {}
};

[[nodiscard]] inline PauseAwaiter pause_coroutine() noexcept { return {}; }

enum class WaveDirection : std::uint8_t { Forward, Backward };

[[nodiscard]] constexpr std::string_view to_string(WaveDirection direction) noexcept {
    return direction == WaveDirection::Forward ? "forward" : "backward";
}

struct QueueEntry {
    std::uint64_t f = 0;
    std::uint64_t g = 0;
    std::uint32_t node = 0;
};

struct QueueEntryGreater {
    bool operator()(const QueueEntry& a, const QueueEntry& b) const noexcept {
        if (a.f != b.f) {
            return a.f > b.f;
        }
        if (a.g != b.g) {
            return a.g > b.g;
        }
        return a.node > b.node;
    }
};

struct GEntry {
    std::uint64_t g = 0;
    std::uint32_t node = 0;
};

struct GEntryGreater {
    bool operator()(const GEntry& a, const GEntry& b) const noexcept {
        if (a.g != b.g) {
            return a.g > b.g;
        }
        return a.node > b.node;
    }
};

struct SystemEntry {
    std::uint64_t f = 0;
    std::size_t system = 0;
};

struct SystemEntryGreater {
    bool operator()(const SystemEntry& a, const SystemEntry& b) const noexcept {
        if (a.f != b.f) {
            return a.f > b.f;
        }
        return a.system > b.system;
    }
};

using SystemQueue =
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, QueueEntryGreater>;
using SystemFHeap =
    std::priority_queue<SystemEntry, std::vector<SystemEntry>, SystemEntryGreater>;

struct WaveEvent {
    enum class Kind : std::uint8_t { Expanded, Paused };
    Kind kind = Kind::Paused;
    WaveDirection direction = WaveDirection::Forward;
    std::size_t system = 0;
    std::uint32_t node = 0;
    std::uint64_t g = 0;
    std::uint64_t f = 0;
};

/// Shared state of one search direction. The per-system coroutines mutate this
/// state, while the router inspects the open queues to decide what to wake.
///
/// All arrays are owned by a `SearchScratchpad`; the context only stores raw
/// pointers so a query never copies or clears them.
struct WaveContext {
    WaveDirection direction = WaveDirection::Forward;
    const Graph* graph = nullptr;
    const RoutingMap* map = nullptr;
    std::uint32_t origin = 0; ///< heuristic target (B for forward, A for backward)
    std::uint64_t upper_bound = INF_COST;

    /// Precomputed h(node) = ALT bound from node to `origin`. The router fills
    /// this once per query so each relaxation is O(1) instead of O(landmarks).
    const std::vector<std::uint64_t>* heuristic_table = nullptr;

    std::uint64_t* g = nullptr;
    std::uint32_t* parent = nullptr;
    std::uint8_t* closed = nullptr;
    SystemActivity* activity = nullptr;
    const std::uint32_t* ignored_node = nullptr;
    const std::uint32_t* ignored_system = nullptr;
    std::uint32_t* node_stamp = nullptr;
    std::uint32_t generation = 0;

    std::vector<SystemQueue>* queues = nullptr;
    SystemFHeap* system_f = nullptr;
    std::priority_queue<GEntry, std::vector<GEntry>, GEntryGreater>* open_by_g = nullptr;

    std::size_t expansions = 0;
    std::size_t wakes = 0;

    [[nodiscard]] bool visited(std::uint32_t node) const noexcept {
        return node_stamp[node] == generation;
    }
    void mark_visited(std::uint32_t node) noexcept { node_stamp[node] = generation; }
    [[nodiscard]] bool node_ignored(std::uint32_t node) const noexcept {
        return ignored_node[node] == generation;
    }
    [[nodiscard]] bool system_ignored(std::size_t system) const noexcept {
        return ignored_system[system] == generation;
    }

    [[nodiscard]] std::uint64_t heuristic(std::uint32_t node) const;
    void push(std::uint32_t node, std::uint64_t g_value);
    void clean();
    void clean_system(std::size_t system);
    [[nodiscard]] std::uint64_t min_f();
    [[nodiscard]] std::uint64_t min_g();
    [[nodiscard]] bool has_open();
};

/// One coroutine per (direction, solar system). It expands local nodes in
/// f = g + h order and suspends in co_await when its queue is empty. The caller
/// resumes it with handle.resume() when a gate of its system is touched.
[[nodiscard]] Generator<WaveEvent> wave_coro(WaveContext& context,
                                             std::size_t system);

/// Builds a point-to-point RoutePacket incrementally in the coroutine frame and
/// yields it by move exactly once. All string ownership is by value, so no
/// suspended frame can hold a dangling string_view.
[[nodiscard]] Generator<RoutePacket> route_packet_coro(std::string label,
                                                       std::vector<std::uint32_t> path,
                                                       std::uint64_t energy);

} // namespace city_tsp
