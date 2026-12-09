#pragma once

#include "city_tsp/packet.hpp"
#include "city_tsp/types.hpp"

#include <coroutine>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace city_tsp {

/// Minimal stackless coroutine generator. The coroutine frame is heap
/// allocated by the compiler, but no recursion or manual stack is used.
template <typename T>
class Generator {
public:
    struct promise_type {
        T current{};
        std::exception_ptr error;

        Generator get_return_object() noexcept {
            return Generator{std::coroutine_handle<promise_type>::from_promise(*this)};
        }
        std::suspend_always initial_suspend() noexcept { return {}; }
        std::suspend_always final_suspend() noexcept { return {}; }
        void return_void() noexcept {}
        void unhandled_exception() noexcept { error = std::current_exception(); }
        std::suspend_always yield_value(T value) {
            current = std::move(value);
            return {};
        }
    };

    explicit Generator(std::coroutine_handle<promise_type> handle) noexcept : handle_(handle) {}
    Generator(Generator&& other) noexcept : handle_(std::exchange(other.handle_, nullptr)) {}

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

private:
    std::coroutine_handle<promise_type> handle_;
};

/// Awaited after a Paused event. The solver resumes the frame explicitly.
struct PauseAwaiter {
    [[nodiscard]] bool await_ready() const noexcept { return false; }
    void await_suspend(std::coroutine_handle<>) const noexcept {}
    void await_resume() const noexcept {}
};

[[nodiscard]] inline PauseAwaiter pause_coroutine() noexcept { return {}; }

/// Events emitted by the radio ring probe.
struct RadioEvent {
    enum class Type : std::uint8_t { Packet, Paused, RingDetected, Failed };

    Type type = Type::Packet;
    int tick = 0;
    std::size_t left_cities = 0;
    std::size_t right_cities = 0;
    std::string left_packet;
    std::string right_packet;
    std::vector<std::uint32_t> ring;

    [[nodiscard]] std::size_t total_packet_size() const noexcept {
        return left_packet.size() + right_packet.size();
    }
};

/// Two walkers start on the neighbours of ring.front() and move towards each
/// other. Their route histories are encoded as std::string packets; after a
/// timeout the coroutine pauses and can be woken by the exact solver.
[[nodiscard]] Generator<RadioEvent> radio_ring_probe(std::vector<std::uint32_t> cycle,
                                                     int timeout,
                                                     int max_pauses);

/// Small adapter that knows how to advance a probe through its explicit pause
/// awaiter. The coroutine frame (including both std::string packets) survives.
class RadioProbe {
public:
    explicit RadioProbe(Generator<RadioEvent> generator) : generator_(std::move(generator)) {}

    bool next() { return generator_.next(); }
    [[nodiscard]] bool done() const noexcept { return generator_.done(); }
    [[nodiscard]] const RadioEvent& value() const { return generator_.value(); }

    /// Called while suspended at the Paused yield. First resume enters the
    /// co_await gate, second resume leaves it and runs to the next yield.
    void wake() {
        if (generator_.done()) {
            return;
        }
        generator_.resume();
        if (!generator_.done()) {
            generator_.resume();
        }
    }

private:
    Generator<RadioEvent> generator_;
};

/// Builds the packet of a leaf folded into its parent. `nested_packet` is the
/// encoded set of excursions that already belong to the leaf.
[[nodiscard]] std::string make_leaf_absorption_packet(std::uint32_t leaf,
                                                      std::uint32_t parent,
                                                      Weight weight,
                                                      CityState state,
                                                      std::string_view nested_packet);

/// Stackless coroutine used for degree-1 dead ends.
[[nodiscard]] Generator<std::string> fold_dead_end_coroutine(std::uint32_t leaf,
                                                             std::uint32_t parent,
                                                             Weight weight,
                                                             std::string_view nested_packet);

} // namespace city_tsp

// Full audit target
