#pragma once

#include "city_tsp/graph.hpp"
#include "city_tsp/types.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace city_tsp {

struct SolverOptions {
    Weight suburb_threshold = SUBURB_THRESHOLD;
    std::size_t max_ring_size = MAX_RING_SIZE;
    int radio_timeout = RADIO_TIMEOUT;
};

enum class SolverEventKind : std::uint8_t {
    AbsorbSuburb,
    FoldDeadEnd,
    RadioPacket,
    RadioPaused,
    CoroutineWoken,
    RingCollapsed,
    FallbackExact,
    Finalized
};

[[nodiscard]] std::string_view to_string(SolverEventKind kind) noexcept;

struct SolverEvent {
    SolverEventKind kind = SolverEventKind::Finalized;
    std::uint32_t city = 0;
    std::uint32_t other = 0;
    std::uint64_t cost = 0;
    std::size_t packet_size = 0;
    std::string detail;
};

struct SolveStats {
    std::size_t suburbs_absorbed = 0;
    std::size_t dead_ends_folded = 0;
    std::size_t rings_collapsed = 0;
    std::size_t radio_packets = 0;
    std::size_t coroutine_pauses = 0;
    std::size_t coroutine_wakes = 0;
    std::size_t fallback_vertices = 0;
};

struct TspResult {
    bool success = false;
    bool optimal = false;
    std::uint64_t cost = 0;
    /// Closed walk over original city ids (front == back for non-trivial graphs).
    std::vector<std::uint32_t> tour;
    /// Final route packet, encoded as std::string.
    std::string packet;
    /// Length-prefixed stream of every packet produced during reduction.
    std::string history;
    std::vector<CityState> initial_states;
    std::vector<CityState> final_states;
    std::vector<SolverEvent> events;
    SolveStats stats;
    std::string message;
};

/// Hybrid solver: leaves -> coroutine folds, pendant rings -> Held-Karp,
/// collapse, wake paused frames, repeat, then expand all std::string packets.
[[nodiscard]] TspResult solve_tsp(const Graph& graph, const SolverOptions& options = {});

} // namespace city_tsp

// Full audit target
