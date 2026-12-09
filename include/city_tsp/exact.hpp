#pragma once

#include "city_tsp/graph.hpp"

#include <cstdint>
#include <vector>

namespace city_tsp {

struct ExactCycle {
    bool found = false;
    std::uint64_t cost = 0;
    /// Closed order: front() == back().
    std::vector<std::uint32_t> order;
};

/// Exact Held-Karp dynamic programming over a small set of active vertices.
/// The returned cycle starts and ends at city_ids.front().
[[nodiscard]] ExactCycle held_karp_cycle(const Graph& graph,
                                         const std::vector<std::uint32_t>& city_ids);

} // namespace city_tsp
