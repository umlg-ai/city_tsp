#pragma once

#include "city_tsp/coroutine.hpp"
#include "city_tsp/types.hpp"

#include <cstddef>
#include <cstdint>
#include <queue>
#include <vector>

namespace city_tsp {

/// Reusable working memory for one route query.
///
/// Node state is validated by a generation stamp instead of being cleared.
/// Starting a query therefore costs O(1) in the number of nodes: the
/// generation counter is bumped and every `*_stamp` entry from an older
/// generation is treated as "not visited". Forward and backward waves keep
/// separate stamps because they visit disjoint state.
struct SearchScratchpad {
    std::uint32_t generation = 1;

    /// `stamp[u] == generation` means the directional g/parent/closed state for
    /// `u` is valid.
    std::vector<std::uint32_t> node_stamp_forward;
    std::vector<std::uint32_t> node_stamp_backward;

    /// `ignored_node[u] == generation` marks a node pruned by the corridor
    /// bound; `ignored_system[s] == generation` prunes a whole solar system.
    std::vector<std::uint32_t> ignored_node;
    std::vector<std::uint32_t> ignored_system;

    /// Directional search state.
    std::vector<std::uint64_t> g_forward;
    std::vector<std::uint64_t> g_backward;
    std::vector<std::uint32_t> parent_forward;
    std::vector<std::uint32_t> parent_backward;
    std::vector<std::uint8_t> node_state_forward;  ///< expanded flag
    std::vector<std::uint8_t> node_state_backward; ///< expanded flag
    std::vector<SystemActivity> system_state_forward;
    std::vector<SystemActivity> system_state_backward;

    /// Materialised ALT potentials: forward wave looks toward the target,
    /// backward wave looks toward the start.
    std::vector<std::uint64_t> h_forward;
    std::vector<std::uint64_t> h_backward;

    /// Systems that were not pruned in the current query.
    std::vector<std::size_t> visible_systems;

    /// Work queues and lazy heaps. They are reused between queries after the
    /// systems visible in the previous query have been drained.
    std::vector<SystemQueue> queues_forward;
    std::vector<SystemQueue> queues_backward;
    SystemFHeap system_f_forward;
    SystemFHeap system_f_backward;
    std::priority_queue<GEntry, std::vector<GEntry>, GEntryGreater> open_forward;
    std::priority_queue<GEntry, std::vector<GEntry>, GEntryGreater> open_backward;

    /// Prepares the scratchpad for a query over `nodes` nodes and `systems`
    /// solar systems. Previous query state is discarded logically.
    void begin_query(std::size_t nodes, std::size_t systems);

    [[nodiscard]] bool node_ignored(std::uint32_t node) const noexcept {
        return ignored_node[node] == generation;
    }
    [[nodiscard]] bool system_ignored(std::size_t system) const noexcept {
        return ignored_system[system] == generation;
    }
    void ignore_node(std::uint32_t node) noexcept { ignored_node[node] = generation; }
    void ignore_system(std::size_t system) noexcept {
        ignored_system[system] = generation;
    }
};

} // namespace city_tsp
