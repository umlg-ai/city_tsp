#include "city_tsp/scratchpad.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace city_tsp {

void SearchScratchpad::begin_query(std::size_t nodes, std::size_t systems) {
    if (node_stamp_forward.size() < nodes) {
        node_stamp_forward.resize(nodes, 0);
        node_stamp_backward.resize(nodes, 0);
        ignored_node.resize(nodes, 0);
        g_forward.resize(nodes, INF_COST);
        g_backward.resize(nodes, INF_COST);
        parent_forward.resize(nodes, NO_NODE);
        parent_backward.resize(nodes, NO_NODE);
        node_state_forward.resize(nodes, 0);
        node_state_backward.resize(nodes, 0);
        h_forward.resize(nodes, 0);
        h_backward.resize(nodes, 0);
    }
    if (ignored_system.size() < systems) {
        ignored_system.resize(systems, 0);
        system_state_forward.resize(systems, SystemActivity::Unvisited);
        system_state_backward.resize(systems, SystemActivity::Unvisited);
        queues_forward.resize(systems);
        queues_backward.resize(systems);
    }

    // Only the systems that were visible in the previous query can still carry
    // queued entries; everything else was never touched. Draining those queues
    // is far cheaper than reconstructing all of them.
    for (const std::size_t system : visible_systems) {
        queues_forward[system] = SystemQueue{};
        queues_backward[system] = SystemQueue{};
    }
    visible_systems.clear();
    system_f_forward = SystemFHeap{};
    system_f_backward = SystemFHeap{};
    open_forward = decltype(open_forward){};
    open_backward = decltype(open_backward){};

    ++generation;
    if (generation == 0U) {
        // The 32-bit generation wrapped: invalidate every stamp exactly once.
        std::fill(node_stamp_forward.begin(), node_stamp_forward.end(), 0U);
        std::fill(node_stamp_backward.begin(), node_stamp_backward.end(), 0U);
        std::fill(ignored_node.begin(), ignored_node.end(), 0U);
        std::fill(ignored_system.begin(), ignored_system.end(), 0U);
        generation = 1U;
    }
}

} // namespace city_tsp
