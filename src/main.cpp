#include "city_tsp/graph.hpp"
#include "city_tsp/solver.hpp"

#include <cstdint>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

namespace {

city_tsp::Graph build_example() {
    using city_tsp::Weight;
    std::vector<std::string> names;
    names.reserve(25);
    for (std::uint32_t i = 0; i < 25U; ++i) {
        names.push_back("city_" + std::to_string(i));
    }

    city_tsp::Graph graph(std::move(names));

    // Ring A: 0-1-2-3-4-0, attached to the bridge at city 4.
    graph.set_edge(0, 1, 10);
    graph.set_edge(1, 2, 12);
    graph.set_edge(2, 3, 9);
    graph.set_edge(3, 4, 11);
    graph.set_edge(4, 0, 13);

    // Ring B: 5-6-7-8-9-10-5, attached to the bridge at city 5.
    graph.set_edge(5, 6, 8);
    graph.set_edge(6, 7, 9);
    graph.set_edge(7, 8, 10);
    graph.set_edge(8, 9, 7);
    graph.set_edge(9, 10, 11);
    graph.set_edge(10, 5, 12);

    // The two rings are connected by a bridge.
    graph.set_edge(4, 5, 7);

    // Short leaves: suburbs (weight < SUBURB_THRESHOLD).
    const std::vector<std::pair<std::uint32_t, Weight>> suburbs = {
        {11, 2}, {12, 3}, {13, 2}, {14, 4},
        {15, 3}, {16, 2}, {17, 4}, {18, 3},
    };
    const std::vector<std::uint32_t> suburb_parents = {0, 1, 2, 3, 5, 6, 7, 9};
    for (std::size_t i = 0; i < suburbs.size(); ++i) {
        graph.set_edge(suburbs[i].first, suburb_parents[i], suburbs[i].second);
    }

    // Longer leaves: dead ends folded by coroutines.
    const std::vector<std::pair<std::uint32_t, Weight>> dead_ends = {
        {19, 6}, {20, 9}, {21, 8}, {22, 12}, {23, 7}, {24, 10},
    };
    const std::vector<std::uint32_t> dead_end_parents = {0, 4, 5, 8, 10, 3};
    for (std::size_t i = 0; i < dead_ends.size(); ++i) {
        graph.set_edge(dead_ends[i].first, dead_end_parents[i], dead_ends[i].second);
    }

    return graph;
}

} // namespace

int main() {
    const city_tsp::Graph graph = build_example();
    city_tsp::SolverOptions options;
    options.radio_timeout = 1; // force one Paused/wake cycle in the demo

    const city_tsp::TspResult result = city_tsp::solve_tsp(graph, options);
    if (!result.success) {
        std::cerr << "solver failed: " << result.message << '\n';
        return 1;
    }

    std::cout << "success: " << std::boolalpha << result.success << '\n'
              << "optimal: " << result.optimal << '\n'
              << "cost: " << result.cost << '\n'
              << "tour:";
    for (const std::uint32_t city : result.tour) {
        std::cout << ' ' << graph.name(city);
    }
    std::cout << "\nsuburbs: " << result.stats.suburbs_absorbed
              << ", dead ends: " << result.stats.dead_ends_folded
              << ", rings: " << result.stats.rings_collapsed
              << ", radio packets: " << result.stats.radio_packets
              << ", pauses: " << result.stats.coroutine_pauses
              << ", wakes: " << result.stats.coroutine_wakes
              << "\npacket bytes: " << result.packet.size()
              << ", history bytes: " << result.history.size() << '\n';
    return 0;
}
