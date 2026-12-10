#include "city_tsp/router.hpp"

#include <cstdint>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

namespace {

city_tsp::Graph build_demo_map() {
    std::vector<std::string> names;
    names.reserve(14);
    for (std::uint32_t i = 0; i < 14U; ++i) {
        names.push_back("station_" + std::to_string(i));
    }
    city_tsp::Graph graph(std::move(names));

    // Solar system A: planets 0..3 and relay gate 10.
    graph.set_edge(0, 1, 3);
    graph.set_edge(1, 2, 4);
    graph.set_edge(2, 3, 5);
    graph.set_edge(0, 3, 12);
    graph.set_edge(10, 0, 6);
    graph.set_edge(10, 3, 7);
    graph.set_kind(10, city_tsp::NodeKind::RelayGate);

    // Solar system B: planets 4..7 and relay gate 11.
    graph.set_edge(4, 5, 2);
    graph.set_edge(5, 6, 3);
    graph.set_edge(6, 7, 4);
    graph.set_edge(4, 7, 11);
    graph.set_edge(11, 4, 5);
    graph.set_edge(11, 7, 6);
    graph.set_kind(11, city_tsp::NodeKind::RelayGate);

    // Solar system C: an off-corridor branch behind gate 12.
    graph.set_edge(8, 9, 2);
    graph.set_edge(12, 8, 4);
    graph.set_kind(12, city_tsp::NodeKind::RelayGate);

    // Backbone channels.
    graph.set_edge(10, 11, 20);
    graph.set_edge(11, 12, 90);

    // Orbiting satellites.
    graph.set_edge(13, 2, 1);
    return graph;
}

} // namespace

int main() {
    const city_tsp::Graph graph = build_demo_map();
    const city_tsp::Router router(graph);
    const city_tsp::RouteResult result = router.route(0, 7);

    std::cout << "status: " << city_tsp::to_string(result.status) << '\n'
              << "energy: " << result.energy << '\n'
              << "path:";
    for (const std::uint32_t node : result.path) {
        std::cout << ' ' << graph.name(node);
    }
    std::cout << "\nsystems: " << router.map().system_count()
              << ", pruned: " << result.stats.systems_pruned
              << ", woken: " << result.stats.systems_woken
              << ", expansions: " << result.stats.expanded_nodes
              << "\npacket bytes: " << result.packet.size() << '\n';

    for (std::size_t sid = 0; sid < router.map().system_count(); ++sid) {
        std::cout << "system " << sid << " forward="
                  << city_tsp::to_string(result.forward_systems[sid])
                  << " backward="
                  << city_tsp::to_string(result.backward_systems[sid]) << '\n';
    }
    return result.success() ? 0 : 1;
}
