#pragma once

#include "city_tsp/graph.hpp"
#include "city_tsp/map.hpp"
#include "city_tsp/types.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace city_tsp {

struct RouteStats {
    std::size_t expanded_nodes = 0;
    std::size_t forward_expansions = 0;
    std::size_t backward_expansions = 0;
    std::size_t nodes_ignored = 0;
    std::size_t systems_woken = 0;
    std::size_t systems_pruned = 0;
    std::size_t systems_paused = 0;
    std::size_t meeting_updates = 0;
    std::size_t packet_bytes = 0;
    bool same_system = false;
};

struct RouteResult {
    RouteStatus status = RouteStatus::Invalid;
    std::uint64_t energy = 0;
    std::vector<std::uint32_t> path;
    std::string packet;
    std::vector<SystemActivity> forward_systems;
    std::vector<SystemActivity> backward_systems;
    RouteStats stats;
    std::string message;

    [[nodiscard]] bool success() const noexcept { return status == RouteStatus::Success; }
};

/// Hierarchical point-to-point router. The map is precomputed once in the
/// constructor; every route() call reuses the local shortest paths and the ALT
/// landmark tables.
class Router {
public:
    explicit Router(const Graph& graph, const MapOptions& options = {});

    [[nodiscard]] RouteResult route(std::uint32_t from, std::uint32_t to) const;
    [[nodiscard]] const RoutingMap& map() const noexcept { return map_; }
    [[nodiscard]] const Graph& graph() const noexcept { return graph_; }

private:
    const Graph& graph_;
    RoutingMap map_;
};

/// Convenience wrapper for a single query.
[[nodiscard]] RouteResult solve_route(const Graph& graph,
                                      std::uint32_t from,
                                      std::uint32_t to,
                                      const MapOptions& options = {});

} // namespace city_tsp
