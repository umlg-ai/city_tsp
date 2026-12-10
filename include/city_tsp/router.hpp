#pragma once

#include "city_tsp/graph.hpp"
#include "city_tsp/map.hpp"
#include "city_tsp/types.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace city_tsp {

class StarThreadPool;
struct SearchScratchpad;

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

/// Optional per-query switches.
struct RouteOptions {
    /// Encode the final LEB128 packet once the meeting point is known. The
    /// search itself only stores parent indices, never partial packets.
    bool build_packet = true;
    /// Resume the forward and backward waves on two pool workers for far
    /// inter-system queries. Batch routing always uses the sequential loop.
    bool parallel_bidirectional = false;
};

struct RouteRequest {
    std::uint32_t from = 0;
    std::uint32_t to = 0;
};

/// Hierarchical point-to-point router. The map is precomputed once in the
/// constructor; every route() call reuses the local shortest paths and the ALT
/// landmark tables. Per-query scratch state is generation-stamped, so no O(N)
/// clearing is needed between queries.
class Router {
public:
    explicit Router(const Graph& graph, const MapOptions& options = {});

    /// Wraps an already precomputed map (for example one loaded from `.smap`).
    /// `map.graph()` must refer to `graph`.
    Router(const Graph& graph, RoutingMap map);

    ~Router();

    Router(const Router&) = delete;
    Router& operator=(const Router&) = delete;

    [[nodiscard]] RouteResult route(std::uint32_t from, std::uint32_t to) const;
    [[nodiscard]] RouteResult route(std::uint32_t from, std::uint32_t to,
                                    const RouteOptions& options) const;
    [[nodiscard]] RouteResult route(std::uint32_t from, std::uint32_t to,
                                    SearchScratchpad& scratch,
                                    const RouteOptions& options = {}) const;

    /// Runs all requests through the worker pool. Results keep the input order.
    [[nodiscard]] std::vector<RouteResult> route_batch(
        const std::vector<RouteRequest>& queries) const;

    [[nodiscard]] const RoutingMap& map() const noexcept { return map_; }
    [[nodiscard]] const Graph& graph() const noexcept { return graph_; }

private:
    [[nodiscard]] RouteResult route_impl(std::uint32_t from, std::uint32_t to,
                                         SearchScratchpad& scratch,
                                         const RouteOptions& options) const;
    [[nodiscard]] StarThreadPool& ensure_pool() const;

    const Graph& graph_;
    mutable std::unique_ptr<StarThreadPool> pool_;
    mutable std::once_flag pool_once_;
    RoutingMap map_;
};

/// Convenience wrapper for a single query.
[[nodiscard]] RouteResult solve_route(const Graph& graph,
                                      std::uint32_t from,
                                      std::uint32_t to,
                                      const MapOptions& options = {});

} // namespace city_tsp
