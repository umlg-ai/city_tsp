#pragma once

#include "city_tsp/types.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace city_tsp {

/// One adjacency-list entry. Lists are kept sorted by `to`, which makes
/// weight lookups and edge insertion O(log degree).
struct Edge {
    std::uint32_t to = 0;
    Weight weight = INF;
};

/// Undirected weighted sparse graph.
///
/// The benchmark galaxy has 10 000 nodes. A dense 10 000 x 10 000 matrix would
/// cost ~400 MiB and make neighbour scans quadratic, so the graph stores sorted
/// adjacency lists while preserving the same public API.
class Graph {
public:
    explicit Graph(std::vector<std::string> names);

    /// Rebuilds a graph from already validated parts. Used by the `.smap`
    /// loader; throws `std::invalid_argument` when the adjacency is asymmetric
    /// or contains out-of-range nodes.
    [[nodiscard]] static Graph from_adjacency(
        std::vector<std::string> names,
        std::vector<std::vector<Edge>> adjacency,
        std::vector<NodeKind> kinds);

    [[nodiscard]] std::size_t size() const noexcept { return names_.size(); }
    [[nodiscard]] const std::string& name(std::uint32_t v) const;
    [[nodiscard]] Weight weight(std::uint32_t a, std::uint32_t b) const;
    [[nodiscard]] bool has_edge(std::uint32_t a, std::uint32_t b) const noexcept;
    [[nodiscard]] std::uint32_t degree(std::uint32_t v) const;
    [[nodiscard]] const std::vector<Edge>& edges(std::uint32_t v) const;
    [[nodiscard]] std::vector<std::uint32_t> neighbors(std::uint32_t v) const;
    [[nodiscard]] bool connected() const;

    [[nodiscard]] NodeKind kind(std::uint32_t v) const;
    void set_kind(std::uint32_t v, NodeKind kind);

    void set_edge(std::uint32_t a, std::uint32_t b, Weight w);

private:
    void require_vertex(std::uint32_t v) const;

    std::vector<std::string> names_;
    std::vector<std::vector<Edge>> adjacency_;
    std::vector<NodeKind> kinds_;
};

} // namespace city_tsp
