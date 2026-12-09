#pragma once

#include "city_tsp/types.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace city_tsp {

/// Undirected weighted graph backed by a dense adjacency matrix.
///
/// The matrix is the single source of truth for jump energy: missing channels
/// hold INF. Node roles are stored alongside the matrix so the routing map can
/// classify satellites, planets and relay gates once, at map build time.
class Graph {
public:
    explicit Graph(std::vector<std::string> names);

    [[nodiscard]] std::size_t size() const noexcept { return names_.size(); }
    [[nodiscard]] const std::string& name(std::uint32_t v) const;
    [[nodiscard]] Weight weight(std::uint32_t a, std::uint32_t b) const;
    [[nodiscard]] bool has_edge(std::uint32_t a, std::uint32_t b) const noexcept;
    [[nodiscard]] std::uint32_t degree(std::uint32_t v) const;
    [[nodiscard]] std::vector<std::uint32_t> neighbors(std::uint32_t v) const;
    [[nodiscard]] bool connected() const;
    [[nodiscard]] const std::vector<std::vector<Weight>>& matrix() const noexcept;

    [[nodiscard]] NodeKind kind(std::uint32_t v) const;
    void set_kind(std::uint32_t v, NodeKind kind);

    void set_edge(std::uint32_t a, std::uint32_t b, Weight w);

private:
    void require_vertex(std::uint32_t v) const;

    std::vector<std::string> names_;
    std::vector<std::vector<Weight>> matrix_;
    std::vector<NodeKind> kinds_;
};

} // namespace city_tsp
