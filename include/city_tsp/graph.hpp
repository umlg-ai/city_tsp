#pragma once

#include "city_tsp/types.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace city_tsp {

/// Undirected weighted graph backed by an adjacency matrix.
///
/// Vertices keep their original ids for the whole lifetime of the solver.
/// "Removing" a vertex only deactivates it, which makes it cheap to keep
/// packets and meta nodes addressed by the original city id.
class Graph {
public:
    explicit Graph(std::vector<std::string> names);

    [[nodiscard]] std::size_t size() const noexcept { return names_.size(); }
    [[nodiscard]] std::size_t active_count() const noexcept { return active_count_; }
    [[nodiscard]] const std::string& name(std::uint32_t v) const;
    [[nodiscard]] Weight weight(std::uint32_t a, std::uint32_t b) const;
    [[nodiscard]] bool has_edge(std::uint32_t a, std::uint32_t b) const noexcept;
    [[nodiscard]] bool is_removed(std::uint32_t v) const;
    [[nodiscard]] std::uint32_t degree(std::uint32_t v) const;

    [[nodiscard]] std::vector<std::uint32_t> active_vertices() const;
    [[nodiscard]] std::vector<std::uint32_t> neighbors(std::uint32_t v) const;
    [[nodiscard]] bool connected() const;
    [[nodiscard]] const std::vector<std::vector<Weight>>& matrix() const noexcept;

    void set_edge(std::uint32_t a, std::uint32_t b, Weight w);
    void remove_vertex(std::uint32_t v);

private:
    void require_vertex(std::uint32_t v) const;
    void require_active(std::uint32_t v) const;

    std::vector<std::string> names_;
    std::vector<std::vector<Weight>> matrix_;
    std::vector<bool> removed_;
    std::size_t active_count_ = 0;
};

} // namespace city_tsp
