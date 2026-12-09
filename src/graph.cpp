#include "city_tsp/graph.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace city_tsp {

Graph::Graph(std::vector<std::string> names)
    : names_(std::move(names)),
      matrix_(names_.size(), std::vector<Weight>(names_.size(), INF)),
      removed_(names_.size(), false),
      active_count_(names_.size()) {
    for (std::size_t i = 0; i < names_.size(); ++i) {
        matrix_[i][i] = 0;
    }
}

void Graph::require_vertex(std::uint32_t v) const {
    if (static_cast<std::size_t>(v) >= names_.size()) {
        throw std::out_of_range("city id is out of range");
    }
}

void Graph::require_active(std::uint32_t v) const {
    require_vertex(v);
    if (removed_[v]) {
        throw std::logic_error("city has already been collapsed");
    }
}

const std::string& Graph::name(std::uint32_t v) const {
    require_vertex(v);
    return names_[v];
}

Weight Graph::weight(std::uint32_t a, std::uint32_t b) const {
    require_vertex(a);
    require_vertex(b);
    return matrix_[a][b];
}

bool Graph::has_edge(std::uint32_t a, std::uint32_t b) const noexcept {
    if (static_cast<std::size_t>(a) >= names_.size() ||
        static_cast<std::size_t>(b) >= names_.size()) {
        return false;
    }
    return matrix_[a][b] != INF;
}

bool Graph::is_removed(std::uint32_t v) const {
    require_vertex(v);
    return removed_[v];
}

std::uint32_t Graph::degree(std::uint32_t v) const {
    require_active(v);
    std::uint32_t result = 0;
    const auto n = static_cast<std::uint32_t>(names_.size());
    for (std::uint32_t u = 0; u < n; ++u) {
        if (!removed_[u] && u != v && matrix_[v][u] != INF) {
            ++result;
        }
    }
    return result;
}

std::vector<std::uint32_t> Graph::active_vertices() const {
    std::vector<std::uint32_t> result;
    result.reserve(active_count_);
    const auto n = static_cast<std::uint32_t>(names_.size());
    for (std::uint32_t v = 0; v < n; ++v) {
        if (!removed_[v]) {
            result.push_back(v);
        }
    }
    return result;
}

std::vector<std::uint32_t> Graph::neighbors(std::uint32_t v) const {
    require_active(v);
    std::vector<std::uint32_t> result;
    const auto n = static_cast<std::uint32_t>(names_.size());
    for (std::uint32_t u = 0; u < n; ++u) {
        if (!removed_[u] && u != v && matrix_[v][u] != INF) {
            result.push_back(u);
        }
    }
    return result;
}

bool Graph::connected() const {
    if (active_count_ == 0) {
        return false;
    }

    std::vector<bool> seen(names_.size(), false);
    std::vector<std::uint32_t> stack;
    const auto start = active_vertices().front();
    seen[start] = true;
    stack.push_back(start);
    std::size_t visited = 0;

    while (!stack.empty()) {
        const std::uint32_t v = stack.back();
        stack.pop_back();
        ++visited;
        for (const std::uint32_t u : neighbors(v)) {
            if (!seen[u]) {
                seen[u] = true;
                stack.push_back(u);
            }
        }
    }
    return visited == active_count_;
}

const std::vector<std::vector<Weight>>& Graph::matrix() const noexcept {
    return matrix_;
}

void Graph::set_edge(std::uint32_t a, std::uint32_t b, Weight w) {
    require_vertex(a);
    require_vertex(b);
    if (a == b) {
        throw std::invalid_argument("self loops are not supported");
    }
    if (w == INF) {
        throw std::invalid_argument("INF cannot be used as a real edge weight");
    }
    matrix_[a][b] = w;
    matrix_[b][a] = w;
}

void Graph::remove_vertex(std::uint32_t v) {
    require_active(v);
    removed_[v] = true;
    --active_count_;
}

} // namespace city_tsp
