#include "city_tsp/graph.hpp"

#include <stdexcept>
#include <utility>

namespace city_tsp {

Graph::Graph(std::vector<std::string> names)
    : names_(std::move(names)),
      matrix_(names_.size(), std::vector<Weight>(names_.size(), INF)),
      kinds_(names_.size(), NodeKind::Planet) {
    for (std::size_t i = 0; i < names_.size(); ++i) {
        matrix_[i][i] = 0;
    }
}

void Graph::require_vertex(std::uint32_t v) const {
    if (static_cast<std::size_t>(v) >= names_.size()) {
        throw std::out_of_range("node id is out of range");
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

std::uint32_t Graph::degree(std::uint32_t v) const {
    require_vertex(v);
    std::uint32_t result = 0;
    const auto n = static_cast<std::uint32_t>(names_.size());
    for (std::uint32_t u = 0; u < n; ++u) {
        if (u != v && matrix_[v][u] != INF) {
            ++result;
        }
    }
    return result;
}

std::vector<std::uint32_t> Graph::neighbors(std::uint32_t v) const {
    require_vertex(v);
    std::vector<std::uint32_t> result;
    const auto n = static_cast<std::uint32_t>(names_.size());
    for (std::uint32_t u = 0; u < n; ++u) {
        if (u != v && matrix_[v][u] != INF) {
            result.push_back(u);
        }
    }
    return result;
}

bool Graph::connected() const {
    if (names_.empty()) {
        return false;
    }

    std::vector<bool> seen(names_.size(), false);
    std::vector<std::uint32_t> stack;
    seen[0] = true;
    stack.push_back(0);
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
    return visited == names_.size();
}

const std::vector<std::vector<Weight>>& Graph::matrix() const noexcept {
    return matrix_;
}

NodeKind Graph::kind(std::uint32_t v) const {
    require_vertex(v);
    return kinds_[v];
}

void Graph::set_kind(std::uint32_t v, NodeKind node_kind) {
    require_vertex(v);
    kinds_[v] = node_kind;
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

} // namespace city_tsp
