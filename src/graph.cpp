#include "city_tsp/graph.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace city_tsp {
namespace {

void upsert_edge(std::vector<Edge>& list, std::uint32_t to, Weight weight) {
    const auto position = std::lower_bound(
        list.begin(), list.end(), to,
        [](const Edge& edge, std::uint32_t node) { return edge.to < node; });
    if (position != list.end() && position->to == to) {
        position->weight = weight;
        return;
    }
    list.insert(position, Edge{to, weight});
}

} // namespace

Graph::Graph(std::vector<std::string> names)
    : names_(std::move(names)),
      adjacency_(names_.size()),
      kinds_(names_.size(), NodeKind::Planet) {}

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
    if (a == b) {
        return 0;
    }
    const std::vector<Edge>& list = adjacency_[a];
    const auto position = std::lower_bound(
        list.begin(), list.end(), b,
        [](const Edge& edge, std::uint32_t node) { return edge.to < node; });
    if (position != list.end() && position->to == b) {
        return position->weight;
    }
    return INF;
}

bool Graph::has_edge(std::uint32_t a, std::uint32_t b) const noexcept {
    if (static_cast<std::size_t>(a) >= names_.size() ||
        static_cast<std::size_t>(b) >= names_.size()) {
        return false;
    }
    if (a == b) {
        return true;
    }
    const std::vector<Edge>& list = adjacency_[a];
    const auto position = std::lower_bound(
        list.begin(), list.end(), b,
        [](const Edge& edge, std::uint32_t node) { return edge.to < node; });
    return position != list.end() && position->to == b;
}

std::uint32_t Graph::degree(std::uint32_t v) const {
    require_vertex(v);
    return static_cast<std::uint32_t>(adjacency_[v].size());
}

const std::vector<Edge>& Graph::edges(std::uint32_t v) const {
    require_vertex(v);
    return adjacency_[v];
}

std::vector<std::uint32_t> Graph::neighbors(std::uint32_t v) const {
    const std::vector<Edge>& adjacency = edges(v);
    std::vector<std::uint32_t> result;
    result.reserve(adjacency.size());
    for (const Edge& edge : adjacency) {
        result.push_back(edge.to);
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
        for (const Edge& edge : adjacency_[v]) {
            if (!seen[edge.to]) {
                seen[edge.to] = true;
                stack.push_back(edge.to);
            }
        }
    }
    return visited == names_.size();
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
    upsert_edge(adjacency_[a], b, w);
    upsert_edge(adjacency_[b], a, w);
}

} // namespace city_tsp
