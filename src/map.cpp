#include "city_tsp/map.hpp"

#include "city_tsp/thread_pool.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <queue>
#include <stdexcept>
#include <utility>
#include <vector>

namespace city_tsp {
namespace {

using DistEntry = std::pair<std::uint64_t, std::uint32_t>;
using DistQueue = std::priority_queue<DistEntry, std::vector<DistEntry>,
                                      std::greater<DistEntry>>;

constexpr std::uint64_t kInf = INF_COST;

} // namespace

RoutingMap::RoutingMap(const Graph& graph, MapOptions options)
    : graph_(&graph),
      options_(options),
      satellite_(graph.size(), 0),
      satellite_host_(graph.size(), NO_NODE),
      satellite_orbit_(graph.size(), 0),
      system_of_(graph.size(), -1),
      local_pos_(graph.size(), -1),
      gate_index_(graph.size(), -1) {}

RoutingMap RoutingMap::build(const Graph& graph, const MapOptions& options,
                             StarThreadPool* pool) {
    if (graph.size() == 0U) {
        throw std::invalid_argument("routing map: graph is empty");
    }
    if (options.max_cluster_size == 0U) {
        throw std::invalid_argument("routing map: max_cluster_size must be positive");
    }

    RoutingMap map(graph, options);
    const std::size_t n = graph.size();

    // 1. Classify satellites and gates. Relay gates are explicit, satellites
    //    are structural leaves whose host is a non-leaf node.
    std::vector<std::uint8_t> gate_flag(n, 0);
    for (std::uint32_t v = 0; v < static_cast<std::uint32_t>(n); ++v) {
        if (graph.kind(v) == NodeKind::RelayGate) {
            gate_flag[v] = 1;
            map.gates_.push_back(v);
            continue;
        }
        if (graph.kind(v) == NodeKind::Satellite && graph.degree(v) != 1U) {
            throw std::invalid_argument("routing map: a satellite must have degree 1");
        }
        if (graph.degree(v) == 1U) {
            const std::uint32_t host = graph.edges(v).front().to;
            if (graph.kind(v) == NodeKind::Satellite || graph.degree(host) > 1U) {
                map.satellite_[v] = 1;
                map.satellite_host_[v] = host;
                map.satellite_orbit_[v] = graph.weight(v, host);
            }
        }
    }
    if (map.gates_.empty()) {
        // No explicit gates: the whole non-satellite graph is one system.
    }
    for (std::size_t gi = 0; gi < map.gates_.size(); ++gi) {
        map.gate_index_[map.gates_[gi]] = static_cast<std::int32_t>(gi);
    }

    // A bounded, evenly spread landmark set keeps the per-query ALT
    // evaluation O(nodes * landmarks) instead of O(nodes * gates). Each
    // landmark sits in the middle of its bucket so a single landmark still
    // behaves like a central reference point. The full gate distance tables
    // remain available for local pruning decisions.
    constexpr std::size_t kMaxLandmarks = 1;
    const std::size_t landmark_total = std::min(map.gates_.size(), kMaxLandmarks);
    map.landmark_gates_.reserve(landmark_total);
    for (std::size_t k = 0; k < landmark_total; ++k) {
        const std::size_t gate = ((2U * k + 1U) * map.gates_.size()) /
                                 (2U * landmark_total);
        map.landmark_gates_.push_back(gate);
    }

    // 2. Connected components of ordinary planets (gates are excluded so a
    //    gateway belongs to exactly one local system).
    std::vector<std::int32_t> component(n, -1);
    std::vector<std::vector<std::uint32_t>> planet_components;
    for (std::uint32_t start = 0; start < static_cast<std::uint32_t>(n); ++start) {
        if (map.satellite_[start] != 0U || gate_flag[start] != 0U ||
            component[start] >= 0) {
            continue;
        }
        const std::int32_t id = static_cast<std::int32_t>(planet_components.size());
        planet_components.emplace_back();
        std::vector<std::uint32_t> stack{start};
        component[start] = id;
        while (!stack.empty()) {
            const std::uint32_t v = stack.back();
            stack.pop_back();
            planet_components.back().push_back(v);
            for (const Edge& edge : graph.edges(v)) {
                const std::uint32_t u = edge.to;
                if (map.satellite_[u] != 0U || gate_flag[u] != 0U) {
                    continue;
                }
                if (component[u] < 0) {
                    component[u] = id;
                    stack.push_back(u);
                }
            }
        }
        std::sort(planet_components.back().begin(), planet_components.back().end());
    }
    if (planet_components.empty()) {
        throw std::invalid_argument("routing map: no planets found");
    }

    // 3. Attach each gate to the unique planet component it serves locally.
    std::vector<std::vector<std::uint32_t>> gates_by_component(planet_components.size());
    for (const std::uint32_t gate : map.gates_) {
        std::int32_t assigned = -1;
        for (const Edge& edge : graph.edges(gate)) {
            const std::uint32_t u = edge.to;
            if (map.satellite_[u] != 0U || gate_flag[u] != 0U) {
                continue;
            }
            const std::int32_t comp = component[u];
            if (comp < 0) {
                continue;
            }
            if (assigned >= 0 && assigned != comp) {
                throw std::invalid_argument(
                    "routing map: a relay gate touches several solar systems");
            }
            assigned = comp;
        }
        if (assigned < 0) {
            throw std::invalid_argument(
                "routing map: a relay gate is not attached to any solar system");
        }
        gates_by_component[static_cast<std::size_t>(assigned)].push_back(gate);
    }

    // 4. Materialise systems and local index tables.
    map.systems_.reserve(planet_components.size());
    for (std::size_t comp = 0; comp < planet_components.size(); ++comp) {
        SolarSystemInfo info;
        info.planets = planet_components[comp];
        info.gates = gates_by_component[comp];
        info.nodes.reserve(info.planets.size() + info.gates.size());
        info.nodes.insert(info.nodes.end(), info.planets.begin(), info.planets.end());
        info.nodes.insert(info.nodes.end(), info.gates.begin(), info.gates.end());
        if (info.nodes.size() > options.max_cluster_size) {
            throw std::invalid_argument(
                "routing map: a solar system exceeds max_cluster_size");
        }

        const std::size_t sid = map.systems_.size();
        for (std::size_t li = 0; li < info.nodes.size(); ++li) {
            const std::uint32_t node = info.nodes[li];
            map.system_of_[node] = static_cast<std::int32_t>(sid);
            map.local_pos_[node] = static_cast<std::int32_t>(li);
        }
        for (const std::uint32_t gate : info.gates) {
            const auto gi = map.gate_index(gate);
            if (gi) {
                info.gate_indices.push_back(*gi);
            }
        }
        map.systems_.push_back(std::move(info));
    }

    // 5. Local all-pairs shortest paths inside every solar system. Systems are
    //    independent, so the expensive parts are spread over the pool.
    const auto compute_local = [&](std::size_t sid) {
        SolarSystemInfo& info = map.systems_[sid];
        const std::size_t m = info.nodes.size();
        info.dist.assign(m, std::vector<std::uint64_t>(m, kInf));
        info.next.assign(m, std::vector<std::uint32_t>(m, NO_NODE));
        for (std::size_t s = 0; s < m; ++s) {
            std::vector<std::uint64_t> dist(m, kInf);
            std::vector<std::int32_t> parent(m, -1);
            DistQueue queue;
            dist[s] = 0;
            queue.emplace(0, static_cast<std::uint32_t>(s));
            while (!queue.empty()) {
                const auto [d, index] = queue.top();
                queue.pop();
                if (d != dist[index]) {
                    continue;
                }
                const std::uint32_t u = info.nodes[index];
                for (const Edge& edge : graph.edges(u)) {
                    const std::uint32_t v = edge.to;
                    const std::int32_t pos = map.local_pos_[v];
                    if (pos < 0 || map.system_of_[v] != static_cast<std::int32_t>(sid)) {
                        continue;
                    }
                    const Weight w = edge.weight;
                    if (w == INF) {
                        continue;
                    }
                    const std::uint64_t candidate = d + w;
                    if (candidate < dist[static_cast<std::size_t>(pos)]) {
                        dist[static_cast<std::size_t>(pos)] = candidate;
                        parent[static_cast<std::size_t>(pos)] = static_cast<std::int32_t>(index);
                        queue.emplace(candidate, static_cast<std::uint32_t>(pos));
                    }
                }
            }
            info.dist[s] = dist;
            for (std::size_t t = 0; t < m; ++t) {
                if (dist[t] == kInf) {
                    continue;
                }
                if (t == s) {
                    info.next[s][t] = static_cast<std::uint32_t>(t);
                    continue;
                }
                std::int32_t cur = static_cast<std::int32_t>(t);
                while (cur >= 0 && parent[static_cast<std::size_t>(cur)] !=
                                       static_cast<std::int32_t>(s)) {
                    cur = parent[static_cast<std::size_t>(cur)];
                }
                if (cur >= 0) {
                    info.next[s][t] = static_cast<std::uint32_t>(cur);
                }
            }
        }
    };

    if (pool != nullptr && pool->size() > 1U && map.systems_.size() >= 16U) {
        pool->run_batch(
            map.systems_.size(),
            [&compute_local](unsigned, std::size_t sid) { compute_local(sid); });
    } else {
        for (std::size_t sid = 0; sid < map.systems_.size(); ++sid) {
            compute_local(sid);
        }
    }

    // 6. ALT landmark tables: distance from every relay gate to every node.
    //    Gate tables dominate cold-start time on large maps, so they are the
    //    main beneficiary of the worker pool.
    const auto compute_gate = [&](std::size_t gi) {
        std::vector<std::uint64_t>& dist = map.gate_dist_[gi];
        DistQueue queue;
        dist[map.gates_[gi]] = 0;
        queue.emplace(0, map.gates_[gi]);
        while (!queue.empty()) {
            const auto [d, u] = queue.top();
            queue.pop();
            if (d != dist[u]) {
                continue;
            }
            for (const Edge& edge : graph.edges(u)) {
                const std::uint32_t v = edge.to;
                if (map.satellite_[v] != 0U) {
                    continue;
                }
                const Weight w = edge.weight;
                if (w == INF) {
                    continue;
                }
                const std::uint64_t candidate = d + w;
                if (candidate < dist[v]) {
                    dist[v] = candidate;
                    queue.emplace(candidate, v);
                }
            }
        }
    };

    map.gate_dist_.assign(map.gates_.size(), std::vector<std::uint64_t>(n, kInf));
    if (pool != nullptr && pool->size() > 1U && map.gates_.size() >= 8U) {
        pool->run_batch(
            map.gates_.size(),
            [&compute_gate](unsigned, std::size_t gi) { compute_gate(gi); });
    } else {
        for (std::size_t gi = 0; gi < map.gates_.size(); ++gi) {
            compute_gate(gi);
        }
    }

    return map;
}

const SolarSystemInfo& RoutingMap::system(std::size_t id) const {
    if (id >= systems_.size()) {
        throw std::out_of_range("routing map: system id is out of range");
    }
    return systems_[id];
}

std::optional<std::size_t> RoutingMap::system_of(std::uint32_t node) const {
    if (static_cast<std::size_t>(node) >= system_of_.size()) {
        return std::nullopt;
    }
    if (satellite_[node] != 0U) {
        return std::nullopt;
    }
    const std::int32_t id = system_of_[node];
    if (id < 0) {
        return std::nullopt;
    }
    return static_cast<std::size_t>(id);
}

bool RoutingMap::is_satellite(std::uint32_t node) const {
    return static_cast<std::size_t>(node) < satellite_.size() &&
           satellite_[node] != 0U;
}

std::uint32_t RoutingMap::satellite_host(std::uint32_t satellite) const {
    if (!is_satellite(satellite)) {
        throw std::invalid_argument("routing map: node is not a satellite");
    }
    return satellite_host_[satellite];
}

Weight RoutingMap::satellite_orbit(std::uint32_t satellite) const {
    if (!is_satellite(satellite)) {
        throw std::invalid_argument("routing map: node is not a satellite");
    }
    return satellite_orbit_[satellite];
}

std::optional<std::size_t> RoutingMap::gate_index(std::uint32_t node) const {
    if (static_cast<std::size_t>(node) >= gate_index_.size()) {
        return std::nullopt;
    }
    const std::int32_t index = gate_index_[node];
    if (index < 0) {
        return std::nullopt;
    }
    return static_cast<std::size_t>(index);
}

std::uint64_t RoutingMap::gate_distance(std::size_t index, std::uint32_t node) const {
    if (index >= gate_dist_.size() ||
        static_cast<std::size_t>(node) >= gate_dist_[index].size()) {
        return kInf;
    }
    return gate_dist_[index][node];
}

const std::vector<std::uint64_t>& RoutingMap::gate_distances(
    std::size_t index) const {
    if (index >= gate_dist_.size()) {
        throw std::out_of_range("routing map: gate index is out of range");
    }
    return gate_dist_[index];
}

std::uint64_t RoutingMap::local_distance(std::uint32_t a, std::uint32_t b) const {
    if (static_cast<std::size_t>(a) >= system_of_.size() ||
        static_cast<std::size_t>(b) >= system_of_.size()) {
        return kInf;
    }
    if (satellite_[a] != 0U || satellite_[b] != 0U) {
        return kInf;
    }
    const std::int32_t sys = system_of_[a];
    if (sys < 0 || system_of_[b] != sys) {
        return kInf;
    }
    const std::int32_t la = local_pos_[a];
    const std::int32_t lb = local_pos_[b];
    if (la < 0 || lb < 0) {
        return kInf;
    }
    return systems_[static_cast<std::size_t>(sys)]
        .dist[static_cast<std::size_t>(la)][static_cast<std::size_t>(lb)];
}

std::vector<std::uint32_t> RoutingMap::local_path(std::uint32_t a,
                                                  std::uint32_t b) const {
    std::vector<std::uint32_t> path;
    if (local_distance(a, b) == kInf) {
        return path;
    }
    const std::int32_t sys = system_of_[a];
    const SolarSystemInfo& info = systems_[static_cast<std::size_t>(sys)];
    std::size_t pos = static_cast<std::size_t>(local_pos_[a]);
    const std::size_t goal = static_cast<std::size_t>(local_pos_[b]);
    path.push_back(info.nodes[pos]);
    while (pos != goal) {
        const std::uint32_t next_pos = info.next[pos][goal];
        if (next_pos == NO_NODE || next_pos >= info.nodes.size()) {
            path.clear();
            return path;
        }
        pos = static_cast<std::size_t>(next_pos);
        path.push_back(info.nodes[pos]);
    }
    return path;
}

} // namespace city_tsp
