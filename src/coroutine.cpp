#include "city_tsp/coroutine.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace city_tsp {

std::uint64_t WaveContext::heuristic(std::uint32_t node) const {
    if (heuristic_table != nullptr) {
        return (*heuristic_table)[node];
    }
    if (map == nullptr) {
        return 0;
    }
    std::uint64_t best = 0;
    for (std::size_t li = 0; li < map->landmark_count(); ++li) {
        const std::size_t gi = map->landmark_gate(li);
        const std::uint64_t origin_distance = map->gate_distance(gi, origin);
        const std::uint64_t node_distance = map->gate_distance(gi, node);
        if (origin_distance == INF_COST || node_distance == INF_COST) {
            continue;
        }
        const std::uint64_t diff = origin_distance > node_distance
                                       ? origin_distance - node_distance
                                       : node_distance - origin_distance;
        best = std::max(best, diff);
    }
    return best;
}

void WaveContext::push(std::uint32_t node, std::uint64_t g_value) {
    if (map == nullptr) {
        return;
    }
    const auto system_id = map->system_of(node);
    if (!system_id) {
        return;
    }
    if (node_ignored(node) || system_ignored(*system_id)) {
        return;
    }
    const std::uint64_t h = heuristic(node);
    if (h > upper_bound || g_value > upper_bound - h) {
        return;
    }
    const std::uint64_t f = g_value + h;
    if (f > upper_bound) {
        return;
    }
    (*queues)[*system_id].push(QueueEntry{f, g_value, node});
    system_f->push(SystemEntry{f, *system_id});
    open_by_g->push(GEntry{g_value, node});
}

void WaveContext::clean_system(std::size_t sid) {
    SystemQueue& queue = (*queues)[sid];
    while (!queue.empty()) {
        const QueueEntry& top = queue.top();
        if (top.g == g[top.node] && closed[top.node] == 0U) {
            break;
        }
        queue.pop();
    }
}

void WaveContext::clean() {
    while (!open_by_g->empty()) {
        const GEntry& top = open_by_g->top();
        if (top.g == g[top.node] && closed[top.node] == 0U) {
            break;
        }
        open_by_g->pop();
    }
}

std::uint64_t WaveContext::min_f() {
    while (!system_f->empty()) {
        const SystemEntry entry = system_f->top();
        clean_system(entry.system);
        if ((*queues)[entry.system].empty()) {
            system_f->pop();
            continue;
        }
        if ((*queues)[entry.system].top().f != entry.f) {
            system_f->pop();
            continue;
        }
        return entry.f;
    }
    return INF_COST;
}

std::uint64_t WaveContext::min_g() {
    clean();
    if (open_by_g->empty()) {
        return INF_COST;
    }
    return open_by_g->top().g;
}

bool WaveContext::has_open() {
    clean();
    return !open_by_g->empty();
}

Generator<WaveEvent> wave_coro(WaveContext& context, std::size_t system) {
    for (;;) {
        SystemQueue& queue = (*context.queues)[system];
        while (!queue.empty()) {
            const QueueEntry& top = queue.top();
            if (top.g == context.g[top.node] && context.closed[top.node] == 0U) {
                break;
            }
            queue.pop();
        }

        if (queue.empty()) {
            context.activity[system] = SystemActivity::Paused;
            co_await pause_coroutine();
            if (context.activity[system] == SystemActivity::Closed) {
                co_return;
            }
            continue;
        }

        const QueueEntry entry = queue.top();
        queue.pop();
        if (entry.g != context.g[entry.node] || context.closed[entry.node] != 0U) {
            continue;
        }

        context.closed[entry.node] = 1;
        context.activity[system] = SystemActivity::Active;
        ++context.expansions;

        for (const Edge& edge : context.graph->edges(entry.node)) {
            const std::uint32_t neighbour = edge.to;
            if (context.map->is_satellite(neighbour)) {
                continue;
            }
            if (context.node_ignored(neighbour)) {
                continue;
            }
            const auto neighbour_system = context.map->system_of(neighbour);
            if (!neighbour_system || context.system_ignored(*neighbour_system)) {
                continue;
            }
            const Weight weight = edge.weight;
            if (weight == INF) {
                continue;
            }
            const std::uint64_t candidate = entry.g + weight;
            if (context.visited(neighbour) && candidate >= context.g[neighbour]) {
                continue;
            }
            if (!context.visited(neighbour)) {
                context.mark_visited(neighbour);
                context.closed[neighbour] = 0;
            }
            context.g[neighbour] = candidate;
            context.parent[neighbour] = entry.node;
            context.push(neighbour, candidate);
            if (*neighbour_system != system &&
                context.activity[*neighbour_system] == SystemActivity::Paused) {
                context.activity[*neighbour_system] = SystemActivity::Active;
                ++context.wakes;
            }
        }

        co_yield WaveEvent{WaveEvent::Kind::Expanded, context.direction, system,
                           entry.node, entry.g, entry.f};
    }
}

Generator<RoutePacket> route_packet_coro(std::string label,
                                         std::vector<std::uint32_t> path,
                                         std::uint64_t energy) {
    RoutePacket packet;
    packet.closed = false;
    packet.cost = energy;

    RouteNode meta = RouteNode::make_meta(std::move(label));
    meta.children.reserve(path.size());
    for (const std::uint32_t node : path) {
        meta.children.push_back(RouteNode::make_city(node));
    }
    packet.nodes.push_back(std::move(meta));

    co_yield std::move(packet);
}

} // namespace city_tsp
