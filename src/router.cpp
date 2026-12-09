#include "city_tsp/router.hpp"

#include "city_tsp/coroutine.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace city_tsp {
namespace {

[[nodiscard]] std::uint64_t sat_add(std::uint64_t a, std::uint64_t b) noexcept {
    if (a >= INF_COST || b >= INF_COST || a > INF_COST - b) {
        return INF_COST;
    }
    return a + b;
}

/// ALT triangle-inequality lower bound between two nodes.
[[nodiscard]] std::uint64_t alt_lower_bound(const RoutingMap& map,
                                            std::uint32_t a,
                                            std::uint32_t b) {
    std::uint64_t best = 0;
    for (std::size_t gi = 0; gi < map.gate_count(); ++gi) {
        const std::uint64_t da = map.gate_distance(gi, a);
        const std::uint64_t db = map.gate_distance(gi, b);
        if (da == INF_COST || db == INF_COST) {
            continue;
        }
        const std::uint64_t diff = da > db ? da - db : db - da;
        best = std::max(best, diff);
    }
    return best;
}

[[nodiscard]] std::uint64_t path_energy(const Graph& graph,
                                        const std::vector<std::uint32_t>& path) {
    std::uint64_t total = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const Weight weight = graph.weight(path[i - 1U], path[i]);
        if (weight == INF) {
            return INF_COST;
        }
        total = sat_add(total, weight);
    }
    return total;
}

[[nodiscard]] std::size_t pick_system(WaveContext& context) {
    context.clean();
    std::uint64_t best = INF_COST;
    std::size_t chosen = context.queues.size();
    for (std::size_t sid = 0; sid < context.queues.size(); ++sid) {
        const SystemQueue& queue = context.queues[sid];
        if (queue.empty()) {
            continue;
        }
        if (queue.top().f < best) {
            best = queue.top().f;
            chosen = sid;
        }
    }
    return chosen;
}

struct ResumeOutcome {
    bool yielded = false;
    WaveEvent event{};
};

[[nodiscard]] ResumeOutcome resume_wave(Generator<WaveEvent>& generator) {
    const std::uint64_t before = generator.yield_count();
    generator.resume();
    ResumeOutcome outcome;
    if (!generator.done() && generator.yield_count() != before) {
        outcome.yielded = true;
        outcome.event = generator.value();
    }
    return outcome;
}

void mark_same_system_activity(std::vector<SystemActivity>& activity,
                               std::size_t active_system) {
    for (std::size_t sid = 0; sid < activity.size(); ++sid) {
        activity[sid] = sid == active_system ? SystemActivity::Closed
                                             : SystemActivity::Ignored;
    }
}

} // namespace

Router::Router(const Graph& graph, const MapOptions& options)
    : graph_(graph), map_(RoutingMap::build(graph, options)) {}

RouteResult Router::route(std::uint32_t from, std::uint32_t to) const {
    RouteResult result;
    const std::size_t n = graph_.size();
    const std::size_t system_count = map_.system_count();
    result.forward_systems.assign(system_count, SystemActivity::Unvisited);
    result.backward_systems.assign(system_count, SystemActivity::Unvisited);

    try {
        if (static_cast<std::size_t>(from) >= n ||
            static_cast<std::size_t>(to) >= n) {
            result.status = RouteStatus::Invalid;
            result.message = "route: endpoint is out of range";
            return result;
        }

        if (from == to) {
            auto packet_coro = route_packet_coro("ROUTE", {from}, 0);
            if (!packet_coro.next()) {
                throw std::runtime_error("route packet coroutine produced no packet");
            }
            result.status = RouteStatus::Success;
            result.path = {from};
            result.packet = encode_packet(packet_coro.value());
            result.stats.packet_bytes = result.packet.size();
            result.message = "ok (zero-length route)";
            return result;
        }

        // 1. Shift satellite endpoints onto their host planets and remember
        //    the orbital energy that must be added back to the final route.
        std::uint32_t start = from;
        std::uint32_t target = to;
        Weight prefix_orbit = 0;
        Weight suffix_orbit = 0;
        if (map_.is_satellite(start)) {
            prefix_orbit = map_.satellite_orbit(start);
            start = map_.satellite_host(start);
        }
        if (map_.is_satellite(target)) {
            suffix_orbit = map_.satellite_orbit(target);
            target = map_.satellite_host(target);
        }

        const auto start_system = map_.system_of(start);
        const auto target_system = map_.system_of(target);
        if (!start_system || !target_system) {
            result.status = RouteStatus::Unreachable;
            result.message = "route: endpoint is not part of any solar system";
            return result;
        }

        const auto finalise_path = [&](std::vector<std::uint32_t> path,
                                       std::uint64_t energy) {
            if (!map_.is_satellite(from)) {
                // path already begins at start
            } else {
                path.insert(path.begin(), from);
            }
            if (map_.is_satellite(to)) {
                path.push_back(to);
            }

            const std::uint64_t orbit_energy = sat_add(prefix_orbit, suffix_orbit);
            const std::uint64_t total = sat_add(energy, orbit_energy);
            if (path_energy(graph_, path) != total) {
                throw std::runtime_error("route: reconstructed energy mismatch");
            }

            auto packet_coro = route_packet_coro("ROUTE", path, total);
            if (!packet_coro.next()) {
                throw std::runtime_error("route packet coroutine produced no packet");
            }
            const RoutePacket packet = packet_coro.value();
            result.packet = encode_packet(packet);
            result.path = std::move(path);
            result.energy = total;
            result.stats.packet_bytes = result.packet.size();
            result.status = RouteStatus::Success;
            result.message = "ok";
        };

        // 2. Inside one solar system the local hierarchy is used directly when
        //    the system has at most one gateway: other systems are never
        //    woken. With two or more gateways the local distance is only an
        //    initial upper bound, because a cheaper A -> G1 -> ... -> G2 -> B
        //    detour through external systems may exist.
        std::uint64_t same_system_fallback = INF_COST;
        std::vector<std::uint32_t> same_system_path;
        if (*start_system == *target_system) {
            const std::uint64_t local = map_.local_distance(start, target);
            if (local == INF_COST) {
                result.status = RouteStatus::Unreachable;
                result.message = "route: local system is disconnected";
                return result;
            }
            std::vector<std::uint32_t> path = map_.local_path(start, target);
            if (path.empty()) {
                result.status = RouteStatus::Unreachable;
                result.message = "route: local path reconstruction failed";
                return result;
            }
            const SolarSystemInfo& local_info = map_.system(*start_system);
            if (local_info.gates.size() <= 1U) {
                mark_same_system_activity(result.forward_systems, *start_system);
                mark_same_system_activity(result.backward_systems, *start_system);
                result.stats.same_system = true;
                result.stats.systems_pruned =
                    system_count == 0U ? 0U : system_count - 1U;
                finalise_path(std::move(path), local);
                return result;
            }
            same_system_fallback = local;
            same_system_path = std::move(path);
        }

        // 3. Corridor bound from a direct backbone flight. For a same-system
        //    query with two gateways, the local path is a valid upper bound.
        std::uint64_t upper_bound = same_system_fallback;
        const SolarSystemInfo& start_info = map_.system(*start_system);
        const SolarSystemInfo& target_info = map_.system(*target_system);
        for (const std::size_t gate_a : start_info.gate_indices) {
            const std::uint64_t local_a =
                map_.local_distance(start, map_.gates()[gate_a]);
            if (local_a == INF_COST) {
                continue;
            }
            for (const std::size_t gate_b : target_info.gate_indices) {
                const std::uint64_t local_b =
                    map_.local_distance(target, map_.gates()[gate_b]);
                const std::uint64_t backbone =
                    map_.gate_distance(gate_a, map_.gates()[gate_b]);
                const std::uint64_t candidate =
                    sat_add(sat_add(local_a, backbone), local_b);
                upper_bound = std::min(upper_bound, candidate);
            }
        }
        if (upper_bound == INF_COST) {
            result.status = RouteStatus::Unreachable;
            result.message = "route: no backbone channel between solar systems";
            return result;
        }

        // 4. Mark nodes and whole systems that cannot belong to a corridor no
        //    longer than the direct-flight upper bound. Ignored systems are
        //    never woken by the wave coroutines.
        std::vector<std::uint8_t> ignored_node(n, 0);
        std::vector<std::uint8_t> ignored_system(system_count, 0);
        for (std::uint32_t node = 0; node < static_cast<std::uint32_t>(n); ++node) {
            if (map_.is_satellite(node) || node == start || node == target) {
                continue;
            }
            const std::uint64_t lower_a = alt_lower_bound(map_, start, node);
            const std::uint64_t lower_b = alt_lower_bound(map_, target, node);
            if (sat_add(lower_a, lower_b) > upper_bound) {
                ignored_node[node] = 1;
            }
        }

        std::size_t pruned_systems = 0;
        for (std::size_t sid = 0; sid < system_count; ++sid) {
            const SolarSystemInfo& info = map_.system(sid);
            bool all_ignored = true;
            for (const std::uint32_t node : info.nodes) {
                if (ignored_node[node] == 0U) {
                    all_ignored = false;
                    break;
                }
            }
            if (all_ignored && sid != *start_system && sid != *target_system) {
                ignored_system[sid] = 1;
                ++pruned_systems;
            }
        }

        WaveContext forward;
        forward.direction = WaveDirection::Forward;
        forward.graph = &graph_;
        forward.map = &map_;
        forward.origin = target;
        forward.upper_bound = upper_bound;
        forward.g.assign(n, INF_COST);
        forward.parent.assign(n, NO_NODE);
        forward.closed.assign(n, 0);
        forward.ignored_node = ignored_node;
        forward.ignored_system = ignored_system;
        forward.activity.assign(system_count, SystemActivity::Unvisited);
        forward.queues.resize(system_count);

        WaveContext backward;
        backward.direction = WaveDirection::Backward;
        backward.graph = &graph_;
        backward.map = &map_;
        backward.origin = start;
        backward.upper_bound = upper_bound;
        backward.g.assign(n, INF_COST);
        backward.parent.assign(n, NO_NODE);
        backward.closed.assign(n, 0);
        backward.ignored_node = ignored_node;
        backward.ignored_system = ignored_system;
        backward.activity.assign(system_count, SystemActivity::Unvisited);
        backward.queues.resize(system_count);

        for (std::size_t sid = 0; sid < system_count; ++sid) {
            if (ignored_system[sid] != 0U) {
                forward.activity[sid] = SystemActivity::Ignored;
                backward.activity[sid] = SystemActivity::Ignored;
            }
        }

        forward.g[start] = 0;
        forward.parent[start] = NO_NODE;
        forward.activity[*start_system] = SystemActivity::Active;
        forward.push(start, 0);

        backward.g[target] = 0;
        backward.parent[target] = NO_NODE;
        backward.activity[*target_system] = SystemActivity::Active;
        backward.push(target, 0);

        std::vector<std::optional<Generator<WaveEvent>>> forward_generators(system_count);
        std::vector<std::optional<Generator<WaveEvent>>> backward_generators(system_count);
        for (std::size_t sid = 0; sid < system_count; ++sid) {
            if (ignored_system[sid] == 0U) {
                forward_generators[sid].emplace(wave_coro(forward, sid));
                backward_generators[sid].emplace(wave_coro(backward, sid));
            }
        }

        std::uint64_t mu = INF_COST;
        std::uint32_t meeting = NO_NODE;
        std::size_t meeting_updates = 0;

        const auto scan_meetings = [&]() {
            for (std::uint32_t node = 0; node < static_cast<std::uint32_t>(n); ++node) {
                if (forward.g[node] == INF_COST || backward.g[node] == INF_COST) {
                    continue;
                }
                const std::uint64_t candidate = sat_add(forward.g[node], backward.g[node]);
                if (candidate < mu) {
                    mu = candidate;
                    meeting = node;
                    ++meeting_updates;
                }
            }
        };

        // Start every non-ignored coroutine. Systems without work stop in
        // co_await (Paused); the source and target systems emit one expansion.
        for (std::size_t sid = 0; sid < system_count; ++sid) {
            if (forward_generators[sid]) {
                const ResumeOutcome outcome = resume_wave(*forward_generators[sid]);
                if (outcome.yielded) {
                    scan_meetings();
                }
            }
            if (backward_generators[sid]) {
                const ResumeOutcome outcome = resume_wave(*backward_generators[sid]);
                if (outcome.yielded) {
                    scan_meetings();
                }
            }
        }

        bool prefer_forward = true;
        for (;;) {
            const std::uint64_t top_forward = forward.min_f();
            const std::uint64_t top_backward = backward.min_f();
            const bool forward_open = forward.has_open();
            const bool backward_open = backward.has_open();

            if (mu != INF_COST) {
                if (!forward_open || !backward_open) {
                    break;
                }
                const std::uint64_t min_forward = forward.min_g();
                const std::uint64_t min_backward = backward.min_g();
                if (min_forward != INF_COST && min_backward != INF_COST &&
                    mu <= sat_add(min_forward, min_backward)) {
                    // This stronger stack condition implies the required
                    // f-condition mu <= min f_forward + min f_backward.
                    break;
                }
            } else if (!forward_open || !backward_open) {
                break;
            }

            if (top_forward == INF_COST && top_backward == INF_COST) {
                break;
            }

            bool go_forward = true;
            if (top_forward == INF_COST) {
                go_forward = false;
            } else if (top_backward == INF_COST) {
                go_forward = true;
            } else if (top_forward == top_backward) {
                go_forward = prefer_forward;
                prefer_forward = !prefer_forward;
            } else {
                go_forward = top_forward < top_backward;
            }

            WaveContext& context = go_forward ? forward : backward;
            auto& generators = go_forward ? forward_generators : backward_generators;
            const std::size_t sid = pick_system(context);
            if (sid >= system_count || !generators[sid]) {
                break;
            }
            const ResumeOutcome outcome = resume_wave(*generators[sid]);
            if (outcome.yielded) {
                scan_meetings();
            }
        }

        if (mu == INF_COST || meeting == NO_NODE) {
            if (same_system_fallback != INF_COST && !same_system_path.empty()) {
                result.stats.same_system = true;
                result.stats.systems_pruned = pruned_systems;
                result.stats.expanded_nodes =
                    forward.expansions + backward.expansions;
                finalise_path(std::move(same_system_path), same_system_fallback);
                result.forward_systems = forward.activity;
                result.backward_systems = backward.activity;
                return result;
            }
            result.status = RouteStatus::Unreachable;
            result.message = "route: no channel path between endpoints";
            result.forward_systems = forward.activity;
            result.backward_systems = backward.activity;
            result.stats.systems_pruned = pruned_systems;
            result.stats.expanded_nodes = forward.expansions + backward.expansions;
            return result;
        }

        std::vector<std::uint32_t> path;
        {
            std::vector<std::uint32_t> reverse_path;
            std::uint32_t cursor = meeting;
            std::size_t guard = 0;
            for (;;) {
                reverse_path.push_back(cursor);
                if (cursor == start) {
                    break;
                }
                if (++guard > n) {
                    throw std::runtime_error("route: forward parent cycle");
                }
                const std::uint32_t parent = forward.parent[cursor];
                if (parent == NO_NODE) {
                    throw std::runtime_error("route: broken forward parent chain");
                }
                cursor = parent;
            }
            std::reverse(reverse_path.begin(), reverse_path.end());
            path = std::move(reverse_path);
        }
        {
            std::uint32_t cursor = backward.parent[meeting];
            std::size_t guard = 0;
            while (cursor != NO_NODE) {
                path.push_back(cursor);
                if (cursor == target) {
                    break;
                }
                if (++guard > n) {
                    throw std::runtime_error("route: backward parent cycle");
                }
                cursor = backward.parent[cursor];
            }
            if (path.back() != target) {
                throw std::runtime_error("route: broken backward parent chain");
            }
        }

        finalise_path(std::move(path), mu);

        result.stats.expanded_nodes = forward.expansions + backward.expansions;
        result.stats.forward_expansions = forward.expansions;
        result.stats.backward_expansions = backward.expansions;
        result.stats.systems_woken = forward.wakes + backward.wakes;
        result.stats.systems_pruned = pruned_systems;
        result.stats.meeting_updates = meeting_updates;
        result.stats.packet_bytes = result.packet.size();

        std::size_t paused = 0;
        for (std::size_t sid = 0; sid < system_count; ++sid) {
            if (forward.activity[sid] == SystemActivity::Paused) {
                ++paused;
            }
            if (backward.activity[sid] == SystemActivity::Paused) {
                ++paused;
            }
        }
        result.stats.systems_paused = paused;
        result.forward_systems = forward.activity;
        result.backward_systems = backward.activity;
        return result;
    } catch (const std::exception& error) {
        result.status = RouteStatus::Invalid;
        result.message = error.what();
        return result;
    }
}

RouteResult solve_route(const Graph& graph,
                        std::uint32_t from,
                        std::uint32_t to,
                        const MapOptions& options) {
    const Router router(graph, options);
    return router.route(from, to);
}

} // namespace city_tsp
