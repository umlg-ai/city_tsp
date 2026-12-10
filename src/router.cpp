#include "city_tsp/router.hpp"

#include "city_tsp/coroutine.hpp"
#include "city_tsp/scratchpad.hpp"
#include "city_tsp/thread_pool.hpp"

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

[[nodiscard]] std::size_t pick_system(WaveContext& context,
                                      std::uint64_t& top_f) {
    top_f = INF_COST;
    while (!context.system_f->empty()) {
        const SystemEntry entry = context.system_f->top();
        context.clean_system(entry.system);
        const SystemQueue& queue = (*context.queues)[entry.system];
        if (queue.empty()) {
            context.system_f->pop();
            continue;
        }
        if (queue.top().f != entry.f) {
            context.system_f->pop();
            continue;
        }
        top_f = entry.f;
        return entry.system;
    }
    return context.queues->size();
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

SearchScratchpad& local_scratchpad() {
    thread_local SearchScratchpad scratch;
    return scratch;
}

} // namespace

Router::Router(const Graph& graph, const MapOptions& options)
    : graph_(graph),
      pool_(graph.size() >= 512U ? std::make_unique<StarThreadPool>() : nullptr),
      map_(RoutingMap::build(graph, options, pool_.get())) {}

Router::Router(const Graph& graph, RoutingMap map)
    : graph_(graph), map_(std::move(map)) {
    if (&map_.graph() != &graph) {
        throw std::invalid_argument("router: map belongs to a different graph");
    }
}

Router::~Router() = default;

StarThreadPool& Router::ensure_pool() const {
    std::call_once(pool_once_, [this] {
        if (!pool_) {
            pool_ = std::make_unique<StarThreadPool>();
        }
    });
    return *pool_;
}

RouteResult Router::route(std::uint32_t from, std::uint32_t to) const {
    return route_impl(from, to, local_scratchpad(), RouteOptions{});
}

RouteResult Router::route(std::uint32_t from, std::uint32_t to,
                          const RouteOptions& options) const {
    return route_impl(from, to, local_scratchpad(), options);
}

RouteResult Router::route(std::uint32_t from, std::uint32_t to,
                          SearchScratchpad& scratch,
                          const RouteOptions& options) const {
    return route_impl(from, to, scratch, options);
}

std::vector<RouteResult> Router::route_batch(
    const std::vector<RouteRequest>& queries) const {
    std::vector<RouteResult> results(queries.size());
    if (queries.empty()) {
        return results;
    }
    StarThreadPool& pool = ensure_pool();
    pool.run_batch(queries.size(), [&](unsigned worker, std::size_t index) {
        results[index] = route_impl(queries[index].from, queries[index].to,
                                    pool.worker_scratchpad(worker),
                                    RouteOptions{});
    });
    return results;
}

RouteResult Router::route_impl(std::uint32_t from, std::uint32_t to,
                               SearchScratchpad& scratch,
                               const RouteOptions& options) const {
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

        // Generation stamps make this O(1); the scratchpad is reused across
        // queries on the same thread / pool worker.
        scratch.begin_query(n, system_count);

        if (from == to) {
            result.status = RouteStatus::Success;
            result.path = {from};
            result.message = "ok (zero-length route)";
            if (options.build_packet) {
                auto packet_coro = route_packet_coro("ROUTE", {from}, 0);
                if (!packet_coro.next()) {
                    throw std::runtime_error(
                        "route packet coroutine produced no packet");
                }
                result.packet = encode_packet(packet_coro.value());
                result.stats.packet_bytes = result.packet.size();
            }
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

            result.path = std::move(path);
            result.energy = total;
            if (options.build_packet) {
                auto packet_coro =
                    route_packet_coro("ROUTE", result.path, total);
                if (!packet_coro.next()) {
                    throw std::runtime_error(
                        "route packet coroutine produced no packet");
                }
                result.packet = encode_packet(packet_coro.value());
                result.stats.packet_bytes = result.packet.size();
            }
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

            // With several gateways an external shortcut may be cheaper. Any
            // optimal path that leaves and re-enters must use two distinct
            // gateways: leaving and returning through the same gateway would
            // contain a removable positive cycle. The exact gate-to-gate
            // distance tables therefore give a lower bound for every possible
            // detour. If the cheapest of those bounds already meets the local
            // distance, the local path is provably optimal.
            std::uint64_t external_lower = INF_COST;
            for (const std::size_t gate_a : local_info.gate_indices) {
                const std::uint32_t node_a = map_.gates()[gate_a];
                const std::uint64_t start_to_a = map_.local_distance(start, node_a);
                if (start_to_a == INF_COST) {
                    continue;
                }
                for (const std::size_t gate_b : local_info.gate_indices) {
                    if (gate_a == gate_b) {
                        continue;
                    }
                    const std::uint32_t node_b = map_.gates()[gate_b];
                    const std::uint64_t between = map_.gate_distance(gate_a, node_b);
                    const std::uint64_t b_to_target =
                        map_.local_distance(node_b, target);
                    if (between == INF_COST || b_to_target == INF_COST) {
                        continue;
                    }
                    external_lower = std::min(
                        external_lower,
                        sat_add(sat_add(start_to_a, between), b_to_target));
                }
            }
            if (external_lower >= local) {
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
        //    never woken by the wave coroutines. All marks are generation
        //    stamps, so nothing has to be cleared for the next query.
        std::size_t nodes_ignored = 0;
        std::size_t pruned_systems = 0;

        struct GateBound {
            std::size_t position = 0;
            std::uint64_t base = 0;
        };
        std::vector<GateBound> gate_bounds;
        gate_bounds.reserve(8);

        const auto can_ignore_system = [&](const SolarSystemInfo& info) {
            if (info.gates.empty()) {
                return false;
            }
            gate_bounds.clear();
            const std::size_t gate_begin = info.nodes.size() - info.gates.size();
            for (std::size_t g_pos = gate_begin; g_pos < info.nodes.size(); ++g_pos) {
                const auto gate = map_.gate_index(info.nodes[g_pos]);
                if (!gate) {
                    continue;
                }
                const std::uint64_t da = map_.gate_distance(*gate, start);
                const std::uint64_t db = map_.gate_distance(*gate, target);
                if (da == INF_COST || db == INF_COST) {
                    continue;
                }
                gate_bounds.push_back(GateBound{g_pos, sat_add(da, db)});
            }
            if (gate_bounds.empty()) {
                return false;
            }
            for (std::size_t u_pos = 0; u_pos < info.nodes.size(); ++u_pos) {
                std::uint64_t best = 0;
                for (const GateBound& gate : gate_bounds) {
                    const std::uint64_t local = info.dist[gate.position][u_pos];
                    if (local == INF_COST) {
                        continue;
                    }
                    const std::uint64_t penalty = sat_add(local, local);
                    if (gate.base != INF_COST && gate.base > penalty) {
                        best = std::max(best, gate.base - penalty);
                    }
                }
                if (best <= upper_bound) {
                    return false;
                }
            }
            return true;
        };

        struct LandmarkBound {
            const std::vector<std::uint64_t>* row = nullptr;
            std::uint64_t from_start = 0;
            std::uint64_t from_target = 0;
        };
        std::vector<LandmarkBound> landmarks;
        landmarks.reserve(map_.landmark_count());
        for (std::size_t li = 0; li < map_.landmark_count(); ++li) {
            const std::size_t gi = map_.landmark_gate(li);
            const std::uint64_t da = map_.gate_distance(gi, start);
            const std::uint64_t db = map_.gate_distance(gi, target);
            if (da == INF_COST || db == INF_COST) {
                continue;
            }
            landmarks.push_back(LandmarkBound{&map_.gate_distances(gi), da, db});
        }

        for (std::size_t sid = 0; sid < system_count; ++sid) {
            const SolarSystemInfo& info = map_.system(sid);
            if (sid != *start_system && sid != *target_system &&
                can_ignore_system(info)) {
                for (const std::uint32_t node : info.nodes) {
                    scratch.ignore_node(node);
                    ++nodes_ignored;
                }
                scratch.ignore_system(sid);
                ++pruned_systems;
                continue;
            }

            for (const std::uint32_t node : info.nodes) {
                std::uint64_t best_start = 0;
                std::uint64_t best_target = 0;
                for (const LandmarkBound& landmark : landmarks) {
                    const std::uint64_t d = (*landmark.row)[node];
                    if (d == INF_COST) {
                        continue;
                    }
                    const std::uint64_t diff_start =
                        landmark.from_start > d ? landmark.from_start - d
                                                : d - landmark.from_start;
                    const std::uint64_t diff_target =
                        landmark.from_target > d ? landmark.from_target - d
                                                 : d - landmark.from_target;
                    best_start = std::max(best_start, diff_start);
                    best_target = std::max(best_target, diff_target);
                }
                scratch.h_backward[node] = best_start;
                scratch.h_forward[node] = best_target;
                if (node != start && node != target &&
                    sat_add(best_start, best_target) > upper_bound) {
                    scratch.ignore_node(node);
                    ++nodes_ignored;
                }
            }

            if (sid != *start_system && sid != *target_system) {
                bool all_pruned = true;
                for (const std::uint32_t node : info.nodes) {
                    if (!scratch.node_ignored(node)) {
                        all_pruned = false;
                        break;
                    }
                }
                if (all_pruned) {
                    scratch.ignore_system(sid);
                    ++pruned_systems;
                }
            }
        }
        result.stats.nodes_ignored = nodes_ignored;

        scratch.visible_systems.clear();
        scratch.visible_systems.reserve(system_count);
        for (std::size_t sid = 0; sid < system_count; ++sid) {
            if (!scratch.system_ignored(sid)) {
                scratch.visible_systems.push_back(sid);
            }
        }

        WaveContext forward;
        forward.direction = WaveDirection::Forward;
        forward.graph = &graph_;
        forward.map = &map_;
        forward.origin = target;
        forward.upper_bound = upper_bound;
        forward.heuristic_table = &scratch.h_forward;
        forward.g = scratch.g_forward.data();
        forward.parent = scratch.parent_forward.data();
        forward.closed = scratch.node_state_forward.data();
        forward.activity = scratch.system_state_forward.data();
        forward.ignored_node = scratch.ignored_node.data();
        forward.ignored_system = scratch.ignored_system.data();
        forward.node_stamp = scratch.node_stamp_forward.data();
        forward.generation = scratch.generation;
        forward.queues = &scratch.queues_forward;
        forward.system_f = &scratch.system_f_forward;
        forward.open_by_g = &scratch.open_forward;

        WaveContext backward;
        backward.direction = WaveDirection::Backward;
        backward.graph = &graph_;
        backward.map = &map_;
        backward.origin = start;
        backward.upper_bound = upper_bound;
        backward.heuristic_table = &scratch.h_backward;
        backward.g = scratch.g_backward.data();
        backward.parent = scratch.parent_backward.data();
        backward.closed = scratch.node_state_backward.data();
        backward.activity = scratch.system_state_backward.data();
        backward.ignored_node = scratch.ignored_node.data();
        backward.ignored_system = scratch.ignored_system.data();
        backward.node_stamp = scratch.node_stamp_backward.data();
        backward.generation = scratch.generation;
        backward.queues = &scratch.queues_backward;
        backward.system_f = &scratch.system_f_backward;
        backward.open_by_g = &scratch.open_backward;

        for (std::size_t sid = 0; sid < system_count; ++sid) {
            if (scratch.system_ignored(sid)) {
                forward.activity[sid] = SystemActivity::Ignored;
                backward.activity[sid] = SystemActivity::Ignored;
            } else {
                forward.activity[sid] = SystemActivity::Unvisited;
                backward.activity[sid] = SystemActivity::Unvisited;
            }
        }

        forward.g[start] = 0;
        forward.parent[start] = NO_NODE;
        forward.closed[start] = 0;
        forward.mark_visited(start);
        forward.activity[*start_system] = SystemActivity::Active;
        forward.push(start, 0);

        backward.g[target] = 0;
        backward.parent[target] = NO_NODE;
        backward.closed[target] = 0;
        backward.mark_visited(target);
        backward.activity[*target_system] = SystemActivity::Active;
        backward.push(target, 0);

        std::vector<std::optional<Generator<WaveEvent>>> forward_generators(system_count);
        std::vector<std::optional<Generator<WaveEvent>>> backward_generators(system_count);
        for (const std::size_t sid : scratch.visible_systems) {
            forward_generators[sid].emplace(wave_coro(forward, sid));
            backward_generators[sid].emplace(wave_coro(backward, sid));
        }

        std::uint64_t mu = INF_COST;
        std::uint32_t meeting = NO_NODE;
        std::size_t meeting_updates = 0;

        const auto update_meeting = [&](std::uint32_t node) {
            if (!forward.visited(node) || !backward.visited(node)) {
                return;
            }
            const std::uint64_t candidate = sat_add(forward.g[node], backward.g[node]);
            if (candidate < mu) {
                mu = candidate;
                meeting = node;
                ++meeting_updates;
            }
        };

        // Start every non-ignored coroutine. Systems without work stop in
        // co_await (Paused); the source and target systems emit one expansion.
        for (const std::size_t sid : scratch.visible_systems) {
            if (forward_generators[sid]) {
                const ResumeOutcome outcome = resume_wave(*forward_generators[sid]);
                if (outcome.yielded) {
                    update_meeting(outcome.event.node);
                }
            }
            if (backward_generators[sid]) {
                const ResumeOutcome outcome = resume_wave(*backward_generators[sid]);
                if (outcome.yielded) {
                    update_meeting(outcome.event.node);
                }
            }
        }

        bool prefer_forward = true;
        for (;;) {
            std::uint64_t top_forward = INF_COST;
            std::uint64_t top_backward = INF_COST;
            const std::size_t sid_forward = pick_system(forward, top_forward);
            const std::size_t sid_backward = pick_system(backward, top_backward);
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

            const bool can_parallel =
                options.parallel_bidirectional &&
                top_forward != INF_COST && top_backward != INF_COST &&
                sid_forward < system_count && sid_backward < system_count &&
                forward_generators[sid_forward].has_value() &&
                backward_generators[sid_backward].has_value();
            if (can_parallel) {
                ResumeOutcome forward_outcome;
                ResumeOutcome backward_outcome;
                StarThreadPool& pool = ensure_pool();
                pool.run_batch(2, [&](unsigned, std::size_t index) {
                    if (index == 0) {
                        forward_outcome =
                            resume_wave(*forward_generators[sid_forward]);
                    } else {
                        backward_outcome =
                            resume_wave(*backward_generators[sid_backward]);
                    }
                });
                if (forward_outcome.yielded) {
                    update_meeting(forward_outcome.event.node);
                }
                if (backward_outcome.yielded) {
                    update_meeting(backward_outcome.event.node);
                }
                continue;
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

            auto& generators =
                go_forward ? forward_generators : backward_generators;
            const std::size_t sid = go_forward ? sid_forward : sid_backward;
            if (sid >= system_count || !generators[sid]) {
                break;
            }
            const ResumeOutcome outcome = resume_wave(*generators[sid]);
            if (outcome.yielded) {
                update_meeting(outcome.event.node);
            }
        }

        if (mu == INF_COST || meeting == NO_NODE) {
            if (same_system_fallback != INF_COST && !same_system_path.empty()) {
                result.stats.same_system = true;
                result.stats.systems_pruned = pruned_systems;
                result.stats.expanded_nodes =
                    forward.expansions + backward.expansions;
                finalise_path(std::move(same_system_path), same_system_fallback);
                result.forward_systems.assign(
                    forward.activity, forward.activity + system_count);
                result.backward_systems.assign(
                    backward.activity, backward.activity + system_count);
                return result;
            }
            result.status = RouteStatus::Unreachable;
            result.message = "route: no channel path between endpoints";
            result.forward_systems.assign(forward.activity,
                                          forward.activity + system_count);
            result.backward_systems.assign(backward.activity,
                                           backward.activity + system_count);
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
        result.forward_systems.assign(forward.activity,
                                      forward.activity + system_count);
        result.backward_systems.assign(backward.activity,
                                       backward.activity + system_count);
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
