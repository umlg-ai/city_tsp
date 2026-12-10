#include "city_tsp/router.hpp"
#include "city_tsp/storage.hpp"
#include "city_tsp/thread_pool.hpp"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <queue>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using city_tsp::Edge;
using city_tsp::Graph;
using city_tsp::INF;
using city_tsp::INF_COST;
using city_tsp::NodeKind;
using city_tsp::RouteResult;
using city_tsp::SystemActivity;
using city_tsp::Weight;
using Clock = std::chrono::steady_clock;

constexpr std::uint32_t kNodes = 10'000;
constexpr std::size_t kSystems = 500;
constexpr std::uint32_t kSatellites = 2'000;
constexpr std::size_t kQueries = 1'000;
constexpr std::size_t kWarmup = 20;

struct SystemLayout {
    std::vector<std::uint32_t> planets;
    std::vector<std::uint32_t> gates;
};

struct Galaxy {
    Graph graph;
    std::vector<SystemLayout> systems;
    std::vector<std::uint32_t> satellites;
    std::size_t edge_count = 0;
};

struct Query {
    std::uint32_t from = 0;
    std::uint32_t to = 0;
    std::uint8_t kind = 0; ///< 0 = short, 1 = medium, 2 = long
};

struct ReferenceResult {
    std::uint64_t distance = INF_COST;
    std::size_t expansions = 0;
};

[[nodiscard]] ReferenceResult reference_dijkstra(const Graph& graph,
                                                 std::uint32_t from,
                                                 std::uint32_t to) {
    using Entry = std::pair<std::uint64_t, std::uint32_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    std::vector<std::uint64_t> dist(graph.size(), INF_COST);
    dist[from] = 0;
    queue.emplace(0, from);

    ReferenceResult result;
    while (!queue.empty()) {
        const auto [distance, node] = queue.top();
        queue.pop();
        if (distance != dist[node]) {
            continue;
        }
        ++result.expansions;
        if (node == to) {
            result.distance = distance;
            return result;
        }
        for (const Edge& edge : graph.edges(node)) {
            if (edge.weight == INF) {
                continue;
            }
            const std::uint64_t candidate = distance + edge.weight;
            if (candidate < dist[edge.to]) {
                dist[edge.to] = candidate;
                queue.emplace(candidate, edge.to);
            }
        }
    }
    result.distance = dist[to];
    return result;
}

class GalaxyBuilder {
public:
    GalaxyBuilder() : rng_(0xC17'75EEDULL) {}

    [[nodiscard]] Galaxy build() {
        std::vector<std::uint32_t> planet_counts(kSystems, 10U);
        std::vector<std::uint32_t> gate_counts(kSystems, 0U);
        std::uint32_t total_gates = 0;
        for (std::size_t i = 0; i < kSystems; ++i) {
            gate_counts[i] = (i % 2U == 0U) ? 1U : 2U;
            total_gates += gate_counts[i];
        }

        const std::uint32_t total_planets = kNodes - kSatellites - total_gates;
        std::uint32_t assigned = static_cast<std::uint32_t>(kSystems) * 10U;
        std::uint32_t remaining = total_planets - assigned;
        while (remaining > 0U) {
            const std::size_t index = static_cast<std::size_t>(rng_() % kSystems);
            if (planet_counts[index] < 16U) {
                ++planet_counts[index];
                --remaining;
            }
        }

        std::vector<std::string> names(kNodes);
        std::vector<SystemLayout> systems(kSystems);
        std::uint32_t next = 0;
        for (std::size_t i = 0; i < kSystems; ++i) {
            SystemLayout& layout = systems[i];
            layout.planets.reserve(planet_counts[i]);
            layout.gates.reserve(gate_counts[i]);
            for (std::uint32_t p = 0; p < planet_counts[i]; ++p) {
                layout.planets.push_back(next);
                names[next] = "planet_" + std::to_string(next);
                ++next;
            }
            for (std::uint32_t g = 0; g < gate_counts[i]; ++g) {
                layout.gates.push_back(next);
                names[next] = "gate_" + std::to_string(next);
                ++next;
            }
        }
        std::vector<std::uint32_t> satellites;
        satellites.reserve(kSatellites);
        for (std::uint32_t s = 0; s < kSatellites; ++s) {
            satellites.push_back(next);
            names[next] = "satellite_" + std::to_string(next);
            ++next;
        }
        if (next != kNodes) {
            throw std::runtime_error("galaxy generator produced an unexpected node count");
        }

        Graph graph(std::move(names));
        std::size_t edges = 0;
        const auto add_edge = [&](std::uint32_t a, std::uint32_t b, Weight weight) {
            if (a == b || graph.has_edge(a, b)) {
                return;
            }
            graph.set_edge(a, b, weight);
            ++edges;
        };
        const auto random_weight = [&](std::uint32_t low, std::uint32_t high) {
            const std::uint32_t span = high - low + 1U;
            return static_cast<Weight>(low + static_cast<std::uint32_t>(rng_() % span));
        };

        // Local solar systems: a ring keeps every planet at degree >= 2 so no
        // ordinary planet is ever mistaken for a satellite. Extra chords and
        // gate attachments make local all-pairs search non-trivial.
        for (SystemLayout& system : systems) {
            const std::size_t count = system.planets.size();
            for (std::size_t j = 0; j < count; ++j) {
                add_edge(system.planets[j], system.planets[(j + 1U) % count],
                         random_weight(1U, 20U));
            }
            const std::size_t chords = count / 3U + 1U;
            for (std::size_t c = 0; c < chords; ++c) {
                const std::uint32_t a =
                    system.planets[static_cast<std::size_t>(rng_() % count)];
                const std::uint32_t b =
                    system.planets[static_cast<std::size_t>(rng_() % count)];
                add_edge(a, b, random_weight(1U, 30U));
            }
            for (const std::uint32_t gate : system.gates) {
                const std::size_t links = 2U + static_cast<std::size_t>(rng_() % 2U);
                for (std::size_t l = 0; l < links; ++l) {
                    add_edge(gate,
                             system.planets[static_cast<std::size_t>(rng_() % count)],
                             random_weight(1U, 25U));
                }
            }
            if (system.gates.size() >= 2U) {
                add_edge(system.gates[0], system.gates[1], random_weight(10U, 30U));
            }
            for (const std::uint32_t gate : system.gates) {
                graph.set_kind(gate, NodeKind::RelayGate);
            }
        }

        // Backbone hypercorridors between neighbouring systems.
        for (std::size_t i = 0; i + 1U < kSystems; ++i) {
            const SystemLayout& left = systems[i];
            const SystemLayout& right = systems[i + 1U];
            add_edge(left.gates[0], right.gates[0], random_weight(20U, 90U));
            if (left.gates.size() > 1U && rng_() % 2U == 0U) {
                add_edge(left.gates[1], right.gates[0], random_weight(30U, 120U));
            }
            if (right.gates.size() > 1U && rng_() % 2U == 0U) {
                add_edge(left.gates[0], right.gates[1], random_weight(30U, 120U));
            }
        }

        // Occasional long-range shortcuts create alternative corridors.
        for (std::size_t i = 0; i + 10U < kSystems; i += 17U) {
            add_edge(systems[i].gates[0], systems[i + 10U].gates[0],
                     random_weight(120U, 260U));
        }
        for (std::size_t i = 0; i + 37U < kSystems; i += 53U) {
            add_edge(systems[i].gates.back(), systems[i + 37U].gates.back(),
                     random_weight(200U, 400U));
        }

        // Satellites are degree-1 leaves around ordinary planets.
        for (const std::uint32_t satellite : satellites) {
            const SystemLayout& system =
                systems[static_cast<std::size_t>(rng_() % kSystems)];
            const std::uint32_t host =
                system.planets[static_cast<std::size_t>(rng_() % system.planets.size())];
            add_edge(satellite, host, random_weight(1U, 5U));
            graph.set_kind(satellite, NodeKind::Satellite);
        }

        return Galaxy{std::move(graph), std::move(systems), std::move(satellites), edges};
    }

private:
    std::mt19937_64 rng_;
};

[[nodiscard]] std::vector<Query> make_queries(const Galaxy& galaxy) {
    std::mt19937_64 rng(0xBADC0FFEEULL);
    std::vector<Query> queries;
    queries.reserve(kQueries);

    const auto pick_planet = [&](std::size_t system_id) {
        const SystemLayout& system = galaxy.systems[system_id];
        return system.planets[static_cast<std::size_t>(rng() % system.planets.size())];
    };

    for (std::size_t i = 0; i < kQueries; ++i) {
        Query query;
        const std::size_t bucket = i % 10U;
        if (bucket < 4U) {
            // Short: two different planets inside the same solar system.
            const std::size_t system_id = static_cast<std::size_t>(rng() % kSystems);
            const std::uint32_t from = pick_planet(system_id);
            std::uint32_t to = pick_planet(system_id);
            while (to == from) {
                to = pick_planet(system_id);
            }
            query = Query{from, to, 0};
        } else if (bucket < 7U) {
            // Medium: three to five systems apart on the ring of systems.
            const std::size_t system_id = static_cast<std::size_t>(rng() % kSystems);
            const std::size_t delta = 3U + static_cast<std::size_t>(rng() % 3U);
            const std::size_t target_id = (system_id + delta) % kSystems;
            std::uint32_t from = pick_planet(system_id);
            std::uint32_t to = pick_planet(target_id);
            while (to == from) {
                to = pick_planet(target_id);
            }
            query = Query{from, to, 1};
        } else {
            // Long: roughly half the galaxy away.
            const std::size_t system_id = static_cast<std::size_t>(rng() % kSystems);
            const std::size_t offset =
                kSystems / 2U + static_cast<std::size_t>(rng() % (kSystems / 2U));
            const std::size_t target_id = (system_id + offset) % kSystems;
            const std::uint32_t from = pick_planet(system_id);
            const std::uint32_t to = pick_planet(target_id);
            query = Query{from, to, 2};
        }

        // A small fraction of queries starts or ends on an orbiting satellite.
        if (i % 20U == 7U) {
            query.from = galaxy.satellites[static_cast<std::size_t>(rng() % kSatellites)];
        }
        queries.push_back(query);
    }
    return queries;
}

[[nodiscard]] double percentile(std::vector<double> values, double p) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const double rank = std::ceil(p * static_cast<double>(values.size()));
    const std::size_t index = static_cast<std::size_t>(std::max(1.0, rank)) - 1U;
    return values[std::min(index, values.size() - 1U)];
}

[[nodiscard]] double mean(const std::vector<double>& values) {
    if (values.empty()) {
        return 0.0;
    }
    const double total =
        std::accumulate(values.begin(), values.end(), 0.0);
    return total / static_cast<double>(values.size());
}

void print_row(const char* label,
               double router_value,
               double dijkstra_value,
               double speedup) {
    std::cout << std::left << std::setw(28) << label << std::right << std::fixed
              << std::setprecision(2) << std::setw(14) << router_value
              << std::setw(14) << dijkstra_value << std::setw(12) << speedup
              << '\n';
}

} // namespace

int main() {
    std::cout << "city_tsp benchmark\n";
    std::cout << "generating galaxy (deterministic seed)...\n";

    const auto generation_start = Clock::now();
    const Galaxy galaxy = GalaxyBuilder{}.build();
    const auto generation_end = Clock::now();
    const double generation_ms =
        std::chrono::duration<double, std::milli>(generation_end - generation_start)
            .count();

    std::size_t gates = 0;
    for (const SystemLayout& system : galaxy.systems) {
        gates += system.gates.size();
    }

    std::cout << "nodes: " << galaxy.graph.size()
              << ", edges: " << galaxy.edge_count
              << ", systems: " << galaxy.systems.size()
              << ", gates: " << gates
              << ", satellites: " << galaxy.satellites.size() << '\n';

    const auto init_start = Clock::now();
    city_tsp::MapOptions options;
    options.max_cluster_size = 18; // 16 planets + up to 2 relay gates
    const city_tsp::Router router(galaxy.graph, options);
    const auto init_end = Clock::now();
    const double init_ms =
        std::chrono::duration<double, std::milli>(init_end - init_start).count();

    // Persist the fully precomputed map and measure a cold load. The loader
    // restores the ALT potentials and gate tables, so it never runs Dijkstra.
    const std::filesystem::path smap_directory =
        std::filesystem::temp_directory_path() / "city_tsp_bench";
    std::filesystem::create_directories(smap_directory);
    const std::filesystem::path smap_path = smap_directory / "galaxy.smap";
    const std::string serialized = city_tsp::serialize_smap(galaxy.graph, router.map());
    city_tsp::save_smap(smap_path.string(), galaxy.graph, router.map());

    const auto load_start = Clock::now();
    city_tsp::LoadedStarMap loaded = city_tsp::load_smap(smap_path.string());
    const auto load_end = Clock::now();
    const double load_ms =
        std::chrono::duration<double, std::milli>(load_end - load_start).count();
    const double smap_mib =
        static_cast<double>(serialized.size()) / (1024.0 * 1024.0);

    city_tsp::Router loaded_router(loaded.graph, std::move(loaded.map));
    std::cout << "smap: " << smap_mib << " MiB at " << smap_path.string() << '\n';

    const std::vector<Query> queries = make_queries(galaxy);
    if (queries.size() != kQueries) {
        std::cerr << "unexpected query count\n";
        return 1;
    }

    std::vector<double> router_times;
    std::vector<double> reference_times;
    std::vector<double> router_expansions;
    std::vector<double> reference_expansions;
    std::vector<double> ignored_node_percent;
    std::vector<double> ignored_system_percent;
    std::vector<double> paused_system_percent;
    router_times.reserve(kQueries);
    reference_times.reserve(kQueries);
    router_expansions.reserve(kQueries);
    reference_expansions.reserve(kQueries);
    ignored_node_percent.reserve(kQueries);
    ignored_system_percent.reserve(kQueries);
    paused_system_percent.reserve(kQueries);

    const auto run_query = [&](const Query& query, bool timed) -> bool {
        const auto router_start = Clock::now();
        const RouteResult result = router.route(query.from, query.to);
        const auto router_end = Clock::now();

        const auto reference_start = Clock::now();
        const ReferenceResult reference =
            reference_dijkstra(galaxy.graph, query.from, query.to);
        const auto reference_end = Clock::now();

        assert(result.success());
        assert(result.energy == reference.distance);
        if (!result.success() || result.energy != reference.distance) {
            std::cerr << "energy mismatch for " << query.from << " -> " << query.to
                      << ": router=" << result.energy
                      << " dijkstra=" << reference.distance
                      << " status=" << city_tsp::to_string(result.status)
                      << " message=" << result.message << '\n';
            return false;
        }

        if (timed) {
            router_times.push_back(
                std::chrono::duration<double, std::micro>(router_end - router_start)
                    .count());
            reference_times.push_back(
                std::chrono::duration<double, std::micro>(reference_end - reference_start)
                    .count());
            router_expansions.push_back(
                static_cast<double>(result.stats.expanded_nodes));
            reference_expansions.push_back(
                static_cast<double>(reference.expansions));
            ignored_node_percent.push_back(
                100.0 * static_cast<double>(result.stats.nodes_ignored) /
                static_cast<double>(galaxy.graph.size()));
            ignored_system_percent.push_back(
                100.0 * static_cast<double>(result.stats.systems_pruned) /
                static_cast<double>(galaxy.systems.size()));
            std::size_t paused = 0;
            for (std::size_t sid = 0; sid < galaxy.systems.size(); ++sid) {
                if (result.forward_systems[sid] == SystemActivity::Paused ||
                    result.backward_systems[sid] == SystemActivity::Paused) {
                    ++paused;
                }
            }
            paused_system_percent.push_back(
                100.0 * static_cast<double>(paused) /
                static_cast<double>(galaxy.systems.size()));
        }
        return true;
    };

    for (std::size_t i = 0; i < kWarmup; ++i) {
        if (!run_query(queries[i], false)) {
            return 1;
        }
    }

    for (const Query& query : queries) {
        if (!run_query(query, true)) {
            return 1;
        }
    }

    // Batch routing: the pool keeps one scratchpad per worker, so every query
    // runs without locks. Warm the pool first, then measure throughput.
    std::vector<city_tsp::RouteRequest> requests;
    requests.reserve(kQueries);
    for (const Query& query : queries) {
        requests.push_back(city_tsp::RouteRequest{query.from, query.to});
    }
    const std::vector<city_tsp::RouteRequest> warmup(requests.begin(), requests.begin() + 20);
    static_cast<void>(loaded_router.route_batch(warmup));

    const auto batch_start = Clock::now();
    const std::vector<RouteResult> batch_results =
        loaded_router.route_batch(requests);
    const auto batch_end = Clock::now();
    const double batch_ms =
        std::chrono::duration<double, std::milli>(batch_end - batch_start).count();

    if (batch_results.size() != kQueries) {
        std::cerr << "route_batch returned an unexpected result count\n";
        return 1;
    }
    for (std::size_t i = 0; i < kQueries; ++i) {
        const ReferenceResult reference =
            reference_dijkstra(galaxy.graph, queries[i].from, queries[i].to);
        if (!batch_results[i].success() ||
            batch_results[i].energy != reference.distance) {
            std::cerr << "batch energy mismatch for query " << i << '\n';
            return 1;
        }
    }

    const double sequential_ms =
        std::accumulate(router_times.begin(), router_times.end(), 0.0) / 1000.0;
    const double batch_qps = batch_ms > 0.0 ? static_cast<double>(kQueries) / (batch_ms / 1000.0) : 0.0;
    const double batch_speedup = batch_ms > 0.0 ? sequential_ms / batch_ms : 0.0;
    const unsigned workers = city_tsp::StarThreadPool::default_worker_count();

    if (std::getenv("CITY_TSP_BENCH_DEBUG") != nullptr) {
        std::vector<std::size_t> order(router_times.size());
        std::iota(order.begin(), order.end(), std::size_t{0});
        std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
            return router_times[a] > router_times[b];
        });
        std::cout << "slowest queries:\n";
        for (std::size_t i = 0; i < 10 && i < order.size(); ++i) {
            const std::size_t idx = order[i];
            std::cout << "  #" << idx << " kind=" << static_cast<int>(queries[idx].kind)
                      << " " << queries[idx].from << "->" << queries[idx].to
                      << " router=" << router_times[idx]
                      << "us dijkstra=" << reference_times[idx]
                      << "us router_exp=" << router_expansions[idx]
                      << " dijkstra_exp=" << reference_expansions[idx]
                      << " ignored_sys=" << ignored_system_percent[idx]
                      << " paused_sys=" << paused_system_percent[idx] << '\n';
        }
        for (int kind = 0; kind < 3; ++kind) {
            double router_total = 0.0;
            double dijkstra_total = 0.0;
            std::size_t count = 0;
            for (std::size_t i = 0; i < queries.size(); ++i) {
                if (static_cast<int>(queries[i].kind) == kind) {
                    router_total += router_times[i];
                    dijkstra_total += reference_times[i];
                    ++count;
                }
            }
            std::cout << "kind " << kind << ": router_mean="
                      << (count > 0 ? router_total / static_cast<double>(count) : 0.0)
                      << "us dijkstra_mean="
                      << (count > 0 ? dijkstra_total / static_cast<double>(count) : 0.0)
                      << "us\n";
        }
    }

    const double router_mean = mean(router_times);
    const double router_p99 = percentile(router_times, 0.99);
    const double reference_mean = mean(reference_times);
    const double reference_p99 = percentile(reference_times, 0.99);
    const double mean_speedup = router_mean > 0.0 ? reference_mean / router_mean : 0.0;
    const double p99_speedup = router_p99 > 0.0 ? reference_p99 / router_p99 : 0.0;

    const double router_expansion_mean = mean(router_expansions);
    const double reference_expansion_mean = mean(reference_expansions);
    const double expansion_reduction =
        reference_expansion_mean > 0.0
            ? 100.0 * (1.0 - router_expansion_mean / reference_expansion_mean)
            : 0.0;

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "galaxy generation: " << generation_ms << " ms\n";
    std::cout << "RoutingMap init (local paths + ALT): " << init_ms << " ms\n";
    std::cout << "smap load from disk: " << load_ms << " ms"
              << " (" << (load_ms > 0.0 ? init_ms / load_ms : 0.0)
              << "x faster than init)\n";
    std::cout << "route_batch: " << batch_qps << " queries/s on " << workers
              << " workers, speedup " << batch_speedup << "x vs single-threaded\n";
    std::cout << "queries: " << kQueries << " (40% short, 30% medium, 30% long)\n\n";

    std::cout << std::left << std::setw(28) << "metric" << std::right << std::setw(14)
              << "Router" << std::setw(14) << "Dijkstra" << std::setw(12)
              << "Speedup" << '\n';
    std::cout << std::string(68, '-') << '\n';
    print_row("mean query (us)", router_mean, reference_mean, mean_speedup);
    print_row("p99 query (us)", router_p99, reference_p99, p99_speedup);

    std::cout << '\n';
    std::cout << std::left << std::setw(34) << "mean node expansions"
              << std::right << std::setw(14) << router_expansion_mean
              << std::setw(14) << reference_expansion_mean << '\n';
    std::cout << std::left << std::setw(34) << "node expansion reduction"
              << std::right << std::setw(14) << expansion_reduction << " %\n";
    std::cout << std::left << std::setw(34) << "ignored nodes (per query)"
              << std::right << std::setw(14) << mean(ignored_node_percent) << " %\n";
    std::cout << std::left << std::setw(34) << "ignored systems (per query)"
              << std::right << std::setw(14) << mean(ignored_system_percent)
              << " %\n";
    std::cout << std::left << std::setw(34) << "paused systems (per query)"
              << std::right << std::setw(14) << mean(paused_system_percent)
              << " %\n";
    std::cout << "\nall " << kQueries << " query energies match the reference Dijkstra\n";
    return 0;
}
