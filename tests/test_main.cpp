#include "city_tsp/coroutine.hpp"
#include "city_tsp/exact.hpp"
#include "city_tsp/graph.hpp"
#include "city_tsp/packet.hpp"
#include "city_tsp/solver.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

int g_failures = 0;

void check(bool condition, std::string_view expression, int line) {
    if (!condition) {
        ++g_failures;
        std::cerr << "FAIL line " << line << ": " << expression << '\n';
    }
}

#define CHECK(expression) check((expression), #expression, __LINE__)

std::vector<std::uint32_t> normalise(const std::vector<std::uint32_t>& raw) {
    std::vector<std::uint32_t> result;
    for (const std::uint32_t city : raw) {
        if (result.empty() || result.back() != city) {
            result.push_back(city);
        }
    }
    return result;
}

std::uint64_t route_cost(const city_tsp::Graph& graph,
                         const std::vector<std::uint32_t>& tour) {
    std::uint64_t cost = 0;
    for (std::size_t i = 1; i < tour.size(); ++i) {
        const city_tsp::Weight w = graph.weight(tour[i - 1], tour[i]);
        if (w == city_tsp::INF) {
            return std::numeric_limits<std::uint64_t>::max();
        }
        cost += w;
    }
    return cost;
}

void check_tour_covers_all(const city_tsp::Graph& graph,
                           const std::vector<std::uint32_t>& tour) {
    CHECK(tour.size() >= 2);
    if (tour.size() < 2) {
        return;
    }
    CHECK(tour.front() == tour.back());
    std::vector<bool> seen(graph.size(), false);
    for (const std::uint32_t city : tour) {
        CHECK(city < graph.size());
        if (city < graph.size()) {
            seen[city] = true;
        }
    }
    CHECK(std::all_of(seen.begin(), seen.end(), [](bool value) { return value; }));
}

city_tsp::Graph make_named_graph(std::size_t count) {
    std::vector<std::string> names;
    names.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        names.push_back("city_" + std::to_string(i));
    }
    return city_tsp::Graph(std::move(names));
}

void test_packet_roundtrip() {
    using city_tsp::RouteNode;
    using city_tsp::RoutePacket;

    RoutePacket packet;
    packet.closed = true;
    packet.cost = 42;
    packet.nodes.push_back(RouteNode::make_meta(
        "HUB",
        {RouteNode::make_city(1),
         RouteNode::make_meta("RING",
                              {RouteNode::make_city(2), RouteNode::make_city(3),
                               RouteNode::make_city(2)}),
         RouteNode::make_city(1)}));

    const std::string encoded = city_tsp::encode_packet(packet);
    const RoutePacket decoded = city_tsp::decode_packet(encoded);
    CHECK(decoded == packet);
    CHECK(decoded.cost == 42);

    const std::vector<std::uint32_t> expanded = city_tsp::expand_route(decoded);
    CHECK((expanded == std::vector<std::uint32_t>{1, 2, 3, 2, 1}));

    const std::string stream = city_tsp::encode_packet_stream({packet, packet});
    const auto packets = city_tsp::decode_packet_stream(stream);
    CHECK(packets.size() == 2);
    CHECK(packets.front() == packet);
    CHECK(packets.back() == packet);

    bool threw = false;
    try {
        static_cast<void>(city_tsp::decode_packet("NOPE"));
    } catch (const std::runtime_error&) {
        threw = true;
    }
    CHECK(threw);
}

std::uint64_t brute_force_cost(const city_tsp::Graph& graph,
                               const std::vector<std::uint32_t>& cities) {
    if (cities.size() <= 1) {
        return 0;
    }
    std::vector<std::uint32_t> tail(cities.begin() + 1, cities.end());
    std::sort(tail.begin(), tail.end());

    const std::uint64_t inf = std::numeric_limits<std::uint64_t>::max();
    std::uint64_t best = inf;
    do {
        std::uint64_t cost = 0;
        std::uint32_t previous = cities.front();
        bool valid = true;
        for (const std::uint32_t city : tail) {
            const city_tsp::Weight w = graph.weight(previous, city);
            if (w == city_tsp::INF) {
                valid = false;
                break;
            }
            cost += w;
            previous = city;
        }
        if (valid) {
            const city_tsp::Weight w = graph.weight(previous, cities.front());
            if (w != city_tsp::INF) {
                cost += w;
                best = std::min(best, cost);
            }
        }
    } while (std::next_permutation(tail.begin(), tail.end()));
    return best;
}

void test_held_karp_matches_brute_force() {
    std::mt19937 rng(1234567U);
    std::uniform_int_distribution<int> weight_dist(1, 30);

    for (std::size_t n = 3; n <= 8; ++n) {
        for (int trial = 0; trial < 20; ++trial) {
            city_tsp::Graph graph = make_named_graph(n);
            for (std::size_t i = 0; i < n; ++i) {
                for (std::size_t j = i + 1; j < n; ++j) {
                    graph.set_edge(static_cast<std::uint32_t>(i),
                                   static_cast<std::uint32_t>(j),
                                   static_cast<city_tsp::Weight>(weight_dist(rng)));
                }
            }

            std::vector<std::uint32_t> cities;
            for (std::size_t i = 0; i < n; ++i) {
                cities.push_back(static_cast<std::uint32_t>(i));
            }

            const city_tsp::ExactCycle exact = city_tsp::held_karp_cycle(graph, cities);
            CHECK(exact.found);
            if (!exact.found) {
                continue;
            }
            const std::uint64_t brute = brute_force_cost(graph, cities);
            CHECK(exact.cost == brute);
            CHECK(exact.order.front() == cities.front());
            CHECK(exact.order.back() == cities.front());
            CHECK(exact.order.size() == n + 1);
            CHECK(route_cost(graph, exact.order) == exact.cost);
        }
    }

    // Sparse graph: a 4-cycle without chords has a Hamiltonian cycle ...
    city_tsp::Graph cycle = make_named_graph(4);
    cycle.set_edge(0, 1, 3);
    cycle.set_edge(1, 2, 4);
    cycle.set_edge(2, 3, 5);
    cycle.set_edge(3, 0, 6);
    const city_tsp::ExactCycle cycle_result =
        city_tsp::held_karp_cycle(cycle, {0, 1, 2, 3});
    CHECK(cycle_result.found);
    CHECK(cycle_result.cost == 18);

    // ... while a star has no Hamiltonian cycle at all.
    city_tsp::Graph star = make_named_graph(4);
    star.set_edge(0, 1, 1);
    star.set_edge(0, 2, 1);
    star.set_edge(0, 3, 1);
    const city_tsp::ExactCycle star_result =
        city_tsp::held_karp_cycle(star, {0, 1, 2, 3});
    CHECK(!star_result.found);
}

city_tsp::Graph build_structured_graph() {
    using city_tsp::Weight;

    city_tsp::Graph graph = make_named_graph(25);

    // Ring A.
    graph.set_edge(0, 1, 10);
    graph.set_edge(1, 2, 12);
    graph.set_edge(2, 3, 9);
    graph.set_edge(3, 4, 11);
    graph.set_edge(4, 0, 13);

    // Ring B.
    graph.set_edge(5, 6, 8);
    graph.set_edge(6, 7, 9);
    graph.set_edge(7, 8, 10);
    graph.set_edge(8, 9, 7);
    graph.set_edge(9, 10, 11);
    graph.set_edge(10, 5, 12);

    // Bridge between the two rings.
    graph.set_edge(4, 5, 7);

    const std::vector<std::pair<std::uint32_t, Weight>> suburbs = {
        {11, 2}, {12, 3}, {13, 2}, {14, 4},
        {15, 3}, {16, 2}, {17, 4}, {18, 3},
    };
    const std::vector<std::uint32_t> suburb_parents = {0, 1, 2, 3, 5, 6, 7, 9};
    for (std::size_t i = 0; i < suburbs.size(); ++i) {
        graph.set_edge(suburbs[i].first, suburb_parents[i], suburbs[i].second);
    }

    const std::vector<std::pair<std::uint32_t, Weight>> dead_ends = {
        {19, 6}, {20, 9}, {21, 8}, {22, 12}, {23, 7}, {24, 10},
    };
    const std::vector<std::uint32_t> dead_end_parents = {0, 4, 5, 8, 10, 3};
    for (std::size_t i = 0; i < dead_ends.size(); ++i) {
        graph.set_edge(dead_ends[i].first, dead_end_parents[i], dead_ends[i].second);
    }

    return graph;
}

void test_small_solvers() {
    {
        city_tsp::Graph single = make_named_graph(1);
        const city_tsp::TspResult result = city_tsp::solve_tsp(single);
        CHECK(result.success);
        CHECK(result.optimal);
        CHECK(result.cost == 0);
        CHECK(result.tour == std::vector<std::uint32_t>({0, 0}));
    }
    {
        city_tsp::Graph pair = make_named_graph(2);
        pair.set_edge(0, 1, 9);
        const city_tsp::TspResult result = city_tsp::solve_tsp(pair);
        CHECK(result.success);
        CHECK(result.cost == 18);
        check_tour_covers_all(pair, result.tour);
    }
    {
        city_tsp::Graph star = make_named_graph(6);
        std::uint64_t leaf_sum = 0;
        for (std::uint32_t leaf = 1; leaf < 6; ++leaf) {
            const city_tsp::Weight w = 5U + leaf * 2U;
            star.set_edge(0, leaf, w);
            leaf_sum += w;
        }
        const city_tsp::TspResult result = city_tsp::solve_tsp(star);
        CHECK(result.success);
        CHECK(result.cost == leaf_sum * 2U);
        CHECK(result.stats.dead_ends_folded == 5);
        check_tour_covers_all(star, result.tour);
    }
    {
        city_tsp::Graph triangle = make_named_graph(3);
        triangle.set_edge(0, 1, 3);
        triangle.set_edge(1, 2, 4);
        triangle.set_edge(2, 0, 5);
        const city_tsp::TspResult result = city_tsp::solve_tsp(triangle);
        CHECK(result.success);
        CHECK(result.optimal);
        CHECK(result.cost == 12);
        CHECK(result.stats.rings_collapsed == 1);
        check_tour_covers_all(triangle, result.tour);
    }
}

void test_figure_eight() {
    city_tsp::Graph graph = make_named_graph(7);
    graph.set_edge(0, 1, 3);
    graph.set_edge(1, 2, 4);
    graph.set_edge(2, 3, 5);
    graph.set_edge(3, 0, 6);
    graph.set_edge(0, 4, 2);
    graph.set_edge(4, 5, 7);
    graph.set_edge(5, 6, 8);
    graph.set_edge(6, 0, 9);

    city_tsp::SolverOptions options;
    options.radio_timeout = 1;
    const city_tsp::TspResult result = city_tsp::solve_tsp(graph, options);
    CHECK(result.success);
    CHECK(result.optimal);
    CHECK(result.cost == 3 + 4 + 5 + 6 + 2 + 7 + 8 + 9);
    CHECK(result.stats.rings_collapsed == 2);
    CHECK(result.stats.coroutine_pauses >= 1);
    check_tour_covers_all(graph, result.tour);
}

void test_structured_25_cities() {
    const city_tsp::Graph graph = build_structured_graph();

    city_tsp::SolverOptions options;
    options.radio_timeout = 1; // exercise the Paused/co_await path
    const city_tsp::TspResult result = city_tsp::solve_tsp(graph, options);

    CHECK(result.success);
    CHECK(result.optimal);
    if (!result.success) {
        std::cerr << "structured solver message: " << result.message << '\n';
        return;
    }

    check_tour_covers_all(graph, result.tour);
    CHECK(route_cost(graph, result.tour) == result.cost);

    const std::uint64_t ring_a = 10 + 12 + 9 + 11 + 13;
    const std::uint64_t ring_b = 8 + 9 + 10 + 7 + 11 + 12;
    const std::uint64_t bridge = 2 * 7;
    const std::uint64_t leaves = 2 * (2 + 3 + 2 + 4 + 3 + 2 + 4 + 3 +
                                      6 + 9 + 8 + 12 + 7 + 10);
    const std::uint64_t expected = ring_a + ring_b + bridge + leaves;
    CHECK(result.cost == expected);

    CHECK(result.stats.suburbs_absorbed == 8);
    CHECK(result.stats.dead_ends_folded >= 6);
    CHECK(result.stats.rings_collapsed == 2);
    CHECK(result.stats.coroutine_pauses >= 1);
    CHECK(result.stats.coroutine_wakes >= 1);
    CHECK(result.stats.radio_packets >= 4);

    const auto suburb_count = static_cast<std::size_t>(std::count(
        result.initial_states.begin(), result.initial_states.end(),
        city_tsp::CityState::Suburb));
    const auto dead_end_count = static_cast<std::size_t>(std::count(
        result.initial_states.begin(), result.initial_states.end(),
        city_tsp::CityState::DeadEnd));
    const auto active_count = static_cast<std::size_t>(std::count(
        result.initial_states.begin(), result.initial_states.end(),
        city_tsp::CityState::Active));
    CHECK(suburb_count == 8);
    CHECK(dead_end_count == 6);
    CHECK(active_count == 11);
    CHECK(std::all_of(result.final_states.begin(), result.final_states.end(),
                      [](city_tsp::CityState state) {
                          return state == city_tsp::CityState::Collapsed;
                      }));

    bool saw_pause = false;
    bool saw_wake = false;
    bool saw_final = false;
    std::size_t ring_events = 0;
    for (const city_tsp::SolverEvent& event : result.events) {
        saw_pause = saw_pause || event.kind == city_tsp::SolverEventKind::RadioPaused;
        saw_wake = saw_wake || event.kind == city_tsp::SolverEventKind::CoroutineWoken;
        saw_final = saw_final || event.kind == city_tsp::SolverEventKind::Finalized;
        if (event.kind == city_tsp::SolverEventKind::RingCollapsed) {
            ++ring_events;
        }
    }
    CHECK(saw_pause);
    CHECK(saw_wake);
    CHECK(saw_final);
    CHECK(ring_events == 2);

    const city_tsp::RoutePacket decoded = city_tsp::decode_packet(result.packet);
    CHECK(decoded.cost == result.cost);
    std::vector<std::uint32_t> expanded = normalise(city_tsp::expand_route(decoded));
    if (expanded.size() == 1) {
        expanded.push_back(expanded.front());
    }
    if (expanded.front() != expanded.back()) {
        expanded.push_back(expanded.front());
    }
    CHECK(expanded == result.tour);

    const auto history = city_tsp::decode_packet_stream(result.history);
    CHECK(history.size() >= 4);
    CHECK(!history.empty());
    if (!history.empty()) {
        CHECK(history.back() == decoded);
    }
}

void test_disconnected_graph() {
    city_tsp::Graph graph = make_named_graph(6);
    graph.set_edge(0, 1, 1);
    graph.set_edge(1, 2, 1);
    graph.set_edge(2, 0, 1);
    graph.set_edge(3, 4, 1);
    graph.set_edge(4, 5, 1);
    graph.set_edge(5, 3, 1);

    const city_tsp::TspResult result = city_tsp::solve_tsp(graph);
    CHECK(!result.success);
    CHECK(!result.message.empty());
}

} // namespace

int main() {
    test_packet_roundtrip();
    test_held_karp_matches_brute_force();
    test_small_solvers();
    test_figure_eight();
    test_structured_25_cities();
    test_disconnected_graph();

    if (g_failures != 0) {
        std::cerr << g_failures << " test assertion(s) failed\n";
        return 1;
    }
    std::cout << "all city_tsp tests passed\n";
    return 0;
}

// Full audit target
