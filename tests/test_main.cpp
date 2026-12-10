#include "city_tsp/coroutine.hpp"
#include "city_tsp/graph.hpp"
#include "city_tsp/map.hpp"
#include "city_tsp/packet.hpp"
#include "city_tsp/router.hpp"
#include "city_tsp/storage.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <iostream>
#include <limits>
#include <queue>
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

city_tsp::Graph make_named_graph(std::size_t count) {
    std::vector<std::string> names;
    names.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        names.push_back("node_" + std::to_string(i));
    }
    return city_tsp::Graph(std::move(names));
}

std::uint64_t route_energy(const city_tsp::Graph& graph,
                           const std::vector<std::uint32_t>& path) {
    std::uint64_t total = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const city_tsp::Weight weight = graph.weight(path[i - 1U], path[i]);
        if (weight == city_tsp::INF) {
            return city_tsp::INF_COST;
        }
        if (total > city_tsp::INF_COST - weight) {
            return city_tsp::INF_COST;
        }
        total += weight;
    }
    return total;
}

std::uint64_t dijkstra_distance(const city_tsp::Graph& graph,
                                std::uint32_t from,
                                std::uint32_t to) {
    using Entry = std::pair<std::uint64_t, std::uint32_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    std::vector<std::uint64_t> dist(graph.size(), city_tsp::INF_COST);
    dist[from] = 0;
    queue.emplace(0, from);
    while (!queue.empty()) {
        const auto [d, u] = queue.top();
        queue.pop();
        if (d != dist[u]) {
            continue;
        }
        if (u == to) {
            return d;
        }
        for (const std::uint32_t v : graph.neighbors(u)) {
            const city_tsp::Weight weight = graph.weight(u, v);
            if (weight == city_tsp::INF) {
                continue;
            }
            const std::uint64_t candidate = d + weight;
            if (candidate < dist[v]) {
                dist[v] = candidate;
                queue.emplace(candidate, v);
            }
        }
    }
    return dist[to];
}

std::string encode_varint(std::uint64_t value) {
    std::string out;
    while (value >= 0x80U) {
        out.push_back(static_cast<char>((value & 0x7FU) | 0x80U));
        value >>= 7U;
    }
    out.push_back(static_cast<char>(value));
    return out;
}

bool throws_runtime_error(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const std::runtime_error&) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

void test_packet_roundtrip_and_corruption() {
    using city_tsp::RouteNode;
    using city_tsp::RoutePacket;

    RoutePacket packet;
    packet.closed = true;
    packet.cost = 42;
    packet.nodes.push_back(RouteNode::make_meta(
        "HUB", {RouteNode::make_city(1),
                RouteNode::make_meta("RING", {RouteNode::make_city(2),
                                              RouteNode::make_city(3),
                                              RouteNode::make_city(2)}),
                RouteNode::make_city(1)}));

    const std::string encoded = city_tsp::encode_packet(packet);
    const RoutePacket decoded = city_tsp::decode_packet(encoded);
    CHECK(decoded == packet);
    CHECK(decoded.cost == 42);
    CHECK((city_tsp::expand_route(decoded) ==
           std::vector<std::uint32_t>{1, 2, 3, 2, 1}));

    const std::string stream = city_tsp::encode_packet_stream({packet, packet});
    const auto packets = city_tsp::decode_packet_stream(stream);
    CHECK(packets.size() == 2);
    CHECK(packets.front() == packet);
    CHECK(packets.back() == packet);

    // 400 levels of meta nesting: the old kMaxDepth = 256 would reject this.
    RouteNode deep = RouteNode::make_city(7);
    for (int i = 0; i < 400; ++i) {
        deep = RouteNode::make_meta("L", {deep});
    }
    RoutePacket deep_packet;
    deep_packet.closed = false;
    deep_packet.nodes.push_back(deep);
    const RoutePacket deep_decoded =
        city_tsp::decode_packet(city_tsp::encode_packet(deep_packet));
    CHECK((city_tsp::expand_route(deep_decoded) == std::vector<std::uint32_t>{7}));

    CHECK(throws_runtime_error([] { static_cast<void>(city_tsp::decode_packet("NOPE")); }));
    CHECK(throws_runtime_error([] { static_cast<void>(city_tsp::decode_packet("")); }));

    std::string truncated = encoded;
    truncated.pop_back();
    CHECK(throws_runtime_error(
        [&truncated] { static_cast<void>(city_tsp::decode_packet(truncated)); }));

    std::string overflow = "CTS1";
    overflow.push_back('0');
    for (int i = 0; i < 9; ++i) {
        overflow.push_back(static_cast<char>(0x80));
    }
    overflow.push_back(static_cast<char>(0x02));
    CHECK(throws_runtime_error(
        [&overflow] { static_cast<void>(city_tsp::decode_packet(overflow)); }));

    std::string too_long = "CTS1";
    too_long.push_back('0');
    for (int i = 0; i < 10; ++i) {
        too_long.push_back(static_cast<char>(0x80));
    }
    CHECK(throws_runtime_error(
        [&too_long] { static_cast<void>(city_tsp::decode_packet(too_long)); }));

    std::string huge_count = "CTS1";
    huge_count.push_back('0');
    huge_count += encode_varint(0);
    huge_count += encode_varint(1'000'000);
    CHECK(throws_runtime_error(
        [&huge_count] { static_cast<void>(city_tsp::decode_packet(huge_count)); }));

    std::string huge_children = "CTS1";
    huge_children.push_back('0');
    huge_children += encode_varint(0);
    huge_children += encode_varint(1);
    huge_children.push_back('M');
    huge_children += encode_varint(0);
    huge_children += encode_varint(1'000'000);
    CHECK(throws_runtime_error([&huge_children] {
        static_cast<void>(city_tsp::decode_packet(huge_children));
    }));

    const std::string huge_stream = encode_varint(1'000'000);
    CHECK(throws_runtime_error([&huge_stream] {
        static_cast<void>(city_tsp::decode_packet_stream(huge_stream));
    }));

    std::string truncated_stream = encode_varint(1);
    truncated_stream += encode_varint(10);
    CHECK(throws_runtime_error([&truncated_stream] {
        static_cast<void>(city_tsp::decode_packet_stream(truncated_stream));
    }));
}

city_tsp::Graph build_same_system_graph() {
    city_tsp::Graph graph = make_named_graph(15);
    // S0 planets 0..3, gate 10, satellite 13.
    graph.set_edge(0, 1, 2);
    graph.set_edge(1, 2, 2);
    graph.set_edge(2, 3, 3);
    graph.set_edge(0, 2, 10);
    graph.set_edge(0, 3, 12);
    graph.set_edge(1, 3, 9);
    graph.set_edge(10, 3, 50);
    graph.set_edge(10, 0, 60);
    graph.set_edge(13, 1, 1);
    graph.set_kind(10, city_tsp::NodeKind::RelayGate);

    // S1 planets 4..7, gate 11, satellite 14.
    graph.set_edge(4, 5, 2);
    graph.set_edge(5, 6, 2);
    graph.set_edge(6, 7, 3);
    graph.set_edge(4, 6, 10);
    graph.set_edge(11, 7, 20);
    graph.set_edge(11, 4, 30);
    graph.set_edge(14, 5, 1);
    graph.set_kind(11, city_tsp::NodeKind::RelayGate);

    // S2 planets 8..9, gate 12.
    graph.set_edge(8, 9, 2);
    graph.set_edge(12, 9, 5);
    graph.set_kind(12, city_tsp::NodeKind::RelayGate);

    graph.set_edge(10, 11, 100);
    graph.set_edge(11, 12, 100);
    return graph;
}

void test_same_system_routing() {
    const city_tsp::Graph graph = build_same_system_graph();
    const city_tsp::Router router(graph);
    CHECK(router.map().system_count() == 3);

    const city_tsp::RouteResult result = router.route(0, 2);
    CHECK(result.success());
    CHECK(result.stats.same_system);
    CHECK(result.stats.systems_woken == 0);
    CHECK(result.energy == 4);
    CHECK((result.path == std::vector<std::uint32_t>{0, 1, 2}));
    CHECK(route_energy(graph, result.path) == result.energy);
    CHECK(result.packet.size() > 4);
    CHECK(result.energy == dijkstra_distance(graph, 0, 2));

    const auto s0 = router.map().system_of(0);
    const auto s1 = router.map().system_of(4);
    const auto s2 = router.map().system_of(9);
    CHECK(s0.has_value());
    CHECK(s1.has_value());
    CHECK(s2.has_value());
    if (s0 && s1 && s2) {
        CHECK(result.forward_systems[*s0] == city_tsp::SystemActivity::Closed);
        CHECK(result.forward_systems[*s1] == city_tsp::SystemActivity::Ignored);
        CHECK(result.forward_systems[*s2] == city_tsp::SystemActivity::Ignored);
        CHECK(result.backward_systems[*s2] == city_tsp::SystemActivity::Ignored);
    }

    const city_tsp::RouteResult via_satellite = router.route(0, 13);
    CHECK(via_satellite.success());
    CHECK(via_satellite.energy == 3);
    CHECK((via_satellite.path == std::vector<std::uint32_t>{0, 1, 13}));
    CHECK(route_energy(graph, via_satellite.path) == via_satellite.energy);
}

city_tsp::Graph build_interstellar_graph() {
    city_tsp::Graph graph = make_named_graph(41);
    const std::vector<std::uint32_t> bases = {0, 8, 16, 24};
    for (const std::uint32_t base : bases) {
        for (std::uint32_t i = 0; i + 1U < 8U; ++i) {
            graph.set_edge(base + i, base + i + 1U, 2);
        }
        graph.set_edge(base + 0U, base + 4U, 3);
        graph.set_edge(base + 1U, base + 5U, 4);
        graph.set_edge(base + 2U, base + 6U, 3);
        graph.set_edge(base + 3U, base + 7U, 4);
    }

    graph.set_edge(32, 0, 4);
    graph.set_edge(32, 4, 4);
    graph.set_edge(32, 7, 5);
    graph.set_edge(33, 8, 3);
    graph.set_edge(33, 12, 4);
    graph.set_edge(34, 15, 3);
    graph.set_edge(34, 11, 4);
    graph.set_edge(35, 16, 4);
    graph.set_edge(35, 20, 4);
    graph.set_edge(35, 23, 5);
    graph.set_edge(36, 24, 4);
    graph.set_edge(36, 28, 4);
    graph.set_edge(36, 31, 5);

    graph.set_edge(37, 1, 1);
    graph.set_edge(38, 9, 1);
    graph.set_edge(39, 17, 1);
    graph.set_edge(40, 25, 1);

    graph.set_edge(32, 33, 20);
    graph.set_edge(34, 36, 25);
    graph.set_edge(33, 35, 80);
    graph.set_edge(35, 36, 300);

    for (const std::uint32_t gate : {32U, 33U, 34U, 35U, 36U}) {
        graph.set_kind(gate, city_tsp::NodeKind::RelayGate);
    }
    return graph;
}

void test_interstellar_pruning() {
    const city_tsp::Graph graph = build_interstellar_graph();
    const city_tsp::Router router(graph);
    CHECK(router.map().system_count() == 4);
    if (router.map().system_count() != 4) {
        return;
    }

    const auto s0 = router.map().system_of(0);
    const auto s2 = router.map().system_of(16);
    CHECK(s0.has_value());
    CHECK(s2.has_value());

    const city_tsp::RouteResult result = router.route(0, 31);
    CHECK(result.success());
    if (!result.success()) {
        std::cerr << "interstellar message: " << result.message << '\n';
        return;
    }

    const std::uint64_t reference = dijkstra_distance(graph, 0, 31);
    CHECK(result.energy == reference);
    CHECK(route_energy(graph, result.path) == result.energy);
    CHECK(result.path.front() == 0);
    CHECK(result.path.back() == 31);
    CHECK(result.stats.systems_pruned >= 1);
    CHECK(result.stats.systems_woken >= 1);
    CHECK(result.stats.expanded_nodes > 0);

    if (s2) {
        CHECK(result.forward_systems[*s2] == city_tsp::SystemActivity::Ignored ||
              result.forward_systems[*s2] == city_tsp::SystemActivity::Paused);
        CHECK(result.backward_systems[*s2] == city_tsp::SystemActivity::Ignored ||
              result.backward_systems[*s2] == city_tsp::SystemActivity::Paused);
    }

    // A satellite endpoint is shifted to its host and the orbit weight is added.
    const city_tsp::RouteResult satellite_route = router.route(37, 40);
    CHECK(satellite_route.success());
    CHECK(satellite_route.energy == dijkstra_distance(graph, 37, 40));
    CHECK(satellite_route.path.front() == 37);
    CHECK(satellite_route.path.back() == 40);

    // Optional two-worker bidirectional search and lazy packet encoding.
    city_tsp::RouteOptions parallel;
    parallel.parallel_bidirectional = true;
    const city_tsp::RouteResult parallel_route = router.route(0, 31, parallel);
    CHECK(parallel_route.success());
    CHECK(parallel_route.energy == reference);
    CHECK(parallel_route.path == result.path);

    city_tsp::RouteOptions no_packet;
    no_packet.build_packet = false;
    const city_tsp::RouteResult lazy = router.route(0, 31, no_packet);
    CHECK(lazy.success());
    CHECK(lazy.energy == reference);
    CHECK(lazy.path == result.path);
    CHECK(lazy.packet.empty());
}

void test_dense_cluster_20() {
    constexpr std::uint32_t kPlanets = 20;
    city_tsp::Graph graph = make_named_graph(27);
    for (std::uint32_t i = 0; i < kPlanets; ++i) {
        for (std::uint32_t j = i + 1U; j < kPlanets; ++j) {
            const city_tsp::Weight weight =
                static_cast<city_tsp::Weight>(1U + ((i * 7U + j * 13U) % 19U));
            graph.set_edge(i, j, weight);
        }
    }
    graph.set_edge(20, 0, 3);
    graph.set_edge(20, 5, 4);
    graph.set_edge(20, 10, 3);
    graph.set_edge(20, 15, 5);
    graph.set_kind(20, city_tsp::NodeKind::RelayGate);

    for (std::uint32_t i = 21; i < 26; ++i) {
        for (std::uint32_t j = i + 1U; j < 26; ++j) {
            graph.set_edge(i, j, static_cast<city_tsp::Weight>(2U + (i + j) % 7U));
        }
    }
    graph.set_edge(26, 21, 2);
    graph.set_edge(26, 23, 3);
    graph.set_edge(26, 25, 2);
    graph.set_kind(26, city_tsp::NodeKind::RelayGate);

    graph.set_edge(20, 26, 10);

    city_tsp::MapOptions options;
    options.max_cluster_size = 24;
    const city_tsp::Router router(graph, options);
    CHECK(router.map().system_count() == 2);

    for (std::uint32_t node = 0; node < graph.size(); ++node) {
        CHECK(!router.map().is_satellite(node));
    }

    const city_tsp::RouteResult result = router.route(3, 24);
    CHECK(result.success());
    CHECK(result.energy == dijkstra_distance(graph, 3, 24));
    CHECK(route_energy(graph, result.path) == result.energy);
    CHECK(!result.stats.same_system);
    CHECK(result.stats.expanded_nodes > 0);
}

void test_long_chain_300() {
    constexpr std::uint32_t kChain = 300;
    city_tsp::Graph graph = make_named_graph(kChain);
    for (std::uint32_t i = 0; i + 1U < kChain; ++i) {
        graph.set_edge(i, i + 1U, 1);
    }

    city_tsp::MapOptions options;
    options.max_cluster_size = kChain;
    const city_tsp::Router router(graph, options);
    const city_tsp::RouteResult result = router.route(0, kChain - 1U);
    CHECK(result.success());
    CHECK(result.energy == 299);
    CHECK(result.path.size() == kChain);
    CHECK(result.path.front() == 0);
    CHECK(result.path.back() == kChain - 1U);
    CHECK(route_energy(graph, result.path) == result.energy);
    CHECK(result.energy == dijkstra_distance(graph, 0, kChain - 1U));

    const city_tsp::RoutePacket decoded = city_tsp::decode_packet(result.packet);
    CHECK(decoded.cost == result.energy);
    CHECK(city_tsp::expand_route(decoded) == result.path);
}

void test_disconnected_unreachable() {
    {
        city_tsp::Graph graph = make_named_graph(6);
        graph.set_edge(0, 1, 1);
        graph.set_edge(0, 4, 1);
        graph.set_edge(1, 4, 2);
        graph.set_edge(2, 3, 1);
        graph.set_edge(2, 5, 1);
        graph.set_edge(3, 5, 2);
        graph.set_kind(4, city_tsp::NodeKind::RelayGate);
        graph.set_kind(5, city_tsp::NodeKind::RelayGate);

        const city_tsp::Router router(graph);
        const city_tsp::RouteResult result = router.route(0, 2);
        CHECK(result.status == city_tsp::RouteStatus::Unreachable);
        CHECK(!result.success());
        CHECK(!result.message.empty());
    }
    {
        city_tsp::Graph graph = make_named_graph(6);
        graph.set_edge(0, 1, 1);
        graph.set_edge(1, 2, 1);
        graph.set_edge(2, 0, 1);
        graph.set_edge(3, 4, 1);
        graph.set_edge(4, 5, 1);
        graph.set_edge(5, 3, 1);

        const city_tsp::Router router(graph);
        const city_tsp::RouteResult result = router.route(0, 3);
        CHECK(result.status == city_tsp::RouteStatus::Unreachable);
        CHECK(!result.success());
    }
}

void test_same_system_external_shortcut() {
    // S0: a=0, b=1, gates g1=2 and g2=3. Direct a-b is expensive.
    // S1: planets 4,5 and gates h1=6, h2=7 provide a 3-energy bypass.
    city_tsp::Graph graph = make_named_graph(8);
    graph.set_edge(0, 1, 100);
    graph.set_edge(0, 2, 1);
    graph.set_edge(1, 3, 1);

    graph.set_edge(4, 5, 1);
    graph.set_edge(6, 4, 1);
    graph.set_edge(7, 5, 1);
    graph.set_edge(6, 7, 1);

    graph.set_edge(2, 6, 1);
    graph.set_edge(7, 3, 1);

    for (const std::uint32_t gate : {2U, 3U, 6U, 7U}) {
        graph.set_kind(gate, city_tsp::NodeKind::RelayGate);
    }

    const city_tsp::Router router(graph);
    CHECK(router.map().system_count() == 2);
    const auto s0 = router.map().system_of(0);
    CHECK(s0.has_value());
    if (s0) {
        CHECK(router.map().system(*s0).gates.size() == 2);
    }

    const city_tsp::RouteResult result = router.route(0, 1);
    CHECK(result.success());
    CHECK(result.energy == 5);
    CHECK(result.energy == dijkstra_distance(graph, 0, 1));
    CHECK(route_energy(graph, result.path) == result.energy);
    CHECK(result.path.front() == 0);
    CHECK(result.path.back() == 1);
    CHECK(result.path.size() > 2);
    CHECK(result.stats.systems_woken >= 1);
    CHECK(std::any_of(result.path.begin(), result.path.end(),
                      [](std::uint32_t node) { return node >= 4; }));

    // With only one gate, the same-system branch must stay local and must not
    // wake any external system.
    city_tsp::Graph single = make_named_graph(6);
    single.set_edge(0, 1, 10);
    single.set_edge(0, 2, 1);
    single.set_edge(3, 4, 1);
    single.set_edge(3, 5, 1);
    single.set_edge(2, 5, 1);
    single.set_kind(2, city_tsp::NodeKind::RelayGate);
    single.set_kind(5, city_tsp::NodeKind::RelayGate);

    const city_tsp::Router single_router(single);
    const city_tsp::RouteResult local = single_router.route(0, 1);
    CHECK(local.success());
    CHECK(local.energy == 10);
    CHECK(local.stats.same_system);
    CHECK(local.stats.systems_woken == 0);
    CHECK((local.path == std::vector<std::uint32_t>{0, 1}));

    // Two gates but no external bridge: the original local path is optimal and
    // must be returned by the bidirectional search.
    city_tsp::Graph no_shortcut = make_named_graph(8);
    no_shortcut.set_edge(0, 1, 100);
    no_shortcut.set_edge(0, 2, 1);
    no_shortcut.set_edge(1, 3, 1);
    no_shortcut.set_edge(4, 5, 1);
    no_shortcut.set_edge(6, 4, 1);
    no_shortcut.set_edge(7, 5, 1);
    no_shortcut.set_edge(6, 7, 1);
    for (const std::uint32_t gate : {2U, 3U, 6U, 7U}) {
        no_shortcut.set_kind(gate, city_tsp::NodeKind::RelayGate);
    }
    const city_tsp::Router no_shortcut_router(no_shortcut);
    const city_tsp::RouteResult fallback = no_shortcut_router.route(0, 1);
    CHECK(fallback.success());
    CHECK(fallback.energy == 100);
    CHECK((fallback.path == std::vector<std::uint32_t>{0, 1}));
    CHECK(route_energy(no_shortcut, fallback.path) == fallback.energy);
}

void test_deep_packet_lifecycle_10000() {
    using city_tsp::RouteNode;

    constexpr int kDepth = 10'000;
    city_tsp::RoutePacket packet;
    packet.closed = false;
    packet.cost = 123;
    packet.nodes.resize(1);
    RouteNode* current = &packet.nodes.front();
    for (int i = 0; i < kDepth; ++i) {
        current->kind = RouteNode::Kind::Meta;
        current->label = "L";
        current->children.resize(1);
        current = &current->children.front();
    }
    current->kind = RouteNode::Kind::City;
    current->city = 42;

    const std::string encoded = city_tsp::encode_packet(packet);
    const city_tsp::RoutePacket decoded = city_tsp::decode_packet(encoded);
    CHECK(decoded == packet);
    CHECK(decoded.cost == 123);
    CHECK((city_tsp::expand_route(decoded) == std::vector<std::uint32_t>{42}));
}

void test_smap_roundtrip_and_corruption() {
    const city_tsp::Graph graph = build_same_system_graph();
    const city_tsp::Router original(graph);

    const std::string bytes = city_tsp::serialize_smap(graph, original.map());
    CHECK(bytes.size() > 40U);
    CHECK(bytes.compare(0, 4, "SMAP") == 0);

    city_tsp::LoadedStarMap loaded = city_tsp::deserialize_smap(bytes);
    CHECK(loaded.graph.size() == graph.size());
    CHECK(loaded.map.system_count() == original.map().system_count());
    CHECK(loaded.map.gate_count() == original.map().gate_count());

    city_tsp::Router restored(loaded.graph, std::move(loaded.map));
    const std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs = {
        {0, 2}, {0, 13}, {4, 12}, {10, 11}, {0, 9}, {13, 14}};
    for (const auto& [from, to] : pairs) {
        const city_tsp::RouteResult before = original.route(from, to);
        const city_tsp::RouteResult after = restored.route(from, to);
        CHECK(before.success() == after.success());
        CHECK(before.energy == after.energy);
        CHECK(before.path == after.path);
        CHECK(after.energy == dijkstra_distance(graph, from, to));
    }

    std::string bad_magic = bytes;
    bad_magic[0] = 'X';
    CHECK(throws_runtime_error(
        [&bad_magic] { static_cast<void>(city_tsp::deserialize_smap(bad_magic)); }));

    std::string truncated = bytes;
    truncated.resize(bytes.size() / 2U);
    CHECK(throws_runtime_error(
        [&truncated] { static_cast<void>(city_tsp::deserialize_smap(truncated)); }));

    CHECK(throws_runtime_error([] {
        static_cast<void>(city_tsp::deserialize_smap(std::string_view{}));
    }));

    std::string bad_checksum = bytes;
    bad_checksum.back() = static_cast<char>(bad_checksum.back() ^ 0x5A);
    CHECK(throws_runtime_error([&bad_checksum] {
        static_cast<void>(city_tsp::deserialize_smap(bad_checksum));
    }));

    // File helpers use the same encoder/decoder.
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() / "city_tsp_tests";
    std::filesystem::create_directories(directory);
    const std::filesystem::path path = directory / "roundtrip.smap";
    city_tsp::save_smap(path.string(), graph, original.map());
    city_tsp::LoadedStarMap from_disk = city_tsp::load_smap(path.string());
    city_tsp::Router disk_router(from_disk.graph, std::move(from_disk.map));
    const city_tsp::RouteResult disk_route = disk_router.route(0, 9);
    CHECK(disk_route.success());
    CHECK(disk_route.energy == dijkstra_distance(graph, 0, 9));

    // Hand-written text format: dump, parse, and rebuild the routing map.
    const std::string text = city_tsp::dump_star_map_text(graph);
    const city_tsp::Graph reparsed = city_tsp::parse_star_map_text(text);
    CHECK(reparsed.size() == graph.size());
    CHECK(reparsed.weight(0, 1) == graph.weight(0, 1));
    CHECK(reparsed.kind(10) == city_tsp::NodeKind::RelayGate);
    const city_tsp::Router text_router(reparsed);
    const city_tsp::RouteResult text_route = text_router.route(0, 2);
    CHECK(text_route.success());
    CHECK(text_route.energy == 4);
    CHECK((text_route.path == std::vector<std::uint32_t>{0, 1, 2}));

    CHECK(throws_runtime_error([] {
        static_cast<void>(city_tsp::parse_star_map_text("NOT A MAP"));
    }));
}

void test_route_batch() {
    const city_tsp::Graph graph = build_interstellar_graph();
    const city_tsp::Router router(graph);

    std::vector<city_tsp::RouteRequest> requests;
    for (std::uint32_t i = 0; i < 8U; ++i) {
        requests.push_back(city_tsp::RouteRequest{i, 40U - i});
        requests.push_back(city_tsp::RouteRequest{i * 4U, i * 4U + 7U});
    }
    requests.push_back(city_tsp::RouteRequest{5, 5});
    requests.push_back(city_tsp::RouteRequest{41, 0});

    const std::vector<city_tsp::RouteResult> results = router.route_batch(requests);
    CHECK(results.size() == requests.size());
    for (std::size_t i = 0; i < requests.size(); ++i) {
        const city_tsp::RouteRequest& request = requests[i];
        const city_tsp::RouteResult& result = results[i];
        if (request.from >= graph.size() || request.to >= graph.size()) {
            CHECK(result.status == city_tsp::RouteStatus::Invalid);
            continue;
        }
        const std::uint64_t reference =
            dijkstra_distance(graph, request.from, request.to);
        CHECK(result.success());
        if (result.success()) {
            CHECK(result.energy == reference);
            CHECK(route_energy(graph, result.path) == result.energy);
            CHECK(!result.packet.empty());
        }
    }

    CHECK(router.route_batch({}).empty());
}

} // namespace

int main() {
    test_packet_roundtrip_and_corruption();
    test_same_system_routing();
    test_same_system_external_shortcut();
    test_interstellar_pruning();
    test_dense_cluster_20();
    test_long_chain_300();
    test_disconnected_unreachable();
    test_deep_packet_lifecycle_10000();
    test_smap_roundtrip_and_corruption();
    test_route_batch();

    if (g_failures != 0) {
        std::cerr << g_failures << " test assertion(s) failed\n";
        return 1;
    }
    std::cout << "all city_tsp routing tests passed\n";
    return 0;
}
