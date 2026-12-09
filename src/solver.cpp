#include "city_tsp/solver.hpp"

#include "city_tsp/coroutine.hpp"
#include "city_tsp/exact.hpp"
#include "city_tsp/packet.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace city_tsp {

std::string_view to_string(SolverEventKind kind) noexcept {
    switch (kind) {
    case SolverEventKind::AbsorbSuburb:
        return "absorb-suburb";
    case SolverEventKind::FoldDeadEnd:
        return "fold-dead-end";
    case SolverEventKind::RadioPacket:
        return "radio-packet";
    case SolverEventKind::RadioPaused:
        return "radio-paused";
    case SolverEventKind::CoroutineWoken:
        return "coroutine-woken";
    case SolverEventKind::RingCollapsed:
        return "ring-collapsed";
    case SolverEventKind::FallbackExact:
        return "fallback-exact";
    case SolverEventKind::Finalized:
        return "finalized";
    }
    return "unknown";
}

namespace {

struct Excursion {
    RouteNode node;
    std::uint64_t cost = 0;
};

[[nodiscard]] std::vector<std::uint32_t>
normalise_route(const std::vector<std::uint32_t>& raw) {
    std::vector<std::uint32_t> result;
    result.reserve(raw.size());
    for (const std::uint32_t city : raw) {
        if (result.empty() || result.back() != city) {
            result.push_back(city);
        }
    }
    return result;
}

class HybridSolver {
public:
    HybridSolver(const Graph& graph, SolverOptions options)
        : graph_(graph),
          options_(options),
          states_(graph.size(), CityState::Active),
          initial_states_(graph.size(), CityState::Active),
          excursions_(graph.size()),
          events_() {}

    [[nodiscard]] TspResult run() {
        if (graph_.size() == 0) {
            return failure("graph is empty");
        }
        if (!graph_.connected()) {
            return failure("graph is not connected");
        }

        assign_initial_states();

        try {
            std::size_t guard = 0;
            const std::size_t guard_limit = graph_.size() * 16U + 256U;
            while (graph_.active_count() > 1U) {
                if (++guard > guard_limit) {
                    throw std::runtime_error("graph reduction did not converge");
                }

                for (;;) {
                    const auto leaf = find_leaf();
                    if (!leaf) {
                        break;
                    }
                    fold_leaf(*leaf);
                }
                if (graph_.active_count() <= 1U) {
                    break;
                }

                if (const auto cycle = find_pendant_cycle(options_.max_ring_size)) {
                    collapse_ring(*cycle);
                    continue;
                }

                if (!collapse_fallback()) {
                    throw std::runtime_error(
                        "no pendant ring within MAX_RING_SIZE and the remaining core "
                        "cannot be solved exactly");
                }
            }

            if (graph_.active_count() != 1U) {
                throw std::runtime_error("reduction left more than one macro city");
            }
            finalise();
        } catch (const std::exception& error) {
            result_.success = false;
            result_.optimal = false;
            result_.message = error.what();
            result_.final_states = states_;
            result_.history = encode_packet_stream(history_packets_);
            result_.events = events_;
            result_.stats = stats_;
        }
        return result_;
    }

private:
    [[nodiscard]] TspResult failure(std::string message) {
        result_.success = false;
        result_.optimal = false;
        result_.message = std::move(message);
        result_.initial_states = initial_states_;
        result_.final_states = states_;
        result_.history = encode_packet_stream(history_packets_);
        result_.events = events_;
        result_.stats = stats_;
        return result_;
    }

    void assign_initial_states() {
        for (const std::uint32_t v : graph_.active_vertices()) {
            if (graph_.degree(v) == 1U) {
                const auto neighbours = graph_.neighbors(v);
                const Weight w = graph_.weight(v, neighbours.front());
                states_[v] =
                    w < options_.suburb_threshold ? CityState::Suburb : CityState::DeadEnd;
            } else {
                states_[v] = CityState::Active;
            }
        }
        initial_states_ = states_;
        result_.initial_states = initial_states_;
    }

    [[nodiscard]] std::optional<std::uint32_t> find_leaf() const {
        if (graph_.active_count() <= 1U) {
            return std::nullopt;
        }
        for (const std::uint32_t v : graph_.active_vertices()) {
            if (graph_.degree(v) == 1U) {
                return v;
            }
        }
        return std::nullopt;
    }

    [[nodiscard]] RoutePacket excursion_packet(std::uint32_t city) const {
        RoutePacket packet;
        packet.closed = true;
        for (const Excursion& excursion : excursions_[city]) {
            packet.cost += excursion.cost;
            packet.nodes.push_back(excursion.node);
        }
        return packet;
    }

    [[nodiscard]] std::uint64_t excursions_cost(std::uint32_t city) const {
        std::uint64_t total = 0;
        for (const Excursion& excursion : excursions_[city]) {
            total += excursion.cost;
        }
        return total;
    }

    void fold_leaf(std::uint32_t leaf) {
        const auto neighbours = graph_.neighbors(leaf);
        if (neighbours.size() != 1U) {
            throw std::logic_error("leaf does not have exactly one neighbour");
        }
        const std::uint32_t parent = neighbours.front();
        const Weight w = graph_.weight(leaf, parent);
        if (w == INF) {
            throw std::logic_error("leaf edge is absent");
        }

        const RoutePacket nested = excursion_packet(leaf);
        const std::string nested_encoded = encode_packet(nested);
        const CityState state = states_[leaf];

        std::string encoded;
        SolverEventKind kind = SolverEventKind::FoldDeadEnd;
        if (state == CityState::Suburb) {
            encoded = make_leaf_absorption_packet(
                leaf, parent, w, CityState::Suburb, nested_encoded);
            ++stats_.suburbs_absorbed;
            kind = SolverEventKind::AbsorbSuburb;
        } else {
            auto coroutine = fold_dead_end_coroutine(leaf, parent, w, nested_encoded);
            if (!coroutine.next()) {
                throw std::runtime_error("dead-end coroutine produced no packet");
            }
            encoded = coroutine.value();
            ++stats_.dead_ends_folded;
            kind = SolverEventKind::FoldDeadEnd;
        }

        RoutePacket packet = decode_packet(encoded);
        if (packet.nodes.size() != 1U) {
            throw std::runtime_error("leaf packet must contain exactly one meta node");
        }

        excursions_[parent].push_back(Excursion{packet.nodes.front(), packet.cost});
        history_packets_.push_back(packet);

        graph_.remove_vertex(leaf);
        states_[leaf] = CityState::Collapsed;
        excursions_[leaf].clear();

        SolverEvent event;
        event.kind = kind;
        event.city = leaf;
        event.other = parent;
        event.cost = packet.cost;
        event.packet_size = encoded.size();
        event.detail = state == CityState::Suburb ? "suburb absorbed" : "dead end folded";
        events_.push_back(std::move(event));
    }

    [[nodiscard]] std::optional<std::vector<std::uint32_t>>
    find_pendant_cycle(std::size_t max_size) const {
        if (max_size < 3U) {
            return std::nullopt;
        }

        for (const std::uint32_t start : graph_.active_vertices()) {
            if (graph_.degree(start) < 2U) {
                continue;
            }
            for (const std::uint32_t first : graph_.neighbors(start)) {
                std::vector<std::uint32_t> path{start};
                std::uint32_t previous = start;
                std::uint32_t current = first;
                bool simple = true;

                while (current != start) {
                    if (graph_.degree(current) != 2U) {
                        simple = false;
                        break;
                    }
                    if (path.size() >= max_size) {
                        simple = false;
                        break;
                    }
                    if (std::find(path.begin(), path.end(), current) != path.end()) {
                        simple = false;
                        break;
                    }
                    path.push_back(current);

                    const auto next_nodes = graph_.neighbors(current);
                    if (next_nodes.size() != 2U) {
                        simple = false;
                        break;
                    }
                    const std::uint32_t next =
                        next_nodes[0] == previous ? next_nodes[1] : next_nodes[0];
                    previous = current;
                    current = next;
                }

                if (simple && current == start && path.size() >= 3U &&
                    path.size() <= max_size) {
                    return path;
                }
            }
        }
        return std::nullopt;
    }

    void append_radio_history(const RadioEvent& event) {
        RoutePacket history;
        history.closed = false;
        history.cost = event.total_packet_size();

        std::vector<RouteNode> children;
        if (!event.left_packet.empty()) {
            const RoutePacket left = decode_packet(event.left_packet);
            children.insert(children.end(), left.nodes.begin(), left.nodes.end());
        }
        if (!event.right_packet.empty()) {
            const RoutePacket right = decode_packet(event.right_packet);
            children.insert(children.end(), right.nodes.begin(), right.nodes.end());
        }
        history.nodes.push_back(RouteNode::make_meta("RADIO", std::move(children)));
        history_packets_.push_back(std::move(history));
    }

    void consume_radio_event(const RadioEvent& event) {
        switch (event.type) {
        case RadioEvent::Type::Packet: {
            ++stats_.radio_packets;
            for (const std::uint32_t id : event.ring) {
                states_[id] = CityState::Active;
            }
            append_radio_history(event);

            SolverEvent entry;
            entry.kind = SolverEventKind::RadioPacket;
            entry.city = event.ring.front();
            entry.packet_size = event.total_packet_size();
            entry.detail = "tick " + std::to_string(event.tick) + ", left " +
                           std::to_string(event.left_cities) + ", right " +
                           std::to_string(event.right_cities);
            events_.push_back(std::move(entry));
            break;
        }
        case RadioEvent::Type::Paused: {
            ++stats_.coroutine_pauses;
            for (const std::uint32_t id : event.ring) {
                states_[id] = CityState::Paused;
            }
            append_radio_history(event);

            SolverEvent entry;
            entry.kind = SolverEventKind::RadioPaused;
            entry.city = event.ring.front();
            entry.packet_size = event.total_packet_size();
            entry.detail = "timeout at tick " + std::to_string(event.tick) +
                           "; frame preserved";
            events_.push_back(std::move(entry));
            break;
        }
        case RadioEvent::Type::RingDetected: {
            SolverEvent entry;
            entry.kind = SolverEventKind::RadioPacket;
            entry.city = event.ring.front();
            entry.packet_size = event.total_packet_size();
            entry.detail = "ring closed at tick " + std::to_string(event.tick);
            events_.push_back(std::move(entry));
            break;
        }
        case RadioEvent::Type::Failed:
            throw std::runtime_error("radio probe failed: ring is too small");
        }
    }

    void collapse_ring(const std::vector<std::uint32_t>& cycle) {
        if (cycle.size() < 3U) {
            throw std::logic_error("ring is too small");
        }

        ExactCycle exact;
        bool detected = false;

        RadioProbe probe(radio_ring_probe(cycle, options_.radio_timeout, 1));
        std::optional<RadioEvent> pending;
        for (;;) {
            if (!pending) {
                if (!probe.next()) {
                    break;
                }
                pending = probe.value();
            }

            const RadioEvent event = *pending;
            pending.reset();
            consume_radio_event(event);

            if (event.type == RadioEvent::Type::Paused) {
                if (!exact.found) {
                    exact = held_karp_cycle(graph_, event.ring);
                }
                if (!exact.found) {
                    throw std::runtime_error("Held-Karp could not close the paused ring");
                }
                for (const std::uint32_t id : event.ring) {
                    states_[id] = CityState::Active;
                }
                ++stats_.coroutine_wakes;

                SolverEvent wake;
                wake.kind = SolverEventKind::CoroutineWoken;
                wake.city = event.ring.front();
                wake.cost = exact.cost;
                wake.detail = "paused frames resumed after exact ring solve";
                events_.push_back(std::move(wake));

                probe.wake();
                if (!probe.done()) {
                    pending = probe.value();
                }
            } else if (event.type == RadioEvent::Type::RingDetected) {
                detected = true;
                if (!exact.found) {
                    exact = held_karp_cycle(graph_, event.ring);
                }
            }
        }

        if (!detected) {
            throw std::runtime_error("radio probe ended without a closed ring");
        }
        if (!exact.found) {
            exact = held_karp_cycle(graph_, cycle);
        }
        if (!exact.found) {
            throw std::runtime_error("exact solver could not find a ring cycle");
        }

        const std::uint64_t collapsed_cost =
            apply_cycle(exact.order, exact.cost, "RING");
        ++stats_.rings_collapsed;

        SolverEvent entry;
        entry.kind = SolverEventKind::RingCollapsed;
        entry.city = exact.order.front();
        entry.cost = collapsed_cost;
        entry.packet_size = encode_packet(history_packets_.back()).size();
        entry.detail = "ring size " + std::to_string(cycle.size());
        events_.push_back(std::move(entry));
    }

    [[nodiscard]] std::uint64_t apply_cycle(const std::vector<std::uint32_t>& order,
                                            std::uint64_t cycle_cost,
                                            const std::string& label) {
        if (order.size() < 2U || order.front() != order.back()) {
            throw std::logic_error("cycle order must be closed");
        }

        const std::uint32_t start = order.front();
        std::vector<std::uint32_t> members;
        members.reserve(order.size() - 1U);
        for (std::size_t i = 0; i + 1U < order.size(); ++i) {
            if (graph_.is_removed(order[i])) {
                throw std::logic_error("cycle references a collapsed city");
            }
            members.push_back(order[i]);
        }

        std::uint64_t total_cost = cycle_cost;
        for (const std::uint32_t city : members) {
            total_cost += excursions_cost(city);
        }

        std::vector<RouteNode> children;
        for (std::size_t i = 0; i + 1U < order.size(); ++i) {
            const std::uint32_t city = order[i];
            children.push_back(RouteNode::make_city(city));
            for (const Excursion& excursion : excursions_[city]) {
                children.push_back(excursion.node);
            }
        }
        children.push_back(RouteNode::make_city(start));

        RoutePacket packet;
        packet.closed = true;
        packet.cost = total_cost;
        packet.nodes.push_back(RouteNode::make_meta(label, std::move(children)));

        for (const std::uint32_t city : members) {
            excursions_[city].clear();
            states_[city] = CityState::Collapsed;
            if (city != start) {
                graph_.remove_vertex(city);
            }
        }
        excursions_[start].push_back(Excursion{packet.nodes.front(), total_cost});
        history_packets_.push_back(std::move(packet));
        return total_cost;
    }

    [[nodiscard]] bool collapse_fallback() {
        const auto active = graph_.active_vertices();
        if (active.size() <= 1U) {
            return active.size() == 1U;
        }
        if (active.size() > 16U) {
            return false;
        }

        const ExactCycle exact = held_karp_cycle(graph_, active);
        if (!exact.found) {
            return false;
        }

        const std::uint64_t cost = apply_cycle(exact.order, exact.cost, "FALLBACK");
        stats_.fallback_vertices = active.size();

        SolverEvent entry;
        entry.kind = SolverEventKind::FallbackExact;
        entry.city = exact.order.front();
        entry.cost = cost;
        entry.detail = "exact fallback over " + std::to_string(active.size()) + " macro cities";
        events_.push_back(std::move(entry));
        return true;
    }

    void finalise() {
        const auto active = graph_.active_vertices();
        if (active.size() != 1U) {
            throw std::runtime_error("finalisation requires exactly one macro city");
        }
        const std::uint32_t root = active.front();
        const std::uint64_t expected_cost = excursions_cost(root);

        std::vector<RouteNode> children;
        children.push_back(RouteNode::make_city(root));
        for (const Excursion& excursion : excursions_[root]) {
            children.push_back(excursion.node);
        }

        RoutePacket final_packet;
        final_packet.closed = true;
        final_packet.cost = expected_cost;
        final_packet.nodes.push_back(RouteNode::make_meta("HUB", std::move(children)));

        const std::string encoded = encode_packet(final_packet);
        const RoutePacket decoded = decode_packet(encoded);
        if (!(decoded == final_packet)) {
            throw std::runtime_error("final packet failed the round-trip check");
        }

        std::vector<std::uint32_t> tour = normalise_route(expand_route(decoded));
        if (tour.empty()) {
            throw std::runtime_error("expanded route is empty");
        }
        if (tour.size() == 1U) {
            tour.push_back(tour.front());
        }
        if (tour.front() != tour.back()) {
            tour.push_back(tour.front());
        }

        std::uint64_t actual_cost = 0;
        std::vector<bool> seen(graph_.size(), false);
        for (std::size_t i = 0; i < tour.size(); ++i) {
            if (tour[i] >= graph_.size()) {
                throw std::runtime_error("expanded route references an unknown city");
            }
            seen[tour[i]] = true;
            if (i == 0U) {
                continue;
            }
            const Weight w = graph_.weight(tour[i - 1U], tour[i]);
            if (w == INF) {
                throw std::runtime_error("expanded route uses a missing edge");
            }
            actual_cost += w;
        }
        for (std::size_t i = 0; i < seen.size(); ++i) {
            if (!seen[i]) {
                throw std::runtime_error("expanded route does not visit city " +
                                         std::to_string(i));
            }
        }
        if (actual_cost != expected_cost) {
            throw std::runtime_error("expanded cost " + std::to_string(actual_cost) +
                                     " differs from accumulated cost " +
                                     std::to_string(expected_cost));
        }

        states_[root] = CityState::Collapsed;
        history_packets_.push_back(decoded);

        result_.success = true;
        result_.optimal = true;
        result_.cost = actual_cost;
        result_.tour = std::move(tour);
        result_.packet = encoded;
        result_.history = encode_packet_stream(history_packets_);
        result_.initial_states = initial_states_;
        result_.final_states = states_;
        result_.events = events_;
        result_.stats = stats_;
        result_.message = "ok";

        SolverEvent entry;
        entry.kind = SolverEventKind::Finalized;
        entry.city = root;
        entry.cost = actual_cost;
        entry.packet_size = encoded.size();
        entry.detail = "expanded " + std::to_string(result_.tour.size() - 1U) + " legs";
        result_.events.push_back(std::move(entry));
    }

    Graph graph_;
    SolverOptions options_;
    std::vector<CityState> states_;
    std::vector<CityState> initial_states_;
    std::vector<std::vector<Excursion>> excursions_;
    std::vector<RoutePacket> history_packets_;
    std::vector<SolverEvent> events_;
    SolveStats stats_;
    TspResult result_;
};

} // namespace

TspResult solve_tsp(const Graph& graph, const SolverOptions& options) {
    HybridSolver solver(graph, options);
    return solver.run();
}

} // namespace city_tsp

// Full audit target
