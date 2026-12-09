#include "city_tsp/coroutine.hpp"

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace city_tsp {
namespace {

RoutePacket make_path_packet(const std::vector<RouteNode>& nodes) {
    RoutePacket packet;
    packet.closed = false;
    packet.nodes = nodes;
    return packet;
}

} // namespace

std::string make_leaf_absorption_packet(std::uint32_t leaf,
                                        std::uint32_t parent,
                                        Weight weight,
                                        CityState state,
                                        std::string_view nested_packet) {
    RoutePacket nested;
    if (!nested_packet.empty()) {
        nested = decode_packet(nested_packet);
    }

    std::vector<RouteNode> children;
    children.push_back(RouteNode::make_city(parent));
    children.push_back(RouteNode::make_city(leaf));
    for (const RouteNode& node : nested.nodes) {
        children.push_back(node);
    }
    children.push_back(RouteNode::make_city(parent));

    RoutePacket result;
    result.closed = true;
    result.cost = static_cast<std::uint64_t>(weight) * 2U + nested.cost;
    result.nodes.push_back(
        RouteNode::make_meta(state == CityState::Suburb ? "SUBURB" : "DEADEND",
                             std::move(children)));
    return encode_packet(result);
}

Generator<std::string> fold_dead_end_coroutine(std::uint32_t leaf,
                                               std::uint32_t parent,
                                               Weight weight,
                                               std::string_view nested_packet) {
    // The coroutine has a single yield, but it is a genuine stackless frame:
    // the packet is materialised lazily and the caller owns the encoded string.
    co_yield make_leaf_absorption_packet(
        leaf, parent, weight, CityState::DeadEnd, nested_packet);
}

Generator<RadioEvent> radio_ring_probe(std::vector<std::uint32_t> cycle,
                                       int timeout,
                                       int max_pauses) {
    RadioEvent failure;
    failure.type = RadioEvent::Type::Failed;
    failure.tick = 0;
    failure.ring = cycle;
    if (cycle.size() < 3) {
        co_yield failure;
        co_return;
    }

    const int safe_timeout = timeout > 0 ? timeout : 1;
    const int safe_pauses = max_pauses > 0 ? max_pauses : 0;

    std::vector<RouteNode> left_nodes;
    std::vector<RouteNode> right_nodes;
    std::size_t left = 1;
    std::size_t right = cycle.size() - 1;
    int tick = 0;
    int pauses = 0;

    while (left <= right) {
        left_nodes.push_back(RouteNode::make_city(cycle[left]));
        ++left;

        if (left <= right) {
            right_nodes.push_back(RouteNode::make_city(cycle[right]));
            --right;
        }

        ++tick;
        const std::string left_packet = encode_packet(make_path_packet(left_nodes));
        const std::string right_packet = encode_packet(make_path_packet(right_nodes));

        RadioEvent packet;
        packet.type = RadioEvent::Type::Packet;
        packet.tick = tick;
        packet.left_cities = left_nodes.size();
        packet.right_cities = right_nodes.size();
        packet.left_packet = left_packet;
        packet.right_packet = right_packet;
        packet.ring = cycle;
        co_yield packet;

        if (tick >= safe_timeout && left <= right && pauses < safe_pauses) {
            ++pauses;
            RadioEvent paused;
            paused.type = RadioEvent::Type::Paused;
            paused.tick = tick;
            paused.left_cities = left_nodes.size();
            paused.right_cities = right_nodes.size();
            paused.left_packet = left_packet;
            paused.right_packet = right_packet;
            paused.ring = cycle;
            co_yield paused;
            co_await pause_coroutine();
        }
    }

    RadioEvent detected;
    detected.type = RadioEvent::Type::RingDetected;
    detected.tick = tick;
    detected.left_cities = left_nodes.size();
    detected.right_cities = right_nodes.size();
    detected.left_packet = encode_packet(make_path_packet(left_nodes));
    detected.right_packet = encode_packet(make_path_packet(right_nodes));
    detected.ring = std::move(cycle);
    co_yield detected;
}

} // namespace city_tsp

// Full audit target
