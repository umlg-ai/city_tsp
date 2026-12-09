#pragma once

#include "city_tsp/types.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace city_tsp {

/// A node of a route tree. Meta nodes keep ordered children, so nested
/// collapsed rings/suburbs can be expanded without losing traversal order.
struct RouteNode {
    enum class Kind : std::uint8_t { City, Meta };

    Kind kind = Kind::City;
    std::uint32_t city = 0;
    std::string label;
    std::vector<RouteNode> children;

    [[nodiscard]] static RouteNode make_city(std::uint32_t id);
    [[nodiscard]] static RouteNode make_meta(std::string label,
                                            std::vector<RouteNode> children = {});

    [[nodiscard]] bool operator==(const RouteNode&) const = default;
};

/// The radio packet / route history unit.
struct RoutePacket {
    bool closed = true;
    std::uint64_t cost = 0;
    std::vector<RouteNode> nodes;

    [[nodiscard]] bool operator==(const RoutePacket&) const = default;
};

/// Binary encoding into std::string. City ids and child counts use LEB128.
[[nodiscard]] std::string encode_packet(const RoutePacket& packet);
[[nodiscard]] RoutePacket decode_packet(std::string_view bytes);

/// A length-prefixed stream of packets, used for the accumulated history.
[[nodiscard]] std::string encode_packet_stream(const std::vector<RoutePacket>& packets);
[[nodiscard]] std::vector<RoutePacket> decode_packet_stream(std::string_view bytes);

/// Flattens nested meta nodes into the ordered list of visited city ids.
[[nodiscard]] std::vector<std::uint32_t> expand_route(const RoutePacket& packet);
[[nodiscard]] std::vector<std::uint32_t> expand_node(const RouteNode& node);

} // namespace city_tsp

// Full audit target
