#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string_view>

namespace city_tsp {

using Weight = std::uint32_t;

/// Sentinel for "there is no channel" in the adjacency matrix.
inline constexpr Weight INF = std::numeric_limits<Weight>::max();

/// Sentinel for unreachable distances in 64-bit cost space.
inline constexpr std::uint64_t INF_COST = std::numeric_limits<std::uint64_t>::max() / 4U;

/// A solar system may not contain more nodes than this by default.
inline constexpr std::size_t MAX_CLUSTER_SIZE = 16;

/// Sentinel node id (used for "no parent").
inline constexpr std::uint32_t NO_NODE = std::numeric_limits<std::uint32_t>::max();

/// Role of a node in the star map.
enum class NodeKind : std::uint8_t {
    Planet,     ///< Ordinary node inside a solar system.
    RelayGate,  ///< Long-range gateway joining solar systems.
    Satellite   ///< Degree-1 leaf orbiting a planet.
};

[[nodiscard]] constexpr std::string_view to_string(NodeKind kind) noexcept {
    switch (kind) {
    case NodeKind::Planet:
        return "Planet";
    case NodeKind::RelayGate:
        return "RelayGate";
    case NodeKind::Satellite:
        return "Satellite";
    }
    return "Unknown";
}

/// Lifecycle of one solar-system coroutine.
enum class SystemActivity : std::uint8_t {
    Unvisited,  ///< Coroutine created but never resumed.
    Active,     ///< Coroutine has work in its local priority queue.
    Paused,     ///< Coroutine is suspended in co_await, waiting for a gate.
    Ignored,    ///< Pruned by the corridor bound; must never be woken.
    Closed      ///< Coroutine finished or was deterministically shut down.
};

[[nodiscard]] constexpr std::string_view to_string(SystemActivity activity) noexcept {
    switch (activity) {
    case SystemActivity::Unvisited:
        return "Unvisited";
    case SystemActivity::Active:
        return "Active";
    case SystemActivity::Paused:
        return "Paused";
    case SystemActivity::Ignored:
        return "Ignored";
    case SystemActivity::Closed:
        return "Closed";
    }
    return "Unknown";
}

/// Point-to-point routing status.
enum class RouteStatus : std::uint8_t {
    Success,      ///< A finite route was found.
    Unreachable,  ///< No channel path exists.
    Invalid       ///< The request itself was malformed.
};

[[nodiscard]] constexpr std::string_view to_string(RouteStatus status) noexcept {
    switch (status) {
    case RouteStatus::Success:
        return "success";
    case RouteStatus::Unreachable:
        return "unreachable";
    case RouteStatus::Invalid:
        return "invalid";
    }
    return "unknown";
}

} // namespace city_tsp
