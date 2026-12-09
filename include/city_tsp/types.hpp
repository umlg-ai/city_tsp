#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string_view>

namespace city_tsp {

using Weight = std::uint32_t;

/// Sentinel for "there is no edge" in the adjacency matrix.
inline constexpr Weight INF = std::numeric_limits<Weight>::max();

/// A ring larger than this is not handed to the exact solver.
inline constexpr std::size_t MAX_RING_SIZE = 16;

/// Edges shorter than this turn a degree-1 city into an absorbed suburb.
inline constexpr Weight SUBURB_THRESHOLD = 5;

/// Radio ticks before an unfinished probe is paused.
inline constexpr int RADIO_TIMEOUT = 3;

/// Finite-state machine of a city during graph reduction.
enum class CityState : std::uint8_t {
    Suburb,    ///< Short leaf absorbed into its parent city.
    DeadEnd,   ///< Long leaf folded by the dead-end coroutine.
    Active,    ///< Relay that participates in radio probing.
    Paused,    ///< Coroutine frame suspended while an exact ring is solved.
    Collapsed  ///< Folded into a meta node / ring.
};

[[nodiscard]] constexpr std::string_view to_string(CityState state) noexcept {
    switch (state) {
    case CityState::Suburb:
        return "Suburb";
    case CityState::DeadEnd:
        return "DeadEnd";
    case CityState::Active:
        return "Active";
    case CityState::Paused:
        return "Paused";
    case CityState::Collapsed:
        return "Collapsed";
    }
    return "Unknown";
}

} // namespace city_tsp
