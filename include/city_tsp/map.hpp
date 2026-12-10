#pragma once

#include "city_tsp/graph.hpp"
#include "city_tsp/types.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace city_tsp {

struct MapOptions {
    std::size_t max_cluster_size = MAX_CLUSTER_SIZE;
};

class RoutingMap;
struct LoadedStarMap;
class StarThreadPool;

/// Serialises / parses only the map-specific section of a `.smap` file. The
/// graph section is handled by `storage.cpp`; keeping this split avoids a
/// second copy of the adjacency data inside `RoutingMap`.
[[nodiscard]] std::string encode_smap_map(const RoutingMap& map);
[[nodiscard]] RoutingMap decode_smap_map(const Graph& graph,
                                         const MapOptions& options,
                                         std::string_view bytes);

/// One solar system: a dense local cluster with zero or more relay gates.
struct SolarSystemInfo {
    std::vector<std::uint32_t> planets;
    std::vector<std::uint32_t> gates;
    std::vector<std::uint32_t> nodes;             ///< planets then gates
    std::vector<std::size_t> gate_indices;        ///< global gate table rows
    std::vector<std::vector<std::uint64_t>> dist; ///< local all-pairs distances
    std::vector<std::vector<std::uint32_t>> next; ///< local next-hop reconstruction
};

/// Immutable, precomputed star map.
///
/// Build performs the expensive work exactly once:
///  * classifies satellites / planets / relay gates;
///  * splits planets into solar systems;
///  * computes every planet-to-gate shortest path locally;
///  * computes an ALT landmark table (distances from every gate to all nodes).
class RoutingMap {
public:
    [[nodiscard]] static RoutingMap build(const Graph& graph,
                                          const MapOptions& options = {},
                                          StarThreadPool* pool = nullptr);

    [[nodiscard]] const Graph& graph() const noexcept { return *graph_; }
    [[nodiscard]] const MapOptions& options() const noexcept { return options_; }

    [[nodiscard]] std::size_t system_count() const noexcept { return systems_.size(); }
    [[nodiscard]] const SolarSystemInfo& system(std::size_t id) const;
    [[nodiscard]] std::optional<std::size_t> system_of(std::uint32_t node) const;

    [[nodiscard]] bool is_satellite(std::uint32_t node) const;
    [[nodiscard]] std::uint32_t satellite_host(std::uint32_t satellite) const;
    [[nodiscard]] Weight satellite_orbit(std::uint32_t satellite) const;

    [[nodiscard]] std::size_t gate_count() const noexcept { return gates_.size(); }
    [[nodiscard]] const std::vector<std::uint32_t>& gates() const noexcept { return gates_; }
    [[nodiscard]] std::optional<std::size_t> gate_index(std::uint32_t node) const;

    /// Evenly spread subset of gate indices used as ALT landmarks by the router.
    /// The full per-gate distance tables are still precomputed; using a bounded
    /// landmark set keeps per-query heuristic evaluation cheap on large maps.
    [[nodiscard]] std::size_t landmark_count() const noexcept {
        return landmark_gates_.size();
    }
    [[nodiscard]] std::size_t landmark_gate(std::size_t landmark) const noexcept {
        return landmark_gates_[landmark];
    }
    [[nodiscard]] std::uint64_t gate_distance(std::size_t gate_index,
                                              std::uint32_t node) const;
    [[nodiscard]] const std::vector<std::uint64_t>& gate_distances(
        std::size_t gate_index) const;

    [[nodiscard]] std::uint64_t local_distance(std::uint32_t a, std::uint32_t b) const;
    [[nodiscard]] std::vector<std::uint32_t> local_path(std::uint32_t a,
                                                        std::uint32_t b) const;

private:
    RoutingMap(const Graph& graph, MapOptions options);

    friend struct LoadedStarMap;
    friend std::string encode_smap_map(const RoutingMap& map);
    friend RoutingMap decode_smap_map(const Graph& graph,
                                      const MapOptions& options,
                                      std::string_view bytes);

    const Graph* graph_ = nullptr;
    MapOptions options_{};
    std::vector<std::uint8_t> satellite_;
    std::vector<std::uint32_t> satellite_host_;
    std::vector<Weight> satellite_orbit_;
    std::vector<std::int32_t> system_of_;
    std::vector<std::int32_t> local_pos_;
    std::vector<std::int32_t> gate_index_;
    std::vector<SolarSystemInfo> systems_;
    std::vector<std::uint32_t> gates_;
    std::vector<std::size_t> landmark_gates_;
    std::vector<std::vector<std::uint64_t>> gate_dist_;
};

} // namespace city_tsp
