#pragma once

#include "city_tsp/graph.hpp"
#include "city_tsp/map.hpp"

#include <string>
#include <string_view>

namespace city_tsp {

/// A graph plus its precomputed routing map, loaded together so the map's
/// internal graph pointer stays valid across moves.
struct LoadedStarMap {
    Graph graph;
    RoutingMap map;

    LoadedStarMap(Graph graph, RoutingMap map);
    LoadedStarMap(const LoadedStarMap&) = delete;
    LoadedStarMap& operator=(const LoadedStarMap&) = delete;
    LoadedStarMap(LoadedStarMap&& other) noexcept;
    LoadedStarMap& operator=(LoadedStarMap&& other) noexcept;
    ~LoadedStarMap() = default;
};

/// Serialises a star map into the compact binary `.smap` representation.
[[nodiscard]] std::string serialize_smap(const Graph& graph,
                                         const RoutingMap& map);

/// Loads an in-memory `.smap` blob. Throws `std::runtime_error` when the
/// header, offsets or checksum are invalid.
[[nodiscard]] LoadedStarMap deserialize_smap(std::string_view bytes);

void save_smap(const std::string& path, const Graph& graph, const RoutingMap& map);
[[nodiscard]] LoadedStarMap load_smap(const std::string& path);

/// Human-readable map description for small hand-written maps.
[[nodiscard]] std::string dump_star_map_text(const Graph& graph);
[[nodiscard]] Graph parse_star_map_text(std::string_view text);
void save_star_map_text(const std::string& path, const Graph& graph);
[[nodiscard]] Graph load_star_map_text(const std::string& path);

} // namespace city_tsp
