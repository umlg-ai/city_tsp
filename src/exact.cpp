#include "city_tsp/exact.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace city_tsp {
namespace {

constexpr std::uint64_t kInfCost = std::numeric_limits<std::uint64_t>::max() / 4U;

} // namespace

ExactCycle held_karp_cycle(const Graph& graph, const std::vector<std::uint32_t>& city_ids) {
    ExactCycle result;
    if (city_ids.empty()) {
        return result;
    }
    if (city_ids.size() > 20) {
        throw std::invalid_argument("Held-Karp is limited to 20 cities");
    }

    const std::size_t m = city_ids.size();
    if (m == 1) {
        result.found = true;
        result.cost = 0;
        result.order = {city_ids.front(), city_ids.front()};
        return result;
    }

    const std::size_t others = m - 1;
    const std::size_t state_count = std::size_t{1} << others;
    std::vector<std::vector<std::uint64_t>> dp(
        state_count, std::vector<std::uint64_t>(others, kInfCost));
    std::vector<std::vector<int>> parent(
        state_count, std::vector<int>(others, -1));

    const std::uint32_t start = city_ids.front();
    for (std::size_t j = 0; j < others; ++j) {
        const Weight w = graph.weight(start, city_ids[j + 1]);
        if (w != INF) {
            dp[std::size_t{1} << j][j] = w;
        }
    }

    for (std::size_t mask = 1; mask < state_count; ++mask) {
        for (std::size_t last = 0; last < others; ++last) {
            if ((mask & (std::size_t{1} << last)) == 0U) {
                continue;
            }
            const std::uint64_t base = dp[mask][last];
            if (base == kInfCost) {
                continue;
            }
            for (std::size_t next = 0; next < others; ++next) {
                if ((mask & (std::size_t{1} << next)) != 0U) {
                    continue;
                }
                const Weight w = graph.weight(city_ids[last + 1], city_ids[next + 1]);
                if (w == INF) {
                    continue;
                }
                const std::size_t next_mask = mask | (std::size_t{1} << next);
                const std::uint64_t candidate = base + w;
                if (candidate < dp[next_mask][next]) {
                    dp[next_mask][next] = candidate;
                    parent[next_mask][next] = static_cast<int>(last);
                }
            }
        }
    }

    const std::size_t full = state_count - 1;
    std::uint64_t best = kInfCost;
    std::size_t best_last = 0;
    for (std::size_t last = 0; last < others; ++last) {
        const Weight w = graph.weight(city_ids[last + 1], start);
        if (w == INF || dp[full][last] == kInfCost) {
            continue;
        }
        const std::uint64_t candidate = dp[full][last] + w;
        if (candidate < best) {
            best = candidate;
            best_last = last;
        }
    }

    if (best == kInfCost) {
        return result;
    }

    std::vector<std::uint32_t> reversed;
    std::size_t mask = full;
    std::size_t last = best_last;
    while (mask != 0U) {
        reversed.push_back(city_ids[last + 1]);
        const std::size_t bit = std::size_t{1} << last;
        const int previous = parent[mask][last];
        mask ^= bit;
        if (mask == 0U) {
            break;
        }
        if (previous < 0) {
            // Should not happen when a finite DP path exists.
            return result;
        }
        last = static_cast<std::size_t>(previous);
    }
    std::reverse(reversed.begin(), reversed.end());

    result.found = true;
    result.cost = best;
    result.order.reserve(m + 1);
    result.order.push_back(start);
    result.order.insert(result.order.end(), reversed.begin(), reversed.end());
    result.order.push_back(start);
    return result;
}

} // namespace city_tsp
