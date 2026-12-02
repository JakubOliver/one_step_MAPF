#include "algorithms/csp/recovery/full_mapf/FullMapfRegion.h"

#include <algorithm>
#include <array>
#include <limits>
#include <queue>

namespace FullMapfRecovery {
namespace detail {

std::vector<AgentCord> neighbors(const Map& map, AgentCord p) {
    const auto [x, y] = p;
    const std::array<AgentCord, 4> candidates{{
        {x + 1, y}, {x == 0 ? map.width : x - 1, y},
        {x, y + 1}, {x, y == 0 ? map.height : y - 1}
    }};

    std::vector<AgentCord> result;

    for (auto q : candidates) {
        if (map.isInBounds(q) && !map.isBlocked(q)) {
            result.push_back(q);
        }
    }

    return result;
}

namespace {

constexpr std::size_t max_cells = 80;

std::optional<std::set<AgentCord>> findCycle(const Map& map, AgentCord start) {
    const auto first_neighbors = neighbors(map, start);
    if (first_neighbors.size() != 2) {
        return std::nullopt;
    }

    std::vector<AgentCord> corridor{start};

    for (const auto first : first_neighbors) {
        AgentCord previous = start;
        AgentCord current = first;

        std::vector<AgentCord> side;

        while (true) {
            if (std::find(corridor.begin(), corridor.end(), current) != corridor.end() ||
                std::find(side.begin(), side.end(), current) != side.end() ||
                corridor.size() + side.size() >= max_cells
            ) {
                return std::nullopt;
            }

            side.push_back(current);
            auto adjacent = neighbors(map, current);

            if (adjacent.size() != 2) {
                if (adjacent.size() < 3) {
                    return std::nullopt;
                }

                break;
            }

            auto next = adjacent[0] == previous ? adjacent[1] : adjacent[0];

            previous = current;
            current = next;
        }

        if (first == first_neighbors.front()) {
            std::reverse(side.begin(), side.end());
            corridor.insert(corridor.begin(), side.begin(), side.end());
        } else {
            corridor.insert(corridor.end(), side.begin(), side.end());
        }
    }

    const auto source = corridor.front();
    const auto target = corridor.back();

    std::set<AgentCord> forbidden(corridor.begin() + 1, corridor.end() - 1);
    std::map<AgentCord, AgentCord> predecessor;
    std::queue<AgentCord> pending;

    predecessor.emplace(source, source);
    pending.push(source);

    while (!pending.empty() && !predecessor.contains(target)) {
        const auto current = pending.front();
        pending.pop();

        for (const auto next : neighbors(map, current)) {
            if (forbidden.contains(next) || predecessor.contains(next)) {
                continue;
            }

            predecessor.emplace(next, current);
            pending.push(next);
        }
    }

    if (!predecessor.contains(target)) {
        return std::nullopt;
    }

    std::set<AgentCord> cycle(corridor.begin(), corridor.end());

    for (auto current = target; current != source; current = predecessor.at(current)) {
        cycle.insert(current);
    }

    if (cycle.size() > max_cells) {
        return std::nullopt;
    }

    return cycle;
}

} // namespace
} // namespace detail

std::optional<Region> selectRegion(
    const Map& map,
    AgentCord start,
    RegionStrategy strategy,
    std::size_t call_count
) {
    if (!map.isInBounds(start) || map.isBlocked(start) || call_count == 0) {
        return std::nullopt;
    }

    if (strategy == RegionStrategy::TwoCycles) {
        return detail::findCycle(map, start);
    }

    const auto maximum = std::numeric_limits<std::size_t>::max();
    const auto radius = call_count > maximum / 5 ? maximum : call_count * 5;

    Region region{start};
    std::queue<std::pair<AgentCord, std::size_t>> pending;

    pending.emplace(start, 0);

    while (!pending.empty()) {
        const auto [position, distance] = pending.front();
        pending.pop();

        if (distance == radius) {
            continue;
        }

        for (const auto next : detail::neighbors(map, position)) {
            if (region.insert(next).second) {
                pending.emplace(next, distance + 1);
            }
        }
    }

    return region;
}

} // namespace FullMapfRecovery
