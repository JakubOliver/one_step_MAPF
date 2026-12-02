#include "algorithms/csp/fitness/DistanceCache.h"

#include <stdexcept>

DistanceCache::DistanceCache(const Map& map, const std::vector<Scenario>& scenarios)
    : width(map.width), height(map.height) {
    for (const auto& scenario : scenarios) {
        const AgentCord goal{scenario.goalX, scenario.goalY};

        if (distances.contains(goal)) {
            continue;
        }

        if (!map.isInBounds(goal) || map.isBlocked(goal)) {
            throw std::invalid_argument("Shortest-path fitness requires a valid goal");
        }

        distances.emplace(goal, map.distancesFrom(goal));
    }

    for (const auto& scenario : scenarios) {
        distance({scenario.startX, scenario.startY}, {scenario.goalX, scenario.goalY});
    }
}

std::size_t DistanceCache::distance(AgentCord position, AgentCord goal) const {
    if (position.first >= width || position.second >= height) {
        throw std::invalid_argument("Shortest-path fitness position is outside the map");
    }

    const auto result = distances.at(goal).at(position.second * width + position.first);
    if (result == Map::unreachable) {
        throw std::invalid_argument("Goal is unreachable from the agent's position");
    }

    return result;
}
