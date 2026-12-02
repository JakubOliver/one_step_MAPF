#include "algorithms/csp/recovery/RecoveryDistance.h"

#include <set>
#include <utility>

RecoveryDistance::RecoveryDistance(Fitness::DistanceFunction fallback)
    : fallback(std::move(fallback)) {}

void RecoveryDistance::clear() {
    fields.clear();
}

std::size_t RecoveryDistance::recompute(
    const Map& map,
    const std::vector<Agent>& agents,
    bool all_agents
) {
    fields.clear();
    width = map.width;
    height = map.height;

    for (const auto& agent : agents) {
        if (agent.isAtGoal()) {
            continue;
        }

        std::set<AgentCord> obstacles;
        for (const auto& other : agents) {
            if (other.id != agent.id && (all_agents || other.isAtGoal())) {
                obstacles.insert(other.position);
            }
        }

        if (obstacles.contains(agent.goal)) {
            continue;
        }

        auto field = map.distancesFrom(agent.goal, obstacles);
        if (field[agent.position.second * width + agent.position.first] != Map::unreachable) {
            fields.emplace(agent.id, std::move(field));
        }
    }

    return fields.size();
}

uint64_t RecoveryDistance::distance(const Agent& agent) const {
    const auto it = fields.find(agent.id);

    if (it != fields.end()) {
        const auto value = it->second.at(agent.position.second * width + agent.position.first);

        if (value != Map::unreachable) {
            return static_cast<uint64_t>(value);
        }
        
        // A candidate outside a reachable field should not look cheaper
        // than a valid detour merely because the static metric ignores an obstacle.
        return static_cast<uint64_t>(width * height) + fallback(agent);
    }

    return fallback(agent);
}

