#ifndef MAPF_RECOVERY_DISTANCE_H
#define MAPF_RECOVERY_DISTANCE_H

#include "algorithms/csp/Fitness.h"

#include <array>
#include <map>
#include <queue>
#include <set>

// A snapshot of temporary obstacles, rebuilt only after global stagnation.
class RecoveryDistance {
public:
    explicit RecoveryDistance(Fitness::DistanceFunction fallback) : fallback(std::move(fallback)) {}

    void clear() { fields.clear(); }

    std::size_t recompute(
        const Map& map,
        const std::vector<Agent>& agents,
        bool all_agents = false
                                                                                                   )
    {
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
            std::vector<int64_t> field(map.width * map.height, -1);
            std::queue<AgentCord> pending;
            field[agent.goal.second * width + agent.goal.first] = 0;
            pending.push(agent.goal);
            while (!pending.empty()) {
                const auto pos = pending.front();
                pending.pop();
                const auto [x, y] = pos;
                const std::array<AgentCord, 4> neighbors{{
                    {x + 1, y}, {x == 0 ? map.width : x - 1, y},
                    {x, y + 1}, {x, y == 0 ? map.height : y - 1}
                }};
                for (const auto& next : neighbors) {
                    if (!map.isInBounds(next) || map.isBlocked(next) || obstacles.contains(next)) {
                        continue;
                    }
                    auto& value = field[next.second * width + next.first];
                    if (value < 0) {
                        value = field[pos.second * width + pos.first] + 1;
                        pending.push(next);
                    }
                }
            }
            if (field[agent.position.second * width + agent.position.first] >= 0) {
                fields.emplace(agent.id, std::move(field));
            }
        }
        return fields.size();
    }

    uint64_t distance(const Agent& agent) const {
        const auto it = fields.find(agent.id);
        if (it != fields.end()) {
            const auto value = it->second.at(agent.position.second * width + agent.position.first);
            if (value >= 0) {
                return static_cast<uint64_t>(value);
            }
            // A candidate outside a reachable field should not look cheaper
            // than a valid detour merely because the static metric ignores an obstacle.
            return static_cast<uint64_t>(width * height) + fallback(agent);
        }
        return fallback(agent);
    }

private:
    Fitness::DistanceFunction fallback;
    std::size_t width = 0;
    std::size_t height = 0;
    std::map<AgentId, std::vector<int64_t>> fields;
};

#endif // MAPF_RECOVERY_DISTANCE_H
