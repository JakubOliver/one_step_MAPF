#include "algorithms/csp/memory/AntHeatMap.h"

#include <algorithm>

int64_t AntHeatMap::cost(AgentCord position) const {
    const auto it = levels.find(position);
    return it == levels.end() ? 0 : it->second;
}

void AntHeatMap::evaporate() {
    for (auto it = levels.begin(); it != levels.end();) {
        if (--it->second == 0) {
            it = levels.erase(it);
        } else {
            ++it;
        }
    }
}

void AntHeatMap::add(const Agent& agent) {
    if (!agent.isAtGoal()) {
        auto& level = levels[agent.position];
        level = std::min(maximum, level + deposit);
    }
}
