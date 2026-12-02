#ifndef MAPF_GROUP_H
#define MAPF_GROUP_H

#include "model/Map.h"

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

template<typename AgentType>
struct Group {
    std::vector<AgentType> agents;
    // Indices into agents; each undirected edge appears once.
    std::vector<std::pair<std::size_t, std::size_t>> edges;

    std::size_t maxStagnation() const;
    bool xStagnating(double percentage) const;
    bool xInCorridor(const Map& map, double percentage) const;
    bool isStagnating() const;
    bool halfStagnating() const;
};

template<typename AgentType>
std::size_t Group<AgentType>::maxStagnation() const {
    std::size_t result = 0;
    for (const auto& agent : agents) {
        if (!agent.isAtGoal()) {
            result = std::max(result, agent.stagnation());
        }
    }
    return result;
}

template<typename AgentType>
bool Group<AgentType>::xStagnating(double percentage) const {
    if (!(percentage >= 0 && percentage <= 100)) {
        throw std::invalid_argument("Stagnation percentage must be between 0 and 100");
    }

    std::size_t active = 0;
    std::size_t stagnant = 0;

    for (const auto& agent : agents) {
        if (!agent.isAtGoal()) {
            ++active;
            stagnant += agent.stagnation() > 10;
        }
    }

    return active > 0 && 100.0 * stagnant >= percentage * active;
}

template<typename AgentType>
bool Group<AgentType>::xInCorridor(const Map& map, double percentage) const {
    if (!(percentage >= 0 && percentage <= 100)) {
        throw std::invalid_argument("Corridor percentage must be between 0 and 100");
    }

    const auto count = std::count_if(agents.begin(), agents.end(), [&](const auto& agent) {
        return map.isInCorridor(agent.position);
    });

    return !agents.empty() && 100.0 * count >= percentage * agents.size();
}

template<typename AgentType>
bool Group<AgentType>::isStagnating() const {
    return xStagnating(100);
}

template<typename AgentType>
bool Group<AgentType>::halfStagnating() const {
    return xStagnating(50);
}

#endif // MAPF_GROUP_H
