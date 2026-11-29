#ifndef MAPF_ANT_HEADMAP_H
#define MAPF_ANT_HEADMAP_H

#include "model/Agent.h"

#include <algorithm>
#include <cstdint>
#include <map>

// A sparse, run-local layer over the static map.
class AntHeadmap {
public:
    static constexpr int64_t deposit = 2;
    static constexpr int64_t maximum = 20;

    int64_t cost(AgentCord position) const {
        const auto it = levels.find(position);
        return it == levels.end() ? 0 : it->second;
    }

    void evaporate() {
        for (auto it = levels.begin(); it != levels.end();) {
            if (--it->second == 0) {
                it = levels.erase(it);
            } else {
                ++it;
            }
        }
    }

    void add(const Agent& agent) {
        if (!agent.isAtGoal()) {
            auto& level = levels[agent.position];
            level = std::min(maximum, level + deposit);
        }
    }

private:
    std::map<AgentCord, int64_t> levels;
};

#endif // MAPF_ANT_HEADMAP_H
