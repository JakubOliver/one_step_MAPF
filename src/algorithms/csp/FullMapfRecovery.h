#ifndef MAPF_FULL_MAPF_RECOVERY_H
#define MAPF_FULL_MAPF_RECOVERY_H

#include "model/Agent.h"
#include "model/Map.h"

#include <functional>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace FullMapfRecovery {

using Plan = std::map<AgentId, std::vector<AgentCord>>;

std::optional<Plan> solve(
    const Map& map,
    const std::vector<Agent>& agents,
    const std::map<AgentId, std::set<AgentCord>>& forbidden_first_moves,
    bool prevent_immediate_return,
    const std::function<bool()>& interrupted,
    std::size_t horizon = 32
);

}

#endif // MAPF_FULL_MAPF_RECOVERY_H
