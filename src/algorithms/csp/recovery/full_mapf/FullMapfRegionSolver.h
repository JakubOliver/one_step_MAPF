#ifndef MAPF_FULL_MAPF_REGION_SOLVER_H
#define MAPF_FULL_MAPF_REGION_SOLVER_H

#include "algorithms/csp/recovery/full_mapf/FullMapfRecovery.h"

namespace FullMapfRecovery::detail {

std::optional<Plan> solveRegion(
    const Map& map,
    const std::vector<Agent>& agents,
    const Region& region,
    const std::map<AgentId, std::set<AgentCord>>& forbidden_first_moves,
    bool prevent_immediate_return,
    std::optional<std::size_t> requested_horizon,
    RegionStrategy strategy,
    Objective objective_mode,
    const Fitness::FitnessFunction* fitness,
    const std::function<bool()>& interrupted,
    std::ostream* diagnostics,
    bool* was_interrupted
);

} // namespace FullMapfRecovery::detail

#endif // MAPF_FULL_MAPF_REGION_SOLVER_H
