#ifndef MAPF_FULL_MAPF_RECOVERY_H
#define MAPF_FULL_MAPF_RECOVERY_H

#include "model/Agent.h"
#include "model/Map.h"
#include "algorithms/csp/fitness/Fitness.h"

#include <functional>
#include <iosfwd>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <vector>

namespace FullMapfRecovery {

using Plan = std::map<AgentId, std::vector<AgentCord>>;
using Region = std::set<AgentCord>;
enum class RegionStrategy { TwoCycles, GrowingRadius };
enum class Objective { Goal, Minimize };

std::optional<Region> selectRegion(
    const Map& map,
    AgentCord start,
    RegionStrategy strategy,
    std::size_t call_count
);

std::optional<Plan> solve(
    const Map& map,
    const std::vector<Agent>& agents,
    const std::map<AgentId, std::set<AgentCord>>& forbidden_first_moves,
    bool prevent_immediate_return,
    const std::function<bool()>& interrupted,
    std::optional<std::size_t> horizon = std::nullopt,
    RegionStrategy strategy = RegionStrategy::TwoCycles,
    std::size_t call_count = 1,
    std::ostream* diagnostics = nullptr,
    bool* was_interrupted = nullptr,
    const std::set<AgentId>* candidates = nullptr,
    std::mt19937* random = nullptr,
    Objective objective = Objective::Goal,
    const Fitness::FitnessFunction* fitness = nullptr
);

}

#endif // MAPF_FULL_MAPF_RECOVERY_H
