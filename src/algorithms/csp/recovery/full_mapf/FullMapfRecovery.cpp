#include "algorithms/csp/recovery/full_mapf/FullMapfRecovery.h"
#include "algorithms/csp/recovery/full_mapf/FullMapfRegionSolver.h"

#include <algorithm>
#include <ostream>

namespace FullMapfRecovery {

std::optional<Plan> solve(
    const Map& map,
    const std::vector<Agent>& agents,
    const std::map<AgentId, std::set<AgentCord>>& forbidden_first_moves,
    bool prevent_immediate_return,
    const std::function<bool()>& interrupted,
    std::optional<std::size_t> horizon,
    RegionStrategy strategy,
    std::size_t call_count,
    std::ostream* diagnostics,
    bool* was_interrupted,
    const std::set<AgentId>* candidates,
    std::mt19937* random,
    Objective objective,
    const Fitness::FitnessFunction* fitness
) {
    if (was_interrupted) {
        *was_interrupted = false;
    }

    if (horizon && *horizon == 0) {
        return std::nullopt;
    }

    std::size_t attempts = 0;
    std::vector<const Agent*> eligible;

    for (const auto& agent : agents) {
        if (candidates ? candidates->contains(agent.id) : !agent.isAtGoal()) {
            eligible.push_back(&agent);
        }
    }

    std::mt19937 local_random;
    if (!random) {
        local_random.seed(std::random_device{}());
        random = &local_random;
    }

    std::shuffle(eligible.begin(), eligible.end(), *random);

    for (const auto* candidate : eligible) {
        const auto& agent = *candidate;
        if (interrupted()) {
            if (was_interrupted) {
                *was_interrupted = true;
            }

            return std::nullopt;
        }

        const auto region = selectRegion(map, agent.position, strategy, call_count);
        if (!region) {
            if (diagnostics) {
                *diagnostics << "Local full MAPF: no suitable region for agent "
                             << agent.id << '\n' << std::flush;
            }

            continue;
        }

        ++attempts;

        if (diagnostics) {
            *diagnostics << "Local full MAPF: ";

            if (!candidates || candidates->size() != 1) {
                *diagnostics << "candidate " << attempts << ", ";
            }

            *diagnostics << "agent " << agent.id << " at (" << agent.position.first << ", "
                         << agent.position.second << ")\n" << std::flush;
        }

        auto plan = detail::solveRegion(
            map, agents, *region, forbidden_first_moves, prevent_immediate_return,
            horizon, strategy, objective, fitness, interrupted, diagnostics, was_interrupted
        );

        if (was_interrupted && *was_interrupted) {
            return std::nullopt;
        }

        if (plan) {
            return plan;
        }
    }

    return std::nullopt;
}

} // namespace FullMapfRecovery
