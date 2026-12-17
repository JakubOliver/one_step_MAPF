#ifndef MAPF_CSP_RECOVERY_H
#define MAPF_CSP_RECOVERY_H

#include "algorithms/csp/CSP.h"
#include "algorithms/csp/recovery/RecoveryProgress.h"
#include "algorithms/csp/recovery/full_mapf/FullMapfRegionSolver.h"

#include <algorithm>
#include <iostream>
#include <limits>
#include <set>
#include <type_traits>

template<typename AgentType, bool PreventImmediateReturn>
class CSP::RecoveryRunner {
public:
    RecoveryRunner(
        CSP& csp,
        const Map& map,
        std::map<AgentCord, AgentType>& agents,
        std::map<AgentCord, std::size_t>& agent_indices,
        std::vector<std::vector<AgentCord>>& paths,
        RecoveryProgress& progress,
        std::size_t& iteration,
        std::size_t& unsuccessful_replans,
        std::size_t& full_mapf_calls,
        std::mt19937& random
    ) : csp(csp), 
        map(map), 
        agents(agents), 
        agent_indices(agent_indices), 
        paths(paths),
        progress(progress), 
        iteration(iteration), 
        unsuccessful_replans(unsuccessful_replans),
        full_mapf_calls(full_mapf_calls), 
        random(random) {}

    bool run() {
        const auto current_agents = snapshot();
        recomputeDistances(current_agents);

        if (!csp.full_mapf_enabled || unsuccessful_replans < 3) {
            return false;
        }

        unsuccessful_replans = 0;
        return runFullMapfRecovery(current_agents);
    }

private:
    CSP& csp;
    const Map& map;
    std::map<AgentCord, AgentType>& agents;
    std::map<AgentCord, std::size_t>& agent_indices;
    std::vector<std::vector<AgentCord>>& paths;
    RecoveryProgress& progress;
    std::size_t& iteration;
    std::size_t& unsuccessful_replans;
    std::size_t& full_mapf_calls;
    std::mt19937& random;

    std::vector<Agent> snapshot() const {
        std::vector<Agent> result;
        result.reserve(agents.size());

        for (const auto& [position, agent] : agents) {
            result.push_back(agent);
        }

        return result;
    }

    void recomputeDistances(const std::vector<Agent>& current_agents) {
        const auto agents_at_goal = std::count_if(
            agents.begin(), agents.end(),
            [](const auto& entry) { return entry.second.isAtGoal(); }
        );

        const auto active = agents.size() - static_cast<std::size_t>(agents_at_goal);

        std::cout << "CSP iteration " << iteration << ": recalculating shortest paths after "
                  << csp.recovery_steps << " steps without a new maximum of agents at goal (obstacles: "
                  << (csp.recovery_all_agents ? "all other agents" : "agents at goal") << ")\n"
                  << std::flush;

        const auto rerouted = csp.recovery->recompute(map, current_agents, csp.recovery_all_agents);

        std::cout << "CSP iteration " << iteration << ": shortest-path recalculation finished; "
                  << rerouted << '/' << active << " active agents have a reachable path, "
                  << active - rerouted << " use their original distance\n";

        progress.resetStagnation();
        unsuccessful_replans = rerouted == 0 ? unsuccessful_replans + 1 : 0;
    }

    std::vector<AgentId> selectCandidates(const std::vector<Agent>& current_agents) {
        std::vector<AgentId> candidates;
        for (const auto& agent : current_agents) {
            if (!progress.stableAtGoal(agent.id)) {
                candidates.push_back(agent.id);
            }
        }

        std::shuffle(candidates.begin(), candidates.end(), random);
        return candidates;
    }

    bool runFullMapfRecovery(const std::vector<Agent>& current_agents) {
        if (full_mapf_calls < std::numeric_limits<std::size_t>::max()) {
            ++full_mapf_calls;
        }

        std::cout << "CSP iteration " << iteration << ": attempting local full MAPF recovery"
                  << " (call " << full_mapf_calls << ", region: "
                  << (csp.full_mapf_region == FullMapfRecovery::RegionStrategy::TwoCycles
                      ? "two-cycles" : "growing-radius") << ")\n" << std::flush;

        auto candidates = selectCandidates(current_agents);
        std::set<AgentId> scheduled(candidates.begin(), candidates.end());

        while (!candidates.empty()) {
            FullMapfRecovery::Region occupied;
            FullMapfRecovery::Plan batch;
            std::vector<AgentId> deferred;

            for (std::size_t i = 0; i < candidates.size(); ++i) {
                const auto candidate = candidates[i];
                if (csp.interruption_requested()) {
                    return true;
                }

                // TODO: is this necessary, when we select candidates
                if (progress.stableAtGoal(candidate) || batch.contains(candidate) || std::all_of(
                    agents.begin(), agents.end(),
                    [](const auto& entry) { return entry.second.isAtGoal(); }
                )) {
                    continue;
                }

                bool interrupted = false;
                bool overlaps = false;

                const auto plan = tryCandidate(
                    candidate, 
                    i + 1,
                    candidates.size(),
                    occupied, 
                    overlaps, 
                    interrupted
                );

                if (interrupted) {
                    return true;
                }

                if (overlaps) {
                    deferred.push_back(candidate);
                    continue;
                }

                if (!plan) {
                    std::cout << "Local full MAPF recovery found no plan for candidate "
                              << candidate << " within its limits\n";
                    continue;
                }

                if (csp.full_mapf_greedy_scheduling) {
                    batch.insert(plan->begin(), plan->end());
                    continue;
                }

                if (executePlan(*plan)) {
                    return true;
                }

                appendNewCandidates(candidates, scheduled);
            }

            if (batch.empty()) {
                break;
            }

            if (executePlan(batch)) {
                return true;
            }

            candidates = std::move(deferred);
            appendNewCandidates(candidates, scheduled);
        }

        return false;
    }

    void appendNewCandidates(std::vector<AgentId>& candidates, std::set<AgentId>& scheduled) {
        for (const auto& [position, agent] : agents) {
            if (!progress.stableAtGoal(agent.id) && scheduled.insert(agent.id).second) {
                candidates.push_back(agent.id);
            }
        }
    }

    std::optional<FullMapfRecovery::Plan> tryCandidate(
        AgentId candidate,
        std::size_t candidate_number,
        std::size_t candidate_count,
        FullMapfRecovery::Region& occupied,
        bool& overlaps,
        bool& interrupted
    ) {
        const auto current_agents = snapshot();
        std::map<AgentId, std::set<AgentCord>> forbidden_first_moves;

        if constexpr (PreventImmediateReturn) {
            for (const auto& [position, agent] : agents) {
                for (const auto next : agent.getMoveTo()) {
                    if (agent.isImmediateReturn(next)) {
                        forbidden_first_moves[agent.id].insert(next);
                    }
                }
            }
        }

        std::cout << "Local full MAPF: checking candidate " << candidate_number
                  << '/' << candidate_count << " (agent " << candidate << ")\n" << std::flush;

        const auto horizon = csp.full_mapf_horizon > 0
            ? std::optional<std::size_t>(csp.full_mapf_horizon)
            : (csp.full_mapf_objective == FullMapfRecovery::Objective::Minimize
                ? std::optional<std::size_t>(16) : std::nullopt);

        if (!csp.full_mapf_greedy_scheduling) {
            const std::set<AgentId> eligible{candidate};
            return FullMapfRecovery::solve(
                map, 
                current_agents, 
                forbidden_first_moves, 
                PreventImmediateReturn,
                csp.interruption_requested, 
                horizon, 
                csp.full_mapf_region, 
                full_mapf_calls,
                &std::cout, 
                &interrupted, 
                &eligible, 
                &random, 
                csp.full_mapf_objective,
                csp.full_mapf_fitness ? &*csp.full_mapf_fitness : &csp.fitness
            );
        }

        const auto agent = std::find_if(
            current_agents.begin(), current_agents.end(),
            [candidate](const Agent& value) { return value.id == candidate; }
        );

        if (agent == current_agents.end()) {
            return std::nullopt;
        }

        const auto region = FullMapfRecovery::selectRegion(
            map, 
            agent->position, 
            csp.full_mapf_region, 
            full_mapf_calls
        );

        if (!region) {
            return std::nullopt;
        }

        overlaps = std::any_of(
            region->begin(), region->end(),
            [&occupied](const auto& cell) { return occupied.contains(cell); }
        );
        
        if (overlaps) {
            return std::nullopt;
        }

        auto plan = FullMapfRecovery::detail::solveRegion(
            map, 
            current_agents, 
            *region, 
            forbidden_first_moves, 
            PreventImmediateReturn, 
            horizon,
            csp.full_mapf_region, 
            csp.full_mapf_objective,
            csp.full_mapf_fitness ? &*csp.full_mapf_fitness : &csp.fitness,
            csp.interruption_requested, 
            &std::cout, 
            &interrupted
        );

        if (plan) {
            occupied.insert(region->begin(), region->end());
        }

        return plan;
    }

    bool executePlan(const FullMapfRecovery::Plan& plan) {
        std::size_t plan_steps = 0;
        for (const auto& [id, path] : plan) {
            plan_steps = std::max(plan_steps, path.size() - 1);
        }
        std::cout << "Local full MAPF recovery: " << plan.size() << " agents, "
                  << plan_steps << " steps\n";
        csp.recovery->clear();

        for (std::size_t step = 1; step <= plan_steps; ++step) {
            if (csp.interruption_requested()) {
                return true;
            }
            applyPlanStep(plan, step);
        }

        return false;
    }

    void applyPlanStep(const FullMapfRecovery::Plan& plan, std::size_t step) {
        std::map<AgentCord, AgentType> next_agents;
        std::map<AgentCord, std::size_t> next_indices;

        for (const auto& [position, agent] : agents) {
            auto next_agent = agent;

            const auto planned = plan.find(agent.id);
            const auto next = planned == plan.end() ? position : planned->second[std::min(step, planned->second.size() - 1)];

            if constexpr (std::is_same_v<AgentType, MemoryAgent>) {
                next_agent.moveTo(next);
            } else {
                next_agent.position = next;
            }

            if (planned != plan.end()) {
                next_agent.corridor_direction.reset();
            }

            next_agent.updateStagnation(
                csp.distance(next_agent), agent.isAtGoal() && !next_agent.isAtGoal()
            );

            next_indices.emplace(next, agent_indices.at(position));
            next_agents.emplace(next, std::move(next_agent));
        }

        if (csp.heatmap) {
            csp.heatmap->evaporate();

            for (const auto& [position, agent] : next_agents) {
                csp.heatmap->add(agent);
            }
        }

        agents = std::move(next_agents);
        agent_indices = std::move(next_indices);

        for (const auto& [position, agent] : agents) {
            progress.updateGoalStreak(agent.id, agent.isAtGoal());
        }
        for (const auto& [position, index] : agent_indices) {
            paths[index].push_back(position);
        }

        ++iteration;

        const auto current_goals = std::count_if(
            agents.begin(), agents.end(),
            [](const auto& entry) { return entry.second.isAtGoal(); }
        );

        progress.observe(static_cast<std::size_t>(current_goals));

        std::cout << "CSP iteration " << iteration << ": " << current_goals << '/'
                  << agents.size() << " agents at goal (local recovery)\n";
    }
};

template<typename AgentType, bool PreventImmediateReturn>
void CSP::runRecovery(
    const Map& map,
    std::map<AgentCord, AgentType>& agents,
    std::map<AgentCord, std::size_t>& agent_indices,
    std::vector<std::vector<AgentCord>>& paths,
    RecoveryProgress& progress,
    std::size_t& iteration,
    std::size_t& unsuccessful_replans,
    std::size_t& full_mapf_calls,
    std::mt19937& recovery_random,
    bool& iteration_interrupted
) {
    RecoveryRunner<AgentType, PreventImmediateReturn> runner(
        *this, map, agents, agent_indices, paths, progress, iteration,
        unsuccessful_replans, full_mapf_calls, recovery_random
    );

    iteration_interrupted = runner.run();
}

#endif // MAPF_CSP_RECOVERY_H
