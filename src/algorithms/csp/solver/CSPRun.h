#ifndef MAPF_CSP_RUN_H
#define MAPF_CSP_RUN_H

#include "algorithms/csp/CSP.h"

#include "algorithms/csp/solver/CSPGroupSolver.h"
#include "algorithms/csp/recovery/RecoveryProgress.h"
#include "algorithms/csp/recovery/CSPRecovery.h"

#include <algorithm>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <type_traits>
#include <utility>
#include <vector>

namespace csp_detail {

template<typename AgentType>
AgentType createAgent(AgentCord start, AgentCord goal, std::size_t memory_capacity) {
    if constexpr (std::is_same_v<AgentType, MemoryAgent>) {
        return AgentType(start, goal, memory_capacity);
    } else {
        return AgentType(start, goal);
    }
}

} // namespace csp_detail

template<typename AgentType, bool PreventImmediateReturn>
std::vector<AgentPath> CSP::resolveTyped(
    const Map& map,
    const std::vector<Scenario>& scenarios
) {
    std::map<AgentCord, AgentType> agents;
    std::map<AgentCord, std::size_t> agent_indices;
    std::vector<std::vector<AgentCord>> paths(scenarios.size());

    for (std::size_t i = 0; i < scenarios.size(); ++i) {
        const auto& scenario = scenarios[i];

        const AgentCord start{scenario.startX, scenario.startY};
        const AgentCord goal{scenario.goalX, scenario.goalY};

        const auto [agent_it, inserted] = agents.emplace(
            start, csp_detail::createAgent<AgentType>(start, goal, memory.capacity)
        );

        agent_it->second.updateStagnation(distance(agent_it->second));

        agent_indices.emplace(agent_it->first, i);
        paths[i].push_back(start);
    }

    Grouping grouping;

    // TODO: Consider bounded configuration memory if cycle detection is needed.
    std::size_t iteration = 0;
    std::size_t unsuccessful_replans = 0;
    std::size_t full_mapf_calls = 0;

    const auto initial_goals = std::count_if(
        agents.begin(), 
        agents.end(), 
        [](const auto& entry) {
            return entry.second.isAtGoal();
        }
    );

    RecoveryProgress progress(static_cast<std::size_t>(initial_goals));
    std::mt19937 recovery_random(std::random_device{}());

    while (
        !std::all_of(
            agents.begin(),
            agents.end(),
            [](const auto& agent) {
                return agent.second.isAtGoal();
            }
        )
    ) {
        if (interruption_requested()) {
            std::cerr << "CSP interrupted; returning paths computed so far\n";
            break;
        }

        bool iteration_interrupted = false;

        if (!recovery || !progress.due(recovery_steps)) {
            const auto groups = grouping.getGroups(agents, map);

            std::map<AgentCord, AgentType> updated_agents;
            std::map<AgentCord, std::size_t> updated_agent_indices;

            for (const auto& group : groups) {
                const auto processed_group = processGroupTyped<AgentType, PreventImmediateReturn>(
                    group,
                    map
                );

                if (group_solve_interrupted) {
                    iteration_interrupted = true;
                    break;
                }

                for (std::size_t i = 0; i < group.agents.size(); ++i) {
                    const auto agent_index = agent_indices.at(group.agents[i].position);
                    auto processed_agent = processed_group[i];

                    processed_agent.updateStagnation(
                        distance(processed_agent),
                        group.agents[i].isAtGoal() && !processed_agent.isAtGoal()
                    );

                    const auto [agent_it, inserted] = updated_agents.emplace(
                        processed_agent.position,
                        processed_agent
                    );

                    updated_agent_indices.emplace(agent_it->first, agent_index);
                }
            }

            if (iteration_interrupted) {
                std::cerr << "CSP interrupted; returning paths computed so far\n";
                break;
            }

            if (heatmap) {
                heatmap->evaporate();

                for (const auto& [position, agent] : updated_agents) {
                    heatmap->add(agent);
                }
            }

            agents = std::move(updated_agents);
            agent_indices = std::move(updated_agent_indices);

            for (const auto& [position, agent] : agents) {
                progress.updateGoalStreak(agent.id, agent.isAtGoal());
            }

            for (const auto& [position, agent_index] : agent_indices) {
                paths[agent_index].push_back(position);
            }

            iteration++;
            const auto agents_at_goal = std::count_if(
                agents.begin(),
                agents.end(),
                [](const auto& agent) {
                    return agent.second.isAtGoal();
                }
            );

            std::cout << "CSP iteration " << iteration << ": "
                      << agents_at_goal << '/' << agents.size()
                      << " agents at goal\n";

            if (recovery) 
                progress.observe(static_cast<std::size_t>(agents_at_goal));
        }

        if (recovery && progress.due(recovery_steps)) {
            runRecovery<AgentType, PreventImmediateReturn>(
                map, 
                agents, 
                agent_indices, 
                paths, 
                progress, 
                iteration,
                unsuccessful_replans, 
                full_mapf_calls, 
                recovery_random, 
                iteration_interrupted
            );
        }

        if (iteration_interrupted) {
            std::cerr << "CSP interrupted; returning paths computed so far\n";
            break;
        }

    }

    std::vector<AgentPath> agent_paths;
    agent_paths.reserve(paths.size());

    for (auto& path : paths) {
        agent_paths.emplace_back(std::move(path));
    }

    return agent_paths;
}

#endif // MAPF_CSP_RUN_H
