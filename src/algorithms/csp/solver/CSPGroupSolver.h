#ifndef MAPF_CSP_GROUP_SOLVER_H
#define MAPF_CSP_GROUP_SOLVER_H

#include "algorithms/csp/CSP.h"
#include "algorithms/csp/solver/CSPCandidates.h"
#include "algorithms/csp/solver/CSPGroupModel.h"

#include <algorithm>
#include <iostream>
#include <limits>
#include <type_traits>
#include <vector>

#include "ortools/sat/cp_model.h"
#include "ortools/sat/cp_model_solver.h"

namespace csp_detail {

inline int64_t from_pos_to_index(
    AgentCord position,
    std::size_t map_width
) {
    return static_cast<int64_t>(
        position.first + position.second * map_width
    );
}

template<typename AgentType, bool PreventImmediateReturn>
std::optional<AgentType> solveSingleAgent(
    const AgentType& agent,
    std::optional<CorridorDirection> corridor_direction,
    const CandidateEvaluator<AgentType, PreventImmediateReturn>& candidates
) {
    AgentType best = agent;
    typename CandidateEvaluator<AgentType, PreventImmediateReturn>::BestCandidate best_candidate{
        agent.position
    };

    const auto escapes = candidates.escapePositions(agent, corridor_direction);

    candidates.considerCandidate(
        agent, agent.position, true, corridor_direction, escapes, best_candidate
    );

    for (const auto& pos : agent.getMoveTo()) {
        candidates.considerCandidate(
            agent, pos, false, corridor_direction, escapes, best_candidate
        );
    }

    if (best_candidate.found) {
        if constexpr (std::is_same_v<AgentType, MemoryAgent>) {
            best.moveTo(best_candidate.position);
        } else {
            best.position = best_candidate.position;
        }

        best.corridor_direction = corridor_direction;

        return best;
    }

    return std::nullopt;
}

} // namespace csp_detail

template<typename AgentType, bool PreventImmediateReturn>
std::vector<AgentType> CSP::processGroupTyped(
    const Group<AgentType>& group,
    const Map& map
) {
    using namespace operations_research;
    using namespace operations_research::sat;
    using namespace csp_detail;

    const auto& agents = group.agents;
    group_solve_interrupted = false;

    const auto corridor_directions = corridorDirections(group, map, corridor_decision);

    const bool has_corridor_direction = std::any_of(corridor_directions.begin(),
        corridor_directions.end(),
        [](const auto& direction) {
            return direction.has_value();
        }
    );

    if (std::all_of(agents.begin(), agents.end(), [](const auto& agent) {
            return agent.isAtGoal();
        })
    ) {
        auto waiting_agents = agents;

        for (auto& agent : waiting_agents) {
            agent.corridor_direction.reset();
        }

        if constexpr (std::is_same_v<AgentType, MemoryAgent>) {
            for (auto& agent : waiting_agents) {
                agent.moveTo(agent.position);
            }
        }

        return waiting_agents;
    }

    // Fitness functions consume base Agent values even when agents have memory.
    std::vector<Agent> base_agents;
    if constexpr (!std::is_same_v<AgentType, Agent>) {
        base_agents.reserve(agents.size());

        for (const auto& agent : agents) {
            base_agents.push_back(agent);
        }
    }
    const auto& fitness_agents = [&]() -> const std::vector<Agent>& {
        if constexpr (std::is_same_v<AgentType, Agent>) {
            return agents;
        } else {
            return base_agents;
        }
    }();

    const CandidateEvaluator<AgentType, PreventImmediateReturn> candidates(
        map, fitness_agents, fitness, distance, heatmap, memory.penalty
    );

    if (agents.size() == 1) {
        auto best = solveSingleAgent(agents.front(), corridor_directions.front(), candidates);
        if (best) {
            return {*best};
        }

        group_solve_interrupted = true;
        std::cerr << "CSP group solve stopped before finding a solution\n";
        return {};
    }

    CpModelBuilder cp_model;

    std::vector<IntVar> agents_vars;
    agents_vars.reserve(agents.size());

    std::vector<std::vector<int64_t>> domains;
    domains.reserve(agents.size());

    LinearExpr objective;
    LinearExpr forward_objective;

    for (std::size_t agent_index = 0; agent_index < agents.size(); ++agent_index) {
        const auto& agent = agents[agent_index];
        const auto corridor_direction = corridor_directions[agent_index];

        std::vector<int64_t> Q_pos;
        std::vector<int64_t> costs;
        std::vector<int64_t> forward_moves;

        const auto escapes = candidates.escapePositions(agent, corridor_direction);

        candidates.addCandidate(
            agent, agent.position, true, corridor_direction, escapes, agents.size(),
            Q_pos, costs, forward_moves
        );

        for (const auto& pos : agent.getMoveTo()) {
            candidates.addCandidate(
                agent, pos, false, corridor_direction, escapes, agents.size(),
                Q_pos, costs, forward_moves
            );
        }

        // TODO: Consider penalizing staying only away from the final position.

        // q'_a in Q_pos^a
        IntVar next_position = cp_model.NewIntVar(
            Domain::FromValues(Q_pos)
        );

        agents_vars.push_back(next_position);
        domains.push_back(Q_pos);

        // Candidate selection index
        IntVar choice = cp_model.NewIntVar(
            Domain(
                0,
                static_cast<int64_t>(Q_pos.size() - 1)
            )
        );

        // Connects candidates with position
        cp_model.AddElement(choice, Q_pos, next_position);

        // Fitness
        IntVar cost = cp_model.NewIntVar(
            Domain::FromValues(costs)
        );

        cp_model.AddElement(choice, costs, cost);

        objective += cost;
        if (corridor_direction) {
            IntVar forward = cp_model.NewIntVar(Domain(0, static_cast<int64_t>(agents.size()) + 1));
            cp_model.AddElement(choice, forward_moves, forward);
            forward_objective += forward;
        }
    }

    addVertexConstraints(cp_model, agents_vars, domains, group.edges);

    std::vector<AgentCord> agent_positions;
    agent_positions.reserve(agents.size());

    for (const auto& agent : agents) {
        agent_positions.push_back(agent.position);
    }

    addSwapConstraints(cp_model, agents_vars, domains, group.edges, agent_positions, map.width);

    const auto response = solveGroupModel(
        cp_model, objective, forward_objective, has_corridor_direction, group_solve_interrupted
    );

    if (!response) {
        return {};
    }

    std::vector<AgentType> updated_agents = agents;

    for (std::size_t i = 0; i < agents_vars.size(); ++i) {
        updated_agents[i].corridor_direction = corridor_directions[i];
        const int64_t index =
            SolutionIntegerValue(*response, agents_vars[i]);

        const int64_t x = index % map.width;
        const int64_t y = index / map.width;

        const AgentCord next_position{
            static_cast<std::size_t>(x),
            static_cast<std::size_t>(y)
        };

        if constexpr (std::is_same_v<AgentType, MemoryAgent>) {
            updated_agents[i].moveTo(next_position);
        } else {
            updated_agents[i].position = next_position;
        }
    }

    return updated_agents;
}


#endif // MAPF_CSP_GROUP_SOLVER_H
