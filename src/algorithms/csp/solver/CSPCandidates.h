#ifndef MAPF_CSP_CANDIDATES_H
#define MAPF_CSP_CANDIDATES_H

#include "algorithms/csp/corridor/CSPCorridor.h"

#include <limits>
#include <stdexcept>
#include <type_traits>

namespace csp_detail {

template<typename AgentType, bool PreventImmediateReturn>
class CandidateEvaluator {
public:
    CandidateEvaluator(
        const Map& map,
        const std::vector<Agent>& fitness_agents,
        const Fitness::FitnessFunction& fitness,
        const Fitness::DistanceFunction& distance,
        const std::optional<AntHeatMap>& heatmap,
        int64_t memory_penalty
    ) : map(map), 
        fitness_agents(fitness_agents), 
        fitness(fitness), 
        distance(distance),
        heatmap(heatmap), 
        memory_penalty(memory_penalty) {}

    bool isAllowed(
        const AgentType& agent,
        AgentCord position,
        bool is_staying,
        std::optional<CorridorDirection> corridor_direction
    ) const {
        if (!map.isInBounds(position) || map.isBlocked(position)) {
            return false;
        }

        if constexpr (PreventImmediateReturn) {
            if (!is_staying && agent.isImmediateReturn(position)) {
                return false;
            }
        }

        return !corridor_direction || !movesInDirection(
            agent.position, position, opposite(*corridor_direction)
        );
    }

    int64_t candidateCost(const AgentType& agent, AgentCord pos, bool is_staying) const {
        Agent candidate = agent;

        candidate.position = pos;
        auto cost = fitness(map, fitness_agents, candidate, is_staying);

        if (heatmap) {
            const auto penalty = heatmap->cost(pos);

            if (cost > std::numeric_limits<int64_t>::max() - penalty) {
                throw std::overflow_error("CSP heatmap penalty overflows fitness");
            }

            cost += penalty;
        }

        if constexpr (std::is_same_v<AgentType, MemoryAgent>) {
            if (!is_staying && agent.remembers(pos)) {
                if (cost > std::numeric_limits<int64_t>::max() - memory_penalty) {
                    throw std::overflow_error("CSP memory penalty overflows fitness");
                }

                cost += memory_penalty;
            }
        }

        return cost;
    }


    std::vector<AgentCord> escapePositions(
        const AgentType& agent,
        std::optional<CorridorDirection> corridor_direction
    ) const {
        std::vector<AgentCord> result;
        if (!corridor_direction || agent.isAtGoal()) {
            return result;
        }

        const auto current_distance = distance(agent);
        auto best_distance = current_distance;

        for (const auto& pos : agent.getMoveTo()) {
            if (!map.isInBounds(pos) || map.isBlocked(pos)) {
                continue;
            }

            if constexpr (PreventImmediateReturn) {
                if (agent.isImmediateReturn(pos)) {
                    continue;
                }
            }

            Agent candidate = agent;
            candidate.position = pos;

            const auto candidate_distance = distance(candidate);
            if (candidate_distance < best_distance) {
                best_distance = candidate_distance;
                result.clear();
            }

            if (candidate_distance == best_distance && candidate_distance < current_distance &&
                !movesInDirection(agent.position, pos, *corridor_direction) &&
                !movesInDirection(agent.position, pos, opposite(*corridor_direction))) {
                result.push_back(pos);
            }
        }

        return result;
    }



    struct BestCandidate {
        AgentCord position;
        int64_t cost = 0;
        bool found = false;
    };

    void considerCandidate(
        const AgentType& agent,
        AgentCord pos,
        bool is_staying,
        std::optional<CorridorDirection> corridor_direction,
        const std::vector<AgentCord>& escapes,
        BestCandidate& best
    ) const {
        if (!isAllowed(agent, pos, is_staying, corridor_direction)) {
            return;
        }

        const auto cost = candidateCost(agent, pos, is_staying);
        const bool forward = corridor_direction && movesInDirection(
            agent.position, pos, *corridor_direction
        );

        const bool best_forward = corridor_direction && movesInDirection(
            agent.position, best.position, *corridor_direction
        );

        const bool escape = std::find(escapes.begin(), escapes.end(), pos) != escapes.end();
        const bool best_escape = std::find(escapes.begin(), escapes.end(), best.position) != escapes.end();

        //TODO: simplify
        if (!best.found || 
            (escape && !best_escape) ||
            (escape == best_escape && 
                ((forward && !best_forward) ||
                (forward == best_forward && cost < best.cost))
        )) {
            best.position = pos;
            best.cost = cost;
            best.found = true;
        }
    }

    void addCandidate(
        const AgentType& agent,
        AgentCord pos,
        bool is_staying,
        std::optional<CorridorDirection> corridor_direction,
        const std::vector<AgentCord>& escapes,
        std::size_t agent_count,
        std::vector<int64_t>& positions,
        std::vector<int64_t>& costs,
        std::vector<int64_t>& forward_moves
    ) const {
        if (!isAllowed(agent, pos, is_staying, corridor_direction)) {
            return;
        }

        const bool escape = std::find(escapes.begin(), escapes.end(), pos) != escapes.end();
        const bool forward = corridor_direction && movesInDirection(
            agent.position, pos, *corridor_direction
        );

        forward_moves.push_back(escape ? static_cast<int64_t>(agent_count) + 1 : forward);
        positions.push_back(static_cast<int64_t>(pos.first + pos.second * map.width));
        costs.push_back(candidateCost(agent, pos, is_staying));
    }

private:
    const Map& map;
    const std::vector<Agent>& fitness_agents;
    const Fitness::FitnessFunction& fitness;
    const Fitness::DistanceFunction& distance;
    const std::optional<AntHeatMap>& heatmap;
    int64_t memory_penalty;
};

} // namespace csp_detail

#endif // MAPF_CSP_CANDIDATES_H
