//
// Created by jakub on 10/12/26.
//

#include "algorithms/csp/CSP.h"

#include "algorithms/csp/Grouping.h"
#include "algorithms/csp/FullMapfRecovery.h"
#include "algorithms/csp/RecoveryProgress.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>
#include <type_traits>
#include <limits>
#include <vector>

#include "ortools/sat/cp_model.h"
#include "ortools/sat/cp_model_solver.h"

using namespace operations_research;
using namespace operations_research::sat;

CSP::CSP()
    : CSP(
        getFitness("manhattan"),
        []() {
            return false;
        }
    ) {
}

CSP::CSP(std::function<bool()> interruption_requested)
    : CSP(getFitness("manhattan"), std::move(interruption_requested)) {
}

void CSP::setRecoveryDistance(
    std::shared_ptr<RecoveryDistance> recovery,
    std::size_t stagnation_steps,
    bool all_agents
) {
    if (!recovery || stagnation_steps == 0) {
        throw std::invalid_argument(
            "Recovery requires a distance and a positive stagnation threshold");
    }
    this->recovery = std::move(recovery);
    recovery_steps = stagnation_steps;
    recovery_all_agents = all_agents;
}

CSP::CSP(
    FitnessFunction fitness,
    std::function<bool()> interruption_requested,
    Fitness::DistanceFunction distance,
    CorridorDecision corridor_decision,
    bool ant_heatmap
)
    : interruption_requested(std::move(interruption_requested)),
    fitness(std::move(fitness)),
    distance(std::move(distance)),
    corridor_decision(corridor_decision),
    ant_heatmap_enabled(ant_heatmap) {
    if (!this->fitness) {
        throw std::invalid_argument(
            "CSP fitness function must be provided"
        );
    }

    if (!this->interruption_requested) {
        throw std::invalid_argument(
            "CSP interruption callback must be provided"
        );
    }
    if (!this->distance) {
        throw std::invalid_argument("CSP distance function must be provided");
    }
}

CSP::CSP(
    FitnessFunction fitness,
    std::function<bool()> interruption_requested,
    MemoryOptions memory,
    Fitness::DistanceFunction distance,
    CorridorDecision corridor_decision,
    bool ant_heatmap
) : CSP(std::move(fitness), std::move(interruption_requested), std::move(distance),
        corridor_decision, ant_heatmap) {
    if ((memory.capacity == 0 && (!memory.prevent_immediate_return || memory.penalty != 0)) ||
        (memory.capacity > 0 && memory.penalty <= 0)) {
        throw std::invalid_argument("Invalid CSP memory configuration");
    }
    this->memory = memory;
}

int64_t from_pos_to_index(
    AgentCord position,
    std::size_t map_width
) {
    return static_cast<int64_t>(
        position.first + position.second * map_width
    );
}

namespace {

bool movesInDirection(AgentCord from, AgentCord to, CorridorDirection direction) {
    switch (direction) {
    case CorridorDirection::Up: return to.first == from.first && to.second < from.second;
    case CorridorDirection::Right: return to.second == from.second && to.first > from.first;
    case CorridorDirection::Down: return to.first == from.first && to.second > from.second;
    case CorridorDirection::Left: return to.second == from.second && to.first < from.first;
    }
    return false;
}

CorridorDirection opposite(CorridorDirection direction) {
    return static_cast<CorridorDirection>((static_cast<int>(direction) + 2) % 4);
}

template<typename AgentType>
std::optional<CorridorDirection> corridorDirection(
    const Group<AgentType>& group,
    const Map& map,
    CSP::CorridorDecision decision
) {
    // A direction survives group splits and merges. In a merge, the oldest
    // agent's existing decision wins, so the result is deterministic.
    const AgentType* leader = nullptr;
    for (const auto& agent : group.agents) {
        if (agent.corridor_direction && (!leader || agent.id < leader->id)) {
            leader = &agent;
        }
    }
    if (leader) {
        return leader->corridor_direction;
    }
    if (group.agents.size() < 2 || !group.xStagnating(80)) {
        return std::nullopt;
    }

    std::size_t horizontal = 0;
    std::size_t vertical = 0;
    for (const auto& agent : group.agents) {
        const auto [x, y] = agent.position;
        const bool up = y == 0 || map.isBlocked(x, y - 1);
        const bool right = x == map.width - 1 || map.isBlocked(x + 1, y);
        const bool down = y == map.height - 1 || map.isBlocked(x, y + 1);
        const bool left = x == 0 || map.isBlocked(x - 1, y);
        horizontal += up && down && !left && !right;
        vertical += left && right && !up && !down;
    }
    // TODO: L-shaped corridors need a path-aware direction and a rule for
    // updating the agreed direction/distance at bends.
    const bool is_horizontal = 100.0 * horizontal >= 80.0 * group.agents.size();
    const bool is_vertical = 100.0 * vertical >= 80.0 * group.agents.size();
    if (!is_horizontal && !is_vertical) {
        return std::nullopt;
    }

    if (decision == CSP::CorridorDecision::EdgeOutward) {
        const auto coordinate = [is_horizontal](const AgentCord& pos) {
            return is_horizontal ? pos.first : pos.second;
        };
        auto [first, last] = std::minmax_element(group.agents.begin(), group.agents.end(),
            [&](const auto& a, const auto& b) {
                return coordinate(a.position) < coordinate(b.position);
            });
        const auto minimum = coordinate(first->position);
        const auto maximum = coordinate(last->position);
        bool toward_min = false;
        bool toward_max = false;
        for (const auto& agent : group.agents) {
            const auto position = coordinate(agent.position);
            const auto goal = coordinate(agent.goal);
            toward_min |= position == minimum && goal < position;
            toward_max |= position == maximum && goal > position;
        }
        if (!toward_min && !toward_max) {
            return std::nullopt;
        }
        if (is_horizontal) {
            return toward_max ? CorridorDirection::Right : CorridorDirection::Left;
        }
        return toward_min ? CorridorDirection::Up : CorridorDirection::Down;
    }

    std::array<std::size_t, 4> votes{};
    for (const auto& agent : group.agents) {
        if (is_horizontal && agent.goal.first != agent.position.first) {
            ++votes[agent.goal.first > agent.position.first ? 1 : 3];
        } else if (is_vertical && agent.goal.second != agent.position.second) {
            ++votes[agent.goal.second > agent.position.second ? 2 : 0];
        }
    }
    // Agents with no component along the corridor abstain; ties use U,R,D,L.
    if (is_horizontal) {
        return votes[1] >= votes[3] ? CorridorDirection::Right : CorridorDirection::Left;
    }
    return votes[0] >= votes[2] ? CorridorDirection::Up : CorridorDirection::Down;
}

// A collision group can contain several unrelated corridors and nearby agents.
// Keep those agents in the same CSP, but select directions for each line separately.
template<typename AgentType>
std::vector<std::optional<CorridorDirection>> corridorDirections(
    const Group<AgentType>& group,
    const Map& map,
    CSP::CorridorDecision decision
) {
    const auto& agents = group.agents;
    std::vector<std::optional<CorridorDirection>> result(agents.size());
    if (decision == CSP::CorridorDecision::Disabled) {
        return result;
    }
    std::vector<int> axes(agents.size(), 0);
    std::vector<std::size_t> parent(agents.size());
    for (std::size_t i = 0; i < agents.size(); ++i) {
        parent[i] = i;
        const auto [x, y] = agents[i].position;
        const bool horizontal = (y == 0 || map.isBlocked(x, y - 1)) &&
            (y == map.height - 1 || map.isBlocked(x, y + 1));
        const bool vertical = (x == 0 || map.isBlocked(x - 1, y)) &&
            (x == map.width - 1 || map.isBlocked(x + 1, y));
        if (horizontal != vertical) {
            axes[i] = horizontal ? 1 : 2;
        }
    }
    const auto root = [&](std::size_t i) {
        while (parent[i] != i) {
            i = parent[i];
        }
        return i;
    };
    for (const auto& [first, second] : group.edges) {
        if (axes[first] == 0 || axes[first] != axes[second]) {
            continue;
        }
        const auto a = agents[first].position;
        const auto b = agents[second].position;
        const auto difference = [](std::size_t x, std::size_t y) {
            return x > y ? x - y : y - x;
        };
        const auto dx = difference(a.first, b.first);
        const auto dy = difference(a.second, b.second);
        if ((axes[first] == 1 && dy == 0 && dx <= 2) ||
            (axes[first] == 2 && dx == 0 && dy <= 2)) {
            const AgentCord middle{std::min(a.first, b.first) + dx / 2,
                                   std::min(a.second, b.second) + dy / 2};
            if (map.isInCorridor(middle)) {
                parent[root(first)] = root(second);
            }
        }
    }
    std::vector<Group<AgentType>> lines(agents.size());
    for (std::size_t i = 0; i < agents.size(); ++i) {
        if (axes[i] != 0) {
            lines[root(i)].agents.push_back(agents[i]);
        }
    }
    std::vector<std::optional<CorridorDirection>> decisions(agents.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
        if (!lines[i].agents.empty()) {
            decisions[i] = corridorDirection(lines[i], map, decision);
        }
    }
    for (std::size_t i = 0; i < agents.size(); ++i) {
        if (axes[i] != 0) {
            result[i] = decisions[root(i)];
        }
    }
    return result;
}

}

template<typename AgentType, bool PreventImmediateReturn>
std::vector<AgentType> CSP::processGroupTyped(
    const Group<AgentType>& group,
    const Map& map
) {
    const auto& agents = group.agents;
    group_solve_interrupted = false;
    const auto corridor_directions = corridorDirections(group, map, corridor_decision);
    const bool has_corridor_direction = std::any_of(corridor_directions.begin(),
        corridor_directions.end(),
        [](const auto& direction) {
            return direction.has_value();
        });

    if (std::all_of(agents.begin(), agents.end(), [](const auto& agent) {
            return agent.isAtGoal();
        })) {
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

    auto candidate_cost = [&](const AgentType& agent, AgentCord pos, bool is_staying) {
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
                if (cost > std::numeric_limits<int64_t>::max() - memory.penalty) {
                    throw std::overflow_error("CSP memory penalty overflows fitness");
                }
                cost += memory.penalty;
            }
        }
        return cost;
    };

    auto escape_positions = [&](const AgentType& agent,
                                std::optional<CorridorDirection> corridor_direction) {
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
    };

    if (agents.size() == 1) {
        const auto& agent = agents.front();
        const auto corridor_direction = corridor_directions.front();
        AgentType best = agent;
        int64_t best_cost = 0;
        bool found_candidate = false;
        AgentCord best_position = agent.position;
        const auto escapes = escape_positions(agent, corridor_direction);

        auto consider_candidate = [&](const AgentCord& pos, bool is_staying) {
            if (!map.isInBounds(pos) || map.isBlocked(pos)) {
                return;
            }
            if constexpr (PreventImmediateReturn) {
                if (!is_staying && agent.isImmediateReturn(pos)) {
                    return;
                }
            }

            if (corridor_direction && movesInDirection(agent.position, pos,
                opposite(*corridor_direction))) {
                return;
            }
            const auto cost = candidate_cost(agent, pos, is_staying);
            const bool forward = corridor_direction && movesInDirection(agent.position, pos,
                *corridor_direction);
            const bool best_forward = corridor_direction && movesInDirection(agent.position,
                best_position, *corridor_direction);
            const bool escape = std::find(escapes.begin(), escapes.end(), pos) != escapes.end();
            const bool best_escape = std::find(escapes.begin(), escapes.end(),
                best_position) != escapes.end();
            if (!found_candidate || (escape && !best_escape) ||
                (escape == best_escape && ((forward && !best_forward) ||
                                           (forward == best_forward && cost < best_cost)))) {
                best_position = pos;
                best_cost = cost;
                found_candidate = true;
            }
        };

        consider_candidate(agent.position, true);
        for (const auto& pos : agent.getMoveTo()) {
            consider_candidate(pos, false);
        }

        if (found_candidate) {
            if constexpr (std::is_same_v<AgentType, MemoryAgent>) {
                best.moveTo(best_position);
            } else {
                best.position = best_position;
            }
            best.corridor_direction = corridor_direction;
            return {best};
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
        const auto escapes = escape_positions(agent, corridor_direction);

        auto add_candidate = [&](const auto& pos, bool is_staying = false) {
            if (!map.isInBounds(pos) || map.isBlocked(pos)) {
                return;
            }

            if constexpr (PreventImmediateReturn) {
                if (!is_staying && agent.isImmediateReturn(pos)) {
                    return;
                }
            }

            if (corridor_direction && movesInDirection(agent.position, pos,
                opposite(*corridor_direction))) {
                return;
            }
            const bool escape = std::find(escapes.begin(), escapes.end(), pos) != escapes.end();
            const bool forward = corridor_direction && movesInDirection(agent.position, pos,
                *corridor_direction);
            forward_moves.push_back(escape ? static_cast<int64_t>(agents.size()) + 1 : forward);
            Q_pos.push_back(
                from_pos_to_index(pos, map.width)
            );

            costs.push_back(candidate_cost(agent, pos, is_staying));
        };

        add_candidate(agent.position, true);
        //TODO: test whether only agent.position==agent.goal does not make more sense
        // because that whould make penalizating staying only at final position

        for (const auto& pos : agent.getMoveTo()) {
            add_candidate(pos);
        }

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

    // Connected components of overlapping domains can be constrained independently.
    std::vector<std::size_t> parent(agents.size());
    for (std::size_t i = 0; i < parent.size(); ++i) {
        parent[i] = i;
    }
    auto root = [&](std::size_t i) {
        while (parent[i] != i) {
            i = parent[i];
        }
        return i;
    };
    auto contains = [](const std::vector<int64_t>& domain, int64_t value) {
        return std::find(domain.begin(), domain.end(), value) != domain.end();
    };

    for (const auto& [first, second] : group.edges) {
        for (const auto value : domains[first]) {
            if (contains(domains[second], value)) {
                parent[root(first)] = root(second);
                break;
            }
        }
    }
    std::vector<std::vector<IntVar>> components(agents.size());
    for (std::size_t i = 0; i < agents.size(); ++i) {
        components[root(i)].push_back(agents_vars[i]);
    }
    for (const auto& component : components) {
        if (component.size() > 1) {
            cp_model.AddAllDifferent(component);
        }
    }

    // Prevents two agents from swapping their current positions in one step.
    for (const auto& [first, second] : group.edges) {
        if (!contains(domains[first], from_pos_to_index(agents[second].position, map.width)) ||
            !contains(domains[second], from_pos_to_index(agents[first].position, map.width))) {
            continue;
        }
        const std::vector<IntVar> pair_vars = {
            agents_vars[first],
            agents_vars[second]
        };
        auto forbidden_swap = cp_model.AddForbiddenAssignments(pair_vars);

        forbidden_swap.AddTuple({
            from_pos_to_index(agents[second].position, map.width),
            from_pos_to_index(agents[first].position, map.width)
        });
    }

    // Prefer goal-directed sideways escapes, then forward moves, then fitness.
    SatParameters parameters;
    parameters.set_catch_sigint_signal(false);
    if (has_corridor_direction) {
        cp_model.Maximize(forward_objective);
        const auto directional_response = SolveWithParameters(cp_model.Build(), parameters);
        if (directional_response.status() != CpSolverStatus::OPTIMAL) {
            group_solve_interrupted = true;
            return {};
        }
        cp_model.AddEquality(forward_objective,
            SolutionIntegerValue(directional_response, forward_objective));
    }
    cp_model.Minimize(objective);

    // NOTE: To generate one solution for successively worse fitness value,
    // solve repeatedly and add objective >= previous_objective + 1.
    // Butt skips over solutions with same fitness, so TODO for me to check
    // how close the fitness are and if it makeses sense to skipp etc.
    // For note better sollution sould be to desable found solution and
    // run the solver again, but this introduces overhead etc.

    const CpSolverResponse response = SolveWithParameters(
        cp_model.Build(),
        parameters
    );

    // A valid group always has the solution in which all agents stay in place.
    // A non-optimal response therefore means that the search was interrupted.
    if (response.status() != CpSolverStatus::OPTIMAL) {
        group_solve_interrupted = true;

        if (response.status() != CpSolverStatus::FEASIBLE) {
            std::cerr << "CSP group solve stopped before finding a solution\n";
        }

        return {};
    }

    std::vector<AgentType> updated_agents = agents;

    for (std::size_t i = 0; i < agents_vars.size(); ++i) {
        updated_agents[i].corridor_direction = corridor_directions[i];
        const int64_t index =
            SolutionIntegerValue(response, agents_vars[i]);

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

        /*
           std::cout << "Agent " << i
                  << ": (" << x << ", " << y << ")\n";
         */
    }

    /*
       std::cout << "Total fitness: "
              << response.objective_value()
              << '\n';
     */

    return updated_agents;
}

std::vector<AgentPath>CSP::resolve_(
    const Map& map,
    const std::vector<Scenario>& scenarios
) {
    if (recovery) {
        recovery->clear();
    }
    heatmap.reset();
    if (ant_heatmap_enabled) {
        heatmap.emplace();
    }
    if (memory.prevent_immediate_return) {
        return resolveTyped<MemoryAgent, true>(map, scenarios);
    }
    if (memory.capacity > 0) {
        return resolveTyped<MemoryAgent>(map, scenarios);
    }
    return resolveTyped<Agent>(map, scenarios);
}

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

        auto make_agent = [&]() {
            if constexpr (std::is_same_v<AgentType, MemoryAgent>) {
                return AgentType(start, goal, memory.capacity);
            } else {
                return AgentType(start, goal);
            }
        };
        const auto [agent_it, inserted] = agents.emplace(start, make_agent());

        agent_it->second.updateStagnation(distance(agent_it->second));

        agent_indices.emplace(agent_it->first, i);
        paths[i].push_back(start);
    }

    Grouping grouping;
    std::set<std::vector<AgentCord>> visited_configurations; //TODO: implement memory, but glboal memory does not make sense (probably) it is too costly, so maybe just some fix size local memory

    auto get_configuration = [&]() {
        std::vector<AgentCord> configuration(scenarios.size());

        for (const auto& [position, agent_index] : agent_indices) {
            configuration[agent_index] = position;
        }

        return configuration;
    };

    //visited_configurations.insert(get_configuration());
    std::size_t iteration = 0;
    std::size_t unsuccessful_replans = 0;
    std::size_t full_mapf_calls = 0;
    const auto initial_goals = std::count_if(agents.begin(), agents.end(), [](const auto& entry) {
            return entry.second.isAtGoal();
        });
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

            if (recovery) progress.observe(static_cast<std::size_t>(agents_at_goal));
        }

        if (recovery && progress.due(recovery_steps)) {
            std::vector<Agent> current_agents;
            current_agents.reserve(agents.size());
            for (const auto& [position, agent] : agents) {
                current_agents.push_back(agent);
            }
            const auto agents_at_goal = std::count_if(agents.begin(), agents.end(),
                [](const auto& entry) {
                    return entry.second.isAtGoal();
                });
            const auto active = agents.size() - static_cast<std::size_t>(agents_at_goal);
            std::cout << "CSP iteration " << iteration << ": recalculating shortest paths after "
                      << recovery_steps <<
                " steps without a new maximum of agents at goal (obstacles: "
                      << (recovery_all_agents ? "all other agents" : "agents at goal") << ")\n"
                      << std::flush;
            const auto rerouted = recovery->recompute(map, current_agents, recovery_all_agents);
            std::cout << "CSP iteration " << iteration << ": shortest-path recalculation finished; "
                      << rerouted << '/' << active << " active agents have a reachable path, "
                      << active - rerouted << " use their original distance\n";
            progress.resetStagnation();
            unsuccessful_replans = rerouted == 0 ? unsuccessful_replans + 1 : 0;
            if (full_mapf_enabled && unsuccessful_replans >= 3) {
                unsuccessful_replans = 0;
                if (full_mapf_calls < std::numeric_limits<std::size_t>::max()) ++full_mapf_calls;
                std::cout << "CSP iteration " << iteration <<
                    ": attempting local full MAPF recovery"
                          << " (call " << full_mapf_calls << ", region: "
                          << (full_mapf_region == FullMapfRecovery::RegionStrategy::TwoCycles
                              ? "two-cycles" : "growing-radius") << ")\n" << std::flush;
                std::vector<AgentId> candidates;
                for (const auto& agent : current_agents) {
                    if (!progress.stableAtGoal(agent.id)) candidates.push_back(agent.id);
                }
                std::shuffle(candidates.begin(), candidates.end(), recovery_random);
                std::set<AgentId> scheduled(candidates.begin(), candidates.end());
                for (std::size_t candidate_index = 0; candidate_index < candidates.size();
                     ++candidate_index) {
                    const auto candidate = candidates[candidate_index];
                    if (interruption_requested()) {
                        iteration_interrupted = true;
                        break;
                    }
                    if (progress.stableAtGoal(candidate) || std::all_of(agents.begin(),
                        agents.end(), [](const auto& entry) {
                            return entry.second.isAtGoal();
                        })) {
                        continue;
                    }

                    std::vector<Agent> snapshot;
                    snapshot.reserve(agents.size());
                    std::map<AgentId, std::set<AgentCord>> forbidden_first_moves;
                    for (const auto& [position, agent] : agents) {
                        snapshot.push_back(agent);
                        if constexpr (PreventImmediateReturn) {
                            for (const auto next : agent.getMoveTo()) {
                                if (agent.isImmediateReturn(next)) {
                                    forbidden_first_moves[agent.id].insert(next);
                                }
                            }
                        }
                    }
                    bool full_mapf_interrupted = false;
                    const std::set<AgentId> eligible{candidate};
                    std::cout << "Local full MAPF: checking candidate " << candidate_index + 1
                              << '/' << candidates.size() << " (agent " << candidate << ")\n" <<
                        std::flush;
                    const auto plan = FullMapfRecovery::solve(
                        map, snapshot, forbidden_first_moves, PreventImmediateReturn,
                        interruption_requested,
                        full_mapf_horizon > 0 ? std::optional<std::size_t>(full_mapf_horizon)
                            : (full_mapf_objective == FullMapfRecovery::Objective::Minimize
                                ? std::optional<std::size_t>(16) : std::nullopt),
                        full_mapf_region, full_mapf_calls, &std::cout, &full_mapf_interrupted,
                        &eligible, &recovery_random, full_mapf_objective,
                        full_mapf_fitness ? &*full_mapf_fitness : &fitness
                    );
                    if (full_mapf_interrupted) {
                        iteration_interrupted = true;
                        break;
                    } else if (!plan) {
                        std::cout << "Local full MAPF recovery found no plan for candidate " <<
                            candidate << " within its limits\n";
                    } else {
                        const auto plan_steps = plan->begin()->second.size() - 1;
                        std::cout << "Local full MAPF recovery: " << plan->size() << " agents, "
                                  << plan_steps << " steps\n";
                        recovery->clear();
                        for (std::size_t step = 1; step <= plan_steps; ++step) {
                            if (interruption_requested()) {
                                iteration_interrupted = true;
                                break;
                            }
                            std::map<AgentCord, AgentType> next_agents;
                            std::map<AgentCord, std::size_t> next_indices;
                            for (const auto& [position, agent] : agents) {
                                auto next_agent = agent;
                                const auto planned = plan->find(agent.id);
                                const auto next = planned ==
                                    plan->end() ? position : planned->second[step];
                                if constexpr (std::is_same_v<AgentType, MemoryAgent>) {
                                    next_agent.moveTo(next);
                                } else {
                                    next_agent.position = next;
                                }
                                if (planned != plan->end()) next_agent.corridor_direction.reset();
                                next_agent.updateStagnation(distance(next_agent),
                                    agent.isAtGoal() && !next_agent.isAtGoal());
                                next_indices.emplace(next, agent_indices.at(position));
                                next_agents.emplace(next, std::move(next_agent));
                            }
                            if (heatmap) {
                                heatmap->evaporate();
                                for (const auto& [position,
                                                  agent] : next_agents) heatmap->add(agent);
                            }
                            agents = std::move(next_agents);
                            agent_indices = std::move(next_indices);
                            for (const auto& [position, agent] : agents) {
                                progress.updateGoalStreak(agent.id, agent.isAtGoal());
                            }
                            for (const auto& [position,
                                              index] :
                                 agent_indices) paths[index].push_back(position);
                            ++iteration;
                            const auto current_goals = std::count_if(agents.begin(), agents.end(),
                                [](const auto& entry) {
                                    return entry.second.isAtGoal();
                                });
                            progress.observe(static_cast<std::size_t>(current_goals));
                            std::cout << "CSP iteration " << iteration << ": " << current_goals <<
                                '/'
                                      << agents.size() << " agents at goal (local recovery)\n";
                        }
                        if (iteration_interrupted) break;
                        for (const auto& [position, agent] : agents) {
                            if (!progress.stableAtGoal(agent.id) &&
                                scheduled.insert(agent.id).second) {
                                candidates.push_back(agent.id);
                            }
                        }
                    }
                }
            }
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
