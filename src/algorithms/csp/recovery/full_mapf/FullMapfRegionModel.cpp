#include "algorithms/csp/recovery/full_mapf/FullMapfRegionModel.h"

#include <limits>
#include <ostream>
#include <stdexcept>

namespace FullMapfRecovery::detail {

namespace {

bool isReachableAtTime(
    std::size_t cell,
    std::size_t time,
    std::size_t horizon,
    const DistanceFields& fields,
    Objective objective
) {
    if (fields.from_start[cell] < 0 || static_cast<std::size_t>(fields.from_start[cell]) > time) {
        return false;
    }

    return objective == Objective::Minimize ||
        (fields.to_goal[cell] >= 0 &&
            static_cast<std::size_t>(fields.to_goal[cell]) <= horizon - time);
}

std::vector<std::vector<int64_t>> addPositionDomains(
    operations_research::sat::CpModelBuilder& model,
    std::vector<operations_research::sat::IntVar>& positions,
    std::size_t cell_count,
    const DistanceFields& fields,
    std::size_t horizon,
    Objective objective
) {
    using namespace operations_research;
    using namespace operations_research::sat;

    std::vector<std::vector<int64_t>> domains(horizon + 1);

    for (std::size_t time = 0; time <= horizon; ++time) {
        for (std::size_t cell = 0; cell < cell_count; ++cell) {
            if (isReachableAtTime(cell, time, horizon, fields, objective)) {
                domains[time].push_back(static_cast<int64_t>(cell));
            }
        }

        positions.push_back(model.NewIntVar(Domain::FromValues(domains[time])));
    }

    return domains;
}

void addAllowedTransitions(
    operations_research::sat::TableConstraint& allowed,
    int64_t cell,
    const std::vector<std::vector<int64_t>>& adjacent,
    const DistanceFields& fields,
    std::size_t time,
    std::size_t horizon,
    Objective objective
) {
    for (const auto next : adjacent[cell]) {
        if (isReachableAtTime(static_cast<std::size_t>(next), time + 1, horizon, fields, objective)) {
            allowed.AddTuple({cell, next});
        }
    }
}

void addMovementConstraints(
    operations_research::sat::CpModelBuilder& model,
    const std::vector<operations_research::sat::IntVar>& positions,
    const std::vector<std::vector<int64_t>>& domains,
    const std::vector<std::vector<int64_t>>& adjacent,
    const DistanceFields& fields,
    std::size_t start,
    std::size_t goal,
    std::size_t horizon,
    Objective objective_mode,
    bool prevent_immediate_return
) {
    using namespace operations_research::sat;

    const auto& to_goal = fields.to_goal;

    auto hint = start;

    for (std::size_t t = 0; t <= horizon; ++t) {
        if (objective_mode == Objective::Goal) {
            model.AddHint(positions[t], static_cast<int64_t>(hint));
        }

        if (objective_mode == Objective::Goal && hint != goal) {
            for (const auto next : adjacent[hint]) {
                if (to_goal[next] == to_goal[hint] - 1) {
                    hint = static_cast<std::size_t>(next);
                    break;
                }
            }
        }
    }

    for (std::size_t t = 0; t < horizon; ++t) {
        auto allowed = model.AddAllowedAssignments({positions[t], positions[t + 1]});

        for (const auto cell : domains[t]) {
            addAllowedTransitions(allowed, cell, adjacent, fields, t, horizon, objective_mode);
        }

        if (prevent_immediate_return && t > 0) {
            const BoolVar moved = model.NewBoolVar();

            model.AddNotEqual(positions[t + 1], positions[t]).OnlyEnforceIf(moved);
            model.AddEquality(positions[t + 1], positions[t]).OnlyEnforceIf(moved.Not());
            model.AddNotEqual(positions[t + 1], positions[t - 1]).OnlyEnforceIf(moved);
        }
    }
}

void addTerminalCost(
    operations_research::sat::CpModelBuilder& model,
    operations_research::sat::LinearExpr& terminal_objective,
    int64_t& initial_cost,
    const std::vector<operations_research::sat::IntVar>& positions,
    const Agent& agent,
    const Map& map,
    const std::vector<Agent>& fitness_agents,
    const Fitness::FitnessFunction& terminal_fitness,
    const std::vector<AgentCord>& cells,
    std::size_t start,
    std::size_t horizon
) {
    using namespace operations_research;

    std::vector<int64_t> costs;
    costs.reserve(cells.size());

    for (const auto pos : cells) {
        Agent candidate = agent;
        candidate.position = pos;
        auto cost = terminal_fitness(map, fitness_agents, candidate, false);

        if (agent.isAtGoal() && pos != agent.goal) {
            if (cost == std::numeric_limits<int64_t>::max()) {
                throw std::overflow_error("Local full MAPF terminal cost overflows");
            }

            ++cost;
        }

        costs.push_back(cost);
    }

    const auto base = costs[start];

    if (
        (base > 0 && initial_cost > std::numeric_limits<int64_t>::max() - base) ||
        (base < 0 && initial_cost < std::numeric_limits<int64_t>::min() - base)
    ) {
        throw std::overflow_error("Local full MAPF initial fitness overflows");
    }

    initial_cost += base;

    const auto terminal_cost = model.NewIntVar(Domain::FromValues(costs));
    model.AddElement(positions[horizon], costs, terminal_cost);
    terminal_objective += terminal_cost;
}

} // namespace

bool addAgentConstraints(
    operations_research::sat::CpModelBuilder& model,
    std::vector<std::vector<operations_research::sat::IntVar>>& positions,
    operations_research::sat::LinearExpr& terminal_objective,
    int64_t& initial_cost,
    const Map& map,
    const std::vector<const Agent*>& selected,
    const RegionGraph& graph,
    const std::vector<DistanceFields>& fields,
    std::size_t horizon,
    Objective objective_mode,
    bool prevent_immediate_return,
    const std::map<AgentId, std::set<AgentCord>>& forbidden_first_moves,
    const Fitness::FitnessFunction* fitness,
    const std::function<bool()>& interrupted,
    std::ostream* diagnostics,
    bool* was_interrupted
) {
    using namespace operations_research;
    using namespace operations_research::sat;

    const auto& cells = graph.cells;
    const auto& indices = graph.indices;
    const auto& adjacent = graph.adjacent;

    std::vector<Agent> fitness_agents;

    for (const auto* agent : selected) {
        fitness_agents.push_back(*agent);
    }

    const auto default_fitness = Fitness::getFitness("manhattan");
    const auto& terminal_fitness = fitness ? *fitness : default_fitness;

    for (std::size_t i = 0; i < selected.size(); ++i) {
        if (i > 0 && i % 8 == 0 && interrupted()) {
            if (was_interrupted) {
                *was_interrupted = true;
            }

            return false;
        }

        const auto start = static_cast<std::size_t>(indices.at(selected[i]->position));
        const auto goal = objective_mode == Objective::Goal
            ? static_cast<std::size_t>(indices.at(selected[i]->goal)) : start;

        const auto domains = addPositionDomains(
            model, positions[i], cells.size(), fields[i], horizon, objective_mode
        );

        addMovementConstraints(
            model, positions[i], domains, adjacent, fields[i], start, goal, horizon,
            objective_mode, prevent_immediate_return
        );

        const auto forbidden = forbidden_first_moves.find(selected[i]->id);

        if (forbidden != forbidden_first_moves.end()) {
            for (const auto pos : forbidden->second) {
                if (indices.contains(pos)) {
                    model.AddNotEqual(positions[i][1], indices.at(pos));
                }
            }
        }

        if (objective_mode == Objective::Minimize) {
            addTerminalCost(
                model, terminal_objective, initial_cost, positions[i], *selected[i],
                map, fitness_agents, terminal_fitness, cells, start, horizon
            );
        }

    }

    if (objective_mode == Objective::Minimize) {
        if (initial_cost == std::numeric_limits<int64_t>::min()) {
            return false;
        }

        model.AddLessThan(terminal_objective, initial_cost);
        model.Minimize(terminal_objective);

        if (diagnostics) {
            *diagnostics << "Local full MAPF: starting fitness " << initial_cost
                         << '\n' << std::flush;
        }
    }

    return true;
}

bool addCollisionConstraints(
    operations_research::sat::CpModelBuilder& model,
    const std::vector<std::vector<operations_research::sat::IntVar>>& positions,
    std::size_t horizon,
    const std::function<bool()>& interrupted,
    bool* was_interrupted
) {
    using namespace operations_research::sat;

    for (std::size_t t = 0; t <= horizon; ++t) {
        if (t > 0 && t % 8 == 0 && interrupted()) {
            if (was_interrupted) {
                *was_interrupted = true;
            }

            return false;
        }

        std::vector<IntVar> occupied;
        for (const auto& path : positions) {
            occupied.push_back(path[t]);
        }

        model.AddAllDifferent(occupied);

        if (t == horizon) {
            continue;
        }

        for (std::size_t i = 0; i < positions.size(); ++i) {
            for (std::size_t j = i + 1; j < positions.size(); ++j) {
                const BoolVar same = model.NewBoolVar();
                model.AddEquality(positions[i][t], positions[j][t + 1]).OnlyEnforceIf(same);
                model.AddNotEqual(positions[i][t], positions[j][t + 1]).OnlyEnforceIf(same.Not());
                model.AddNotEqual(positions[j][t], positions[i][t + 1]).OnlyEnforceIf(same);
            }
        }
    }

    return true;
}

Plan extractPlan(
    const std::vector<const Agent*>& selected,
    const std::vector<AgentCord>& cells,
    const std::vector<std::vector<operations_research::sat::IntVar>>& positions,
    const operations_research::sat::CpSolverResponse& response
) {
    using namespace operations_research::sat;

    Plan plan;
    for (std::size_t i = 0; i < selected.size(); ++i) {
        auto& path = plan[selected[i]->id];
        for (const auto position : positions[i]) {
            const auto index = static_cast<std::size_t>(SolutionIntegerValue(response, position));
            path.push_back(cells.at(index));
        }
    }

    while (plan.begin()->second.size() > 2) {
        bool all_wait = true;

        for (const auto& [id, path] : plan) {
            if (path.back() != path[path.size() - 2]) {
                all_wait = false;
                break;
            }
        }

        if (!all_wait) {
            break;
        }

        for (auto& [id, path] : plan) {
            path.pop_back();
        }
    }

    return plan;
}

} // namespace FullMapfRecovery::detail
