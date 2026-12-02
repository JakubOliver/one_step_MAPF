#include "algorithms/csp/recovery/full_mapf/FullMapfRegionSolver.h"
#include "algorithms/csp/recovery/full_mapf/FullMapfRegionModel.h"

#include <algorithm>
#include <limits>
#include <ostream>
#include <stdexcept>

#include "ortools/sat/cp_model.h"
#include "ortools/sat/cp_model_solver.h"

namespace FullMapfRecovery::detail {

namespace {

constexpr std::size_t max_agents = 5;

} // namespace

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
) {
    using namespace operations_research;
    using namespace operations_research::sat;

    std::vector<const Agent*> selected;
    std::size_t outside_goals = 0;

    for (const auto& agent : agents) {
        if (region.contains(agent.position)) {
            if (!region.contains(agent.goal)) {
                ++outside_goals;
            }

            selected.push_back(&agent);
        }
    }

    if (diagnostics) {
        *diagnostics << "Local full MAPF candidate: " << region.size() << " cells, "
                     << selected.size() << " agents, " << outside_goals
                     << " goals outside region\n" << std::flush;
    }

    if (outside_goals > 0 && objective_mode == Objective::Goal) {
        if (diagnostics) {
            *diagnostics << "Local full MAPF: skipped because a goal is outside the region\n"
                         << std::flush;
        }

        return std::nullopt;
    }

    if (
        selected.empty() ||
        (strategy == RegionStrategy::TwoCycles &&
            (selected.size() < 2 || selected.size() > max_agents))
    ) {
        if (diagnostics) {
            *diagnostics << "Local full MAPF: skipped due to agent count limit\n" << std::flush;
        }

        return std::nullopt;
    }

    if (std::all_of(
        selected.begin(), selected.end(), [](const Agent* agent) {
            return agent->isAtGoal();
        }
    )) {
        if (diagnostics) {
            *diagnostics << "Local full MAPF: skipped because all agents are at their goals\n"
                         << std::flush;
        }

        return std::nullopt;
    }

    const RegionGraph graph(map, region);
    const auto& cells = graph.cells;
    const auto& indices = graph.indices;

    std::vector<DistanceFields> fields;
    fields.reserve(selected.size());
    std::size_t longest_distance = 0;

    for (std::size_t i = 0; i < selected.size(); ++i) {
        if (i > 0 && i % 8 == 0 && interrupted()) {
            if (was_interrupted) {
                *was_interrupted = true;
            }

            return std::nullopt;
        }

        const auto start = static_cast<std::size_t>(indices.at(selected[i]->position));
        auto from_start = graph.distancesFrom(start);
        std::vector<int64_t> to_goal;

        if (objective_mode == Objective::Goal) {
            const auto goal = static_cast<std::size_t>(indices.at(selected[i]->goal));
            to_goal = graph.distancesFrom(goal);

            if (to_goal[start] < 0) {
                if (diagnostics) {
                    *diagnostics << "Local full MAPF: goal unreachable within region\n"
                                 << std::flush;
                }

                return std::nullopt;
            }

            longest_distance = std::max(longest_distance, static_cast<std::size_t>(to_goal[start]));
        }

        fields.push_back({std::move(from_start), std::move(to_goal)});
    }

    if (!requested_horizon && objective_mode == Objective::Goal &&
        longest_distance > std::numeric_limits<std::size_t>::max() / 2) {
        throw std::overflow_error("Local full MAPF horizon is too large");
    }

    const auto horizon = requested_horizon
        ? *requested_horizon
        : (objective_mode == Objective::Goal
            ? std::max<std::size_t>(32, longest_distance * 2)
            : 16);

    if (diagnostics) {
        *diagnostics << "Local full MAPF: horizon " << horizon;
        if (objective_mode == Objective::Goal) {
            *diagnostics << ", longest individual distance " << longest_distance;
        }

        *diagnostics << ", objective "
                     << (objective_mode == Objective::Goal ? "goal" : "minimize")
                     << '\n' << std::flush;
    }

    if (objective_mode == Objective::Goal && longest_distance > horizon) {
        if (diagnostics) {
            *diagnostics << "Local full MAPF: goal unreachable within horizon\n" << std::flush;
        }

        return std::nullopt;
    }

    if (diagnostics) {
        *diagnostics << "Local full MAPF: building CP-SAT model\n" << std::flush;
    }

    CpModelBuilder model;
    std::vector<std::vector<IntVar>> positions(selected.size());
    LinearExpr terminal_objective;
    int64_t initial_cost = 0;

    if (!addAgentConstraints(
        model, positions, terminal_objective, initial_cost, map, selected, graph, fields, horizon,
        objective_mode, prevent_immediate_return, forbidden_first_moves, fitness,
        interrupted, diagnostics, was_interrupted
    )) {
        return std::nullopt;
    }

    if (!addCollisionConstraints(model, positions, horizon, interrupted, was_interrupted)) {
        return std::nullopt;
    }

    SatParameters parameters;
    parameters.set_max_time_in_seconds(60.0);
    parameters.set_catch_sigint_signal(false);

    const auto problem = model.Build();

    if (interrupted()) {
        if (was_interrupted) {
            *was_interrupted = true;
        }

        return std::nullopt;
    }

    if (diagnostics) {
        *diagnostics << "Local full MAPF: solving CP-SAT model (limit 60 seconds)\n" << std::flush;
    }

    const auto response = SolveWithParameters(problem, parameters);

    if (diagnostics) {
        *diagnostics << "Local full MAPF: CP-SAT status " << CpSolverStatus_Name(response.status())
                     << ", solver wall time " << response.wall_time() << " s\n" << std::flush;
        if (objective_mode == Objective::Minimize &&
            (response.status() == CpSolverStatus::OPTIMAL ||
             response.status() == CpSolverStatus::FEASIBLE)) {
            *diagnostics << "Local full MAPF: final fitness "
                         << SolutionIntegerValue(response, terminal_objective)
                         << " (starting fitness " << initial_cost << ")\n" << std::flush;
        }
    }

    if (response.status() != CpSolverStatus::OPTIMAL &&
        response.status() != CpSolverStatus::FEASIBLE) {
        return std::nullopt;
    }

    return extractPlan(selected, cells, positions, response);
}

} // namespace FullMapfRecovery::detail
