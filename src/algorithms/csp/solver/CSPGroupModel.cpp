#include "algorithms/csp/solver/CSPGroupModel.h"

#include <algorithm>
#include <iostream>

namespace csp_detail {

using namespace operations_research;
using namespace operations_research::sat;

namespace {

bool containsPosition(const std::vector<int64_t>& domain, int64_t value) {
    return std::find(domain.begin(), domain.end(), value) != domain.end();
}

int64_t positionIndex(AgentCord position, std::size_t width) {
    return static_cast<int64_t>(position.first + position.second * width);
}

} // namespace

void addVertexConstraints(
    CpModelBuilder& cp_model,
    const std::vector<IntVar>& agents_vars,
    const std::vector<std::vector<int64_t>>& domains,
    const std::vector<GroupEdge>& edges
) {
    // Connected components of overlapping domains can be constrained independently.
    std::vector<std::size_t> parent(agents_vars.size());
    for (std::size_t i = 0; i < parent.size(); ++i) {
        parent[i] = i;
    }

    auto root = [&](std::size_t i) {
        while (parent[i] != i) {
            i = parent[i];
        }
        return i;
    };

    for (const auto& [first, second] : edges) {
        for (const auto value : domains[first]) {
            if (containsPosition(domains[second], value)) {
                parent[root(first)] = root(second);
                break;
            }
        }
    }

    std::vector<std::vector<IntVar>> components(agents_vars.size());
    for (std::size_t i = 0; i < agents_vars.size(); ++i) {
        components[root(i)].push_back(agents_vars[i]);
    }

    for (const auto& component : components) {
        if (component.size() > 1) {
            cp_model.AddAllDifferent(component);
        }
    }
}

void addSwapConstraints(
    CpModelBuilder& cp_model,
    const std::vector<IntVar>& agents_vars,
    const std::vector<std::vector<int64_t>>& domains,
    const std::vector<GroupEdge>& edges,
    const std::vector<AgentCord>& agent_positions,
    std::size_t map_width
) {
    // Prevents two agents from swapping their current positions in one step.
    for (const auto& [first, second] : edges) {
        if (!containsPosition(domains[first], positionIndex(agent_positions[second], map_width)) ||
            !containsPosition(domains[second], positionIndex(agent_positions[first], map_width))) {
            continue;
        }

        const std::vector<IntVar> pair_vars = {
            agents_vars[first],
            agents_vars[second]
        };

        auto forbidden_swap = cp_model.AddForbiddenAssignments(pair_vars);

        forbidden_swap.AddTuple({
            positionIndex(agent_positions[second], map_width),
            positionIndex(agent_positions[first], map_width)
        });
    }
}

std::optional<CpSolverResponse> solveGroupModel(
    CpModelBuilder& cp_model,
    const LinearExpr& objective,
    const LinearExpr& forward_objective,
    bool has_corridor_direction,
    bool& interrupted
) {
    // Prefer goal-directed sideways escapes, then forward moves, then fitness.
    SatParameters parameters;
    parameters.set_catch_sigint_signal(false);

    if (has_corridor_direction) {
        cp_model.Maximize(forward_objective);

        const auto directional_response = SolveWithParameters(cp_model.Build(), parameters);

        if (directional_response.status() != CpSolverStatus::OPTIMAL) {
            interrupted = true;
            return std::nullopt;
        }

        cp_model.AddEquality(
            forward_objective,
            SolutionIntegerValue(directional_response, forward_objective)
        );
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
        interrupted = true;

        if (response.status() != CpSolverStatus::FEASIBLE) {
            std::cerr << "CSP group solve stopped before finding a solution\n";
        }

        return std::nullopt;
    }

    return response;
}

} // namespace csp_detail
