#ifndef MAPF_CSP_GROUP_MODEL_H
#define MAPF_CSP_GROUP_MODEL_H

#include "model/AgentCord.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "ortools/sat/cp_model.h"
#include "ortools/sat/cp_model_solver.h"

namespace csp_detail {

using GroupEdge = std::pair<std::size_t, std::size_t>;

void addVertexConstraints(
    operations_research::sat::CpModelBuilder& cp_model,
    const std::vector<operations_research::sat::IntVar>& agents_vars,
    const std::vector<std::vector<int64_t>>& domains,
    const std::vector<GroupEdge>& edges
);

void addSwapConstraints(
    operations_research::sat::CpModelBuilder& cp_model,
    const std::vector<operations_research::sat::IntVar>& agents_vars,
    const std::vector<std::vector<int64_t>>& domains,
    const std::vector<GroupEdge>& edges,
    const std::vector<AgentCord>& agent_positions,
    std::size_t map_width
);

std::optional<operations_research::sat::CpSolverResponse> solveGroupModel(
    operations_research::sat::CpModelBuilder& cp_model,
    const operations_research::sat::LinearExpr& objective,
    const operations_research::sat::LinearExpr& forward_objective,
    bool has_corridor_direction,
    bool& interrupted
);

} // namespace csp_detail

#endif // MAPF_CSP_GROUP_MODEL_H
