#ifndef MAPF_FULL_MAPF_REGION_MODEL_H
#define MAPF_FULL_MAPF_REGION_MODEL_H

#include "algorithms/csp/recovery/full_mapf/FullMapfRegionGraph.h"

#include "ortools/sat/cp_model.h"
#include "ortools/sat/cp_model_solver.h"

namespace FullMapfRecovery::detail {

struct DistanceFields {
    std::vector<int64_t> from_start;
    std::vector<int64_t> to_goal;
};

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
);

bool addCollisionConstraints(
    operations_research::sat::CpModelBuilder& model,
    const std::vector<std::vector<operations_research::sat::IntVar>>& positions,
    std::size_t horizon,
    const std::function<bool()>& interrupted,
    bool* was_interrupted
);

Plan extractPlan(
    const std::vector<const Agent*>& selected,
    const std::vector<AgentCord>& cells,
    const std::vector<std::vector<operations_research::sat::IntVar>>& positions,
    const operations_research::sat::CpSolverResponse& response
);

} // namespace FullMapfRecovery::detail

#endif // MAPF_FULL_MAPF_REGION_MODEL_H
