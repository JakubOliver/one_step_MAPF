#include "algorithms/csp/FullMapfRecovery.h"

#include <algorithm>
#include <array>
#include <queue>

#include "ortools/sat/cp_model.h"
#include "ortools/sat/cp_model_solver.h"

namespace FullMapfRecovery {
namespace {

constexpr std::size_t max_cells = 80;
constexpr std::size_t max_agents = 5;

std::vector<AgentCord> neighbors(const Map& map, AgentCord p) {
    const auto [x, y] = p;
    const std::array<AgentCord, 4> candidates{{
        {x + 1, y}, {x == 0 ? map.width : x - 1, y},
        {x, y + 1}, {x, y == 0 ? map.height : y - 1}
    }};
    std::vector<AgentCord> result;
    for (auto q : candidates) {
        if (map.isInBounds(q) && !map.isBlocked(q)) {
            result.push_back(q);
        }
    }
    return result;
}

std::optional<std::set<AgentCord>> findCycle(const Map& map, AgentCord start) {
    const auto first_neighbors = neighbors(map, start);
    if (first_neighbors.size() != 2) {
        return std::nullopt;
    }
    std::vector<AgentCord> corridor{start};
    for (const auto first : first_neighbors) {
        AgentCord previous = start;
        AgentCord current = first;
        std::vector<AgentCord> side;
        while (true) {
            if (std::find(corridor.begin(), corridor.end(), current) != corridor.end() ||
                std::find(side.begin(), side.end(), current) != side.end() ||
                corridor.size() + side.size() >= max_cells) {
                return std::nullopt;
            }
            side.push_back(current);
            auto adjacent = neighbors(map, current);
            if (adjacent.size() != 2) {
                if (adjacent.size() < 3) return std::nullopt;
                break;
            }
            auto next = adjacent[0] == previous ? adjacent[1] : adjacent[0];
            previous = current;
            current = next;
        }
        if (first == first_neighbors.front()) {
            std::reverse(side.begin(), side.end());
            corridor.insert(corridor.begin(), side.begin(), side.end());
        } else {
            corridor.insert(corridor.end(), side.begin(), side.end());
        }
    }
    const auto source = corridor.front();
    const auto target = corridor.back();
    std::set<AgentCord> forbidden(corridor.begin() + 1, corridor.end() - 1);
    std::map<AgentCord, AgentCord> predecessor;
    std::queue<AgentCord> pending;
    predecessor.emplace(source, source);
    pending.push(source);
    while (!pending.empty() && !predecessor.contains(target)) {
        const auto current = pending.front();
        pending.pop();
        for (const auto next : neighbors(map, current)) {
            if (forbidden.contains(next) || predecessor.contains(next)) continue;
            predecessor.emplace(next, current);
            pending.push(next);
        }
    }
    if (!predecessor.contains(target)) return std::nullopt;
    std::set<AgentCord> cycle(corridor.begin(), corridor.end());
    for (auto current = target; current != source; current = predecessor.at(current)) {
        cycle.insert(current);
    }
    if (cycle.size() > max_cells) return std::nullopt;
    return cycle;
}

std::optional<Plan> solveCycle(
    const Map& map,
    const std::vector<Agent>& agents,
    const std::set<AgentCord>& cycle,
    const std::map<AgentId, std::set<AgentCord>>& forbidden_first_moves,
    bool prevent_immediate_return,
    std::size_t horizon
) {
    using namespace operations_research;
    using namespace operations_research::sat;
    std::vector<const Agent*> selected;
    for (const auto& agent : agents) {
        if (cycle.contains(agent.position)) {
            if (!cycle.contains(agent.goal)) return std::nullopt;
            selected.push_back(&agent);
        }
    }
    if (selected.size() < 2 || selected.size() > max_agents) return std::nullopt;

    std::vector<AgentCord> cells(cycle.begin(), cycle.end());
    std::map<AgentCord, int64_t> indices;
    for (std::size_t i = 0; i < cells.size(); ++i) indices.emplace(cells[i], i);
    std::vector<std::array<int64_t, 2>> transitions;
    for (std::size_t i = 0; i < cells.size(); ++i) {
        transitions.push_back({static_cast<int64_t>(i), static_cast<int64_t>(i)});
        for (const auto next : neighbors(map, cells[i])) {
            if (indices.contains(next)) transitions.push_back({static_cast<int64_t>(i), indices.at(next)});
        }
    }

    CpModelBuilder model;
    std::vector<std::vector<IntVar>> positions(selected.size());
    for (std::size_t i = 0; i < selected.size(); ++i) {
        for (std::size_t t = 0; t <= horizon; ++t) {
            positions[i].push_back(model.NewIntVar(Domain(0, static_cast<int64_t>(cells.size() - 1))));
        }
        model.AddEquality(positions[i][0], indices.at(selected[i]->position));
        model.AddEquality(positions[i][horizon], indices.at(selected[i]->goal));
        for (std::size_t t = 0; t < horizon; ++t) {
            auto allowed = model.AddAllowedAssignments({positions[i][t], positions[i][t + 1]});
            for (const auto& transition : transitions) allowed.AddTuple({transition[0], transition[1]});
            if (prevent_immediate_return && t > 0) {
                const BoolVar moved = model.NewBoolVar();
                model.AddNotEqual(positions[i][t + 1], positions[i][t]).OnlyEnforceIf(moved);
                model.AddEquality(positions[i][t + 1], positions[i][t]).OnlyEnforceIf(moved.Not());
                model.AddNotEqual(positions[i][t + 1], positions[i][t - 1]).OnlyEnforceIf(moved);
            }
        }
        const auto forbidden = forbidden_first_moves.find(selected[i]->id);
        if (forbidden != forbidden_first_moves.end()) {
            for (const auto pos : forbidden->second) {
                if (indices.contains(pos)) model.AddNotEqual(positions[i][1], indices.at(pos));
            }
        }
    }
    for (std::size_t t = 0; t <= horizon; ++t) {
        std::vector<IntVar> occupied;
        for (const auto& path : positions) occupied.push_back(path[t]);
        model.AddAllDifferent(occupied);
        if (t == horizon) continue;
        for (std::size_t i = 0; i < selected.size(); ++i) {
            for (std::size_t j = i + 1; j < selected.size(); ++j) {
                const BoolVar same = model.NewBoolVar();
                model.AddEquality(positions[i][t], positions[j][t + 1]).OnlyEnforceIf(same);
                model.AddNotEqual(positions[i][t], positions[j][t + 1]).OnlyEnforceIf(same.Not());
                model.AddNotEqual(positions[j][t], positions[i][t + 1]).OnlyEnforceIf(same);
            }
        }
    }
    SatParameters parameters;
    parameters.set_max_time_in_seconds(2.0);
    parameters.set_catch_sigint_signal(false);
    const auto response = SolveWithParameters(model.Build(), parameters);
    if (response.status() != CpSolverStatus::OPTIMAL && response.status() != CpSolverStatus::FEASIBLE) {
        return std::nullopt;
    }
    Plan plan;
    for (std::size_t i = 0; i < selected.size(); ++i) {
        auto& path = plan[selected[i]->id];
        for (const auto position : positions[i]) {
            path.push_back(cells.at(static_cast<std::size_t>(SolutionIntegerValue(response, position))));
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
        if (!all_wait) break;
        for (auto& [id, path] : plan) path.pop_back();
    }
    return plan;
}

} // namespace

std::optional<Plan> solve(
    const Map& map,
    const std::vector<Agent>& agents,
    const std::map<AgentId, std::set<AgentCord>>& forbidden_first_moves,
    bool prevent_immediate_return,
    const std::function<bool()>& interrupted,
    std::size_t horizon
) {
    if (horizon == 0) return std::nullopt;
    std::size_t attempts = 0;
    for (const auto& agent : agents) {
        if (interrupted()) return std::nullopt;
        if (agent.isAtGoal() || agent.stagnation() <= 10) continue;
        const auto cycle = findCycle(map, agent.position);
        if (!cycle) continue;
        if (++attempts > 3) break;
        auto plan = solveCycle(map, agents, *cycle, forbidden_first_moves, prevent_immediate_return, horizon);
        if (plan) return plan;
    }
    return std::nullopt;
}

} // namespace FullMapfRecovery
