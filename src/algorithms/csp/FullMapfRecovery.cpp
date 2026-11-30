#include "algorithms/csp/FullMapfRecovery.h"

#include <algorithm>
#include <array>
#include <limits>
#include <ostream>
#include <queue>
#include <stdexcept>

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
            if (!region.contains(agent.goal)) ++outside_goals;
            selected.push_back(&agent);
        }
    }
    if (diagnostics) {
        *diagnostics << "Local full MAPF candidate: " << region.size() << " cells, "
                     << selected.size() << " agents, " << outside_goals <<
            " goals outside region\n" << std::flush;
    }
    if (outside_goals > 0 && objective_mode == Objective::Goal) {
        if (diagnostics) *diagnostics <<
                "Local full MAPF: skipped because a goal is outside the region\n" << std::flush;
        return std::nullopt;
    }
    if (selected.empty() || (strategy == RegionStrategy::TwoCycles &&
                             (selected.size() < 2 || selected.size() > max_agents))) {
        if (diagnostics) *diagnostics << "Local full MAPF: skipped due to agent count limit\n" <<
                std::flush;
        return std::nullopt;
    }
    if (std::all_of(selected.begin(), selected.end(), [](const Agent* agent) {
            return agent->isAtGoal();
        })) {
        if (diagnostics) *diagnostics <<
                "Local full MAPF: skipped because all agents are at their goals\n" <<
                std::flush;
        return std::nullopt;
    }

    std::vector<AgentCord> cells(region.begin(), region.end());
    std::map<AgentCord, int64_t> indices;
    for (std::size_t i = 0; i < cells.size(); ++i) indices.emplace(cells[i], i);
    std::vector<std::vector<int64_t>> adjacent(cells.size());
    for (std::size_t i = 0; i < cells.size(); ++i) {
        adjacent[i].push_back(static_cast<int64_t>(i));
        for (const auto next : neighbors(map, cells[i])) {
            if (indices.contains(next)) adjacent[i].push_back(indices.at(next));
        }
    }
    const auto distancesFrom = [&](std::size_t start) {
        std::vector<int64_t> distances(cells.size(), -1);
        std::queue<std::size_t> pending;
        distances[start] = 0;
        pending.push(start);
        while (!pending.empty()) {
            const auto current = pending.front();
            pending.pop();
            for (const auto next : adjacent[current]) {
                if (distances[next] < 0) {
                    distances[next] = distances[current] + 1;
                    pending.push(static_cast<std::size_t>(next));
                }
            }
        }
        return distances;
    };

    struct DistanceFields {
        std::vector<int64_t> from_start;
        std::vector<int64_t> to_goal;
    };
    std::vector<DistanceFields> fields;
    fields.reserve(selected.size());
    std::size_t longest_distance = 0;
    for (std::size_t i = 0; i < selected.size(); ++i) {
        if (i > 0 && i % 8 == 0 && interrupted()) {
            if (was_interrupted) *was_interrupted = true;
            return std::nullopt;
        }
        const auto start = static_cast<std::size_t>(indices.at(selected[i]->position));
        auto from_start = distancesFrom(start);
        std::vector<int64_t> to_goal;
        if (objective_mode == Objective::Goal) {
            const auto goal = static_cast<std::size_t>(indices.at(selected[i]->goal));
            to_goal = distancesFrom(goal);
            if (to_goal[start] < 0) {
                if (diagnostics) *diagnostics <<
                        "Local full MAPF: goal unreachable within region\n" << std::flush;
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
    const auto horizon = requested_horizon ? *requested_horizon
        : (objective_mode == Objective::Goal ? std::max<std::size_t>(32,
        longest_distance * 2) : 16);
    if (diagnostics) {
        *diagnostics << "Local full MAPF: horizon " << horizon;
        if (objective_mode ==
            Objective::Goal) *diagnostics << ", longest individual distance " << longest_distance;
        *diagnostics << ", objective " << (objective_mode ==
            Objective::Goal ? "goal" : "minimize") << '\n' << std::flush;
    }
    if (objective_mode == Objective::Goal && longest_distance > horizon) {
        if (diagnostics) *diagnostics << "Local full MAPF: goal unreachable within horizon\n" <<
                std::flush;
        return std::nullopt;
    }

    if (diagnostics) *diagnostics << "Local full MAPF: building CP-SAT model\n" << std::flush;
    CpModelBuilder model;
    std::vector<std::vector<IntVar>> positions(selected.size());
    LinearExpr terminal_objective;
    int64_t initial_cost = 0;
    std::vector<Agent> fitness_agents;
    for (const auto* agent : selected) fitness_agents.push_back(*agent);
    const auto default_fitness = Fitness::getFitness("manhattan");
    const auto& terminal_fitness = fitness ? *fitness : default_fitness;
    for (std::size_t i = 0; i < selected.size(); ++i) {
        if (i > 0 && i % 8 == 0 && interrupted()) {
            if (was_interrupted) *was_interrupted = true;
            return std::nullopt;
        }
        const auto start = static_cast<std::size_t>(indices.at(selected[i]->position));
        const auto goal = objective_mode == Objective::Goal
            ? static_cast<std::size_t>(indices.at(selected[i]->goal)) : start;
        const auto& from_start = fields[i].from_start;
        const auto& to_goal = fields[i].to_goal;
        std::vector<std::vector<int64_t>> domains(horizon + 1);
        for (std::size_t t = 0; t <= horizon; ++t) {
            for (std::size_t cell = 0; cell < cells.size(); ++cell) {
                if (from_start[cell] >= 0 && static_cast<std::size_t>(from_start[cell]) <= t &&
                    (objective_mode == Objective::Minimize || (to_goal[cell] >= 0 &&
                                                               static_cast<std::size_t>(to_goal[cell])
                                                               <= horizon - t))) {
                    domains[t].push_back(static_cast<int64_t>(cell));
                }
            }
            positions[i].push_back(model.NewIntVar(Domain::FromValues(domains[t])));
        }
        auto hint = start;
        for (std::size_t t = 0; t <= horizon; ++t) {
            if (objective_mode == Objective::Goal) model.AddHint(positions[i][t],
                static_cast<int64_t>(hint));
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
            auto allowed = model.AddAllowedAssignments({positions[i][t], positions[i][t + 1]});
            for (const auto cell : domains[t]) {
                for (const auto next : adjacent[cell]) {
                    if (from_start[next] >= 0 &&
                        static_cast<std::size_t>(from_start[next]) <= t + 1 &&
                        (objective_mode == Objective::Minimize || (to_goal[next] >= 0 &&
                                                                   static_cast<std::size_t>(to_goal[
                                                                       next]) <=
                                                                   horizon - t - 1))) {
                        allowed.AddTuple({cell, next});
                    }
                }
            }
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
        if (objective_mode == Objective::Minimize) {
            std::vector<int64_t> costs;
            costs.reserve(cells.size());
            for (const auto pos : cells) {
                Agent candidate = *selected[i];
                candidate.position = pos;
                auto cost = terminal_fitness(map, fitness_agents, candidate, false);
                if (selected[i]->isAtGoal() && pos != selected[i]->goal) {
                    if (cost == std::numeric_limits<int64_t>::max()) {
                        throw std::overflow_error("Local full MAPF terminal cost overflows");
                    }
                    ++cost;
                }
                costs.push_back(cost);
            }
            const auto base = costs[start];
            if ((base > 0 && initial_cost > std::numeric_limits<int64_t>::max() - base) ||
                (base < 0 && initial_cost < std::numeric_limits<int64_t>::min() - base)) {
                throw std::overflow_error("Local full MAPF initial fitness overflows");
            }
            initial_cost += base;
            const auto terminal_cost = model.NewIntVar(Domain::FromValues(costs));
            model.AddElement(positions[i][horizon], costs, terminal_cost);
            terminal_objective += terminal_cost;
        }
    }
    if (objective_mode == Objective::Minimize) {
        if (initial_cost == std::numeric_limits<int64_t>::min()) return std::nullopt;
        model.AddLessThan(terminal_objective, initial_cost);
        model.Minimize(terminal_objective);
        if (diagnostics) *diagnostics << "Local full MAPF: starting fitness " << initial_cost <<
                '\n' << std::flush;
    }
    for (std::size_t t = 0; t <= horizon; ++t) {
        if (t > 0 && t % 8 == 0 && interrupted()) {
            if (was_interrupted) *was_interrupted = true;
            return std::nullopt;
        }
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
    parameters.set_max_time_in_seconds(60.0);
    parameters.set_catch_sigint_signal(false);
    const auto problem = model.Build();
    if (interrupted()) {
        if (was_interrupted) *was_interrupted = true;
        return std::nullopt;
    }
    if (diagnostics) *diagnostics << "Local full MAPF: solving CP-SAT model (limit 60 seconds)\n" <<
            std::flush;
    const auto response = SolveWithParameters(problem, parameters);
    if (diagnostics) {
        *diagnostics << "Local full MAPF: CP-SAT status " << CpSolverStatus_Name(response.status())
                     << ", solver wall time " << response.wall_time() << " s\n" << std::flush;
        if (objective_mode == Objective::Minimize &&
            (response.status() == CpSolverStatus::OPTIMAL ||
             response.status() == CpSolverStatus::FEASIBLE)) {
            *diagnostics << "Local full MAPF: final fitness " << SolutionIntegerValue(response,
                terminal_objective)
                         << " (starting fitness " << initial_cost << ")\n" << std::flush;
        }
    }
    if (response.status() != CpSolverStatus::OPTIMAL &&
        response.status() != CpSolverStatus::FEASIBLE) {
        return std::nullopt;
    }
    Plan plan;
    for (std::size_t i = 0; i < selected.size(); ++i) {
        auto& path = plan[selected[i]->id];
        for (const auto position : positions[i]) {
            path.push_back(cells.at(static_cast<std::size_t>(SolutionIntegerValue(response,
                position))));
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

std::optional<Region> selectRegion(
    const Map& map,
    AgentCord start,
    RegionStrategy strategy,
    std::size_t call_count
) {
    if (!map.isInBounds(start) || map.isBlocked(start) || call_count == 0) {
        return std::nullopt;
    }
    if (strategy == RegionStrategy::TwoCycles) {
        return findCycle(map, start);
    }
    const auto maximum = std::numeric_limits<std::size_t>::max();
    const auto radius = call_count > maximum / 5 ? maximum : call_count * 5;
    Region region{start};
    std::queue<std::pair<AgentCord, std::size_t>> pending;
    pending.emplace(start, 0);
    while (!pending.empty()) {
        const auto [position, distance] = pending.front();
        pending.pop();
        if (distance == radius) continue;
        for (const auto next : neighbors(map, position)) {
            if (region.insert(next).second) {
                pending.emplace(next, distance + 1);
            }
        }
    }
    return region;
}

std::optional<Plan> solve(
    const Map& map,
    const std::vector<Agent>& agents,
    const std::map<AgentId, std::set<AgentCord>>& forbidden_first_moves,
    bool prevent_immediate_return,
    const std::function<bool()>& interrupted,
    std::optional<std::size_t> horizon,
    RegionStrategy strategy,
    std::size_t call_count,
    std::ostream* diagnostics,
    bool* was_interrupted,
    const std::set<AgentId>* candidates,
    std::mt19937* random,
    Objective objective,
    const Fitness::FitnessFunction* fitness
) {
    if (was_interrupted) *was_interrupted = false;
    if (horizon && *horizon == 0) return std::nullopt;
    std::size_t attempts = 0;
    std::vector<const Agent*> eligible;
    for (const auto& agent : agents) {
        if (candidates ? candidates->contains(agent.id) : !agent.isAtGoal()) {
            eligible.push_back(&agent);
        }
    }
    std::mt19937 local_random;
    if (!random) {
        local_random.seed(std::random_device{}());
        random = &local_random;
    }
    std::shuffle(eligible.begin(), eligible.end(), *random);
    for (const auto* candidate : eligible) {
        const auto& agent = *candidate;
        if (interrupted()) {
            if (was_interrupted) *was_interrupted = true;
            return std::nullopt;
        }
        const auto region = selectRegion(map, agent.position, strategy, call_count);
        if (!region) {
            if (diagnostics) *diagnostics << "Local full MAPF: no suitable region for agent " <<
                    agent.id << '\n' << std::flush;
            continue;
        }
        ++attempts;
        if (diagnostics) {
            *diagnostics << "Local full MAPF: ";
            if (!candidates ||
                candidates->size() != 1) *diagnostics << "candidate " << attempts << ", ";
            *diagnostics << "agent " << agent.id << " at (" << agent.position.first << ", "
                         << agent.position.second << ")\n" << std::flush;
        }
        auto plan = solveRegion(map, agents, *region, forbidden_first_moves,
            prevent_immediate_return,
            horizon, strategy, objective, fitness, interrupted, diagnostics, was_interrupted);
        if (was_interrupted && *was_interrupted) return std::nullopt;
        if (plan) return plan;
    }
    return std::nullopt;
}

} // namespace FullMapfRecovery
