#include "app/RunAlgorithm.h"

#include "util/InterruptHandler.h"
#include "algorithms/csp/CSP.h"
#include "algorithms/priority_planning/PriorityPlanning.h"

#include <stdexcept>
#include <utility>

namespace app {

std::vector<AgentPath> runAlgorithm(
    const util::Arguments& arguments,
    const Map& map,
    const std::vector<Scenario>& scenarios
) {
    if (arguments.full_mapf_objective != "goal" && 
        arguments.full_mapf_objective != "minimize" &&
        arguments.full_mapf_objective != "minimaze") {
        throw std::invalid_argument(
            "Unknown full MAPF objective: " + arguments.full_mapf_objective
        );
    }

    if (arguments.full_mapf_horizon < 0) {
        throw std::invalid_argument("Full MAPF horizon must be non-negative");
    }

    if (arguments.full_mapf_region != "two-cycles" &&
        arguments.full_mapf_region != "growing-radius") {
        throw std::invalid_argument("Unknown full MAPF region: " + arguments.full_mapf_region);
    }

    if (arguments.full_mapf_enabled && arguments.algorithm != "CSP") {
        throw std::invalid_argument("--full-mapf-enabled is only supported with --algorithm CSP");
    }

    if (!arguments.heatmap.empty() && arguments.heatmap != "ants") {
        throw std::invalid_argument("Unknown heatmap: " + arguments.heatmap);
    }

    if (!arguments.heatmap.empty() && arguments.algorithm != "CSP") {
        throw std::invalid_argument("--heatmap is only supported with --algorithm CSP");
    }

    if (arguments.algorithm == "PriorityPlanning") {
        return PriorityPlanning().resolve(map, scenarios);
    }

    if (arguments.algorithm != "CSP") {
        throw std::invalid_argument("Unknown algorithm: " + arguments.algorithm);
    }

    util::InterruptHandler interrupt_handler;
    CSP::CorridorDecision corridor_decision;

    if (arguments.agents_corridor_decision.empty()) {
        corridor_decision = CSP::CorridorDecision::Disabled;
    } else if (arguments.agents_corridor_decision == "whole-majority") {
        corridor_decision = CSP::CorridorDecision::WholeMajority;
    } else if (arguments.agents_corridor_decision == "edge-outward") {
        corridor_decision = CSP::CorridorDecision::EdgeOutward;
    } else {
        throw std::invalid_argument(
            "Unknown CSP corridor decision: " + arguments.agents_corridor_decision
        );
    }

    if (arguments.memory_size < 0 || arguments.memory_penalty <= 0) {
        throw std::invalid_argument(
            "Memory size must be non-negative and memory penalty must be positive"
        );
    }

    if (arguments.replan_stagnation_steps <= 0) {
        throw std::invalid_argument("Replanning stagnation threshold must be positive");
    }

    // Preserve the original shortest-path fitness as an alias for linear cost.
    const bool shortest_path_alias = arguments.fitness == "shortest-path";

    const auto& fitness_name = shortest_path_alias ? std::string("manhattan") : arguments.fitness;
    const auto& distance_name =
        shortest_path_alias ? std::string("shortest-path") : arguments.distance;

    Fitness::FitnessFunction fitness;
    Fitness::DistanceFunction distance = Fitness::manhattanDistance;

    if (distance_name == "manhattan") {
        fitness = Fitness::getFitness(fitness_name, distance);
    } else if (
        distance_name == "shortest-path" || distance_name == "lazy-bfs" || //TODO: rewrite into some in
        distance_name == "lazy-astar" || distance_name == "astar" ||
        distance_name == "lazy-jps"
    ) {
        const auto method = distance_name == "shortest-path" ? "bfs" : distance_name;

        distance = Fitness::shortestPathDistance(map, scenarios, method);
        fitness = Fitness::getFitness(fitness_name, distance);
    } else {
        throw std::invalid_argument("Unknown CSP distance: " + distance_name);
    }

    auto terminal_fitness = fitness;
    auto recovery = std::make_shared<RecoveryDistance>(distance);

    const auto region = 
        arguments.full_mapf_region == "growing-radius"
        ? FullMapfRecovery::RegionStrategy::GrowingRadius :
        FullMapfRecovery::RegionStrategy::TwoCycles;

    const auto objective = 
        arguments.full_mapf_objective == "goal"
        ? FullMapfRecovery::Objective::Goal : 
        FullMapfRecovery::Objective::Minimize;

    const Fitness::DistanceFunction fitness_distance = [recovery](const Agent& agent) {
        return recovery->distance(agent);
    };

    fitness = Fitness::getFitness(fitness_name, fitness_distance);

    auto interrupted = [&interrupt_handler]() {
        return interrupt_handler.wasInterrupted();
    };

    if (arguments.memory_size == 0 && !arguments.prevent_immediate_return) {
        CSP solver(
            std::move(fitness), 
            interrupted, 
            std::move(distance), 
            corridor_decision,
            arguments.heatmap == "ants"
        );

        solver.setRecoveryDistance(
            recovery,
            static_cast<std::size_t>(arguments.replan_stagnation_steps),
            arguments.replan_all_agents
        );
        solver.setFullMapfEnabled(arguments.full_mapf_enabled);
        solver.setFullMapfRegion(region);
        solver.setFullMapfObjective(objective);
        solver.setFullMapfHorizon(static_cast<std::size_t>(arguments.full_mapf_horizon));
        solver.setFullMapfFitness(std::move(terminal_fitness));

        return solver.resolve(map, scenarios);
    }

    CSP solver(
        std::move(fitness),
        interrupted,
        {
            static_cast<std::size_t>(arguments.memory_size),
            arguments.memory_size == 0 ? 0 : arguments.memory_penalty,
            arguments.prevent_immediate_return
        },
        std::move(distance),
        corridor_decision,
        arguments.heatmap == "ants"
    );

    solver.setRecoveryDistance(
        recovery,
        static_cast<std::size_t>(arguments.replan_stagnation_steps),
        arguments.replan_all_agents
    );
    solver.setFullMapfEnabled(arguments.full_mapf_enabled);
    solver.setFullMapfRegion(region);
    solver.setFullMapfObjective(objective);
    solver.setFullMapfHorizon(static_cast<std::size_t>(arguments.full_mapf_horizon));
    solver.setFullMapfFitness(std::move(terminal_fitness));

    return solver.resolve(map, scenarios);
}

} // namespace app
