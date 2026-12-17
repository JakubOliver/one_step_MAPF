#include "io/Arguments.h"

#include <set>
#include <stdexcept>
#include <string>

namespace io {

void validateArguments(const Arguments& args) {
    if (args.algorithm != "PriorityPlanning" && args.algorithm != "CSP") {
        throw std::invalid_argument("Unknown algorithm: " + args.algorithm);
    }
    if (!args.heatmap.empty() && args.heatmap != "ants") {
        throw std::invalid_argument("Unknown heatmap: " + args.heatmap);
    }
    if (!args.heatmap.empty() && args.algorithm != "CSP") {
        throw std::invalid_argument("--heatmap is only supported with --algorithm CSP");
    }
    if (args.full_mapf_enabled && args.algorithm != "CSP") {
        throw std::invalid_argument("--full-mapf-enabled is only supported with --algorithm CSP");
    }
    if (args.full_mapf_region != "two-cycles" && args.full_mapf_region != "growing-radius") {
        throw std::invalid_argument("Unknown full MAPF region: " + args.full_mapf_region);
    }
    if (args.full_mapf_scheduling != "sequential" && args.full_mapf_scheduling != "greedy") {
        throw std::invalid_argument("Unknown full MAPF scheduling: " + args.full_mapf_scheduling);
    }
    if (args.full_mapf_objective != "goal" && args.full_mapf_objective != "minimize" &&
        args.full_mapf_objective != "minimaze") {
        throw std::invalid_argument("Unknown full MAPF objective: " + args.full_mapf_objective);
    }
    if (args.full_mapf_horizon < 0) {
        throw std::invalid_argument("Full MAPF horizon must be non-negative");
    }
    if (args.algorithm != "CSP") {
        return;
    }
    if (!std::set<std::string>{"manhattan", "sqrt", "squared", "piecewise", "log", "random",
                               "shortest-path"}.contains(args.fitness)) {
        throw std::invalid_argument("Unknown CSP fitness: " + args.fitness);
    }
    if (args.fitness != "shortest-path" &&
        !std::set<std::string>{"manhattan", "shortest-path", "lazy-bfs", "lazy-astar", "astar",
                               "lazy-jps"}.contains(args.distance)) {
        throw std::invalid_argument("Unknown CSP distance: " + args.distance);
    }
    if (!std::set<std::string>{"", "whole-majority", "edge-outward"}.contains(
        args.agents_corridor_decision
    )) {
        throw std::invalid_argument("Unknown CSP corridor decision: " +
            args.agents_corridor_decision);
    }
    if (args.memory_size < 0 || args.memory_penalty <= 0) {
        throw std::invalid_argument(
            "Memory size must be non-negative and memory penalty must be positive");
    }
    if (args.replan_stagnation_steps <= 0) {
        throw std::invalid_argument("Replanning stagnation threshold must be positive");
    }
}

} // namespace io
