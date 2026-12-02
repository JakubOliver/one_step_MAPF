#include "io/Arguments.h"

#include "io/Exporter.h"

#include <argparse/argparse.hpp>
#include <iostream>
#include <stdexcept>

namespace io {

std::optional<Arguments> parseArguments(
    int argc,
    char** argv,
    bool visualizer_available
) {
    argparse::ArgumentParser program("MAPF");

    program.add_argument("map")
        .help("path to the map file");
    program.add_argument("scenario")
        .help("path to the scenario file");
    program.add_argument("--algorithm")
        .default_value("PriorityPlanning");
    program.add_argument("--fitness")
        .default_value("manhattan")
        .help("CSP fitness function");
    program.add_argument("--distance")
        .default_value("manhattan")
        .help("CSP distance: manhattan, shortest-path, lazy-bfs, lazy-astar, astar or lazy-jps");
    program.add_argument("--heatmap")
        .default_value(std::string(""))
        .help("CSP heatmap: ants (disabled by default)");
    program.add_argument("--agents-corridor-decision")
        .default_value(std::string(""))
        .help("CSP corridor direction: whole-majority or edge-outward (disabled by default)");
    program.add_argument("--replan-stagnation-steps")
        .default_value(10)
        .scan<'i', int>()
        .help("Completed steps without a new maximum of agents at goal before replanning");
    program.add_argument("--replan-all-agents")
        .default_value(false)
        .implicit_value(true)
        .help("Treat all other agents as obstacles when replanning");
    program.add_argument("--full-mapf-enabled")
        .default_value(false)
        .implicit_value(true)
        .help("Enable experimental multi-step local MAPF recovery");
    program.add_argument("--full-mapf-region")
        .default_value("two-cycles")
        .help("Full MAPF region: two-cycles or growing-radius");
    program.add_argument("--full-mapf-objective")
        .default_value("goal")
        .help("Full MAPF objective: goal or minimize");
    program.add_argument("--full-mapf-horizon")
        .default_value(0)
        .scan<'i', int>()
        .help("Full MAPF horizon (0: automatic for goal, 16 for minimize)");
    program.add_argument("--memory-size")
        .default_value(0)
        .scan<'i', int>()
        .help("CSP recent-position memory size (0 disables memory)");
    program.add_argument("--memory-penalty")
        .default_value(1)
        .scan<'i', int>()
        .help("CSP penalty for moving to a remembered position");
    program.add_argument("--prevent-immediate-return")
        .default_value(false)
        .implicit_value(true)
        .help("CSP forbids returning to the previous position immediately");
    program.add_argument("--visualize")
        .default_value(false)
        .implicit_value(true);
    program.add_argument("--output")
        .default_value(AGENT_PATH_FILE_NAME);
    program.add_argument("--validate")
        .default_value(false)
        .implicit_value(true);

    try {
        program.parse_args(argc, argv);

        const auto& heatmap = program.get<std::string>("--heatmap");
        if (!heatmap.empty() && heatmap != "ants") {
            throw std::invalid_argument(
                "Unknown heatmap: " + heatmap + ". Available heatmaps: ants"
            );
        }

        if (!heatmap.empty() && program.get<std::string>("--algorithm") != "CSP") {
            throw std::invalid_argument("--heatmap is only supported with --algorithm CSP");
        }

        if (program.get<bool>("--full-mapf-enabled") &&
            program.get<std::string>("--algorithm") != "CSP") {
            throw std::invalid_argument(
                "--full-mapf-enabled is only supported with --algorithm CSP"
            );
        }

        const auto& region = program.get<std::string>("--full-mapf-region");
        if (region != "two-cycles" && region != "growing-radius") {
            throw std::invalid_argument("Unknown full MAPF region: " + region);
        }

        const auto& objective = program.get<std::string>("--full-mapf-objective");
        if (objective != "goal" && objective != "minimize" && objective != "minimaze") {
            throw std::invalid_argument("Unknown full MAPF objective: " + objective);
        }

        if (program.get<int>("--full-mapf-horizon") < 0) {
            throw std::invalid_argument("Full MAPF horizon must be non-negative");
        }

        if (!visualizer_available && program.get<bool>("--visualize")) {
            throw std::runtime_error(
                "Visualization support is disabled. Reconfigure with "
                "-DMAPF_BUILD_VISUALIZER=ON to use --visualize."
            );
        }
    } catch (const std::exception& err) {
        std::cerr << err.what() << std::endl;
        std::cerr << program;
        return std::nullopt;
    }

    return Arguments{
        .map_file = program.get<std::string>("map"),
        .scenario_file = program.get<std::string>("scenario"),
        .algorithm = program.get<std::string>("--algorithm"),
        .fitness = program.get<std::string>("--fitness"),
        .distance = program.get<std::string>("--distance"),
        .heatmap = program.get<std::string>("--heatmap"),
        .agents_corridor_decision = program.get<std::string>("--agents-corridor-decision"),
        .replan_stagnation_steps = program.get<int>("--replan-stagnation-steps"),
        .replan_all_agents = program.get<bool>("--replan-all-agents"),
        .full_mapf_enabled = program.get<bool>("--full-mapf-enabled"),
        .full_mapf_region = program.get<std::string>("--full-mapf-region"),
        .full_mapf_objective = program.get<std::string>("--full-mapf-objective"),
        .full_mapf_horizon = program.get<int>("--full-mapf-horizon"),
        .memory_size = program.get<int>("--memory-size"),
        .memory_penalty = program.get<int>("--memory-penalty"),
        .prevent_immediate_return = program.get<bool>("--prevent-immediate-return"),
        .visualize = program.get<bool>("--visualize"),
        .output_file = program.get<std::string>("--output"),
        .validate = program.get<bool>("--validate")
    };
}

} // namespace io
