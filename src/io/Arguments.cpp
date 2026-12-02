#include "io/Arguments.h"

#include "io/Exporter.h"

#include <argparse/argparse.hpp>
#include <nlohmann/json.hpp>
#include <fstream>
#include <filesystem>
#include <climits>
#include <cstdint>
#include <iostream>
#include <set>
#include <vector>
#include <stdexcept>

namespace io {

namespace {

using json = nlohmann::json;

// JSON names match the corresponding command-line names, without the leading dashes.
const std::vector<std::string> string_options = {
    "algorithm", "fitness", "distance", "heatmap", "agents-corridor-decision",
    "full-mapf-region", "full-mapf-objective", "output"
};
const std::vector<std::string> integer_options = {
    "replan-stagnation-steps", "full-mapf-horizon", "memory-size", "memory-penalty"
};
const std::vector<std::string> boolean_options = {
    "replan-all-agents", "full-mapf-enabled", "prevent-immediate-return", "visualize", "validate"
};

std::vector<std::string> jsonArguments(const std::string& path) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("Cannot open parameters file: " + path);
    }

    const auto config = json::parse(input);
    if (!config.is_object()) {
        throw std::invalid_argument("Parameters JSON must be an object");
    }

    std::set<std::string> known = {"map", "scenario"};
    known.insert(string_options.begin(), string_options.end());
    known.insert(integer_options.begin(), integer_options.end());
    known.insert(boolean_options.begin(), boolean_options.end());

    for (auto it = config.begin(); it != config.end(); ++it) {
        if (!known.contains(it.key())) {
            throw std::invalid_argument("Unknown JSON parameter: " + it.key());
        }
    }

    for (const auto* key : {"map", "scenario"}) {
        if (
            !config.contains(key) || 
            !config[key].is_string() ||
            config[key].get<std::string>().empty()
        ) {
            throw std::invalid_argument(
                std::string("JSON parameter must be a non-empty string: ") + key
            );
        }
    }

    std::vector<std::string> args = {
        "MAPF", config["map"].get<std::string>(),
        config["scenario"].get<std::string>()
    };

    for (const auto& key : string_options) {
        if (config.contains(key)) {
            if (!config[key].is_string()) {
                throw std::invalid_argument("JSON parameter must be a string: " + key);
            }

            args.push_back("--" + key);
            args.push_back(config[key].get<std::string>());
        }
    }

    for (const auto& key : integer_options) {
        if (config.contains(key)) {
            if (!config[key].is_number_integer() ||
                (config[key].is_number_unsigned() && config[key].get<std::uint64_t>() > INT_MAX) ||
                (!config[key].is_number_unsigned() &&
                    (config[key].get<std::int64_t>() < INT_MIN ||
                    config[key].get<std::int64_t>() > INT_MAX)
                )) {
                throw std::invalid_argument("JSON parameter must be an integer in range: " + key);
            }

            args.push_back("--" + key);
            args.push_back(std::to_string(config[key].get<int>()));
        }
    }

    for (const auto& key : boolean_options) {
        if (config.contains(key)) {
            if (!config[key].is_boolean()) {
                throw std::invalid_argument("JSON parameter must be a boolean: " + key);
            }

            if (config[key].get<bool>()) {
                args.push_back("--" + key);
            }
        }
    }

    return args;
}

void exportArguments(const Arguments& args, const std::string& path) {
    const json config = {
        {"map", args.map_file}, {"scenario", args.scenario_file},
        {"algorithm", args.algorithm}, {"fitness", args.fitness}, {"distance", args.distance},
        {"heatmap", args.heatmap}, {"agents-corridor-decision", args.agents_corridor_decision},
        {"replan-stagnation-steps", args.replan_stagnation_steps},
        {"replan-all-agents", args.replan_all_agents},
        {"full-mapf-enabled", args.full_mapf_enabled},
        {"full-mapf-region", args.full_mapf_region},
        {"full-mapf-objective", args.full_mapf_objective},
        {"full-mapf-horizon", args.full_mapf_horizon}, {"memory-size", args.memory_size},
        {"memory-penalty", args.memory_penalty},
        {"prevent-immediate-return", args.prevent_immediate_return}, {"visualize", args.visualize},
        {"output", args.output_file}, {"validate", args.validate}
    };

    std::ofstream output(path, std::ios::out | std::ios::noreplace);
    if (!output) {
        throw std::runtime_error("Cannot create parameters file (it may already exist): " + path);
    }

    output << config.dump(2) << '\n';
    output.close();
    if (!output) {
        throw std::runtime_error("Cannot write parameters file: " + path);
    }
}

} // namespace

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

std::optional<Arguments> parseArguments(
    int argc,
    char** argv,
    bool visualizer_available
) {
    argparse::ArgumentParser program("MAPF");

    program.add_argument("--parameters")
        .help("load configuration from JSON");
    program.add_argument("--export-parameters")
        .nargs(argparse::nargs_pattern::optional)
        .implicit_value(std::string("exported-parameters.json"))
        .help("export configuration to JSON (default: exported-parameters.json)");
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
        std::vector<std::string> input_args(argv, argv + argc);
        std::optional<std::string> export_path;
        std::optional<std::string> parameters_path;
        std::vector<std::string> cli = {input_args.front()};

        for (std::size_t i = 1; i < input_args.size(); ++i) {
            const auto& token = input_args[i];

            if (token == "--parameters" || token.starts_with("--parameters=")) {
                if (parameters_path) {
                    throw std::invalid_argument("--parameters may only be specified once");
                }

                if (token == "--parameters") {
                    if (++i == input_args.size()) {
                        throw std::invalid_argument("--parameters requires a file name");
                    }

                    parameters_path = input_args[i];
                } else {
                    parameters_path = token.substr(std::string("--parameters=").size());
                }
            } else if (
                token == "--export-parameters" ||
                token.starts_with("--export-parameters=")
            ) {
                if (export_path) {
                    throw std::invalid_argument("--export-parameters may only be specified once");
                }

                if (token != "--export-parameters") {
                    export_path = token.substr(std::string("--export-parameters=").size());
                } else if (i + 1 < input_args.size() && !input_args[i + 1].starts_with("-")) {
                    export_path = input_args[++i];
                } else {
                    export_path = "exported-parameters.json";
                }

                if (export_path->empty()) {
                    throw std::invalid_argument("Export file name cannot be empty");
                }
            } else {
                cli.push_back(token);
            }
        }

        if (parameters_path) {
            if (cli.size() != 1) {
                throw std::invalid_argument(
                    "--parameters cannot be combined with CLI configuration arguments"
                );
            }

            cli = jsonArguments(*parameters_path);
        }

        std::vector<char*> parsed_argv;
        for (auto& arg : cli) {
            parsed_argv.push_back(arg.data());
        }
        program.parse_args(static_cast<int>(parsed_argv.size()), parsed_argv.data());

        if (!visualizer_available && program.get<bool>("--visualize")) {
            throw std::runtime_error(
                "Visualization support is disabled. Reconfigure with "
                "-DMAPF_BUILD_VISUALIZER=ON to use --visualize."
            );
        }

        Arguments result{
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
        validateArguments(result);
        if (export_path) {
            if (std::filesystem::weakly_canonical(*export_path) ==
                std::filesystem::weakly_canonical(result.output_file)) {
                throw std::invalid_argument(
                    "Parameters export and agent output must use different files");
            }
            exportArguments(result, *export_path);
        }
        return result;
    } catch (const std::exception& err) {
        std::cerr << err.what() << std::endl;
        std::cerr << program;
        return std::nullopt;
    }
}

} // namespace io
