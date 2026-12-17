#include "io/ArgumentsJson.h"

#include <nlohmann/json.hpp>

#include <fstream>
#include <stdexcept>

namespace io::detail {

using json = nlohmann::json;

void exportArguments(const Arguments& args, const std::string& path) {
    const json config = {
        {"map", args.map_file}, {"scenario", args.scenario_file},
        {"algorithm", args.algorithm}, {"fitness", args.fitness}, {"distance", args.distance},
        {"heatmap", args.heatmap}, {"agents-corridor-decision", args.agents_corridor_decision},
        {"replan-stagnation-steps", args.replan_stagnation_steps},
        {"replan-all-agents", args.replan_all_agents},
        {"full-mapf-enabled", args.full_mapf_enabled},
        {"full-mapf-region", args.full_mapf_region},
        {"full-mapf-scheduling", args.full_mapf_scheduling},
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

} // namespace io::detail
