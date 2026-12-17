#ifndef MAPF_ARGUMENTS_H
#define MAPF_ARGUMENTS_H

#include <optional>
#include <string>

namespace io {

struct Arguments {
    std::string map_file;
    std::string scenario_file;
    std::string algorithm;
    std::string fitness;
    std::string distance;
    std::string heatmap;
    std::string agents_corridor_decision;
    int replan_stagnation_steps;
    bool replan_all_agents;
    bool full_mapf_enabled;
    std::string full_mapf_region;
    std::string full_mapf_scheduling;
    std::string full_mapf_objective;
    int full_mapf_horizon;
    int memory_size;
    int memory_penalty;
    bool prevent_immediate_return;
    bool visualize;
    std::string output_file;
    bool validate;
};

void validateArguments(const Arguments& arguments);

std::optional<Arguments> parseArguments(
    int argc,
    char** argv,
    bool visualizer_available
);

} // namespace io

#endif // MAPF_ARGUMENTS_H
