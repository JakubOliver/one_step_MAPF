#include "io/ArgumentsJson.h"

#include <nlohmann/json.hpp>

#include <climits>
#include <cstdint>
#include <fstream>
#include <set>
#include <stdexcept>

namespace io::detail {

namespace {

using json = nlohmann::json;

// JSON names match the corresponding command-line names, without the leading dashes.
const std::vector<std::string> string_options = {
    "algorithm", "fitness", "distance", "heatmap", "agents-corridor-decision",
    "full-mapf-region", "full-mapf-scheduling", "full-mapf-objective", "output"
};
const std::vector<std::string> integer_options = {
    "replan-stagnation-steps", "full-mapf-horizon", "memory-size", "memory-penalty"
};
const std::vector<std::string> boolean_options = {
    "replan-all-agents", "full-mapf-enabled", "prevent-immediate-return", "visualize", "validate"
};

} // namespace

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

} // namespace io::detail
