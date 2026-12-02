#include "../csp/support/CSPTestSupport.h"

namespace {

std::optional<io::Arguments> parseTestArguments(
    std::vector<std::string> arguments,
    bool visualizer_available = true
) {
    std::vector<char*> argv;
    for (auto& argument : arguments) {
        argv.push_back(argument.data());
    }

    return io::parseArguments(
        static_cast<int>(argv.size()),
        argv.data(),
        visualizer_available
    );
}

} // namespace

TEST(ArgumentsTest, PreservesDefaultsAndExplicitOptions) {
    const auto defaults = parseTestArguments({"MAPF", "map", "scenario"});
    ASSERT_TRUE(defaults.has_value());
    EXPECT_EQ(defaults->algorithm, "PriorityPlanning");
    EXPECT_EQ(defaults->fitness, "manhattan");
    EXPECT_EQ(defaults->distance, "manhattan");
    EXPECT_TRUE(defaults->heatmap.empty());
    EXPECT_TRUE(defaults->agents_corridor_decision.empty());
    EXPECT_EQ(defaults->replan_stagnation_steps, 10);
    EXPECT_FALSE(defaults->replan_all_agents);
    EXPECT_FALSE(defaults->full_mapf_enabled);
    EXPECT_EQ(defaults->full_mapf_region, "two-cycles");
    EXPECT_EQ(defaults->full_mapf_objective, "goal");
    EXPECT_EQ(defaults->full_mapf_horizon, 0);
    EXPECT_EQ(defaults->memory_size, 0);
    EXPECT_EQ(defaults->memory_penalty, 1);
    EXPECT_FALSE(defaults->prevent_immediate_return);
    EXPECT_FALSE(defaults->validate);

    const auto options = parseTestArguments({
        "MAPF", "map", "scenario", "--algorithm", "CSP", "--fitness", "log",
        "--distance", "shortest-path", "--memory-size", "5", "--memory-penalty", "3",
        "--prevent-immediate-return", "--agents-corridor-decision", "edge-outward", "--heatmap",
        "ants",
        "--replan-stagnation-steps", "3", "--replan-all-agents",
        "--full-mapf-enabled", "--full-mapf-region", "growing-radius",
        "--full-mapf-objective", "minimize", "--full-mapf-horizon", "5",
        "--output", "paths.csv", "--validate"
    });
    ASSERT_TRUE(options.has_value());
    EXPECT_EQ(options->map_file, "map");
    EXPECT_EQ(options->scenario_file, "scenario");
    EXPECT_EQ(options->algorithm, "CSP");
    EXPECT_EQ(options->fitness, "log");
    EXPECT_EQ(options->distance, "shortest-path");
    EXPECT_EQ(options->agents_corridor_decision, "edge-outward");
    EXPECT_EQ(options->heatmap, "ants");
    EXPECT_EQ(options->replan_stagnation_steps, 3);
    EXPECT_TRUE(options->replan_all_agents);
    EXPECT_TRUE(options->full_mapf_enabled);
    EXPECT_EQ(options->full_mapf_region, "growing-radius");
    EXPECT_EQ(options->full_mapf_objective, "minimize");
    EXPECT_EQ(options->full_mapf_horizon, 5);
    EXPECT_EQ(options->memory_size, 5);
    EXPECT_EQ(options->memory_penalty, 3);
    EXPECT_TRUE(options->prevent_immediate_return);
    EXPECT_EQ(options->output_file, "paths.csv");
    EXPECT_TRUE(options->validate);
}

TEST(ArgumentsTest, RejectsMissingArgumentsAndUnavailableVisualizer) {
    testing::internal::CaptureStderr();
    const auto missing = parseTestArguments({"MAPF"});
    const auto unavailable = parseTestArguments(
        {"MAPF", "map", "scenario", "--visualize"},
        false
    );
    const auto invalid_heatmap = parseTestArguments({"MAPF", "map", "scenario", "--algorithm",
                                                     "CSP", "--heatmap", "unknown"});
    const auto wrong_algorithm = parseTestArguments({"MAPF", "map", "scenario", "--heatmap",
                                                     "ants"});
    const auto invalid_region = parseTestArguments({
        "MAPF", "map", "scenario", "--algorithm", "CSP", "--full-mapf-region", "invalid"
    });
    const auto invalid_objective = parseTestArguments({
        "MAPF", "map", "scenario", "--algorithm", "CSP", "--full-mapf-objective", "invalid"
    });
    const auto negative_horizon = parseTestArguments({
        "MAPF", "map", "scenario", "--algorithm", "CSP", "--full-mapf-horizon", "-1"
    });
    const auto errors = testing::internal::GetCapturedStderr();

    EXPECT_FALSE(missing.has_value());
    EXPECT_FALSE(unavailable.has_value());
    EXPECT_FALSE(invalid_heatmap.has_value());
    EXPECT_FALSE(wrong_algorithm.has_value());
    EXPECT_FALSE(invalid_region.has_value());
    EXPECT_FALSE(invalid_objective.has_value());
    EXPECT_FALSE(negative_horizon.has_value());
    EXPECT_NE(errors.find("Visualization support is disabled"), std::string::npos);
}

TEST(AlgorithmRunnerTest, RunsCspWithOptionsAndRejectsInvalidConfiguration) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 2,
        .map = {{{0, 0}, false}, {{1, 0}, false}}
    };
    const std::vector<Scenario> scenarios = {{
        .startX = 0, .startY = 0, .goalX = 1, .goalY = 0
    }};
    auto arguments = parseTestArguments({
        "MAPF", "map", "scenario", "--algorithm", "CSP",
        "--memory-size", "2", "--prevent-immediate-return"
    });
    ASSERT_TRUE(arguments.has_value());
    const auto paths = app::runAlgorithm(*arguments, map, scenarios);
    ASSERT_EQ(paths.size(), 1);
    EXPECT_EQ(paths[0].getPathAtTime(1), AgentCord(1, 0));

    arguments->agents_corridor_decision = "edge-outward";
    arguments->heatmap = "ants";
    EXPECT_EQ(app::runAlgorithm(*arguments, map, scenarios)[0].getPathAtTime(1), AgentCord(1, 0));

    arguments->distance = "shortest-path";
    arguments->fitness = "squared";
    EXPECT_EQ(app::runAlgorithm(*arguments, map, scenarios)[0].getPathAtTime(1), AgentCord(1, 0));
    arguments->distance = "unknown";
    EXPECT_THROW(app::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);

    arguments->distance = "manhattan";
    arguments->agents_corridor_decision = "unknown";
    EXPECT_THROW(app::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);

    arguments->agents_corridor_decision.clear();
    arguments->replan_stagnation_steps = 0;
    EXPECT_THROW(app::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);

    arguments->memory_size = -1;
    EXPECT_THROW(app::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);
    arguments->algorithm = "unknown";
    EXPECT_THROW(app::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);
}
