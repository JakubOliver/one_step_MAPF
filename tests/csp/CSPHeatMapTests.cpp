#include "support/CSPTestSupport.h"

TEST(AntHeatMapTest, EvaporatesCapsAndSkipsAgentsAtGoal) {
    AntHeatMap heatmap;
    const Agent moving({0, 0}, {1, 0});
    const Agent at_goal({1, 0}, {1, 0});
    heatmap.add(at_goal);
    EXPECT_EQ(heatmap.cost({1, 0}), 0);
    heatmap.add(moving);
    EXPECT_EQ(heatmap.cost({0, 0}), 2);
    heatmap.evaporate();
    EXPECT_EQ(heatmap.cost({0, 0}), 1);
    heatmap.evaporate();
    EXPECT_EQ(heatmap.cost({0, 0}), 0);
    for (int i = 0; i < 30; ++i) {
        heatmap.add(moving);
    }

    EXPECT_EQ(heatmap.cost({0, 0}), AntHeatMap::maximum);
}

TEST_F(CSPTest, PheromoneChangesCandidateChoice) {
    const Map map{
        .type = "test", .height = 2, .width = 2,
        .map = {{{0, 0}, false}, {{1, 0}, false}, {{0, 1}, false}, {{1, 1}, false}}
    };
    CSP csp;
    const std::vector<Agent> agents = {{{0, 0}, {1, 1}}};
    const auto initial = processGroup(csp, agents, map);
    const auto preferred = initial[0].position;
    ASSERT_NE(preferred, AgentCord(0, 0));
    addPheromone(csp, Agent(preferred, {0, 0}));
    const auto changed = processGroup(csp, agents, map);
    EXPECT_NE(changed[0].position, preferred);
    EXPECT_NE(changed[0].position, AgentCord(0, 0));
}

TEST_F(CSPTest, UpdatesPheromonesAfterCompletedStepsAndResetsBetweenRuns) {
    const Map map{
        .type = "test", .height = 1, .width = 4,
        .map = {{{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false}}
    };
    const std::vector<Scenario> scenarios = {{
        .startX = 0, .startY = 0, .goalX = 3, .goalY = 0
    }};
    int checks = 0;
    CSP csp(CSP::getFitness("manhattan"), [&checks] {
                return ++checks > 1;
            }, Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority, true);

    const auto paths = csp.resolve(map, scenarios);
    EXPECT_EQ(paths[0].getPathAtTime(1), AgentCord(1, 0));
    EXPECT_EQ(pheromoneAt(csp, {1, 0}), 2);

    checks = 1;
    csp.resolve(map, scenarios);
    EXPECT_EQ(pheromoneAt(csp, {1, 0}), 0);
}
