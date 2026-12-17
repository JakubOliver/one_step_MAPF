#include "support/CSPTestSupport.h"
#include "support/RecoveryTestMap.h"

TEST_F(CSPTest, StagnationPersistsAcrossCompletedIterations) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 2,
        .map = {{{0, 0}, false}, {{1, 0}, false}}
    };
    const std::vector<Scenario> scenarios = {{
        .startX = 0, .startY = 0, .goalX = 1, .goalY = 0
    }};

    std::vector<std::size_t> observed;
    const auto fitness = [&observed](const Map&, const std::vector<Agent>&, const Agent& agent,
                                     bool staying) -> int64_t {
        if (staying) {
            observed.push_back(agent.stagnation());
        }

        return staying ? 0 : 1;
    };

    std::size_t checks = 0;
    std::size_t distance_calls = 0;
    const auto distance = [&distance_calls](const Agent& agent) -> uint64_t {
        ++distance_calls;
        return Fitness::manhattanDistance(agent);
    };

    CSP csp(fitness, [&checks] {
                return checks++ >= 3;
            }, distance);

    csp.resolve(map, scenarios);

    EXPECT_EQ(observed, (std::vector<std::size_t>{0, 1, 2}));
    EXPECT_EQ(distance_calls, 4);
}

TEST(RecoveryDistanceTest, UsesGoalOccupantsOrAllAgentsAndFallsBackWhenBlocked) {
    const Map map{.type = "test", .height = 3, .width = 3, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false},
                      {{0, 1}, false}, {{1, 1}, false}, {{2, 1}, false},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}
                  }};
    Agent moving({0, 1}, {2, 1});
    Agent blocker({1, 1}, {1, 1});
    RecoveryDistance recovery(Fitness::manhattanDistance);

    recovery.recompute(map, {moving, blocker});
    EXPECT_EQ(recovery.distance(moving), 4);
    blocker.goal = {1, 2};
    recovery.recompute(map, {moving, blocker});
    EXPECT_EQ(recovery.distance(moving), 2);
    recovery.recompute(map, {moving, blocker}, true);
    EXPECT_EQ(recovery.distance(moving), 4);

    const Map narrow{.type = "test", .height = 1, .width = 3, .map = {
                         {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}
                     }};
    Agent trapped({0, 0}, {2, 0});
    Agent wall({1, 0}, {1, 0});
    recovery.recompute(narrow, {trapped, wall});
    EXPECT_EQ(recovery.distance(trapped), 2);
}

TEST_F(CSPTest, RecoveryDistanceGuidesAgentAroundOccupiedGoal) {
    const Map map{.type = "test", .height = 3, .width = 3, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false},
                      {{0, 1}, false}, {{1, 1}, false}, {{2, 1}, false},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}
                  }};
    Agent moving({0, 1}, {2, 1});
    Agent blocker({1, 1}, {1, 1});
    auto recovery = std::make_shared<RecoveryDistance>(Fitness::manhattanDistance);
    recovery->recompute(map, {moving, blocker});
    const Fitness::DistanceFunction distance = [recovery](const Agent& agent) {
        return recovery->distance(agent);
    };
    CSP csp(Fitness::getFitness("manhattan", distance), [] {
                return false;
            });

    const auto moved = processGroup(csp, {moving}, map);

    ASSERT_EQ(moved.size(), 1);
    EXPECT_TRUE(moved[0].position == AgentCord(0, 0) || moved[0].position == AgentCord(0, 2));
}

TEST(CSPRecoveryTest, RecomputesAfterConfiguredNumberOfUnproductiveSteps) {
    const Map map{.type = "test", .height = 3, .width = 3, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false},
                      {{0, 1}, false}, {{1, 1}, false}, {{2, 1}, false},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}
                  }};
    const std::vector<Scenario> scenarios = {
        {.startX = 0, .startY = 1, .goalX = 2, .goalY = 1},
        {.startX = 1, .startY = 1, .goalX = 1, .goalY = 1}
    };
    std::optional<Agent> observed;
    const auto fitness = [&observed](const Map&, const std::vector<Agent>&, const Agent& agent,
                                     bool staying) -> int64_t {
        if (agent.goal == AgentCord(2, 1) && staying) {
            observed.emplace(agent);
        }

        return staying ? 0 : 100;
    };
    int checks = 0;
    CSP csp(fitness, [&checks] {
                return ++checks > 2;
            });
    auto recovery = std::make_shared<RecoveryDistance>(Fitness::manhattanDistance);
    csp.setRecoveryDistance(recovery, 2);

    testing::internal::CaptureStdout();
    csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    ASSERT_TRUE(observed);
    EXPECT_EQ(recovery->distance(*observed), 4);
    EXPECT_NE(output.find("CSP iteration 2: recalculating shortest paths"), std::string::npos);
    EXPECT_NE(output.find("1/1 active agents have a reachable path"), std::string::npos);
    EXPECT_THROW(csp.setRecoveryDistance(recovery, 0), std::invalid_argument);
}

TEST(CSPRecoveryTest, ReturningToPreviousGoalCountDoesNotResetStagnation) {
    const Map map{.type = "test", .height = 2, .width = 3, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false},
                      {{0, 1}, false}, {{1, 1}, false}, {{2, 1}, false}
                  }};
    const std::vector<Scenario> scenarios = {
        {.startX = 0, .startY = 0, .goalX = 0, .goalY = 0},
        {.startX = 1, .startY = 0, .goalX = 2, .goalY = 0}
    };
    int checks = 0;
    const auto fitness = [&checks](const Map&, const std::vector<Agent>&, const Agent& agent,
                                   bool staying) -> int64_t {
        if (agent.goal == AgentCord(0, 0)) {
            const AgentCord desired = checks == 1 ? AgentCord(0, 1) : AgentCord(0, 0);
            return agent.position == desired ? 0 : 100;
        }

        return staying ? 0 : 100;
    };
    CSP csp(fitness, [&checks] {
                return ++checks > 2;
            });
    auto recovery = std::make_shared<RecoveryDistance>(Fitness::manhattanDistance);
    csp.setRecoveryDistance(recovery, 2);

    testing::internal::CaptureStdout();
    csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("CSP iteration 1: 0/2 agents at goal"), std::string::npos);
    EXPECT_NE(output.find("CSP iteration 2: 1/2 agents at goal"), std::string::npos);
    EXPECT_NE(output.find("CSP iteration 2: recalculating shortest paths"), std::string::npos);
}

TEST(RecoveryProgressTest, CountsStepsSinceLastMaximumAcrossRecovery) {
    RecoveryProgress progress(2);
    progress.observe(3);
    for (int i = 0; i < 9; ++i) {
        progress.observe(2);
    }

    EXPECT_FALSE(progress.due(10));
    progress.observe(3);
    EXPECT_TRUE(progress.due(10));
    progress.observe(4);
    EXPECT_FALSE(progress.due(10));
    for (int i = 0; i < 10; ++i) {
        progress.observe(4);
    }

    EXPECT_TRUE(progress.due(10));
    progress.resetStagnation();
    EXPECT_FALSE(progress.due(10));
}

TEST(RecoveryProgressTest, RequiresTenConsecutiveCompletedStepsAtGoal) {
    RecoveryProgress progress(0);
    constexpr AgentId id = 42;
    for (int i = 0; i < 9; ++i) {
        progress.updateGoalStreak(id, true);
    }

    EXPECT_FALSE(progress.stableAtGoal(id));
    progress.updateGoalStreak(id, true);
    EXPECT_TRUE(progress.stableAtGoal(id));
    progress.updateGoalStreak(id, false);
    progress.updateGoalStreak(id, true);
    EXPECT_FALSE(progress.stableAtGoal(id));
}

TEST(CSPRecoveryTest, RunsFullMapfAfterThreeFailedRecalculations) {
    const auto map = recoveryCycleMap();
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1},
        {.startX = 0, .startY = 2, .goalX = 0, .goalY = 2}
    };
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent&,
                            bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    int checks = 0;
    CSP csp(fitness, [&checks] {
                return ++checks > 100;
            });
    auto recovery = std::make_shared<RecoveryDistance>(Fitness::manhattanDistance);
    csp.setRecoveryDistance(recovery, 4, true);
    csp.setFullMapfEnabled(true);

    testing::internal::CaptureStdout();
    const auto paths = csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("CSP iteration 12: attempting local full MAPF recovery"),
        std::string::npos);
    EXPECT_NE(output.find("Local full MAPF recovery: 2 agents"), std::string::npos);
    EXPECT_TRUE(Validator::validate(map, scenarios, paths).first);
    for (const auto& pos : paths[2].getPath()) {
        EXPECT_EQ(pos, AgentCord(0, 2));
    }
}

TEST(CSPRecoveryTest, InterruptionDuringPlanKeepsCompletedRecoveryStep) {
    const auto map = recoveryCycleMap();
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1},
        {.startX = 0, .startY = 2, .goalX = 0, .goalY = 2}
    };
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent&,
                            bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    std::ostringstream output;
    CSP csp(fitness, [&output] {
        return output.str().find("agents at goal (local recovery)") != std::string::npos;
    });
    csp.setRecoveryDistance(std::make_shared<RecoveryDistance>(Fitness::manhattanDistance), 4, true);
    csp.setFullMapfEnabled(true);

    std::vector<AgentPath> paths;
    {
        struct RestoreOutput {
            std::streambuf* previous;
            ~RestoreOutput() { std::cout.rdbuf(previous); }
        } restore{std::cout.rdbuf(output.rdbuf())};

        paths = csp.resolve(map, scenarios);
    }

    ASSERT_EQ(paths.size(), scenarios.size());
    ASSERT_NE(output.str().find("agents at goal (local recovery)"), std::string::npos);
    EXPECT_EQ(paths[0].getLength(), 14);
    EXPECT_EQ(paths[1].getLength(), 14);
    EXPECT_EQ(paths[2].getLength(), 14);
    EXPECT_TRUE(Validator::validatePartial(map, scenarios, paths).first);
    EXPECT_FALSE(Validator::validate(map, scenarios, paths).first);
}

TEST(CSPRecoveryTest, GreedyInterruptionKeepsCompletedRecoveryStep) {
    const auto map = recoveryCycleMap();
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1},
        {.startX = 0, .startY = 2, .goalX = 0, .goalY = 2}
    };
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent&,
                            bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    std::ostringstream output;
    CSP csp(fitness, [&output] {
        return output.str().find("agents at goal (local recovery)") != std::string::npos;
    });
    csp.setRecoveryDistance(std::make_shared<RecoveryDistance>(Fitness::manhattanDistance), 4, true);
    csp.setFullMapfEnabled(true);
    csp.setFullMapfGreedyScheduling(true);

    std::vector<AgentPath> paths;
    {
        struct RestoreOutput {
            std::streambuf* previous;
            ~RestoreOutput() { std::cout.rdbuf(previous); }
        } restore{std::cout.rdbuf(output.rdbuf())};

        paths = csp.resolve(map, scenarios);
    }

    ASSERT_EQ(paths.size(), scenarios.size());
    ASSERT_NE(output.str().find("agents at goal (local recovery)"), std::string::npos);
    EXPECT_EQ(paths[0].getLength(), 14);
    EXPECT_EQ(paths[1].getLength(), 14);
    EXPECT_EQ(paths[2].getLength(), 14);
    EXPECT_TRUE(Validator::validatePartial(map, scenarios, paths).first);
    EXPECT_FALSE(Validator::validate(map, scenarios, paths).first);
}

TEST(CSPRecoveryTest, MinimizeExecutesProgressWithGoalOutsideRegion) {
    std::map<AgentCord, bool> cells;
    for (std::size_t x = 0; x < 10; ++x) {
        cells.emplace(AgentCord(x, 0), false);
        cells.emplace(AgentCord(x, 1), x != 1);
    }

    const Map map{.type = "test", .height = 2, .width = 10, .map = cells};
    const std::vector<Scenario> scenarios = {
        {.startX = 0, .startY = 0, .goalX = 9, .goalY = 0},
        {.startX = 1, .startY = 0, .goalX = 1, .goalY = 0}
    };
    const auto waiting_fitness = [](const Map&, const std::vector<Agent>&, const Agent&,
                                    bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    int checks = 0;
    CSP csp(waiting_fitness, [&checks] {
                return ++checks > 50;
            });
    csp.setRecoveryDistance(std::make_shared<RecoveryDistance>(Fitness::manhattanDistance), 1,
        true);
    csp.setFullMapfEnabled(true);
    csp.setFullMapfRegion(FullMapfRecovery::RegionStrategy::GrowingRadius);
    csp.setFullMapfObjective(FullMapfRecovery::Objective::Minimize);
    csp.setFullMapfFitness(Fitness::getFitness("manhattan"));
    csp.setFullMapfHorizon(4);

    testing::internal::CaptureStdout();
    const auto paths = csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("objective minimize"), std::string::npos);
    EXPECT_NE(output.find("final fitness"), std::string::npos);
    ASSERT_EQ(paths.size(), 2);
    EXPECT_GT(paths[0].getPath().back().first, 0);
    EXPECT_TRUE(Validator::validatePartial(map, scenarios, paths).first);
}

TEST(CSPRecoveryTest, SolvesMultipleIndependentGroupsWithinOneRadius) {
    const auto first = recoveryCycleMap();
    std::map<AgentCord, bool> cells;
    for (std::size_t y = 0; y < 5; ++y) {
        for (std::size_t x = 0; x < 13; ++x) {
            cells.emplace(AgentCord(x, y), true);
        }
    }

    for (const auto& [position, blocked] : first.map) {
        cells.at(position) = blocked;
        cells.at({position.first + 8, position.second}) = blocked;
    }

    const Map map{.type = "test", .height = 5, .width = 13, .map = cells};
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1},
        {.startX = 10, .startY = 1, .goalX = 11, .goalY = 1},
        {.startX = 11, .startY = 1, .goalX = 10, .goalY = 1}
    };
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent&,
                            bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    int checks = 0;
    CSP csp(fitness, [&checks] {
                return ++checks > 500;
            });
    csp.setRecoveryDistance(std::make_shared<RecoveryDistance>(Fitness::manhattanDistance), 4,
        true);
    csp.setFullMapfEnabled(true);
    csp.setFullMapfRegion(FullMapfRecovery::RegionStrategy::GrowingRadius);

    testing::internal::CaptureStdout();
    const auto paths = csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    const auto first_plan = output.find("Local full MAPF recovery: 2 agents");
    ASSERT_NE(first_plan, std::string::npos);
    EXPECT_NE(output.find("Local full MAPF recovery: 2 agents", first_plan + 1), std::string::npos);
    EXPECT_EQ(output.find("call 2, region: growing-radius"), std::string::npos);
    EXPECT_TRUE(Validator::validate(map, scenarios, paths).first);
}

TEST(CSPRecoveryTest, GreedyExecutesIndependentGroupsTogether) {
    const auto first = recoveryCycleMap();
    std::map<AgentCord, bool> cells;
    for (std::size_t y = 0; y < 5; ++y) {
        for (std::size_t x = 0; x < 13; ++x) {
            cells.emplace(AgentCord(x, y), true);
        }
    }

    for (const auto& [position, blocked] : first.map) {
        cells.at(position) = blocked;
        cells.at({position.first + 8, position.second}) = blocked;
    }

    const Map map{.type = "test", .height = 5, .width = 13, .map = cells};
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1},
        {.startX = 10, .startY = 1, .goalX = 11, .goalY = 1},
        {.startX = 11, .startY = 1, .goalX = 10, .goalY = 1}
    };
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent&,
                            bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    int checks = 0;
    CSP csp(fitness, [&checks] {
                return ++checks > 500;
            });
    csp.setRecoveryDistance(std::make_shared<RecoveryDistance>(Fitness::manhattanDistance), 4,
        true);
    csp.setFullMapfEnabled(true);
    csp.setFullMapfGreedyScheduling(true);
    csp.setFullMapfRegion(FullMapfRecovery::RegionStrategy::GrowingRadius);

    testing::internal::CaptureStdout();
    const auto paths = csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("Local full MAPF recovery: 4 agents"), std::string::npos);
    EXPECT_EQ(output.find("Local full MAPF recovery: 2 agents"), std::string::npos);
    ASSERT_EQ(paths.size(), 4);
    EXPECT_EQ(paths[0].getLength(), paths[2].getLength());
    const auto& first_path = paths[0].getPath();
    const auto& second = paths[1].getPath();
    const auto& third = paths[2].getPath();
    const auto& fourth = paths[3].getPath();
    bool simultaneous = false;
    for (std::size_t step = 1; step < first_path.size(); ++step) {
        const bool first_group_moves = first_path[step] != first_path[step - 1] ||
            second[step] != second[step - 1];
        const bool second_group_moves = third[step] != third[step - 1] ||
            fourth[step] != fourth[step - 1];
        simultaneous = simultaneous || (first_group_moves && second_group_moves);
    }

    EXPECT_TRUE(simultaneous);
    EXPECT_TRUE(Validator::validate(map, scenarios, paths).first);
}

TEST(CSPRecoveryTest, FullMapfStaysDisabledUnlessEnabled) {
    const auto map = recoveryCycleMap();
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1}
    };
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent&,
                            bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    int checks = 0;
    CSP csp(fitness, [&checks] {
                return ++checks > 12;
            });
    csp.setRecoveryDistance(std::make_shared<RecoveryDistance>(Fitness::manhattanDistance), 4,
        true);

    testing::internal::CaptureStdout();
    const auto paths = csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    EXPECT_EQ(output.find("attempting local full MAPF"), std::string::npos);
    EXPECT_NE(output.find("CSP iteration 12: shortest-path recalculation finished; 0/2"),
        std::string::npos);
    EXPECT_TRUE(Validator::validatePartial(map, scenarios, paths).first);
}

TEST(CSPRecoveryTest, GrowingRegionCallCountIncreasesAndResetsForEachRun) {
    std::map<AgentCord, bool> cells;
    for (std::size_t x = 0; x < 30; ++x) {
        cells.emplace(AgentCord(x, 0), false);
    }

    const Map map{.type = "test", .height = 1, .width = 30, .map = cells};
    const std::vector<Scenario> scenarios = {
        {.startX = 0, .startY = 0, .goalX = 29, .goalY = 0},
        {.startX = 1, .startY = 0, .goalX = 1, .goalY = 0}
    };
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent&,
                            bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    int checks = 0;
    CSP csp(fitness, [&checks] {
                return ++checks > 24;
            });
    csp.setRecoveryDistance(std::make_shared<RecoveryDistance>(Fitness::manhattanDistance), 1);
    csp.setFullMapfEnabled(true);
    csp.setFullMapfRegion(FullMapfRecovery::RegionStrategy::GrowingRadius);

    testing::internal::CaptureStdout();
    csp.resolve(map, scenarios);
    const auto first_run = testing::internal::GetCapturedStdout();

    EXPECT_NE(first_run.find("call 1, region: growing-radius"), std::string::npos);
    EXPECT_NE(first_run.find("call 2, region: growing-radius"), std::string::npos);

    checks = 0;
    testing::internal::CaptureStdout();
    csp.resolve(map, scenarios);
    const auto second_run = testing::internal::GetCapturedStdout();
    EXPECT_NE(second_run.find("call 1, region: growing-radius"), std::string::npos);
}
