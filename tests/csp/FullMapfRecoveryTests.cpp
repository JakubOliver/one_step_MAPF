#include "support/CSPTestSupport.h"
#include "support/RecoveryTestMap.h"

TEST(FullMapfRecoveryTest, SolvesOpposingAgentsAndRejectsTooShortHorizon) {
    const auto map = recoveryCycleMap();
    std::vector<Agent> agents = {Agent({2, 1}, {3, 1}), Agent({3, 1}, {2, 1})};
    for (auto& agent : agents) {
        for (int i = 0; i < 12; ++i) {
            agent.updateStagnation(5);
        }
    }

    EXPECT_FALSE(FullMapfRecovery::solve(map, agents, {}, false, [] {
            return false;
        }, 1));
    const auto plan = FullMapfRecovery::solve(map, agents, {}, false, [] {
            return false;
        }, 12);
    ASSERT_TRUE(plan);
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1}
    };
    const std::vector<AgentPath> paths = {
        AgentPath(plan->at(agents[0].id)), AgentPath(plan->at(agents[1].id))
    };
    EXPECT_TRUE(Validator::validate(map, scenarios, paths).first);
}

TEST(FullMapfRecoveryTest, GrowingRegionUsesPathDistanceAndCallCount) {
    std::map<AgentCord, bool> cells;
    for (std::size_t x = 0; x < 15; ++x) {
        cells.emplace(AgentCord(x, 0), false);
    }

    const Map map{.type = "test", .height = 1, .width = 15, .map = cells};

    const auto first = FullMapfRecovery::selectRegion(
        map, {0, 0}, FullMapfRecovery::RegionStrategy::GrowingRadius, 1
    );
    const auto second = FullMapfRecovery::selectRegion(
        map, {0, 0}, FullMapfRecovery::RegionStrategy::GrowingRadius, 2
    );
    ASSERT_TRUE(first);
    ASSERT_TRUE(second);
    EXPECT_EQ(first->size(), 6);
    EXPECT_TRUE(first->contains({5, 0}));
    EXPECT_FALSE(first->contains({6, 0}));
    EXPECT_EQ(second->size(), 11);
    EXPECT_TRUE(second->contains({10, 0}));
    EXPECT_FALSE(second->contains({11, 0}));
    EXPECT_FALSE(FullMapfRecovery::selectRegion(
        map, {0, 0}, FullMapfRecovery::RegionStrategy::GrowingRadius, 0
    ));

    cells.at({3, 0}) = true;
    const Map blocked{.type = "test", .height = 1, .width = 15, .map = cells};
    const auto region = FullMapfRecovery::selectRegion(
        blocked, {0, 0}, FullMapfRecovery::RegionStrategy::GrowingRadius, 2
    );
    ASSERT_TRUE(region);
    EXPECT_EQ(region->size(), 3);
    EXPECT_FALSE(region->contains({4, 0}));
}

TEST(FullMapfRecoveryTest, DISABLED_DynamicHorizonAccommodatesLongGoals) {
    std::map<AgentCord, bool> cells;
    for (std::size_t x = 0; x < 36; ++x) {
        cells.emplace(AgentCord(x, 0), false);
    }

    const Map map{.type = "test", .height = 1, .width = 36, .map = cells};
    const std::vector<Agent> agents = {Agent({0, 0}, {35, 0})};
    std::ostringstream output;

    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, std::nullopt,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 7, &output
    );

    ASSERT_TRUE(plan);
    EXPECT_NE(output.str().find("horizon 70, longest individual distance 35"), std::string::npos);
    EXPECT_EQ(plan->at(agents[0].id).front(), AgentCord(0, 0));
    EXPECT_EQ(plan->at(agents[0].id).back(), AgentCord(35, 0));
    const std::vector<Scenario> scenarios = {{.startX = 0, .startY = 0, .goalX = 35, .goalY = 0}};
    EXPECT_TRUE(Validator::validate(map, scenarios, {AgentPath(plan->at(agents[0].id))}).first);
}

TEST(FullMapfRecoveryTest, DynamicHorizonHasMinimumOfThirtyTwo) {
    const Map map{.type = "test", .height = 1, .width = 3, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}
                  }};
    const std::vector<Agent> agents = {Agent({0, 0}, {2, 0})};
    std::ostringstream output;

    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, std::nullopt,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, &output
    );

    ASSERT_TRUE(plan);
    EXPECT_NE(output.str().find("horizon 32, longest individual distance 2"), std::string::npos);
}

TEST(FullMapfRecoveryTest, CanChooseRecentlyArrivedAgentAtGoal) {
    const auto map = recoveryCycleMap();
    std::vector<Agent> agents = {Agent({2, 1}, {2, 1}), Agent({3, 1}, {1, 1})};
    const std::set<AgentId> candidates{agents[0].id};
    std::mt19937 random(1);
    std::ostringstream output;

    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 12,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, &output, nullptr, &candidates, &random
    );

    ASSERT_TRUE(plan);
    EXPECT_NE(output.str().find("agent " + std::to_string(agents[0].id) + " at (2, 1)"),
        std::string::npos);
    EXPECT_EQ(plan->at(agents[0].id).back(), agents[0].goal);
    EXPECT_EQ(plan->at(agents[1].id).back(), agents[1].goal);
}

TEST(FullMapfRecoveryTest, ShuffledCandidatesAllowLaterAgentToBeSelected) {
    std::map<AgentCord, bool> cells;
    for (std::size_t x = 0; x < 40; ++x) {
        cells.emplace(AgentCord(x, 0), false);
    }

    const Map map{.type = "test", .height = 1, .width = 40, .map = cells};
    const std::vector<Agent> agents = {
        Agent({0, 0}, {6, 0}), Agent({10, 0}, {16, 0}),
        Agent({20, 0}, {26, 0}), Agent({30, 0}, {31, 0})
    };
    unsigned seed = 0;
    for (;; ++seed) {
        std::vector<int> order{0, 1, 2, 3};
        std::mt19937 probe(seed);
        std::shuffle(order.begin(), order.end(), probe);
        if (order.back() == 3) {
            break;
        }
    }

    std::mt19937 random(seed);
    std::ostringstream output;
    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 3,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, &output, nullptr, nullptr, &random
    );
    ASSERT_TRUE(plan);
    EXPECT_TRUE(plan->contains(agents[3].id));
    EXPECT_NE(output.str().find("candidate 4, agent " + std::to_string(agents[3].id)),
        std::string::npos);
}

TEST(FullMapfRecoveryTest, GrowingRegionCanSolveOpposingAgents) {
    const auto map = recoveryCycleMap();
    std::vector<Agent> agents = {Agent({2, 1}, {3, 1}), Agent({3, 1}, {2, 1})};
    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 12,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1
    );
    ASSERT_TRUE(plan);
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1}
    };
    const std::vector<AgentPath> paths = {
        AgentPath(plan->at(agents[0].id)), AgentPath(plan->at(agents[1].id))
    };
    EXPECT_TRUE(Validator::validate(map, scenarios, paths).first);
}

TEST(FullMapfRecoveryTest, GrowingRegionSolvesOpposingAgentsUsingSideBranch) {
    const Map map{.type = "test", .height = 3, .width = 5, .map = {
                      {{0, 0}, true}, {{1, 0}, false}, {{2, 0}, true}, {{3, 0}, true},
                      {{4, 0}, true},
                      {{0, 1}, false}, {{1, 1}, false}, {{2, 1}, false}, {{3, 1}, false},
                      {{4, 1}, false},
                      {{0, 2}, true}, {{1, 2}, false}, {{2, 2}, true}, {{3, 2}, true},
                      {{4, 2}, true}
                  }};
    std::vector<Agent> agents = {Agent({2, 1}, {4, 1}), Agent({3, 1}, {0, 1})};
    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 12,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1
    );

    ASSERT_TRUE(plan);
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 4, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 0, .goalY = 1}
    };
    const std::vector<AgentPath> paths = {
        AgentPath(plan->at(agents[0].id)), AgentPath(plan->at(agents[1].id))
    };
    EXPECT_TRUE(Validator::validate(map, scenarios, paths).first);
}

TEST(FullMapfRecoveryTest, ReportsGoalOutsideRegionBeforeBuildingModel) {
    std::map<AgentCord, bool> cells;
    for (std::size_t x = 0; x < 10; ++x) {
        cells.emplace(AgentCord(x, 0), false);
    }

    const Map map{.type = "test", .height = 1, .width = 10, .map = cells};
    const std::vector<Agent> agents = {Agent({0, 0}, {9, 0})};
    std::ostringstream output;

    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 32,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, &output
    );

    EXPECT_FALSE(plan);
    EXPECT_NE(output.str().find("6 cells, 1 agents, 1 goals outside region"), std::string::npos);
    EXPECT_NE(output.str().find("skipped because a goal is outside the region"), std::string::npos);
    EXPECT_EQ(output.str().find("building CP-SAT model"), std::string::npos);
}

TEST(FullMapfRecoveryTest, MinimizeMakesProgressWhenGoalIsOutsideRegion) {
    std::map<AgentCord, bool> cells;
    for (std::size_t x = 0; x < 10; ++x) {
        cells.emplace(AgentCord(x, 0), false);
    }

    const Map map{.type = "test", .height = 1, .width = 10, .map = cells};
    const std::vector<Agent> agents = {Agent({0, 0}, {9, 0})};
    auto fitness = Fitness::getFitness("manhattan");
    std::ostringstream output;

    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 3,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, &output, nullptr, nullptr, nullptr,
        FullMapfRecovery::Objective::Minimize, &fitness
    );

    ASSERT_TRUE(plan);
    EXPECT_EQ(plan->at(agents[0].id).back(), AgentCord(3, 0));
    EXPECT_NE(output.str().find("1 goals outside region"), std::string::npos);
    EXPECT_NE(output.str().find("final fitness 12 (starting fitness 18)"), std::string::npos);
    const std::vector<Scenario> scenarios = {{.startX = 0, .startY = 0, .goalX = 9, .goalY = 0}};
    EXPECT_TRUE(Validator::validatePartial(map, scenarios,
        {AgentPath(plan->at(agents[0].id))}).first);
}

TEST(FullMapfRecoveryTest, MinimizeRejectsNoImprovement) {
    const Map map{.type = "test", .height = 1, .width = 3, .map = {
                      {{0, 0}, false}, {{1, 0}, true}, {{2, 0}, false}
                  }};
    const std::vector<Agent> agents = {Agent({0, 0}, {2, 0})};
    const auto fitness = Fitness::getFitness("manhattan");

    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 2,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, nullptr, nullptr, nullptr, nullptr,
        FullMapfRecovery::Objective::Minimize, &fitness
    );

    EXPECT_FALSE(plan);
}

TEST(FullMapfRecoveryTest, MinimizeUsesSuppliedFitnessAndProtectsAgentsAtGoal) {
    const Map map{.type = "test", .height = 2, .width = 3, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false},
                      {{0, 1}, false}, {{1, 1}, false}, {{2, 1}, false}
                  }};
    const std::vector<Agent> agents = {Agent({0, 0}, {2, 0}), Agent({1, 0}, {1, 0})};
    const auto fitness = Fitness::getFitness("manhattan");
    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 4,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, nullptr, nullptr, nullptr, nullptr,
        FullMapfRecovery::Objective::Minimize, &fitness
    );

    ASSERT_TRUE(plan);
    const std::vector<Scenario> scenarios = {
        {.startX = 0, .startY = 0, .goalX = 2, .goalY = 0},
        {.startX = 1, .startY = 0, .goalX = 1, .goalY = 0}
    };
    const std::vector<AgentPath> paths = {
        AgentPath(plan->at(agents[0].id)), AgentPath(plan->at(agents[1].id))
    };
    EXPECT_TRUE(Validator::validatePartial(map, scenarios, paths).first);
    EXPECT_EQ(plan->at(agents[0].id).back(), agents[0].goal);
    EXPECT_EQ(plan->at(agents[1].id).back(), agents[1].goal);
}

TEST(FullMapfRecoveryTest, MinimizeFollowsConfiguredFitness) {
    const Map map{.type = "test", .height = 1, .width = 5, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false},
                      {{4, 0}, false}
                  }};
    const std::vector<Agent> agents = {Agent({2, 0}, {4, 0})};
    const Fitness::FitnessFunction fitness = [](const Map&, const std::vector<Agent>&,
                                                const Agent& agent,
                                                bool) -> int64_t {
        return static_cast<int64_t>(agent.position.first);
    };
    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 1,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, nullptr, nullptr, nullptr, nullptr,
        FullMapfRecovery::Objective::Minimize, &fitness
    );

    ASSERT_TRUE(plan);
    EXPECT_EQ(plan->at(agents[0].id).back(), AgentCord(1, 0));
}

TEST(FullMapfRecoveryTest, MinimizeUsesSixteenStepDefaultHorizon) {
    const Map map{.type = "test", .height = 1, .width = 3, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}
                  }};
    const std::vector<Agent> agents = {Agent({0, 0}, {2, 0})};
    std::ostringstream output;
    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, std::nullopt,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, &output, nullptr, nullptr, nullptr,
        FullMapfRecovery::Objective::Minimize
    );

    ASSERT_TRUE(plan);
    EXPECT_NE(output.str().find("horizon 16, objective minimize"), std::string::npos);
}

TEST(FullMapfRecoveryTest, ReportsSolverStatusForTooShortHorizon) {
    const auto map = recoveryCycleMap();
    std::vector<Agent> agents = {Agent({2, 1}, {3, 1}), Agent({3, 1}, {2, 1})};
    for (int i = 0; i < 12; ++i) {
        agents[0].updateStagnation(5);
    }

    std::ostringstream output;

    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [] {
            return false;
        }, 1,
        FullMapfRecovery::RegionStrategy::TwoCycles, 1, &output
    );

    EXPECT_FALSE(plan);
    EXPECT_NE(output.str().find("CP-SAT status INFEASIBLE"), std::string::npos);
}

TEST(FullMapfRecoveryTest, ReportsInterruptionDuringModelConstruction) {
    const auto map = recoveryCycleMap();
    const std::vector<Agent> agents = {Agent({2, 1}, {3, 1}), Agent({3, 1}, {2, 1})};
    std::ostringstream output;
    bool interrupted = false;
    int checks = 0;

    const auto plan = FullMapfRecovery::solve(
        map, agents, {}, false, [&checks] {
            return ++checks > 2;
        }, 32,
        FullMapfRecovery::RegionStrategy::GrowingRadius, 1, &output, &interrupted
    );

    EXPECT_FALSE(plan);
    EXPECT_TRUE(interrupted);
    EXPECT_NE(output.str().find("building CP-SAT model"), std::string::npos);
    EXPECT_EQ(output.str().find("solving CP-SAT model"), std::string::npos);
}

TEST(FullMapfRecoveryTest, IncludesAndRestoresAgentAtGoal) {
    const auto map = recoveryCycleMap();
    std::vector<Agent> agents = {
        Agent({2, 1}, {3, 1}), Agent({3, 1}, {3, 2}), Agent({1, 1}, {1, 1})
    };
    for (int i = 0; i < 12; ++i) {
        agents[0].updateStagnation(5);
    }

    const auto plan = FullMapfRecovery::solve(map, agents, {}, false, [] {
            return false;
        }, 6);

    ASSERT_TRUE(plan);
    ASSERT_EQ(plan->size(), 3);
    const auto& blocker = plan->at(agents[2].id);
    EXPECT_EQ(blocker.back(), agents[2].goal);
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 3, .goalY = 2},
        {.startX = 1, .startY = 1, .goalX = 1, .goalY = 1}
    };
    const std::vector<AgentPath> paths = {
        AgentPath(plan->at(agents[0].id)), AgentPath(plan->at(agents[1].id)), AgentPath(blocker)
    };
    EXPECT_TRUE(Validator::validate(map, scenarios, paths).first);
}
