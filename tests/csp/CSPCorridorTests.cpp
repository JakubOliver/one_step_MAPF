#include "support/CSPTestSupport.h"

TEST_F(CSPTest, CorridorDecisionIsDisabledByDefault) {
    const Map map{.type = "test", .height = 1, .width = 7, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false},
                      {{4, 0}, false}, {{5, 0}, false}, {{6, 0}, false}
                  }};
    std::vector<Agent> agents = {Agent({2, 0}, {0, 0}), Agent({3, 0}, {6, 0})};
    for (auto& agent : agents) {
        for (int i = 0; i < 12; ++i) {
            agent.updateStagnation(5);
        }
    }

    agents[0].corridor_direction = CorridorDirection::Right;
    CSP csp;

    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 2);
    EXPECT_EQ(moved[0].position, AgentCord(1, 0));
    EXPECT_EQ(moved[1].position, AgentCord(4, 0));
    EXPECT_FALSE(moved[0].corridor_direction);
    EXPECT_FALSE(moved[1].corridor_direction);
}

TEST_F(CSPTest, StagnantCorridorGroupVotesAndKeepsDirection) {
    const Map map{.type = "test", .height = 1, .width = 7, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false},
                      {{4, 0}, false}, {{5, 0}, false}, {{6, 0}, false}
                  }};
    std::vector<Agent> agents = {Agent({2, 0}, {0, 0}), Agent({3, 0}, {6, 0})};
    for (auto& agent : agents) {
        for (int i = 0; i < 12; ++i) {
            agent.updateStagnation(5);
        }
    }

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    auto moved = processGroup(csp, agents, map);
    ASSERT_EQ(moved.size(), 2);
    EXPECT_EQ(moved[0].position, AgentCord(3, 0));
    EXPECT_EQ(moved[1].position, AgentCord(4, 0));
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Right);

    // Change both votes; the existing decision must survive the next step.
    moved[0].goal = {0, 0};
    moved[1].goal = {0, 0};
    auto next = processGroup(csp, moved, map);
    ASSERT_EQ(next.size(), 2);
    EXPECT_EQ(next[0].position, AgentCord(4, 0));
    EXPECT_EQ(next[1].position, AgentCord(5, 0));
}

TEST_F(CSPTest, CorridorDirectionTakesPriorityOverHeatmapPenalty) {
    const Map map{.type = "test", .height = 1, .width = 6, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false},
                      {{3, 0}, false}, {{4, 0}, false}, {{5, 0}, false}
                  }};
    std::vector<Agent> agents = {Agent({1, 0}, {0, 0}), Agent({2, 0}, {5, 0})};
    agents[0].corridor_direction = CorridorDirection::Right;
    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    for (int i = 0; i < 10; ++i) {
        addPheromone(csp, Agent({3, 0}, {5, 0}));
    }

    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 2);
    EXPECT_EQ(moved[0].position, AgentCord(2, 0));
    EXPECT_EQ(moved[1].position, AgentCord(3, 0));
}

TEST_F(CSPTest, CorridorEdgeOutwardRequiresAnOutwardEndAndBreaksTies) {
    const Map map{.type = "test", .height = 1, .width = 7, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false},
                      {{4, 0}, false}, {{5, 0}, false}, {{6, 0}, false}
                  }};
    std::vector<Agent> agents = {
        Agent({2, 0}, {3, 0}), Agent({3, 0}, {0, 0}), Agent({4, 0}, {0, 0})
    };
    for (auto& agent : agents) {
        for (int i = 0; i < 12; ++i) {
            agent.updateStagnation(5);
        }
    }

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::EdgeOutward);

    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 3);
    for (const auto& agent : moved) {
        EXPECT_FALSE(agent.corridor_direction);
    }

    agents[0].goal = {0, 0};
    const auto outward = processGroup(csp, agents, map);
    ASSERT_EQ(outward.size(), 3);
    EXPECT_EQ(outward[0].corridor_direction, CorridorDirection::Left);

    agents[2].goal = {6, 0};
    const auto tied = processGroup(csp, agents, map);
    ASSERT_EQ(tied.size(), 3);
    EXPECT_EQ(tied[0].corridor_direction, CorridorDirection::Right);
}

TEST_F(CSPTest, CorridorEdgeOutwardCanOverrideMajority) {
    const Map map{.type = "test", .height = 1, .width = 9, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false},
                      {{3, 0}, false}, {{4, 0}, false}, {{5, 0}, false},
                      {{6, 0}, false}, {{7, 0}, false}, {{8, 0}, false}
                  }};
    std::vector<Agent> agents = {
        Agent({1, 0}, {8, 0}), Agent({2, 0}, {0, 0}), Agent({3, 0}, {0, 0}),
        Agent({4, 0}, {0, 0}), Agent({5, 0}, {8, 0})
    };
    for (auto& agent : agents) {
        for (int i = 0; i < 12; ++i) {
            agent.updateStagnation(10);
        }
    }

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::EdgeOutward);

    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 5);
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Right);
}

TEST_F(CSPTest, CorridorEdgeOutwardUsesVerticalEnds) {
    const Map map{.type = "test", .height = 6, .width = 1, .map = {
                      {{0, 0}, false}, {{0, 1}, false}, {{0, 2}, false},
                      {{0, 3}, false}, {{0, 4}, false}, {{0, 5}, false}
                  }};
    std::vector<Agent> agents = {Agent({0, 2}, {0, 3}), Agent({0, 3}, {0, 5})};
    for (auto& agent : agents) {
        for (int i = 0; i < 12; ++i) {
            agent.updateStagnation(5);
        }
    }

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::EdgeOutward);

    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 2);
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Down);
}

TEST_F(CSPTest, VerticalCorridorUsesUpOnTieAndRejectsSwaps) {
    const Map map{.type = "test", .height = 6, .width = 1, .map = {
                      {{0, 0}, false}, {{0, 1}, false}, {{0, 2}, false},
                      {{0, 3}, false}, {{0, 4}, false}, {{0, 5}, false}
                  }};
    std::vector<Agent> agents = {Agent({0, 2}, {0, 0}), Agent({0, 3}, {0, 5})};
    for (auto& agent : agents) {
        for (int i = 0; i < 12; ++i) {
            agent.updateStagnation(5);
        }
    }

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    auto moved = processGroup(csp, agents, map);
    ASSERT_EQ(moved.size(), 2);
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Up);
    EXPECT_EQ(moved[0].position, AgentCord(0, 1));
    EXPECT_EQ(moved[1].position, AgentCord(0, 2));
}

TEST_F(CSPTest, CorridorDecisionClearsOutsideCorridor) {
    const Map map{.type = "test", .height = 3, .width = 3, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false},
                      {{0, 1}, false}, {{1, 1}, false}, {{2, 1}, false},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}
                  }};
    Agent agent({1, 1}, {0, 1});
    agent.corridor_direction = CorridorDirection::Right;
    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    auto moved = processGroup(csp, {agent}, map);
    ASSERT_EQ(moved.size(), 1);
    EXPECT_FALSE(moved[0].corridor_direction);
    EXPECT_EQ(moved[0].position, AgentCord(0, 1));
}

TEST_F(CSPTest, CorridorDecisionPersistsWhenOnlyPartOfGroupIsInCorridor) {
    const Map map{.type = "test", .height = 3, .width = 4, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false},
                      {{0, 1}, true}, {{1, 1}, true}, {{2, 1}, false}, {{3, 1}, false},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}, {{3, 2}, false}
                  }};
    std::vector<Agent> agents = {Agent({1, 0}, {0, 0}), Agent({2, 1}, {3, 1})};
    agents[0].corridor_direction = CorridorDirection::Right;

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 2);
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Right);
    EXPECT_FALSE(moved[1].corridor_direction);
}

TEST_F(CSPTest, CorridorPrefersGoalDirectedSidewaysEscape) {
    const Map map{.type = "test", .height = 3, .width = 4, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false},
                      {{0, 1}, true}, {{1, 1}, true}, {{2, 1}, false}, {{3, 1}, false},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}, {{3, 2}, false}
                  }};
    std::vector<Agent> agents = {Agent({1, 0}, {0, 0}), Agent({2, 1}, {2, 2})};
    agents[0].corridor_direction = CorridorDirection::Right;

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 2);
    EXPECT_EQ(moved[1].position, AgentCord(2, 2));
}

TEST_F(CSPTest, CorridorDecisionPersistsRegardlessOfSurroundingGroupSize) {
    const Map map{.type = "test", .height = 3, .width = 4, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false},
                      {{0, 1}, true}, {{1, 1}, true}, {{2, 1}, false}, {{3, 1}, false},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}, {{3, 2}, false}
                  }};
    std::vector<Agent> agents = {
        Agent({1, 0}, {0, 0}), Agent({2, 1}, {3, 1}), Agent({2, 2}, {3, 2})
    };
    agents[0].corridor_direction = CorridorDirection::Right;

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 3);
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Right);
    EXPECT_FALSE(moved[1].corridor_direction);
    EXPECT_FALSE(moved[2].corridor_direction);
}

TEST_F(CSPTest, CorridorLineDoesNotMoveUnrelatedAgentAtGoal) {
    const Map map{.type = "test", .height = 3, .width = 6, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false},
                      {{4, 0}, false}, {{5, 0}, false},
                      {{0, 1}, true}, {{1, 1}, true}, {{2, 1}, true}, {{3, 1}, false},
                      {{4, 1}, false}, {{5, 1}, false},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}, {{3, 2}, false},
                      {{4, 2}, false}, {{5, 2}, false}
                  }};
    std::vector<Agent> agents = {
        Agent({1, 0}, {0, 0}), Agent({2, 0}, {5, 0}), Agent({3, 1}, {3, 1})
    };
    for (std::size_t i = 0; i < 2; ++i) {
        for (int step = 0; step < 12; ++step) {
            agents[i].updateStagnation(5);
        }
    }

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 3);
    EXPECT_EQ(moved[2].position, AgentCord(3, 1));
    EXPECT_FALSE(moved[2].corridor_direction);
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Right);
    EXPECT_EQ(moved[1].corridor_direction, CorridorDirection::Right);
}

TEST_F(CSPTest, CorridorLinesSeparatedByOpeningKeepTheirOwnDirections) {
    const Map map{.type = "test", .height = 3, .width = 5, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false},
                      {{4, 0}, false},
                      {{0, 1}, true}, {{1, 1}, true}, {{2, 1}, false}, {{3, 1}, true},
                      {{4, 1}, true},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}, {{3, 2}, false},
                      {{4, 2}, false}
                  }};
    std::vector<Agent> agents = {Agent({1, 0}, {0, 0}), Agent({3, 0}, {4, 0})};
    agents[0].corridor_direction = CorridorDirection::Left;
    agents[1].corridor_direction = CorridorDirection::Right;

    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            },
            Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 2);
    EXPECT_EQ(moved[0].position, AgentCord(0, 0));
    EXPECT_EQ(moved[1].position, AgentCord(4, 0));
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Left);
    EXPECT_EQ(moved[1].corridor_direction, CorridorDirection::Right);
}
