#include "support/CSPTestSupport.h"

TEST_F(CSPTest, MovesAgentsTowardGoalsWithoutVertexCollision) {
    const Map map{
        .type = "test",
        .height = 2,
        .width = 3,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false},
            {{2, 0}, false},
            {{0, 1}, false},
            {{1, 1}, false},
            {{2, 1}, false}
        }
    };
    const std::vector<Agent> agents = {
        {{0, 0}, {2, 0}},
        {{1, 0}, {1, 1}}
    };
    CSP csp;

    const auto updatedAgents = processGroup(csp, agents, map);

    ASSERT_EQ(updatedAgents.size(), 2);
    EXPECT_EQ(updatedAgents[0].position, AgentCord(1, 0));
    EXPECT_EQ(updatedAgents[1].position, AgentCord(1, 1));
    EXPECT_NE(updatedAgents[0].position, updatedAgents[1].position);
}

TEST_F(CSPTest, RejectsSwapInTwoCellMap) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 2,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false}
        }
    };
    const std::vector<Agent> agents = {
        {{0, 0}, {1, 0}},
        {{1, 0}, {0, 0}}
    };
    CSP csp;

    const auto updatedAgents = processGroup(csp, agents, map);

    for (const auto& agent : updatedAgents) {
        if (agent.position == AgentCord(0, 0)) {
            EXPECT_EQ(agent.goal, AgentCord(1, 0));
            EXPECT_EQ(agent.id, 0);
        } else if (agent.position == AgentCord(1, 0)) {
            EXPECT_EQ(agent.goal, AgentCord(0, 0));
            EXPECT_EQ(agent.id, 1);
        } else {
            FAIL() << "Unexpected agent position: (" << agent.position.first
                   << ", " << agent.position.second << ")";
        }
    }
}

TEST_F(CSPTest, StayAtSamePosition) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 3,
        .map = {
            {{0, 0}, false},
            {{1, 0}, true},
            {{2, 0}, false}
        }
    };
    const std::vector<Agent> agents = {
        {{0, 0}, {1, 0}},
        {{2, 0}, {1, 0}}
    };
    CSP csp;

    const auto updatedAgents = processGroup(csp, agents, map);

    for (const auto& agent : updatedAgents) {
        if (agent.position == AgentCord(0, 0)) {
            ASSERT_EQ(agent.goal, AgentCord(1, 0));
            ASSERT_EQ(agent.id, 0);
        } else if (agent.position == AgentCord(2, 0)) {
            ASSERT_EQ(agent.goal, AgentCord(1, 0));
            ASSERT_EQ(agent.id, 1);
        } else {
            FAIL() << "Unexpected agent position: (" << agent.position.first
                   << ", " << agent.position.second << ")";
        }
    }
}

TEST_F(CSPTest, AgentMovesTowardsTheGoal) {
    // A _ G
    const Map map{
        .type = "test",
        .height = 1,
        .width = 3,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false},
            {{2, 0}, false}
        }
    };
    std::vector<Agent> agents = {
        {{0, 0}, {2, 0}},
    };
    std::vector<std::vector<AgentCord>> expectedPath = {
        {{1, 0}},
        {{2, 0}},
        {{2, 0}}
    };
    CSP csp;

    CSPTest::validateMovement(csp, map, agents, expectedPath);
}

TEST_F(CSPTest, SingleAgentEvaluatesOnlyValidCandidatesAndUsesFitness) {
    const Map map{
        .type = "test",
        .height = 2,
        .width = 2,
        .map = {
            {{0, 0}, false},
            {{1, 0}, true},
            {{0, 1}, false},
            {{1, 1}, false}
        }
    };
    const std::vector<Agent> agents = {{{0, 0}, {1, 0}}};
    std::vector<std::pair<AgentCord, bool>> evaluated;
    CSP csp(
        [&evaluated](const Map&, const std::vector<Agent>& group,
                     const Agent& candidate, bool is_staying) -> int64_t {
            EXPECT_EQ(group.size(), 1);
            evaluated.emplace_back(candidate.position, is_staying);
            return is_staying ? 10 : -1;
        },
        [] {
            return false;
        }
    );

    const auto updated = processGroup(csp, agents, map);

    ASSERT_EQ(updated.size(), 1);
    EXPECT_EQ(updated[0].position, AgentCord(0, 1));
    EXPECT_EQ(updated[0].id, agents[0].id);
    ASSERT_EQ(evaluated.size(), 2);
    EXPECT_EQ(evaluated[0], std::make_pair(AgentCord(0, 0), true));
    EXPECT_EQ(evaluated[1], std::make_pair(AgentCord(0, 1), false));
}

TEST_F(CSPTest, AgentsAtGoalsWaitWithoutEvaluatingFitness) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 2,
        .map = {{{0, 0}, false}, {{1, 0}, false}}
    };
    const std::vector<Agent> agents = {{{0, 0}, {0, 0}}, {{1, 0}, {1, 0}}};
    int evaluations = 0;
    CSP csp(
        [&evaluations](const Map&, const std::vector<Agent>&, const Agent&, bool) {
            ++evaluations;
            return int64_t{0};
        },
        [] {
            return false;
        }
    );

    for (const auto& group : {std::vector<Agent>{agents[0]}, agents}) {
        const auto result = processGroup(csp, group, map);
        ASSERT_EQ(result.size(), group.size());
        for (std::size_t i = 0; i < group.size(); ++i) {
            EXPECT_EQ(result[i].position, group[i].position);
            EXPECT_EQ(result[i].id, group[i].id);
        }
    }

    EXPECT_EQ(evaluations, 0);
}

TEST_F(CSPTest, SingleAgentCanPreferStaying) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 2,
        .map = {{{0, 0}, false}, {{1, 0}, false}}
    };
    const std::vector<Agent> agents = {{{0, 0}, {1, 0}}};
    CSP csp(
        [](const Map&, const std::vector<Agent>&, const Agent&, bool is_staying) {
            return is_staying ? int64_t{-5} : int64_t{0};
        },
        [] {
            return false;
        }
    );

    const auto updated = processGroup(csp, agents, map);

    ASSERT_EQ(updated.size(), 1);
    EXPECT_EQ(updated[0].position, AgentCord(0, 0));
}

TEST_F(CSPTest, SingleAgentKeepsFirstCandidateWhenFitnessIsTied) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 2,
        .map = {{{0, 0}, false}, {{1, 0}, false}}
    };
    const std::vector<Agent> agents = {{{0, 0}, {1, 0}}};
    CSP csp(
        [](const Map&, const std::vector<Agent>&, const Agent&, bool) -> int64_t {
            return 0;
        },
        [] { return false; }
    );

    const auto updated = processGroup(csp, agents, map);

    ASSERT_EQ(updated.size(), 1);
    EXPECT_EQ(updated.front().position, AgentCord(0, 0));
}

TEST_F(CSPTest, GroupEvaluatesValidCandidatesInAgentAndMoveOrder) {
    const Map map{
        .type = "test",
        .height = 2,
        .width = 3,
        .map = {
            {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false},
            {{0, 1}, false}, {{1, 1}, false}, {{2, 1}, false}
        }
    };
    const std::vector<Agent> agents = {
        {{0, 0}, {2, 0}},
        {{1, 0}, {2, 1}}
    };
    using Evaluation = std::tuple<AgentId, AgentCord, bool>;
    std::vector<Evaluation> evaluated;
    CSP csp(
        [&evaluated](const Map&, const std::vector<Agent>& group,
                     const Agent& candidate, bool is_staying) -> int64_t {
            EXPECT_EQ(group.size(), 2);
            evaluated.emplace_back(candidate.id, candidate.position, is_staying);
            return 0;
        },
        [] { return false; }
    );

    const auto updated = processGroup(csp, agents, map);

    ASSERT_EQ(updated.size(), 2);
    const std::vector<Evaluation> expected = {
        {agents[0].id, {0, 0}, true},
        {agents[0].id, {1, 0}, false},
        {agents[0].id, {0, 1}, false},
        {agents[1].id, {1, 0}, true},
        {agents[1].id, {2, 0}, false},
        {agents[1].id, {0, 0}, false},
        {agents[1].id, {1, 1}, false}
    };
    EXPECT_EQ(evaluated, expected);
}

TEST_F(CSPTest, AgentsMovesTowardsTheGoal) {
    // A0 _ G0
    // A1 _ G1
    const Map map{
        .type = "test",
        .height = 2,
        .width = 3,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false},
            {{2, 0}, false},
            {{0, 1}, false},
            {{1, 1}, false},
            {{2, 1}, false}
        }
    };
    std::vector<Agent> agents = {
        {{0, 0}, {2, 0}},
        {{0, 1}, {2, 1}}
    };
    std::vector<std::vector<AgentCord>> expectedPath = {
        {{1, 0}, {1, 1}},
        {{2, 0}, {2, 1}},
        {{2, 0}, {2, 1}}
    };
    CSP csp;

    CSPTest::validateMovement(csp, map, agents, expectedPath);
}

TEST_F(CSPTest, AgentsMovesTowardsTheGoal2) {
    // A0 # G1
    // A1 _ G0
    const Map map{
        .type = "test",
        .height = 2,
        .width = 3,
        .map = {
            {{0, 0}, false},
            {{1, 0}, true},
            {{2, 0}, false},
            {{0, 1}, false},
            {{1, 1}, false},
            {{2, 1}, false}
        }
    };
    std::vector<Agent> agents = {
        {{0, 0}, {2, 1}},
        {{0, 1}, {2, 0}}
    };
    std::vector<std::vector<AgentCord>> expectedPath = {
        {{0, 1}, {1, 1}},
        {{1, 1}, {2, 1}},
        {{2, 1}, {2, 0}},
        {{2, 1}, {2, 0}},
    };
    CSP csp;

    CSPTest::validateMovement(csp, map, agents, expectedPath);
}

TEST_F(CSPTest, AgentsMovesTowardsTheGoal3) {
    //       X
    //     0  1    2   3
    //   0 #  G2   #   _
    //   1 A2 G1   #   _
    // Y 2 #  A0 A1/G0 _
    //   3 #  _    #   _
    const Map map{
        .type = "test",
        .height = 4,
        .width = 4,
        .map = {
            {{0, 0}, true},
            {{1, 0}, false},
            {{2, 0}, true},
            {{3, 0}, false},
            {{0, 1}, false},
            {{1, 1}, false},
            {{2, 1}, true},
            {{3, 1}, false},
            {{0, 2}, true},
            {{1, 2}, false},
            {{2, 2}, false},
            {{3, 2}, false},
            {{0, 3}, true},
            {{1, 3}, false},
            {{2, 3}, true},
            {{3, 3}, false}
        }
    };
    std::vector<Agent> agents = {
        {{1, 2}, {2, 2}},
        {{2, 2}, {1, 1}},
        {{0, 1}, {1, 0}}
    };
    std::vector<std::vector<AgentCord>> expectedPath = {
        {{1, 3}, {1, 2}, {1, 1}},
        {{1, 2}, {1, 1}, {1, 0}},
        {{2, 2}, {1, 1}, {1, 0}},
        {{2, 2}, {1, 1}, {1, 0}},
    };
    CSP csp;

    CSPTest::validateMovement(csp, map, agents, expectedPath);
}

TEST_F(CSPTest, ReturnsPartialPathsWhenInterruptedBetweenIterations) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 3,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false},
            {{2, 0}, false}
        }
    };
    const std::vector<Scenario> scenarios = {
        {
            .startX = 0,
            .startY = 0,
            .goalX = 2,
            .goalY = 0
        }
    };
    std::size_t interruption_checks = 0;
    CSP csp(
        [&interruption_checks]() {
            return interruption_checks++ > 0;
        }
    );

    const auto paths = csp.resolve(map, scenarios);

    ASSERT_EQ(paths.size(), 1);
    ASSERT_EQ(paths[0].getLength(), 2);
    EXPECT_EQ(paths[0].getPathAtTime(0), AgentCord(0, 0));
    EXPECT_EQ(paths[0].getPathAtTime(1), AgentCord(1, 0));
}

TEST_F(CSPTest, FitnessReceivesGroupSeparatedByObstacle) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 3,
        .map = {
            {{0, 0}, false},
            {{1, 0}, true},
            {{2, 0}, false}
        }
    };
    const std::vector<Scenario> scenarios = {
        {.startX = 0, .startY = 0, .goalX = 2, .goalY = 0},
        {.startX = 2, .startY = 0, .goalX = 0, .goalY = 0}
    };
    std::size_t evaluations = 0;
    std::size_t checks = 0;
    CSP csp(
        [&evaluations](const Map&, const std::vector<Agent>& group, const Agent&, bool) {
            EXPECT_EQ(group.size(), 1);
            ++evaluations;
            return int64_t{0};
        },
        [&checks] {
            return checks++ > 0;
        }
    );

    const auto paths = csp.resolve(map, scenarios);
    ASSERT_EQ(paths.size(), 2);
    EXPECT_EQ(evaluations, 2);
    EXPECT_EQ(paths[0].getPathAtTime(1), AgentCord(0, 0));
    EXPECT_EQ(paths[1].getPathAtTime(1), AgentCord(2, 0));
}

TEST_F(CSPTest, ChainedDomainOverlapsPreventVertexCollisions) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 5,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false},
            {{2, 0}, false},
            {{3, 0}, false},
            {{4, 0}, false}
        }
    };
    const std::vector<Agent> agents = {
        {{0, 0}, {1, 0}}, {{2, 0}, {1, 0}}, {{4, 0}, {3, 0}}
    };
    CSP csp;
    const auto result = processGroup(csp, agents, map);

    ASSERT_EQ(result.size(), 3);
    EXPECT_NE(result[0].position, result[1].position);
    EXPECT_NE(result[1].position, result[2].position);
    EXPECT_NE(result[0].position, result[2].position);
}

TEST_F(CSPTest, IndependentDomainsCanMoveAtTheSameTime) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 5,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false},
            {{2, 0}, true},
            {{3, 0}, false},
            {{4, 0}, false}
        }
    };
    const std::vector<Agent> agents = {
        {{0, 0}, {1, 0}}, {{4, 0}, {3, 0}}
    };
    CSP csp;
    const auto result = processGroup(csp, agents, map);

    ASSERT_EQ(result.size(), 2);
    EXPECT_EQ(result[0].position, AgentCord(1, 0));
    EXPECT_EQ(result[1].position, AgentCord(3, 0));
}
