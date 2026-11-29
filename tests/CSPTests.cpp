#include <gtest/gtest.h>

#include <iostream>
#include <limits>
#include <vector>

#include "model/Agent.h"
#include "algorithms/csp/CSP.h"
#include "algorithms/csp/Grouping.h"
#include "algorithms/csp/FullMapfRecovery.h"
#include "validation/Validator.h"
#include "io/Arguments.h"
#include "app/RunAlgorithm.h"

class CSPTest : public ::testing::Test {
protected:
    static void addPheromone(CSP& csp, const Agent& agent) {
        if (!csp.headmap) {
            csp.headmap.emplace();
        }
        csp.headmap->add(agent);
    }

    static int64_t pheromoneAt(const CSP& csp, AgentCord position) {
        return csp.headmap ? csp.headmap->cost(position) : 0;
    }

    template<typename AgentType>
    static Group<AgentType> completeGroup(const std::vector<AgentType>& agents) {
        Group<AgentType> group{.agents = agents};
        for (std::size_t first = 0; first < agents.size(); ++first) {
            for (std::size_t second = first + 1; second < agents.size(); ++second) {
                group.edges.emplace_back(first, second);
            }
        }
        return group;
    }

    static std::vector<MemoryAgent> processMemoryGroup(
        CSP& csp,
        const std::vector<MemoryAgent>& agents,
        const Map& map
    ) {
        return csp.processGroupTyped(completeGroup(agents), map);
    }

    static std::vector<MemoryAgent> processWithoutImmediateReturn(
        CSP& csp,
        const std::vector<MemoryAgent>& agents,
        const Map& map
    ) {
        return csp.processGroupTyped<MemoryAgent, true>(completeGroup(agents), map);
    }

    static std::vector<Agent> processGroup(
        CSP& csp,
        const std::vector<Agent>& agents,
        const Map& map
    ) {
        return csp.processGroupTyped(completeGroup(agents), map);
    }

    static Agent getAgentById(const std::vector<Agent>& agents, AgentId id) {
        for (const auto& agent : agents) {
            if (agent.id == id) {
                return agent;
            }
        }
        throw std::runtime_error("Agent with the specified ID not found");
    }

    static void validateMovement(
        CSP& csp,
        const Map& map,
        std::vector<Agent>& agents,
        std::vector<std::vector<AgentCord>>& expectedPath
    ){
        for (std::size_t i = 0; i < expectedPath.size(); ++i) {
            auto agentsAfterRound = processGroup(csp, agents, map);

            for (std::size_t angetId = 0; angetId < agents.size(); ++angetId) {
                auto agent = getAgentById(agentsAfterRound, angetId);

                EXPECT_EQ(agent.position,
                    expectedPath[i][angetId]) << "agent " << angetId << " at iteration " << i;
                EXPECT_EQ(agent.id, angetId);
            }

            agents = std::move(agentsAfterRound);
        }
    }
};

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

TEST(AntHeadmapTest, EvaporatesCapsAndSkipsAgentsAtGoal) {
    AntHeadmap headmap;
    const Agent moving({0, 0}, {1, 0});
    const Agent at_goal({1, 0}, {1, 0});
    headmap.add(at_goal);
    EXPECT_EQ(headmap.cost({1, 0}), 0);
    headmap.add(moving);
    EXPECT_EQ(headmap.cost({0, 0}), 2);
    headmap.evaporate();
    EXPECT_EQ(headmap.cost({0, 0}), 1);
    headmap.evaporate();
    EXPECT_EQ(headmap.cost({0, 0}), 0);
    for (int i = 0; i < 30; ++i) {
        headmap.add(moving);
    }
    EXPECT_EQ(headmap.cost({0, 0}), AntHeadmap::maximum);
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

TEST_F(CSPTest, GoalWaitUpdatesImmediateReturnAndPreservesMemory) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 2,
        .map = {{{0, 0}, false}, {{1, 0}, false}}
    };
    MemoryAgent agent({0, 0}, {1, 0}, 2);
    agent.moveTo({1, 0});
    ASSERT_TRUE(agent.isImmediateReturn({0, 0}));
    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            }, {2, 1, true});

    const auto result = processWithoutImmediateReturn(csp, {agent}, map);

    ASSERT_EQ(result.size(), 1);
    EXPECT_EQ(result[0].position, AgentCord(1, 0));
    EXPECT_FALSE(result[0].isImmediateReturn({0, 0}));
    EXPECT_TRUE(result[0].remembers({0, 0}));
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

TEST_F(CSPTest, ReturnRestrictionStillPreventsCollisionWithNeighbor) {
    const Map map{.type = "test", .height = 1, .width = 2,
                  .map = {{{0, 0}, false}, {{1, 0}, false}}};
    MemoryAgent first({0, 0}, {0, 0}, 0);
    first.moveTo({1, 0});
    MemoryAgent second({0, 0}, {1, 0}, 0);
    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            }, {0, 0, true});

    const auto result = processWithoutImmediateReturn(csp, {first, second}, map);
    ASSERT_EQ(result.size(), 2);
    EXPECT_EQ(result[0].position, AgentCord(1, 0));
    EXPECT_EQ(result[1].position, AgentCord(0, 0));
}

TEST(MemoryAgentTest, RemembersOnlyRecentDeparturesAndIgnoresWaiting) {
    MemoryAgent agent({0, 0}, {3, 0}, 2);
    agent.moveTo({1, 0});
    agent.moveTo({1, 0});
    agent.moveTo({2, 0});
    EXPECT_TRUE(agent.remembers({0, 0}));
    EXPECT_TRUE(agent.remembers({1, 0}));

    agent.moveTo({3, 0});
    EXPECT_FALSE(agent.remembers({0, 0}));
    EXPECT_TRUE(agent.remembers({1, 0}));
    EXPECT_TRUE(agent.remembers({2, 0}));
}

TEST(MemoryAgentTest, GroupingPreservesMemory) {
    MemoryAgent agent({0, 0}, {2, 0}, 2);
    agent.moveTo({1, 0});
    std::map<AgentCord, MemoryAgent> agents;
    agents.emplace(agent.position, agent);

    const auto groups = Grouping().getGroups(agents);
    ASSERT_EQ(groups.size(), 1);
    ASSERT_EQ(groups[0].agents.size(), 1);
    EXPECT_TRUE(groups[0].agents[0].remembers({0, 0}));
}

TEST_F(CSPTest, MemoryPenaltyChangesChoiceButDoesNotForbidReturn) {
    Map map{
        .type = "test",
        .height = 1,
        .width = 3,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false},
            {{2, 0}, false}
        }
    };
    MemoryAgent agent({0, 0}, {0, 0}, 2);
    agent.moveTo({1, 0});
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent& candidate,
                            bool staying) -> int64_t {
        return staying ? 10 : static_cast<int64_t>(candidate.position.first);
    };
    CSP csp(fitness, [] {
                return false;
            }, {2, 5});

    auto result = processMemoryGroup(csp, {agent}, map);
    ASSERT_EQ(result.size(), 1);
    EXPECT_EQ(result[0].position, AgentCord(2, 0));
    EXPECT_TRUE(result[0].remembers({1, 0}));

    const Map blocked_map{
        .type = "test",
        .height = 1,
        .width = 3,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false},
            {{2, 0}, true}
        }
    };
    result = processMemoryGroup(csp, {agent}, blocked_map);
    ASSERT_EQ(result.size(), 1);
    EXPECT_EQ(result[0].position, AgentCord(0, 0));
}

TEST_F(CSPTest, RejectsInvalidMemoryConfiguration) {
    EXPECT_THROW((CSP(CSP::getFitness("manhattan"), [] {
            return false;
        }, {0, 1})), std::invalid_argument);
    EXPECT_THROW((CSP(CSP::getFitness("manhattan"), [] {
            return false;
        }, {1, 0})), std::invalid_argument);
}

TEST_F(CSPTest, MemoryIsUsedAcrossCspIterations) {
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
    const std::vector<Scenario> scenarios = {{
        .startX = 0,
        .startY = 0,
        .goalX = 2,
        .goalY = 0
    }};
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent& candidate,
                            bool staying) -> int64_t {
        return staying ? 10 : static_cast<int64_t>(candidate.position.first);
    };
    std::size_t checks = 0;
    CSP csp(fitness, [&checks] {
                return checks++ >= 3;
            }, {2, 5});

    const auto paths = csp.resolve(map, scenarios);

    ASSERT_EQ(paths.size(), 1);
    ASSERT_EQ(paths[0].getLength(), 3);
    EXPECT_EQ(paths[0].getPathAtTime(1), AgentCord(1, 0));
    EXPECT_EQ(paths[0].getPathAtTime(2), AgentCord(2, 0));
}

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

TEST(CSPFitnessTest, NonlinearFitnessCostsAndWaitPenalties) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 4,
        .map = {
            {{0, 0}, false},
            {{1, 0}, false},
            {{2, 0}, false},
            {{3, 0}, false}
        }
    };
    const std::vector<Agent> agents = {{{0, 0}, {3, 0}}};
    const Agent at_goal({3, 0}, {3, 0});
    const auto squared = CSP::getFitness("squared");
    const auto logarithmic = CSP::getFitness("log");

    EXPECT_EQ(squared(map, agents, agents[0], false), 18);
    EXPECT_EQ(squared(map, agents, agents[0], true), 19);
    EXPECT_EQ(squared(map, agents, at_goal, false), 0);
    EXPECT_EQ(logarithmic(map, agents, agents[0], false), 1386);
    EXPECT_EQ(logarithmic(map, agents, agents[0], true), 1586);
    EXPECT_EQ(logarithmic(map, agents, at_goal, false), 0);
}

TEST(CSPFitnessTest, SquaredDistanceRejectsOverflow) {
    const Map map{.type = "test", .height = 1, .width = 1, .map = {}};
    const Agent agent({0, 0}, {static_cast<std::size_t>(3000000000ULL), 0});
    const auto fitness = CSP::getFitness("squared");

    EXPECT_THROW(fitness(map, {}, agent, false), std::overflow_error);
}

TEST_F(CSPTest, NonlinearFitnessWorksWithMemoryPenalty) {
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
    MemoryAgent agent({0, 0}, {0, 0}, 1);
    agent.moveTo({1, 0});

    for (const auto* name : {"squared", "piecewise", "log"}) {
        CSP csp(CSP::getFitness(name), [] {
                    return false;
                }, {1, 2000});
        const auto result = processMemoryGroup(csp, {agent}, map);
        ASSERT_EQ(result.size(), 1);
        EXPECT_EQ(result[0].position, AgentCord(1, 0)) << name;
    }
}

TEST(CSPFitnessTest, PiecewiseCostsAcrossThresholdAndWait) {
    const Map map{.type = "test", .height = 1, .width = 1, .map = {}};
    const auto fitness = CSP::getFitness("piecewise");
    const Agent at_goal({0, 0}, {0, 0});
    const Agent near({0, 0}, {3, 0});
    const Agent boundary({0, 0}, {4, 0});
    const Agent far({0, 0}, {5, 0});

    EXPECT_EQ(fitness(map, {}, at_goal, false), 0);
    EXPECT_EQ(fitness(map, {}, near, false), 18);
    EXPECT_EQ(fitness(map, {}, boundary, false), 32);
    EXPECT_EQ(fitness(map, {}, far, false), 48);
    EXPECT_EQ(fitness(map, {}, far, true), 49);
}

TEST(CSPFitnessTest, PiecewiseDistanceRejectsOverflow) {
    const Map map{.type = "test", .height = 1, .width = 1, .map = {}};
    const Agent agent({0, 0}, {std::numeric_limits<std::size_t>::max(), 0});
    const auto fitness = CSP::getFitness("piecewise");

    if (sizeof(std::size_t) >= sizeof(int64_t)) {
        EXPECT_THROW(fitness(map, {}, agent, false), std::overflow_error);
    }
}

TEST_F(CSPTest, ImmediateReturnIsForbiddenButAllowedAfterWaiting) {
    const Map map{
        .type = "test",
        .height = 1,
        .width = 2,
        .map = {{{0, 0}, false}, {{1, 0}, false}}
    };
    MemoryAgent agent({0, 0}, {0, 0}, 0);
    agent.moveTo({1, 0});
    CSP csp(CSP::getFitness("manhattan"), [] {
                return false;
            }, {0, 0, true});

    auto result = processWithoutImmediateReturn(csp, {agent}, map);
    ASSERT_EQ(result.size(), 1);
    EXPECT_EQ(result[0].position, AgentCord(1, 0));

    result = processWithoutImmediateReturn(csp, result, map);
    ASSERT_EQ(result.size(), 1);
    EXPECT_EQ(result[0].position, AgentCord(0, 0));
}

TEST_F(CSPTest, ImmediateReturnIsForbiddenWithMemoryPenalty) {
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
    MemoryAgent agent({0, 0}, {0, 0}, 2);
    agent.moveTo({1, 0});
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent& candidate,
                            bool staying) -> int64_t {
        return staying ? 10 : static_cast<int64_t>(candidate.position.first);
    };
    CSP csp(fitness, [] {
                return false;
            }, {2, 1, true});

    const auto result = processWithoutImmediateReturn(csp, {agent}, map);
    ASSERT_EQ(result.size(), 1);
    EXPECT_EQ(result[0].position, AgentCord(2, 0));
}

TEST_F(CSPTest, ImmediateReturnIsPreventedAcrossIterations) {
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
    const std::vector<Scenario> scenarios = {{
        .startX = 0, .startY = 0, .goalX = 2, .goalY = 0
    }};
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent& candidate,
                            bool staying) -> int64_t {
        return staying ? 10 : static_cast<int64_t>(candidate.position.first);
    };
    std::size_t checks = 0;
    CSP csp(fitness, [&checks] {
                return checks++ >= 3;
            }, {0, 0, true});

    const auto paths = csp.resolve(map, scenarios);
    ASSERT_EQ(paths.size(), 1);
    ASSERT_EQ(paths[0].getLength(), 3);
    EXPECT_EQ(paths[0].getPathAtTime(1), AgentCord(1, 0));
    EXPECT_EQ(paths[0].getPathAtTime(2), AgentCord(2, 0));
}

namespace {

std::optional<util::Arguments> parseTestArguments(
    std::vector<std::string> arguments,
    bool visualizer_available = true
) {
    std::vector<char*> argv;
    for (auto& argument : arguments) {
        argv.push_back(argument.data());
    }
    return util::parseArguments(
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
    EXPECT_EQ(defaults->memory_size, 0);
    EXPECT_EQ(defaults->memory_penalty, 1);
    EXPECT_FALSE(defaults->prevent_immediate_return);
    EXPECT_FALSE(defaults->validate);

    const auto options = parseTestArguments({
        "MAPF", "map", "scenario", "--algorithm", "CSP", "--fitness", "log",
        "--distance", "shortest-path", "--memory-size", "5", "--memory-penalty", "3",
        "--prevent-immediate-return", "--agents-corridor-decision", "edge-outward", "--heatmap", "ants",
        "--replan-stagnation-steps", "3", "--replan-all-agents",
        "--full-mapf-enabled",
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
    const auto invalid_heatmap = parseTestArguments({"MAPF", "map", "scenario", "--algorithm", "CSP", "--heatmap", "unknown"});
    const auto wrong_algorithm = parseTestArguments({"MAPF", "map", "scenario", "--heatmap", "ants"});
    const auto errors = testing::internal::GetCapturedStderr();

    EXPECT_FALSE(missing.has_value());
    EXPECT_FALSE(unavailable.has_value());
    EXPECT_FALSE(invalid_heatmap.has_value());
    EXPECT_FALSE(wrong_algorithm.has_value());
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
    const auto paths = util::runAlgorithm(*arguments, map, scenarios);
    ASSERT_EQ(paths.size(), 1);
    EXPECT_EQ(paths[0].getPathAtTime(1), AgentCord(1, 0));

    arguments->agents_corridor_decision = "edge-outward";
    arguments->heatmap = "ants";
    EXPECT_EQ(util::runAlgorithm(*arguments, map, scenarios)[0].getPathAtTime(1), AgentCord(1, 0));

    arguments->distance = "shortest-path";
    arguments->fitness = "squared";
    EXPECT_EQ(util::runAlgorithm(*arguments, map, scenarios)[0].getPathAtTime(1), AgentCord(1, 0));
    arguments->distance = "unknown";
    EXPECT_THROW(util::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);

    arguments->distance = "manhattan";
    arguments->agents_corridor_decision = "unknown";
    EXPECT_THROW(util::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);

    arguments->agents_corridor_decision.clear();
    arguments->replan_stagnation_steps = 0;
    EXPECT_THROW(util::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);

    arguments->memory_size = -1;
    EXPECT_THROW(util::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);
    arguments->algorithm = "unknown";
    EXPECT_THROW(util::runAlgorithm(*arguments, map, scenarios), std::invalid_argument);
}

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
    CSP csp(Fitness::getFitness("manhattan", distance), [] { return false; });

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
    CSP csp(fitness, [&checks] { return ++checks > 2; });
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
    CSP csp(fitness, [&checks] { return ++checks > 2; });
    auto recovery = std::make_shared<RecoveryDistance>(Fitness::manhattanDistance);
    csp.setRecoveryDistance(recovery, 2);

    testing::internal::CaptureStdout();
    csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("CSP iteration 1: 0/2 agents at goal"), std::string::npos);
    EXPECT_NE(output.find("CSP iteration 2: 1/2 agents at goal"), std::string::npos);
    EXPECT_NE(output.find("CSP iteration 2: recalculating shortest paths"), std::string::npos);
}

namespace {

Map recoveryCycleMap() {
    return Map{.type = "test", .height = 5, .width = 5, .map = {
        {{0, 0}, true}, {{1, 0}, true}, {{2, 0}, true}, {{3, 0}, true}, {{4, 0}, true},
        {{0, 1}, true}, {{1, 1}, false}, {{2, 1}, false}, {{3, 1}, false}, {{4, 1}, true},
        {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, true}, {{3, 2}, false}, {{4, 2}, false},
        {{0, 3}, true}, {{1, 3}, false}, {{2, 3}, false}, {{3, 3}, false}, {{4, 3}, true},
        {{0, 4}, true}, {{1, 4}, true}, {{2, 4}, true}, {{3, 4}, true}, {{4, 4}, true}
    }};
}

}

TEST(FullMapfRecoveryTest, SolvesOpposingAgentsAndRejectsTooShortHorizon) {
    const auto map = recoveryCycleMap();
    std::vector<Agent> agents = {Agent({2, 1}, {3, 1}), Agent({3, 1}, {2, 1})};
    for (auto& agent : agents) {
        for (int i = 0; i < 12; ++i) agent.updateStagnation(5);
    }
    EXPECT_FALSE(FullMapfRecovery::solve(map, agents, {}, false, [] { return false; }, 1));
    const auto plan = FullMapfRecovery::solve(map, agents, {}, false, [] { return false; }, 12);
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

TEST(FullMapfRecoveryTest, IncludesAndRestoresAgentAtGoal) {
    const auto map = recoveryCycleMap();
    std::vector<Agent> agents = {
        Agent({2, 1}, {3, 1}), Agent({3, 1}, {3, 2}), Agent({1, 1}, {1, 1})
    };
    for (int i = 0; i < 12; ++i) agents[0].updateStagnation(5);
    const auto plan = FullMapfRecovery::solve(map, agents, {}, false, [] { return false; }, 6);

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

TEST(CSPRecoveryTest, RunsFullMapfAfterThreeFailedRecalculations) {
    const auto map = recoveryCycleMap();
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1},
        {.startX = 0, .startY = 2, .goalX = 0, .goalY = 2}
    };
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent&, bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    int checks = 0;
    CSP csp(fitness, [&checks] { return ++checks > 100; });
    auto recovery = std::make_shared<RecoveryDistance>(Fitness::manhattanDistance);
    csp.setRecoveryDistance(recovery, 4, true);
    csp.setFullMapfEnabled(true);

    testing::internal::CaptureStdout();
    const auto paths = csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("CSP iteration 12: attempting local full MAPF recovery"), std::string::npos);
    EXPECT_NE(output.find("Local full MAPF recovery: 2 agents"), std::string::npos);
    EXPECT_TRUE(Validator::validate(map, scenarios, paths).first);
    for (const auto& pos : paths[2].getPath()) EXPECT_EQ(pos, AgentCord(0, 2));
}

TEST(CSPRecoveryTest, FullMapfStaysDisabledUnlessEnabled) {
    const auto map = recoveryCycleMap();
    const std::vector<Scenario> scenarios = {
        {.startX = 2, .startY = 1, .goalX = 3, .goalY = 1},
        {.startX = 3, .startY = 1, .goalX = 2, .goalY = 1}
    };
    const auto fitness = [](const Map&, const std::vector<Agent>&, const Agent&, bool staying) -> int64_t {
        return staying ? 0 : 100;
    };
    int checks = 0;
    CSP csp(fitness, [&checks] { return ++checks > 12; });
    csp.setRecoveryDistance(std::make_shared<RecoveryDistance>(Fitness::manhattanDistance), 4, true);

    testing::internal::CaptureStdout();
    const auto paths = csp.resolve(map, scenarios);
    const auto output = testing::internal::GetCapturedStdout();

    EXPECT_EQ(output.find("attempting local full MAPF"), std::string::npos);
    EXPECT_NE(output.find("CSP iteration 12: shortest-path recalculation finished; 0/2"), std::string::npos);
    EXPECT_TRUE(Validator::validatePartial(map, scenarios, paths).first);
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
    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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
    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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
    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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
    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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
    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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
    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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
    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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

    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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

    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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

    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
        Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 3);
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Right);
    EXPECT_FALSE(moved[1].corridor_direction);
    EXPECT_FALSE(moved[2].corridor_direction);
}

TEST_F(CSPTest, CorridorLineDoesNotMoveUnrelatedAgentAtGoal) {
    const Map map{.type = "test", .height = 3, .width = 6, .map = {
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false}, {{4, 0}, false}, {{5, 0}, false},
                      {{0, 1}, true}, {{1, 1}, true}, {{2, 1}, true}, {{3, 1}, false}, {{4, 1}, false}, {{5, 1}, false},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}, {{3, 2}, false}, {{4, 2}, false}, {{5, 2}, false}
                  }};
    std::vector<Agent> agents = {
        Agent({1, 0}, {0, 0}), Agent({2, 0}, {5, 0}), Agent({3, 1}, {3, 1})
    };
    for (std::size_t i = 0; i < 2; ++i) {
        for (int step = 0; step < 12; ++step) {
            agents[i].updateStagnation(5);
        }
    }

    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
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
                      {{0, 0}, false}, {{1, 0}, false}, {{2, 0}, false}, {{3, 0}, false}, {{4, 0}, false},
                      {{0, 1}, true}, {{1, 1}, true}, {{2, 1}, false}, {{3, 1}, true}, {{4, 1}, true},
                      {{0, 2}, false}, {{1, 2}, false}, {{2, 2}, false}, {{3, 2}, false}, {{4, 2}, false}
                  }};
    std::vector<Agent> agents = {Agent({1, 0}, {0, 0}), Agent({3, 0}, {4, 0})};
    agents[0].corridor_direction = CorridorDirection::Left;
    agents[1].corridor_direction = CorridorDirection::Right;

    CSP csp(CSP::getFitness("manhattan"), [] { return false; },
        Fitness::manhattanDistance, CSP::CorridorDecision::WholeMajority);
    const auto moved = processGroup(csp, agents, map);

    ASSERT_EQ(moved.size(), 2);
    EXPECT_EQ(moved[0].position, AgentCord(0, 0));
    EXPECT_EQ(moved[1].position, AgentCord(4, 0));
    EXPECT_EQ(moved[0].corridor_direction, CorridorDirection::Left);
    EXPECT_EQ(moved[1].corridor_direction, CorridorDirection::Right);
}
