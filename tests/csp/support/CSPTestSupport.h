#ifndef MAPF_CSP_TEST_SUPPORT_H
#define MAPF_CSP_TEST_SUPPORT_H

#include <gtest/gtest.h>

#include "algorithms/csp/CSP.h"
#include "algorithms/csp/recovery/full_mapf/FullMapfRecovery.h"
#include "algorithms/csp/grouping/Grouping.h"
#include "algorithms/csp/recovery/RecoveryProgress.h"
#include "app/RunAlgorithm.h"
#include "io/Arguments.h"
#include "model/Agent.h"
#include "validation/Validator.h"

#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <vector>

class CSPTest : public ::testing::Test {
protected:
    static void addPheromone(CSP& csp, const Agent& agent) {
        if (!csp.heatmap) {
            csp.heatmap.emplace();
        }

        csp.heatmap->add(agent);
    }

    static int64_t pheromoneAt(const CSP& csp, AgentCord position) {
        return csp.heatmap ? csp.heatmap->cost(position) : 0;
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
    ) {
        for (std::size_t i = 0; i < expectedPath.size(); ++i) {
            auto agentsAfterRound = processGroup(csp, agents, map);

            for (std::size_t angetId = 0; angetId < agents.size(); ++angetId) {
                auto agent = getAgentById(agentsAfterRound, angetId);

                EXPECT_EQ(
                    agent.position,
                    expectedPath[i][angetId]
                ) << "agent " << angetId << " at iteration " << i;
                EXPECT_EQ(agent.id, angetId);
            }

            agents = std::move(agentsAfterRound);
        }
    }
};

#endif // MAPF_CSP_TEST_SUPPORT_H
