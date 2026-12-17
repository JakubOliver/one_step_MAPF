//
// Created by jakub on 10/12/26.
//

#ifndef MAPF_CSP_H
#define MAPF_CSP_H

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>

#include "algorithms/csp/fitness/Fitness.h"
#include "algorithms/csp/memory/AntHeatMap.h"
#include "algorithms/csp/recovery/RecoveryDistance.h"
#include "algorithms/csp/recovery/full_mapf/FullMapfRecovery.h"
#include "algorithms/csp/grouping/Grouping.h"
#include "model/Agent.h"
#include "algorithms/csp/memory/MemoryAgent.h"
#include "algorithms/Algorithm.h"

class CSPTest;
class RecoveryProgress;

class CSP : public Algorithm {
private:
    friend class CSPTest;

public:
    using FitnessFunction = Fitness::FitnessFunction;
    enum class CorridorDecision { Disabled, WholeMajority, EdgeOutward };

    static FitnessFunction getFitness(const std::string& name) {
        return Fitness::getFitness(name);
    }

    struct MemoryOptions {
        std::size_t capacity;
        int64_t penalty;
        bool prevent_immediate_return = false;
    };

    CSP();
    explicit CSP(std::function<bool()> interruption_requested);
    explicit CSP(
        FitnessFunction fitness,
        std::function<bool()> interruption_requested,
        Fitness::DistanceFunction distance = Fitness::manhattanDistance,
        CorridorDecision corridor_decision = CorridorDecision::Disabled,
        bool ant_heatmap = false
    );
    CSP(
        FitnessFunction fitness,
        std::function<bool()> interruption_requested,
        MemoryOptions memory,
        Fitness::DistanceFunction distance = Fitness::manhattanDistance,
        CorridorDecision corridor_decision = CorridorDecision::Disabled,
        bool ant_heatmap = false
    );

    void setRecoveryDistance(
        std::shared_ptr<RecoveryDistance> recovery,
        std::size_t stagnation_steps = 10,
        bool all_agents = false
    );
    void setFullMapfEnabled(bool enabled) { full_mapf_enabled = enabled; }
    void setFullMapfGreedyScheduling(bool enabled) { full_mapf_greedy_scheduling = enabled; }
    void setFullMapfRegion(FullMapfRecovery::RegionStrategy strategy) {
        full_mapf_region = strategy;
    }
    void setFullMapfObjective(FullMapfRecovery::Objective objective) {
        full_mapf_objective = objective;
    }
    void setFullMapfHorizon(std::size_t horizon) { full_mapf_horizon = horizon; }
    void setFullMapfFitness(FitnessFunction value) { full_mapf_fitness = std::move(value); }

private:

    std::function<bool()> interruption_requested;
    bool group_solve_interrupted = false;
    FitnessFunction fitness;
    Fitness::DistanceFunction distance;
    CorridorDecision corridor_decision;
    bool ant_heatmap_enabled = false;
    std::optional<AntHeatMap> heatmap;
    MemoryOptions memory{0, 0};
    std::shared_ptr<RecoveryDistance> recovery;
    std::size_t recovery_steps = 10;
    bool recovery_all_agents = false;
    bool full_mapf_enabled = false;
    bool full_mapf_greedy_scheduling = false;
    FullMapfRecovery::RegionStrategy full_mapf_region = FullMapfRecovery::RegionStrategy::TwoCycles;
    FullMapfRecovery::Objective full_mapf_objective = FullMapfRecovery::Objective::Goal;
    std::size_t full_mapf_horizon = 0;
    std::optional<FitnessFunction> full_mapf_fitness;

    std::vector<AgentPath> resolve_(
        const Map& map,
        const std::vector<Scenario>& scenarios
    ) override;

    template<typename AgentType, bool PreventImmediateReturn = false>
    std::vector<AgentType> processGroupTyped(
        const Group<AgentType>& group,
        const Map& map
    );

    template<typename AgentType, bool PreventImmediateReturn>
    class RecoveryRunner;

    template<typename AgentType, bool PreventImmediateReturn>
    void runRecovery(
        const Map& map,
        std::map<AgentCord, AgentType>& agents,
        std::map<AgentCord, std::size_t>& agent_indices,
        std::vector<std::vector<AgentCord>>& paths,
        RecoveryProgress& progress,
        std::size_t& iteration,
        std::size_t& unsuccessful_replans,
        std::size_t& full_mapf_calls,
        std::mt19937& recovery_random,
        bool& iteration_interrupted
    );

    template<typename AgentType, bool PreventImmediateReturn = false>
    std::vector<AgentPath> resolveTyped(
        const Map& map,
        const std::vector<Scenario>& scenarios
    );

};

#endif //MAPF_CSP_H
