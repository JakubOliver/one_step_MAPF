//
// Created by jakub on 10/12/26.
//

#include "algorithms/csp/CSP.h"

#include <stdexcept>
#include <utility>

CSP::CSP() : CSP(
    getFitness("manhattan"),
    []() {
        return false;
    }
) {}

CSP::CSP(std::function<bool()> interruption_requested) : CSP(
    getFitness("manhattan"), 
    std::move(interruption_requested)
) {}

void CSP::setRecoveryDistance(
    std::shared_ptr<RecoveryDistance> recovery,
    std::size_t stagnation_steps,
    bool all_agents
) {
    if (!recovery || stagnation_steps == 0) {
        throw std::invalid_argument(
            "Recovery requires a distance and a positive stagnation threshold"
        );
    }

    this->recovery = std::move(recovery);

    recovery_steps = stagnation_steps;
    recovery_all_agents = all_agents;
}

CSP::CSP(
    FitnessFunction fitness,
    std::function<bool()> interruption_requested,
    Fitness::DistanceFunction distance,
    CorridorDecision corridor_decision,
    bool ant_heatmap
) : interruption_requested(std::move(interruption_requested)),
    fitness(std::move(fitness)),
    distance(std::move(distance)),
    corridor_decision(corridor_decision),
    ant_heatmap_enabled(ant_heatmap) 
{
    if (!this->fitness) {
        throw std::invalid_argument(
            "CSP fitness function must be provided"
        );
    }

    if (!this->interruption_requested) {
        throw std::invalid_argument(
            "CSP interruption callback must be provided"
        );
    }

    if (!this->distance) {
        throw std::invalid_argument(
            "CSP distance function must be provided"
        );
    }
}

CSP::CSP(
    FitnessFunction fitness,
    std::function<bool()> interruption_requested,
    MemoryOptions memory,
    Fitness::DistanceFunction distance,
    CorridorDecision corridor_decision,
    bool ant_heatmap
) : CSP(
    std::move(fitness), 
    std::move(interruption_requested), 
    std::move(distance),
    corridor_decision, 
    ant_heatmap
) {
    if ((memory.capacity == 0 && (!memory.prevent_immediate_return || memory.penalty != 0)) ||
        (memory.capacity > 0 && memory.penalty <= 0)) {
        throw std::invalid_argument("Invalid CSP memory configuration");
    }

    this->memory = memory;
}
