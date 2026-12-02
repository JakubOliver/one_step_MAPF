#ifndef MAPF_RECOVERY_DISTANCE_H
#define MAPF_RECOVERY_DISTANCE_H

#include "algorithms/csp/fitness/Fitness.h"

#include <map>

// A snapshot of temporary obstacles, rebuilt only after global stagnation.
class RecoveryDistance {
public:
    explicit RecoveryDistance(Fitness::DistanceFunction fallback);

    void clear();
    std::size_t recompute(
        const Map& map,
        const std::vector<Agent>& agents,
        bool all_agents = false
    );
    uint64_t distance(const Agent& agent) const;

private:
    Fitness::DistanceFunction fallback;
    std::size_t width = 0;
    std::size_t height = 0;
    std::map<AgentId, std::vector<std::size_t>> fields;
};

#endif // MAPF_RECOVERY_DISTANCE_H
