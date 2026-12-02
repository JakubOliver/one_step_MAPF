#ifndef MAPF_DISTANCE_CACHE_H
#define MAPF_DISTANCE_CACHE_H

#include "model/Map.h"
#include "model/Scenario.h"

#include <cstddef>
#include <limits>
#include <map>
#include <vector>

class DistanceCache {
public:
    DistanceCache(const Map& map, const std::vector<Scenario>& scenarios);

    std::size_t distance(AgentCord position, AgentCord goal) const;

private:
    static constexpr std::size_t unreachable = std::numeric_limits<std::size_t>::max();

    std::size_t width;
    std::size_t height;
    std::map<AgentCord, std::vector<std::size_t>> distances;
};

#endif // MAPF_DISTANCE_CACHE_H
