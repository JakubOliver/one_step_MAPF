#ifndef MAPF_FULL_MAPF_REGION_GRAPH_H
#define MAPF_FULL_MAPF_REGION_GRAPH_H

#include "algorithms/csp/recovery/full_mapf/FullMapfRecovery.h"

#include <cstdint>

namespace FullMapfRecovery::detail {

class RegionGraph {
public:
    RegionGraph(const Map& map, const Region& region);

    std::vector<int64_t> distancesFrom(std::size_t start) const;

    std::vector<AgentCord> cells;
    std::map<AgentCord, int64_t> indices;
    std::vector<std::vector<int64_t>> adjacent;
};

} // namespace FullMapfRecovery::detail

#endif // MAPF_FULL_MAPF_REGION_GRAPH_H
