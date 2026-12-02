#ifndef MAPF_ANT_HEAT_MAP_H
#define MAPF_ANT_HEAT_MAP_H

#include "model/Agent.h"

#include <cstdint>
#include <map>

// A sparse, run-local layer over the static map.
class AntHeatMap {
public:
    static constexpr int64_t deposit = 2;
    static constexpr int64_t maximum = 20;

    int64_t cost(AgentCord position) const;
    void evaporate();
    void add(const Agent& agent);

private:
    std::map<AgentCord, int64_t> levels;
};

#endif // MAPF_ANT_HEAT_MAP_H
