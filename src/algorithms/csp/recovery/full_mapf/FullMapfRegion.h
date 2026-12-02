#ifndef MAPF_FULL_MAPF_REGION_H
#define MAPF_FULL_MAPF_REGION_H

#include "algorithms/csp/recovery/full_mapf/FullMapfRecovery.h"

namespace FullMapfRecovery::detail {

std::vector<AgentCord> neighbors(const Map& map, AgentCord position);

} // namespace FullMapfRecovery::detail

#endif // MAPF_FULL_MAPF_REGION_H
