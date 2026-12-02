#include "algorithms/csp/solver/CSPRun.h"

std::vector<AgentPath>CSP::resolve_(
    const Map& map,
    const std::vector<Scenario>& scenarios
) {
    if (recovery) {
        recovery->clear();
    }

    heatmap.reset();
    if (ant_heatmap_enabled) {
        heatmap.emplace();
    }

    if (memory.prevent_immediate_return) {
        return resolveTyped<MemoryAgent, true>(map, scenarios);
    }

    if (memory.capacity > 0) {
        return resolveTyped<MemoryAgent>(map, scenarios);
    }

    return resolveTyped<Agent>(map, scenarios);
}


