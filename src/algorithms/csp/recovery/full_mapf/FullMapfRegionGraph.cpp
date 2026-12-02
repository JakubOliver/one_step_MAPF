#include "algorithms/csp/recovery/full_mapf/FullMapfRegionGraph.h"
#include "algorithms/csp/recovery/full_mapf/FullMapfRegion.h"

#include <queue>

namespace FullMapfRecovery::detail {

RegionGraph::RegionGraph(const Map& map, const Region& region)
    : cells(region.begin(), 
    region.end()), 
    adjacent(cells.size()) 
{
    for (std::size_t i = 0; i < cells.size(); ++i) {
        indices.emplace(cells[i], i);
    }

    for (std::size_t i = 0; i < cells.size(); ++i) {
        adjacent[i].push_back(static_cast<int64_t>(i));
        for (const auto next : neighbors(map, cells[i])) {
            if (indices.contains(next)) {
                adjacent[i].push_back(indices.at(next));
            }
        }
    }
}

std::vector<int64_t> RegionGraph::distancesFrom(std::size_t start) const {
    std::vector<int64_t> distances(cells.size(), -1);
    std::queue<std::size_t> pending;

    distances[start] = 0;
    pending.push(start);

    while (!pending.empty()) {
        const auto current = pending.front();
        pending.pop();

        for (const auto next : adjacent[current]) {
            if (distances[next] < 0) {
                distances[next] = distances[current] + 1;
                pending.push(static_cast<std::size_t>(next));
            }
        }
    }

    return distances;
}

} // namespace FullMapfRecovery::detail
