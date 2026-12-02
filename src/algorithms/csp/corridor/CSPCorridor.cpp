#include "algorithms/csp/corridor/CSPCorridor.h"

namespace csp_detail {

bool movesInDirection(AgentCord from, AgentCord to, CorridorDirection direction) {
    switch (direction) {
        case CorridorDirection::Up: 
            return to.first == from.first && to.second < from.second;
        case CorridorDirection::Right: 
            return to.second == from.second && to.first > from.first;
        case CorridorDirection::Down: 
            return to.first == from.first && to.second > from.second;
        case CorridorDirection::Left: 
            return to.second == from.second && to.first < from.first;
    }

    return false;
}

CorridorDirection opposite(CorridorDirection direction) {
    return static_cast<CorridorDirection>((static_cast<int>(direction) + 2) % 4);
}

} // namespace csp_detail
