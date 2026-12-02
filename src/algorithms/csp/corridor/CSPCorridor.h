#ifndef MAPF_CSP_CORRIDOR_H
#define MAPF_CSP_CORRIDOR_H

#include "algorithms/csp/CSP.h"

#include <algorithm>
#include <array>
#include <optional>
#include <utility>
#include <vector>

namespace csp_detail {

bool movesInDirection(AgentCord from, AgentCord to, CorridorDirection direction);
CorridorDirection opposite(CorridorDirection direction);

template<typename AgentType>
std::optional<CorridorDirection> existingCorridorDirection(const Group<AgentType>& group) {
    // A direction survives group splits and merges. In a merge, the oldest
    // agent's existing decision wins, so the result is deterministic.
    const AgentType* leader = nullptr;
    for (const auto& agent : group.agents) {
        if (agent.corridor_direction && (!leader || agent.id < leader->id)) {
            leader = &agent;
        }
    }

    return leader ? leader->corridor_direction : std::nullopt;
}

template<typename AgentType>
std::pair<bool, bool> corridorOrientation(const Group<AgentType>& group, const Map& map) {
    std::size_t horizontal = 0;
    std::size_t vertical = 0;

    for (const auto& agent : group.agents) {
        const auto [x, y] = agent.position;
        const bool up = y == 0 || map.isBlocked(x, y - 1);
        const bool right = x == map.width - 1 || map.isBlocked(x + 1, y);
        const bool down = y == map.height - 1 || map.isBlocked(x, y + 1);
        const bool left = x == 0 || map.isBlocked(x - 1, y);

        horizontal += up && down && !left && !right;
        vertical += left && right && !up && !down;
    }

    // TODO: L-shaped corridors need a path-aware direction and a rule for
    // updating the agreed direction/distance at bends.
    const bool is_horizontal = 100.0 * horizontal >= 80.0 * group.agents.size();
    const bool is_vertical = 100.0 * vertical >= 80.0 * group.agents.size();

    return {is_horizontal, is_vertical};
}

template<typename AgentType>
std::optional<CorridorDirection> outwardCorridorDirection(
    const Group<AgentType>& group,
    bool is_horizontal
) {
    const auto coordinate = [is_horizontal](const AgentCord& pos) {
        return is_horizontal ? pos.first : pos.second;
    };

    auto [first, last] = std::minmax_element(group.agents.begin(), group.agents.end(),
        [&](const auto& a, const auto& b) {
            return coordinate(a.position) < coordinate(b.position);
        }
    );

    const auto minimum = coordinate(first->position);
    const auto maximum = coordinate(last->position);

    bool toward_min = false;
    bool toward_max = false;

    for (const auto& agent : group.agents) {
        const auto position = coordinate(agent.position);
        const auto goal = coordinate(agent.goal);

        toward_min |= position == minimum && goal < position;
        toward_max |= position == maximum && goal > position;
    }

    if (!toward_min && !toward_max) {
        return std::nullopt;
    }

    if (is_horizontal) {
        return toward_max ? CorridorDirection::Right : CorridorDirection::Left;
    }

    return toward_min ? CorridorDirection::Up : CorridorDirection::Down;
}

template<typename AgentType>
CorridorDirection majorityCorridorDirection(
    const Group<AgentType>& group,
    bool is_horizontal,
    bool is_vertical
) {
    std::array<std::size_t, 4> votes{};

    for (const auto& agent : group.agents) {
        if (is_horizontal && agent.goal.first != agent.position.first) {
            ++votes[agent.goal.first > agent.position.first ? 1 : 3];
        } else if (is_vertical && agent.goal.second != agent.position.second) {
            ++votes[agent.goal.second > agent.position.second ? 2 : 0];
        }
    }

    // Agents with no component along the corridor abstain; ties use U,R,D,L.
    if (is_horizontal) {
        return votes[1] >= votes[3] ? CorridorDirection::Right : CorridorDirection::Left;
    }

    return votes[0] >= votes[2] ? CorridorDirection::Up : CorridorDirection::Down;
}

template<typename AgentType>
std::optional<CorridorDirection> corridorDirection(
    const Group<AgentType>& group,
    const Map& map,
    CSP::CorridorDecision decision
) {
    if (const auto direction = existingCorridorDirection(group)) {
        return direction;
    }

    if (group.agents.size() < 2 || !group.xStagnating(80)) {
        return std::nullopt;
    }

    const auto [is_horizontal, is_vertical] = corridorOrientation(group, map);
    if (!is_horizontal && !is_vertical) {
        return std::nullopt;
    }

    if (decision == CSP::CorridorDecision::EdgeOutward) {
        return outwardCorridorDirection(group, is_horizontal);
    }

    return majorityCorridorDirection(group, is_horizontal, is_vertical);
}

// A collision group can contain several unrelated corridors and nearby agents.
// Keep those agents in the same CSP, but select directions for each line separately.
template<typename AgentType>
std::vector<std::optional<CorridorDirection>> corridorDirections(
    const Group<AgentType>& group,
    const Map& map,
    CSP::CorridorDecision decision
) {
    const auto& agents = group.agents;
    std::vector<std::optional<CorridorDirection>> result(agents.size());

    if (decision == CSP::CorridorDecision::Disabled) {
        return result;
    }

    std::vector<int> axes(agents.size(), 0);
    std::vector<std::size_t> parent(agents.size());

    for (std::size_t i = 0; i < agents.size(); ++i) {
        parent[i] = i;
        
        const auto [x, y] = agents[i].position;
        const bool horizontal = 
            (y == 0 || map.isBlocked(x, y - 1)) &&
            (y == map.height - 1 || map.isBlocked(x, y + 1));

        const bool vertical = 
            (x == 0 || map.isBlocked(x - 1, y)) &&
            (x == map.width - 1 || map.isBlocked(x + 1, y));

        if (horizontal != vertical) {
            axes[i] = horizontal ? 1 : 2;
        }
    }

    const auto root = [&](std::size_t i) {
        while (parent[i] != i) {
            i = parent[i];
        }

        return i;
    };

    for (const auto& [first, second] : group.edges) {
        if (axes[first] == 0 || axes[first] != axes[second]) {
            continue;
        }

        const auto a = agents[first].position;
        const auto b = agents[second].position;

        const auto difference = [](std::size_t x, std::size_t y) {
            return x > y ? x - y : y - x;
        };

        const auto dx = difference(a.first, b.first);
        const auto dy = difference(a.second, b.second);

        if ((axes[first] == 1 && dy == 0 && dx <= 2) ||
            (axes[first] == 2 && dx == 0 && dy <= 2)
        ) {
            const AgentCord middle{std::min(a.first, b.first) + dx / 2,
                                   std::min(a.second, b.second) + dy / 2};

            if (map.isInCorridor(middle)) {
                parent[root(first)] = root(second);
            }
        }
    }

    std::vector<Group<AgentType>> lines(agents.size());
    for (std::size_t i = 0; i < agents.size(); ++i) {
        if (axes[i] != 0) {
            lines[root(i)].agents.push_back(agents[i]);
        }
    }

    std::vector<std::optional<CorridorDirection>> decisions(agents.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
        if (!lines[i].agents.empty()) {
            decisions[i] = corridorDirection(lines[i], map, decision);
        }
    }

    for (std::size_t i = 0; i < agents.size(); ++i) {
        if (axes[i] != 0) {
            result[i] = decisions[root(i)];
        }
    }

    return result;
}


} // namespace csp_detail

#endif // MAPF_CSP_CORRIDOR_H
