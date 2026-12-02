//
// Created by jakub on 10/5/26.
//

#include "model/Map.h"

#include <array>
#include <queue>
#include <stdexcept>

bool Map::isInBounds(std::size_t x, std::size_t y) const {
    return isInBounds({x, y});
}

bool Map::isInBounds(AgentCord pos) const {
    return pos.first < width && pos.second < height;
}

bool Map::isBlocked(std::size_t x, std::size_t y) const {
    return isBlocked({x, y});
}

bool Map::isBlocked(AgentCord pos) const {
    return map.at(pos);
}

std::vector<std::size_t> Map::distancesFrom(
    AgentCord origin,
    const std::set<AgentCord>& obstacles
) const {
    if (!isInBounds(origin)) {
        throw std::invalid_argument("Distance origin is outside the map");
    }

    std::vector<std::size_t> field(width * height, unreachable);
    std::queue<AgentCord> pending;

    field[origin.second * width + origin.first] = 0;
    pending.push(origin);

    while (!pending.empty()) {
        const auto position = pending.front();
        pending.pop();

        const auto current_distance = field[position.second * width + position.first];

        const auto [x, y] = position;
        const std::array<AgentCord, 4> neighbors = {{
            {x + 1, y}, {x == 0 ? width : x - 1, y},
            {x, y + 1}, {x, y == 0 ? height : y - 1}
        }};

        for (const auto& next : neighbors) {
            if (!isInBounds(next) || isBlocked(next) || obstacles.contains(next)) {
                continue;
            }

            auto& next_distance = field[next.second * width + next.first];
            if (next_distance == unreachable) {
                next_distance = current_distance + 1;
                pending.push(next);
            }
        }
    }

    return field;
}

// The boundary of the map acts as a wall.
bool Map::isInCorridor(AgentCord pos) const {
    if (!isInBounds(pos) || isBlocked(pos)) {
        return false;
    }

    const auto [x, y] = pos;

    const bool up = y == 0 || isBlocked(x, y - 1);
    const bool right = x == width - 1 || isBlocked(x + 1, y);
    const bool down = y == height - 1 || isBlocked(x, y + 1);
    const bool left = x == 0 || isBlocked(x - 1, y);

    return (up && down) || (left && right);
}
