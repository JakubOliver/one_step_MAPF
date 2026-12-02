//
// Created by jakub on 10/5/26.
//

#ifndef MAPF_MAP_H
#define MAPF_MAP_H

#include "model/AgentCord.h"

#include <cstddef>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

//TODO: add precomputation for all nodes

class Map {
public:
    static constexpr std::size_t unreachable = std::numeric_limits<std::size_t>::max();

    const std::string type;
    const std::size_t height;
    const std::size_t width;
    const std::map<AgentCord, bool> map; // TODO: change to set

    bool isInBounds(std::size_t x, std::size_t y) const;
    bool isInBounds(AgentCord pos) const;
    bool isBlocked(std::size_t x, std::size_t y) const;
    bool isBlocked(AgentCord pos) const;
    bool isInCorridor(AgentCord pos) const;
    std::vector<std::size_t> distancesFrom(
        AgentCord origin,
        const std::set<AgentCord>& obstacles = {}
    ) const;

    void print(std::ostream& os) const {
        os << "Map: " << type << " " << height << " " << width;
    }

    inline friend std::ostream& operator<<(std::ostream& os, const Map& map) {
        map.print(os); return os;
    }
};

#endif //MAPF_MAP_H
