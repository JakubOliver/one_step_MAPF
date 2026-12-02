#include "algorithms/csp/memory/MemoryAgent.h"

#include <algorithm>

MemoryAgent::MemoryAgent(AgentCord position, AgentCord goal, std::size_t capacity)
    : Agent(position, goal), capacity(capacity) {
}

bool MemoryAgent::remembers(AgentCord position) const {
    return std::find(history.begin(), history.end(), position) != history.end();
}

bool MemoryAgent::isImmediateReturn(AgentCord next_position) const {
    return previous_position.has_value() && next_position == *previous_position;
}

void MemoryAgent::moveTo(AgentCord next_position) {
    previous_position = position;

    if (next_position != position) {
        if (capacity > 0) {
            if (history.size() == capacity) {
                history.pop_front();
            }

            history.push_back(position);
        }

        position = next_position;
    }
}
