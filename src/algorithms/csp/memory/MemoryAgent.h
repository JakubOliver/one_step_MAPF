#ifndef MAPF_MEMORY_AGENT_H
#define MAPF_MEMORY_AGENT_H

#include "model/Agent.h"

#include <cstddef>
#include <deque>
#include <optional>

class MemoryAgent : public Agent {
public:
    MemoryAgent(AgentCord position, AgentCord goal, std::size_t capacity);

    bool remembers(AgentCord position) const;
    bool isImmediateReturn(AgentCord next_position) const;
    void moveTo(AgentCord next_position);

private:
    std::size_t capacity;
    std::deque<AgentCord> history;
    std::optional<AgentCord> previous_position;
};

#endif // MAPF_MEMORY_AGENT_H
