#ifndef MAPF_RECOVERY_PROGRESS_H
#define MAPF_RECOVERY_PROGRESS_H

#include "model/Agent.h"

#include <cstddef>
#include <map>

// Tracks completed steps consistently in normal and multi-step recovery modes.
class RecoveryProgress {
public:
    explicit RecoveryProgress(std::size_t initial_goals);

    void observe(std::size_t goals);

    bool due(std::size_t threshold) const;
    void resetStagnation();

    void updateGoalStreak(AgentId id, bool at_goal);
    bool stableAtGoal(AgentId id) const;

private:
    std::size_t best_goals;
    std::size_t stagnant_steps = 0;
    std::map<AgentId, std::size_t> goal_streaks;
};

#endif // MAPF_RECOVERY_PROGRESS_H
