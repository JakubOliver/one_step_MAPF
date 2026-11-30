#ifndef MAPF_RECOVERY_PROGRESS_H
#define MAPF_RECOVERY_PROGRESS_H

#include "model/Agent.h"

#include <algorithm>
#include <cstddef>
#include <map>

// Tracks completed steps consistently in normal and multi-step recovery modes.
class RecoveryProgress {
public:
    explicit RecoveryProgress(std::size_t initial_goals) : best_goals(initial_goals) {}

    void observe(std::size_t goals) {
        if (goals > best_goals) {
            best_goals = goals;
            stagnant_steps = 0;
        } else {
            ++stagnant_steps;
        }
    }

    bool due(std::size_t threshold) const { return stagnant_steps >= threshold; }
    void resetStagnation() { stagnant_steps = 0; }

    void updateGoalStreak(AgentId id, bool at_goal) {
        auto& streak = goal_streaks[id];
        streak = at_goal ? std::min<std::size_t>(10, streak + 1) : 0;
    }

    bool stableAtGoal(AgentId id) const {
        const auto it = goal_streaks.find(id);
        return it != goal_streaks.end() && it->second >= 10;
    }

private:
    std::size_t best_goals;
    std::size_t stagnant_steps = 0;
    std::map<AgentId, std::size_t> goal_streaks;
};

#endif // MAPF_RECOVERY_PROGRESS_H
