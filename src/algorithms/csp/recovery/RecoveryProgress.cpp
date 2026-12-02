#include "algorithms/csp/recovery/RecoveryProgress.h"

#include <algorithm>

RecoveryProgress::RecoveryProgress(std::size_t initial_goals) : best_goals(initial_goals) {}

void RecoveryProgress::observe(std::size_t goals) {
    if (goals > best_goals) {
        best_goals = goals;
        stagnant_steps = 0;
    } else {
        ++stagnant_steps;
    }
}

bool RecoveryProgress::due(std::size_t threshold) const {
    return stagnant_steps >= threshold;
}

void RecoveryProgress::resetStagnation() {
    stagnant_steps = 0;
}

void RecoveryProgress::updateGoalStreak(AgentId id, bool at_goal) {
    auto& streak = goal_streaks[id];

    streak = at_goal ? std::min<std::size_t>(10, streak + 1) : 0;
}

bool RecoveryProgress::stableAtGoal(AgentId id) const {
    const auto it = goal_streaks.find(id);

    return it != goal_streaks.end() && it->second >= 10;
}
