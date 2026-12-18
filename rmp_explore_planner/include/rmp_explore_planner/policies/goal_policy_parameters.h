// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#ifndef RMP_EXPLORE_PLANNER_GOAL_POLICY_PARAMETERS_H_
#define RMP_EXPLORE_PLANNER_GOAL_POLICY_PARAMETERS_H_

#include <cmath>
#include <string>

namespace rmp_explore_planner
{
    struct GoalPolicyParams
    {
        float alpha = 0.0f;                // Attractive gain
        float beta = 2 * std::sqrt(alpha); // Damping gain
        float c = 0.0f;                    // Softmax parameter
        float a = 0.0f;                    // Metric scaling (A = a * I); higher values increase stiffness
        bool disable_attractor_near_goal = true;

        bool isValid(bool verbose) const;

    private:
        bool check_param_gt(float value, float threshold, bool verbose,
                            const std::string &name) const;
    };

} // namespace rmp_explore_planner

#endif // RMP_EXPLORE_PLANNER_GOAL_POLICY_PARAMETERS_H_
