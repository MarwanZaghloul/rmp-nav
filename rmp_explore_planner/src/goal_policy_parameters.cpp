// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <rmp_explore_planner/policies/goal_policy_parameters.h>

#include <iostream>

namespace rmp_explore_planner
{
    bool GoalPolicyParams::check_param_gt(float value, float threshold, bool verbose,
                                          const std::string &name) const
    {
        if (value <= threshold)
        {
            if (verbose)
            {
                std::cerr << "[GoalPolicyParams] Invalid parameter: " << name << " = " << value
                          << " (should be > " << threshold << ")\n";
            }
            return false;
        }
        return true;
    }

    bool GoalPolicyParams::isValid(bool verbose) const
    {
        bool valid = true;
        valid &= check_param_gt(alpha, 0.f, verbose, "alpha");
        valid &= check_param_gt(c, 0.f, verbose, "c");
        valid &= check_param_gt(a, 0.f, verbose, "a");
        return valid;
    }
} // namespace rmp_explore_planner
