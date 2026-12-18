// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <rmp_explore_planner/policies/goal_policy.h>

#include <algorithm>

namespace rmp_explore_planner
{
    GoalPolicy::GoalPolicy(const GoalPolicyParams &params)
    {
        setPolicyParams(params);
    }

    void GoalPolicy::setPolicyParams(const GoalPolicyParams &params)
    {
        if (params.isValid(true))
        {
            params_ = params;
            A_static_ = params_.a * Matrix::Identity();
        }
    }

    void GoalPolicy::setTarget(const Vector &goal_target)
    {
        target_ = goal_target;
    }

    GoalPolicy::PValue GoalPolicy::evaluateAt(const GoalPolicy::PState &state)
    {
        const auto error = space_.minus(target_, state.pos_);
        auto modified_error = error;
        modified_error.z() = 0.0; // Ignore z for planar navigation
        double scaled_alpha = params_.alpha;
        if (params_.disable_attractor_near_goal)
        {
            // Attenuate the attractor close to the goal (lower bound 0.3).
            scaled_alpha *= std::max(0.3, std::min(modified_error.norm(), 1.0));
        }
        Vector f = scaled_alpha * s(modified_error) - params_.beta * state.vel_;
        return {f, A_static_};
    }

} // namespace rmp_explore_planner
