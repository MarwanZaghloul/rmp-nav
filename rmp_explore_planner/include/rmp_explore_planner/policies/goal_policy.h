// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. Goal attraction policy, adapted from waverider
// (Reijgwart, Pantic et al., ETH Zurich).

#ifndef RMP_EXPLORE_PLANNER_GOAL_POLICY_H_
#define RMP_EXPLORE_PLANNER_GOAL_POLICY_H_

#include <cmath>

#include <rmpcpp/core/policy_base.h>
#include <rmp_explore_planner/policies/goal_policy_parameters.h>

namespace rmp_explore_planner
{
    /**
     * @brief Attracts the robot towards a goal position in R3.
     *
     * The z component of the position error is ignored (planar navigation).
     */
    class GoalPolicy : public rmpcpp::PolicyBase<rmpcpp::Space<3>>
    {
    public:
        GoalPolicy() = default;
        explicit GoalPolicy(const GoalPolicyParams &params);

        void setPolicyParams(const GoalPolicyParams &params);
        void setTarget(const Vector &goal_target);
        Vector &target() { return target_; }
        PValue evaluateAt(const PState &state) override;

    protected:
        GoalPolicyParams params_;
        Vector target_ = Vector::Zero();

        /// Soft normalization.
        Vector s(const Vector &x) { return x / h(this->space_.norm(x)); }

        /// Softmax helper.
        double h(const double z) const
        {
            return (z + params_.c * std::log(1.0 + std::exp(-2.0 * params_.c * z)));
        }
    };
} // namespace rmp_explore_planner

#endif // RMP_EXPLORE_PLANNER_GOAL_POLICY_H_
