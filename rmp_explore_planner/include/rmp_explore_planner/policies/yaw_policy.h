// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. Heading policy, adapted from waverider
// (Reijgwart, Pantic et al., ETH Zurich).

#ifndef RMP_EXPLORE_PLANNER_YAW_POLICY_H_
#define RMP_EXPLORE_PLANNER_YAW_POLICY_H_

#include <cmath>

#include <rmp_explore_planner/policies/yaw_policy_parameters.h>
#include <rmpcpp/core/policy_base.h>

namespace rmp_explore_planner
{
    /**
     * @brief Rotates the robot towards the bearing of a target position.
     *
     * Operates on the SE(2) state [x, y, yaw]; only the yaw axis carries metric
     * weight.
     */
    class YawPolicy : public rmpcpp::PolicyBase<rmpcpp::Space<3>>
    {
    public:
        YawPolicy() = default;
        explicit YawPolicy(const YawPolicyParams &params);

        void setPolicyParams(const YawPolicyParams &params);
        void setTarget(const Vector &target_position);

        PValue evaluateAt(const PState &state) override;

    protected:
        YawPolicyParams params_;
        Vector targetPosition_ = Vector::Zero();

        /// Soft normalization.
        Vector s(const Vector &x) { return x / h(space_.norm(x)); }

        /// Softmax helper.
        double h(const double z) const
        {
            return z + params_.c * std::log(1.0 + exp(-2.0 * params_.c * z));
        }

        static double wrapAngle(double x)
        {
            return std::atan2(std::sin(x), std::cos(x));
        }
    };

} // namespace rmp_explore_planner

#endif // RMP_EXPLORE_PLANNER_YAW_POLICY_H_
