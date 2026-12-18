// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <rmp_explore_planner/policies/yaw_policy.h>

namespace rmp_explore_planner
{
    YawPolicy::YawPolicy(const YawPolicyParams &params)
    {
        setPolicyParams(params);
    }

    void YawPolicy::setPolicyParams(const YawPolicyParams &params)
    {
        if (params.isValid(true))
        {
            params_ = params;
            A_static_.setZero();
            A_static_(2, 2) = params_.a;
        }
    }

    void YawPolicy::setTarget(const Vector &target_position)
    {
        targetPosition_ = target_position;
    }

    YawPolicy::PValue YawPolicy::evaluateAt(const PState &state)
    {
        const double yaw = state.pos_[2];
        double yaw_target = std::atan2(targetPosition_.y() - state.pos_[1],
                                       targetPosition_.x() - state.pos_[0]) +
                            params_.angle_forward;

        const double yaw_error = wrapAngle(yaw_target - yaw);
        const Eigen::Vector3d error{0.0, 0.0, yaw_error};
        const Eigen::Vector3d v{0.0, 0.0, state.vel_[2]};
        Vector f = params_.alpha * s(error) - params_.beta * v;

        return {f, A_static_};
    }

} // namespace rmp_explore_planner
