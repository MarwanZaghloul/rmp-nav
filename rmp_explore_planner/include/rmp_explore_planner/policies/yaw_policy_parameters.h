// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#ifndef RMP_EXPLORE_PLANNER_YAW_POLICY_PARAMETERS_H_
#define RMP_EXPLORE_PLANNER_YAW_POLICY_PARAMETERS_H_

#include <cmath>
#include <string>

namespace rmp_explore_planner
{
    struct YawPolicyParams
    {
        float alpha = 0.0f;                   // Attractive gain
        float beta = 2.0f * std::sqrt(alpha); // Damping gain
        float c = 0.0f;                       // Softmax parameter
        float a = 0.0f;                       // Metric scaling on the yaw axis
        float angle_forward = 0.0;            // Heading offset added to the bearing to the target [rad]

        bool isValid(bool verbose) const;

    private:
        bool check_param_gt(float value, float threshold, bool verbose,
                            const std::string &name) const;
    };

} // namespace rmp_explore_planner

#endif // RMP_EXPLORE_PLANNER_YAW_POLICY_PARAMETERS_H_
