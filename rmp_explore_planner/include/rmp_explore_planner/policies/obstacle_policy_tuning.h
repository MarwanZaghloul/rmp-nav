// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#ifndef RMP_EXPLORE_PLANNER_OBSTACLE_POLICY_TUNING_H_
#define RMP_EXPLORE_PLANNER_OBSTACLE_POLICY_TUNING_H_

namespace rmp_explore_planner
{
    /**
     * @brief Tuning of the obstacle avoidance policy.
     *
     * nu_damp is re-derived from the active radius on every evaluation
     * (see ParallelizedPolicy::setRadius) and is therefore not exposed as a
     * ROS parameter.
     */
    struct ObstaclePolicyTuning
    {
        float r = 5.0f;          // Minimum influence radius [m]
        float eta_rep = 100.0f;  // Repulsion gain
        float eta_damp = 200.0f; // Damping gain
        float nu_damp = 3.0f;    // Damping distance scale [m]
        bool enable_damper = true;
        bool enable_repulsor = true;

        bool isValid(bool /*verbose*/) const
        {
            return r > 0.f && eta_rep > 0.f && eta_damp > 0.f && nu_damp > 0.f;
        }
    };
} // namespace rmp_explore_planner

#endif // RMP_EXPLORE_PLANNER_OBSTACLE_POLICY_TUNING_H_
