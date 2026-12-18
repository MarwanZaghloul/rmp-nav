// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#ifndef RMP_EXPLORE_PLANNER_PARALLELIZED_POLICY_H_
#define RMP_EXPLORE_PLANNER_PARALLELIZED_POLICY_H_

#include <vector>

#include <Eigen/Dense>
#include <rmpcpp/core/policy_base.h>
#include <rmpcpp/core/policy_value.h>
#include <rmpcpp/core/state.h>
#include <rmp_explore_planner/policies/obstacle_policy_tuning.h>

namespace rmp_explore_planner
{
    /**
     * @brief Planar obstacle avoidance RMP over a set of obstacle points.
     *
     * Evaluated at the robot's look-ahead point (R2). Each obstacle within the
     * active radius contributes a repulsive term, a velocity damper along the
     * obstacle direction, and a distance-weighted metric. The contributions
     * are combined as a metric-weighted average.
     */
    class ParallelizedPolicy : public rmpcpp::PolicyBase<rmpcpp::Space<2>>
    {
    public:
        explicit ParallelizedPolicy(ObstaclePolicyTuning tuning);

        void updateObstacles(const std::vector<Eigen::Vector3f> &obs);
        rmpcpp::PolicyValue<2> evaluateAt(const rmpcpp::State<2> &state) override;

        /// Sets the active radius and derives the damping distance scale from it.
        void setRadius(float r)
        {
            tuning_.r = r;
            tuning_.nu_damp = 0.5f * r;
        }

    private:
        std::vector<Eigen::Vector3f> obstacles_;
        ObstaclePolicyTuning tuning_;
    };

} // namespace rmp_explore_planner

#endif // RMP_EXPLORE_PLANNER_PARALLELIZED_POLICY_H_
