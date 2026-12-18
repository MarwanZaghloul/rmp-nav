// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. Multi-resolution obstacle avoidance, following the
// hierarchical formulation of waverider (Reijgwart, Pantic et al., ETH Zurich).

#ifndef RMP_EXPLORE_PLANNER_OBSTACLE_AVOIDANCE_POLICY_H_
#define RMP_EXPLORE_PLANNER_OBSTACLE_AVOIDANCE_POLICY_H_

#include <mutex>
#include <vector>

#include <rmpcpp/core/policy_base.h>
#include <rmpcpp/core/space.h>
#include <rmp_explore_planner/policies/parallelized_policy.h>
#include <rmp_explore_planner/policies/obstacle_policy_tuning.h>
#include <rmp_msgs/msg/obstacle_cells.hpp>

namespace rmp_explore_planner
{
    /**
     * @brief Obstacle avoidance policy over multi-resolution obstacle cells.
     *
     * Evaluated at the robot's look-ahead point (R2). Cells are grouped by
     * resolution level; each level is evaluated with an influence radius that
     * grows with the level, and the per-level policies are summed.
     */
    class ObstacleAvoidancePolicy : public rmpcpp::PolicyBase<rmpcpp::Space<2>>
    {
    public:
        ObstacleAvoidancePolicy() = default;
        explicit ObstacleAvoidancePolicy(const ObstaclePolicyTuning &tuning);

        void setTuning(const ObstaclePolicyTuning &tuning);
        void setObstacleCells(const rmp_msgs::msg::ObstacleCells::ConstSharedPtr &cells);
        void setUseMultiResolution(bool use_multi_resolution);

        rmpcpp::PolicyValue<2> evaluateAt(const rmpcpp::State<2> &x) override;

        bool isReady() const;

    private:
        ObstaclePolicyTuning tuning_;
        bool use_multi_resolution_ = true;
        rmp_msgs::msg::ObstacleCells::ConstSharedPtr obstacle_cells_;
        mutable std::mutex obstacle_mutex_;

        ParallelizedPolicy parallel_policy_{ObstaclePolicyTuning{}};
    };
} // namespace rmp_explore_planner

#endif // RMP_EXPLORE_PLANNER_OBSTACLE_AVOIDANCE_POLICY_H_
