// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <rmp_explore_planner/policies/obstacle_avoidance_policy.h>

#include <algorithm>
#include <cmath>

namespace rmp_explore_planner
{
    // Range covered by a given resolution level. Matches
    // rmp_wavemap_node::WavemapObstacleFilter::maxRangeForHeight().
    static float maxRangeForHeight(int level)
    {
        return std::pow(3.0f, static_cast<float>(level) / 3.0f) - 0.25f;
    }

    ObstacleAvoidancePolicy::ObstacleAvoidancePolicy(const ObstaclePolicyTuning &tuning)
        : tuning_(tuning), parallel_policy_(tuning)
    {
    }

    void ObstacleAvoidancePolicy::setTuning(const ObstaclePolicyTuning &tuning)
    {
        if (tuning.isValid(true))
        {
            tuning_ = tuning;
            parallel_policy_ = ParallelizedPolicy(tuning);
        }
    }

    void ObstacleAvoidancePolicy::setObstacleCells(const rmp_msgs::msg::ObstacleCells::ConstSharedPtr &cells)
    {
        std::scoped_lock lock(obstacle_mutex_);
        obstacle_cells_ = cells;
    }

    void ObstacleAvoidancePolicy::setUseMultiResolution(bool use_multi_resolution)
    {
        std::scoped_lock lock(obstacle_mutex_);
        use_multi_resolution_ = use_multi_resolution;
    }

    bool ObstacleAvoidancePolicy::isReady() const
    {
        std::scoped_lock lock(obstacle_mutex_);
        if (!obstacle_cells_)
            return false;
        if (obstacle_cells_->centers.empty())
            return false;
        return obstacle_cells_->centers.size() == obstacle_cells_->level_indices.size();
    }

    rmpcpp::PolicyValue<2> ObstacleAvoidancePolicy::evaluateAt(const rmpcpp::State<2> &x)
    {
        std::scoped_lock lock(obstacle_mutex_);

        if (!obstacle_cells_ || obstacle_cells_->centers.empty())
        {
            return {Eigen::Vector2d::Zero(), Eigen::Matrix2d::Zero()};
        }

        // 1. Group the flat cell list by resolution level
        int max_level = 0;
        for (int lvl : obstacle_cells_->level_indices)
        {
            if (lvl > max_level)
                max_level = lvl;
        }

        std::vector<std::vector<Eigen::Vector3f>> centers_by_level;
        centers_by_level.resize(max_level + 1);

        const float z_min = -3.0f;
        const float z_max = 5.8f;

        for (size_t i = 0; i < obstacle_cells_->centers.size(); ++i)
        {
            float p_z = (float)obstacle_cells_->centers[i].z;
            if (p_z < z_min || p_z > z_max)
                continue;

            int level = obstacle_cells_->level_indices[i];
            Eigen::Vector3f center(
                (float)obstacle_cells_->centers[i].x,
                (float)obstacle_cells_->centers[i].y,
                p_z);
            centers_by_level[level].push_back(center);
        }

        // 2. Evaluate each level
        std::vector<rmpcpp::PolicyValue<2>> all_values;

        for (int level = 0; level <= max_level; ++level)
        {
            if (centers_by_level[level].empty())
                continue;
            if (!use_multi_resolution_ && level > 0)
                continue;

            // Influence radius slightly larger than the level's range,
            // and never smaller than the configured radius.
            float effective_radius = 1.5f * maxRangeForHeight(level);
            effective_radius = std::max(effective_radius, tuning_.r);

            parallel_policy_.setRadius(effective_radius);
            parallel_policy_.updateObstacles(centers_by_level[level]);

            all_values.emplace_back(parallel_policy_.evaluateAt(x));
        }

        if (all_values.empty())
        {
            return {Eigen::Vector2d::Zero(), Eigen::Matrix2d::Zero()};
        }

        return rmpcpp::PolicyValue<2>::sum(all_values);
    }
} // namespace rmp_explore_planner
