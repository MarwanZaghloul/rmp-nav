// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <rmp_explore_planner/policies/parallelized_policy.h>

#include <utility>

namespace rmp_explore_planner
{
    ParallelizedPolicy::ParallelizedPolicy(ObstaclePolicyTuning tuning) : tuning_(std::move(tuning)) {}

    void ParallelizedPolicy::updateObstacles(const std::vector<Eigen::Vector3f> &obs)
    {
        obstacles_ = obs;
    }

    rmpcpp::PolicyValue<2> ParallelizedPolicy::evaluateAt(const rmpcpp::State<2> &state)
    {
        Eigen::Vector2d f_total = Eigen::Vector2d::Zero();
        Eigen::Matrix2d A_total = Eigen::Matrix2d::Zero();
        Eigen::Vector2d Af_total = Eigen::Vector2d::Zero();

        const Eigen::Vector2d x_point = state.pos_;
        const Eigen::Vector2d v_point = state.vel_;
        const double eps = 1e-4;

        for (const auto &obs_3d : obstacles_)
        {
            Eigen::Vector2d x_obs = obs_3d.head<2>().cast<double>();
            Eigen::Vector2d vec_to_obs = x_obs - x_point;
            double dist = vec_to_obs.norm();
            // Only obstacles within the robot's height band (sensor frame) are considered.
            if (obs_3d.z() > 0.75 || obs_3d.z() < 0.1)
                continue;
            if (dist > tuning_.r || dist < eps)
                continue;
            double x_norm = (dist - 0.25) / (tuning_.r - 0.25);

            Eigen::Vector2d n = vec_to_obs / dist; // Direction to obstacle

            // Repulsion
            Eigen::Vector2d f_rep = Eigen::Vector2d::Zero();
            if (tuning_.enable_repulsor)
            {
                double alpha = tuning_.eta_rep * (1.0 / (x_norm * x_norm * x_norm));
                f_rep = -alpha * n;
            }

            // Damping of the velocity component towards the obstacle
            Eigen::Vector2d f_damp = Eigen::Vector2d::Zero();
            if (tuning_.enable_damper)
            {
                double v_proj = v_point.dot(n);
                if (v_proj > 0.0)
                {
                    double alpha_damp = tuning_.eta_damp / (dist / tuning_.nu_damp + eps);
                    f_damp = -alpha_damp * v_proj * n;
                }
            }

            if (x_norm <= 0)
                x_norm = 0.001; // Avoid singularity
            if (x_norm > 1.0)
                continue;

            // Metric: strong along the obstacle direction, weak isotropic term
            double w = 1.0 / (x_norm * x_norm);

            Eigen::Matrix2d A_local = w * (n * n.transpose());
            A_local += (w * 0.1) * Eigen::Matrix2d::Identity();

            A_total += A_local;
            Af_total += A_local * (f_rep + f_damp);
        }

        double lambda = 1e-3;
        A_total += lambda * Eigen::Matrix2d::Identity();
        f_total = A_total.inverse() * Af_total;

        return {f_total, A_total};
    }

} // namespace rmp_explore_planner
