// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. Task-space geometries used to pull policies into the
// SE(2) configuration space of a differential-drive robot.

#ifndef RMP_EXPLORE_PLANNER_GEOMETRY_H_
#define RMP_EXPLORE_PLANNER_GEOMETRY_H_

#include <rmpcpp/core/space.h>
#include <rmpcpp/core/state.h>
#include <rmpcpp/geometry/partial_geometry.h>
#include <Eigen/Dense>
#include <cmath>

namespace rmpcpp
{

    /**
     * @brief Identity mapping between R3 policies and the SE(2) state [x, y, yaw].
     *
     * Forces evaluated in R3 are pulled into SE(2) unchanged (identity Jacobian).
     */
    class R3toSE2 : public PartialGeometry<3, 3>
    {
    public:
        R3toSE2() : PartialGeometry<3, 3>(j_r3_to_se2()) {}

        static J_phi j_r3_to_se2()
        {
            J_phi jacobian;
            jacobian.setIdentity();
            return jacobian;
        }

        J_phi J(const StateX & /*state*/) const override
        {
            return jacobian_;
        }

        StateX convertToX(const StateQ &q) const override
        {
            StateX x_state;
            x_state.pos_ = q.pos_;
            x_state.vel_ = jacobian_ * q.vel_;
            return x_state;
        }

        StateQ convertToQ(const StateX &x) const override
        {
            StateQ q_state;
            Eigen::CompleteOrthogonalDecomposition<J_phi> cod(jacobian_);
            auto j_pinv = cod.pseudoInverse();
            q_state.pos_ = x.pos_;
            q_state.vel_ = j_pinv * x.vel_;
            return q_state;
        }

    private:
        J_phi jacobian_ = J_phi::Identity();
    };

    /**
     * @brief Converts an SE(3) state to the SE(2) state [x, y, yaw] with
     * velocity [vx, vy, yaw_rate].
     */
    inline rmpcpp::State<3> SE3toSE2(const rmpcpp::SE3State &se3_state)
    {
        const auto rotmat = se3_state.q().toRotationMatrix().block<2, 2>(0, 0);
        const double yaw = std::atan2(rotmat(1, 0), rotmat(0, 0));
        const double yaw_dot = se3_state.w().z();
        State<3>::Vector x{se3_state.pos().x(), se3_state.pos().y(), yaw};
        State<3>::Vector x_dot{se3_state.vel().x(), se3_state.vel().y(), yaw_dot};
        return {x, x_dot};
    }

    /**
     * @brief Maps the robot body state (SE(2)) to a virtual point L metres ahead.
     *
     * Lateral forces acting on the look-ahead point become yaw torques on the
     * robot, which lets a differential-drive robot steer around obstacles.
     * Maps R3 (vx, vy, w) -> R2 (v_point_x, v_point_y).
     */
    class BodyToLookaheadPoint : public rmpcpp::GeometryBase<2, 3>
    {
    public:
        explicit BodyToLookaheadPoint(double L) : L_(L)
        {
            // v_point_x = v_body_x
            // v_point_y = v_body_y + L * omega
            j_static_.setZero();
            j_static_(0, 0) = 1.0;
            j_static_(1, 1) = 1.0;
            j_static_(1, 2) = L_;
        }

        Eigen::Matrix<double, 2, 3> J(const State<2> & /*x*/) const override
        {
            return j_static_;
        }

        // Robot state (3D) -> look-ahead point state (2D)
        State<2> convertToX(const State<3> &q) const override
        {
            State<2> x_state;

            double yaw = q.pos_[2];
            x_state.pos_(0) = q.pos_(0) + L_ * std::cos(yaw);
            x_state.pos_(1) = q.pos_(1) + L_ * std::sin(yaw);

            x_state.vel_ = j_static_ * q.vel_;

            return x_state;
        }

        // Look-ahead point state (2D) -> robot state (3D), least-squares inverse.
        State<3> convertToQ(const State<2> &x) const override
        {
            State<3> q_state;
            Eigen::Matrix<double, 3, 2> J_pinv = j_static_.completeOrthogonalDecomposition().pseudoInverse();

            q_state.pos_.head<2>() = x.pos_;
            q_state.pos_(2) = 0.0;

            q_state.vel_ = J_pinv * x.vel_;
            return q_state;
        }

    private:
        double L_;
        Eigen::Matrix<double, 2, 3> j_static_;
    };

} // namespace rmpcpp

#endif // RMP_EXPLORE_PLANNER_GEOMETRY_H_
