/**
 * Partial (static-Jacobian) geometry and SE(3) state used by RMP-Nav.
 * Part of RMP-Nav, distributed under the GNU General Public License v3.0.
 */

#ifndef RMPCPP_GEOMETRY_PARTIAL_GEOMETRY_H
#define RMPCPP_GEOMETRY_PARTIAL_GEOMETRY_H

#include <Eigen/Dense>
#include <rmpcpp/core/state.h>
#include <rmpcpp/core/geometry_base.h>
#include <cmath>

namespace rmpcpp
{

    /**
     * @brief PartialGeometry class for mapping between a task space (dim_x) and configuration space (dim_q).
     * Used when the task space has fewer dimensions than the configuration space.
     * @tparam dim_x Dimension of the task space.
     * @tparam dim_q Dimension of the configuration space.
     */
    template <int dim_x, int dim_q>
    class PartialGeometry : public rmpcpp::GeometryBase<dim_x, dim_q>
    {
    public:
        // Type aliases for task and configuration spaces
        using StateX = State<dim_x>;
        using StateQ = State<dim_q>;
        using J_phi = Eigen::Matrix<double, dim_x, dim_q>;

        /**
         * @brief Constructor that takes a static Jacobian.
         * @param j_static The static Jacobian matrix for the mapping.
         */
        explicit PartialGeometry(const J_phi &j_static) : j_static_(j_static) {}

        /**
         * @brief Default constructor with zero Jacobian.
         */
        PartialGeometry()
        {
            j_static_.setZero();
        }

        /**
         * @brief Computes the Jacobian matrix at a given configuration state.
         * @param state Configuration space state (not used if Jacobian is static).
         * @return The Jacobian matrix mapping configuration space to task space.
         */
        J_phi J(const StateX &state) const override
        {
            return j_static_; // Static Jacobian, state is unused
        }
        /**
         * @brief Converts a configuration space state to task space.
         * @param q Configuration space state [x, y, θ, ...].
         * @return Task space state (e.g., [x, y] for dim_x = 2).
         */
        StateX convertToX(const StateQ &q) const override
        {
            StateX x_state;
            x_state.pos_ = j_static_ * q.pos_; // Use pos_ for position transformation
            x_state.vel_ = j_static_ * q.vel_; // Transform velocity
            return x_state;
        }

        /**
         * @brief Converts a task space state back to configuration space.
         * Uses the pseudo-inverse of the Jacobian to map back (least-squares solution).
         * @param x Task space state.
         * @return Configuration space state.
         */
        StateQ convertToQ(const StateX &x) const override
        {
            // robust pseudo-inverse:
            Eigen::CompleteOrthogonalDecomposition<J_phi> cod(j_static_);

            auto j_pinv = cod.pseudoInverse();

            StateQ q_state;

            q_state.pos_ = j_pinv * x.pos_; // Use pos_ for position transformation
            q_state.vel_ = j_pinv * x.vel_; // Transform velocity as well
            return q_state;
        }

    private:
        J_phi j_static_; // Static Jacobian matrix for the mapping
    };

    /**
     * @brief Represents a state in SE(3) configuration space (3D position + 3D orientation).
     * Includes position, orientation (quaternion), linear velocity, and angular velocity.
     */
    class SE3State : public rmpcpp::State<3>
    {
    public:
        using Vector3 = Eigen::Vector3d;
        using Quaternion = Eigen::Quaterniond;

        // Default constructor
        SE3State() : State<3>(), q_(Quaternion::Identity()), w_(Vector3::Zero()), dw_(Vector3::Zero()) {}

        /**
         * @brief Constructor with position and orientation.
         * @param pos 3D position [x, y, z].
         * @param q Quaternion representing 3D orientation.
         * @param vel Linear velocity [vx, vy, vz].
         * @param w Angular velocity [wx, wy, wz].
         */
        SE3State(const Vector3 &pos, const Quaternion &q,
                 const Vector3 &vel = Vector3::Zero(), const Vector3 &w = Vector3::Zero(),
                 const Vector3 &acc = Vector3::Zero(), const Vector3 &dw = Vector3::Zero())
            : State<3>(pos, vel, acc), q_(q), w_(w), dw_(dw)
        {
            q_.normalize(); // Ensure quaternion is normalized
        }
        // Getters
        const Vector3 &pos() const { return pos_; }
        const Quaternion &q() const { return q_; }
        const Vector3 &vel() const { return vel_; }
        const Vector3 &w() const { return w_; }
        const Vector3 &a() const { return acc_; }
        const Vector3 &dw() const { return dw_; }
        // Setters
        void setPos(const Vector3 &pos) { pos_ = pos; }
        void setOrientation(const Quaternion &q)
        {
            q_ = q;
            q_.normalize();
        }
        void setVel(const Vector3 &vel) { vel_ = vel; }
        void setAngularVel(const Vector3 &w) { w_ = w; }
        void setAcc(const Vector3 &a) { acc_ = a; }
        void setAngularAcc(const Vector3 &dw) { dw_ = dw; }

    private:
        Quaternion q_; // Quaternion for 3D orientation
        Vector3 w_;    // Angular velocity [wx, wy, wz]
        Vector3 dw_;   // Angular acceleration [dwx, dwy, dwz]
    };

} // namespace rmpcpp

#endif // RMPCPP_GEOMETRY_PARTIAL_GEOMETRY_H