/**
 * This file is part of RMPCPP
 *
 * Copyright (C) 2020 Michael Pantic <mpantic at ethz dot ch>
 *
 * RMPCPP is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * RMPCPP is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with RMPCPP. If not, see <http://www.gnu.org/licenses/>.
 *
 * Modified for RMP-Nav: the integration step enforces the non-holonomic
 * constraint of a differential-drive robot (see step()).
 */

#ifndef RMPCPP_EVAL_INTEGRATOR_H
#define RMPCPP_EVAL_INTEGRATOR_H

#include <rmpcpp/core/geometry_base.h>
#include <rmpcpp/core/policy_value.h>

#include <cmath>
#include <type_traits>

namespace rmpcpp
{

  /**
   * Trapezoidal integrator for an SE(2) configuration state [x, y, yaw].
   *
   * \tparam TPolicy   Policy type the integrator is used with.
   * \tparam TGeometry Geometry on which the integrator operates.
   *                   Has to be inherited from GeometryBase.
   */
  template <class TPolicy, class TGeometry>
  class TrapezoidalIntegrator
  {
  public:
    static_assert(
        std::is_base_of<GeometryBase<TGeometry::K, TGeometry::D>,
                        TGeometry>::value,
        "Geometry must inherit from GeometryBase with correct dimensionality");

    using Vector_q = typename TGeometry::VectorQ;
    using Matrix_q = typename TGeometry::MatrixQ;
    using StateQ = typename TGeometry::StateQ;

    TrapezoidalIntegrator() {}
    TrapezoidalIntegrator(const StateQ &initial_state, double step_size)
        : dt_(step_size), current_pos_(initial_state.pos_), current_vel_(initial_state.vel_)
    {
      last_acc_ = Vector_q::Zero();
      last_metric_ = Matrix_q::Zero();
    }

    /**
     * Advance the state by one step of size dt using the given acceleration.
     *
     * The velocity is first integrated without constraints and then projected
     * onto the current heading (non-holonomic constraint of a
     * differential-drive robot). The sign of the projection is preserved, so a
     * negative value corresponds to reversing. The yaw rate is unconstrained.
     */
    void step(const Vector_q &force)
    {
      // 1. Trapezoidal integration (unconstrained)
      Vector_q acc_a = last_acc_;
      Vector_q vel_a = current_vel_;
      Vector_q acc_b = force; // Force treated as acceleration (unit mass)

      Vector_q vel_b = vel_a + dt_ * (acc_a + acc_b) / 2.0;

      // 2. Non-holonomic constraint: project velocity onto the heading vector
      double yaw = current_pos_.z();
      double cos_yaw = std::cos(yaw);
      double sin_yaw = std::sin(yaw);

      double signed_speed = vel_b.x() * cos_yaw + vel_b.y() * sin_yaw;

      Vector_q vel_constrained = Vector_q::Zero();
      vel_constrained.x() = signed_speed * cos_yaw;
      vel_constrained.y() = signed_speed * sin_yaw;
      vel_constrained.z() = vel_b.z();

      // 3. Position integration
      Vector_q dist_increment = dt_ * (vel_a + vel_constrained) / 2.0;
      current_pos_ += dist_increment;

      // 4. State update
      last_acc_ = acc_b;
      current_vel_ = vel_constrained;
    }

    Vector_q getPos() const { return current_pos_; }
    Vector_q getVel() const { return current_vel_; }
    Vector_q getAcc() const { return last_acc_; }
    Matrix_q getMetric() const { return last_metric_; }

  private:
    double dt_{0.0};
    Vector_q current_pos_{Vector_q::Zero()};
    Vector_q current_vel_{Vector_q::Zero()};
    Vector_q last_acc_{Vector_q::Zero()};
    Matrix_q last_metric_{Matrix_q::Zero()};
  };

} // namespace rmpcpp

#endif // RMPCPP_EVAL_INTEGRATOR_H
