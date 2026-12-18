// SPDX-License-Identifier: GPL-3.0-or-later
// Unit tests for the RMP-Nav policies, geometries and integrator.

#include <cmath>
#include <memory>

#include <gtest/gtest.h>

#include <rmpcpp/core/geometry_base.h>
#include <rmpcpp/core/policy_base.h>
#include <rmpcpp/core/space.h>
#include <rmpcpp/eval/trapezoidal_integrator.h>
#include <rmp_explore_planner/geometry.h>
#include <rmp_explore_planner/policies/goal_policy.h>
#include <rmp_explore_planner/policies/obstacle_avoidance_policy.h>
#include <rmp_explore_planner/policies/parallelized_policy.h>
#include <rmp_explore_planner/policies/yaw_policy.h>

namespace
{
using rmp_explore_planner::GoalPolicy;
using rmp_explore_planner::GoalPolicyParams;
using rmp_explore_planner::ObstacleAvoidancePolicy;
using rmp_explore_planner::ObstaclePolicyTuning;
using rmp_explore_planner::ParallelizedPolicy;
using rmp_explore_planner::YawPolicy;
using rmp_explore_planner::YawPolicyParams;

using Integrator = rmpcpp::TrapezoidalIntegrator<rmpcpp::PolicyBase<rmpcpp::Space<3>>,
                                                 rmpcpp::GeometryBase<3, 3>>;

constexpr double kTol = 1e-9;

double softmax(double z, double c)
{
  return z + c * std::log(1.0 + std::exp(-2.0 * c * z));
}

GoalPolicyParams goalParams()
{
  GoalPolicyParams p;
  p.alpha = 50.0f;
  p.beta = 40.0f;
  p.c = 0.5f;
  p.a = 100.0f;
  p.disable_attractor_near_goal = true;
  return p;
}

YawPolicyParams yawParams()
{
  YawPolicyParams p;
  p.alpha = 15.0f;
  p.beta = 10.0f;
  p.c = 0.5f;
  p.a = 15.0f;
  p.angle_forward = 0.0f;
  return p;
}

ObstaclePolicyTuning obstacleTuning()
{
  ObstaclePolicyTuning t;
  t.r = 5.0f;
  t.eta_rep = 50.0f;
  t.eta_damp = 140.0f;
  t.nu_damp = 2.5f;
  t.enable_damper = true;
  t.enable_repulsor = true;
  return t;
}

// ---------------------------------------------------------------- Parameters

TEST(PolicyParams, RejectsNonPositiveGains)
{
  GoalPolicyParams goal = goalParams();
  EXPECT_TRUE(goal.isValid(false));
  goal.alpha = 0.0f;
  EXPECT_FALSE(goal.isValid(false));

  YawPolicyParams yaw = yawParams();
  EXPECT_TRUE(yaw.isValid(false));
  yaw.c = -1.0f;
  EXPECT_FALSE(yaw.isValid(false));

  ObstaclePolicyTuning obs = obstacleTuning();
  EXPECT_TRUE(obs.isValid(false));
  obs.r = 0.0f;
  EXPECT_FALSE(obs.isValid(false));
}

// ---------------------------------------------------------------- Goal policy

TEST(GoalPolicy, AttractsTowardsGoalInPlane)
{
  GoalPolicy policy(goalParams());
  policy.setTarget(Eigen::Vector3d(3.0, 4.0, 7.0));

  rmpcpp::State<3> state;  // at origin, at rest
  const auto value = policy.evaluateAt(state);

  // The z component of the error is ignored.
  EXPECT_NEAR(value.f_.z(), 0.0, kTol);
  // Direction towards the goal.
  EXPECT_NEAR(value.f_.x() / value.f_.head<2>().norm(), 0.6, 1e-9);
  EXPECT_NEAR(value.f_.y() / value.f_.head<2>().norm(), 0.8, 1e-9);
  // Magnitude: alpha * |e| / h(|e|) (attenuation saturates at 1 for |e| >= 1).
  EXPECT_NEAR(value.f_.norm(), 50.0 * 5.0 / softmax(5.0, 0.5), 1e-9);
  // Isotropic metric A = a * I.
  EXPECT_TRUE(value.A_.isApprox(100.0 * Eigen::Matrix3d::Identity()));
}

TEST(GoalPolicy, AttenuatesNearGoalWithLowerBound)
{
  GoalPolicy policy(goalParams());
  policy.setTarget(Eigen::Vector3d(0.1, 0.0, 0.0));

  rmpcpp::State<3> state;
  const auto value = policy.evaluateAt(state);

  // |e| = 0.1 < 0.3, so alpha is scaled by the lower bound 0.3.
  EXPECT_NEAR(value.f_.x(), 0.3 * 50.0 * 0.1 / softmax(0.1, 0.5), 1e-9);
  EXPECT_NEAR(value.f_.y(), 0.0, kTol);
}

TEST(GoalPolicy, DampsVelocityAtGoal)
{
  GoalPolicy policy(goalParams());
  policy.setTarget(Eigen::Vector3d::Zero());

  rmpcpp::State<3> state;
  state.vel_ = Eigen::Vector3d(1.0, -0.5, 0.0);
  const auto value = policy.evaluateAt(state);

  EXPECT_TRUE(value.f_.isApprox(-40.0 * state.vel_));
}

// ---------------------------------------------------------------- Yaw policy

TEST(YawPolicy, TurnsTowardsTargetBearing)
{
  YawPolicy policy(yawParams());
  policy.setTarget(Eigen::Vector3d(0.0, 1.0, 0.0));

  rmpcpp::State<3> state;  // [x, y, yaw] = 0
  const auto value = policy.evaluateAt(state);

  const double err = M_PI / 2.0;
  EXPECT_NEAR(value.f_.x(), 0.0, kTol);
  EXPECT_NEAR(value.f_.y(), 0.0, kTol);
  EXPECT_NEAR(value.f_.z(), 15.0 * err / softmax(err, 0.5), 1e-9);

  // Metric acts on the yaw axis only.
  Eigen::Matrix3d expected_A = Eigen::Matrix3d::Zero();
  expected_A(2, 2) = 15.0;
  EXPECT_TRUE(value.A_.isApprox(expected_A));
}

TEST(YawPolicy, WrapsHeadingErrorToShortestRotation)
{
  YawPolicy policy(yawParams());
  // Target slightly to the right of straight behind the robot.
  policy.setTarget(Eigen::Vector3d(-1.0, -0.01, 0.0));

  rmpcpp::State<3> state;
  const auto value = policy.evaluateAt(state);

  // Bearing is just above -pi, so the shortest rotation is clockwise.
  EXPECT_LT(value.f_.z(), 0.0);
}

// ---------------------------------------------------------------- Geometry

TEST(Geometry, LookaheadPointJacobianAndState)
{
  const double L = 1.5;
  rmpcpp::BodyToLookaheadPoint geometry(L);

  rmpcpp::State<3> q;
  q.pos_ = Eigen::Vector3d(1.0, 2.0, M_PI / 2.0);
  q.vel_ = Eigen::Vector3d(0.4, 0.0, 0.2);

  const auto x = geometry.convertToX(q);
  EXPECT_NEAR(x.pos_.x(), 1.0, 1e-12);
  EXPECT_NEAR(x.pos_.y(), 2.0 + L, 1e-12);
  EXPECT_NEAR(x.vel_.x(), 0.4, 1e-12);
  EXPECT_NEAR(x.vel_.y(), L * 0.2, 1e-12);

  Eigen::Matrix<double, 2, 3> expected_J;
  expected_J << 1.0, 0.0, 0.0,
                0.0, 1.0, L;
  EXPECT_TRUE(geometry.J(x).isApprox(expected_J));
}

TEST(Geometry, LateralLookaheadForceBecomesYawTorque)
{
  const double L = 1.5;
  rmpcpp::BodyToLookaheadPoint geometry(L);

  rmpcpp::State<2> x;
  const rmpcpp::PolicyValue<2> lateral_push(Eigen::Vector2d(0.0, 1.0),
                                            Eigen::Matrix2d::Identity());
  const auto pulled = geometry.at(x).pull(lateral_push);

  // The pulled policy must reproduce the task-space acceleration: J * f_q = f_x.
  const Eigen::Vector2d reproduced = geometry.J(x) * pulled.f_;
  EXPECT_NEAR(reproduced.x(), 0.0, 1e-9);
  EXPECT_NEAR(reproduced.y(), 1.0, 1e-9);
  // ... and a lateral push at the look-ahead point produces a yaw component.
  EXPECT_GT(std::abs(pulled.f_.z()), 0.0);
}

TEST(Geometry, R3toSE2IsIdentity)
{
  rmpcpp::R3toSE2 geometry;
  rmpcpp::State<3> state;
  const rmpcpp::PolicyValue<3> value(Eigen::Vector3d(1.0, 2.0, 3.0),
                                     2.0 * Eigen::Matrix3d::Identity());
  const auto pulled = geometry.at(state).pull(value);
  EXPECT_TRUE(pulled.f_.isApprox(value.f_));
  EXPECT_TRUE(pulled.A_.isApprox(value.A_));
}

// ---------------------------------------------------------------- Integrator

TEST(Integrator, EnforcesNonHolonomicConstraint)
{
  rmpcpp::State<3> start;  // yaw = 0, at rest
  Integrator integrator(start, 0.01);

  // A purely lateral acceleration cannot move a differential-drive robot.
  integrator.step(Eigen::Vector3d(0.0, 10.0, 0.0));
  EXPECT_NEAR(integrator.getVel().x(), 0.0, kTol);
  EXPECT_NEAR(integrator.getVel().y(), 0.0, kTol);
}

TEST(Integrator, IntegratesForwardAndReverseAlongHeading)
{
  const double dt = 0.01;
  rmpcpp::State<3> start;
  start.pos_ = Eigen::Vector3d(0.0, 0.0, M_PI / 2.0);  // facing +y

  Integrator forward(start, dt);
  forward.step(Eigen::Vector3d(0.0, 4.0, 0.0));
  // Trapezoidal rule from rest: v = dt * (0 + a) / 2.
  EXPECT_NEAR(forward.getVel().x(), 0.0, 1e-12);
  EXPECT_NEAR(forward.getVel().y(), dt * 4.0 / 2.0, 1e-12);

  Integrator reverse(start, dt);
  reverse.step(Eigen::Vector3d(0.0, -4.0, 0.0));
  EXPECT_LT(reverse.getVel().y(), 0.0);  // sign preserved: reversing
}

TEST(Integrator, YawRateIsUnconstrained)
{
  const double dt = 0.01;
  rmpcpp::State<3> start;
  Integrator integrator(start, dt);
  integrator.step(Eigen::Vector3d(0.0, 0.0, 2.0));
  EXPECT_NEAR(integrator.getVel().z(), dt * 2.0 / 2.0, 1e-12);
  EXPECT_NEAR(integrator.getPos().z(), dt * (0.0 + dt * 2.0 / 2.0) / 2.0, 1e-12);
}

// ---------------------------------------------------------------- Obstacle policies

TEST(ParallelizedPolicy, RepelsFromObstacleWithinRadius)
{
  ParallelizedPolicy policy(obstacleTuning());
  policy.updateObstacles({Eigen::Vector3f(2.0f, 0.0f, 0.5f)});

  rmpcpp::State<2> point;  // at origin, at rest
  const auto value = policy.evaluateAt(point);

  EXPECT_LT(value.f_.x(), 0.0);  // pushed away from the obstacle
  EXPECT_NEAR(value.f_.y(), 0.0, 1e-9);
  // Metric is stronger along the obstacle direction.
  EXPECT_GT(value.A_(0, 0), value.A_(1, 1));
}

TEST(ParallelizedPolicy, IgnoresObstaclesOutsideHeightBandOrRadius)
{
  ParallelizedPolicy policy(obstacleTuning());
  policy.updateObstacles({Eigen::Vector3f(2.0f, 0.0f, 1.0f),     // above the band
                          Eigen::Vector3f(2.0f, 0.0f, 0.0f),     // below the band
                          Eigen::Vector3f(10.0f, 0.0f, 0.5f)});  // beyond the radius

  rmpcpp::State<2> point;
  const auto value = policy.evaluateAt(point);

  EXPECT_NEAR(value.f_.norm(), 0.0, kTol);
  EXPECT_TRUE(value.A_.isApprox(1e-3 * Eigen::Matrix2d::Identity()));
}

TEST(ParallelizedPolicy, DamperOnlyActsWhenApproaching)
{
  ObstaclePolicyTuning tuning = obstacleTuning();
  tuning.enable_repulsor = false;
  ParallelizedPolicy policy(tuning);
  policy.updateObstacles({Eigen::Vector3f(2.0f, 0.0f, 0.5f)});

  rmpcpp::State<2> approaching;
  approaching.vel_ = Eigen::Vector2d(1.0, 0.0);
  EXPECT_LT(policy.evaluateAt(approaching).f_.x(), 0.0);

  rmpcpp::State<2> receding;
  receding.vel_ = Eigen::Vector2d(-1.0, 0.0);
  EXPECT_NEAR(policy.evaluateAt(receding).f_.norm(), 0.0, kTol);
}

TEST(ObstacleAvoidancePolicy, ReturnsZeroWithoutObstacles)
{
  ObstacleAvoidancePolicy policy(obstacleTuning());
  EXPECT_FALSE(policy.isReady());

  rmpcpp::State<2> point;
  const auto value = policy.evaluateAt(point);
  EXPECT_NEAR(value.f_.norm(), 0.0, kTol);
  EXPECT_NEAR(value.A_.norm(), 0.0, kTol);
}

TEST(ObstacleAvoidancePolicy, RepelsFromObstacleCells)
{
  ObstacleAvoidancePolicy policy(obstacleTuning());

  auto cells = std::make_shared<rmp_msgs::msg::ObstacleCells>();
  cells->cell_widths = {0.4f};
  geometry_msgs::msg::Point center;
  center.x = 2.0;
  center.y = 0.0;
  center.z = 0.5;
  cells->centers.push_back(center);
  cells->level_indices.push_back(0);
  policy.setObstacleCells(cells);
  EXPECT_TRUE(policy.isReady());

  rmpcpp::State<2> point;
  const auto value = policy.evaluateAt(point);
  EXPECT_LT(value.f_.x(), 0.0);
  EXPECT_NEAR(value.f_.y(), 0.0, 1e-9);
}

}  // namespace
