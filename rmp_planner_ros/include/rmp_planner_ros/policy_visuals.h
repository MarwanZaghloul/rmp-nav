// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. RViz markers for the planner's policy forces.

#ifndef RMP_PLANNER_ROS_POLICY_VISUALS_H_
#define RMP_PLANNER_ROS_POLICY_VISUALS_H_

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <Eigen/Geometry>

namespace policy_visuals
{
    using Vector = Eigen::Matrix<float, 3, 1>;

    visualization_msgs::msg::Marker generateClearingMarker();

    visualization_msgs::msg::Marker robotPositionToMarker(
        const Vector &robot_position, const std::string &world_frame);

    visualization_msgs::msg::Marker goalPositionToMarker(
        const Vector &goal_position, const std::string &world_frame);

    visualization_msgs::msg::Marker commandToMarker(
        const Vector &robot_position,
        const Vector &command,
        const std::string &world_frame,
        const std::string &ns, float r, float g, float b);

} // namespace policy_visuals

#endif // RMP_PLANNER_ROS_POLICY_VISUALS_H_
