// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <rmp_planner_ros/policy_visuals.h>

#include <cmath>

namespace policy_visuals
{

    visualization_msgs::msg::Marker robotPositionToMarker(
        const Vector &robot_position, const std::string &world_frame)
    {
        visualization_msgs::msg::Marker marker;

        marker.header.frame_id = world_frame;
        marker.header.stamp = rclcpp::Clock().now();
        marker.ns = "robot";
        marker.id = 100;
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = robot_position.x();
        marker.pose.position.y = robot_position.y();
        marker.pose.position.z = robot_position.z();
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.6;
        marker.scale.y = 0.6;
        marker.scale.z = 0.4;
        marker.color.r = 1.0;
        marker.color.a = 1.0;

        return marker;
    }

    visualization_msgs::msg::Marker goalPositionToMarker(
        const Vector &goal_position, const std::string &world_frame)
    {
        visualization_msgs::msg::Marker marker;

        marker.header.frame_id = world_frame;
        marker.header.stamp = rclcpp::Clock().now();
        marker.ns = "goal";
        marker.id = 100;
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = goal_position.x();
        marker.pose.position.y = goal_position.y();
        marker.pose.position.z = goal_position.z();
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.4;
        marker.scale.y = 0.4;
        marker.scale.z = 0.4;
        marker.color.g = 1.0;
        marker.color.a = 1.0;

        return marker;
    }

    visualization_msgs::msg::Marker commandToMarker(
        const Vector &robot_position,
        const Vector &command,
        const std::string &world_frame,
        const std::string &ns, float r, float g, float b)
    {
        visualization_msgs::msg::Marker marker;

        // Orientation aligning the arrow (unit x) with the command vector
        Eigen::Vector3f command_vec(command.x(), command.y(), command.z());
        Eigen::Vector3f unit_x(1.0f, 0.0f, 0.0f);
        Eigen::Quaternionf q = Eigen::Quaternionf::FromTwoVectors(unit_x, command_vec.normalized());

        marker.header.frame_id = world_frame;
        marker.header.stamp = rclcpp::Clock().now();
        marker.ns = ns;
        marker.id = 100;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = robot_position.x();
        marker.pose.position.y = robot_position.y();
        marker.pose.position.z = robot_position.z();
        marker.pose.orientation.x = q.x();
        marker.pose.orientation.y = q.y();
        marker.pose.orientation.z = q.z();
        marker.pose.orientation.w = q.w();
        marker.scale.x = command_vec.norm();
        marker.scale.y = 0.2;
        marker.scale.z = 0.2;
        marker.color.r = r;
        marker.color.g = g;
        marker.color.b = b;
        marker.color.a = 1.0;

        return marker;
    }

    visualization_msgs::msg::Marker generateClearingMarker()
    {
        visualization_msgs::msg::Marker marker;

        marker.header.frame_id = "";
        marker.header.stamp = rclcpp::Clock().now();
        marker.ns = "clearing";
        marker.id = 0;
        marker.action = visualization_msgs::msg::Marker::DELETEALL;
        marker.pose.orientation.w = 1.0;

        return marker;
    }

} // namespace policy_visuals
