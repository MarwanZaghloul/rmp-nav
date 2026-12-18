// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#ifndef RMP_PLANNER_ROS_PLANNER_SERVER_H_
#define RMP_PLANNER_ROS_PLANNER_SERVER_H_

#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <rmpcpp/core/space.h>
#include <rmpcpp/core/state.h>
#include <rmpcpp/eval/trapezoidal_integrator.h>
#include <rmpcpp/geometry/partial_geometry.h>
#include <rmp_explore_planner/geometry.h>
#include <rmp_explore_planner/policies/goal_policy.h>
#include <rmp_explore_planner/policies/goal_policy_parameters.h>
#include <rmp_explore_planner/policies/obstacle_avoidance_policy.h>
#include <rmp_explore_planner/policies/obstacle_policy_tuning.h>
#include <rmp_explore_planner/policies/yaw_policy.h>
#include <rmp_explore_planner/policies/yaw_policy_parameters.h>
#include <rmp_msgs/msg/obstacle_cells.hpp>

namespace rmp_planner_ros
{
    using TrapezoidalIntegrator = rmpcpp::TrapezoidalIntegrator<rmpcpp::PolicyBase<rmpcpp::Space<3>>, rmpcpp::GeometryBase<3, 3>>;
    using Vector3D = Eigen::Matrix<float, 3, 1>;

    /// Planner configuration, loaded from ROS parameters.
    struct PlannerConfig
    {
        std::string robot_state_topic;
        std::string twist_command_topic;
        float tf_lookup_delay = 0.05f;        // [s]
        float tf_lookup_retry_period = 0.02f; // [s]
        float tf_lookup_max_time = 0.25f;     // [s]
        float control_period = 0.02f;         // [s]
        float integrator_step_size = 0.005f;  // [s]
        double lookahead_distance = 1.5;      // Look-ahead point for obstacle avoidance [m]
        double max_linear_speed = 2.0;        // [m/s]
        double max_angular_speed = 0.5;       // [rad/s]
        bool turn_in_place_when_goal_behind = true;
        double turn_in_place_yaw_threshold_rad = 1.2;
        int publish_debug_visuals_every_n_iterations = 20;
        float goal_policy_marker_scale = 0.1f;
        float yaw_policy_marker_scale = 0.1f;
        float map_obstacles_policy_marker_scale = 0.1f;
        rmp_explore_planner::GoalPolicyParams goal_policy_params;
        rmp_explore_planner::YawPolicyParams yaw_policy_params;
        rmp_explore_planner::ObstaclePolicyTuning map_obstacles_policy_params;

        bool isValid(const rclcpp::Logger &logger, bool verbose = true) const;
    };

    /**
     * @brief Reactive RMP local planner for a differential-drive robot.
     *
     * Combines a goal attractor, a heading policy and a multi-resolution
     * obstacle avoidance policy (evaluated at a look-ahead point) in the
     * robot's SE(2) body frame, integrates the resulting acceleration under
     * the non-holonomic constraint and publishes a velocity command.
     *
     * Subscriptions: <robot_state_topic> (nav_msgs/Odometry)
     *                /way_point (geometry_msgs/PointStamped, map frame)
     *                /wavemap_obstacles (rmp_msgs/ObstacleCells, sensor frame)
     * Publications:  <twist_command_topic> (geometry_msgs/TwistStamped)
     *                /policy (visualization_msgs/MarkerArray)
     */
    class RmpPlannerNode : public rclcpp::Node
    {
    public:
        RmpPlannerNode(const rclcpp::NodeOptions &options, const std::string &map_frame);
        ~RmpPlannerNode() override = default;

        void startPlanningAsync();
        void stopPlanningAsync();

    private:
        PlannerConfig config_;
        const std::string map_frame_;

        // Policies
        rmp_explore_planner::GoalPolicy goal_policy_;
        rmp_explore_planner::YawPolicy yaw_policy_;
        rmp_explore_planner::ObstacleAvoidancePolicy map_obstacles_policy_;

        // Asynchronous planning loop
        std::atomic<bool> continue_async_planning_{false};
        std::thread async_planning_thread_;
        void asyncPlanningLoop();
        void evaluateAndPublishPolicy();
        int debug_visual_counter_ = 0;

        // Callbacks
        void robotStateCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
        void goalCallback(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg);
        void obstacleCellsCallback(const rmp_msgs::msg::ObstacleCells::SharedPtr msg);

        // ROS interfaces
        void declareAndLoadParameters();
        void subscribeToTopics();
        void advertiseTopics();
        bool waitForTransform(const std::string &to_frame_id, const std::string &from_frame_id,
                              const rclcpp::Time &frame_timestamp);

        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr robot_state_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
        rclcpp::Subscription<rmp_msgs::msg::ObstacleCells>::SharedPtr obstacle_cells_sub_;
        rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr policy_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_pub_;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

        // Shared state
        struct
        {
            std::optional<rmpcpp::SE3State> data;
            uint64_t time = 0u;
            std::mutex mutex;
        } robot_state_;

        std::optional<Eigen::Vector3f> goal_position_; // Map frame
        std::mutex goal_mutex_;
        std::mutex config_mutex_;

        /// Converts the SE(3) state to the SE(2) body-frame state [x, y, yaw].
        rmpcpp::State<3> convertSE3ToSE2BodyFrame(const rmpcpp::SE3State &se3_state)
        {
            auto se2_state = rmpcpp::SE3toSE2(se3_state);

            Eigen::Quaterniond q = se3_state.q();
            double yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));

            // Velocities are already expressed in the body (sensor) frame.
            Eigen::Vector3d v_body = se3_state.vel();
            se2_state.pos_.z() = yaw;
            se2_state.vel_.x() = v_body.x();
            se2_state.vel_.y() = v_body.y();
            se2_state.vel_.z() = se3_state.w().z();

            return se2_state;
        }
    };

} // namespace rmp_planner_ros

#endif // RMP_PLANNER_ROS_PLANNER_SERVER_H_
