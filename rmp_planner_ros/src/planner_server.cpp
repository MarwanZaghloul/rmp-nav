// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <rmp_planner_ros/planner_server.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rmpcpp/core/policy_value.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <rmp_planner_ros/param_validation.h>
#include <rmp_planner_ros/policy_visuals.h>

namespace rmp_planner_ros
{
    namespace
    {
        constexpr int kWarnThrottleMs = 1000;
        // Body frame in which the planner operates.
        constexpr char kSensorFrame[] = "sensor";
        // Frame id of the published velocity command.
        constexpr char kVehicleFrame[] = "vehicle";
    } // namespace

    bool PlannerConfig::isValid(const rclcpp::Logger &logger, bool verbose) const
    {
        bool valid = true;
        valid &= isParamNotEqual(robot_state_topic, "", verbose, "robot_state_topic", logger);
        valid &= isParamNotEqual(twist_command_topic, "", verbose, "twist_command_topic", logger);
        valid &= isParamGreater(control_period, 0.0f, verbose, "control_period", logger);
        valid &= isParamGreater(integrator_step_size, 0.0f, verbose, "integrator_step_size", logger);
        valid &= isParamGreater(tf_lookup_delay, 0.0f, verbose, "tf_lookup_delay", logger);
        valid &= isParamGreater(tf_lookup_retry_period, 0.0f, verbose, "tf_lookup_retry_period", logger);
        valid &= isParamGreater(tf_lookup_max_time, 0.0f, verbose, "tf_lookup_max_time", logger);
        valid &= isParamGreater(lookahead_distance, 0.0, verbose, "lookahead_distance", logger);
        valid &= isParamGreater(max_linear_speed, 0.0, verbose, "max_linear_speed", logger);
        valid &= isParamGreater(max_angular_speed, 0.0, verbose, "max_angular_speed", logger);
        valid &= isParamTrue(goal_policy_params.isValid(false), verbose, "goal_policy_params", logger);
        valid &= isParamTrue(yaw_policy_params.isValid(false), verbose, "yaw_policy_params", logger);
        valid &= isParamTrue(map_obstacles_policy_params.isValid(false), verbose, "map_obstacles_policy_params", logger);
        valid &= isParamGreaterEqual(publish_debug_visuals_every_n_iterations, 1, verbose, "publish_debug_visuals_every_n_iterations", logger);
        valid &= isParamGreater(goal_policy_marker_scale, 0.0f, verbose, "goal_policy_marker_scale", logger);
        valid &= isParamGreater(yaw_policy_marker_scale, 0.0f, verbose, "yaw_policy_marker_scale", logger);
        valid &= isParamGreater(map_obstacles_policy_marker_scale, 0.0f, verbose, "map_obstacles_policy_marker_scale", logger);
        return valid;
    }

    RmpPlannerNode::RmpPlannerNode(const rclcpp::NodeOptions &options, const std::string &map_frame)
        : rclcpp::Node("rmp_explore_planner", options), map_frame_(map_frame)
    {
        declareAndLoadParameters();

        goal_policy_.setPolicyParams(config_.goal_policy_params);
        yaw_policy_.setPolicyParams(config_.yaw_policy_params);
        map_obstacles_policy_.setTuning(config_.map_obstacles_policy_params);

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        subscribeToTopics();
        advertiseTopics();

        // Runtime reconfiguration of the policy parameters
        auto parameter_callback = [this](const std::vector<rclcpp::Parameter> &parameters) -> rcl_interfaces::msg::SetParametersResult
        {
            std::scoped_lock lock(config_mutex_);
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            result.reason = "Parameters updated successfully";

            for (const auto &param : parameters)
            {
                if (param.get_name() == "goal_policy_params.alpha")
                    config_.goal_policy_params.alpha = static_cast<float>(param.as_double());
                else if (param.get_name() == "goal_policy_params.beta")
                    config_.goal_policy_params.beta = static_cast<float>(param.as_double());
                else if (param.get_name() == "goal_policy_params.c")
                    config_.goal_policy_params.c = static_cast<float>(param.as_double());
                else if (param.get_name() == "goal_policy_params.a")
                    config_.goal_policy_params.a = static_cast<float>(param.as_double());
                else if (param.get_name() == "goal_policy_params.disable_attractor_near_goal")
                    config_.goal_policy_params.disable_attractor_near_goal = param.as_bool();
                else if (param.get_name() == "yaw_policy_params.alpha")
                    config_.yaw_policy_params.alpha = static_cast<float>(param.as_double());
                else if (param.get_name() == "yaw_policy_params.beta")
                    config_.yaw_policy_params.beta = static_cast<float>(param.as_double());
                else if (param.get_name() == "yaw_policy_params.c")
                    config_.yaw_policy_params.c = static_cast<float>(param.as_double());
                else if (param.get_name() == "yaw_policy_params.a")
                    config_.yaw_policy_params.a = static_cast<float>(param.as_double());
                else if (param.get_name() == "yaw_policy_params.angle_forward")
                    config_.yaw_policy_params.angle_forward = static_cast<float>(param.as_double());
                else if (param.get_name() == "map_obstacles_policy_params.r")
                    config_.map_obstacles_policy_params.r = static_cast<float>(param.as_double());
                else if (param.get_name() == "map_obstacles_policy_params.eta_rep")
                    config_.map_obstacles_policy_params.eta_rep = static_cast<float>(param.as_double());
                else if (param.get_name() == "map_obstacles_policy_params.eta_damp")
                    config_.map_obstacles_policy_params.eta_damp = static_cast<float>(param.as_double());
                else if (param.get_name() == "map_obstacles_policy_params.enable_damper")
                    config_.map_obstacles_policy_params.enable_damper = param.as_bool();
                else if (param.get_name() == "map_obstacles_policy_params.enable_repulsor")
                    config_.map_obstacles_policy_params.enable_repulsor = param.as_bool();
                else if (param.get_name() == "turn_in_place_when_goal_behind")
                    config_.turn_in_place_when_goal_behind = param.as_bool();
                else if (param.get_name() == "turn_in_place_yaw_threshold_rad")
                    config_.turn_in_place_yaw_threshold_rad = param.as_double();
            }

            map_obstacles_policy_.setTuning(config_.map_obstacles_policy_params);
            map_obstacles_policy_.setUseMultiResolution(true);

            if (config_.goal_policy_params.isValid(false))
            {
                goal_policy_.setPolicyParams(config_.goal_policy_params);
            }
            else
            {
                result.successful = false;
                result.reason = "Invalid goal policy parameters";
            }
            if (config_.yaw_policy_params.isValid(false))
            {
                yaw_policy_.setPolicyParams(config_.yaw_policy_params);
            }
            else
            {
                result.successful = false;
                result.reason = "Invalid yaw policy parameters";
            }

            return result;
        };
        param_callback_handle_ = this->add_on_set_parameters_callback(parameter_callback);

        if (!config_.isValid(this->get_logger()))
        {
            RCLCPP_ERROR(this->get_logger(), "Invalid configuration. The planner may not function correctly.");
        }

        RCLCPP_INFO(this->get_logger(),
                    "RMP planner initialized (control period %.3f s, integrator step %.4f s, look-ahead %.2f m). "
                    "Commands on '%s'.",
                    config_.control_period, config_.integrator_step_size, config_.lookahead_distance,
                    config_.twist_command_topic.c_str());
    }

    void RmpPlannerNode::declareAndLoadParameters()
    {
        this->declare_parameter("robot_state_topic", "state_estimation");
        this->declare_parameter("twist_command_topic", "cmd_vel");
        this->declare_parameter("tf_lookup_delay", 0.05);
        this->declare_parameter("tf_lookup_retry_period", 0.02);
        this->declare_parameter("tf_lookup_max_time", 0.25);
        this->declare_parameter("control_period", 0.02);
        this->declare_parameter("integrator_step_size", 0.005);
        this->declare_parameter("lookahead_distance", 1.5);
        this->declare_parameter("max_linear_speed", 2.0);
        this->declare_parameter("max_angular_speed", 0.5);
        this->declare_parameter("turn_in_place_when_goal_behind", true);
        this->declare_parameter("turn_in_place_yaw_threshold_rad", 1.2);
        this->declare_parameter("publish_debug_visuals_every_n_iterations", 20);
        this->declare_parameter("goal_policy_marker_scale", 0.1);
        this->declare_parameter("yaw_policy_marker_scale", 0.1);
        this->declare_parameter("map_obstacles_policy_marker_scale", 0.1);
        this->declare_parameter("goal_policy_params.alpha", 20.0);
        this->declare_parameter("goal_policy_params.beta", 40.0);
        this->declare_parameter("goal_policy_params.c", 0.2);
        this->declare_parameter("goal_policy_params.a", 10.0);
        this->declare_parameter("goal_policy_params.disable_attractor_near_goal", true);
        this->declare_parameter("yaw_policy_params.alpha", 1.0);
        this->declare_parameter("yaw_policy_params.beta", 1.0);
        this->declare_parameter("yaw_policy_params.c", 0.2);
        this->declare_parameter("yaw_policy_params.a", 100.0);
        this->declare_parameter("yaw_policy_params.angle_forward", 0.0);
        this->declare_parameter("map_obstacles_policy_params.r", 2.0);
        this->declare_parameter("map_obstacles_policy_params.eta_rep", 15.0);
        this->declare_parameter("map_obstacles_policy_params.eta_damp", 20.0);
        this->declare_parameter("map_obstacles_policy_params.enable_damper", true);
        this->declare_parameter("map_obstacles_policy_params.enable_repulsor", true);

        config_.robot_state_topic = this->get_parameter("robot_state_topic").as_string();
        config_.twist_command_topic = this->get_parameter("twist_command_topic").as_string();
        config_.tf_lookup_delay = this->get_parameter("tf_lookup_delay").as_double();
        config_.tf_lookup_retry_period = this->get_parameter("tf_lookup_retry_period").as_double();
        config_.tf_lookup_max_time = this->get_parameter("tf_lookup_max_time").as_double();
        config_.control_period = this->get_parameter("control_period").as_double();
        config_.integrator_step_size = this->get_parameter("integrator_step_size").as_double();
        config_.lookahead_distance = this->get_parameter("lookahead_distance").as_double();
        config_.max_linear_speed = this->get_parameter("max_linear_speed").as_double();
        config_.max_angular_speed = this->get_parameter("max_angular_speed").as_double();
        config_.turn_in_place_when_goal_behind = this->get_parameter("turn_in_place_when_goal_behind").as_bool();
        config_.turn_in_place_yaw_threshold_rad = this->get_parameter("turn_in_place_yaw_threshold_rad").as_double();
        config_.publish_debug_visuals_every_n_iterations = this->get_parameter("publish_debug_visuals_every_n_iterations").as_int();
        config_.goal_policy_marker_scale = this->get_parameter("goal_policy_marker_scale").as_double();
        config_.yaw_policy_marker_scale = this->get_parameter("yaw_policy_marker_scale").as_double();
        config_.map_obstacles_policy_marker_scale = this->get_parameter("map_obstacles_policy_marker_scale").as_double();
        config_.goal_policy_params.alpha = this->get_parameter("goal_policy_params.alpha").as_double();
        config_.goal_policy_params.beta = this->get_parameter("goal_policy_params.beta").as_double();
        config_.goal_policy_params.c = this->get_parameter("goal_policy_params.c").as_double();
        config_.goal_policy_params.a = this->get_parameter("goal_policy_params.a").as_double();
        config_.goal_policy_params.disable_attractor_near_goal = this->get_parameter("goal_policy_params.disable_attractor_near_goal").as_bool();
        config_.yaw_policy_params.alpha = this->get_parameter("yaw_policy_params.alpha").as_double();
        config_.yaw_policy_params.beta = this->get_parameter("yaw_policy_params.beta").as_double();
        config_.yaw_policy_params.c = this->get_parameter("yaw_policy_params.c").as_double();
        config_.yaw_policy_params.a = this->get_parameter("yaw_policy_params.a").as_double();
        config_.yaw_policy_params.angle_forward = this->get_parameter("yaw_policy_params.angle_forward").as_double();
        config_.map_obstacles_policy_params.r = this->get_parameter("map_obstacles_policy_params.r").as_double();
        config_.map_obstacles_policy_params.eta_rep = this->get_parameter("map_obstacles_policy_params.eta_rep").as_double();
        config_.map_obstacles_policy_params.eta_damp = this->get_parameter("map_obstacles_policy_params.eta_damp").as_double();
        config_.map_obstacles_policy_params.enable_damper = this->get_parameter("map_obstacles_policy_params.enable_damper").as_bool();
        config_.map_obstacles_policy_params.enable_repulsor = this->get_parameter("map_obstacles_policy_params.enable_repulsor").as_bool();
    }

    bool RmpPlannerNode::waitForTransform(const std::string &to_frame_id, const std::string &from_frame_id,
                                          const rclcpp::Time &frame_timestamp)
    {
        rclcpp::Duration t_waited = rclcpp::Duration(0, 0);
        rclcpp::Duration retry_period = rclcpp::Duration::from_seconds(config_.tf_lookup_retry_period);
        rclcpp::Duration max_time = rclcpp::Duration::from_seconds(config_.tf_lookup_max_time);
        while (t_waited < max_time)
        {
            if (tf_buffer_->canTransform(to_frame_id, from_frame_id, frame_timestamp))
            {
                return true;
            }
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(retry_period.to_chrono<std::chrono::nanoseconds>()));
            t_waited = t_waited + retry_period;
        }
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kWarnThrottleMs,
                             "Waited %.3f s, but could not get TF from '%s' to '%s' at time %ld.",
                             t_waited.seconds(), from_frame_id.c_str(), to_frame_id.c_str(), frame_timestamp.nanoseconds());
        return false;
    }

    void RmpPlannerNode::startPlanningAsync()
    {
        if (continue_async_planning_.load(std::memory_order_relaxed))
        {
            RCLCPP_WARN(this->get_logger(), "Asynchronous planning is already running.");
            return;
        }
        continue_async_planning_.store(true, std::memory_order_relaxed);
        async_planning_thread_ = std::thread(&RmpPlannerNode::asyncPlanningLoop, this);
        RCLCPP_INFO(this->get_logger(), "Planning loop started.");
    }

    void RmpPlannerNode::stopPlanningAsync()
    {
        // Command zero velocity before stopping.
        auto twist_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
        twist_msg->header.frame_id = kVehicleFrame;
        policy_pub_->publish(std::move(twist_msg));

        continue_async_planning_.store(false, std::memory_order_relaxed);
        if (async_planning_thread_.joinable())
        {
            async_planning_thread_.join();
        }
    }

    void RmpPlannerNode::obstacleCellsCallback(const rmp_msgs::msg::ObstacleCells::SharedPtr msg)
    {
        map_obstacles_policy_.setObstacleCells(msg);
        map_obstacles_policy_.setUseMultiResolution(true);
    }

    void RmpPlannerNode::asyncPlanningLoop()
    {
        rclcpp::Rate rate(1.0 / config_.control_period);
        while (rclcpp::ok() && continue_async_planning_.load(std::memory_order_relaxed))
        {
            try
            {
                evaluateAndPublishPolicy();
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), kWarnThrottleMs,
                                      "Exception in planning loop: %s", e.what());
            }
            rate.sleep();
        }
    }

    void RmpPlannerNode::evaluateAndPublishPolicy()
    {
        rmpcpp::SE3State current_state;
        uint64_t current_time;

        // 1. Robot state (sensor frame)
        {
            std::scoped_lock lock(robot_state_.mutex);
            if (!robot_state_.data.has_value())
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kWarnThrottleMs,
                                     "Waiting for robot state on '%s'.", config_.robot_state_topic.c_str());
                return;
            }
            current_state = robot_state_.data.value();
            current_time = robot_state_.time;
        }

        // 2. Goal position, transformed from the map frame to the sensor frame
        rclcpp::Time lookup_time = this->now() - rclcpp::Duration::from_seconds(config_.tf_lookup_delay);
        Eigen::Vector3d goal_position_sensor;
        {
            std::scoped_lock lock(goal_mutex_);
            if (!goal_position_.has_value())
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5 * kWarnThrottleMs,
                                     "Waiting for a goal on '/way_point'.");
                return;
            }
            Eigen::Vector3d goal_position_map = goal_position_.value().cast<double>();
            if (waitForTransform(kSensorFrame, "map", lookup_time))
            {
                geometry_msgs::msg::TransformStamped transform =
                    tf_buffer_->lookupTransform(kSensorFrame, "map", lookup_time);
                Eigen::Quaterniond q_sensor_map(transform.transform.rotation.w,
                                                transform.transform.rotation.x,
                                                transform.transform.rotation.y,
                                                transform.transform.rotation.z);
                q_sensor_map.normalize();
                Eigen::Matrix3d R_sensor_map = q_sensor_map.toRotationMatrix();
                Eigen::Vector3d t_sensor_map(transform.transform.translation.x,
                                             transform.transform.translation.y,
                                             transform.transform.translation.z);
                // T_sensor_map maps map-frame points into the sensor frame: x_s = R x_m + t.
                goal_position_sensor = R_sensor_map * goal_position_map + t_sensor_map;
            }
            else
            {
                goal_position_sensor = goal_position_map; // Fallback
            }
        }

        // Policy targets
        goal_policy_.setTarget(goal_position_sensor);
        Eigen::Vector3d yaw_target;
        yaw_target.head<2>() = goal_position_sensor.head<2>();
        yaw_target.z() = 0.0;
        yaw_policy_.setTarget(yaw_target);

        // 3. SE(3) -> SE(2) body-frame state
        auto propagated_state = convertSE3ToSE2BodyFrame(current_state);
        rmpcpp::R3toSE2 geometry;
        rmpcpp::BodyToLookaheadPoint lookahead_geo(config_.lookahead_distance);

        // 4. Integrator
        TrapezoidalIntegrator integrator{propagated_state, config_.integrator_step_size};
        double dt = config_.integrator_step_size;
        int num_steps = static_cast<int>(std::ceil(config_.control_period / dt));

        // 5. Forward integration of the combined policy over one control period
        for (int step_idx = 0; step_idx < num_steps; ++step_idx)
        {
            // R3 state for the goal policy
            auto r3_state = geometry.convertToQ(propagated_state);
            r3_state.pos_.z() = current_state.pos().z();
            r3_state.vel_.z() = current_state.vel().z();
            r3_state.acc_.z() = current_state.a().z();

            // Goal attractor (R3, pulled to SE(2))
            auto goal_attractor_r3_value = goal_policy_.evaluateAt(r3_state);
            auto goal_attractor_se2_value =
                rmpcpp::R3toSE2{}.at(r3_state).pull(goal_attractor_r3_value);

            // Heading (SE(2))
            auto yaw_se2_value = yaw_policy_.evaluateAt(propagated_state);

            // Obstacle avoidance at the look-ahead point; the robot is at the
            // origin of the sensor frame.
            rmpcpp::State<3> robot_sensor_se2;
            robot_sensor_se2.pos_ = Eigen::Vector3d(0.0, 0.0, 0.0);
            robot_sensor_se2.vel_ = Eigen::Vector3d(current_state.vel().x(),
                                                    current_state.vel().y(), current_state.w().z());
            rmpcpp::State<2> point_state_2d = lookahead_geo.convertToX(robot_sensor_se2);
            rmpcpp::PolicyValue<2> obs_val_at_point = map_obstacles_policy_.evaluateAt(point_state_2d);
            // Pull the 2D force at the point back to the body (force + yaw torque)
            rmpcpp::PolicyValue<3> map_obstacles_se2_value = lookahead_geo.at(point_state_2d).pull(obs_val_at_point);

            // Combine policies (metric-weighted sum)
            const auto value_total = goal_attractor_se2_value + yaw_se2_value +
                                     map_obstacles_se2_value;

            integrator.step(value_total.f_);

            if (step_idx == num_steps - 1)
            {
                if (++debug_visual_counter_ % config_.publish_debug_visuals_every_n_iterations == 0)
                {
                    geometry_msgs::msg::TransformStamped sensor_to_map;
                    try
                    {
                        sensor_to_map = tf_buffer_->lookupTransform(
                            map_frame_, kSensorFrame, rclcpp::Time(0));
                    }
                    catch (tf2::TransformException &ex)
                    {
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kWarnThrottleMs,
                                             "Transform for visualization unavailable: %s", ex.what());
                    }
                    visualization_msgs::msg::MarkerArray marker_array;
                    marker_array.markers.emplace_back(policy_visuals::generateClearingMarker());

                    marker_array.markers.emplace_back(
                        policy_visuals::goalPositionToMarker(goal_policy_.target().cast<float>(), map_frame_));

                    geometry_msgs::msg::PointStamped pos_in_sensor, pos_in_map;
                    pos_in_sensor.header.frame_id = kSensorFrame;
                    pos_in_sensor.point.x = 0.0;
                    pos_in_sensor.point.y = 0.0;
                    pos_in_sensor.point.z = 0.0;
                    tf2::doTransform(pos_in_sensor, pos_in_map, sensor_to_map);

                    Vector3D robot_pos_map{
                        static_cast<float>(pos_in_map.point.x),
                        static_cast<float>(pos_in_map.point.y),
                        static_cast<float>(pos_in_map.point.z)};
                    marker_array.markers.emplace_back(
                        policy_visuals::robotPositionToMarker(robot_pos_map, map_frame_));

                    auto vecToMap = [&](double x, double y, double z)
                    {
                        geometry_msgs::msg::Vector3Stamped v_in_sensor, v_in_map;
                        v_in_sensor.header.frame_id = kSensorFrame;
                        v_in_sensor.vector.x = x;
                        v_in_sensor.vector.y = y;
                        v_in_sensor.vector.z = z;
                        tf2::doTransform(v_in_sensor, v_in_map, sensor_to_map);
                        return Vector3D{
                            static_cast<float>(v_in_map.vector.x),
                            static_cast<float>(v_in_map.vector.y),
                            static_cast<float>(v_in_map.vector.z)};
                    };

                    // Velocities
                    {
                        auto v_r2_map = vecToMap(propagated_state.vel_.x(),
                                                 propagated_state.vel_.y(),
                                                 0.0);
                        marker_array.markers.emplace_back(
                            policy_visuals::commandToMarker(robot_pos_map, v_r2_map,
                                                            map_frame_, "v_r2", 0.f, 0.f, 1.f));

                        auto v_yaw_map = vecToMap(0.0, 0.0, propagated_state.vel_[2]);
                        marker_array.markers.emplace_back(
                            policy_visuals::commandToMarker(robot_pos_map, v_yaw_map,
                                                            map_frame_, "v_yaw", 0.f, 0.f, 1.f));
                    }

                    // Goal policy
                    {
                        auto f_goal_r2_map = vecToMap(
                            config_.goal_policy_marker_scale * goal_attractor_se2_value.f_.x(),
                            config_.goal_policy_marker_scale * goal_attractor_se2_value.f_.y(),
                            0.0);
                        marker_array.markers.emplace_back(
                            policy_visuals::commandToMarker(robot_pos_map, f_goal_r2_map,
                                                            map_frame_, "f_goal_r2", 0.f, 1.f, 0.f));

                        auto f_goal_yaw_map = vecToMap(0.0, 0.0,
                                                       config_.goal_policy_marker_scale * goal_attractor_se2_value.f_.z());
                        marker_array.markers.emplace_back(
                            policy_visuals::commandToMarker(robot_pos_map, f_goal_yaw_map,
                                                            map_frame_, "f_goal_yaw", 0.f, 1.f, 0.f));
                    }

                    // Yaw policy
                    {
                        auto f_yaw_r2_map = vecToMap(
                            config_.yaw_policy_marker_scale * yaw_se2_value.f_.x(),
                            config_.yaw_policy_marker_scale * yaw_se2_value.f_.y(),
                            0.0);
                        marker_array.markers.emplace_back(
                            policy_visuals::commandToMarker(robot_pos_map, f_yaw_r2_map,
                                                            map_frame_, "f_yaw_r2", 1.f, 1.f, 0.f));

                        auto f_yaw_yaw_map = vecToMap(0.0, 0.0,
                                                      config_.yaw_policy_marker_scale * yaw_se2_value.f_.z());
                        marker_array.markers.emplace_back(
                            policy_visuals::commandToMarker(robot_pos_map, f_yaw_yaw_map,
                                                            map_frame_, "f_yaw_yaw", 1.f, 1.f, 0.f));
                    }

                    // Obstacle policy
                    {
                        auto f_map_obstacles_r2_map = vecToMap(
                            config_.map_obstacles_policy_marker_scale * map_obstacles_se2_value.f_.x(),
                            config_.map_obstacles_policy_marker_scale * map_obstacles_se2_value.f_.y(),
                            0.0);
                        marker_array.markers.emplace_back(
                            policy_visuals::commandToMarker(robot_pos_map, f_map_obstacles_r2_map,
                                                            map_frame_, "f_map_obstacles_r2", 1.f, 0.f, 0.f));

                        auto f_map_obstacles_yaw_map = vecToMap(0.0, 0.0,
                                                                config_.map_obstacles_policy_marker_scale * map_obstacles_se2_value.f_.z());
                        marker_array.markers.emplace_back(
                            policy_visuals::commandToMarker(robot_pos_map, f_map_obstacles_yaw_map,
                                                            map_frame_, "f_map_obstacles_yaw", 1.f, 0.f, 0.f));
                    }

                    debug_pub_->publish(std::move(marker_array));
                }
            }

            propagated_state.pos_ = integrator.getPos();
            propagated_state.vel_ = integrator.getVel();
        }

        // 6. Velocity command (differential drive: forward speed + yaw rate)
        double vel_yaw = propagated_state.vel_.z();
        double yaw = propagated_state.pos_.z();
        double linear_speed = propagated_state.vel_.x() * std::cos(yaw) +
                              propagated_state.vel_.y() * std::sin(yaw);
        linear_speed = std::clamp(linear_speed, -config_.max_linear_speed, config_.max_linear_speed);
        vel_yaw = std::clamp(vel_yaw, -config_.max_angular_speed, config_.max_angular_speed);

        // Rotate in place if the goal is far to the side or behind the robot.
        if (config_.turn_in_place_when_goal_behind)
        {
            const double yaw_to_goal = std::atan2(goal_position_sensor.y(),
                                                  goal_position_sensor.x());
            if (std::abs(yaw_to_goal) > config_.turn_in_place_yaw_threshold_rad)
            {
                linear_speed = 0.0;
            }
        }

        auto twist_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
        twist_msg->header.stamp = rclcpp::Time(current_time);
        twist_msg->header.frame_id = kVehicleFrame;
        twist_msg->twist.linear.x = linear_speed;
        twist_msg->twist.linear.y = 0.0; // No lateral motion
        twist_msg->twist.linear.z = 0.0;
        twist_msg->twist.angular.z = vel_yaw;
        policy_pub_->publish(std::move(twist_msg));
    }

    void RmpPlannerNode::robotStateCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        std::scoped_lock lock(robot_state_.mutex);
        robot_state_.data.emplace();

        // Pose is given in the map frame
        Eigen::Vector3d p_map(msg->pose.pose.position.x,
                              msg->pose.pose.position.y,
                              msg->pose.pose.position.z);
        Eigen::Quaterniond q_map(msg->pose.pose.orientation.w,
                                 msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y,
                                 msg->pose.pose.orientation.z);

        // Twist is given in the sensor (child) frame
        Eigen::Vector3d v_sensor(msg->twist.twist.linear.x,
                                 msg->twist.twist.linear.y,
                                 msg->twist.twist.linear.z);
        Eigen::Vector3d w_sensor(msg->twist.twist.angular.x,
                                 msg->twist.twist.angular.y,
                                 msg->twist.twist.angular.z);

        // Transform the pose from the map to the sensor frame
        if (waitForTransform(kSensorFrame, "map", msg->header.stamp))
        {
            geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform(kSensorFrame, "map", msg->header.stamp);

            Eigen::Quaterniond q_sensor_map(transform.transform.rotation.w,
                                            transform.transform.rotation.x,
                                            transform.transform.rotation.y,
                                            transform.transform.rotation.z);
            q_sensor_map.normalize();
            Eigen::Matrix3d R_sensor_map = q_sensor_map.toRotationMatrix();
            Eigen::Vector3d t_sensor_map(transform.transform.translation.x,
                                         transform.transform.translation.y,
                                         transform.transform.translation.z);

            // Robot pose in its own sensor frame (origin, zero yaw up to TF/odometry timing).
            Eigen::Vector3d p_sensor = R_sensor_map * p_map + t_sensor_map;

            Eigen::Quaterniond q_sensor = q_sensor_map * q_map;
            q_sensor.normalize();

            robot_state_.data->setPos(p_sensor);
            robot_state_.data->setOrientation(q_sensor);
            robot_state_.data->setVel(v_sensor);
            robot_state_.data->setAngularVel(w_sensor);
            robot_state_.data->setAcc(Eigen::Vector3d::Zero());
            robot_state_.data->setAngularAcc(Eigen::Vector3d::Zero());
        }
        else
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kWarnThrottleMs,
                                 "TF from 'map' to '%s' unavailable; using the map-frame pose.", kSensorFrame);
            robot_state_.data->setPos(p_map);
            robot_state_.data->setOrientation(q_map);
            robot_state_.data->setVel(v_sensor);
            robot_state_.data->setAngularVel(w_sensor);
        }

        robot_state_.time = static_cast<uint64_t>(rclcpp::Time(msg->header.stamp).nanoseconds());
        RCLCPP_INFO_ONCE(this->get_logger(), "Receiving robot state.");
    }

    void RmpPlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg)
    {
        std::scoped_lock lock(goal_mutex_);
        goal_position_ = Eigen::Vector3f(msg->point.x, msg->point.y, msg->point.z);
        RCLCPP_INFO_ONCE(this->get_logger(), "Receiving goals.");
    }

    void RmpPlannerNode::subscribeToTopics()
    {
        robot_state_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            config_.robot_state_topic, 1,
            std::bind(&RmpPlannerNode::robotStateCallback, this, std::placeholders::_1));
        goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
            "/way_point", 5,
            std::bind(&RmpPlannerNode::goalCallback, this, std::placeholders::_1));
        obstacle_cells_sub_ = this->create_subscription<rmp_msgs::msg::ObstacleCells>(
            "/wavemap_obstacles", 10,
            std::bind(&RmpPlannerNode::obstacleCellsCallback, this, std::placeholders::_1));
    }

    void RmpPlannerNode::advertiseTopics()
    {
        policy_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(config_.twist_command_topic, 1);
        debug_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/policy", 1);
    }

} // namespace rmp_planner_ros
