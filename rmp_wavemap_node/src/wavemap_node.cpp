// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <rmp_wavemap_node/wavemap_node.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <thread>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <wavemap/core/data_structure/pointcloud.h>
#include <wavemap/core/integrator/measurement_model/continuous_ray.h>
#include <wavemap/pipeline/map_operations/prune_map_operation.h>
#include <wavemap/pipeline/map_operations/threshold_map_operation.h>

#include <rmp_wavemap_node/crop_map_operation.h>

namespace rmp_wavemap_node
{
    namespace
    {
        // Vertical field of view of the LiDAR (+/- 15 deg).
        constexpr float kMaxElevation = 0.2618f;
        // Frame in which obstacle cells are published (planner frame).
        constexpr char kObstacleFrame[] = "sensor";
        constexpr int kWarnThrottleMs = 2000;
    } // namespace

    WavemapNode::WavemapNode(const rclcpp::NodeOptions &options)
        : Node("wavemap_node", options),
          tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
          tf_listener_(*tf_buffer_)
    {
        this->declare_parameter<double>("min_range", 0.2);
        this->declare_parameter<double>("max_range", 10.0);
        this->declare_parameter<double>("ground_height", 0.75);
        this->declare_parameter<std::string>("map_frame", "map");
        this->declare_parameter<std::string>("sensor_frame", "sensor_at_scan");
        this->declare_parameter<std::string>("robot_frame", "sensor_at_scan");
        this->declare_parameter<double>("occupancy_threshold", 0.1);
        this->declare_parameter<double>("obstacle_radius", 6.0);
        this->declare_parameter<double>("crop_radius", 15.0);

        min_range_ = static_cast<float>(this->get_parameter("min_range").as_double());
        max_range_ = static_cast<float>(this->get_parameter("max_range").as_double());
        ground_height_ = this->get_parameter("ground_height").as_double();
        map_frame_ = this->get_parameter("map_frame").as_string();
        sensor_frame_ = this->get_parameter("sensor_frame").as_string();
        robot_frame_ = this->get_parameter("robot_frame").as_string();
        const double occupancy_threshold = this->get_parameter("occupancy_threshold").as_double();
        const double obstacle_radius = this->get_parameter("obstacle_radius").as_double();
        const double crop_radius = this->get_parameter("crop_radius").as_double();

        // Map
        wavemap::HashedWaveletOctreeConfig map_config;
        map_config.min_cell_width = 0.4f;
        map_config.min_log_odds = -2.0f;
        map_config.max_log_odds = 4.0f;
        map_config.tree_height = 4;
        map_config.only_prune_blocks_if_unused_for = 1.0f;
        map_ = std::make_shared<wavemap::HashedWaveletOctree>(map_config);

        // Projection model (spinning LiDAR, 256 x 32 range image, +/- 15 deg)
        wavemap::SphericalProjectorConfig projector_config;
        projector_config.azimuth.num_cells = 256;
        projector_config.elevation.num_cells = 32;
        projector_config.azimuth.min_angle = -M_PI;
        projector_config.azimuth.max_angle = M_PI;
        projector_config.elevation.min_angle = -kMaxElevation;
        projector_config.elevation.max_angle = kMaxElevation;
        projector_ = std::make_shared<wavemap::SphericalProjector>(projector_config);

        posed_range_image_ = std::make_shared<wavemap::PosedImage<>>(projector_->getDimensions());
        auto beam_offset_image = std::make_shared<wavemap::Image<wavemap::Vector2D>>(projector_->getDimensions());

        // Measurement model
        wavemap::ContinuousRayConfig measurement_config;
        measurement_config.range_sigma = 0.05f;
        measurement_config.scaling_free = 0.25f;
        measurement_config.scaling_occupied = 0.7f;
        auto measurement_model = std::make_shared<wavemap::ContinuousRay>(measurement_config, projector_, posed_range_image_);

        // Integrator
        wavemap::ProjectiveIntegratorConfig integrator_config;
        integrator_config.min_range = min_range_;
        integrator_config.max_range = max_range_;
        integrator_config.max_update_resolution = 0.0;
        integrator_config.termination_update_error = 0.05f;

        thread_pool_ = std::make_shared<wavemap::ThreadPool>(std::thread::hardware_concurrency());
        integrator_ = std::make_unique<wavemap::HashedWaveletIntegrator>(
            integrator_config, projector_, posed_range_image_, beam_offset_image, measurement_model, map_, thread_pool_);

        // Obstacle extraction
        obstacle_filter_.setOccupancyThreshold(static_cast<float>(occupancy_threshold));
        obstacle_filter_.use_only_lowest_level_ = true;
        obstacle_filter_.lowest_level_radius_ = obstacle_radius;

        // ROS interfaces
        pointcloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "/sensor_scan", rclcpp::SensorDataQoS(),
            std::bind(&WavemapNode::pointcloudCallback, this, std::placeholders::_1));
        obstacle_cells_pub_ = create_publisher<rmp_msgs::msg::ObstacleCells>("/wavemap_obstacles", 10);
        marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/wavemap_obstacles_markers", 10);
        timer_ = create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&WavemapNode::update, this));
        queue_timer_ = create_wall_timer(
            std::chrono::milliseconds(33),
            std::bind(&WavemapNode::processQueue, this));

        // Local map management
        auto crop_config = wavemap::CropMapOperationConfig{};
        crop_config.once_every = 0.5f;
        crop_config.body_frame = kObstacleFrame;
        crop_config.remove_blocks_beyond_distance = static_cast<float>(crop_radius);
        map_operations_.emplace_back(
            std::make_unique<wavemap::CropMapOperation>(crop_config, map_, tf_buffer_, map_frame_, this->get_logger()));
        auto prune_cfg = wavemap::PruneMapOperationConfig{};
        prune_cfg.once_every = 2.0;
        map_operations_.emplace_back(std::make_unique<wavemap::PruneMapOperation>(prune_cfg, map_));
        auto thr_cfg = wavemap::ThresholdMapOperationConfig{};
        thr_cfg.once_every = 1.0f;
        map_operations_.emplace_back(std::make_unique<wavemap::ThresholdMapOperation>(thr_cfg, map_));

        RCLCPP_INFO(get_logger(),
                    "Wavemap node initialized (min_cell_width=%.2f m, tree_height=%d, crop radius=%.1f m around '%s').",
                    static_cast<double>(map_config.min_cell_width), map_config.tree_height,
                    crop_radius, crop_config.body_frame.c_str());
    }

    void WavemapNode::pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        geometry_msgs::msg::TransformStamped transform;
        try
        {
            transform = tf_buffer_->lookupTransform(map_frame_, sensor_frame_, msg->header.stamp);
        }
        catch (tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnThrottleMs,
                                 "TF lookup failed: %s", ex.what());
            return;
        }

        // Range and vertical field-of-view filter
        pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
        pcl::fromROSMsg(*msg, pcl_cloud);
        pcl::PointCloud<pcl::PointXYZ> filtered_cloud;
        for (const auto &pt : pcl_cloud.points)
        {
            float range = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
            if (range < min_range_ || range > max_range_)
                continue;
            float elevation = std::asin(pt.z / range);
            if (std::abs(elevation) > kMaxElevation)
                continue;
            filtered_cloud.points.push_back(pt);
        }

        sensor_msgs::msg::PointCloud2 filtered_msg;
        pcl::toROSMsg(filtered_cloud, filtered_msg);
        filtered_msg.header = msg->header;
        pointcloud_queue_.push({std::make_shared<sensor_msgs::msg::PointCloud2>(filtered_msg), msg->header.stamp});

        if (pointcloud_queue_.size() > 1)
        {
            pointcloud_queue_.pop();
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnThrottleMs,
                                 "Point cloud queue overflow, dropping oldest point cloud.");
        }
    }

    void WavemapNode::processQueue()
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        while (!pointcloud_queue_.empty())
        {
            auto [msg, stamp] = pointcloud_queue_.front();
            pointcloud_queue_.pop();

            wavemap::Transformation3D T_W_S;
            try
            {
                auto tf_msg = tf_buffer_->lookupTransform(map_frame_, sensor_frame_, stamp, rclcpp::Duration::from_seconds(0.1));
                T_W_S = wavemap::Transformation3D(
                    Point3D(
                        static_cast<FloatingPoint>(tf_msg.transform.translation.x),
                        static_cast<FloatingPoint>(tf_msg.transform.translation.y),
                        static_cast<FloatingPoint>(tf_msg.transform.translation.z)),
                    wavemap::Rotation3D(
                        Eigen::Quaternionf(tf_msg.transform.rotation.w, tf_msg.transform.rotation.x,
                                           tf_msg.transform.rotation.y, tf_msg.transform.rotation.z)));
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnThrottleMs,
                                     "TF lookup failed: %s. Skipping point cloud.", ex.what());
                continue;
            }

            pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
            pcl::fromROSMsg(*msg, pcl_cloud);
            std::vector<Point3D> points;
            points.reserve(pcl_cloud.size());
            for (const auto &pt : pcl_cloud.points)
            {
                points.emplace_back(pt.x, pt.y, pt.z);
            }
            wavemap::Pointcloud<Point3D> pointcloud(points);
            wavemap::PosedPointcloud<> posed_pointcloud(T_W_S, std::move(pointcloud));

            const auto start_time = std::chrono::steady_clock::now();
            {
                std::lock_guard<std::mutex> map_lock(map_mutex_);
                static_cast<wavemap::ProjectiveIntegrator *>(integrator_.get())->integrate(posed_pointcloud);
            }
            const auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                         std::chrono::steady_clock::now() - start_time)
                                         .count();
            RCLCPP_DEBUG(get_logger(), "Integrated %zu points in %ld ms (map blocks: %zu).",
                         posed_pointcloud.size(), static_cast<long>(duration_ms), map_->size());
        }
    }

    void WavemapNode::update()
    {
        // Robot position in the map frame
        Point3D robot_position(0.0f, 0.0f, 0.0f);
        try
        {
            const auto tf_msg = tf_buffer_->lookupTransform(map_frame_, robot_frame_, rclcpp::Time(0), rclcpp::Duration::from_seconds(0.2));
            robot_position = Point3D(
                static_cast<FloatingPoint>(tf_msg.transform.translation.x),
                static_cast<FloatingPoint>(tf_msg.transform.translation.y),
                static_cast<FloatingPoint>(tf_msg.transform.translation.z));
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnThrottleMs,
                                 "TF lookup of robot frame failed: %s", ex.what());
        }

        // Map maintenance (crop, prune, threshold)
        {
            std::lock_guard<std::mutex> map_lock(map_mutex_);
            for (auto &op : map_operations_)
            {
                const bool is_crop = dynamic_cast<wavemap::CropMapOperation *>(op.get()) != nullptr;
                if (is_crop || map_->empty())
                {
                    if (!tf_buffer_->canTransform(map_frame_, robot_frame_, rclcpp::Time(0), rclcpp::Duration::from_seconds(0.05)))
                    {
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnThrottleMs,
                                             "Skipping map cropping this cycle because TF is unavailable.");
                        continue;
                    }
                }
                op->run(false);
            }
        }

        // Obstacle extraction
        Plane3D ground_plane;
        try
        {
            ground_plane = computeGroundPlaneFromRobotOrientation(robot_position);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kWarnThrottleMs,
                                 "Cannot compute ground plane, skipping obstacle update: %s", ex.what());
            return;
        }
        {
            std::lock_guard<std::mutex> map_lock(map_mutex_);
            obstacle_filter_.update(*map_, robot_position, ground_plane);
        }

        const auto &obstacle_cells = obstacle_filter_.getObstacleCells();

        // Publish obstacle cells in the planner (sensor) frame
        geometry_msgs::msg::TransformStamped T_sensor_map;
        try
        {
            T_sensor_map = tf_buffer_->lookupTransform(
                kObstacleFrame, map_frame_, rclcpp::Time(0), rclcpp::Duration::from_seconds(0.1));
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kWarnThrottleMs,
                                  "Failed to transform obstacles to '%s': %s", kObstacleFrame, ex.what());
            return;
        }

        rmp_msgs::msg::ObstacleCells obs_msg_sensor;
        obs_msg_sensor.header.frame_id = kObstacleFrame;
        obs_msg_sensor.header.stamp = this->now();
        obs_msg_sensor.cell_widths = obstacle_cells.cell_widths;
        for (size_t level = 0; level < obstacle_cells.centers.size(); ++level)
        {
            for (const auto &center : obstacle_cells.centers[level])
            {
                geometry_msgs::msg::PointStamped pt_map, pt_sensor;
                pt_map.header.frame_id = map_frame_;
                pt_map.header.stamp = this->now();
                pt_map.point.x = center.x();
                pt_map.point.y = center.y();
                pt_map.point.z = center.z();

                tf2::doTransform(pt_map, pt_sensor, T_sensor_map);

                obs_msg_sensor.centers.push_back(pt_sensor.point);
                obs_msg_sensor.level_indices.push_back(static_cast<int32_t>(level));
            }
        }
        obstacle_cells_pub_->publish(obs_msg_sensor);
        RCLCPP_DEBUG(get_logger(), "Published %zu obstacle cells.", obs_msg_sensor.centers.size());

        // Visualization (map frame), only built when someone is listening
        if (marker_pub_->get_subscription_count() == 0)
        {
            return;
        }
        visualization_msgs::msg::MarkerArray marker_array;
        int id = 0;
        for (size_t level = 0; level < obstacle_cells.centers.size(); ++level)
        {
            const float cell_width = obstacle_cells.cell_widths[level];
            for (const auto &center : obstacle_cells.centers[level])
            {
                visualization_msgs::msg::Marker marker;
                marker.header.frame_id = map_frame_;
                marker.header.stamp = this->now();
                marker.ns = "obstacle_cells";
                marker.id = id++;
                marker.type = visualization_msgs::msg::Marker::CUBE;
                marker.action = visualization_msgs::msg::Marker::ADD;
                marker.pose.position.x = center.x();
                marker.pose.position.y = center.y();
                marker.pose.position.z = center.z();
                marker.pose.orientation.w = 1.0;
                marker.scale.x = cell_width;
                marker.scale.y = cell_width;
                marker.scale.z = cell_width;
                marker.color.r = 1.0f;
                marker.color.g = 0.0f;
                marker.color.b = 0.0f;
                marker.color.a = 0.5f;
                marker.lifetime = rclcpp::Duration::from_seconds(2);
                marker_array.markers.push_back(marker);
            }
        }
        marker_pub_->publish(marker_array);
    }

    Plane3D WavemapNode::computeGroundPlaneFromRobotOrientation(const Point3D &robot_position)
    {
        Plane3D ground_plane;

        constexpr float kSafetyMargin = 0.05f;

        const geometry_msgs::msg::TransformStamped tf_msg =
            tf_buffer_->lookupTransform(
                map_frame_,
                robot_frame_,
                rclcpp::Time(0),
                rclcpp::Duration::from_seconds(0.05));

        // Robot orientation in map
        Eigen::Quaternionf q(
            tf_msg.transform.rotation.w,
            tf_msg.transform.rotation.x,
            tf_msg.transform.rotation.y,
            tf_msg.transform.rotation.z);

        // Robot +Z axis expressed in the map frame (slope-aware ground normal)
        Eigen::Vector3f z_robot = q * Eigen::Vector3f::UnitZ();
        z_robot.normalize();

        ground_plane.normal = Vector3D(
            z_robot.x(),
            z_robot.y(),
            z_robot.z());

        // Point on the ground = robot position - height * normal
        Eigen::Vector3f ground_point =
            robot_position - static_cast<float>(ground_height_) * z_robot;

        ground_plane.offset = -ground_plane.normal.dot(
                                  Vector3D(ground_point.x(), ground_point.y(), ground_point.z())) -
                              kSafetyMargin;

        return ground_plane;
    }

} // namespace rmp_wavemap_node
