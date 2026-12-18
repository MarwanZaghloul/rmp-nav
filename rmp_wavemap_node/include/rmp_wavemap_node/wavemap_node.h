// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#ifndef RMP_WAVEMAP_NODE_WAVEMAP_NODE_H_
#define RMP_WAVEMAP_NODE_WAVEMAP_NODE_H_

#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <wavemap/core/integrator/projection_model/spherical_projector.h>
#include <wavemap/core/integrator/projective/coarse_to_fine/hashed_wavelet_integrator.h>
#include <wavemap/core/integrator/projective/projective_integrator.h>
#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <wavemap/core/utils/thread_pool.h>
#include <wavemap/pipeline/map_operations/map_operation_base.h>

#include <rmp_msgs/msg/obstacle_cells.hpp>
#include <rmp_wavemap_node/common.h>
#include <rmp_wavemap_node/obstacle_filter.h>

namespace rmp_wavemap_node
{
    /**
     * @brief Builds a local hierarchical occupancy map (wavemap
     * HashedWaveletOctree) from LiDAR point clouds and publishes the
     * multi-resolution obstacle cells used by the RMP planner.
     *
     * Subscriptions:  /sensor_scan (sensor_msgs/PointCloud2)
     * Publications:   /wavemap_obstacles (rmp_msgs/ObstacleCells, "sensor" frame)
     *                 /wavemap_obstacles_markers (visualization_msgs/MarkerArray, map frame)
     */
    class WavemapNode : public rclcpp::Node
    {
    public:
        explicit WavemapNode(const rclcpp::NodeOptions &options);

    private:
        void pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
        void processQueue();
        void update();
        Plane3D computeGroundPlaneFromRobotOrientation(const Point3D &robot_position);

        // Parameters
        std::string map_frame_;
        std::string sensor_frame_;
        std::string robot_frame_;
        float min_range_ = 0.2f;
        float max_range_ = 10.0f;
        double ground_height_ = 0.75;

        // Mapping
        std::shared_ptr<wavemap::HashedWaveletOctree> map_;
        std::unique_ptr<wavemap::HashedWaveletIntegrator> integrator_;
        std::shared_ptr<wavemap::SphericalProjector> projector_;
        std::shared_ptr<wavemap::PosedImage<>> posed_range_image_;
        std::shared_ptr<wavemap::ThreadPool> thread_pool_;
        std::vector<std::unique_ptr<wavemap::MapOperationBase>> map_operations_;
        WavemapObstacleFilter obstacle_filter_;
        std::mutex map_mutex_;

        // Point cloud queue (keeps only the newest cloud)
        std::queue<std::pair<sensor_msgs::msg::PointCloud2::SharedPtr, rclcpp::Time>> pointcloud_queue_;
        std::mutex queue_mutex_;

        // ROS interfaces
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
        rclcpp::Publisher<rmp_msgs::msg::ObstacleCells>::SharedPtr obstacle_cells_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::TimerBase::SharedPtr queue_timer_;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        tf2_ros::TransformListener tf_listener_;
    };
} // namespace rmp_wavemap_node

#endif // RMP_WAVEMAP_NODE_WAVEMAP_NODE_H_
