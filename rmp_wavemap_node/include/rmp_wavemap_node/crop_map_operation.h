// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. ROS 2 port of wavemap's crop map operation
// (wavemap_ros, ETH Zurich): removes map blocks far from the robot.

#ifndef RMP_WAVEMAP_NODE_CROP_MAP_OPERATION_H_
#define RMP_WAVEMAP_NODE_CROP_MAP_OPERATION_H_

#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/time.hpp>
#include <tf2_ros/buffer.h>
#include <wavemap/core/config/config_base.h>
#include <wavemap/core/indexing/index_conversions.h>
#include <wavemap/core/map/map_base.h>
#include <wavemap/pipeline/map_operations/map_operation_base.h>

namespace wavemap
{
    struct CropMapOperationConfig : public ConfigBase<CropMapOperationConfig, 3>
    {
        //! Time period controlling how often the map is cropped.
        Seconds<FloatingPoint> once_every = 1.0f;

        //! TF frame used as the crop center (usually the robot body frame).
        std::string body_frame = "sensor_at_scan";

        //! Blocks further than this distance from body_frame are removed.
        Meters<FloatingPoint> remove_blocks_beyond_distance = 12.0f;

        static MemberMap memberMap;

        bool isValid(bool verbose) const override;
    };

    class CropMapOperation : public MapOperationBase
    {
    public:
        CropMapOperation(const CropMapOperationConfig &config,
                         MapBase::Ptr occupancy_map,
                         std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                         std::string world_frame,
                         rclcpp::Logger logger);

        bool shouldRun(const rclcpp::Time &current_time);

        void run(bool force_run) override;

    private:
        const CropMapOperationConfig config_;
        const std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        const std::string world_frame_;
        rclcpp::Time last_run_timestamp_;
        rclcpp::Logger logger_;
    };
} // namespace wavemap

#endif // RMP_WAVEMAP_NODE_CROP_MAP_OPERATION_H_
