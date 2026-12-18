// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav.

#include <rmp_wavemap_node/crop_map_operation.h>

#include <utility>

#include <rclcpp/clock.hpp>
#include <wavemap/core/map/hashed_wavelet_octree.h>

namespace wavemap
{
    DECLARE_CONFIG_MEMBERS(CropMapOperationConfig,
                           (once_every)(body_frame)(remove_blocks_beyond_distance));

    bool CropMapOperationConfig::isValid(bool verbose) const
    {
        bool all_valid = true;

        all_valid &= IS_PARAM_GT(once_every, 0.f, verbose);
        all_valid &= IS_PARAM_NE(body_frame, "", verbose);
        all_valid &= IS_PARAM_GT(remove_blocks_beyond_distance, 0.f, verbose);

        return all_valid;
    }

    CropMapOperation::CropMapOperation(const CropMapOperationConfig &config,
                                       MapBase::Ptr occupancy_map,
                                       std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                                       std::string world_frame,
                                       rclcpp::Logger logger)
        : MapOperationBase(std::move(occupancy_map)),
          config_(config.checkValid()),
          tf_buffer_(std::move(tf_buffer)),
          world_frame_(std::move(world_frame)),
          last_run_timestamp_(rclcpp::Time(0)),
          logger_(std::move(logger)) {}

    bool CropMapOperation::shouldRun(const rclcpp::Time &current_time)
    {
        return config_.once_every < (current_time - last_run_timestamp_).seconds();
    }

    void CropMapOperation::run(bool force_run)
    {
        const rclcpp::Time current_time = rclcpp::Clock().now();

        if (!force_run && !shouldRun(current_time))
        {
            return;
        }
        last_run_timestamp_ = current_time;

        if (occupancy_map_->empty())
        {
            return;
        }

        geometry_msgs::msg::TransformStamped tf_msg;
        try
        {
            tf_msg = tf_buffer_->lookupTransform(world_frame_, config_.body_frame, rclcpp::Time(0), rclcpp::Duration::from_seconds(0.05));
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN(logger_, "Could not look up center point for map cropping. TF lookup of "
                                 "body_frame \"%s\" w.r.t. world_frame \"%s\" at time %.3f failed: %s.",
                        config_.body_frame.c_str(), world_frame_.c_str(),
                        current_time.seconds(), ex.what());
            return;
        }

        const IndexElement tree_height = occupancy_map_->getTreeHeight();
        const FloatingPoint min_cell_width = occupancy_map_->getMinCellWidth();
        const Point3D t_W_B(tf_msg.transform.translation.x,
                            tf_msg.transform.translation.y,
                            tf_msg.transform.translation.z);

        auto indicator_fn = [tree_height, min_cell_width, &config = config_, &t_W_B](
                                const Index3D &block_index, const auto & /*block*/)
        {
            const auto block_node_index = OctreeIndex{tree_height, block_index};
            const auto block_aabb = convert::nodeIndexToAABB(block_node_index, min_cell_width);
            const FloatingPoint d_B_block = block_aabb.minDistanceTo(t_W_B);
            return config.remove_blocks_beyond_distance < d_B_block;
        };

        if (auto *hashed_wavelet_octree = dynamic_cast<HashedWaveletOctree *>(occupancy_map_.get()); hashed_wavelet_octree)
        {
            const size_t before = hashed_wavelet_octree->size();
            hashed_wavelet_octree->eraseBlockIf(indicator_fn);
            const size_t after = hashed_wavelet_octree->size();
            RCLCPP_DEBUG(logger_, "Cropped map: %zu -> %zu blocks (body=%s, radius=%.1f m)",
                         before, after, config_.body_frame.c_str(),
                         static_cast<double>(config_.remove_blocks_beyond_distance));
        }
        else
        {
            RCLCPP_WARN(logger_, "Map cropping is only supported for HashedWaveletOctree.");
        }
    }
} // namespace wavemap
