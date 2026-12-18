// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. Adapted from waverider (Reijgwart, Pantic et al., ETH Zurich).

#include <rmp_wavemap_node/obstacle_filter.h>

#include <thread>

#include <rclcpp/logging.hpp>
#include <wavemap/core/indexing/index_conversions.h>

namespace rmp_wavemap_node
{
    void ObstacleCells::swap(ObstacleCells &other)
    {
        centers.swap(other.centers);
        cell_widths.swap(other.cell_widths);
    }

    const ObstacleCells &WavemapObstacleFilter::getObstacleCells()
    {
        static auto last_thread_id = std::this_thread::get_id();
        const auto current_thread_id = std::this_thread::get_id();
        if (current_thread_id != last_thread_id)
        {
            RCLCPP_WARN(rclcpp::get_logger("rmp_wavemap_node.obstacle_filter"),
                        "getObstacleCells() should always be called from the same thread.");
        }
        last_thread_id = current_thread_id;
        if (new_obstacle_cells_.ready.load(std::memory_order_acquire))
        {
            std::scoped_lock lock(new_obstacle_cells_.mutex);
            if (new_obstacle_cells_.ready.load(std::memory_order_acquire))
            {
                obstacle_cells_.swap(new_obstacle_cells_.data);
                new_obstacle_cells_.ready.store(false, std::memory_order_release);
            }
        }
        return obstacle_cells_;
    }

    void WavemapObstacleFilter::update(const wavemap::HashedWaveletOctree &map, const Point3D &robot_position, const Plane3D &ground_plane)
    {
        std::scoped_lock lock(new_obstacle_cells_.mutex);
        new_obstacle_cells_.ready = false;
        min_cell_width_ = map.getMinCellWidth();
        tree_height_ = map.getTreeHeight();
        constexpr FloatingPoint kNumericalNoise = 1e-3f;
        min_log_odds_shrunk_ = map.getMinLogOdds() + kNumericalNoise;
        double max_block_distance = maxRangeForHeight(10);
        if (use_only_lowest_level_)
        {
            max_block_distance = lowest_level_radius_;
        }
        new_obstacle_cells_.data.centers.resize(tree_height_ + 1);
        new_obstacle_cells_.data.cell_widths.resize(tree_height_ + 1);
        cell_mutexes_.resize(tree_height_ + 1);
        for (size_t i = 0; i < cell_mutexes_.size(); ++i)
        {
            cell_mutexes_[i] = std::make_unique<std::mutex>();
        }
        for (int i = 0; i <= tree_height_; ++i)
        {
            new_obstacle_cells_.data.centers[i].clear();
            new_obstacle_cells_.data.cell_widths[i] = wavemap::convert::heightToCellWidth(min_cell_width_, i);
        }
        std::vector<wavemap::HashedWaveletOctreeBlock::BlockIndex> block_indices;
        block_indices.reserve(map.getHashMap().size());
        for (const auto& [block_idx, block] : map.getHashMap())
        {
            block_indices.push_back(block_idx);
        }
        std::for_each(std::execution::par, block_indices.begin(), block_indices.end(), [&](const auto& block_idx) {
            const auto* block = map.getBlock(block_idx);
            if (!block || block->empty())
                return;
            const auto block_node_index = wavemap::OctreeIndex{tree_height_, block_idx};
            const wavemap::AABB<Point3D> W_block_aabb = wavemap::convert::nodeIndexToAABB(block_node_index, min_cell_width_);
            double block_dist = W_block_aabb.minDistanceTo(robot_position);
            if (max_block_distance < block_dist)
                return;
            if (use_only_lowest_level_)
            {
                leafObstacleFilter(robot_position, ground_plane, block_idx, *block);
            }
            else
            {
                adaptiveObstacleFilter(robot_position, ground_plane, block_node_index, block->getRootNode(), block->getRootScale());
            }
        });
        new_obstacle_cells_.ready = true;
    }

    void WavemapObstacleFilter::leafObstacleFilter(const Point3D &robot_position, const Plane3D &ground_plane,
                                                   const HashedWaveletOctreeBlock::BlockIndex &block_index,
                                                   const HashedWaveletOctreeBlock &block)
    {
        block.forEachLeaf(
            block_index,
            [this, robot_pos_l = robot_position, &ground_plane](const wavemap::OctreeIndex &node_index, FloatingPoint node_occupancy)
            {
                if (occupancy_threshold_ < node_occupancy)
                {
                    const Point3D node_center = wavemap::convert::nodeIndexToCenterPoint(node_index, min_cell_width_);
                    if ((node_center - robot_pos_l).norm() < lowest_level_radius_ && ground_plane.isBelow(node_center))
                    {
                        std::lock_guard<std::mutex> lock(*cell_mutexes_[node_index.height]);
                        new_obstacle_cells_.data.centers[node_index.height].emplace_back(node_center);
                    }
                }
            });
    }

    void WavemapObstacleFilter::adaptiveObstacleFilter(const Point3D &robot_position, const Plane3D &ground_plane,
                                                       const wavemap::OctreeIndex &node_index,
                                                       const OctreeType::NodeConstRefType node,
                                                       FloatingPoint node_occupancy)
    {
        if (node_occupancy < min_log_odds_shrunk_)
        {
            return;
        }
        const FloatingPoint node_width = wavemap::convert::heightToCellWidth(min_cell_width_, node_index.height);
        const Point3D node_center = wavemap::convert::indexToCenterPoint(node_index.position, node_width);
        double maxRange = maxRangeForHeight(node_index.height);
        const FloatingPoint d_robot_node = (node_center - robot_position).norm();
        if (d_robot_node > maxRange)
        {
            if (occupancy_threshold_ < node_occupancy || nodeHasOccupiedChild(node, node_occupancy))
            {
                if (ground_plane.isBelow(node_center))
                {
                    std::lock_guard<std::mutex> lock(*cell_mutexes_[node_index.height]);
                    new_obstacle_cells_.data.centers[node_index.height].emplace_back(node_center);
                }
            }
        }
        else
        {
            const auto child_occupancy_array = HashedWaveletOctreeBlock::Transform::backward({node_occupancy, {node.data()}});
            for (wavemap::NdtreeIndexRelativeChild child_idx = 0; child_idx < wavemap::OctreeIndex::kNumChildren; ++child_idx)
            {
                const wavemap::OctreeIndex child_node_index = node_index.computeChildIndex(child_idx);
                const FloatingPoint child_occupancy = child_occupancy_array[child_idx];
                if (node.hasChild(child_idx))
                {
                    auto &child_node = *node.getChild(child_idx);
                    adaptiveObstacleFilter(robot_position, ground_plane, child_node_index, child_node, child_occupancy);
                }
                else if (occupancy_threshold_ < child_occupancy)
                {
                    const Point3D child_center = wavemap::convert::nodeIndexToCenterPoint(child_node_index, min_cell_width_);
                    if (ground_plane.isBelow(child_center))
                    {
                        std::lock_guard<std::mutex> lock(*cell_mutexes_[child_node_index.height]);
                        new_obstacle_cells_.data.centers[child_node_index.height].emplace_back(child_center);
                    }
                }
            }
        }
    }

    bool WavemapObstacleFilter::nodeHasOccupiedChild(OctreeType::NodeConstRefType node, FloatingPoint node_occupancy)
    {
        const auto child_occupancy_array = HashedWaveletOctreeBlock::Transform::backward({node_occupancy, {node.data()}});
        for (wavemap::NdtreeIndexRelativeChild child_idx = 0; child_idx < wavemap::OctreeIndex::kNumChildren; ++child_idx)
        {
            const FloatingPoint child_occupancy = child_occupancy_array[child_idx];
            if (occupancy_threshold_ < child_occupancy)
                return true;
            if (min_log_odds_shrunk_ < child_occupancy && node.hasChild(child_idx))
            {
                if (nodeHasOccupiedChild(*node.getChild(child_idx), child_occupancy))
                    return true;
            }
        }
        return false;
    }
} // namespace rmp_wavemap_node
