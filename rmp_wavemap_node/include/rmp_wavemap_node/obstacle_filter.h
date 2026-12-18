// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. Multi-resolution obstacle extraction from a wavemap
// HashedWaveletOctree, adapted from waverider (Reijgwart, Pantic et al.,
// ETH Zurich).

#ifndef RMP_WAVEMAP_NODE_OBSTACLE_FILTER_H_
#define RMP_WAVEMAP_NODE_OBSTACLE_FILTER_H_

#include <algorithm>
#include <atomic>
#include <cmath>
#include <execution>
#include <memory>
#include <mutex>
#include <vector>

#include <wavemap/core/map/hashed_wavelet_octree.h>
#include <rmp_wavemap_node/common.h>

namespace rmp_wavemap_node
{
    /// Obstacle cell centers grouped by octree height (resolution level).
    struct ObstacleCells
    {
        std::vector<std::vector<Eigen::Vector3f>> centers;
        std::vector<float> cell_widths;
        void swap(ObstacleCells &other);
    };

    /**
     * @brief Extracts occupied cells from the map at a resolution that
     * decreases with distance from the robot.
     *
     * update() is thread-safe with respect to getObstacleCells();
     * getObstacleCells() must always be called from the same thread.
     */
    class WavemapObstacleFilter
    {
    public:
        WavemapObstacleFilter() = default;
        void setOccupancyThreshold(FloatingPoint threshold) { occupancy_threshold_ = threshold; }
        void update(const wavemap::HashedWaveletOctree &map, const Point3D &robot_position, const Plane3D &ground_plane);
        const ObstacleCells &getObstacleCells();

        /// If true, only leaf cells within lowest_level_radius_ are extracted.
        bool use_only_lowest_level_ = false;
        double lowest_level_radius_ = 3.0;

        /// Distance up to which a given octree height is refined.
        static FloatingPoint maxRangeForHeight(int level)
        {
            return std::pow(3.f, static_cast<FloatingPoint>(level) / 3.f) - 0.25f;
        }

    private:
        using HashedWaveletOctreeBlock = wavemap::HashedWaveletOctreeBlock;
        using OctreeType = HashedWaveletOctreeBlock::OctreeType;

        std::vector<std::unique_ptr<std::mutex>> cell_mutexes_;
        FloatingPoint occupancy_threshold_ = 0.001;
        FloatingPoint min_cell_width_ = wavemap::kNaN;
        FloatingPoint min_log_odds_shrunk_ = wavemap::kNaN;
        int tree_height_ = -1;
        ObstacleCells obstacle_cells_;
        struct
        {
            ObstacleCells data;
            std::mutex mutex;
            std::atomic<bool> ready{false};
        } new_obstacle_cells_;

        void leafObstacleFilter(const Point3D &robot_position, const Plane3D &ground_plane,
                                const HashedWaveletOctreeBlock::BlockIndex &block_index,
                                const HashedWaveletOctreeBlock &block);
        void adaptiveObstacleFilter(const Point3D &robot_position, const Plane3D &ground_plane,
                                    const wavemap::OctreeIndex &node_index,
                                    const OctreeType::NodeConstRefType node,
                                    FloatingPoint node_occupancy);
        bool nodeHasOccupiedChild(OctreeType::NodeConstRefType node, FloatingPoint node_occupancy);
    };
} // namespace rmp_wavemap_node

#endif // RMP_WAVEMAP_NODE_OBSTACLE_FILTER_H_
