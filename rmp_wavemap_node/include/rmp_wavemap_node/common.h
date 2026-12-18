// SPDX-License-Identifier: GPL-3.0-or-later
// Part of RMP-Nav. Common types for map processing, adapted from waverider
// (Reijgwart, Pantic et al., ETH Zurich).

#ifndef RMP_WAVEMAP_NODE_COMMON_H_
#define RMP_WAVEMAP_NODE_COMMON_H_

#include <Eigen/Geometry>
#include <wavemap/core/common.h>
#include <wavemap/core/indexing/ndtree_index.h>

namespace rmp_wavemap_node
{
    using FloatingPoint = float;
    using Point3D = Eigen::Vector3f;
    using Vector3D = wavemap::Vector3D;
    using OctreeIndex = wavemap::OctreeIndex;

    /// Ground plane n.x = offset; points with n.x > offset are above ground.
    struct Plane3D
    {
        Vector3D normal;
        float offset;
        bool isBelow(const Point3D &point) const
        {
            return offset < normal.dot(point);
        }
    };
} // namespace rmp_wavemap_node

#endif // RMP_WAVEMAP_NODE_COMMON_H_
