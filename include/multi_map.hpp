/**
 * @file multi_map.hpp
 * @brief MultiMap: LRU-bounded hash map of root voxels, each refined by an adaptive octree.
 */
#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <cstddef>
#include <vector>

#include "lru_cache.hpp"
#include "octree.hpp"
#include "voxel_loc.hpp"

namespace dalio {

/**
 * @brief MultiMap (paper Sec. IV-D): the local map used for point-to-plane matching.
 *
 * Points are inserted into cubic root voxels of edge voxel_size, stored in a hash map that keeps at most
 * kMaxRootVoxels voxels (the least recently used voxel is evicted and deleted). Each root voxel is refined
 * by an OctoTree; kNN search only visits the searchable anchor points of the trees around the query.
 */
class VoxelMap {
   public:
    using PointVector = std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>>;

    VoxelMap();

    /**
     * @brief Set the map parameters; call before inserting points.
     * @param voxel_size        edge length of a root voxel [m]
     * @param max_layer         maximum octree depth below a root voxel
     * @param layer_point_size  per-layer point count above which a node runs the planarity test
     *                          (needs at least max_layer + 1 entries)
     * @param planar_threshold  planarity threshold on the eigenvalue ratios l0/l1 and l0/l2
     * @param max_num_search    maximum number of neighbors returned by knnSearch()
     * @param nearby_grids      integer root-voxel offsets searched around the query voxel
     * @throws std::invalid_argument if voxel_size is not positive, max_layer < 0 or layer_point_size is too short
     */
    void setParameters(float voxel_size, int max_layer, const std::vector<int> &layer_point_size,
                       float planar_threshold, int max_num_search, const std::vector<Eigen::Vector3d> &nearby_grids);

    /** @brief Clear the map and build it from @p input_points (world frame). */
    void buildVoxelMap(const std::vector<MapPoint> &input_points);
    /** @brief Insert @p input_points (world frame) into the map. */
    void updateVoxelMap(const std::vector<MapPoint> &input_points);

    /**
     * @brief Collect the searchable anchor points in the root voxels around @p query (world frame).
     *
     * Returns all of them if there are at most max_num_search, otherwise the max_num_search closest ones
     * (in no particular order).
     */
    void knnSearch(const Eigen::Vector3d &query, PointVector &neighbors) const;

    /**
     * @brief Append the anchor points of all initialized root voxels to @p cloud (for visualization).
     * intensity: 1 if the root voxel has a single anchor point, 5 otherwise; normal_x: 1 if the root is planar.
     */
    void collectAnchorPoints(pcl::PointCloud<pcl::PointXYZINormal> &cloud) const;

   private:
    static constexpr size_t kMaxRootVoxels = 300000;  // LRU capacity

    VoxelLoc voxelOf(const Eigen::Vector3d &p) const;
    OctoTree *rootVoxelAt(const Eigen::Vector3d &p);

    OctoTreeParams octree_params_;  // declared first: must outlive the trees in root_voxels_
    LRUCache<VoxelLoc, OctoTree *> root_voxels_;
    float voxel_size_ = 0.0f;
    int max_num_search_ = 0;
    std::vector<VoxelLoc> nearby_offsets_;
};

}  // namespace dalio
