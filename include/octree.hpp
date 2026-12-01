// Octree structure adapted from hku-mars/VoxelMap (GPLv2).
// Modified for MultiMap; last revision in this snapshot: 2026-11-23.

/**
 * @file octree.hpp
 * @brief Adaptive octree that refines one MultiMap root voxel.
 */
#pragma once

#include <Eigen/Core>
#include <memory>
#include <vector>

#include "voxel_loc.hpp"

namespace dalio {

/** @brief Octree parameters shared by all nodes (owned by VoxelMap). */
struct OctoTreeParams {
    int max_layer = 0;                  // maximum depth below the root voxel (the root is layer 0)
    std::vector<int> layer_point_size;  // per-layer point count above which a node is initialized
    float planar_threshold = 0.0f;      // upper bound of l0/l1 and l0/l2 for a planar node
};

/**
 * @brief Octree node of MultiMap (paper Sec. IV-D).
 *
 * A node accumulates points until it holds more than layer_point_size[layer] of them and is then
 * initialized by a PCA planarity test on these points (eigenvalues l0 <= l1 <= l2 of their covariance):
 * - planar (l0/l1 < planar_threshold and l0/l2 < planar_threshold): the node becomes a leaf and drops
 *   all further points;
 * - not planar and layer < max_layer: the node is split into octants; a child is created for every
 *   octant that receives one of its points (or, later, a new point) and is itself initialized as soon
 *   as it holds enough points;
 * - not planar and layer == max_layer: the node becomes a leaf and drops all further points.
 * The accumulated points are released after initialization.
 *
 * Each node keeps one anchor point, the point closest to its center (an all-zero anchor counts as
 * unset). The root lists the anchors that are searchable by knnSearch(): every initialized leaf, and
 * the root itself while it is still accumulating points through updateOctoTree().
 */
class OctoTree {
   public:
    /**
     * @param params        shared parameters (must outlive the tree)
     * @param center        center of the node (world frame)
     * @param quater_length a quarter of the node edge length
     * @param layer         depth of the node (the root is 0)
     * @param root          root of the tree (nullptr: this node is the root)
     */
    OctoTree(const OctoTreeParams &params, const Eigen::Vector3d &center, float quater_length, int layer = 0,
             OctoTree *root = nullptr);

    /** @brief Buffer @p point for initOctoTree() (batch construction). */
    void addPoint(const MapPoint &point) { temp_points_.push_back(point); }
    /** @brief Batch construction: set the anchor from the buffered points and initialize if there are enough. */
    void initOctoTree();
    /** @brief Incremental insertion of @p point into this node or the child that contains it. */
    void updateOctoTree(const MapPoint &point);

    bool initialized() const { return initialized_; }
    bool isPlane() const { return is_plane_; }
    /** @brief (root only) Searchable anchor points of the tree. */
    const std::vector<MapPoint *> &anchorPoints() const { return anchor_points_; }

   private:
    bool hasEnoughPoints() const;
    bool isPlanar(const std::vector<MapPoint> &points) const;
    void initNode();
    void subdivide();
    int childIndex(const Eigen::Vector3d &p) const;
    std::unique_ptr<OctoTree> createChild(int index) const;
    void addAnchorToRoot();
    void removeAnchorFromRoot();

    const OctoTreeParams &params_;
    Eigen::Vector3d center_;
    float quater_length_;
    int layer_;
    OctoTree *root_;
    std::unique_ptr<OctoTree> children_[8];
    std::vector<MapPoint> temp_points_;      // points accumulated before initialization
    bool initialized_ = false;               // whether the planarity test has been run
    bool is_plane_ = false;                  // result of the planarity test
    MapPoint anchor_point_;                  // point closest to the node center
    bool anchor_in_root_ = false;            // whether anchor_point_ is listed in root_->anchor_points_
    std::vector<MapPoint *> anchor_points_;  // (root only) searchable anchor points of the tree
};

}  // namespace dalio
