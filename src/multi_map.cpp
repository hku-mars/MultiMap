// Root-voxel indexing adapted from hku-mars/VoxelMap (GPLv2).
// Modified for MultiMap; last implementation revision in this snapshot: 2026-11-22.

#include "multi_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace dalio {

VoxelMap::VoxelMap() : root_voxels_(kMaxRootVoxels) {}

void VoxelMap::setParameters(float voxel_size, int max_layer, const std::vector<int> &layer_point_size,
                             float planar_threshold, int max_num_search,
                             const std::vector<Eigen::Vector3d> &nearby_grids) {
    if (!(voxel_size > 0) || max_layer < 0 || layer_point_size.size() <= static_cast<size_t>(max_layer)) {
        throw std::invalid_argument(
            "MultiMap: voxel_size must be positive and layer_point_size needs max_layer + 1 entries");
    }
    voxel_size_ = voxel_size;
    octree_params_.max_layer = max_layer;
    octree_params_.layer_point_size = layer_point_size;
    octree_params_.planar_threshold = planar_threshold;
    max_num_search_ = max_num_search;
    nearby_offsets_.clear();
    for (const Eigen::Vector3d &delta : nearby_grids) {
        nearby_offsets_.emplace_back(static_cast<int64_t>(delta[0]), static_cast<int64_t>(delta[1]),
                                     static_cast<int64_t>(delta[2]));
    }
}

/** @brief Insertion voxel index for @p p (world frame); exact negative boundaries shift one cell lower. */
VoxelLoc VoxelMap::voxelOf(const Eigen::Vector3d &p) const {
    float loc[3];
    for (int j = 0; j < 3; ++j) {
        loc[j] = static_cast<float>(p[j] / voxel_size_);
        if (loc[j] < 0) loc[j] -= 1.0f;  // the integer cast truncates toward zero
    }
    return VoxelLoc(static_cast<int64_t>(loc[0]), static_cast<int64_t>(loc[1]), static_cast<int64_t>(loc[2]));
}

/** @brief Look up or create the insertion voxel for @p p, possibly evicting the LRU voxel. */
OctoTree *VoxelMap::rootVoxelAt(const Eigen::Vector3d &p) {
    const VoxelLoc position = voxelOf(p);
    OctoTree *tree = root_voxels_.get(position);
    if (tree == nullptr) {
        const Eigen::Vector3d center((0.5 + position.x) * voxel_size_, (0.5 + position.y) * voxel_size_,
                                     (0.5 + position.z) * voxel_size_);
        tree = new OctoTree(octree_params_, center, voxel_size_ / 4);
        root_voxels_.insert(position, tree);
    }
    return tree;
}

void VoxelMap::buildVoxelMap(const std::vector<MapPoint> &input_points) {
    root_voxels_.clearAll();
    for (const MapPoint &point : input_points) rootVoxelAt(point.point_world)->addPoint(point);
    for (const auto &entry : root_voxels_.getCacheMap()) entry.second.first->initOctoTree();
}

void VoxelMap::updateVoxelMap(const std::vector<MapPoint> &input_points) {
    for (const MapPoint &point : input_points) rootVoxelAt(point.point_world)->updateOctoTree(point);
}

void VoxelMap::knnSearch(const Eigen::Vector3d &query, PointVector &neighbors) const {
    // Round the scaled query coordinates to 1e-3 in double precision before indexing.
    // As in voxelOf(), exact negative integer boundaries shift one cell lower.
    int64_t base[3];
    for (int j = 0; j < 3; ++j) {
        double loc = query[j] / voxel_size_;
        loc = std::round(loc * 1000.0) / 1000.0;
        if (loc < 0) loc -= 1.0;  // the integer cast truncates toward zero
        base[j] = static_cast<int64_t>(loc);
    }

    neighbors.clear();
    const int max_layer = octree_params_.max_layer;
    if (max_layer == 1) {
        neighbors.reserve(nearby_offsets_.size());
    } else if (max_layer > 1) {
        neighbors.reserve(nearby_offsets_.size() * (max_layer - 1) * 8);
    }
    const auto &root_voxels = root_voxels_.getCacheMap();
    for (const VoxelLoc &offset : nearby_offsets_) {
        auto it = root_voxels.find(VoxelLoc(base[0] + offset.x, base[1] + offset.y, base[2] + offset.z));
        if (it == root_voxels.end()) continue;
        for (const MapPoint *anchor : it->second.first->anchorPoints()) neighbors.emplace_back(anchor->point_world);
    }
    if (neighbors.size() <= static_cast<size_t>(max_num_search_)) return;

    // Too many candidates: keep the max_num_search_ closest ones.
    std::vector<std::pair<double, Eigen::Vector3d>> distances;
    distances.reserve(neighbors.size());
    for (const Eigen::Vector3d &point : neighbors) distances.emplace_back((point - query).norm(), point);
    std::nth_element(distances.begin(), distances.begin() + max_num_search_ - 1, distances.end(),
                     [](const auto &a, const auto &b) { return a.first < b.first; });
    distances.resize(max_num_search_);

    neighbors.clear();
    for (const auto &entry : distances) neighbors.emplace_back(entry.second);
}

void VoxelMap::collectAnchorPoints(pcl::PointCloud<pcl::PointXYZINormal> &cloud) const {
    for (const auto &entry : root_voxels_.getCacheMap()) {
        const OctoTree *tree = entry.second.first;
        if (!tree->initialized()) continue;
        const std::vector<MapPoint *> &anchors = tree->anchorPoints();
        const float intensity = anchors.size() == 1 ? 1.0f : 5.0f;
        for (const MapPoint *anchor : anchors) {
            pcl::PointXYZINormal pcl_point;
            pcl_point.x = static_cast<float>(anchor->point_world.x());
            pcl_point.y = static_cast<float>(anchor->point_world.y());
            pcl_point.z = static_cast<float>(anchor->point_world.z());
            pcl_point.intensity = intensity;
            pcl_point.normal_x = tree->isPlane() ? 1.0f : 0.0f;
            cloud.points.push_back(pcl_point);
        }
    }
    cloud.width = static_cast<uint32_t>(cloud.points.size());
    cloud.height = 1;
    cloud.is_dense = false;
}

}  // namespace dalio
