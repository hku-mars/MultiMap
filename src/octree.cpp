// Octree subdivision adapted from hku-mars/VoxelMap (GPLv2).
// Modified for MultiMap; last implementation revision in this snapshot: 2026-11-23.

#include "octree.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <limits>

namespace dalio {

namespace {

/** @brief Set @p anchor to the point of @p points closest to @p center if it is closer than the current anchor. */
void findClosestPoint(const std::vector<MapPoint> &points, const Eigen::Vector3d &center, MapPoint &anchor) {
    double min_distance = std::numeric_limits<double>::max();
    if (anchor.point_world.norm() != 0) min_distance = (anchor.point_world - center).norm();
    for (const MapPoint &point : points) {
        double distance = (point.point_world - center).norm();
        if (distance < min_distance) {
            min_distance = distance;
            anchor = point;
        }
    }
}

/** @brief Replace @p anchor with @p point if it is closer to @p center (or the anchor is unset or not finite). */
void updateClosestPoint(const MapPoint &point, const Eigen::Vector3d &center, MapPoint &anchor) {
    double min_distance = std::numeric_limits<double>::max();
    if (anchor.point_world.allFinite() && anchor.point_world.norm() != 0) {
        min_distance = (anchor.point_world - center).norm();
    }
    double distance = (point.point_world - center).norm();
    if (distance < min_distance) anchor = point;
}

}  // namespace

OctoTree::OctoTree(const OctoTreeParams &params, const Eigen::Vector3d &center, float quater_length, int layer,
                   OctoTree *root)
    : params_(params),
      center_(center),
      quater_length_(quater_length),
      layer_(layer),
      root_(root == nullptr ? this : root) {}

void OctoTree::initOctoTree() {
    findClosestPoint(temp_points_, center_, anchor_point_);
    if (hasEnoughPoints()) initNode();
}

void OctoTree::updateOctoTree(const MapPoint &point) {
    if (!initialized_) {
        temp_points_.push_back(point);
        updateClosestPoint(point, center_, anchor_point_);
        if (layer_ == 0) addAnchorToRoot();
        if (hasEnoughPoints()) initNode();
        return;
    }
    if (is_plane_ || layer_ >= params_.max_layer) return;
    const int index = childIndex(point.point_world);
    if (!children_[index]) children_[index] = createChild(index);
    children_[index]->updateOctoTree(point);
}

bool OctoTree::hasEnoughPoints() const {
    return static_cast<int>(temp_points_.size()) > params_.layer_point_size[layer_];
}

/** @brief PCA planarity test: l0/l1 < planar_threshold and l0/l2 < planar_threshold (ascending eigenvalues). */
bool OctoTree::isPlanar(const std::vector<MapPoint> &points) const {
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    const int num_points = static_cast<int>(points.size());
    for (const MapPoint &pv : points) {
        covariance += pv.point_world * pv.point_world.transpose();
        center += pv.point_world;
    }
    center = center / num_points;
    covariance = covariance / num_points - center * center.transpose();

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(covariance);
    Eigen::Vector3d evals = es.eigenvalues();
    double ratio1 = evals(0) / evals(1);
    double ratio2 = evals(0) / evals(2);
    return ratio1 < params_.planar_threshold && ratio2 < params_.planar_threshold;
}

/** @brief Run the planarity test on the accumulated points, then become a leaf or subdivide. */
void OctoTree::initNode() {
    is_plane_ = isPlanar(temp_points_);
    if (is_plane_) {
        addAnchorToRoot();
    } else {
        subdivide();
    }
    std::vector<MapPoint>().swap(temp_points_);
    initialized_ = true;
}

/** @brief Split a non-planar node into its children; at max_layer it stays a (searchable) leaf instead. */
void OctoTree::subdivide() {
    if (layer_ >= params_.max_layer) {
        addAnchorToRoot();
        return;
    }
    removeAnchorFromRoot();

    for (const MapPoint &point : temp_points_) {
        const int index = childIndex(point.point_world);
        if (!children_[index]) children_[index] = createChild(index);
        OctoTree &child = *children_[index];
        child.temp_points_.push_back(point);
        updateClosestPoint(point, child.center_, child.anchor_point_);
    }
    for (auto &child : children_) {
        if (child && child->hasEnoughPoints()) child->initNode();
    }
}

/** @brief Index of the child containing @p p: bit 2/1/0 set if p is above the center in x/y/z. */
int OctoTree::childIndex(const Eigen::Vector3d &p) const {
    return 4 * (p[0] > center_[0]) + 2 * (p[1] > center_[1]) + (p[2] > center_[2]);
}

std::unique_ptr<OctoTree> OctoTree::createChild(int index) const {
    const int xyz[3] = {(index >> 2) & 1, (index >> 1) & 1, index & 1};
    Eigen::Vector3d center;
    for (int k = 0; k < 3; ++k) center[k] = center_[k] + (2 * xyz[k] - 1) * quater_length_;
    return std::make_unique<OctoTree>(params_, center, quater_length_ / 2, layer_ + 1, root_);
}

void OctoTree::addAnchorToRoot() {
    if (anchor_in_root_) return;
    root_->anchor_points_.push_back(&anchor_point_);
    anchor_in_root_ = true;
}

void OctoTree::removeAnchorFromRoot() {
    if (!anchor_in_root_) return;
    auto &anchors = root_->anchor_points_;
    anchors.erase(std::remove(anchors.begin(), anchors.end(), &anchor_point_), anchors.end());
    anchor_in_root_ = false;
}

}  // namespace dalio
