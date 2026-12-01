// Voxel key adapted from hku-mars/VoxelMap (GPLv2).
// Modified for MultiMap; last revision in this snapshot: 2026-11-22.

/**
 * @file voxel_loc.hpp
 * @brief Basic data types of MultiMap: root-voxel key and map point.
 */
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <functional>

namespace dalio {

/** @brief Integer coordinates of a root voxel (hash key of the map). */
struct VoxelLoc {
    int64_t x, y, z;

    VoxelLoc(int64_t vx = 0, int64_t vy = 0, int64_t vz = 0) : x(vx), y(vy), z(vz) {}

    bool operator==(const VoxelLoc &other) const { return x == other.x && y == other.y && z == other.z; }
};

/** @brief A map point in the world frame. */
struct MapPoint {
    Eigen::Vector3d point_world{Eigen::Vector3d::Zero()};
};

}  // namespace dalio

namespace std {
template <>
struct hash<dalio::VoxelLoc> {
    size_t operator()(const dalio::VoxelLoc &s) const noexcept {
        size_t seed = std::hash<int64_t>()(s.x);
        seed ^= std::hash<int64_t>()(s.y) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        seed ^= std::hash<int64_t>()(s.z) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        return seed;
    }
};
}  // namespace std
