# MultiMap

MultiMap is the adaptive multiresolution voxel map used by [DALIO](https://github.com/hku-mars/DALIO) for LiDAR-inertial odometry. It stores representative points in an adaptive octree, refining the map where coarse voxels do not capture the local geometry.

## Use with DALIO

This repository contains the mapping module only. To run the full system, [request access to the DALIO source code](https://docs.google.com/forms/d/e/1FAIpQLSfFVwHnwylZmJ0zMI8Z0hrNX7rCVel0nxTsePd24kVJlwoWgw/viewform). After approval, use MultiMap with the DALIO checkout as its `third_party/multi_map` dependency. Build and run instructions are provided with the DALIO source.

## License

MultiMap is distributed under the [GNU General Public License v2.0](LICENSE). The bundled [robin-hood-hashing header](include/robin_hood.h) retains its MIT license.

Parts of the voxel indexing and octree subdivision were adapted from [VoxelMap](https://github.com/hku-mars/VoxelMap). See the source comments for the modification notices.
