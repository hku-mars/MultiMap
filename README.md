# MultiMap

MultiMap is the adaptive multiresolution voxel map used by [DALIO](https://github.com/hku-mars/DALIO) for LiDAR-inertial odometry. It stores representative points in an adaptive octree, refining the map where coarse voxels do not capture the local geometry.

## Use with DALIO

This repository contains the mapping module only, and is openly available. It is used as the `third_party/multi_map` submodule of DALIO.

The full DALIO system is distributed separately: see the [project page](https://github.com/hku-mars/DALIO) for the paper, videos and the code access request form. Build and run instructions are provided with the DALIO source.

## License

MultiMap is distributed under the [GNU General Public License v3.0 only](LICENSE) (`GPL-3.0-only`). The bundled [robin-hood-hashing header](include/robin_hood.h) retains its MIT license.

Parts of the voxel indexing and octree subdivision were adapted from [VoxelMap](https://github.com/hku-mars/VoxelMap). See the source comments for the modification notices.
