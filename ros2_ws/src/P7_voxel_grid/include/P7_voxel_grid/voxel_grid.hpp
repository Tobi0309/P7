// Dense voxel grid expanded from an OctoMap, shared by the mapping and frontier nodes.
//
// The grid lies on the OctoMap's voxel lattice: cell (x, y, z) is the lattice voxel
// (lat_x + x, lat_y + y, lat_z + z), whose lower corner is lattice index * res. Lattice indices do
// not change when the map grows, so they identify a voxel across maps
// (OctoMap key = lattice index + 32768).

#pragma once

#include <octomap/OcTree.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace p7_voxel {

enum Voxel : uint8_t { V_UNKNOWN = 0, V_FREE = 1, V_OCCUPIED = 2 };

struct VoxelGrid {
    double res{0.5}, min_x{0.0}, min_y{0.0}, min_z{0.0};
    int nx{0}, ny{0}, nz{0};
    int lat_x{0}, lat_y{0}, lat_z{0};
    std::vector<uint8_t> voxels;

    std::size_t voxel(int x, int y, int z) const { return (static_cast<std::size_t>(z) * ny + y) * nx + x; }
    std::size_t cell(int x, int y) const { return static_cast<std::size_t>(y) * nx + x; }
    bool contains(int x, int y, int z) const {
        return x >= 0 && y >= 0 && z >= 0 && x < nx && y < ny && z < nz;
    }
    // Voxel state; everything outside the grid is unknown.
    uint8_t at(int x, int y, int z) const {
        return contains(x, y, z) ? voxels[voxel(x, y, z)] : static_cast<uint8_t>(V_UNKNOWN);
    }
    uint8_t atLattice(int lx, int ly, int lz) const { return at(lx - lat_x, ly - lat_y, lz - lat_z); }

    // World coordinates <-> cells.
    int cellX(double x) const { return static_cast<int>(std::floor((x - min_x) / res)); }
    int cellY(double y) const { return static_cast<int>(std::floor((y - min_y) / res)); }
    int cellZ(double z) const { return static_cast<int>(std::floor((z - min_z) / res)); }
    double centerX(int x) const { return min_x + (x + 0.5) * res; }
    double centerY(int y) const { return min_y + (y + 0.5) * res; }
    double centerZ(int z) const { return min_z + (z + 0.5) * res; }
    // World z of the top surface of floor voxel index z.
    double floorTop(int z) const { return min_z + (z + 1) * res; }
};

// Lattice index of the voxel that contains a world coordinate.
inline int latticeIndex(double world, double res) {
    return static_cast<int>(std::floor(world / res));
}

// Expands the tree, leaving `margin` unknown voxels around its bounding box. Leaves larger than the
// resolution cover n^3 voxels. Returns false for an empty tree.
inline bool fromOcTree(const octomap::OcTree &tree, VoxelGrid &grid, int margin = 0) {
    if (tree.size() == 0) {
        return false;
    }
    grid.res = tree.getResolution();
    double size_x, size_y, size_z, min_x, min_y, min_z;
    tree.getMetricSize(size_x, size_y, size_z);
    tree.getMetricMin(min_x, min_y, min_z);
    const int nx = static_cast<int>(std::lround(size_x / grid.res));
    const int ny = static_cast<int>(std::lround(size_y / grid.res));
    const int nz = static_cast<int>(std::lround(size_z / grid.res));
    if (nx <= 0 || ny <= 0 || nz <= 0) {
        return false;
    }
    grid.lat_x = static_cast<int>(std::lround(min_x / grid.res)) - margin;
    grid.lat_y = static_cast<int>(std::lround(min_y / grid.res)) - margin;
    grid.lat_z = static_cast<int>(std::lround(min_z / grid.res)) - margin;
    grid.min_x = min_x - margin * grid.res;
    grid.min_y = min_y - margin * grid.res;
    grid.min_z = min_z - margin * grid.res;
    grid.nx = nx + 2 * margin;
    grid.ny = ny + 2 * margin;
    grid.nz = nz + 2 * margin;
    grid.voxels.assign(static_cast<std::size_t>(grid.nx) * grid.ny * grid.nz, V_UNKNOWN);
    for (auto it = tree.begin_leafs(), end = tree.end_leafs(); it != end; ++it) {
        const uint8_t state = tree.isNodeOccupied(*it) ? V_OCCUPIED : V_FREE;
        const double size = it.getSize();
        const int n = std::max(1, static_cast<int>(std::lround(size / grid.res)));
        const int x0 = static_cast<int>(std::lround((it.getX() - 0.5 * size - grid.min_x) / grid.res));
        const int y0 = static_cast<int>(std::lround((it.getY() - 0.5 * size - grid.min_y) / grid.res));
        const int z0 = static_cast<int>(std::lround((it.getZ() - 0.5 * size - grid.min_z) / grid.res));
        const int x_begin = std::max(0, x0), x_end = std::min(grid.nx, x0 + n);
        if (x_begin >= x_end) {
            continue;
        }
        for (int z = std::max(0, z0); z < std::min(grid.nz, z0 + n); ++z) {
            for (int y = std::max(0, y0); y < std::min(grid.ny, y0 + n); ++y) {
                const auto row = grid.voxels.begin() + static_cast<std::ptrdiff_t>(grid.voxel(x_begin, y, z));
                std::fill(row, row + (x_end - x_begin), state);
            }
        }
    }
    return true;
}

}  // namespace p7_voxel
