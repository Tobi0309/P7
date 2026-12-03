// Keeps floor holes of the OctoMap from becoming frontiers, without hiding real openings.
//
// Rays that graze the ground pass through the voxels of the floor layer and clear them, above all
// where the ground lies low inside its voxel. The map then shows a free floor voxel with unknown
// voxels below it - a frontier, although those voxels are nothing but solid ground. Instead of
// filling holes by their size or shape, the LiDAR decides: where it measured the ground in a column
// and no ray ever got underneath, unknown voxels below that surface are not something to explore.
// A real opening has no ground returns in its columns, or rays that went below the rim.
//
// All coordinates are lattice indices (P7_voxel_grid/voxel_grid.hpp).

#pragma once

#include <P7_voxel_grid/voxel_grid.hpp>

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <unordered_map>
#include <vector>

namespace frontier_segmentation
{

constexpr int kNoGround = INT_MIN;

// Which voxels the LiDAR has hit, and in how many scans.
class GroundEvidence
{
public:
  explicit GroundEvidence(int min_scans = 3) : min_scans_(min_scans) {}

  void beginScan() { ++scan_; }

  // One return. Several returns of one scan in the same voxel count once.
  void add(int x, int y, int z)
  {
    Column &column = columns_[key(x, y)];
    auto layer = std::find_if(column.layers.begin(), column.layers.end(), [z](const Layer &l) { return l.z == z; });
    if (layer == column.layers.end())
    {
      column.layers.push_back({z, 0, 0});
      layer = std::prev(column.layers.end());
    }
    if (layer->last_scan == scan_)
      return;
    layer->last_scan = scan_;
    if (++layer->scans >= min_scans_)
      column.lowest = column.lowest == kNoGround ? z : std::min(column.lowest, z);
  }

  // Lowest voxel of the column that was hit in at least min_scans scans.
  int lowestSurface(int x, int y) const
  {
    const auto column = columns_.find(key(x, y));
    return column == columns_.end() ? kNoGround : column->second.lowest;
  }

  size_t columns() const { return columns_.size(); }

private:
  struct Layer
  {
    int z;
    int scans;
    uint32_t last_scan;
  };
  struct Column
  {
    std::vector<Layer> layers;
    int lowest{kNoGround};
  };

  static uint64_t key(int x, int y)
  {
    return (static_cast<uint64_t>(static_cast<uint32_t>(x)) << 32) | static_cast<uint32_t>(y);
  }

  std::unordered_map<uint64_t, Column> columns_;
  int min_scans_;
  uint32_t scan_{1};
};

// One value per column.
struct ColumnMap
{
  int lat_x{0}, lat_y{0}, nx{0}, ny{0};
  std::vector<int> value;

  int at(int x, int y) const
  {
    x -= lat_x;
    y -= lat_y;
    return x >= 0 && y >= 0 && x < nx && y < ny ? value[static_cast<size_t>(y) * nx + x] : kNoGround;
  }
};

// Terrain level (floor voxel) per column: the 20th percentile of the floor height map within `radius`
// cells. A low percentile, so that a crown or a table in the floor map does not count as ground.
// z: top of the floor voxel per cell, NaN where unknown; (x0, y0): lower corner of cell (0, 0).
inline ColumnMap terrainLevel(double x0, double y0, double res, int nx, int ny, const std::vector<float> &z, int radius)
{
  ColumnMap terrain;
  terrain.lat_x = p7_voxel::latticeIndex(x0 + 0.5 * res, res);
  terrain.lat_y = p7_voxel::latticeIndex(y0 + 0.5 * res, res);
  terrain.nx = nx;
  terrain.ny = ny;
  terrain.value.assign(static_cast<size_t>(nx) * ny, kNoGround);
  std::vector<int> layers;
  for (int y = 0; y < ny; ++y)
    for (int x = 0; x < nx; ++x)
    {
      layers.clear();
      for (int j = std::max(0, y - radius); j <= std::min(ny - 1, y + radius); ++j)
        for (int i = std::max(0, x - radius); i <= std::min(nx - 1, x + radius); ++i)
        {
          const float top = z[static_cast<size_t>(j) * nx + i];
          if (std::isfinite(top))
            layers.push_back(static_cast<int>(std::lround(top / res)) - 1);
        }
      if (layers.empty())
        continue;
      const auto low = layers.begin() + static_cast<std::ptrdiff_t>(0.2 * static_cast<double>(layers.size() - 1));
      std::nth_element(layers.begin(), low, layers.end());
      terrain.value[static_cast<size_t>(y) * nx + x] = *low;
    }
  return terrain;
}

// Columns of the map whose ground surface is certain: value = voxel of the surface, else kNoGround.
//   1. the LiDAR measured a surface there,
//   2. at terrain level (at most one voxel above it),
//   3. and nothing is known two or more voxels below it: no ray ever passed underneath.
inline ColumnMap solidGround(const p7_voxel::VoxelGrid &grid, const GroundEvidence &evidence, const ColumnMap &terrain)
{
  ColumnMap ground;
  ground.lat_x = grid.lat_x;
  ground.lat_y = grid.lat_y;
  ground.nx = grid.nx;
  ground.ny = grid.ny;
  ground.value.assign(static_cast<size_t>(grid.nx) * grid.ny, kNoGround);
  for (int y = 0; y < grid.ny; ++y)
    for (int x = 0; x < grid.nx; ++x)
    {
      const int surface = evidence.lowestSurface(grid.lat_x + x, grid.lat_y + y);
      const int level = terrain.at(grid.lat_x + x, grid.lat_y + y);
      if (surface == kNoGround || level == kNoGround || surface > level + 1)
        continue;
      bool underneath = false;
      for (int z = std::min(surface - 2 - grid.lat_z, grid.nz - 1); z >= 0 && !underneath; --z)
        underneath = grid.voxels[grid.voxel(x, y, z)] != p7_voxel::V_UNKNOWN;
      if (!underneath)
        ground.value[grid.cell(x, y)] = surface;
    }
  return ground;
}

// A frontier voxel is a known-free voxel with an unknown neighbour in its own layer or the one below.
// (Unknown space above only would turn the top of the observed volume into a frontier.) Unknown
// voxels that are certainly underground do not count, provided the voxel itself lies at the measured
// ground of its own column (at most one voxel off). Inside an opening that ground is far below or was
// never measured, so the walls of an opening stay frontiers.
inline bool bordersUnknown(const p7_voxel::VoxelGrid &grid, const ColumnMap &ground, int x, int y, int z)
{
  if (grid.atLattice(x, y, z) != p7_voxel::V_FREE)
    return false;
  const int own = ground.at(x, y);
  const bool at_ground = own != kNoGround && std::abs(z - own) <= 1;
  for (int dx = -1; dx <= 1; ++dx)
    for (int dy = -1; dy <= 1; ++dy)
    {
      const int surface = ground.at(x + dx, y + dy);
      for (int dz = -1; dz <= 0; ++dz)
      {
        if (grid.atLattice(x + dx, y + dy, z + dz) != p7_voxel::V_UNKNOWN)
          continue;
        if (!at_ground || surface == kNoGround || z + dz >= surface)
          return true;
      }
    }
  return false;
}

}  // namespace frontier_segmentation
