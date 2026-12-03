#include "frontier_viewpoint_optimization/map_snapshot.hpp"

#include <P7_voxel_grid/padding.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <utility>

namespace frontier_viewpoint_optimization {

using p7_voxel::LatticeBox;
using p7_voxel::V_FREE;
using p7_voxel::V_OCCUPIED;
using p7_voxel::V_UNKNOWN;

MapSnapshot::MapSnapshot(p7_voxel::VoxelGrid voxels, const FloorLookup &floor_lookup, const SnapshotParams &snapshot_params)
    : grid(std::move(voxels)), params(snapshot_params) {
    const std::size_t columns = static_cast<std::size_t>(grid.nx) * grid.ny;
    floor.resize(columns);
    ground.resize(columns);
    ceiling.resize(columns);
    std::vector<int> band_low(columns, 0), band_high(columns, grid.nz - 1);
    for (int y = 0; y < grid.ny; ++y) {
        for (int x = 0; x < grid.nx; ++x) {
            const std::size_t column = grid.cell(x, y);
            double z = params.default_floor;
            if (!floor_lookup || !floor_lookup(grid.centerX(x), grid.centerY(y), z)) {
                z = params.default_floor;
            }
            floor[column] = static_cast<float>(z);
            // Voxel k's centre is at min_z + (k + 0.5) * res.
            const double cells = (z - grid.min_z) / grid.res - 0.5;
            ground[column] = static_cast<int>(std::ceil(cells - 1.0e-6));
            ceiling[column] = params.max_volume_height > 0.0
                                  ? static_cast<int>(std::floor(cells + params.max_volume_height / grid.res + 1.0e-6))
                                  : std::numeric_limits<int>::max();
            if (params.height_band) {
                band_low[column] = static_cast<int>(std::ceil(cells + params.min_height / grid.res - 1.0e-6));
                band_high[column] = static_cast<int>(std::floor(cells + params.max_height / grid.res + 1.0e-6));
            }
        }
    }

    const auto offsets = p7_voxel::paddingOffsets(params.clearance, grid.res);
    for (const auto &o : offsets) {
        padding_reach = std::max({padding_reach, std::abs(o[0]), std::abs(o[1]), std::abs(o[2])});
    }
    std::vector<uint8_t> padded(grid.voxels.size(), 0);
    for (int z = 0; z < grid.nz; ++z) {
        for (int y = 0; y < grid.ny; ++y) {
            const std::size_t row = grid.voxel(0, y, z);
            for (int x = 0; x < grid.nx; ++x) {
                if (grid.voxels[row + x] != V_OCCUPIED) {
                    continue;
                }
                for (const auto &o : offsets) {
                    if (grid.contains(x + o[0], y + o[1], z + o[2])) {
                        padded[grid.voxel(x + o[0], y + o[1], z + o[2])] = 1;
                    }
                }
            }
        }
    }

    // Traversable voxels get label -1 first, then their component's label. The outermost layer stays
    // 0, so the flood fill never leaves the grid.
    component.assign(grid.voxels.size(), 0);
    for (int z = 1; z < grid.nz - 1; ++z) {
        for (int y = 1; y < grid.ny - 1; ++y) {
            const std::size_t row = grid.voxel(0, y, z);
            for (int x = 1; x < grid.nx - 1; ++x) {
                const std::size_t column = grid.cell(x, y);
                if (grid.voxels[row + x] == V_FREE && !padded[row + x] && z >= band_low[column] && z <= band_high[column]) {
                    component[row + x] = -1;
                    ++traversable_count;
                }
            }
        }
    }
    std::array<std::ptrdiff_t, 26> neighbours{};
    std::size_t count = 0;
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                if (dx != 0 || dy != 0 || dz != 0) {
                    neighbours[count++] = (static_cast<std::ptrdiff_t>(dz) * grid.ny + dy) * grid.nx + dx;
                }
            }
        }
    }
    std::vector<std::size_t> stack;
    for (std::size_t seed = 0; seed < component.size(); ++seed) {
        if (component[seed] != -1) {
            continue;
        }
        component[seed] = ++component_count;
        stack.push_back(seed);
        while (!stack.empty()) {
            const std::size_t voxel = stack.back();
            stack.pop_back();
            for (const std::ptrdiff_t offset : neighbours) {
                int32_t &label = component[static_cast<std::size_t>(static_cast<std::ptrdiff_t>(voxel) + offset)];
                if (label == -1) {
                    label = component_count;
                    stack.push_back(static_cast<std::size_t>(static_cast<std::ptrdiff_t>(voxel) + offset));
                }
            }
        }
    }
}

MapSnapshot::Start MapSnapshot::start(const Vector &origin) const {
    Start result;
    result.connected.assign(static_cast<std::size_t>(component_count) + 1, 0);
    const int ox = grid.cellX(origin.x()), oy = grid.cellY(origin.y()), oz = grid.cellZ(origin.z());
    if (!grid.contains(ox, oy, oz)) {
        return result;
    }
    const auto take = [&](int32_t label) {
        if (label > 0) {
            result.connected[static_cast<std::size_t>(label)] = 1;
            result.found = true;
        }
        return label > 0;
    };
    if (take(component[grid.voxel(ox, oy, oz)])) {
        return result;
    }
    // A drone outside the height band: straight towards it, however far.
    if (!inHeightBand(origin)) {
        const int direction = origin.z() - floorAt(origin) > params.max_height ? -1 : 1;
        for (int z = oz + direction; z >= 0 && z < grid.nz && grid.at(ox, oy, z) != V_OCCUPIED; z += direction) {
            if (take(component[grid.voxel(ox, oy, z)])) {
                break;
            }
        }
    }
    for (const double metres : {1.0, 3.0}) {
        const double radius = metres / grid.res;
        const int reach = static_cast<int>(std::ceil(radius));
        const int side = 2 * reach + 1;
        std::vector<uint8_t> seen(static_cast<std::size_t>(side) * side * side, 0);
        const auto local = [&](int dx, int dy, int dz) {
            return static_cast<std::size_t>(((dz + reach) * side + dy + reach) * side + dx + reach);
        };
        bool reached = false;
        std::vector<std::array<int, 3>> queue{{0, 0, 0}};
        seen[local(0, 0, 0)] = 1;
        for (std::size_t head = 0; head < queue.size(); ++head) {
            const std::array<int, 3> at = queue[head];
            for (int dz = -1; dz <= 1; ++dz) {
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        const int x = at[0] + dx, y = at[1] + dy, z = at[2] + dz;
                        if (x * x + y * y + z * z > radius * radius || seen[local(x, y, z)] || !grid.contains(ox + x, oy + y, oz + z)) {
                            continue;
                        }
                        seen[local(x, y, z)] = 1;
                        const std::size_t voxel = grid.voxel(ox + x, oy + y, oz + z);
                        if (take(component[voxel])) {
                            reached = true;
                        } else if (grid.voxels[voxel] != V_OCCUPIED) {
                            queue.push_back({x, y, z});
                        }
                    }
                }
            }
        }
        if (reached) {
            break;
        }
    }
    return result;
}

double MapSnapshot::floorAt(const Vector &world) const {
    const int x = std::clamp(grid.cellX(world.x()), 0, grid.nx - 1);
    const int y = std::clamp(grid.cellY(world.y()), 0, grid.ny - 1);
    return floor[grid.cell(x, y)];
}

bool MapSnapshot::inHeightBand(const Vector &world) const {
    if (!params.height_band) {
        return true;
    }
    const double height = world.z() - floorAt(world);
    return height >= params.min_height && height <= params.max_height;
}

LatticeBox MapSnapshot::latticeBox() const {
    return {grid.lat_x, grid.lat_y, grid.lat_z, grid.lat_x + grid.nx - 1, grid.lat_y + grid.ny - 1, grid.lat_z + grid.nz - 1};
}

uint32_t MapHistory::update(const MapSnapshot *previous, const MapSnapshot &current) {
    ++sequence_;
    const p7_voxel::VoxelGrid &now = current.grid;
    if (!previous || previous->grid.res != now.res) {
        stamps_ = p7_voxel::BlockStamps();
        stamps_.cover(current.latticeBox());
        stamps_.fill(current.latticeBox(), sequence_);
        return sequence_;
    }
    stamps_.cover(current.latticeBox());
    const p7_voxel::VoxelGrid &before = previous->grid;
    const int dx = now.lat_x - before.lat_x, dy = now.lat_y - before.lat_y, dz = now.lat_z - before.lat_z;
    // Part of a row that exists in both grids.
    const int begin = std::clamp(-dx, 0, now.nx), end = std::clamp(before.nx - dx, begin, now.nx);
    for (int z = 0; z < now.nz; ++z) {
        for (int y = 0; y < now.ny; ++y) {
            const uint8_t *row = now.voxels.data() + now.voxel(0, y, z);
            const bool row_known = y + dy >= 0 && y + dy < before.ny && z + dz >= 0 && z + dz < before.nz;
            const int shared_end = row_known ? end : begin;
            const uint8_t *old_row = row_known ? before.voxels.data() + before.voxel(0, y + dy, z + dz) : nullptr;
            if (shared_end > begin && std::memcmp(row + begin, old_row + begin + dx, static_cast<std::size_t>(shared_end - begin)) != 0) {
                for (int x = begin; x < shared_end; ++x) {
                    if (row[x] != old_row[x + dx]) {
                        stamps_.set(now.lat_x + x, now.lat_y + y, now.lat_z + z, sequence_);
                    }
                }
            }
            // What lies outside the old grid was unknown.
            const auto stampKnown = [&](int from, int to) {
                for (int x = from; x < to; ++x) {
                    if (row[x] != V_UNKNOWN) {
                        stamps_.set(now.lat_x + x, now.lat_y + y, now.lat_z + z, sequence_);
                    }
                }
            };
            stampKnown(0, begin);
            stampKnown(shared_end, now.nx);
        }
    }
    // A map that shrank (reset or cleared): the voxels that are gone changed too.
    if (dx > 0 || dy > 0 || dz > 0 || dx + now.nx < before.nx || dy + now.ny < before.ny || dz + now.nz < before.nz) {
        stamps_.cover(previous->latticeBox());
        for (int z = 0; z < before.nz; ++z) {
            for (int y = 0; y < before.ny; ++y) {
                for (int x = 0; x < before.nx; ++x) {
                    if (before.voxels[before.voxel(x, y, z)] != V_UNKNOWN && !now.contains(x - dx, y - dy, z - dz)) {
                        stamps_.set(before.lat_x + x, before.lat_y + y, before.lat_z + z, sequence_);
                    }
                }
            }
        }
    }
    // Columns whose floor moved: the height band, the altitude penalty and the volume depend on it.
    for (int y = 0; y < now.ny; ++y) {
        for (int x = 0; x < now.nx; ++x) {
            const bool known = x + dx >= 0 && x + dx < before.nx && y + dy >= 0 && y + dy < before.ny;
            if (known && std::abs(previous->floor[before.cell(x + dx, y + dy)] - current.floor[now.cell(x, y)]) < 1.0e-3f) {
                continue;
            }
            if (!known) {
                continue;  // new column: its voxels are compared above, and nothing was solved there
            }
            const int lx = now.lat_x + x, ly = now.lat_y + y;
            stamps_.fill({lx, ly, now.lat_z, lx, ly, now.lat_z + now.nz - 1}, sequence_);
        }
    }
    return sequence_;
}

}  // namespace frontier_viewpoint_optimization
