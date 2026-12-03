#pragma once

#include <P7_voxel_grid/block_stamps.hpp>
#include <P7_voxel_grid/voxel_grid.hpp>

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace frontier_viewpoint_optimization {

struct SnapshotParams {
    // Flight height band above the floor (only with a floor map).
    bool height_band{false};
    double min_height{0.5};
    double max_height{5.0};
    // Floor where the floor map has no value.
    double default_floor{0.0};
    // DSP's obstacle_padding: voxels closer than this to an obstacle are not flown through.
    double clearance{0.5};
    // Unknown space higher than this above the floor is not worth seeing. <= 0: no limit.
    double max_volume_height{0.0};
};

// One OctoMap, prepared for the solver. Immutable, so all workers share it.
//
// Reachability is a label per voxel instead of a search from the drone: all voxels the drone can fly
// between (known free, inside the height band, outside DSP's obstacle padding, 26-connected as in
// DSP) carry the same label. A viewpoint is reachable if its label is the drone's, whatever voxel
// the drone is in; the labels are computed once per map and serve every frontier and every worker.
class MapSnapshot {
public:
    using Vector = Eigen::Vector3d;
    // Floor height at (x, y); returns false where it is unknown.
    using FloorLookup = std::function<bool(double x, double y, double &z)>;

    // The labels a drone can start from.
    struct Start {
        std::vector<uint8_t> connected;  // per label
        bool found{false};
        bool contains(int32_t label) const { return label > 0 && connected[static_cast<std::size_t>(label)] != 0; }
    };

    // The grid needs a margin of unknown voxels (at least one).
    MapSnapshot(p7_voxel::VoxelGrid voxels, const FloorLookup &floor_lookup, const SnapshotParams &params);

    // The drone's own voxel is always taken as free (it is there). If it is not traversable (unknown,
    // padded, outside the height band), every label within 1 m (else 3 m) that can be reached through
    // voxels that are not occupied counts; outside the height band also the first one straight above
    // or below.
    Start start(const Vector &origin) const;

    // Cell coordinates: one unit is one voxel.
    Vector toCells(const Vector &world) const {
        return Vector((world.x() - grid.min_x) / grid.res, (world.y() - grid.min_y) / grid.res, (world.z() - grid.min_z) / grid.res);
    }
    Vector center(int x, int y, int z) const { return Vector(grid.centerX(x), grid.centerY(y), grid.centerZ(z)); }
    double floorAt(const Vector &world) const;
    bool inHeightBand(const Vector &world) const;
    p7_voxel::LatticeBox latticeBox() const;

    p7_voxel::VoxelGrid grid;
    SnapshotParams params;
    int padding_reach{0};  // voxels
    // Per column.
    std::vector<float> floor;     // [m]
    std::vector<int> ground;      // lowest voxel whose centre is above the floor
    std::vector<int> ceiling;     // highest voxel that counts as unknown volume
    // Per voxel: 0 = not traversable, otherwise the connected component.
    std::vector<int32_t> component;
    int32_t component_count{0};
    std::size_t traversable_count{0};
};

// When which part of the map last changed, over a series of snapshots.
class MapHistory {
public:
    // Compares with the previous snapshot (may be null). Returns the new snapshot's sequence number.
    uint32_t update(const MapSnapshot *previous, const MapSnapshot &current);
    uint32_t sequence() const { return sequence_; }
    // Did anything in the box change after the given sequence number?
    bool changedSince(const p7_voxel::LatticeBox &box, uint32_t sequence) const { return stamps_.newest(box) > sequence; }

private:
    p7_voxel::BlockStamps stamps_;
    uint32_t sequence_{0};
};

}  // namespace frontier_viewpoint_optimization
