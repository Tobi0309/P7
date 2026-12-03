// Path costs between voxels, kept across map updates for as long as they are still exact.
//
// A leg is identified by the lattice indices of its two voxels (world = index * resolution), which
// do not depend on frontier ids, on where inside the voxel a viewpoint lies or on DSP's grid origin.
//
// A leg stays valid while
//   1. no cell on its path became more expensive (then the path still exists at the same cost), and
//   2. no cell became cheaper that a better path could use. Every step costs at least twice its
//      length, so a path through a cell c costs at least 2 * (d(A, c) + d(c, B)), where d is the
//      length of the shortest 26-neighbour path in empty space. If that is not below the leg's
//      cost, c cannot improve it.
// Cheaper cells are remembered per block of 4^3 voxels, dearer ones per cell.

#pragma once

#include <P7_voxel_grid/block_stamps.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <unordered_map>
#include <utility>
#include <vector>

namespace dsp
{

using Lattice = std::array<int32_t, 3>;

// When each cell of DSP's grid last changed. `version` is the map version; everything recorded
// before the next nextVersion() carries it.
struct ChangeLog
{
    Lattice origin{0, 0, 0};  // lattice index of grid cell (0, 0, 0)
    int nx = 0, ny = 0, nz = 0;
    std::vector<uint32_t> raised;   // per grid cell
    p7_voxel::BlockStamps lowered;  // per lattice block
    uint32_t version = 1;

    void nextVersion() { ++version; }

    // New grid layout. The lowered blocks are kept (they do not depend on the layout).
    void layout(const Lattice &new_origin, int new_nx, int new_ny, int new_nz)
    {
        origin = new_origin;
        nx = new_nx;
        ny = new_ny;
        nz = new_nz;
        raised.assign(static_cast<size_t>(nx) * ny * nz, 0);
        lowered.cover({origin[0], origin[1], origin[2], origin[0] + nx - 1, origin[1] + ny - 1, origin[2] + nz - 1});
    }

    // x-fastest, as DSP's voxelIndex. -1 outside the grid.
    int64_t index(const Lattice &cell) const
    {
        const int x = cell[0] - origin[0], y = cell[1] - origin[1], z = cell[2] - origin[2];
        if (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) {
            return -1;
        }
        return (static_cast<int64_t>(z) * ny + y) * nx + x;
    }

    void raise(size_t idx) { raised[idx] = version; }

    void lower(size_t idx)
    {
        const int x = static_cast<int>(idx % nx);
        const int y = static_cast<int>(idx / nx % ny);
        const int z = static_cast<int>(idx / (static_cast<size_t>(nx) * ny));
        lowered.set(origin[0] + x, origin[1] + y, origin[2] + z, version);
    }
};

struct CachedLeg
{
    double cost = -1.0;         // -1: no route
    double length = 0.0;        // [voxels]
    uint32_t version = 0;       // map version it was last known to be exact for
    uint32_t last_used = 0;     // request number
    std::vector<Lattice> path;  // cells between the two ends (ends included)
};

class LegCache
{
public:
    // Legs are symmetric: both directions share one entry.
    struct Key
    {
        Lattice a, b;
        bool operator==(const Key &o) const { return a == o.a && b == o.b; }
    };

    static Key key(const Lattice &p, const Lattice &q) { return p < q ? Key{p, q} : Key{q, p}; }

    // Starts a new request (for pruning).
    void beginRequest() { ++request_; }

    // The leg if it is known and still exact for the current map, else nullptr.
    const CachedLeg *find(const Key &key, const ChangeLog &log)
    {
        const auto it = legs_.find(key);
        if (it == legs_.end()) {
            return nullptr;
        }
        if (!exact(key, it->second, log)) {
            legs_.erase(it);
            return nullptr;
        }
        it->second.version = log.version;
        it->second.last_used = request_;
        return &it->second;
    }

    // `version` is the map version of the snapshot the leg was searched on.
    void store(const Key &key, CachedLeg leg, uint32_t version)
    {
        leg.version = version;
        leg.last_used = request_;
        legs_[key] = std::move(leg);
    }

    // Drops legs that no request has asked for in a while.
    void prune(size_t max_legs, uint32_t keep_requests)
    {
        if (legs_.size() <= max_legs) {
            return;
        }
        for (auto it = legs_.begin(); it != legs_.end();) {
            it = request_ - it->second.last_used > keep_requests ? legs_.erase(it) : std::next(it);
        }
    }

    void clear() { legs_.clear(); }
    size_t size() const { return legs_.size(); }

    static bool exact(const Key &key, const CachedLeg &leg, const ChangeLog &log)
    {
        if (leg.version == log.version) {
            return true;
        }
        if (leg.cost < 0.0) {
            return false;  // "no route" is only known for the map it was searched on
        }
        for (const Lattice &cell : leg.path) {
            const int64_t idx = log.index(cell);
            if (idx < 0 || log.raised[static_cast<size_t>(idx)] > leg.version) {
                return false;
            }
        }
        // Cells that could improve the leg lie in the ellipsoid |A - c| + |c - B| < cost / 2 (d is
        // never below the straight line).
        double direction[3], centre[3], distance = 0.0;
        for (int i = 0; i < 3; ++i) {
            direction[i] = static_cast<double>(key.b[i]) - key.a[i];
            centre[i] = 0.5 * (static_cast<double>(key.a[i]) + key.b[i]);
            distance += direction[i] * direction[i];
        }
        distance = std::sqrt(distance);
        const double major = 0.25 * leg.cost;
        const double minor_sq = std::max(0.0, major * major - 0.25 * distance * distance);
        int lo[3], hi[3];
        for (int i = 0; i < 3; ++i) {
            const double u = distance > 0.0 ? direction[i] / distance : 0.0;
            const double extent = std::sqrt(major * major * u * u + minor_sq * (1.0 - u * u));
            lo[i] = static_cast<int>(std::floor(centre[i] - extent));
            hi[i] = static_cast<int>(std::ceil(centre[i] + extent));
        }
        bool still_exact = true;
        log.lowered.forEach({lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]},
                            [&](const p7_voxel::LatticeBox &block, uint32_t stamp) {
                                if (stamp > leg.version && 2.0 * (stepDistance(key.a, block) + stepDistance(key.b, block)) < leg.cost - 1e-9) {
                                    still_exact = false;
                                }
                                return still_exact;
                            });
        return still_exact;
    }

private:
    struct KeyHash
    {
        size_t operator()(const Key &key) const noexcept
        {
            uint64_t hash = 14695981039346656037ULL;
            for (const Lattice *p : {&key.a, &key.b}) {
                for (const int32_t value : *p) {
                    hash = (hash ^ static_cast<uint32_t>(value)) * 1099511628211ULL;
                }
            }
            return static_cast<size_t>(hash ^ (hash >> 32));
        }
    };

    // Length of the shortest 26-neighbour path from a voxel to the nearest voxel of a block.
    static double stepDistance(const Lattice &p, const p7_voxel::LatticeBox &box)
    {
        const auto gap = [](int value, int lo, int hi) { return std::max({lo - value, value - hi, 0}); };
        std::array<int, 3> d{gap(p[0], box.x0, box.x1), gap(p[1], box.y0, box.y1), gap(p[2], box.z0, box.z1)};
        std::sort(d.begin(), d.end());
        return std::sqrt(3.0) * d[0] + std::sqrt(2.0) * (d[1] - d[0]) + (d[2] - d[1]);
    }

    std::unordered_map<Key, CachedLeg, KeyHash> legs_;
    uint32_t request_ = 0;
};

}  // namespace dsp
