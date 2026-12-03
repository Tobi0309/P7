// Remembers, per block of 4 x 4 x 4 voxels (2 m at 0.5 m), when something in it last changed.
// Addressed by lattice indices (voxel_grid.hpp), so the stamps survive a grid that grows or moves.

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace p7_voxel {

// Box of lattice voxels, both corners included.
struct LatticeBox {
    int x0{0}, y0{0}, z0{0}, x1{-1}, y1{-1}, z1{-1};

    bool empty() const { return x1 < x0 || y1 < y0 || z1 < z0; }
    void add(int x, int y, int z) {
        if (empty()) {
            x0 = x1 = x;
            y0 = y1 = y;
            z0 = z1 = z;
            return;
        }
        x0 = std::min(x0, x);
        y0 = std::min(y0, y);
        z0 = std::min(z0, z);
        x1 = std::max(x1, x);
        y1 = std::max(y1, y);
        z1 = std::max(z1, z);
    }
    void grow(int cells) {
        x0 -= cells;
        y0 -= cells;
        z0 -= cells;
        x1 += cells;
        y1 += cells;
        z1 += cells;
    }
};

class BlockStamps {
public:
    static constexpr int kSize = 4;  // voxels per block edge

    // Makes room for a lattice box. Existing stamps are kept; new blocks start at 0 (never changed).
    void cover(const LatticeBox &box) {
        const int bx0 = block(box.x0), by0 = block(box.y0), bz0 = block(box.z0);
        const int bx1 = block(box.x1), by1 = block(box.y1), bz1 = block(box.z1);
        if (!stamps_.empty() && bx0 >= x0_ && by0 >= y0_ && bz0 >= z0_ && bx1 < x0_ + nx_ && by1 < y0_ + ny_ &&
            bz1 < z0_ + nz_) {
            return;
        }
        BlockStamps grown;
        grown.x0_ = stamps_.empty() ? bx0 : std::min(bx0, x0_);
        grown.y0_ = stamps_.empty() ? by0 : std::min(by0, y0_);
        grown.z0_ = stamps_.empty() ? bz0 : std::min(bz0, z0_);
        grown.nx_ = (stamps_.empty() ? bx1 : std::max(bx1, x0_ + nx_ - 1)) - grown.x0_ + 1;
        grown.ny_ = (stamps_.empty() ? by1 : std::max(by1, y0_ + ny_ - 1)) - grown.y0_ + 1;
        grown.nz_ = (stamps_.empty() ? bz1 : std::max(bz1, z0_ + nz_ - 1)) - grown.z0_ + 1;
        grown.stamps_.assign(static_cast<std::size_t>(grown.nx_) * grown.ny_ * grown.nz_, 0);
        for (int z = 0; z < nz_; ++z) {
            for (int y = 0; y < ny_; ++y) {
                for (int x = 0; x < nx_; ++x) {
                    grown.stamps_[grown.index(x + x0_, y + y0_, z + z0_)] = stamps_[index(x + x0_, y + y0_, z + z0_)];
                }
            }
        }
        *this = std::move(grown);
    }

    // The voxel must lie in a covered box.
    void set(int lx, int ly, int lz, uint32_t stamp) { stamps_[index(block(lx), block(ly), block(lz))] = stamp; }

    // Stamps every block touching the box, which must be covered.
    void fill(const LatticeBox &box, uint32_t stamp) {
        for (int z = block(box.z0); z <= block(box.z1); ++z) {
            for (int y = block(box.y0); y <= block(box.y1); ++y) {
                for (int x = block(box.x0); x <= block(box.x1); ++x) {
                    stamps_[index(x, y, z)] = stamp;
                }
            }
        }
    }

    // Newest stamp of all blocks touching the box.
    uint32_t newest(const LatticeBox &box) const {
        uint32_t result = 0;
        forEach(box, [&result](const LatticeBox &, uint32_t stamp) {
            result = std::max(result, stamp);
            return true;
        });
        return result;
    }

    // Calls fn(block, stamp) for every covered block touching the box until fn returns false.
    template <class Fn>
    void forEach(const LatticeBox &box, Fn &&fn) const {
        for (int z = std::max(block(box.z0), z0_); z <= std::min(block(box.z1), z0_ + nz_ - 1); ++z) {
            for (int y = std::max(block(box.y0), y0_); y <= std::min(block(box.y1), y0_ + ny_ - 1); ++y) {
                for (int x = std::max(block(box.x0), x0_); x <= std::min(block(box.x1), x0_ + nx_ - 1); ++x) {
                    const LatticeBox b{x * kSize, y * kSize, z * kSize,
                                       x * kSize + kSize - 1, y * kSize + kSize - 1, z * kSize + kSize - 1};
                    if (!fn(b, stamps_[index(x, y, z)])) {
                        return;
                    }
                }
            }
        }
    }

    static int block(int lattice) { return lattice >= 0 ? lattice / kSize : -((-lattice + kSize - 1) / kSize); }

private:
    std::size_t index(int bx, int by, int bz) const {
        return (static_cast<std::size_t>(bz - z0_) * ny_ + (by - y0_)) * nx_ + (bx - x0_);
    }

    int x0_{0}, y0_{0}, z0_{0}, nx_{0}, ny_{0}, nz_{0};
    std::vector<uint32_t> stamps_;
};

}  // namespace p7_voxel
