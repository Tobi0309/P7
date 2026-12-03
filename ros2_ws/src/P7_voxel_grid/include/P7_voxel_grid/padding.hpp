// Voxels within a clearance of an occupied voxel, exactly as DSP pads obstacles
// (Dsp::buildPaddingOffsets), so every node agrees on where the drone may be.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <vector>

namespace p7_voxel {

// Offsets (in voxels) from an occupied voxel to every voxel whose centre is closer than `padding`
// [m] to the occupied voxel's surface.
inline std::vector<std::array<int, 3>> paddingOffsets(double padding, double res) {
    std::vector<std::array<int, 3>> offsets;
    if (padding <= 0.0 || res <= 0.0) {
        return offsets;
    }
    const double r = padding / res;
    const double r2 = r * r - 1e-9;
    const int reach = static_cast<int>(std::ceil(r + 0.5));
    for (int dz = -reach; dz <= reach; ++dz) {
        for (int dy = -reach; dy <= reach; ++dy) {
            for (int dx = -reach; dx <= reach; ++dx) {
                if (dx == 0 && dy == 0 && dz == 0) {
                    continue;
                }
                const double gx = std::max(std::abs(dx) - 0.5, 0.0);
                const double gy = std::max(std::abs(dy) - 0.5, 0.0);
                const double gz = std::max(std::abs(dz) - 0.5, 0.0);
                if (gx * gx + gy * gy + gz * gz < r2) {
                    offsets.push_back({dx, dy, dz});
                }
            }
        }
    }
    return offsets;
}

}  // namespace p7_voxel
