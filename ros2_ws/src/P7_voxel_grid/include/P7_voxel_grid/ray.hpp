// Grid ray traversal (Amanatides & Woo). Coordinates are in cells: one unit is one voxel and cell
// (i, j, k) spans [i, i + 1) x [j, j + 1) x [k, k + 1).

#pragma once

#include <cmath>
#include <cstdlib>
#include <limits>

namespace p7_voxel {

// Visits every cell the segment a -> b passes through, from a's cell to b's cell (both included).
// visit(x, y, z) returns false to stop early. Returns false if it was stopped.
template <class Visit>
inline bool walkSegment(double ax, double ay, double az, double bx, double by, double bz, Visit &&visit) {
    constexpr double inf = std::numeric_limits<double>::infinity();
    int x = static_cast<int>(std::floor(ax)), y = static_cast<int>(std::floor(ay)), z = static_cast<int>(std::floor(az));
    const int ex = static_cast<int>(std::floor(bx)), ey = static_cast<int>(std::floor(by)), ez = static_cast<int>(std::floor(bz));
    const double dx = bx - ax, dy = by - ay, dz = bz - az;
    const int sx = ex > x ? 1 : -1, sy = ey > y ? 1 : -1, sz = ez > z ? 1 : -1;
    const double step_x = dx != 0.0 ? std::abs(1.0 / dx) : inf;
    const double step_y = dy != 0.0 ? std::abs(1.0 / dy) : inf;
    const double step_z = dz != 0.0 ? std::abs(1.0 / dz) : inf;
    // An axis that has reached its end cell never steps again, so the walk ends exactly in b's cell.
    double tx = x != ex ? ((sx > 0 ? x + 1.0 - ax : ax - x) * step_x) : inf;
    double ty = y != ey ? ((sy > 0 ? y + 1.0 - ay : ay - y) * step_y) : inf;
    double tz = z != ez ? ((sz > 0 ? z + 1.0 - az : az - z) * step_z) : inf;
    if (!visit(x, y, z)) {
        return false;
    }
    for (int steps = std::abs(ex - x) + std::abs(ey - y) + std::abs(ez - z); steps > 0; --steps) {
        if (tx <= ty && tx <= tz) {
            x += sx;
            tx = x != ex ? tx + step_x : inf;
        } else if (ty <= tz) {
            y += sy;
            ty = y != ey ? ty + step_y : inf;
        } else {
            z += sz;
            tz = z != ez ? tz + step_z : inf;
        }
        if (!visit(x, y, z)) {
            return false;
        }
    }
    return true;
}

// Walks the cells along an open ray. `t` is the distance [cells] at which the current cell was entered.
struct RayWalker {
    int x, y, z;
    double t{0.0};

    // (dx, dy, dz) must be a unit vector.
    RayWalker(double ox, double oy, double oz, double dx, double dy, double dz)
        : x(static_cast<int>(std::floor(ox))), y(static_cast<int>(std::floor(oy))), z(static_cast<int>(std::floor(oz))),
          sx_(dx > 0.0 ? 1 : -1), sy_(dy > 0.0 ? 1 : -1), sz_(dz > 0.0 ? 1 : -1) {
        init(ox, dx, x, step_x_, tx_);
        init(oy, dy, y, step_y_, ty_);
        init(oz, dz, z, step_z_, tz_);
    }

    void next() {
        if (tx_ <= ty_ && tx_ <= tz_) {
            x += sx_;
            t = tx_;
            tx_ += step_x_;
        } else if (ty_ <= tz_) {
            y += sy_;
            t = ty_;
            ty_ += step_y_;
        } else {
            z += sz_;
            t = tz_;
            tz_ += step_z_;
        }
    }

private:
    static void init(double origin, double direction, int cell, double &step, double &first) {
        constexpr double inf = std::numeric_limits<double>::infinity();
        step = direction != 0.0 ? std::abs(1.0 / direction) : inf;
        first = direction == 0.0 ? inf : (direction > 0.0 ? cell + 1.0 - origin : origin - cell) * step;
    }

    int sx_, sy_, sz_;
    double step_x_{0.0}, step_y_{0.0}, step_z_{0.0};
    double tx_{0.0}, ty_{0.0}, tz_{0.0};
};

}  // namespace p7_voxel
