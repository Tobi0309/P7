// Floor height map as published by P7_topdown_map's floor_height_map_node: organized PointCloud2,
// width = nx, height = ny, point index = y * nx + x, one point per column at the cell centre,
// z = top surface of the floor voxel (NaN: no floor known).

#pragma once

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace p7_voxel {

struct FloorGrid {
    double x0{0.0}, y0{0.0}, res{0.5};  // lower corner of cell (0, 0)
    int nx{0}, ny{0};
    std::vector<float> z;

    // Floor at (x, y); false outside the map or where no floor is known.
    bool at(double x, double y, double &value) const {
        return lookup(static_cast<int>(std::floor((x - x0) / res)), static_cast<int>(std::floor((y - y0) / res)), value);
    }
    // Like at(), but positions outside the map take the value of the map's nearest edge cell.
    bool nearest(double x, double y, double &value) const {
        if (nx <= 0 || ny <= 0) {
            return false;
        }
        return lookup(std::clamp(static_cast<int>(std::floor((x - x0) / res)), 0, nx - 1),
                      std::clamp(static_cast<int>(std::floor((y - y0) / res)), 0, ny - 1), value);
    }
    bool same(const FloorGrid &other) const {
        // NaN != NaN, but NaN cells only exist while no floor is known at all.
        return nx == other.nx && ny == other.ny && std::abs(x0 - other.x0) < 1.0e-6 &&
               std::abs(y0 - other.y0) < 1.0e-6 && std::abs(res - other.res) < 1.0e-9 && z == other.z;
    }

private:
    bool lookup(int ix, int iy, double &value) const {
        if (ix < 0 || iy < 0 || ix >= nx || iy >= ny) {
            return false;
        }
        const float height = z[static_cast<std::size_t>(iy) * nx + ix];
        if (!std::isfinite(height)) {
            return false;
        }
        value = height;
        return true;
    }
};

// Returns false for a malformed map.
inline bool fromPointCloud(const sensor_msgs::msg::PointCloud2 &message, FloorGrid &grid) {
    if (message.width < 2 || message.height < 1) {
        return false;
    }
    grid.nx = static_cast<int>(message.width);
    grid.ny = static_cast<int>(message.height);
    grid.z.resize(static_cast<std::size_t>(grid.nx) * grid.ny);
    sensor_msgs::PointCloud2ConstIterator<float> x(message, "x"), y(message, "y"), z(message, "z");
    double x_first = 0.0, y_first = 0.0, x_second = 0.0;
    for (std::size_t i = 0; i < grid.z.size(); ++i, ++x, ++y, ++z) {
        if (i == 0) {
            x_first = *x;
            y_first = *y;
        } else if (i == 1) {
            x_second = *x;
        }
        grid.z[i] = *z;
    }
    grid.res = x_second - x_first;
    if (!(grid.res > 1.0e-6)) {
        return false;
    }
    grid.x0 = x_first - 0.5 * grid.res;
    grid.y0 = y_first - 0.5 * grid.res;
    return true;
}

}  // namespace p7_voxel
