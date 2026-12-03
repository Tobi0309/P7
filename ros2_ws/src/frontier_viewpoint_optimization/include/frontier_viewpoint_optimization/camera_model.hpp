#pragma once

#include <Eigen/Core>

#include <cmath>

namespace frontier_viewpoint_optimization {

// Pinhole camera looking forward along the drone's yaw, level with the horizon. It accepts exactly
// the points that P7_mapping's pointcloud_fov_filter keeps for the coverage OctoMap (inside the
// image and in front of the camera), so "seen" means the same for the optimizer and for the map.
struct CameraModel {
    using Vector = Eigen::Vector3d;

    // Image borders as tangents of the angle from the optical axis.
    double tan_left{1.0}, tan_right{1.0}, tan_up{0.5}, tan_down{0.5};
    double min_range{0.3}, max_range{10.0};
    double min_forward{0.1};  // the filter drops points closer than this in front of the camera
    Vector offset{0.0, 0.0, 0.0};  // camera in base_link

    // Fallback without CameraInfo. Horizontal FOV below 180 degrees; angles in radians.
    void setFov(double horizontal, double vertical_min, double vertical_max) {
        tan_left = tan_right = std::tan(0.5 * horizontal);
        tan_up = std::tan(vertical_max);
        tan_down = std::tan(-vertical_min);
    }

    // From CameraInfo. Returns false (and changes nothing) for an uncalibrated camera.
    bool setIntrinsics(double fx, double fy, double cx, double cy, double width, double height) {
        if (!(fx > 0.0 && fy > 0.0 && cx > 0.0 && cy > 0.0 && cx < width && cy < height)) {
            return false;
        }
        tan_left = cx / fx;
        tan_right = (width - cx) / fx;
        tan_up = cy / fy;
        tan_down = (height - cy) / fy;
        return true;
    }

    // Camera position for a drone at `body` with yaw (c, s) = (cos, sin).
    Vector origin(const Vector &body, double c, double s) const {
        return body + Vector(c * offset.x() - s * offset.y(), s * offset.x() + c * offset.y(), offset.z());
    }

    // d = point - camera.
    bool sees(const Vector &d, double c, double s) const {
        const double forward = c * d.x() + s * d.y();
        if (forward <= min_forward) {
            return false;
        }
        const double left = c * d.y() - s * d.x();
        if (left > forward * tan_left || -left > forward * tan_right ||
            d.z() > forward * tan_up || -d.z() > forward * tan_down) {
            return false;
        }
        const double range_squared = d.squaredNorm();
        return range_squared >= min_range * min_range && range_squared <= max_range * max_range;
    }

    // Angles from the optical axis to the image's left / right border.
    double leftAngle() const { return std::atan(tan_left); }
    double rightAngle() const { return std::atan(tan_right); }

    bool sameImage(const CameraModel &o) const {
        const auto near = [](double a, double b) { return std::abs(a - b) < 1.0e-6; };
        return near(tan_left, o.tan_left) && near(tan_right, o.tan_right) && near(tan_up, o.tan_up) && near(tan_down, o.tan_down);
    }
};

}  // namespace frontier_viewpoint_optimization
