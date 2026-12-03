#include "frontier_viewpoint_optimization/viewpoint_solver.hpp"

#include <P7_voxel_grid/ray.hpp>

#include <algorithm>
#include <cmath>

namespace frontier_viewpoint_optimization {

using p7_voxel::LatticeBox;
using p7_voxel::V_FREE;
using p7_voxel::V_OCCUPIED;
using Vector = Eigen::Vector3d;

namespace {

constexpr double kPi = 3.14159265358979323846;
// Poses that get the exact evaluation (area + volume) after the search on visible area alone.
constexpr std::size_t kKept = 12;
// Known-free voxels a volume ray may cross behind a frontier voxel before it meets unknown space.
constexpr int kMaxGap = 2;
// Frontier voxels closer than this [m] are assumed to be in view at any yaw by the bound.
constexpr double kNearDistance = 1.5;

double wrapped(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

// Largest set of azimuths (sorted, within [-pi, pi]) that fits in a window of the given width.
struct Window {
    std::size_t count{0};
    double first{0.0}, last{0.0};
};

Window bestWindow(const std::vector<std::pair<double, int>> &sorted, double width) {
    Window best;
    const std::size_t n = sorted.size();
    const auto azimuth = [&](std::size_t i) { return i < n ? sorted[i].first : sorted[i - n].first + 2.0 * kPi; };
    std::size_t end = 0;
    for (std::size_t begin = 0; begin < n; ++begin) {
        end = std::max(end, begin + 1);
        while (end < begin + n && azimuth(end) - azimuth(begin) <= width) {
            ++end;
        }
        if (end - begin > best.count) {
            best = {end - begin, azimuth(begin), azimuth(end - 1)};
        }
    }
    return best;
}

// Every voxel the box touches is known free.
bool boxFree(const p7_voxel::VoxelGrid &grid, const Vector &lower, const Vector &upper) {
    constexpr double eps = 1.0e-5;
    for (int z = grid.cellZ(lower.z() + eps); z <= grid.cellZ(upper.z() - eps); ++z) {
        for (int y = grid.cellY(lower.y() + eps); y <= grid.cellY(upper.y() - eps); ++y) {
            for (int x = grid.cellX(lower.x() + eps); x <= grid.cellX(upper.x() - eps); ++x) {
                if (grid.at(x, y, z) != V_FREE) {
                    return false;
                }
            }
        }
    }
    return true;
}

}  // namespace

int ViewpointSolver::gridMargin(double resolution, const SolverParams &params) {
    return static_cast<int>(std::ceil(params.unknown_depth_cap / resolution)) + kMaxGap + 2;
}

bool ViewpointSolver::lineOfSight(const p7_voxel::VoxelGrid &grid, const Vector &sensor, int tx, int ty, int tz) {
    if (!grid.contains(static_cast<int>(std::floor(sensor.x())), static_cast<int>(std::floor(sensor.y())), static_cast<int>(std::floor(sensor.z()))) ||
        !grid.contains(tx, ty, tz)) {
        return false;
    }
    // Both ends are inside the grid, so every voxel in between is too.
    bool first = true;
    return p7_voxel::walkSegment(sensor.x(), sensor.y(), sensor.z(), tx + 0.5, ty + 0.5, tz + 0.5, [&](int x, int y, int z) {
        if (first) {
            first = false;  // the sensor's own voxel
            return true;
        }
        return (x == tx && y == ty && z == tz) || grid.voxels[grid.voxel(x, y, z)] == V_FREE;
    });
}

// Frontier geometry determines the candidate grid density, angular coverage, altitude layers and the
// number of perimeter shells. Long frontiers get more positions along them, irregular ones more
// positions across and around them.
ViewpointSolver::SamplingPlan ViewpointSolver::planFor(const FrontierGeometry &frontier, double resolution) const {
    const Vector span = (frontier.max_bound - frontier.min_bound).cwiseAbs();
    const double long_xy = std::max({resolution, span.x(), span.y(), frontier.width});
    const double short_xy = std::max(resolution, std::min(span.x(), span.y()));
    const double vertical = std::max({resolution, span.z(), frontier.height});
    const double elongation = std::clamp(frontier.elongation, 1.0, 5.0);
    const double irregularity = 1.0 - std::clamp(frontier.convexity, 0.0, 1.0);
    const auto bounded = [](double value, int lower, int upper) { return std::clamp(static_cast<int>(value), lower, upper); };

    SamplingPlan plan;
    plan.along = bounded(1.0 + std::ceil(long_xy / params_.anchor_spacing * std::sqrt(elongation)), 3, 24);
    plan.across = bounded(1.0 + std::ceil(short_xy / params_.anchor_spacing + 4.0 * irregularity), 2, 12);
    plan.vertical = bounded(2.0 + std::ceil(vertical / params_.vertical_spacing), 3, 10);
    plan.angular = bounded(8.0 + std::ceil(long_xy / (2.0 * resolution)) + std::ceil(3.0 * (elongation - 1.0) + 8.0 * irregularity), 8, 48);
    plan.shells = bounded(1.0 + std::floor((long_xy + vertical) / 5.0), 1, 5);
    plan.offset = std::clamp(params_.minimum_offset + 0.1 * vertical, params_.minimum_offset, params_.maximum_offset);
    plan.shell_step = std::max(resolution, params_.shell_step + 0.05 * std::sqrt(long_xy * vertical));
    return plan;
}

void ViewpointSolver::collectCandidates(const FrontierGeometry &frontier, const MapSnapshot &map, const MapSnapshot::Start &start, Scratch &scratch, Solution &solution) const {
    const p7_voxel::VoxelGrid &grid = map.grid;
    const SamplingPlan plan = planFor(frontier, grid.res);
    const Vector &mn = frontier.min_bound, &mx = frontier.max_bound;
    const Vector box_center = 0.5 * (mn + mx);
    if (scratch.candidate_seen.size() != grid.voxels.size() || ++scratch.candidate_epoch == 0) {
        scratch.candidate_seen.assign(grid.voxels.size(), 0);
        scratch.candidate_epoch = 1;
    }
    scratch.pool.clear();

    const auto add = [&](const Vector &p) {
        const int x = grid.cellX(p.x()), y = grid.cellY(p.y()), z = grid.cellZ(p.z());
        ++solution.tried;
        solution.influence.add(grid.lat_x + x, grid.lat_y + y, grid.lat_z + z);
        if (!grid.contains(x, y, z)) {
            return;
        }
        const std::size_t voxel = grid.voxel(x, y, z);
        if (scratch.candidate_seen[voxel] == scratch.candidate_epoch) {
            return;
        }
        scratch.candidate_seen[voxel] = scratch.candidate_epoch;
        const int32_t label = map.component[voxel];
        if (label == 0) {
            return;  // not free, outside the height band or too close to an obstacle
        }
        if (!start.contains(label)) {
            solution.unconnected.push_back({grid.lat_x + x, grid.lat_y + y, grid.lat_z + z});
            return;
        }
        const Vector center = map.center(x, y, z);
        const Vector outside = (mn - center).cwiseMax(center - mx).cwiseMax(0.0);
        if (outside.norm() > camera_.max_range + camera_.offset.norm() || scratch.pool.size() >= static_cast<std::size_t>(params_.maximum_pool)) {
            return;
        }
        scratch.pool.push_back(voxel);
    };

    add(frontier.centroid);
    add(box_center);
    // Positions on and next to the frontier itself: the observed side of a frontier whose
    // surroundings are mostly unexplored.
    std::vector<Vector> boundary = frontier.voxels;
    std::sort(boundary.begin(), boundary.end(), [](const Vector &a, const Vector &b) {
        return a.x() != b.x() ? a.x() < b.x() : a.y() != b.y() ? a.y() < b.y() : a.z() < b.z();
    });
    const int fallback_count = std::clamp(plan.along * plan.vertical + plan.across, 8, 80);
    const auto boundaryAt = [&](int index, int count) {
        return boundary[static_cast<std::size_t>(index) * boundary.size() / static_cast<std::size_t>(count)];
    };
    for (int i = 0; i < fallback_count; ++i) {
        add(boundaryAt(i, fallback_count));
    }
    const std::array<std::array<int, 3>, 10> directions{{{{1, 0, 0}}, {{-1, 0, 0}}, {{0, 1, 0}}, {{0, -1, 0}}, {{1, 1, 0}}, {{-1, 1, 0}}, {{1, -1, 0}}, {{-1, -1, 0}}, {{0, 0, 1}}, {{0, 0, -1}}}};
    const int seeds = std::min(24, fallback_count);
    for (int i = 0; i < seeds; ++i) {
        const Vector seed = boundaryAt(i, seeds);
        for (int depth = 1; depth <= std::min(3, 1 + plan.shells); ++depth) {
            for (const auto &d : directions) {
                add(seed + grid.res * depth * Vector(d[0], d[1], d[2]));
            }
        }
    }

    // Altitude layers, kept inside the height band; the preferred height is always tried.
    const double height = std::max({grid.res, frontier.height, mx.z() - mn.z()});
    const double padding = std::clamp(0.5 + 0.25 * height, 0.5, 2.5);
    std::vector<double> altitudes;
    for (int i = 0; i < plan.vertical; ++i) {
        altitudes.push_back(mn.z() - padding + (i + 0.5) / plan.vertical * (mx.z() - mn.z() + 2.0 * padding));
    }
    altitudes.push_back(frontier.centroid.z());
    if (map.params.height_band) {
        const double floor = map.floorAt(box_center);
        const double lo = floor + map.params.min_height + 0.5 * grid.res;
        const double hi = floor + map.params.max_height - 0.5 * grid.res;
        if (lo <= hi) {
            for (double &z : altitudes) {
                z = std::clamp(z, lo, hi);
            }
        }
        altitudes.push_back(floor + params_.preferred_height);
    }
    std::sort(altitudes.begin(), altitudes.end());
    altitudes.erase(std::unique(altitudes.begin(), altitudes.end(), [](double a, double b) { return std::abs(a - b) < 0.24; }), altitudes.end());

    // Inside the bounding box.
    const bool major_x = (mx.x() - mn.x()) >= (mx.y() - mn.y());
    for (const double z : altitudes) {
        for (int along = 0; along < plan.along; ++along) {
            const double a = (along + 0.5) / plan.along;
            for (int across = 0; across < plan.across; ++across) {
                const double b = (across + 0.5) / plan.across;
                const double u = major_x ? a : b, v = major_x ? b : a;
                add(Vector(mn.x() + u * (mx.x() - mn.x()), mn.y() + v * (mx.y() - mn.y()), z));
            }
        }
    }
    // Viewing shells around it, measured from its perimeter.
    for (int shell = 0; shell < plan.shells; ++shell) {
        const double offset = std::min(params_.maximum_offset, plan.offset + shell * plan.shell_step);
        for (const double z : altitudes) {
            for (int i = 0; i < plan.angular; ++i) {
                const double angle = 2.0 * kPi * i / plan.angular;
                const double dx = std::cos(angle), dy = std::sin(angle);
                double exit = std::numeric_limits<double>::infinity();
                if (std::abs(dx) > 1.0e-8) {
                    exit = std::min(exit, ((dx > 0.0 ? mx.x() : mn.x()) - box_center.x()) / dx);
                }
                if (std::abs(dy) > 1.0e-8) {
                    exit = std::min(exit, ((dy > 0.0 ? mx.y() : mn.y()) - box_center.y()) / dy);
                }
                add(Vector(box_center.x() + dx * (exit + offset), box_center.y() + dy * (exit + offset), z));
            }
        }
    }
    solution.connected = scratch.pool.size();

    // The result depends on the candidates' voxels and the obstacles that pad them, on everything
    // between them and the frontier, and on the unknown space the volume rays reach behind it.
    solution.influence.grow(map.padding_reach + 1);
    const int behind = gridMargin(grid.res, params_);
    for (const Vector &corner : {mn, mx}) {
        const int x = p7_voxel::latticeIndex(corner.x(), grid.res), y = p7_voxel::latticeIndex(corner.y(), grid.res), z = p7_voxel::latticeIndex(corner.z(), grid.res);
        solution.influence.add(x - behind, y - behind, z - behind);
        solution.influence.add(x + behind, y + behind, z + behind);
    }
}

std::vector<Vector> ViewpointSolver::candidatePositions(const FrontierGeometry &frontier, const MapSnapshot &map, const MapSnapshot::Start &start, Scratch &scratch) const {
    Solution solution;
    collectCandidates(frontier, map, start, scratch, solution);
    std::vector<Vector> positions;
    for (const std::size_t voxel : scratch.pool) {
        positions.push_back(map.center(static_cast<int>(voxel % map.grid.nx), static_cast<int>(voxel / map.grid.nx % map.grid.ny),
                                       static_cast<int>(voxel / (static_cast<std::size_t>(map.grid.nx) * map.grid.ny))));
    }
    return positions;
}

double ViewpointSolver::altitudePenalty(const MapSnapshot &map, const Vector &position) const {
    const double altitude = map.params.height_band ? position.z() - map.floorAt(position) - params_.preferred_height
                                                   : position.z() - params_.altitude_reference;
    const double excess = std::max(0.0, altitude - params_.altitude_excess);
    return params_.altitude_weight * std::max(0.0, altitude) + params_.excessive_altitude_weight * excess * excess;
}

// No camera pose at this position, at any yaw, can see more frontier voxels than this. The camera
// sits `offset` away from the position, in a direction that depends on the yaw; every limit is
// widened by that.
std::size_t ViewpointSolver::coverageBound(const FrontierGeometry &frontier, const Vector &position, Scratch &scratch) const {
    const double shift = camera_.offset.head<2>().norm(), lift = std::abs(camera_.offset.z());
    const double farthest = camera_.max_range + shift + lift, nearest = std::max(0.0, camera_.min_range - shift - lift);
    const double near = std::max(kNearDistance, 2.0 * shift);
    std::size_t any_yaw = 0;
    scratch.azimuths.clear();
    for (const Vector &voxel : frontier.voxels) {
        const Vector d = voxel - position;
        const double range_squared = d.squaredNorm();
        if (range_squared > farthest * farthest || range_squared < nearest * nearest) {
            continue;
        }
        const double horizontal = std::sqrt(d.x() * d.x() + d.y() * d.y());
        if (d.z() > (horizontal + shift) * camera_.tan_up + lift || -d.z() > (horizontal + shift) * camera_.tan_down + lift) {
            continue;
        }
        if (horizontal < near) {
            ++any_yaw;
        } else {
            scratch.azimuths.emplace_back(std::atan2(d.y(), d.x()), 0);
        }
    }
    std::sort(scratch.azimuths.begin(), scratch.azimuths.end());
    const double width = camera_.leftAngle() + camera_.rightAngle() + 2.0 * std::asin(std::min(1.0, shift / near)) + 1.0e-9;
    return any_yaw + bestWindow(scratch.azimuths, width).count;
}

// Ray-casts every frontier voxel once from the position and picks the yaw that keeps most of the
// visible ones in the image. Gives up as soon as the result cannot beat `to_beat`.
std::optional<ViewpointSolver::Kept> ViewpointSolver::bestYaw(const FrontierGeometry &frontier, const MapSnapshot &map, const Vector &position, double penalty, double to_beat, Scratch &scratch) const {
    const p7_voxel::VoxelGrid &grid = map.grid;
    const double voxel_score = params_.area_weight * grid.res * grid.res;
    const double shift = camera_.offset.head<2>().norm(), lift = std::abs(camera_.offset.z());
    const double farthest = camera_.max_range + shift + lift;
    scratch.azimuths.clear();
    for (std::size_t i = 0; i < frontier.voxels.size(); ++i) {
        const Vector d = frontier.voxels[i] - position;
        const double horizontal = std::sqrt(d.x() * d.x() + d.y() * d.y());
        if (d.squaredNorm() <= farthest * farthest && d.z() <= (horizontal + shift) * camera_.tan_up + lift &&
            -d.z() <= (horizontal + shift) * camera_.tan_down + lift) {
            scratch.azimuths.emplace_back(std::atan2(d.y(), d.x()), static_cast<int>(i));
        }
    }
    const Vector sensor = map.toCells(position);
    std::size_t possible = scratch.azimuths.size();
    std::size_t kept = 0;
    for (std::size_t k = 0; k < scratch.azimuths.size(); ++k) {
        const Vector &voxel = frontier.voxels[static_cast<std::size_t>(scratch.azimuths[k].second)];
        if (lineOfSight(grid, sensor, grid.cellX(voxel.x()), grid.cellY(voxel.y()), grid.cellZ(voxel.z()))) {
            scratch.azimuths[kept++] = scratch.azimuths[k];
        } else if (voxel_score * static_cast<double>(--possible) - penalty <= to_beat) {
            return std::nullopt;
        }
    }
    scratch.azimuths.resize(kept);
    if (kept == 0) {
        return std::nullopt;
    }
    std::sort(scratch.azimuths.begin(), scratch.azimuths.end());
    const double left = camera_.leftAngle(), right = camera_.rightAngle();
    const Window window = bestWindow(scratch.azimuths, left + right);
    const double yaw = wrapped(0.5 * (window.first + window.last + right - left));  // centred in the image
    const double c = std::cos(yaw), s = std::sin(yaw);
    const Vector camera = camera_.origin(position, c, s);
    std::size_t in_view = 0;
    for (const auto &item : scratch.azimuths) {
        in_view += camera_.sees(frontier.voxels[static_cast<std::size_t>(item.second)] - camera, c, s);
    }
    if (in_view == 0) {
        return std::nullopt;
    }
    return Kept{voxel_score * static_cast<double>(in_view) - penalty, position, yaw};
}

// Unknown voxels on the extensions of the rays to the visible frontier voxels, each counted once.
std::size_t ViewpointSolver::countUnknown(const FrontierGeometry &frontier, const MapSnapshot &map, const Vector &sensor, Scratch &scratch) const {
    const p7_voxel::VoxelGrid &grid = map.grid;
    if (scratch.volume_seen.size() != grid.voxels.size() || ++scratch.volume_epoch == 0) {
        scratch.volume_seen.assign(grid.voxels.size(), 0);
        scratch.volume_epoch = 1;
    }
    const double depth_cap = params_.unknown_depth_cap / grid.res;
    std::size_t count = 0;
    for (const int index : scratch.visible) {
        const Vector &voxel = frontier.voxels[static_cast<std::size_t>(index)];
        const Vector d = voxel - sensor;
        const double range = d.norm();
        const double limit = (camera_.max_range - range) / grid.res;
        const Vector from = map.toCells(voxel);
        p7_voxel::RayWalker ray(from.x(), from.y(), from.z(), d.x() / range, d.y() / range, d.z() / range);
        int gap = 0;
        double entered = -1.0;  // distance at which unknown space began
        for (ray.next(); ray.t <= limit; ray.next()) {
            if (!grid.contains(ray.x, ray.y, ray.z)) {
                break;
            }
            const std::size_t cell = grid.voxel(ray.x, ray.y, ray.z);
            const uint8_t state = grid.voxels[cell];
            if (state == V_OCCUPIED) {
                break;
            }
            if (state == V_FREE) {
                if (entered >= 0.0 || ++gap > kMaxGap) {
                    break;
                }
                continue;
            }
            const std::size_t column = grid.cell(ray.x, ray.y);
            if (ray.z < map.ground[column] || ray.z > map.ceiling[column]) {
                break;  // underground, or higher than anything that will be explored
            }
            if (entered < 0.0) {
                entered = ray.t;
            } else if (ray.t - entered >= depth_cap) {
                break;
            }
            if (scratch.volume_seen[cell] != scratch.volume_epoch) {
                scratch.volume_seen[cell] = scratch.volume_epoch;
                ++count;
            }
        }
    }
    return count;
}

Viewpoint ViewpointSolver::evaluate(const FrontierGeometry &frontier, const MapSnapshot &map, const Vector &position, double yaw, Scratch &scratch) const {
    const p7_voxel::VoxelGrid &grid = map.grid;
    Viewpoint result;
    result.position = position;
    result.yaw = wrapped(yaw);
    const double c = std::cos(yaw), s = std::sin(yaw);
    const Vector camera = camera_.origin(position, c, s);
    const Vector sensor = map.toCells(camera);
    scratch.visible.clear();
    for (std::size_t i = 0; i < frontier.voxels.size(); ++i) {
        const Vector &voxel = frontier.voxels[i];
        if (camera_.sees(voxel - camera, c, s) && lineOfSight(grid, sensor, grid.cellX(voxel.x()), grid.cellY(voxel.y()), grid.cellZ(voxel.z()))) {
            scratch.visible.push_back(static_cast<int>(i));
        }
    }
    if (scratch.visible.empty()) {
        return result;
    }
    result.area = grid.res * grid.res * static_cast<double>(scratch.visible.size());
    result.volume = grid.res * grid.res * grid.res * static_cast<double>(countUnknown(frontier, map, camera, scratch));
    result.score = params_.area_weight * result.area + params_.volume_weight * result.volume - altitudePenalty(map, position);
    return result;
}

Solution ViewpointSolver::solve(const FrontierGeometry &frontier, const MapSnapshot &map, const MapSnapshot::Start &start, Scratch &scratch) const {
    Solution solution;
    if (frontier.voxels.empty()) {
        return solution;
    }
    collectCandidates(frontier, map, start, scratch, solution);

    struct Ranked {
        double bound;
        double penalty;
        std::size_t voxel;
    };
    const p7_voxel::VoxelGrid &grid = map.grid;
    const auto center = [&](std::size_t voxel) {
        return map.center(static_cast<int>(voxel % grid.nx), static_cast<int>(voxel / grid.nx % grid.ny),
                          static_cast<int>(voxel / (static_cast<std::size_t>(grid.nx) * grid.ny)));
    };
    std::vector<Ranked> ranked;
    ranked.reserve(scratch.pool.size());
    for (const std::size_t voxel : scratch.pool) {
        const Vector position = center(voxel);
        const std::size_t bound = coverageBound(frontier, position, scratch);
        if (bound > 0) {
            const double penalty = altitudePenalty(map, position);
            ranked.push_back({params_.area_weight * grid.res * grid.res * static_cast<double>(bound) - penalty, penalty, voxel});
        }
    }
    std::sort(ranked.begin(), ranked.end(), [](const Ranked &a, const Ranked &b) { return a.bound != b.bound ? a.bound > b.bound : a.voxel < b.voxel; });

    std::vector<Kept> kept;  // best first
    for (const Ranked &candidate : ranked) {
        const double to_beat = kept.size() < kKept ? -std::numeric_limits<double>::infinity() : kept.back().score;
        if (candidate.bound <= to_beat || solution.evaluated >= static_cast<std::size_t>(params_.maximum_evaluations)) {
            break;
        }
        ++solution.evaluated;
        const auto pose = bestYaw(frontier, map, center(candidate.voxel), candidate.penalty, to_beat, scratch);
        if (!pose || pose->score <= to_beat) {
            continue;
        }
        kept.insert(std::upper_bound(kept.begin(), kept.end(), *pose, [](const Kept &a, const Kept &b) { return a.score > b.score; }), *pose);
        if (kept.size() > kKept) {
            kept.pop_back();
        }
    }

    Viewpoint best;
    for (const Kept &pose : kept) {
        const Viewpoint candidate = evaluate(frontier, map, pose.position, pose.yaw, scratch);
        if (candidate.score > best.score) {
            best = candidate;
        }
    }
    if (std::isfinite(best.score)) {
        if (params_.refine) {
            refine(frontier, map, best, scratch);
        }
        solution.best = best;
    }
    return solution;
}

// Moves the pose inside its voxel (never out of it) and turns it a little. The box the drone sweeps
// has to be known free.
void ViewpointSolver::refine(const FrontierGeometry &frontier, const MapSnapshot &map, Viewpoint &best, Scratch &scratch) const {
    static const std::array<std::array<int, 3>, 15> moves{{{{0, 0, 0}}, {{1, 0, 0}}, {{-1, 0, 0}}, {{0, 1, 0}}, {{0, -1, 0}}, {{0, 0, 1}}, {{0, 0, -1}}, {{1, 1, 0}}, {{-1, 1, 0}}, {{1, -1, 0}}, {{-1, -1, 0}}, {{1, 0, 1}}, {{-1, 0, 1}}, {{0, 1, -1}}, {{0, -1, -1}}}};
    const p7_voxel::VoxelGrid &grid = map.grid;
    const Vector base = map.center(grid.cellX(best.position.x()), grid.cellY(best.position.y()), grid.cellZ(best.position.z()));
    const Vector half = Vector::Constant(params_.refine_half_extent + params_.refine_margin);
    double step = params_.refine_fraction * grid.res;
    double turn = params_.refine_yaw_step;
    for (int iteration = 0; iteration < params_.refine_iterations; ++iteration) {
        Viewpoint improved = best;
        for (const auto &move : moves) {
            const Vector position = best.position + step * Vector(move[0], move[1], move[2]);
            if ((position - base).cwiseAbs().maxCoeff() >= 0.5 * grid.res || !map.inHeightBand(position) ||
                !boxFree(grid, best.position.cwiseMin(position) - half, best.position.cwiseMax(position) + half)) {
                continue;
            }
            for (const double delta : {0.0, turn, -turn}) {
                const Viewpoint candidate = evaluate(frontier, map, position, best.yaw + delta, scratch);
                if (candidate.score > improved.score) {
                    improved = candidate;
                }
            }
        }
        best = improved;
        step *= 0.5;
        turn *= 0.5;
    }
}

}  // namespace frontier_viewpoint_optimization
