#pragma once

#include "frontier_viewpoint_optimization/camera_model.hpp"
#include "frontier_viewpoint_optimization/map_snapshot.hpp"

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace frontier_viewpoint_optimization {

struct FrontierGeometry {
    using Vector = Eigen::Vector3d;
    std::vector<Vector> voxels;  // voxel centres
    Vector centroid{0.0, 0.0, 0.0}, min_bound{0.0, 0.0, 0.0}, max_bound{0.0, 0.0, 0.0};
    double width{0.0}, height{0.0};
    double elongation{1.0}, convexity{1.0};
};

struct Viewpoint {
    Eigen::Vector3d position{0.0, 0.0, 0.0};
    double yaw{0.0};
    double area{0.0};    // [m^2] frontier voxels in view
    double volume{0.0};  // [m^3] unknown voxels behind them, each counted once
    double score{-std::numeric_limits<double>::infinity()};
};

struct SolverParams {
    // Candidate positions: grid, shells and altitude layers around the frontier.
    double minimum_offset{0.5};
    double maximum_offset{7.0};
    double anchor_spacing{1.0};
    double vertical_spacing{1.0};
    double shell_step{0.75};
    int maximum_pool{3000};
    // Positions that are ray-cast per frontier, best bound first.
    int maximum_evaluations{400};

    // score = area_weight * area + volume_weight * volume - altitude penalty
    double area_weight{3.0};
    double volume_weight{0.7};
    // A volume ray ends after this much unknown space [m].
    double unknown_depth_cap{3.0};
    // Altitude penalty. The reference is preferred_height above the floor with a height band, else
    // altitude_reference (absolute).
    double preferred_height{3.0};
    double altitude_reference{3.0};
    double altitude_weight{0.25};
    double altitude_excess{2.0};
    double excessive_altitude_weight{1.2};

    // Refinement of the winner inside its voxel.
    bool refine{true};
    int refine_iterations{2};
    double refine_half_extent{0.18};
    double refine_margin{0.01};
    double refine_fraction{0.42};  // of a voxel
    double refine_yaw_step{0.1745};
};

// What solve() found out about one frontier, including everything needed to decide later whether the
// result still holds for a newer map.
struct Solution {
    std::optional<Viewpoint> best;
    // Every voxel the result depends on.
    p7_voxel::LatticeBox influence;
    // Candidate positions the drone could fly at but not get to: if one of them becomes connected,
    // the frontier has to be solved again.
    std::vector<std::array<int, 3>> unconnected;
    // Diagnostics.
    std::size_t tried{0}, connected{0}, evaluated{0};
};

class ViewpointSolver {
public:
    using Vector = Eigen::Vector3d;

    // Work space of one thread, reused between frontiers.
    struct Scratch {
        std::vector<uint32_t> candidate_seen, volume_seen;
        uint32_t candidate_epoch{0}, volume_epoch{0};
        std::vector<std::size_t> pool;
        std::vector<int> visible;
        std::vector<std::pair<double, int>> azimuths;
    };

    ViewpointSolver(const SolverParams &params, const CameraModel &camera) : params_(params), camera_(camera) {}

    // Order of work, cheapest and most selective first:
    //   1. candidate voxels; a voxel that is not connected to the drone is dropped by one array read,
    //   2. per candidate, an upper bound on the frontier voxels in view (range, vertical limit and the
    //      best camera-wide azimuth window; no ray casting),
    //   3. best bound first: every frontier voxel is ray-cast once, then the best yaw is picked among
    //      the visible ones. Stops when the next bound cannot beat the kept candidates,
    //   4. exact score including the unknown volume for the kept candidates,
    //   5. refinement of the winner inside its voxel.
    Solution solve(const FrontierGeometry &frontier, const MapSnapshot &map, const MapSnapshot::Start &start, Scratch &scratch) const;

    // Exact score of one pose: no sampling, every frontier voxel counts for itself.
    Viewpoint evaluate(const FrontierGeometry &frontier, const MapSnapshot &map, const Vector &position, double yaw, Scratch &scratch) const;

    // Every voxel strictly between the sensor's voxel and (x, y, z) is known free. Sensor in cells.
    static bool lineOfSight(const p7_voxel::VoxelGrid &grid, const Vector &sensor_cells, int x, int y, int z);

    // Unknown voxels around the map the solver may look at [voxels].
    static int gridMargin(double resolution, const SolverParams &params);

    // The positions solve() chooses from, and its upper bound on the frontier voxels a camera at a
    // position can see (for tests and diagnostics).
    std::vector<Vector> candidatePositions(const FrontierGeometry &frontier, const MapSnapshot &map, const MapSnapshot::Start &start, Scratch &scratch) const;
    std::size_t coverageBound(const FrontierGeometry &frontier, const Vector &position, Scratch &scratch) const;

    const CameraModel &camera() const { return camera_; }

private:
    // Density of the candidate grid, from the frontier's size, elongation and convexity.
    struct SamplingPlan {
        int along{1}, across{1}, vertical{1}, angular{8}, shells{1};
        double offset{0.5}, shell_step{0.5};
    };
    struct Kept {
        double score{0.0};
        Vector position{0.0, 0.0, 0.0};
        double yaw{0.0};
    };

    SamplingPlan planFor(const FrontierGeometry &frontier, double resolution) const;
    void collectCandidates(const FrontierGeometry &frontier, const MapSnapshot &map, const MapSnapshot::Start &start, Scratch &scratch, Solution &solution) const;
    double altitudePenalty(const MapSnapshot &map, const Vector &position) const;
    std::optional<Kept> bestYaw(const FrontierGeometry &frontier, const MapSnapshot &map, const Vector &position, double penalty, double to_beat, Scratch &scratch) const;
    std::size_t countUnknown(const FrontierGeometry &frontier, const MapSnapshot &map, const Vector &sensor, Scratch &scratch) const;
    void refine(const FrontierGeometry &frontier, const MapSnapshot &map, Viewpoint &best, Scratch &scratch) const;

    SolverParams params_;
    CameraModel camera_;
};

}  // namespace frontier_viewpoint_optimization
