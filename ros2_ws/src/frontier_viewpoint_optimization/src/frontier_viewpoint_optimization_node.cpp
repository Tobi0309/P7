#include "frontier_viewpoint_optimization/frontier_viewpoint_optimization.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <octomap/AbstractOcTree.h>
#include <octomap_msgs/conversions.h>
#include <visualization_msgs/msg/marker.hpp>

#include <nlohmann/json.hpp>
#include <ros2top/ros2top.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <iterator>
#include <stdexcept>

namespace frontier_viewpoint_optimization {
namespace {

constexpr double kPi = 3.14159265358979323846;
// A result that no batch asked for during this many batches is dropped.
constexpr uint64_t kKeepBatches = 60;

using Vector = Eigen::Vector3d;

double radians(double degrees) {
    return degrees * kPi / 180.0;
}

Vector asVector(const geometry_msgs::msg::Point &point) {
    return Vector(point.x, point.y, point.z);
}

geometry_msgs::msg::Point asPoint(const Vector &vector) {
    geometry_msgs::msg::Point point;
    point.x = vector.x();
    point.y = vector.y();
    point.z = vector.z();
    return point;
}

uint64_t mix(uint64_t hash, uint64_t value) {
    return (hash ^ value) * 1099511628211ULL;
}

uint64_t messageHash(const octomap_msgs::msg::Octomap &message) {
    uint64_t hash = 14695981039346656037ULL;
    for (const auto value : message.data) {
        hash = mix(hash, static_cast<uint8_t>(value));
    }
    for (const unsigned char value : message.header.frame_id) {
        hash = mix(hash, value);
    }
    return mix(hash, message.binary ? 1 : 2);
}

double milliseconds(std::chrono::steady_clock::time_point since) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - since).count();
}

}  // namespace

FrontierViewpointOptimization::FrontierViewpointOptimization()
    : rclcpp::Node("frontier_viewpoint_optimization_node") {
    const auto frontier_topic = declare_parameter<std::string>("frontier_topic", "/frontier_segments");
    const auto map_topic = declare_parameter<std::string>("octomap_topic", "/octomap_binary_filtered");
    const auto result_topic = declare_parameter<std::string>("optimized_topic", "/frontier_viewpoints");
    const auto marker_topic = declare_parameter<std::string>("fov_marker_topic", "/frontier_viewpoints/fov_markers");
    // Image size and calibration of the camera that builds the coverage map. Until a message arrives
    // (or with an empty topic) the FOV parameters are used.
    const auto camera_info_topic = declare_parameter<std::string>("camera_info_topic", "");
    expected_resolution_ = declare_parameter<double>("planning_voxel_size", 0.5);

    const double hfov = radians(declare_parameter<double>("horizontal_fov_deg", 90.5));
    const double vmin = radians(declare_parameter<double>("vertical_fov_min_deg", -29.5));
    const double vmax = radians(declare_parameter<double>("vertical_fov_max_deg", 29.5));
    camera_.min_range = declare_parameter<double>("min_range", 0.3);
    camera_.max_range = declare_parameter<double>("max_range", 10.0);
    camera_.offset = Vector(declare_parameter<double>("sensor_offset_x", 0.0), declare_parameter<double>("sensor_offset_y", 0.0), declare_parameter<double>("sensor_offset_z", 0.0));

    solver_params_.minimum_offset = declare_parameter<double>("candidate_minimum_offset", 0.5);
    solver_params_.maximum_offset = declare_parameter<double>("candidate_maximum_offset", 7.0);
    solver_params_.anchor_spacing = declare_parameter<double>("candidate_anchor_spacing", 1.0);
    solver_params_.vertical_spacing = declare_parameter<double>("candidate_vertical_spacing", 1.0);
    solver_params_.shell_step = declare_parameter<double>("candidate_shell_step", 0.75);
    solver_params_.maximum_pool = declare_parameter<int>("candidate_maximum_pool", 3000);
    solver_params_.maximum_evaluations = declare_parameter<int>("maximum_evaluations", 400);
    reachability_max_distance_ = declare_parameter<double>("reachability_max_distance", 25.0);
    worker_count_ = declare_parameter<int>("optimization_worker_count", 2);
    reuse_unchanged_ = declare_parameter<bool>("reuse_unchanged_results", true);

    solver_params_.area_weight = declare_parameter<double>("frontier_area_weight", 3.0);
    solver_params_.volume_weight = declare_parameter<double>("new_volume_weight", 0.7);
    solver_params_.unknown_depth_cap = declare_parameter<double>("volume_unknown_depth_cap", 3.0);
    solver_params_.altitude_weight = declare_parameter<double>("altitude_bias_weight", 0.25);
    solver_params_.altitude_reference = declare_parameter<double>("altitude_reference_z", 3.0);
    solver_params_.altitude_excess = declare_parameter<double>("altitude_excess_scale", 2.0);
    solver_params_.excessive_altitude_weight = declare_parameter<double>("excessive_altitude_penalty_weight", 1.2);

    // Terrain-following height limits from the floor height map. Empty topic: off, and the altitude
    // penalty uses the absolute altitude_reference_z instead.
    const auto floor_height_topic = declare_parameter<std::string>("floor_height_topic", "");
    snapshot_params_.height_band = !floor_height_topic.empty();
    snapshot_params_.min_height = declare_parameter<double>("min_height_above_ground", 0.5);
    snapshot_params_.max_height = declare_parameter<double>("max_height_above_ground", 5.0);
    solver_params_.preferred_height = declare_parameter<double>("preferred_height_above_ground", 3.0);
    snapshot_params_.default_floor = declare_parameter<double>("default_floor_height", 0.0);
    // DSP's obstacle_padding: viewpoints closer to an obstacle could never be flown to.
    snapshot_params_.clearance = declare_parameter<double>("obstacle_clearance", 0.5);
    // Unknown space higher above the floor than frontiers can be is not counted. <= 0: no limit.
    snapshot_params_.max_volume_height = declare_parameter<double>("max_volume_height_above_ground", 0.0);

    solver_params_.refine = declare_parameter<bool>("enable_candidate_refining", true);
    solver_params_.refine_iterations = declare_parameter<int>("refinement_iterations", 2);
    solver_params_.refine_half_extent = declare_parameter<double>("refinement_uav_half_extent", 0.18);
    solver_params_.refine_margin = declare_parameter<double>("refinement_clearance_margin", 0.01);
    solver_params_.refine_fraction = declare_parameter<double>("refinement_voxel_fraction", 0.42);
    solver_params_.refine_yaw_step = radians(declare_parameter<double>("refinement_yaw_step_deg", 10.0));
    diagnostics_ = declare_parameter<bool>("enable_diagnostics", true);
    draw_fov_markers_ = declare_parameter<bool>("draw_fov_markers", true);
    marker_alpha_ = declare_parameter<double>("fov_marker_alpha", 0.45);

    // Invalid configuration must be reported explicitly instead of silently changed.
    const auto require = [](bool condition, const std::string &message) {
        if (!condition) {
            throw std::invalid_argument(message);
        }
    };
    require(expected_resolution_ > 0.0, "planning_voxel_size must be positive");
    require(hfov > 0.0 && hfov < kPi, "horizontal_fov_deg must be in (0, 180): the sensor is a camera");
    require(vmin < vmax && vmin > -0.5 * kPi && vmax < 0.5 * kPi, "vertical FOV must be within (-90, 90) and min below max");
    require(camera_.min_range >= 0.0 && camera_.max_range > camera_.min_range, "Invalid sensor range");
    require(solver_params_.minimum_offset >= 0.0 && solver_params_.maximum_offset >= solver_params_.minimum_offset, "Invalid candidate offsets");
    require(solver_params_.anchor_spacing > 0.0 && solver_params_.vertical_spacing > 0.0 && solver_params_.shell_step > 0.0, "Candidate spacing must be positive");
    require(solver_params_.maximum_pool > 0 && solver_params_.maximum_evaluations > 0, "Candidate limits must be positive");
    require(reachability_max_distance_ > 0.0, "reachability_max_distance must be positive");
    require(worker_count_ >= 1 && worker_count_ <= 8, "optimization_worker_count must be between 1 and 8");
    require(solver_params_.unknown_depth_cap > 0.0, "volume_unknown_depth_cap must be positive");
    require(snapshot_params_.clearance >= 0.0, "obstacle_clearance must not be negative");
    require(solver_params_.refine_iterations >= 0 && solver_params_.refine_fraction >= 0.0 && solver_params_.refine_fraction < 0.5, "Invalid refinement parameters");
    require(solver_params_.refine_half_extent >= 0.0 && solver_params_.refine_margin >= 0.0, "Invalid refinement clearance");
    require(marker_alpha_ >= 0.0 && marker_alpha_ <= 1.0, "Invalid marker configuration");
    require(snapshot_params_.min_height < solver_params_.preferred_height && solver_params_.preferred_height < snapshot_params_.max_height,
            "Need min_height_above_ground < preferred_height_above_ground < max_height_above_ground");
    camera_.setFov(hfov, vmin, vmax);

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    result_pub_ = create_publisher<msg::OptimizedFrontierArray>(result_topic, latched);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic, latched);
    frontier_sub_ = create_subscription<FrontierArray>(frontier_topic, latched, std::bind(&FrontierViewpointOptimization::frontierCb, this, std::placeholders::_1));
    map_sub_ = create_subscription<Octomap>(map_topic, latched, std::bind(&FrontierViewpointOptimization::mapCb, this, std::placeholders::_1));
    if (snapshot_params_.height_band) {
        floor_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(floor_height_topic, latched, std::bind(&FrontierViewpointOptimization::floorCb, this, std::placeholders::_1));
        RCLCPP_INFO(get_logger(), "Viewpoints limited to %.2f..%.2f m above the floor (%s), preferred %.2f m", snapshot_params_.min_height, snapshot_params_.max_height, floor_height_topic.c_str(), solver_params_.preferred_height);
    }
    if (!camera_info_topic.empty()) {
        camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(camera_info_topic, rclcpp::SensorDataQoS(), std::bind(&FrontierViewpointOptimization::cameraInfoCb, this, std::placeholders::_1));
    }

    const nlohmann::json metadata = {
        {"description", "Best camera pose per frontier"},
        {"version", "1.0.0"},
        {"node_type", "exploration_viewpoint_optimization"},
        {"topics_subscribed", frontier_topic + ", " + map_topic},
        {"topics_published", result_topic + ", " + marker_topic}};
    ros2top_registered_ = ros2top::register_node("/" + std::string(get_name()), metadata);
    heartbeat_timer_ = create_wall_timer(std::chrono::seconds(3), std::bind(&FrontierViewpointOptimization::heartbeatCb, this));
#ifndef __OPTIMIZE__
    RCLCPP_WARN(get_logger(), "Compiled without optimisation; rebuild with -DCMAKE_BUILD_TYPE=Release.");
#endif
    batch_thread_ = std::thread(&FrontierViewpointOptimization::batchLoop, this);
}

FrontierViewpointOptimization::~FrontierViewpointOptimization() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    wake_.notify_all();
    if (batch_thread_.joinable()) {
        batch_thread_.join();
    }
    if (ros2top_registered_) {
        ros2top::unregister_node("/" + std::string(get_name()));
    }
}

void FrontierViewpointOptimization::heartbeatCb() {
    if (ros2top_registered_) {
        ros2top::heartbeat("/" + std::string(get_name()));
    }
}

void FrontierViewpointOptimization::mapCb(Octomap::SharedPtr message) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_map_ = std::move(message);  // decoded only when a batch needs it
        if (!pending_batch_) {
            return;
        }
    }
    wake_.notify_one();
}

void FrontierViewpointOptimization::frontierCb(FrontierArray::SharedPtr message) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_batch_ = std::move(message);
    }
    wake_.notify_one();
}

void FrontierViewpointOptimization::floorCb(sensor_msgs::msg::PointCloud2::SharedPtr message) {
    auto floor = std::make_shared<p7_voxel::FloorGrid>();
    if (!p7_voxel::fromPointCloud(*message, *floor)) {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!floor_ || !floor_->same(*floor)) {
        floor_ = std::move(floor);
    }
}

void FrontierViewpointOptimization::cameraInfoCb(sensor_msgs::msg::CameraInfo::SharedPtr message) {
    std::lock_guard<std::mutex> lock(mutex_);
    CameraModel camera = camera_;
    if (!camera.setIntrinsics(message->k[0], message->k[4], message->k[2], message->k[5], message->width, message->height)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "Ignoring CameraInfo without a calibration; using the configured FOV.");
        return;
    }
    if (camera.sameImage(camera_)) {
        return;
    }
    camera_ = camera;
    camera_changed_ = true;
    RCLCPP_INFO(get_logger(), "Camera image from CameraInfo: %.1f deg left, %.1f right, %.1f up, %.1f down.", std::atan(camera.tan_left) * 180.0 / kPi, std::atan(camera.tan_right) * 180.0 / kPi,
                std::atan(camera.tan_up) * 180.0 / kPi, std::atan(camera.tan_down) * 180.0 / kPi);
}

void FrontierViewpointOptimization::batchLoop() {
    while (true) {
        FrontierArray::SharedPtr batch;
        Octomap::SharedPtr map;
        {
            // A batch is solved on a map that is at least as new as the one it was segmented on.
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [this]() {
                return stopping_ || (pending_batch_ && latest_map_ && rclcpp::Time(latest_map_->header.stamp) >= rclcpp::Time(pending_batch_->header.stamp));
            });
            if (stopping_) {
                return;
            }
            batch = std::move(pending_batch_);
            pending_batch_.reset();
            map = latest_map_;
        }
        processBatch(*batch, *map);
    }
}

void FrontierViewpointOptimization::processBatch(const FrontierArray &batch, const Octomap &map_message) {
    const auto begin = std::chrono::steady_clock::now();
    ++batch_count_;
    std::shared_ptr<const p7_voxel::FloorGrid> floor;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        floor = floor_;
        if (camera_changed_ || !solver_) {
            solver_ = std::make_unique<ViewpointSolver>(solver_params_, camera_);
            solved_.clear();
            camera_changed_ = false;
        }
    }
    std::vector<Result> results;
    const std::string &frame = map_message.header.frame_id;
    if (frame != batch.header.frame_id) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "OctoMap frame '%s' and frontier frame '%s' differ; no viewpoints.", frame.c_str(), batch.header.frame_id.c_str());
        publish(batch, frame, results);
        return;
    }
    if (!updateSnapshot(map_message, floor)) {
        publish(batch, frame, results);
        return;
    }
    const double map_ms = milliseconds(begin);

    const Vector origin = asVector(batch.origin);
    const MapSnapshot::Start start = snapshot_->start(origin);
    if (!start.found && !batch.frontiers.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "No flyable space within 3 m of (%.2f, %.2f, %.2f); no viewpoint is reachable.", origin.x(), origin.y(), origin.z());
    }

    // Frontiers that no viewpoint within reachability_max_distance of the drone could see have to
    // wait - unless nothing else has a viewpoint: a long flight is better than none.
    std::vector<const Frontier *> near, far;
    for (const Frontier &frontier : batch.frontiers) {
        const Vector outside = (asVector(frontier.min_bound) - origin).cwiseMax(origin - asVector(frontier.max_bound)).cwiseMax(0.0);
        (outside.norm() > reachability_max_distance_ + solver_->camera().max_range ? far : near).push_back(&frontier);
    }
    Counts counts;
    const auto solve_begin = std::chrono::steady_clock::now();
    solveFrontiers(near, start, results, counts);
    if (results.empty() && start.found) {
        solveFrontiers(far, start, results, counts);
    }
    const double solve_ms = milliseconds(solve_begin);
    for (auto it = solved_.begin(); it != solved_.end();) {
        it = it->second.last_batch + kKeepBatches < batch_count_ ? solved_.erase(it) : std::next(it);
    }
    publish(batch, frame, results);
    if (diagnostics_) {
        RCLCPP_INFO(get_logger(), "Batch %u%s: %zu frontiers, %zu unchanged, %zu solved (%zu poses), %zu far away; %zu viewpoints. Map %.1f ms, solving %.1f ms, total %.1f ms.", batch.batch_id,
                    batch.prefetch ? " (prefetch)" : "", batch.frontiers.size(), counts.reused, counts.solved, counts.poses, far.size(), results.size(), map_ms, solve_ms, milliseconds(begin));
    }
}

// Takes over the results that still hold and solves the other frontiers.
void FrontierViewpointOptimization::solveFrontiers(const std::vector<const Frontier *> &frontiers, const MapSnapshot::Start &start, std::vector<Result> &results, Counts &counts) {
    std::vector<Task> tasks;
    for (const Frontier *frontier : frontiers) {
        const uint64_t key = voxelSetKey(*frontier, expected_resolution_);
        const auto known = solved_.find(key);
        if (reuse_unchanged_ && known != solved_.end() && stillValid(known->second, start)) {
            known->second.sequence = history_.sequence();
            known->second.last_batch = batch_count_;
            if (known->second.solution.best) {
                results.emplace_back(frontier->id, *known->second.solution.best);
            }
            ++counts.reused;
            continue;
        }
        Task task;
        task.id = frontier->id;
        task.key = key;
        task.geometry = geometryOf(*frontier);
        tasks.push_back(std::move(task));
    }
    solveAll(tasks, start);
    counts.solved += tasks.size();
    for (Task &task : tasks) {
        counts.poses += task.solution.evaluated;
        if (task.solution.best) {
            results.emplace_back(task.id, *task.solution.best);
        }
        Solved &solved = solved_[task.key];
        solved.solution = std::move(task.solution);
        solved.sequence = history_.sequence();
        solved.last_batch = batch_count_;
    }
}

bool FrontierViewpointOptimization::updateSnapshot(const Octomap &message, const std::shared_ptr<const p7_voxel::FloorGrid> &floor) {
    const uint64_t hash = messageHash(message);
    if (snapshot_ && hash == snapshot_hash_ && floor == snapshot_floor_) {
        return true;
    }
    const std::unique_ptr<octomap::AbstractOcTree> abstract(octomap_msgs::msgToMap(message));
    const auto *tree = dynamic_cast<const octomap::OcTree *>(abstract.get());
    if (!tree) {
        RCLCPP_ERROR(get_logger(), "The OctoMap is not an octomap::OcTree.");
        return false;
    }
    if (std::abs(tree->getResolution() - expected_resolution_) > 1.0e-5) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "OctoMap resolution %.3f differs from planning voxel %.3f", tree->getResolution(), expected_resolution_);
        return false;
    }
    p7_voxel::VoxelGrid grid;
    if (!p7_voxel::fromOcTree(*tree, grid, ViewpointSolver::gridMargin(expected_resolution_, solver_params_))) {
        return false;
    }
    MapSnapshot::FloorLookup lookup;
    if (floor) {
        lookup = [&floor](double x, double y, double &z) { return floor->nearest(x, y, z); };
    }
    auto snapshot = std::make_shared<const MapSnapshot>(std::move(grid), lookup, snapshot_params_);
    history_.update(snapshot_.get(), *snapshot);
    snapshot_ = std::move(snapshot);
    snapshot_floor_ = floor;
    snapshot_hash_ = hash;
    return true;
}

// Whether solving again would give the same result: nothing it depends on has changed, its viewpoint
// can still be reached, and no position became reachable that was cut off before.
bool FrontierViewpointOptimization::stillValid(const Solved &solved, const MapSnapshot::Start &start) const {
    if (history_.changedSince(solved.solution.influence, solved.sequence)) {
        return false;
    }
    const p7_voxel::VoxelGrid &grid = snapshot_->grid;
    const auto connected = [&](int x, int y, int z) { return grid.contains(x, y, z) && start.contains(snapshot_->component[grid.voxel(x, y, z)]); };
    if (solved.solution.best) {
        const Vector &p = solved.solution.best->position;
        if (!connected(grid.cellX(p.x()), grid.cellY(p.y()), grid.cellZ(p.z()))) {
            return false;
        }
    }
    return std::none_of(solved.solution.unconnected.begin(), solved.solution.unconnected.end(),
                        [&](const std::array<int, 3> &cell) { return connected(cell[0] - grid.lat_x, cell[1] - grid.lat_y, cell[2] - grid.lat_z); });
}

void FrontierViewpointOptimization::solveAll(std::vector<Task> &tasks, const MapSnapshot::Start &start) {
    const std::size_t workers = std::min<std::size_t>(tasks.size(), static_cast<std::size_t>(worker_count_));
    if (scratch_.size() < workers) {
        scratch_.resize(workers);
    }
    std::atomic<std::size_t> next{0};
    const auto work = [&](std::size_t worker) {
        for (std::size_t i = next++; i < tasks.size(); i = next++) {
            tasks[i].solution = solver_->solve(tasks[i].geometry, *snapshot_, start, scratch_[worker]);
        }
    };
    std::vector<std::future<void>> others;
    for (std::size_t worker = 1; worker < workers; ++worker) {
        others.push_back(std::async(std::launch::async, work, worker));
    }
    if (workers > 0) {
        work(0);
    }
    for (auto &other : others) {
        other.get();
    }
}

FrontierGeometry FrontierViewpointOptimization::geometryOf(const Frontier &frontier) {
    FrontierGeometry geometry;
    geometry.voxels.reserve(frontier.voxels.size());
    for (const auto &voxel : frontier.voxels) {
        geometry.voxels.push_back(asVector(voxel));
    }
    geometry.centroid = asVector(frontier.centroid);
    geometry.min_bound = asVector(frontier.min_bound);
    geometry.max_bound = asVector(frontier.max_bound);
    geometry.width = frontier.width;
    geometry.height = frontier.height;
    geometry.elongation = frontier.elongation_ratio;
    geometry.convexity = frontier.convexity_ratio;
    return geometry;
}

// Identifies a frontier by its voxels, whatever their order. Frontier ids are no help here: merging
// and splitting moves an id to other voxels and voxels to other ids.
uint64_t FrontierViewpointOptimization::voxelSetKey(const Frontier &frontier, double resolution) {
    std::vector<std::array<int, 3>> voxels;
    voxels.reserve(frontier.voxels.size());
    for (const auto &p : frontier.voxels) {
        voxels.push_back({p7_voxel::latticeIndex(p.x, resolution), p7_voxel::latticeIndex(p.y, resolution), p7_voxel::latticeIndex(p.z, resolution)});
    }
    std::sort(voxels.begin(), voxels.end());
    uint64_t hash = mix(14695981039346656037ULL, voxels.size());
    for (const auto &voxel : voxels) {
        for (const int value : voxel) {
            hash = mix(hash, static_cast<uint32_t>(value));
        }
    }
    return hash;
}

void FrontierViewpointOptimization::publish(const FrontierArray &batch, const std::string &frame, const std::vector<Result> &results) {
    const rclcpp::Time stamp = now();
    msg::OptimizedFrontierArray output;
    output.header.frame_id = frame;
    output.header.stamp = stamp;
    output.batch_id = batch.batch_id;
    output.prefetch = batch.prefetch;
    output.viewpoints.reserve(results.size());
    for (const Result &result : results) {
        const Viewpoint &v = result.second;
        msg::OptimizedFrontier viewpoint;
        viewpoint.id = result.first;
        viewpoint.viewpoint.header = output.header;
        viewpoint.viewpoint.pose.position = asPoint(v.position);
        viewpoint.viewpoint.pose.orientation.z = std::sin(0.5 * v.yaw);
        viewpoint.viewpoint.pose.orientation.w = std::cos(0.5 * v.yaw);
        viewpoint.observable_frontier_area = v.area;
        viewpoint.expected_new_volume = v.volume;
        viewpoint.information_gain = v.area + v.volume;
        viewpoint.objective_score = v.score;
        output.viewpoints.push_back(viewpoint);
    }
    result_pub_->publish(output);
    marker_pub_->publish(makeMarkers(results, frame, stamp));
}

visualization_msgs::msg::MarkerArray FrontierViewpointOptimization::makeMarkers(const std::vector<Result> &results, const std::string &frame, const rclcpp::Time &stamp) const {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = frame;
    clear.header.stamp = stamp;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);

    for (const Result &result : results) {
        const Viewpoint &v = result.second;
        visualization_msgs::msg::Marker arrow;
        arrow.header = clear.header;
        arrow.ns = "frontier_viewpoint_arrow";
        arrow.id = static_cast<int>(result.first);
        arrow.action = visualization_msgs::msg::Marker::ADD;
        arrow.type = visualization_msgs::msg::Marker::ARROW;
        arrow.pose.position = asPoint(v.position);
        arrow.pose.orientation.z = std::sin(0.5 * v.yaw);
        arrow.pose.orientation.w = std::cos(0.5 * v.yaw);
        arrow.scale.x = 1.25;
        arrow.scale.y = 0.15;
        arrow.scale.z = 0.15;
        const float intensity = static_cast<float>(1.0 - ((result.first % 16) + 2) / 18.0);
        arrow.color.r = intensity;
        arrow.color.g = intensity;
        arrow.color.b = intensity;
        arrow.color.a = 1.0f;
        markers.markers.push_back(arrow);
        if (!draw_fov_markers_) {
            continue;
        }
        // The camera's viewing pyramid out to max_range.
        visualization_msgs::msg::Marker fov;
        fov.header = arrow.header;
        fov.ns = "frontier_sensor_fov";
        fov.id = arrow.id;
        fov.action = visualization_msgs::msg::Marker::ADD;
        fov.type = visualization_msgs::msg::Marker::LINE_LIST;
        fov.pose.orientation.w = 1.0;
        fov.scale.x = 0.035;
        fov.color = arrow.color;
        fov.color.a = static_cast<float>(marker_alpha_);
        const CameraModel &camera = solver_->camera();
        const double c = std::cos(v.yaw), s = std::sin(v.yaw);
        const Vector origin = camera.origin(v.position, c, s);
        const auto corner = [&](double left, double up) {
            const Vector direction(c - s * left, s + c * left, up);
            return Vector(origin + camera.max_range * direction.normalized());
        };
        const std::array<Vector, 4> corners{corner(camera.tan_left, camera.tan_up), corner(-camera.tan_right, camera.tan_up),
                                            corner(-camera.tan_right, -camera.tan_down), corner(camera.tan_left, -camera.tan_down)};
        for (std::size_t i = 0; i < corners.size(); ++i) {
            for (const Vector &end : {origin, corners[(i + 1) % corners.size()]}) {
                fov.points.push_back(asPoint(corners[i]));
                fov.points.push_back(asPoint(end));
            }
        }
        markers.markers.push_back(std::move(fov));
    }
    return markers;
}

}  // namespace frontier_viewpoint_optimization

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<frontier_viewpoint_optimization::FrontierViewpointOptimization>());
    rclcpp::shutdown();
    return 0;
}
