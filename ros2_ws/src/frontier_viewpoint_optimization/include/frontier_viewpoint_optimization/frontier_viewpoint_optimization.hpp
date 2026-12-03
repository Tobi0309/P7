#pragma once

#include "frontier_viewpoint_optimization/viewpoint_solver.hpp"

#include <P7_voxel_grid/floor_grid.hpp>

#include <frontier_segmentation/msg/frontier.hpp>
#include <frontier_segmentation/msg/frontier_array.hpp>
#include <frontier_viewpoint_optimization/msg/optimized_frontier.hpp>
#include <frontier_viewpoint_optimization/msg/optimized_frontier_array.hpp>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace frontier_viewpoint_optimization {

// Finds, per frontier, the camera pose that sees it best. Every FrontierArray is one batch: it is
// answered by exactly one OptimizedFrontierArray with the same batch id, as soon as all of its
// frontiers are solved. Frontiers for which nothing changed since an earlier batch keep their
// viewpoint without being solved again.
class FrontierViewpointOptimization final : public rclcpp::Node {
public:
    FrontierViewpointOptimization();
    ~FrontierViewpointOptimization() override;

private:
    using Vector = Eigen::Vector3d;
    using Frontier = frontier_segmentation::msg::Frontier;
    using FrontierArray = frontier_segmentation::msg::FrontierArray;
    using Octomap = octomap_msgs::msg::Octomap;
    using Result = std::pair<uint32_t, Viewpoint>;  // frontier id, viewpoint

    // Result for one set of frontier voxels.
    struct Solved {
        Solution solution;
        uint32_t sequence{0};    // map the solution is known to hold for
        uint64_t last_batch{0};  // last batch that used it
    };
    struct Task {
        uint32_t id{0};
        uint64_t key{0};
        FrontierGeometry geometry;
        Solution solution;
    };
    struct Counts {
        std::size_t reused{0}, solved{0}, poses{0};
    };

    void mapCb(Octomap::SharedPtr message);
    void frontierCb(FrontierArray::SharedPtr message);
    void floorCb(sensor_msgs::msg::PointCloud2::SharedPtr message);
    void cameraInfoCb(sensor_msgs::msg::CameraInfo::SharedPtr message);
    void heartbeatCb();

    // Batch thread.
    void batchLoop();
    void processBatch(const FrontierArray &batch, const Octomap &map_message);
    bool updateSnapshot(const Octomap &message, const std::shared_ptr<const p7_voxel::FloorGrid> &floor);
    bool stillValid(const Solved &solved, const MapSnapshot::Start &start) const;
    void solveFrontiers(const std::vector<const Frontier *> &frontiers, const MapSnapshot::Start &start, std::vector<Result> &results, Counts &counts);
    void solveAll(std::vector<Task> &tasks, const MapSnapshot::Start &start);
    void publish(const FrontierArray &batch, const std::string &frame, const std::vector<Result> &results);
    visualization_msgs::msg::MarkerArray makeMarkers(const std::vector<Result> &results, const std::string &frame, const rclcpp::Time &stamp) const;
    static FrontierGeometry geometryOf(const Frontier &frontier);
    static uint64_t voxelSetKey(const Frontier &frontier, double resolution);

    rclcpp::Subscription<FrontierArray>::SharedPtr frontier_sub_;
    rclcpp::Subscription<Octomap>::SharedPtr map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr floor_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Publisher<msg::OptimizedFrontierArray>::SharedPtr result_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;

    // Shared between the callbacks and the batch thread.
    std::mutex mutex_;
    std::condition_variable wake_;
    FrontierArray::SharedPtr pending_batch_;
    Octomap::SharedPtr latest_map_;
    std::shared_ptr<const p7_voxel::FloorGrid> floor_;
    CameraModel camera_;
    bool camera_changed_{true};
    bool stopping_{false};

    // Batch thread only.
    std::unique_ptr<ViewpointSolver> solver_;
    std::shared_ptr<const MapSnapshot> snapshot_;
    std::shared_ptr<const p7_voxel::FloorGrid> snapshot_floor_;
    uint64_t snapshot_hash_{0};
    MapHistory history_;
    std::unordered_map<uint64_t, Solved> solved_;
    std::vector<ViewpointSolver::Scratch> scratch_;  // one per worker
    uint64_t batch_count_{0};

    std::thread batch_thread_;
    bool ros2top_registered_{false};

    SolverParams solver_params_;
    SnapshotParams snapshot_params_;
    double expected_resolution_{0.5};
    double reachability_max_distance_{25.0};
    int worker_count_{2};
    bool reuse_unchanged_{true};
    bool draw_fov_markers_{true};
    double marker_alpha_{0.45};
    bool diagnostics_{true};
};

}  // namespace frontier_viewpoint_optimization
