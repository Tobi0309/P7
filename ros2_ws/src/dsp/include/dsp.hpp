#ifndef _DSL_GRID_3D_H_
#define _DSL_GRID_3D_H_

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

#include "dsp_interfaces/srv/path_cost.hpp"
#include "dsp_interfaces/srv/set_goal.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"

#include "dsl/gridsearch.h"
#include "dsl/gridcost.h"
#include "dsl/grid3d.h"
#include "dsl/grid3dconnectivity.h"

#include "octomap_msgs/msg/octomap.hpp"
#include "octomap_msgs/conversions.h"
#include "octomap/octomap.h"

#include "visualization_msgs/msg/marker.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include <memory>
#include <algorithm>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>
#include <Eigen/Dense>
#include <cmath>

namespace dsp
{

// DSL's edge cost is (1 + (cost_a + cost_b) / 2) * |b - a| and every cell costs at least
// DSP_FREE = 1, so each step costs at least 2 * its length. DSL's default heuristic
// (1 * Euclidean distance) is only half of that, which makes the search expand far more cells
// than needed. 2 * Euclidean distance is still admissible and consistent, so paths stay optimal.
class DspGridCost : public dsl::GridCost<3>
{
public:
    double Heur(const dsl::Cell<3> &a, const dsl::Cell<3> &b) const override
    {
        return 2.0 * (a.c - b.c).norm();
    }
};

// GridSearch that gives up after expanding max_expansions voxels (0 = no limit). DSL keeps
// blocked and unknown voxels in the graph at a high cost, so a goal that is not reachable through
// known free space is only "found" after the search has expanded every cheaper voxel, which can
// be most of the grid (seconds per query). The limit makes such queries fail quickly.
class LimitedGridSearch : public dsl::GridSearch<3>
{
public:
    struct LimitReached {};

    LimitedGridSearch(const dsl::Grid<3> &grid, const dsl::GridConnectivity<3> &connectivity,
                      const dsl::GridCost<3> &cost, std::size_t max_expansions)
        : dsl::GridSearch<3>(grid, connectivity, cost, false), max_expansions_(max_expansions) {}

    bool Expand(CellVertex &from, bool fwd = true) override
    {
        if (max_expansions_ > 0 && !(fwd ? from.succExpanded : from.predExpanded)
            && ++expansions_ > max_expansions_) {
            throw LimitReached{};  // caught in request_cost; the search object is discarded
        }
        return dsl::GridSearch<3>::Expand(from, fwd);
    }

    std::size_t expansions() const { return expansions_; }

private:
    std::size_t max_expansions_;
    std::size_t expansions_{0};
};

class Dsp : public rclcpp::Node
{
public:
    Dsp();
    ~Dsp() override;

private:
    // callbac for map
    // 2D
    void occupancy_grid_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    //3D
    void octomap_data_callback(const octomap_msgs::msg::Octomap::SharedPtr msg);
    void updateGDSP(const octomap::OcTree &tree);
    void buildGDSP(const octomap::OcTree &tree);
    void forEachLeafVoxel(const octomap::OcTree &tree,
                          const std::function<void(int, int, int, bool)> &fn) const;
    void buildGraph();

    // Occupancy state and hard obstacle padding
    int voxelIndex(int x, int y, int z) const;
    bool inBounds(int x, int y, int z) const;
    void resetOccupancy();
    void setVoxelState(int x, int y, int z, double state);
    void addPadding(int x, int y, int z, int delta);
    void buildPaddingOffsets();
    double effectiveCost(int idx) const;
    void syncGraphCosts();
    // Writes one voxel's cost into graph_cost_ and the shared DSL grid cell.
    void setGridCost(int idx, double cost);
    // Fresh, lazily expanded search over grid_ (no persistent search graph is kept).
    std::unique_ptr<dsl::GridSearch<3>> makeSearch() const;

    // set starting point of planing
    void handleSetStart(const geometry_msgs::msg::Point::SharedPtr msg);
    void handleSetStartOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
    void setStart(Eigen::Vector3d wpos);
    bool lookupRobotPosition(Eigen::Vector3d &wpos);

    void request_cost(const std::shared_ptr<dsp_interfaces::srv::PathCost::Request> req, std::shared_ptr<dsp_interfaces::srv::PathCost::Response> res);
    float path_distance(const nav_msgs::msg::Path path);
    float point_distance(geometry_msgs::msg::Point p0, geometry_msgs::msg::Point p1);
    bool setSG(dsl::GridSearch<3> &search, Eigen::Vector3d grid_start, Eigen::Vector3d grid_goal);
    // Logs the failure and notifies /dsp/planning_failure (served by frontier_viewpoint_selection).
    void reportPlanningFailure(const std::string &message);

    // Height map:
    void buildHeightMap();
    // Full rebuild of height_cost_map / height_blocked_ (graph rebuilds, parameter changes).
    void buildHeightCostMap();
    void computeColumnHeightCost(int x, int y);
    void syncColumnCosts(int x, int y);
    // Map / floor update: floor, then height and graph costs of changed columns only.
    void refreshHeightCosts();
    void markColumnDirty(int x, int y);
    // Floor height map (P7_topdown_map floor_height_map_node) and hard height limits.
    void floorHeightCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    bool externalFloorAt(double x, double y, double &z_top) const;
    bool heightLimitsEnabled() const;
    // Keeps the drone's own column free between its height and the allowed band, so take-off
    // and a drone outside the band can still plan back into it. Updates the graph if it moved.
    void updateHeightExemption();
    bool heightExempt(int idx) const;
    // True if the voxel at grid position g (voxel units) is outside the height band.
    bool outsideHeightBand(const Eigen::Vector3d &g) const;


    // set ending point of planing
    void handleSetGoal(const std::shared_ptr<dsp_interfaces::srv::SetGoal::Request> req,
                       std::shared_ptr<dsp_interfaces::srv::SetGoal::Response> res);
    bool planPath();
    void publishGoalAhead();
    geometry_msgs::msg::Quaternion pathHeading(size_t idx) const;
    void publishAllPaths();
    nav_msgs::msg::Path dspPathToRosMsg(const dsl::GridPath<3>& dsp_path, bool isSplined);
    nav_msgs::msg::Path dspPathToRosMsg(const std::vector<Eigen::Vector3d>& dsp_path, bool isSplined);
    // Timers
    void pathUpdateCallback();
    void goalPublishCallback();

    void publishOccupancyGrid();
    Eigen::Vector3d posRes(Eigen::Vector3d wpos);

    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr occ_map_viz_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr splinepath_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr set_start_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr set_start_odom_sub_;
    rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr get_octomap_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr get_ocupancy_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr floor_height_sub_;
    rclcpp::TimerBase::SharedPtr path_update_timer;
    rclcpp::TimerBase::SharedPtr goal_publish_timer;

    rclcpp::Service<dsp_interfaces::srv::PathCost>::SharedPtr cost_srv_;
    rclcpp::Service<dsp_interfaces::srv::SetGoal>::SharedPtr set_goal_srv_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr planning_failure_client_;
    rclcpp::TimerBase::SharedPtr ros2top_timer_;
    bool ros2top_registered_{false};

    // dsp variables
    std::shared_ptr<dsl::Grid3d> grid_;
    DspGridCost cost_;
    std::shared_ptr<dsl::Grid3dConnectivity> connectivity_;
    dsl::GridPath<3> path_, splinecells_;
    std::vector<Eigen::Vector3d> splinepath_;

    // Raw per-voxel state from the map: DSP_FREE, dsp_unknown_ or DSP_OCCUPIED.
    std::vector<double> occupancy_map;
    // Number of occupied voxels whose padding covers this voxel (> 0 => padded).
    std::vector<int32_t> padding_count_;
    // Cost currently set in the search graph for each voxel.
    std::vector<double> graph_cost_;
    // Voxel offsets (relative to an occupied voxel) that fall inside the padding.
    std::vector<Eigen::Vector3i> padding_offsets_;
    // obstacle_padding [m] the current padding counts were built with.
    double padding_m_ = -1.0;

    std::vector<int> floor_height_map;
    std::vector<double> height_cost_map;
    // World z of the floor surface per (x, y) column (external floor map, else own floor map,
    // else default_floor_height).
    std::vector<double> floor_top_z_;
    // 1 = voxel centre outside [floor + min_height_above_ground, floor + max_height_above_ground].
    std::vector<uint8_t> height_blocked_;
    // 1 = some voxel (or its padding) in this (x, y) column changed since the last cost refresh.
    std::vector<uint8_t> dirty_column_;
    // Parameters height_cost_map was last built with (a change forces a full rebuild).
    int height_cost_opt_height_ = -1;
    int height_cost_opt_cost_ = -1;
    int height_cost_unknown_ = -1;
    // Exempt cells: column exempt_column_ (x + y * length_voxel), z in [exempt_z_lo_, exempt_z_hi_].
    int exempt_column_ = -1;
    int exempt_z_lo_ = 0;
    int exempt_z_hi_ = -1;
    struct ExternalFloor {
        bool valid = false;
        double x0 = 0.0, y0 = 0.0, res = 0.5;  // lower corner of cell (0, 0)
        int nx = 0, ny = 0;
        std::vector<float> z;
    } external_floor_;
    double min_height_above_ground_ = -1.0e9;
    double max_height_above_ground_ = 1.0e9;
    double default_floor_height_ = 0.0;



    // launch params
    const int DSP_OCCUPIED = 2000000000;
    const double DSP_FREE = 1.0;
    int dsp_unknown_ = 10000;

    int length_voxel = 0;
    int width_voxel = 0;
    int height_voxel = 0;
    double res_octomap;
    double spline_step_;

    Eigen::Vector3d start_pos;
    Eigen::Vector3d goal_pos;
    bool grid_built = false;
    Eigen::Vector3d pmin;

    // Goal as requested (in odom_frame_id); its orientation is forwarded to ego-planner.
    geometry_msgs::msg::PoseStamped goal_pose_;
    bool has_goal_ = false;
    // Latest planned (unsplined) path, one pose per voxel.
    nav_msgs::msg::Path path_msg_;
    bool has_path_ = false;
    size_t path_progress_idx_ = 0;
    bool final_goal_sent_ = false;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;

    // Taken at every callback entry point (map, services, timers, start); the helpers they call
    // assume it is already held, so never lock it again below an entry point.
    std::mutex planning_mutex_;
};

} // namespace

#endif
