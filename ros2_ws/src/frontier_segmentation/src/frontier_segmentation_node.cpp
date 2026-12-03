#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <P7_voxel_grid/floor_grid.hpp>
#include <P7_voxel_grid/voxel_grid.hpp>
#include "frontier_segmentation/ground_evidence.hpp"
#include "frontier_segmentation/msg/batch_request.hpp"
#include "frontier_segmentation/msg/frontier_array.hpp"
#include "frontier_segmentation/msg/frontier.hpp"
#include "ros2top/ros2top.hpp"

namespace
{
  // Lattice indices (P7_voxel_grid/voxel_grid.hpp) and the voxel's centre.
  struct Voxel
  {
    int x, y, z;
    double wx, wy, wz;
  };
  using Component = std::vector<Voxel>;

  int64_t key3(int x, int y, int z)
  {
    // Pack signed 21-bit voxel coordinates. Adequate for normal mapping extents.
    constexpr int64_t mask = (1LL << 21) - 1;
    return ((static_cast<int64_t>(x) & mask) << 42) |
           ((static_cast<int64_t>(y) & mask) << 21) |
           (static_cast<int64_t>(z) & mask);
  }

  std::vector<Eigen::Vector2d> convexHull(std::vector<Eigen::Vector2d> p)
  {
    std::sort(p.begin(), p.end(), [](const auto &a, const auto &b)
              { return a.x() == b.x() ? a.y() < b.y() : a.x() < b.x(); });
    p.erase(std::unique(p.begin(), p.end(), [](const auto &a, const auto &b)
                        { return (a - b).norm() < 1e-8; }),
            p.end());
    if (p.size() < 3)
      return p;
    std::vector<Eigen::Vector2d> h;
    for (const auto &v : p)
    {
      while (h.size() >= 2 && (h.back() - h[h.size() - 2]).x() * (v - h.back()).y() -
                                      (h.back() - h[h.size() - 2]).y() * (v - h.back()).x() <=
                                  0)
        h.pop_back();
      h.push_back(v);
    }
    const size_t lower = h.size();
    for (int i = static_cast<int>(p.size()) - 2; i >= 0; --i)
    {
      const auto &v = p[static_cast<size_t>(i)];
      while (h.size() > lower && (h.back() - h[h.size() - 2]).x() * (v - h.back()).y() -
                                         (h.back() - h[h.size() - 2]).y() * (v - h.back()).x() <=
                                     0)
        h.pop_back();
      h.push_back(v);
    }
    if (!h.empty())
      h.pop_back();
    return h;
  }

  double polygonArea(const std::vector<Eigen::Vector2d> &p)
  {
    if (p.size() < 3)
      return 0.0;
    double a = 0.0;
    for (size_t i = 0; i < p.size(); ++i)
    {
      const auto &u = p[i], &v = p[(i + 1) % p.size()];
      a += u.x() * v.y() - v.x() * u.y();
    }
    return std::abs(a) * 0.5;
  }
}

class FrontierSegmentationNode : public rclcpp::Node
{
public:
  using BatchRequest = frontier_segmentation::msg::BatchRequest;

  FrontierSegmentationNode() : Node("frontier_segmentation")
  {
    input_topic_ = declare_parameter<std::string>("octomap_topic", "/octomap_full");
    sensor_model_ = declare_parameter<std::string>("sensor_model", "livox_mid360");
    sensor_frame_ = declare_parameter<std::string>("sensor_frame", "livox_frame");
    world_frame_ = declare_parameter<std::string>("world_frame", "camera_init");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "body");
    occupied_threshold_ = declare_parameter<double>("occupied_threshold", 0.5);
    min_frontier_voxels_ = declare_parameter<int>("min_frontier_voxels", 8);
    max_frontier_voxels_ = declare_parameter<int>("max_frontier_voxels", 1200);
    max_width_ = declare_parameter<double>("max_width_m", 12.0);
    max_height_ = declare_parameter<double>("max_height_m", 8.0);
    max_extent_ = declare_parameter<double>("max_extent_m", 15.0);
    // Also split clusters by their shape (the next two parameters). The shape is always published:
    // viewpoint optimization samples long and irregular frontiers more densely either way.
    use_shape_splitting_ = declare_parameter<bool>("use_shape_splitting", false);
    max_elongation_ = declare_parameter<double>("max_elongation_ratio", 4.0);
    min_convexity_ = declare_parameter<double>("min_convexity_ratio", 0.45);
    min_range_ = declare_parameter<double>("min_range_m", -1.0);
    max_range_ = declare_parameter<double>("max_range_m", -1.0);
    camera_hfov_ = declare_parameter<double>("camera_hfov_deg", 90.0);
    camera_vfov_ = declare_parameter<double>("camera_vfov_deg", 64.0);
    lidar_hfov_ = declare_parameter<double>("lidar_hfov_deg", 360.0);
    lidar_vfov_ = declare_parameter<double>("lidar_vfov_deg", 59.0);
    lidar_axis_pitch_ = declare_parameter<double>("lidar_axis_pitch_deg", 0.0);
    design_range_ = declare_parameter<double>("frontier_design_range_m", 10.0);
    use_fov_extent_limits_ = declare_parameter<bool>("use_fov_extent_limits", false);
    positive_z_is_up_ = declare_parameter<bool>("positive_z_is_up", true);
    viz_topic_ = declare_parameter<std::string>("marker_topic", "/frontier_segments/markers");
    frontier_topic_ = declare_parameter<std::string>("frontier_topic", "/frontier_segments");
    diagnostics_ = declare_parameter<bool>("diagnostics", false);
    // On demand: maps are only stored; one segmentation runs per batch request (from the viewpoint
    // selector). Off: every map is segmented.
    on_demand_ = declare_parameter<bool>("on_demand", false);
    const auto request_topic = declare_parameter<std::string>("batch_request_topic", "/frontier_navigation/batch_request");
    // Frontier height cap: a voxel more than max_frontier_height_above_ground [m] above the floor
    // (organized PointCloud2 from P7_topdown_map floor_height_map_node) is never a frontier voxel,
    // so open space above the trees does not form large frontiers. Empty topic: no cap.
    floor_height_topic_ = declare_parameter<std::string>("floor_height_topic", "");
    max_frontier_height_ = declare_parameter<double>("max_frontier_height_above_ground", 8.0);
    // Floor [m] where the floor map has no value (take-off level in camera_init).
    default_floor_height_ = declare_parameter<double>("default_floor_height", 0.0);
    // Holes that grazing rays cut into the floor of the OctoMap are not frontiers where this LiDAR
    // cloud (in world_frame, the whole LiDAR and not only the camera image) has measured the ground
    // in ground_min_scans scans; see ground_evidence.hpp. Needs the floor height map. Empty: off.
    ground_topic_ = declare_parameter<std::string>("ground_evidence_topic", "");
    ground_max_range_ = declare_parameter<double>("ground_max_range_m", 25.0);
    ground_evidence_ = frontier_segmentation::GroundEvidence(declare_parameter<int>("ground_min_scans", 3));
    if (!(max_frontier_height_ > 0.0))
      throw std::invalid_argument("max_frontier_height_above_ground must be > 0.");

    // Default ranges follow the selected sensor. Override explicitly if needed.
    if (min_range_ < 0.0)
      min_range_ = (sensor_model_ == "camera") ? 0.4 : 0.2;
    if (max_range_ < 0.0)
      max_range_ = (sensor_model_ == "camera") ? 6.0 : 40.0;
    applySensorExtentDefaults();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    sub_ = create_subscription<octomap_msgs::msg::Octomap>(input_topic_, rclcpp::QoS(1).transient_local(), std::bind(&FrontierSegmentationNode::mapReceived, this, std::placeholders::_1));
    if (!floor_height_topic_.empty())
    {
      floor_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          floor_height_topic_, rclcpp::QoS(1).reliable().transient_local(),
          std::bind(&FrontierSegmentationNode::floorReceived, this, std::placeholders::_1));
      RCLCPP_INFO(get_logger(), "Frontier voxels capped at %.2f m above the floor (%s).",
                  max_frontier_height_, floor_height_topic_.c_str());
      if (!ground_topic_.empty())
      {
        ground_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            ground_topic_, rclcpp::SensorDataQoS(),
            std::bind(&FrontierSegmentationNode::groundCloudReceived, this, std::placeholders::_1));
        RCLCPP_INFO(get_logger(), "Floor holes are checked against the LiDAR ground returns on %s.", ground_topic_.c_str());
      }
    }
    if (on_demand_)
    {
      request_sub_ = create_subscription<BatchRequest>(
          request_topic, rclcpp::QoS(1).reliable().transient_local(),
          [this](BatchRequest::ConstSharedPtr request)
          {
            pending_request_ = *request;
            runRequestedBatch();
          });
      request_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]()
                                         { runRequestedBatch(); });
    }
    const auto output_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    frontier_pub_ = create_publisher<frontier_segmentation::msg::FrontierArray>(frontier_topic_, output_qos);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(viz_topic_, output_qos);

    // 1. Initialize and Register the Node with metadata
    nlohmann::json node_info;
    node_info["description"] = "Frontier Segmentation Process";
    node_info["node_type"] = "navigation_processor";

    // Pass the rclcpp Node pointer and the node name string
    bool success = ros2top::register_node(this->get_name(), node_info);

    if (success) {
        RCLCPP_INFO(get_logger(), "Successfully registered with ros2top!");

        // 2. Set up a periodic heartbeat timer (ros2top expects updates to stay active)
        ros2top_timer_ = create_wall_timer(
            std::chrono::seconds(1),
            [this]() {
                ros2top::heartbeat(this->get_name());
            }
        );
    } else {
        RCLCPP_WARN(get_logger(), "ros2top registration failed.");
    }

    marker_republish_timer_ = create_wall_timer(std::chrono::seconds(1),[this]()
        {
          if (last_marker_array_)
            marker_pub_->publish(*last_marker_array_);
        });
#ifndef __OPTIMIZE__
    RCLCPP_WARN(get_logger(), "Compiled without optimisation; rebuild with -DCMAKE_BUILD_TYPE=Release.");
#endif
    RCLCPP_INFO(get_logger(), "Listening to %s; sensor_model=%s, min/max range=%.2f/%.2f m, positive_z_is_up=%s, shape splitting %s", input_topic_.c_str(), sensor_model_.c_str(), min_range_, max_range_, positive_z_is_up_ ? "true" : "false", use_shape_splitting_ ? "on" : "off");
  }

  ~FrontierSegmentationNode() override
  {
    // Cleanly notify ros2top that this process is shutting down
    ros2top::unregister_node(this->get_name());
  }

private:
  void applySensorExtentDefaults()
  {
    if (!use_fov_extent_limits_)
      return;
    const double r = std::min(design_range_, max_range_);
    if (sensor_model_ == "camera")
    {
      max_width_ = std::min(max_width_, 2.0 * r * std::tan(camera_hfov_ * M_PI / 360.0));
      max_height_ = std::min(max_height_, 2.0 * r * std::tan(camera_vfov_ * M_PI / 360.0));
    }
    else
    {
      // Full 360-degree azimuth: diameter is bounded by 2r, not tan(FOV/2).
      max_width_ = std::min(max_width_, 2.0 * r);
      max_height_ = std::min(max_height_, 2.0 * r * std::tan(lidar_vfov_ * M_PI / 360.0));
    }
  }

  void floorReceived(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    p7_voxel::FloorGrid floor;
    if (!p7_voxel::fromPointCloud(*msg, floor))
      return;
    if (!floor_ || !floor_->same(floor))
      terrain_outdated_ = true;
    floor_ = std::move(floor);
  }

  // Remembers which voxels the LiDAR has hit (cheap: one counter per return).
  void groundCloudReceived(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (msg->header.frame_id != world_frame_)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                           "Ground evidence cloud is in frame '%s', expected '%s'; ignored.",
                           msg->header.frame_id.c_str(), world_frame_.c_str());
      return;
    }
    Eigen::Vector3d robot;
    try
    {
      const auto tf = tf_buffer_->lookupTransform(world_frame_, robot_frame_, tf2::TimePointZero);
      robot = Eigen::Vector3d(tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
    }
    catch (const tf2::TransformException &)
    {
      return;  // reported when a map is segmented
    }
    ground_evidence_.beginScan();
    const double limit = ground_max_range_ * ground_max_range_;
    sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
    for (; x != x.end(); ++x, ++y, ++z)
    {
      const Eigen::Vector3d p(*x, *y, *z);
      if (p.allFinite() && (p - robot).squaredNorm() <= limit)
        ground_evidence_.add(p7_voxel::latticeIndex(p.x(), evidence_resolution_),
                             p7_voxel::latticeIndex(p.y(), evidence_resolution_),
                             p7_voxel::latticeIndex(p.z(), evidence_resolution_));
    }
  }

  // True if the voxel centre is more than max_frontier_height_above_ground above the floor.
  bool aboveFrontierCap(const Voxel &voxel) const
  {
    if (floor_height_topic_.empty())
      return false;
    double floor = default_floor_height_;
    if (floor_)
      floor_->at(voxel.wx, voxel.wy, floor);
    return voxel.wz - floor > max_frontier_height_;
  }

  void mapReceived(const octomap_msgs::msg::Octomap::SharedPtr msg)
  {
    if (!on_demand_)
    {
      segmentMap(msg, nullptr);
      return;
    }
    latest_map_ = msg;
    latest_map_received_ = now();
    runRequestedBatch();
  }

  // Answers the open request with the first map received at or after its not_before. Receive times
  // are compared because the stamps are LiDAR time, which need not be this node's clock. If no new
  // map arrives for a second, the latest one has to do.
  void runRequestedBatch()
  {
    if (!pending_request_ || !latest_map_)
      return;
    const rclcpp::Time not_before(pending_request_->not_before, get_clock()->get_clock_type());
    if (latest_map_received_ < not_before && now() < not_before + rclcpp::Duration::from_seconds(1.0))
      return;
    const BatchRequest request = *pending_request_;
    if (segmentMap(latest_map_, &request))
      pending_request_.reset();
  }

  // Returns false if the map could not be processed.
  bool segmentMap(const octomap_msgs::msg::Octomap::SharedPtr msg, const BatchRequest *request)
  {
    const auto started = std::chrono::steady_clock::now();
    if (msg->header.frame_id != world_frame_)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "OctoMap frame '%s' does not match configured world frame '%s'. Skipping map",
                           msg->header.frame_id.c_str(), world_frame_.c_str());
      return false;
    }

    Eigen::Vector3d robot_origin(0.0, 0.0, 0.0);
    try
    {
      const auto tf = tf_buffer_->lookupTransform(
          world_frame_, robot_frame_, msg->header.stamp,
          rclcpp::Duration::from_seconds(0.1));
      robot_origin = Eigen::Vector3d(tf.transform.translation.x,
                                     tf.transform.translation.y,
                                     tf.transform.translation.z);
    }
    catch (const tf2::TransformException &e)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Cannot transform robot frame '%s' into world frame '%s'. Skipping map: %s",
                           robot_frame_.c_str(), world_frame_.c_str(), e.what());
      return false;
    }

    // Expand the OctoMap into a consistent native-resolution voxel snapshot.
    std::unique_ptr<octomap::AbstractOcTree> abstract_tree(octomap_msgs::msgToMap(*msg));
    auto *tree = dynamic_cast<octomap::OcTree *>(abstract_tree.get());
    if (!tree)
    {
      RCLCPP_ERROR(get_logger(), "Input Octomap is not an octomap::OcTree (id=%s)", msg->id.c_str());
      return false;
    }
    const double res = tree->getResolution();
    tree->setOccupancyThres(occupied_threshold_);
    p7_voxel::VoxelGrid current;
    if (!p7_voxel::fromOcTree(*tree, current))
      return false;  // nothing mapped yet
    std::swap(previous_, grid_);
    grid_ = std::move(current);

    const bool first_map = !have_previous_octomap_;
    const bool resolution_changed = first_map || std::abs(previous_.res - res) > 1e-9;
    if (resolution_changed)
    {
      previous_ = p7_voxel::VoxelGrid();
      previous_.res = res;
      published_segments_.clear();
      published_segment_recent_.clear();
      published_segment_ids_.clear();
      ground_ = frontier_segmentation::ColumnMap();
    }
    if (std::abs(evidence_resolution_ - res) > 1e-9)
    {
      RCLCPP_WARN(get_logger(), "Map resolution is %.3f m; ground evidence starts over.", res);
      evidence_resolution_ = res;
      ground_evidence_ = frontier_segmentation::GroundEvidence(static_cast<int>(get_parameter("ground_min_scans").as_int()));
      terrain_outdated_ = true;
    }
    have_previous_octomap_ = true;

    // Frontier status depends on the 26-neighbourhood. A changed map voxel
    // therefore dirties itself and its immediate neighbours.
    std::vector<uint8_t> dirty(grid_.voxels.size(), 0);
    size_t changed_voxels = 0;
    const auto markDirty = [&](int lx, int ly, int lz)
    {
      ++changed_voxels;
      const int x = lx - grid_.lat_x, y = ly - grid_.lat_y, z = lz - grid_.lat_z;
      for (int k = std::max(0, z - 1); k <= std::min(grid_.nz - 1, z + 1); ++k)
        for (int j = std::max(0, y - 1); j <= std::min(grid_.ny - 1, y + 1); ++j)
          for (int i = std::max(0, x - 1); i <= std::min(grid_.nx - 1, x + 1); ++i)
            dirty[grid_.voxel(i, j, k)] = 1;
    };
    for (int z = 0; z < grid_.nz; ++z)
      for (int y = 0; y < grid_.ny; ++y)
        for (int x = 0; x < grid_.nx; ++x)
          if (grid_.voxels[grid_.voxel(x, y, z)] != previous_.atLattice(grid_.lat_x + x, grid_.lat_y + y, grid_.lat_z + z))
            markDirty(grid_.lat_x + x, grid_.lat_y + y, grid_.lat_z + z);
    for (int z = 0; z < previous_.nz; ++z)
      for (int y = 0; y < previous_.ny; ++y)
        for (int x = 0; x < previous_.nx; ++x)
          if (!grid_.contains(previous_.lat_x + x - grid_.lat_x, previous_.lat_y + y - grid_.lat_y, previous_.lat_z + z - grid_.lat_z) &&
              previous_.voxels[previous_.voxel(x, y, z)] != p7_voxel::V_UNKNOWN)
            markDirty(previous_.lat_x + x, previous_.lat_y + y, previous_.lat_z + z);

    // New ground evidence changes the status of the voxels at the surface.
    const frontier_segmentation::ColumnMap old_ground = std::move(ground_);
    ground_ = measuredGround();
    for (int y = 0; y < ground_.ny; ++y)
      for (int x = 0; x < ground_.nx; ++x)
      {
        const int now_surface = ground_.value[static_cast<size_t>(y) * ground_.nx + x];
        const int old_surface = old_ground.at(ground_.lat_x + x, ground_.lat_y + y);
        if (now_surface == old_surface)
          continue;
        for (const int surface : {now_surface, old_surface})
          if (surface != frontier_segmentation::kNoGround)
            for (int lz = surface - 1; lz <= surface + 1; ++lz)
              markDirty(ground_.lat_x + x, ground_.lat_y + y, lz);
      }

    if (changed_voxels == 0 && !on_demand_)
      return true;

    // `recent` describes a change in frontier membership that should trigger
    // viewpoint work. Clear the event flag for this publication; unchanged
    // frontier IDs and geometry remain persistent.
    published_segment_recent_.resize(published_segments_.size(), false);
    std::fill(published_segment_recent_.begin(), published_segment_recent_.end(), false);

    // Invalid voxels are removed in-place; the remaining cluster keeps its ID.
    size_t removed_frontier_voxels = 0;
    std::vector<Component> retained_segments;
    std::vector<bool> retained_recent;
    std::vector<uint32_t> retained_ids;
    retained_segments.reserve(published_segments_.size());
    retained_recent.reserve(published_segments_.size());
    retained_ids.reserve(published_segments_.size());

    for (size_t i = 0; i < published_segments_.size(); ++i)
    {
      Component retained;
      retained.reserve(published_segments_[i].size());
      for (const auto &voxel : published_segments_[i])
      {
        // Checked for every voxel: the floor map (height cap) and the ground evidence can change
        // without the OctoMap changing.
        if (isFrontierVoxel(voxel))
          retained.push_back(voxel);
        else
          ++removed_frontier_voxels;
      }

      // A frontier that falls below the configured minimum is no longer useful.
      if (retained.size() >= static_cast<size_t>(min_frontier_voxels_))
      {
        retained_segments.push_back(std::move(retained));
        retained_recent.push_back(false);
        retained_ids.push_back(published_segment_ids_[i]);
      }
    }

    published_segments_ = std::move(retained_segments);
    published_segment_recent_ = std::move(retained_recent);
    published_segment_ids_ = std::move(retained_ids);

    // Voxel -> persistent frontier ID (-1: none). Published voxels are known free, so they are
    // always inside the grid.
    std::vector<int64_t> owner(grid_.voxels.size(), -1);
    const auto setOwner = [&](const Component &segment, int64_t id)
    {
      for (const auto &voxel : segment)
        owner[grid_.voxel(voxel.x - grid_.lat_x, voxel.y - grid_.lat_y, voxel.z - grid_.lat_z)] = id;
    };
    for (size_t i = 0; i < published_segments_.size(); ++i)
      setOwner(published_segments_[i], published_segment_ids_[i]);

    // Detect only frontier voxels in the dirty region. Existing frontier
    // voxels already have an owner and are not re-segmented.
    std::vector<Voxel> added_frontier_voxels;
    size_t out_of_range_candidates = 0;
    for (int z = 0; z < grid_.nz; ++z)
      for (int y = 0; y < grid_.ny; ++y)
        for (int x = 0; x < grid_.nx; ++x)
        {
          const size_t cell = grid_.voxel(x, y, z);
          if (!dirty[cell] || owner[cell] >= 0)
            continue;
          const Voxel voxel{grid_.lat_x + x, grid_.lat_y + y, grid_.lat_z + z,
                            grid_.centerX(x), grid_.centerY(y), grid_.centerZ(z)};
          if (!isFrontierVoxel(voxel))
            continue;

          const double range =
              (Eigen::Vector3d(voxel.wx, voxel.wy, voxel.wz) - robot_origin).norm();
          // On demand, the map covers everything seen since the last batch, possibly far behind the
          // robot by now. Skipped voxels would never become dirty again.
          if (range < min_range_ || (!on_demand_ && range > max_range_))
          {
            ++out_of_range_candidates;
            continue;
          }

          added_frontier_voxels.push_back(voxel);
        }

    // Connected components are formed only from genuinely new frontier voxels.
    // Keep even small components here: a small addition may bridge two existing
    // frontiers or extend a cluster that already exceeds the minimum size.
    auto added_components = connectedComponents(added_frontier_voxels, res, false);

    size_t created_segments = 0;
    size_t merged_frontier_count = 0;
    size_t split_frontier_count = 0;

    for (const auto &added_component : added_components)
    {
      if (added_component.empty())
        continue;

      // Find all existing clusters adjacent to this new component. A new
      // component touching multiple clusters merges those clusters.
      std::unordered_set<uint32_t> adjacent_ids;
      for (const auto &voxel : added_component)
      {
        for (int dx = -1; dx <= 1; ++dx)
          for (int dy = -1; dy <= 1; ++dy)
            for (int dz = -1; dz <= 1; ++dz)
            {
              const int x = voxel.x + dx - grid_.lat_x, y = voxel.y + dy - grid_.lat_y, z = voxel.z + dz - grid_.lat_z;
              if ((dx == 0 && dy == 0 && dz == 0) || !grid_.contains(x, y, z))
                continue;
              const int64_t id = owner[grid_.voxel(x, y, z)];
              if (id >= 0)
                adjacent_ids.insert(static_cast<uint32_t>(id));
            }
      }

      if (adjacent_ids.empty())
      {
        // A genuinely new frontier. Top-of-map voxels have already been
        // excluded by isFrontierVoxel(); apply normal geometric splitting.
        std::vector<Component> new_segments;
        for (const auto &component : connectedComponents(added_component, res, false)) {
          if (!hasUnsupportedVoxel(component)) {
            continue;
          }
          splitComponent(component, res, 0, new_segments);
        }

        for (auto &segment : new_segments)
        {
          if (segment.size() < static_cast<size_t>(min_frontier_voxels_))
            continue;
          setOwner(segment, next_frontier_id_);
          published_segments_.push_back(std::move(segment));
          published_segment_recent_.push_back(true);
          published_segment_ids_.push_back(next_frontier_id_++);
          ++created_segments;
        }
        continue;
      }

      // Select the persistent ID with the largest existing voxel overlap.
      // Since clusters are disjoint, this is the largest pre-merge cluster.
      uint32_t keeper_id = 0;
      size_t largest_cluster_size = 0;
      Eigen::Vector3d keeper_old_centroid = Eigen::Vector3d::Zero();
      std::vector<size_t> merge_indices;

      for (size_t i = 0; i < published_segment_ids_.size(); ++i)
      {
        if (adjacent_ids.find(published_segment_ids_[i]) == adjacent_ids.end())
          continue;

        merge_indices.push_back(i);
        if (published_segments_[i].size() > largest_cluster_size)
        {
          largest_cluster_size = published_segments_[i].size();
          keeper_id = published_segment_ids_[i];
          keeper_old_centroid = componentCentroid(published_segments_[i]);
        }
      }

      if (merge_indices.empty())
        continue;

      Component merged_voxels;
      merged_voxels.reserve(added_component.size());
      merged_voxels.insert(merged_voxels.end(), added_component.begin(), added_component.end());

      // Remove merged clusters from the persistent arrays, retaining their voxels
      // in a temporary component. Erase from highest index to lowest.
      std::sort(merge_indices.begin(), merge_indices.end(), std::greater<size_t>());
      for (const size_t index : merge_indices)
      {
        setOwner(published_segments_[index], -1);
        merged_voxels.insert(merged_voxels.end(),
                             published_segments_[index].begin(),
                             published_segments_[index].end());
        published_segments_.erase(published_segments_.begin() + static_cast<std::ptrdiff_t>(index));
        published_segment_recent_.erase(
            published_segment_recent_.begin() + static_cast<std::ptrdiff_t>(index));
        published_segment_ids_.erase(
            published_segment_ids_.begin() + static_cast<std::ptrdiff_t>(index));
      }

      if (merge_indices.size() > 1)
        merged_frontier_count += merge_indices.size() - 1;

      // Re-cluster after additions. This also resolves any disconnection that
      // accumulated during earlier removal-only updates.
      std::vector<Component> merged_outputs;
      for (const auto &connected : connectedComponents(merged_voxels, res, false)) {
        if (!hasUnsupportedVoxel(connected)) {
          continue;
        }
        splitComponent(connected, res, 0, merged_outputs);
      }
      if (merged_outputs.empty())
        continue;

      // The component closest to the old keeper centroid retains the keeper ID.
      size_t keeper_output = 0;
      double best_distance = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < merged_outputs.size(); ++i)
      {
        const double distance =
            (componentCentroid(merged_outputs[i]) - keeper_old_centroid).squaredNorm();
        if (distance < best_distance)
        {
          best_distance = distance;
          keeper_output = i;
        }
      }

      const size_t output_count = merged_outputs.size();
      for (size_t i = 0; i < merged_outputs.size(); ++i)
      {
        if (merged_outputs[i].size() < static_cast<size_t>(min_frontier_voxels_))
          continue;
        if (!hasUnsupportedVoxel(merged_outputs[i]))
          continue;

        const uint32_t id = (i == keeper_output) ? keeper_id : next_frontier_id_++;
        setOwner(merged_outputs[i], id);
        published_segments_.push_back(std::move(merged_outputs[i]));
        published_segment_recent_.push_back(true);
        published_segment_ids_.push_back(id);
        ++created_segments;
      }

      if (output_count > 1)
        ++split_frontier_count;
    }

    publishResults(*msg, res, request, robot_origin);

    const double elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    if (request)
      RCLCPP_INFO(get_logger(), "Batch %u%s: %zu frontiers, %zu changed voxels, %zu new frontier voxels, %.1f ms.",
                  request->id, request->prefetch ? " (prefetch)" : "", published_segments_.size(), changed_voxels,
                  added_frontier_voxels.size(), elapsed_ms);
    if (diagnostics_)
      RCLCPP_INFO(get_logger(),
                  "Persistent update: %zu changed map voxels, "
                  "%zu removed frontier voxels, %zu added frontier voxels, "
                  "%zu out-of-range candidates, %zu created/updated segments, "
                  "%zu merged clusters, %zu split events, %zu total frontiers",
                  changed_voxels,
                  removed_frontier_voxels, added_frontier_voxels.size(),
                  out_of_range_candidates, created_segments,
                  merged_frontier_count, split_frontier_count,
                  published_segments_.size());
    return true;
  }

  // Columns of the current map whose ground is certain (none without evidence or floor map).
  frontier_segmentation::ColumnMap measuredGround()
  {
    if (!ground_sub_ || !floor_)
      return {};
    if (terrain_outdated_)
    {
      const int radius = std::max(1, static_cast<int>(std::lround(2.0 / floor_->res)));
      terrain_ = frontier_segmentation::terrainLevel(floor_->x0, floor_->y0, floor_->res, floor_->nx, floor_->ny, floor_->z, radius);
      terrain_outdated_ = false;
    }
    if (std::abs(floor_->res - grid_.res) > 1e-6)
      return {};
    return frontier_segmentation::solidGround(grid_, ground_evidence_, terrain_);
  }

  bool isFrontierVoxel(const Voxel &voxel) const
  {
    // Known and free, next to unknown space in the same layer or below (that is not underground),
    // and not too far above the floor (height cap).
    return frontier_segmentation::bordersUnknown(grid_, ground_, voxel.x, voxel.y, voxel.z) && !aboveFrontierCap(voxel);
  }

  Eigen::Vector3d componentCentroid(const Component &component) const
  {
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    if (component.empty())
      return centroid;
    for (const auto &voxel : component)
      centroid += Eigen::Vector3d(voxel.wx, voxel.wy, voxel.wz);
    return centroid / static_cast<double>(component.size());
  }

  bool are26Adjacent(const Voxel &a, const Voxel &b, double res)
  {
    const double tolerance = res * 1e-6;
    const double dx = std::abs(a.wx - b.wx);
    const double dy = std::abs(a.wy - b.wy);
    const double dz = std::abs(a.wz - b.wz);
    return dx <= res + tolerance && dy <= res + tolerance && dz <= res + tolerance && (dx > tolerance || dy > tolerance || dz > tolerance);
  }

  std::vector<Component> connectedComponents(const std::vector<Voxel> &v, double res, bool enforce_min_size = true)
  {
    std::unordered_map<int64_t, size_t> lookup;
    lookup.reserve(v.size() * 2);
    for (size_t i = 0; i < v.size(); ++i)
      lookup[key3(v[i].x, v[i].y, v[i].z)] = i;
    std::vector<uint8_t> seen(v.size(), 0);
    std::vector<Component> out;
    for (size_t i = 0; i < v.size(); ++i)
    {
      if (seen[i])
        continue;
      Component c;
      std::vector<size_t> stack{i};
      seen[i] = 1;
      while (!stack.empty())
      {
        size_t j = stack.back();
        stack.pop_back();
        c.push_back(v[j]);
        for (int dx = -1; dx <= 1; ++dx)
          for (int dy = -1; dy <= 1; ++dy)
            for (int dz = -1; dz <= 1; ++dz)
            {
              if (!dx && !dy && !dz)
                continue;
              auto it = lookup.find(key3(v[j].x + dx, v[j].y + dy, v[j].z + dz));
              if (it != lookup.end() && are26Adjacent(v[j], v[it->second], res) && !seen[it->second])
              {
                seen[it->second] = 1;
                stack.push_back(it->second);
              }
            }
      }
      if (!enforce_min_size || static_cast<int>(c.size()) >= min_frontier_voxels_)
        out.push_back(std::move(c));
    }
    return out;
  }

  bool hasUnsupportedVoxel(const Component &frontier) const
  {
    const int direction = positive_z_is_up_ ? -1 : 1;
    for (const auto &v : frontier)
    {
      bool has_known_voxel_below = false;
      for (int distance = 1; distance <= 3; ++distance)
      {
        if (grid_.atLattice(v.x, v.y, v.z + direction * distance) != p7_voxel::V_UNKNOWN)
        {
          has_known_voxel_below = true;
          break;
        }
      }
      if (!has_known_voxel_below)
        return true;
    }
    return false;
  }
  struct Metrics
  {
    double width, height, max_extent, elongation, convexity;
    Eigen::Vector3d axis;
  };
  Metrics metrics(const Component &c, double res)
  {
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto &v : c)
      mean += Eigen::Vector3d(v.wx, v.wy, v.wz);
    mean /= static_cast<double>(c.size());
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9, minz = 1e9, maxz = -1e9;
    for (const auto &v : c)
    {
      Eigen::Vector3d p(v.wx, v.wy, v.wz);
      cov += (p - mean) * (p - mean).transpose();
      minx = std::min(minx, v.wx);
      maxx = std::max(maxx, v.wx);
      miny = std::min(miny, v.wy);
      maxy = std::max(maxy, v.wy);
      minz = std::min(minz, v.wz);
      maxz = std::max(maxz, v.wz);
    }
    cov /= static_cast<double>(std::max<size_t>(1, c.size()));
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
    Eigen::Vector3d eval = solver.eigenvalues().cwiseMax(0.0);
    Eigen::Vector3d axis = solver.eigenvectors().col(2).normalized();
    // Width is horizontal XY footprint; height is world-Z span. PCA ratio ignores the
    // smallest eigenvalue so a thin but broad frontier surface is not marked elongated.
    double e1 = std::sqrt(eval(2)), e2 = std::sqrt(eval(1));
    double elongation = e1 / std::max(e2, res * 0.5);
    Eigen::Vector3d u = solver.eigenvectors().col(2), w = solver.eigenvectors().col(1);
    std::vector<Eigen::Vector2d> proj;
    proj.reserve(c.size());
    for (const auto &v : c)
    {
      Eigen::Vector3d d(v.wx, v.wy, v.wz);
      d -= mean;
      proj.emplace_back(d.dot(u), d.dot(w));
    }
    auto hull = convexHull(proj);
    double hull_area = polygonArea(hull);
    double convexity = (hull_area > res * res) ? std::min(1.0, static_cast<double>(c.size()) * res * res / hull_area) : 1.0;
    return {std::hypot(maxx - minx + res, maxy - miny + res), maxz - minz + res, std::max({maxx - minx + res, maxy - miny + res, maxz - minz + res}), elongation, convexity, axis};
  }

  void splitComponent(const Component &c, double res, int depth, std::vector<Component> &out)
  {
    if (c.empty())
      return;
    const Metrics m = metrics(c, res);
    const bool too_big = static_cast<int>(c.size()) > max_frontier_voxels_ || m.width > max_width_ || m.height > max_height_ || m.max_extent > max_extent_;
    const bool bad_shape = use_shape_splitting_ && (m.elongation > max_elongation_ || m.convexity < min_convexity_);
    if ((!too_big && !bad_shape) || c.size() < static_cast<size_t>(2 * min_frontier_voxels_) || depth >= 20)
    {
      if (static_cast<int>(c.size()) >= min_frontier_voxels_)
        out.push_back(c);
      return;
    }
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto &v : c)
      mean += Eigen::Vector3d(v.wx, v.wy, v.wz);
    mean /= static_cast<double>(c.size());
    Eigen::Vector3d axis = m.axis;
    std::vector<std::pair<double, Voxel>> ordered;
    ordered.reserve(c.size());
    for (const auto &v : c)
      ordered.push_back({(Eigen::Vector3d(v.wx, v.wy, v.wz) - mean).dot(axis), v});
    std::sort(ordered.begin(), ordered.end(), [](const auto &a, const auto &b)
              { return a.first < b.first; });
    Component left, right;
    const size_t mid = ordered.size() / 2;
    for (size_t i = 0; i < ordered.size(); ++i)
      (i < mid ? left : right).push_back(ordered[i].second);
    if (left.empty() || right.empty())
    {
      if (static_cast<int>(c.size()) >= min_frontier_voxels_)
        out.push_back(c);
      return;
    }
    // PCA splitting can place disconnected pieces in the same half. Re-cluster
    // each half before continuing so every output segment remains connected.
    for (const Component *part : {&left, &right})
    {
      const auto connected_parts = connectedComponents(*part, res);
      for (const auto &connected_part : connected_parts) {
        if (!hasUnsupportedVoxel(connected_part)) {
          continue;
        }
        splitComponent(connected_part, res, depth + 1, out);
      }
    }
  }

  void publishResults(const octomap_msgs::msg::Octomap &map, double res, const BatchRequest *request, const Eigen::Vector3d &robot_origin)
  {
    frontier_segmentation::msg::FrontierArray arr;
    arr.header = map.header;
    arr.resolution = static_cast<float>(res);
    if (request)
    {
      arr.batch_id = request->id;
      arr.prefetch = request->prefetch;
      arr.origin = request->origin;
    }
    else
    {
      arr.origin.x = robot_origin.x();
      arr.origin.y = robot_origin.y();
      arr.origin.z = robot_origin.z();
    }
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker clear;
    clear.header = map.header;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(clear);
    for (size_t segment_index = 0; segment_index < published_segments_.size(); ++segment_index)
    {
      const Component &c = published_segments_[segment_index];
      const bool recent = published_segment_recent_.at(segment_index);
      const uint32_t id = published_segment_ids_.at(segment_index);
      if (c.size() < static_cast<size_t>(min_frontier_voxels_))
        continue;
      frontier_segmentation::msg::Frontier f;
      f.id = id;
      f.recent = recent;
      double sx = 0, sy = 0, sz = 0, minx = 1e9, miny = 1e9, minz = 1e9, maxx = -1e9, maxy = -1e9, maxz = -1e9;
      f.voxels.reserve(c.size());
      for (const auto &v : c)
      {
        geometry_msgs::msg::Point p;
        p.x = v.wx;
        p.y = v.wy;
        p.z = v.wz;
        f.voxels.push_back(p);
        sx += v.wx;
        sy += v.wy;
        sz += v.wz;
        minx = std::min(minx, v.wx);
        miny = std::min(miny, v.wy);
        minz = std::min(minz, v.wz);
        maxx = std::max(maxx, v.wx);
        maxy = std::max(maxy, v.wy);
        maxz = std::max(maxz, v.wz);
      }
      const double count = static_cast<double>(c.size());
      f.centroid.x = sx / count;
      f.centroid.y = sy / count;
      f.centroid.z = sz / count;
      f.min_bound.x = minx - res / 2;
      f.min_bound.y = miny - res / 2;
      f.min_bound.z = minz - res / 2;
      f.max_bound.x = maxx + res / 2;
      f.max_bound.y = maxy + res / 2;
      f.max_bound.z = maxz + res / 2;
      const Metrics m = metrics(c, res);
      f.surface_area_proxy = static_cast<float>(count * res * res);
      f.width = static_cast<float>(m.width);
      f.height = static_cast<float>(m.height);
      f.elongation_ratio = static_cast<float>(m.elongation);
      f.convexity_ratio = static_cast<float>(m.convexity);

      visualization_msgs::msg::Marker marker;
      marker.header = map.header;
      marker.ns = "frontier_segments";
      marker.id = static_cast<int>(id);
      marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = res;
      marker.scale.y = res;
      marker.scale.z = res;
      const double color_position = static_cast<double>((id % 16) + 2) / 18.0;
      const float intensity = static_cast<float>(1.0 - color_position);
      marker.color.r = intensity;
      marker.color.g = intensity;
      marker.color.b = intensity;
      marker.color.a = 1.0f;
      if (diagnostics_)
      {
        RCLCPP_INFO(get_logger(),
                    "Approved frontier segment %u: center=(%.3f, %.3f, %.3f), color=(%.3f, %.3f, %.3f)",
                    id, f.centroid.x, f.centroid.y, f.centroid.z,
                    marker.color.r, marker.color.g, marker.color.b);
        const int direction = positive_z_is_up_ ? -1 : 1;
        const auto known = [&](const Voxel &v, int distance)
        { return grid_.atLattice(v.x, v.y, v.z + direction * distance) != p7_voxel::V_UNKNOWN ? "true" : "false"; };
        for (const auto &v : c)
        {
          RCLCPP_INFO(get_logger(),
                      "  voxel grid=(%d, %d, %d), world=(%.3f, %.3f, %.3f), check=(%s, %s, %s)",
                      v.x, v.y, v.z, v.wx, v.wy, v.wz, known(v, 1), known(v, 2), known(v, 3));
        }
      }
      marker.points = f.voxels;
      ma.markers.push_back(std::move(marker));
      arr.frontiers.push_back(std::move(f));
    }
    frontier_pub_->publish(arr);
    marker_pub_->publish(ma);
    last_marker_array_ = std::move(ma);
  }

  std::string input_topic_, sensor_model_, sensor_frame_, world_frame_, robot_frame_, viz_topic_, frontier_topic_;
  double occupied_threshold_, max_width_, max_height_, max_extent_, max_elongation_, min_convexity_;
  double min_range_, max_range_, camera_hfov_, camera_vfov_, lidar_hfov_, lidar_vfov_, lidar_axis_pitch_, design_range_;
  int min_frontier_voxels_, max_frontier_voxels_;
  bool use_shape_splitting_, use_fov_extent_limits_, positive_z_is_up_, diagnostics_;
  bool on_demand_ = false;
  std::optional<BatchRequest> pending_request_;
  octomap_msgs::msg::Octomap::SharedPtr latest_map_;
  rclcpp::Time latest_map_received_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<BatchRequest>::SharedPtr request_sub_;
  rclcpp::TimerBase::SharedPtr request_timer_;
  bool have_previous_octomap_ = false;
  // The map being segmented and the one before it.
  p7_voxel::VoxelGrid grid_, previous_;
  std::vector<Component> published_segments_;
  std::vector<bool> published_segment_recent_;
  std::vector<uint32_t> published_segment_ids_;
  uint32_t next_frontier_id_ = 0;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr floor_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr ground_sub_;
  std::optional<p7_voxel::FloorGrid> floor_;
  std::string floor_height_topic_;
  double max_frontier_height_{8.0};
  double default_floor_height_{0.0};
  // Ground measured by the LiDAR (see ground_evidence.hpp).
  std::string ground_topic_;
  double ground_max_range_{25.0};
  double evidence_resolution_{0.5};
  frontier_segmentation::GroundEvidence ground_evidence_;
  frontier_segmentation::ColumnMap terrain_, ground_;
  bool terrain_outdated_{true};
  rclcpp::Publisher<frontier_segmentation::msg::FrontierArray>::SharedPtr frontier_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr marker_republish_timer_;
  std::optional<visualization_msgs::msg::MarkerArray> last_marker_array_;
  rclcpp::TimerBase::SharedPtr ros2top_timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FrontierSegmentationNode>());
  rclcpp::shutdown();
  return 0;
}
