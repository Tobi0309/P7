# frontier_segmentation (ROS 2 Jazzy)

C++ ROS 2 node that extracts 3D frontier voxels from `octomap_msgs/msg/Octomap`, clusters them with 26-neighbour connectivity, splits oversized clusters (optionally also elongated and non-compact ones), publishes a custom `FrontierArray`, and visualizes each segment as a differently coloured `CUBE_LIST` Marker in RViz2.

## Build

Set `octomap_topic` to the actual `octomap_msgs/msg/Octomap` topic from your mapper. The subscriber uses transient-local QoS; if your publisher is volatile, change the subscription QoS in the source to `rclcpp::QoS(1)`.

The node compares each cumulative/full map with the previously received map and updates only the affected frontier segments when voxel states change. Voxels that are no longer frontier voxels are removed from an existing frontier, and newly discovered frontier voxels adjacent to it are added without re-segmenting the frontier. Splitting is considered only when voxels were added; if it produces multiple pieces, the piece whose centroid is closest to the previous frontier keeps its ID and all split pieces are marked `recent` for viewpoint optimization. New, unattached frontier components are segmented normally. The OctoMap frame must match `world_frame`; `sensor_frame` and the range parameters remain available for compatibility but are not used to decide which segments are updated.

## Batches

With `on_demand: true` maps are only stored. Each `BatchRequest` (from `frontier_viewpoint_selection`) is answered with one `FrontierArray`, segmented on the first map received at or after `not_before`; if none arrives within a second, on the latest one. `batch_id`, `prefetch` and `origin` are copied from the request. Without `on_demand` every map is segmented and `origin` is the robot's position.

## Floor holes

Rays that graze the ground clear voxels of the OctoMap's floor layer, above all where the ground lies low inside its voxel. Such a hole borders unknown space (the ground below it) and would become a frontier. With `ground_evidence_topic` set, an unknown neighbour does not count if

1. the LiDAR (the whole cloud, not only the camera image) hit a surface above it in its own column in at least `ground_min_scans` scans,
2. that surface lies at terrain level (at most one voxel above the 20th percentile of the floor height map within 2 m),
3. nothing is known two or more voxels below it in that column, so no ray ever got underneath,
4. the frontier voxel itself is within one voxel of the measured ground of its own column.

Real openings stay frontiers (nothing was measured there, or rays went below), and so does floor the camera has not seen. OctoMap itself is not changed. See `ground_evidence.hpp`.

### IntelliSense for C++ packages

The repository includes VS Code C/C++ settings that use the package's generated
compile database. Generate it from the ROS 2 workspace before opening the C++
source:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select frontier_segmentation --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
```

VS Code will then use
`build/frontier_segmentation/compile_commands.json`, together with the ROS 2
and generated workspace headers, for IntelliSense. If a different ROS 2
distribution is installed, replace `jazzy` in the command and in
`.vscode/settings.json`.

## RViz2

Add a `MarkerArray` display for `/frontier_segments/markers`. Keep the OctoMap display enabled. Each segment has a deterministic colour; cubes are centered at frontier voxel centers.

Both output publishers use reliable, transient-local QoS, so RViz2 receives the latest frontier data when it subscribes after the node has already published it. The node expands pruned OctoMap leaves into native-resolution voxels before publishing, preventing oversized leaves from appearing as holes or off-grid cubes.

The latest marker array is also republished once per second as a compatibility fallback for RViz2 displays that do not replay transient-local `MarkerArray` data when toggled. A frontier component is discarded when every voxel has a known (free or occupied) voxel one to three cells below it; only unknown space counts as unsupported. `positive_z_is_up` controls which direction is considered below and defaults to `true`; set it to `false` when the positive Z axis points down.

Set `diagnostics: true` to log each approved segment's center and color, followed by every frontier voxel and its one-to-three-cell vertical checks.

## Sensor models

- `camera`: defaults to 90° × 64°, 0.4–6 m.
- `livox_mid360`: defaults to 360° azimuth, 59° elevation span, 0.2–40 m.
- `use_fov_extent_limits` optionally caps width/height thresholds using the FOV at `frontier_design_range_m`. It is off by default because FOV is an observability constraint, not a universal frontier-size limit.
- A 76° mounting pitch should be represented by the static TF from the robot/body frame to the LiDAR frame. Do not apply it a second time in segmentation. `lidar_axis_pitch_deg` is informational only; the actual mounting pitch must be present in the robot-to-sensor TF. The current segmentation does not ray-cast the sensor FOV.

## Algorithm notes

A frontier voxel is a known-free voxel with at least one unknown neighbour in its own layer or the one below, at most `max_frontier_height_above_ground` above the floor height map. Connected frontier voxels are recursively split by their largest PCA axis if they exceed the voxel count, horizontal width, world-Z height or maximum 3D extent thresholds; with `use_shape_splitting` (launch argument `shape_splitting:=true`) also the in-plane elongation or projected convexity thresholds. Elongation and convexity are published either way. `surface_area_proxy = voxel_count * resolution^2`; it is a ranking proxy, not an exact mesh surface area.

The node obtains the robot origin in the world frame from TF (`world_frame` ← `robot_frame`) at the map timestamp and applies the minimum range there, and without `on_demand` also the maximum range. If TF is unavailable, that map is skipped.

## Commands

ros2 run octomap_server octomap_server_node --ros-args -p octomap_path:=/home/P7_drone_sit_awareness_ws/map.ot

LD_PRELOAD=/usr/lib/x86_64-linux-gnu/liboctomap.so ros2 run rviz2 rviz2

ros2 launch frontier_segmentation frontier_segmentation.launch.py