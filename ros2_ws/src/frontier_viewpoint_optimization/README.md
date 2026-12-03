# frontier_viewpoint_optimization (ROS 2 Jazzy)

Finds, per frontier, the camera pose that sees it best. Replaces `frontier_viewpoint_optimizer`.

Every `FrontierArray` is one batch. It is answered by exactly one `OptimizedFrontierArray` with the same `batch_id`, published as soon as all of its frontiers are solved. With `frontier_segmentation` on demand this happens once per request from the selector; without it, once per map.

## Interfaces

| Role | Default topic / type | Details |
| --- | --- | --- |
| Input | `/frontier_segments` / `frontier_segmentation/msg/FrontierArray` | The batch. `origin` is where the next leg starts: the drone, or the current goal when the batch is computed in advance. |
| Input | `/octomap_binary_filtered` / `octomap_msgs/msg/Octomap` | Camera-filtered map. A batch is solved on a map at least as new as the one it was segmented on. |
| Input | `/floor_height_map` / `sensor_msgs/msg/PointCloud2` | Height band, preferred height, underground. Empty `floor_height_topic`: off. |
| Input | `camera_info_topic` / `sensor_msgs/msg/CameraInfo` | Image size and calibration. Until it arrives, the `*_fov_*` parameters are used. |
| Output | `/frontier_viewpoints` / `OptimizedFrontierArray` | One viewpoint per frontier that has one. |
| Output | `/frontier_viewpoints/fov_markers` / `visualization_msgs/msg/MarkerArray` | Arrow and viewing pyramid per viewpoint. |

Odometry is not needed. Parameters are explained in `P7_launch/config/basic.yaml` and `advanced.yaml`; `config/` is only for running the node on its own.

## How a batch is solved

1. **Map snapshot** (`map_snapshot.hpp`), once per map and shared by all workers: voxel states, floor per column, and a component label for every voxel the drone can be in (known free, inside the height band, outside DSP's obstacle padding, 26-connected as in DSP). A viewpoint is reachable if its label is the drone's. That is one array read, and it does not depend on where the drone is. The drone's own voxel always counts as free.
2. **Reuse.** A result is stored under the frontier's voxels, not its id. It is kept if those voxels are the same, nothing changed in the 2 m blocks it depends on (candidates, sight lines, volume rays, floor), its viewpoint is still connected, and no candidate became connected that was cut off before. Nothing in a result depends on the drone's position.
3. **Solving** the rest (`viewpoint_solver.hpp`), cheapest and most selective check first:
   1. candidate voxels around the frontier (their density follows its size, elongation and convexity); not connected: dropped,
   2. upper bound on the frontier voxels in view from there (range, vertical limit, best camera-wide azimuth window; no ray casting),
   3. best bound first: every frontier voxel is ray-cast once, then the best yaw is picked among the visible ones. Stops when the next bound cannot beat the 12 kept poses,
   4. exact score of the kept poses, including the unknown volume,
   5. refinement of the winner inside its voxel.

Frontiers that no viewpoint within `reachability_max_distance` of the drone could see are skipped, unless no other frontier has a viewpoint.

## Score

```
area   = res^2 * (frontier voxels in the image with a known-free line of sight)
volume = res^3 * (unknown voxels on the extensions of those lines, each counted once)
score  = frontier_area_weight * area + new_volume_weight * volume - altitude penalty
```

Nothing is sampled, so the score grows with the frontier. A volume ray ends at the first occupied voxel, at known space behind the frontier, below the floor, above `max_volume_height_above_ground`, at the camera's range, or after `volume_unknown_depth_cap` of unknown space.

## Camera

A level pinhole camera that accepts exactly the points `P7_mapping`'s `pointcloud_fov_filter` keeps for the coverage map: inside the image and more than 0.1 m in front of the camera. Roll and pitch are not modelled.

## Build and test

```bash
colcon build --packages-up-to frontier_viewpoint_optimization
colcon test --packages-select frontier_viewpoint_optimization && colcon test-result --verbose
```

The build type defaults to Release. Each batch logs what was reused and solved and how long it took (`enable_diagnostics`).
