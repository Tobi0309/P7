# frontier_viewpoint_selection (ROS 2 Jazzy)

Decides which frontier viewpoint to fly to next, sends it to DSP and keeps it until it is reached, DSP fails or there is no progress.

## Interfaces

| Role | Name / Type | Details |
| --- | --- | --- |
| Output | `/frontier_navigation/batch_request` / `frontier_segmentation/msg/BatchRequest` | Asks for one computation of frontiers and viewpoints. `prefetch`: in advance, while approaching a goal. |
| Input | `/frontier_viewpoints` / `frontier_viewpoint_optimization/msg/OptimizedFrontierArray` | The answer. Only the one with the id of the open request is used. |
| Input | `/Odometry` / `nav_msgs/msg/Odometry` | Robot pose, in the frame of the viewpoints. |
| Service client | `/dsp/path_costs` / `dsp_interfaces/srv/PathCosts` | Path costs from the start to all viewpoints, then between the shortlisted ones. |
| Service client | `/dsp/set_goal` / `dsp_interfaces/srv/SetGoal` | Each goal or hold pose is re-sent every `goal_command_retry_seconds` until a response has `success=true`; a request with no answer is re-sent after `goal_command_timeout_seconds`. A newer command replaces one that has not been acknowledged yet. |
| Service server | `/dsp/planning_failure` / `std_srvs/srv/Trigger` | Called by DSP when it cannot plan to the current goal. While navigating, the goal is put on cooldown and the selector enters REPLAN. |
| Service server | `/frontier_viewpoint_selection/start` / `std_srvs/srv/Trigger` | Leaves WAITING. |
| Service server | `/frontier_viewpoint_selection/finish` / `std_srvs/srv/Trigger` | Terminal FINISHED state: sends a hold at the current pose and no further goals until the node is restarted. |
| Output | `~/state` / `std_msgs/msg/String` | WAITING, COMPUTE, SELECT_GOAL, NAVIGATING, REPLAN, GOAL_REACHED, FINISHED. On every change and every 200 ms. |

Parameters are explained in `P7_launch/config/basic.yaml` and `advanced.yaml`.

## One decision

1. **Batch.** Frontiers and viewpoints are computed on the first map received `observation_settle_seconds` after arrival.
2. **Legs.** One request to DSP: costs from the start to every viewpoint. While the drone is within the arrival tolerance of the goal it reached, the start is that goal, so that the costs computed in advance apply.
3. **Shortlist** of `max_rank_candidates` (`route_planner.hpp`). Half of it: the best single stops, `reward - path_distance_weight * distance - path_cost_weight * cost`. The rest, one by one: the viewpoint worth most on the way to a stop already picked, or as the next stop after it.
4. **Pairs.** A second request: costs between all shortlisted viewpoints.
5. **Route.** The best sum of `discount^k * (reward - leg)` over all subsets and orders is searched exactly. Only its first stop is flown.

`reward = information_weight * score + gaussian_weight * exp(...)`. Each decision logs the time of every step.

**In advance.** At `prefetch_distance_m` from the goal (at most 60 % of the leg) steps 1-4 run once with the goal as the start. Nothing is chosen from it; it fills the caches of segmentation, viewpoint optimization and DSP, so that after arrival only what changed is left to do.

**Arrival.** Position and yaw must be held for `arrival_hold_seconds`. The settling time runs from the same moment, so the two overlap.

## Goals and DSP

A hold replaces DSP's goal with the current pose, so DSP drops its path and ego-planner is sent the hold pose. **That does not by itself brake a trajectory that is already executing in ego-planner or PX4.** `success=true` only means DSP accepted the goal; DSP reports planning failures separately through `/dsp/planning_failure`. `std_srvs/Trigger` has an empty request, so a failure is always applied to the currently committed goal.

```bash
ros2 service call /frontier_viewpoint_selection/start std_srvs/srv/Trigger '{}'
ros2 service call /frontier_viewpoint_selection/finish std_srvs/srv/Trigger '{}'
ros2 interface show dsp_interfaces/srv/PathCosts
```

## Build and test

```bash
colcon build --packages-up-to frontier_viewpoint_selection
colcon test --packages-select frontier_viewpoint_selection && colcon test-result --verbose
```

This package is not a flight-certified controller. DSP path costs rank viewpoints; they do not guarantee that a trajectory remains collision-free. Frame ids must match exactly; the node does not use TF.
