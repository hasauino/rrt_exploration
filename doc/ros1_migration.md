# Changes from ROS 1

The ROS 1 version is on the branches `kinetic-devel` and `indigo-devel`. It is not developed any more. Its documentation is in the [ROS wiki](https://wiki.ros.org/rrt_exploration).

## What is different

- **No points to click in RViz.** The area to explore follows from the map, and the trees start at the robots.
- **Nav2 instead of `move_base`.**
- **No map merging node.** The robots' maps are read directly.
- **Frame names have no prefix.** Each robot has its own `map` and `base_link`, with its transforms on `/<robot>/tf`.
- **Any names for the robots**, instead of a prefix and a number.
- **It says when it is done**, and it can be paused.

## Launch files

| ROS 1 | ROS 2 |
|---|---|
| `simple.launch` | `single_robot.launch.py` |
| `single.launch` | `single_robot.launch.py namespace:=robot_1` |
| `three_robots.launch` | `multi_robot.launch.py robots:=robot_1,robot_2,robot_3` |

## Nodes

| ROS 1 | ROS 2 |
|---|---|
| `global_rrt_detector`, `local_rrt_detector` | The same |
| `frontier_opencv_detector.py` | `opencv_detector` |
| `filter.py` | `filter` |
| `assigner.py` | `assigner` |

## Topics and parameters

| ROS 1 | ROS 2 |
|---|---|
| `/clicked_point` | Not needed |
| `rrt_exploration/PointArray` on `/filtered_points` | `geometry_msgs/msg/PoseArray` |
| `~map_topic`, `~frontiers_topic`, `~goals_topic`, `~global_costmap_topic` | Remap `map`, `filtered_points`, `detected_points` and `global_costmap/costmap` |
| `~n_robots`, `~namespace`, `namespace_init_count` | `robot_names` |
| `~robot_frame` | `base_frame` |
| `~plan_service` | Not needed |
| `~delay_after_assignement` | Not needed |

`info_radius`, `info_multiplier`, `hysteresis_radius`, `hysteresis_gain`, `costmap_clearing_threshold` and `eta` have the same meaning. Some defaults are different: see [Nodes, topics and parameters](nodes.md).
