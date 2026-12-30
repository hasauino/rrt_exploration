# Nodes, topics and parameters

All nodes are C++ components (`rrt_exploration::GlobalRrtDetector`, `LocalRrtDetector`, `OpencvDetector`, `Filter` and `Assigner`). The launch files load them into one process. Each one is also an executable, for example `ros2 run rrt_exploration filter`.

Topic names are relative, so use remappings to change them. `<robot>/` is the namespace of a robot, and is left out when the robot has none. Points are in the frame of their header. Every node also publishes `~/shapes` for RViz.

The defaults below are the ones in [config/exploration.yaml](https://github.com/hasauino/rrt_exploration/blob/lyrical-devel/config/exploration.yaml), which the launch files use. If you run a node without that file, only one is different: `eta` of the global detector is 1.0.

## Parameters of several nodes

| Parameter | Default | Description |
|---|---|---|
| `global_frame` | `map` | Frame shared by all robots. `multi_robot.launch.py` sets it to `world` |
| `map_frame`, `base_frame` | `map`, `base_link` | Frames in each robot's own transforms |
| `robot_names` | one robot without a name | Namespaces of the robots (global detector, filter and assigner) |

With names, the map of a robot is the frame `<robot>/map` outside of its own transforms. The launch file publishes `world` → `<robot>/map` from `map_poses`.

## global_rrt_detector

Grows one tree over the whole map, starting from the robots, and publishes a point wherever a branch reaches unexplored space.

- **Subscribes:** `map` (`nav_msgs/msg/OccupancyGrid`)
- **Publishes:** `detected_points` (`geometry_msgs/msg/PointStamped`)

| Parameter | Default | Description |
|---|---|---|
| `eta` | 3.0 | Longest branch, in meters. Longer ones cover the map faster but miss small corners |
| `rate` | 100.0 | Branches per second |
| `min_node_spacing` | 0.2 | Closest that two nodes of the tree can be, in meters. This limits its size |
| `sampling_padding` | 1.0 | The tree is drawn towards points up to this far outside the map, in meters |
| `seed` | 0 | Seed of the random numbers. 0 gives a different tree every time |
| `frame` | `global_frame` | Name of the frame of the map |

## local_rrt_detector

The same, but its tree starts again from the robot each time it finds a frontier, so it quickly finds the ones nearby. Each robot has one, which uses that robot's own map.

- **Subscribes:** `<robot>/map`
- **Publishes:** `detected_points`

It has the parameters of the global detector, with `eta` 1.0 and `robot_name` instead of `frame`.

## opencv_detector

Finds all the frontiers of a map with image processing instead of trees. It was written to compare with the RRT detectors, and can also run together with them.

- **Subscribes:** `map`
- **Publishes:** `detected_points`
- **Parameters:** `rate` (1.0), `frame` (`map`)

## filter

Merges points that are close together and drops the ones that are explored, inside an obstacle, or have too little unexplored space around them.

- **Subscribes:** `detected_points`, and `<robot>/map` and `<robot>/global_costmap/costmap` of every robot
- **Publishes:** `filtered_points` (`geometry_msgs/msg/PoseArray`)

| Parameter | Default | Description |
|---|---|---|
| `rate` | 5.0 | Hz |
| `cluster_bandwidth` | 0.3 | Points closer than this are merged, in meters |
| `costmap_clearing_threshold` | 70 | Points where a costmap is higher than this (0-100) are dropped |
| `info_radius` | 0.5 | Radius in which unexplored space is counted, in meters |
| `min_info_gain` | 0.2 | Least unexplored space around a point, in square meters |

## assigner

Sends each robot to the frontier with the highest revenue: the unexplored area around it times `info_multiplier`, minus the distance to it. Area that another robot is already going to discover does not count, which spreads the robots out. Goals are reviewed every second, also while driving.

It needs only `filtered_points`, the maps and Nav2, so you can replace it with your own. The choice itself is one function without any ROS in it, in [assignment.cpp](https://github.com/hasauino/rrt_exploration/blob/lyrical-devel/src/assignment.cpp).

- **Subscribes:** `filtered_points`, `<robot>/map`
- **Publishes:** `exploration_complete` (`std_msgs/msg/Bool`, latched). `true` once there has been nothing left to explore for `completion_delay` seconds
- **Calls:** `<robot>/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
- **Service:** `~/enable` (`std_srvs/srv/SetBool`). `false` stops the robots, `true` continues

| Parameter | Default | Description |
|---|---|---|
| `autostart` | true | Explore right away, without waiting for `~/enable` |
| `rate` | 1.0 | Hz |
| `info_radius` | 1.0 | What a robot is expected to discover at a frontier, in meters |
| `info_multiplier` | 3.0 | Meters worth driving for each square meter discovered |
| `hysteresis_radius` | 3.0 | Frontiers this close to the robot or its goal are preferred, in meters |
| `hysteresis_gain` | 2.0 | How much more the area of those counts |
| `min_info_gain` | 0.2 | Frontiers with less to discover are ignored, in square meters |
| `min_goal_change` | 0.5 | A driving robot gets a new goal only if it is this far from the old one, in meters |
| `blacklist_radius` | 0.5 | Frontiers this close to a goal that was reached or failed are avoided, in meters |
| `blacklist_duration` | 60.0 | For how long, in seconds. Doubles each time the same place comes up again |
| `completion_delay` | 10.0 | Seconds without anything to do before exploration is complete |
