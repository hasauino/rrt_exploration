# rrt_exploration

A ROS 2 package that makes one or more mobile robots explore and map an unknown space. It finds frontiers (the border between free and unexplored space) with Rapidly-Exploring Random Trees (RRT), and sends each robot to the one that is most worth the drive.

| Branch | ROS version |
|---|---|
| `main`, `lyrical-devel` | ROS 2 Lyrical |
| `kinetic-devel` | ROS 1 Kinetic |
| `indigo-devel` | ROS 1 Indigo |

This [YouTube playlist](https://www.youtube.com/playlist?list=PLoGH52eUIHsc1B_xPLL6ogzYxrWy675kr) shows the ROS 1 version on one and several robots, real (Kobuki) and simulated.

This package was written during my master's thesis at the American University of Sharjah. My thesis advisor is Dr. [Shayok Mukhopadhyay](https://sites.google.com/site/shayok/Home). If you use it in your research, please cite these papers:

- [Multi-robot Map Exploration Based on Multiple Rapidly-Exploring Randomized Trees](https://link.springer.com/article/10.1007/s42979-023-02193-2)
- [Autonomous robotic exploration based on multiple rapidly-exploring randomized trees](https://ieeexplore.ieee.org/document/8202319)

## Install

Clone this branch into the `src` folder of a ROS 2 Lyrical workspace, then install the dependencies and build:

```sh
git clone -b lyrical-devel https://github.com/hasauino/rrt_exploration.git src/rrt_exploration
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select rrt_exploration
source install/setup.bash
```

## Try it in simulation

[rrt_exploration_tutorials](https://github.com/hasauino/rrt_exploration_tutorials) has simulated robots with SLAM and Nav2 already running. Start one:

```sh
ros2 launch rrt_exploration_tutorials simulation.launch.py
```

When the map appears in RViz, start exploring in another terminal:

```sh
ros2 launch rrt_exploration single_robot.launch.py use_sim_time:=true
```

For two robots, use these instead:

```sh
ros2 launch rrt_exploration_tutorials multi_simulation.launch.py
ros2 launch rrt_exploration multi_robot.launch.py use_sim_time:=true
```

## Use it on your robot

Each robot needs:

- **SLAM** that publishes `map` (`nav_msgs/msg/OccupancyGrid`) and the transform from `map` to `base_link`.
- **[Nav2](https://nav2.org)**, with its `navigate_to_pose` action and `global_costmap/costmap` topic. Set `always_send_full_costmap: true` for the global costmap, because this package does not read costmap updates.

The space has to be closed. Exploration ends when no reachable frontiers are left, so outdoors or with an open door it carries on.

### One robot

```sh
ros2 launch rrt_exploration single_robot.launch.py
```

| Argument | Default | Description |
|---|---|---|
| `namespace` | none | Namespace of the robot, if its topics and transforms are in one |
| `detectors` | `rrt` | What finds the frontiers: `rrt`, `opencv` or `rrt,opencv` |
| `use_sim_time` | `false` | Use the simulation clock |
| `params_file` | [config/exploration.yaml](config/exploration.yaml) | Parameters of the nodes |

### Several robots

Run each robot's SLAM and Nav2 in a namespace, with its transforms on `/<robot>/tf` and `/<robot>/tf_static`. Frame names have no prefix, so every robot has its own `map` and `base_link`. This is how Nav2 does it too.

```sh
ros2 launch rrt_exploration multi_robot.launch.py robots:=robot_1,robot_2
```

It takes the arguments above except `namespace`, and these:

| Argument | Default | Description |
|---|---|---|
| `robots` | `robot_1,robot_2` | Namespaces of the robots |
| `map_poses` | `{}` | Where the origin of each robot's map is in the world: `"{robot_2: [x, y, yaw]}"` |

The robots' maps are read directly and nothing has to merge them. There are two ways to set up SLAM:

- **Shared SLAM (recommended).** The robots exchange their scans and all build the same map, for example with `online_async_decentralized_multirobot_launch.py` of [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox). Leave `map_poses` empty. slam_toolbox has to know where each robot starts: in our simulations an error of 10 cm and 3° was fine, but 25 cm and 8° gave a map that the robots could not use. [multi_simulation.launch.py](https://github.com/hasauino/rrt_exploration_tutorials/blob/lyrical/launch/multi_simulation.launch.py) shows the setup.
- **Separate SLAM.** Each robot builds its own map. Give their origins with `map_poses`, which for most SLAM packages are the start poses of the robots. A space is unexplored only if no robot has seen it. Two limits: the poses are fixed, so drift between the maps is not corrected, and Nav2 rejects goals outside a robot's own map, so a robot cannot be sent to a frontier in a part that only another one has seen.

Nav2 sees the other robots only as obstacles in the lidar scan. Assigning them different frontiers keeps them apart most of the time, but nothing coordinates them when they meet in a narrow passage.

## Control it

| Name | Type | Description |
|---|---|---|
| `/assigner/enable` | service, `std_srvs/srv/SetBool` | Pause (the robots stop) or continue |
| `/exploration_complete` | topic, `std_msgs/msg/Bool` | `true` once there has been nothing left to explore for 10 s. Latched. Goes back to `false` if new frontiers appear |

To start paused, set the assigner's `autostart` parameter to `false` and call the service when you are ready:

```sh
ros2 service call /assigner/enable std_srvs/srv/SetBool "{data: true}"
```

## How it works

```
global_rrt_detector ─┐
local_rrt_detector ──┼─ detected_points ─> filter ─ filtered_points ─> assigner ─> Nav2 of each robot
opencv_detector ─────┘
```

All nodes are C++ components (`rrt_exploration::GlobalRrtDetector`, `LocalRrtDetector`, `OpencvDetector`, `Filter` and `Assigner`). The launch files load them into one process. Each one is also an executable, for example `ros2 run rrt_exploration filter`.

Topic names are relative, so use remappings to change them. `<robot>/` is the namespace of a robot, and is left out when the robot has none. Points are in the frame of their header. Every node also publishes `~/shapes` for RViz.

### Parameters of several nodes

| Parameter | Default | Description |
|---|---|---|
| `global_frame` | `map` | Frame shared by all robots. `multi_robot.launch.py` sets it to `world` |
| `map_frame`, `base_frame` | `map`, `base_link` | Frames in each robot's own transforms |
| `robot_names` | one robot without a name | Namespaces of the robots (global detector, filter and assigner) |

With names, the map of a robot is the frame `<robot>/map` outside of its own transforms. The launch file publishes `world` → `<robot>/map` from `map_poses`.

### global_rrt_detector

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

### local_rrt_detector

The same, but its tree starts again from the robot each time it finds a frontier, so it quickly finds the ones nearby. Each robot has one, which uses that robot's own map.

- **Subscribes:** `<robot>/map`
- **Publishes:** `detected_points`

It has the parameters of the global detector, with `eta` 1.0 and `robot_name` instead of `frame`.

### opencv_detector

Finds all the frontiers of a map with image processing instead of trees. It was written to compare with the RRT detectors, and can also run together with them.

- **Subscribes:** `map`
- **Publishes:** `detected_points`
- **Parameters:** `rate` (1.0), `frame` (`map`)

### filter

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

### assigner

Sends each robot to the frontier with the highest revenue: the unexplored area around it times `info_multiplier`, minus the distance to it. Area that another robot is already going to discover does not count, which spreads the robots out. Goals are reviewed every second, also while driving.

It needs only `filtered_points`, the maps and Nav2, so you can replace it with your own. The choice itself is one function without any ROS in it, in [assignment.cpp](src/assignment.cpp).

- **Subscribes:** `filtered_points`, `<robot>/map`
- **Publishes:** `exploration_complete`
- **Calls:** `<robot>/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
- **Service:** `~/enable`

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

## Changes from ROS 1

- No points to click in RViz: the area to explore follows from the map, and the trees start at the robots.
- `PointArray` is replaced by `geometry_msgs/msg/PoseArray`.
- Topic parameters such as `~map_topic` are gone. Use remappings.
- `~n_robots` is replaced by `robot_names`, and `move_base` by Nav2.
- No map merging node is needed.

## License

MIT, see [LICENSE.md](LICENSE.md).
