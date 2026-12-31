# Set up your robots

This package decides where to go. SLAM and Nav2 do the rest, so set those up first, and check that you can send the robot somewhere with **Nav2 Goal** in RViz.

## What each robot needs

**SLAM** that publishes:

- `map` (`nav_msgs/msg/OccupancyGrid`)
- the transform from `map` to `base_link`

Any SLAM package that does this works, for example [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox).

**[Nav2](https://nav2.org)** with:

- the `navigate_to_pose` action
- the `global_costmap/costmap` topic, with `always_send_full_costmap: true` in the parameters of the global costmap. This package does not read costmap updates.

**A closed space.** Exploration ends when no reachable frontiers are left, so outdoors or with an open door it carries on.

If your robot's base frame is not called `base_link`, set `base_frame` as described in [Change the parameters](tuning.md).

### Nav2 settings that help

Goals are at the edge of the known map, which is harder for Nav2 than driving in a finished map. These settings worked better in our simulations. You can find them in the [Nav2 parameters of the tutorials](https://github.com/hasauino/rrt_exploration_tutorials/blob/lyrical/params/nav2_params.yaml), marked with `rrt_exploration:`.

- **A large `yaw_goal_tolerance`.** The heading does not matter at a frontier, so the robot should not spend time turning.
- **The Smac 2D planner instead of NavFn.** NavFn often failed to plan through unexplored space.
- **Regulated Pure Pursuit instead of MPPI.** When a path bent sharply just before the goal, MPPI cut the corner and stalled next to the goal.

## One robot

```sh
ros2 launch rrt_exploration single_robot.launch.py
```

| Argument | Default | Description |
|---|---|---|
| `namespace` | none | Namespace of the robot, if its topics and transforms are in one |
| `detectors` | `rrt,opencv` | What finds the frontiers: `rrt`, `opencv` or `rrt,opencv` |
| `use_sim_time` | `false` | Use the simulation clock |
| `params_file` | [config/exploration.yaml](https://github.com/hasauino/rrt_exploration/blob/lyrical-devel/config/exploration.yaml) | Parameters of the nodes |

## Several robots

Run each robot's SLAM and Nav2 in a namespace, with its transforms on `/<robot>/tf` and `/<robot>/tf_static`. Frame names have no prefix, so every robot has its own `map` and `base_link`. This is how Nav2 does it too.

```sh
ros2 launch rrt_exploration multi_robot.launch.py robots:=robot_1,robot_2
```

Run this once, on any computer that can see the topics of all the robots. It takes the arguments above except `namespace`, and these:

| Argument | Default | Description |
|---|---|---|
| `robots` | `robot_1,robot_2` | Namespaces of the robots |
| `map_poses` | `{}` | Where the origin of each robot's map is in the world: `"{robot_2: [x, y, yaw]}"`, in meters and radians |

The robots' maps are read directly and nothing has to merge them. There are two ways to set up SLAM.

### Shared SLAM (recommended)

The robots exchange their scans and all build the same map, for example with `online_async_decentralized_multirobot_launch.py` of slam_toolbox. Leave `map_poses` empty.

slam_toolbox has to know where each robot starts. In our simulations an error of 10 cm and 3° was fine, but 25 cm and 8° gave a map that the robots could not use.

[multi_simulation.launch.py](https://github.com/hasauino/rrt_exploration_tutorials/blob/lyrical/launch/multi_simulation.launch.py) shows the whole setup.

### Separate SLAM

Each robot builds its own map. Give their origins with `map_poses`, which for most SLAM packages are the start poses of the robots. A space is unexplored only if no robot has seen it.

This has three limits:

- The poses are fixed, so drift between the maps is not corrected.
- Nav2 rejects goals outside a robot's own map, so a robot cannot be sent to a frontier in a part that only another one has seen.
- The global detector and the OpenCV detector only use the map of the first robot. The local detectors find the frontiers in the maps of the others.

### Robots that meet

Nav2 sees the other robots only as obstacles in the lidar scan. Assigning them different frontiers keeps them apart most of the time, but nothing coordinates them when they meet in a narrow passage.
