# rrt_exploration

![A simulated robot explores a house until the map is complete](doc/images/demo.gif)

A ROS 2 package that makes one or more mobile robots explore and map an unknown space. It finds frontiers (the border between free and unexplored space) with Rapidly-Exploring Random Trees (RRT), and sends the robots along the shortest routes through them.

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

Then start exploring with one robot:

```sh
ros2 launch rrt_exploration single_robot.launch.py
```

or with several, each with its SLAM and Nav2 in a namespace:

```sh
ros2 launch rrt_exploration multi_robot.launch.py robots:=robot_1,robot_2
```

[Set up your robots](doc/robot_setup.md) has the launch arguments, Nav2 settings that help, and how to set up SLAM for several robots.

## Control it

| Name | Type | Description |
|---|---|---|
| `/assigner/enable` | service, `std_srvs/srv/SetBool` | Pause (the robots stop) or continue |
| `/exploration_complete` | topic, `std_msgs/msg/Bool` | `true` once there has been nothing left to explore for 10 s. Latched. Goes back to `false` if new frontiers appear |

To start paused, set the assigner's `autostart` parameter to `false` and call the service when you are ready:

```sh
ros2 service call /assigner/enable std_srvs/srv/SetBool "{data: true}"
```

## Documentation

- [Tutorial: explore in simulation](doc/tutorial.md)
- [Set up your robots](doc/robot_setup.md)
- [How it works](doc/how_it_works.md)
- [Nodes, topics and parameters](doc/nodes.md)
- [Tuning](doc/tuning.md)
- [Troubleshooting](doc/troubleshooting.md)
- [Changes from ROS 1](doc/ros1_migration.md)

## License

MIT, see [LICENSE.md](LICENSE.md).
