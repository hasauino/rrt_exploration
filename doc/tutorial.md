# Tutorial: explore in simulation

This tutorial maps a simulated house, first with one robot and then with two. It takes no hardware and no configuration.

## Install

You need a ROS 2 Lyrical workspace with two packages in `src`: this one, and [rrt_exploration_tutorials](https://github.com/hasauino/rrt_exploration_tutorials), which has the simulated robots.

```sh
git clone -b lyrical-devel https://github.com/hasauino/rrt_exploration.git src/rrt_exploration
git clone -b lyrical https://github.com/hasauino/rrt_exploration_tutorials.git src/rrt_exploration_tutorials
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select rrt_exploration rrt_exploration_tutorials
source install/setup.bash
```

Run the last line in every terminal you open.

## One robot

Start the simulated robot, with SLAM and Nav2:

```sh
ros2 launch rrt_exploration_tutorials simulation.launch.py
```

Gazebo and RViz open. Wait until the map appears in RViz, which means that Nav2 is active. Then start exploring in a second terminal:

```sh
ros2 launch rrt_exploration single_robot.launch.py use_sim_time:=true
```

The robot starts to move after a few seconds, and the map grows as it drives.

### See what it does

RViz shows the trees and frontiers on the map. You can turn them on and off under **Exploration** in the list of displays:

| Display | Shape | Meaning |
|---|---|---|
| Global tree | Blue lines | The global tree. It keeps growing over the whole map |
| Local tree | Orange lines | The local tree. It starts again from the robot each time it finds a frontier |
| Both trees | Red points | Frontiers that were just detected |
| Frontiers | Green points | Frontiers that are left after filtering, one for each region. The robot is sent to one of these |
| Robot and goal | Purple ball and line | The robot, and a line to its goal |
| Robot and goal | Light purple lines | Where the robot goes after that, with the `route` strategy |

[How it works](how_it_works.md) explains what happens in between.

In your own RViz configuration, add the topics `/global_rrt_detector/shapes`, `/local_rrt_detector/shapes`, `/filter/shapes` and `/assigner/shapes`.

### When it is done

When nothing is left to explore, the terminal says `Exploration complete`, and the topic `/exploration_complete` changes to `true`:

```sh
ros2 topic echo /exploration_complete --qos-durability transient_local
```

You can now save the map with Nav2:

```sh
ros2 run nav2_map_server map_saver_cli -f my_map
```

### Pause and continue

This stops the robot. With `data: true` it continues:

```sh
ros2 service call /assigner/enable std_srvs/srv/SetBool "{data: false}"
```

## Several robots

Stop everything from before. Then start two simulated robots, and explore with both:

```sh
ros2 launch rrt_exploration_tutorials multi_simulation.launch.py
ros2 launch rrt_exploration multi_robot.launch.py use_sim_time:=true
```

The robots build one map together and go to different frontiers. For three robots, pass the same names to both commands:

```sh
ros2 launch rrt_exploration_tutorials multi_simulation.launch.py robots:=robot_1,robot_2,robot_3
ros2 launch rrt_exploration multi_robot.launch.py use_sim_time:=true robots:=robot_1,robot_2,robot_3
```

## Next

- [Set up your own robot](robot_setup.md)
- [Change how it explores](tuning.md)
