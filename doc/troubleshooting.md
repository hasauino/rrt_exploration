# Troubleshooting

The nodes say what they are waiting for, so look at the terminal first. If the robot does not move, check that you can send it somewhere with **Nav2 Goal** in RViz. If that does not work either, the problem is in Nav2 or SLAM.

## Messages

**`Waiting for a map`:** The filter has no map, or does not know where it is. Check that `ros2 topic echo --once /map --field info` prints something. With several robots, check that their names in `robots` are the same as their namespaces.

**`Waiting for the pose of the robot in ...`:** There is no transform from the map to the robot. Check it with `ros2 run tf2_ros tf2_echo map base_link`. If your robot has another base frame, set `base_frame`: see [Tuning](tuning.md).

**`Robot '...' is not available: its pose is not known`:** The same problem, seen by the assigner. Robots without a namespace have an empty name.

**`Robot '...' is not available: waiting for Nav2`:** The action `navigate_to_pose` of this robot does not exist, or the robot is waiting for 5 seconds after a problem. Check that `ros2 action list` shows it in the namespace of the robot.

**`Nav2 rejected the goal. Is it active?`:** Nav2 is still starting, or one of its nodes failed. Look at the output of Nav2.

**`Cannot move, the robot is inside an obstacle of its costmap`:** Nav2 cannot plan from where the robot is. It may be too close to a wall, or the footprint or inflation radius may be too large. Drive it away by hand, or clear the costmap.

**`Could not reach ...`:** Nav2 gave up on a goal, and the message ends with its reason. This is normal now and then, and the robot avoids that place for a while. If it happens all the time, see the Nav2 settings in [Set up your robots](robot_setup.md).

**`Ignoring points in ...: there is no transform from it to ...`:** A detector uses a frame that is not connected to the global frame. With several robots, `multi_robot.launch.py` publishes these transforms, so check that all the robots are in `robots`.

## Behavior

**The robot does not move, and there are no messages:** Look at the red and green points in RViz, as shown in the [tutorial](tutorial.md). If there are red ones but no green ones, the filter drops all of them. The usual reason is a costmap that is not up to date: set `always_send_full_costmap: true` in the global costmap of Nav2. Also check that the assigner is enabled, if you set `autostart` to `false`.

**Exploration never ends:** The space is probably not closed. Outdoors, through an open door or through a window the lidar always finds more to explore. Close the opening, or stop with `/assigner/enable`.

**Exploration ends too early:** The frontiers that are left were dropped or are being avoided. Look for `Could not reach` in the output, and see if the gap in the map is smaller than `min_info_gain`, or too close to an obstacle for `costmap_clearing_threshold`.

**The robot leaves an area before it is finished:** Check how often SLAM updates the map, and that the global and the local detector are running. With the `market` strategy, increase `hysteresis_gain` or `hysteresis_radius`: see [Tuning](tuning.md).

**Two robots block each other:** Nothing coordinates robots that meet in a narrow passage: see [Set up your robots](robot_setup.md).

## Ask for help

Open an [issue](https://github.com/hasauino/rrt_exploration/issues) with your ROS version, the launch command, the output of the terminal, and a screenshot of RViz.
