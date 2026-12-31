^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rrt_exploration
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.1.0 (2026-12-31)
------------------
* Add the ``route`` strategy to the assigner: the robots follow the shortest routes through all the
  frontiers. It is the default. The parameter ``strategy`` chooses between it and ``market``
* Grow the trees 50 times faster: ``rate`` of the RRT detectors is now 5000 by default. Finding the
  closest node does not take longer in a large tree any more
* Keep only one frontier for each region. ``cluster_bandwidth`` is now 1.5 by default, and points on
  different sides of a wall are not merged
* Ignore the gaps between the rays of the lidar
* Draw the planned routes in RViz
* Draw the trees transparent in RViz, so that they do not hide the map
* Contributors: Hassan Umari

2.0.0 (2026-12-30)
------------------
* Port to ROS 2, with Nav2 instead of ``move_base``
* Rewrite all nodes as C++ components
* Start exploring without points to click in RViz: the area follows from the map
* Support several robots without a map merging node, with any names
* Give new goals to robots that are already driving, and avoid places that a robot could not reach
* Publish when exploration is complete, and add a service to pause and continue
* Replace ``PointArray`` with ``geometry_msgs/msg/PoseArray``
* Add tests and documentation
* Contributors: Hassan Umari
